// OnePeek 3D - minimal, fast FBX / OBJ viewer
// Deps: GLFW 3, ufbx (FBX loader), stb_easy_font (UI text). OpenGL 1.x/2.x compat (display lists, client arrays).
#define _CRT_SECURE_NO_WARNINGS
#define NOMINMAX
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>
#include <commdlg.h>
#include <wincodec.h>
#include <objbase.h>
#include <timeapi.h>
#ifdef _MSC_VER
#pragma comment(lib, "winmm.lib")
#endif
#endif
#include <GLFW/glfw3.h>
#ifdef _WIN32
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#endif
#include "ufbx.h"
#include "stb_easy_font.h"

#include <algorithm>
#include <string_view>
#include <stdexcept>
#include <cfloat>
#include <cctype>
#include <limits>
#include <array>
#include <atomic>
#include <cmath>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

// ------------------------------------------------------------------ settings
static const float GRID_RANGE = 10.0f;   // meters (grid spans -10 .. +10)
static const float GRID_STEP = 1.0f;
static const double MAX_FPS = 60.0;
static const float FOV_DEG = 45.0f;
static const float D2R = 3.14159265358979f / 180.0f;

// ------------------------------------------------------------------ types
struct Vtx { float p[3]; int8_t n[4]; uint8_t c[4]; };
static_assert(sizeof(Vtx) == 20, "Vtx must be 20 bytes");

struct RawBuffer {
    std::unique_ptr<char[]> ptr;
    size_t len = 0;
    char* data() { return ptr.get(); }
    const char* data() const { return ptr.get(); }
    size_t size() const { return len; }
    bool empty() const { return len == 0; }
    char& operator[](size_t i) { return ptr[i]; }
    const char& operator[](size_t i) const { return ptr[i]; }
    bool alloc(size_t n) {
        try {
            ptr.reset(n ? new char[n] : nullptr); // default-initialized: skips zero-fill pass before fread
            len = n;
            return true;
        }
        catch (...) {
            ptr.reset();
            len = 0;
            return false;
        }
    }
};
struct Inf { uint16_t b[4]; float w[4]; };
struct Key {
    uint32_t a, b, c;
    bool operator==(const Key& o) const { return a == o.a && b == o.b && c == o.c; }
};
struct KeyHash {
    size_t operator()(const Key& k) const { return (size_t)(k.a * 73856093u ^ k.b * 19349663u ^ k.c * 83492791u); }
};

// Retained for the OBJ loader only. The FBX fast path no longer uses welding.
struct FlatKeyMap {
    struct Slot { Key k; uint32_t val; };
    std::vector<Slot> slots;
    size_t mask = 0;
    size_t count = 0;

    void init(size_t expected) {
        size_t cap = 64;
        size_t target = expected * 2;
        if (target < expected) target = expected;
        while (cap < target && cap < (1ULL << 30)) cap <<= 1;
        slots.assign(cap, { { 0, 0, 0 }, 0xFFFFFFFFu });
        mask = cap - 1;
        count = 0;
    }

    void rehash() {
        std::vector<Slot> old = std::move(slots);
        size_t cap = old.size() * 2;
        slots.assign(cap, { { 0, 0, 0 }, 0xFFFFFFFFu });
        mask = cap - 1;
        for (const auto& slot : old) {
            if (slot.val == 0xFFFFFFFFu) continue;
            size_t i = KeyHash{}(slot.k) & mask;
            while (slots[i].val != 0xFFFFFFFFu) i = (i + 1) & mask;
            slots[i] = slot;
        }
    }

    bool findOrInsert(const Key& k, uint32_t newId, uint32_t& outId) {
        if (slots.empty()) init(1024);
        if ((count + 1) * 10 >= slots.size() * 7) rehash();
        size_t i = KeyHash{}(k)&mask;
        while (slots[i].val != 0xFFFFFFFFu) {
            if (slots[i].k == k) { outId = slots[i].val; return false; }
            i = (i + 1) & mask;
        }
        slots[i].k = k;
        slots[i].val = newId;
        count++;
        outId = newId;
        return true;
    }
};

struct Normal3 { float x, y, z; };

static inline Normal3 addNormal(Normal3 a, Normal3 b) {
    return { a.x + b.x, a.y + b.y, a.z + b.z };
}

static inline Normal3 normalizeNormal(Normal3 n) {
    const float len2 = n.x * n.x + n.y * n.y + n.z * n.z;
    if (len2 > 1.0e-30f && std::isfinite(len2)) {
        const float inv = 1.0f / std::sqrt(len2);
        return { n.x * inv, n.y * inv, n.z * inv };
    }
    return { 0.0f, 1.0f, 0.0f };
}

static inline void packNormal(float nx, float ny, float nz, int8_t out[4]) {
    const float len2 = nx * nx + ny * ny + nz * nz;
    if (len2 > 1.0e-30f && std::isfinite(len2)) {
        const float inv = 127.0f / std::sqrt(len2);
        out[0] = (int8_t)std::lrintf(std::clamp(nx * inv, -127.0f, 127.0f));
        out[1] = (int8_t)std::lrintf(std::clamp(ny * inv, -127.0f, 127.0f));
        out[2] = (int8_t)std::lrintf(std::clamp(nz * inv, -127.0f, 127.0f));
    }
    else {
        out[0] = 0; out[1] = 0; out[2] = 0;
    }
    out[3] = 0;
}

// Run independent ranges on a bounded number of workers. The calling thread
// also participates. If thread creation fails, join created workers and retry
// the complete range serially (all output ranges are deterministic/idempotent).
template<typename Fn>
static size_t parallelFor(size_t count, size_t minItemsPerWorker, Fn&& fn) {
    if (count == 0) return 0;
    const unsigned int hc = std::thread::hardware_concurrency();
    size_t workers = hc > 1 ? (size_t)hc : 1;
    workers = std::min<size_t>(workers, 16);
    const size_t byGrain = minItemsPerWorker > 0
        ? (count + minItemsPerWorker - 1) / minItemsPerWorker : workers;
    workers = std::min(workers, std::max<size_t>(byGrain, 1));
    if (workers <= 1) {
        fn((size_t)0, count);
        return 1;
    }

    const size_t chunk = (count + workers - 1) / workers;
    std::vector<std::thread> threads;
    try {
        threads.reserve(workers - 1);
        for (size_t i = 1; i < workers; ++i) {
            const size_t begin = i * chunk;
            const size_t end = std::min(count, begin + chunk);
            if (begin >= end) break;
            threads.emplace_back([&fn, begin, end]() { fn(begin, end); });
        }
    }
    catch (...) {
        for (std::thread& t : threads) if (t.joinable()) t.join();
        fn((size_t)0, count);
        return 1;
    }

    fn((size_t)0, std::min(chunk, count));
    for (std::thread& t : threads) if (t.joinable()) t.join();
    return threads.size() + 1;
}

// ufbx 0.23.1 thread-pool adapter. The pool is local to one FBX load and
// remains alive until ufbx_load_memory() has joined/freed all its tasks.
struct UfbxThreadPool {
    struct Task {
        ufbx_thread_pool_context ctx;
        uint32_t index;
        uint32_t group;
    };

    std::mutex mutex;
    std::condition_variable workCv;
    std::condition_variable doneCv;
    std::deque<Task> queue;
    std::vector<std::thread> workers;
    std::array<size_t, UFBX_THREAD_GROUP_COUNT> pending{};
    bool stopping = false;
    std::atomic<uint64_t> dispatched{ 0 };
    std::atomic<uint64_t> completed{ 0 };
    size_t workerCount = 0;
    size_t workersCreated = 0;

    static bool initFn(void* user, ufbx_thread_pool_context, const ufbx_thread_pool_info* info) {
        UfbxThreadPool* self = static_cast<UfbxThreadPool*>(user);
        if (!self) return false;

        unsigned int hc = std::thread::hardware_concurrency();
        size_t wanted = hc > 1 ? (size_t)(hc - 1) : 1;
        wanted = std::min<size_t>(wanted, 16); // leave one logical CPU for the loader/UI
        if (info && info->max_concurrent_tasks > 0) {
            wanted = std::min<size_t>(wanted, info->max_concurrent_tasks);
        }
        wanted = std::max<size_t>(wanted, 1);

        try {
            self->workers.reserve(wanted);
            for (size_t i = 0; i < wanted; ++i) {
                self->workers.emplace_back([self]() { self->workerLoop(); });
            }
        }
        catch (...) {
            // Thread creation failure is not fatal: run_fn() has a synchronous fallback.
            {
                std::lock_guard<std::mutex> lock(self->mutex);
                self->stopping = true;
            }
            self->workCv.notify_all();
            for (std::thread& t : self->workers) if (t.joinable()) t.join();
            self->workers.clear();
            self->stopping = false;
        }
        self->workerCount = self->workers.size();
        self->workersCreated = self->workerCount;
        return true;
    }

    static void runFn(void* user, ufbx_thread_pool_context ctx,
        uint32_t group, uint32_t startIndex, uint32_t count) {
        UfbxThreadPool* self = static_cast<UfbxThreadPool*>(user);
        if (!self || group >= UFBX_THREAD_GROUP_COUNT || self->workers.empty()) {
            for (uint32_t i = 0; i < count; ++i) {
                ufbx_thread_pool_run_task(ctx, startIndex + i);
                if (self) {
                    self->dispatched.fetch_add(1, std::memory_order_relaxed);
                    self->completed.fetch_add(1, std::memory_order_relaxed);
                }
            }
            return;
        }

        uint32_t queued = 0;
        {
            std::lock_guard<std::mutex> lock(self->mutex);
            for (; queued < count; ++queued) {
                try {
                    self->queue.push_back(Task{ ctx, startIndex + queued, group });
                    ++self->pending[group];
                }
                catch (...) {
                    break;
                }
            }
        }
        if (queued > 0) {
            self->dispatched.fetch_add(queued, std::memory_order_relaxed);
            self->workCv.notify_all();
        }

        // If queue allocation fails, execute the remaining work on the caller.
        for (uint32_t i = queued; i < count; ++i) {
            ufbx_thread_pool_run_task(ctx, startIndex + i);
            self->dispatched.fetch_add(1, std::memory_order_relaxed);
            self->completed.fetch_add(1, std::memory_order_relaxed);
        }
    }

    static void waitFn(void* user, ufbx_thread_pool_context, uint32_t group, uint32_t) {
        UfbxThreadPool* self = static_cast<UfbxThreadPool*>(user);
        if (!self || group >= UFBX_THREAD_GROUP_COUNT) return;
        std::unique_lock<std::mutex> lock(self->mutex);
        self->doneCv.wait(lock, [self, group]() { return self->pending[group] == 0; });
    }

    static void freeFn(void* user, ufbx_thread_pool_context) {
        UfbxThreadPool* self = static_cast<UfbxThreadPool*>(user);
        if (!self) return;
        {
            std::lock_guard<std::mutex> lock(self->mutex);
            self->stopping = true;
        }
        self->workCv.notify_all();
        for (std::thread& t : self->workers) if (t.joinable()) t.join();
        self->workers.clear();
        self->workerCount = 0;
    }

    void workerLoop() {
        for (;;) {
            Task task{};
            {
                std::unique_lock<std::mutex> lock(mutex);
                workCv.wait(lock, [this]() { return stopping || !queue.empty(); });
                if (stopping && queue.empty()) return;
                task = queue.front();
                queue.pop_front();
            }

            ufbx_thread_pool_run_task(task.ctx, task.index);
            completed.fetch_add(1, std::memory_order_relaxed);

            {
                std::lock_guard<std::mutex> lock(mutex);
                if (pending[task.group] > 0) --pending[task.group];
                if (pending[task.group] == 0) doneCv.notify_all();
            }
        }
    }
};

#ifndef GL_ARRAY_BUFFER
#define GL_ARRAY_BUFFER 0x8892
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#define GL_STATIC_DRAW 0x88E4
#endif

typedef void (APIENTRY* PFNGLGENBUFFERSPROC)(GLsizei, GLuint*);
typedef void (APIENTRY* PFNGLDELETEBUFFERSPROC)(GLsizei, const GLuint*);
typedef void (APIENTRY* PFNGLBINDBUFFERPROC)(GLenum, GLuint);
typedef void (APIENTRY* PFNGLBUFFERDATAPROC)(GLenum, ptrdiff_t, const void*, GLenum);

static PFNGLGENBUFFERSPROC pglGenBuffers = nullptr;
static PFNGLDELETEBUFFERSPROC pglDeleteBuffers = nullptr;
static PFNGLBINDBUFFERPROC pglBindBuffer = nullptr;
static PFNGLBUFFERDATAPROC pglBufferData = nullptr;
static bool hasVBO = false;

// GPU skinning requires an OpenGL 3.3 compatibility context. The legacy
// fixed-function renderer remains available as a fallback.
static const size_t MAX_GPU_BONES = 256;
static const size_t GPU_BONE_ROWS = MAX_GPU_BONES * 3;
static const GLenum GL_UNIFORM_BUFFER_ = 0x8A11;
static const GLenum GL_DYNAMIC_DRAW_ = 0x88E8;
static const GLenum GL_MAX_UNIFORM_BLOCK_SIZE_ = 0x8A30;
static const GLuint GL_INVALID_INDEX_ = 0xFFFFFFFFu;

#ifndef GL_VERTEX_SHADER
#define GL_VERTEX_SHADER 0x8B31
#define GL_FRAGMENT_SHADER 0x8B30
#define GL_COMPILE_STATUS 0x8B81
#define GL_LINK_STATUS 0x8B82
#define GL_INFO_LOG_LENGTH 0x8B84
#define GL_UNIFORM_BUFFER 0x8A11
#define GL_DYNAMIC_DRAW 0x88E8
#endif

using GLchar = char;
using GLintptrLocal = ptrdiff_t;
using GLsizeiptrLocal = ptrdiff_t;

typedef void (APIENTRY* PFNGLBUFFERSUBDATAPROC)(GLenum, GLintptrLocal, GLsizeiptrLocal, const void*);
typedef void (APIENTRY* PFNGLBINDBUFFERBASEPROC)(GLenum, GLuint, GLuint);
typedef GLuint(APIENTRY* PFNGLCREATESHADERPROC)(GLenum);
typedef void (APIENTRY* PFNGLSHADERSOURCEPROC)(GLuint, GLsizei, const GLchar* const*, const GLint*);
typedef void (APIENTRY* PFNGLCOMPILESHADERPROC)(GLuint);
typedef void (APIENTRY* PFNGLGETSHADERIVPROC)(GLuint, GLenum, GLint*);
typedef void (APIENTRY* PFNGLGETSHADERINFOLOGPROC)(GLuint, GLsizei, GLsizei*, GLchar*);
typedef void (APIENTRY* PFNGLDELETESHADERPROC)(GLuint);
typedef GLuint(APIENTRY* PFNGLCREATEPROGRAMPROC)(void);
typedef void (APIENTRY* PFNGLATTACHSHADERPROC)(GLuint, GLuint);
typedef void (APIENTRY* PFNGLBINDATTRIBLOCATIONPROC)(GLuint, GLuint, const GLchar*);
typedef void (APIENTRY* PFNGLLINKPROGRAMPROC)(GLuint);
typedef void (APIENTRY* PFNGLGETPROGRAMIVPROC)(GLuint, GLenum, GLint*);
typedef void (APIENTRY* PFNGLGETPROGRAMINFOLOGPROC)(GLuint, GLsizei, GLsizei*, GLchar*);
typedef void (APIENTRY* PFNGLDELETEPROGRAMPROC)(GLuint);
typedef void (APIENTRY* PFNGLUSEPROGRAMPROC)(GLuint);
typedef GLint(APIENTRY* PFNGLGETUNIFORMLOCATIONPROC)(GLuint, const GLchar*);
typedef void (APIENTRY* PFNGLUNIFORMMATRIX4FVPROC)(GLint, GLsizei, GLboolean, const GLfloat*);
typedef void (APIENTRY* PFNGLUNIFORMMATRIX3FVPROC)(GLint, GLsizei, GLboolean, const GLfloat*);
typedef GLuint(APIENTRY* PFNGLGETUNIFORMBLOCKINDEXPROC)(GLuint, const GLchar*);
typedef void (APIENTRY* PFNGLUNIFORMBLOCKBINDINGPROC)(GLuint, GLuint, GLuint);
typedef void (APIENTRY* PFNGLENABLEVERTEXATTRIBARRAYPROC)(GLuint);
typedef void (APIENTRY* PFNGLDISABLEVERTEXATTRIBARRAYPROC)(GLuint);
typedef void (APIENTRY* PFNGLVERTEXATTRIBPOINTERPROC)(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*);

static PFNGLBUFFERSUBDATAPROC pglBufferSubData = nullptr;
static PFNGLBINDBUFFERBASEPROC pglBindBufferBase = nullptr;
static PFNGLCREATESHADERPROC pglCreateShader = nullptr;
static PFNGLSHADERSOURCEPROC pglShaderSource = nullptr;
static PFNGLCOMPILESHADERPROC pglCompileShader = nullptr;
static PFNGLGETSHADERIVPROC pglGetShaderiv = nullptr;
static PFNGLGETSHADERINFOLOGPROC pglGetShaderInfoLog = nullptr;
static PFNGLDELETESHADERPROC pglDeleteShader = nullptr;
static PFNGLCREATEPROGRAMPROC pglCreateProgram = nullptr;
static PFNGLATTACHSHADERPROC pglAttachShader = nullptr;
static PFNGLBINDATTRIBLOCATIONPROC pglBindAttribLocation = nullptr;
static PFNGLLINKPROGRAMPROC pglLinkProgram = nullptr;
static PFNGLGETPROGRAMIVPROC pglGetProgramiv = nullptr;
static PFNGLGETPROGRAMINFOLOGPROC pglGetProgramInfoLog = nullptr;
static PFNGLDELETEPROGRAMPROC pglDeleteProgram = nullptr;
static PFNGLUSEPROGRAMPROC pglUseProgram = nullptr;
static PFNGLGETUNIFORMLOCATIONPROC pglGetUniformLocation = nullptr;
static PFNGLUNIFORMMATRIX4FVPROC pglUniformMatrix4fv = nullptr;
static PFNGLUNIFORMMATRIX3FVPROC pglUniformMatrix3fv = nullptr;
static PFNGLGETUNIFORMBLOCKINDEXPROC pglGetUniformBlockIndex = nullptr;
static PFNGLUNIFORMBLOCKBINDINGPROC pglUniformBlockBinding = nullptr;
static PFNGLENABLEVERTEXATTRIBARRAYPROC pglEnableVertexAttribArray = nullptr;
static PFNGLDISABLEVERTEXATTRIBARRAYPROC pglDisableVertexAttribArray = nullptr;
static PFNGLVERTEXATTRIBPOINTERPROC pglVertexAttribPointer = nullptr;

static GLuint gSkinProgram = 0;
static GLuint gSkinUbo = 0;
static GLint gSkinMvpLoc = -1;
static GLint gSkinNormalLoc = -1;
static GLint gSkinTextureLoc = -1, gSkinTexturedLoc = -1, gSkinWireframeLoc = -1;
static void (APIENTRY* skinUniform1i)(GLint, GLint) = nullptr;
static bool gGpuSkinReady = false;
static float gGpuBoneRows[GPU_BONE_ROWS * 4] = {};

static void initGL() {
    pglGenBuffers = (PFNGLGENBUFFERSPROC)glfwGetProcAddress("glGenBuffers");
    pglDeleteBuffers = (PFNGLDELETEBUFFERSPROC)glfwGetProcAddress("glDeleteBuffers");
    pglBindBuffer = (PFNGLBINDBUFFERPROC)glfwGetProcAddress("glBindBuffer");
    pglBufferData = (PFNGLBUFFERDATAPROC)glfwGetProcAddress("glBufferData");
    hasVBO = pglGenBuffers && pglDeleteBuffers && pglBindBuffer && pglBufferData;
}

static void loadGpuSkinFunctions() {
#define LOAD_GL_PROC(var, apiName) var = (decltype(var))glfwGetProcAddress(apiName)
    LOAD_GL_PROC(pglBufferSubData, "glBufferSubData");
    LOAD_GL_PROC(pglBindBufferBase, "glBindBufferBase");
    LOAD_GL_PROC(pglCreateShader, "glCreateShader");
    LOAD_GL_PROC(pglShaderSource, "glShaderSource");
    LOAD_GL_PROC(pglCompileShader, "glCompileShader");
    LOAD_GL_PROC(pglGetShaderiv, "glGetShaderiv");
    LOAD_GL_PROC(pglGetShaderInfoLog, "glGetShaderInfoLog");
    LOAD_GL_PROC(pglDeleteShader, "glDeleteShader");
    LOAD_GL_PROC(pglCreateProgram, "glCreateProgram");
    LOAD_GL_PROC(pglAttachShader, "glAttachShader");
    LOAD_GL_PROC(pglBindAttribLocation, "glBindAttribLocation");
    LOAD_GL_PROC(pglLinkProgram, "glLinkProgram");
    LOAD_GL_PROC(pglGetProgramiv, "glGetProgramiv");
    LOAD_GL_PROC(pglGetProgramInfoLog, "glGetProgramInfoLog");
    LOAD_GL_PROC(pglDeleteProgram, "glDeleteProgram");
    LOAD_GL_PROC(pglUseProgram, "glUseProgram");
    LOAD_GL_PROC(pglGetUniformLocation, "glGetUniformLocation");
    LOAD_GL_PROC(pglUniformMatrix4fv, "glUniformMatrix4fv");
    LOAD_GL_PROC(pglUniformMatrix3fv, "glUniformMatrix3fv");
    LOAD_GL_PROC(pglGetUniformBlockIndex, "glGetUniformBlockIndex");
    LOAD_GL_PROC(pglUniformBlockBinding, "glUniformBlockBinding");
    LOAD_GL_PROC(pglEnableVertexAttribArray, "glEnableVertexAttribArray");
    LOAD_GL_PROC(pglDisableVertexAttribArray, "glDisableVertexAttribArray");
    LOAD_GL_PROC(pglVertexAttribPointer, "glVertexAttribPointer");
#undef LOAD_GL_PROC
}

static GLuint compileSkinShader(GLenum type, const char* source) {
    GLuint sh = pglCreateShader(type);
    if (!sh) return 0;
    pglShaderSource(sh, 1, &source, nullptr);
    pglCompileShader(sh);
    GLint ok = 0;
    pglGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        GLint n = 0;
        pglGetShaderiv(sh, GL_INFO_LOG_LENGTH, &n);
        std::vector<char> log((size_t)std::max(n, 1), 0);
        pglGetShaderInfoLog(sh, (GLsizei)log.size(), nullptr, log.data());
        OutputDebugStringA((std::string("[OnePeek3D] Skin shader compile failed: ") + log.data() + "\n").c_str());
        pglDeleteShader(sh);
        return 0;
    }
    return sh;
}

static void initGpuSkinning() {
    if (!hasVBO) return;
    loadGpuSkinFunctions();
    skinUniform1i = (decltype(skinUniform1i))glfwGetProcAddress("glUniform1i");
    if (!pglBufferSubData || !pglBindBufferBase || !pglCreateShader ||
        !pglShaderSource || !pglCompileShader || !pglGetShaderiv ||
        !pglGetShaderInfoLog || !pglDeleteShader || !pglCreateProgram ||
        !pglAttachShader || !pglBindAttribLocation || !pglLinkProgram ||
        !pglGetProgramiv || !pglGetProgramInfoLog || !pglDeleteProgram ||
        !pglUseProgram || !pglGetUniformLocation || !pglUniformMatrix4fv ||
        !pglUniformMatrix3fv || !pglGetUniformBlockIndex || !pglUniformBlockBinding ||
        !pglEnableVertexAttribArray || !pglDisableVertexAttribArray || !pglVertexAttribPointer) {
        OutputDebugStringA("[OnePeek3D] GPU skinning unavailable: missing OpenGL 3.x entry points. CPU fallback enabled.\n");
        return;
    }

    GLint maxBlock = 0;
    glGetIntegerv(GL_MAX_UNIFORM_BLOCK_SIZE_, &maxBlock);
    const GLint requiredBytes = (GLint)(GPU_BONE_ROWS * 4 * sizeof(float));
    if (maxBlock < requiredBytes) {
        OutputDebugStringA("[OnePeek3D] GPU skinning unavailable: uniform block too small. CPU fallback enabled.\n");
        return;
    }

    const char* vs = R"GLSL(#version 330 compatibility
in vec3 aPosition;
in vec3 aNormal;
in vec4 aColor;
in vec4 aBoneIds;
in vec4 aWeights;
in vec2 aUV;
layout(std140) uniform BoneBlock { vec4 uBoneRows[768]; };
uniform mat4 uMvp;
uniform mat3 uNormalMatrix;
out vec3 vNormal;
out vec4 vColor;
out vec2 vUV;
void main() {
    vec3 skinnedP = vec3(0.0);
    vec3 skinnedN = vec3(0.0);
    for (int i = 0; i < 4; ++i) {
        float w = aWeights[i];
        if (w > 0.000001) {
            int bi = clamp(int(aBoneIds[i] + 0.5), 0, 255);
            int base = bi * 3;
            vec4 r0 = uBoneRows[base + 0];
            vec4 r1 = uBoneRows[base + 1];
            vec4 r2 = uBoneRows[base + 2];
            vec4 p = vec4(aPosition, 1.0);
            skinnedP += vec3(dot(r0, p), dot(r1, p), dot(r2, p)) * w;
            skinnedN += vec3(dot(r0.xyz, aNormal), dot(r1.xyz, aNormal), dot(r2.xyz, aNormal)) * w;
        }
    }
    gl_Position = uMvp * vec4(skinnedP, 1.0);
    vNormal = normalize(uNormalMatrix * skinnedN);
    vColor = aColor;
    vUV = aUV;
}
)GLSL";
    const char* fs = R"GLSL(#version 330 compatibility
in vec3 vNormal;
in vec4 vColor;
in vec2 vUV;
uniform sampler2D uTexture;
uniform int uTextured;
uniform int uWireframe;
out vec4 fragColor;
void main() {
    if (uWireframe != 0) {
        fragColor = vec4(0.086, 0.098, 0.125, 1.0);
        return;
    }
    vec3 n = normalize(vNormal);
    float ndl = abs(dot(n, normalize(vec3(0.4, 0.7, 1.0))));
    float lighting = clamp(0.30 + 0.85 * ndl, 0.0, 1.0);
    vec4 color = uTextured != 0 ? texture(uTexture, vUV) : vColor;
    fragColor = vec4(color.rgb * lighting, color.a);
}
)GLSL";

    GLuint vsh = compileSkinShader(GL_VERTEX_SHADER, vs);
    GLuint fsh = compileSkinShader(GL_FRAGMENT_SHADER, fs);
    if (!vsh || !fsh) {
        if (vsh) pglDeleteShader(vsh);
        if (fsh) pglDeleteShader(fsh);
        return;
    }
    GLuint prog = pglCreateProgram();
    pglAttachShader(prog, vsh);
    pglAttachShader(prog, fsh);
    pglBindAttribLocation(prog, 0, "aPosition");
    pglBindAttribLocation(prog, 1, "aNormal");
    pglBindAttribLocation(prog, 2, "aColor");
    pglBindAttribLocation(prog, 3, "aBoneIds");
    pglBindAttribLocation(prog, 4, "aWeights");
    pglBindAttribLocation(prog, 5, "aUV");
    pglLinkProgram(prog);
    GLint linked = 0;
    pglGetProgramiv(prog, GL_LINK_STATUS, &linked);
    pglDeleteShader(vsh);
    pglDeleteShader(fsh);
    if (!linked) {
        GLint n = 0;
        pglGetProgramiv(prog, GL_INFO_LOG_LENGTH, &n);
        std::vector<char> log((size_t)std::max(n, 1), 0);
        pglGetProgramInfoLog(prog, (GLsizei)log.size(), nullptr, log.data());
        OutputDebugStringA((std::string("[OnePeek3D] Skin shader link failed: ") + log.data() + "\n").c_str());
        pglDeleteProgram(prog);
        return;
    }

    GLuint block = pglGetUniformBlockIndex(prog, "BoneBlock");
    if (block == GL_INVALID_INDEX_) {
        pglDeleteProgram(prog);
        OutputDebugStringA("[OnePeek3D] GPU skinning unavailable: BoneBlock not found.\n");
        return;
    }
    pglUniformBlockBinding(prog, block, 0);
    gSkinMvpLoc = pglGetUniformLocation(prog, "uMvp");
    gSkinNormalLoc = pglGetUniformLocation(prog, "uNormalMatrix");
    gSkinTextureLoc = pglGetUniformLocation(prog, "uTexture");
    gSkinTexturedLoc = pglGetUniformLocation(prog, "uTextured");
    gSkinWireframeLoc = pglGetUniformLocation(prog, "uWireframe");
    if (gSkinMvpLoc < 0 || gSkinNormalLoc < 0) {
        pglDeleteProgram(prog);
        return;
    }

    pglGenBuffers(1, &gSkinUbo);
    pglBindBuffer(GL_UNIFORM_BUFFER_, gSkinUbo);
    pglBufferData(GL_UNIFORM_BUFFER_, requiredBytes, nullptr, GL_DYNAMIC_DRAW_);
    pglBindBuffer(GL_UNIFORM_BUFFER_, 0);
    gSkinProgram = prog;
    gGpuSkinReady = true;
    OutputDebugStringA("[OnePeek3D] GPU skinning enabled (256 bones per mesh).\n");
}

static void shutdownGpuSkinning() {
    if (gSkinProgram && pglDeleteProgram) pglDeleteProgram(gSkinProgram);
    if (gSkinUbo && pglDeleteBuffers) pglDeleteBuffers(1, &gSkinUbo);
    gSkinProgram = 0;
    gSkinUbo = 0;
    gGpuSkinReady = false;
}

static void ident(float* m) { for (int i = 0; i < 16; i++) m[i] = (i % 5 == 0) ? 1.f : 0.f; }

struct Mesh {
    std::vector<Vtx> v;
    std::vector<uint32_t> idx;
    std::vector<std::array<float, 2>> uv;
    std::vector<uint32_t> fbxTriCorners; // retained only for polygon FBX meshes with UVs until UVs materialize
    GLuint uvVbo = 0;
    GLuint tex = 0;
    std::string matName;
    bool hasUV = false, projectUV = false;
    int nodeId = -1;
    float nodeM[16];
    float lo[3] = { 0, 0, 0 }, hi[3] = { 0, 0, 0 };
    bool hasBounds = false;
    bool skinned = false;
    bool gpuSkinned = false;
    bool nonIndexed = false; // FBX fast path: one output vertex per triangle corner
    std::vector<Inf> inf;
    std::vector<int> boneNode;
    std::vector<ufbx_matrix> g2b;
    std::vector<float> boneM;   // (bones+1) * 12 floats (3 cols + translation)
    std::vector<Vtx> out;       // skinned output (world space)
    GLuint list = 0;
    GLuint vbo = 0, ibo = 0, skinVbo = 0;
    GLuint ubo = 0;                 // per-mesh bone matrices (GPU skinning)
    std::vector<float> uboShadow;   // what is currently stored in ubo; upload only when boneM differs
    size_t idxCount = 0;  // number of indices for indexed meshes
    size_t drawCount = 0; // vertices for non-indexed meshes, otherwise indices
    Mesh() { ident(nodeM); }
};

struct Anim {
    std::string name;
    double t0 = 0, t1 = 0;
    const ufbx_anim* anim = nullptr;
    int frames = 1;
};

struct Cam {
    float yaw = 35.f, pitch = 25.f, dist = 5.f, px = 0.f, py = 0.f;
    bool ortho = false;
};

struct State {
    GLFWwindow* win = nullptr;
    Cam cam, prevCam, defCam;
    int lastNum = -1;
    std::vector<Mesh> meshes;
    ufbx_scene* scene = nullptr;
    std::vector<int> boneNode;                    // node ids of bones
    std::vector<float> bonePos;                   // xyz per bone
    std::vector<std::pair<int, int>> boneSeg;     // bone index pairs
    std::vector<Anim> anims;
    int curAnim = -1;
    bool playing = false, timelineVisible = false, scrubbing = false, resumeAfterScrub = false;
    bool bottomPivot = true;
    bool optAutoTexture = false, optShowArmature = true, optBottomCenter = true, optSaveWinSize = false;
    int savedWinW = 1024, savedWinH = 768;
    bool showOptions = false;
    float bottom[3] = {}, pivot[3] = {}, boundsMin[3] = {}, boundsMax[3] = {};
    GLuint manualTexture = 0;
    std::vector<GLuint> autoTextures;
    std::string textureName;
    std::string modelPath, modelExt, objMtllib;
    std::vector<std::string> modelTexHints;
    std::vector<uint8_t> embeddedTexData;
    std::string embeddedTexName;
    bool isGltf = false;
    double animTime = 0, lastT = 0, fps = 30, animSpeed = 1.0;
    int lastFrame = -1;
    bool showArm = true, showEdges = false, showHelp = false, listOpen = false, dirty = true;
    int infoMode = 0; // 0: hidden, 1: k/m compact, 2: full numbers
    bool fontInitDone = false;
    bool rotating = false, panning = false;
    double lx = 0, ly = 0, mx = 0, my = 0;
    int listScroll = 0;
    std::string fileName, status;
    double statusUntil = 0.0;
    size_t tris = 0, verts = 0;
    float S = 1.5f;
};
static State G;

// ------------------------------------------------------------------ utils
static FILE* openRB(const std::string& u8) {
#ifdef _WIN32
    wchar_t wp[2048];
    int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, u8.c_str(), -1, wp, 2048);
    if (n <= 0) n = MultiByteToWideChar(CP_ACP, 0, u8.c_str(), -1, wp, 2048);
    if (n <= 0) return nullptr;
    return _wfopen(wp, L"rb");
#else
    return fopen(u8.c_str(), "rb");
#endif
}

// reads whole file into an uninitialized buffer; appends one trailing '\0' (not counted in size-1)
static bool readFile(const std::string& path, RawBuffer& out) {
    FILE* f = openRB(path);
    if (!f) return false;
#ifdef _WIN32
    if (_fseeki64(f, 0, SEEK_END) != 0) { fclose(f); return false; }
    auto sz = _ftelli64(f);
    _fseeki64(f, 0, SEEK_SET);
#else
    fseek(f, 0, SEEK_END); auto sz = ftell(f); fseek(f, 0, SEEK_SET);
#endif
    if (sz < 0 || uint64_t(sz) >= SIZE_MAX) { fclose(f); return false; }
    if (!out.alloc((size_t)sz + 1)) { fclose(f); return false; }
    size_t rd = sz ? fread(out.data(), 1, (size_t)sz, f) : 0;
    fclose(f);
    out[(size_t)sz] = 0;
    return rd == (size_t)sz;
}

static std::string ascii(const char* s) {
    std::string o;
    for (const unsigned char* p = (const unsigned char*)s; *p; ++p) {
        if (*p >= 32 && *p < 127) o += (char)*p;
        else if (*p >= 0xC0) o += '?';   // one '?' per multibyte char
    }
    return o;
}

static void toGL(const ufbx_matrix& m, float* o) {
    for (int c = 0; c < 4; c++) {
        o[c * 4 + 0] = (float)m.cols[c].x;
        o[c * 4 + 1] = (float)m.cols[c].y;
        o[c * 4 + 2] = (float)m.cols[c].z;
        o[c * 4 + 3] = (c == 3) ? 1.f : 0.f;
    }
}
static void toM12(const ufbx_matrix& m, float* o) {
    for (int c = 0; c < 4; c++) {
        o[c * 3 + 0] = (float)m.cols[c].x;
        o[c * 3 + 1] = (float)m.cols[c].y;
        o[c * 3 + 2] = (float)m.cols[c].z;
    }
}

// ------------------------------------------------------------------ skinning / pose
static void skinMesh(Mesh& m) {
    const size_t n = m.v.size();
    const float* B = m.boneM.data();
    for (size_t i = 0; i < n; i++) {
        const Vtx& s = m.v[i];
        const Inf& f = m.inf[i];
        Vtx& d = m.out[i];
        float px = 0, py = 0, pz = 0, nx = 0, ny = 0, nz = 0;
        for (int k = 0; k < 4; k++) {
            float w = f.w[k];
            if (w <= 0.f) break;
            const float* M = B + (size_t)f.b[k] * 12;
            px += w * (M[0] * s.p[0] + M[3] * s.p[1] + M[6] * s.p[2] + M[9]);
            py += w * (M[1] * s.p[0] + M[4] * s.p[1] + M[7] * s.p[2] + M[10]);
            pz += w * (M[2] * s.p[0] + M[5] * s.p[1] + M[8] * s.p[2] + M[11]);
            nx += w * (M[0] * s.n[0] + M[3] * s.n[1] + M[6] * s.n[2]);
            ny += w * (M[1] * s.n[0] + M[4] * s.n[1] + M[7] * s.n[2]);
            nz += w * (M[2] * s.n[0] + M[5] * s.n[1] + M[8] * s.n[2]);
        }
        d.p[0] = px; d.p[1] = py; d.p[2] = pz;
        packNormal(nx, ny, nz, d.n);
    }
}

// copies pose data out of an (evaluated) scene; scene can be freed afterwards
static void applyPose(const ufbx_scene* s) {
    for (auto& m : G.meshes) {
        if (m.nodeId < 0) continue;
        const ufbx_node* nd = s->nodes.data[m.nodeId];
        if (m.skinned) {
            size_t nb = m.boneNode.size();
            for (size_t i = 0; i < nb; i++) {
                float* o = &m.boneM[i * 12];
                if (m.boneNode[i] < 0) {
                    ufbx_matrix I = {};
                    I.cols[0].x = 1; I.cols[1].y = 1; I.cols[2].z = 1;
                    toM12(I, o);
                }
                else {
                    ufbx_matrix w = ufbx_matrix_mul(&s->nodes.data[m.boneNode[i]]->node_to_world, &m.g2b[i]);
                    toM12(w, o);
                }
            }
            toM12(nd->geometry_to_world, &m.boneM[nb * 12]);
            toGL(nd->geometry_to_world, m.nodeM);
            if (!m.gpuSkinned) skinMesh(m);
        }
        else {
            toGL(nd->geometry_to_world, m.nodeM);
        }
    }
    for (size_t i = 0; i < G.boneNode.size(); i++) {
        const ufbx_vec3& t = s->nodes.data[G.boneNode[i]]->node_to_world.cols[3];
        G.bonePos[i * 3 + 0] = (float)t.x;
        G.bonePos[i * 3 + 1] = (float)t.y;
        G.bonePos[i * 3 + 2] = (float)t.z;
    }
}

// ---- Pose cache. Evaluating a pose (ufbx_evaluate_scene / glTF sampling) is the main CPU cost of playback.
// Every evaluated frame is stored once and replayed from memory afterwards (loops, scrubbing, replays).
static std::vector<std::vector<std::vector<float>>> gPoseCache;   // [clip][frame] -> flattened pose
static size_t gPoseCacheBytes = 0;
static const size_t POSE_CACHE_LIMIT = 128u * 1024u * 1024u;
static const int POSE_CACHE_MAX_FRAMES = 200000;

static size_t poseFloatCount() {
    size_t n = G.bonePos.size();
    for (const auto& m : G.meshes) {
        if (m.nodeId < 0) continue;
        n += 16;
        if (m.skinned) n += m.boneM.size();
    }
    return n;
}
static void savePose(std::vector<float>& out) {
    out.resize(poseFloatCount());
    if (out.empty()) return;
    float* p = out.data();
    for (const auto& m : G.meshes) {
        if (m.nodeId < 0) continue;
        std::memcpy(p, m.nodeM, 16 * sizeof(float)); p += 16;
        if (m.skinned && !m.boneM.empty()) { std::memcpy(p, m.boneM.data(), m.boneM.size() * sizeof(float)); p += m.boneM.size(); }
    }
    if (!G.bonePos.empty()) std::memcpy(p, G.bonePos.data(), G.bonePos.size() * sizeof(float));
}
static void restorePose(const std::vector<float>& in) {
    if (in.empty()) return;
    const float* p = in.data();
    for (auto& m : G.meshes) {
        if (m.nodeId < 0) continue;
        std::memcpy(m.nodeM, p, 16 * sizeof(float)); p += 16;
        if (m.skinned) {
            if (!m.boneM.empty()) { std::memcpy(m.boneM.data(), p, m.boneM.size() * sizeof(float)); p += m.boneM.size(); }
            if (!m.gpuSkinned) skinMesh(m);
        }
    }
    if (!G.bonePos.empty()) std::memcpy(G.bonePos.data(), p, G.bonePos.size() * sizeof(float));
}
static void clearPoseCache() { gPoseCache.clear(); gPoseCacheBytes = 0; }

namespace gltf_fast { static void evaluate(int clip, double time); }
static void updateAnim() {
    if (G.curAnim < 0 || (!G.scene && !G.isGltf)) return;
    const Anim& a = G.anims[G.curAnim];
    int frame = (int)std::floor(std::fmod(std::max(0.0, G.animTime), double(a.frames) / G.fps) * G.fps + 1e-6);
    frame = std::clamp(frame, 0, a.frames - 1);
    if (frame < 0) frame = 0;
    if (frame == G.lastFrame) return;
    G.lastFrame = frame;

    // replay from the pose cache when this frame was evaluated before
    std::vector<float>* slot = nullptr;
    if (a.frames > 0 && a.frames <= POSE_CACHE_MAX_FRAMES) {
        if (gPoseCache.size() != G.anims.size()) { gPoseCache.assign(G.anims.size(), std::vector<std::vector<float>>()); gPoseCacheBytes = 0; }
        auto& clip = gPoseCache[(size_t)G.curAnim];
        if (clip.size() != (size_t)a.frames) clip.assign((size_t)a.frames, std::vector<float>());
        slot = &clip[(size_t)frame];
        if (!slot->empty() && slot->size() == poseFloatCount()) {
            restorePose(*slot);
            G.dirty = true;
            return;
        }
    }

    double t = std::min(a.t1, a.t0 + frame / G.fps);
    bool evaluated = false;
    if (G.isGltf) { gltf_fast::evaluate(G.curAnim, t); evaluated = true; }
    else {
        ufbx_scene* es = ufbx_evaluate_scene(G.scene, a.anim, t, nullptr, nullptr);
        if (es) { applyPose(es); ufbx_free_scene(es); evaluated = true; }
    }
    if (evaluated && slot) {
        const size_t bytes = poseFloatCount() * sizeof(float);
        if (gPoseCacheBytes + bytes <= POSE_CACHE_LIMIT) { savePose(*slot); gPoseCacheBytes += bytes; }
    }
    G.dirty = true;
}

static void setAnim(int i) {
    if (i < 0 || i >= (int)G.anims.size()) return;
    G.curAnim = i;
    G.animTime = 0;
    G.lastFrame = -1;
    G.lastT = glfwGetTime();
    G.dirty = true;
    if (G.timelineVisible) updateAnim();
}

// ------------------------------------------------------------------ drawing helpers
static void drawVerts(const Vtx* v, const uint32_t* idx, size_t indexCount,
    bool nonIndexed = false, size_t vertexCount = 0, const float* uv = nullptr, bool textured = false) {
    if (!v) return;
    const size_t count = nonIndexed ? vertexCount : indexCount;
    if (count == 0 || count > (size_t)INT32_MAX) return;
    glEnableClientState(GL_VERTEX_ARRAY);
    glEnableClientState(GL_NORMAL_ARRAY);
    if (textured) { glDisableClientState(GL_COLOR_ARRAY); glColor4ub(255, 255, 255, 255); }
    else glEnableClientState(GL_COLOR_ARRAY);
    if (uv) { glEnableClientState(GL_TEXTURE_COORD_ARRAY); glTexCoordPointer(2, GL_FLOAT, 0, uv); }
    glVertexPointer(3, GL_FLOAT, sizeof(Vtx), v->p);
    glNormalPointer(GL_BYTE, sizeof(Vtx), v->n);
    glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(Vtx), v->c);
    if (nonIndexed) glDrawArrays(GL_TRIANGLES, 0, (GLsizei)count);
    else if (idx) glDrawElements(GL_TRIANGLES, (GLsizei)count, GL_UNSIGNED_INT, idx);
    if (uv) glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    glDisableClientState(GL_COLOR_ARRAY);
    glDisableClientState(GL_NORMAL_ARRAY);
    glDisableClientState(GL_VERTEX_ARRAY);
}

static void rectFill(float x, float y, float w, float h, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    glColor4ub(r, g, b, a);
    glBegin(GL_QUADS);
    glVertex2f(x, y); glVertex2f(x + w, y); glVertex2f(x + w, y + h); glVertex2f(x, y + h);
    glEnd();
}

#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif

static uint32_t nextUTF8(const char*& p) {
    const unsigned char* s = (const unsigned char*)p;
    if (!*s) return 0;
    uint32_t cp = *s;
    if (cp < 0x80) { p += 1; return cp; }
    if ((cp & 0xE0) == 0xC0 && (s[1] & 0xC0) == 0x80) {
        p += 2; return ((cp & 0x1F) << 6) | (s[1] & 0x3F);
    }
    if ((cp & 0xF0) == 0xE0 && (s[1] & 0xC0) == 0x80 && (s[2] & 0xC0) == 0x80) {
        p += 3; return ((cp & 0x0F) << 12) | ((s[1] & 0x3F) << 6) | (s[2] & 0x3F);
    }
    if ((cp & 0xF8) == 0xF0 && (s[1] & 0xC0) == 0x80 && (s[2] & 0xC0) == 0x80 && (s[3] & 0xC0) == 0x80) {
        p += 4; return ((cp & 0x07) << 18) | ((s[1] & 0x3F) << 12) | ((s[2] & 0x3F) << 6) | (s[3] & 0x3F);
    }
    p += 1;
    return '?';
}

struct Glyph {
    float u0 = 0, v0 = 0, u1 = 0, v1 = 0;
    float xoff = 0, yoff = 0, w = 0, h = 0, xadv = 0;
};

struct FontAtlas {
    GLuint tex = 0;
    int texW = 1024, texH = 1024;
    int penX = 1, penY = 1, rowH = 0;
    int pxHeight = 32, ascent = 26;
    bool ready = false;
    std::unordered_map<uint32_t, Glyph> glyphs;
#ifdef _WIN32
    HDC hdc = nullptr;
    HFONT hfont = nullptr;
    HGDIOBJ oldFont = nullptr;
    std::wstring addedFontPath;
#endif
};
static FontAtlas F;

static void resetAtlasTexture() {
    F.glyphs.clear();
    F.penX = 1; F.penY = 1; F.rowH = 0;
    std::vector<uint8_t> zeros((size_t)F.texW * F.texH * 4, 0);
    glBindTexture(GL_TEXTURE_2D, F.tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, F.texW, F.texH, 0, GL_RGBA, GL_UNSIGNED_BYTE, zeros.data());
}

static void initFont() {
    if (F.ready) return;
#ifdef _WIN32
    F.hdc = CreateCompatibleDC(nullptr);
    if (!F.hdc) return;

    wchar_t winDir[MAX_PATH] = {};
    UINT wn = GetWindowsDirectoryW(winDir, MAX_PATH);
    std::wstring malgunPath = (wn > 0 && wn < MAX_PATH) ? (std::wstring(winDir) + L"\\Fonts\\malgun.ttf") : L"";
    if (!malgunPath.empty() && GetFileAttributesW(malgunPath.c_str()) != INVALID_FILE_ATTRIBUTES) {
        if (AddFontResourceExW(malgunPath.c_str(), FR_PRIVATE, 0) > 0) F.addedFontPath = malgunPath;
        F.hfont = CreateFontW(-F.pxHeight, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
            DEFAULT_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
            ANTIALIASED_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Malgun Gothic");
    }
    if (!F.hfont) {
        NONCLIENTMETRICSW ncm = {};
        ncm.cbSize = sizeof(ncm);
        if (SystemParametersInfoW(SPI_GETNONCLIENTMETRICS, sizeof(ncm), &ncm, 0)) {
            ncm.lfMessageFont.lfHeight = -F.pxHeight;
            ncm.lfMessageFont.lfWidth = 0;
            ncm.lfMessageFont.lfQuality = ANTIALIASED_QUALITY;
            F.hfont = CreateFontIndirectW(&ncm.lfMessageFont);
        }
    }
    if (!F.hfont) {
        F.hfont = (HFONT)GetStockObject(DEFAULT_GUI_FONT);
    }
    if (!F.hfont) { DeleteDC(F.hdc); F.hdc = nullptr; return; }

    F.oldFont = SelectObject(F.hdc, F.hfont);
    TEXTMETRICW tm = {};
    if (GetTextMetricsW(F.hdc, &tm) && tm.tmHeight > 0) {
        F.pxHeight = tm.tmHeight;
        F.ascent = tm.tmAscent;
    }

    glGenTextures(1, &F.tex);
    glBindTexture(GL_TEXTURE_2D, F.tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    resetAtlasTexture();
    F.ready = true;
#endif
}

static void clearFont() {
#ifdef _WIN32
    if (F.tex) { glDeleteTextures(1, &F.tex); F.tex = 0; }
    if (F.hdc) {
        if (F.oldFont) SelectObject(F.hdc, F.oldFont);
        DeleteDC(F.hdc);
        F.hdc = nullptr;
    }
    if (F.hfont) { DeleteObject(F.hfont); F.hfont = nullptr; }
    if (!F.addedFontPath.empty()) {
        RemoveFontResourceExW(F.addedFontPath.c_str(), FR_PRIVATE, 0);
        F.addedFontPath.clear();
    }
    F.glyphs.clear();
    F.ready = false;
#endif
}

static const Glyph* getGlyph(uint32_t cp) {
    if (!F.ready) return nullptr;
    auto it = F.glyphs.find(cp);
    if (it != F.glyphs.end()) return &it->second;

    Glyph g;
#ifdef _WIN32
    GLYPHMETRICS gm = {};
    MAT2 mat = { { 0, 1 },{ 0, 0 },{ 0, 0 },{ 0, 1 } };
    UINT ucp = (cp <= 0xFFFFu) ? (UINT)cp : (UINT)'?';
    DWORD sz = GetGlyphOutlineW(F.hdc, ucp, GGO_GRAY8_BITMAP, &gm, 0, nullptr, &mat);
    if (sz == GDI_ERROR) {
        ABC abc = {};
        if (GetCharABCWidthsW(F.hdc, ucp, ucp, &abc)) g.xadv = (float)(abc.abcA + (int)abc.abcB + abc.abcC);
        else g.xadv = (float)(F.pxHeight * 0.5f);
        return &F.glyphs.emplace(cp, g).first->second;
    }
    g.xadv = (float)gm.gmCellIncX;
    int bw = (int)gm.gmBlackBoxX, bh = (int)gm.gmBlackBoxY;
    if (sz > 0 && bw > 0 && bh > 0) {
        std::vector<uint8_t> buf(sz);
        if (GetGlyphOutlineW(F.hdc, ucp, GGO_GRAY8_BITMAP, &gm, sz, buf.data(), &mat) != GDI_ERROR) {
            if (F.penX + bw + 1 > F.texW) { F.penX = 1; F.penY += F.rowH + 1; F.rowH = 0; }
            if (F.penY + bh + 1 > F.texH) resetAtlasTexture();

            int stride = (bw + 3) & ~3;
            std::vector<uint8_t> rgba((size_t)bw * bh * 4, 255);
            for (int y = 0; y < bh; y++) {
                const uint8_t* src = buf.data() + (size_t)y * stride;
                uint8_t* dst = rgba.data() + (size_t)y * bw * 4;
                for (int x = 0; x < bw; x++) {
                    uint8_t v = src[x];
                    dst[x * 4 + 3] = (uint8_t)std::min(255, (int)v * 255 / 64);
                }
            }
            glBindTexture(GL_TEXTURE_2D, F.tex);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            glTexSubImage2D(GL_TEXTURE_2D, 0, F.penX, F.penY, bw, bh, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());

            g.u0 = (float)F.penX / (float)F.texW;
            g.v0 = (float)F.penY / (float)F.texH;
            g.u1 = (float)(F.penX + bw) / (float)F.texW;
            g.v1 = (float)(F.penY + bh) / (float)F.texH;
            g.xoff = (float)gm.gmptGlyphOrigin.x;
            g.yoff = (float)(F.ascent - gm.gmptGlyphOrigin.y);
            g.w = (float)bw;
            g.h = (float)bh;
            F.penX += bw + 1;
            F.rowH = std::max(F.rowH, bh);
        }
    }
#endif
    return &F.glyphs.emplace(cp, g).first->second;
}

static float fontScale() { return (11.5f * G.S) / (float)std::max(F.pxHeight, 1); }

static float textW(const std::string& s) {
    if (!F.ready) return (float)stb_easy_font_width((char*)s.c_str()) * G.S;
    float w = 0, sc = fontScale();
    const char* p = s.c_str();
    while (*p) {
        uint32_t cp = nextUTF8(p);
        const Glyph* g = getGlyph(cp);
        if (g) w += g->xadv * sc;
    }
    return w;
}

static void drawText(float x, float y, const std::string& s, uint8_t r, uint8_t g, uint8_t b, uint8_t a = 255) {
    if (!F.ready) {
        static char buf[1 << 16];
        glColor4ub(r, g, b, a);
        glPushMatrix();
        glTranslatef(x, y, 0);
        glScalef(G.S, G.S, 1);
        int q = stb_easy_font_print(0, 0, (char*)s.c_str(), nullptr, buf, sizeof(buf));
        glEnableClientState(GL_VERTEX_ARRAY);
        glVertexPointer(2, GL_FLOAT, 16, buf);
        glDrawArrays(GL_QUADS, 0, q * 4);
        glDisableClientState(GL_VERTEX_ARRAY);
        glPopMatrix();
        return;
    }
    // Ensure all glyphs in the string are uploaded to the atlas BEFORE glBegin
    {
        const char* p = s.c_str();
        while (*p) getGlyph(nextUTF8(p));
    }
    float sc = fontScale();
    float cx = x, cy = y - 2.0f * G.S;
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, F.tex);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glColor4ub(r, g, b, a);
    glBegin(GL_QUADS);
    const char* p = s.c_str();
    while (*p) {
        uint32_t cp = nextUTF8(p);
        auto it = F.glyphs.find(cp);
        if (it == F.glyphs.end()) continue;
        const Glyph* gl = &it->second;
        if (gl->w > 0 && gl->h > 0) {
            float x0 = cx + gl->xoff * sc;
            float y0 = cy + gl->yoff * sc;
            float x1 = x0 + gl->w * sc;
            float y1 = y0 + gl->h * sc;
            glTexCoord2f(gl->u0, gl->v0); glVertex2f(x0, y0);
            glTexCoord2f(gl->u1, gl->v0); glVertex2f(x1, y0);
            glTexCoord2f(gl->u1, gl->v1); glVertex2f(x1, y1);
            glTexCoord2f(gl->u0, gl->v1); glVertex2f(x0, y1);
        }
        cx += gl->xadv * sc;
    }
    glEnd();
    glDisable(GL_TEXTURE_2D);
}

static std::string fitText(std::string s, float maxw) {
    if (textW(s) <= maxw) return s;
    while (s.size() > 2 && textW(s + "..") > maxw) {
        s.pop_back();
        while (!s.empty() && ((unsigned char)s.back() & 0xC0) == 0x80) s.pop_back();
    }
    return s + "..";
}

static std::string formatCount(size_t n, bool compact) {
    if (!compact) return std::to_string(n);
    if (n >= 1000000) return std::to_string(n / 1000000) + "m";
    if (n >= 1000) return std::to_string(n / 1000) + "k";
    return std::to_string(n);
}

// ------------------------------------------------------------------ UI layout (bottom-right animation selector)
struct UIL { float bx, by, bw, bh, sy, sh, ih, ly, tx, ty, tw, th; int vis; };
static UIL L;

static void calcUI(int fw, int fh) {
    float S = G.S, M = 10 * S;
    L.bw = 170 * S; L.bh = 16 * S;
    L.bx = fw - M - L.bw; L.by = fh - M - L.bh;
    L.sh = 14 * S; L.sy = L.by - L.sh - 2 * S;
    L.ih = 15 * S;
    int maxVis = (int)((L.sy - M) / L.ih);
    L.vis = std::max(0, std::min({ (int)G.anims.size(), maxVis, 24 }));
    L.ly = L.sy - L.vis * L.ih - 2 * S;
    L.tx = M; L.ty = L.by; L.tw = std::max(1.f, L.bx - 2 * M); L.th = L.bh;
    if (L.tw < 100 * S) { L.tw = std::max(1.f, fw - 2 * M); L.ty = L.sy - 20 * S; if (G.listOpen)L.ty = L.ly - 20 * S; }
}
static bool inR(double px, double py, float x, float y, float w, float h) {
    return px >= x && px < x + w && py >= y && py < y + h;
}

// ------------------------------------------------------------------ load profiling
using LoadClock = std::chrono::steady_clock;

struct LoadProfile {
    double fileReadMs = 0.0;
    double clearMs = 0.0;
    double fbxParseMs = 0.0;
    double meshBuildMs = 0.0;
    double objParseBuildMs = 0.0;
    double finalizeMs = 0.0;
};

static LoadProfile GLoadProfile;

static double loadElapsedMs(LoadClock::time_point begin, LoadClock::time_point end) {
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

static void logLoadProfile(const char* formatName) {
#ifdef _WIN32
    char line[512];
    std::snprintf(line, sizeof(line),
        "[OnePeek3D] %s | Read %.1f ms | Clear %.1f ms | "
        "FBX parse %.1f ms | Mesh build %.1f ms | OBJ parse/build %.1f ms | "
        "Finalize+GPU %.1f ms | Total %.1f ms\n",
        formatName, GLoadProfile.fileReadMs, GLoadProfile.clearMs,
        GLoadProfile.fbxParseMs, GLoadProfile.meshBuildMs,
        GLoadProfile.objParseBuildMs, GLoadProfile.finalizeMs,
        GLoadProfile.fileReadMs + GLoadProfile.clearMs +
        GLoadProfile.fbxParseMs + GLoadProfile.meshBuildMs +
        GLoadProfile.objParseBuildMs + GLoadProfile.finalizeMs);
    OutputDebugStringA(line);
#else
    (void)formatName;
#endif
}

// ------------------------------------------------------------------ model building
static bool loadFBX(const RawBuffer& data, std::string& err) {
    const auto fbxParseBegin = LoadClock::now();

    // ufbx 0.23.1: use its public thread-pool callbacks for eligible compressed
    // binary arrays / large ASCII arrays. The file format may not expose such
    // work; the mesh conversion below is independently parallelized as well.
    UfbxThreadPool threadPool;
    ufbx_load_opts opts = {};
    opts.target_axes = ufbx_axes_right_handed_y_up;
    opts.target_unit_meters = 1.0f;
    opts.ignore_animation = false;       // animation support is required
    opts.ignore_embedded = true;         // viewer does not upload embedded textures
    opts.evaluate_skinning = false;      // retain skin clusters; do not bake vertices
    opts.evaluate_caches = false;
    opts.load_external_files = false;
    opts.skip_skin_vertices = false;     // OnePeek3D reads skin->vertices/weights
    opts.skip_mesh_parts = true;         // material/face-group part arrays are unused
    opts.generate_missing_normals = false; // custom fast normals are generated after parse
    opts.force_single_thread_ascii_parsing = false;
    opts.thread_opts.pool.init_fn = &UfbxThreadPool::initFn;
    opts.thread_opts.pool.run_fn = &UfbxThreadPool::runFn;
    opts.thread_opts.pool.wait_fn = &UfbxThreadPool::waitFn;
    opts.thread_opts.pool.free_fn = &UfbxThreadPool::freeFn;
    opts.thread_opts.pool.user = &threadPool;
    opts.thread_opts.num_tasks = 2048;
    opts.thread_opts.memory_limit = 128u * 1024u * 1024u;

    const bool binaryFbx = data.size() >= 18 &&
        std::memcmp(data.data(), "Kaydara FBX Binary", 18) == 0;
    ufbx_error e = {};
    ufbx_scene* sc = ufbx_load_memory(data.data(), data.size() - 1, &opts, &e);
    GLoadProfile.fbxParseMs = loadElapsedMs(fbxParseBegin, LoadClock::now());

    char parseInfo[384];
    std::snprintf(parseInfo, sizeof(parseInfo),
        "[OnePeek3D] ufbx parse: format=%s workers_created=%zu dispatched=%llu completed=%llu\n",
        binaryFbx ? "binary" : "ascii", threadPool.workersCreated,
        (unsigned long long)threadPool.dispatched.load(std::memory_order_relaxed),
        (unsigned long long)threadPool.completed.load(std::memory_order_relaxed));
    OutputDebugStringA(parseInfo);

    if (!sc) { err = std::string("FBX load failed: ") + ascii(e.description.data); return false; }
    G.scene = sc;

    const auto meshBuildBegin = LoadClock::now();
    std::vector<char> isBone(sc->nodes.count, 0);
    size_t diagMeshCount = 0;
    size_t diagTriangleCount = 0;
    size_t diagSkinDeformerCount = 0;
    size_t diagSkinClusterCount = 0;
    size_t diagSkinnedMeshCount = 0;
    size_t diagGeneratedNormalMeshes = 0;
    size_t diagMissingNormalMeshes = 0;
    size_t diagNonIndexedMeshes = 0;
    size_t diagNonIndexedCorners = 0;
    size_t diagMeshBuildWorkers = 1;
    size_t diagNormalWorkers = 1;
    size_t diagVertexWorkers = 1;
    double diagTriangulateMs = 0.0;
    double diagNormalGenMs = 0.0;
    double diagVertexExpandMs = 0.0;

    for (size_t ni = 0; ni < sc->nodes.count; ni++) {
        ufbx_node* nd = sc->nodes.data[ni];
        if (nd->bone) isBone[ni] = 1;
        if (!nd->mesh) continue;
        const ufbx_mesh* mesh = nd->mesh;
        ++diagMeshCount;
        diagTriangleCount += mesh->num_triangles;
        diagSkinDeformerCount += mesh->skin_deformers.count;
        if (!mesh->vertex_position.exists || !mesh->vertex_position.indices.data ||
            !mesh->vertex_position.values.data) {
            OutputDebugStringA("[OnePeek3D] FBX mesh skipped: missing vertex position stream.\n");
            continue;
        }
        if (!mesh->vertex_normal.exists) ++diagMissingNormalMeshes;

        Mesh m;
        m.nodeId = (int)ni;
        m.nonIndexed = true;

        // Some files contain empty skin deformers before the actual binding.
        // Select the first deformer with usable clusters.
        const ufbx_skin_deformer* skin = nullptr;
        for (size_t si = 0; si < mesh->skin_deformers.count; ++si) {
            const ufbx_skin_deformer* candidate = mesh->skin_deformers.data[si];
            if (!candidate) continue;
            diagSkinClusterCount += candidate->clusters.count;
            if (!skin && candidate->clusters.count > 0) skin = candidate;
        }
        if (skin) ++diagSkinnedMeshCount;

        uint16_t extra = 0;
        if (skin) {
            m.skinned = true;
            for (size_t ci = 0; ci < skin->clusters.count; ci++) {
                const ufbx_skin_cluster* c = skin->clusters.data[ci];
                m.boneNode.push_back(c->bone_node ? (int)c->bone_node->typed_id : -1);
                m.g2b.push_back(c->geometry_to_bone);
                if (c->bone_node) isBone[c->bone_node->typed_id] = 1;
            }
            extra = (uint16_t)std::min<size_t>(m.boneNode.size(), 65535);
        }

        // Per-face color remains a vertex attribute. Non-indexed expansion means
        // material seams no longer require a position/normal/material hash key.
        std::vector<uint32_t> matCol(mesh->materials.count + 1);
        for (size_t mi = 0; mi < mesh->materials.count; mi++) {
            const ufbx_material* mt = mesh->materials.data[mi];
            ufbx_vec4 c = mt ? mt->pbr.base_color.value_vec4 : ufbx_vec4{ 0.72, 0.74, 0.78, 1 };
            auto q = [](double v) { return (uint8_t)std::max(0.0, std::min(255.0, v * 255.0 + 0.5)); };
            uint8_t rgba[4] = { q(c.x), q(c.y), q(c.z), 255 };
            std::memcpy(&matCol[mi], rgba, 4);
        }
        { uint8_t d[4] = { 184, 188, 200, 255 }; std::memcpy(&matCol[mesh->materials.count], d, 4); }

        const auto triangulateBegin = LoadClock::now();
        // Fast common path: one triangle per face. This avoids allocating a
        // triangle-corner index list entirely; corner indices are derived from
        // face.index_begin during normal generation and vertex expansion.
        bool allTriangleFaces = mesh->num_faces == mesh->num_triangles &&
            mesh->vertex_position.exists && mesh->vertex_position.indices.data &&
            mesh->vertex_position.values.data;
        if (allTriangleFaces) {
            for (size_t fi = 0; fi < mesh->num_faces; ++fi) {
                const ufbx_face face = mesh->faces.data[fi];
                if (face.num_indices != 3) { allTriangleFaces = false; break; }
                for (uint32_t k = 0; k < 3; ++k) {
                    const size_t corner = (size_t)face.index_begin + k;
                    if (corner >= mesh->vertex_position.indices.count) { allTriangleFaces = false; break; }
                    const uint32_t pi = mesh->vertex_position.indices.data[corner];
                    if (pi == UFBX_NO_INDEX || pi >= mesh->vertex_position.values.count) { allTriangleFaces = false; break; }
                }
                if (!allTriangleFaces) break;
            }
        }

        std::vector<uint32_t> triCorners;
        std::vector<uint32_t> triFaces;
        size_t triangleCount = 0;
        if (allTriangleFaces) {
            triangleCount = mesh->num_faces;
        }
        else {
            // General polygon path. Store only corner references and source face
            // ids; the common triangle path above avoids these temporary arrays.
            std::vector<uint32_t> tri(std::max<size_t>(mesh->max_face_triangles, 1) * 3);
            triCorners.reserve(mesh->num_triangles * 3);
            triFaces.reserve(mesh->num_triangles);
            for (size_t fi = 0; fi < mesh->num_faces; ++fi) {
                const ufbx_face face = mesh->faces.data[fi];
                if (face.num_indices < 3) continue;
                uint32_t nt = 0;
                if (face.num_indices == 3) {
                    tri[0] = (uint32_t)face.index_begin;
                    tri[1] = (uint32_t)(face.index_begin + 1);
                    tri[2] = (uint32_t)(face.index_begin + 2);
                    nt = 1;
                }
                else {
                    nt = ufbx_triangulate_face(tri.data(), tri.size(), mesh, face);
                }
                for (uint32_t t = 0; t < nt; ++t) {
                    const uint32_t c0 = tri[t * 3 + 0];
                    const uint32_t c1 = tri[t * 3 + 1];
                    const uint32_t c2 = tri[t * 3 + 2];
                    const uint32_t cs[3] = { c0, c1, c2 };
                    bool valid = true;
                    for (uint32_t k = 0; k < 3; ++k) {
                        if (cs[k] >= mesh->vertex_position.indices.count) { valid = false; break; }
                        const uint32_t pi = mesh->vertex_position.indices.data[cs[k]];
                        if (pi == UFBX_NO_INDEX || pi >= mesh->vertex_position.values.count) { valid = false; break; }
                    }
                    if (!valid) continue;
                    triCorners.push_back(c0);
                    triCorners.push_back(c1);
                    triCorners.push_back(c2);
                    triFaces.push_back((uint32_t)fi);
                }
            }
            triangleCount = triFaces.size();
        }
        diagTriangulateMs += loadElapsedMs(triangulateBegin, LoadClock::now());

        if (triangleCount == 0) continue;
        const size_t cornerCount = triangleCount * 3;
        if (cornerCount > (size_t)INT32_MAX) {
            err = "FBX mesh has too many non-indexed vertices for OpenGL glDrawArrays";
            return false;
        }
        m.drawCount = cornerCount;
        m.idxCount = 0;
        m.v.resize(cornerCount);
        if (skin) m.inf.resize(cornerCount);

        const bool needCustomNormals = !mesh->vertex_normal.exists;
        std::vector<Normal3> positionNormals;
        std::vector<Normal3> flatFaceNormals;
        auto triangleFaceIndex = [&](size_t ti) -> size_t {
            return allTriangleFaces ? ti : (size_t)triFaces[ti];
            };
        auto triangleCornerIndex = [&](size_t ti, uint32_t k) -> uint32_t {
            if (allTriangleFaces) {
                return (uint32_t)(mesh->faces.data[ti].index_begin + k);
            }
            return triCorners[ti * 3 + k];
            };
        auto faceIsSmooth = [&](size_t fi) -> bool {
            return !(mesh->face_smoothing.data && mesh->face_smoothing.count > fi) ||
                mesh->face_smoothing.data[fi] != 0;
            };
        const auto normalGenBegin = LoadClock::now();
        if (needCustomNormals) {
            const size_t positionCount = mesh->vertex_position.values.count;
            positionNormals.resize(positionCount, Normal3{ 0, 0, 0 });
            bool hasHardFaces = false;
            for (size_t fi = 0; fi < mesh->num_faces; ++fi) {
                if (!faceIsSmooth(fi)) { hasHardFaces = true; break; }
            }
            if (hasHardFaces) flatFaceNormals.resize(triangleCount, Normal3{ 0, 1, 0 });

            // Build a compact position->incident-triangle adjacency list. This
            // avoids a huge per-thread accumulator array while allowing normal
            // reduction to run in parallel across source positions.
            std::vector<uint32_t> offsets(positionCount + 1, 0);
            for (size_t ti = 0; ti < triangleCount; ++ti) {
                const size_t fi = triangleFaceIndex(ti);
                if (!faceIsSmooth(fi)) continue;
                for (uint32_t k = 0; k < 3; ++k) {
                    const uint32_t corner = triangleCornerIndex(ti, k);
                    const uint32_t pi = mesh->vertex_position.indices.data[corner];
                    ++offsets[(size_t)pi + 1];
                }
            }
            for (size_t pi = 1; pi < offsets.size(); ++pi) offsets[pi] += offsets[pi - 1];
            std::vector<uint32_t> cursor(offsets.begin(), offsets.end() - 1);
            std::vector<uint32_t> adjacency(offsets.back());
            for (size_t ti = 0; ti < triangleCount; ++ti) {
                const size_t fi = triangleFaceIndex(ti);
                if (!faceIsSmooth(fi)) continue;
                for (uint32_t k = 0; k < 3; ++k) {
                    const uint32_t corner = triangleCornerIndex(ti, k);
                    const uint32_t pi = mesh->vertex_position.indices.data[corner];
                    adjacency[cursor[pi]++] = (uint32_t)ti;
                }
            }

            std::vector<Normal3> faceNormals(triangleCount, Normal3{ 0, 0, 0 });
            const size_t faceNormalWorkers = parallelFor(triangleCount, 8192, [&](size_t begin, size_t end) {
                for (size_t ti = begin; ti < end; ++ti) {
                    const uint32_t c0 = triangleCornerIndex(ti, 0);
                    const uint32_t c1 = triangleCornerIndex(ti, 1);
                    const uint32_t c2 = triangleCornerIndex(ti, 2);
                    const uint32_t p0 = mesh->vertex_position.indices.data[c0];
                    const uint32_t p1 = mesh->vertex_position.indices.data[c1];
                    const uint32_t p2 = mesh->vertex_position.indices.data[c2];
                    const ufbx_vec3& a = mesh->vertex_position.values.data[p0];
                    const ufbx_vec3& b = mesh->vertex_position.values.data[p1];
                    const ufbx_vec3& c = mesh->vertex_position.values.data[p2];
                    const double abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
                    const double acx = c.x - a.x, acy = c.y - a.y, acz = c.z - a.z;
                    const Normal3 fn = {
                        (float)(aby * acz - abz * acy),
                        (float)(abz * acx - abx * acz),
                        (float)(abx * acy - aby * acx)
                    };
                    faceNormals[ti] = fn;
                    const size_t fi = triangleFaceIndex(ti);
                    if (!faceIsSmooth(fi) && hasHardFaces) flatFaceNormals[ti] = normalizeNormal(fn);
                }
                });
            diagNormalWorkers = std::max(diagNormalWorkers, faceNormalWorkers);
            diagMeshBuildWorkers = std::max(diagMeshBuildWorkers, faceNormalWorkers);

            const size_t normalWorkers = parallelFor(positionCount, 4096, [&](size_t begin, size_t end) {
                for (size_t pi = begin; pi < end; ++pi) {
                    Normal3 sum{ 0, 0, 0 };
                    for (uint32_t ai = offsets[pi]; ai < offsets[pi + 1]; ++ai) {
                        sum = addNormal(sum, faceNormals[adjacency[ai]]);
                    }
                    positionNormals[pi] = normalizeNormal(sum);
                }
                });
            diagNormalWorkers = std::max(diagNormalWorkers, normalWorkers);
            diagMeshBuildWorkers = std::max(diagMeshBuildWorkers, normalWorkers);
            diagGeneratedNormalMeshes++;
        }
        diagNormalGenMs += loadElapsedMs(normalGenBegin, LoadClock::now());

        // Allocate the final expanded stream only after temporary normal
        // adjacency buffers have been released.
        m.v.resize(cornerCount);
        if (skin) m.inf.resize(cornerCount);

        // Defer UV array allocation/extraction until a texture is actually loaded (auto-texture or T key).
        if (mesh->vertex_uv.exists && mesh->vertex_uv.indices.data && mesh->vertex_uv.values.data) {
            m.hasUV = true;
            if (!allTriangleFaces) m.fbxTriCorners = triCorners;
        }
        // Expand each triangle corner directly into the final vertex stream.
        // No FlatKeyMap, no welding pass and no element/index buffer are needed.
        const auto vertexExpandBegin = LoadClock::now();
        const size_t fillWorkers = parallelFor(cornerCount, 32768, [&](size_t begin, size_t end) {
            for (size_t ci = begin; ci < end; ++ci) {
                const size_t ti = ci / 3;
                const uint32_t k = (uint32_t)(ci % 3);
                const size_t fi = triangleFaceIndex(ti);
                const uint32_t corner = triangleCornerIndex(ti, k);
                const uint32_t pi = mesh->vertex_position.indices.data[corner];
                const ufbx_vec3& p = mesh->vertex_position.values.data[pi];
                Vtx v{};
                v.p[0] = (float)p.x; v.p[1] = (float)p.y; v.p[2] = (float)p.z;

                bool gotNormal = false;
                if (mesh->vertex_normal.exists && corner < mesh->vertex_normal.indices.count &&
                    mesh->vertex_normal.values.data && mesh->vertex_normal.indices.data) {
                    const uint32_t nIdx = mesh->vertex_normal.indices.data[corner];
                    if (nIdx != UFBX_NO_INDEX && nIdx < mesh->vertex_normal.values.count) {
                        const ufbx_vec3& n = mesh->vertex_normal.values.data[nIdx];
                        packNormal((float)n.x, (float)n.y, (float)n.z, v.n);
                        gotNormal = true;
                    }
                }
                if (!gotNormal && needCustomNormals) {
                    const bool smooth = faceIsSmooth(fi);
                    Normal3 n = smooth ? positionNormals[pi] :
                        (flatFaceNormals.empty() ? Normal3{ 0, 1, 0 } : flatFaceNormals[ti]);
                    if (n.x == 0 && n.y == 0 && n.z == 0) n = { 0, 1, 0 };
                    packNormal(n.x, n.y, n.z, v.n);
                }
                else if (!gotNormal) {
                    packNormal(0.0f, 1.0f, 0.0f, v.n);
                }

                uint32_t mi = (fi < mesh->face_material.count) ? mesh->face_material.data[fi] : 0xFFFFFFFFu;
                if (mi >= mesh->materials.count) mi = (uint32_t)mesh->materials.count;
                std::memcpy(v.c, &matCol[mi], 4);
                m.v[ci] = v;

                if (skin) {
                    Inf f{};
                    float sum = 0.0f;
                    int cnt = 0;
                    if (pi < skin->vertices.count) {
                        const ufbx_skin_vertex sv = skin->vertices.data[pi];
                        const size_t weightEnd = std::min<size_t>(
                            skin->weights.count, (size_t)sv.weight_begin + (size_t)sv.num_weights);
                        for (size_t wi = sv.weight_begin; wi < weightEnd && cnt < 4; ++wi) {
                            const ufbx_skin_weight sw = skin->weights.data[wi];
                            if (!(sw.weight > 0.0) || sw.cluster_index >= m.boneNode.size() || sw.cluster_index > 65535) continue;
                            f.b[cnt] = (uint16_t)sw.cluster_index;
                            f.w[cnt] = (float)sw.weight;
                            sum += f.w[cnt];
                            ++cnt;
                        }
                    }
                    if (sum > 0.0f) {
                        const float invSum = 1.0f / sum;
                        for (int q = 0; q < cnt; ++q) f.w[q] *= invSum;
                    }
                    else {
                        f.b[0] = extra;
                        f.w[0] = 1.0f;
                    }
                    m.inf[ci] = f;
                }
            }
            });
        diagVertexExpandMs += loadElapsedMs(vertexExpandBegin, LoadClock::now());
        diagVertexWorkers = std::max(diagVertexWorkers, fillWorkers);
        diagMeshBuildWorkers = std::max(diagMeshBuildWorkers, fillWorkers);

        if (m.skinned) {
            m.gpuSkinned = gGpuSkinReady && (m.boneNode.size() + 1 <= MAX_GPU_BONES);
            m.boneM.assign((m.boneNode.size() + 1) * 12, 0.0f);
            if (!m.gpuSkinned) m.out = m.v;
        }
        ++diagNonIndexedMeshes;
        diagNonIndexedCorners += cornerCount;
        G.tris += triangleCount;
        G.verts += m.v.size();
        G.meshes.push_back(std::move(m));
    }

    // Armature
    std::vector<int> boneIdx(sc->nodes.count, -1);
    for (size_t ni = 0; ni < sc->nodes.count; ni++) {
        if (!isBone[ni]) continue;
        boneIdx[ni] = (int)G.boneNode.size();
        G.boneNode.push_back((int)ni);
    }
    G.bonePos.assign(G.boneNode.size() * 3, 0.0f);
    for (size_t ni = 0; ni < sc->nodes.count; ni++) {
        if (boneIdx[ni] < 0) continue;
        const ufbx_node* parent = sc->nodes.data[ni]->parent;
        if (parent && boneIdx[parent->typed_id] >= 0)
            G.boneSeg.push_back({ boneIdx[parent->typed_id], boneIdx[ni] });
    }

    // Animation stacks are retained; only per-frame skin evaluation is deferred
    // to OnePeek3D's GPU/CPU skinning path.
    double fps = sc->settings.frames_per_second;
    if (fps <= 0) fps = 30;
    G.fps = std::min(fps, MAX_FPS);
    for (size_t i = 0; i < sc->anim_stacks.count; i++) {
        const ufbx_anim_stack* st = sc->anim_stacks.data[i];
        double d = st->time_end - st->time_begin;
        if (d <= 0) continue;
        Anim a;
        a.name = st->name.data ? std::string(st->name.data, st->name.length) : std::string();
        if (a.name.empty()) a.name = "Animation " + std::to_string(G.anims.size() + 1);
        a.t0 = st->time_begin; a.t1 = st->time_end; a.anim = st->anim;
        a.frames = std::max(1, (int)std::min(double(INT32_MAX - 1), std::ceil(d * G.fps) + 1));
        G.anims.push_back(a);
    }
    applyPose(sc);
    GLoadProfile.meshBuildMs = loadElapsedMs(meshBuildBegin, LoadClock::now());

    size_t gpuSkinMeshes = 0, cpuSkinMeshes = 0;
    for (const auto& m : G.meshes) {
        if (!m.skinned) continue;
        if (m.gpuSkinned) ++gpuSkinMeshes;
        else ++cpuSkinMeshes;
    }
    char dataInfo[896];
    std::snprintf(dataInfo, sizeof(dataInfo),
        "[OnePeek3D] FBX data: nodes=%zu meshes=%zu triangles=%zu skin_deformers=%zu skin_clusters=%zu skinned_meshes=%zu animations=%zu source_normal_meshes=%zu custom_normal_meshes=%zu nonindexed_meshes=%zu nonindexed_corners=%zu triangulate_ms=%.1f normal_ms=%.1f expand_ms=%.1f normal_workers=%zu vertex_workers=%zu mesh_build_workers=%zu\n",
        sc->nodes.count, diagMeshCount, diagTriangleCount,
        diagSkinDeformerCount, diagSkinClusterCount, diagSkinnedMeshCount,
        sc->anim_stacks.count, diagMeshCount - diagMissingNormalMeshes,
        diagGeneratedNormalMeshes, diagNonIndexedMeshes, diagNonIndexedCorners,
        diagTriangulateMs, diagNormalGenMs, diagVertexExpandMs,
        diagNormalWorkers, diagVertexWorkers, diagMeshBuildWorkers);
    OutputDebugStringA(dataInfo);

    char skinInfo[256];
    std::snprintf(skinInfo, sizeof(skinInfo),
        "[OnePeek3D] FBX skinning path: GPU meshes=%zu CPU fallback meshes=%zu\n",
        gpuSkinMeshes, cpuSkinMeshes);
    OutputDebugStringA(skinInfo);
    if (sc->anim_stacks.count > 0 && diagSkinnedMeshCount == 0) {
        OutputDebugStringA("[OnePeek3D] WARNING: FBX has animation stacks but no mesh skin clusters were found; vertex GPU skinning is not applicable to these meshes.\n");
    }
    return true;
}

// Materialize per-corner UVs for an FBX mesh on demand (when T or auto-texture is triggered).
static void materializeFbxUV(Mesh& m) {
    if (!m.hasUV || m.projectUV || !m.uv.empty() || m.uvVbo) return;
    if (!G.scene || m.nodeId < 0 || (size_t)m.nodeId >= G.scene->nodes.count) return;
    const ufbx_node* nd = G.scene->nodes.data[m.nodeId];
    if (!nd || !nd->mesh) return;
    const ufbx_mesh* mesh = nd->mesh;
    if (!mesh->vertex_uv.exists || !mesh->vertex_uv.indices.data || !mesh->vertex_uv.values.data) return;
    const size_t cornerCount = m.drawCount;
    if (cornerCount == 0) return;
    const bool useTriCorners = !m.fbxTriCorners.empty();
    if (useTriCorners && m.fbxTriCorners.size() < cornerCount) return;

    m.uv.assign(cornerCount, std::array<float, 2>{ 0.0f, 0.0f });
    parallelFor(cornerCount, 32768, [&](size_t begin, size_t end) {
        for (size_t ci = begin; ci < end; ++ci) {
            const uint32_t corner = useTriCorners
                ? m.fbxTriCorners[ci]
                : (uint32_t)(mesh->faces.data[ci / 3].index_begin + (uint32_t)(ci % 3));
            if (corner < mesh->vertex_uv.indices.count) {
                const uint32_t ui = mesh->vertex_uv.indices.data[corner];
                if (ui < mesh->vertex_uv.values.count) {
                    const auto& uv = mesh->vertex_uv.values.data[ui];
                    m.uv[ci] = { (float)uv.x, (float)uv.y };
                }
            }
        }
        });
    std::vector<uint32_t>().swap(m.fbxTriCorners);
}

// ---- OBJ
static inline void skipWs(const char*& p) { while (*p == ' ' || *p == '\t' || *p == '\r') ++p; }
static inline bool isDigit(char c) { return c >= '0' && c <= '9'; }
static float parseF(const char*& p) {
    skipWs(p);
    bool neg = false;
    if (*p == '-') { neg = true; ++p; }
    else if (*p == '+') ++p;
    double v = 0;
    while (isDigit(*p)) { v = v * 10 + (*p - '0'); ++p; }
    if (*p == '.') { ++p; double f = 0.1; while (isDigit(*p)) { v += (*p - '0') * f; f *= 0.1; ++p; } }
    if (*p == 'e' || *p == 'E') {
        ++p; bool en = false;
        if (*p == '-') { en = true; ++p; }
        else if (*p == '+') ++p;
        int e = 0; while (isDigit(*p)) { e = e * 10 + (*p - '0'); ++p; }
        v *= std::pow(10.0, en ? -e : e);
    }
    return (float)(neg ? -v : v);
}
static bool parseIdx(const char*& p, int count, int& out) {
    const char* s = p;
    bool neg = false;
    if (*p == '-') { neg = true; ++p; }
    int v = 0; bool any = false;
    while (isDigit(*p)) { v = v * 10 + (*p - '0'); ++p; any = true; }
    if (!any) { p = s; return false; }
    out = neg ? count - v : v - 1;
    return true;
}

static bool loadOBJ(const RawBuffer& data, std::string& err) {
    const auto objBegin = LoadClock::now();
    std::vector<float> P, N;
    std::vector<std::array<float, 2>> UV;
    size_t estV = std::max<size_t>(data.size() / 48, 64);
    P.reserve(estV * 3);
    N.reserve(estV * 3);
    std::vector<Mesh> matMeshes(1);
    std::vector<FlatKeyMap> matMaps(1);
    std::unordered_map<std::string, size_t> matIdxMap;
    size_t curMat = 0;
    matMeshes[0].v.reserve(estV);
    matMeshes[0].idx.reserve(estV * 3);
    const uint8_t col[4] = { 184, 188, 200, 255 };
    int nT = 0;

    auto addUV = [&](Mesh& m, int ti) { if (!UV.empty()) { if (m.uv.size() + 1 < m.v.size()) m.uv.resize(m.v.size() - 1); m.uv.push_back(ti >= 0 && size_t(ti) < UV.size() ? UV[ti] : std::array<float, 2>{ 0,0 }); } };
    auto vert = [&](int vi, int ni, int ti) -> uint32_t {
        Mesh& m = matMeshes[curMat];
        FlatKeyMap& map = matMaps[curMat];
        if (map.slots.empty()) map.init(std::max<size_t>(P.size() / 3, 64));
        uint32_t id;
        if (map.findOrInsert(Key{ (uint32_t)vi, (uint32_t)ni, uint32_t(ti + 1) }, (uint32_t)m.v.size(), id)) {
            Vtx v;
            memcpy(v.p, &P[(size_t)vi * 3], 12);
            const float* vn = &N[(size_t)ni * 3];
            packNormal(vn[0], vn[1], vn[2], v.n);
            memcpy(v.c, col, 4);
            m.v.push_back(v); addUV(m, ti);
        }
        return id;
        };
    auto flat = [&](int a, int b, int c, int ta, int tb, int tc) {
        Mesh& m = matMeshes[curMat];
        const float* pa = &P[(size_t)a * 3]; const float* pb = &P[(size_t)b * 3]; const float* pc = &P[(size_t)c * 3];
        float e1[3] = { pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2] };
        float e2[3] = { pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2] };
        int8_t packedN[4];
        packNormal(e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0], packedN);
        const int ids[3] = { a, b, c };
        const int tex[3] = { ta,tb,tc };
        for (int i = 0; i < 3; i++) {
            Vtx v;
            memcpy(v.p, &P[(size_t)ids[i] * 3], 12);
            memcpy(v.n, packedN, 4);
            memcpy(v.c, col, 4);
            m.idx.push_back((uint32_t)m.v.size());
            m.v.push_back(v); addUV(m, tex[i]);
        }
        };

    struct FV { int v, n, t; };
    std::vector<FV> fv;
    const char* p = data.data();
    if ((unsigned char)p[0] == 0xEF && (unsigned char)p[1] == 0xBB && (unsigned char)p[2] == 0xBF) p += 3;
    while (*p) {
        skipWs(p);
        if (*p == 'v') {
            if (p[1] == ' ' || p[1] == '\t') {
                p += 1;
                float x = parseF(p), y = parseF(p), z = parseF(p);
                P.push_back(x); P.push_back(y); P.push_back(z);
            }
            else if (p[1] == 'n') {
                p += 2;
                float x = parseF(p), y = parseF(p), z = parseF(p);
                N.push_back(x); N.push_back(y); N.push_back(z);
            }
            else if (p[1] == 't') { p += 2; float u = parseF(p), v = parseF(p); UV.push_back({ u,v }); ++nT; }
        }
        else if (*p == 'f' && (p[1] == ' ' || p[1] == '\t')) {
            p += 1;
            fv.clear();
            int nP = (int)(P.size() / 3), nN = (int)(N.size() / 3);
            for (;;) {
                skipWs(p);
                if (*p == '\n' || *p == 0) break;
                int vi = -1, ni = -1, t = -1;
                if (!parseIdx(p, nP, vi)) break;
                if (*p == '/') {
                    ++p;
                    parseIdx(p, nT, t);
                    if (*p == '/') { ++p; parseIdx(p, nN, ni); }
                }
                if (vi < 0 || vi >= nP) { vi = -1; }
                if (ni >= nN) ni = -1;
                if (t < 0 || t >= nT)t = -1;
                fv.push_back({ vi, ni, t });
            }
            bool ok = fv.size() >= 3;
            for (auto& f : fv) if (f.v < 0) ok = false;
            if (ok) {
                Mesh& cm = matMeshes[curMat];
                for (size_t k = 1; k + 1 < fv.size(); k++) {
                    const FV& a = fv[0]; const FV& b = fv[k]; const FV& c = fv[k + 1];
                    if (a.n >= 0 && b.n >= 0 && c.n >= 0) {
                        cm.idx.push_back(vert(a.v, a.n, a.t));
                        cm.idx.push_back(vert(b.v, b.n, b.t));
                        cm.idx.push_back(vert(c.v, c.n, c.t));
                    }
                    else flat(a.v, b.v, c.v, a.t, b.t, c.t);
                }
            }
        }
        else if (_strnicmp(p, "usemtl", 6) == 0 && (p[6] == ' ' || p[6] == '\t')) {
            p += 6;
            skipWs(p);
            const char* s = p;
            while (*p && *p != '\n' && *p != '\r') ++p;
            while (p > s && (p[-1] == ' ' || p[-1] == '\t')) --p;
            if (p > s) {
                std::string mn(s, p);
                auto it = matIdxMap.find(mn);
                if (it != matIdxMap.end()) {
                    curMat = it->second;
                }
                else if (matMeshes.size() == 1 && matMeshes[0].idx.empty() && matMeshes[0].matName.empty()) {
                    matMeshes[0].matName = mn;
                    matIdxMap[mn] = 0;
                    curMat = 0;
                }
                else {
                    curMat = matMeshes.size();
                    matMeshes.emplace_back();
                    matMaps.emplace_back();
                    matMeshes[curMat].matName = mn;
                    matIdxMap[mn] = curMat;
                }
            }
        }
        else if (_strnicmp(p, "mtllib", 6) == 0 && (p[6] == ' ' || p[6] == '\t')) {
            p += 6;
            skipWs(p);
            const char* s = p;
            while (*p && *p != '\n' && *p != '\r') ++p;
            while (p > s && (p[-1] == ' ' || p[-1] == '\t')) --p;
            if (p - s >= 2 && s[0] == '"' && p[-1] == '"') { ++s; --p; }
            if (p > s && G.objMtllib.empty()) G.objMtllib.assign(s, p);
        }
        while (*p && *p != '\n') ++p;
        if (*p) ++p;
    }
    size_t totalTris = 0, totalVerts = 0;
    for (auto& m : matMeshes) {
        if (m.idx.empty()) continue;
        if (!m.uv.empty()) m.uv.resize(m.v.size());
        totalTris += m.idx.size() / 3;
        totalVerts += m.v.size();
        G.meshes.push_back(std::move(m));
    }
    if (G.meshes.empty()) { err = "OBJ has no faces"; return false; }
    G.tris = totalTris;
    G.verts = totalVerts;
    GLoadProfile.objParseBuildMs = loadElapsedMs(objBegin, LoadClock::now());
    return true;
}

#include "onepeek_formats.inl"
#include "onepeek_textures.inl"

static std::string configPath() {
#ifdef _WIN32
    wchar_t exe[MAX_PATH] = {};
    DWORD n = GetModuleFileNameW(nullptr, exe, MAX_PATH);
    if (n > 0 && n < MAX_PATH) {
        std::wstring wp(exe, n);
        auto s = wp.find_last_of(L"/\\");
        std::wstring dir = (s == std::wstring::npos) ? L"" : wp.substr(0, s + 1);
        return utf8Path((dir + L"onepeek3d.ini").c_str());
    }
#endif
    return "onepeek3d.ini";
}

static void saveConfig() {
    FILE* f = nullptr;
#ifdef _WIN32
    f = _wfopen(widePath(configPath()).c_str(), L"wb");
#else
    f = fopen(configPath().c_str(), "wb");
#endif
    if (!f) return;
    fprintf(f, "auto_load_texture=%d\nshow_armature=%d\nbottom_center=%d\nsave_window_size=%d\nwindow_width=%d\nwindow_height=%d\n",
        G.optAutoTexture ? 1 : 0,
        G.optShowArmature ? 1 : 0,
        G.optBottomCenter ? 1 : 0,
        G.optSaveWinSize ? 1 : 0,
        G.savedWinW,
        G.savedWinH);
    fclose(f);
}

static void loadConfig() {
    RawBuffer data;
    if (!readFile(configPath(), data)) return;
    const char* p = data.data();
    while (*p) {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
        const char* nl = p;
        while (*nl && *nl != '\n' && *nl != '\r') ++nl;
        std::string line(p, nl);
        auto eq = line.find('=');
        if (eq != std::string::npos) {
            std::string k = line.substr(0, eq), v = line.substr(eq + 1);
            bool on = (!v.empty() && v[0] != '0');
            if (k == "auto_load_texture") G.optAutoTexture = on;
            else if (k == "show_armature") G.optShowArmature = on;
            else if (k == "bottom_center") G.optBottomCenter = on;
            else if (k == "save_window_size") G.optSaveWinSize = on;
            else if (k == "window_width") G.savedWinW = std::clamp(std::atoi(v.c_str()), 320, 8192);
            else if (k == "window_height") G.savedWinH = std::clamp(std::atoi(v.c_str()), 240, 8192);
        }
        p = *nl ? nl + 1 : nl;
    }
    G.showArm = G.optShowArmature;
    G.bottomPivot = G.optBottomCenter;
}

// ------------------------------------------------------------------ model lifecycle
static void clearModel(bool syncFree = false) {
    for (auto& m : G.meshes) {
        if (m.list) glDeleteLists(m.list, 1);
        if (hasVBO) {
            if (m.vbo) pglDeleteBuffers(1, &m.vbo);
            if (m.ibo) pglDeleteBuffers(1, &m.ibo);
            if (m.skinVbo) pglDeleteBuffers(1, &m.skinVbo);
            if (m.uvVbo) pglDeleteBuffers(1, &m.uvVbo);
            if (m.ubo) pglDeleteBuffers(1, &m.ubo);
        }
    }
    clearPoseCache();
    clearTexture();
    gltf_fast::clear(); G.isGltf = false;
    G.modelPath.clear(); G.modelExt.clear(); G.objMtllib.clear();
    G.modelTexHints.clear(); G.embeddedTexData.clear(); G.embeddedTexName.clear();
    G.timelineVisible = G.scrubbing = G.resumeAfterScrub = false;
    G.meshes.clear();
    if (G.scene) {
        // releasing a large parsed scene takes tens of ms; do it on a worker thread (synchronously at shutdown)
        ufbx_scene* old = G.scene;
        G.scene = nullptr;
        if (syncFree) ufbx_free_scene(old);
        else {
            try { std::thread([old]() { ufbx_free_scene(old); }).detach(); }
            catch (...) { ufbx_free_scene(old); }
        }
    }
    G.boneNode.clear(); G.bonePos.clear(); G.boneSeg.clear();
    G.anims.clear();
    G.curAnim = -1; G.playing = false; G.lastFrame = -1; G.animTime = 0;
    G.listOpen = false; G.listScroll = 0;
    G.tris = G.verts = 0;
    for (int i = 0; i < 3; ++i) G.bottom[i] = G.pivot[i] = G.boundsMin[i] = G.boundsMax[i] = 0;
}

static void fitView(bool initialBounds = false);
static void finalizeModel() {
    // Bottom-center of initial world-space mesh bounds; original coordinates are retained.
    float mn[3] = { 1e30f,1e30f,1e30f }, mx[3] = { -1e30f,-1e30f,-1e30f };
    auto expand = [&](float x, float y, float z) {float p[3] = { x,y,z }; for (int j = 0; j < 3; ++j) { mn[j] = std::min(mn[j], p[j]); mx[j] = std::max(mx[j], p[j]); }};
    for (auto& m : G.meshes) {
        const bool worldCPU = m.skinned && !m.gpuSkinned;
        const auto& vs = worldCPU ? m.out : m.v;
        if (vs.empty())continue;
        const float* M = m.nodeM;
        const bool diagonal = M[1] == 0 && M[2] == 0 && M[4] == 0 && M[6] == 0 && M[8] == 0 && M[9] == 0;
        const bool needXform = !worldCPU && !diagonal;
        float lo[3] = { 1e30f,1e30f,1e30f }, hi[3] = { -1e30f,-1e30f,-1e30f };
        float tlo[3] = { 1e30f,1e30f,1e30f }, thi[3] = { -1e30f,-1e30f,-1e30f };   // bounds of the transformed vertices
        std::mutex mergeMu;
        const ufbx_mesh* um = (!worldCPU && G.scene && m.nodeId >= 0 && (size_t)m.nodeId < G.scene->nodes.count)
            ? G.scene->nodes.data[m.nodeId]->mesh : nullptr;
        if (um && um->vertex_position.exists && um->vertex_position.values.data && um->vertex_position.values.count > 0) {
            // Use unique FBX control-point positions (~5-6x fewer than expanded triangle corners) in parallel.
            const ufbx_vec3* pts = um->vertex_position.values.data;
            const size_t nPts = um->vertex_position.values.count;
            parallelFor(nPts, 32768, [&](size_t begin, size_t end) {
                float llo[3] = { 1e30f,1e30f,1e30f }, lhi[3] = { -1e30f,-1e30f,-1e30f };
                float tl[3] = { 1e30f,1e30f,1e30f }, th[3] = { -1e30f,-1e30f,-1e30f };
                for (size_t i = begin; i < end; ++i) {
                    const float p[3] = { (float)pts[i].x,(float)pts[i].y,(float)pts[i].z };
                    for (int j = 0; j < 3; ++j) { llo[j] = std::min(llo[j], p[j]); lhi[j] = std::max(lhi[j], p[j]); }
                    if (needXform) {
                        const float q[3] = { M[0] * p[0] + M[4] * p[1] + M[8] * p[2] + M[12],M[1] * p[0] + M[5] * p[1] + M[9] * p[2] + M[13],M[2] * p[0] + M[6] * p[1] + M[10] * p[2] + M[14] };
                        for (int j = 0; j < 3; ++j) { tl[j] = std::min(tl[j], q[j]); th[j] = std::max(th[j], q[j]); }
                    }
                }
                std::lock_guard<std::mutex> lock(mergeMu);
                for (int j = 0; j < 3; ++j) { lo[j] = std::min(lo[j], llo[j]); hi[j] = std::max(hi[j], lhi[j]); tlo[j] = std::min(tlo[j], tl[j]); thi[j] = std::max(thi[j], th[j]); }
                });
        }
        else {
            parallelFor(vs.size(), 65536, [&](size_t begin, size_t end) {
                float llo[3] = { 1e30f,1e30f,1e30f }, lhi[3] = { -1e30f,-1e30f,-1e30f };
                float tl[3] = { 1e30f,1e30f,1e30f }, th[3] = { -1e30f,-1e30f,-1e30f };
                for (size_t i = begin; i < end; ++i) {
                    const float* p = vs[i].p;
                    for (int j = 0; j < 3; ++j) { llo[j] = std::min(llo[j], p[j]); lhi[j] = std::max(lhi[j], p[j]); }
                    if (needXform) {
                        const float q[3] = { M[0] * p[0] + M[4] * p[1] + M[8] * p[2] + M[12],M[1] * p[0] + M[5] * p[1] + M[9] * p[2] + M[13],M[2] * p[0] + M[6] * p[1] + M[10] * p[2] + M[14] };
                        for (int j = 0; j < 3; ++j) { tl[j] = std::min(tl[j], q[j]); th[j] = std::max(th[j], q[j]); }
                    }
                }
                std::lock_guard<std::mutex> lock(mergeMu);
                for (int j = 0; j < 3; ++j) { lo[j] = std::min(lo[j], llo[j]); hi[j] = std::max(hi[j], lhi[j]); tlo[j] = std::min(tlo[j], tl[j]); thi[j] = std::max(thi[j], th[j]); }
                });
        }
        memcpy(m.lo, lo, sizeof(lo)); memcpy(m.hi, hi, sizeof(hi)); m.hasBounds = true;
        if (needXform) { expand(tlo[0], tlo[1], tlo[2]); expand(thi[0], thi[1], thi[2]); }
        else for (int k = 0; k < 8; ++k) { float x = (k & 1) ? hi[0] : lo[0], y = (k & 2) ? hi[1] : lo[1], z = (k & 4) ? hi[2] : lo[2]; if (worldCPU)expand(x, y, z); else expand(M[0] * x + M[12], M[5] * y + M[13], M[10] * z + M[14]); }
    }
    if (mn[0] <= mx[0]) { memcpy(G.boundsMin, mn, sizeof(mn)); memcpy(G.boundsMax, mx, sizeof(mx)); G.bottom[0] = 0.5f * (mn[0] + mx[0]); G.bottom[1] = mn[1]; G.bottom[2] = 0.5f * (mn[2] + mx[2]); }
    G.bottomPivot = G.optBottomCenter;
    if (G.bottomPivot)memcpy(G.pivot, G.bottom, sizeof(G.pivot)); else memset(G.pivot, 0, sizeof(G.pivot));
    G.showArm = G.optShowArmature;
    // Retain UVs separately. Upload their VBO only when T actually loads a texture.
    for (auto& m : G.meshes)m.hasUV = m.hasUV || m.projectUV || (!m.uv.empty() && m.uv.size() == m.v.size());

    // Upload GPU-skinned meshes (base vertices + skin attributes + indices).
    // Bone matrices are streamed separately each draw; vertices never return
    // to the CPU during animation playback.
    for (auto& m : G.meshes) {
        if (!m.skinned || !m.gpuSkinned) continue;
        m.idxCount = m.idx.size();
        m.drawCount = m.nonIndexed ? m.v.size() : m.idx.size();
        pglGenBuffers(1, &m.vbo);
        if (!m.nonIndexed) pglGenBuffers(1, &m.ibo);
        pglGenBuffers(1, &m.skinVbo);
        pglGenBuffers(1, &m.ubo);
        if (m.ubo) {
            pglBindBuffer(GL_UNIFORM_BUFFER_, m.ubo);
            pglBufferData(GL_UNIFORM_BUFFER_, (ptrdiff_t)(GPU_BONE_ROWS * 4 * sizeof(float)), nullptr, GL_DYNAMIC_DRAW_);
            pglBindBuffer(GL_UNIFORM_BUFFER_, 0);
        }
        pglBindBuffer(GL_ARRAY_BUFFER, m.vbo);
        pglBufferData(GL_ARRAY_BUFFER, (ptrdiff_t)(m.v.size() * sizeof(Vtx)), m.v.data(), GL_STATIC_DRAW);
        if (!m.nonIndexed) {
            pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ibo);
            pglBufferData(GL_ELEMENT_ARRAY_BUFFER, (ptrdiff_t)(m.idx.size() * sizeof(uint32_t)), m.idx.data(), GL_STATIC_DRAW);
        }
        pglBindBuffer(GL_ARRAY_BUFFER, m.skinVbo);
        pglBufferData(GL_ARRAY_BUFFER, (ptrdiff_t)(m.inf.size() * sizeof(Inf)), m.inf.data(), GL_STATIC_DRAW);
        pglBindBuffer(GL_ARRAY_BUFFER, 0);
        pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
        std::vector<Vtx>().swap(m.v);
        std::vector<uint32_t>().swap(m.idx);
        std::vector<Inf>().swap(m.inf);
        std::vector<Vtx>().swap(m.out);
    }

    // Upload static meshes to VBO/IBO (or display list fallback).
    for (auto& m : G.meshes) {
        if (m.skinned) continue;
        m.idxCount = m.idx.size();
        m.drawCount = m.nonIndexed ? m.v.size() : m.idx.size();
        if (hasVBO) {
            pglGenBuffers(1, &m.vbo);
            if (!m.nonIndexed) pglGenBuffers(1, &m.ibo);
            pglBindBuffer(GL_ARRAY_BUFFER, m.vbo);
            pglBufferData(GL_ARRAY_BUFFER, (ptrdiff_t)(m.v.size() * sizeof(Vtx)), m.v.data(), GL_STATIC_DRAW);
            if (!m.nonIndexed) {
                pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ibo);
                pglBufferData(GL_ELEMENT_ARRAY_BUFFER, (ptrdiff_t)(m.idx.size() * sizeof(uint32_t)), m.idx.data(), GL_STATIC_DRAW);
            }
            pglBindBuffer(GL_ARRAY_BUFFER, 0);
            pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
        }
        else {
            if (m.hasUV && !m.projectUV && m.uv.empty()) materializeFbxUV(m);
            m.list = glGenLists(1);
            glNewList(m.list, GL_COMPILE);
            drawVerts(m.v.data(), m.idx.data(), m.idx.size(), m.nonIndexed, m.drawCount, m.uv.empty() ? nullptr : m.uv[0].data());
            glEndList();
        }
        std::vector<Vtx>().swap(m.v);
        std::vector<uint32_t>().swap(m.idx);
    }
    G.defCam = Cam();
    G.cam = G.defCam;
    fitView(true); G.defCam = G.cam; G.prevCam = G.cam; G.lastNum = -1;
    // Clip metadata is already available; do not evaluate a frame until playback/scrub starts.
    if (!G.anims.empty()) { G.playing = false; G.curAnim = 0; G.lastFrame = -1; }
    if (G.optAutoTexture) autoLoadTexture(true);
    G.dirty = true;
}

static void loadFile(const std::string& path) {
    GLoadProfile = LoadProfile{};
    std::string ext;
    size_t d = path.find_last_of('.');
    if (d != std::string::npos) for (char c : path.substr(d + 1)) ext += (char)tolower((unsigned char)c);
    if (isTexturePath(path)) { loadTexture(path); return; }
    if (ext != "fbx" && ext != "obj" && ext != "stl" && ext != "gltf" && ext != "glb") { G.status = "Unsupported format: ." + ascii(ext.c_str()); G.dirty = true; return; }

    const auto readBegin = LoadClock::now();
    RawBuffer data;
    if (!readFile(path, data)) { G.status = "Cannot open file"; G.dirty = true; return; }
    GLoadProfile.fileReadMs = loadElapsedMs(readBegin, LoadClock::now());

    const auto clearBegin = LoadClock::now();
    clearModel();
    GLoadProfile.clearMs = loadElapsedMs(clearBegin, LoadClock::now());
    G.status.clear();
    G.statusUntil = 0.0;
    G.modelPath = path;
    G.modelExt = ext;

    std::string err;
    bool ok = false;
    try {
        if (ext == "fbx") ok = loadFBX(data, err);
        else if (ext == "obj") ok = loadOBJ(data, err);
        else { const auto begin = LoadClock::now(); if (ext == "stl")ok = loadSTL(data, err); else { G.isGltf = true; ok = gltf_fast::load(data, path, err); } GLoadProfile.meshBuildMs = loadElapsedMs(begin, LoadClock::now()); }
    }
    catch (const std::exception& e) { err = e.what(); }
    size_t s = path.find_last_of("/\\");
    std::string name = path.substr(s == std::string::npos ? 0 : s + 1);
    if (!ok) { clearModel(); G.status = err; G.fileName.clear(); glfwSetWindowTitle(G.win, "OnePeek 3D"); G.dirty = true; logLoadProfile(ext.c_str()); return; }
    G.fileName = name;
    glfwSetWindowTitle(G.win, ("OnePeek 3D - " + name).c_str());

    const auto finalizeBegin = LoadClock::now();
    finalizeModel();
    GLoadProfile.finalizeMs = loadElapsedMs(finalizeBegin, LoadClock::now());
    logLoadProfile(ext.c_str());
}

// ------------------------------------------------------------------ rendering
static void drawGridAndAxes() {
    static std::vector<float> minor;
    if (minor.empty()) {
        for (float t = -GRID_RANGE; t <= GRID_RANGE + 1e-4f; t += GRID_STEP) {
            if (std::fabs(t) < 1e-4f) continue;
            minor.insert(minor.end(), { t, 0, -GRID_RANGE, t, 0, GRID_RANGE });
            minor.insert(minor.end(), { -GRID_RANGE, 0, t, GRID_RANGE, 0, t });
        }
    }
    glDisable(GL_LIGHTING);
    glLineWidth(1.f);
    glColor3ub(70, 72, 78);
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(3, GL_FLOAT, 0, minor.data());
    glDrawArrays(GL_LINES, 0, (GLsizei)(minor.size() / 3));
    glDisableClientState(GL_VERTEX_ARRAY);
    glLineWidth(2.f);
    glBegin(GL_LINES);
    glColor3ub(190, 60, 60);  glVertex3f(-GRID_RANGE, 0, 0); glVertex3f(GRID_RANGE, 0, 0);   // X axis
    glColor3ub(60, 100, 200); glVertex3f(0, 0, -GRID_RANGE); glVertex3f(0, 0, GRID_RANGE);   // Z axis
    glEnd();
    glLineWidth(1.f);
}

static void drawArmature() {
    if (G.boneNode.empty()) return;
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glLineWidth(2.f);
    glColor3ub(255, 190, 60);
    glBegin(GL_LINES);
    for (auto& s : G.boneSeg) {
        glVertex3fv(&G.bonePos[(size_t)s.first * 3]);
        glVertex3fv(&G.bonePos[(size_t)s.second * 3]);
    }
    glEnd();
    glPointSize(5.f);
    glColor3ub(255, 240, 160);
    glBegin(GL_POINTS);
    for (size_t i = 0; i < G.boneNode.size(); i++) glVertex3fv(&G.bonePos[i * 3]);
    glEnd();
    glEnable(GL_DEPTH_TEST);
    glLineWidth(1.f);
}

static void drawGizmo(int w, int h) {
    float S = G.S, R = 34 * S, M = 10 * S;
    float cx = M + R + 8 * S, cy = h - M - R - 8 * S;
    float yaw = G.cam.yaw * D2R, pit = G.cam.pitch * D2R;
    float cyw = cosf(-yaw), syw = sinf(-yaw), cp = cosf(pit), sp = sinf(pit);
    struct A { float x, y, z; uint8_t r, g, b; const char* n; float sx, sy, sz; };
    A ax[3] = { { 1, 0, 0, 230, 70, 70, "X" },{ 0, 1, 0, 110, 200, 70, "Y" },{ 0, 0, 1, 70, 120, 230, "Z" } };
    for (auto& a : ax) {
        float x1 = a.x * cyw + a.z * syw;
        float z1 = -a.x * syw + a.z * cyw;
        float y2 = a.y * cp - z1 * sp;
        float z2 = a.y * sp + z1 * cp;
        a.sx = x1; a.sy = y2; a.sz = z2;
    }
    std::sort(ax, ax + 3, [](const A& a, const A& b) { return a.sz < b.sz; });
    glLineWidth(2.f);
    for (auto& a : ax) {
        float ex = cx + a.sx * R * 0.8f, ey = cy - a.sy * R * 0.8f;
        glColor3ub(a.r, a.g, a.b);
        glBegin(GL_LINES); glVertex2f(cx, cy); glVertex2f(ex, ey); glEnd();
        float s = 10 * S;
        rectFill(ex - s / 2, ey - s / 2, s, s, a.r, a.g, a.b, 255);
        std::string n = a.n;
        drawText(ex - textW(n) / 2, ey - 4 * S, n, 20, 20, 20);
    }
    glLineWidth(1.f);
}

static void drawHelp(int w, int h) {
    struct Row { const char* key; const char* desc; };
    static const Row rows[] = {
        { "Left drag",    "Orbit (around pivot)" },
        { "Right drag",   "Pan" },
        { "Wheel",        "Zoom" },
        { "Num1",         "Front view" },
        { "Num2",         "Top view" },
        { "Num3",         "Right view" },
        { "Num4",         "Left view" },
        { "Num5",         "Perspective / Orthographic" },
        { "Num0",         "Reset view" },
        { "Home",         "Fit all meshes in view" },
        { "P",            "Bottom center / original origin" },
        { "T",            "Load texture" },
        { "Shift+T",      "Clear texture" },
        { "Shift+A",      "Toggle armature" },
        { "E",            "Toggle wireframe edges" },
        { "I",            "Cycle info display" },
        { "F2",           "Toggle FXAA" },
        { "Space",        "Play / Pause animation" },
        { "Left",         "Step -1 frame" },
        { "Right",        "Step +1 frame" },
        { "Up",           "First frame" },
        { "Down",         "Last frame" },
        { ",",            "Speed -0.1x" },
        { ".",            "Speed +0.1x" },
        { "/",            "Reset speed (1.0x)" },
        { "O",            "Options" },
        { "~",            "Toggle this help" },
        { "F1",           "Toggle this help" },
    };
    const int n = (int)(sizeof(rows) / sizeof(rows[0]));
    float S = G.S, pad = 12 * S, lh = 12 * S, gap = 18 * S;
    float kw = 0, dw = 0;
    for (int i = 0; i < n; i++) {
        kw = std::max(kw, textW(rows[i].key));
        dw = std::max(dw, textW(rows[i].desc));
    }
    float bw = pad * 2 + kw + gap + dw;
    float bh = pad * 2 + (n + 1.5f) * lh;
    float x = (w - bw) / 2, y = (h - bh) / 2;
    rectFill(x, y, bw, bh, 15, 16, 20, 232);
    drawText(x + pad, y + pad, "SHORTCUTS", 255, 200, 90);
    float colX = x + pad + kw + gap;
    for (int i = 0; i < n; i++) {
        float ry = y + pad + (i + 1.5f) * lh;
        if (i & 1) rectFill(x + pad * 0.5f, ry - 1.5f * S, bw - pad, lh, 255, 255, 255, 8);
        drawText(x + pad, ry, rows[i].key, 170, 215, 255);
        drawText(colX, ry, rows[i].desc, 220, 222, 230);
    }
}

struct OptL { float x, y, w, h, pad, lh, rowW, rowY[4]; };
static OptL OL;

static void calcOptUI(int w, int h) {
    float S = G.S;
    OL.pad = 12 * S;
    OL.lh = 18 * S;
    float mw = std::max(textW("[x] Auto-load texture"), textW("Click to toggle   O / Esc : close"));
    mw = std::max(mw, textW("[x] Save window size"));
    OL.rowW = mw + 8 * S;
    OL.w = OL.rowW + OL.pad * 2;
    OL.h = OL.pad * 2 + OL.lh * 6.2f;
    OL.x = (w - OL.w) * 0.5f;
    OL.y = (h - OL.h) * 0.5f;
    for (int i = 0; i < 4; ++i) OL.rowY[i] = OL.y + OL.pad + (i + 1.3f) * OL.lh;
}

static void drawOptions(int w, int h) {
    calcOptUI(w, h);
    float S = G.S;
    rectFill(OL.x, OL.y, OL.w, OL.h, 15, 16, 20, 235);
    drawText(OL.x + OL.pad, OL.y + OL.pad, "OPTIONS", 255, 200, 90);
    const char* labels[4] = { "Auto-load texture", "Show armature", "Bottom center", "Save window size" };
    const bool vals[4] = { G.optAutoTexture, G.optShowArmature, G.optBottomCenter, G.optSaveWinSize };
    for (int i = 0; i < 4; ++i) {
        float rx = OL.x + OL.pad, ry = OL.rowY[i];
        if (inR(G.mx, G.my, rx, ry, OL.rowW, OL.lh)) rectFill(rx, ry, OL.rowW, OL.lh, 55, 62, 78, 220);
        std::string txt = std::string(vals[i] ? "[x] " : "[ ] ") + labels[i];
        drawText(rx + 4 * S, ry + 3 * S, txt, vals[i] ? 235 : 195, vals[i] ? 240 : 200, vals[i] ? 245 : 210);
    }
    drawText(OL.x + OL.pad, OL.y + OL.h - OL.pad - 11 * S, "Click to toggle   O / Esc : close", 140, 145, 155);
}

// Multiply two OpenGL column-major 4x4 matrices: out = a * b.
// The output may not alias either input.
static void multiplyMat4ColumnMajor(GLfloat out[16], const GLfloat a[16], const GLfloat b[16]) {
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            out[col * 4 + row] =
                a[0 * 4 + row] * b[col * 4 + 0] +
                a[1 * 4 + row] * b[col * 4 + 1] +
                a[2 * 4 + row] * b[col * 4 + 2] +
                a[3 * 4 + row] * b[col * 4 + 3];
        }
    }
}

// Build the inverse-transpose of the upper-left 3x3 model-view matrix.
// This avoids relying on GL_NORMAL_MATRIX, which is not declared by some
// legacy Windows OpenGL headers (the OpenGL 1.1 gl.h shipped with Windows).
static void normalMatrixFromMV(const GLfloat* mv, GLfloat out[9]) {

    // OpenGL matrices are column-major. Name the upper-left 3x3 by row/column.
    const double a00 = mv[0], a01 = mv[4], a02 = mv[8];
    const double a10 = mv[1], a11 = mv[5], a12 = mv[9];
    const double a20 = mv[2], a21 = mv[6], a22 = mv[10];

    // Cofactor matrix = inverse-transpose(A) * determinant(A).
    const double c00 = a11 * a22 - a12 * a21;
    const double c01 = a12 * a20 - a10 * a22;
    const double c02 = a10 * a21 - a11 * a20;
    const double c10 = a02 * a21 - a01 * a22;
    const double c11 = a00 * a22 - a02 * a20;
    const double c12 = a01 * a20 - a00 * a21;
    const double c20 = a01 * a12 - a02 * a11;
    const double c21 = a02 * a10 - a00 * a12;
    const double c22 = a00 * a11 - a01 * a10;

    const double det = a00 * c00 + a01 * c01 + a02 * c02;
    if (std::fabs(det) < 1.0e-20) {
        // Degenerate model-view transform: use identity as a safe fallback.
        out[0] = 1.0f; out[1] = 0.0f; out[2] = 0.0f;
        out[3] = 0.0f; out[4] = 1.0f; out[5] = 0.0f;
        out[6] = 0.0f; out[7] = 0.0f; out[8] = 1.0f;
        return;
    }

    const double invDet = 1.0 / det;
    // Store column-major for glUniformMatrix3fv(..., GL_FALSE, ...).
    out[0] = (GLfloat)(c00 * invDet);
    out[1] = (GLfloat)(c10 * invDet);
    out[2] = (GLfloat)(c20 * invDet);
    out[3] = (GLfloat)(c01 * invDet);
    out[4] = (GLfloat)(c11 * invDet);
    out[5] = (GLfloat)(c21 * invDet);
    out[6] = (GLfloat)(c02 * invDet);
    out[7] = (GLfloat)(c12 * invDet);
    out[8] = (GLfloat)(c22 * invDet);
}

// The camera is known on the CPU, so the matrices are built here once per frame instead of reading them back
// with glGetFloatv for every skinned mesh (readbacks can stall the driver). Mirrors render()'s GL matrix setup:
//   projection = glFrustum / glOrtho,  modelview = T(px,py,-dist) * Rx(pitch) * Ry(-yaw) * T(-pivot)
static GLfloat gSkinMvp[16] = {};
static GLfloat gSkinNormal[9] = {};

static void mat4Translate(float* o, float x, float y, float z) { ident(o); o[12] = x; o[13] = y; o[14] = z; }
static void mat4RotateX(float* o, float deg) { const float r = deg * D2R, c = cosf(r), s = sinf(r); ident(o); o[5] = c; o[6] = s; o[9] = -s; o[10] = c; }
static void mat4RotateY(float* o, float deg) { const float r = deg * D2R, c = cosf(r), s = sinf(r); ident(o); o[0] = c; o[2] = -s; o[8] = s; o[10] = c; }

static void computeSkinFrameMatrices(const Cam& c, float zn, float zf, float th, float asp) {
    GLfloat P[16] = {};
    if (c.ortho) {
        const float hh = c.dist * th, hw = hh * asp;
        P[0] = 1.f / hw; P[5] = 1.f / hh; P[10] = -1.f / zf; P[15] = 1.f;
    }
    else {
        const float t = zn * th, r = t * asp;
        P[0] = zn / r; P[5] = zn / t; P[10] = -(zf + zn) / (zf - zn); P[11] = -1.f; P[14] = -2.f * zf * zn / (zf - zn);
    }
    GLfloat T1[16], RX[16], RY[16], T2[16], A[16], B[16], MV[16];
    mat4Translate(T1, c.px, c.py, -c.dist);
    mat4RotateX(RX, c.pitch);
    mat4RotateY(RY, -c.yaw);
    mat4Translate(T2, -G.pivot[0], -G.pivot[1], -G.pivot[2]);
    multiplyMat4ColumnMajor(A, T1, RX);
    multiplyMat4ColumnMajor(B, A, RY);
    multiplyMat4ColumnMajor(MV, B, T2);
    multiplyMat4ColumnMajor(gSkinMvp, P, MV);
    normalMatrixFromMV(MV, gSkinNormal);
}

static void drawGpuSkinnedMesh(Mesh& m, bool wireframe = false) {
    if (!gGpuSkinReady || !m.gpuSkinned || !m.vbo || (!m.nonIndexed && !m.ibo) || !m.skinVbo) return;
    const size_t boneCount = m.boneM.size() / 12;
    if (boneCount == 0 || boneCount > MAX_GPU_BONES) return;

    pglUseProgram(gSkinProgram);
    const GLuint texId = m.tex ? m.tex : G.manualTexture;
    const bool textured = !wireframe && texId && m.uvVbo && skinUniform1i;
    if (skinUniform1i) {
        skinUniform1i(gSkinTextureLoc, 0);
        skinUniform1i(gSkinTexturedLoc, textured ? 1 : 0);
        if (gSkinWireframeLoc >= 0) skinUniform1i(gSkinWireframeLoc, wireframe ? 1 : 0);
    }
    if (textured)glBindTexture(GL_TEXTURE_2D, texId);
    pglUniformMatrix4fv(gSkinMvpLoc, 1, GL_FALSE, gSkinMvp);
    pglUniformMatrix3fv(gSkinNormalLoc, 1, GL_FALSE, gSkinNormal);

    // Bone matrices: per-mesh UBO, uploaded only when the pose changed since the last upload
    // (orbiting / zooming a paused or cached character uploads nothing).
    const size_t boneBytes = boneCount * 12 * sizeof(float);
    const GLuint ubo = m.ubo ? m.ubo : gSkinUbo;
    pglBindBuffer(GL_UNIFORM_BUFFER_, ubo);
    if (ubo == gSkinUbo || m.uboShadow.size() != m.boneM.size() ||
        std::memcmp(m.uboShadow.data(), m.boneM.data(), boneBytes) != 0) {
        // 3-column + translation matrices -> three vec4 rows per bone (std140 block layout)
        for (size_t b = 0; b < boneCount; ++b) {
            const float* M = m.boneM.data() + b * 12;
            float* R = gGpuBoneRows + b * 12;
            R[0] = M[0]; R[1] = M[3]; R[2] = M[6]; R[3] = M[9];
            R[4] = M[1]; R[5] = M[4]; R[6] = M[7]; R[7] = M[10];
            R[8] = M[2]; R[9] = M[5]; R[10] = M[8]; R[11] = M[11];
        }
        pglBufferSubData(GL_UNIFORM_BUFFER_, 0, (GLsizeiptrLocal)boneBytes, gGpuBoneRows);
        if (ubo != gSkinUbo) m.uboShadow = m.boneM;
    }
    pglBindBufferBase(GL_UNIFORM_BUFFER_, 0, ubo);

    pglBindBuffer(GL_ARRAY_BUFFER, m.vbo);
    pglEnableVertexAttribArray(0);
    pglEnableVertexAttribArray(1);
    pglEnableVertexAttribArray(2);
    pglVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vtx), (const void*)offsetof(Vtx, p));
    pglVertexAttribPointer(1, 3, GL_BYTE, GL_TRUE, sizeof(Vtx), (const void*)offsetof(Vtx, n));
    pglVertexAttribPointer(2, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(Vtx), (const void*)offsetof(Vtx, c));

    if (textured) { pglBindBuffer(GL_ARRAY_BUFFER, m.uvVbo); pglEnableVertexAttribArray(5); pglVertexAttribPointer(5, 2, GL_FLOAT, GL_FALSE, 0, (const void*)0); }
    pglBindBuffer(GL_ARRAY_BUFFER, m.skinVbo);
    pglEnableVertexAttribArray(3);
    pglEnableVertexAttribArray(4);
    pglVertexAttribPointer(3, 4, GL_UNSIGNED_SHORT, GL_FALSE, sizeof(Inf), (const void*)offsetof(Inf, b));
    pglVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, sizeof(Inf), (const void*)offsetof(Inf, w));

    if (m.nonIndexed) {
        pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
        glDrawArrays(GL_TRIANGLES, 0, (GLsizei)m.drawCount);
    }
    else {
        pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ibo);
        glDrawElements(GL_TRIANGLES, (GLsizei)m.idxCount, GL_UNSIGNED_INT, (const void*)0);
    }

    if (textured) { pglDisableVertexAttribArray(5); glBindTexture(GL_TEXTURE_2D, 0); }
    pglDisableVertexAttribArray(4);
    pglDisableVertexAttribArray(3);
    pglDisableVertexAttribArray(2);
    pglDisableVertexAttribArray(1);
    pglDisableVertexAttribArray(0);
    pglBindBuffer(GL_ARRAY_BUFFER, 0);
    pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    pglBindBuffer(GL_UNIFORM_BUFFER_, 0);
    pglUseProgram(0);
}

// Single-sample scene FBO + a lightweight directional FXAA pass.
// This is deliberately independent of skinning and of the model loaders.
// Only the 3D scene is filtered: text and the 2D UI are drawn afterwards.
static constexpr GLenum FX_FRAMEBUFFER = 0x8D40;
static constexpr GLenum FX_RENDERBUFFER = 0x8D41;
static constexpr GLenum FX_COLOR_ATTACHMENT0 = 0x8CE0;
static constexpr GLenum FX_DEPTH_ATTACHMENT = 0x8D00;
static constexpr GLenum FX_FRAMEBUFFER_COMPLETE = 0x8CD5;
static constexpr GLenum FX_DEPTH_COMPONENT24 = 0x81A6;
static constexpr GLenum FX_RGBA8 = 0x8058;
static constexpr GLenum FX_CLAMP_TO_EDGE = 0x812F;
static constexpr GLenum FX_MAX_RENDERBUFFER_SIZE = 0x84E8;
static constexpr GLenum FX_TEXTURE0 = 0x84C0;

static void (APIENTRY* fxGenFramebuffers)(GLsizei, GLuint*) = nullptr;
static void (APIENTRY* fxDeleteFramebuffers)(GLsizei, const GLuint*) = nullptr;
static void (APIENTRY* fxBindFramebuffer)(GLenum, GLuint) = nullptr;
static GLenum(APIENTRY* fxCheckFramebufferStatus)(GLenum) = nullptr;
static void (APIENTRY* fxFramebufferTexture2D)(GLenum, GLenum, GLenum, GLuint, GLint) = nullptr;
static void (APIENTRY* fxGenRenderbuffers)(GLsizei, GLuint*) = nullptr;
static void (APIENTRY* fxDeleteRenderbuffers)(GLsizei, const GLuint*) = nullptr;
static void (APIENTRY* fxBindRenderbuffer)(GLenum, GLuint) = nullptr;
static void (APIENTRY* fxRenderbufferStorage)(GLenum, GLenum, GLsizei, GLsizei) = nullptr;
static void (APIENTRY* fxFramebufferRenderbuffer)(GLenum, GLenum, GLenum, GLuint) = nullptr;
static void (APIENTRY* fxActiveTexture)(GLenum) = nullptr;
static void (APIENTRY* fxUniform1i)(GLint, GLint) = nullptr;
static void (APIENTRY* fxUniform2f)(GLint, GLfloat, GLfloat) = nullptr;

static struct {
    bool enabled = true;
    GLuint program = 0, fbo = 0, color = 0, depth = 0;
    GLint sceneLoc = -1, inverseSizeLoc = -1;
    int width = 0, height = 0, failedWidth = 0, failedHeight = 0;
} FX;

static const char* FXAA_VS = R"GLSL(#version 330 compatibility
out vec2 uv;
void main() {
    // Fullscreen triangle: no vertex buffer, no additional mesh processing.
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    uv = p;
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)GLSL";

static const char* FXAA_FS = R"GLSL(#version 330 compatibility
uniform sampler2D uScene;
uniform vec2 uInvSize;
in vec2 uv;
out vec4 fragColor;
float luma(vec3 rgb) { return dot(rgb, vec3(0.299, 0.587, 0.114)); }
void main() {
    vec3 m = texture(uScene, uv).rgb;
    float lm = luma(m);
    float nw = luma(texture(uScene, uv + vec2(-1.0,  1.0) * uInvSize).rgb);
    float ne = luma(texture(uScene, uv + vec2( 1.0,  1.0) * uInvSize).rgb);
    float sw = luma(texture(uScene, uv + vec2(-1.0, -1.0) * uInvSize).rgb);
    float se = luma(texture(uScene, uv + vec2( 1.0, -1.0) * uInvSize).rgb);
    float lo = min(lm, min(min(nw, ne), min(sw, se)));
    float hi = max(lm, max(max(nw, ne), max(sw, se)));
    // Skip low-contrast areas rather than blurring the whole image.
    if (hi - lo < max(0.0312, hi * 0.125)) {
        fragColor = vec4(m, 1.0);
        return;
    }
    vec2 dir = vec2(-(nw + ne - sw - se), nw + sw - ne - se);
    float reduce = max((nw + ne + sw + se) * (0.25 / 8.0), 1.0 / 128.0);
    dir = clamp(dir / (min(abs(dir.x), abs(dir.y)) + reduce),
                vec2(-8.0), vec2(8.0)) * uInvSize;
    vec3 a = 0.5 * (texture(uScene, uv - dir / 6.0).rgb +
                    texture(uScene, uv + dir / 6.0).rgb);
    vec3 b = a * 0.5 + 0.25 * (texture(uScene, uv - dir * 0.5).rgb +
                              texture(uScene, uv + dir * 0.5).rgb);
    float lb = luma(b);
    fragColor = vec4((lb < lo || lb > hi) ? a : b, 1.0);
}
)GLSL";

static void destroyFxaaTargets() {
    if (FX.fbo) fxDeleteFramebuffers(1, &FX.fbo);
    if (FX.depth) fxDeleteRenderbuffers(1, &FX.depth);
    if (FX.color) glDeleteTextures(1, &FX.color);
    FX.fbo = FX.depth = FX.color = 0;
    FX.width = FX.height = 0;
}

static void shutdownFxaa() {
    destroyFxaaTargets();
    if (FX.program) pglDeleteProgram(FX.program);
    FX.program = 0;
}

static GLuint compileFxaaShader(GLenum type, const char* source) {
    GLuint shader = pglCreateShader(type);
    if (!shader) return 0;
    pglShaderSource(shader, 1, &source, nullptr);
    pglCompileShader(shader);
    GLint ok = 0;
    pglGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[2048] = {};
        pglGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        OutputDebugStringA((std::string("[OnePeek3D] FXAA shader compile failed: ") + log + "\n").c_str());
        pglDeleteShader(shader);
        return 0;
    }
    return shader;
}

static void initFxaa() {
    // Do not depend on GPU skinning being enabled or on UBO support.
    if (!pglCreateShader) loadGpuSkinFunctions();
#define FX_LOAD(fn, name) fn = (decltype(fn))glfwGetProcAddress(name)
    FX_LOAD(fxGenFramebuffers, "glGenFramebuffers");
    FX_LOAD(fxDeleteFramebuffers, "glDeleteFramebuffers");
    FX_LOAD(fxBindFramebuffer, "glBindFramebuffer");
    FX_LOAD(fxCheckFramebufferStatus, "glCheckFramebufferStatus");
    FX_LOAD(fxFramebufferTexture2D, "glFramebufferTexture2D");
    FX_LOAD(fxGenRenderbuffers, "glGenRenderbuffers");
    FX_LOAD(fxDeleteRenderbuffers, "glDeleteRenderbuffers");
    FX_LOAD(fxBindRenderbuffer, "glBindRenderbuffer");
    FX_LOAD(fxRenderbufferStorage, "glRenderbufferStorage");
    FX_LOAD(fxFramebufferRenderbuffer, "glFramebufferRenderbuffer");
    FX_LOAD(fxActiveTexture, "glActiveTexture");
    FX_LOAD(fxUniform1i, "glUniform1i");
    FX_LOAD(fxUniform2f, "glUniform2f");
#undef FX_LOAD
    if (!fxGenFramebuffers || !fxDeleteFramebuffers || !fxBindFramebuffer ||
        !fxCheckFramebufferStatus || !fxFramebufferTexture2D || !fxGenRenderbuffers ||
        !fxDeleteRenderbuffers || !fxBindRenderbuffer || !fxRenderbufferStorage ||
        !fxFramebufferRenderbuffer || !fxActiveTexture || !fxUniform1i || !fxUniform2f ||
        !pglCreateShader || !pglShaderSource || !pglCompileShader || !pglGetShaderiv ||
        !pglGetShaderInfoLog || !pglDeleteShader || !pglCreateProgram || !pglAttachShader ||
        !pglLinkProgram || !pglGetProgramiv || !pglGetProgramInfoLog || !pglDeleteProgram ||
        !pglUseProgram || !pglGetUniformLocation) {
        OutputDebugStringA("[OnePeek3D] FXAA unavailable: OpenGL entry points missing. AA OFF.\n");
        return;
    }
    GLuint vs = compileFxaaShader(GL_VERTEX_SHADER, FXAA_VS);
    GLuint fs = compileFxaaShader(GL_FRAGMENT_SHADER, FXAA_FS);
    if (vs && fs) {
        FX.program = pglCreateProgram();
        if (FX.program) {
            pglAttachShader(FX.program, vs);
            pglAttachShader(FX.program, fs);
            pglLinkProgram(FX.program);
            GLint linked = 0;
            pglGetProgramiv(FX.program, GL_LINK_STATUS, &linked);
            if (!linked) {
                char log[2048] = {};
                pglGetProgramInfoLog(FX.program, sizeof(log), nullptr, log);
                OutputDebugStringA((std::string("[OnePeek3D] FXAA link failed: ") + log + "\n").c_str());
                shutdownFxaa();
            }
        }
    }
    if (vs) pglDeleteShader(vs);
    if (fs) pglDeleteShader(fs);
    if (FX.program) {
        FX.sceneLoc = pglGetUniformLocation(FX.program, "uScene");
        FX.inverseSizeLoc = pglGetUniformLocation(FX.program, "uInvSize");
        if (FX.sceneLoc < 0 || FX.inverseSizeLoc < 0) shutdownFxaa();
    }
    OutputDebugStringA(FX.program ? "[OnePeek3D] FXAA shader ready (F2 toggles AA); MSAA OFF.\n"
        : "[OnePeek3D] FXAA unavailable: shader initialization failed. AA OFF.\n");
}

static bool beginFxaaScene(int w, int h) {
    if (!FX.enabled || !FX.program || w <= 0 || h <= 0) return false;
    if (FX.fbo && FX.width == w && FX.height == h) {
        fxBindFramebuffer(FX_FRAMEBUFFER, FX.fbo);
        return true;
    }
    if (FX.failedWidth == w && FX.failedHeight == h) return false;
    // Reallocate only after an actual framebuffer-size change, not per frame.
    destroyFxaaTargets();
    GLint maxTexture = 0, maxRenderbuffer = 0;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxTexture);
    glGetIntegerv(FX_MAX_RENDERBUFFER_SIZE, &maxRenderbuffer);
    GLenum status = 0;
    if (w <= maxTexture && h <= maxTexture && w <= maxRenderbuffer && h <= maxRenderbuffer) {
        fxActiveTexture(FX_TEXTURE0);
        glGenTextures(1, &FX.color);
        glBindTexture(GL_TEXTURE_2D, FX.color);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, FX_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, FX_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, FX_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glBindTexture(GL_TEXTURE_2D, 0);
        fxGenRenderbuffers(1, &FX.depth);
        fxBindRenderbuffer(FX_RENDERBUFFER, FX.depth);
        fxRenderbufferStorage(FX_RENDERBUFFER, FX_DEPTH_COMPONENT24, w, h);
        fxBindRenderbuffer(FX_RENDERBUFFER, 0);
        fxGenFramebuffers(1, &FX.fbo);
        if (FX.fbo && FX.color && FX.depth) {
            fxBindFramebuffer(FX_FRAMEBUFFER, FX.fbo);
            fxFramebufferTexture2D(FX_FRAMEBUFFER, FX_COLOR_ATTACHMENT0, GL_TEXTURE_2D, FX.color, 0);
            fxFramebufferRenderbuffer(FX_FRAMEBUFFER, FX_DEPTH_ATTACHMENT, FX_RENDERBUFFER, FX.depth);
            glDrawBuffer(FX_COLOR_ATTACHMENT0);
            glReadBuffer(FX_COLOR_ATTACHMENT0);
            status = fxCheckFramebufferStatus(FX_FRAMEBUFFER);
            if (status == FX_FRAMEBUFFER_COMPLETE) {
                FX.width = w; FX.height = h;
                FX.failedWidth = FX.failedHeight = 0;
                char msg[160];
                snprintf(msg, sizeof(msg), "[OnePeek3D] FXAA active: %dx%d single-sample FBO.\n", w, h);
                OutputDebugStringA(msg);
                return true;
            }
        }
    }
    fxBindFramebuffer(FX_FRAMEBUFFER, 0);
    destroyFxaaTargets();
    FX.failedWidth = w; FX.failedHeight = h;
    char msg[180];
    snprintf(msg, sizeof(msg), "[OnePeek3D] FXAA FBO failed (%dx%d, status=0x%04x). AA OFF; retry on resize/F2.\n", w, h, (unsigned)status);
    OutputDebugStringA(msg);
    return false;
}

static void presentFxaaScene(int w, int h) {
    fxBindFramebuffer(FX_FRAMEBUFFER, 0);
    glViewport(0, 0, w, h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHTING);
    glDisable(GL_BLEND);
    // Existing mesh draw paths have released their client/generic arrays.
    // gl_VertexID supplies all three vertices in the compatibility context.
    fxActiveTexture(FX_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, FX.color);
    pglUseProgram(FX.program);
    fxUniform1i(FX.sceneLoc, 0);
    fxUniform2f(FX.inverseSizeLoc, 1.0f / w, 1.0f / h);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    pglUseProgram(0);
    glBindTexture(GL_TEXTURE_2D, 0);
    // The caller now draws the 2D overlay in the original window framebuffer.
}

static void toggleFxaa() {
    if (!FX.program) {
        OutputDebugStringA("[OnePeek3D] FXAA unavailable; AA OFF.\n");
        return;
    }
    FX.enabled = !FX.enabled;
    FX.failedWidth = FX.failedHeight = 0;
    if (!FX.enabled) destroyFxaaTargets();
    OutputDebugStringA(FX.enabled ? "[OnePeek3D] FXAA ON requested.\n" : "[OnePeek3D] FXAA OFF.\n");
}

static void beginPlanarUV(const Mesh& m) {
    int ax[3] = { 0,1,2 }; std::sort(ax, ax + 3, [&](int a, int b) {return m.hi[a] - m.lo[a] > m.hi[b] - m.lo[b]; });
    GLfloat plane[2][4] = {}; for (int i = 0; i < 2; ++i) { float d = std::max(m.hi[ax[i]] - m.lo[ax[i]], 1e-20f); plane[i][ax[i]] = 1.f / d; plane[i][3] = -m.lo[ax[i]] / d; }
    glTexGeni(GL_S, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR); glTexGeni(GL_T, GL_TEXTURE_GEN_MODE, GL_OBJECT_LINEAR);
    glTexGenfv(GL_S, GL_OBJECT_PLANE, plane[0]); glTexGenfv(GL_T, GL_OBJECT_PLANE, plane[1]); glEnable(GL_TEXTURE_GEN_S); glEnable(GL_TEXTURE_GEN_T);
}
static void endPlanarUV() { glDisable(GL_TEXTURE_GEN_S); glDisable(GL_TEXTURE_GEN_T); }
static void render() {
    int w, h;
    glfwGetFramebufferSize(G.win, &w, &h);
    if (w <= 0 || h <= 0) return;
    float sx, sy;
    glfwGetWindowContentScale(G.win, &sx, &sy);
    G.S = 1.5f * std::max(sx, 1.f);

    const bool useFxaa = beginFxaaScene(w, h);
    glViewport(0, 0, w, h);
    glClearColor(0.16f, 0.17f, 0.19f, 1.f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);

    const Cam& c = G.cam;
    float th = tanf(FOV_DEG * D2R * 0.5f), asp = (float)w / (float)h;
    float zn = std::max(c.dist * 0.02f, 0.001f), zf = c.dist * 50.f + 500.f;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    if (c.ortho) {
        float hh = c.dist * th, hw = hh * asp;
        glOrtho(-hw, hw, -hh, hh, -zf, zf);
    }
    else {
        float t = zn * th;
        glFrustum(-t * asp, t * asp, -t, t, zn, zf);
    }
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // headlight-style directional light (fixed in view space)
    const GLfloat lp[4] = { 0.4f, 0.7f, 1.f, 0.f };
    const GLfloat la[4] = { 0.30f, 0.30f, 0.32f, 1.f };
    const GLfloat ld[4] = { 0.85f, 0.85f, 0.85f, 1.f };
    glLightfv(GL_LIGHT0, GL_POSITION, lp);
    glLightfv(GL_LIGHT0, GL_AMBIENT, la);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, ld);

    glTranslatef(c.px, c.py, -c.dist);
    glRotatef(c.pitch, 1, 0, 0);
    glRotatef(-c.yaw, 0, 1, 0);

    drawGridAndAxes();
    glPushMatrix();
    glTranslatef(-G.pivot[0], -G.pivot[1], -G.pivot[2]);
    computeSkinFrameMatrices(c, zn, zf, th, asp);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
    glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, 1);
    glEnable(GL_NORMALIZE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.f, 1.f);
    for (auto& m : G.meshes) {
        const GLuint texId = m.tex ? m.tex : G.manualTexture;
        if (m.skinned && m.gpuSkinned) {
            drawGpuSkinnedMesh(m);
        }
        else if (m.skinned) {
            bool tex = texId && m.hasUV && !m.uv.empty();
            if (tex) { glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, texId); glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE); }
            drawVerts(m.out.data(), m.idx.data(), m.idx.size(), m.nonIndexed, m.drawCount, m.uv.empty() ? nullptr : m.uv[0].data(), tex);
            if (tex) { glDisable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, 0); }
        }
        else if (m.vbo && (m.ibo || m.nonIndexed)) {
            glPushMatrix();
            if (m.nodeId >= 0) glMultMatrixf(m.nodeM);
            pglBindBuffer(GL_ARRAY_BUFFER, m.vbo);
            if (!m.nonIndexed) pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ibo);
            glEnableClientState(GL_VERTEX_ARRAY);
            glEnableClientState(GL_NORMAL_ARRAY);
            const bool tex = texId && (m.uvVbo || m.projectUV);
            if (tex) { glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, texId); glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE); glColor4ub(255, 255, 255, 255); }
            else glEnableClientState(GL_COLOR_ARRAY);
            glVertexPointer(3, GL_FLOAT, sizeof(Vtx), (const void*)offsetof(Vtx, p));
            glNormalPointer(GL_BYTE, sizeof(Vtx), (const void*)offsetof(Vtx, n));
            glColorPointer(4, GL_UNSIGNED_BYTE, sizeof(Vtx), (const void*)offsetof(Vtx, c));
            if (tex && m.uvVbo) { pglBindBuffer(GL_ARRAY_BUFFER, m.uvVbo); glEnableClientState(GL_TEXTURE_COORD_ARRAY); glTexCoordPointer(2, GL_FLOAT, 0, (const void*)0); }
            if (tex && m.projectUV)beginPlanarUV(m);
            if (m.nonIndexed) glDrawArrays(GL_TRIANGLES, 0, (GLsizei)m.drawCount);
            else glDrawElements(GL_TRIANGLES, (GLsizei)m.idxCount, GL_UNSIGNED_INT, (const void*)0);
            if (tex) { if (m.projectUV)endPlanarUV(); glDisableClientState(GL_TEXTURE_COORD_ARRAY); glDisable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, 0); }
            glDisableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_NORMAL_ARRAY);
            glDisableClientState(GL_VERTEX_ARRAY);
            pglBindBuffer(GL_ARRAY_BUFFER, 0);
            pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
            glPopMatrix();
        }
        else if (m.list) {
            glPushMatrix();
            if (m.nodeId >= 0) glMultMatrixf(m.nodeM);
            bool tex = texId && m.hasUV;
            if (tex) { glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, texId); glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE); }
            if (tex && m.projectUV)beginPlanarUV(m);
            glCallList(m.list);
            if (tex) { if (m.projectUV)endPlanarUV(); glDisable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, 0); }
            glPopMatrix();
        }
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_NORMALIZE);
    glDisable(GL_COLOR_MATERIAL);
    glDisable(GL_LIGHTING);

    if (G.showEdges) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        glLineWidth(1.f);
        glColor4ub(22, 25, 32, 255);
        for (auto& m : G.meshes) {
            if (m.skinned && m.gpuSkinned) {
                drawGpuSkinnedMesh(m, true);
            }
            else if (m.skinned) {
                const size_t count = m.nonIndexed ? m.drawCount : m.idx.size();
                if (!m.out.empty() && count > 0 && count <= (size_t)INT32_MAX) {
                    glEnableClientState(GL_VERTEX_ARRAY);
                    glVertexPointer(3, GL_FLOAT, sizeof(Vtx), m.out[0].p);
                    if (m.nonIndexed) glDrawArrays(GL_TRIANGLES, 0, (GLsizei)count);
                    else if (!m.idx.empty()) glDrawElements(GL_TRIANGLES, (GLsizei)count, GL_UNSIGNED_INT, m.idx.data());
                    glDisableClientState(GL_VERTEX_ARRAY);
                }
            }
            else if (m.vbo && (m.ibo || m.nonIndexed)) {
                glPushMatrix();
                if (m.nodeId >= 0) glMultMatrixf(m.nodeM);
                pglBindBuffer(GL_ARRAY_BUFFER, m.vbo);
                if (!m.nonIndexed) pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ibo);
                glEnableClientState(GL_VERTEX_ARRAY);
                glVertexPointer(3, GL_FLOAT, sizeof(Vtx), (const void*)offsetof(Vtx, p));
                if (m.nonIndexed) glDrawArrays(GL_TRIANGLES, 0, (GLsizei)m.drawCount);
                else glDrawElements(GL_TRIANGLES, (GLsizei)m.idxCount, GL_UNSIGNED_INT, (const void*)0);
                glDisableClientState(GL_VERTEX_ARRAY);
                pglBindBuffer(GL_ARRAY_BUFFER, 0);
                pglBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
                glPopMatrix();
            }
            else if (m.list) {
                glPushMatrix();
                if (m.nodeId >= 0) glMultMatrixf(m.nodeM);
                glCallList(m.list);
                glPopMatrix();
            }
        }
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }

    if (G.showArm) drawArmature();
    glPopMatrix();

    if (useFxaa) presentFxaaScene(w, h);

    // ---- 2D overlay (unfiltered, crisp text)
    glDisable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, w, h, 0, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    drawGizmo(w, h);

    float S = G.S, M = 10 * S, y = M;
    if (!G.fileName.empty()) {
        if (G.infoMode != 0) {
            drawText(M, y, G.fileName, 235, 235, 240); y += 12 * S;
            bool compact = (G.infoMode == 1);
            std::string trisStr = formatCount(G.tris, compact);
            std::string vertsStr = formatCount(G.verts, compact);
            char b[160];
            snprintf(b, sizeof(b), "Tris %s  Verts %s  %s%s", trisStr.c_str(), vertsStr.c_str(),
                G.cam.ortho ? "Ortho" : "Persp", G.boneNode.empty() ? "" : (G.showArm ? "  Armature ON" : "  Armature OFF"));
            drawText(M, y, b, 150, 155, 165); y += 12 * S;
        }
    }
    else {
        drawText(M, y, "Drop FBX / OBJ / STL / glTF / GLB here", 235, 235, 240); y += 12 * S;
    }
    if (G.infoMode != 0 && !G.textureName.empty()) { drawText(M, y, "Texture: " + G.textureName, 175, 185, 195); y += 12 * S; }
    if (!G.status.empty()) drawText(M, y, G.status, 255, 110, 110);

    // animation selector (bottom-right)
    if (!G.anims.empty()) {
        calcUI(w, h);
        const Anim& a = G.anims[std::max(G.curAnim, 0)];
        if (G.listOpen) {
            int maxS = std::max(0, (int)G.anims.size() - L.vis);
            G.listScroll = std::max(0, std::min(G.listScroll, maxS));
            rectFill(L.bx, L.ly - 2 * S, L.bw, L.vis * L.ih + 4 * S, 18, 19, 23, 235);
            for (int i = 0; i < L.vis; i++) {
                int ai = G.listScroll + i;
                float iy = L.ly + i * L.ih;
                bool hov = inR(G.mx, G.my, L.bx, iy, L.bw, L.ih);
                if (ai == G.curAnim) rectFill(L.bx, iy, L.bw, L.ih, 70, 90, 140, 230);
                else if (hov) rectFill(L.bx, iy, L.bw, L.ih, 55, 58, 68, 230);
                drawText(L.bx + 5 * S, iy + 3.5f * S, fitText(G.anims[ai].name, L.bw - 10 * S), 225, 228, 235);
            }
        }
        int frame = std::max(G.lastFrame, 0);
        if (G.timelineVisible) {
            float f = a.frames > 1 ? float(frame) / float(a.frames - 1) : 0; f = std::clamp(f, 0.f, 1.f);
            rectFill(L.tx, L.ty, L.tw, L.th, 44, 47, 56, 245);
            rectFill(L.tx, L.ty, L.tw * f, L.th, 70, 132, 205, 245);
            if (a.frames > 1 && L.tw / (a.frames - 1) * 5.f >= 2.f) {
                for (int k = 5; k < a.frames - 1; k += 5) {
                    float tx = L.tx + L.tw * (float(k) / float(a.frames - 1));
                    rectFill(tx, L.ty + L.th * 0.55f, 1.f, L.th * 0.45f, 220, 228, 240, 95);
                }
            }
            rectFill(L.tx + std::min(std::max(0.f, L.tw - 3 * S), L.tw * f), L.ty, 3 * S, L.th, 230, 235, 245, 255);
            char t[96]; snprintf(t, sizeof(t), "%d / %d   %.2fs", frame + 1, a.frames, std::min(a.t1 - a.t0, frame / G.fps)); drawText(L.tx + 4 * S, L.ty + 3 * S, t, 245, 245, 250);
        }
        char fb[96];
        snprintf(fb, sizeof(fb), "Frame %d / %d  %.1fx  %s", frame + 1, a.frames, G.animSpeed, G.playing ? "Playing" : "Paused");
        std::string fs = fb;
        drawText(L.bx + L.bw - textW(fs), L.sy + 3 * S, fs, 170, 175, 185);
        bool bh = inR(G.mx, G.my, L.bx, L.by, L.bw, L.bh);
        rectFill(L.bx, L.by, L.bw, L.bh, bh ? 60 : 44, bh ? 64 : 47, bh ? 76 : 56, 240);
        drawText(L.bx + 5 * S, L.by + 4 * S, fitText(a.name, L.bw - 24 * S), 235, 235, 240);
        drawText(L.bx + L.bw - 12 * S, L.by + 4 * S, G.listOpen ? "^" : "v", 235, 235, 240);
    }

    if (G.showHelp) drawHelp(w, h);
    if (G.showOptions) drawOptions(w, h);
    glDisable(GL_BLEND);
}

// ------------------------------------------------------------------ input
static void toFb(double x, double y, double& ox, double& oy) {
    int ww, wh, fw, fh;
    glfwGetWindowSize(G.win, &ww, &wh);
    glfwGetFramebufferSize(G.win, &fw, &fh);
    ox = ww > 0 ? x * fw / ww : x;
    oy = wh > 0 ? y * fh / wh : y;
}

static void numView(int k) {
    if (G.lastNum == k) {          // pressed twice -> back to previous view
        G.cam = G.prevCam;
        G.lastNum = -1;
    }
    else {
        G.prevCam = G.cam;
        switch (k) {
        case 1: G.cam.yaw = 0;   G.cam.pitch = 0;  break;   // front
        case 2: G.cam.yaw = 0;   G.cam.pitch = 90; break;   // top
        case 3: G.cam.yaw = 90;  G.cam.pitch = 0;  break;   // right
        case 4: G.cam.yaw = -90; G.cam.pitch = 0;  break;   // left
        case 5: G.cam.ortho = !G.cam.ortho;        break;
        case 0: G.cam = G.defCam;                  break;
        }
        G.lastNum = k;
    }
    G.dirty = true;
}

static void fitView(bool initialBounds) {
    if (G.meshes.empty()) { G.cam = G.defCam; G.lastNum = -1; G.dirty = true; return; }
    int w = 1, h = 1;
    glfwGetFramebufferSize(G.win, &w, &h);
    float asp = (float)std::max(w, 1) / (float)std::max(h, 1);
    float th = tanf(FOV_DEG * D2R * 0.5f);

    float yaw = G.cam.yaw * D2R, pit = G.cam.pitch * D2R;
    float cy = cosf(-yaw), sy = sinf(-yaw), cp = cosf(pit), sp = sinf(pit);

    struct Pt { float vx, vy, vz; };
    std::vector<Pt> pts;
    float vxmin = 1e30f, vxmax = -1e30f, vymin = 1e30f, vymax = -1e30f;
    auto pushPt = [&](float x, float y, float z) {
        x -= G.pivot[0]; y -= G.pivot[1]; z -= G.pivot[2];
        float x1 = x * cy + z * sy;
        float z1 = -x * sy + z * cy;
        float vy = y * cp - z1 * sp;
        float vz = y * sp + z1 * cp;
        vxmin = std::min(vxmin, x1); vxmax = std::max(vxmax, x1);
        vymin = std::min(vymin, vy); vymax = std::max(vymax, vy);
        pts.push_back({ x1, vy, vz });
        };

    if (initialBounds) { for (int i = 0; i < 8; ++i)pushPt((i & 1) ? G.boundsMax[0] : G.boundsMin[0], (i & 2) ? G.boundsMax[1] : G.boundsMin[1], (i & 4) ? G.boundsMax[2] : G.boundsMin[2]); }
    else     for (const auto& m : G.meshes) {
        if (m.skinned && !m.gpuSkinned) {
            for (const auto& v : m.out) pushPt(v.p[0], v.p[1], v.p[2]);
        }
        else if (m.hasBounds) {
            const float* M = m.nodeM;
            for (int c = 0; c < 8; c++) {
                float x = (c & 1) ? m.hi[0] : m.lo[0];
                float y = (c & 2) ? m.hi[1] : m.lo[1];
                float z = (c & 4) ? m.hi[2] : m.lo[2];
                pushPt(M[0] * x + M[4] * y + M[8] * z + M[12],
                    M[1] * x + M[5] * y + M[9] * z + M[13],
                    M[2] * x + M[6] * y + M[10] * z + M[14]);
            }
        }
    }
    if (pts.empty()) return;

    G.prevCam = G.cam;
    G.lastNum = -1;
    G.cam.px = -0.5f * (vxmin + vxmax);
    G.cam.py = -0.5f * (vymin + vymax);

    bool hasGpuSkinnedMesh = false;
    for (const auto& m : G.meshes) if (m.gpuSkinned) hasGpuSkinnedMesh = true;
    const float pad = hasGpuSkinnedMesh ? 1.25f : 1.08f;
    if (G.cam.ortho) {
        float hx = 0.5f * (vxmax - vxmin) * pad;
        float hy = 0.5f * (vymax - vymin) * pad;
        G.cam.dist = std::max(0.01f, std::min(5000.f, std::max(hy / th, hx / (th * asp))));
    }
    else {
        float req = 0.01f;
        for (const auto& p : pts) {
            float dx = std::fabs(p.vx + G.cam.px) * pad;
            float dy = std::fabs(p.vy + G.cam.py) * pad;
            req = std::max(req, p.vz + std::max(dy / th, dx / (th * asp)));
        }
        G.cam.dist = std::max(0.01f, std::min(5000.f, req));
    }
    G.dirty = true;
}

static void applyPivot(bool bottomCenter) { G.bottomPivot = bottomCenter; if (G.meshes.empty())return; for (int i = 0; i < 3; ++i)G.pivot[i] = G.bottomPivot ? G.bottom[i] : 0; Cam old = G.cam; G.cam = Cam(); fitView(true); G.defCam = G.cam; G.cam = old; fitView(true); G.dirty = true; OutputDebugStringA(G.bottomPivot ? "[OnePeek3D] Pivot: bottom center\n" : "[OnePeek3D] Pivot: original origin\n"); }
static void togglePivot() { applyPivot(!G.bottomPivot); }
static void seekTimeline(double px) { if (G.curAnim < 0 || G.anims.empty())return; auto& a = G.anims[G.curAnim]; double f = std::clamp((px - L.tx) / std::max(1.f, L.tw), 0.0, 1.0); int frame = int(std::llround(f * (a.frames - 1))); G.animTime = frame / G.fps; G.lastT = glfwGetTime(); updateAnim(); G.dirty = true; }
static void seekFrame(int targetFrame) {
    if (G.curAnim < 0 || G.anims.empty())return;
    const Anim& a = G.anims[G.curAnim];
    if (!G.timelineVisible)G.timelineVisible = true;
    int f = std::clamp(targetFrame, 0, std::max(0, a.frames - 1));
    G.animTime = f / G.fps;
    G.lastT = glfwGetTime();
    updateAnim();
    G.dirty = true;
}
static void onKey(GLFWwindow*, int key, int, int action, int mods) {
    if (action == GLFW_REPEAT) {
        if (key == GLFW_KEY_LEFT && !G.anims.empty() && G.curAnim >= 0) seekFrame(std::max(G.lastFrame, 0) - 1);
        else if (key == GLFW_KEY_RIGHT && !G.anims.empty() && G.curAnim >= 0) seekFrame(std::max(G.lastFrame, 0) + 1);
        else if (key == GLFW_KEY_COMMA) { G.animSpeed = std::max(0.1, std::round((G.animSpeed - 0.1) * 10.0) / 10.0); G.dirty = true; }
        else if (key == GLFW_KEY_PERIOD) { G.animSpeed = std::min(10.0, std::round((G.animSpeed + 0.1) * 10.0) / 10.0); G.dirty = true; }
        return;
    }
    if (action != GLFW_PRESS) return;
    switch (key) {
    case GLFW_KEY_KP_0: numView(0); break;
    case GLFW_KEY_KP_1: numView(1); break;
    case GLFW_KEY_KP_2: numView(2); break;
    case GLFW_KEY_KP_3: numView(3); break;
    case GLFW_KEY_KP_4: numView(4); break;
    case GLFW_KEY_KP_5: numView(5); break;
    case GLFW_KEY_HOME: fitView(); break;
    case GLFW_KEY_F2: toggleFxaa(); G.dirty = true; break;
    case GLFW_KEY_P: togglePivot(); break;
    case GLFW_KEY_T: if (mods & GLFW_MOD_SHIFT)clearTexture(); else triggerTextureLoad(); G.lastT = glfwGetTime(); break;
    case GLFW_KEY_I:
        G.infoMode = (G.infoMode + 1) % 3; G.dirty = true;
        break;
    case GLFW_KEY_A:
        if (mods & GLFW_MOD_SHIFT) { G.showArm = !G.showArm; G.dirty = true; }
        break;
    case GLFW_KEY_E:
        G.showEdges = !G.showEdges; G.dirty = true;
        break;
    case GLFW_KEY_SPACE:
        if (!G.anims.empty()) { G.playing = !G.playing; if (G.playing && !G.timelineVisible) { G.timelineVisible = true; G.lastFrame = -1; updateAnim(); } G.lastT = glfwGetTime(); G.dirty = true; }
        break;
    case GLFW_KEY_LEFT:
        if (!G.anims.empty() && G.curAnim >= 0) seekFrame(std::max(G.lastFrame, 0) - 1);
        break;
    case GLFW_KEY_RIGHT:
        if (!G.anims.empty() && G.curAnim >= 0) seekFrame(std::max(G.lastFrame, 0) + 1);
        break;
    case GLFW_KEY_UP:
        if (!G.anims.empty() && G.curAnim >= 0) seekFrame(0);
        break;
    case GLFW_KEY_DOWN:
        if (!G.anims.empty() && G.curAnim >= 0) seekFrame(G.anims[G.curAnim].frames - 1);
        break;
    case GLFW_KEY_COMMA:
        G.animSpeed = std::max(0.1, std::round((G.animSpeed - 0.1) * 10.0) / 10.0); G.dirty = true;
        break;
    case GLFW_KEY_PERIOD:
        G.animSpeed = std::min(10.0, std::round((G.animSpeed + 0.1) * 10.0) / 10.0); G.dirty = true;
        break;
    case GLFW_KEY_SLASH:
        G.animSpeed = 1.0; G.dirty = true;
        break;
    case GLFW_KEY_GRAVE_ACCENT:
    case GLFW_KEY_F1:
        G.showHelp = !G.showHelp;
        if (G.showHelp) G.showOptions = false;
        G.dirty = true;
        break;
    case GLFW_KEY_O:
        G.showOptions = !G.showOptions;
        if (G.showOptions) G.showHelp = false;
        G.dirty = true;
        break;
    case GLFW_KEY_ESCAPE:
        if (G.showOptions || G.showHelp) { G.showOptions = G.showHelp = false; G.dirty = true; }
        break;
    }
}

static bool optPress(double px, double py) {
    if (!G.showOptions) return false;
    int w, h;
    glfwGetFramebufferSize(G.win, &w, &h);
    calcOptUI(w, h);
    for (int i = 0; i < 4; ++i) {
        if (inR(px, py, OL.x + OL.pad, OL.rowY[i], OL.rowW, OL.lh)) {
            if (i == 0) {
                G.optAutoTexture = !G.optAutoTexture;
                if (G.optAutoTexture && !G.meshes.empty() && !G.manualTexture && G.autoTextures.empty()) autoLoadTexture(true);
            }
            else if (i == 1) {
                G.optShowArmature = !G.optShowArmature;
                G.showArm = G.optShowArmature;
            }
            else if (i == 2) {
                G.optBottomCenter = !G.optBottomCenter;
                applyPivot(G.optBottomCenter);
            }
            else {
                G.optSaveWinSize = !G.optSaveWinSize;
                if (G.optSaveWinSize && G.win) {
                    int ww = 1024, wh = 768;
                    glfwGetWindowSize(G.win, &ww, &wh);
                    if (ww >= 320 && wh >= 240) { G.savedWinW = ww; G.savedWinH = wh; }
                }
            }
            saveConfig();
            G.dirty = true;
            return true;
        }
    }
    if (!inR(px, py, OL.x, OL.y, OL.w, OL.h)) {
        G.showOptions = false;
        G.dirty = true;
    }
    return true;
}

static bool uiPress(double px, double py) {
    if (G.anims.empty()) return false;
    int w, h;
    glfwGetFramebufferSize(G.win, &w, &h);
    calcUI(w, h);
    if (G.timelineVisible && inR(px, py, L.tx, L.ty, L.tw, L.th)) { G.scrubbing = true; G.resumeAfterScrub = G.playing; G.playing = false; G.rotating = false; seekTimeline(px); return true; }
    if (inR(px, py, L.bx, L.by, L.bw, L.bh)) { G.listOpen = !G.listOpen; return true; }
    if (G.listOpen) {
        for (int i = 0; i < L.vis; i++)
            if (inR(px, py, L.bx, L.ly + i * L.ih, L.bw, L.ih)) { setAnim(G.listScroll + i); break; }
        G.listOpen = false;
        return true;
    }
    return false;
}

static void onMouseButton(GLFWwindow* win, int button, int action, int) {
    double x, y;
    glfwGetCursorPos(win, &x, &y);
    toFb(x, y, G.mx, G.my);
    G.lx = G.mx; G.ly = G.my;
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE && G.scrubbing) { G.scrubbing = false; G.playing = G.resumeAfterScrub; G.lastT = glfwGetTime(); G.dirty = true; return; }
    if (action == GLFW_PRESS) {
        if (button == GLFW_MOUSE_BUTTON_LEFT && optPress(G.mx, G.my)) { G.dirty = true; return; }
        if (button == GLFW_MOUSE_BUTTON_LEFT && uiPress(G.mx, G.my)) { G.dirty = true; return; }
        if (G.listOpen) { G.listOpen = false; G.dirty = true; }
        G.lastNum = -1;
    }
    if (button == GLFW_MOUSE_BUTTON_LEFT) G.rotating = (action == GLFW_PRESS);
    if (button == GLFW_MOUSE_BUTTON_RIGHT) G.panning = (action == GLFW_PRESS);
}

static void onCursor(GLFWwindow*, double x, double y) {
    double fx, fy;
    toFb(x, y, fx, fy);
    double dx = fx - G.lx, dy = fy - G.ly;
    G.lx = G.mx = fx; G.ly = G.my = fy;
    if (G.scrubbing) { seekTimeline(fx); return; }
    if (G.rotating) {
        G.cam.yaw -= (float)dx * 0.15f;
        G.cam.pitch = std::max(-90.f, std::min(90.f, G.cam.pitch + (float)dy * 0.15f));
        G.dirty = true;
    }
    else if (G.panning) {
        int fw, fh;
        glfwGetFramebufferSize(G.win, &fw, &fh);
        float upp = 2.f * G.cam.dist * tanf(FOV_DEG * D2R * 0.5f) / (float)std::max(fh, 1);
        G.cam.px += (float)dx * upp * 0.5f;
        G.cam.py -= (float)dy * upp * 0.5f;
        G.dirty = true;
    }
    else if (G.listOpen || G.showOptions) G.dirty = true;
}

static void onScroll(GLFWwindow*, double, double dy) {
    if (G.listOpen && !G.anims.empty()) {
        int w, h;
        glfwGetFramebufferSize(G.win, &w, &h);
        calcUI(w, h);
        if (inR(G.mx, G.my, L.bx, L.ly, L.bw, L.vis * L.ih)) {
            int maxS = std::max(0, (int)G.anims.size() - L.vis);
            G.listScroll = std::max(0, std::min(G.listScroll - (int)dy, maxS));
            G.dirty = true;
            return;
        }
    }
    G.cam.dist = std::max(0.01f, std::min(5000.f, G.cam.dist * powf(0.88f, (float)dy)));
    G.lastNum = -1;
    G.dirty = true;
}

static void onDrop(GLFWwindow*, int count, const char** paths) {
    if (count > 0) loadFile(paths[0]);
}
static void onFbSize(GLFWwindow*, int, int) { G.dirty = true; }
static void onRefresh(GLFWwindow*) { G.dirty = true; }
static void onFocus(GLFWwindow* win, int focused) {
    G.rotating = false;
    G.panning = false;
    if (G.scrubbing) {
        G.scrubbing = false;
        G.playing = G.resumeAfterScrub;
    }
    double x = 0, y = 0;
    glfwGetCursorPos(win, &x, &y);
    toFb(x, y, G.mx, G.my);
    G.lx = G.mx;
    G.ly = G.my;
    G.lastT = glfwGetTime();
    if (focused) G.dirty = true;
}

// ------------------------------------------------------------------ main
int main(int argc, char** argv) {
    std::string path;
#ifdef _WIN32
    {
        int wc = 0;
        LPWSTR* wv = CommandLineToArgvW(GetCommandLineW(), &wc);
        if (wv && wc > 1) {
            char buf[2048];
            int n = WideCharToMultiByte(CP_UTF8, 0, wv[1], -1, buf, sizeof(buf), nullptr, nullptr);
            if (n > 0) path = buf;
        }
        if (wv) LocalFree(wv);
    }
    (void)argc; (void)argv;
#else
    if (argc > 1) path = argv[1];
#endif

    if (!glfwInit()) return 1;
    loadConfig();
    int initW = G.optSaveWinSize ? G.savedWinW : 1024;
    int initH = G.optSaveWinSize ? G.savedWinH : 768;
    // Prefer a compatibility context with modern shader/UBO support. If the
    // driver cannot provide it, fall back to the original legacy context and
    // retain CPU skinning so the viewer remains usable.
    glfwDefaultWindowHints();
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    glfwWindowHint(GLFW_SAMPLES, 0);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
    GLFWwindow* win = glfwCreateWindow(initW, initH, "OnePeek 3D", nullptr, nullptr);
    if (!win) {
        glfwDefaultWindowHints();
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        glfwWindowHint(GLFW_SAMPLES, 0);
        win = glfwCreateWindow(initW, initH, "OnePeek 3D", nullptr, nullptr);
    }
    if (!win) { glfwTerminate(); return 1; }
#ifdef _WIN32
    {
        HWND hwnd = glfwGetWin32Window(win);
        if (hwnd) {
            HINSTANCE hi = GetModuleHandleW(nullptr);
            HICON bigIc = (HICON)LoadImageW(hi, MAKEINTRESOURCEW(101), IMAGE_ICON, GetSystemMetrics(SM_CXICON), GetSystemMetrics(SM_CYICON), LR_SHARED);
            HICON smlIc = (HICON)LoadImageW(hi, MAKEINTRESOURCEW(101), IMAGE_ICON, GetSystemMetrics(SM_CXSMICON), GetSystemMetrics(SM_CYSMICON), LR_SHARED);
            if (bigIc) SendMessageW(hwnd, WM_SETICON, ICON_BIG, (LPARAM)bigIc);
            if (smlIc) SendMessageW(hwnd, WM_SETICON, ICON_SMALL, (LPARAM)smlIc);
        }
        HWND fg = GetForegroundWindow();
        POINT pt = {};
        GetCursorPos(&pt);
        HMONITOR hm = fg ? MonitorFromWindow(fg, MONITOR_DEFAULTTONEAREST)
            : MonitorFromPoint(pt, MONITOR_DEFAULTTONEAREST);
        MONITORINFO mi = { sizeof(mi) };
        if (hm && GetMonitorInfoW(hm, &mi)) {
            int ww = initW, wh = initH;
            glfwGetWindowSize(win, &ww, &wh);
            int wx = mi.rcWork.left + (mi.rcWork.right - mi.rcWork.left - ww) / 2;
            int wy = mi.rcWork.top + (mi.rcWork.bottom - mi.rcWork.top - wh) / 2;
            glfwSetWindowPos(win, wx, wy);
        }
    }
#endif
    glfwShowWindow(win);
    G.win = win;
    glfwMakeContextCurrent(win);
    glfwSwapInterval(1);
    initGL();
    initGpuSkinning();
    initFxaa();

    glfwSetKeyCallback(win, onKey);
    glfwSetMouseButtonCallback(win, onMouseButton);
    glfwSetCursorPosCallback(win, onCursor);
    glfwSetScrollCallback(win, onScroll);
    glfwSetDropCallback(win, onDrop);
    glfwSetFramebufferSizeCallback(win, onFbSize);
    glfwSetWindowRefreshCallback(win, onRefresh);
    glfwSetWindowFocusCallback(win, onFocus);

    if (!path.empty()) loadFile(path);

    G.lastT = glfwGetTime();
    bool hiResTimer = false;
    while (!glfwWindowShouldClose(win)) {
        double now = glfwGetTime();
        if (G.statusUntil > 0.0 && now >= G.statusUntil) {
            G.status.clear();
            G.statusUntil = 0.0;
            G.dirty = true;
        }
        if (G.playing && G.curAnim >= 0) { G.animTime = std::fmod(G.animTime + std::max(0.0, now - G.lastT) * G.animSpeed, double(G.anims[G.curAnim].frames) / G.fps); updateAnim(); }
        G.lastT = now;
        if (G.dirty) {
            glfwPollEvents();
            G.dirty = false;
            const auto t0 = LoadClock::now();
            render();
            const auto t1 = LoadClock::now();
            glfwSwapBuffers(win);
            const auto t2 = LoadClock::now();
            double drawMs = loadElapsedMs(t0, t1), swapMs = loadElapsedMs(t1, t2);
            if (drawMs + swapMs > 25.0) {
                char msg[128];
                snprintf(msg, sizeof(msg), "[OnePeek3D] frame: draw=%.2f ms, swap=%.2f ms\n", drawMs, swapMs);
                OutputDebugStringA(msg);
            }
            if (!G.fontInitDone) {
                G.fontInitDone = true;
                initFont();
                G.dirty = true;
            }
        }
        // 1 ms system timer only while an animation plays (the default tick is ~15.6 ms), and sleep exactly
        // until the next animation frame is due instead of waking up every 4 ms.
        const bool animating = G.playing && G.curAnim >= 0 && G.curAnim < (int)G.anims.size();
#ifdef _WIN32
        if (animating != hiResTimer) { if (animating) timeBeginPeriod(1); else timeEndPeriod(1); hiResTimer = animating; }
#endif
        if (animating) {
            const double fpos = G.animTime * G.fps;
            const double wait = ((std::floor(fpos) + 1.0) - fpos) / (G.fps * std::max(0.1, G.animSpeed));
            glfwWaitEventsTimeout(std::min(0.05, std::max(0.0005, wait)));
        }
        else if (G.statusUntil > 0.0) glfwWaitEventsTimeout(std::max(0.01, std::min(0.1, G.statusUntil - glfwGetTime())));
        else glfwWaitEvents();
    }
#ifdef _WIN32
    if (hiResTimer) timeEndPeriod(1);
#endif
    if (G.optSaveWinSize && !glfwGetWindowAttrib(win, GLFW_ICONIFIED)) {
        int ww = 1024, wh = 768;
        glfwGetWindowSize(win, &ww, &wh);
        if (ww >= 320 && wh >= 240) {
            G.savedWinW = ww;
            G.savedWinH = wh;
            saveConfig();
        }
    }
    clearFont();
    clearModel(true);
    shutdownFxaa();
    shutdownGpuSkinning();
    glfwTerminate();
    return 0;
}
