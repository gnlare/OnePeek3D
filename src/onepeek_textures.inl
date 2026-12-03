// Windows image decoding and DDS base-level decoding; no new third-party runtime.
struct ImageRGBA { int w=0,h=0; std::vector<uint8_t> pixels; };
static std::string extensionOf(const std::string& p){auto i=p.find_last_of('.');std::string s=i==std::string::npos?"":p.substr(i+1);for(auto& c:s)c=char(tolower((unsigned char)c));return s;}
static bool imageSize(ImageRGBA& im,uint32_t w,uint32_t h,std::string& err){if(!w||!h||w>16384||h>16384||uint64_t(w)*h>67108864){err="Texture dimensions exceed 64M pixels / 16384 limit";return false;}im.w=int(w);im.h=int(h);im.pixels.resize(size_t(w)*h*4);return true;}
static void color565(uint16_t v,uint8_t* p){p[0]=uint8_t(((v>>11)&31)*255/31);p[1]=uint8_t(((v>>5)&63)*255/63);p[2]=uint8_t((v&31)*255/31);p[3]=255;}
static bool decodeDDS(const char* rawData,size_t rawSize,ImageRGBA& im,std::string& err){
    const uint8_t* p=(const uint8_t*)rawData;size_t n=rawSize;if(n<128||le32(p)!=0x20534444||le32(p+4)!=124||le32(p+76)!=32){err="Invalid DDS header";return false;}
    uint32_t h=le32(p+12),w=le32(p+16),flags=le32(p+80),four=le32(p+84),bits=le32(p+88),pitch=le32(p+20),caps=le32(p+112);size_t off=128;int bc=0;
    if(caps&0x0020fe00){err="DDS cubemap/volume is not a 2D texture";return false;}
    if(flags&4){if(four==0x31545844)bc=1;else if(four==0x33545844)bc=2;else if(four==0x35545844)bc=3;else if(four==0x30315844){if(n<148){err="Truncated DX10 DDS";return false;}uint32_t fmt=le32(p+128);if(le32(p+132)!=3||le32(p+140)!=1||(le32(p+136)&4)){err="DDS array/cubemap not supported";return false;}off=148;if(fmt==71||fmt==72)bc=1;else if(fmt==74||fmt==75)bc=2;else if(fmt==77||fmt==78)bc=3;else{err="DDS DX10 format unsupported (BC1/2/3 supported)";return false;}}else{err="DDS compression unsupported (DXT1/3/5 supported)";return false;}}
    else if(!(flags&0x40)||(bits!=24&&bits!=32)){err="DDS requires RGB24/RGBA32 or BC1/2/3";return false;}
    if(!imageSize(im,w,h,err))return false;
    auto put=[&](uint32_t x,uint32_t y,const uint8_t* rgba){if(x<w&&y<h)memcpy(im.pixels.data()+(size_t(h-1-y)*w+x)*4,rgba,4);};
    if(bc){size_t bw=(w+3)/4,bh=(h+3)/4,bs=bc==1?8:16;if(bw*bh>(n-off)/bs){err="Truncated DDS blocks";return false;}
        parallelFor(bh,16,[&](size_t begin,size_t end){for(size_t by=begin;by<end;++by)for(size_t bx=0;bx<bw;++bx){const uint8_t* b=p+off+(by*bw+bx)*bs;const uint8_t* c=b+(bc==1?0:8);uint16_t c0=uint16_t(c[0]|c[1]<<8),c1=uint16_t(c[2]|c[3]<<8);uint8_t pal[4][4]{};color565(c0,pal[0]);color565(c1,pal[1]);for(int k=0;k<3;++k){pal[2][k]=uint8_t((bc==1&&c0<=c1)?(pal[0][k]+pal[1][k])/2:(2*pal[0][k]+pal[1][k])/3);pal[3][k]=uint8_t((pal[0][k]+2*pal[1][k])/3);}pal[2][3]=255;pal[3][3]=255;if(bc==1&&c0<=c1)memset(pal[3],0,4);uint32_t sel=le32(c+4);uint8_t al[8]{};uint64_t ai=0;if(bc==3){al[0]=b[0];al[1]=b[1];if(al[0]>al[1])for(int k=1;k<=6;++k)al[k+1]=uint8_t(((7-k)*al[0]+k*al[1])/7);else{for(int k=1;k<=4;++k)al[k+1]=uint8_t(((5-k)*al[0]+k*al[1])/5);al[6]=0;al[7]=255;}for(int k=0;k<6;++k)ai|=uint64_t(b[2+k])<<(8*k);}
            for(int k=0;k<16;++k){uint8_t rgba[4];memcpy(rgba,pal[(sel>>(2*k))&3],4);if(bc==2)rgba[3]=uint8_t(((b[k/2]>>((k%2)*4))&15)*17);if(bc==3)rgba[3]=al[(ai>>(3*k))&7];put(uint32_t(bx*4+k%4),uint32_t(by*4+k/4),rgba);}}});
    }else{uint32_t masks[4]={le32(p+92),le32(p+96),le32(p+100),le32(p+104)};size_t stride=size_t(w)*(bits/8);if((le32(p+8)&8)&&pitch>=stride)stride=pitch;if(stride>(n-off)/h){err="Truncated DDS pixels";return false;}auto channel=[](uint32_t x,uint32_t mask,uint8_t def){if(!mask)return def;unsigned s=0;while(!(mask&1)){mask>>=1;++s;}return uint8_t((uint64_t((x>>s)&mask)*255+mask/2)/mask);};parallelFor(h,32,[&](size_t b,size_t e){for(size_t y=b;y<e;++y)for(uint32_t x=0;x<w;++x){const uint8_t* q=p+off+y*stride+x*(bits/8);uint32_t v=uint32_t(q[0])|uint32_t(q[1])<<8|uint32_t(q[2])<<16;if(bits==32)v|=uint32_t(q[3])<<24;uint8_t rgba[4];for(int k=0;k<4;++k)rgba[k]=channel(v,masks[k],k==3?255:0);put(x,uint32_t(y),rgba);}});}
    return true;
}
#ifdef _WIN32
static std::wstring widePath(const std::string& path){int n=MultiByteToWideChar(CP_UTF8,MB_ERR_INVALID_CHARS,path.c_str(),-1,nullptr,0);UINT cp=CP_UTF8;DWORD fl=MB_ERR_INVALID_CHARS;if(n<=0){cp=CP_ACP;fl=0;n=MultiByteToWideChar(cp,fl,path.c_str(),-1,nullptr,0);}if(n<=0)return {};std::wstring s(size_t(n),L'\0');MultiByteToWideChar(cp,fl,path.c_str(),-1,s.data(),n);s.resize(size_t(n-1));return s;}
static std::string utf8Path(const wchar_t* p){int n=WideCharToMultiByte(CP_UTF8,0,p,-1,nullptr,0,nullptr,nullptr);if(n<=0)return {};std::string s(size_t(n),'\0');WideCharToMultiByte(CP_UTF8,0,p,-1,s.data(),n,nullptr,nullptr);s.resize(size_t(n-1));return s;}
template<class T>struct ComRelease {T* p=nullptr;~ComRelease(){if(p)p->Release();}T** out(){return &p;}T* operator->(){return p;}};
static bool decodeWIC(const std::string& path,ImageRGBA& im,std::string& err){
    HRESULT init=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);if(FAILED(init)&&init!=RPC_E_CHANGED_MODE){err="WIC COM initialization failed";return false;}
    struct ComScope{HRESULT h;~ComScope(){if(SUCCEEDED(h))CoUninitialize();}} scope{init};ComRelease<IWICImagingFactory> f;ComRelease<IWICBitmapDecoder> d;ComRelease<IWICBitmapFrameDecode> frame;ComRelease<IWICFormatConverter> cv;
    auto wp=widePath(path);UINT w=0,h=0;HRESULT hr=CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(f.out()));
    if(FAILED(hr)||wp.empty()||FAILED(f->CreateDecoderFromFilename(wp.c_str(),nullptr,GENERIC_READ,WICDecodeMetadataCacheOnDemand,d.out()))||FAILED(d->GetFrame(0,frame.out()))||FAILED(frame->GetSize(&w,&h))){err="Cannot decode PNG/BMP/JPG";return false;}
    if(!imageSize(im,w,h,err))return false;
    if(FAILED(f->CreateFormatConverter(cv.out()))||FAILED(cv->Initialize(frame.p,GUID_WICPixelFormat32bppRGBA,WICBitmapDitherTypeNone,nullptr,0,WICBitmapPaletteTypeCustom))||FAILED(cv->CopyPixels(nullptr,w*4,UINT(im.pixels.size()),im.pixels.data()))){err="Cannot convert image to RGBA";return false;}
    // WIC rows are top-down; OpenGL texture convention here is bottom-up.
    size_t stride=size_t(w)*4;for(size_t y=0;y<h/2;++y)std::swap_ranges(im.pixels.begin()+y*stride,im.pixels.begin()+(y+1)*stride,im.pixels.begin()+(h-1-y)*stride);return true;
}
static bool decodeWICMemory(const void* bytes,size_t size,ImageRGBA& im,std::string& err){
    if(!bytes||!size||size>0x7FFFFFFFull){err="Invalid embedded image";return false;}
    HRESULT init=CoInitializeEx(nullptr,COINIT_APARTMENTTHREADED);if(FAILED(init)&&init!=RPC_E_CHANGED_MODE){err="WIC COM initialization failed";return false;}
    struct ComScope{HRESULT h;~ComScope(){if(SUCCEEDED(h))CoUninitialize();}} scope{init};
    ComRelease<IWICImagingFactory> f;ComRelease<IWICStream> st;ComRelease<IWICBitmapDecoder> d;ComRelease<IWICBitmapFrameDecode> frame;ComRelease<IWICFormatConverter> cv;
    UINT w=0,h=0;HRESULT hr=CoCreateInstance(CLSID_WICImagingFactory,nullptr,CLSCTX_INPROC_SERVER,IID_PPV_ARGS(f.out()));
    if(FAILED(hr)||FAILED(f->CreateStream(st.out()))||FAILED(st->InitializeFromMemory((BYTE*)bytes,(DWORD)size))||FAILED(f->CreateDecoderFromStream(st.p,nullptr,WICDecodeMetadataCacheOnDemand,d.out()))||FAILED(d->GetFrame(0,frame.out()))||FAILED(frame->GetSize(&w,&h))){err="Cannot decode embedded PNG/BMP/JPG";return false;}
    if(!imageSize(im,w,h,err))return false;
    if(FAILED(f->CreateFormatConverter(cv.out()))||FAILED(cv->Initialize(frame.p,GUID_WICPixelFormat32bppRGBA,WICBitmapDitherTypeNone,nullptr,0,WICBitmapPaletteTypeCustom))||FAILED(cv->CopyPixels(nullptr,w*4,UINT(im.pixels.size()),im.pixels.data()))){err="Cannot convert image to RGBA";return false;}
    size_t stride=size_t(w)*4;for(size_t y=0;y<h/2;++y)std::swap_ranges(im.pixels.begin()+y*stride,im.pixels.begin()+(y+1)*stride,im.pixels.begin()+(h-1-y)*stride);return true;
}
#endif
static bool isTexturePath(const std::string& p){auto e=extensionOf(p);return e=="png"||e=="bmp"||e=="jpg"||e=="jpeg"||e=="dds";}
static void clearTexture(){
    if(G.manualTexture)glDeleteTextures(1,&G.manualTexture);
    G.manualTexture=0;
    if(!G.autoTextures.empty()){glDeleteTextures((GLsizei)G.autoTextures.size(),G.autoTextures.data());G.autoTextures.clear();}
    for(auto& m:G.meshes)m.tex=0;
    G.textureName.clear();G.dirty=true;
}
static bool hasModelUVs(){for(auto& m:G.meshes)if(m.uvVbo||!m.uv.empty()||m.hasUV)return true;return false;}
static bool ensureUVBuffers(){
    for(auto& m:G.meshes){
        if(!m.hasUV||m.projectUV||m.uvVbo)continue;
        if(m.uv.empty())materializeFbxUV(m);
        if(m.uv.empty()||!hasVBO||(m.skinned&&!m.gpuSkinned))continue;
        GLuint b=0;pglGenBuffers(1,&b);pglBindBuffer(GL_ARRAY_BUFFER,b);pglBufferData(GL_ARRAY_BUFFER,ptrdiff_t(m.uv.size()*sizeof(m.uv[0])),m.uv.data(),GL_STATIC_DRAW);pglBindBuffer(GL_ARRAY_BUFFER,0);
        if(b&&glGetError()==GL_NO_ERROR){m.uvVbo=b;std::vector<std::array<float,2>>().swap(m.uv);}
        else{if(b)pglDeleteBuffers(1,&b);G.status="UV buffer upload failed";G.dirty=true;return false;}
    }
    return true;
}
static bool createGLTextureRGBA(const ImageRGBA& im,GLuint& outTex){
    GLint maxSize=0;glGetIntegerv(GL_MAX_TEXTURE_SIZE,&maxSize);if(im.w>maxSize||im.h>maxSize){G.status="Texture exceeds GPU size limit";G.dirty=true;return false;}
    for(int i=0;i<16&&glGetError()!=GL_NO_ERROR;++i){}GLuint tex=0;glGenTextures(1,&tex);glBindTexture(GL_TEXTURE_2D,tex);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_REPEAT);glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_REPEAT);glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,im.w,im.h,0,GL_RGBA,GL_UNSIGNED_BYTE,im.pixels.data());glBindTexture(GL_TEXTURE_2D,0);if(!tex||glGetError()!=GL_NO_ERROR){if(tex)glDeleteTextures(1,&tex);G.status="Texture upload failed";G.dirty=true;return false;}
    outTex=tex;return true;
}
static bool decodeTextureFile(const std::string& path,ImageRGBA& im){
    std::string err;bool ok=false;try{if(extensionOf(path)=="dds"){RawBuffer data;if(readFile(path,data))ok=decodeDDS(data.data(),data.size()-1,im,err);else err="Cannot open DDS";}else{
#ifdef _WIN32
    ok=decodeWIC(path,im,err);
#else
    err="PNG/BMP/JPG decoding is Windows-only";
#endif
    }}catch(const std::exception& e){err=e.what();}if(!ok){G.status=err;G.dirty=true;return false;}return true;
}
static bool uploadTextureRGBA(const ImageRGBA& im,const std::string& displayName){
    GLuint tex=0;if(!createGLTextureRGBA(im,tex))return false;
    if(!ensureUVBuffers()){glDeleteTextures(1,&tex);return false;}
    clearTexture();G.manualTexture=tex;auto slash=displayName.find_last_of("/\\");G.textureName=displayName.substr(slash==std::string::npos?0:slash+1);G.status.clear();G.statusUntil=0.0;G.dirty=true;return true;
}
static bool loadTexture(const std::string& path){if(G.meshes.empty()){G.status="Open a mesh before loading a texture";G.dirty=true;return false;}if(!hasModelUVs()){G.status="No UV coordinates in this model";G.dirty=true;return false;}ImageRGBA im;if(!decodeTextureFile(path,im))return false;return uploadTextureRGBA(im,path);}
static bool loadTextureFromMemory(const void* bytes,size_t size,const std::string& name){
    if(G.meshes.empty()){G.status="Open a mesh before loading a texture";G.dirty=true;return false;}
    if(!hasModelUVs()){G.status="No UV coordinates in this model";G.dirty=true;return false;}
    ImageRGBA im;std::string err;bool ok=false;
    try{
        if(extensionOf(name)=="dds"||(size>=4&&memcmp(bytes,"DDS ",4)==0)){
            ok=decodeDDS((const char*)bytes,size,im,err);
        }else{
#ifdef _WIN32
            ok=decodeWICMemory(bytes,size,im,err);
#else
            err="PNG/BMP/JPG decoding is Windows-only";
#endif
        }
    }catch(const std::exception& e){err=e.what();}
    if(!ok){G.status=err;G.dirty=true;return false;}
    return uploadTextureRGBA(im,name);
}
static std::string dirOf(const std::string& p){auto s=p.find_last_of("/\\");return s==std::string::npos?"":p.substr(0,s+1);}
static std::string baseNameOf(const std::string& p){auto s=p.find_last_of("/\\");return s==std::string::npos?p:p.substr(s+1);}
static std::string stemOf(const std::string& p){auto d=p.find_last_of('.');auto s=p.find_last_of("/\\");return (d!=std::string::npos&&(s==std::string::npos||d>s))?p.substr(0,d):p;}
static bool isAbsPath(const std::string& p){return (p.size()>=2&&p[1]==':')||(p.size()>=2&&(p[0]=='/'||p[0]=='\\'));}
static bool fileExists(const std::string& p){
#ifdef _WIN32
    auto wp=widePath(p);if(wp.empty())return false;DWORD a=GetFileAttributesW(wp.c_str());return a!=INVALID_FILE_ATTRIBUTES&&!(a&FILE_ATTRIBUTE_DIRECTORY);
#else
    FILE* f=openRB(p);if(!f)return false;fclose(f);return true;
#endif
}
static std::string parseMtlTexPath(const char* line,const char* end){
    while(line<end&&(*line==' '||*line=='\t'))++line;
    while(end>line&&(end[-1]==' '||end[-1]=='\t'||end[-1]=='\r'))--end;
    while(line<end&&*line=='-'){
        // Skip -option and its arguments; the texture path is at the end of the line.
        auto adv=[&](){while(line<end&&*line!=' '&&*line!='\t')++line;while(line<end&&(*line==' '||*line=='\t'))++line;};
        std::string opt;const char* os=line;while(os<end&&*os!=' '&&*os!='\t')opt+=char(tolower((unsigned char)*os++));
        adv();
        int nargs=1;
        if(opt=="-o"||opt=="-s"||opt=="-t")nargs=3;
        else if(opt=="-mm")nargs=2;
        for(int i=0;i<nargs&&line<end;++i){
            char c=*line;
            if((c>='0'&&c<='9')||c=='-'||c=='+'||c=='.'||opt=="-blendu"||opt=="-blendv"||opt=="-clamp"||opt=="-imfchan"||opt=="-type")adv();
            else break;
        }
    }
    if (end - line >= 2 && line[0] == '"' && end[-1] == '"') { ++line; --end; }
    return (line<end)?std::string(line,end):std::string();
}
static std::string resolveExistingTexPath(const std::string& baseDir,const std::string& raw){
    if(raw.empty())return {};
    std::string candidates[3]={isAbsPath(raw)?raw:(baseDir+raw),raw,baseDir+baseNameOf(raw)};
    for(const auto& c:candidates)if(!c.empty()&&isTexturePath(c)&&fileExists(c))return c;
    return {};
}
static bool tryLoadTexPaths(const std::string& baseDir,const std::string& raw){
    std::string found=resolveExistingTexPath(baseDir,raw);
    return !found.empty()&&loadTexture(found);
}
static bool autoLoadFromMTL(const std::string& mtlPath){
    RawBuffer data;if(!readFile(mtlPath,data))return false;
    std::string mtlDir=dirOf(mtlPath),objDir=dirOf(G.modelPath);
    struct MtlMat { std::string kd, fallback; };
    std::unordered_map<std::string, MtlMat> mats;
    std::string curMat, firstKd, firstFallback;
    const char* p=data.data();
    if((unsigned char)p[0]==0xEF&&(unsigned char)p[1]==0xBB&&(unsigned char)p[2]==0xBF)p+=3;
    while(*p){
        while(*p==' '||*p=='\t'||*p=='\r')++p;
        const char* nl=p;while(*nl&&*nl!='\n')++nl;
        auto match=[&](const char* kw,size_t len){return (size_t)(nl-p)>len&&_strnicmp(p,kw,len)==0&&(p[len]==' '||p[len]=='\t');};
        if(match("newmtl",6)){
            const char* s=p+6;while(s<nl&&(*s==' '||*s=='\t'))++s;
            const char* e=nl;while(e>s&&(e[-1]==' '||e[-1]=='\t'||e[-1]=='\r'))--e;
            curMat.assign(s,e);
        }else if(match("map_Kd",6)){
            std::string tp=parseMtlTexPath(p+6,nl);
            if(!tp.empty()){
                if(firstKd.empty())firstKd=tp;
                if(!curMat.empty()&&mats[curMat].kd.empty())mats[curMat].kd=tp;
            }
        }else if(match("map_Ka",6)||match("map_d",5)){
            std::string tp=parseMtlTexPath(p+(p[4]=='d'?5:6),nl);
            if(!tp.empty()){
                if(firstFallback.empty())firstFallback=tp;
                if(!curMat.empty()&&mats[curMat].fallback.empty())mats[curMat].fallback=tp;
            }
        }
        p=*nl?nl+1:nl;
    }
    if(firstKd.empty()&&firstFallback.empty())return false;
    if(!ensureUVBuffers())return false;

    std::unordered_map<std::string, GLuint> pathToTex;
    std::vector<GLuint> created;
    std::string firstTexName;
    auto loadCached=[&](const std::string& raw) -> GLuint {
        if(raw.empty())return 0;
        std::string resolved=resolveExistingTexPath(mtlDir,raw);
        if(resolved.empty())resolved=resolveExistingTexPath(objDir,raw);
        if(resolved.empty())return 0;
        auto it=pathToTex.find(resolved);
        if(it!=pathToTex.end())return it->second;
        ImageRGBA im;if(!decodeTextureFile(resolved,im))return 0;
        GLuint tex=0;if(!createGLTextureRGBA(im,tex))return 0;
        pathToTex[resolved]=tex;created.push_back(tex);
        if(firstTexName.empty())firstTexName=baseNameOf(resolved);
        return tex;
    };

    std::vector<GLuint> assigned(G.meshes.size(), 0);
    size_t loadedCount=0;
    for(size_t i=0;i<G.meshes.size();++i){
        const Mesh& m=G.meshes[i];
        GLuint t=0;
        auto it=mats.find(m.matName);
        if(it!=mats.end()){
            t=loadCached(it->second.kd);
            if(!t)t=loadCached(it->second.fallback);
        }
        if(!t){
            t=loadCached(firstKd);
            if(!t)t=loadCached(firstFallback);
        }
        if(t){assigned[i]=t;++loadedCount;}
    }
    if(loadedCount==0){
        if(!created.empty())glDeleteTextures((GLsizei)created.size(),created.data());
        return false;
    }
    clearTexture();
    G.autoTextures=std::move(created);
    for(size_t i=0;i<G.meshes.size();++i)G.meshes[i].tex=assigned[i];
    G.textureName=firstTexName+(G.autoTextures.size()>1?(" (+"+std::to_string(G.autoTextures.size()-1)+")"):"");
    G.status.clear();G.statusUntil=0.0;G.dirty=true;
    return true;
}
static bool autoLoadTexture(bool silent=false){
    if(G.meshes.empty()){if(!silent){G.status="Open a mesh before loading a texture";G.statusUntil=glfwGetTime()+3.0;G.dirty=true;}return !silent;}
    if(!hasModelUVs()){if(!silent){G.status="No UV coordinates in this model";G.statusUntil=glfwGetTime()+3.0;G.dirty=true;}return !silent;}
    const std::string modelDir=dirOf(G.modelPath);
    if(!G.embeddedTexData.empty()&&loadTextureFromMemory(G.embeddedTexData.data(),G.embeddedTexData.size(),G.embeddedTexName))return true;
    if(G.scene){
        std::vector<const ufbx_texture*> texs;
        for(size_t i=0;i<G.scene->materials.count;++i){
            const ufbx_material* mt=G.scene->materials.data[i];
            if(!mt)continue;
            if(mt->pbr.base_color.texture)texs.push_back(mt->pbr.base_color.texture);
            if(mt->fbx.diffuse_color.texture)texs.push_back(mt->fbx.diffuse_color.texture);
        }
        for(size_t i=0;i<G.scene->textures.count;++i)if(G.scene->textures.data[i])texs.push_back(G.scene->textures.data[i]);
        for(const ufbx_texture* tex:texs){
            if(tex->content.size>0&&tex->content.data){
                std::string tname=tex->filename.length?std::string(tex->filename.data,tex->filename.length):"embedded.png";
                if(loadTextureFromMemory(tex->content.data,tex->content.size,tname))return true;
            }
            const ufbx_string* fns[3]={&tex->relative_filename,&tex->filename,&tex->absolute_filename};
            for(const ufbx_string* s:fns){
                if(!s->length)continue;
                std::string fn(s->data,s->length);
                if(tryLoadTexPaths(modelDir,fn))return true;
            }
        }
    }
    if(G.modelExt=="obj"){
        std::vector<std::string> mtls;
        if(!G.objMtllib.empty()){
            mtls.push_back(isAbsPath(G.objMtllib)?G.objMtllib:(modelDir+G.objMtllib));
            mtls.push_back(modelDir+baseNameOf(G.objMtllib));
        }else if(!G.modelPath.empty()){
            mtls.push_back(stemOf(G.modelPath)+".mtl");
        }
        for(const auto& m:mtls)if(fileExists(m)&&autoLoadFromMTL(m))return true;
    }
    for(const auto& h:G.modelTexHints)if(tryLoadTexPaths(modelDir,h))return true;
    return false;
}
static void chooseTexture(){
#ifdef _WIN32
    wchar_t path[32768]={};OPENFILENAMEW f{};f.lStructSize=sizeof(f);f.hwndOwner=GetActiveWindow();f.lpstrFilter=L"Images (*.png;*.bmp;*.dds;*.jpg;*.jpeg)\0*.png;*.bmp;*.dds;*.jpg;*.jpeg\0All files\0*.*\0\0";f.lpstrFile=path;f.nMaxFile=DWORD(sizeof(path)/sizeof(path[0]));f.Flags=OFN_FILEMUSTEXIST|OFN_PATHMUSTEXIST|OFN_NOCHANGEDIR|OFN_EXPLORER;f.lpstrTitle=L"Load model texture";if(GetOpenFileNameW(&f))loadTexture(utf8Path(path));
#else
    G.status="Drop a DDS texture onto the viewer";G.dirty=true;
#endif
}
static void triggerTextureLoad(){
    if(!autoLoadTexture()){
        G.status="Texture file not found";
        G.statusUntil=glfwGetTime()+3.0;
        G.dirty=true;
    }
}
