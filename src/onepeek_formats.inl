// Included after Mesh, State and existing loaders. No third-party JSON dependency.
static uint32_t le32(const void* p) { const auto* b=(const uint8_t*)p; return uint32_t(b[0])|uint32_t(b[1])<<8|uint32_t(b[2])<<16|uint32_t(b[3])<<24; }
static float leFloat(const void* p) { uint32_t u=le32(p); float v; memcpy(&v,&u,4); return v; }
static Normal3 faceNormal(const float* a,const float* b,const float* c) {
    float x=b[0]-a[0],y=b[1]-a[1],z=b[2]-a[2], X=c[0]-a[0],Y=c[1]-a[1],Z=c[2]-a[2];
    return {y*Z-z*Y,z*X-x*Z,x*Y-y*X};
}
static bool loadSTL(const RawBuffer& data,std::string& err) {
    size_t sz=data.size()-1; Mesh m; m.nonIndexed=true; m.projectUV=true;
    uint32_t nt=sz>=84?le32(data.data()+80):0;
    const uint8_t color[4]={184,188,200,255};
    auto finishTri=[&](Vtx* v,Normal3 n) {
        if(!std::isfinite(n.x)||!std::isfinite(n.y)||!std::isfinite(n.z)|| (n.x==0&&n.y==0&&n.z==0)) n=faceNormal(v[0].p,v[1].p,v[2].p);
        int8_t pn[4];packNormal(n.x,n.y,n.z,pn);
        for(int k=0;k<3;++k){memcpy(v[k].n,pn,4);memcpy(v[k].c,color,4);}
    };
    if(sz>=84 && uint64_t(nt)*50+84==sz) {
        if(!nt || uint64_t(nt)*3>INT32_MAX){err="STL: invalid triangle count";return false;}
        m.v.resize(size_t(nt)*3); std::atomic<bool> bad{false};
        parallelFor(nt,32768,[&](size_t b,size_t e){for(size_t i=b;i<e;++i){const char* p=data.data()+84+i*50; Vtx* v=&m.v[i*3];
            for(int k=0;k<3;++k)for(int j=0;j<3;++j){float x=leFloat(p+12+k*12+j*4);if(!std::isfinite(x))bad=true;v[k].p[j]=x;}
            finishTri(v,{leFloat(p),leFloat(p+4),leFloat(p+8)});
        }});
        if(bad){err="STL: non-finite vertex";return false;}
        OutputDebugStringA("[OnePeek3D] STL binary direct parallel path\n");
    } else {
        // ASCII token scanner: no per-line allocation, bounded by the NUL sentinel.
        const char* p=data.data(); auto word=[&](){while(*p&&isspace((unsigned char)*p))++p;const char* s=p;while(*p&&!isspace((unsigned char)*p))++p;return std::string_view(s,p-s);};
        auto number=[&](float& v){auto t=word();if(t.empty())return false;const char* q=t.data();char* end=nullptr;v=strtof(q,&end);return end==q+t.size()&&std::isfinite(v);};
        if(word()!="solid"){err="STL: invalid binary length or ASCII header";return false;}
        while(*p&&*p!='\n')++p;
        for(;;){auto t=word();if(t.empty()||t=="endsolid")break;if(t!="facet"||word()!="normal"){err="STL: malformed facet";return false;}Normal3 n{};if(!number(n.x)||!number(n.y)||!number(n.z)||word()!="outer"||word()!="loop"){err="STL: malformed normal";return false;}
            Vtx v[3]{};for(auto& x:v){if(word()!="vertex"||!number(x.p[0])||!number(x.p[1])||!number(x.p[2])){err="STL: malformed vertex";return false;}}
            if(word()!="endloop"||word()!="endfacet"){err="STL: malformed triangle";return false;}finishTri(v,n);if(m.v.size()>size_t(INT32_MAX)-3){err="STL: too large";return false;}m.v.insert(m.v.end(),v,v+3);
        }
    }
    if(m.v.empty()){err="STL: no triangles";return false;}
    G.tris=m.v.size()/3;G.verts=m.v.size();G.meshes.push_back(std::move(m));return true;
}

namespace gltf_fast {
struct Error : std::runtime_error { using std::runtime_error::runtime_error; };
static void require(bool b,const char* why){if(!b)throw Error(why);}
// Small bounded JSON DOM; geometry is never represented as JSON numbers.
struct J {
    enum Kind {Null,Bool,Num,Str,Arr,Obj} k=Null; double n=0; std::string s; std::vector<J> a; std::unordered_map<std::string,J> o;
    const J& operator[](const char* key)const{static const J nil;auto i=o.find(key);return i==o.end()?nil:i->second;}
    const J& at(size_t i)const{require(k==Arr&&i<a.size(),"array index out of range");return a[i];}
    size_t size()const{return a.size();} bool has(const char* key)const{return o.find(key)!=o.end();}
    size_t u(size_t def=0)const{if(k==Null)return def;require(k==Num&&std::isfinite(n)&&n>=0&&n<=9007199254740991.0&&floor(n)==n&&n<=double(SIZE_MAX),"invalid integer");return size_t(n);}
    float f(float d=0)const{if(k==Null)return d;require(k==Num&&std::isfinite(n)&&std::fabs(n)<=FLT_MAX,"invalid number");return float(n);}
};
struct Parser {
    const char* p; const char* e;
    void ws(){while(p<e&&(*p==' '||*p=='\t'||*p=='\r'||*p=='\n'))++p;}
    bool take(char c){ws();if(p<e&&*p==c){++p;return true;}return false;}
    static int hex(char c){return c>='0'&&c<='9'?c-'0':c>='a'&&c<='f'?c-'a'+10:c>='A'&&c<='F'?c-'A'+10:-1;}
    unsigned hex4(){unsigned n=0;for(int i=0;i<4;++i){require(p<e&&hex(*p)>=0,"invalid Unicode escape");n=n*16+hex(*p++);}return n;}
    static void utf8(std::string& s,unsigned c){if(c<128)s+=char(c);else if(c<2048){s+=char(192|(c>>6));s+=char(128|(c&63));}else if(c<65536){s+=char(224|(c>>12));s+=char(128|((c>>6)&63));s+=char(128|(c&63));}else{s+=char(240|(c>>18));s+=char(128|((c>>12)&63));s+=char(128|((c>>6)&63));s+=char(128|(c&63));}}
    std::string str(){require(take('"'),"expected string");std::string s;while(p<e){unsigned char c=*p++;if(c=='"')return s;require(c>=32,"invalid string");if(c!='\\'){s+=char(c);continue;}require(p<e,"truncated escape");char x=*p++;switch(x){case '"':case '\\':case '/':s+=x;break;case 'b':s+='\b';break;case 'f':s+='\f';break;case 'n':s+='\n';break;case 'r':s+='\r';break;case 't':s+='\t';break;case 'u':{unsigned cp=hex4();if(cp>=0xd800&&cp<=0xdbff){require(e-p>=2&&p[0]=='\\'&&p[1]=='u',"invalid surrogate");p+=2;unsigned l=hex4();require(l>=0xdc00&&l<=0xdfff,"invalid surrogate");cp=0x10000+((cp-0xd800)<<10)+(l-0xdc00);}require(!(cp>=0xdc00&&cp<=0xdfff),"invalid surrogate");utf8(s,cp);break;}default:throw Error("invalid escape");}}throw Error("unterminated string");}
    J val(int depth=0){require(depth<128,"JSON nesting too deep");ws();require(p<e,"truncated JSON");J j;if(*p=='{'){++p;j.k=J::Obj;if(!take('}')){do{auto k=str();require(take(':'),"expected colon");j.o.emplace(std::move(k),val(depth+1));}while(take(','));require(take('}'),"expected object end");}}else if(*p=='['){++p;j.k=J::Arr;if(!take(']')){do{j.a.push_back(val(depth+1));}while(take(','));require(take(']'),"expected array end");}}else if(*p=='"'){j.k=J::Str;j.s=str();}else if(*p=='t'||*p=='f'||*p=='n'){const char* s=*p=='t'?"true":*p=='f'?"false":"null";size_t n=strlen(s);require(size_t(e-p)>=n&&memcmp(p,s,n)==0,"invalid literal");j.k=*p=='n'?J::Null:J::Bool;j.n=*p=='t';p+=n;}else{const char* b=p;if(*p=='-')++p;while(p<e&&(*p>='0'&&*p<='9'))++p;if(p<e&&*p=='.'){++p;while(p<e&&isdigit((unsigned char)*p))++p;}if(p<e&&(*p=='e'||*p=='E')){++p;if(p<e&&(*p=='+'||*p=='-'))++p;while(p<e&&isdigit((unsigned char)*p))++p;}require(p>b,"invalid JSON token");std::string t(b,p);char* q=nullptr;j.n=strtod(t.c_str(),&q);require(q==t.c_str()+t.size()&&std::isfinite(j.n),"invalid JSON number");j.k=J::Num;}return j;}
};
static RawBuffer base64(const std::string& s,size_t start){RawBuffer out;require(out.alloc((s.size()-start)/4*3+1),"base64 out of memory");size_t pos=0;uint32_t bits=0;int n=0;for(size_t i=start;i<s.size();++i){unsigned char c=s[i];if(c=='=')break;int v=c>='A'&&c<='Z'?c-'A':c>='a'&&c<='z'?c-'a'+26:c>='0'&&c<='9'?c-'0'+52:c=='+'?62:c=='/'?63:-1;require(v>=0,"invalid base64 buffer");bits=(bits<<6)|unsigned(v);n+=6;if(n>=8){n-=8;out[pos++]=char(bits>>n);}}out[pos]=0;out.len=pos;return out;}
static std::string relativeUri(const std::string& uri){std::string s;for(size_t i=0;i<uri.size();++i){char c=uri[i];if(c=='%'){require(i+2<uri.size()&&Parser::hex(uri[i+1])>=0&&Parser::hex(uri[i+2])>=0,"invalid buffer URI");c=char(Parser::hex(uri[i+1])*16+Parser::hex(uri[i+2]));i+=2;}require(c!=0&&c!=':'&&c!='?'&&c!='#'&&c!='\\',"external buffer must be local relative URI");s+=c;}require(!s.empty()&&s[0]!='/',"external buffer must be relative");for(size_t p=0;p<s.size();){size_t q=s.find('/',p);require(s.substr(p,q==std::string::npos?q:q-p)!="..","parent-directory buffer URI blocked");if(q==std::string::npos)break;p=q+1;}return s;}
struct Bytes {const char* p=nullptr;size_t n=0;};
struct Access {
    const char* p=nullptr;size_t count=0,stride=0,cs=0,components=0;int type=0;bool norm=false;std::vector<char> owned;
    const char* data()const{return owned.empty()?p:owned.data();}
    float get(size_t i,size_t c)const{const char* q=data()+i*stride+c*cs;switch(type){case 5126:return leFloat(q);case 5120:{int8_t x;memcpy(&x,q,1);return norm?std::max(-1.f,x/127.f):float(x);}case 5121:{auto x=(uint8_t)*q;return norm?x/255.f:float(x);}case 5122:{int16_t x;memcpy(&x,q,2);return norm?std::max(-1.f,x/32767.f):float(x);}case 5123:{uint16_t x;memcpy(&x,q,2);return norm?x/65535.f:float(x);}case 5125:return float(le32(q));default:return 0;}}
    uint32_t index(size_t i,size_t c=0)const{const char* q=data()+i*stride+c*cs;if(type==5121)return (uint8_t)*q;if(type==5123){uint16_t x;memcpy(&x,q,2);return x;}return le32(q);}
};
static size_t componentSize(int t){switch(t){case 5120:case 5121:return 1;case 5122:case 5123:return 2;case 5125:case 5126:return 4;default:throw Error("unsupported accessor component");}}
struct Doc {
    J root;std::vector<RawBuffer> storage;std::vector<Bytes> buffers;
    Bytes view(size_t i)const{const J& v=root["bufferViews"].at(i);size_t b=v["buffer"].u(SIZE_MAX), off=v["byteOffset"].u(), len=v["byteLength"].u();require(b<buffers.size()&&off<=buffers[b].n&&len<=buffers[b].n-off,"bufferView outside buffer");require(!v["extensions"].has("EXT_meshopt_compression"),"meshopt compression unsupported");return {buffers[b].p+off,len};}
    Access access(size_t i)const{const J& a=root["accessors"].at(i);Access x;x.type=int(a["componentType"].u());x.cs=componentSize(x.type);x.count=a["count"].u();require(x.count&&x.count<=size_t(INT32_MAX),"invalid accessor count");auto t=a["type"].s;x.components=t=="SCALAR"?1:t=="VEC2"?2:t=="VEC3"?3:t=="VEC4"?4:t=="MAT4"?16:0;require(x.components!=0&& (x.components!=16||x.cs==4),"unsupported accessor type");x.norm=a["normalized"].n!=0;size_t elem=x.components*x.cs;x.stride=elem;
        if(a.has("bufferView")){size_t vi=a["bufferView"].u();auto v=view(vi);x.stride=root["bufferViews"].at(vi)["byteStride"].u(elem);size_t off=a["byteOffset"].u();require(x.stride>=elem&&off<=v.n&&elem<=v.n-off&&(x.count-1)<=(v.n-off-elem)/x.stride,"accessor outside bufferView");x.p=v.p+off;}
        if(a.has("sparse")||!x.p){require(x.count<=SIZE_MAX/elem,"accessor overflow");x.owned.resize(x.count*elem);if(x.p)for(size_t k=0;k<x.count;++k)memcpy(x.owned.data()+k*elem,x.p+k*x.stride,elem);x.stride=elem;const J& s=a["sparse"];if(s.k!=J::Null){size_t n=s["count"].u();require(n<=x.count,"invalid sparse count");const J& si=s["indices"],&sv=s["values"];auto ib=view(si["bufferView"].u(SIZE_MAX)),vb=view(sv["bufferView"].u(SIZE_MAX));size_t io=si["byteOffset"].u(),vo=sv["byteOffset"].u();int it=int(si["componentType"].u());require(it==5121||it==5123||it==5125,"invalid sparse indices");size_t ic=componentSize(it);require(io<=ib.n&&vo<=vb.n&&n<=(ib.n-io)/ic&&n<=(vb.n-vo)/elem,"sparse data truncated");uint32_t prev=0;for(size_t k=0;k<n;++k){const char* q=ib.p+io+k*ic;uint32_t idx=ic==1?(uint8_t)*q:ic==2?uint32_t((uint8_t)q[0])|(uint32_t((uint8_t)q[1])<<8):le32(q);require(idx<x.count&&(!k||idx>prev),"invalid sparse index");prev=idx;memcpy(x.owned.data()+idx*elem,vb.p+vo+k*elem,elem);}}}
        return x;
    }
    void open(const RawBuffer& data,const std::string& path){const char* p=data.data();size_t n=data.size()-1;Bytes json{p,n},bin{};if(n>=4&&le32(p)==0x46546c67){require(n>=20&&le32(p+4)==2&&le32(p+8)==n,"invalid GLB header");size_t off=12;bool got=false;while(off<n){require(n-off>=8,"truncated GLB chunk");size_t len=le32(p+off);uint32_t type=le32(p+off+4);off+=8;require(len<=n-off&&len%4==0,"invalid GLB chunk length");if(type==0x4e4f534a){require(!got&&off==20,"invalid JSON chunk");json={p+off,len};got=true;}else if(type==0x004e4942&&!bin.p)bin={p+off,len};off+=len;}require(got,"GLB missing JSON");}
        Parser parser{json.p,json.p+json.n};root=parser.val();parser.ws();require(parser.p==parser.e&&root.k==J::Obj,"invalid JSON document");require(root["asset"]["version"].s=="2.0","only glTF 2.0 supported");for(const auto& e:root["extensionsRequired"].a)require(e.s=="KHR_mesh_quantization","unsupported required glTF extension");
        const auto& bs=root["buffers"];storage.resize(bs.size());buffers.resize(bs.size());size_t slash=path.find_last_of("/\\");std::string dir=slash==std::string::npos?"":path.substr(0,slash+1);
        for(size_t i=0;i<bs.size();++i){const J& b=bs.at(i);size_t len=b["byteLength"].u();if(!b.has("uri")){require(i==0&&bin.p&&len<=bin.n,"missing GLB BIN buffer");buffers[i]={bin.p,len};}else{auto uri=b["uri"].s;if(uri.rfind("data:",0)==0){size_t c=uri.find(',');require(c!=std::string::npos&&uri.substr(0,c).find(";base64")!=std::string::npos,"unsupported data URI");storage[i]=base64(uri,c+1);require(storage[i].size()>=len,"short base64 buffer");}else{require(readFile(dir+relativeUri(uri),storage[i])&&storage[i].size()-1>=len,"cannot read external buffer");}buffers[i]={storage[i].data(),len};}}
    }
};
static ufbx_matrix matrix(const J& a){require(a.size()==16,"invalid matrix");ufbx_matrix m{};for(int i=0;i<4;++i){m.cols[i].x=a.at(i*4).f();m.cols[i].y=a.at(i*4+1).f();m.cols[i].z=a.at(i*4+2).f();}return m;}
static ufbx_matrix matrix(const Access& a,size_t i){ufbx_matrix m{};for(int c=0;c<4;++c){m.cols[c].x=a.get(i,c*4);m.cols[c].y=a.get(i,c*4+1);m.cols[c].z=a.get(i,c*4+2);}return m;}
struct Node {int parent=-1;ufbx_transform base=ufbx_identity_transform;ufbx_matrix local=ufbx_identity_matrix,world=ufbx_identity_matrix;bool matrixNode=false;};
struct Track {size_t node=0;int kind=0,interp=0,components=3;std::vector<float> time,value;};
static std::vector<Node> nodes;static std::vector<size_t> order;static std::vector<std::vector<Track>> clips;
static void clear(){nodes.clear();order.clear();clips.clear();}
static void world(const std::vector<ufbx_transform>* pose=nullptr){for(size_t i:order){auto& n=nodes[i];ufbx_matrix l=n.matrixNode?n.local:ufbx_transform_to_matrix(pose?&(*pose)[i]:&n.base);n.world=n.parent<0?l:ufbx_matrix_mul(&nodes[n.parent].world,&l);}}
static void apply(){for(auto& m:G.meshes){if(m.nodeId<0)continue;auto& w=nodes[m.nodeId].world;toGL(w,m.nodeM);if(m.skinned){for(size_t i=0;i<m.boneNode.size();++i){auto b=ufbx_matrix_mul(&nodes[m.boneNode[i]].world,&m.g2b[i]);toM12(b,&m.boneM[i*12]);}toM12(w,&m.boneM[m.boneNode.size()*12]);if(!m.gpuSkinned)skinMesh(m);}}for(size_t i=0;i<G.boneNode.size();++i){auto t=nodes[G.boneNode[i]].world.cols[3];G.bonePos[i*3]=float(t.x);G.bonePos[i*3+1]=float(t.y);G.bonePos[i*3+2]=float(t.z);}}
static void evaluate(int clip,double time){if(clip<0||size_t(clip)>=clips.size())return;std::vector<ufbx_transform> pose;pose.reserve(nodes.size());for(auto& n:nodes)pose.push_back(n.base);for(auto& t:clips[clip]){size_t b=std::upper_bound(t.time.begin(),t.time.end(),float(time))-t.time.begin();size_t i=b?b-1:0,j=std::min(b,t.time.size()-1);float dt=t.time[j]-t.time[i],f=dt>0?std::clamp(float((time-t.time[i])/dt),0.f,1.f):0.f;float v[4]={};int c=t.components;size_t stride=c*(t.interp==2?3:1);const float* a=&t.value[i*stride+(t.interp==2?c:0)],*z=&t.value[j*stride+(t.interp==2?c:0)];
        if(t.interp==2&&i!=j){float f2=f*f,f3=f2*f;for(int k=0;k<c;++k)v[k]=(2*f3-3*f2+1)*a[k]+(f3-2*f2+f)*dt*a[c+k]+(-2*f3+3*f2)*z[k]+(f3-f2)*dt*z[k-c];}
        else if(t.kind==1&&t.interp==0&&i!=j){float dot=0;for(int k=0;k<4;++k)dot+=a[k]*z[k];float sign=dot<0?-1.f:1.f;dot=std::clamp(std::fabs(dot),0.f,1.f);float wa=1-f,wb=f;if(dot<.9995f){float angle=acosf(dot),den=sinf(angle);wa=sinf((1-f)*angle)/den;wb=sinf(f*angle)/den;}for(int k=0;k<4;++k)v[k]=a[k]*wa+z[k]*wb*sign;}
        else for(int k=0;k<c;++k)v[k]=t.interp==1?a[k]:a[k]+(z[k]-a[k])*f;
        auto& p=pose[t.node];if(t.kind==0)p.translation={v[0],v[1],v[2]};else if(t.kind==2)p.scale={v[0],v[1],v[2]};else {float l=sqrtf(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]+v[3]*v[3]);if(l>1e-12f)p.rotation={v[0]/l,v[1]/l,v[2]/l,v[3]/l};}}
    world(&pose);apply();}
static void generateNormals(Mesh& m){
    // glTF missing NORMAL means flat shading. Expand only this exceptional path.
    if(!m.nonIndexed){std::vector<Vtx> v(m.idx.size());std::vector<std::array<float,2>> uv;std::vector<Inf> inf;if(!m.uv.empty())uv.resize(v.size());if(m.skinned)inf.resize(v.size());parallelFor(v.size(),32768,[&](size_t a,size_t b){for(size_t i=a;i<b;++i){size_t j=m.idx[i];v[i]=m.v[j];if(!uv.empty())uv[i]=m.uv[j];if(!inf.empty())inf[i]=m.inf[j];}});m.v.swap(v);m.uv.swap(uv);m.inf.swap(inf);std::vector<uint32_t>().swap(m.idx);m.nonIndexed=true;}
    parallelFor(m.v.size()/3,32768,[&](size_t a,size_t b){for(size_t i=a;i<b;++i){Vtx* v=&m.v[i*3];auto n=faceNormal(v[0].p,v[1].p,v[2].p);int8_t pn[4];packNormal(n.x,n.y,n.z,pn);for(int j=0;j<3;++j)memcpy(v[j].n,pn,4);}});
}
static bool load(const RawBuffer& data,const std::string& path,std::string& err){try{Doc d;d.open(data,path);auto& r=d.root;nodes.resize(r["nodes"].size());std::vector<uint8_t> active(nodes.size()),seen(nodes.size()),joint(nodes.size());for(size_t i=0;i<nodes.size();++i){const auto& j=r["nodes"].at(i);auto& n=nodes[i];if(j.has("matrix")){n.matrixNode=true;n.local=matrix(j["matrix"]);}else{auto vec=[&](const char* key,ufbx_vec3& v){if(j.has(key)){auto& a=j[key];require(a.size()==3,"invalid TRS");v={a.at(0).f(),a.at(1).f(),a.at(2).f()};}};vec("translation",n.base.translation);vec("scale",n.base.scale);if(j.has("rotation")){auto& a=j["rotation"];require(a.size()==4,"invalid quaternion");n.base.rotation={a.at(0).f(),a.at(1).f(),a.at(2).f(),a.at(3).f()};}}for(auto& c:j["children"].a){size_t k=c.u();require(k<nodes.size()&&nodes[k].parent<0&&k!=i,"invalid node hierarchy");nodes[k].parent=int(i);}}
        // Parent-first traversal, including joints outside the selected scene.
        for(size_t i=0;i<nodes.size();++i)if(nodes[i].parent<0)order.push_back(i);for(size_t k=0;k<order.size();++k){size_t i=order[k];require(!seen[i],"node cycle");seen[i]=1;for(auto& c:r["nodes"].at(i)["children"].a)order.push_back(c.u());}require(order.size()==nodes.size(),"node hierarchy cycle");
        if(r["scenes"].size()){const auto& s=r["scenes"].at(r["scene"].u());for(auto& i:s["nodes"].a){size_t k=i.u();require(k<nodes.size(),"invalid scene node");active[k]=1;}for(size_t i:order)if(nodes[i].parent>=0&&active[nodes[i].parent])active[i]=1;}else std::fill(active.begin(),active.end(),1);
        world();for(size_t ni:order){const auto& j=r["nodes"].at(ni);if(!active[ni]||!j.has("mesh"))continue;const auto& gm=r["meshes"].at(j["mesh"].u());for(const auto& pr:gm["primitives"].a){require(!pr["extensions"].has("KHR_draco_mesh_compression"),"Draco compression unsupported");auto& attr=pr["attributes"];require(attr.has("POSITION"),"primitive missing POSITION");size_t mode=pr["mode"].u(4);if(mode<4||mode>6){OutputDebugStringA("[OnePeek3D] glTF: non-triangle primitive skipped\n");continue;}require(!pr["targets"].size(),"morph targets unsupported");Mesh m;m.nodeId=int(ni);auto pos=d.access(attr["POSITION"].u());require(pos.components==3,"invalid POSITION accessor");size_t n=pos.count;m.v.resize(n);Access norm,uv,col,joints,weights;auto optional=[&](const char* k,Access& a,size_t c){if(attr.has(k)){a=d.access(attr[k].u());require(a.count==n&&a.components==c,"attribute count/type mismatch");}};optional("NORMAL",norm,3);optional("TEXCOORD_0",uv,2);if(attr.has("COLOR_0")){col=d.access(attr["COLOR_0"].u());require(col.count==n&&(col.components==3||col.components==4),"invalid COLOR_0");}if(uv.count)m.uv.resize(n);float tint[4]={.72f,.74f,.78f,1};if(pr.has("material")){auto& mat=r["materials"].at(pr["material"].u());auto& f=mat["pbrMetallicRoughness"]["baseColorFactor"];for(int c=0;c<4;++c)tint[c]=f.size()==4?f.at(c).f():1.f;}
            if(j.has("skin")){auto& sk=r["skins"].at(j["skin"].u());optional("JOINTS_0",joints,4);optional("WEIGHTS_0",weights,4);require(joints.count&&weights.count&&(joints.type==5121||joints.type==5123),"invalid skin attributes");require(sk["joints"].size()>0&&sk["joints"].size()<65535,"invalid joint count");Access ib;if(sk.has("inverseBindMatrices")){ib=d.access(sk["inverseBindMatrices"].u());require(ib.components==16&&ib.count>=sk["joints"].size(),"invalid inverse bind matrices");}for(size_t k=0;k<sk["joints"].size();++k){size_t id=sk["joints"].at(k).u();require(id<nodes.size(),"invalid joint node");joint[id]=1;m.boneNode.push_back(int(id));m.g2b.push_back(ib.count?matrix(ib,k):ufbx_identity_matrix);}m.skinned=true;m.gpuSkinned=gGpuSkinReady&&m.boneNode.size()+1<=MAX_GPU_BONES;m.boneM.resize((m.boneNode.size()+1)*12);m.inf.resize(n);}
            std::atomic<bool> bad{false};parallelFor(n,32768,[&](size_t a,size_t b){for(size_t i=a;i<b;++i){Vtx v{};float nn[3]={};for(int c=0;c<3;++c){v.p[c]=pos.get(i,c);if(!std::isfinite(v.p[c]))bad=true;nn[c]=norm.count?norm.get(i,c):0;if(!std::isfinite(nn[c]))bad=true;}packNormal(nn[0],nn[1],nn[2],v.n);for(int c=0;c<4;++c){float f=tint[c]*(col.count&&size_t(c)<col.components?col.get(i,c):1.f);v.c[c]=uint8_t(std::isfinite(f)?std::clamp(f*255.f,0.f,255.f):0);}m.v[i]=v;if(uv.count){m.uv[i]={uv.get(i,0),1.f-uv.get(i,1)};if(!std::isfinite(m.uv[i][0])||!std::isfinite(m.uv[i][1]))bad=true;}if(m.skinned){Inf f{};float sum=0;int cnt=0;for(int c=0;c<4;++c){uint32_t id=joints.index(i,c);float w=weights.get(i,c);if(id>=m.boneNode.size()){bad=true;continue;}if(w>0&&std::isfinite(w)){f.b[cnt]=uint16_t(id);f.w[cnt++]=w;sum+=w;}}if(sum>0){for(int k=0;k<cnt;++k)f.w[k]/=sum;}else{f.b[0]=uint16_t(m.boneNode.size());f.w[0]=1;}m.inf[i]=f;}}});require(!bad,"invalid vertex or joint index");
            Access ix;if(pr.has("indices")){ix=d.access(pr["indices"].u());require(ix.components==1&&(ix.type==5121||ix.type==5123||ix.type==5125),"invalid index accessor");}size_t cnt=ix.count?ix.count:n;auto get=[&](size_t i){uint32_t x=ix.count?ix.index(i):uint32_t(i);require(x<n,"index outside POSITION");return x;};if(mode==4){require(cnt%3==0,"invalid triangle index count");if(!ix.count)m.nonIndexed=true;else{m.idx.resize(cnt);for(size_t i=0;i<cnt;++i)m.idx[i]=get(i);}}else{require(cnt>=3&&cnt-2<=size_t(INT32_MAX)/3,"invalid strip/fan size");m.idx.reserve((cnt-2)*3);for(size_t i=2;i<cnt;++i){uint32_t a=get(mode==6?0:i-2),b=get(i-1),c=get(i);if(mode==5&&(i&1))std::swap(a,b);m.idx.insert(m.idx.end(),{a,b,c});}}
            if(!norm.count)generateNormals(m);if(m.skinned&&!m.gpuSkinned)m.out=m.v;G.verts+=m.v.size();G.tris+=(m.nonIndexed?m.v.size():m.idx.size())/3;G.meshes.push_back(std::move(m));}}
        require(!G.meshes.empty(),"no supported triangle meshes");
        {
            size_t imgIdx=SIZE_MAX;
            for(const auto& mat:r["materials"].a){const auto& bct=mat["pbrMetallicRoughness"]["baseColorTexture"];if(bct.has("index")){size_t ti=bct["index"].u(SIZE_MAX);if(ti<r["textures"].size()){const auto& tx=r["textures"].at(ti);if(tx.has("source")){imgIdx=tx["source"].u(SIZE_MAX);break;}}}}
            if(imgIdx==SIZE_MAX){for(const auto& tx:r["textures"].a){if(tx.has("source")){imgIdx=tx["source"].u(SIZE_MAX);break;}}}
            if(imgIdx==SIZE_MAX&&r["images"].size())imgIdx=0;
            if(imgIdx<r["images"].size()){
                const auto& img=r["images"].at(imgIdx);
                if(img.has("bufferView")){
                    auto bv=d.view(img["bufferView"].u());
                    G.embeddedTexData.assign((const uint8_t*)bv.p,(const uint8_t*)bv.p+bv.n);
                    std::string ext=".png";const auto& mime=img["mimeType"].s;
                    if(mime.find("jpeg")!=std::string::npos||mime.find("jpg")!=std::string::npos)ext=".jpg";
                    else if(mime.find("bmp")!=std::string::npos)ext=".bmp";
                    G.embeddedTexName=img["name"].s.empty()?("gltf_texture"+ext):(img["name"].s+ext);
                }else if(img.has("uri")){
                    const auto& uri=img["uri"].s;
                    if(uri.rfind("data:",0)==0){
                        size_t c=uri.find(',');
                        if(c!=std::string::npos&&uri.substr(0,c).find(";base64")!=std::string::npos){
                            auto raw=base64(uri,c+1);
                            G.embeddedTexData.assign((const uint8_t*)raw.data(),(const uint8_t*)raw.data()+raw.size());
                            std::string ext=".png";
                            if(uri.find("image/jpeg")!=std::string::npos||uri.find("image/jpg")!=std::string::npos)ext=".jpg";
                            else if(uri.find("image/bmp")!=std::string::npos)ext=".bmp";
                            G.embeddedTexName="gltf_texture"+ext;
                        }
                    }else{
                        try{G.modelTexHints.push_back(relativeUri(uri));}catch(...){}
                    }
                }
            }
        }
        std::vector<int> bi(nodes.size(),-1);for(size_t i=0;i<nodes.size();++i)if(joint[i]){bi[i]=int(G.boneNode.size());G.boneNode.push_back(int(i));}G.bonePos.resize(G.boneNode.size()*3);for(size_t i=0;i<nodes.size();++i)if(bi[i]>=0&&nodes[i].parent>=0&&bi[nodes[i].parent]>=0)G.boneSeg.push_back({bi[nodes[i].parent],bi[i]});
        G.fps=30;auto ab=LoadClock::now();for(auto& a:r["animations"].a){std::vector<Track> tracks;double t0=1e30,t1=-1e30;for(auto& ch:a["channels"].a){auto& target=ch["target"];auto path=target["path"].s;require(path!="weights","morph animation unsupported");if(path!="translation"&&path!="rotation"&&path!="scale")continue;Track tr;tr.node=target["node"].u(SIZE_MAX);require(tr.node<nodes.size()&&!nodes[tr.node].matrixNode,"invalid animation node");tr.kind=path=="translation"?0:path=="rotation"?1:2;tr.components=tr.kind==1?4:3;auto& s=a["samplers"].at(ch["sampler"].u());auto in=d.access(s["input"].u()),out=d.access(s["output"].u());auto ip=s["interpolation"].s;require(ip.empty()||ip=="LINEAR"||ip=="STEP"||ip=="CUBICSPLINE","unsupported interpolation");tr.interp=ip=="STEP"?1:ip=="CUBICSPLINE"?2:0;require(in.components==1&&out.components==size_t(tr.components)&&out.count==in.count*(tr.interp==2?3:1),"invalid animation accessor");tr.time.resize(in.count);tr.value.resize(out.count*out.components);for(size_t i=0;i<in.count;++i){tr.time[i]=in.get(i,0);require(std::isfinite(tr.time[i])&&(!i||tr.time[i]>tr.time[i-1]),"invalid animation time");}for(size_t i=0;i<out.count;++i)for(size_t c=0;c<out.components;++c){float x=out.get(i,c);require(std::isfinite(x),"invalid animation value");tr.value[i*out.components+c]=x;}t0=std::min(t0,double(tr.time.front()));t1=std::max(t1,double(tr.time.back()));tracks.push_back(std::move(tr));}if(!tracks.empty()){require((t1-t0)*G.fps<INT32_MAX-1,"animation too long");Anim aout;aout.name=a["name"].s.empty()?"Animation "+std::to_string(clips.size()+1):a["name"].s;aout.t0=t0;aout.t1=t1;aout.frames=std::max(1,int(std::ceil((t1-t0)*G.fps))+1);G.anims.push_back(std::move(aout));clips.push_back(std::move(tracks));}}char msg[128];snprintf(msg,sizeof(msg),"[OnePeek3D] glTF animation key load %.2f ms (%zu clips)\n",loadElapsedMs(ab,LoadClock::now()),clips.size());OutputDebugStringA(msg);apply();return true;
    }catch(const std::exception& e){err=std::string("glTF: ")+e.what();return false;}}
} // namespace gltf_fast
