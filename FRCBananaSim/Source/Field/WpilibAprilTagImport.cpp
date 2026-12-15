#include "Field/WpilibAprilTagImport.h"
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
namespace FRCBananaSim::Field {
namespace fs=std::filesystem;
static std::string Lower(std::string s){
    for(auto&c:s) c=(char)std::tolower((unsigned char)c); return s; }
static bool Contains(const std::string& s,const char* sub){
    return s.find(sub)!=std::string::npos; }
static std::string EnvVar(const char* name){
#ifdef _MSC_VER
    char* v=nullptr; size_t n=0;
    if(_dupenv_s(&v,&n,name)!=0||!v) return {};
    std::string out=v; free(v); return out;
#else
    const char* v=std::getenv(name); return v?v:"";
#endif
}
std::vector<fs::path> DefaultWpilibRoots(){
    std::vector<fs::path> roots;
    if(auto env=EnvVar("BANANASIM_WPILIB_ROOT"); !env.empty()) roots.push_back(env);
    roots.push_back("C:\\Users\\Public\\wpilib");
    if(auto home=EnvVar("USERPROFILE"); !home.empty())
        roots.push_back(fs::path(home)/"wpilib");
    if(auto home=EnvVar("HOME"); !home.empty())
        roots.push_back(fs::path(home)/"wpilib");
    return roots;
}
// --- minimal zip reader (stored + deflate), enough for jar/zip archives ---
struct ZipEntry { std::string name; uint16_t method=0;
    uint32_t compSize=0, rawSize=0, localOffset=0; };
static uint16_t U16(const std::string& b,size_t o){
    return (uint16_t)((uint8_t)b[o]|((uint8_t)b[o+1]<<8)); }
static uint32_t U32(const std::string& b,size_t o){
    return (uint32_t)(uint8_t)b[o]|((uint32_t)(uint8_t)b[o+1]<<8)|
           ((uint32_t)(uint8_t)b[o+2]<<16)|((uint32_t)(uint8_t)b[o+3]<<24); }
static bool ReadFile(const fs::path& p,std::string& out){
    std::ifstream f(p,std::ios::binary); if(!f) return false;
    out.assign(std::istreambuf_iterator<char>(f),std::istreambuf_iterator<char>());
    return true; }
static std::vector<ZipEntry> ListZip(const std::string& b){
    std::vector<ZipEntry> out;
    if(b.size()<22) return out;
    size_t eocd=std::string::npos; // end-of-central-directory, scan tail
    for(size_t i=b.size()-22;;--i){
        if(U32(b,i)==0x06054b50){ eocd=i; break; }
        if(i==0||b.size()-i>65557) break; }
    if(eocd==std::string::npos) return out;
    uint32_t count=U16(b,eocd+10); size_t o=U32(b,eocd+16);
    for(uint32_t i=0;i<count&&o+46<=b.size();++i){
        if(U32(b,o)!=0x02014b50) break;
        ZipEntry e; e.method=U16(b,o+10); e.compSize=U32(b,o+20);
        e.rawSize=U32(b,o+24); e.localOffset=U32(b,o+42);
        uint16_t nameLen=U16(b,o+28), extraLen=U16(b,o+30), commentLen=U16(b,o+32);
        if(o+46+nameLen>b.size()) break;
        e.name=b.substr(o+46,nameLen);
        out.push_back(e); o+=46+nameLen+extraLen+commentLen; }
    return out; }
// DEFLATE (RFC 1951) decoder.
struct BitReader { const uint8_t* p; size_t n, pos=0; uint32_t acc=0; int bits=0;
    int Get(int want){ while(bits<want){ if(pos>=n) return -1;
            acc|=(uint32_t)p[pos++]<<bits; bits+=8; }
        int v=(int)(acc&((1u<<want)-1)); acc>>=want; bits-=want; return v; } };
struct Huffman { // canonical codes, counts per length + sorted symbols
    uint16_t count[16]={}; std::vector<uint16_t> sym;
    bool Build(const std::vector<uint8_t>& lens){
        for(auto l:lens){ if(l>15) return false; count[l]++; }
        if(count[0]==lens.size()) return false;
        uint16_t offs[16]={};
        for(int i=1;i<15;++i) offs[i+1]=(uint16_t)(offs[i]+count[i]);
        sym.assign(lens.size(),0);
        for(size_t i=0;i<lens.size();++i) if(lens[i]) sym[offs[lens[i]]++]=(uint16_t)i;
        return true; }
    int Decode(BitReader& br) const {
        int code=0, first=0, index=0;
        for(int len=1;len<16;++len){ int bit=br.Get(1); if(bit<0) return -1;
            code|=bit; int cnt=count[len];
            if(code-first<cnt) return sym[index+(code-first)];
            index+=cnt; first=(first+cnt)<<1; code<<=1; }
        return -1; } };
static bool Inflate(const uint8_t* in,size_t inSize,std::string& out,size_t rawSize){
    static const int lenBase[]={3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,
        51,59,67,83,99,115,131,163,195,227,258};
    static const int lenExtra[]={0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
    static const int distBase[]={1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,
        385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
    static const int distExtra[]={0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
    BitReader br{in,inSize}; out.clear(); out.reserve(rawSize);
    for(;;){
        int last=br.Get(1), type=br.Get(2);
        if(last<0||type<0||type==3) return false;
        if(type==0){ br.acc=0; br.bits=0;
            if(br.pos+4>inSize) return false;
            uint16_t len=(uint16_t)(in[br.pos]|(in[br.pos+1]<<8)); br.pos+=4;
            if(br.pos+len>inSize) return false;
            out.append((const char*)in+br.pos,len); br.pos+=len; }
        else{
            Huffman lit, dist;
            if(type==1){
                std::vector<uint8_t> ll(288), dd(32,5);
                for(int i=0;i<288;++i) ll[i]=(uint8_t)(i<144?8:i<256?9:i<280?7:8);
                if(!lit.Build(ll)||!dist.Build(dd)) return false; }
            else{
                int hlit=br.Get(5), hdist=br.Get(5), hclen=br.Get(4);
                if(hlit<0||hdist<0||hclen<0) return false;
                hlit+=257; hdist+=1; hclen+=4;
                static const int order[]={16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};
                std::vector<uint8_t> cl(19,0);
                for(int i=0;i<hclen;++i){ int v=br.Get(3); if(v<0) return false; cl[order[i]]=(uint8_t)v; }
                Huffman ch; if(!ch.Build(cl)) return false;
                std::vector<uint8_t> lens((size_t)hlit+hdist,0);
                for(size_t i=0;i<lens.size();){
                    int s=ch.Decode(br); if(s<0) return false;
                    if(s<16) lens[i++]=(uint8_t)s;
                    else if(s==16){ if(i==0) return false; int r=br.Get(2); if(r<0) return false;
                        uint8_t prev=lens[i-1];
                        for(int k=0;k<3+r&&i<lens.size();++k) lens[i++]=prev; }
                    else if(s==17){ int r=br.Get(3); if(r<0) return false;
                        i=std::min(lens.size(),i+(size_t)(3+r)); }
                    else { int r=br.Get(7); if(r<0) return false;
                        i=std::min(lens.size(),i+(size_t)(11+r)); } }
                if(!lit.Build(std::vector<uint8_t>(lens.begin(),lens.begin()+hlit))||
                   !dist.Build(std::vector<uint8_t>(lens.begin()+hlit,lens.end())))
                    return false; }
            for(;;){
                int s=lit.Decode(br); if(s<0) return false;
                if(s<256) out.push_back((char)s);
                else if(s==256) break;
                else{ int li=s-257; if(li>28) return false;
                    int len=lenBase[li];
                    if(lenExtra[li]){ int e=br.Get(lenExtra[li]); if(e<0) return false; len+=e; }
                    int ds=dist.Decode(br); if(ds<0||ds>29) return false;
                    int d=distBase[ds];
                    if(distExtra[ds]){ int e=br.Get(distExtra[ds]); if(e<0) return false; d+=e; }
                    if((size_t)d>out.size()) return false;
                    size_t from=out.size()-(size_t)d;
                    for(int k=0;k<len;++k) out.push_back(out[from+(size_t)k]); }
                if(out.size()>rawSize+65536) return false; } }
        if(last) break; }
    return out.size()==rawSize; }
static bool ExtractZipEntry(const std::string& b,const ZipEntry& e,std::string& out){
    size_t o=e.localOffset;
    if(o+30>b.size()||U32(b,o)!=0x04034b50) return false;
    size_t data=o+30+U16(b,o+26)+U16(b,o+28);
    if(data+e.compSize>b.size()) return false;
    if(e.method==0){ out=b.substr(data,e.compSize); return out.size()==e.rawSize; }
    if(e.method==8)
        return Inflate((const uint8_t*)b.data()+data,e.compSize,out,e.rawSize);
    return false; }
// --- scanning ---
static bool IsLayoutEntry(const std::string& entryLower){
    if(entryLower.size()<5||entryLower.substr(entryLower.size()-5)!=".json")
        return false;
    // Official fields resources live under org/wpilib/fields/...; other
    // archives name layouts by perimeter/style. Either shape, any season.
    if(Contains(entryLower,"org/wpilib/fields/")) return true;
    std::string file=entryLower.substr(entryLower.find_last_of('/')+1);
    return Contains(file,"welded")||Contains(file,"andymark")||
           Contains(file,"apriltag")||Contains(file,"field-layout")||
           Contains(file,"field_layout"); }
static bool IsLayoutArchive(const fs::path& p){
    std::string name=Lower(p.filename().string());
    bool archive=name.size()>4&&(name.substr(name.size()-4)==".jar"||
                                 name.substr(name.size()-4)==".zip");
    return archive&&(Contains(name,"field")||Contains(name,"apriltag")); }
std::vector<WpilibLayoutCandidate> ScanWpilibAprilTagLayouts(
        const std::vector<fs::path>& roots){
    // Dedupe by entry name, keeping the lexicographically last archive
    // (newest WPILib version in the maven tree wins).
    std::map<std::string,WpilibLayoutCandidate> byEntry;
    for(auto&root:roots){
        std::error_code ec;
        if(!fs::exists(root,ec)) continue;
        for(auto it=fs::recursive_directory_iterator(root,ec);
             it!=fs::recursive_directory_iterator(); it.increment(ec)){
            if(ec) break;
            if(!it->is_regular_file(ec)||!IsLayoutArchive(it->path())) continue;
            std::string bytes; if(!ReadFile(it->path(),bytes)) continue;
            for(auto&e:ListZip(bytes)){
                if(!IsLayoutEntry(Lower(e.name))) continue;
                std::string text; if(!ExtractZipEntry(bytes,e,text)) continue;
                AprilTagLayout layout; std::string err;
                if(!ParseAprilTagLayoutJson(text,e.name,layout,err)||
                   layout.tags.empty()) continue;
                WpilibLayoutCandidate c;
                c.archive=it->path(); c.entry=e.name;
                c.displayName=fs::path(e.name).filename().string();
                c.tagCount=(int)layout.tags.size();
                c.fieldLengthM=layout.fieldLengthM;
                c.fieldWidthM=layout.fieldWidthM;
                auto found=byEntry.find(e.name);
                if(found==byEntry.end()||
                   c.archive.string()>found->second.archive.string())
                    byEntry[e.name]=c; } } }
    std::vector<WpilibLayoutCandidate> out;
    for(auto&[k,c]:byEntry) out.push_back(c);
    std::sort(out.begin(),out.end(),[](const WpilibLayoutCandidate&a,
                                       const WpilibLayoutCandidate&b){
        return a.displayName<b.displayName; });
    return out; }
bool ImportWpilibAprilTagLayout(const WpilibLayoutCandidate& candidate,
                                const fs::path& packDir,
                                AprilTagLayout& out,std::string& error){
    std::string bytes;
    if(!ReadFile(candidate.archive,bytes)){
        error="cannot open "+candidate.archive.string(); return false; }
    for(auto&e:ListZip(bytes)) if(e.name==candidate.entry){
        std::string text;
        if(!ExtractZipEntry(bytes,e,text)){
            error="cannot extract "+e.name+" from "+candidate.archive.string();
            return false; }
        if(!ParseAprilTagLayoutJson(text,e.name,out,error)) return false;
        std::error_code ec; fs::create_directories(packDir,ec);
        std::ofstream f(packDir/"apriltags.json",std::ios::binary);
        if(!f){ error="cannot write "+(packDir/"apriltags.json").string();
            return false; }
        f<<text; return (bool)f; }
    error=candidate.entry+" not found in "+candidate.archive.string();
    return false; }
}
