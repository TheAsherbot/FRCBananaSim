
#include "Field/FieldLoader.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <cmath>
namespace FRCBananaSim::Field {
namespace fs=std::filesystem;
static std::string EnvVar(const char* name){
#ifdef _MSC_VER
    char* v=nullptr; size_t n=0;
    if(_dupenv_s(&v,&n,name)!=0||!v) return {};
    std::string out=v; free(v); return out;
#else
    const char* v=std::getenv(name); return v?v:"";
#endif
}
static bool IsPack(const fs::path& d){ return fs::exists(d/"field.json"); }
std::vector<std::string> ListFieldPacks(const fs::path& resourcesDir){
    std::vector<std::string> out; auto root=resourcesDir/"Fields";
    std::error_code ec; if(!fs::exists(root,ec)) return out;
    for(auto&e:fs::directory_iterator(root,ec)) if(e.is_directory()&&IsPack(e.path()))
        out.push_back(e.path().filename().string());
    // Directory iteration order is unspecified; callers that fall back
    // to packs[0] must not get a different field per filesystem.
    std::sort(out.begin(),out.end());
    return out;
}
std::optional<fs::path> DiscoverFieldPack(const std::string& arg,const fs::path& resourcesDir){
    std::string want=arg;
    if(want.empty()) want=EnvVar("BANANASIM_FIELD");
    if(want.empty()) for(auto cfg:{fs::path("banana_sim.cfg"),resourcesDir/"banana_sim.cfg"}){
        std::ifstream f(cfg); std::string line;
        while(std::getline(f,line)){
            while(!line.empty()&&(line.back()=='\r'||line.back()==' '||line.back()=='\t')) line.pop_back();
            if(line.rfind("field=",0)==0) want=line.substr(6);
        }
        if(!want.empty()) break; }
    if(!want.empty()){
        if(IsPack(want)) return fs::path(want);
        auto byName=resourcesDir/"Fields"/want;
        if(IsPack(byName)) return byName;
        return std::nullopt; // explicit but missing: fail closed
    }
    auto packs=ListFieldPacks(resourcesDir);
    if(packs.size()==1) return resourcesDir/"Fields"/packs[0];
    return std::nullopt;
}
bool ParseAprilTagLayoutJson(const std::string& text,const std::string& sourceName,
                             AprilTagLayout& out,std::string& error){
    out=AprilTagLayout{};
    try{ auto j=nlohmann::json::parse(text);
        // Two official WPILib shapes: AprilTagFieldLayout JSON (tags[] +
        // field{}, Blue-origin) and the fields resource inside the WPILib
        // library zip/jar (field-tags[] + field-dimensions{}, center-origin
        // facing Red). The latter is converted to Blue-origin below.
        bool centerOrigin=false;
        std::string tagsKey="tags";
        if(!j.contains("tags")&&j.contains("field-tags")){ tagsKey="field-tags"; centerOrigin=true; }
        if(!j.contains(tagsKey)||!j[tagsKey].is_array()||j[tagsKey].empty()){
            error="no tags[] in "+sourceName+" (expected WPILib AprilTagFieldLayout JSON)";
            return false; }
        if(j.contains("field")){ out.fieldLengthM=j["field"].value("length",0.0);
            out.fieldWidthM=j["field"].value("width",0.0); }
        if(j.contains("field-dimensions")){ out.fieldLengthM=j["field-dimensions"].value("length",0.0);
            out.fieldWidthM=j["field-dimensions"].value("width",0.0); }
        for(auto&t:j[tagsKey]){ AprilTag a; a.id=t.value("ID",0);
            if(t.contains("pose")&&t["pose"].contains("translation")){ auto&tr=t["pose"]["translation"];
                a.pos={tr.value("x",0.0),tr.value("y",0.0),tr.value("z",0.0)};
                if(centerOrigin){ a.pos.x=out.fieldLengthM/2.0-a.pos.x;
                    a.pos.y=out.fieldWidthM/2.0-a.pos.y; } }
            if(t.contains("pose")&&t["pose"].contains("rotation")&&
               t["pose"]["rotation"].contains("quaternion")){
                auto&q=t["pose"]["rotation"]["quaternion"];
                double w=q.value("W",q.value("w",1.0)), x=q.value("X",q.value("x",0.0)),
                       y=q.value("Y",q.value("y",0.0)), z=q.value("Z",q.value("z",0.0));
                a.yawDeg=std::atan2(2.0*(w*z+x*y),1.0-2.0*(y*y+z*z))*180.0/3.141592653589793;
                if(centerOrigin){ a.yawDeg+=180.0; if(a.yawDeg>180.0) a.yawDeg-=360.0; } }
            out.tags.push_back(a); }
    }catch(std::exception&e){ error=e.what(); return false; }
    return true;
}
bool LoadAprilTagLayout(const fs::path& path,AprilTagLayout& out,std::string& error){
    std::ifstream f(path); if(!f){ error="cannot open "+path.string(); return false; }
    std::stringstream ss; ss<<f.rdbuf();
    return ParseAprilTagLayoutJson(ss.str(),path.string(),out,error);
}
bool LoadAprilTags(const fs::path& path,std::vector<AprilTag>& out,std::string& error){
    AprilTagLayout layout; if(!LoadAprilTagLayout(path,layout,error)) return false;
    out=layout.tags; return true;
}
}
