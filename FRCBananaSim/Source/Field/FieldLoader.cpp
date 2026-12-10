
#include "Field/FieldLoader.h"
#include <nlohmann/json.hpp>
#include <cstdlib>
#include <fstream>
#include <sstream>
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
    return out;
}
std::optional<fs::path> DiscoverFieldPack(const std::string& arg,const fs::path& resourcesDir){
    std::string want=arg;
    if(want.empty()) want=EnvVar("BANANASIM_FIELD");
    if(want.empty()) for(auto cfg:{fs::path("banana_sim.cfg"),resourcesDir/"banana_sim.cfg"}){
        std::ifstream f(cfg); std::string line;
        while(std::getline(f,line)) if(line.rfind("field=",0)==0) want=line.substr(6);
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
bool LoadAprilTags(const fs::path& path,std::vector<AprilTag>& out,std::string& error){
    std::ifstream f(path); if(!f){ error="cannot open "+path.string(); return false; }
    std::stringstream ss; ss<<f.rdbuf();
    try{ auto j=nlohmann::json::parse(ss.str());
        for(auto&t:j.value("tags",nlohmann::json::array())){ AprilTag a; a.id=t.value("ID",0);
            if(t.contains("pose")&&t["pose"].contains("translation")){ auto&tr=t["pose"]["translation"];
                a.pos={tr.value("x",0.0),tr.value("y",0.0),tr.value("z",0.0)}; }
            out.push_back(a); }
    }catch(std::exception&e){ error=e.what(); return false; }
    return true;
}
}
