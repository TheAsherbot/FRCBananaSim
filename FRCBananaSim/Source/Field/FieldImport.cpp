#include "Field/FieldImport.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
namespace FRCBananaSim::Field {
using nlohmann::json;
namespace fs = std::filesystem;
static std::string Lower(std::string s){ for(auto&c:s)c=std::tolower((unsigned char)c); return s; }
static bool Contains(const std::string& s,const char* k){ return Lower(s).find(k)!=std::string::npos; }
static bool IsVisualOnly(const std::string& name, glm::dvec3 size){
    // Carpet/floor/backdrop visuals must not become colliders.
    for(auto k:{"carpet","floor","ground","backdrop","visual","decal","logo","banner"})
        if(Contains(name,k)) return true;
    if(size.z<0.02 && size.x>3 && size.y>3) return true; // flat sheet = floor
    return false;
}
static glm::dvec3 Arr(const json& j){
    if(!j.is_array()||j.size()<3) return {0,0,0};
    return {j[0].get<double>(),j[1].get<double>(),j[2].get<double>()};
}
static void SeedManualDefaults(FieldManifest& m){
    // What CAD cannot tell us: rules. Seeded editable, marked in GUI.
    if(m.pieceTypes.empty())
        m.pieceTypes.push_back({"game_piece","Sphere","game_piece_foam",0.15,0.22,0.65,0.35,45000,{1,0.78,0.10}});
    if(m.pieceSpawns.empty())
        for(int i=0;i<6;i++)
            m.pieceSpawns.push_back({"game_piece",{m.fieldLengthM/2, m.fieldWidthM*(0.2+0.12*i), 0.1}});
    if(m.scoringZones.empty()){
        ScoringZone blue; blue.id="blue_score_EDIT_ME"; blue.alliance="Blue";
        blue.type="PieceEntersZone"; blue.shape="Cylinder";
        blue.centerM={m.fieldLengthM*0.28,m.fieldWidthM/2,1.5};
        blue.radiusM=0.5; blue.halfHeightM=0.3; blue.requireEntryDirection=true;
        blue.pointsAuto=blue.pointsTeleop=blue.pointsEndgame=1;
        ScoringZone red=blue; red.id="red_score_EDIT_ME"; red.alliance="Red";
        red.centerM.x=m.fieldLengthM-blue.centerM.x;
        m.scoringZones={blue,red};
    }
    if(m.matchTiming.segments.empty()){
        m.matchTiming={15,0,135,{}};
        m.matchTiming.segments={{"Auto","Auto","BothActive",0,15},
                                {"Teleop","Teleop","BothActive",15,135},
                                {"Endgame","Endgame","BothActive",135,150}};
    }
    if(m.allianceStations.empty()){
        double x1=m.fieldLengthM*0.2, x2=m.fieldLengthM-x1;
        m.allianceStations={{"Blue1",{x1,m.fieldWidthM*0.75,0}},
                            {"Blue2",{x1,m.fieldWidthM*0.5,0}},
                            {"Blue3",{x1,m.fieldWidthM*0.25,0}},
                            {"Red1",{x2,m.fieldWidthM*0.25,180}},
                            {"Red2",{x2,m.fieldWidthM*0.5,180}},
                            {"Red3",{x2,m.fieldWidthM*0.75,180}}};
    }
}
bool ImportFusionFieldExport(const fs::path& input, FieldManifest& out,
                             FieldImportReport& rep, std::string& error){
    fs::path file=input;
    std::error_code ec;
    if(fs::is_directory(input,ec)){
        if(fs::exists(input/"field_import.json")) file=input/"field_import.json";
        else if(fs::exists(input/"manifest.json")) file=input/"manifest.json";
        else { error="no field_import.json or manifest.json in "+input.string(); return false; }
    }
    std::ifstream f(file); if(!f){ error="cannot open "+file.string(); return false; }
    std::stringstream ss; ss<<f.rdbuf();
    json j; try{ j=json::parse(ss.str()); }catch(std::exception&e){ error=e.what(); return false; }
    out=FieldManifest{}; rep=FieldImportReport{};
    out.seasonName=j.value("seasonName", j.value("name", std::string("Imported Field")));
    out.gameRulesId="imported";
    out.carpetMaterial="bilinear_carpet";
    out.visualGlb="visual.glb"; out.aprilTagLayout="apriltags.json";
    glm::dvec3 lo{1e9,1e9,1e9}, hi{-1e9,-1e9,-1e9}; bool haveBox=false;
    auto addBox=[&](const std::string& name, glm::dvec3 mn, glm::dvec3 mx){
        rep.occurrencesSeen++;
        glm::dvec3 size=mx-mn;
        if(size.x<=0||size.y<=0||size.z<=0){ rep.skippedVisual++; return; }
        lo={std::min(lo.x,mn.x),std::min(lo.y,mn.y),std::min(lo.z,mn.z)};
        hi={std::max(hi.x,mx.x),std::max(hi.y,mx.y),std::max(hi.z,mx.z)};
        haveBox=true;
        if(IsVisualOnly(name,size)){ rep.skippedVisual++;
            rep.notes.push_back("skipped visual-only: "+name); return; }
        Collider c; c.name=name; c.shape="Box"; c.material="polycarbonate";
        c.centerM=(mn+mx)*0.5; c.halfExtentsM=size*0.5;
        out.colliders.push_back(c); rep.collidersCreated++;
    };
    if(j.contains("occurrences")){
        for(auto&o:j["occurrences"]){
            if(!o.value("visible",true)){ rep.skippedVisual++; continue; }
            std::string name=o.value("name",std::string("Occurrence"));
            if(Contains(name,"apriltag")||Contains(name,"tag_")){ rep.aprilTagsFound++; continue; }
            if(o.contains("boundingBoxM"))
                addBox(name,Arr(o["boundingBoxM"].value("min",json::array())),
                            Arr(o["boundingBoxM"].value("max",json::array())));
            else rep.notes.push_back("no bounding box: "+name);
        }
        rep.aprilTagsFound=std::max(rep.aprilTagsFound,(int)j.value("apriltags",json::array()).size());
    } else if(j.contains("links")){ // manifest.json-style robot/field export
        for(auto&l:j["links"]) for(auto&c:l.value("colliders",json::array())){
            if(c.value("type","")!="box") continue;
            glm::dvec3 ctr=Arr(c.value("origin_m",json::array()));
            glm::dvec3 dim=Arr(c.value("dimensions_m",json::array()));
            addBox(c.value("name",l.value("name",std::string("Collider"))),
                   ctr-dim*0.5, ctr+dim*0.5);
        }
        rep.notes.push_back("manifest.json import: collider origins taken as field coords");
    } else { error="unrecognized export: no occurrences or links"; return false; }
    if(!haveBox){ error="export contained no usable bounding boxes"; return false; }
    // Infer field size from overall extent; shift so Blue corner is origin.
    out.fieldLengthM=std::max(1.0,hi.x-lo.x);
    out.fieldWidthM=std::max(1.0,hi.y-lo.y);
    for(auto&c:out.colliders){ c.centerM.x-=lo.x; c.centerM.y-=lo.y; }
    rep.notes.push_back("field size inferred from CAD extent");
    SeedManualDefaults(out);
    if(!ValidateFieldManifest(out,error)) return false;
    return true;
}
bool ImportFusionFieldExportToPack(const fs::path& input,const fs::path& fieldsRoot,
                                   fs::path& packDirOut,FieldManifest& out,
                                   FieldImportReport& rep,std::string& error){
    if(!ImportFusionFieldExport(input,out,rep,error)) return false;
    std::string folder=out.seasonName;
    for(auto&c:folder) if(!std::isalnum((unsigned char)c)&&c!='_'&&c!='-') c='_';
    packDirOut=fieldsRoot/folder;
    std::error_code ec; fs::create_directories(packDirOut,ec);
    fs::path srcDir=fs::is_directory(input,ec)?input:input.parent_path();
    for(auto name:{"visual.glb","apriltags.json","detected_apriltags.json"}){
        if(fs::exists(srcDir/name)){
            fs::copy_file(srcDir/name,packDirOut/(std::string(name)=="detected_apriltags.json"?"apriltags.json":name),
                          fs::copy_options::overwrite_existing,ec);
            if(std::string(name)=="visual.glb") rep.visualGlbFound=true;
        }
    }
    std::ofstream f(packDirOut/"field.json");
    if(!f){ error="cannot write "+(packDirOut/"field.json").string(); return false; }
    f<<SerializeFieldManifest(out);
    return true;
}
}
