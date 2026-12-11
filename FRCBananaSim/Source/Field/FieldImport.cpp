#include "Field/FieldImport.h"
#include <glm/common.hpp>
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
    if(Contains(name,": scoring table:")) return true; // off-field table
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
        { PieceType pt; pt.id="game_piece"; pt.name="Game Piece"; pt.material="game_piece_foam";
          pt.sizeM={pt.diameterM,pt.diameterM,pt.diameterM}; m.pieceTypes.push_back(pt); }
    if(m.pieceSpawns.empty()){
        double restZ=m.pieceTypes.empty()?0.075:m.pieceTypes[0].RestHeightM();
        for(int i=0;i<6;i++)
            m.pieceSpawns.push_back({"game_piece",{m.fieldLengthM/2, m.fieldWidthM*(0.2+0.12*i), restZ}});
        if(!m.pieceTypes.empty()&&m.pieceTypes[0].count<=0)
            m.pieceTypes[0].count=6; // intended = seeded spawns
    }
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
        // Behind the alliance walls (driver stations), cameras
        // further back at eye height looking down the field.
        auto station=[&](double x,double y,double heading,double camX){
            AllianceStationPose p; p.xM=x; p.yM=y; p.headingDeg=heading;
            p.camXM=camX; p.camYM=y; p.camZM=1.7;
            p.camHeadingDeg=heading; p.camPitchDeg=-8; p.camFovDeg=60;
            return p; };
        double W=m.fieldWidthM, L=m.fieldLengthM;
        m.allianceStations={
            {"Blue1",station(0.5,W*0.75,0,-1.2)},
            {"Blue2",station(0.5,W*0.5,0,-1.2)},
            {"Blue3",station(0.5,W*0.25,0,-1.2)},
            {"Red1",station(L-0.5,W*0.25,180,L+1.2)},
            {"Red2",station(L-0.5,W*0.5,180,L+1.2)},
            {"Red3",station(L-0.5,W*0.75,180,L+1.2)}};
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
    struct RawBox{std::string name; glm::dvec3 mn,mx;};
    std::vector<RawBox> raw;
    auto addBox=[&](const std::string& name, glm::dvec3 mn, glm::dvec3 mx){
        rep.occurrencesSeen++;
        glm::dvec3 size=mx-mn;
        if(size.x<0||size.y<0||size.z<0){ rep.skippedVisual++; return; }
        raw.push_back({name,mn,mx});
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
    if(raw.empty()){ error="export contained no usable bounding boxes"; return false; }
    // Legacy exporter bug: robot orientation (+Y up) applied to Z-up
    // field CAD put height in x (<=0), length in y, width in z.
    // Detect that signature and remap (x,y,z)->(y,-z,-x) to NWU.
    glm::dvec3 rlo{1e9,1e9,1e9}, rhi{-1e9,-1e9,-1e9};
    for(auto&b:raw){ rlo=glm::min(rlo,b.mn); rhi=glm::max(rhi,b.mx); }
    glm::dvec3 ext=rhi-rlo;
    if(ext.x<ext.z && ext.z<ext.y && rhi.x<=0.05 && rlo.x<-0.5){
        rep.notes.push_back("legacy scrambled export axes remapped to NWU");
        for(auto&b:raw){
            glm::dvec3 a{b.mn.y,-b.mx.z,-b.mx.x}, c{b.mx.y,-b.mn.z,-b.mn.x};
            b.mn=a; b.mx=c;
        }
        rlo={1e9,1e9,1e9}; rhi={-1e9,-1e9,-1e9};
        for(auto&b:raw){ rlo=glm::min(rlo,b.mn); rhi=glm::max(rhi,b.mx); }
        ext=rhi-rlo;
    }
    // Colliders only: skip visuals and the root assembly occurrence
    // (its box contains the whole field). Extent from colliders only,
    // so carpet/scoring-table overshoot cannot inflate field size.
    glm::dvec3 lo{1e9,1e9,1e9}, hi{-1e9,-1e9,-1e9};
    for(auto&b:raw){
        glm::dvec3 size=b.mx-b.mn;
        bool root = size.x>0.9*ext.x && size.y>0.9*ext.y && size.z>0.9*ext.z
                    && raw.size()>3;
        if(root || IsVisualOnly(b.name,size) || size.x<=0||size.y<=0||size.z<=0){
            rep.skippedVisual++;
            rep.notes.push_back("skipped visual-only: "+b.name); continue;
        }
        Collider c; c.name=b.name; c.shape="Box"; c.material="polycarbonate";
        c.centerM=(b.mn+b.mx)*0.5; c.halfExtentsM=size*0.5;
        out.colliders.push_back(c); rep.collidersCreated++;
        lo=glm::min(lo,b.mn); hi=glm::max(hi,b.mx);
    }
    if(out.colliders.empty()){ error="export contained no usable bounding boxes"; return false; }
    // Field size = inner faces of perimeter: alliance-station boxes at
    // the length ends, long thin side walls at the width sides.
    // Fallback: collider extent.
    double x0=lo.x, x1=hi.x, y0=lo.y, y1=hi.y;
    for(auto&c:out.colliders){
        glm::dvec3 sz=c.halfExtentsM*2.0;
        if(sz.x<1.2 && sz.y>1.5){
            if(c.centerM.x<lo.x+1.0) x0=std::max(x0,c.centerM.x+c.halfExtentsM.x);
            if(c.centerM.x>hi.x-1.0) x1=std::min(x1,c.centerM.x-c.halfExtentsM.x);
        }
        if(sz.y<1.0 && sz.x>0.7*(hi.x-lo.x)){
            if(c.centerM.y<lo.y+1.0) y0=std::max(y0,c.centerM.y+c.halfExtentsM.y);
            if(c.centerM.y>hi.y-1.0) y1=std::min(y1,c.centerM.y-c.halfExtentsM.y);
        }
    }
    if(x1-x0<1.0){ x0=lo.x; x1=hi.x; }
    if(y1-y0<1.0){ y0=lo.y; y1=hi.y; }
    out.fieldLengthM=x1-x0;
    out.fieldWidthM=y1-y0;
    for(auto&c:out.colliders){ c.centerM.x-=x0; c.centerM.y-=y0; }
    rep.notes.push_back("field size inferred from perimeter inner faces");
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
