#include "Field/FieldImport.h"
#include <glm/common.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <ctime>
#include <cstdio>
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
        m.matchTiming.segments={{"Auto","Auto",0,15},
                                {"Teleop","Teleop",15,135},
                                {"Endgame","Endgame",135,150}};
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

namespace {
// Axis extents of the collider set (center +- half extents).
void ColliderExtents(const FieldManifest& m, glm::dvec3& lo, glm::dvec3& hi){
    lo={1e9,1e9,1e9}; hi={-1e9,-1e9,-1e9};
    for(auto&c:m.colliders){
        lo=glm::min(lo,c.centerM-c.halfExtentsM);
        hi=glm::max(hi,c.centerM+c.halfExtentsM);
    }
}
// Which axis holds length/width/height, by extent size. A real
// field is ~16.5 x 8 x 3 m, so the three extents are well
// separated; identity order (x,y,z) = sane NWU pack.
bool LegacyAxisOrder(const FieldManifest& m,int order[3]){
    if(m.colliders.size()<5) return false;
    glm::dvec3 lo,hi; ColliderExtents(m,lo,hi);
    glm::dvec3 ext=hi-lo;
    order[0]=0; order[1]=1; order[2]=2;
    std::sort(order,order+3,[&](int a,int b){ return ext[a]>ext[b]; });
    if(ext[order[0]]<10.0) return false;              // not field-scale
    if(ext[order[0]]<1.4*ext[order[1]]) return false; // extents not separated
    if(ext[order[1]]<1.8*ext[order[2]]) return false;
    // Height already up (smallest extent on z): a length/width
    // swap is an intentional yaw rotation (Rotate All 90 CW
    // makes fieldLength<fieldWidth), not a scrambled import.
    // Treating it as legacy made repair/auto-repair permute x/y
    // (a mirror) and flip the rotation back, so a second 90 CW
    // never reached 180. Scrambled imports have height in a
    // horizontal axis, i.e. order[2]!=2.
    if(order[2]==2) return false;
    return true;
}
} // namespace
bool IsLegacyScrambledPack(const FieldManifest& m){
    int order[3]; return LegacyAxisOrder(m,order);
}
bool RepairLegacyScrambledPack(FieldManifest& m, std::string& note){
    int order[3];
    if(!LegacyAxisOrder(m,order)){ note="pack does not look legacy scrambled"; return false; }
    glm::dvec3 lo,hi; ColliderExtents(m,lo,hi);
    glm::dvec3 ext=hi-lo;
    // Signed permutation, not a bare permute: the legacy frame is
    // a proper rotation of NWU (real Block_Field: scrambled =
    // (height-from-top, length, width-from-center-flipped), so
    // NWU = (y,-z,-x)). Permuting without signs left the pack
    // upside down (tower bottom 1.07 m, trench 2.04 m) and
    // width-mirrored; Roll 180 compensated, then Yaw 180 fixed
    // the mirror-symmetric trenches but landed the rotationally
    // symmetric towers 0.58 m off in y. Choose the height sign
    // that grounds the structures (bottoms cluster at one
    // plane), length sign +, and width sign from det=+1.
    int parity=((order[1]-order[0])*(order[2]-order[0])*
                (order[2]-order[1])>0)?1:-1;
    double bottomSpread[2]={0,0};
    for(int s=0;s<2;++s){
        double sign=s?1.0:-1.0, mn=1e9;
        for(auto&c:m.colliders)
            mn=std::min(mn,sign*c.centerM[order[2]]-c.halfExtentsM[order[2]]);
        for(auto&c:m.colliders)
            bottomSpread[s]+=sign*c.centerM[order[2]]-
                             c.halfExtentsM[order[2]]-mn;
    }
    double signZ=bottomSpread[1]<bottomSpread[0]?1.0:-1.0;
    double signX=1.0;
    double signY=parity*signX*signZ;
    auto perm=[&](glm::dvec3 v){ return glm::dvec3{
        signX*v[order[0]],signY*v[order[1]],signZ*v[order[2]]}; };
    auto permHalf=[&](glm::dvec3 v){ return glm::dvec3{
        v[order[0]],v[order[1]],v[order[2]]}; };
    std::vector<Collider> kept; int dropped=0;
    for(auto c:m.colliders){
        // Effective footprint: a 90-degree yaw swaps local x/y halves.
        double yaw90=std::fmod(std::abs(c.yawDeg),180.0);
        if(yaw90>45.0&&yaw90<135.0){
            std::swap(c.halfExtentsM.x,c.halfExtentsM.y); c.yawDeg=0;
        }
        glm::dvec3 size=perm(c.halfExtentsM*2.0);
        bool root=c.halfExtentsM[order[0]]>0.45*ext[order[0]]&&
                  c.halfExtentsM[order[1]]>0.45*ext[order[1]]&&
                  c.halfExtentsM[order[2]]>0.45*ext[order[2]];
        if(root||IsVisualOnly(c.name,size)){ dropped++; continue; }
        c.centerM=perm(c.centerM);
        c.halfExtentsM=permHalf(c.halfExtentsM);
        for(auto&v:c.hullVerticesM) v=perm(v);
        for(auto&part:c.subHullsM)
            for(auto&v:part) v=perm(v);
        kept.push_back(c);
    }
    if(kept.empty()){ note="repair would drop every collider"; return false; }
    m.colliders=kept;
    // Ground + origin: min corner at (0,0,0) before perimeter sizing.
    ColliderExtents(m,lo,hi);
    for(auto&c:m.colliders) c.centerM-=lo;
    // Blue alliance at low x (names carry BLUE/RED in CAD imports).
    double blueX=0,redX=0; int nb=0,nr=0;
    for(auto&c:m.colliders){
        if(Contains(c.name,"blue")){ blueX+=c.centerM.x; nb++; }
        if(Contains(c.name,"red")){ redX+=c.centerM.x; nr++; }
    }
    ColliderExtents(m,lo,hi);
    if(nb&&nr&&blueX/nb>redX/nr)
        // Yaw 180 (flip x AND y), not an x mirror: mirroring
        // swaps trench sides but leaves towers offset in y.
        for(auto&c:m.colliders){
            c.centerM.x=lo.x+hi.x-c.centerM.x;
            c.centerM.y=lo.y+hi.y-c.centerM.y;
            c.yawDeg+=180.0;
            while(c.yawDeg>180.0) c.yawDeg-=360.0;
        }
    // Field size from perimeter inner faces (same rule as import).
    ColliderExtents(m,lo,hi);
    double x0=lo.x,x1=hi.x,y0=lo.y,y1=hi.y;
    for(auto&c:m.colliders){
        glm::dvec3 sz=c.halfExtentsM*2.0;
        if(sz.x<1.2&&sz.y>1.5){
            if(c.centerM.x<lo.x+1.0) x0=std::max(x0,c.centerM.x+c.halfExtentsM.x);
            if(c.centerM.x>hi.x-1.0) x1=std::min(x1,c.centerM.x-c.halfExtentsM.x);
        }
        if(sz.y<1.0&&sz.x>0.7*(hi.x-lo.x)){
            if(c.centerM.y<lo.y+1.0) y0=std::max(y0,c.centerM.y+c.halfExtentsM.y);
            if(c.centerM.y>hi.y-1.0) y1=std::min(y1,c.centerM.y-c.halfExtentsM.y);
        }
    }
    if(x1-x0<1.0){ x0=lo.x; x1=hi.x; }
    if(y1-y0<1.0){ y0=lo.y; y1=hi.y; }
    m.fieldLengthM=x1-x0; m.fieldWidthM=y1-y0;
    for(auto&c:m.colliders){ c.centerM.x-=x0; c.centerM.y-=y0; }
    // Zones/spawns/stations were seeded in scrambled dimensions:
    // reseed editable defaults in the repaired frame. Piece types
    // and match timing are frame-independent, keep them.
    m.scoringZones.clear(); m.pieceSpawns.clear(); m.allianceStations.clear();
    SeedManualDefaults(m);
    char buf[256];
    std::snprintf(buf,sizeof(buf),
        "repaired legacy scrambled pack: axes permuted to NWU, "
        "%d root/visual collider(s) dropped, field now %.2f x %.2f m, "
        "zones/spawns/stations reseeded - Save to keep (Ctrl+Z undoes)",
        dropped,m.fieldLengthM,m.fieldWidthM);
    note=buf;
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
    // Never silently destroy a tuned pack: back up any
    // existing field.json before overwriting it.
    if(fs::exists(packDirOut/"field.json",ec)){
        std::time_t now=std::time(nullptr);
        char stamp[32];
        std::tm tmv{};
#ifdef _MSC_VER
        localtime_s(&tmv,&now);
#else
        localtime_r(&now,&tmv);
#endif
        std::strftime(stamp,sizeof(stamp),"%Y%m%d-%H%M%S",&tmv);
        fs::copy_file(packDirOut/"field.json",
            packDirOut/("field.json.bak-"+std::string(stamp)),
            fs::copy_options::overwrite_existing,ec);
    }
    std::ofstream f(packDirOut/"field.json");
    if(!f){ error="cannot write "+(packDirOut/"field.json").string(); return false; }
    f<<SerializeFieldManifest(out);
    return true;
}
}
