
#include "Field/FieldSchema.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <sstream>
#include <cmath>
#include <algorithm>
namespace FRCBananaSim::Field {
using nlohmann::json;
static glm::dvec3 Vec(const json& j, const char* k, glm::dvec3 d={0,0,0}) {
    if (!j.contains(k) || !j[k].is_array() || j[k].size()<3) return d;
    return {j[k][0].get<double>(), j[k][1].get<double>(), j[k][2].get<double>()};
}
static json VecJ(glm::dvec3 v){ return {v.x,v.y,v.z}; }
std::vector<glm::dvec3> ExpandSpawnGrid(const SpawnGrid& g){
    std::vector<glm::dvec3> out;
    int nx=std::max(0,g.countX), ny=std::max(0,g.countY);
    double yaw=g.yawDeg*3.14159265358979/180.0;
    double cs=std::cos(yaw), sn=std::sin(yaw);
    for(int iy=0;iy<ny;++iy) for(int ix=0;ix<nx;++ix){
        double lx=ix*g.spacingXM, ly=iy*g.spacingYM;
        if(g.anchor=="Center"){
            lx-=(nx-1)*g.spacingXM/2; ly-=(ny-1)*g.spacingYM/2;
        }
        out.push_back({g.positionM.x+lx*cs-ly*sn,
                       g.positionM.y+lx*sn+ly*cs, g.positionM.z});
    }
    return out;
}
std::vector<std::string> ValidateFieldManifestAll(const FieldManifest& m) {
    std::vector<std::string> errs;
    if (m.schemaVersion!="1.0.0") errs.push_back("unsupported schemaVersion "+m.schemaVersion);
    if (m.fieldLengthM<=0||m.fieldWidthM<=0) errs.push_back("field dimensions must be positive");
    if (m.coordinateFrame!="WPILibBlueOriginNWU") errs.push_back("coordinateFrame must be WPILibBlueOriginNWU");
    auto inBounds=[&](glm::dvec3 p){ return p.x>=-1&&p.x<=m.fieldLengthM+1&&p.y>=-1&&p.y<=m.fieldWidthM+1&&p.z>=-1; };
    for (size_t i=0;i<m.scoringZones.size();++i) { auto& z=m.scoringZones[i];
        std::string who=z.id.empty()?"scoring zone #"+std::to_string(i):"zone "+z.id;
        if (z.id.empty()) errs.push_back(who+" missing id");
        for (size_t j=i+1;j<m.scoringZones.size();++j)
            if (!z.id.empty()&&m.scoringZones[j].id==z.id)
                errs.push_back("duplicate zone id "+z.id);
        if (z.type!="PieceEntersZone"&&z.type!="RobotInZone") errs.push_back(who+" bad type");
        if (z.shape!="Box"&&z.shape!="Cylinder"&&z.shape!="Wedge"&&z.shape!="Ramp"&&z.shape!="Sphere") errs.push_back(who+" bad shape");
        if (z.halfExtentsM.x<0||z.halfExtentsM.y<0||z.halfExtentsM.z<0||z.radiusM<0||z.halfHeightM<0)
            errs.push_back(who+" negative size");
        if (z.onScorePieceAction!="Keep"&&z.onScorePieceAction!="Despawn"&&z.onScorePieceAction!="TeleportToExit")
            errs.push_back(who+" bad onScorePieceAction");
    }
    for (auto& c: m.colliders) {
        if (c.shape!="Box"&&c.shape!="Cylinder"&&c.shape!="Capsule"&&c.shape!="Ramp"&&c.shape!="Wedge"&&c.shape!="Bar")
            errs.push_back("collider "+c.name+" bad shape");
        if (c.halfExtentsM.x<0||c.halfExtentsM.y<0||c.halfExtentsM.z<0)
            errs.push_back("collider "+c.name+" negative half extents");
    }
    for (size_t i=0;i<m.pieceTypes.size();++i) { auto& t=m.pieceTypes[i];
        std::string who=t.id.empty()?"piece type #"+std::to_string(i):"piece "+t.id;
        if (t.id.empty()) errs.push_back(who+" missing id");
        for (size_t j=i+1;j<m.pieceTypes.size();++j)
            if (!t.id.empty()&&m.pieceTypes[j].id==t.id)
                errs.push_back("duplicate piece type id "+t.id);
        if (t.shape!="Sphere"&&t.shape!="Box"&&t.shape!="Cylinder"&&t.shape!="Capsule")
            errs.push_back(who+" bad shape");
        if (t.diameterM<=0||t.massKg<=0) errs.push_back(who+" diameter/mass must be positive");
        if (t.sizeM.x<0||t.sizeM.y<0||t.sizeM.z<0) errs.push_back(who+" sizeM must not be negative (0 = use diameter)");
        if (t.friction<0||t.restitution<0||t.restitution>1) errs.push_back(who+" friction/restitution out of range");
        if (t.count<0) errs.push_back(who+" count negative");
        if (t.sizeToleranceM<0) errs.push_back(who+" size tolerance negative");
        for (auto& sub:t.subShapes)
            if (sub.shape!="Box"&&sub.shape!="Sphere"&&sub.shape!="Cylinder"&&
                sub.shape!="Cone"&&sub.shape!="Frustum"&&sub.shape!="Wedge")
                errs.push_back(who+" bad sub-shape "+sub.shape);
        if (t.SizeMinM()>t.diameterM||t.diameterM>t.SizeMaxM()||
            t.SizeMinM()>t.SizeMaxM())
            errs.push_back(who+" size min<=nominal<=max violated");
    }
    for (auto& [k,v]: m.allianceStations) {
        if (v.camFovDeg<10||v.camFovDeg>170) errs.push_back("station "+k+" camera FOV out of range");
        if (v.camPitchDeg<-90||v.camPitchDeg>90) errs.push_back("station "+k+" camera pitch out of range");
    }
    for (size_t i=0;i<m.pieceSpawns.size();++i) { auto& s=m.pieceSpawns[i];
        bool known=false; for (auto& t:m.pieceTypes) known |= t.id==s.typeId;
        if (!known) errs.push_back("spawn #"+std::to_string(i)+" unknown piece type "+s.typeId);
    }
    for (auto& g:m.spawnGrids) {
        bool known=false; for (auto& t:m.pieceTypes) known |= t.id==g.typeId;
        if (!known) errs.push_back("grid "+g.name+" unknown piece type "+g.typeId);
        if (g.countX<1||g.countY<1) errs.push_back("grid "+g.name+" count must be >= 1");
        if (g.spacingXM<=0||g.spacingYM<=0) errs.push_back("grid "+g.name+" spacing must be positive");
        if (g.anchor!="Center"&&g.anchor!="Corner")
            errs.push_back("grid "+g.name+" anchor must be Center or Corner");
    }
    double prevEnd=0; bool first=true;
    for (auto& seg: m.matchTiming.segments) {
        if (seg.endS<=seg.startS) errs.push_back("segment "+seg.name+" end<=start");
        if (!first && std::abs(seg.startS-prevEnd)>1e-6) errs.push_back("timeline gap before "+seg.name);
        first=false; prevEnd=seg.endS;
    }
    return errs;
}
std::vector<std::string> ValidateFieldManifestWarnings(const FieldManifest& m) {
    std::vector<std::string> out;
    auto inBounds=[&](glm::dvec3 p){ return p.x>=-1&&p.x<=m.fieldLengthM+1&&p.y>=-1&&p.y<=m.fieldWidthM+1&&p.z>=-1; };
    for (size_t i=0;i<m.scoringZones.size();++i) { auto& z=m.scoringZones[i];
        if (!inBounds(z.centerM))
            out.push_back("zone "+(z.id.empty()?"#"+std::to_string(i):z.id)+" out of bounds");
    }
    for (size_t i=0;i<m.pieceSpawns.size();++i) { auto& s=m.pieceSpawns[i];
        if (!inBounds(s.positionM))
            out.push_back("spawn #"+std::to_string(i)+" "+s.typeId+" out of bounds at ("+std::to_string(s.positionM.x)+","+std::to_string(s.positionM.y)+")");
    }
    return out;
}
bool ValidateFieldManifest(const FieldManifest& m, std::string& e) {
    auto errs=ValidateFieldManifestAll(m);
    if (errs.empty()) return true;
    e=errs[0]; return false;
}
std::vector<std::string> PieceCountMismatchWarnings(const FieldManifest& m) {
    std::vector<std::string> out;
    for (auto& t: m.pieceTypes) {
        if (t.count<=0) continue; // unspecified
        int actual=0; for (auto& s: m.pieceSpawns) if (s.typeId==t.id) ++actual;
        for (auto& g: m.spawnGrids) if (g.typeId==t.id)
            actual+=std::max(0,g.countX)*std::max(0,g.countY);
        if (actual!=t.count)
            out.push_back("piece "+(t.name.empty()?t.id:t.name)+" ("+t.id+
                "): intended count "+std::to_string(t.count)+
                " but "+std::to_string(actual)+" spawn(s) placed");
    }
    return out;
}
bool ParseFieldManifest(const std::string& text, FieldManifest& m, std::string& e) {
    json j; try { j=json::parse(text); } catch(std::exception& ex){ e=ex.what(); return false; }
    m=FieldManifest{};
    m.schemaVersion=j.value("schemaVersion",""); m.seasonName=j.value("seasonName","");
    m.gameRulesId=j.value("gameRulesId",""); m.fieldLengthM=j.value("fieldLengthM",0.0);
    m.fieldWidthM=j.value("fieldWidthM",0.0); m.coordinateFrame=j.value("coordinateFrame","");
    m.visualGlb=j.value("visualGlb",""); m.aprilTagLayout=j.value("aprilTagLayout","");
    m.fallbackStaticManifest=j.value("fallbackStaticManifest","");
    m.carpetMaterial=j.value("carpetMaterial","");
    m.visualOffsetM=Vec(j,"visualOffsetM"); m.visualYawDeg=j.value("visualYawDeg",0.0);
    if (j.contains("matchTiming")) { auto& t=j["matchTiming"];
        m.matchTiming.autoDurationS=t.value("autoDurationS",15.0);
        m.matchTiming.postAutoGraceS=t.value("postAutoGraceS",0.0);
        m.matchTiming.teleopDurationS=t.value("teleopDurationS",135.0);
        for (auto& s: t.value("segments",json::array()))
            m.matchTiming.segments.push_back({s.value("name",""),s.value("phase",""),s.value("rule",""),
                s.value("startS",0.0),s.value("endS",0.0)});
    }
    for (auto& c: j.value("colliders",json::array())) { Collider o;
        o.name=c.value("name",""); o.shape=c.value("shape","Box"); o.material=c.value("material","");
        o.centerM=Vec(c,"centerM"); o.halfExtentsM=Vec(c,"halfExtentsM",{0.5,0.5,0.5});
        o.yawDeg=c.value("yawDeg",0.0); o.pitchDeg=c.value("pitchDeg",0.0);
        o.rollDeg=c.value("rollDeg",0.0); o.radiusM=c.value("radiusM",0.0); o.halfHeightM=c.value("halfHeightM",0.0);
        o.group=c.value("group","");
        m.colliders.push_back(o); }
    for (auto& t: j.value("gamePieceTypes",json::array())) { PieceType o;
        o.id=t.value("id",""); o.name=t.value("name",o.id);
        o.shape=t.value("shape","Sphere"); o.material=t.value("material","");
        o.diameterM=t.value("diameterM",0.15); o.massKg=t.value("massKg",0.22);
        o.friction=t.value("friction",0.65); o.restitution=t.value("restitution",0.35);
        o.complianceK=t.value("complianceK",45000.0); o.colorRgb=Vec(t,"colorRgb",{1,0.78,0.10});
        o.sizeM=Vec(t,"sizeM"); o.count=t.value("count",0);
        for (auto& sub: t.value("subShapes",json::array())) { PieceSubShape o2;
            o2.shape=sub.value("shape","Box"); o2.offsetM=Vec(sub,"offsetM");
            o2.sizeM=Vec(sub,"sizeM",{0.1,0.1,0.1});
            o2.radiusM=sub.value("radiusM",0.05);
            o2.topRadiusM=sub.value("topRadiusM",0.02);
            o2.yawDeg=sub.value("yawDeg",0.0);
            o.subShapes.push_back(o2); }
        o.sizeToleranceM=t.value("sizeToleranceM",0.0);
        o.sizeMinM=t.value("sizeMinM",0.0); o.sizeMaxM=t.value("sizeMaxM",0.0);
        m.pieceTypes.push_back(o); }
    for (auto& s: j.value("pieceSpawns",json::array()))
        m.pieceSpawns.push_back({s.value("typeId",""),Vec(s,"positionM"),
                                 s.value("name","")});
    for (auto& g: j.value("spawnGrids",json::array())) { SpawnGrid o;
        o.name=g.value("name",""); o.typeId=g.value("typeId","");
        o.positionM=Vec(g,"positionM"); o.anchor=g.value("anchor","Center");
        o.yawDeg=g.value("yawDeg",0.0);
        o.spacingXM=g.value("spacingXM",0.3); o.spacingYM=g.value("spacingYM",0.3);
        o.countX=g.value("countX",1); o.countY=g.value("countY",1);
        m.spawnGrids.push_back(o); }
    for (auto& z: j.value("scoringZones",json::array())) { ScoringZone o;
        o.id=z.value("id",""); o.name=z.value("name",o.id);
        o.alliance=z.value("alliance",""); o.type=z.value("type","");
        o.shape=z.value("shape","Box"); o.centerM=Vec(z,"centerM");
        o.halfExtentsM=Vec(z,"halfExtentsM",{0.5,0.5,0.5}); o.entryPlaneNormal=Vec(z,"entryPlaneNormal",{0,0,-1});
        o.radiusM=z.value("radiusM",0.0); o.halfHeightM=z.value("halfHeightM",0.0);
        o.yawDeg=z.value("yawDeg",0.0);
        o.minRobotZHeightM=z.value("minRobotZHeightM",0.0); o.cooldownS=z.value("cooldownS",0.5);
        o.requireEntryDirection=z.value("requireEntryDirection",false);
        o.gatedByTimeline=z.value("gatedByTimeline",false);
        o.evalAtEndOfPhase=z.value("evalAtEndOfPhase",false);
        if (z.contains("points")) { o.pointsAuto=z["points"].value("auto",0);
            o.pointsTeleop=z["points"].value("teleop",0); o.pointsEndgame=z["points"].value("endgame",0); }
        o.onScorePieceAction=z.value("onScorePieceAction","Keep");
        o.exitPositionM=Vec(z,"exitPositionM"); o.exitVelocityMps=Vec(z,"exitVelocityMps");
        m.scoringZones.push_back(o); }
    if (j.contains("allianceStations"))
        for (auto& [k,v]: j["allianceStations"].items()) {
            AllianceStationPose p; p.xM=v.value("xM",0.0); p.yM=v.value("yM",0.0);
            p.headingDeg=v.value("headingDeg",0.0);
            p.camXM=v.value("camXM",p.xM); p.camYM=v.value("camYM",p.yM);
            p.camZM=v.value("camZM",1.6); p.camHeadingDeg=v.value("camHeadingDeg",p.headingDeg);
            p.camPitchDeg=v.value("camPitchDeg",-8.0); p.camFovDeg=v.value("camFovDeg",60.0);
            m.allianceStations[k]=p; }
    return ValidateFieldManifest(m,e);
}
bool LoadFieldManifest(const std::string& path, FieldManifest& m, std::string& e) {
    std::ifstream f(path); if(!f){ e="cannot open "+path; return false; }
    std::stringstream ss; ss<<f.rdbuf(); return ParseFieldManifest(ss.str(),m,e);
}
std::string SerializeFieldManifest(const FieldManifest& m) {
    json j; j["schemaVersion"]=m.schemaVersion; j["seasonName"]=m.seasonName;
    j["gameRulesId"]=m.gameRulesId; j["fieldLengthM"]=m.fieldLengthM; j["fieldWidthM"]=m.fieldWidthM;
    j["coordinateFrame"]=m.coordinateFrame; j["visualGlb"]=m.visualGlb;
    j["aprilTagLayout"]=m.aprilTagLayout; j["fallbackStaticManifest"]=m.fallbackStaticManifest;
    j["carpetMaterial"]=m.carpetMaterial;
    j["visualOffsetM"]=VecJ(m.visualOffsetM); j["visualYawDeg"]=m.visualYawDeg;
    json t; t["autoDurationS"]=m.matchTiming.autoDurationS; t["postAutoGraceS"]=m.matchTiming.postAutoGraceS;
    t["teleopDurationS"]=m.matchTiming.teleopDurationS; t["segments"]=json::array();
    for(auto&s:m.matchTiming.segments) t["segments"].push_back({{"name",s.name},{"phase",s.phase},
        {"rule",s.rule},{"startS",s.startS},{"endS",s.endS}});
    j["matchTiming"]=t; j["colliders"]=json::array();
    for(auto&c:m.colliders) j["colliders"].push_back({{"name",c.name},{"shape",c.shape},{"material",c.material},
        {"centerM",VecJ(c.centerM)},{"halfExtentsM",VecJ(c.halfExtentsM)},{"yawDeg",c.yawDeg},
        {"pitchDeg",c.pitchDeg},{"rollDeg",c.rollDeg},
        {"radiusM",c.radiusM},{"halfHeightM",c.halfHeightM},{"group",c.group}});
    j["gamePieceTypes"]=json::array();
    for(auto&t2:m.pieceTypes){ json subs=json::array();
        for(auto&sub:t2.subShapes) subs.push_back({{"shape",sub.shape},
            {"offsetM",VecJ(sub.offsetM)},{"sizeM",VecJ(sub.sizeM)},
            {"radiusM",sub.radiusM},{"topRadiusM",sub.topRadiusM},{"yawDeg",sub.yawDeg}});
        j["gamePieceTypes"].push_back({{"id",t2.id},{"name",t2.name.empty()?t2.id:t2.name},
        {"subShapes",subs},
        {"shape",t2.shape},{"material",t2.material},
        {"diameterM",t2.diameterM},{"sizeM",VecJ(t2.sizeM)},{"count",t2.count},
        {"sizeToleranceM",t2.sizeToleranceM},{"sizeMinM",t2.sizeMinM},{"sizeMaxM",t2.sizeMaxM},
        {"massKg",t2.massKg},{"friction",t2.friction},{"restitution",t2.restitution},
        {"complianceK",t2.complianceK},{"colorRgb",VecJ(t2.colorRgb)}}); }
    j["pieceSpawns"]=json::array();
    for(auto&s:m.pieceSpawns) j["pieceSpawns"].push_back({{"typeId",s.typeId},{"name",s.name},{"positionM",VecJ(s.positionM)}});
    j["spawnGrids"]=json::array();
    for(auto&g:m.spawnGrids) j["spawnGrids"].push_back({{"name",g.name},{"typeId",g.typeId},
        {"positionM",VecJ(g.positionM)},{"anchor",g.anchor},{"yawDeg",g.yawDeg},
        {"spacingXM",g.spacingXM},{"spacingYM",g.spacingYM},
        {"countX",g.countX},{"countY",g.countY}});
    j["scoringZones"]=json::array();
    for(auto&z:m.scoringZones) j["scoringZones"].push_back({{"id",z.id},{"name",z.name.empty()?z.id:z.name},{"alliance",z.alliance},{"type",z.type},
        {"shape",z.shape},{"centerM",VecJ(z.centerM)},{"halfExtentsM",VecJ(z.halfExtentsM)},
        {"entryPlaneNormal",VecJ(z.entryPlaneNormal)},{"radiusM",z.radiusM},{"halfHeightM",z.halfHeightM},{"yawDeg",z.yawDeg},
        {"minRobotZHeightM",z.minRobotZHeightM},{"cooldownS",z.cooldownS},
        {"requireEntryDirection",z.requireEntryDirection},{"gatedByTimeline",z.gatedByTimeline},
        {"evalAtEndOfPhase",z.evalAtEndOfPhase},
        {"points",{{"auto",z.pointsAuto},{"teleop",z.pointsTeleop},{"endgame",z.pointsEndgame}}},
        {"onScorePieceAction",z.onScorePieceAction},{"exitPositionM",VecJ(z.exitPositionM)},
        {"exitVelocityMps",VecJ(z.exitVelocityMps)}});
    j["allianceStations"]=json::object();
    for(auto&[k,v]:m.allianceStations) j["allianceStations"][k]={{"xM",v.xM},{"yM",v.yM},{"headingDeg",v.headingDeg},
        {"camXM",v.camXM},{"camYM",v.camYM},{"camZM",v.camZM},
        {"camHeadingDeg",v.camHeadingDeg},{"camPitchDeg",v.camPitchDeg},{"camFovDeg",v.camFovDeg}};
    return j.dump(2);
}
}
