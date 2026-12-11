
#include "Field/FieldSchema.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <sstream>
#include <cmath>
namespace FRCBananaSim::Field {
using nlohmann::json;
static glm::dvec3 Vec(const json& j, const char* k, glm::dvec3 d={0,0,0}) {
    if (!j.contains(k) || !j[k].is_array() || j[k].size()<3) return d;
    return {j[k][0].get<double>(), j[k][1].get<double>(), j[k][2].get<double>()};
}
static json VecJ(glm::dvec3 v){ return {v.x,v.y,v.z}; }
bool ValidateFieldManifest(const FieldManifest& m, std::string& e) {
    if (m.schemaVersion!="1.0.0") { e="unsupported schemaVersion "+m.schemaVersion; return false; }
    if (m.fieldLengthM<=0||m.fieldWidthM<=0) { e="field dimensions must be positive"; return false; }
    if (m.coordinateFrame!="WPILibBlueOriginNWU") { e="coordinateFrame must be WPILibBlueOriginNWU"; return false; }
    auto inBounds=[&](glm::dvec3 p){ return p.x>=-1&&p.x<=m.fieldLengthM+1&&p.y>=-1&&p.y<=m.fieldWidthM+1&&p.z>=-1; };
    for (auto& z: m.scoringZones) {
        if (z.id.empty()) { e="scoring zone missing id"; return false; }
        if (z.type!="PieceEntersZone"&&z.type!="RobotInZone") { e="zone "+z.id+" bad type"; return false; }
        if (z.shape!="Box"&&z.shape!="Cylinder") { e="zone "+z.id+" bad shape"; return false; }
        if (!inBounds(z.centerM)) { e="zone "+z.id+" out of bounds"; return false; }
        if (z.onScorePieceAction!="Keep"&&z.onScorePieceAction!="Despawn"&&z.onScorePieceAction!="TeleportToExit")
            { e="zone "+z.id+" bad onScorePieceAction"; return false; }
    }
    for (auto& c: m.colliders)
        if (c.shape!="Box"&&c.shape!="Cylinder"&&c.shape!="Capsule"&&c.shape!="Ramp")
            { e="collider "+c.name+" bad shape"; return false; }
    for (size_t i=0;i<m.pieceTypes.size();++i) { auto& t=m.pieceTypes[i];
        if (t.id.empty()) { e="piece type missing id"; return false; }
        for (size_t j=i+1;j<m.pieceTypes.size();++j)
            if (m.pieceTypes[j].id==t.id) { e="duplicate piece type id "+t.id; return false; }
        if (t.shape!="Sphere"&&t.shape!="Box"&&t.shape!="Cylinder"&&t.shape!="Capsule")
            { e="piece "+t.id+" bad shape"; return false; }
        if (t.diameterM<=0||t.massKg<=0) { e="piece "+t.id+" diameter/mass must be positive"; return false; }
        if (t.friction<0||t.restitution<0||t.restitution>1) { e="piece "+t.id+" friction/restitution out of range"; return false; }
        if (t.count<0) { e="piece "+t.id+" count negative"; return false; }
    }
    for (auto& [k,v]: m.allianceStations) {
        if (v.camFovDeg<10||v.camFovDeg>170) { e="station "+k+" camera FOV out of range"; return false; }
        if (v.camPitchDeg<-90||v.camPitchDeg>90) { e="station "+k+" camera pitch out of range"; return false; }
    }
    for (auto& s: m.pieceSpawns) {
        bool known=false; for (auto& t:m.pieceTypes) known |= t.id==s.typeId;
        if (!known) { e="spawn unknown piece type "+s.typeId; return false; }
        if (!inBounds(s.positionM)) { e="spawn "+s.typeId+" out of bounds at ("+std::to_string(s.positionM.x)+","+std::to_string(s.positionM.y)+")"; return false; }
    }
    double prevEnd=0; bool first=true;
    for (auto& seg: m.matchTiming.segments) {
        if (seg.endS<=seg.startS) { e="segment "+seg.name+" end<=start"; return false; }
        if (!first && std::abs(seg.startS-prevEnd)>1e-6) { e="timeline gap before "+seg.name; return false; }
        first=false; prevEnd=seg.endS;
    }
    return true;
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
        o.yawDeg=c.value("yawDeg",0.0); o.radiusM=c.value("radiusM",0.0); o.halfHeightM=c.value("halfHeightM",0.0);
        m.colliders.push_back(o); }
    for (auto& t: j.value("gamePieceTypes",json::array())) { PieceType o;
        o.id=t.value("id",""); o.name=t.value("name",o.id);
        o.shape=t.value("shape","Sphere"); o.material=t.value("material","");
        o.diameterM=t.value("diameterM",0.15); o.massKg=t.value("massKg",0.22);
        o.friction=t.value("friction",0.65); o.restitution=t.value("restitution",0.35);
        o.complianceK=t.value("complianceK",45000.0); o.colorRgb=Vec(t,"colorRgb",{1,0.78,0.10});
        o.sizeM=Vec(t,"sizeM"); o.count=t.value("count",0);
        m.pieceTypes.push_back(o); }
    for (auto& s: j.value("pieceSpawns",json::array()))
        m.pieceSpawns.push_back({s.value("typeId",""),Vec(s,"positionM")});
    for (auto& z: j.value("scoringZones",json::array())) { ScoringZone o;
        o.id=z.value("id",""); o.alliance=z.value("alliance",""); o.type=z.value("type","");
        o.shape=z.value("shape","Box"); o.centerM=Vec(z,"centerM");
        o.halfExtentsM=Vec(z,"halfExtentsM",{0.5,0.5,0.5}); o.entryPlaneNormal=Vec(z,"entryPlaneNormal",{0,0,-1});
        o.radiusM=z.value("radiusM",0.0); o.halfHeightM=z.value("halfHeightM",0.0);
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
    json t; t["autoDurationS"]=m.matchTiming.autoDurationS; t["postAutoGraceS"]=m.matchTiming.postAutoGraceS;
    t["teleopDurationS"]=m.matchTiming.teleopDurationS; t["segments"]=json::array();
    for(auto&s:m.matchTiming.segments) t["segments"].push_back({{"name",s.name},{"phase",s.phase},
        {"rule",s.rule},{"startS",s.startS},{"endS",s.endS}});
    j["matchTiming"]=t; j["colliders"]=json::array();
    for(auto&c:m.colliders) j["colliders"].push_back({{"name",c.name},{"shape",c.shape},{"material",c.material},
        {"centerM",VecJ(c.centerM)},{"halfExtentsM",VecJ(c.halfExtentsM)},{"yawDeg",c.yawDeg},
        {"radiusM",c.radiusM},{"halfHeightM",c.halfHeightM}});
    j["gamePieceTypes"]=json::array();
    for(auto&t2:m.pieceTypes) j["gamePieceTypes"].push_back({{"id",t2.id},{"name",t2.name.empty()?t2.id:t2.name},
        {"shape",t2.shape},{"material",t2.material},
        {"diameterM",t2.diameterM},{"sizeM",VecJ(t2.sizeM)},{"count",t2.count},
        {"massKg",t2.massKg},{"friction",t2.friction},{"restitution",t2.restitution},
        {"complianceK",t2.complianceK},{"colorRgb",VecJ(t2.colorRgb)}});
    j["pieceSpawns"]=json::array();
    for(auto&s:m.pieceSpawns) j["pieceSpawns"].push_back({{"typeId",s.typeId},{"positionM",VecJ(s.positionM)}});
    j["scoringZones"]=json::array();
    for(auto&z:m.scoringZones) j["scoringZones"].push_back({{"id",z.id},{"alliance",z.alliance},{"type",z.type},
        {"shape",z.shape},{"centerM",VecJ(z.centerM)},{"halfExtentsM",VecJ(z.halfExtentsM)},
        {"entryPlaneNormal",VecJ(z.entryPlaneNormal)},{"radiusM",z.radiusM},{"halfHeightM",z.halfHeightM},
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
