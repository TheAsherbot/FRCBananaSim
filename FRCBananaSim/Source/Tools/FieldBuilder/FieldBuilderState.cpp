
#include "Tools/FieldBuilder/FieldBuilderState.h"
#include <algorithm>
#include <cstdio>
#include <fstream>
namespace FRCBananaSim::Tools::FieldBuilder {
std::vector<FieldPackEntry> DiscoverFieldPacks(const std::filesystem::path& fieldsRoot){
    std::vector<FieldPackEntry> out;
    std::error_code ec;
    if(!std::filesystem::is_directory(fieldsRoot,ec)) return out;
    for(auto&e:std::filesystem::directory_iterator(fieldsRoot,ec)){
        if(ec) break;
        if(!e.is_directory(ec)) continue;
        if(std::filesystem::exists(e.path()/"field.json",ec))
            out.push_back({e.path().filename().string(),e.path(),false});
        else if(std::filesystem::exists(e.path()/"field_import.json",ec))
            out.push_back({e.path().filename().string(),e.path(),true});
    }
    std::sort(out.begin(),out.end(),
              [](const FieldPackEntry&a,const FieldPackEntry&b){ return a.name<b.name; });
    return out;
}
std::filesystem::path FindFieldsRoot(){
    for(auto cand:{"FRCBananaSim/Resources/Fields","../FRCBananaSim/Resources/Fields",
                   "../../FRCBananaSim/Resources/Fields","Resources/Fields"}){
        std::error_code ec;
        // Absolute: a relative pack path breaks (and shows stale
        // preview + "cannot open ../../...") if cwd differs later.
        if(std::filesystem::exists(cand,ec))
            return std::filesystem::weakly_canonical(
                std::filesystem::absolute(cand,ec),ec);
    }
    return std::filesystem::absolute("FRCBananaSim/Resources/Fields");
}
bool FieldBuilderState::LoadPack(const std::filesystem::path& dir){
    std::error_code ec;
    packDir=std::filesystem::weakly_canonical(
        std::filesystem::absolute(dir,ec),ec);
    // Load into a temp and commit only on success. On failure clear
    // everything: showing the previous pack's zones/spawns over a
    // failed load is how stale overlays happen.
    Field::FieldManifest loaded;
    bool ok=Field::LoadFieldManifest((packDir/"field.json").string(),loaded,lastError);
    manifest=ok?loaded:Field::FieldManifest{};
    if(ok) lastError.clear();
    packWarning=ok?DetectLegacyScrambledPack():"";
    lastValidationErrors.clear();
    ResetHistory();
    lastImport={};
    ReloadAprilTags();
    return ok;
}
void FieldBuilderState::ReloadAprilTags(){
    aprilTags.clear();
    std::error_code ec;
    auto path=packDir/"apriltags.json";
    if(!packDir.empty()&&std::filesystem::exists(path,ec)){
        std::string err;
        Field::LoadAprilTags(path,aprilTags,err); // preview only, non-fatal
    }
}
bool FieldBuilderState::SavePack(){
    lastValidationErrors=Validate();
    if(!lastValidationErrors.empty()){
        lastError="Save refused - "+std::to_string(lastValidationErrors.size())+
            " validation error(s):";
        for(size_t i=0;i<lastValidationErrors.size();++i)
            lastError+="\n  "+std::to_string(i+1)+". "+lastValidationErrors[i];
        return false;
    }
    std::error_code ec; std::filesystem::create_directories(packDir,ec);
    std::ofstream f(packDir/"field.json"); if(!f){ lastError="cannot write field.json"; return false; }
    f<<Field::SerializeFieldManifest(manifest); lastError.clear(); return true;
}
std::vector<std::string> FieldBuilderState::Validate() const {
    return Field::ValidateFieldManifestAll(manifest);
}
std::vector<std::string> FieldBuilderState::CountMismatchWarnings() const {
    return Field::PieceCountMismatchWarnings(manifest);
}
// --- Undo/redo ---------------------------------------------------
void FieldBuilderState::PushBounded(std::deque<Field::FieldManifest>& stack,
                                    const Field::FieldManifest& snap){
    stack.push_back(snap);
    while(stack.size()>kMaxUndoSteps) stack.pop_front();
}
void FieldBuilderState::ResetHistory(){
    undoStack_.clear(); redoStack_.clear(); historyDirty_=false;
    historyBaseline_=manifest;
    historyBaselineJson_=Field::SerializeFieldManifest(manifest);
    historyObservedJson_=historyBaselineJson_;
}
void FieldBuilderState::PushUndoSnapshot(){
    FlushPendingEdit();
    PushBounded(undoStack_,manifest);
    redoStack_.clear();
}
void FieldBuilderState::SyncHistoryBaseline(){
    historyBaseline_=manifest;
    historyBaselineJson_=Field::SerializeFieldManifest(manifest);
    historyObservedJson_=historyBaselineJson_;
    historyDirty_=false;
}
void FieldBuilderState::ObserveManifestEdit(double nowS){
    std::string json=Field::SerializeFieldManifest(manifest);
    if(json!=historyObservedJson_){
        historyObservedJson_=json;
        if(!historyDirty_){ historyDirty_=true; historyDirtySinceS_=nowS; }
        else historyDirtySinceS_=nowS; // still changing: extend burst
        return;
    }
    if(historyDirty_&&nowS-historyDirtySinceS_>=0.6) FlushPendingEdit();
}
void FieldBuilderState::FlushPendingEdit(){
    if(!historyDirty_) return;
    historyDirty_=false;
    if(historyObservedJson_==historyBaselineJson_) return;
    PushBounded(undoStack_,historyBaseline_);
    redoStack_.clear();
    SyncHistoryBaseline();
}
bool FieldBuilderState::Undo(){
    FlushPendingEdit();
    if(undoStack_.empty()) return false;
    PushBounded(redoStack_,manifest);
    manifest=undoStack_.back(); undoStack_.pop_back();
    SyncHistoryBaseline();
    return true;
}
bool FieldBuilderState::Redo(){
    FlushPendingEdit();
    if(redoStack_.empty()) return false;
    PushBounded(undoStack_,manifest);
    manifest=redoStack_.back(); redoStack_.pop_back();
    SyncHistoryBaseline();
    return true;
}
static std::string FlipAlliance(const std::string& a){
    return a=="Blue"?"Red":a=="Red"?"Blue":a; }
void FieldBuilderState::MirrorColliderX(size_t i){
    if(i>=manifest.colliders.size()) return; PushUndoSnapshot();
    auto c=manifest.colliders[i];
    c.centerM.x=manifest.fieldLengthM-c.centerM.x; c.yawDeg=-c.yawDeg; c.name+="_mirrored";
    manifest.colliders.push_back(c); SyncHistoryBaseline();
}
void FieldBuilderState::MirrorColliderXY(size_t i){
    if(i>=manifest.colliders.size()) return; PushUndoSnapshot();
    auto c=manifest.colliders[i];
    c.centerM.x=manifest.fieldLengthM-c.centerM.x;
    c.centerM.y=manifest.fieldWidthM-c.centerM.y; c.name+="_mirroredXY";
    manifest.colliders.push_back(c); SyncHistoryBaseline();
}
void FieldBuilderState::MirrorZoneX(size_t i){
    if(i>=manifest.scoringZones.size()) return; PushUndoSnapshot();
    auto z=manifest.scoringZones[i];
    z.centerM.x=manifest.fieldLengthM-z.centerM.x;
    z.exitPositionM.x=manifest.fieldLengthM-z.exitPositionM.x;
    z.exitVelocityMps.x=-z.exitVelocityMps.x;
    z.alliance=FlipAlliance(z.alliance); z.id+="_mirrored";
    manifest.scoringZones.push_back(z); SyncHistoryBaseline();
}
std::string FieldBuilderState::DetectLegacyScrambledPack() const {
    double L=manifest.fieldLengthM, W=manifest.fieldWidthM;
    // Real fields are longer than wide (~2:1). A pack imported
    // before the frame fix has height as length and carpet length
    // as width (3.06 x 22.55 m, ratio >7 the wrong way).
    if(L>0&&W>2.5*L){
        char buf[512];
        std::snprintf(buf,sizeof(buf),
            "This pack looks like a legacy scrambled import: field is "
            "%.2f x %.2f m (width far larger than length). It was "
            "probably imported before the coordinate-frame fix. "
            "Re-import the Fusion export (pick the '(import)' entry "
            "in the dropdown) instead of editing this pack - or use "
            "Rotate All Colliders in the Colliders tab if the content "
            "is simply turned sideways.",L,W);
        return buf;
    }
    return "";
}
bool FieldBuilderState::RotateAllColliders(int quarterTurnsCW,
                                           bool includeRest){
    int q=((quarterTurnsCW%4)+4)%4; // 0,1=CW,2,3=CCW
    if(q==0) return false;
    const double L=manifest.fieldLengthM, W=manifest.fieldWidthM;
    if(L<=0||W<=0) return false;
    // Point in the LxW rectangle -> rotated point in the new
    // rectangle (WxL for odd turns), rotation about field center.
    auto rotPoint=[&](glm::dvec3 p)->glm::dvec3{
        switch(q){
            case 1: return {p.y, L-p.x, p.z};       // 90 CW
            case 2: return {L-p.x, W-p.y, p.z};     // 180
            default:return {W-p.y, p.x, p.z};       // 90 CCW
        }
    };
    auto rotVec=[&](glm::dvec3 v)->glm::dvec3{
        switch(q){
            case 1: return {v.y,-v.x,v.z};
            case 2: return {-v.x,-v.y,v.z};
            default:return {-v.y,v.x,v.z};
        }
    };
    auto rotHeading=[&](double deg){
        double d=deg-(q==1?90.0:q==2?180.0:-90.0);
        while(d<=-180.0) d+=360.0;
        while(d>180.0) d-=360.0;
        return d;
    };
    PushUndoSnapshot();
    for(auto&c:manifest.colliders){
        c.centerM=rotPoint(c.centerM);
        c.yawDeg=rotHeading(c.yawDeg);
        // halfExtentsM is local (pre-yaw): unchanged, yaw carries it.
    }
    if(includeRest){
        for(auto&z:manifest.scoringZones){
            z.centerM=rotPoint(z.centerM);
            z.exitPositionM=rotPoint(z.exitPositionM);
            z.exitVelocityMps=rotVec(z.exitVelocityMps);
            z.entryPlaneNormal=rotVec(z.entryPlaneNormal);
            if(q!=2) std::swap(z.halfExtentsM.x,z.halfExtentsM.y);
            // Zones have no yaw field; box sizes swap instead.
        }
        for(auto&sp:manifest.pieceSpawns)
            sp.positionM=rotPoint(sp.positionM);
        for(auto&[k,v]:manifest.allianceStations){
            glm::dvec3 p=rotPoint({v.xM,v.yM,0});
            v.xM=p.x; v.yM=p.y; v.headingDeg=rotHeading(v.headingDeg);
            glm::dvec3 cam=rotPoint({v.camXM,v.camYM,v.camZM});
            v.camXM=cam.x; v.camYM=cam.y; // camZM unchanged
            v.camHeadingDeg=rotHeading(v.camHeadingDeg);
        }
    }
    if(q!=2) std::swap(manifest.fieldLengthM,manifest.fieldWidthM);
    SyncHistoryBaseline();
    packWarning=DetectLegacyScrambledPack();
    return true;
}
void FieldBuilderState::AddSpawnGrid(const std::string& typeId,glm::dvec3 o,int nx,int ny,double sp){
    GenerateSpawnGrid(typeId,o,nx,ny,sp,sp,false);
}
int FieldBuilderState::SpawnCountForType(const std::string& typeId) const {
    int n=0; for(auto&s:manifest.pieceSpawns) if(s.typeId==typeId) ++n; return n;
}
FieldBuilderState::GridResult FieldBuilderState::GenerateSpawnGridChecked(
        const std::string& typeId,glm::dvec3 start,
        int countX,int countY,double spacingXM,double spacingYM,bool clearExisting){
    GridResult r;
    const Field::PieceType* type=nullptr;
    for(auto&t:manifest.pieceTypes) if(t.id==typeId) type=&t;
    if(!type){ r.message="Grid refused: unknown piece type '"+typeId+"'."; lastError=r.message; return r; }
    if(countX<=0||countY<=0){
        r.message="Grid refused: count X/Y must be at least 1 (got "+
            std::to_string(countX)+" x "+std::to_string(countY)+").";
        lastError=r.message; return r; }
    // Bounds check BEFORE generating or clearing anything: every
    // spawn center inside the field rectangle [0,L] x [0,W].
    std::vector<glm::dvec3> positions;
    glm::dvec3 firstBad{0,0,0};
    for(int x=0;x<countX;++x) for(int y=0;y<countY;++y){
        glm::dvec3 pos{start.x+x*spacingXM,start.y+y*spacingYM,
                       type->RestHeightM()}; // Z auto = radius/rest height
        if(pos.x<0||pos.x>manifest.fieldLengthM||pos.y<0||pos.y>manifest.fieldWidthM){
            if(r.outOfBounds==0) firstBad=pos;
            ++r.outOfBounds;
        } else positions.push_back(pos);
    }
    if(r.outOfBounds>0){
        char buf[384];
        std::snprintf(buf,sizeof(buf),
            "Grid refused: %d of %d spawns would land outside the field "
            "(first at x=%.2f, y=%.2f; field is %.2f x %.2f m). "
            "Nothing generated or cleared - move the start point, "
            "reduce counts, or reduce spacing.",
            r.outOfBounds,countX*countY,firstBad.x,firstBad.y,
            manifest.fieldLengthM,manifest.fieldWidthM);
        r.message=buf; lastError=r.message; return r;
    }
    PushUndoSnapshot();
    if(clearExisting){
        auto& v=manifest.pieceSpawns;
        v.erase(std::remove_if(v.begin(),v.end(),
            [&](const Field::PieceSpawn& sp){ return sp.typeId==typeId; }),v.end());
    }
    for(auto&pos:positions) manifest.pieceSpawns.push_back({typeId,pos});
    r.added=(int)positions.size(); r.ok=true;
    // Only seed the intended count when unspecified; never overwrite
    // a count the user set (mismatch warning covers the difference).
    for(auto&t:manifest.pieceTypes)
        if(t.id==typeId&&t.count<=0) t.count=SpawnCountForType(typeId);
    SyncHistoryBaseline();
    r.message="Generated "+std::to_string(r.added)+" spawns of "+typeId+
        " (Z auto-set to "+std::to_string(type->RestHeightM())+" m).";
    lastError=r.message;
    return r;
}
int FieldBuilderState::GenerateSpawnGrid(const std::string& typeId,glm::dvec3 start,
        int countX,int countY,double spacingXM,double spacingYM,bool clearExisting){
    return GenerateSpawnGridChecked(typeId,start,countX,countY,
                                    spacingXM,spacingYM,clearExisting).added;
}
bool FieldBuilderState::AddSpawn(const std::string& typeId,double xM,double yM){
    const Field::PieceType* type=nullptr;
    for(auto&t:manifest.pieceTypes) if(t.id==typeId) type=&t;
    if(!type){ lastError="Add spawn refused: unknown piece type '"+typeId+"'."; return false; }
    if(xM<0||xM>manifest.fieldLengthM||yM<0||yM>manifest.fieldWidthM){
        char buf[256];
        std::snprintf(buf,sizeof(buf),
            "Add spawn refused: (x=%.2f, y=%.2f) is outside the %.2f x %.2f m field.",
            xM,yM,manifest.fieldLengthM,manifest.fieldWidthM);
        lastError=buf; return false;
    }
    PushUndoSnapshot();
    manifest.pieceSpawns.push_back({typeId,{xM,yM,type->RestHeightM()}});
    SyncHistoryBaseline();
    return true;
}

void FieldBuilderState::ScanWpilibAprilTags(){
    wpilibLayouts=Field::ScanWpilibAprilTagLayouts(Field::DefaultWpilibRoots());
    aprilTagStatus=wpilibLayouts.empty()
        ? "No WPILib AprilTag layouts found. Is WPILib installed?"
        : std::to_string(wpilibLayouts.size())+" official layout(s) found - pick one:";
}
bool FieldBuilderState::ImportWpilibAprilTags(size_t i){
    if(i>=wpilibLayouts.size()){ lastError="no layout selected"; return false; }
    Field::AprilTagLayout layout;
    if(!Field::ImportWpilibAprilTagLayout(wpilibLayouts[i],packDir,layout,lastError))
        return false;
    manifest.aprilTagLayout="apriltags.json";
    ReloadAprilTags();
    aprilTagStatus="Imported "+wpilibLayouts[i].displayName+" ("+
        std::to_string(layout.tags.size())+" tags) into "+packDir.string();
    return true;
}
bool FieldBuilderState::ImportFusionExport(const std::filesystem::path& input,
                                           const std::filesystem::path& fieldsRoot){
    Field::FieldManifest imported; std::filesystem::path importedDir;
    Field::FieldImportReport rep;
    bool ok=Field::ImportFusionFieldExportToPack(input,fieldsRoot,importedDir,imported,rep,lastError);
    if(ok){ manifest=imported; packDir=importedDir; lastImport=rep; lastError.clear();
            lastValidationErrors.clear(); ResetHistory(); ReloadAprilTags();
            packWarning=DetectLegacyScrambledPack(); }
    else { manifest=Field::FieldManifest{}; aprilTags.clear(); lastImport={};
           packWarning.clear(); ResetHistory(); }
    return ok;
}

// --- Renaming -----------------------------------------------------
static std::string TrimName(const std::string& in){
    size_t b=in.find_first_not_of(" \t\r\n");
    if(b==std::string::npos) return "";
    size_t e=in.find_last_not_of(" \t\r\n");
    return in.substr(b,e-b+1);
}
// Make `want` unique against `taken` (excluding the entry itself,
// already removed by caller) with " (2)", " (3)", ... suffixes.
static std::string UniqueName(const std::string& want,
                              const std::vector<std::string>& taken){
    auto clash=[&](const std::string& n){
        return std::find(taken.begin(),taken.end(),n)!=taken.end(); };
    if(!clash(want)) return want;
    for(int k=2;;++k){
        std::string cand=want+" ("+std::to_string(k)+")";
        if(!clash(cand)) return cand;
    }
}
template<typename GetName>
static std::vector<std::string> OtherNames(size_t count,size_t self,GetName get){
    std::vector<std::string> out;
    for(size_t i=0;i<count;++i) if(i!=self) out.push_back(get(i));
    return out;
}
std::string FieldBuilderState::RenameCollider(size_t i,const std::string& newName){
    if(i>=manifest.colliders.size()) return "";
    std::string want=TrimName(newName); if(want.empty()) return "";
    std::string final=UniqueName(want,OtherNames(manifest.colliders.size(),i,
        [&](size_t j){ return manifest.colliders[j].name; }));
    if(final==manifest.colliders[i].name) return final;
    PushUndoSnapshot(); manifest.colliders[i].name=final; SyncHistoryBaseline();
    return final;
}
std::string FieldBuilderState::RenameZone(size_t i,const std::string& newName){
    if(i>=manifest.scoringZones.size()) return "";
    std::string want=TrimName(newName); if(want.empty()) return "";
    std::string final=UniqueName(want,OtherNames(manifest.scoringZones.size(),i,
        [&](size_t j){ return ZoneLabel(j); }));
    if(final==manifest.scoringZones[i].name) return final;
    PushUndoSnapshot(); manifest.scoringZones[i].name=final; SyncHistoryBaseline();
    return final;
}
std::string FieldBuilderState::RenamePieceType(size_t i,const std::string& newName){
    if(i>=manifest.pieceTypes.size()) return "";
    std::string want=TrimName(newName); if(want.empty()) return "";
    std::string final=UniqueName(want,OtherNames(manifest.pieceTypes.size(),i,
        [&](size_t j){ return PieceTypeLabel(j); }));
    if(final==manifest.pieceTypes[i].name) return final;
    PushUndoSnapshot(); manifest.pieceTypes[i].name=final; SyncHistoryBaseline();
    return final;
}
std::string FieldBuilderState::RenameSpawn(size_t i,const std::string& newName){
    if(i>=manifest.pieceSpawns.size()) return "";
    std::string want=TrimName(newName); if(want.empty()) return "";
    std::string final=UniqueName(want,OtherNames(manifest.pieceSpawns.size(),i,
        [&](size_t j){ return SpawnLabel(j); }));
    if(final==manifest.pieceSpawns[i].name) return final;
    PushUndoSnapshot(); manifest.pieceSpawns[i].name=final; SyncHistoryBaseline();
    return final;
}
std::string FieldBuilderState::RenameStation(const std::string& oldName,
                                             const std::string& newName){
    auto it=manifest.allianceStations.find(oldName);
    if(it==manifest.allianceStations.end()) return "";
    std::string want=TrimName(newName); if(want.empty()) return "";
    std::vector<std::string> taken;
    for(auto&[k,v]:manifest.allianceStations) if(k!=oldName) taken.push_back(k);
    std::string final=UniqueName(want,taken);
    if(final==oldName) return final;
    PushUndoSnapshot();
    auto pose=it->second;
    manifest.allianceStations.erase(it);
    manifest.allianceStations[final]=pose;
    SyncHistoryBaseline();
    return final;
}
std::string FieldBuilderState::ColliderLabel(size_t i) const {
    if(i>=manifest.colliders.size()) return "";
    auto&c=manifest.colliders[i];
    return c.name.empty()?"Collider "+std::to_string(i+1):c.name;
}
std::string FieldBuilderState::ZoneLabel(size_t i) const {
    if(i>=manifest.scoringZones.size()) return "";
    auto&z=manifest.scoringZones[i];
    if(!z.name.empty()) return z.name;
    return z.id.empty()?"Zone "+std::to_string(i+1):z.id;
}
std::string FieldBuilderState::PieceTypeLabel(size_t i) const {
    if(i>=manifest.pieceTypes.size()) return "";
    auto&t=manifest.pieceTypes[i];
    if(!t.name.empty()) return t.name;
    return t.id.empty()?"Piece "+std::to_string(i+1):t.id;
}
std::string FieldBuilderState::SpawnLabel(size_t i) const {
    if(i>=manifest.pieceSpawns.size()) return "";
    auto&s=manifest.pieceSpawns[i];
    if(!s.name.empty()) return s.name;
    return s.typeId+" spawn "+std::to_string(i+1);
}
}
