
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
            lastValidationErrors.clear(); ResetHistory(); ReloadAprilTags(); }
    else { manifest=Field::FieldManifest{}; aprilTags.clear(); lastImport={};
           ResetHistory(); }
    return ok;
}
}
