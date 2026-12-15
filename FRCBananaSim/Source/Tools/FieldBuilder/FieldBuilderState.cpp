
#include "Tools/FieldBuilder/FieldBuilderState.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <fstream>
namespace FRCBananaSim::Tools::FieldBuilder {
std::vector<FieldPackEntry> DiscoverFieldPacks(const std::filesystem::path& fieldsRoot){
    std::vector<FieldPackEntry> out;
    std::error_code ec;
    if(!std::filesystem::is_directory(fieldsRoot,ec)) return out;
    for(auto&e:std::filesystem::directory_iterator(fieldsRoot,ec)){
        if(ec) break;
        if(!e.is_directory(ec)) continue;
        // Only real packs. Import folders must NOT appear in
        // the dropdown: selecting one re-imported and
        // overwrote the tuned pack with a fresh import.
        if(std::filesystem::exists(e.path()/"field.json",ec))
            out.push_back({e.path().filename().string(),e.path(),false});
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
    packWarning="";
    lastValidationErrors.clear();
    ResetHistory();
    // Legacy scrambled pack (giant root-assembly slab, axes
    // permuted): repair in memory on load instead of just warning.
    // Undoable - the scrambled original is the first undo step.
    if(ok&&Field::IsLegacyScrambledPack(manifest)){
        PushUndoSnapshot();
        std::string note;
        if(Field::RepairLegacyScrambledPack(manifest,note)){
            packWarning=note; SyncHistoryBaseline();
        } else { manifest=undoStack_.back(); undoStack_.pop_back();
                 SyncHistoryBaseline(); }
    }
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
void FieldBuilderState::MoveAllAprilTags(double dx,double dy,
        double dz,double yawDeltaDeg){
    if(aprilTags.empty()) return;
    PushUndoSnapshot();
    aprilTagUndo_=aprilTags;
    const double k=3.141592653589793/180.0;
    double c=cos(yawDeltaDeg*k),sn=sin(yawDeltaDeg*k);
    double cx=manifest.fieldLengthM/2,cy=manifest.fieldWidthM/2;
    for(auto&t:aprilTags){
        double x=t.pos.x-cx,y=t.pos.y-cy;
        t.pos.x=cx+x*c-y*sn+dx;
        t.pos.y=cy+x*sn+y*c+dy;
        t.pos.z+=dz;
        t.yawDeg+=yawDeltaDeg;
        while(t.yawDeg>180.0) t.yawDeg-=360.0;
        while(t.yawDeg<=-180.0) t.yawDeg+=360.0;
    }
    aprilTagsDirty=true;
    SyncHistoryBaseline();
}
void FieldBuilderState::UndoAprilTagMove(){
    if(aprilTagUndo_.empty()) return;
    aprilTags=aprilTagUndo_;
    aprilTagUndo_.clear();
    aprilTagsDirty=true;
}
bool FieldBuilderState::SavePack(){
    // Parametric parameters are authoritative (same rule as
    // load): regenerate their parts before validating, so a
    // stale shape/sub-hulls in memory can never block saving
    // a collider whose type+params are perfectly valid.
    for(auto&c:manifest.colliders)
        if(Field::IsParametricComposite(c)){
            std::string note;
            Field::RegenerateParametricCollider(c,note);
        }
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
    f<<Field::SerializeFieldManifest(manifest);
    if(aprilTagsDirty&&!aprilTags.empty()){
        // Back up the previous tag file before overwriting.
        auto tagPath=packDir/"apriltags.json";
        if(std::filesystem::exists(tagPath,ec)){
            std::time_t now=std::time(nullptr);
            char stamp[32];
            std::tm tmv{};
#ifdef _MSC_VER
            localtime_s(&tmv,&now);
#else
            localtime_r(&now,&tmv);
#endif
            std::strftime(stamp,sizeof(stamp),"%Y%m%d-%H%M%S",&tmv);
            std::filesystem::copy_file(tagPath,
                packDir/("apriltags.json.bak-"+std::string(stamp)),
                std::filesystem::copy_options::overwrite_existing,ec);
        }
        std::ofstream tf(tagPath);
        if(!tf){ lastError="cannot write apriltags.json"; return false; }
        const double k=3.141592653589793/180.0;
        tf<<"{\n  \"field\": {\"length\": "<<manifest.fieldLengthM
          <<", \"width\": "<<manifest.fieldWidthM<<"},\n  \"tags\": [";
        for(size_t i=0;i<aprilTags.size();++i){
            auto&t=aprilTags[i];
            double half=t.yawDeg*k/2;
            tf<<(i?",":"")<<"\n    {\"ID\": "<<t.id
              <<", \"pose\": {\"translation\": {\"x\": "<<t.pos.x
              <<", \"y\": "<<t.pos.y<<", \"z\": "<<t.pos.z
              <<"}, \"rotation\": {\"quaternion\": {\"W\": "
              <<cos(half)<<", \"X\": 0, \"Y\": 0, \"Z\": "
              <<sin(half)<<"}}}}";
        }
        tf<<"\n  ]\n}\n";
        aprilTagsDirty=false;
    }
    lastError.clear(); return true;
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
    tagUndoStack_.clear(); tagRedoStack_.clear();
    historyBaselineTags_=aprilTags;
    historyBaseline_=manifest;
    historyBaselineJson_=Field::SerializeFieldManifest(manifest);
    historyObservedJson_=historyBaselineJson_;
}
void FieldBuilderState::PushUndoSnapshot(){
    FlushPendingEdit();
    PushBounded(undoStack_,manifest);
    tagUndoStack_.push_back(aprilTags);
    while(tagUndoStack_.size()>kMaxUndoSteps)
        tagUndoStack_.pop_front();
    redoStack_.clear(); tagRedoStack_.clear();
}
void FieldBuilderState::SyncHistoryBaseline(){
    historyBaseline_=manifest;
    historyBaselineTags_=aprilTags;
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
    tagUndoStack_.push_back(historyBaselineTags_);
    while(tagUndoStack_.size()>kMaxUndoSteps)
        tagUndoStack_.pop_front();
    redoStack_.clear(); tagRedoStack_.clear();
    SyncHistoryBaseline();
}
bool FieldBuilderState::Undo(){
    FlushPendingEdit();
    if(undoStack_.empty()) return false;
    PushBounded(redoStack_,manifest);
    tagRedoStack_.push_back(aprilTags);
    manifest=undoStack_.back(); undoStack_.pop_back();
    if(!tagUndoStack_.empty()){
        aprilTags=tagUndoStack_.back(); tagUndoStack_.pop_back();
        aprilTagsDirty=true;
    }
    SyncHistoryBaseline();
    return true;
}
bool FieldBuilderState::Redo(){
    FlushPendingEdit();
    if(redoStack_.empty()) return false;
    PushBounded(undoStack_,manifest);
    tagUndoStack_.push_back(aprilTags);
    manifest=redoStack_.back(); redoStack_.pop_back();
    if(!tagRedoStack_.empty()){
        aprilTags=tagRedoStack_.back(); tagRedoStack_.pop_back();
        aprilTagsDirty=true;
    }
    SyncHistoryBaseline();
    return true;
}
static std::string FlipAlliance(const std::string& a){
    return a=="Blue"?"Red":a=="Red"?"Blue":a; }

int FieldBuilderState::ConvertToParametricComposite(
        size_t i,const std::string& type){
    if(i>=manifest.colliders.size()) return 0;
    auto specs=Field::ParametricCompositeParams(
        type,manifest.colliders[i].halfExtentsM);
    if(specs.empty()) return 0;
    PushUndoSnapshot();
    auto&c=manifest.colliders[i];
    bool sameType=c.compositeType==type;
    c.compositeType=type;
    if(!sameType) c.compositeParams.clear();
    c.group.clear();
    std::string note;
    if(!Field::RegenerateParametricCollider(c,note)){
        manifest=undoStack_.back(); undoStack_.pop_back();
        SyncHistoryBaseline();
        return 0;
    }
    SyncHistoryBaseline();
    return (int)c.subHullsM.size();
}
bool FieldBuilderState::SetParametricParam(size_t i,
        const std::string& key,double value){
    if(i>=manifest.colliders.size()) return false;
    auto&c=manifest.colliders[i];
    if(!Field::IsParametricComposite(c)) return false;
    bool known=false;
    for(auto&spec:Field::ParametricCompositeParams(
            c.compositeType,c.halfExtentsM))
        known=known||spec.key==key;
    if(!known) return false;
    c.compositeParams[key]=value;
    std::string note;
    return Field::RegenerateParametricCollider(c,note);
}
bool FieldBuilderState::RegenerateParametric(size_t i){
    if(i>=manifest.colliders.size()) return false;
    auto&c=manifest.colliders[i];
    if(!Field::IsParametricComposite(c)) return false;
    std::string note;
    return Field::RegenerateParametricCollider(c,note);
}
bool FieldBuilderState::ResizeParametric(size_t i,
        glm::dvec3 oldHalf,glm::dvec3 newHalf){
    if(i>=manifest.colliders.size()) return false;
    auto&c=manifest.colliders[i];
    if(!Field::IsParametricComposite(c)) return false;
    double rx=oldHalf.x>1e-9?newHalf.x/oldHalf.x:1.0;
    double rz=oldHalf.z>1e-9?newHalf.z/oldHalf.z:1.0;
    for(auto&[key,value]:c.compositeParams){
        if(key=="ridgeOffsetM"||key=="flatTopM") value*=rx;
        else if(key=="ridgeHeightM") value*=rz;
    }
    c.halfExtentsM=newHalf;
    std::string note;
    return Field::RegenerateParametricCollider(c,note);
}
int FieldBuilderState::SplitColliderIntoParts(size_t i){
    if(i>=manifest.colliders.size()) return 0;
    auto src=manifest.colliders[i];
    std::vector<Field::Collider> pieces;
    if(Field::IsParametricComposite(src)){
        // Local pieces -> world: compose orientations so a
        // yawed/pitched object splits where it stands.
        glm::dmat3 baseRot=Field::ColliderRotationDeg(src);
        for(auto piece:Field::BuildParametricPieces(src)){
            glm::dmat3 rot=baseRot*
                Field::ColliderRotationDeg(piece.yawDeg,0,0);
            piece.centerM=src.centerM+baseRot*piece.centerM;
            Field::ColliderEulerDeg(rot,piece.yawDeg,
                                    piece.pitchDeg,
                                    piece.rollDeg);
            piece.group=src.name;
            piece.hidden=src.hidden;
            pieces.push_back(piece);
        }
    }else if(src.shape=="Compound"&&src.subHullsM.size()>1){
        int n=0;
        for(auto&part:src.subHullsM){
            Field::Collider piece=src;
            piece.shape="Hull";
            piece.compositeType.clear();
            piece.compositeParams.clear();
            piece.hullVerticesM=part;
            piece.subHullsM.clear();
            piece.name=src.name+" part "+std::to_string(++n);
            piece.group=src.name;
            // Half-size = this part's local bounds.
            glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
            for(auto&v:part){ mn=glm::min(mn,v); mx=glm::max(mx,v); }
            piece.halfExtentsM=glm::max((mx-mn)*0.5,
                glm::dvec3{0.002,0.002,0.002});
            pieces.push_back(piece);
        }
    }
    if(pieces.size()<2) return 0;
    PushUndoSnapshot();
    manifest.colliders.erase(manifest.colliders.begin()+i);
    manifest.colliders.insert(manifest.colliders.begin()+i,
                              pieces.begin(),pieces.end());
    SyncHistoryBaseline();
    return (int)pieces.size();
}
bool FieldBuilderState::AddColliderPiece(size_t i){
    if(i>=manifest.colliders.size()) return false;
    PushUndoSnapshot();
    auto c=manifest.colliders[i];
    c.name+=" piece";
    if(c.group.empty()) c.group=manifest.colliders[i].name;
    c.centerM.x+=0.2;
    manifest.colliders.insert(manifest.colliders.begin()+i+1,c);
    SyncHistoryBaseline();
    return true;
}
namespace {
std::string UniqueColliderName(const Field::FieldManifest& m,
                               const std::string& base){
    auto taken=[&](const std::string& n){
        for(auto&c:m.colliders) if(c.name==n) return true;
        return false; };
    if(!taken(base)) return base;
    for(int k=2;;++k){
        std::string n=base+" "+std::to_string(k);
        if(!taken(n)) return n;
    }
}
} // namespace
size_t FieldBuilderState::AddCollider(){
    PushUndoSnapshot();
    Field::Collider c;
    c.name=UniqueColliderName(manifest,"Collider");
    c.shape="Box"; c.material="polycarbonate";
    c.centerM={manifest.fieldLengthM/2,manifest.fieldWidthM/2,0.25};
    c.halfExtentsM={0.25,0.25,0.25};
    manifest.colliders.push_back(c);
    SyncHistoryBaseline();
    return manifest.colliders.size()-1;
}
size_t FieldBuilderState::DuplicateCollider(size_t i){
    if(i>=manifest.colliders.size()) return manifest.colliders.size();
    PushUndoSnapshot();
    auto c=manifest.colliders[i];
    c.name=UniqueColliderName(manifest,c.name+" copy");
    c.centerM.x+=0.2;
    manifest.colliders.insert(manifest.colliders.begin()+i+1,c);
    SyncHistoryBaseline();
    return i+1;
}
size_t FieldBuilderState::AddGeneratedCollider(
        const Field::Collider& fitted){
    PushUndoSnapshot();
    Field::Collider c=fitted;
    c.name=UniqueColliderName(manifest,"Generated "+c.shape);
    if(c.material.empty()) c.material="polycarbonate";
    manifest.colliders.push_back(c);
    SyncHistoryBaseline();
    return manifest.colliders.size()-1;
}
size_t FieldBuilderState::AddGeneratedColliders(
        const std::vector<Field::Collider>& fitted){
    if(fitted.empty()) return manifest.colliders.size();
    if(fitted.size()==1) return AddGeneratedCollider(fitted[0]);
    PushUndoSnapshot();
    // ONE Compound entry with sub-hulls, not a group of
    // separate list entries: the parts touch, they are one
    // collider (mirror/move/rename/delete as one).
    Field::Collider c=Field::MakeCompoundCollider(fitted,
        UniqueColliderName(manifest,"Generated Hull Compound"));
    if(c.material.empty()) c.material="polycarbonate";
    manifest.colliders.push_back(c);
    SyncHistoryBaseline();
    return manifest.colliders.size()-1;
}

int FieldBuilderState::ApplyBooleanCut(size_t baseIndex,
        size_t cutterIndex,int segments,
        bool keepOriginalsHidden,std::string& note,
        size_t* firstPieceOut){
    auto& cols=manifest.colliders;
    if(baseIndex>=cols.size()||cutterIndex>=cols.size()){
        note="select a base collider and a cutter collider";
        return 0;
    }
    if(baseIndex==cutterIndex){
        note="base and cutter must be different colliders";
        return 0;
    }
    std::vector<Field::Collider> pieces;
    if(!Field::BooleanCutColliders(cols[baseIndex],
            cols[cutterIndex],segments,pieces,note))
        return 0;
    PushUndoSnapshot();
    // ONE Compound entry: the touching pieces are sub-hulls
    // of a single collider, not 24 list entries.
    Field::Collider compound=Field::MakeCompoundCollider(
        pieces,UniqueColliderName(manifest,
            cols[baseIndex].name+" (boolean cut)"));
    if(compound.material.empty())
        compound.material="polycarbonate";
    cols.push_back(compound);
    size_t first=cols.size()-1;
    if(keepOriginalsHidden){
        cols[baseIndex].hidden=true;
        cols[cutterIndex].hidden=true;
    }else{
        size_t hi=std::max(baseIndex,cutterIndex);
        size_t lo=std::min(baseIndex,cutterIndex);
        cols.erase(cols.begin()+hi);
        cols.erase(cols.begin()+lo);
        first-=2;
    }
    if(firstPieceOut) *firstPieceOut=first;
    SyncHistoryBaseline();
    note+=" - one Compound collider with "+
        std::to_string(pieces.size())+" sub-hull parts";
    return (int)pieces.size();
}
std::vector<std::pair<size_t,double>>
FieldBuilderState::BooleanOverlaps(size_t cutterIndex,
                                   int segments) const{
    std::vector<std::pair<size_t,double>> out;
    auto& cols=manifest.colliders;
    if(cutterIndex>=cols.size()) return out;
    for(size_t i=0;i<cols.size();++i){
        if(i==cutterIndex||cols[i].hidden) continue;
        double vol=Field::BooleanOverlapVolumeM3(
            cols[i],cols[cutterIndex],segments);
        if(vol>0) out.push_back({i,vol});
    }
    std::sort(out.begin(),out.end(),
        [](auto&a,auto&b){ return a.second>b.second; });
    return out;
}
int FieldBuilderState::ApplyBooleanCutAllOverlapping(
        size_t cutterIndex,int segments,
        bool keepOriginalsHidden,std::string& note,
        size_t* firstPieceOut){
    auto& cols=manifest.colliders;
    if(cutterIndex>=cols.size()){
        note="pick a cutter collider first";
        return 0;
    }
    auto overlaps=BooleanOverlaps(cutterIndex,segments);
    if(overlaps.empty()){
        note="cutter \""+cols[cutterIndex].name+
            "\" does not overlap any collider - move or "
            "resize it so it passes through what you want "
            "to cut (it is drawn magenta in the preview)";
        return 0;
    }
    // Cut every overlapping base against copies first; a
    // base fully inside the cutter is consumed whole.
    std::vector<Field::Collider> allPieces;
    std::vector<size_t> baseIndices;
    int consumed=0;
    for(auto&[idx,vol]:overlaps){
        (void)vol;
        baseIndices.push_back(idx);
        std::vector<Field::Collider> pieces;
        std::string oneNote;
        if(Field::BooleanCutColliders(cols[idx],
                cols[cutterIndex],segments,pieces,oneNote))
            allPieces.insert(allPieces.end(),
                             pieces.begin(),pieces.end());
        else
            ++consumed; // covered entirely: nothing left
    }
    PushUndoSnapshot();
    size_t first=cols.size();
    if(!allPieces.empty()){
        // All pieces from all bases: ONE Compound entry.
        Field::Collider compound=Field::MakeCompoundCollider(
            allPieces,UniqueColliderName(manifest,
                cols[cutterIndex].name+" boolean cut"));
        if(compound.material.empty())
            compound.material="polycarbonate";
        cols.push_back(compound);
    }
    std::vector<size_t> originals=baseIndices;
    originals.push_back(cutterIndex);
    if(keepOriginalsHidden){
        for(size_t idx:originals) cols[idx].hidden=true;
    }else{
        std::sort(originals.begin(),originals.end(),
                  std::greater<size_t>());
        for(size_t idx:originals)
            cols.erase(cols.begin()+idx);
        if(!allPieces.empty()) first-=originals.size();
    }
    if(firstPieceOut)
        *firstPieceOut=allPieces.empty()?cols.size():first;
    SyncHistoryBaseline();
    char buf[256];
    std::snprintf(buf,sizeof(buf),
        "boolean cut all overlapping: %zu collider%s cut, "
        "ONE Compound collider with %zu sub-hull part%s%s, "
        "Ctrl+Z undoes it",
        baseIndices.size(),baseIndices.size()==1?"":"s",
        allPieces.size(),allPieces.size()==1?"":"s",
        consumed?" (fully covered ones removed)":"");
    note=buf;
    return (int)allPieces.size();
}
int FieldBuilderState::MergeGroupIntoCompound(size_t i,
        std::string& note,size_t* firstOut){
    auto& cols=manifest.colliders;
    if(i>=cols.size()){ note="select a collider first"; return 0; }
    std::vector<size_t> idx{i};
    if(!cols[i].group.empty())
        for(size_t j=0;j<cols.size();++j)
            if(j!=i&&cols[j].group==cols[i].group)
                idx.push_back(j);
    if(idx.size()<2){
        note=cols[i].name+" has no group pieces to merge "
             "(Boolean cuts now create one Compound directly)";
        return 0;
    }
    std::vector<Field::Collider> pieces;
    for(size_t j:idx) pieces.push_back(cols[j]);
    PushUndoSnapshot();
    std::string name=cols[i].group;
    Field::Collider compound=Field::MakeCompoundCollider(
        pieces,UniqueColliderName(manifest,name));
    // Replace the first piece in place, erase the rest
    // (descending so indices stay valid), keep position.
    size_t keep=*std::min_element(idx.begin(),idx.end());
    cols[keep]=compound;
    std::sort(idx.begin(),idx.end(),std::greater<size_t>());
    for(size_t j:idx) if(j!=keep)
        cols.erase(cols.begin()+j);
    if(firstOut) *firstOut=keep;
    SyncHistoryBaseline();
    int parts=(int)Field::ColliderHullPartCount(compound);
    note="merged "+std::to_string(idx.size())+
         " grouped colliders into ONE Compound entry ("+
         std::to_string(parts)+" sub-hull parts), "
         "Ctrl+Z undoes it";
    return parts;
}
namespace {
void AddStats(Field::HullSimplifyStats& a,
              const Field::HullSimplifyStats& b){
    a.partsBefore+=b.partsBefore; a.partsAfter+=b.partsAfter;
    a.verticesBefore+=b.verticesBefore;
    a.verticesAfter+=b.verticesAfter;
    a.facesBefore+=b.facesBefore; a.facesAfter+=b.facesAfter;
    a.volumeBeforeM3+=b.volumeBeforeM3;
    a.volumeAfterM3+=b.volumeAfterM3;
    a.maxErrorMm=std::max(a.maxErrorMm,b.maxErrorMm);
}
} // namespace
int FieldBuilderState::PreviewHullSimplify(int i,
        const Field::HullSimplifyParams& params,
        Field::HullSimplifyStats& stats,
        std::string& note) const{
    stats=Field::HullSimplifyStats{};
    int changed=0; std::string last;
    for(size_t j=0;j<manifest.colliders.size();++j){
        if(i>=0&&(int)j!=i) continue;
        auto&c=manifest.colliders[j];
        if(c.shape!="Hull"&&c.shape!="Compound") continue;
        Field::Collider out; Field::HullSimplifyStats st;
        std::string n2;
        if(!Field::SimplifyHullCollider(c,params,out,st,n2)){
            last=n2; continue;
        }
        AddStats(stats,st);
        if(st.verticesAfter<st.verticesBefore||
           st.partsAfter<st.partsBefore) ++changed;
        last=n2;
    }
    note=last;
    return changed;
}
int FieldBuilderState::ApplyHullSimplify(int i,
        const Field::HullSimplifyParams& params,
        Field::HullSimplifyStats& stats,std::string& note){
    // Preview first so a no-op does not eat an undo step.
    if(PreviewHullSimplify(i,params,stats,note)==0){
        if(note.empty())
            note="nothing to simplify at these settings";
        else
            note+=" - already condensed at these settings";
        return 0;
    }
    PushUndoSnapshot();
    int changed=0;
    for(size_t j=0;j<manifest.colliders.size();++j){
        if(i>=0&&(int)j!=i) continue;
        auto&c=manifest.colliders[j];
        if(c.shape!="Hull"&&c.shape!="Compound") continue;
        Field::Collider out; Field::HullSimplifyStats st;
        std::string n2;
        if(Field::SimplifyHullCollider(c,params,out,st,n2)&&
           (st.verticesAfter<st.verticesBefore||
            st.partsAfter<st.partsBefore)){
            c=out; ++changed;
        }
    }
    SyncHistoryBaseline();
    char buf[256];
    std::snprintf(buf,sizeof(buf),
        "hull simplifier: %d collider%s, %zu parts/%zu verts "
        "-> %zu parts/%zu verts, volume %.4f -> %.4f m3, "
        "max surface move %.1f mm, Ctrl+Z undoes it",
        changed,changed==1?"":"s",stats.partsBefore,
        stats.verticesBefore,stats.partsAfter,
        stats.verticesAfter,stats.volumeBeforeM3,
        stats.volumeAfterM3,stats.maxErrorMm);
    note=buf;
    return changed;
}
bool FieldBuilderState::MoveColliderGroup(size_t i,
                                          glm::dvec3 deltaNwuM){
    auto& cols=manifest.colliders;
    if(i>=cols.size()) return false;
    if(deltaNwuM.x*deltaNwuM.x+deltaNwuM.y*deltaNwuM.y+
       deltaNwuM.z*deltaNwuM.z<1e-24) return false;
    PushUndoSnapshot();
    std::string group=cols[i].group;
    for(size_t j=0;j<cols.size();++j)
        if(j==i||(!group.empty()&&cols[j].group==group))
            cols[j].centerM+=deltaNwuM;
    SyncHistoryBaseline();
    return true;
}

// Swap whole-word tokens in a name, preserving case style
// (RED<->BLUE, Red<->Blue, red<->blue; LEFT<->RIGHT, L<->R as
// standalone tokens only, so "ALLIANCE" is untouched).
static bool SwapToken(std::string& name,const std::string& a,
                      const std::string& b){
    auto lower=[](std::string v){ for(char&ch:v)
        ch=(char)std::tolower((unsigned char)ch); return v; };
    std::string hay=lower(name), la=lower(a), lb=lower(b);
    bool changed=false;
    for(size_t pos=0;pos<name.size();){
        size_t pa=hay.find(la,pos), pb=hay.find(lb,pos);
        size_t p=std::min(pa,pb);
        if(p==std::string::npos) break;
        bool isA=(p==pa);
        size_t len=isA?la.size():lb.size();
        auto alpha=[&](size_t k){ return k<name.size()&&
            std::isalpha((unsigned char)name[k]); };
        if((p>0&&alpha(p-1))||alpha(p+len)){ pos=p+1; continue; }
        std::string from=name.substr(p,len);
        std::string to=isA?b:a;
        bool allUpper=true,allLower=true;
        for(char ch:from){ if(std::islower((unsigned char)ch)) allUpper=false;
                           if(std::isupper((unsigned char)ch)) allLower=false; }
        if(allLower) to=lower(to);
        else if(!allUpper&&!to.empty()){
            to=lower(to); to[0]=(char)std::toupper((unsigned char)to[0]); }
        name.replace(p,len,to);
        hay=lower(name); pos=p+to.size(); changed=true;
    }
    return changed;
}
static std::string MirroredName(std::string name,
        FieldBuilderState::MirrorMode mode){
    bool changed=false;
    if(mode==FieldBuilderState::MirrorMode::RedBlue)
        changed=SwapToken(name,"RED","BLUE");
    else {
        changed=SwapToken(name,"LEFT","RIGHT");
        changed=SwapToken(name,"L","R")||changed;
    }
    if(!changed) name+=" mirrored";
    return name;
}
static void MirrorColliderInPlace(Field::Collider& c,
        const Field::FieldManifest& m,
        FieldBuilderState::MirrorMode mode){
    if(mode==FieldBuilderState::MirrorMode::RedBlue){
        c.centerM.x=m.fieldLengthM-c.centerM.x;
        c.centerM.y=m.fieldWidthM-c.centerM.y;
        c.yawDeg+=180.0;
        if(c.oneWay){ auto d=Field::OneWayDirectionNwu(c);
            Field::SetOneWayDirectionNwu(c,{-d.x,-d.y,d.z}); }
    } else {
        c.centerM.y=m.fieldWidthM-c.centerM.y;
        c.yawDeg=-c.yawDeg;
        if(c.oneWay){ auto d=Field::OneWayDirectionNwu(c);
            Field::SetOneWayDirectionNwu(c,{d.x,-d.y,d.z}); }
        c.rollDeg=-c.rollDeg; // y-reflection; pitch (slope) stays
        // Hull vertices are asymmetric: reflect local Y so
        // the mirrored cover is the mirror image, not a copy.
        // (R' = M R M for M=diag(1,-1,1), so v' = M v.)
        for(auto&v:c.hullVerticesM) v.y=-v.y;
        for(auto&part:c.subHullsM)
            for(auto&v:part) v.y=-v.y;
    }
    while(c.yawDeg>180.0) c.yawDeg-=360.0;
    while(c.yawDeg<=-180.0) c.yawDeg+=360.0;
}
int FieldBuilderState::MirrorCollider(size_t i,MirrorMode mode,
                                      bool replaceExisting){
    if(i>=manifest.colliders.size()) return 0;
    // Whole group travels together (split composite pieces).
    std::vector<size_t> src{i};
    if(!manifest.colliders[i].group.empty())
        for(size_t j=0;j<manifest.colliders.size();++j)
            if(j!=i&&manifest.colliders[j].group==
                     manifest.colliders[i].group) src.push_back(j);
    PushUndoSnapshot();
    int done=0;
    for(size_t j:src){
        Field::Collider c=manifest.colliders[j];
        MirrorColliderInPlace(c,manifest,mode);
        c.name=MirroredName(c.name,mode);
        if(!c.group.empty()) c.group=MirroredName(c.group,mode);
        bool placed=false;
        if(replaceExisting)
            for(size_t k=0;k<manifest.colliders.size();++k)
                if(k!=j&&manifest.colliders[k].name==c.name){
                    manifest.colliders[k]=c; placed=true; break; }
        if(!placed){
            c.name=UniqueColliderName(manifest,c.name);
            manifest.colliders.push_back(c);
        }
        ++done;
    }
    SyncHistoryBaseline();
    return done;
}
int FieldBuilderState::MirrorAllColliders(MirrorMode mode,
        bool fromPositiveSide,bool replaceExisting,
        bool includeZonesSpawns){
    auto onSourceSide=[&](glm::dvec3 p){
        double half=(mode==MirrorMode::RedBlue)
            ?manifest.fieldLengthM/2:manifest.fieldWidthM/2;
        double v=(mode==MirrorMode::RedBlue)?p.x:p.y;
        return fromPositiveSide?v>half+1e-9:v<half-1e-9; };
    std::vector<Field::Collider> src;
    for(auto&c:manifest.colliders)
        if(onSourceSide(c.centerM)) src.push_back(c);
    std::vector<Field::ScoringZone> zsrc;
    std::vector<Field::PieceSpawn> ssrc;
    std::vector<Field::SpawnGrid> gsrc;
    std::vector<Field::PieceSpawner> hsrc;
    if(includeZonesSpawns){
        for(auto&z:manifest.scoringZones)
            if(onSourceSide(z.centerM)) zsrc.push_back(z);
        for(auto&sp:manifest.pieceSpawns)
            if(onSourceSide(sp.positionM)) ssrc.push_back(sp);
        for(auto&g:manifest.spawnGrids)
            if(onSourceSide(g.positionM)) gsrc.push_back(g);
        for(auto&h:manifest.pieceSpawners)
            if(onSourceSide(h.positionM)) hsrc.push_back(h);
    }
    if(src.empty()&&zsrc.empty()&&ssrc.empty()&&gsrc.empty()&&
       hsrc.empty())
        return 0;
    PushUndoSnapshot();
    int done=0;
    for(auto c:src){
        MirrorColliderInPlace(c,manifest,mode);
        c.name=MirroredName(c.name,mode);
        if(!c.group.empty()) c.group=MirroredName(c.group,mode);
        bool placed=false;
        if(replaceExisting)
            for(auto&e:manifest.colliders)
                if(e.name==c.name){ e=c; placed=true; break; }
        if(!placed){
            c.name=UniqueColliderName(manifest,c.name);
            manifest.colliders.push_back(c);
        }
        ++done;
    }
    auto mirrorPoint=[&](glm::dvec3& p){
        if(mode==MirrorMode::RedBlue){
            p.x=manifest.fieldLengthM-p.x;
            p.y=manifest.fieldWidthM-p.y;
        } else p.y=manifest.fieldWidthM-p.y; };
    auto mirrorVec=[&](glm::dvec3& v){
        if(mode==MirrorMode::RedBlue){ v.x=-v.x; v.y=-v.y; }
        else v.y=-v.y; };
    for(auto z:zsrc){
        mirrorPoint(z.centerM); mirrorPoint(z.exitPositionM);
        mirrorVec(z.exitVelocityMps); mirrorVec(z.entryPlaneNormal);
        z.yawDeg=(mode==MirrorMode::RedBlue)?z.yawDeg+180.0:-z.yawDeg;
        if(mode==MirrorMode::RedBlue) z.alliance=FlipAlliance(z.alliance);
        z.id=MirroredName(z.id,mode);
        if(!z.name.empty()) z.name=MirroredName(z.name,mode);
        bool placed=false;
        if(replaceExisting)
            for(auto&e:manifest.scoringZones)
                if(e.id==z.id){ e=z; placed=true; break; }
        if(!placed){
            std::string base=z.id; int k=2;
            auto taken=[&](const std::string& n){
                for(auto&e:manifest.scoringZones)
                    if(e.id==n) return true; return false; };
            while(taken(z.id)) z.id=base+" ("+std::to_string(k++)+")";
            manifest.scoringZones.push_back(z);
        }
    }
    for(auto sp:ssrc){
        mirrorPoint(sp.positionM);
        if(!sp.name.empty()) sp.name=MirroredName(sp.name,mode);
        manifest.pieceSpawns.push_back(sp);
    }
    for(auto g:gsrc){
        mirrorPoint(g.positionM);
        g.yawDeg=(mode==MirrorMode::RedBlue)?g.yawDeg+180.0:-g.yawDeg;
        if(!g.name.empty()) g.name=MirroredName(g.name,mode);
        manifest.spawnGrids.push_back(g);
    }
    for(auto h:hsrc){
        mirrorPoint(h.positionM);
        h.yawDeg=(mode==MirrorMode::RedBlue)?h.yawDeg+180.0:-h.yawDeg;
        if(mode!=MirrorMode::RedBlue) h.rollDeg=-h.rollDeg;
        while(h.yawDeg>180.0) h.yawDeg-=360.0;
        while(h.yawDeg<=-180.0) h.yawDeg+=360.0;
        if(mode==MirrorMode::RedBlue){
            SwapToken(h.spawnEvent,"RED","BLUE");
            SwapToken(h.addEvent,"RED","BLUE");
        }
        if(!h.name.empty()) h.name=MirroredName(h.name,mode);
        bool placed=false;
        if(replaceExisting)
            for(auto&e:manifest.pieceSpawners)
                if(e.name==h.name){ e=h; placed=true; break; }
        if(!placed) manifest.pieceSpawners.push_back(h);
    }
    SyncHistoryBaseline();
    return done;
}
void FieldBuilderState::MirrorColliderX(size_t i){
    if(i>=manifest.colliders.size()) return; PushUndoSnapshot();
    auto c=manifest.colliders[i];
    c.centerM.x=manifest.fieldLengthM-c.centerM.x;
    c.yawDeg=180.0-c.yawDeg; c.pitchDeg=-c.pitchDeg; c.name+="_mirrored";
    if(c.oneWay){ auto d=Field::OneWayDirectionNwu(c);
        Field::SetOneWayDirectionNwu(c,{-d.x,d.y,d.z}); }
    for(auto&v:c.hullVerticesM) v.y=-v.y;
        for(auto&part:c.subHullsM)
            for(auto&v:part) v.y=-v.y; // x-mirror, see above
    manifest.colliders.push_back(c); SyncHistoryBaseline();
}
void FieldBuilderState::MirrorColliderXY(size_t i){
    MirrorCollider(i,MirrorMode::RedBlue);
}
void FieldBuilderState::MirrorZoneX(size_t i){
    if(i>=manifest.scoringZones.size()) return; PushUndoSnapshot();
    auto z=manifest.scoringZones[i];
    z.centerM.x=manifest.fieldLengthM-z.centerM.x;
    z.exitPositionM.x=manifest.fieldLengthM-z.exitPositionM.x;
    z.exitVelocityMps.x=-z.exitVelocityMps.x;
    z.yawDeg=180.0-z.yawDeg;
    z.alliance=FlipAlliance(z.alliance); z.id+="_mirrored";
    manifest.scoringZones.push_back(z); SyncHistoryBaseline();
}
std::string FieldBuilderState::DetectLegacyScrambledPack() const {
    if(Field::IsLegacyScrambledPack(manifest))
        return "This pack is a legacy scrambled import (collider axes "
               "permuted, root-assembly slab). Click Repair Legacy "
               "Pack to fix it in place.";
    return "";
}
bool FieldBuilderState::RepairLegacyPack(){
    if(!Field::IsLegacyScrambledPack(manifest)) return false;
    PushUndoSnapshot();
    std::string note;
    if(!Field::RepairLegacyScrambledPack(manifest,note)){
        manifest=undoStack_.back(); undoStack_.pop_back();
        SyncHistoryBaseline(); return false;
    }
    packWarning=note; SyncHistoryBaseline();
    return true;
}
std::vector<std::string> FieldBuilderState::ValidateWarnings() const {
    return Field::ValidateFieldManifestWarnings(manifest);
}
bool FieldBuilderState::TranslateAllColliders(glm::dvec3 d,bool includeRest){
    if(d.x*d.x+d.y*d.y+d.z*d.z<1e-24) return false;
    if(manifest.colliders.empty()&&!includeRest) return false;
    PushUndoSnapshot();
    for(auto&c:manifest.colliders) c.centerM+=d;
    if(includeRest){
        for(auto&z:manifest.scoringZones){
            z.centerM+=d; z.exitPositionM+=d; }
        for(auto&sp:manifest.pieceSpawns) sp.positionM+=d;
        for(auto&g:manifest.spawnGrids) g.positionM+=d;
        for(auto&h:manifest.pieceSpawners) h.positionM+=d;
        for(auto&[k,v]:manifest.allianceStations){
            v.xM+=d.x; v.yM+=d.y;
            v.camXM+=d.x; v.camYM+=d.y; v.camZM+=d.z; }
    }
    SyncHistoryBaseline();
    return true;
}
bool FieldBuilderState::ApplyMeasureSnap(glm::dvec3 d,bool snapVisuals,
                                         bool includeRest){
    if(d.x*d.x+d.y*d.y+d.z*d.z<1e-24) return false;
    if(!snapVisuals) return TranslateAllColliders(d,includeRest);
    PushUndoSnapshot();
    manifest.visualOffsetM+=d;
    SyncHistoryBaseline();
    return true;
}
bool FieldBuilderState::MoveCollider(int index,glm::dvec3 d){
    if(index<0||index>=(int)manifest.colliders.size()) return false;
    if(d.x*d.x+d.y*d.y+d.z*d.z<1e-24) return false;
    PushUndoSnapshot();
    manifest.colliders[index].centerM+=d;
    SyncHistoryBaseline();
    return true;
}
bool FieldBuilderState::MoveMeasuredItem(const std::string& kind,
        int index,int subIndex,glm::dvec3 d){
    if(d.x*d.x+d.y*d.y+d.z*d.z<1e-24) return false;
    auto&m=manifest;
    bool ok=false;
    if(kind=="collider"&&index>=0&&index<(int)m.colliders.size()) ok=true;
    else if(kind=="zone"&&index>=0&&index<(int)m.scoringZones.size()) ok=true;
    else if(kind=="spawn"&&index>=0&&index<(int)m.pieceSpawns.size()) ok=true;
    else if(kind=="grid"&&index>=0&&index<(int)m.spawnGrids.size()) ok=true;
    else if(kind=="spawner"&&index>=0&&
            index<(int)m.pieceSpawners.size()) ok=true;
    else if(kind=="station"&&index>=0&&
            index<(int)m.allianceStations.size()) ok=true;
    else if(kind=="start zone"&&index>=0&&
            index<(int)m.startZones.size()) ok=true;
    if(!ok) return false;
    PushUndoSnapshot();
    if(kind=="collider") m.colliders[index].centerM+=d;
    else if(kind=="zone"){ auto&z=m.scoringZones[index];
        z.centerM+=d; z.exitPositionM+=d; }
    else if(kind=="spawn") m.pieceSpawns[index].positionM+=d;
    else if(kind=="grid") m.spawnGrids[index].positionM+=d;
    else if(kind=="spawner")
        m.pieceSpawners[index].positionM+=d;
    else if(kind=="start zone") m.startZones[index].centerM+=d;
    else { int n=0;
        for(auto&[k,v]:m.allianceStations){
            if(n++!=index) continue;
            if(subIndex==1){ v.camXM+=d.x; v.camYM+=d.y; v.camZM+=d.z; }
            else { v.xM+=d.x; v.yM+=d.y;
                   v.camXM+=d.x; v.camYM+=d.y; }
        } }
    SyncHistoryBaseline();
    return true;
}
bool FieldBuilderState::MeasuredItemCenter(
        const std::string& kind,int index,int subIndex,
        glm::dvec3& out) const {
    const auto&m=manifest;
    if(kind=="collider"&&index>=0&&index<(int)m.colliders.size())
        out=m.colliders[index].centerM;
    else if(kind=="zone"&&index>=0&&index<(int)m.scoringZones.size())
        out=m.scoringZones[index].centerM;
    else if(kind=="spawn"&&index>=0&&index<(int)m.pieceSpawns.size())
        out=m.pieceSpawns[index].positionM;
    else if(kind=="grid"&&index>=0&&index<(int)m.spawnGrids.size())
        out=m.spawnGrids[index].positionM;
    else if(kind=="spawner"&&index>=0&&
            index<(int)m.pieceSpawners.size())
        out=m.pieceSpawners[index].positionM;
    else if(kind=="start zone"&&index>=0&&
            index<(int)m.startZones.size())
        out=m.startZones[index].centerM;
    else if(kind=="station"&&index>=0&&
            index<(int)m.allianceStations.size()){
        int n=0; bool found=false;
        for(auto&[k,v]:m.allianceStations){
            if(n++!=index) continue;
            out=subIndex==1?glm::dvec3{v.camXM,v.camYM,v.camZM}
                           :glm::dvec3{v.xM,v.yM,0};
            found=true;
        }
        return found;
    }
    else return false;
    return true;
}
glm::dvec3 FieldBuilderState::AlignColliderCenter(int index,
        glm::dvec3 target,bool axisMask[3]){
    if(index<0||index>=(int)manifest.colliders.size()) return {0,0,0};
    glm::dvec3 delta=target-manifest.colliders[index].centerM;
    for(int i=0;i<3;++i) if(!axisMask[i]) delta[i]=0;
    if(delta.x*delta.x+delta.y*delta.y+delta.z*delta.z<1e-24) return {0,0,0};
    PushUndoSnapshot();
    manifest.colliders[index].centerM+=delta;
    SyncHistoryBaseline();
    return delta;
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
        if(c.oneWay) Field::SetOneWayDirectionNwu(c,
            rotVec(Field::OneWayDirectionNwu(c)));
        // halfExtentsM is local (pre-yaw): unchanged, yaw carries it.
    }
    if(includeRest){
        for(auto&z:manifest.scoringZones){
            z.centerM=rotPoint(z.centerM);
            z.exitPositionM=rotPoint(z.exitPositionM);
            z.exitVelocityMps=rotVec(z.exitVelocityMps);
            z.entryPlaneNormal=rotVec(z.entryPlaneNormal);
            z.yawDeg=rotHeading(z.yawDeg);
            // halfExtentsM is local pre-yaw: unchanged.
        }
        for(auto&sp:manifest.pieceSpawns)
            sp.positionM=rotPoint(sp.positionM);
        for(auto&g:manifest.spawnGrids){
            g.positionM=rotPoint(g.positionM);
            g.yawDeg=rotHeading(g.yawDeg); }
        for(auto&h:manifest.pieceSpawners){
            h.positionM=rotPoint(h.positionM);
            h.yawDeg=rotHeading(h.yawDeg); }
        for(auto&z:manifest.startZones){
            z.centerM=rotPoint(z.centerM);
            z.yawDeg=rotHeading(z.yawDeg); }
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
FieldBuilderState::RotateResult FieldBuilderState::RotateAllCollidersAxis(
        RotateAxis axis,int quarterTurns,bool includeRest){
    RotateResult r;
    int q=((quarterTurns%4)+4)%4; // 0,1=+90 RH,2,3=-90 RH
    if(q==0) return r;
    const double L=manifest.fieldLengthM, W=manifest.fieldWidthM;
    if(L<=0||W<=0) return r;
    if(axis==RotateAxis::Z){
        // Yaw around up: existing exact path (swaps L/W on odd
        // turns). +90 right-hand about +Z is the old 90 CCW.
        r.ok=RotateAllColliders(q==1?-1:q==2?2:1,includeRest);
        rotateWarning="";
        return r;
    }
    if(manifest.colliders.empty()&&!includeRest) return r;
    // Right-hand-rule quarter turns about NWU X (length) or
    // Y (width), applied q times so 180 works the same way.
    auto rotVecOnce=[&](glm::dvec3 v)->glm::dvec3{
        if(axis==RotateAxis::X) return {v.x,-v.z,v.y}; // y->z, z->-y
        return {v.z,v.y,-v.x};                          // z->x, x->-z
    };
    auto rotVec=[&](glm::dvec3 v){
        for(int i=0;i<q;++i) v=rotVecOnce(v);
        return v;
    };
    const glm::dvec3 pivot{L/2,W/2,0};
    auto rotPoint=[&](glm::dvec3 p){ return pivot+rotVec(p-pivot); };
    auto normDeg=[](double d){
        while(d<=-180.0) d+=360.0;
        while(d>180.0) d-=360.0;
        return d;
    };
    const double kDeg=3.14159265358979/180.0;
    PushUndoSnapshot();
    std::vector<std::string> approxNames;
    // Rotated collider AABB bounds, for re-center/re-ground.
    bool haveBounds=false; glm::dvec3 bMin{0,0,0},bMax{0,0,0};
    auto growBounds=[&](glm::dvec3 c,glm::dvec3 wh){
        if(!haveBounds){ bMin=c-wh; bMax=c+wh; haveBounds=true; return; }
        bMin={std::min(bMin.x,c.x-wh.x),std::min(bMin.y,c.y-wh.y),
              std::min(bMin.z,c.z-wh.z)};
        bMax={std::max(bMax.x,c.x+wh.x),std::max(bMax.y,c.y+wh.y),
              std::max(bMax.z,c.z+wh.z)};
    };
    for(auto&c:manifest.colliders){
        // Full orientation now representable: compose the tip
        // rotation with the collider's own yaw/pitch/roll and
        // decompose back. Shape/size/radius stay local, so a
        // pitched ramp or bar tips exactly instead of
        // collapsing to a bounding box.
        double half[3]={c.halfExtentsM.x,c.halfExtentsM.y,c.halfExtentsM.z};
        if(c.shape=="Cylinder"||c.shape=="Capsule"){
            half[0]=half[1]=c.radiusM>0?c.radiusM:c.halfExtentsM.x;
            half[2]=c.halfHeightM>0?c.halfHeightM:c.halfExtentsM.z;
        }
        if(c.shape=="Bar"){
            double r=c.radiusM>0?c.radiusM:c.halfExtentsM.x;
            half[0]=half[2]=r;
            half[1]=c.halfHeightM>0?c.halfHeightM:c.halfExtentsM.y;
        }
        glm::dmat3 tip{rotVec({1,0,0}),rotVec({0,1,0}),
                       rotVec({0,0,1})};
        glm::dmat3 rot=tip*Field::ColliderRotationDeg(c);
        glm::dvec3 wh{0,0,0};
        for(int i=0;i<3;++i)
            wh+=glm::dvec3{std::abs(rot[i].x),std::abs(rot[i].y),
                           std::abs(rot[i].z)}*half[i];
        c.centerM=rotPoint(c.centerM);
        growBounds(c.centerM,wh);
        if(c.oneWay) Field::SetOneWayDirectionNwu(c,
            rotVec(Field::OneWayDirectionNwu(c)));
        Field::ColliderEulerDeg(rot,c.yawDeg,c.pitchDeg,c.rollDeg);
    }
    if(includeRest){
        for(auto&z:manifest.scoringZones){
            z.centerM=rotPoint(z.centerM);
            z.exitPositionM=rotPoint(z.exitPositionM);
            z.exitVelocityMps=rotVec(z.exitVelocityMps);
            z.entryPlaneNormal=rotVec(z.entryPlaneNormal);
            if(z.shape=="Cylinder"&&z.radiusM>0){
                // Cylinder axis tips horizontal: becomes a box.
                double rad=z.radiusM;
                double hh=z.halfHeightM>0?z.halfHeightM:z.halfExtentsM.z;
                glm::dvec3 wh=rotVec({rad,rad,hh});
                z.halfExtentsM={std::abs(wh.x),std::abs(wh.y),std::abs(wh.z)};
                z.shape="Box"; z.radiusM=0; z.halfHeightM=0;
                approxNames.push_back("zone "+z.id);
            }else{
                glm::dvec3 wh=rotVec(z.halfExtentsM);
                z.halfExtentsM={std::abs(wh.x),std::abs(wh.y),std::abs(wh.z)};
            }
        }
        for(auto&sp:manifest.pieceSpawns)
            sp.positionM=rotPoint(sp.positionM);
        for(auto&h:manifest.pieceSpawners)
            h.positionM=rotPoint(h.positionM);
        for(auto&[k,v]:manifest.allianceStations){
            glm::dvec3 p=rotPoint({v.xM,v.yM,0});
            v.xM=p.x; v.yM=p.y;
            // Start heading: rotate its direction; if it ends up
            // vertical there is no heading - keep the old one.
            double h=v.headingDeg*kDeg;
            glm::dvec3 hd=rotVec({std::cos(h),std::sin(h),0});
            if(std::hypot(hd.x,hd.y)>1e-6)
                v.headingDeg=normDeg(std::atan2(hd.y,hd.x)/kDeg);
            glm::dvec3 cam=rotPoint({v.camXM,v.camYM,v.camZM});
            v.camXM=cam.x; v.camYM=cam.y; v.camZM=cam.z;
            double ch=v.camHeadingDeg*kDeg, cp=v.camPitchDeg*kDeg;
            glm::dvec3 cd=rotVec({std::cos(cp)*std::cos(ch),
                                  std::cos(cp)*std::sin(ch),std::sin(cp)});
            v.camPitchDeg=std::asin(std::clamp(cd.z,-1.0,1.0))/kDeg;
            if(std::hypot(cd.x,cd.y)>1e-6)
                v.camHeadingDeg=normDeg(std::atan2(cd.y,cd.x)/kDeg);
        }
    }
    // Re-center the affected horizontal axis on the field and
    // re-ground (lowest collider point at z=0). The other
    // horizontal axis is untouched. With no colliders, bounds
    // come from nothing and no shift is applied.
    glm::dvec3 shift{0,0,0};
    if(haveBounds){
        if(axis==RotateAxis::X) shift.y=W/2-(bMin.y+bMax.y)/2;
        else shift.x=L/2-(bMin.x+bMax.x)/2;
        shift.z=-bMin.z;
    }
    if(shift.x!=0||shift.y!=0||shift.z!=0){
        for(auto&c:manifest.colliders) c.centerM+=shift;
        if(includeRest){
            for(auto&z:manifest.scoringZones){
                z.centerM+=shift; z.exitPositionM+=shift; }
            for(auto&sp:manifest.pieceSpawns) sp.positionM+=shift;
            for(auto&h:manifest.pieceSpawners)
                h.positionM+=shift;
            for(auto&[k,v]:manifest.allianceStations){
                v.xM+=shift.x; v.yM+=shift.y;
                v.camXM+=shift.x; v.camYM+=shift.y; v.camZM+=shift.z; }
        }
    }
    SyncHistoryBaseline();
    packWarning=DetectLegacyScrambledPack();
    r.ok=true; r.approximated=(int)approxNames.size();
    if(!approxNames.empty()){
        r.warning="Rotated, but "+std::to_string(approxNames.size())+
            " item(s) tipped into an orientation a yaw-only box "
            "cannot represent and became axis-aligned bounding "
            "boxes (check by hand): ";
        for(size_t i=0;i<approxNames.size()&&i<6;++i){
            if(i) r.warning+=", ";
            r.warning+=approxNames[i];
        }
        if(approxNames.size()>6) r.warning+=", ...";
    }
    rotateWarning=r.warning;
    return r;
}
bool FieldBuilderState::SetStationCameraFromView(
        const std::string& stationKey,glm::dvec3 eyeEngine,
        glm::dvec3 lookTargetEngine,double fovDeg){
    auto it=manifest.allianceStations.find(stationKey);
    if(it==manifest.allianceStations.end()) return false;
    glm::dvec3 dE=lookTargetEngine-eyeEngine;
    double len=std::sqrt(dE.x*dE.x+dE.y*dE.y+dE.z*dE.z);
    if(len<1e-9) return false;
    const double L=manifest.fieldLengthM, W=manifest.fieldWidthM;
    glm::dvec3 eyeN=Field::FieldCoords::EngineToWpiNwu(eyeEngine,L,W);
    // Engine dir (x=north,y=up,z=Red) -> NWU dir (x=Red,y=north,z=up).
    glm::dvec3 dN{dE.z/len,dE.x/len,dE.y/len};
    const double kDeg=3.14159265358979/180.0;
    PushUndoSnapshot();
    auto&v=it->second;
    v.camXM=eyeN.x; v.camYM=eyeN.y; v.camZM=eyeN.z;
    v.camPitchDeg=std::asin(std::clamp(dN.z,-1.0,1.0))/kDeg;
    if(std::hypot(dN.x,dN.y)>1e-9)
        v.camHeadingDeg=std::atan2(dN.y,dN.x)/kDeg;
    v.camFovDeg=std::clamp(fovDeg,15.0,120.0);
    SyncHistoryBaseline();
    return true;
}
void FieldBuilderState::AddSpawnGrid(const std::string& typeId,glm::dvec3 o,int nx,int ny,double sp){
    GenerateSpawnGrid(typeId,o,nx,ny,sp,sp,false);
}
int FieldBuilderState::SpawnCountForType(const std::string& typeId) const {
    int n=0; for(auto&s:manifest.pieceSpawns) if(s.typeId==typeId) ++n;
    for(auto&g:manifest.spawnGrids) if(g.typeId==typeId)
        n+=std::max(0,g.countX)*std::max(0,g.countY);
    return n;
}
bool FieldBuilderState::ApplyConePreset(size_t i){
    if(i>=manifest.pieceTypes.size()) return false;
    PushUndoSnapshot();
    auto&t=manifest.pieceTypes[i];
    t.shape="Box"; t.diameterM=0.36; t.sizeM={0.36,0.36,0.32};
    t.subShapes={
        {"Box",{0,0,-0.1475},{0.36,0.36,0.025},0.05,0.02,0},
        {"Frustum",{0,0,0.0125},{0.22,0.22,0.295},0.11,0.035,0},
    };
    SyncHistoryBaseline(); return true;
}
bool FieldBuilderState::ApplyIndentedPrismPreset(size_t i){
    if(i>=manifest.pieceTypes.size()) return false;
    PushUndoSnapshot();
    auto&t=manifest.pieceTypes[i];
    t.shape="Box"; t.diameterM=0.10; t.sizeM={0.10,0.10,0.10};
    // Top/bottom plates + narrower core = grip groove around middle.
    t.subShapes={
        {"Box",{0,0,0.04},{0.10,0.10,0.02},0.05,0.02,0},
        {"Box",{0,0,-0.04},{0.10,0.10,0.02},0.05,0.02,0},
        {"Box",{0,0,0},{0.075,0.075,0.06},0.05,0.02,0},
    };
    SyncHistoryBaseline(); return true;
}
int FieldBuilderState::AddSpawnGrid(const std::string& typeId){
    bool known=false;
    for(auto&t:manifest.pieceTypes) known|=t.id==typeId;
    if(!known){ lastError="unknown piece type "+typeId; return -1; }
    PushUndoSnapshot();
    Field::SpawnGrid g;
    g.name="Grid"; int k=1;
    auto taken=[&](const std::string& n){
        for(auto&g2:manifest.spawnGrids) if(g2.name==n) return true;
        return false; };
    while(taken(g.name)) g.name="Grid "+std::to_string(++k);
    g.typeId=typeId;
    g.positionM={manifest.fieldLengthM/2,manifest.fieldWidthM/2,0};
    g.anchor="Center"; g.countX=6; g.countY=4;
    g.spacingXM=0.3; g.spacingYM=0.3;
    manifest.spawnGrids.push_back(g);
    SyncHistoryBaseline();
    return (int)manifest.spawnGrids.size()-1;
}
int FieldBuilderState::AddPieceSpawner(
        const std::string& typeId){
    bool known=false;
    for(auto&t:manifest.pieceTypes) known|=t.id==typeId;
    if(!known){ lastError="unknown piece type "+typeId; return -1; }
    PushUndoSnapshot();
    Field::PieceSpawner h;
    h.name="Blue Spawner"; int k=1;
    auto taken=[&](const std::string& n){
        for(auto&h2:manifest.pieceSpawners)
            if(h2.name==n) return true;
        return false; };
    while(taken(h.name))
        h.name="Blue Spawner "+std::to_string(++k);
    h.typeId=typeId;
    h.positionM={0.3,manifest.fieldWidthM/2,0.3};
    h.spawnEvent="blue_spawn";
    h.addEvent="blue_add";
    manifest.pieceSpawners.push_back(h);
    SyncHistoryBaseline();
    return (int)manifest.pieceSpawners.size()-1;
}

// --- Mirror planes -------------------------------------------
namespace {
struct Reflector {
    glm::dvec3 point, n; // unit normal
    glm::dvec3 Point(glm::dvec3 p) const {
        return p-2.0*glm::dot(p-point,n)*n; }
    glm::dvec3 Vec(glm::dvec3 v) const {
        return v-2.0*glm::dot(v,n)*n; }
    // Reflection matrix M = I - 2 n n^T (columns).
    glm::dmat3 Mat() const {
        glm::dmat3 m(1.0);
        for(int c=0;c<3;++c) for(int r=0;r<3;++r)
            m[c][r]-=2.0*n[r]*n[c];
        return m; }
};
glm::dmat3 YawPitchRollMat(double yawDeg,double pitchDeg,
                           double rollDeg){
    const double k=3.141592653589793/180.0;
    double y=yawDeg*k,p=-pitchDeg*k,r=rollDeg*k;
    glm::dmat3 Rz(cos(y),sin(y),0, -sin(y),cos(y),0, 0,0,1);
    glm::dmat3 Ry(cos(p),0,-sin(p), 0,1,0, sin(p),0,cos(p));
    glm::dmat3 Rx(1,0,0, 0,cos(r),sin(r), 0,-sin(r),cos(r));
    return Rz*Ry*Rx;
}
void MatToYawPitchRoll(const glm::dmat3& m,double& yaw,
                       double& pitch,double& roll){
    const double k=180.0/3.141592653589793;
    // R = Rz(yaw) Ry(-pitch) Rx(roll): R[0][2] = -sin(-pitch)
    // ... derive: column2 = Rz*Ry(-p)*[0,0,1]
    //   Ry(-p)*[0,0,1] = [sin(p),0,cos(p)]... sign checked
    //   by roundtrip test.
    double sp=std::clamp(m[0][2],-1.0,1.0);
    pitch=std::asin(sp)*k;
    if(std::abs(std::cos(pitch/k))>1e-6){
        yaw=std::atan2(m[0][1],m[0][0])*k;
        roll=std::atan2(m[1][2],m[2][2])*k;
    }else{ yaw=std::atan2(-m[1][0],m[1][1])*k; roll=0; }
}
double ReflectYaw(const Reflector& rf,double yawDeg){
    const double k=3.141592653589793/180.0;
    glm::dvec3 d{cos(yawDeg*k),sin(yawDeg*k),0};
    d=rf.Vec(d);
    return std::atan2(d.y,d.x)/k;
}
} // namespace
int FieldBuilderState::AddMirrorPlane(glm::dvec3 point,
        glm::dvec3 normal,const std::string& name){
    double len=glm::length(normal);
    if(len<1e-9) return -1;
    PushUndoSnapshot();
    Field::MirrorPlane plane;
    plane.pointM=point; plane.normal=normal/len;
    plane.name=name.empty()?"Plane "+std::to_string(
        manifest.mirrorPlanes.size()+1):name;
    manifest.mirrorPlanes.push_back(plane);
    SyncHistoryBaseline();
    return (int)manifest.mirrorPlanes.size()-1;
}
int FieldBuilderState::MirrorItemAcrossPlane(
        const std::string& kind,size_t i,size_t planeIdx,
        bool replaceExisting,bool inPlace){
    if(planeIdx>=manifest.mirrorPlanes.size()) return 0;
    auto& plane=manifest.mirrorPlanes[planeIdx];
    double len=glm::length(plane.normal);
    if(len<1e-9) return 0;
    Reflector rf{plane.pointM,plane.normal/len};
    auto& m=manifest;
    auto crossesHalf=[&](glm::dvec3 from,glm::dvec3 to){
        double c=m.fieldLengthM/2;
        return (from.x<c)!=(to.x<c); };
    auto swapName=[&](std::string name,bool cross){
        if(cross){ SwapToken(name,"RED","BLUE"); }
        SwapToken(name,"LEFT","RIGHT");
        return name; };
    PushUndoSnapshot();
    int done=0;
    if(kind=="collider"){
        if(i>=m.colliders.size()){ Undo(); return 0; }
        std::string group=m.colliders[i].group;
        std::vector<Field::Collider> src;
        std::vector<size_t> srcIdx;
        for(size_t ci=0;ci<m.colliders.size();++ci)
            if(ci==i||(!group.empty()&&
                       m.colliders[ci].group==group)){
                src.push_back(m.colliders[ci]);
                srcIdx.push_back(ci);
            }
        for(size_t si=0;si<src.size();++si){
            auto c=src[si];
            glm::dvec3 from=c.centerM;
            c.centerM=rf.Point(c.centerM);
            glm::dmat3 R=YawPitchRollMat(c.yawDeg,c.pitchDeg,
                                         c.rollDeg);
            glm::dmat3 Rp=rf.Mat()*R*rf.Mat();
            MatToYawPitchRoll(Rp,c.yawDeg,c.pitchDeg,c.rollDeg);
            for(auto&v:c.hullVerticesM) v=rf.Vec(v);
            for(auto&part:c.subHullsM)
                for(auto&v:part) v=rf.Vec(v);
            if(c.oneWay){
                auto d=Field::OneWayDirectionNwu(c);
                Field::SetOneWayDirectionNwu(c,rf.Vec(d));
            }
            bool cross=crossesHalf(from,c.centerM);
            c.name=swapName(c.name,cross);
            if(!c.group.empty())
                c.group=swapName(c.group,cross);
            if(inPlace){
                m.colliders[srcIdx[si]]=c;
            }else{
                bool placed=false;
                if(replaceExisting)
                    for(size_t ei=0;ei<m.colliders.size();++ei){
                        // Never replace a source piece: names
                        // without RED/BLUE tokens stay the same,
                        // so the "counterpart" search matched
                        // the originals and mirroring just moved
                        // them instead of duplicating.
                        if(std::find(srcIdx.begin(),srcIdx.end(),ei)!=
                           srcIdx.end()) continue;
                        if(m.colliders[ei].name==c.name){
                            m.colliders[ei]=c; placed=true; break; }
                    }
                if(!placed){
                    c.name=UniqueColliderName(m,c.name);
                    m.colliders.push_back(c);
                }
            }
            ++done;
        }
    }else if(kind=="zone"&&i<m.scoringZones.size()){
        auto z=m.scoringZones[i];
        glm::dvec3 from=z.centerM;
        z.centerM=rf.Point(z.centerM);
        z.exitPositionM=rf.Point(z.exitPositionM);
        z.exitVelocityMps=rf.Vec(z.exitVelocityMps);
        z.entryPlaneNormal=rf.Vec(z.entryPlaneNormal);
        z.yawDeg=ReflectYaw(rf,z.yawDeg);
        bool cross=crossesHalf(from,z.centerM);
        if(cross) z.alliance=FlipAlliance(z.alliance);
        z.id=swapName(z.id,cross);
        if(!z.name.empty()) z.name=swapName(z.name,cross);
        if(inPlace){ m.scoringZones[i]=z; done=1; }
        else{
        bool placed=false;
        if(replaceExisting)
            for(size_t j=0;j<m.scoringZones.size();++j)
                if(j!=i&&m.scoringZones[j].id==z.id){
                    m.scoringZones[j]=z; placed=true; break; }
        if(!placed){
            std::string base=z.id; int k=2;
            auto taken=[&](const std::string& n){
                for(auto&e:m.scoringZones)
                    if(e.id==n) return true; return false; };
            while(taken(z.id))
                z.id=base+" ("+std::to_string(k++)+")";
            m.scoringZones.push_back(z);
        }
        done=1; }
    }else if(kind=="spawn"&&i<m.pieceSpawns.size()){
        auto sp=m.pieceSpawns[i];
        glm::dvec3 from=sp.positionM;
        sp.positionM=rf.Point(sp.positionM);
        if(!sp.name.empty())
            sp.name=swapName(sp.name,
                             crossesHalf(from,sp.positionM));
        if(inPlace){ m.pieceSpawns[i]=sp; done=1; }
        else{
        bool placed=false;
        if(replaceExisting&&!sp.name.empty())
            for(size_t j=0;j<m.pieceSpawns.size();++j)
                if(j!=i&&m.pieceSpawns[j].name==sp.name){
                    m.pieceSpawns[j]=sp; placed=true; break; }
        if(!placed) m.pieceSpawns.push_back(sp);
        done=1; }
    }else if(kind=="grid"&&i<m.spawnGrids.size()){
        auto g=m.spawnGrids[i];
        glm::dvec3 from=g.positionM;
        g.positionM=rf.Point(g.positionM);
        g.yawDeg=ReflectYaw(rf,g.yawDeg);
        if(!g.name.empty())
            g.name=swapName(g.name,
                            crossesHalf(from,g.positionM));
        if(inPlace){ m.spawnGrids[i]=g; done=1; }
        else{
        bool placed=false;
        if(replaceExisting&&!g.name.empty())
            for(size_t j=0;j<m.spawnGrids.size();++j)
                if(j!=i&&m.spawnGrids[j].name==g.name){
                    m.spawnGrids[j]=g; placed=true; break; }
        if(!placed) m.spawnGrids.push_back(g);
        done=1; }
    }else if(kind=="spawner"&&i<m.pieceSpawners.size()){
        auto h=m.pieceSpawners[i];
        glm::dvec3 from=h.positionM;
        h.positionM=rf.Point(h.positionM);
        glm::dmat3 R=YawPitchRollMat(h.yawDeg,h.pitchDeg,
                                     h.rollDeg);
        MatToYawPitchRoll(rf.Mat()*R*rf.Mat(),
                          h.yawDeg,h.pitchDeg,h.rollDeg);
        bool cross=crossesHalf(from,h.positionM);
        if(cross){
            SwapToken(h.spawnEvent,"RED","BLUE");
            SwapToken(h.addEvent,"RED","BLUE");
        }
        if(!h.name.empty()) h.name=swapName(h.name,cross);
        if(inPlace){ m.pieceSpawners[i]=h; done=1; }
        else{
        bool placed=false;
        if(replaceExisting)
            for(size_t j=0;j<m.pieceSpawners.size();++j)
                if(j!=i&&m.pieceSpawners[j].name==h.name){
                    m.pieceSpawners[j]=h; placed=true; break; }
        if(!placed) m.pieceSpawners.push_back(h);
        done=1; }
    }else if(kind=="start zone"&&i<m.startZones.size()){
        auto z=m.startZones[i];
        glm::dvec3 from=z.centerM;
        z.centerM=rf.Point(z.centerM);
        z.yawDeg=ReflectYaw(rf,z.yawDeg);
        bool cross=crossesHalf(from,z.centerM);
        if(cross) z.alliance=FlipAlliance(z.alliance);
        if(!z.name.empty()) z.name=swapName(z.name,cross);
        if(inPlace){ m.startZones[i]=z; done=1; }
        else{
        bool placed=false;
        if(replaceExisting)
            for(size_t j=0;j<m.startZones.size();++j)
                if(j!=i&&m.startZones[j].name==z.name){
                    m.startZones[j]=z; placed=true; break; }
        if(!placed) m.startZones.push_back(z);
        done=1; }
    }else if(kind=="indicator"&&i<m.indicatorLights.size()){
        auto o=m.indicatorLights[i];
        glm::dvec3 from=o.centerM;
        o.centerM=rf.Point(o.centerM);
        glm::dmat3 R=YawPitchRollMat(o.yawDeg,o.pitchDeg,o.rollDeg);
        MatToYawPitchRoll(rf.Mat()*R*rf.Mat(),
                          o.yawDeg,o.pitchDeg,o.rollDeg);
        bool cross=crossesHalf(from,o.centerM);
        if(cross){
            o.alliance=FlipAlliance(o.alliance);
            o.zoneId=swapName(o.zoneId,true);
            o.colliderName=swapName(o.colliderName,true);
        }
        if(!o.name.empty()) o.name=swapName(o.name,cross);
        if(inPlace){ m.indicatorLights[i]=o; done=1; }
        else{
        bool placed=false;
        if(replaceExisting&&!o.name.empty())
            for(size_t j=0;j<m.indicatorLights.size();++j)
                if(j!=i&&m.indicatorLights[j].name==o.name){
                    m.indicatorLights[j]=o; placed=true; break; }
        if(!placed) m.indicatorLights.push_back(o);
        done=1; }
    }
    if(!done){ Undo(); return 0; }
    SyncHistoryBaseline();
    return done;
}
int FieldBuilderState::MirrorAllAcrossPlane(size_t planeIdx,
        bool includeRest,bool replaceExisting){
    if(planeIdx>=manifest.mirrorPlanes.size()) return 0;
    // Snapshot counts: mirroring appends.
    size_t nc=manifest.colliders.size();
    int done=0;
    std::vector<std::string> seenGroups;
    for(size_t i=0;i<nc;++i){
        std::string g=manifest.colliders[i].group;
        if(!g.empty()&&std::find(seenGroups.begin(),
                seenGroups.end(),g)!=seenGroups.end())
            continue;
        if(!g.empty()) seenGroups.push_back(g);
        done+=MirrorItemAcrossPlane("collider",i,planeIdx,
                                    replaceExisting);
    }
    if(includeRest){
        size_t nz=manifest.scoringZones.size();
        for(size_t i=0;i<nz;++i)
            done+=MirrorItemAcrossPlane("zone",i,planeIdx,
                                        replaceExisting);
        size_t ns=manifest.pieceSpawns.size();
        for(size_t i=0;i<ns;++i)
            done+=MirrorItemAcrossPlane("spawn",i,planeIdx,
                                        replaceExisting);
        size_t ng=manifest.spawnGrids.size();
        for(size_t i=0;i<ng;++i)
            done+=MirrorItemAcrossPlane("grid",i,planeIdx,
                                        replaceExisting);
        size_t nh=manifest.pieceSpawners.size();
        for(size_t i=0;i<nh;++i)
            done+=MirrorItemAcrossPlane("spawner",i,planeIdx,
                                        replaceExisting);
        size_t nst=manifest.startZones.size();
        for(size_t i=0;i<nst;++i)
            done+=MirrorItemAcrossPlane("start zone",i,planeIdx,
                                        replaceExisting);
        size_t ni=manifest.indicatorLights.size();
        for(size_t i=0;i<ni;++i)
            done+=MirrorItemAcrossPlane("indicator",i,planeIdx,
                                        replaceExisting);
    }
    return done;
}
int FieldBuilderState::MirrorScoringZone(
        size_t i,MirrorMode mode,bool replaceExisting){
    if(i>=manifest.scoringZones.size()) return 0;
    PushUndoSnapshot();
    auto z=manifest.scoringZones[i];
    auto mirrorPoint=[&](glm::dvec3& p){
        if(mode==MirrorMode::RedBlue){
            p.x=manifest.fieldLengthM-p.x;
            p.y=manifest.fieldWidthM-p.y;
        } else p.y=manifest.fieldWidthM-p.y; };
    auto mirrorVec=[&](glm::dvec3& v){
        if(mode==MirrorMode::RedBlue){ v.x=-v.x; v.y=-v.y; }
        else v.y=-v.y; };
    mirrorPoint(z.centerM); mirrorPoint(z.exitPositionM);
    mirrorVec(z.exitVelocityMps); mirrorVec(z.entryPlaneNormal);
    z.yawDeg=(mode==MirrorMode::RedBlue)?z.yawDeg+180.0:-z.yawDeg;
    while(z.yawDeg>180.0) z.yawDeg-=360.0;
    while(z.yawDeg<=-180.0) z.yawDeg+=360.0;
    if(mode==MirrorMode::RedBlue) z.alliance=FlipAlliance(z.alliance);
    z.id=MirroredName(z.id,mode);
    if(!z.name.empty()) z.name=MirroredName(z.name,mode);
    bool placed=false;
    if(replaceExisting)
        for(size_t j=0;j<manifest.scoringZones.size();++j)
            if(j!=i&&manifest.scoringZones[j].id==z.id){
                manifest.scoringZones[j]=z;
                placed=true; break; }
    if(!placed){
        std::string base=z.id; int k=2;
        auto taken=[&](const std::string& n){
            for(auto&e:manifest.scoringZones)
                if(e.id==n) return true; return false; };
        while(taken(z.id)) z.id=base+" ("+std::to_string(k++)+")";
        manifest.scoringZones.push_back(z);
    }
    SyncHistoryBaseline();
    return 1;
}
int FieldBuilderState::MirrorSpawn(
        size_t i,MirrorMode mode,bool replaceExisting){
    if(i>=manifest.pieceSpawns.size()) return 0;
    PushUndoSnapshot();
    auto sp=manifest.pieceSpawns[i];
    if(mode==MirrorMode::RedBlue){
        sp.positionM.x=manifest.fieldLengthM-sp.positionM.x;
        sp.positionM.y=manifest.fieldWidthM-sp.positionM.y;
    }else sp.positionM.y=manifest.fieldWidthM-sp.positionM.y;
    if(!sp.name.empty()) sp.name=MirroredName(sp.name,mode);
    bool placed=false;
    if(replaceExisting&&!sp.name.empty())
        for(size_t j=0;j<manifest.pieceSpawns.size();++j)
            if(j!=i&&manifest.pieceSpawns[j].name==sp.name){
                manifest.pieceSpawns[j]=sp;
                placed=true; break; }
    if(!placed) manifest.pieceSpawns.push_back(sp);
    SyncHistoryBaseline();
    return 1;
}
int FieldBuilderState::MirrorSpawnGrid(
        size_t i,MirrorMode mode,bool replaceExisting){
    if(i>=manifest.spawnGrids.size()) return 0;
    PushUndoSnapshot();
    auto g=manifest.spawnGrids[i];
    if(mode==MirrorMode::RedBlue){
        g.positionM.x=manifest.fieldLengthM-g.positionM.x;
        g.positionM.y=manifest.fieldWidthM-g.positionM.y;
        g.yawDeg+=180.0;
    }else{
        g.positionM.y=manifest.fieldWidthM-g.positionM.y;
        g.yawDeg=-g.yawDeg;
    }
    while(g.yawDeg>180.0) g.yawDeg-=360.0;
    while(g.yawDeg<=-180.0) g.yawDeg+=360.0;
    if(!g.name.empty()) g.name=MirroredName(g.name,mode);
    bool placed=false;
    if(replaceExisting&&!g.name.empty())
        for(size_t j=0;j<manifest.spawnGrids.size();++j)
            if(j!=i&&manifest.spawnGrids[j].name==g.name){
                manifest.spawnGrids[j]=g;
                placed=true; break; }
    if(!placed) manifest.spawnGrids.push_back(g);
    SyncHistoryBaseline();
    return 1;
}
int FieldBuilderState::MirrorPieceSpawner(
        size_t i,MirrorMode mode,bool replaceExisting){
    if(i>=manifest.pieceSpawners.size()) return 0;
    PushUndoSnapshot();
    auto h=manifest.pieceSpawners[i];
    if(mode==MirrorMode::RedBlue){
        h.positionM.x=manifest.fieldLengthM-h.positionM.x;
        h.positionM.y=manifest.fieldWidthM-h.positionM.y;
        h.yawDeg+=180.0;
    }else{
        h.positionM.y=manifest.fieldWidthM-h.positionM.y;
        h.yawDeg=-h.yawDeg;
        h.rollDeg=-h.rollDeg;
    }
    while(h.yawDeg>180.0) h.yawDeg-=360.0;
    while(h.yawDeg<=-180.0) h.yawDeg+=360.0;
    h.name=MirroredName(h.name,mode);
    // Event names follow the alliance: blue_spawn mirrors
    // to red_spawn. No alliance token = shared, kept.
    if(mode==MirrorMode::RedBlue){
        SwapToken(h.spawnEvent,"RED","BLUE");
        SwapToken(h.addEvent,"RED","BLUE");
    }
    bool placed=false;
    if(replaceExisting)
        for(size_t j=0;j<manifest.pieceSpawners.size();++j)
            if(j!=i&&manifest.pieceSpawners[j].name==h.name){
                manifest.pieceSpawners[j]=h;
                placed=true; break; }
    if(!placed) manifest.pieceSpawners.push_back(h);
    SyncHistoryBaseline();
    return 1;
}
std::string FieldBuilderState::PieceSpawnerLabel(
        size_t i) const {
    if(i>=manifest.pieceSpawners.size()) return "";
    auto&h=manifest.pieceSpawners[i];
    return h.name.empty()
        ?"Spawner "+std::to_string(i+1):h.name;
}
std::string FieldBuilderState::RenamePieceSpawner(
        size_t i,const std::string& newName){
    if(i>=manifest.pieceSpawners.size()) return "";
    std::string name=newName;
    size_t b=name.find_first_not_of(" \t"),
           e=name.find_last_not_of(" \t");
    if(b==std::string::npos) return "";
    name=name.substr(b,e-b+1);
    if(name==manifest.pieceSpawners[i].name) return name;
    std::string base=name; int k=1;
    auto taken=[&](const std::string& n){
        for(size_t j=0;j<manifest.pieceSpawners.size();++j)
            if(j!=i&&manifest.pieceSpawners[j].name==n)
                return true;
        return false; };
    while(taken(name)) name=base+" ("+std::to_string(++k)+")";
    PushUndoSnapshot();
    manifest.pieceSpawners[i].name=name;
    SyncHistoryBaseline();
    return name;
}
int FieldBuilderState::AddStartZone(){
    PushUndoSnapshot();
    Field::StartZone z;
    z.name="Blue Start Zone"; int k=1;
    auto taken=[&](const std::string& n){
        for(auto&z2:manifest.startZones)
            if(z2.name==n) return true;
        return false; };
    while(taken(z.name))
        z.name="Blue Start Zone "+std::to_string(++k);
    z.centerM={0.5,manifest.fieldWidthM/2,0.05};
    z.sizeM={1.0,manifest.fieldWidthM,0.1};
    z.mustTouchEdge="MinX";
    manifest.startZones.push_back(z);
    SyncHistoryBaseline();
    return (int)manifest.startZones.size()-1;
}
int FieldBuilderState::MirrorStartZone(
        size_t i,MirrorMode mode,bool replaceExisting){
    if(i>=manifest.startZones.size()) return 0;
    PushUndoSnapshot();
    auto z=manifest.startZones[i];
    if(mode==MirrorMode::RedBlue){
        z.centerM.x=manifest.fieldLengthM-z.centerM.x;
        z.centerM.y=manifest.fieldWidthM-z.centerM.y;
        z.yawDeg+=180.0;
        z.alliance=FlipAlliance(z.alliance);
    }else{
        z.centerM.y=manifest.fieldWidthM-z.centerM.y;
        z.yawDeg=-z.yawDeg;
        if(z.mustTouchEdge=="MinY") z.mustTouchEdge="MaxY";
        else if(z.mustTouchEdge=="MaxY")
            z.mustTouchEdge="MinY";
    }
    while(z.yawDeg>180.0) z.yawDeg-=360.0;
    while(z.yawDeg<=-180.0) z.yawDeg+=360.0;
    z.name=MirroredName(z.name,mode);
    bool placed=false;
    if(replaceExisting)
        for(size_t j=0;j<manifest.startZones.size();++j)
            if(j!=i&&manifest.startZones[j].name==z.name){
                manifest.startZones[j]=z;
                placed=true; break; }
    if(!placed) manifest.startZones.push_back(z);
    SyncHistoryBaseline();
    return 1;
}
std::string FieldBuilderState::StartZoneLabel(size_t i) const {
    if(i>=manifest.startZones.size()) return "";
    auto&z=manifest.startZones[i];
    return z.name.empty()
        ?"Start Zone "+std::to_string(i+1):z.name;
}
std::string FieldBuilderState::RenameStartZone(
        size_t i,const std::string& newName){
    if(i>=manifest.startZones.size()) return "";
    std::string name=newName;
    size_t b=name.find_first_not_of(" \t"),
           e=name.find_last_not_of(" \t");
    if(b==std::string::npos) return "";
    name=name.substr(b,e-b+1);
    if(name==manifest.startZones[i].name) return name;
    std::string base=name; int k=1;
    auto taken=[&](const std::string& n){
        for(size_t j=0;j<manifest.startZones.size();++j)
            if(j!=i&&manifest.startZones[j].name==n)
                return true;
        return false; };
    while(taken(name)) name=base+" ("+std::to_string(++k)+")";
    PushUndoSnapshot();
    manifest.startZones[i].name=name;
    SyncHistoryBaseline();
    return name;
}
std::string FieldBuilderState::GridLabel(size_t i) const {
    if(i>=manifest.spawnGrids.size()) return "";
    auto&g=manifest.spawnGrids[i];
    return g.name.empty()?"Grid "+std::to_string(i+1):g.name;
}
std::string FieldBuilderState::RenameGrid(size_t i,const std::string& newName){
    if(i>=manifest.spawnGrids.size()) return "";
    std::string name=newName;
    size_t b=name.find_first_not_of(" \t"), e=name.find_last_not_of(" \t");
    if(b==std::string::npos) return "";
    name=name.substr(b,e-b+1);
    if(name==manifest.spawnGrids[i].name) return name;
    std::string base=name; int k=1;
    auto taken=[&](const std::string& n){
        for(size_t j=0;j<manifest.spawnGrids.size();++j)
            if(j!=i&&manifest.spawnGrids[j].name==n) return true;
        return false; };
    while(taken(name)) name=base+" ("+std::to_string(++k)+")";
    PushUndoSnapshot();
    manifest.spawnGrids[i].name=name;
    SyncHistoryBaseline();
    return name;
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
bool FieldBuilderState::DeleteStation(
        const std::string& key){
    auto it=manifest.allianceStations.find(key);
    if(it==manifest.allianceStations.end()) return false;
    PushUndoSnapshot();
    manifest.allianceStations.erase(it);
    SyncHistoryBaseline();
    return true;
}
bool FieldBuilderState::AddStation(const std::string& key){
    if(key.empty()||
       manifest.allianceStations.count(key)) return false;
    PushUndoSnapshot();
    Field::AllianceStationPose pose;
    bool red=key.rfind("Red",0)==0;
    pose.xM=red?manifest.fieldLengthM-0.5:0.5;
    pose.yM=manifest.fieldWidthM/2;
    pose.headingDeg=red?180:0;
    pose.camXM=red?manifest.fieldLengthM+1.0:-1.0;
    pose.camYM=pose.yM; pose.camZM=1.5;
    pose.camHeadingDeg=pose.headingDeg;
    manifest.allianceStations[key]=pose;
    SyncHistoryBaseline();
    return true;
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
