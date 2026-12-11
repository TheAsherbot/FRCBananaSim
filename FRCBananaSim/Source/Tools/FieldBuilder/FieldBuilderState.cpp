
#include "Tools/FieldBuilder/FieldBuilderState.h"
#include <algorithm>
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
    auto errs=Validate(); if(!errs.empty()){ lastError=errs[0]; return false; }
    std::error_code ec; std::filesystem::create_directories(packDir,ec);
    std::ofstream f(packDir/"field.json"); if(!f){ lastError="cannot write field.json"; return false; }
    f<<Field::SerializeFieldManifest(manifest); return true;
}
std::vector<std::string> FieldBuilderState::Validate() const {
    std::vector<std::string> out; std::string e;
    if(!Field::ValidateFieldManifest(manifest,e)) out.push_back(e);
    for(size_t i=0;i<manifest.scoringZones.size();++i)
        for(size_t j=i+1;j<manifest.scoringZones.size();++j){
            auto&a=manifest.scoringZones[i]; auto&b=manifest.scoringZones[j];
            if(a.id==b.id) out.push_back("duplicate zone id "+a.id);
        }
    return out;
}
static std::string FlipAlliance(const std::string& a){
    return a=="Blue"?"Red":a=="Red"?"Blue":a; }
void FieldBuilderState::MirrorColliderX(size_t i){
    if(i>=manifest.colliders.size()) return; auto c=manifest.colliders[i];
    c.centerM.x=manifest.fieldLengthM-c.centerM.x; c.yawDeg=-c.yawDeg; c.name+="_mirrored";
    manifest.colliders.push_back(c);
}
void FieldBuilderState::MirrorColliderXY(size_t i){
    if(i>=manifest.colliders.size()) return; auto c=manifest.colliders[i];
    c.centerM.x=manifest.fieldLengthM-c.centerM.x;
    c.centerM.y=manifest.fieldWidthM-c.centerM.y; c.name+="_mirroredXY";
    manifest.colliders.push_back(c);
}
void FieldBuilderState::MirrorZoneX(size_t i){
    if(i>=manifest.scoringZones.size()) return; auto z=manifest.scoringZones[i];
    z.centerM.x=manifest.fieldLengthM-z.centerM.x;
    z.exitPositionM.x=manifest.fieldLengthM-z.exitPositionM.x;
    z.exitVelocityMps.x=-z.exitVelocityMps.x;
    z.alliance=FlipAlliance(z.alliance); z.id+="_mirrored";
    manifest.scoringZones.push_back(z);
}
void FieldBuilderState::AddSpawnGrid(const std::string& typeId,glm::dvec3 o,int nx,int ny,double sp){
    GenerateSpawnGrid(typeId,o,nx,ny,sp,sp,false);
}
int FieldBuilderState::SpawnCountForType(const std::string& typeId) const {
    int n=0; for(auto&s:manifest.pieceSpawns) if(s.typeId==typeId) ++n; return n;
}
int FieldBuilderState::GenerateSpawnGrid(const std::string& typeId,glm::dvec3 start,
        int countX,int countY,double spacingXM,double spacingYM,bool clearExisting){
    if(clearExisting){
        auto& v=manifest.pieceSpawns;
        v.erase(std::remove_if(v.begin(),v.end(),
            [&](const Field::PieceSpawn& s){ return s.typeId==typeId; }),v.end());
    }
    int added=0;
    for(int x=0;x<countX;++x) for(int y=0;y<countY;++y){
        manifest.pieceSpawns.push_back({typeId,
            {start.x+x*spacingXM,start.y+y*spacingYM,start.z}});
        ++added;
    }
    for(auto&t:manifest.pieceTypes) if(t.id==typeId) t.count=SpawnCountForType(typeId);
    return added;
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
            ReloadAprilTags(); }
    else { manifest=Field::FieldManifest{}; aprilTags.clear(); lastImport={}; }
    return ok;
}
}
