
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
            out.push_back({e.path().filename().string(),e.path()});
    }
    std::sort(out.begin(),out.end(),
              [](const FieldPackEntry&a,const FieldPackEntry&b){ return a.name<b.name; });
    return out;
}
std::filesystem::path FindFieldsRoot(){
    for(auto cand:{"FRCBananaSim/Resources/Fields","../FRCBananaSim/Resources/Fields",
                   "../../FRCBananaSim/Resources/Fields","Resources/Fields"}){
        std::error_code ec;
        if(std::filesystem::exists(cand,ec)) return cand;
    }
    return "FRCBananaSim/Resources/Fields";
}
bool FieldBuilderState::LoadPack(const std::filesystem::path& dir){
    packDir=dir; return Field::LoadFieldManifest((dir/"field.json").string(),manifest,lastError);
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
    for(int x=0;x<nx;++x) for(int y=0;y<ny;++y)
        manifest.pieceSpawns.push_back({typeId,{o.x+x*sp,o.y+y*sp,o.z}});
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
    aprilTagStatus="Imported "+wpilibLayouts[i].displayName+" ("+
        std::to_string(layout.tags.size())+" tags) into "+packDir.string();
    return true;
}
bool FieldBuilderState::ImportFusionExport(const std::filesystem::path& input,
                                           const std::filesystem::path& fieldsRoot){
    return Field::ImportFusionFieldExportToPack(input,fieldsRoot,packDir,manifest,lastImport,lastError);
}
}
