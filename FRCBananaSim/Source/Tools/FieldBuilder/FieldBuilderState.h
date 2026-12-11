
#pragma once
#include "Field/FieldSchema.h"
#include "Field/FieldImport.h"
#include "Field/FieldLoader.h"
#include "Field/WpilibAprilTagImport.h"
#include <filesystem>
#include <string>
#include <vector>
namespace FRCBananaSim::Tools::FieldBuilder {
// One selectable entry in the dropdown: either a field pack (folder
// with field.json) or a Fusion export not yet imported (folder with
// field_import.json, shown as "<name> (import)"; selecting it runs
// the import automatically). A folder with both counts as a pack.
struct FieldPackEntry {
    std::string name;
    std::filesystem::path dir;
    bool isImport=false;
    std::string Label() const { return isImport?name+" (import)":name; }
};
// All packs and un-imported Fusion exports under a Fields root,
// sorted by name. Missing root yields an empty list.
std::vector<FieldPackEntry> DiscoverFieldPacks(const std::filesystem::path& fieldsRoot);
// Locate Resources/Fields relative to the working directory (repo root
// or build folder). Returns the first candidate that exists, else the
// repo-root candidate.
std::filesystem::path FindFieldsRoot();

// Headless-testable editor state (no GLFW/OpenGL).
struct FieldBuilderState {
    Field::FieldManifest manifest;
    std::vector<Field::AprilTag> aprilTags; // loaded from pack, for preview
    std::filesystem::path packDir;
    std::string lastError;
    bool LoadPack(const std::filesystem::path& dir);
    void ReloadAprilTags(); // packDir/apriltags.json if present
    Field::FieldImportReport lastImport;
    // One-click automatic setup from a Fusion field export folder/file.
    bool ImportFusionExport(const std::filesystem::path& input,
                            const std::filesystem::path& fieldsRoot);
    bool SavePack();
    // AprilTags, automatic any season: scan the WPILib install for the
    // official layouts inside its library archives, then import the pick
    // into the current pack as apriltags.json.
    std::vector<Field::WpilibLayoutCandidate> wpilibLayouts;
    std::string aprilTagStatus;
    void ScanWpilibAprilTags();
    bool ImportWpilibAprilTags(size_t candidateIndex);
    std::vector<std::string> Validate() const;
    void MirrorColliderX(size_t i);   // Blue<->Red across field length
    void MirrorColliderXY(size_t i);
    void MirrorZoneX(size_t i);
    void AddSpawnGrid(const std::string& typeId, glm::dvec3 origin, int nx, int ny, double spacingM);
    // Grid spawner: start point + per-axis spacing/count. Optionally
    // clears existing spawns of this type first. Returns spawns added;
    // also syncs the piece type's intended count.
    int GenerateSpawnGrid(const std::string& typeId, glm::dvec3 start,
                          int countX, int countY, double spacingXM, double spacingYM,
                          bool clearExistingOfType);
    int SpawnCountForType(const std::string& typeId) const;
};
}
