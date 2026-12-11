
#pragma once
#include "Field/FieldSchema.h"
#include "Field/FieldImport.h"
#include "Field/WpilibAprilTagImport.h"
#include <filesystem>
#include <string>
#include <vector>
namespace FRCBananaSim::Tools::FieldBuilder {
// Headless-testable editor state (no GLFW/OpenGL).
struct FieldBuilderState {
    Field::FieldManifest manifest;
    std::filesystem::path packDir;
    std::string lastError;
    bool LoadPack(const std::filesystem::path& dir);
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
};
}
