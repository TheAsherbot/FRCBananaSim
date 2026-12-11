#pragma once
#include "Field/FieldSchema.h"
#include <filesystem>
#include <string>
#include <vector>
namespace FRCBananaSim::Field {
// Automatic field setup from a Fusion 360 field export.
// Input: a folder (or file) containing field_import.json written by the
// FusionAddin "Field" export mode, or a manifest.json-style export.
// Output: a ready FieldManifest. Colliders, AprilTags and field size are
// derived automatically; scoring zones, pieces, timing and stations are
// seeded with editable defaults (the part automation cannot know).
struct FieldImportReport {
    int occurrencesSeen = 0, collidersCreated = 0, skippedVisual = 0;
    int aprilTagsFound = 0;
    bool visualGlbFound = false;
    std::vector<std::string> notes;
};
bool ImportFusionFieldExport(const std::filesystem::path& input,
                             FieldManifest& out, FieldImportReport& report,
                             std::string& error);
// Import + create pack folder under fieldsRoot/<SeasonName>, copy
// visual.glb / apriltags.json when present, write field.json.
bool ImportFusionFieldExportToPack(const std::filesystem::path& input,
                                   const std::filesystem::path& fieldsRoot,
                                   std::filesystem::path& packDirOut,
                                   FieldManifest& out, FieldImportReport& report,
                                   std::string& error);
}
