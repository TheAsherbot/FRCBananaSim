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
// Legacy scrambled pack: imported before the coordinate-frame fix,
// so collider axes are a permutation of (length,width,height) -
// e.g. height in x, carpet length in y, width in z (3.06 x 22.55 m
// "field"), usually including a root-assembly collider whose box
// covers the whole field (the giant slab in the preview). The
// renderer is fine; the collider data is in the wrong frame.
bool IsLegacyScrambledPack(const FieldManifest& m);
// One-click repair, in place: permute collider axes back to NWU
// (longest extent = length, middle = width, shortest = height, so
// it also works after the user rotated the scrambled pack), drop
// the root-assembly / visual-only colliders, recompute field size
// from perimeter inner faces, and reseed zones/spawns/stations
// (seeded in scrambled dimensions; piece types/timing are kept).
// Returns false (no change) if the pack does not look legacy.
bool RepairLegacyScrambledPack(FieldManifest& m, std::string& note);
bool ImportFusionFieldExportToPack(const std::filesystem::path& input,
                                   const std::filesystem::path& fieldsRoot,
                                   std::filesystem::path& packDirOut,
                                   FieldManifest& out, FieldImportReport& report,
                                   std::string& error);
}
