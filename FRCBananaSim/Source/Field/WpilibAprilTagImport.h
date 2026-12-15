#pragma once
#include "Field/FieldLoader.h"
#include <filesystem>
#include <string>
#include <vector>
namespace FRCBananaSim::Field {
// Season-agnostic AprilTag import: WPILib ships every season's official
// field layout JSON inside its fields/apriltag library archives (jar/zip)
// under the WPILib install's maven tree. No season or game names are
// hardcoded here; layouts are recognized by archive/entry shape and by
// actually parsing as a tag layout.
struct WpilibLayoutCandidate {
    std::filesystem::path archive; // jar/zip inside the WPILib install
    std::string entry;             // layout JSON path inside the archive
    std::string displayName;       // entry file name, e.g. <year>-<game>-welded.json
    int tagCount=0;
    double fieldLengthM=0, fieldWidthM=0;
};
// Install roots to scan: BANANASIM_WPILIB_ROOT if set, plus the standard
// Windows (C:\Users\Public\wpilib) and per-user (~/wpilib) locations.
// Each root holds <year>\maven\... trees.
std::vector<std::filesystem::path> DefaultWpilibRoots();
// Find every valid official layout in fields/apriltag archives under the
// given roots. Entries that do not parse as a tag layout are skipped.
std::vector<WpilibLayoutCandidate> ScanWpilibAprilTagLayouts(
    const std::vector<std::filesystem::path>& roots);
// Extract the chosen layout, verify/convert it through LoadAprilTagLayout
// semantics, and write it as <packDir>/apriltags.json (official bytes kept
// as-is; the loader reads both WPILib shapes, so no tag data is lost).
bool ImportWpilibAprilTagLayout(const WpilibLayoutCandidate& candidate,
                                const std::filesystem::path& packDir,
                                AprilTagLayout& out, std::string& error);
}
