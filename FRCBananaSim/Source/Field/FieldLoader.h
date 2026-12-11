
#pragma once
#include "Field/FieldSchema.h"
#include <filesystem>
#include <optional>
#include <string>
#include <vector>
namespace FRCBananaSim::Field {
// Season pack discovery: --field / BANANASIM_FIELD / banana_sim.cfg field= /
// single pack under Resources/Fields. Returns pack dir containing field.json.
std::optional<std::filesystem::path> DiscoverFieldPack(
    const std::string& explicitArg, const std::filesystem::path& resourcesDir);
std::vector<std::string> ListFieldPacks(const std::filesystem::path& resourcesDir);
struct AprilTag { int id=0; glm::dvec3 pos{0,0,0}; double yawDeg=0; };
// Official WPILib AprilTagFieldLayout JSON: tags[] {ID, pose{translation,
// rotation{quaternion{W,X,Y,Z}}}} plus field{length,width} in meters,
// Blue-origin NWU. yawDeg is derived from the quaternion.
struct AprilTagLayout { std::vector<AprilTag> tags; double fieldLengthM=0, fieldWidthM=0; };
bool LoadAprilTagLayout(const std::filesystem::path& path, AprilTagLayout& out, std::string& error);
// Same, from JSON text (e.g. extracted from a WPILib library archive).
// sourceName is only used in error messages.
bool ParseAprilTagLayoutJson(const std::string& text, const std::string& sourceName,
                             AprilTagLayout& out, std::string& error);
bool LoadAprilTags(const std::filesystem::path& path, std::vector<AprilTag>& out, std::string& error);
}
