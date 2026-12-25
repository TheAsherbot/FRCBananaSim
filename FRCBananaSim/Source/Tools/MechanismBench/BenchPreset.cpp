/**
 * @file BenchPreset.cpp
 * @brief Built-in game-piece presets, field-pack PieceType importer, and JSON preset persistence.
 */

#include "Tools/MechanismBench/BenchPreset.h"

#include "Field/FieldSchema.h"
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

namespace FRCBananaSim::Tools::MechanismBench
{
    namespace
    {
        nlohmann::json Vec3ToJson(const glm::vec3& v)
        {
            return nlohmann::json::array({ v.x, v.y, v.z });
        }

        glm::vec3 JsonToVec3(const nlohmann::json& j, const glm::vec3& def)
        {
            if (j.is_array() && j.size() >= 3)
            {
                return { j[0].get<float>(), j[1].get<float>(), j[2].get<float>() };
            }
            return def;
        }

        nlohmann::json PieceToJson(const GamePieceConfig& p)
        {
            nlohmann::json subs = nlohmann::json::array();
            for (const auto& s : p.subShapes)
            {
                subs.push_back({
                    {"shape", s.shape},
                    {"offsetM", {s.offsetM.x, s.offsetM.y, s.offsetM.z}},
                    {"sizeM", {s.sizeM.x, s.sizeM.y, s.sizeM.z}},
                    {"radiusM", s.radiusM},
                    {"topRadiusM", s.topRadiusM},
                    {"yawDeg", s.yawDeg}
                });
            }
            return {
                {"id", p.id},
                {"name", p.name},
                {"shape", p.shape},
                {"sizeNwuM", Vec3ToJson(p.sizeNwuM)},
                {"innerRadiusM", p.innerRadiusM},
                {"massKg", p.massKg},
                {"friction", p.friction},
                {"restitution", p.restitution},
                {"complianceK", p.complianceK},
                {"colorRgb", Vec3ToJson(p.colorRgb)},
                {"dragCoefficientCd", p.dragCoefficientCd},
                {"liftSlopeClAlpha", p.liftSlopeClAlpha},
                {"subShapes", subs}
            };
        }

        GamePieceConfig PieceFromJson(const nlohmann::json& j)
        {
            GamePieceConfig p;
            p.id = j.value("id", "custom");
            p.name = j.value("name", "Custom Piece");
            p.shape = j.value("shape", "Sphere");
            p.sizeNwuM = JsonToVec3(j.value("sizeNwuM", nlohmann::json()), p.sizeNwuM);
            p.innerRadiusM = (p.shape == "Torus") ? j.value("innerRadiusM", 0.127f) : 0.0f;
            p.massKg = j.value("massKg", p.massKg);
            p.friction = j.value("friction", p.friction);
            p.restitution = j.value("restitution", p.restitution);
            p.complianceK = j.value("complianceK", p.complianceK);
            p.colorRgb = JsonToVec3(j.value("colorRgb", nlohmann::json()), p.colorRgb);
            p.dragCoefficientCd = j.value("dragCoefficientCd", p.dragCoefficientCd);
            p.liftSlopeClAlpha = j.value("liftSlopeClAlpha", p.liftSlopeClAlpha);
            if (j.contains("subShapes") && j["subShapes"].is_array())
            {
                for (const auto& sj : j["subShapes"])
                {
                    Field::PieceSubShape sub;
                    sub.shape = sj.value("shape", "Box");
                    if (sj.contains("offsetM") && sj["offsetM"].is_array() && sj["offsetM"].size() >= 3)
                        sub.offsetM = { sj["offsetM"][0].get<double>(), sj["offsetM"][1].get<double>(), sj["offsetM"][2].get<double>() };
                    if (sj.contains("sizeM") && sj["sizeM"].is_array() && sj["sizeM"].size() >= 3)
                        sub.sizeM = { sj["sizeM"][0].get<double>(), sj["sizeM"][1].get<double>(), sj["sizeM"][2].get<double>() };
                    sub.radiusM = sj.value("radiusM", 0.05);
                    sub.topRadiusM = sj.value("topRadiusM", 0.02);
                    sub.yawDeg = sj.value("yawDeg", 0.0);
                    p.subShapes.push_back(sub);
                }
            }
            return p;
        }
    }

    Session::BallParams GamePieceConfig::ToBallParams(
        float gravityFactor,
        bool aerodynamicsEnabled,
        const glm::quat& rot,
        const glm::vec3& angularVel) const
    {
        Session::BallParams params;
        params.name = name;
        params.shape = (shape == "Compound" && !subShapes.empty()) ? "Box" : shape;
        params.sizeM = glm::max(sizeNwuM, glm::vec3(0.01f));
        params.diameterM = std::max({ params.sizeM.x, params.sizeM.y, params.sizeM.z });
        params.innerRadiusM = (shape == "Torus") ? static_cast<double>(innerRadiusM) : 0.0;
        params.massKg = std::max(0.01f, massKg);
        params.friction = std::clamp(friction, 0.0f, 2.0f);
        params.restitution = std::clamp(restitution, 0.0f, 1.0f);
        params.complianceK = static_cast<double>(std::max(100.0f, complianceK));
        params.colorRgb = colorRgb;
        params.gravityFactor = gravityFactor;
        params.aerodynamicsEnabled = aerodynamicsEnabled;
        params.initialRotation = rot;
        params.initialAngularVelocity = angularVel;
        params.dragCoefficientCd = dragCoefficientCd;
        params.liftSlopeClAlpha = liftSlopeClAlpha;
        params.subShapes = subShapes;
        return params;
    }

    GamePieceConfig GamePieceConfig::FromFieldPieceType(const Field::PieceType& pt)
    {
        GamePieceConfig cfg;
        cfg.id = pt.id.empty() ? pt.name : pt.id;
        cfg.name = pt.name.empty() ? pt.id : pt.name;
        cfg.shape = !pt.subShapes.empty() ? "Compound" : (pt.shape.empty() ? "Sphere" : pt.shape);
        cfg.sizeNwuM = glm::vec3(pt.EffectiveSizeM());
        cfg.innerRadiusM = (cfg.shape == "Torus")
            ? (0.34f * std::max(cfg.sizeNwuM.x, cfg.sizeNwuM.y))
            : 0.0f;
        cfg.massKg = static_cast<float>(pt.massKg > 0.0 ? pt.massKg : 0.22);
        cfg.friction = static_cast<float>(pt.friction);
        cfg.restitution = static_cast<float>(pt.restitution);
        cfg.complianceK = static_cast<float>(pt.complianceK > 0.0 ? pt.complianceK : 45000.0);
        cfg.colorRgb = glm::vec3(pt.colorRgb);
        cfg.subShapes = pt.subShapes;
        return cfg;
    }

    glm::vec3 SpawnerConfig::ComputeLaunchVelocity() const
    {
        if (!usePolarVelocity)
        {
            return velocityEngine;
        }
        const float az = glm::radians(azimuthDeg);
        const float el = glm::radians(elevationDeg);
        const float ce = std::cos(el);
        return speedMps * glm::vec3(ce * std::sin(az), std::sin(el), ce * std::cos(az));
    }

    glm::quat SpawnerConfig::ComputeLaunchRotation() const
    {
        const glm::quat qYaw = glm::angleAxis(glm::radians(orientationDeg.x), glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::quat qPitch = glm::angleAxis(glm::radians(orientationDeg.y), glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::quat qRoll = glm::angleAxis(glm::radians(orientationDeg.z), glm::vec3(0.0f, 0.0f, 1.0f));
        return qYaw * qPitch * qRoll;
    }

    glm::vec3 SpawnerConfig::ComputeLaunchAngularVelocity() const
    {
        if (std::abs(spinRpm) < 1e-4f) return glm::vec3(0.0f);
        glm::vec3 axis = spinAxisLocal;
        const float len = glm::length(axis);
        if (len < 1e-6f) axis = glm::vec3(1.0f, 0.0f, 0.0f);
        else axis /= len;
        const float radPerSec = spinRpm * (6.28318530718f / 60.0f);
        return ComputeLaunchRotation() * (axis * radPerSec);
    }

    std::vector<GamePieceConfig> BuiltInGamePiecePresets()
    {
        std::vector<GamePieceConfig> out;

        // 1. 6" Foam Ball (2026 Fuel / Cargo)
        {
            GamePieceConfig p;
            p.id = "ball_6in";
            p.name = "6\" Foam Ball (2026)";
            p.shape = "Sphere";
            p.sizeNwuM = glm::vec3(0.1524f);
            p.massKg = 0.250f;
            p.friction = 0.75f;
            p.restitution = 0.35f;
            p.complianceK = 45000.0f;
            p.colorRgb = { 1.00f, 0.55f, 0.05f };
            p.dragCoefficientCd = 0.47;
            p.liftSlopeClAlpha = 0.12;
            out.push_back(p);
        }

        // 2. 2024 Note (14" OD x 10" ID x 2" thick foam ring)
        {
            GamePieceConfig p;
            p.id = "note_2024";
            p.name = "2024 Note (Foam Ring)";
            p.shape = "Torus";
            p.sizeNwuM = { 0.3556f, 0.3556f, 0.0508f };
            p.innerRadiusM = 0.1270f;
            p.massKg = 0.235f;
            p.friction = 0.68f;
            p.restitution = 0.25f;
            p.complianceK = 25000.0f;
            p.colorRgb = { 1.00f, 0.38f, 0.00f };
            p.dragCoefficientCd = 0.45;
            p.liftSlopeClAlpha = 1.20;
            out.push_back(p);
        }

        // 3. 2025 Coral (4.5" OD x 11.875" PVC Pipe)
        {
            GamePieceConfig p;
            p.id = "coral_2025";
            p.name = "2025 Coral (PVC Pipe)";
            p.shape = "Cylinder";
            p.sizeNwuM = { 0.1143f, 0.1143f, 0.3016f };
            p.massKg = 0.650f;
            p.friction = 0.45f;
            p.restitution = 0.20f;
            p.complianceK = 95000.0f;
            p.colorRgb = { 0.94f, 0.94f, 0.96f };
            p.dragCoefficientCd = 0.82;
            p.liftSlopeClAlpha = 0.05;
            out.push_back(p);
        }

        // 4. 2025 Algae (16.25" Playground Ball)
        {
            GamePieceConfig p;
            p.id = "algae_2025";
            p.name = "2025 Algae (16.25\" Ball)";
            p.shape = "Sphere";
            p.sizeNwuM = glm::vec3(0.41275f);
            p.massKg = 0.680f;
            p.friction = 0.80f;
            p.restitution = 0.60f;
            p.complianceK = 18000.0f;
            p.colorRgb = { 0.12f, 0.78f, 0.62f };
            p.dragCoefficientCd = 0.47;
            p.liftSlopeClAlpha = 0.15;
            out.push_back(p);
        }

        // 5. 2023 Cube (9.5" Foam Cube)
        {
            GamePieceConfig p;
            p.id = "cube_2023";
            p.name = "2023 Cube (9.5\" Foam)";
            p.shape = "Box";
            p.sizeNwuM = glm::vec3(0.2413f);
            p.massKg = 0.070f;
            p.friction = 0.70f;
            p.restitution = 0.30f;
            p.complianceK = 14000.0f;
            p.colorRgb = { 0.48f, 0.18f, 0.78f };
            p.dragCoefficientCd = 1.05;
            p.liftSlopeClAlpha = 0.0;
            out.push_back(p);
        }

        // 6. 2023 Cone (8.375" base x 12.8125" tall)
        {
            GamePieceConfig p;
            p.id = "cone_2023";
            p.name = "2023 Cone";
            p.shape = "Cone";
            p.sizeNwuM = { 0.2127f, 0.2127f, 0.3254f };
            p.massKg = 0.640f;
            p.friction = 0.65f;
            p.restitution = 0.20f;
            p.complianceK = 35000.0f;
            p.colorRgb = { 1.00f, 0.82f, 0.05f };
            p.dragCoefficientCd = 0.65;
            p.liftSlopeClAlpha = 0.0;
            out.push_back(p);
        }

        // 7. 7" Cargo / High-Bounce Ball
        {
            GamePieceConfig p;
            p.id = "cargo_7in";
            p.name = "7\" Ball (Generic)";
            p.shape = "Sphere";
            p.sizeNwuM = glm::vec3(0.1778f);
            p.massKg = 0.280f;
            p.friction = 0.80f;
            p.restitution = 0.45f;
            p.complianceK = 40000.0f;
            p.colorRgb = { 0.90f, 0.22f, 0.22f };
            out.push_back(p);
        }

        return out;
    }

    std::vector<DiscoveredFieldPack> DiscoverFieldPackPieces()
    {
        namespace fs = std::filesystem;
        std::vector<DiscoveredFieldPack> packs;

        const fs::path resDir = Session::Detail::FindResourcesDir();
        if (resDir.empty()) return packs;
        const fs::path fieldsDir = resDir / "Fields";
        std::error_code ec;
        if (!fs::is_directory(fieldsDir, ec)) return packs;

        for (const auto& entry : fs::directory_iterator(fieldsDir, ec))
        {
            if (!entry.is_directory()) continue;
            const fs::path fieldJson = entry.path() / "field.json";
            if (!fs::is_regular_file(fieldJson, ec)) continue;

            DiscoveredFieldPack pack;
            pack.displayName = entry.path().filename().string();
            pack.fieldJsonPath = fieldJson.string();
            std::string err;
            if (LoadFieldPackPiecesFromFile(pack.fieldJsonPath, pack.pieces, err) && !pack.pieces.empty())
            {
                packs.push_back(std::move(pack));
            }
        }
        return packs;
    }

    std::vector<DiscoveredFieldPack> DiscoverFieldPacks()
    {
        namespace fs = std::filesystem;
        std::vector<DiscoveredFieldPack> packs;
        const fs::path resDir = Session::Detail::FindResourcesDir();
        if (resDir.empty()) return packs;
        const fs::path fieldsDir = resDir / "Fields";
        std::error_code ec;
        if (!fs::is_directory(fieldsDir, ec)) return packs;
        for (const auto& entry : fs::directory_iterator(fieldsDir, ec))
        {
            if (!entry.is_directory()) continue;
            const fs::path fieldJson = entry.path() / "field.json";
            if (!fs::is_regular_file(fieldJson, ec)) continue;
            DiscoveredFieldPack pack;
            pack.displayName = entry.path().filename().string();
            pack.fieldJsonPath = fieldJson.string();
            std::string err;
            LoadFieldPackPiecesFromFile(pack.fieldJsonPath, pack.pieces, err);
            packs.push_back(std::move(pack));
        }
        std::sort(packs.begin(), packs.end(),
            [](const DiscoveredFieldPack& a, const DiscoveredFieldPack& b) {
                return a.displayName < b.displayName;
            });
        return packs;
    }

    bool LoadFieldPackPiecesFromFile(const std::string& fieldJsonPath, std::vector<GamePieceConfig>& outPieces, std::string& outError)
    {
        outPieces.clear();
        Field::FieldManifest manifest;
        if (!Field::LoadFieldManifest(fieldJsonPath, manifest, outError))
        {
            return false;
        }
        for (const auto& pt : manifest.pieceTypes)
        {
            outPieces.push_back(GamePieceConfig::FromFieldPieceType(pt));
        }
        if (outPieces.empty())
        {
            outError = "Field pack contains no pieceTypes.";
            return false;
        }
        return true;
    }

    bool SaveBenchPreset(const std::string& filePath, const BenchPreset& preset, std::string& outError)
    {
        try
        {
            nlohmann::json j;
            j["schemaVersion"] = "1.0.0";
            j["robotFolder"] = preset.robotFolder;
            j["manifestPath"] = preset.manifestPath;
            j["sidecarPath"] = preset.sidecarPath;
            j["materialsPath"] = preset.materialsPath;
            j["isolation"] = {
                {"selectedMechanisms", preset.isolation.selectedMechanisms},
                {"includeCoupledAndChildMechanisms", preset.isolation.includeCoupledAndChildMechanisms},
                {"includeRootLinkColliders", preset.isolation.includeRootLinkColliders},
                {"includeBumpers", preset.isolation.includeBumpers},
                {"includeRootImu", preset.isolation.includeRootImu},
                {"extraIncludedLinks", preset.isolation.extraIncludedLinks},
                {"enabledNets", preset.isolation.enabledNets}
            };
            j["mountOffsetEngine"] = Vec3ToJson(preset.mountOffsetEngine);
            j["mountTiltDeg"] = Vec3ToJson(preset.mountTiltDeg);
            j["pinBaseRigidly"] = preset.pinBaseRigidly;
            j["carpetFloorEnabled"] = preset.carpetFloorEnabled;
            j["field"] = {
                {"enabled", preset.fieldEnabled},
                {"fieldJsonPath", preset.fieldJsonPath}
            };
            j["activeSpawnerIdx"] = preset.activeSpawnerIdx;

            nlohmann::json spArr = nlohmann::json::array();
            for (const auto& sp : preset.spawners)
            {
                spArr.push_back({
                    {"name", sp.name},
                    {"positionEngine", Vec3ToJson(sp.positionEngine)},
                    {"orientationDeg", Vec3ToJson(sp.orientationDeg)},
                    {"usePolarVelocity", sp.usePolarVelocity},
                    {"speedMps", sp.speedMps},
                    {"azimuthDeg", sp.azimuthDeg},
                    {"elevationDeg", sp.elevationDeg},
                    {"velocityEngine", Vec3ToJson(sp.velocityEngine)},
                    {"spinRpm", sp.spinRpm},
                    {"spinAxisLocal", Vec3ToJson(sp.spinAxisLocal)},
                    {"applyGravity", sp.applyGravity},
                    {"gravityScale", sp.gravityScale},
                    {"aerodynamicsEnabled", sp.aerodynamicsEnabled},
                    {"burstCount", sp.burstCount},
                    {"burstIntervalS", sp.burstIntervalS},
                    {"autoFeed", sp.autoFeed},
                    {"piece", PieceToJson(sp.piece)}
                });
            }
            j["spawners"] = spArr;

            nlohmann::json cpArr = nlohmann::json::array();
            for (const auto& cp : preset.customPieces)
            {
                cpArr.push_back(PieceToJson(cp));
            }
            j["customPieces"] = cpArr;

            std::ofstream out(filePath);
            if (!out)
            {
                outError = "Cannot open file for writing: " + filePath;
                return false;
            }
            out << j.dump(2);
            return true;
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return false;
        }
    }

    bool LoadBenchPreset(const std::string& filePath, BenchPreset& outPreset, std::string& outError)
    {
        try
        {
            std::ifstream in(filePath);
            if (!in)
            {
                outError = "Cannot open preset file: " + filePath;
                return false;
            }
            nlohmann::json j;
            in >> j;

            outPreset = BenchPreset{};
            outPreset.robotFolder = j.value("robotFolder", "");
            outPreset.manifestPath = j.value("manifestPath", "");
            outPreset.sidecarPath = j.value("sidecarPath", "");
            outPreset.materialsPath = j.value("materialsPath", "");

            if (j.contains("isolation") && j["isolation"].is_object())
            {
                const auto& iso = j["isolation"];
                if (iso.contains("selectedMechanisms"))
                    outPreset.isolation.selectedMechanisms = iso["selectedMechanisms"].get<std::vector<std::string>>();
                outPreset.isolation.includeCoupledAndChildMechanisms = iso.value("includeCoupledAndChildMechanisms", true);
                outPreset.isolation.includeRootLinkColliders = iso.value("includeRootLinkColliders", false);
                outPreset.isolation.includeBumpers = iso.value("includeBumpers", false);
                outPreset.isolation.includeRootImu = iso.value("includeRootImu", true);
                if (iso.contains("extraIncludedLinks"))
                    outPreset.isolation.extraIncludedLinks = iso["extraIncludedLinks"].get<std::vector<std::string>>();
                if (iso.contains("enabledNets"))
                    outPreset.isolation.enabledNets = iso["enabledNets"].get<std::vector<std::string>>();
            }

            outPreset.mountOffsetEngine = JsonToVec3(j.value("mountOffsetEngine", nlohmann::json()), { 0, 0, 0 });
            outPreset.mountTiltDeg = JsonToVec3(j.value("mountTiltDeg", nlohmann::json()), { 0, 0, 0 });
            outPreset.pinBaseRigidly = j.value("pinBaseRigidly", true);
            outPreset.carpetFloorEnabled = j.value("carpetFloorEnabled", true);
            // Field reference (absent in old presets -> no field, as before).
            if (j.contains("field") && j["field"].is_object())
            {
                outPreset.fieldEnabled = j["field"].value("enabled", false);
                outPreset.fieldJsonPath = j["field"].value("fieldJsonPath", "");
            }
            else
            {
                outPreset.fieldEnabled = j.value("fieldEnabled", false);
                outPreset.fieldJsonPath = j.value("fieldJsonPath", "");
            }
            outPreset.activeSpawnerIdx = j.value("activeSpawnerIdx", 0);

            if (j.contains("spawners") && j["spawners"].is_array())
            {
                for (const auto& sj : j["spawners"])
                {
                    SpawnerConfig sp;
                    sp.name = sj.value("name", "Spawner");
                    sp.positionEngine = JsonToVec3(sj.value("positionEngine", nlohmann::json()), sp.positionEngine);
                    sp.orientationDeg = JsonToVec3(sj.value("orientationDeg", nlohmann::json()), sp.orientationDeg);
                    sp.usePolarVelocity = sj.value("usePolarVelocity", true);
                    sp.speedMps = sj.value("speedMps", 2.5f);
                    sp.azimuthDeg = sj.value("azimuthDeg", 180.0f);
                    sp.elevationDeg = sj.value("elevationDeg", 0.0f);
                    sp.velocityEngine = JsonToVec3(sj.value("velocityEngine", nlohmann::json()), sp.velocityEngine);
                    sp.spinRpm = sj.value("spinRpm", 0.0f);
                    sp.spinAxisLocal = JsonToVec3(sj.value("spinAxisLocal", nlohmann::json()), sp.spinAxisLocal);
                    sp.applyGravity = sj.value("applyGravity", true);
                    sp.gravityScale = sj.value("gravityScale", 1.0f);
                    sp.aerodynamicsEnabled = sj.value("aerodynamicsEnabled", true);
                    sp.burstCount = sj.value("burstCount", 5);
                    sp.burstIntervalS = sj.value("burstIntervalS", 0.35f);
                    sp.autoFeed = sj.value("autoFeed", false);
                    if (sj.contains("piece") && sj["piece"].is_object())
                    {
                        sp.piece = PieceFromJson(sj["piece"]);
                    }
                    outPreset.spawners.push_back(std::move(sp));
                }
            }
            if (j.contains("customPieces") && j["customPieces"].is_array())
            {
                for (const auto& cpj : j["customPieces"])
                {
                    outPreset.customPieces.push_back(PieceFromJson(cpj));
                }
            }
            return true;
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return false;
        }
    }

    bool SaveGamePiecePreset(const std::string& filePath, const GamePieceConfig& piece, std::string& outError)
    {
        try
        {
            std::ofstream out(filePath);
            if (!out)
            {
                outError = "Cannot open piece preset for writing: " + filePath;
                return false;
            }
            out << PieceToJson(piece).dump(2);
            return true;
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return false;
        }
    }

    bool LoadGamePiecePreset(const std::string& filePath, GamePieceConfig& outPiece, std::string& outError)
    {
        try
        {
            std::ifstream in(filePath);
            if (!in)
            {
                outError = "Cannot open piece preset: " + filePath;
                return false;
            }
            nlohmann::json j;
            in >> j;
            outPiece = PieceFromJson(j);
            return true;
        }
        catch (const std::exception& e)
        {
            outError = e.what();
            return false;
        }
    }
}
