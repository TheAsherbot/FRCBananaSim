#include "Calibration/CalibrationMenuBuilder.h"

#include "Calibration/CalibrationParameterRegistry.h"

#include <algorithm>
#include <cctype>
#include <set>
#include <unordered_set>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        std::string ToLower(std::string s)
        {
            for (char& c : s)
            {
                c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            }
            return s;
        }

        bool ContainsInsensitive(const std::string& hay, const std::string& needle)
        {
            if (needle.empty()) return false;
            return ToLower(hay).find(ToLower(needle)) != std::string::npos;
        }

        std::string MakePrettyRolePrefix(const std::string& role)
        {
            const std::string r = ToLower(role);
            if (r == "intake") return "Intake";
            if (r == "flywheel" || r == "shooter") return "Shooter";
            if (r == "elevator") return "Elevator";
            if (r == "differential") return "Differential";
            if (r == "turret") return "Turret";
            if (r == "hood") return "Hood";
            if (r == "wrist") return "Wrist";
            if (r == "four_bar") return "Four-Bar";
            if (r == "arm") return "Arm";
            return "Mechanism";
        }
    } // namespace

    std::vector<std::string> CalibrationMenuBuilder::CollectActiveMaterialNames(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar)
    {
        std::set<std::string> names;
        auto addIfNonEmpty = [&](const std::string& s) {
            if (!s.empty()) names.insert(s);
        };

        for (const auto& link : manifest.links)
        {
            addIfNonEmpty(link.material);
            for (const auto& body : link.bodies)
            {
                addIfNonEmpty(body.material);
            }
            for (const auto& col : link.colliders)
            {
                addIfNonEmpty(col.material);
            }
        }
        const auto resolvedRollers = Robot::Schema::ResolveDeclaredRollers(sidecar);
        for (const auto& r : resolvedRollers.rollers)
        {
            addIfNonEmpty(r.surface);
        }
        if (!sidecar.swerve.modules.empty())
        {
            names.insert("bilinear_carpet");
            names.insert("colson_performa");
        }
        names.insert("game_piece_foam");

        return std::vector<std::string>(names.begin(), names.end());
    }

    std::vector<CalibrationPageDescriptor> CalibrationMenuBuilder::BuildPages(
        const Robot::Schema::RobotManifest& manifest,
        const Robot::Schema::RobotSidecar& sidecar,
        const Robot::Schema::MaterialLibrary& materials,
        bool includeVisionPages,
        const std::vector<std::string>& registeredImuNames)
    {
        (void)manifest;
        (void)materials;
        std::vector<CalibrationPageDescriptor> pages;

        // 1. Electrical & Battery (always present)
        {
            CalibrationPageDescriptor p;
            p.id = "electrical";
            p.title = "Electrical & Battery";
            p.kind = CalibrationPageKind::Electrical;
            p.overlaySubsystem = "electrical";
            p.targetId = "electrical";
            for (const auto& s : CalibrationParameterRegistry::GetSpecsForSubsystem("electrical"))
            {
                p.paramKeys.push_back(s.canonicalKey);
            }
            pages.push_back(std::move(p));
        }

        // 2. Vision Cameras (near top: fetch UI lives on these pages, must not hide below fold)
        //    Gated on season-code registration: includeVisionPages is true
        //    only when the connected robot's /BananaSim schema lists a
        //    Limelight (BananaSimRecorder::AddLimelight). Sidecar cameras
        //    alone never create Vision pages; the configurator shows a hint
        //    naming the missing registration instead. Pages themselves are
        //    built per sidecar camera, since calibration parameters live
        //    under cameras.<name> in the overlay.
        for (const auto& cam : sidecar.cameras)
        {
            if (!includeVisionPages || cam.name.empty() || cam.cameraKind == "driver_usb") continue;
            CalibrationPageDescriptor p;
            p.id = "camera." + cam.name;
            p.title = "Vision: " + cam.name;
            p.kind = CalibrationPageKind::CameraVision;
            p.overlaySubsystem = "cameras." + cam.name;
            p.targetId = p.overlaySubsystem;
            p.mechanismName = cam.name;
            p.mechanismRole = cam.hardwarePreset;
            for (const auto& s : CalibrationParameterRegistry::GetSpecsForSubsystem(p.overlaySubsystem))
            {
                p.paramKeys.push_back(s.canonicalKey);
            }
            pages.push_back(std::move(p));
        }


        // 2b. Sensor Noise pages, one per registered IMU (AddIMU).
        for (const auto& imuName : registeredImuNames)
        {
            if (imuName.empty()) continue;
            CalibrationPageDescriptor p;
            p.id = "sensor." + imuName;
            p.title = "Sensor Noise: " + imuName;
            p.kind = CalibrationPageKind::SensorNoise;
            p.overlaySubsystem = "sensors." + imuName;
            p.targetId = p.overlaySubsystem;
            p.mechanismName = imuName;
            p.mechanismRole = "imu";
            for (const auto& s : CalibrationParameterRegistry::GetSpecsForSubsystem(p.overlaySubsystem))
                p.paramKeys.push_back(s.canonicalKey);
            pages.push_back(std::move(p));
        }

        // 3. Swerve Pages (only if swerve modules are configured)
        if (!sidecar.swerve.modules.empty())
        {
            CalibrationPageDescriptor steer;
            steer.id = "swerve.steering";
            steer.title = "Swerve: Steering";
            steer.kind = CalibrationPageKind::SwerveSteering;
            steer.overlaySubsystem = "swerve";
            steer.targetId = "swerve_steering";

            CalibrationPageDescriptor drive;
            drive.id = "swerve.driving";
            drive.title = "Swerve: Driving & Tires";
            drive.kind = CalibrationPageKind::SwerveDrivingTires;
            drive.overlaySubsystem = "swerve";
            drive.targetId = "swerve_driving";

            for (const auto& s : CalibrationParameterRegistry::GetSpecsForSubsystem("swerve"))
            {
                if (s.canonicalKey.rfind("swerve.steer.", 0) == 0)
                {
                    steer.paramKeys.push_back(s.canonicalKey);
                }
                else
                {
                    drive.paramKeys.push_back(s.canonicalKey);
                }
            }
            pages.push_back(std::move(steer));
            pages.push_back(std::move(drive));
        }

        // Resolve rollers so we can group them under owning Intake / Shooter pages
        const auto resolvedRollers = Robot::Schema::ResolveDeclaredRollers(sidecar);
        std::unordered_set<std::string> assignedRollers;

        auto assignRollersForMechanism = [&](const Robot::Schema::MechanismConfig& m, CalibrationPageDescriptor& page) {
            for (const auto& r : resolvedRollers.rollers)
            {
                if (assignedRollers.count(r.name)) continue;

                bool owns = false;
                if (!r.mechanism.empty() && r.mechanism == m.name)
                {
                    owns = true;
                }
                else if (!m.targetJoint.empty() && r.targetJoint == m.targetJoint)
                {
                    owns = true;
                }
                else if (std::find(m.targetJoints.begin(), m.targetJoints.end(), r.targetJoint) != m.targetJoints.end() &&
                         !r.targetJoint.empty())
                {
                    owns = true;
                }
                else if (!m.visualLink.empty() && r.link == m.visualLink)
                {
                    owns = true;
                }
                else if (ContainsInsensitive(r.name, m.name))
                {
                    owns = true;
                }

                if (owns)
                {
                    assignedRollers.insert(r.name);
                    page.childRollers.push_back(r.name);
                    const std::string rollerSub = "rollers." + r.name;
                    for (const auto& rs : CalibrationParameterRegistry::GetSpecsForSubsystem(rollerSub))
                    {
                        page.paramKeys.push_back(rs.canonicalKey);
                    }
                }
            }
        };

        // 4. Dedicated Page per Sidecar Mechanism
        for (const auto& m : sidecar.mechanisms)
        {
            const std::string roleLower = ToLower(m.role);
            CalibrationPageDescriptor p;
            p.id = "mechanism." + m.name;
            p.title = MakePrettyRolePrefix(m.role) + ": " + m.name;
            p.overlaySubsystem = "mechanisms." + m.name;
            p.targetId = p.overlaySubsystem;
            p.mechanismName = m.name;
            p.mechanismRole = m.role;

            if (roleLower == "intake")
            {
                p.kind = CalibrationPageKind::Intake;
            }
            else if (roleLower == "flywheel" || roleLower == "shooter")
            {
                p.kind = CalibrationPageKind::ShooterFlywheel;
            }
            else if (roleLower == "elevator")
            {
                p.kind = CalibrationPageKind::Elevator;
            }
            else if (roleLower == "differential")
            {
                p.kind = CalibrationPageKind::Differential;
            }
            else
            {
                p.kind = CalibrationPageKind::ArmHoodWrist;
            }

            for (const auto& s : CalibrationParameterRegistry::GetSpecsForSubsystem(p.overlaySubsystem, m.role))
            {
                p.paramKeys.push_back(s.canonicalKey);
            }

            if (p.kind == CalibrationPageKind::Intake || p.kind == CalibrationPageKind::ShooterFlywheel)
            {
                assignRollersForMechanism(m, p);
            }

            pages.push_back(std::move(p));
        }

        // Second pass for any remaining rollers not matched by joint/link/name: match by keyword ("intake" vs "shooter"/"flywheel")
        for (const auto& r : resolvedRollers.rollers)
        {
            if (assignedRollers.count(r.name)) continue;
            const std::string rLow = ToLower(r.name);
            for (auto& page : pages)
            {
                const bool wantIntake = ContainsInsensitive(rLow, "intake");
                const bool wantShooter = ContainsInsensitive(rLow, "shooter") ||
                                         ContainsInsensitive(rLow, "flywheel") ||
                                         ContainsInsensitive(rLow, "feeder") ||
                                         ContainsInsensitive(rLow, "kicker");
                if ((wantIntake && page.kind == CalibrationPageKind::Intake) ||
                    (wantShooter && page.kind == CalibrationPageKind::ShooterFlywheel))
                {
                    assignedRollers.insert(r.name);
                    page.childRollers.push_back(r.name);
                    const std::string rollerSub = "rollers." + r.name;
                    for (const auto& rs : CalibrationParameterRegistry::GetSpecsForSubsystem(rollerSub))
                    {
                        page.paramKeys.push_back(rs.canonicalKey);
                    }
                    break;
                }
            }
        }

        // Any truly unassigned rollers get a dedicated Rollers page so nothing is dropped
        {
            CalibrationPageDescriptor orphanRollers;
            orphanRollers.id = "rollers.other";
            orphanRollers.title = "Rollers (Additional)";
            orphanRollers.kind = CalibrationPageKind::RollersFallback;
            orphanRollers.overlaySubsystem = "rollers";
            orphanRollers.targetId = "rollers";
            for (const auto& r : resolvedRollers.rollers)
            {
                if (assignedRollers.count(r.name)) continue;
                orphanRollers.childRollers.push_back(r.name);
                const std::string rollerSub = "rollers." + r.name;
                for (const auto& rs : CalibrationParameterRegistry::GetSpecsForSubsystem(rollerSub))
                {
                    orphanRollers.paramKeys.push_back(rs.canonicalKey);
                }
            }
            if (!orphanRollers.childRollers.empty())
            {
                pages.push_back(std::move(orphanRollers));
            }
        }

        // 5. Dedicated Page per Sidecar Coupling (Coaxial / Coupled / Cascade / Four-Bar / Power Coupling)
        for (const auto& c : sidecar.couplings)
        {
            CalibrationPageDescriptor p;
            p.id = "coupling." + c.name;
            p.title = "Coupling: " + c.name;
            p.kind = CalibrationPageKind::Coupling;
            p.overlaySubsystem = "couplings." + c.name;
            p.targetId = p.overlaySubsystem;
            p.mechanismName = c.name;
            p.mechanismRole = c.type;
            for (const auto& s : CalibrationParameterRegistry::GetSpecsForSubsystem(p.overlaySubsystem))
            {
                p.paramKeys.push_back(s.canonicalKey);
            }
            pages.push_back(std::move(p));
        }

        // 6. Materials & Surface Pairs (always present)
        {
            CalibrationPageDescriptor mat;
            mat.id = "materials";
            mat.title = "Materials & Surface Pairs";
            mat.kind = CalibrationPageKind::Materials;
            mat.overlaySubsystem = "materials";
            mat.targetId = "materials";
            pages.push_back(std::move(mat));
        }

        return pages;
    }
}
