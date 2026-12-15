/**
 * @file DrivetrainLogger.cpp
 * @brief Implementation of the pre-allocated telemetry ring buffer and CSV exporter.
 */

#include "Telemetry/DrivetrainLogger.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/Log.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>

namespace FRCBananaSim::Telemetry
{
    DrivetrainLogger::DrivetrainLogger(size_t capacity)
        : bufferCapacity(std::max<size_t>(1, capacity)),
        writeHead(0),
        sampleCount(0),
        isActivelyRecording(false)
    {
        buffer.resize(bufferCapacity);
    }

    void DrivetrainLogger::StartRecording()
    {
        // A start begins a fresh capture. Keeping samples from an earlier
        // run (with unrelated timestamps) made exports look empty/stale
        // after reset or restart and could decimate away new samples.
        Clear();
        isActivelyRecording = true;
    }

    void DrivetrainLogger::StopRecording()
    {
        isActivelyRecording = false;
    }

    bool DrivetrainLogger::IsRecording() const
    {
        return isActivelyRecording;
    }

    void DrivetrainLogger::Clear()
    {
        writeHead = 0;
        sampleCount = 0;
        hasRecordedSample = false;
    }

    void DrivetrainLogger::SetMinSampleIntervalS(double intervalS)
    {
        minSampleIntervalS = std::max(0.0, intervalS);
    }

    void DrivetrainLogger::RecordSample(const DrivetrainLogSample& sample)
    {
        if (!isActivelyRecording)
        {
            return;
        }
        // Decimate to minSampleIntervalS even when called from 1 kHz substeps.
        if (hasRecordedSample &&
            sample.timestamp - lastRecordedTimestampS < minSampleIntervalS - 1e-9)
        {
            return;
        }
        hasRecordedSample = true;
        lastRecordedTimestampS = sample.timestamp;

        buffer[writeHead] = sample;
        writeHead = (writeHead + 1) % bufferCapacity;

        if (sampleCount < bufferCapacity)
        {
            ++sampleCount;
        }
    }

    size_t DrivetrainLogger::GetSampleCount() const
    {
        return sampleCount;
    }

    size_t DrivetrainLogger::GetCapacity() const
    {
        return bufferCapacity;
    }

    const DrivetrainLogSample& DrivetrainLogger::GetSample(size_t logicalIndex) const
    {
        if (logicalIndex >= sampleCount)
        {
            static const DrivetrainLogSample emptySample{};
            return emptySample;
        }

        if (sampleCount < bufferCapacity)
        {
            return buffer[logicalIndex];
        }

        // Buffer wrapped around: writeHead points to the oldest entry
        size_t physicalIndex = (writeHead + logicalIndex) % bufferCapacity;
        return buffer[physicalIndex];
    }

    bool DrivetrainLogger::ExportToCsv(const std::string& filepath) const
    {
        SIM_PROFILE_SCOPE("DrivetrainLogger::ExportToCsv");

        if (sampleCount == 0)
        {
            // Never overwrite a previous log with a header-only file.
            SIM_LOG_ERROR("Refusing to export empty diagnostic log to: " << filepath);
            return false;
        }

        std::filesystem::path p(filepath);
        if (p.has_parent_path())
        {
            std::error_code ec;
            std::filesystem::create_directories(p.parent_path(), ec);
        }

        std::ofstream file(filepath);
        if (!file.is_open())
        {
            SIM_LOG_ERROR("Failed to open file for CSV export: " << filepath);
            return false;
        }

        // CSV Header
        file << "timestamp_s,commanded_volts,battery_volts,total_current_a,ds_enabled,ds_autonomous,ds_test,ball_count,"
            << "chassis_speed_mps,chassis_elevation_m,chassis_engine_x_m,chassis_engine_y_m,chassis_engine_z_m,"
            << "chassis_velocity_nwu_x_mps,chassis_velocity_nwu_y_mps,chassis_velocity_nwu_z_mps,"
            << "gyro_yaw_deg,gyro_pitch_deg,gyro_roll_deg,gyro_yaw_rate_degs,"
            << "steer_angle_fl_deg,steer_angle_fr_deg,steer_angle_bl_deg,steer_angle_br_deg,"
            << "steer_velocity_fl_degs,steer_velocity_fr_degs,steer_velocity_bl_degs,steer_velocity_br_degs,"
            << "steer_cmd_fl,steer_cmd_fr,steer_cmd_bl,steer_cmd_br,"
            << "steer_cmd_mode_fl,steer_cmd_mode_fr,steer_cmd_mode_bl,steer_cmd_mode_br,"
            << "drive_cmd_fl,drive_cmd_fr,drive_cmd_bl,drive_cmd_br,"
            << "drive_cmd_mode_fl,drive_cmd_mode_fr,drive_cmd_mode_bl,drive_cmd_mode_br,"
            << "steer_rotor_pos_fl_rot,steer_rotor_pos_fr_rot,steer_rotor_pos_bl_rot,steer_rotor_pos_br_rot,"
            << "steer_rotor_vel_fl_rps,steer_rotor_vel_fr_rps,steer_rotor_vel_bl_rps,steer_rotor_vel_br_rps,"
            << "cancoder_pos_fl_rot,cancoder_pos_fr_rot,cancoder_pos_bl_rot,cancoder_pos_br_rot,"
            << "cancoder_vel_fl_rps,cancoder_vel_fr_rps,cancoder_vel_bl_rps,cancoder_vel_br_rps,"
            << "drive_rotor_pos_fl_rot,drive_rotor_pos_fr_rot,drive_rotor_pos_bl_rot,drive_rotor_pos_br_rot,"
            << "drive_rotor_vel_fl_rps,drive_rotor_vel_fr_rps,drive_rotor_vel_bl_rps,drive_rotor_vel_br_rps,"
            << "steer_current_fl_a,steer_current_fr_a,steer_current_bl_a,steer_current_br_a,"
            << "wheel_vel_fl_rads,wheel_vel_fr_rads,wheel_vel_bl_rads,wheel_vel_br_rads,"
            << "drive_current_fl_a,drive_current_fr_a,drive_current_bl_a,drive_current_br_a,"
            << "normal_force_fl_n,normal_force_fr_n,normal_force_bl_n,normal_force_br_n,"
            << "slip_ratio_fl,slip_ratio_fr,slip_ratio_bl,slip_ratio_br";

        // Contact diagnostics columns (see Docs/ContactDiagnostics.md).
        // Impulse columns are ESTIMATES from manifold penetration,
        // relative velocity, and effective mass; Jolt does not expose
        // solver impulses. Engine frame: x=width, y=up, z=length.
        file << ",contact_valid,contact_step_index,contact_dt_s"
            << ",chassis_vel_before_engine_x_mps,chassis_vel_before_engine_y_mps,chassis_vel_before_engine_z_mps"
            << ",chassis_vel_after_engine_x_mps,chassis_vel_after_engine_y_mps,chassis_vel_after_engine_z_mps"
            << ",chassis_dv_engine_x_mps,chassis_dv_engine_y_mps,chassis_dv_engine_z_mps"
            << ",chassis_angvel_before_engine_x_rads,chassis_angvel_before_engine_y_rads,chassis_angvel_before_engine_z_rads"
            << ",chassis_angvel_after_engine_x_rads,chassis_angvel_after_engine_y_rads,chassis_angvel_after_engine_z_rads"
            << ",chassis_dangvel_engine_x_rads,chassis_dangvel_engine_y_rads,chassis_dangvel_engine_z_rads"
            << ",plant_delta_lin_nwu_x_mps,plant_delta_lin_nwu_y_mps,plant_delta_lin_nwu_z_mps"
            << ",plant_delta_ang_nwu_x_rads,plant_delta_ang_nwu_y_rads,plant_delta_ang_nwu_z_rads"
            << ",balls_inside_robot_count,balls_inside_max_speed_mps,balls_inside_max_penetration_m"
            << ",contact_piece_chassis_rejected_interior_count";
        for (size_t c = 0; c < Physics::ContactDiag::kCategoryCount; ++c)
        {
            const std::string prefix = std::string(",contact_") +
                Physics::ContactDiag::CategoryName(
                    static_cast<Physics::ContactDiag::Category>(c)) + "_";
            file << prefix << "count"
                << prefix << "points"
                << prefix << "penetration_sum_m"
                << prefix << "penetration_max_m"
                << prefix << "approach_impulse_est_ns"
                << prefix << "penetration_impulse_est_ns"
                << prefix << "friction_impulse_est_ns"
                << prefix << "net_impulse_est_engine_x_ns"
                << prefix << "net_impulse_est_engine_y_ns"
                << prefix << "net_impulse_est_engine_z_ns";
        }
        for (size_t w = 0; w < Physics::ContactDiag::kWorstContactCount; ++w)
        {
            const std::string prefix =
                ",worst" + std::to_string(w + 1) + "_";
            file << prefix << "category"
                << prefix << "penetration_m"
                << prefix << "body1"
                << prefix << "body2"
                << prefix << "subshape_role"
                << prefix << "normal_engine_x"
                << prefix << "normal_engine_y"
                << prefix << "normal_engine_z"
                << prefix << "point_robot_x_m"
                << prefix << "point_robot_y_m"
                << prefix << "point_robot_z_m"
                << prefix << "ball_speed_mps"
                << prefix << "ball_vel_engine_x_mps"
                << prefix << "ball_vel_engine_y_mps"
                << prefix << "ball_vel_engine_z_mps"
                << prefix << "rel_normal_vel_mps"
                << prefix << "normal_impulse_est_ns";
        }
        file << "\n";

        file << std::fixed << std::setprecision(5);

        for (size_t i = 0; i < sampleCount; ++i)
        {
            const auto& s = GetSample(i);
            file << s.timestamp << ","
                << s.commandedVoltage << ","
                << s.batteryVoltage << ","
                << s.totalBusCurrent << ","
                << (s.dsEnabled ? 1 : 0) << ","
                << (s.dsAutonomous ? 1 : 0) << ","
                << (s.dsTest ? 1 : 0) << ","
                << s.ballCount << ","
                << s.chassisSpeed << ","
                << s.chassisElevation << ","
                << s.chassisEngineXM << ","
                << s.chassisEngineYM << ","
                << s.chassisEngineZM << ","
                << s.chassisVelocityNwuXMps << ","
                << s.chassisVelocityNwuYMps << ","
                << s.chassisVelocityNwuZMps << ","
                << s.gyroYawDeg << ","
                << s.gyroPitchDeg << ","
                << s.gyroRollDeg << ","
                << s.gyroYawRateDegS << ","
                << s.steerAnglesDeg[0] << "," << s.steerAnglesDeg[1] << "," << s.steerAnglesDeg[2] << "," << s.steerAnglesDeg[3] << ","
                << s.steerVelocitiesDegS[0] << "," << s.steerVelocitiesDegS[1] << "," << s.steerVelocitiesDegS[2] << "," << s.steerVelocitiesDegS[3] << ","
                << s.steerCommandDemands[0] << "," << s.steerCommandDemands[1] << "," << s.steerCommandDemands[2] << "," << s.steerCommandDemands[3] << ","
                << s.steerCommandModes[0] << "," << s.steerCommandModes[1] << "," << s.steerCommandModes[2] << "," << s.steerCommandModes[3] << ","
                << s.driveCommandDemands[0] << "," << s.driveCommandDemands[1] << "," << s.driveCommandDemands[2] << "," << s.driveCommandDemands[3] << ","
                << s.driveCommandModes[0] << "," << s.driveCommandModes[1] << "," << s.driveCommandModes[2] << "," << s.driveCommandModes[3] << ","
                << s.steerRotorPositionsRot[0] << "," << s.steerRotorPositionsRot[1] << "," << s.steerRotorPositionsRot[2] << "," << s.steerRotorPositionsRot[3] << ","
                << s.steerRotorVelocitiesRps[0] << "," << s.steerRotorVelocitiesRps[1] << "," << s.steerRotorVelocitiesRps[2] << "," << s.steerRotorVelocitiesRps[3] << ","
                << s.cancoderPositionsRot[0] << "," << s.cancoderPositionsRot[1] << "," << s.cancoderPositionsRot[2] << "," << s.cancoderPositionsRot[3] << ","
                << s.cancoderVelocitiesRps[0] << "," << s.cancoderVelocitiesRps[1] << "," << s.cancoderVelocitiesRps[2] << "," << s.cancoderVelocitiesRps[3] << ","
                << s.driveRotorPositionsRot[0] << "," << s.driveRotorPositionsRot[1] << "," << s.driveRotorPositionsRot[2] << "," << s.driveRotorPositionsRot[3] << ","
                << s.driveRotorVelocitiesRps[0] << "," << s.driveRotorVelocitiesRps[1] << "," << s.driveRotorVelocitiesRps[2] << "," << s.driveRotorVelocitiesRps[3] << ","
                << s.steerCurrentsA[0] << "," << s.steerCurrentsA[1] << "," << s.steerCurrentsA[2] << "," << s.steerCurrentsA[3] << ","
                << s.wheelVelocitiesRadS[0] << "," << s.wheelVelocitiesRadS[1] << "," << s.wheelVelocitiesRadS[2] << "," << s.wheelVelocitiesRadS[3] << ","
                << s.driveCurrentsA[0] << "," << s.driveCurrentsA[1] << "," << s.driveCurrentsA[2] << "," << s.driveCurrentsA[3] << ","
                << s.normalForcesN[0] << "," << s.normalForcesN[1] << "," << s.normalForcesN[2] << "," << s.normalForcesN[3] << ","
                << s.slipRatios[0] << "," << s.slipRatios[1] << "," << s.slipRatios[2] << "," << s.slipRatios[3];

            const auto& ct = s.contact;
            file << "," << (ct.valid ? 1 : 0)
                << "," << ct.stepIndex
                << "," << ct.dtS
                << "," << ct.chassisVelBeforeEngineMps.x
                << "," << ct.chassisVelBeforeEngineMps.y
                << "," << ct.chassisVelBeforeEngineMps.z
                << "," << ct.chassisVelAfterEngineMps.x
                << "," << ct.chassisVelAfterEngineMps.y
                << "," << ct.chassisVelAfterEngineMps.z
                << "," << (ct.chassisVelAfterEngineMps.x - ct.chassisVelBeforeEngineMps.x)
                << "," << (ct.chassisVelAfterEngineMps.y - ct.chassisVelBeforeEngineMps.y)
                << "," << (ct.chassisVelAfterEngineMps.z - ct.chassisVelBeforeEngineMps.z)
                << "," << ct.chassisAngVelBeforeEngineRadS.x
                << "," << ct.chassisAngVelBeforeEngineRadS.y
                << "," << ct.chassisAngVelBeforeEngineRadS.z
                << "," << ct.chassisAngVelAfterEngineRadS.x
                << "," << ct.chassisAngVelAfterEngineRadS.y
                << "," << ct.chassisAngVelAfterEngineRadS.z
                << "," << (ct.chassisAngVelAfterEngineRadS.x - ct.chassisAngVelBeforeEngineRadS.x)
                << "," << (ct.chassisAngVelAfterEngineRadS.y - ct.chassisAngVelBeforeEngineRadS.y)
                << "," << (ct.chassisAngVelAfterEngineRadS.z - ct.chassisAngVelBeforeEngineRadS.z)
                << "," << s.plantDeltaLinNwuXMps
                << "," << s.plantDeltaLinNwuYMps
                << "," << s.plantDeltaLinNwuZMps
                << "," << s.plantDeltaAngNwuXRadS
                << "," << s.plantDeltaAngNwuYRadS
                << "," << s.plantDeltaAngNwuZRadS
                << "," << ct.ballsInsideRobot
                << "," << ct.ballsInsideMaxSpeedMps
                << "," << ct.ballsInsideMaxPenetrationM
                << "," << ct.pieceChassisRejectedInteriorCount;
            for (const auto& agg : ct.categories)
            {
                file << "," << agg.contactCount
                    << "," << agg.contactPointCount
                    << "," << agg.penetrationSumM
                    << "," << agg.penetrationMaxM
                    << "," << agg.approachImpulseEstNs
                    << "," << agg.penetrationImpulseEstNs
                    << "," << agg.frictionImpulseEstNs
                    << "," << agg.netImpulseEstNs.x
                    << "," << agg.netImpulseEstNs.y
                    << "," << agg.netImpulseEstNs.z;
            }
            auto csvSafe = [](std::string v) {
                for (char& ch : v)
                    if (ch == ',' || ch == '\n' || ch == '\r') ch = '_';
                return v;
            };
            for (const auto& worst : ct.worst)
            {
                file << "," << (worst.valid
                        ? Physics::ContactDiag::CategoryName(worst.category)
                        : "none")
                    << "," << worst.penetrationM
                    << "," << csvSafe(worst.body1Name)
                    << "," << csvSafe(worst.body2Name)
                    << "," << csvSafe(worst.subShapeRole)
                    << "," << worst.normalEngine.x
                    << "," << worst.normalEngine.y
                    << "," << worst.normalEngine.z
                    << "," << worst.pointRobotFrame.x
                    << "," << worst.pointRobotFrame.y
                    << "," << worst.pointRobotFrame.z
                    << "," << worst.ballSpeedMps
                    << "," << worst.ballVelocityEngine.x
                    << "," << worst.ballVelocityEngine.y
                    << "," << worst.ballVelocityEngine.z
                    << "," << worst.relativeNormalVelocityMps
                    << "," << worst.normalImpulseEstNs;
            }
            file << "\n";
        }

        SIM_LOG_INFO("Exported " << sampleCount << " telemetry samples to CSV: " << filepath);
        return true;
    }
}
