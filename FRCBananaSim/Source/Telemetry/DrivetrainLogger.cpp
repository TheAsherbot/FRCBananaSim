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
    }

    void DrivetrainLogger::RecordSample(const DrivetrainLogSample& sample)
    {
        if (!isActivelyRecording)
        {
            return;
        }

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
            << "slip_ratio_fl,slip_ratio_fr,slip_ratio_bl,slip_ratio_br\n";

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
                << s.slipRatios[0] << "," << s.slipRatios[1] << "," << s.slipRatios[2] << "," << s.slipRatios[3] << "\n";
        }

        SIM_LOG_INFO("Exported " << sampleCount << " telemetry samples to CSV: " << filepath);
        return true;
    }

    bool DrivetrainLogger::ExportToFtcSchemaCsv(const std::string& filepath) const
    {
        SIM_PROFILE_SCOPE("DrivetrainLogger::ExportToFtcSchemaCsv");

        std::filesystem::path p(filepath);
        if (p.has_parent_path())
        {
            std::error_code ec;
            std::filesystem::create_directories(p.parent_path(), ec);
        }

        std::ofstream file(filepath);
        if (!file.is_open())
        {
            SIM_LOG_ERROR("Failed to open file for FTC CSV export: " << filepath);
            return false;
        }

        // FTC standard calibration schema
        file << "timestamp_s,commanded_volts,wheel_velocity_rad_s,battery_volts,current_draw_a\n";
        file << std::fixed << std::setprecision(5);

        for (size_t i = 0; i < sampleCount; ++i)
        {
            const auto& s = GetSample(i);
            double avgWheelVel = (s.wheelVelocitiesRadS[0] + s.wheelVelocitiesRadS[1] +
                s.wheelVelocitiesRadS[2] + s.wheelVelocitiesRadS[3]) * 0.25;

            file << s.timestamp << ","
                << s.commandedVoltage << ","
                << avgWheelVel << ","
                << s.batteryVoltage << ","
                << s.totalBusCurrent << "\n";
        }

        SIM_LOG_INFO("Exported " << sampleCount << " samples in FTC hardware schema to: " << filepath);
        return true;
    }
}