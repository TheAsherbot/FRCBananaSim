/**
 * @file RecordingTypes.h
 * @brief Shared v3 recording model for BananaSimRecorder (calibration + MatchRecorder).
 *
 * Channel layout contract (frame `values` order, CSV column order, and the
 * binary frame layout all use exactly this order):
 *   1. Every entry of RecordingSchema::mechanisms, in order, each contributing
 *      its channels in order. A channel's fully-qualified key is
 *      "<mechanismName>.<channelKey>" (e.g. "Elevator.appliedV").
 *   2. If RecordingSchema::hasPose, a synthetic mechanism named "Pose"
 *      (kind "pose") appended after all listed mechanisms with channels
 *      x, y, z, roll, pitch, yaw (m, m, m, rad, rad, rad; NWU field frame).
 *      The name "Pose" is reserved (a user mechanism must not use it).
 *      When the robot's pose channel set is not exactly those six (the
 *      recorder's Pose2d source streams only x, y, yaw), ParseSchemaJson
 *      instead materializes "Pose" as an ordinary entry in `mechanisms`
 *      carrying the actual channels and leaves hasPose false, so frame
 *      sizes always match the wire. Either way ChannelIndex("Pose", ...)
 *      resolves; check it rather than hasPose alone.
 *
 * The battery is an ordinary entry in `mechanisms`: name "Battery",
 * kind "battery", channels vbat (V) and totalCurrent (A; "totalA" is
 * accepted as an alias by consumers). It is present only when the robot
 * registered AddBattery(); there is no separate hasBattery flag.
 * A Limelight's streamed channels (tv/tx/ty/ta/tid/cl/tl, botpose.*,
 * stddev.*) likewise materialize as a mechanism entry named by its NT
 * table with kind "limelight", ordered after Pose as on the wire;
 * RecordingSchema::limelights lists the registered table names.
 *
 * Canonical per-motor channel keys (MechSample expansion; NaN =
 * missing/unknown):
 *   appliedV (V, measured), cmdMode (recorder ControlMode code, see
 *   RecordingAdapters.h), cmdDemand (mode units), pos, vel, statorA (A),
 *   supplyA (A), and optionally
 * pos/vel (and position/velocity-mode cmdDemand) carry a per-channel
 * `unitKind`: "mechanismSI" (m or rad, m/s or rad/s at the mechanism
 * output; hand-written getters) or "motorRotations" (raw motor
 * rotations and rotations/s; the CTRE/REV vendor adapters). Motor-unit
 * channels are converted to mechanism SI on the desktop from the
 * sidecar (gearRatio, plus drumRadius_m for linear mechanisms) by
 * Recording/UnitConversion.h before fitting/plotting; the recording
 * itself always stores what was streamed.
 *   brake (1 = brake neutral mode, 0 = coast; absent means unknown).
 * Differential/coupling mechanisms prefix each axis: "A.<key>" and
 * "B.<key>". Swerve prefixes each module/motor: "FL.steer.<key>",
 * "FL.drive.<key>", "FR.*", "BL.*", "BR.*", plus chassis channels
 * chassis.vx, chassis.vy (m/s robot-relative), chassis.omega (rad/s),
 * gyroYaw (rad). Consumers also tolerate lowercase module prefixes,
 * "a."/"b." axis prefixes, and unprefixed chassis channels.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace FRCBananaSim::Recording
{
    /**
     * @struct ChannelDef
     * @brief One streamed channel of a mechanism. `key` is unqualified
     *        (e.g. "appliedV", "a.pos", "fl.steer.vel"); the fully-qualified
     *        key is "<mechanismName>.<key>".
     */
    /// ChannelDef::unitKind values. Absent/empty in old schema JSON means
    /// mechanism SI (every pre-motor-units recording).
    inline constexpr const char* kUnitKindMechanismSI = "mechanismSI";
    inline constexpr const char* kUnitKindMotorRotations = "motorRotations";

    struct ChannelDef
    {
        std::string key;
        std::string unit;
        /// kUnitKindMechanismSI (default) or kUnitKindMotorRotations.
        std::string unitKind = kUnitKindMechanismSI;

        bool IsMotorRotations() const { return unitKind == kUnitKindMotorRotations; }
    };

    /**
     * @struct MechanismChannels
     * @brief A registered mechanism and its channels, in stream order.
     *        `kind` is the recorder registration kind: "swerve", "elevator",
     *        "arm", "flywheel", "roller", "differential", "coupling",
     *        "battery", "limelight", ... (free-form; adapters also consult
     *        the sidecar role, which is authoritative for fitting).
     */
    struct MechanismChannels
    {
        std::string name;
        std::string kind;
        std::vector<ChannelDef> channels;
    };

    /**
     * @struct RecordingSchema
     * @brief The schema published once per robot boot. Frames are only valid
     *        against the schema whose `hash` they carry; `bootId` is random
     *        per recorder Start() so a retained schema from a previous boot
     *        or code version never matches new frames.
     */
    struct RecordingSchema
    {
        std::string robotName;
        uint32_t hash = 0;    ///< schemaHash carried by every binary frame.
        uint32_t bootId = 0;  ///< Random per recorder Start(); 0 = unknown (legacy).
        std::vector<MechanismChannels> mechanisms;
        bool hasPose = false; ///< Appends the synthetic "Pose" mechanism (see file header).
        std::vector<std::string> limelights;
        int frameLayoutVersion = 1;

        /// Total number of float values per frame (mechanisms + Pose if hasPose).
        size_t ChannelCount() const
        {
            size_t n = 0;
            for (const auto& m : mechanisms) n += m.channels.size();
            if (hasPose) n += PoseChannelKeys().size();
            return n;
        }

        /**
         * @brief Index into Frame::values for "<mech>.<key>", or -1 if absent.
         *        Works for the synthetic Pose mechanism ("Pose", "x".."yaw").
         */
        int ChannelIndex(const std::string& mech, const std::string& key) const
        {
            size_t offset = 0;
            for (const auto& m : mechanisms)
            {
                if (m.name == mech)
                {
                    for (size_t i = 0; i < m.channels.size(); ++i)
                    {
                        if (m.channels[i].key == key) return static_cast<int>(offset + i);
                    }
                    return -1;
                }
                offset += m.channels.size();
            }
            if (hasPose && mech == "Pose")
            {
                const auto& poseKeys = PoseChannelKeys();
                for (size_t i = 0; i < poseKeys.size(); ++i)
                {
                    if (poseKeys[i] == key) return static_cast<int>(offset + i);
                }
            }
            return -1;
        }

        /// Fully-qualified channel keys in frame-values order ("Elevator.appliedV", ..., "Pose.x", ...).
        std::vector<std::string> QualifiedChannelKeys() const
        {
            std::vector<std::string> keys;
            keys.reserve(ChannelCount());
            for (const auto& m : mechanisms)
            {
                for (const auto& c : m.channels) keys.push_back(m.name + "." + c.key);
            }
            if (hasPose)
            {
                for (const auto& k : PoseChannelKeys()) keys.push_back("Pose." + k);
            }
            return keys;
        }

        /// The synthetic Pose mechanism's channel keys, in order.
        static const std::vector<std::string>& PoseChannelKeys()
        {
            static const std::vector<std::string> kKeys = { "x", "y", "z", "roll", "pitch", "yaw" };
            return kKeys;
        }
    };

    /// Frame flag bits (binary layout + frames.csv `mode` column).
    enum FrameFlags : uint8_t
    {
        kFrameEnabled  = 1,
        kFrameTest     = 2,
        kFrameAuto     = 4,
        kFrameTeleop   = 8,
        kFrameFms      = 16,
        kFrameHighRate = 32
    };

    /**
     * @struct Frame
     * @brief One sampled instant. `fpgaTimeS` is the robot FPGA clock at the
     *        moment the getters ran (sample time, never arrival time).
     *        `recordingId` is 0 outside a Test recording. `values` has
     *        schema.ChannelCount() entries; NaN = missing.
     */
    struct Frame
    {
        uint32_t seq = 0;
        uint32_t recordingId = 0;
        double fpgaTimeS = 0;
        float matchTimeS = 0;
        uint8_t flags = 0;
        std::vector<float> values;
    };

    /// A span of sequence numbers that could not be recovered (or was paused).
    struct GapSpan
    {
        uint32_t fromSeq = 0;
        uint32_t toSeq = 0;   ///< Inclusive.
        std::string reason;   ///< e.g. "dropped", "paused", "backfill-failed".
    };

    /// A labeled timeline marker (recorder MarkEvent), in robot FPGA time.
    struct EventMarker
    {
        double fpgaTimeS = 0;
        std::string text;
    };

    /**
     * @struct Recording
     * @brief One labeled recording: a Test-mode enable (source "calibration")
     *        or a MatchRecorder segment (source "match"). Frames are
     *        seq-ordered. `clockOffsetS` is the desktop's estimate of
     *        (desktop clock - robot FPGA clock) at record time; all
     *        alignment inside the recording is done in FPGA time.
     *        `bundleVerified` is true only when the robot's final SHA-verified
     *        bundle matched (or replaced) the live copy; `finalizedBy`
     *        records how the recording was closed ("bundle",
     *        "desktop-timeout", "legacy-converter", ...).
     */
    struct Recording
    {
        RecordingSchema schema;
        std::string label;
        std::string source = "calibration"; ///< "calibration" | "match"
        std::string robotDir;
        std::string fieldPack;
        std::string recordedAtUtc;          ///< ISO-8601 UTC.
        std::vector<std::string> active;    ///< Mechanisms marked for fitting (default: all).
        std::vector<Frame> frames;
        std::vector<GapSpan> gaps;
        std::vector<EventMarker> events;
        bool bundleVerified = false;
        std::string finalizedBy;
        double clockOffsetS = 0;
    };
}
