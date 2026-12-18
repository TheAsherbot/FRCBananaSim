/**
 * @file FrameCodec.h
 * @brief Binary frame codec for the /BananaSim v3 protocol plus schema JSON.
 *
 * Wire layout of one frame (little-endian, no padding):
 *   u16 magic 0xBA5E | u8 layoutVer | u8 flags | u32 schemaHash |
 *   u32 seq | u32 recordingId | f64 fpgaTimeS | f32 matchTimeS |
 *   f32 values[schema.ChannelCount()]
 * A Frames/Backfill message is 1..N such frames concatenated (N > 1 in
 * high-rate mode). NaN values are preserved bit-exactly (NaN = missing).
 */

#pragma once

#include "Recording/RecordingTypes.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace FRCBananaSim::Recording
{
    /// Binary frame magic (little-endian u16 at offset 0).
    constexpr uint16_t kFrameMagic = 0xBA5E;
    /// Fixed header size before the float values, in bytes.
    constexpr size_t kFrameHeaderBytes = 28;

    /**
     * @brief Encodes frames back-to-back. Each frame's values are padded with
     *        NaN or truncated to schema.ChannelCount() (producers should
     *        already match; this only guards against a malformed producer).
     *        The header carries schema.hash and schema.frameLayoutVersion.
     */
    std::vector<uint8_t> EncodeFrames(const RecordingSchema& schema, const std::vector<Frame>& frames);

    /**
     * @brief Decodes a whole message. Fails closed: on any error (bad magic,
     *        layout-version or schema-hash mismatch, truncation, trailing
     *        bytes) returns false, sets *err if given, and clears `out`.
     *        An empty message decodes to zero frames successfully.
     */
    bool DecodeFrames(const uint8_t* data, size_t size, const RecordingSchema& schema,
                      std::vector<Frame>& out, std::string* err);

    /**
     * @brief FNV-1a 32-bit hash over the canonical schema description:
     *        robotName, frameLayoutVersion, hasPose, limelights, and each
     *        mechanism's name/kind and each channel's key/unit, joined with
     *        '\n' separators. bootId is deliberately excluded (the hash
     *        identifies the layout; bootId identifies the boot). The robot
     *        recorder must compute the identical hash for the desktop to
     *        accept its frames; ParseSchemaJson trusts a published
     *        schemaHash and only falls back to this when none is present.
     */
    uint32_t ComputeSchemaHash(const RecordingSchema& schema);

    /**
     * @brief Parses the retained /BananaSim/Schema JSON:
     *        {robotName, schemaHash, bootId, mechanisms:[{name, kind,
     *        channels:[{key, unit}]}], poseSource, limelights[],
     *        frameLayoutVersion}.
     *        `poseSource` may be a bool or a non-empty string naming the
     *        source ("none"/"" = no pose); `hasPose` (bool) is also accepted
     *        and takes precedence. `limelights` entries may be strings or
     *        objects with a "name". Missing schemaHash is filled with
     *        ComputeSchemaHash. Fails closed on malformed JSON or types.
     */
    bool ParseSchemaJson(const std::string& json, RecordingSchema& out, std::string* err);

    /// Serializes a schema to the canonical JSON form ParseSchemaJson accepts.
    std::string SchemaToJson(const RecordingSchema& schema);
}
