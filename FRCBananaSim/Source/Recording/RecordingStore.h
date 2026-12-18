/**
 * @file RecordingStore.h
 * @brief v3 recording persistence: <dir>/recording.json + <dir>/frames.csv.
 *
 * recording.json holds metadata, the schema (canonical SchemaToJson form),
 * active set, gaps, events, bundleVerified/finalizedBy and clockOffsetS.
 * frames.csv is a wide table:
 *   t,seq,mode,matchTimeS,recordingId,<qualified channel keys...>
 * where t is fpgaTimeS, mode is the numeric FrameFlags byte, and channel
 * columns are in schema order ("Elevator.appliedV", ..., "Pose.x", ...).
 * (matchTimeS/recordingId ride along so a save/load round-trip is lossless;
 * loaders map columns by header name, so column order beyond t,seq,mode is
 * not load-bearing.) NaN is written as an empty cell and read back as NaN;
 * float values use %.9g, which round-trips float exactly.
 *
 * Writes are atomic per file: each file is written to "<name>.tmp" in the
 * same directory and renamed over the target, frames.csv first and
 * recording.json last (the json acts as the commit marker).
 */

#pragma once

#include "Recording/RecordingTypes.h"

#include <string>

namespace FRCBananaSim::Recording
{
    /// Saves a recording into `dir` (created if needed), atomically per file.
    bool SaveRecording(const std::string& dir, const Recording& recording, std::string* err);

    /**
     * @brief Loads a recording directory written by SaveRecording. Fails
     *        closed on missing/malformed files or CSV rows. Channel columns
     *        absent from the CSV load as NaN; unknown columns are ignored.
     */
    bool LoadRecording(const std::string& dir, Recording& out, std::string* err);
}
