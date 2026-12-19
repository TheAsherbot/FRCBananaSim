/**
 * @file LegacyRunConverter.h
 * @brief Converts v2 calibration bundles (calibration_runs JSON bundles or
 *        bundle directories) to v3 Recordings. LoadLegacyRun converts in
 *        memory; ConvertAllLegacyRuns batch-converts a robot's whole
 *        calibration_runs/ archive to v3 recording folders on disk.
 *        Originals are never modified, moved, or deleted either way.
 *
 * Provenance, honestly labeled: v2 bundles recorded commands, not measured
 * applied voltage. The converted appliedV channel is therefore synthesized
 * from Voltage-mode commands (where the command was a voltage) and left
 * NaN otherwise, and the recording carries an event marker saying so.
 * bundleVerified is false and finalizedBy is "legacy-converter". Frame
 * flags are enabled|test (v2 runs were Test-mode calibration tests) and
 * fpgaTimeS is the bundle's relative timestamp.
 */

#pragma once

#include "Recording/RecordingTypes.h"

#include <cstddef>
#include <string>
#include <vector>

namespace FRCBananaSim::Recording
{
    /**
     * @brief Loads a v2 bundle (single JSON file or bundle_meta.json +
     *        samples.csv directory, via LogBundleImporter) and converts it
     *        to a v3 Recording whose schema uses the canonical channel
     *        naming (see RecordingTypes.h), so ToLegacyBundle projects it
     *        back to the same fit inputs. Fails closed on unreadable or
     *        invalid bundles.
     */
    bool LoadLegacyRun(const std::string& path, Recording& out, std::string* err);

    /// Per-run outcome of a batch conversion (see ConvertAllLegacyRuns).
    enum class LegacyConvertStatus
    {
        Converted, ///< v3 recording folder written next to the original.
        Skipped,   ///< A complete v3 copy already existed; nothing written.
        Failed     ///< Unreadable bundle or unwritable/blocked destination.
    };

    struct LegacyConvertEntry
    {
        LegacyConvertStatus status = LegacyConvertStatus::Failed;
        std::string sourcePath;  ///< v2 bundle file or bundle directory.
        std::string outputDir;   ///< v3 recording folder (written or pre-existing).
        std::string message;     ///< Human-readable detail (error text on failure).
        size_t frameCount = 0;   ///< Frames converted (Converted only).
    };

    struct LegacyConvertReport
    {
        std::vector<LegacyConvertEntry> entries; ///< One per legacy run found, path-sorted.

        size_t ConvertedCount() const;
        size_t SkippedCount() const;
        size_t FailedCount() const;

        /**
         * @brief One-paragraph human-readable summary for a status banner:
         *        converted/skipped/failed counts, each failure named with
         *        its reason, and a reminder that originals were kept.
         */
        std::string Summary() const;
    };

    /**
     * @brief Batch "convert all runs": scans <robotDir>/calibration_runs/
     *        for legacy v2 bundles and writes each one as a v3 recording
     *        folder next to its original:
     *          calibration_runs/<target>/<run>.json
     *              -> calibration_runs/<target>/<run>_v3/ (recording.json + frames.csv)
     *        Directory bundles (<target>/<run>/bundle_meta.json + samples.csv)
     *        and bundles sitting directly in calibration_runs/ convert the
     *        same way. Existing v3 recording folders are ignored, and
     *        calibration_runs/backups/ is left alone (archived-away runs
     *        are not resurrected). Originals are never overwritten, moved,
     *        or deleted; a run whose <run>_v3/ already holds a complete v3
     *        recording is skipped, and a <run>_v3/ that exists but is not a
     *        complete recording is reported as failed and left untouched.
     *
     *        Per-run failures never abort the batch; they land in the
     *        report. Returns false only when the scan itself cannot run
     *        (empty robotDir, or calibration_runs/ exists but cannot be
     *        listed); a robot with no calibration_runs/ yet is a successful
     *        empty report.
     */
    bool ConvertAllLegacyRuns(const std::string& robotDir, LegacyConvertReport& outReport,
                              std::string* err);
}
