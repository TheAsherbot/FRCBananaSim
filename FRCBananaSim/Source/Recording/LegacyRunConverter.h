/**
 * @file LegacyRunConverter.h
 * @brief Converts v2 calibration bundles (calibration_runs JSON bundles or
 *        bundle directories) to v3 Recordings in memory. Originals are
 *        never modified; saving the converted copy is the user's choice.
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

#include <string>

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
}
