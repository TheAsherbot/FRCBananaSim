/**
 * @file CalibrationRunArchive.h
 * @brief Per-robot offline calibration run archive, non-destructive backup/restore, and reliability thresholds.
 *
 * Stores bundles under <robotDir>/calibration_runs/<target_id>/<run_file>.json.
 * "Erasing" runs NEVER deletes files; instead moves them to
 * <robotDir>/calibration_runs/backups/<timestamp>/<target_id>/ so they can always be restored.
 */

#pragma once

#include "Calibration/LogBundleImporter.h"

#include <filesystem>
#include <string>
#include <vector>

namespace FRCBananaSim::Calibration
{
    enum class RunReliabilityTier
    {
        None = 0,          ///< 0 runs
        ImportantWarning,  ///< 1..2 runs (< 3)
        Warning,           ///< 3..4 runs (< 5)
        Notice,            ///< 5..9 runs (< 10)
        HighConfidence     ///< >= 10 runs
    };

    struct RunReliabilityAssessment
    {
        RunReliabilityTier tier = RunReliabilityTier::None;
        size_t activeRunCount = 0;
        std::string message;
    };

    struct ArchivedRunEntry
    {
        std::string runId;
        std::string targetId;
        std::string testId;
        std::string recordedAtUtc;
        bool isSimulated = false;
        size_t sampleCount = 0;
        LogTestType testType = LogTestType::Unknown;
        std::filesystem::path filePath;
        bool selectedForFit = true;
    };

    struct BackupBatchEntry
    {
        std::string timestampId;
        std::filesystem::path batchDir;
        size_t runFileCount = 0;
    };

    class CalibrationRunArchive
    {
    public:
        /**
         * @brief Sanitizes a target id (e.g. "mechanisms.Shooter") into a safe folder name.
         */
        static std::string SanitizeTargetId(const std::string& targetId);

        /**
         * @brief Evaluates reliability thresholds (<3 ImportantWarning, <5 Warning, <10 Notice, >=10 HighConfidence).
         */
        static RunReliabilityAssessment EvaluateReliability(size_t runCount);

        /**
         * @brief Reliability for ONE registered test: counts only archived
         * runs whose testId matches (empty testId falls back to testType).
         * Runs of other tests never raise this test's confidence.
         */
        static RunReliabilityAssessment EvaluateReliabilityForTest(
            const std::vector<ArchivedRunEntry>& entries,
            const std::string& testId,
            LogTestType testType);

        /**
         * @brief Saves a bundle to <robotDir>/calibration_runs/<target_id>/<run>.json and returns the path.
         */
        static bool SaveRun(
            const std::filesystem::path& robotDir,
            const std::string& targetId,
            const CalibrationLogBundle& bundle,
            std::filesystem::path* outSavedPath = nullptr,
            std::string* outError = nullptr);

        /**
         * @brief Lists all active archived runs for a target under <robotDir>/calibration_runs/<target_id>/.
         */
        static std::vector<ArchivedRunEntry> ListRuns(
            const std::filesystem::path& robotDir,
            const std::string& targetId);

        /**
         * @brief Loads full bundles from the selected archived entries.
         */
        static std::vector<CalibrationLogBundle> LoadSelectedBundles(
            const std::vector<ArchivedRunEntry>& entries,
            std::string* outError = nullptr);

        /**
         * @brief Non-destructively moves specified run files into <robotDir>/calibration_runs/backups/<timestamp>/<target_id>/.
         */
        static bool MoveRunsToBackup(
            const std::filesystem::path& robotDir,
            const std::string& targetId,
            const std::vector<std::filesystem::path>& runPaths,
            std::filesystem::path* outBackupDir = nullptr,
            std::string* outError = nullptr);

        /**
         * @brief Non-destructively moves ALL active runs for a target into a timestamped backup folder.
         */
        static bool ArchiveAllTargetRunsToBackup(
            const std::filesystem::path& robotDir,
            const std::string& targetId,
            std::filesystem::path* outBackupDir = nullptr,
            std::string* outError = nullptr);

        /**
         * @brief Non-destructively moves ALL active runs for every target into one timestamped backup folder.
         */
        static bool ArchiveAllRobotRunsToBackup(
            const std::filesystem::path& robotDir,
            std::filesystem::path* outBackupDir = nullptr,
            std::string* outError = nullptr);

        /**
         * @brief Lists available timestamped backup batches under <robotDir>/calibration_runs/backups/.
         */
        static std::vector<BackupBatchEntry> ListBackups(const std::filesystem::path& robotDir);

        /**
         * @brief Copies all run files (or those for a specific target if targetId non-empty) from a backup batch
         *        back into <robotDir>/calibration_runs/<target_id>/. Backup files are never deleted.
         */
        static bool RestoreBackupBatch(
            const std::filesystem::path& robotDir,
            const std::string& timestampId,
            const std::string& filterTargetId = "",
            size_t* outRestoredCount = nullptr,
            std::string* outError = nullptr);
    };
}
