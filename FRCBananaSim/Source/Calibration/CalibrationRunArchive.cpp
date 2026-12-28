#include "Calibration/CalibrationRunArchive.h"

#include <algorithm>
#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        std::string CurrentUtcStampCompact()
        {
            const auto now = std::chrono::system_clock::now();
            const auto t = std::chrono::system_clock::to_time_t(now);
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
            std::tm tmUtc{};
#ifdef _WIN32
            gmtime_s(&tmUtc, &t);
#else
            gmtime_r(&t, &tmUtc);
#endif
            std::ostringstream oss;
            oss << std::put_time(&tmUtc, "%Y%m%d_%H%M%S") << "_" << std::setw(3) << std::setfill('0') << ms;
            return oss.str();
        }
    } // namespace

    std::string CalibrationRunArchive::SanitizeTargetId(const std::string& targetId)
    {
        std::string out;
        out.reserve(targetId.size());
        for (char c : targetId)
        {
            const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                            (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
            out.push_back(ok ? c : '_');
        }
        while (out.find("..") != std::string::npos)
        {
            out.replace(out.find(".."), 2, "__");
        }
        if (!out.empty() && out.front() == '.') out.front() = '_';
        return out.empty() ? std::string("default") : out;
    }

    RunReliabilityAssessment CalibrationRunArchive::EvaluateReliability(size_t runCount)
    {
        RunReliabilityAssessment res;
        res.activeRunCount = runCount;
        if (runCount == 0)
        {
            res.tier = RunReliabilityTier::None;
            res.message = "No archived runs for this target yet (0/3 minimum).";
        }
        else if (runCount < 3)
        {
            res.tier = RunReliabilityTier::ImportantWarning;
            res.message = "IMPORTANT WARNING: Only " + std::to_string(runCount) +
                          "/3 runs collected — fit may overfit or be poorly conditioned.";
        }
        else if (runCount < 5)
        {
            res.tier = RunReliabilityTier::Warning;
            res.message = "WARNING: " + std::to_string(runCount) +
                          "/5 runs collected — moderate reliability; 5+ recommended.";
        }
        else if (runCount < 10)
        {
            res.tier = RunReliabilityTier::Notice;
            res.message = "Notice: " + std::to_string(runCount) +
                          "/10 runs collected — 10+ recommended for tight uncertainty.";
        }
        else
        {
            res.tier = RunReliabilityTier::HighConfidence;
            res.message = "High reliability (" + std::to_string(runCount) + " runs archived).";
        }
        return res;
    }

    RunReliabilityAssessment CalibrationRunArchive::EvaluateReliabilityForTest(
        const std::vector<ArchivedRunEntry>& entries,
        const std::string& testId,
        LogTestType testType)
    {
        size_t count = 0;
        for (const auto& e : entries)
        {
            const bool match = !testId.empty() ? (e.testId == testId)
                                               : (e.testType == testType);
            if (match) ++count;
        }
        RunReliabilityAssessment res = EvaluateReliability(count);
        const std::string label = !testId.empty()
            ? testId
            : LogBundleImporter::TestTypeToString(testType);
        res.message = label + ": " + res.message;
        return res;
    }

    bool CalibrationRunArchive::SaveRun(
        const std::filesystem::path& robotDir,
        const std::string& targetId,
        const CalibrationLogBundle& bundle,
        std::filesystem::path* outSavedPath,
        std::string* outError)
    {
        if (robotDir.empty())
        {
            if (outError) *outError = "Robot directory is empty.";
            return false;
        }
        // ListRuns only surfaces v3 runs; refuse to archive anything else
        // instead of writing a file that is silently invisible afterwards.
        if (bundle.schemaVersion != "3.0.0")
        {
            if (outError) *outError = "Only v3 recording bundles can be archived (got schemaVersion '" +
                                      bundle.schemaVersion + "').";
            return false;
        }
        const std::string safeTarget = SanitizeTargetId(targetId);
        const std::filesystem::path targetDir = robotDir / "calibration_runs" / safeTarget;
        std::error_code ec;
        std::filesystem::create_directories(targetDir, ec);
        if (ec)
        {
            if (outError) *outError = "Failed to create archive folder: " + ec.message();
            return false;
        }

        const std::string baseTag = bundle.testId.empty()
            ? LogBundleImporter::TestTypeToString(bundle.testType)
            : SanitizeTargetId(bundle.testId);
        std::filesystem::path dst = targetDir / (CurrentUtcStampCompact() + "_" + baseTag + ".json");
        int disambig = 1;
        while (std::filesystem::exists(dst, ec))
        {
            dst = targetDir / (CurrentUtcStampCompact() + "_" + baseTag + "_" + std::to_string(disambig++) + ".json");
        }

        const std::filesystem::path tmp = dst.string() + ".tmp";
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out.is_open())
        {
            if (outError) *outError = "Failed to open archive file for write.";
            return false;
        }
        out << LogBundleImporter::ToJsonString(bundle);
        out.close();
        if (!out.good())
        {
            if (outError) *outError = "Failed while writing archive JSON.";
            return false;
        }

        std::filesystem::rename(tmp, dst, ec);
        if (ec)
        {
            std::filesystem::remove(tmp, ec);
            if (outError) *outError = "Failed atomic rename of archived run: " + ec.message();
            return false;
        }
        if (outSavedPath) *outSavedPath = dst;
        return true;
    }

    std::vector<ArchivedRunEntry> CalibrationRunArchive::ListRuns(
        const std::filesystem::path& robotDir,
        const std::string& targetId)
    {
        std::vector<ArchivedRunEntry> entries;
        if (robotDir.empty()) return entries;

        const std::string safeTarget = SanitizeTargetId(targetId);
        const std::filesystem::path targetDir = robotDir / "calibration_runs" / safeTarget;
        std::error_code ec;
        if (!std::filesystem::exists(targetDir, ec)) return entries;

        for (const auto& entry : std::filesystem::directory_iterator(targetDir, ec))
        {
            if (!entry.is_regular_file() || entry.path().extension() != ".json") continue;
            CalibrationLogBundle b;
            // Only runs archived from v3 recordings; old v2 runs are ignored.
            if (!LogBundleImporter::LoadFromPath(entry.path().string(), b, nullptr) ||
                b.schemaVersion != "3.0.0") continue;
            ArchivedRunEntry item;
            item.runId = entry.path().stem().string();
            item.targetId = safeTarget;
            item.testId = b.testId;
            item.recordedAtUtc = b.recordedAtUtc;
            item.isSimulated = b.isSimulated;
            item.sampleCount = b.samples.size();
            item.testType = b.testType;
            item.filePath = entry.path();
            item.selectedForFit = true;
            entries.push_back(std::move(item));
        }

        std::sort(entries.begin(), entries.end(), [](const ArchivedRunEntry& a, const ArchivedRunEntry& b) {
            return a.runId > b.runId; // newest first
        });
        return entries;
    }

    std::vector<CalibrationLogBundle> CalibrationRunArchive::LoadSelectedBundles(
        const std::vector<ArchivedRunEntry>& entries,
        std::string* outError)
    {
        std::vector<CalibrationLogBundle> out;
        for (const auto& e : entries)
        {
            if (!e.selectedForFit) continue;
            CalibrationLogBundle b;
            std::string err;
            if (LogBundleImporter::LoadFromPath(e.filePath.string(), b, &err) &&
                b.schemaVersion == "3.0.0")
            {
                if (b.testId.empty()) b.testId = e.runId;
                out.push_back(std::move(b));
            }
            else if (outError)
            {
                *outError = err;
            }
        }
        return out;
    }

    bool CalibrationRunArchive::MoveRunsToBackup(
        const std::filesystem::path& robotDir,
        const std::string& targetId,
        const std::vector<std::filesystem::path>& runPaths,
        std::filesystem::path* outBackupDir,
        std::string* outError)
    {
        if (runPaths.empty()) return true;
        const std::string safeTarget = SanitizeTargetId(targetId);
        std::filesystem::path backupRoot = robotDir / "calibration_runs" / "backups" / CurrentUtcStampCompact() / safeTarget;
        std::error_code ec;
        std::filesystem::create_directories(backupRoot, ec);
        if (ec)
        {
            if (outError) *outError = "Failed to create backup directory: " + ec.message();
            return false;
        }

        for (const auto& src : runPaths)
        {
            if (!std::filesystem::exists(src, ec)) continue;
            const std::filesystem::path dst = backupRoot / src.filename();
            std::filesystem::rename(src, dst, ec);
            if (ec)
            {
                if (outError) *outError = "Failed moving run to backup: " + ec.message();
                return false;
            }
        }
        if (outBackupDir) *outBackupDir = backupRoot;
        return true;
    }

    bool CalibrationRunArchive::ArchiveAllTargetRunsToBackup(
        const std::filesystem::path& robotDir,
        const std::string& targetId,
        std::filesystem::path* outBackupDir,
        std::string* outError)
    {
        const auto runs = ListRuns(robotDir, targetId);
        std::vector<std::filesystem::path> paths;
        paths.reserve(runs.size());
        for (const auto& r : runs) paths.push_back(r.filePath);
        return MoveRunsToBackup(robotDir, targetId, paths, outBackupDir, outError);
    }

    bool CalibrationRunArchive::ArchiveAllRobotRunsToBackup(
        const std::filesystem::path& robotDir,
        std::filesystem::path* outBackupDir,
        std::string* outError)
    {
        if (robotDir.empty())
        {
            if (outError) *outError = "Robot directory is empty.";
            return false;
        }
        const std::filesystem::path runsRoot = robotDir / "calibration_runs";
        std::error_code ec;
        if (!std::filesystem::exists(runsRoot, ec))
        {
            if (outBackupDir) *outBackupDir = runsRoot / "backups";
            return true;
        }
        const std::filesystem::path backupBatch = runsRoot / "backups" / CurrentUtcStampCompact();
        for (const auto& targetEntry : std::filesystem::directory_iterator(runsRoot, ec))
        {
            if (!targetEntry.is_directory() || targetEntry.path().filename() == "backups") continue;
            const std::filesystem::path dstDir = backupBatch / targetEntry.path().filename();
            for (const auto& fileEntry : std::filesystem::directory_iterator(targetEntry.path(), ec))
            {
                if (!fileEntry.is_regular_file() || fileEntry.path().extension() != ".json") continue;
                std::filesystem::create_directories(dstDir, ec);
                if (ec)
                {
                    if (outError) *outError = "Failed to create backup directory: " + ec.message();
                    return false;
                }
                std::filesystem::path dst = dstDir / fileEntry.path().filename();
                for (int suffix = 1; std::filesystem::exists(dst, ec); ++suffix)
                {
                    dst = dstDir / (fileEntry.path().stem().string() + "_" + std::to_string(suffix) + ".json");
                }
                std::filesystem::rename(fileEntry.path(), dst, ec);
                if (ec)
                {
                    if (outError) *outError = "Failed moving run to backup: " + ec.message();
                    return false;
                }
            }
        }
        if (outBackupDir) *outBackupDir = backupBatch;
        return true;
    }

    std::vector<BackupBatchEntry> CalibrationRunArchive::ListBackups(const std::filesystem::path& robotDir)
    {
        std::vector<BackupBatchEntry> out;
        if (robotDir.empty()) return out;
        const std::filesystem::path backupsRoot = robotDir / "calibration_runs" / "backups";
        std::error_code ec;
        if (!std::filesystem::exists(backupsRoot, ec)) return out;

        for (const auto& entry : std::filesystem::directory_iterator(backupsRoot, ec))
        {
            if (!entry.is_directory()) continue;
            size_t count = 0;
            for (const auto& sub : std::filesystem::recursive_directory_iterator(entry.path(), ec))
            {
                if (sub.is_regular_file() && sub.path().extension() == ".json") ++count;
            }
            if (count > 0)
            {
                BackupBatchEntry b;
                b.timestampId = entry.path().filename().string();
                b.batchDir = entry.path();
                b.runFileCount = count;
                out.push_back(std::move(b));
            }
        }
        std::sort(out.begin(), out.end(), [](const BackupBatchEntry& a, const BackupBatchEntry& b) {
            return a.timestampId > b.timestampId;
        });
        return out;
    }

    bool CalibrationRunArchive::RestoreBackupBatch(
        const std::filesystem::path& robotDir,
        const std::string& timestampId,
        const std::string& filterTargetId,
        size_t* outRestoredCount,
        std::string* outError)
    {
        if (timestampId.empty() || timestampId.find('/') != std::string::npos ||
            timestampId.find('\\') != std::string::npos || timestampId.find("..") != std::string::npos)
        {
            if (outError) *outError = "Invalid backup batch id.";
            return false;
        }
        const std::filesystem::path batchDir = robotDir / "calibration_runs" / "backups" / timestampId;
        std::error_code ec;
        if (!std::filesystem::exists(batchDir, ec))
        {
            if (outError) *outError = "Backup batch not found: " + batchDir.string();
            return false;
        }

        const std::string safeFilter = filterTargetId.empty() ? "" : SanitizeTargetId(filterTargetId);
        size_t restored = 0;

        for (const auto& targetSub : std::filesystem::directory_iterator(batchDir, ec))
        {
            if (!targetSub.is_directory()) continue;
            const std::string tName = targetSub.path().filename().string();
            if (!safeFilter.empty() && tName != safeFilter) continue;

            const std::filesystem::path restoreDstDir = robotDir / "calibration_runs" / tName;
            std::filesystem::create_directories(restoreDstDir, ec);

            for (const auto& fileEntry : std::filesystem::directory_iterator(targetSub.path(), ec))
            {
                if (!fileEntry.is_regular_file()) continue;
                std::filesystem::path dst = restoreDstDir / fileEntry.path().filename();
                for (int suffix = 1; std::filesystem::exists(dst, ec); ++suffix)
                {
                    dst = restoreDstDir / (fileEntry.path().stem().string() + "_restored" +
                                            (suffix == 1 ? std::string() : "_" + std::to_string(suffix)) + ".json");
                }
                if (std::filesystem::copy_file(fileEntry.path(), dst, ec)) ++restored;
            }
        }

        if (outRestoredCount) *outRestoredCount = restored;
        return true;
    }
}
