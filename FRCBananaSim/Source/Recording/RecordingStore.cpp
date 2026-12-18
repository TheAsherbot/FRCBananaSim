/**
 * @file RecordingStore.cpp
 * @brief Atomic recording.json + frames.csv write/read (see RecordingStore.h).
 */

#include "Recording/RecordingStore.h"

#include "Recording/FrameCodec.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <sstream>
#include <unordered_map>

namespace FRCBananaSim::Recording
{
    namespace
    {
        namespace fs = std::filesystem;

        std::string FormatDouble(double v, const char* fmt)
        {
            char buf[64];
            std::snprintf(buf, sizeof(buf), fmt, v);
            return buf;
        }

        bool WriteFileAtomic(const fs::path& target, const std::string& content, std::string* err)
        {
            const fs::path tmp = target.string() + ".tmp";
            {
                std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
                if (!out.is_open())
                {
                    if (err) *err = "failed to open temp file for write: " + tmp.string();
                    return false;
                }
                out << content;
                out.close();
                if (!out.good())
                {
                    std::error_code ec;
                    fs::remove(tmp, ec);
                    if (err) *err = "failed writing temp file: " + tmp.string();
                    return false;
                }
            }
            std::error_code ec;
            fs::rename(tmp, target, ec);
            if (ec)
            {
                std::error_code removeEc;
                fs::remove(tmp, removeEc);
                if (err) *err = "failed atomic rename to " + target.string() + ": " + ec.message();
                return false;
            }
            return true;
        }

        std::vector<std::string> SplitCsvLine(const std::string& line)
        {
            std::vector<std::string> cols;
            std::string cur;
            for (char c : line)
            {
                if (c == ',')
                {
                    cols.push_back(cur);
                    cur.clear();
                }
                else if (c != '\r')
                {
                    cur.push_back(c);
                }
            }
            cols.push_back(cur);
            return cols;
        }

        // Empty cell = NaN (missing). Returns false on a malformed number.
        bool ParseCell(const std::string& cell, double& out)
        {
            if (cell.empty())
            {
                out = std::numeric_limits<double>::quiet_NaN();
                return true;
            }
            try
            {
                size_t idx = 0;
                out = std::stod(cell, &idx);
                return idx == cell.size();
            }
            catch (...)
            {
                return false;
            }
        }
    }

    bool SaveRecording(const std::string& dir, const Recording& recording, std::string* err)
    {
        std::error_code ec;
        fs::create_directories(dir, ec);
        if (ec)
        {
            if (err) *err = "failed to create recording directory " + dir + ": " + ec.message();
            return false;
        }

        // frames.csv first, recording.json last (commit marker).
        const auto keys = recording.schema.QualifiedChannelKeys();
        std::ostringstream csv;
        csv << "t,seq,mode,matchTimeS,recordingId";
        for (const auto& k : keys) csv << ',' << k;
        csv << '\n';
        const float nan = std::numeric_limits<float>::quiet_NaN();
        for (const Frame& f : recording.frames)
        {
            csv << FormatDouble(f.fpgaTimeS, "%.17g") << ',' << f.seq << ','
                << static_cast<unsigned>(f.flags) << ','
                << FormatDouble(f.matchTimeS, "%.9g") << ',' << f.recordingId;
            for (size_t i = 0; i < keys.size(); ++i)
            {
                const float v = i < f.values.size() ? f.values[i] : nan;
                csv << ',';
                if (!std::isnan(v)) csv << FormatDouble(v, "%.9g");
            }
            csv << '\n';
        }
        if (!WriteFileAtomic(fs::path(dir) / "frames.csv", csv.str(), err)) return false;

        nlohmann::json root;
        root["formatVersion"] = 3;
        root["label"] = recording.label;
        root["source"] = recording.source;
        root["robotDir"] = recording.robotDir;
        root["fieldPack"] = recording.fieldPack;
        root["recordedAtUtc"] = recording.recordedAtUtc;
        root["active"] = recording.active;
        root["bundleVerified"] = recording.bundleVerified;
        root["finalizedBy"] = recording.finalizedBy;
        root["clockOffsetS"] = recording.clockOffsetS;
        root["schema"] = nlohmann::json::parse(SchemaToJson(recording.schema));
        nlohmann::json gaps = nlohmann::json::array();
        for (const auto& g : recording.gaps)
        {
            gaps.push_back({ { "fromSeq", g.fromSeq }, { "toSeq", g.toSeq }, { "reason", g.reason } });
        }
        root["gaps"] = std::move(gaps);
        nlohmann::json events = nlohmann::json::array();
        for (const auto& e : recording.events)
        {
            events.push_back({ { "fpgaTimeS", e.fpgaTimeS }, { "text", e.text } });
        }
        root["events"] = std::move(events);

        return WriteFileAtomic(fs::path(dir) / "recording.json", root.dump(2) + "\n", err);
    }

    bool LoadRecording(const std::string& dir, Recording& out, std::string* err)
    {
        const fs::path metaPath = fs::path(dir) / "recording.json";
        const fs::path csvPath = fs::path(dir) / "frames.csv";
        std::error_code ec;
        if (!fs::exists(metaPath, ec) || !fs::exists(csvPath, ec))
        {
            if (err) *err = "recording directory missing recording.json or frames.csv: " + dir;
            return false;
        }

        Recording rec;
        try
        {
            std::ifstream metaIn(metaPath, std::ios::binary);
            if (!metaIn.is_open())
            {
                if (err) *err = "failed to open " + metaPath.string();
                return false;
            }
            nlohmann::json root;
            metaIn >> root;
            if (!root.is_object())
            {
                if (err) *err = "recording.json root is not an object";
                return false;
            }
            rec.label = root.value("label", "");
            rec.source = root.value("source", "calibration");
            rec.robotDir = root.value("robotDir", "");
            rec.fieldPack = root.value("fieldPack", "");
            rec.recordedAtUtc = root.value("recordedAtUtc", "");
            rec.bundleVerified = root.value("bundleVerified", false);
            rec.finalizedBy = root.value("finalizedBy", "");
            rec.clockOffsetS = root.value("clockOffsetS", 0.0);
            if (root.contains("active") && root["active"].is_array())
            {
                for (const auto& a : root["active"])
                {
                    if (a.is_string()) rec.active.push_back(a.get<std::string>());
                }
            }
            if (root.contains("gaps") && root["gaps"].is_array())
            {
                for (const auto& g : root["gaps"])
                {
                    if (!g.is_object()) continue;
                    GapSpan span;
                    span.fromSeq = g.value("fromSeq", 0u);
                    span.toSeq = g.value("toSeq", 0u);
                    span.reason = g.value("reason", "");
                    rec.gaps.push_back(std::move(span));
                }
            }
            if (root.contains("events") && root["events"].is_array())
            {
                for (const auto& e : root["events"])
                {
                    if (!e.is_object()) continue;
                    EventMarker marker;
                    marker.fpgaTimeS = e.value("fpgaTimeS", 0.0);
                    marker.text = e.value("text", "");
                    rec.events.push_back(std::move(marker));
                }
            }
            if (!root.contains("schema") || !root["schema"].is_object())
            {
                if (err) *err = "recording.json missing 'schema' object";
                return false;
            }
            if (!ParseSchemaJson(root["schema"].dump(), rec.schema, err)) return false;
        }
        catch (const std::exception& e)
        {
            if (err) *err = std::string("failed parsing recording.json: ") + e.what();
            return false;
        }

        std::ifstream csvIn(csvPath, std::ios::binary);
        if (!csvIn.is_open())
        {
            if (err) *err = "failed to open " + csvPath.string();
            return false;
        }
        std::string headerLine;
        if (!std::getline(csvIn, headerLine))
        {
            if (err) *err = "frames.csv is empty";
            return false;
        }
        const auto headers = SplitCsvLine(headerLine);
        std::unordered_map<std::string, size_t> colIdx;
        for (size_t i = 0; i < headers.size(); ++i) colIdx[headers[i]] = i;
        if (colIdx.find("t") == colIdx.end() || colIdx.find("seq") == colIdx.end())
        {
            if (err) *err = "frames.csv missing required 't'/'seq' columns";
            return false;
        }
        const auto keys = rec.schema.QualifiedChannelKeys();
        // Column index per channel, or -1 when the column is absent (-> NaN).
        std::vector<long> channelCols(keys.size(), -1);
        for (size_t i = 0; i < keys.size(); ++i)
        {
            auto it = colIdx.find(keys[i]);
            if (it != colIdx.end()) channelCols[i] = static_cast<long>(it->second);
        }

        const float nanF = std::numeric_limits<float>::quiet_NaN();
        std::string line;
        size_t row = 0;
        while (std::getline(csvIn, line))
        {
            ++row;
            if (line.empty() || line == "\r") continue;
            const auto cols = SplitCsvLine(line);
            if (cols.size() != headers.size())
            {
                if (err) *err = "frames.csv row " + std::to_string(row) + " column count mismatch";
                return false;
            }
            Frame f;
            double num = 0.0;
            if (!ParseCell(cols[colIdx["t"]], num) || std::isnan(num))
            {
                if (err) *err = "frames.csv row " + std::to_string(row) + " has invalid t";
                return false;
            }
            f.fpgaTimeS = num;
            if (!ParseCell(cols[colIdx["seq"]], num) || std::isnan(num) || num < 0)
            {
                if (err) *err = "frames.csv row " + std::to_string(row) + " has invalid seq";
                return false;
            }
            f.seq = static_cast<uint32_t>(num);
            auto readOptional = [&](const char* name, double& dst) -> bool {
                auto it = colIdx.find(name);
                if (it == colIdx.end()) return true;
                if (!ParseCell(cols[it->second], dst)) return false;
                if (std::isnan(dst)) dst = 0.0;
                return true;
            };
            double mode = 0.0, matchTime = 0.0, recordingId = 0.0;
            if (!readOptional("mode", mode) || !readOptional("matchTimeS", matchTime) ||
                !readOptional("recordingId", recordingId))
            {
                if (err) *err = "frames.csv row " + std::to_string(row) + " has malformed metadata column";
                return false;
            }
            f.flags = static_cast<uint8_t>(mode);
            f.matchTimeS = static_cast<float>(matchTime);
            f.recordingId = static_cast<uint32_t>(recordingId);
            f.values.assign(keys.size(), nanF);
            for (size_t i = 0; i < keys.size(); ++i)
            {
                if (channelCols[i] < 0) continue;
                double v = 0.0;
                if (!ParseCell(cols[static_cast<size_t>(channelCols[i])], v))
                {
                    if (err) *err = "frames.csv row " + std::to_string(row) +
                                    " has malformed value in column '" + keys[i] + "'";
                    return false;
                }
                f.values[i] = static_cast<float>(v);
            }
            rec.frames.push_back(std::move(f));
        }

        out = std::move(rec);
        return true;
    }
}
