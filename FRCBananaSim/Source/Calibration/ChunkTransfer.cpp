#include "Calibration/ChunkTransfer.h"

#include "Calibration/Sha256.h"

#include <nlohmann/json.hpp>

namespace FRCBananaSim::Calibration
{
    namespace
    {
        void SetError(std::string* outError, const std::string& message)
        {
            if (outError) *outError = message;
        }

        void WriteU32LE(std::vector<uint8_t>& out, uint32_t value)
        {
            out.push_back(static_cast<uint8_t>(value & 0xFFu));
            out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFu));
            out.push_back(static_cast<uint8_t>((value >> 16) & 0xFFu));
            out.push_back(static_cast<uint8_t>((value >> 24) & 0xFFu));
        }

        uint32_t ReadU32LE(const uint8_t* p)
        {
            return static_cast<uint32_t>(p[0]) |
                   (static_cast<uint32_t>(p[1]) << 8) |
                   (static_cast<uint32_t>(p[2]) << 16) |
                   (static_cast<uint32_t>(p[3]) << 24);
        }
    } // namespace

    std::string BundleMetaToJsonString(const BundleTransferMeta& meta)
    {
        nlohmann::json j{
            {"bundleId", meta.bundleId},
            {"bundleSeq", meta.bundleSeq},
            {"recordingId", meta.recordingId},
            {"robotName", meta.robotName},
            {"totalBytes", meta.totalBytes},
            {"chunkSize", meta.chunkSize},
            {"numChunks", meta.numChunks},
            {"sha256", meta.sha256},
            {"sampleCount", meta.sampleCount}};
        if (!meta.subsystem.empty()) j["subsystem"] = meta.subsystem;
        if (!meta.testId.empty()) j["testId"] = meta.testId;
        if (meta.isSimulated) j["isSimulated"] = true;
        if (meta.testType != LogTestType::Unknown)
        {
            j["testType"] = LogBundleImporter::TestTypeToString(meta.testType);
        }
        return j.dump();
    }

    bool BundleMetaFromJsonString(
        std::string_view text,
        BundleTransferMeta& outMeta,
        std::string* outError)
    {
        auto j = nlohmann::json::parse(text.begin(), text.end(), nullptr, false);
        if (j.is_discarded() || !j.is_object())
        {
            SetError(outError, "Invalid JSON bundle metadata.");
            return false;
        }
        outMeta = BundleTransferMeta{};
        outMeta.bundleId = j.value("bundleId", std::string{});
        outMeta.bundleSeq = j.value("bundleSeq", uint32_t{0});
        outMeta.recordingId = j.value("recordingId", uint32_t{0});
        outMeta.robotName = j.value("robotName", std::string{});
        outMeta.subsystem = j.value("subsystem", std::string{});
        outMeta.testId = j.value("testId", std::string{});
        outMeta.isSimulated = j.value("isSimulated", false);
        outMeta.testType = LogBundleImporter::ParseTestType(j.value("testType", std::string{}));
        outMeta.totalBytes = j.value("totalBytes", uint64_t{0});
        outMeta.chunkSize = j.value("chunkSize", uint32_t{16384});
        outMeta.numChunks = j.value("numChunks", uint32_t{0});
        outMeta.sha256 = j.value("sha256", std::string{});
        outMeta.sampleCount = j.value("sampleCount", j.value("frameCount", uint64_t{0}));
        outMeta.label = j.value("label", std::string{});
        if (j.contains("active") && j["active"].is_array())
        {
            for (const auto& a : j["active"])
            {
                if (a.is_string()) outMeta.active.push_back(a.get<std::string>());
            }
        }
        if (j.contains("firstSeq") && j["firstSeq"].is_number_unsigned())
            outMeta.firstSeq = j["firstSeq"].get<uint32_t>();
        if (j.contains("lastSeq") && j["lastSeq"].is_number_unsigned())
            outMeta.lastSeq = j["lastSeq"].get<uint32_t>();
        outMeta.truncated = j.value("truncated", false);
        if (outMeta.sha256.empty() || outMeta.numChunks == 0)
        {
            SetError(outError, "Bundle metadata is missing sha256 or numChunks; cannot verify a transfer without them.");
            return false;
        }
        return true;
    }

    std::vector<uint8_t> EncodeChunkFrame(
        uint32_t bundleSeq,
        uint32_t chunkIndex,
        uint32_t numChunks,
        const uint8_t* data,
        size_t size)
    {
        std::vector<uint8_t> out;
        out.reserve(16 + size);
        WriteU32LE(out, bundleSeq);
        WriteU32LE(out, chunkIndex);
        WriteU32LE(out, numChunks);
        WriteU32LE(out, static_cast<uint32_t>(size));
        if (data && size > 0)
        {
            out.insert(out.end(), data, data + size);
        }
        return out;
    }

    bool DecodeChunkFrame(
        const uint8_t* raw,
        size_t rawSize,
        ChunkFrame& outFrame,
        std::string* outError)
    {
        if (!raw || rawSize < 16)
        {
            SetError(outError, "Chunk frame too small (<16 bytes).");
            return false;
        }
        outFrame.bundleSeq = ReadU32LE(raw + 0);
        outFrame.chunkIndex = ReadU32LE(raw + 4);
        outFrame.numChunks = ReadU32LE(raw + 8);
        const uint32_t payloadBytes = ReadU32LE(raw + 12);
        if (rawSize != 16 + static_cast<size_t>(payloadBytes))
        {
            SetError(outError, "Chunk frame byte count mismatch.");
            return false;
        }
        if (outFrame.numChunks == 0 || outFrame.chunkIndex >= outFrame.numChunks)
        {
            SetError(outError, "Chunk frame index out of bounds.");
            return false;
        }
        outFrame.payload.assign(raw + 16, raw + 16 + payloadBytes);
        return true;
    }

    void ChunkReassembler::Reset(const BundleTransferMeta& meta)
    {
        m_meta = meta;
        m_hasMeta = true;
        m_chunks.assign(meta.numChunks, {});
        m_received.assign(meta.numChunks, 0);
        m_receivedCount = 0;
    }

    void ChunkReassembler::Clear()
    {
        m_meta = BundleTransferMeta{};
        m_hasMeta = false;
        m_chunks.clear();
        m_received.clear();
        m_receivedCount = 0;
    }

    bool ChunkReassembler::AcceptChunk(const ChunkFrame& frame, std::string* outError)
    {
        if (!m_hasMeta)
        {
            SetError(outError, "Chunk received before bundle metadata.");
            return false;
        }
        if (frame.bundleSeq != m_meta.bundleSeq)
        {
            SetError(outError, "Chunk bundle sequence mismatch.");
            return false;
        }
        if (frame.numChunks != m_meta.numChunks || frame.chunkIndex >= m_meta.numChunks)
        {
            SetError(outError, "Chunk index or total chunk count mismatch.");
            return false;
        }
        if (m_received[frame.chunkIndex] == 0)
        {
            m_received[frame.chunkIndex] = 1;
            ++m_receivedCount;
        }
        m_chunks[frame.chunkIndex] = frame.payload;
        return true;
    }

    bool ChunkReassembler::IsComplete() const
    {
        return m_hasMeta && m_meta.numChunks > 0 && m_receivedCount == m_meta.numChunks;
    }

    std::vector<uint32_t> ChunkReassembler::GetMissingChunks() const
    {
        std::vector<uint32_t> missing;
        for (uint32_t i = 0; i < m_received.size(); ++i)
        {
            if (m_received[i] == 0)
            {
                missing.push_back(i);
            }
        }
        return missing;
    }

    bool ChunkReassembler::VerifyAndAssemble(std::string& outPayload, std::string* outError) const
    {
        if (!IsComplete())
        {
            SetError(outError, "Bundle transfer incomplete: missing chunks remain.");
            return false;
        }

        std::string payload;
        payload.reserve(static_cast<size_t>(m_meta.totalBytes));
        for (const auto& chunk : m_chunks)
        {
            payload.append(reinterpret_cast<const char*>(chunk.data()), chunk.size());
        }

        if (payload.size() != m_meta.totalBytes)
        {
            SetError(outError, "Reassembled bundle byte count mismatch.");
            return false;
        }

        const std::string actualSha = ComputeSha256Hex(payload);
        if (actualSha != m_meta.sha256)
        {
            SetError(outError, "Reassembled bundle SHA-256 verification failed.");
            return false;
        }

        outPayload = std::move(payload);
        return true;
    }

    bool ChunkReassembler::VerifyAndAssembleBundle(
        CalibrationLogBundle& outBundle, std::string* outError) const
    {
        std::string jsonPayload;
        if (!VerifyAndAssemble(jsonPayload, outError))
        {
            return false;
        }

        std::string parseErr;
        if (!LogBundleImporter::LoadFromJsonString(jsonPayload, outBundle, &parseErr))
        {
            SetError(outError, "Reassembled bundle JSON failed validation: " + parseErr);
            return false;
        }

        if (m_meta.sampleCount != 0 && outBundle.samples.size() != m_meta.sampleCount)
        {
            SetError(outError, "Reassembled bundle sample count mismatch.");
            return false;
        }
        return true;
    }
}
