/**
 * @file ChunkTransfer.h
 * @brief Chunked bundle transfer framing + SHA-256 verified reassembly.
 *
 * Moved out of the deleted CalibrationProtocol (BananaSimRecorder P1): the
 * /BananaSim v3 protocol reuses the same 16 KiB ChunkFrame wire format and
 * ChunkReassembler for the final recording bundle on
 * /BananaSim/Transfer/{Meta,Chunk}. The payload itself is opaque here;
 * callers interpret the verified bytes (see BananaSimStreamClient).
 */

#pragma once

#include "Calibration/LogBundleImporter.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace FRCBananaSim::Calibration
{
    /**
     * @struct BundleTransferMeta
     * @brief Metadata published on /BananaSim/Transfer/Meta before chunks.
     *
     * Parsing is tolerant: v3 fields (recordingId) and the legacy v2 fields
     * (subsystem/testId/isSimulated/testType) are all optional on the wire;
     * bundleId, sha256, totalBytes and numChunks are what verification needs.
     */
    struct BundleTransferMeta
    {
        std::string bundleId;
        uint32_t bundleSeq = 0;
        uint32_t recordingId = 0;   ///< v3: recording this bundle finalizes (0 = unspecified)
        std::string robotName;
        std::string subsystem;      ///< Legacy v2 only; empty for v3 bundles.
        std::string testId;         ///< Legacy v2 only; empty for v3 bundles.
        bool isSimulated = false;   ///< Legacy v2 only.
        LogTestType testType = LogTestType::Unknown; ///< Legacy v2 only.
        uint64_t totalBytes = 0;
        uint32_t chunkSize = 16384;
        uint32_t numChunks = 0;
        std::string sha256;
        uint64_t sampleCount = 0;   ///< Frame/sample count in the payload, when the sender knows it.
        // v3 recorder bundle extras (all optional on the wire):
        std::string label;
        std::vector<std::string> active;
        uint32_t firstSeq = 0;
        uint32_t lastSeq = 0;
        bool truncated = false;     ///< Ring buffer evicted some frames; gaps remain after verify.
    };

    std::string BundleMetaToJsonString(const BundleTransferMeta& meta);
    bool BundleMetaFromJsonString(
        std::string_view text,
        BundleTransferMeta& outMeta,
        std::string* outError = nullptr);

    /**
     * @struct ChunkFrame
     * @brief One chunk of a bundle payload.
     *
     * Wire format (little-endian): u32 bundleSeq | u32 chunkIndex |
     * u32 numChunks | u32 payloadBytes | payload[payloadBytes].
     */
    struct ChunkFrame
    {
        uint32_t bundleSeq = 0;
        uint32_t chunkIndex = 0;
        uint32_t numChunks = 0;
        std::vector<uint8_t> payload;
    };

    std::vector<uint8_t> EncodeChunkFrame(
        uint32_t bundleSeq,
        uint32_t chunkIndex,
        uint32_t numChunks,
        const uint8_t* data,
        size_t size);

    bool DecodeChunkFrame(
        const uint8_t* raw,
        size_t rawSize,
        ChunkFrame& outFrame,
        std::string* outError = nullptr);

    /**
     * @class ChunkReassembler
     * @brief Collects ChunkFrames for one bundle and verifies SHA-256.
     *
     * Duplicate chunks are accepted (re-requesting a bundle resends every
     * chunk; already-received chunks simply overwrite themselves), which is
     * what makes whole-bundle retry a valid missing-chunk recovery.
     */
    class ChunkReassembler
    {
    public:
        void Reset(const BundleTransferMeta& meta);
        void Clear();

        bool AcceptChunk(const ChunkFrame& frame, std::string* outError = nullptr);

        bool IsComplete() const;
        bool HasMeta() const { return m_hasMeta; }
        uint32_t GetReceivedChunkCount() const { return m_receivedCount; }
        std::vector<uint32_t> GetMissingChunks() const;
        const BundleTransferMeta& GetMeta() const { return m_meta; }

        /**
         * @brief Assembles the payload and verifies byte count + SHA-256.
         * @return false (with reason) when incomplete or verification fails;
         *         nothing is returned as verified on failure.
         */
        bool VerifyAndAssemble(std::string& outPayload, std::string* outError = nullptr) const;

        /**
         * @brief Legacy v2 payloads only: verify, then parse the payload as
         *        a CalibrationLogBundle JSON and check the sample count.
         */
        bool VerifyAndAssembleBundle(CalibrationLogBundle& outBundle, std::string* outError = nullptr) const;

    private:
        BundleTransferMeta m_meta;
        bool m_hasMeta = false;
        std::vector<std::vector<uint8_t>> m_chunks;
        std::vector<uint8_t> m_received;
        uint32_t m_receivedCount = 0;
    };
}
