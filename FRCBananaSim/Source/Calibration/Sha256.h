/**
 * @file Sha256.h
 * @brief FIPS 180-4 SHA-256 digest and canonical JSON hashing helpers for calibration staleness detection.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <nlohmann/json.hpp>

namespace FRCBananaSim::Calibration
{
    /**
     * @brief Computes lowercase 64-char hexadecimal SHA-256 digest of a raw byte buffer.
     */
    std::string ComputeSha256Hex(const uint8_t* data, size_t size);

    /**
     * @brief Computes lowercase 64-char hexadecimal SHA-256 digest of a string/byte view.
     */
    std::string ComputeSha256Hex(std::string_view text);

    /**
     * @brief Computes SHA-256 digest of a canonical compact sorted JSON serialization.
     *
     * Key-order and whitespace invariant across CRLF/LF and formatting differences.
     */
    std::string ComputeCanonicalJsonSha256(const nlohmann::json& json);

    /**
     * @brief Computes raw file SHA-256, or returns empty string if unreadable.
     */
    std::string ComputeFileRawSha256(const std::string& filepath);

    /**
     * @brief Reads a JSON file and returns its canonical JSON SHA-256, falling back to raw bytes if non-JSON.
     */
    std::string ComputeFileCanonicalSha256(const std::string& filepath);
}
