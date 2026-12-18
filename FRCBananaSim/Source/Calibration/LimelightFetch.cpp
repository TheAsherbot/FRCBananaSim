/**
 * @file LimelightFetch.cpp
 * @brief Real-Limelight REST auto-fetch for the Calibration Configurator. See LimelightFetch.h.
 */

#include "Calibration/LimelightFetch.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace FRCBananaSim::Calibration
{
    namespace
    {
        using nlohmann::json;

        bool NumAt(const json& j, const char* key, double& out)
        {
            if (j.is_object() && j.contains(key) && j[key].is_number())
            {
                out = j[key].get<double>();
                return std::isfinite(out);
            }
            return false;
        }

        bool NumAny(const json& j, std::initializer_list<const char*> keys, double& out)
        {
            for (const char* k : keys)
            {
                if (NumAt(j, k, out)) return true;
            }
            return false;
        }

        // Depth-first search for any of `keys` with a numeric value (pipeline JSON nests
        // input settings differently across LimelightOS versions).
        bool FindNumDeep(const json& j, std::initializer_list<const char*> keys, double& out, int depth = 0)
        {
            if (depth > 6) return false;
            if (j.is_object())
            {
                if (NumAny(j, keys, out)) return true;
                for (const auto& [k, v] : j.items())
                {
                    (void)k;
                    if (FindNumDeep(v, keys, out, depth + 1)) return true;
                }
            }
            else if (j.is_array())
            {
                for (const auto& v : j)
                {
                    if (FindNumDeep(v, keys, out, depth + 1)) return true;
                }
            }
            return false;
        }

        bool FindStringDeep(const json& j, std::initializer_list<const char*> keys, std::string& out, int depth = 0)
        {
            if (depth > 6) return false;
            if (j.is_object())
            {
                for (const char* k : keys)
                {
                    if (j.contains(k) && j[k].is_string() && !j[k].get<std::string>().empty())
                    {
                        out = j[k].get<std::string>();
                        return true;
                    }
                }
                for (const auto& [k, v] : j.items())
                {
                    (void)k;
                    if (FindStringDeep(v, keys, out, depth + 1)) return true;
                }
            }
            else if (j.is_array())
            {
                for (const auto& v : j)
                {
                    if (FindStringDeep(v, keys, out, depth + 1)) return true;
                }
            }
            return false;
        }

        void FillSampleFromObject(const json& root, LimelightResultsSample& out)
        {
            double v = 0.0;
            if (NumAny(root, { "cl", "captureLatency", "capture_latency", "latency_capture", "cl_ms" }, v) && v > 0.0)
            {
                out.hasCl = true;
                out.clMs = v;
            }
            if (NumAny(root, { "tl", "pipelineLatency", "pipeline_latency", "latency_pipeline", "targetingLatency", "tl_ms" }, v) && v > 0.0)
            {
                out.hasTl = true;
                out.tlMs = v;
            }
            if (NumAny(root, { "fps", "FPS", "framerate", "frameRate", "pipelineFps", "pipeline_fps" }, v) && v > 0.0)
            {
                out.hasFps = true;
                out.fps = v;
            }
            // hw metrics array: [cpu_temp, cpu_usage, ram_pct, fps] (newer) — only trust
            // element 3 when it looks like an fps and no direct fps field was present.
            if (!out.hasFps && root.is_object() && root.contains("hw") && root["hw"].is_array()
                && root["hw"].size() >= 4 && root["hw"][3].is_number())
            {
                const double hwFps = root["hw"][3].get<double>();
                if (hwFps > 1.0 && hwFps < 1000.0)
                {
                    out.hasFps = true;
                    out.fps = hwFps;
                }
            }
            if (NumAny(root, { "hb", "heartbeat" }, v))
            {
                out.hasHeartbeat = true;
                out.heartbeat = v;
            }
            if (NumAny(root, { "pID", "pipelineID", "pipelineId", "pipelineIndex", "pipeline_index", "activePipeline", "pipeline" }, v))
            {
                out.pipelineIndex = static_cast<int>(std::llround(v));
            }
        }

        bool ParseSampleJson(const std::string& jsonText, LimelightResultsSample& out)
        {
            json root;
            try
            {
                root = json::parse(jsonText);
            }
            catch (...)
            {
                return false;
            }
            if (root.is_array() && !root.empty() && root[0].is_object()) root = root[0];
            if (!root.is_object()) return false;
            FillSampleFromObject(root, out);
            for (const char* wrap : { "Results", "results", "status", "data" })
            {
                if (root.contains(wrap) && root[wrap].is_object())
                {
                    FillSampleFromObject(root[wrap], out);
                }
            }
            return out.hasCl || out.hasTl || out.hasFps || out.hasHeartbeat || out.pipelineIndex >= 0;
        }
    } // namespace

    bool ParseLimelightResultsJson(const std::string& jsonText, LimelightResultsSample& out)
    {
        return ParseSampleJson(jsonText, out);
    }

    bool ParseLimelightStatusJson(const std::string& jsonText, LimelightResultsSample& out)
    {
        return ParseSampleJson(jsonText, out);
    }

    bool ParseLimelightPipelineJson(const std::string& jsonText, LimelightFetchedCalibration& out)
    {
        json root;
        try
        {
            root = json::parse(jsonText);
        }
        catch (...)
        {
            return false;
        }
        if (root.is_array() && !root.empty() && root[0].is_object()) root = root[0];
        if (!root.is_object()) return false;

        bool any = false;
        double v = 0.0;
        // Explicit millisecond spellings win; bare "exposure" is Limelight ticks of 0.01 ms.
        if (FindNumDeep(root, { "exposureTimeMs", "exposure_time_ms", "exposureMs", "exposure_ms" }, v) && v > 0.0)
        {
            out.hasExposure = true;
            out.exposureTimeMs = v;
            any = true;
        }
        else if (FindNumDeep(root, { "exposureTicks", "exposure_ticks", "exposure" }, v) && v > 0.0)
        {
            out.hasExposure = true;
            out.exposureTimeMs = v * 0.01;
            any = true;
        }
        if (FindNumDeep(root, { "gainDb", "gain_db", "sensorGainDb", "sensor_gain_db" }, v))
        {
            out.hasGain = true;
            out.gain = std::pow(10.0, v / 20.0);
            any = true;
        }
        else if (FindNumDeep(root, { "gain", "sensorGain", "sensor_gain" }, v) && v > 0.0)
        {
            out.hasGain = true;
            out.gain = v;
            if (v > 32.0)
            {
                out.warnings.push_back(
                    "Pipeline gain value " + std::to_string(v) +
                    " is above the sim gain-multiplier range; it will be clamped. Check the gain scale on your Limelight.");
            }
            any = true;
        }
        std::string name;
        if (FindStringDeep(root, { "name", "pipelineName", "desc" }, name))
        {
            out.pipelineName = name;
        }
        return any;
    }

    bool ParseLimelightNtReportJson(const std::string& jsonText, LimelightFetchedCalibration& out,
                                    std::string* outHost, std::string* outTable)
    {
        json root;
        try { root = json::parse(jsonText); } catch (...) { return false; }
        if (!root.is_object()) return false;
        bool any = false; double v = 0.0;
        if (NumAny(root, {"fps", "pipelineFps", "avgFps"}, v) && v > 0.0)
        { out.hasFps = true; out.fps = v; any = true; }
        double cl = 0.0, tl = 0.0;
        const bool hasCl = NumAny(root, {"cl", "captureLatencyMs", "avgClMs"}, cl);
        const bool hasTl = NumAny(root, {"tl", "pipelineLatencyMs", "avgTlMs"}, tl);
        if (hasCl || hasTl)
        { out.hasLatency = true; out.captureLatencyMs = hasCl ? cl : 0.0;
          out.pipelineLatencyMs = hasTl ? tl : 0.0; any = true; }
        std::string str;
        if (outHost && FindStringDeep(root, {"host", "limelightHost"}, str)) *outHost = str;
        if (outTable && FindStringDeep(root, {"table", "ntTable", "tableName"}, str)) *outTable = str;
        if (FindStringDeep(root, {"calFetchUrl", "calibrationFetchUrl"}, str))
            out.warnings.push_back("Season-code report cal fetch: " + str);
        return any;
    }

    // ------------------------------------------------------------------ HTTP GET
    bool LimelightHttpGet(
        const std::string& hostIn,
        int port,
        const std::string& path,
        int timeoutMs,
        std::string& outBody,
        int& outStatus,
        std::string* outError,
        const std::atomic<bool>* cancel)
    {
        auto cancelled = [&]() { return cancel && cancel->load(); };
        outBody.clear();
        outStatus = 0;
        std::string host = hostIn;
        // Accept "http://host", "host:5807", trailing slashes.
        if (host.rfind("http://", 0) == 0) host = host.substr(7);
        if (host.rfind("https://", 0) == 0) host = host.substr(8);
        while (!host.empty() && host.back() == '/') host.pop_back();
        if (const size_t colon = host.rfind(':'); colon != std::string::npos)
        {
            const std::string maybePort = host.substr(colon + 1);
            if (!maybePort.empty() && maybePort.find_first_not_of("0123456789") == std::string::npos)
            {
                port = std::stoi(maybePort);
                host = host.substr(0, colon);
            }
        }
        if (host.empty())
        {
            if (outError) *outError = "Empty Limelight host.";
            return false;
        }

#ifdef _WIN32
        WSADATA wsa{};
        static const bool wsaOk = (WSAStartup(MAKEWORD(2, 2), &wsa) == 0);
        if (!wsaOk)
        {
            if (outError) *outError = "Winsock startup failed.";
            return false;
        }
        using SocketT = SOCKET;
        const SocketT kInvalid = INVALID_SOCKET;
        auto closeSock = [](SocketT s) { ::closesocket(s); };
#else
        using SocketT = int;
        const SocketT kInvalid = -1;
        auto closeSock = [](SocketT s) { ::close(s); };
#endif

        const std::string portStr = std::to_string(port);
        struct ResolveState
        {
            std::mutex mutex;
            addrinfo* res = nullptr;
            int rc = -1;
            bool done = false;
            bool abandoned = false;
        };
        auto resolveState = std::make_shared<ResolveState>();
        std::thread([resolveState, host, portStr]() {
            addrinfo hints{};
            hints.ai_family = AF_UNSPEC;
            hints.ai_socktype = SOCK_STREAM;
            addrinfo* r = nullptr;
            const int rc = getaddrinfo(host.c_str(), portStr.c_str(), &hints, &r);
            std::lock_guard<std::mutex> lock(resolveState->mutex);
            if (resolveState->abandoned)
            {
                if (r) freeaddrinfo(r);
                return;
            }
            resolveState->res = r;
            resolveState->rc = rc;
            resolveState->done = true;
        }).detach();
        addrinfo* res = nullptr;
        {
            const auto resolveDeadline = std::chrono::steady_clock::now()
                + std::chrono::milliseconds(timeoutMs);
            for (;;)
            {
                {
                    std::lock_guard<std::mutex> lock(resolveState->mutex);
                    if (resolveState->done)
                    {
                        res = resolveState->res;
                        if (resolveState->rc != 0) res = nullptr;
                        break;
                    }
                }
                if (cancelled() || std::chrono::steady_clock::now() >= resolveDeadline)
                {
                    std::lock_guard<std::mutex> lock(resolveState->mutex);
                    resolveState->abandoned = true;
                    if (outError) *outError = cancelled()
                        ? "Fetch cancelled while resolving '" + host + "'."
                        : "Could not resolve '" + host + "' within " + std::to_string(timeoutMs)
                            + " ms. A renamed Limelight answers at <name>.local (e.g. limelight-main.local), "
                              "or enter its IP address (10.TE.AM.x) directly.";
                    return false;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
        }
        if (!res)
        {
            if (outError) *outError = "Could not resolve '" + host + "'. Check the address and that the Limelight is on this network.";
            return false;
        }

        SocketT sock = kInvalid;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        for (addrinfo* ai = res; ai && sock == kInvalid; ai = ai->ai_next)
        {
            SocketT s = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
            if (s == kInvalid) continue;
            // Non-blocking connect with timeout, then back to blocking with recv/send timeouts.
#ifdef _WIN32
            u_long nonBlock = 1;
            ::ioctlsocket(s, FIONBIO, &nonBlock);
#else
            const int flags = ::fcntl(s, F_GETFL, 0);
            ::fcntl(s, F_SETFL, flags | O_NONBLOCK);
#endif
            const int rc = ::connect(s, ai->ai_addr, static_cast<int>(ai->ai_addrlen));
            bool connected = (rc == 0);
            if (!connected)
            {
                fd_set wfds;
                FD_ZERO(&wfds);
#ifdef _WIN32
                FD_SET(s, &wfds);
#else
                FD_SET(s, &wfds);
#endif
                const auto remain = std::chrono::duration_cast<std::chrono::milliseconds>(
                    deadline - std::chrono::steady_clock::now());
                if (remain.count() > 0)
                {
                    timeval tv{};
                    tv.tv_sec = static_cast<long>(remain.count() / 1000);
                    tv.tv_usec = static_cast<long>((remain.count() % 1000) * 1000);
#ifdef _WIN32
                    connected = (::select(0, nullptr, &wfds, nullptr, &tv) > 0);
#else
                    connected = (::select(s + 1, nullptr, &wfds, nullptr, &tv) > 0);
#endif
                    if (connected)
                    {
                        int err = 0;
#ifdef _WIN32
                        int errLen = sizeof(err);
                        ::getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&err), &errLen);
#else
                        socklen_t errLen = sizeof(err);
                        ::getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &errLen);
#endif
                        connected = (err == 0);
                    }
                }
            }
            if (!connected)
            {
                closeSock(s);
                continue;
            }
#ifdef _WIN32
            u_long blocking = 0;
            ::ioctlsocket(s, FIONBIO, &blocking);
            DWORD tmo = static_cast<DWORD>(timeoutMs);
            ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&tmo), sizeof(tmo));
            ::setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&tmo), sizeof(tmo));
#else
            ::fcntl(s, F_SETFL, flags);
            timeval tv{};
            tv.tv_sec = timeoutMs / 1000;
            tv.tv_usec = (timeoutMs % 1000) * 1000;
            ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            ::setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#endif
            sock = s;
        }
        freeaddrinfo(res);
        if (sock == kInvalid)
        {
            if (outError) *outError = "Could not connect to " + host + ":" + portStr +
                " (unreachable or timed out). Is the Limelight powered and on this network?";
            return false;
        }

        const std::string request =
            "GET " + path + " HTTP/1.1\r\nHost: " + host + "\r\nAccept: application/json\r\nConnection: close\r\n\r\n";
        size_t sent = 0;
        while (sent < request.size())
        {
            const int n = ::send(sock, request.data() + sent, static_cast<int>(request.size() - sent), 0);
            if (n <= 0)
            {
                closeSock(sock);
                if (outError) *outError = "Failed sending request to " + host + ".";
                return false;
            }
            sent += static_cast<size_t>(n);
        }

        std::string raw;
        char buf[8192];
        for (;;)
        {
            if (cancelled() || std::chrono::steady_clock::now() > deadline + std::chrono::milliseconds(timeoutMs))
            {
                closeSock(sock);
                if (outError) *outError = cancelled() ? "Fetch cancelled." : "Timed out reading from " + host + ".";
                return false;
            }
            const int n = ::recv(sock, buf, sizeof(buf), 0);
            if (n > 0)
            {
                raw.append(buf, static_cast<size_t>(n));
                if (raw.size() > 4 * 1024 * 1024) break;
            }
            else
            {
                break;
            }
        }
        closeSock(sock);

        const size_t headerEnd = raw.find("\r\n\r\n");
        if (headerEnd == std::string::npos)
        {
            if (outError) *outError = "No HTTP response from " + host + path + ".";
            return false;
        }
        // Status line: HTTP/1.1 200 OK
        if (const size_t sp = raw.find(' '); sp != std::string::npos)
        {
            outStatus = std::atoi(raw.c_str() + sp + 1);
        }
        std::string body = raw.substr(headerEnd + 4);
        // Minimal chunked transfer decoding.
        const std::string headers = raw.substr(0, headerEnd);
        if (headers.find("chunked") != std::string::npos)
        {
            std::string decoded;
            size_t pos = 0;
            while (pos < body.size())
            {
                const size_t eol = body.find("\r\n", pos);
                if (eol == std::string::npos) break;
                const long chunkSize = std::strtol(body.substr(pos, eol - pos).c_str(), nullptr, 16);
                if (chunkSize <= 0) break;
                const size_t start = eol + 2;
                decoded.append(body, start, std::min<size_t>(static_cast<size_t>(chunkSize), body.size() - start));
                pos = start + static_cast<size_t>(chunkSize) + 2;
            }
            body = decoded;
        }
        outBody = body;
        return true;
    }

    bool FetchLimelightCalibration(
        const std::string& host,
        const LimelightFetchOptions& options,
        LimelightFetchedCalibration& out,
        std::string* outError)
    {
        out = LimelightFetchedCalibration{};
        auto progress = [&](const std::string& msg, double frac)
        {
            if (options.progress) options.progress(msg, std::clamp(frac, 0.0, 1.0));
        };
        auto cancelled = [&]() { return options.cancel && options.cancel->load(); };

        bool anyContact = false;
        std::string firstError;

        // 1. Lens calibration: custom file, then EEPROM, then factory default.
        progress("Fetching lens calibration...", 0.02);
        struct CalTry { const char* path; const char* label; };
        for (const CalTry& t : { CalTry{ "/cal-file", "cal-file (custom)" },
                                 CalTry{ "/cal-eeprom", "cal-eeprom (custom)" },
                                 CalTry{ "/cal-default", "cal-default (factory)" } })
        {
            if (cancelled()) break;
            std::string body;
            int status = 0;
            std::string err;
            if (!LimelightHttpGet(host, options.port, t.path, options.requestTimeoutMs, body, status, &err, options.cancel))
            {
                if (firstError.empty()) firstError = err;
                continue;
            }
            anyContact = true;
            if (status != 200 || body.empty()) continue;
            Renderer::CameraIntrinsics parsed{};
            std::string parseErr;
            if (Renderer::ParseCameraCalibrationJson(body, parsed, &parseErr))
            {
                out.hasIntrinsics = true;
                out.calSource = t.label;
                out.intrinsics = parsed;
                if (std::string(t.path) == "/cal-default")
                {
                    out.warnings.push_back(
                        "No custom lens calibration on this Limelight (cal-file/cal-eeprom empty); "
                        "using the factory default calibration.");
                }
                break;
            }
        }
        if (!out.hasIntrinsics && anyContact)
        {
            out.warnings.push_back("Lens calibration could not be read from /cal-file, /cal-eeprom, or /cal-default.");
        }
        if (!anyContact && !cancelled())
        {
            // Nothing answered at all: fail immediately instead of sampling
            // an unreachable host for the full window. No values are produced.
            if (outError)
            {
                *outError = "Could not reach " + host + ":" + std::to_string(options.port) +
                    (firstError.empty() ? std::string() : " (" + firstError + ")");
            }
            return false;
        }

        // 2+3. Sample /results (cl/tl, heartbeat) and /status (fps) for sampleSeconds.
        const double sampleSeconds = std::clamp(options.sampleSeconds, 0.0, 120.0);
        if (sampleSeconds > 0.0 && !cancelled())
        {
            progress("Sampling FPS + latency...", 0.08);
            double fpsSum = 0.0;
            double clSum = 0.0, tlSum = 0.0;
            int clCount = 0, tlCount = 0;
            bool haveHb = false;
            double hbFirst = 0.0, hbLast = 0.0;
            std::chrono::steady_clock::time_point hbFirstT{}, hbLastT{};
            const auto start = std::chrono::steady_clock::now();
            const auto end = start + std::chrono::milliseconds(static_cast<long long>(sampleSeconds * 1000.0));
            int tick = 0;
            while (std::chrono::steady_clock::now() < end && !cancelled())
            {
                std::string body;
                int status = 0;
                std::string err;
                if (LimelightHttpGet(host, options.port, "/results", options.requestTimeoutMs, body, status, &err, options.cancel)
                    && status == 200)
                {
                    anyContact = true;
                    LimelightResultsSample s;
                    if (ParseLimelightResultsJson(body, s))
                    {
                        if (s.hasCl) { clSum += s.clMs; ++clCount; }
                        if (s.hasTl) { tlSum += s.tlMs; ++tlCount; }
                        if (s.hasFps) { fpsSum += s.fps; ++out.fpsSamples; }
                        if (s.pipelineIndex >= 0) out.pipelineIndex = s.pipelineIndex;
                        if (s.hasHeartbeat)
                        {
                            const auto now = std::chrono::steady_clock::now();
                            if (!haveHb) { haveHb = true; hbFirst = s.heartbeat; hbFirstT = now; }
                            hbLast = s.heartbeat;
                            hbLastT = now;
                        }
                    }
                }
                else if (firstError.empty() && !err.empty())
                {
                    firstError = err;
                }
                if ((tick++ % 2) == 0)
                {
                    std::string sbody;
                    int sstatus = 0;
                    if (LimelightHttpGet(host, options.port, "/status", options.requestTimeoutMs, sbody, sstatus, nullptr, options.cancel)
                        && sstatus == 200)
                    {
                        anyContact = true;
                        LimelightResultsSample s;
                        if (ParseLimelightStatusJson(sbody, s))
                        {
                            if (s.hasFps) { fpsSum += s.fps; ++out.fpsSamples; }
                            if (s.pipelineIndex >= 0) out.pipelineIndex = s.pipelineIndex;
                        }
                    }
                }
                const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
                progress("Sampling FPS + latency (" + std::to_string(static_cast<int>(elapsed)) + "s / " +
                             std::to_string(static_cast<int>(sampleSeconds)) + "s)...",
                         0.08 + 0.82 * std::min(1.0, elapsed / sampleSeconds));
                std::this_thread::sleep_for(std::chrono::milliseconds(200));
            }
            if (out.fpsSamples > 0)
            {
                out.hasFps = true;
                out.fps = fpsSum / out.fpsSamples;
            }
            else if (haveHb && hbLast > hbFirst)
            {
                const double dt = std::chrono::duration<double>(hbLastT - hbFirstT).count();
                if (dt > 0.5)
                {
                    out.hasFps = true;
                    out.fps = (hbLast - hbFirst) / dt;
                    out.fpsSamples = static_cast<int>(hbLast - hbFirst);
                }
            }
            if (clCount > 0 || tlCount > 0)
            {
                out.hasLatency = true;
                out.captureLatencyMs = clCount ? clSum / clCount : 0.0;
                out.pipelineLatencyMs = tlCount ? tlSum / tlCount : 0.0;
                out.latencySamples = std::max(clCount, tlCount);
            }
            if (!out.hasFps && anyContact)
            {
                out.warnings.push_back("Could not measure pipeline FPS (no fps/heartbeat in /results or /status).");
            }
            if (!out.hasLatency && anyContact)
            {
                out.warnings.push_back("Could not measure cl/tl latency from /results.");
            }
        }

        // 4. Active pipeline exposure/gain.
        if (!cancelled())
        {
            progress("Fetching active pipeline exposure/gain...", 0.93);
            std::vector<std::string> paths;
            if (out.pipelineIndex >= 0)
            {
                paths.push_back("/pipeline-atindex?index=" + std::to_string(out.pipelineIndex));
            }
            paths.push_back("/pipeline-default");
            for (const std::string& path : paths)
            {
                std::string body;
                int status = 0;
                if (LimelightHttpGet(host, options.port, path, options.requestTimeoutMs, body, status, nullptr, options.cancel)
                    && status == 200 && ParseLimelightPipelineJson(body, out))
                {
                    anyContact = true;
                    break;
                }
            }
            if (!out.hasExposure && !out.hasGain && anyContact)
            {
                out.warnings.push_back("Could not read exposure/gain from the active pipeline settings.");
            }
        }

        progress("Done.", 1.0);
        const bool anyData = out.hasIntrinsics || out.hasFps || out.hasLatency || out.hasExposure || out.hasGain;
        if (!anyData)
        {
            if (outError)
            {
                *outError = firstError.empty()
                    ? ("Reached " + host + " but no calibration data could be read.")
                    : firstError;
            }
            return false;
        }
        return true;
    }
}
