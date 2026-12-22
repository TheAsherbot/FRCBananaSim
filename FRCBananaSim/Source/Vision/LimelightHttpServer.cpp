/**
 * @file LimelightHttpServer.cpp
 * @brief Embedded WinSock2 MJPEG stream (:5800+10*i), Limelight Web UI (:5801+10*i), and REST JSON (:5807+10*i).
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb/stb_image_write.h"

#include "Vision/LimelightHttpServer.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <sstream>

namespace FRCBananaSim::Vision
{
    namespace
    {
        void StbiVecWrite(void* context, void* data, int size)
        {
            if (!context || !data || size <= 0) return;
            auto* out = static_cast<std::vector<uint8_t>*>(context);
            const auto* bytes = static_cast<const uint8_t*>(data);
            out->insert(out->end(), bytes, bytes + size);
        }

        SOCKET CreateListenSocket(int port)
        {
            SOCKET s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            if (s == INVALID_SOCKET) return INVALID_SOCKET;

            int opt = 1;
            ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            addr.sin_port = htons(static_cast<u_short>(port));

            if (::bind(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR)
            {
                ::closesocket(s);
                return INVALID_SOCKET;
            }
            if (::listen(s, 8) == SOCKET_ERROR)
            {
                ::closesocket(s);
                return INVALID_SOCKET;
            }
            u_long nonBlock = 1;
            ::ioctlsocket(s, FIONBIO, &nonBlock);
            return s;
        }

        bool SendAll(SOCKET s, const char* data, size_t len)
        {
            size_t sent = 0;
            while (sent < len)
            {
                const int n = ::send(s, data + sent, static_cast<int>(len - sent), 0);
                if (n <= 0) return false;
                sent += static_cast<size_t>(n);
            }
            return true;
        }

        void SendHttpResponse(
            SOCKET s,
            int statusCode,
            const char* statusText,
            const char* contentType,
            const std::string& body)
        {
            std::ostringstream oss;
            oss << "HTTP/1.1 " << statusCode << " " << statusText << "\r\n"
                << "Content-Type: " << contentType << "\r\n"
                << "Content-Length: " << body.size() << "\r\n"
                << "Access-Control-Allow-Origin: http://127.0.0.1\r\n"
                << "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
                << "Access-Control-Allow-Headers: Content-Type\r\n"
                << "Cache-Control: no-store\r\n"
                << "Connection: close\r\n\r\n"
                << body;
            const std::string full = oss.str();
            SendAll(s, full.data(), full.size());
        }

        std::string BuildLimelightWebHtml(size_t camIndex, int basePort)
        {
            const int mjpegPort = basePort + 10 * static_cast<int>(camIndex);
            const int restPort = basePort + 7 + 10 * static_cast<int>(camIndex);
            std::ostringstream html;
            html << R"HTML(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>FRCBananaSim Limelight OS</title>
<style>
  body { margin:0; font-family: "Segoe UI", system-ui, sans-serif; background:#14171c; color:#e6ebf2; }
  .topbar { display:flex; align-items:center; justify-content:space-between; background:#1d222a; padding:10px 18px; border-bottom:1px solid #2e3642; }
  .brand { font-weight:700; color:#ffd447; letter-spacing:0.4px; }
  .badge { padding:4px 10px; border-radius:12px; font-size:12px; background:#26323f; color:#7ad3ff; }
  .wrap { display:grid; grid-template-columns: 1.4fr 1fr; gap:16px; padding:16px; }
  .card { background:#1b2028; border:1px solid #2c3440; border-radius:8px; padding:14px; }
  .feed { width:100%; border-radius:6px; background:#090b0e; border:1px solid #2b323d; aspect-ratio:16/10; object-fit:contain; }
  .row { display:flex; gap:10px; align-items:center; margin-bottom:10px; flex-wrap:wrap; }
  label { font-size:12px; color:#9eb0c7; width:130px; display:inline-block; }
  input, select, button { background:#12161c; color:#eef3f9; border:1px solid #354050; border-radius:4px; padding:5px 8px; }
  button { background:#2264b8; border-color:#2e7ae0; cursor:pointer; font-weight:600; }
  button.warn { background:#8a3324; border-color:#b84632; }
  pre { background:#0e1116; padding:10px; border-radius:6px; font-size:12px; max-height:220px; overflow:auto; }
</style>
</head>
<body>
<div class="topbar">
  <div class="brand">FRCBananaSim Limelight Studio</div>
  <div class="row" style="margin:0;">
    <select id="camSwitcher"></select>
    <span class="badge" id="cpuBadge">SysCore CPU: --%</span>
    <span class="badge" id="fpsBadge">FPS: --</span>
    <span class="badge" id="powerBadge">OFF (inactive)</span>
    <button id="powerBtn" onclick="togglePower()">Turn On</button>
  </div>
</div>
<div class="wrap">
  <div class="card">
    <img class="feed" id="mjpegFeed" src="http://127.0.0.1:)HTML" << mjpegPort << R"HTML(/stream.mjpg" alt="Camera MJPEG Stream"/>
    <div class="row" style="margin-top:10px;">
      <span class="badge" id="tvBadge">tv: 0</span>
      <span class="badge" id="txBadge">tx: 0.00</span>
      <span class="badge" id="tyBadge">ty: 0.00</span>
      <span class="badge" id="tidBadge">tid: -1</span>
    </div>
    <pre id="resultsJson">Waiting for /results...</pre>
  </div>
  <div class="card">
    <h3 style="margin-top:0;">Pipeline &amp; Optics</h3>
    <div class="row"><label>Pipeline (0..9)</label><input id="activePipeline" type="number" min="0" max="9" value="0"/></div>
    <div class="row"><label>Exposure (ms)</label><input id="exposureTimeMs" type="number" step="0.25" value="4.0"/></div>
    <div class="row"><label>Gain</label><input id="gain" type="number" step="0.1" value="1.0"/></div>
    <div class="row"><label>Black Level</label><input id="blackLevel" type="number" step="0.005" value="0.0"/></div>
    <div class="row"><label>Noise StdDev</label><input id="sensorNoiseStdDev" type="number" step="0.002" value="0.015"/></div>
    <div class="row"><label>Shutter Mode</label><select id="shutterMode"><option value="global">global</option><option value="rolling">rolling</option></select></div>
    <div class="row"><label>Latency Preset</label><select id="latencyPreset"><option value="ideal_zero">ideal_zero</option><option value="hardware_typical">hardware_typical</option><option value="systemcore_loaded">systemcore_loaded</option><option value="custom">custom</option></select></div>
    <div class="row"><label>Delay / Jitter / Drop%</label><input id="extraPipelineDelayMs" type="number" step="1" style="width:62px"/><input id="latencyJitterMs" type="number" step="0.5" style="width:62px"/><input id="frameDropPct" type="number" step="0.5" style="width:62px"/></div>
    <div class="row"><label>HSV Min (H,S,V)</label><input id="hMin" type="number" min="0" max="180" style="width:58px"/><input id="sMin" type="number" min="0" max="255" style="width:58px"/><input id="vMin" type="number" min="0" max="255" style="width:58px"/></div>
    <div class="row"><label>HSV Max (H,S,V)</label><input id="hMax" type="number" min="0" max="180" style="width:58px"/><input id="sMax" type="number" min="0" max="255" style="width:58px"/><input id="vMax" type="number" min="0" max="255" style="width:58px"/></div>
    <div class="row"><label>Erode / Dilate / Sort</label><input id="erosionSteps" type="number" min="0" max="8" style="width:52px"/><input id="dilationSteps" type="number" min="0" max="8" style="width:52px"/><select id="sortMode"><option value="largest">largest</option><option value="smallest">smallest</option><option value="leftmost">leftmost</option><option value="rightmost">rightmost</option><option value="closest">closest</option></select></div>
    <div class="row"><label>ONNX Model (.onnx)</label><input id="modelPath" type="text" style="width:190px"/></div>
    <div class="row"><label>Conf / NMS IoU</label><input id="confidenceThreshold" type="number" step="0.05" min="0.05" max="0.99" style="width:72px"/><input id="nmsIouThreshold" type="number" step="0.05" min="0.05" max="0.95" style="width:72px"/></div>
    <div class="row"><label>Offset X/Y/Z (m)</label><input id="offX" type="number" step="0.01" style="width:62px"/><input id="offY" type="number" step="0.01" style="width:62px"/><input id="offZ" type="number" step="0.01" style="width:62px"/></div>
    <div class="row">
      <button onclick="applyConfig()">Apply &amp; Save Profile</button>
      <button class="warn" onclick="resetConfig()">Reset to Sidecar Defaults</button>
    </div>
  </div>
</div>
<script>
const REST = "http://127.0.0.1:)HTML" << restPort << R"HTML(";
async function loadInit() {
  const st = await (await fetch(REST + "/status")).json();
  const sw = document.getElementById("camSwitcher");
  sw.innerHTML = "";
  (st.cameras || []).forEach(c => {
    const opt = document.createElement("option");
    opt.value = "http://127.0.0.1:" + c.webPort;
    opt.textContent = c.name + " (" + c.cameraKind + " -> /" + c.ntTableName + ")";
    if (c.index === )HTML" << camIndex << R"HTML() opt.selected = true;
    sw.appendChild(opt);
  });
  sw.onchange = () => { window.location.href = sw.value; };
  const cfg = await (await fetch(REST + "/config")).json();
  document.getElementById("activePipeline").value = cfg.activePipeline ?? 0;
  document.getElementById("exposureTimeMs").value = cfg.exposureTimeMs ?? 4.0;
  document.getElementById("gain").value = cfg.gain ?? 1.0;
  document.getElementById("blackLevel").value = cfg.blackLevel ?? 0.0;
  document.getElementById("sensorNoiseStdDev").value = cfg.sensorNoiseStdDev ?? 0.015;
  document.getElementById("shutterMode").value = cfg.shutterMode ?? "global";
  document.getElementById("latencyPreset").value = cfg.latencyPreset ?? "hardware_typical";
  document.getElementById("extraPipelineDelayMs").value = cfg.extraPipelineDelayMs ?? 14.0;
  document.getElementById("latencyJitterMs").value = cfg.latencyJitterMs ?? 2.5;
  document.getElementById("frameDropPct").value = cfg.frameDropPct ?? 0.0;
  const ap = (cfg.pipelines || []).find(p => p.index === (cfg.activePipeline ?? 0)) || (cfg.pipelines || [])[0] || {};
  document.getElementById("hMin").value = (ap.hsvMin || [20,100,100])[0];
  document.getElementById("sMin").value = (ap.hsvMin || [20,100,100])[1];
  document.getElementById("vMin").value = (ap.hsvMin || [20,100,100])[2];
  document.getElementById("hMax").value = (ap.hsvMax || [38,255,255])[0];
  document.getElementById("sMax").value = (ap.hsvMax || [38,255,255])[1];
  document.getElementById("vMax").value = (ap.hsvMax || [38,255,255])[2];
  document.getElementById("erosionSteps").value = ap.erosionSteps ?? 1;
  document.getElementById("dilationSteps").value = ap.dilationSteps ?? 1;
  document.getElementById("sortMode").value = ap.sortMode ?? "largest";
  document.getElementById("modelPath").value = ap.modelPath ?? "";
  document.getElementById("confidenceThreshold").value = ap.confidenceThreshold ?? 0.5;
  document.getElementById("nmsIouThreshold").value = ap.nmsIouThreshold ?? 0.45;
  if (cfg.mountOffset_m) {
    document.getElementById("offX").value = cfg.mountOffset_m[0];
    document.getElementById("offY").value = cfg.mountOffset_m[1];
    document.getElementById("offZ").value = cfg.mountOffset_m[2];
  }
}
async function pollTelemetry() {
  try {
    const st = await (await fetch(REST + "/status")).json();
    const isActive = !!st.active;
    document.getElementById("powerBadge").textContent = isActive ? "ON" : "OFF (inactive)";
    document.getElementById("powerBtn").textContent = isActive ? "Turn Off" : "Turn On";
    document.getElementById("mjpegFeed").style.opacity = isActive ? "1" : "0.25";
    document.getElementById("cpuBadge").textContent = "SysCore CPU: " + Number(st.systemcoreCpuLoadPct || 0).toFixed(1) + "%";
    document.getElementById("fpsBadge").textContent = "Cap: " + Number(st.effectiveFps || 0).toFixed(1) + " | Out: " + Number(st.actualPublishFps || 0).toFixed(1) + " FPS | tl " + Number(st.tl || 0).toFixed(1) + "ms";
    const r = await (await fetch(REST + "/results")).json();
    const res = r.Results || {};
    document.getElementById("tvBadge").textContent = "tv: " + (res.v ?? 0);
    document.getElementById("txBadge").textContent = "tx: " + Number(res.tx || 0).toFixed(2);
    document.getElementById("tyBadge").textContent = "ty: " + Number(res.ty || 0).toFixed(2);
    document.getElementById("tidBadge").textContent = "tid: " + (res.tid ?? -1);
    document.getElementById("resultsJson").textContent = JSON.stringify(r, null, 2);
  } catch (e) {}
}
async function applyConfig() {
  const pipeIdx = parseInt(document.getElementById("activePipeline").value || "0", 10);
  const payload = {
    activePipeline: pipeIdx,
    exposureTimeMs: parseFloat(document.getElementById("exposureTimeMs").value || "4.0"),
    gain: parseFloat(document.getElementById("gain").value || "1.0"),
    blackLevel: parseFloat(document.getElementById("blackLevel").value || "0.0"),
    sensorNoiseStdDev: parseFloat(document.getElementById("sensorNoiseStdDev").value || "0.015"),
    shutterMode: document.getElementById("shutterMode").value,
    latencyPreset: document.getElementById("latencyPreset").value,
    extraPipelineDelayMs: parseFloat(document.getElementById("extraPipelineDelayMs").value || "14.0"),
    latencyJitterMs: parseFloat(document.getElementById("latencyJitterMs").value || "2.5"),
    frameDropPct: parseFloat(document.getElementById("frameDropPct").value || "0.0"),
    mountOffset_m: [
      parseFloat(document.getElementById("offX").value || "0"),
      parseFloat(document.getElementById("offY").value || "0"),
      parseFloat(document.getElementById("offZ").value || "0")
    ],
    pipelinePatch: {
      index: pipeIdx,
      hsvMin: [
        parseFloat(document.getElementById("hMin").value || "20"),
        parseFloat(document.getElementById("sMin").value || "100"),
        parseFloat(document.getElementById("vMin").value || "100")
      ],
      hsvMax: [
        parseFloat(document.getElementById("hMax").value || "38"),
        parseFloat(document.getElementById("sMax").value || "255"),
        parseFloat(document.getElementById("vMax").value || "255")
      ],
      erosionSteps: parseInt(document.getElementById("erosionSteps").value || "1", 10),
      dilationSteps: parseInt(document.getElementById("dilationSteps").value || "1", 10),
      sortMode: document.getElementById("sortMode").value,
      modelPath: document.getElementById("modelPath").value,
      confidenceThreshold: parseFloat(document.getElementById("confidenceThreshold").value || "0.5"),
      nmsIouThreshold: parseFloat(document.getElementById("nmsIouThreshold").value || "0.45")
    }
  };
  await fetch(REST + "/config", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(payload) });
}
let powerState = false;
async function togglePower() {
  const st = await (await fetch(REST + "/status")).json();
  powerState = !st.active;
  await fetch(REST + "/config", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ active: powerState }) });
  pollTelemetry();
}
async function resetConfig() {
  await fetch(REST + "/reset", { method: "POST" });
  loadInit();
}
loadInit();
setInterval(pollTelemetry, 200);
</script>
</body>
</html>)HTML";
            return html.str();
        }
    } // namespace

    struct LimelightHttpServer::CameraPortsContext
    {
        size_t camIndex = 0;
        SOCKET mjpegSock = INVALID_SOCKET;
        SOCKET webSock = INVALID_SOCKET;
        SOCKET restSock = INVALID_SOCKET;
    };

    LimelightHttpServer::LimelightHttpServer() = default;

    LimelightHttpServer::~LimelightHttpServer()
    {
        Stop();
    }

    bool LimelightHttpServer::EncodeRgbaToJpeg(
        int width,
        int height,
        const uint8_t* rgbaTopToBottom,
        int quality,
        std::vector<uint8_t>& outJpeg)
    {
        thread_local std::vector<uint8_t> s_scratchRgb;
        return EncodeRgbaToJpeg(width, height, rgbaTopToBottom, quality, outJpeg, s_scratchRgb);
    }

    bool LimelightHttpServer::EncodeRgbaToJpeg(
        int width,
        int height,
        const uint8_t* rgbaTopToBottom,
        int quality,
        std::vector<uint8_t>& outJpeg,
        std::vector<uint8_t>& scratchRgb)
    {
        if (!rgbaTopToBottom || width <= 0 || height <= 0) return false;
        outJpeg.clear();
        const size_t pxCount = static_cast<size_t>(width) * static_cast<size_t>(height);
        scratchRgb.resize(pxCount * 3u);
        uint8_t* dst = scratchRgb.data();
        for (size_t i = 0; i < pxCount; ++i)
        {
            dst[i * 3 + 0] = rgbaTopToBottom[i * 4 + 0];
            dst[i * 3 + 1] = rgbaTopToBottom[i * 4 + 1];
            dst[i * 3 + 2] = rgbaTopToBottom[i * 4 + 2];
        }
        const int ok = stbi_write_jpg_to_func(
            StbiVecWrite,
            &outJpeg,
            width,
            height,
            3,
            dst,
            std::clamp(quality, 10, 100));
        return ok != 0 && !outJpeg.empty();
    }

    bool LimelightHttpServer::Start(
        VisionSystem& visionSystem,
        LimelightProfileStore& profileStore,
        const std::filesystem::path& profileStorePath,
        const std::string& robotKey,
        int basePort)
    {
        Stop();
        WSADATA wsa{};
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) return false;
        wsaStarted_ = true;

        vision_ = &visionSystem;
        profileStore_ = &profileStore;
        storePath_ = profileStorePath;
        robotKey_ = robotKey.empty() ? "default" : robotKey;
        basePort_ = (basePort > 0) ? basePort : 5800;

        const size_t camCount = visionSystem.GetCameraCount();
        for (size_t i = 0; i < camCount; ++i)
        {
            auto ctx = std::make_unique<CameraPortsContext>();
            ctx->camIndex = i;
            ctx->mjpegSock = CreateListenSocket(basePort_ + 10 * static_cast<int>(i));
            ctx->webSock = CreateListenSocket(basePort_ + 1 + 10 * static_cast<int>(i));
            ctx->restSock = CreateListenSocket(basePort_ + 7 + 10 * static_cast<int>(i));
            camContexts_.push_back(std::move(ctx));
        }

        running_.store(true);
        workerThread_ = std::thread([this]() { AcceptLoop(); });
        return true;
    }

    void LimelightHttpServer::Stop()
    {
        running_.store(false);
        if (workerThread_.joinable()) workerThread_.join();
        for (auto& t : clientThreads_)
        {
            if (t.joinable()) t.join();
        }
        clientThreads_.clear();
        for (auto& ctx : camContexts_)
        {
            auto closeSock = [](SOCKET& s) { if (s != INVALID_SOCKET) { ::closesocket(s); s = INVALID_SOCKET; } };
            closeSock(ctx->mjpegSock);
            closeSock(ctx->webSock);
            closeSock(ctx->restSock);
        }
        camContexts_.clear();
        if (wsaStarted_)
        {
            WSACleanup();
            wsaStarted_ = false;
        }
    }

    void LimelightHttpServer::AcceptLoop()
    {
        while (running_.load())
        {
            fd_set readSet;
            FD_ZERO(&readSet);
            int fdCount = 0;
            for (const auto& ctx : camContexts_)
            {
                if (ctx->mjpegSock != INVALID_SOCKET) { FD_SET(ctx->mjpegSock, &readSet); ++fdCount; }
                if (ctx->webSock != INVALID_SOCKET) { FD_SET(ctx->webSock, &readSet); ++fdCount; }
                if (ctx->restSock != INVALID_SOCKET) { FD_SET(ctx->restSock, &readSet); ++fdCount; }
            }
            if (fdCount == 0)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }

            timeval tv{};
            tv.tv_usec = 20000;
            const int ready = ::select(0, &readSet, nullptr, nullptr, &tv);
            if (!running_.load()) break;
            if (ready <= 0) continue;

            for (const auto& ctx : camContexts_)
            {
                const size_t ci = ctx->camIndex;
                auto acceptAndHandle = [&](SOCKET listenSock, int kind) // 0=mjpeg, 1=web, 2=rest
                {
                    if (listenSock == INVALID_SOCKET || !FD_ISSET(listenSock, &readSet)) return;
                    SOCKET client = ::accept(listenSock, nullptr, nullptr);
                    if (client == INVALID_SOCKET) return;

                    // Put accepted client back into blocking mode with short rcv/snd timeouts
                    u_long blk = 0;
                    ::ioctlsocket(client, FIONBIO, &blk);
                    DWORD timeoutMs = 200;
                    ::setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
                    ::setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));

                    if (kind == 0)
                    {
                        clientThreads_.emplace_back([this, client, ci]()
                        {
                            char buf[2048];
                            ::recv(client, buf, sizeof(buf), 0);
                            const char* hdr =
                                "HTTP/1.1 200 OK\r\n"
                                "Content-Type: multipart/x-mixed-replace; boundary=limelightframe\r\n"
                                "Cache-Control: no-store\r\n"
                                "Access-Control-Allow-Origin: *\r\n\r\n";
                            if (SendAll(client, hdr, std::strlen(hdr)))
                            {
                                vision_->AddMjpegSubscriber(ci, +1);
                                std::vector<uint8_t> jpeg;
                                while (running_.load())
                                {
                                    if (vision_->CopyJpegFrame(ci, jpeg) && !jpeg.empty())
                                    {
                                        char partHdr[160];
                                        const int n = std::snprintf(
                                            partHdr, sizeof(partHdr),
                                            "--limelightframe\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n",
                                            jpeg.size());
                                        if (!SendAll(client, partHdr, static_cast<size_t>(n))
                                            || !SendAll(client, reinterpret_cast<const char*>(jpeg.data()), jpeg.size())
                                            || !SendAll(client, "\r\n", 2))
                                        {
                                            break;
                                        }
                                    }
                                    std::this_thread::sleep_for(std::chrono::milliseconds(33));
                                }
                                vision_->AddMjpegSubscriber(ci, -1);
                            }
                            ::closesocket(client);
                        });
                    }
                    else
                    {
                        char reqBuf[8192];
                        const int recvd = ::recv(client, reqBuf, sizeof(reqBuf) - 1, 0);
                        if (recvd > 0)
                        {
                            reqBuf[recvd] = '\0';
                            const std::string req(reqBuf, static_cast<size_t>(recvd));
                            std::istringstream iss(req);
                            std::string method, path;
                            iss >> method >> path;

                            if (method == "OPTIONS")
                            {
                                SendHttpResponse(client, 200, "OK", "text/plain", "");
                            }
                            else if (kind == 1)
                            {
                                SendHttpResponse(client, 200, "OK", "text/html; charset=utf-8", BuildLimelightWebHtml(ci, basePort_));
                            }
                            else if (path == "/results" || path.rfind("/results?", 0) == 0)
                            {
                                SendHttpResponse(client, 200, "OK", "application/json", vision_->BuildResultsJson(ci));
                            }
                            else if (path == "/status")
                            {
                                SendHttpResponse(client, 200, "OK", "application/json", vision_->BuildStatusJson(ci));
                            }
                            else if (path == "/config" && method == "GET")
                            {
                                SendHttpResponse(client, 200, "OK", "application/json", vision_->BuildConfigJson(ci));
                            }
                            else if (path == "/config" && method == "POST")
                            {
                                const size_t hdrEnd = req.find("\r\n\r\n");
                                const std::string body = (hdrEnd != std::string::npos) ? req.substr(hdrEnd + 4) : "";
                                std::string err;
                                if (vision_->ApplyConfigJsonPatch(ci, body, *profileStore_, storePath_, robotKey_, &err))
                                {
                                    SendHttpResponse(client, 200, "OK", "application/json", vision_->BuildConfigJson(ci));
                                }
                                else
                                {
                                    SendHttpResponse(client, 400, "Bad Request", "application/json", "{\"error\":\"" + err + "\"}");
                                }
                            }
                            else if (path == "/reset" && method == "POST")
                            {
                                vision_->ResetCameraToSidecarDefaults(ci, *profileStore_, storePath_, robotKey_);
                                SendHttpResponse(client, 200, "OK", "application/json", vision_->BuildConfigJson(ci));
                            }
                            else
                            {
                                SendHttpResponse(client, 404, "Not Found", "application/json", "{\"error\":\"Not found\"}");
                            }
                        }
                        ::closesocket(client);
                    }
                };

                acceptAndHandle(ctx->mjpegSock, 0);
                acceptAndHandle(ctx->webSock, 1);
                acceptAndHandle(ctx->restSock, 2);
            }
        }
    }
}
