/**
 * @file HALSimBridgeTest.cpp
 * @brief Implementation of unit tests for the WPILib HALSim WebSocket bridge.
 */

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "HALSimBridgeTest.h"
#include "Bridge/Sha1.h"
#include "Bridge/HALSimWebSocketServer.h"
#include "Bridge/SimDeviceDispatcher.h"

#include <winsock2.h>
#include <ws2tcpip.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <thread>
#include <vector>

namespace FRCBananaSim::Tests
{
    using namespace FRCBananaSim::Bridge;

    namespace
    {
        std::vector<uint8_t> BuildMaskedClientFrame(uint8_t firstByte, std::string_view payload,
            uint8_t m0 = 0x37, uint8_t m1 = 0xFA, uint8_t m2 = 0x21, uint8_t m3 = 0x3D)
        {
            std::vector<uint8_t> frame;
            frame.reserve(payload.size() + 14);
            frame.push_back(firstByte);

            size_t len = payload.size();
            if (len <= 125)
            {
                frame.push_back(static_cast<uint8_t>(0x80 | len));
            }
            else if (len <= 65535)
            {
                frame.push_back(0x80 | 126);
                frame.push_back(static_cast<uint8_t>((len >> 8) & 0xFF));
                frame.push_back(static_cast<uint8_t>(len & 0xFF));
            }
            else
            {
                frame.push_back(0x80 | 127);
                for (int shift = 56; shift >= 0; shift -= 8)
                {
                    frame.push_back(static_cast<uint8_t>((len >> shift) & 0xFF));
                }
            }

            uint8_t mask[4] = { m0, m1, m2, m3 };
            frame.insert(frame.end(), mask, mask + 4);
            for (size_t i = 0; i < len; ++i)
            {
                frame.push_back(static_cast<uint8_t>(payload[i]) ^ mask[i % 4]);
            }
            return frame;
        }

        bool SendAllClient(SOCKET sock, const void* data, size_t len)
        {
            const char* p = static_cast<const char*>(data);
            size_t sentTotal = 0;
            while (sentTotal < len)
            {
                int n = send(sock, p + sentTotal, static_cast<int>(len - sentTotal), 0);
                if (n <= 0) return false;
                sentTotal += static_cast<size_t>(n);
            }
            return true;
        }
    }

    void RunHALSimBridgeTest(TestContext& ctx)
    {
        std::cout << "[RUN ] HALSimBridgeTest\n";

        // 1. RFC 6455 Handshake Acceptance Vector Verification
        {
            std::string clientKey = "dGhlIHNhbXBsZSBub25jZQ==";
            std::string expectedAccept = "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=";
            std::string calculatedAccept = ComputeWebSocketAcceptKey(clientKey);

            TEST_EXPECT_EQ(ctx, calculatedAccept, expectedAccept);
        }

        // 2. WebSocket Text Frame Encoding and Masked Decoding
        {
            std::string testPayload = "{\"type\":\"DriverStation\",\"data\":{\">enabled\":true}}";
            std::vector<uint8_t> encodedFrame = HALSimWebSocketServer::EncodeTextFrame(testPayload);

            TEST_EXPECT_TRUE(ctx, encodedFrame.size() > testPayload.size());
            TEST_EXPECT_EQ(ctx, static_cast<int>(encodedFrame[0]), 0x81);

            std::string decodedPayload;
            uint8_t opcode = 0;
            bool success = HALSimWebSocketServer::DecodeFrame(encodedFrame, decodedPayload, opcode);

            TEST_EXPECT_TRUE(ctx, success);
            TEST_EXPECT_EQ(ctx, static_cast<int>(opcode), 0x01);
            TEST_EXPECT_EQ(ctx, decodedPayload, testPayload);
        }

        // 3. Masked Client Frame Decoding Verification
        {
            std::string payload = "Hello";
            std::vector<uint8_t> maskedFrame = {
                0x81, 0x85, // FIN + Text, Masked + Length 5
                0x37, 0xFA, 0x21, 0x3D, // Mask key
                static_cast<uint8_t>('H' ^ 0x37),
                static_cast<uint8_t>('e' ^ 0xFA),
                static_cast<uint8_t>('l' ^ 0x21),
                static_cast<uint8_t>('l' ^ 0x3D),
                static_cast<uint8_t>('o' ^ 0x37)
            };

            std::string decodedPayload;
            uint8_t opcode = 0;
            bool success = HALSimWebSocketServer::DecodeFrame(maskedFrame, decodedPayload, opcode);

            TEST_EXPECT_TRUE(ctx, success);
            TEST_EXPECT_EQ(ctx, decodedPayload, std::string("Hello"));
        }

        // 4. Inbound PWM JSON Message Dispatching
        {
            HALSimWebSocketServer server;
            std::string pwmJson = "{\"type\":\"PWM\",\"device\":\"4\",\"data\":{\"<speed\":0.75}}";
            bool handled = server.DispatchIncomingJson(pwmJson);

            TEST_EXPECT_TRUE(ctx, handled);

            Control::SimInputs inputs;
            bool hasInputs = server.UpdateInputs(inputs);
            TEST_EXPECT_TRUE(ctx, hasInputs);
            TEST_EXPECT_NEAR(ctx, inputs.pwmCommands[4].speed, 0.75, 0.01);
        }

        // 5. Motor frame with no dispatcher: no hardcoded fallback.
        {
            HALSimWebSocketServer server;
            std::string talonJson = "{\"type\":\"SimDevice\",\"device\":\"Talon FX (v6)[0]\",\"data\":{\">motorVoltage\":10.5}}";
            TEST_EXPECT_FALSE(ctx, server.DispatchIncomingJson(talonJson));
        }

        // 7. DriverStation Detection (bool, numeric 0/1, E-Stop, Test, Joystick presence)
        {
            HALSimWebSocketServer server;
            TEST_EXPECT_FALSE(ctx, server.HasReceivedDriverStationState());
            TEST_EXPECT_FALSE(ctx, server.IsDriverStationEnabled());

            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(
                "{\"type\":\"DriverStation\",\"device\":\"\",\"data\":{\">enabled\":1,\">autonomous\":true,\">ds\":1,\">new_data\":true}}"));
            TEST_EXPECT_TRUE(ctx, server.HasReceivedDriverStationState());
            TEST_EXPECT_TRUE(ctx, server.IsDriverStationEnabled());
            TEST_EXPECT_TRUE(ctx, server.IsAutonomous());
            TEST_EXPECT_TRUE(ctx, server.IsDriverStationAttached());

            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(
                "{\"type\":\"DriverStation\",\"device\":\"\",\"data\":{\">estop\":true}}"));
            TEST_EXPECT_TRUE(ctx, server.IsEStopped());
            TEST_EXPECT_FALSE(ctx, server.IsDriverStationEnabled());

            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(
                "{\"type\":\"DriverStation\",\"device\":\"\",\"data\":{\">estop\":false,\">enabled\":false,\">test\":1}}"));
            TEST_EXPECT_FALSE(ctx, server.IsEStopped());
            TEST_EXPECT_TRUE(ctx, server.IsTestMode());
            TEST_EXPECT_FALSE(ctx, server.IsDriverStationEnabled());

            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(
                "{\"type\":\"Joystick\",\"device\":\"0\",\"data\":{\">axes\":[-0.01,0.5],\">buttons\":[false],\">povs\":[-1]}}"));
            TEST_EXPECT_TRUE(ctx, server.HasJoystickActivity());
        }

        // 8. PWM <zero_latch / <speed must NOT clobber CAN motors when SimDeviceDispatcher is attached
        {
            auto disp = std::make_shared<SimDeviceDispatcher>();
            disp->RegisterMotor(6, 3, "talonfx", "canivore", false); // BR Steer
            disp->RegisterMotor(7, 7, "talonfx", "canivore", false); // BR Drive

            HALSimWebSocketServer server;
            server.SetDispatcher(disp);

            TEST_EXPECT_TRUE(ctx, server.DispatchIncomingJson(
                "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[7]\",\"data\":{\"<dutyCycle\":0.5,\"<motorVoltage\":6.0,\"<torqueCurrent\":12.0,\"<supplyCurrent\":3.0}}"));

            // Metadata-only PWM 7 (<zero_latch) and PWM 7 (<speed: 0) must not overwrite CAN slot 7
            server.DispatchIncomingJson("{\"type\":\"PWM\",\"device\":\"7\",\"data\":{\"<zero_latch\":false}}");
            server.DispatchIncomingJson("{\"type\":\"PWM\",\"device\":\"7\",\"data\":{\"<speed\":0.0}}");

            Control::SimInputs inputs;
            TEST_EXPECT_TRUE(ctx, server.UpdateInputs(inputs));
            TEST_EXPECT_NEAR(ctx, inputs.motorCommands[7].demand, 6.0, 1e-4);
        }

        // 8b. Exact direction prefixes and transport ownership: wrong
        // direction keys route nothing, and while shared memory owns
        // the dispatcher the WebSocket server routes nothing at all.
        {
            HALSimWebSocketServer server;
            TEST_EXPECT_FALSE(ctx, server.DispatchIncomingJson(
                "{\"type\":\"PWM\",\"device\":\"4\",\"data\":{\">speed\":0.75}}"));
            server.DispatchIncomingJson(
                "{\"type\":\"DriverStation\",\"device\":\"\",\"data\":{\"<enabled\":true}}");
            TEST_EXPECT_FALSE(ctx, server.HasReceivedDriverStationState());
            TEST_EXPECT_FALSE(ctx, server.IsDriverStationEnabled());

            auto disp = std::make_shared<SimDeviceDispatcher>();
            disp->RegisterMotor(7, 7, "talonfx", "canivore", false);
            HALSimWebSocketServer gated;
            gated.SetDispatcher(disp);
            TEST_EXPECT_TRUE(ctx, disp->SetActiveTransport(Transport::SharedMemory));
            TEST_EXPECT_FALSE(ctx, gated.DispatchIncomingJson(
                "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[7]\",\"data\":{\"<motorVoltage\":6.0}}"));
            TEST_EXPECT_TRUE(ctx, gated.GetStatistics().transportRejectedPackets >= 1);
            Control::SimInputs gatedInputs;
            TEST_EXPECT_FALSE(ctx, gated.UpdateInputs(gatedInputs));
            TEST_EXPECT_TRUE(ctx, disp->SetActiveTransport(Transport::None));
            TEST_EXPECT_TRUE(ctx, gated.DispatchIncomingJson(
                "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[7]\",\"data\":{\"<motorVoltage\":6.0}}"));
            TEST_EXPECT_TRUE(ctx, gated.UpdateInputs(gatedInputs));
            TEST_EXPECT_NEAR(ctx, gatedInputs.motorCommands[7].demand, 6.0, 1e-4);
        }

        // 9. Live Loopback RFC 6455 Round-Trip (650-device burst, fragmentation, Ping/Pong, Phoenix 6 TX, Close & Reconnect)
        // A lambda so a failed Start/connect returns early instead of
        // running setsockopt/recv/select/FD_SET on INVALID_SOCKET.
        [&]() {
            auto disp = std::make_shared<SimDeviceDispatcher>();
            disp->RegisterMotor(0, 0, "talonfx", "canivore", false);
            disp->RegisterMotor(1, 4, "talonfx", "canivore", false);
            disp->RegisterMotor(4, 2, "talonfx", "canivore", false);
            disp->RegisterMotor(7, 7, "talonfx", "canivore", false);
            disp->RegisterCANcoder(22, 0, "canivore");
            disp->RegisterIMU(24, "pigeon2", "canivore");

            BridgeConfig cfg;
            cfg.port = 13347;
            TEST_EXPECT_NEAR(ctx, cfg.publishRateHz, 50.0, 1e-9);
            HALSimWebSocketServer server(cfg);
            server.SetDispatcher(disp);
            const bool started = server.Start();
            TEST_EXPECT_TRUE(ctx, started);
            if (!started) return;

            Control::SimOutputs out;
            out.batteryTerminalVoltage = 12.45;
            out.rotorPositionsRot[4] = 3.25;
            out.cancoderPositionsRot[0] = 0.375;
            out.gyroYaw = 1.5707963267948966; // 90 deg
            server.SendOutputs(out);

            auto connectClient = [&](SOCKET& outSock, std::string_view coalescedBytes) -> bool
            {
                outSock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
                if (outSock == INVALID_SOCKET) return false;
                sockaddr_in addr = {};
                addr.sin_family = AF_INET;
                addr.sin_port = htons(cfg.port);
                inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
                if (connect(outSock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
                {
                    closesocket(outSock);
                    outSock = INVALID_SOCKET;
                    return false;
                }
                std::string upgradeReq =
                    "GET /wpilibws HTTP/1.1\r\n"
                    "Host: 127.0.0.1:13347\r\n"
                    "Upgrade: websocket\r\n"
                    "Connection: Upgrade\r\n"
                    "sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                    "Sec-WebSocket-Version: 13\r\n\r\n";
                upgradeReq.append(coalescedBytes.data(), coalescedBytes.size());
                if (!SendAllClient(outSock, upgradeReq.data(), upgradeReq.size()))
                {
                    closesocket(outSock);
                    outSock = INVALID_SOCKET;
                    return false;
                }
                return true;
            };

            // Coalesce initial DriverStation enable frame immediately after HTTP upgrade
            std::string dsEnableJson = "{\"type\":\"DriverStation\",\"device\":\"\",\"data\":{\">enabled\":true,\">ds\":true,\">autonomous\":false}}";
            auto dsFrame = BuildMaskedClientFrame(0x81, dsEnableJson);
            std::string coalesced(reinterpret_cast<const char*>(dsFrame.data()), dsFrame.size());

            SOCKET clientSock = INVALID_SOCKET;
            const bool connected = connectClient(clientSock, coalesced);
            TEST_EXPECT_TRUE(ctx, connected);
            if (!connected || clientSock == INVALID_SOCKET)
            {
                server.Stop();
                return;
            }

            // Read HTTP 101 response + initial server frames
            DWORD recvTimeoutMs = 1500;
            setsockopt(clientSock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&recvTimeoutMs), sizeof(recvTimeoutMs));

            std::vector<uint8_t> clientRx;
            bool got101 = false;
            auto handshakeDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (!got101 && std::chrono::steady_clock::now() < handshakeDeadline)
            {
                char buf[4096];
                int n = recv(clientSock, buf, sizeof(buf), 0);
                if (n <= 0) break;
                clientRx.insert(clientRx.end(), buf, buf + n);
                std::string_view sv(reinterpret_cast<const char*>(clientRx.data()), clientRx.size());
                size_t hdrEnd = sv.find("\r\n\r\n");
                if (hdrEnd != std::string_view::npos)
                {
                    TEST_EXPECT_TRUE(ctx, sv.find("101 Switching Protocols") != std::string_view::npos);
                    TEST_EXPECT_TRUE(ctx, sv.find("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") != std::string_view::npos);
                    clientRx.erase(clientRx.begin(), clientRx.begin() + static_cast<ptrdiff_t>(hdrEnd + 4));
                    got101 = true;
                }
            }
            TEST_EXPECT_TRUE(ctx, got101);

            // Blast 640-device realistic startup burst (Solenoid/DIO/PWM/Joystick/CANMotor)
            std::vector<uint8_t> burst;
            burst.reserve(128000);
            for (int i = 0; i < 600; ++i)
            {
                std::string msg = "{\"type\":\"Solenoid\",\"device\":\"" + std::to_string(i / 8) + "," + std::to_string(i % 8) +
                    "\",\"data\":{\"<output\":false}}";
                auto f = BuildMaskedClientFrame(0x81, msg);
                burst.insert(burst.end(), f.begin(), f.end());
            }
            for (int p = 6; p < 16; ++p)
            {
                std::string msg = "{\"type\":\"PWM\",\"device\":\"" + std::to_string(p) + "\",\"data\":{\"<zero_latch\":false}}";
                auto f = BuildMaskedClientFrame(0x81, msg);
                burst.insert(burst.end(), f.begin(), f.end());
            }
            {
                auto fJoy = BuildMaskedClientFrame(0x81,
                    "{\"type\":\"Joystick\",\"device\":\"0\",\"data\":{\">axes\":[0.25,-0.5],\">buttons\":[true],\">povs\":[-1]}}");
                burst.insert(burst.end(), fJoy.begin(), fJoy.end());

                // Phoenix zero snapshot (CAN 4): all derived outputs at
                // 0.0 must remain Voltage 0, never inferred TorqueCurrent.
                auto fM4 = BuildMaskedClientFrame(0x81,
                    "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[4]\",\"data\":{\"<dutyCycle\":0.0,\"<motorVoltage\":0.0,\"<torqueCurrent\":0.0,\"<supplyCurrent\":0.0}}");
                burst.insert(burst.end(), fM4.begin(), fM4.end());

                auto fM7 = BuildMaskedClientFrame(0x81,
                    "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[7]\",\"data\":{\"<motorVoltage\":5.5,\"<supplyCurrent\":7.53}}");
                burst.insert(burst.end(), fM7.begin(), fM7.end());

                // 2-part RFC 6455 fragmented Text frame for CAN 1 with interleaved Ping!
                std::string fragFull = "{\"type\":\"CANMotor\",\"device\":\" Talon FX (v6)[1]\",\"data\":{\"<dutyCycle\":0.75,\"<motorVoltage\":9.0,\"<torqueCurrent\":18.0,\"<supplyCurrent\":4.5}}";
                std::string frag1 = fragFull.substr(0, 32);
                std::string frag2 = fragFull.substr(32);
                auto fFrag1 = BuildMaskedClientFrame(0x01, frag1); // FIN=0, opcode=Text
                auto fPing  = BuildMaskedClientFrame(0x89, "hi");  // Interleaved Ping
                auto fFrag2 = BuildMaskedClientFrame(0x80, frag2); // FIN=1, opcode=Continuation
                burst.insert(burst.end(), fFrag1.begin(), fFrag1.end());
                burst.insert(burst.end(), fPing.begin(), fPing.end());
                burst.insert(burst.end(), fFrag2.begin(), fFrag2.end());
            }
            TEST_EXPECT_TRUE(ctx, SendAllClient(clientSock, burst.data(), burst.size()));

            // Collect server responses and wait for server to process all frames
            bool gotPong = false;
            bool gotRawPositionInput = false;
            bool gotRawYawInput = false;
            bool gotSupplyVoltage = false;
            bool gotNonPhoenixCtreSpam = false;

            auto readDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (std::chrono::steady_clock::now() < readDeadline &&
                   !(gotPong && gotRawPositionInput && gotRawYawInput && gotSupplyVoltage && server.GetStatistics().packetsReceived >= 614))
            {
                fd_set rfds;
                FD_ZERO(&rfds);
                FD_SET(clientSock, &rfds);
                timeval tv = { 0, 50000 };
                if (select(0, &rfds, nullptr, nullptr, &tv) > 0)
                {
                    char buf[8192];
                    int n = recv(clientSock, buf, sizeof(buf), 0);
                    if (n > 0)
                    {
                        clientRx.insert(clientRx.end(), buf, buf + n);
                        std::string payload;
                        uint8_t op = 0;
                        bool fin = true;
                        bool protoErr = false;
                        while (HALSimWebSocketServer::DecodeFrameEx(clientRx, payload, op, fin, protoErr))
                        {
                            TEST_EXPECT_FALSE(ctx, protoErr);
                            if (op == 0x0A && payload == "hi")
                            {
                                gotPong = true;
                            }
                            else if (op == 0x01)
                            {
                                auto j = nlohmann::json::parse(payload);
                                std::string t = j.value("type", "");
                                std::string d = j.value("device", "");
                                if (t == "SimDevice" && d.find("TalonFX") != std::string::npos)
                                {
                                    gotNonPhoenixCtreSpam = true;
                                }
                                if (t == "CANEncoder" && j.contains("data") && j["data"].contains(">rawPositionInput"))
                                {
                                    gotRawPositionInput = true;
                                }
                                if (t == "CANGyro" && j.contains("data") && j["data"].contains(">rawYawInput"))
                                {
                                    gotRawYawInput = true;
                                }
                                if (t == "CANMotor" && j.contains("data") && j["data"].contains(">supplyVoltage"))
                                {
                                    gotSupplyVoltage = true;
                                }
                            }
                        }
                    }
                }
            }

            TEST_EXPECT_TRUE(ctx, server.IsClientConnected());
            TEST_EXPECT_TRUE(ctx, server.IsDriverStationEnabled());
            TEST_EXPECT_TRUE(ctx, server.HasJoystickActivity());
            TEST_EXPECT_TRUE(ctx, gotPong);
            TEST_EXPECT_TRUE(ctx, gotRawPositionInput);
            TEST_EXPECT_TRUE(ctx, gotRawYawInput);
            TEST_EXPECT_TRUE(ctx, gotSupplyVoltage);
            TEST_EXPECT_FALSE(ctx, gotNonPhoenixCtreSpam);

            Control::SimInputs liveInputs;
            TEST_EXPECT_TRUE(ctx, server.UpdateInputs(liveInputs));
            TEST_EXPECT_NEAR(ctx, liveInputs.motorCommands[4].demand, 9.0, 1e-3);  // Fragmented CAN 1 -> slot 4
            TEST_EXPECT_EQ(ctx, static_cast<int>(liveInputs.motorCommands[2].mode),
                static_cast<int>(Control::MotorControlMode::Voltage));
            TEST_EXPECT_NEAR(ctx, liveInputs.motorCommands[2].demand, 0.0, 1e-3); // CAN 4 -> slot 2
            TEST_EXPECT_NEAR(ctx, liveInputs.motorCommands[7].demand, 5.5, 1e-3);   // CAN 7 -> slot 7

            auto diag = server.GetDiagnosticsSnapshot();
            TEST_EXPECT_TRUE(ctx, diag.motorDevices.size() >= 3);

            // Send WebSocket Close (0x88) and verify server cleanly disconnects & resets state
            auto closeFrame = BuildMaskedClientFrame(0x88, "");
            SendAllClient(clientSock, closeFrame.data(), closeFrame.size());
            closesocket(clientSock);

            auto disconnectDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (server.IsClientConnected() && std::chrono::steady_clock::now() < disconnectDeadline)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            TEST_EXPECT_FALSE(ctx, server.IsClientConnected());
            TEST_EXPECT_FALSE(ctx, server.IsDriverStationEnabled());
            TEST_EXPECT_FALSE(ctx, server.HasReceivedDriverStationState());

            // Verify clean reconnect works after previous disconnect
            SOCKET clientSock2 = INVALID_SOCKET;
            const bool reconnected = connectClient(clientSock2, coalesced);
            TEST_EXPECT_TRUE(ctx, reconnected);
            if (!reconnected || clientSock2 == INVALID_SOCKET)
            {
                server.Stop();
                return;
            }
            auto reconnectDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while ((!server.IsClientConnected() || !server.IsDriverStationEnabled()) &&
                   std::chrono::steady_clock::now() < reconnectDeadline)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            TEST_EXPECT_TRUE(ctx, server.IsClientConnected());
            TEST_EXPECT_TRUE(ctx, server.IsDriverStationEnabled());

            closesocket(clientSock2);
            server.Stop();
        }();

        std::cout << "[DONE] HALSimBridgeTest\n";
    }
}