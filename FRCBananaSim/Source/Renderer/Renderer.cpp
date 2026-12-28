/**
 * @file Renderer.cpp
 * @brief OpenGL 3.3 Core Block 9 PBR renderer with static material-merged GLB batches, cached uniform locations, shadows, IBL, and HDR post-processing.
 */

#include "Renderer/Renderer.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/GlbMeshLoader.h"
#include "Renderer/IblEnvironment.h"
#include "Renderer/ShaderLibrary.h"
#include "Renderer/ShadowSystem.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Telemetry/SliceProfileStats.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"

#include "Renderer/GlApi.h"
#if !FRCBANANASIM_USE_GLES
#include <GLFW/glfw3.h>
#endif

#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#if !FRCBANANASIM_USE_GLES
#include <imgui/backend/imgui_impl_glfw.h>
#include <implot.h>
#endif
#include <imgui/backend/imgui_impl_opengl3.h>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <sstream>
#include <unordered_map>
#include <vector>

namespace FRCBananaSim::Renderer
{
    using Core::ECS::Components::WorldTransformComponent;
    using Components::MeshComponent;
    using Components::PrimitiveShape;
    using Utils::DebugDraw;
    using Utils::DebugLineVertex;
    using Utils::DebugDrawData;

    namespace
    {
        constexpr float kPi = 3.14159265358979323846f;

        struct MeshInstanceGpu
        {
            glm::mat4 model{ 1.0f };
            glm::mat3 normalMatrix{ 1.0f };
            glm::vec4 colorTint{ 1.0f };
        };

        void ComputeTangentForTri(GlbVertex& a, GlbVertex& b, GlbVertex& c)
        {
            const glm::vec3 e1 = b.position - a.position;
            const glm::vec3 e2 = c.position - a.position;
            const glm::vec2 d1 = b.texCoord0 - a.texCoord0;
            const glm::vec2 d2 = c.texCoord0 - a.texCoord0;
            const float denom = d1.x * d2.y - d2.x * d1.y;
            glm::vec3 t(1.0f, 0.0f, 0.0f);
            if (std::abs(denom) > 1e-8f)
            {
                t = glm::normalize((e1 * d2.y - e2 * d1.y) / denom);
            }
            else
            {
                const glm::vec3 up = (std::abs(a.normal.y) < 0.99f) ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
                t = glm::normalize(glm::cross(up, a.normal));
            }
            a.tangent = glm::vec4(t, 1.0f);
            b.tangent = glm::vec4(t, 1.0f);
            c.tangent = glm::vec4(t, 1.0f);
        }

        void PushTri(std::vector<GlbVertex>& v, const GlbVertex& a, const GlbVertex& b, const GlbVertex& c)
        {
            GlbVertex va = a, vb = b, vc = c;
            ComputeTangentForTri(va, vb, vc);
            v.push_back(va);
            v.push_back(vb);
            v.push_back(vc);
        }

        glm::mat4 ComputePrevModel(
            const glm::mat4& model,
            const glm::vec3& linVel,
            const glm::vec3& angVel,
            float exposureS)
        {
            if (exposureS <= 1e-7f) return model;
            const float linSpeedSq = glm::dot(linVel, linVel);
            const float angSpeed = glm::length(angVel);
            if (linSpeedSq < 1e-10f && angSpeed < 1e-6f) return model;

            const glm::vec3 p(model[3]);
            const glm::vec3 pPrev = p - linVel * exposureS;
            glm::mat4 rotMat(1.0f);
            if (angSpeed > 1e-6f)
            {
                const glm::quat dq = glm::angleAxis(-angSpeed * exposureS, angVel / angSpeed);
                rotMat = glm::mat4_cast(dq);
            }
            return glm::translate(glm::mat4(1.0f), pPrev)
                * rotMat
                * glm::translate(glm::mat4(1.0f), -p)
                * model;
        }

        std::vector<GlbVertex> GenerateCube()
        {
            std::vector<GlbVertex> v;
            auto face = [&](glm::vec3 n, glm::vec3 p0, glm::vec3 p1, glm::vec3 p2, glm::vec3 p3)
            {
                GlbVertex a{ p0, n, {0,0}, {0,0}, {1,0,0,1}, {1,1,1,1} };
                GlbVertex b{ p1, n, {1,0}, {1,0}, {1,0,0,1}, {1,1,1,1} };
                GlbVertex c{ p2, n, {1,1}, {1,1}, {1,0,0,1}, {1,1,1,1} };
                GlbVertex d{ p3, n, {0,1}, {0,1}, {1,0,0,1}, {1,1,1,1} };
                PushTri(v, a, b, c);
                PushTri(v, a, c, d);
            };
            face({ 0,0,1 }, { -0.5f,-0.5f,0.5f }, { 0.5f,-0.5f,0.5f }, { 0.5f,0.5f,0.5f }, { -0.5f,0.5f,0.5f });
            face({ 0,0,-1 }, { 0.5f,-0.5f,-0.5f }, { -0.5f,-0.5f,-0.5f }, { -0.5f,0.5f,-0.5f }, { 0.5f,0.5f,-0.5f });
            face({ 1,0,0 }, { 0.5f,-0.5f,0.5f }, { 0.5f,-0.5f,-0.5f }, { 0.5f,0.5f,-0.5f }, { 0.5f,0.5f,0.5f });
            face({ -1,0,0 }, { -0.5f,-0.5f,-0.5f }, { -0.5f,-0.5f,0.5f }, { -0.5f,0.5f,0.5f }, { -0.5f,0.5f,-0.5f });
            face({ 0,1,0 }, { -0.5f,0.5f,0.5f }, { 0.5f,0.5f,0.5f }, { 0.5f,0.5f,-0.5f }, { -0.5f,0.5f,-0.5f });
            face({ 0,-1,0 }, { -0.5f,-0.5f,-0.5f }, { 0.5f,-0.5f,-0.5f }, { 0.5f,-0.5f,0.5f }, { -0.5f,-0.5f,0.5f });
            return v;
        }

        std::vector<GlbVertex> GeneratePlane()
        {
            std::vector<GlbVertex> v;
            glm::vec3 n(0.0f, 1.0f, 0.0f);
            GlbVertex a{ {-0.5f, 0.0f, -0.5f}, n, {0,0}, {0,0}, {1,0,0,1}, {1,1,1,1} };
            GlbVertex b{ { 0.5f, 0.0f,  0.5f}, n, {1,1}, {1,1}, {1,0,0,1}, {1,1,1,1} };
            GlbVertex c{ { 0.5f, 0.0f, -0.5f}, n, {1,0}, {1,0}, {1,0,0,1}, {1,1,1,1} };
            GlbVertex d{ {-0.5f, 0.0f,  0.5f}, n, {0,1}, {0,1}, {1,0,0,1}, {1,1,1,1} };
            PushTri(v, a, b, c);
            PushTri(v, a, d, b);
            return v;
        }

        std::vector<GlbVertex> GenerateSphere(int rings = 10, int segments = 16)
        {
            std::vector<GlbVertex> v;
            const float radius = 0.5f;
            for (int i = 0; i < rings; ++i)
            {
                const float v0 = static_cast<float>(i) / rings;
                const float v1 = static_cast<float>(i + 1) / rings;
                const float lat0 = kPi * (-0.5f + v0);
                const float lat1 = kPi * (-0.5f + v1);
                const float y0 = std::sin(lat0), r0 = std::cos(lat0);
                const float y1 = std::sin(lat1), r1 = std::cos(lat1);

                for (int j = 0; j < segments; ++j)
                {
                    const float u0 = static_cast<float>(j) / segments;
                    const float u1 = static_cast<float>(j + 1) / segments;
                    const float lon0 = 2.0f * kPi * u0;
                    const float lon1 = 2.0f * kPi * u1;

                    glm::vec3 n00(r0 * std::cos(lon0), y0, r0 * std::sin(lon0));
                    glm::vec3 n01(r0 * std::cos(lon1), y0, r0 * std::sin(lon1));
                    glm::vec3 n10(r1 * std::cos(lon0), y1, r1 * std::sin(lon0));
                    glm::vec3 n11(r1 * std::cos(lon1), y1, r1 * std::sin(lon1));

                    GlbVertex a{ n00 * radius, glm::normalize(n00), {u0, v0}, {u0, v0}, {1,0,0,1}, {1,1,1,1} };
                    GlbVertex b{ n10 * radius, glm::normalize(n10), {u0, v1}, {u0, v1}, {1,0,0,1}, {1,1,1,1} };
                    GlbVertex c{ n11 * radius, glm::normalize(n11), {u1, v1}, {u1, v1}, {1,0,0,1}, {1,1,1,1} };
                    GlbVertex d{ n01 * radius, glm::normalize(n01), {u1, v0}, {u1, v0}, {1,0,0,1}, {1,1,1,1} };

                    PushTri(v, a, b, c);
                    PushTri(v, a, c, d);
                }
            }
            return v;
        }

        std::vector<GlbVertex> GenerateCylinderY(int segments = 16)
        {
            std::vector<GlbVertex> v;
            const float radius = 0.5f;
            const float halfHeight = 0.5f;

            for (int j = 0; j < segments; ++j)
            {
                const float u0 = static_cast<float>(j) / segments;
                const float u1 = static_cast<float>(j + 1) / segments;
                const float theta0 = 2.0f * kPi * u0;
                const float theta1 = 2.0f * kPi * u1;
                const float c0 = std::cos(theta0), s0 = std::sin(theta0);
                const float c1 = std::cos(theta1), s1 = std::sin(theta1);

                glm::vec3 n0(c0, 0.0f, s0), n1(c1, 0.0f, s1);
                glm::vec3 p00(c0 * radius, -halfHeight, s0 * radius);
                glm::vec3 p01(c0 * radius,  halfHeight, s0 * radius);
                glm::vec3 p10(c1 * radius, -halfHeight, s1 * radius);
                glm::vec3 p11(c1 * radius,  halfHeight, s1 * radius);

                PushTri(v,
                    GlbVertex{ p00, n0, {u0,0}, {u0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p10, n1, {u1,0}, {u1,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p11, n1, {u1,1}, {u1,1}, {1,0,0,1}, {1,1,1,1} });
                PushTri(v,
                    GlbVertex{ p00, n0, {u0,0}, {u0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p11, n1, {u1,1}, {u1,1}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p01, n0, {u0,1}, {u0,1}, {1,0,0,1}, {1,1,1,1} });

                PushTri(v,
                    GlbVertex{ {0, halfHeight, 0}, {0,1,0}, {0.5f,0.5f}, {0.5f,0.5f}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p01, {0,1,0}, {c0 * 0.5f + 0.5f, s0 * 0.5f + 0.5f}, {0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p11, {0,1,0}, {c1 * 0.5f + 0.5f, s1 * 0.5f + 0.5f}, {0,0}, {1,0,0,1}, {1,1,1,1} });

                PushTri(v,
                    GlbVertex{ {0, -halfHeight, 0}, {0,-1,0}, {0.5f,0.5f}, {0.5f,0.5f}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p10, {0,-1,0}, {c1 * 0.5f + 0.5f, s1 * 0.5f + 0.5f}, {0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p00, {0,-1,0}, {c0 * 0.5f + 0.5f, s0 * 0.5f + 0.5f}, {0,0}, {1,0,0,1}, {1,1,1,1} });
            }
            return v;
        }

        std::vector<GlbVertex> GenerateCylinderX(int segments = 16)
        {
            std::vector<GlbVertex> v;
            const float radius = 0.5f;
            const float halfWidth = 0.5f;

            for (int j = 0; j < segments; ++j)
            {
                const float u0 = static_cast<float>(j) / segments;
                const float u1 = static_cast<float>(j + 1) / segments;
                const float theta0 = 2.0f * kPi * u0;
                const float theta1 = 2.0f * kPi * u1;
                const float c0 = std::cos(theta0), s0 = std::sin(theta0);
                const float c1 = std::cos(theta1), s1 = std::sin(theta1);

                glm::vec3 n0(0.0f, c0, s0), n1(0.0f, c1, s1);
                glm::vec3 p00(-halfWidth, c0 * radius, s0 * radius);
                glm::vec3 p01( halfWidth, c0 * radius, s0 * radius);
                glm::vec3 p10(-halfWidth, c1 * radius, s1 * radius);
                glm::vec3 p11( halfWidth, c1 * radius, s1 * radius);

                PushTri(v,
                    GlbVertex{ p00, n0, {u0,0}, {u0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p10, n1, {u1,0}, {u1,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p11, n1, {u1,1}, {u1,1}, {1,0,0,1}, {1,1,1,1} });
                PushTri(v,
                    GlbVertex{ p00, n0, {u0,0}, {u0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p11, n1, {u1,1}, {u1,1}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p01, n0, {u0,1}, {u0,1}, {1,0,0,1}, {1,1,1,1} });

                PushTri(v,
                    GlbVertex{ {halfWidth, 0, 0}, {1,0,0}, {0.5f,0.5f}, {0.5f,0.5f}, {0,1,0,1}, {1,1,1,1} },
                    GlbVertex{ p01, {1,0,0}, {c0 * 0.5f + 0.5f, s0 * 0.5f + 0.5f}, {0,0}, {0,1,0,1}, {1,1,1,1} },
                    GlbVertex{ p11, {1,0,0}, {c1 * 0.5f + 0.5f, s1 * 0.5f + 0.5f}, {0,0}, {0,1,0,1}, {1,1,1,1} });

                PushTri(v,
                    GlbVertex{ {-halfWidth, 0, 0}, {-1,0,0}, {0.5f,0.5f}, {0.5f,0.5f}, {0,1,0,1}, {1,1,1,1} },
                    GlbVertex{ p10, {-1,0,0}, {c1 * 0.5f + 0.5f, s1 * 0.5f + 0.5f}, {0,0}, {0,1,0,1}, {1,1,1,1} },
                    GlbVertex{ p00, {-1,0,0}, {c0 * 0.5f + 0.5f, s0 * 0.5f + 0.5f}, {0,0}, {0,1,0,1}, {1,1,1,1} });
            }
            return v;
        }

        std::vector<GlbVertex> GenerateCone(int segments = 20)
        {
            std::vector<GlbVertex> v;
            const float radius = 0.5f;
            const float halfHeight = 0.5f;
            const float slopeLen = std::sqrt(radius * radius + 1.0f);
            const float nRad = 1.0f / slopeLen;
            const float nUp = radius / slopeLen;

            for (int j = 0; j < segments; ++j)
            {
                const float u0 = static_cast<float>(j) / segments;
                const float u1 = static_cast<float>(j + 1) / segments;
                const float theta0 = 2.0f * kPi * u0;
                const float theta1 = 2.0f * kPi * u1;
                const float c0 = std::cos(theta0), s0 = std::sin(theta0);
                const float c1 = std::cos(theta1), s1 = std::sin(theta1);
                const float cm = std::cos(0.5f * (theta0 + theta1));
                const float sm = std::sin(0.5f * (theta0 + theta1));

                glm::vec3 n0 = glm::normalize(glm::vec3(c0 * nRad, nUp, s0 * nRad));
                glm::vec3 n1 = glm::normalize(glm::vec3(c1 * nRad, nUp, s1 * nRad));
                glm::vec3 nApex = glm::normalize(glm::vec3(cm * nRad, nUp, sm * nRad));
                glm::vec3 p0(c0 * radius, -halfHeight, s0 * radius);
                glm::vec3 p1(c1 * radius, -halfHeight, s1 * radius);
                glm::vec3 apex(0.0f, halfHeight, 0.0f);

                PushTri(v,
                    GlbVertex{ p0, n0, {u0,0}, {u0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p1, n1, {u1,0}, {u1,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ apex, nApex, {0.5f * (u0 + u1), 1}, {0.5f * (u0 + u1), 1}, {1,0,0,1}, {1,1,1,1} });

                PushTri(v,
                    GlbVertex{ {0, -halfHeight, 0}, {0,-1,0}, {0.5f,0.5f}, {0.5f,0.5f}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p1, {0,-1,0}, {c1 * 0.5f + 0.5f, s1 * 0.5f + 0.5f}, {0,0}, {1,0,0,1}, {1,1,1,1} },
                    GlbVertex{ p0, {0,-1,0}, {c0 * 0.5f + 0.5f, s0 * 0.5f + 0.5f}, {0,0}, {1,0,0,1}, {1,1,1,1} });
            }
            return v;
        }

        std::vector<GlbVertex> GenerateTorus(int majorSegs = 28, int minorSegs = 14)
        {
            std::vector<GlbVertex> v;
            // Unit torus in XZ plane: outer diameter = 1.0 (R=0.5), Y height = 1.0 ([-0.5, +0.5]).
            // Default inner/outer ratio ~ 10/14 (matches FRC Note ring proportions).
            const float tubeRxz = 0.08f;
            const float centerR = 0.5f - tubeRxz;
            const float tubeRy = 0.5f;

            auto pt = [&](float theta, float phi) -> GlbVertex
            {
                const float ct = std::cos(theta), st = std::sin(theta);
                const float cp = std::cos(phi), sp = std::sin(phi);
                const float r = centerR + tubeRxz * cp;
                const glm::vec3 pos(r * ct, tubeRy * sp, r * st);
                const glm::vec3 norm = glm::normalize(glm::vec3(cp * ct / tubeRxz, sp / tubeRy, cp * st / tubeRxz));
                const float u = theta / (2.0f * kPi);
                const float vv = phi / (2.0f * kPi);
                return GlbVertex{ pos, norm, {u, vv}, {u, vv}, {-st, 0.0f, ct, 1.0f}, {1,1,1,1} };
            };

            for (int i = 0; i < majorSegs; ++i)
            {
                const float t0 = 2.0f * kPi * static_cast<float>(i) / majorSegs;
                const float t1 = 2.0f * kPi * static_cast<float>(i + 1) / majorSegs;
                for (int j = 0; j < minorSegs; ++j)
                {
                    const float p0 = 2.0f * kPi * static_cast<float>(j) / minorSegs;
                    const float p1 = 2.0f * kPi * static_cast<float>(j + 1) / minorSegs;
                    const GlbVertex v00 = pt(t0, p0);
                    const GlbVertex v10 = pt(t1, p0);
                    const GlbVertex v11 = pt(t1, p1);
                    const GlbVertex v01 = pt(t0, p1);
                    PushTri(v, v00, v10, v11);
                    PushTri(v, v00, v11, v01);
                }
            }
            return v;
        }

        void BindGlbVertexAndInstanceAttribs(GLuint vertexVbo, GLuint instanceVbo)
        {
            glBindBuffer(GL_ARRAY_BUFFER, vertexVbo);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GlbVertex), reinterpret_cast<void*>(offsetof(GlbVertex, position)));
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(GlbVertex), reinterpret_cast<void*>(offsetof(GlbVertex, normal)));
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(GlbVertex), reinterpret_cast<void*>(offsetof(GlbVertex, texCoord0)));
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, sizeof(GlbVertex), reinterpret_cast<void*>(offsetof(GlbVertex, texCoord1)));
            glEnableVertexAttribArray(3);
            glVertexAttribPointer(4, 4, GL_FLOAT, GL_FALSE, sizeof(GlbVertex), reinterpret_cast<void*>(offsetof(GlbVertex, tangent)));
            glEnableVertexAttribArray(4);
            glVertexAttribPointer(5, 4, GL_FLOAT, GL_FALSE, sizeof(GlbVertex), reinterpret_cast<void*>(offsetof(GlbVertex, color0)));
            glEnableVertexAttribArray(5);

            if (instanceVbo != 0)
            {
                glBindBuffer(GL_ARRAY_BUFFER, instanceVbo);
                for (GLuint col = 0; col < 4; ++col)
                {
                    const GLuint loc = 6 + col;
                    glEnableVertexAttribArray(loc);
                    glVertexAttribPointer(loc, 4, GL_FLOAT, GL_FALSE, sizeof(MeshInstanceGpu),
                        reinterpret_cast<void*>(offsetof(MeshInstanceGpu, model) + col * sizeof(glm::vec4)));
                    glVertexAttribDivisor(loc, 1);
                }
                for (GLuint col = 0; col < 3; ++col)
                {
                    const GLuint loc = 10 + col;
                    glEnableVertexAttribArray(loc);
                    glVertexAttribPointer(loc, 3, GL_FLOAT, GL_FALSE, sizeof(MeshInstanceGpu),
                        reinterpret_cast<void*>(offsetof(MeshInstanceGpu, normalMatrix) + col * sizeof(glm::vec3)));
                    glVertexAttribDivisor(loc, 1);
                }
                glEnableVertexAttribArray(13);
                glVertexAttribPointer(13, 4, GL_FLOAT, GL_FALSE, sizeof(MeshInstanceGpu),
                    reinterpret_cast<void*>(offsetof(MeshInstanceGpu, colorTint)));
                glVertexAttribDivisor(13, 1);
            }
        }

        struct PrimitiveMesh
        {
            GLuint vao = 0;
            GLuint vbo = 0;
            GLuint instanceVbo = 0;
            size_t instanceCapacityBytes = 0;
            GLsizei vertexCount = 0;
            GLsizei uploadedInstanceCount = 0;
        };

        PrimitiveMesh UploadPrimitiveMesh(const std::vector<GlbVertex>& vertices)
        {
            PrimitiveMesh mesh;
            mesh.vertexCount = static_cast<GLsizei>(vertices.size());
            glGenVertexArrays(1, &mesh.vao);
            glBindVertexArray(mesh.vao);
            glGenBuffers(1, &mesh.vbo);
            glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
            glBufferData(GL_ARRAY_BUFFER,
                static_cast<GLsizeiptr>(vertices.size() * sizeof(GlbVertex)),
                vertices.data(), GL_STATIC_DRAW);
            glGenBuffers(1, &mesh.instanceVbo);
            mesh.instanceCapacityBytes = 4096;
            glBindBuffer(GL_ARRAY_BUFFER, mesh.instanceVbo);
            glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(mesh.instanceCapacityBytes), nullptr, GL_STREAM_DRAW);
            BindGlbVertexAndInstanceAttribs(mesh.vbo, mesh.instanceVbo);
            glBindVertexArray(0);
            return mesh;
        }

        void UploadPrimitiveInstances(
            PrimitiveMesh& mesh,
            const PrimitiveInstance* instances,
            size_t count,
            std::vector<MeshInstanceGpu>& scratch)
        {
            if (!instances || count == 0)
            {
                mesh.uploadedInstanceCount = 0;
                return;
            }
            scratch.resize(count);
            for (size_t i = 0; i < count; ++i)
            {
                scratch[i].model = instances[i].model;
                scratch[i].normalMatrix = instances[i].normalMatrix;
                scratch[i].colorTint = instances[i].color;
            }
            const size_t bytes = count * sizeof(MeshInstanceGpu);
            glBindBuffer(GL_ARRAY_BUFFER, mesh.instanceVbo);
            if (bytes > mesh.instanceCapacityBytes)
            {
                mesh.instanceCapacityBytes = std::max(bytes, mesh.instanceCapacityBytes * 2);
                glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(mesh.instanceCapacityBytes), nullptr, GL_STREAM_DRAW);
            }
            glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), scratch.data());
            mesh.uploadedInstanceCount = static_cast<GLsizei>(count);
        }

        void FramebufferSizeCallback(GLFWwindow*, int width, int height)
        {
            if (width > 0 && height > 0)
            {
                glViewport(0, 0, width, height);
            }
        }

        GLenum MapGlWrap(int gltfWrap)
        {
            switch (gltfWrap)
            {
            case 33071: return GL_CLAMP_TO_EDGE;
            case 33648: return GL_MIRRORED_REPEAT;
            default: return GL_REPEAT;
            }
        }

        GLenum MapGlMinFilter(int gltfFilter)
        {
            switch (gltfFilter)
            {
            case 9728: return GL_NEAREST;
            case 9729: return GL_LINEAR;
            case 9984: return GL_NEAREST_MIPMAP_NEAREST;
            case 9985: return GL_LINEAR_MIPMAP_NEAREST;
            case 9986: return GL_NEAREST_MIPMAP_LINEAR;
            default: return GL_LINEAR_MIPMAP_LINEAR;
            }
        }

        GLenum MapGlMagFilter(int gltfFilter)
        {
            return (gltfFilter == 9728) ? GL_NEAREST : GL_LINEAR;
        }
    } // namespace

    struct Renderer::Impl
    {
        GLFWwindow* window = nullptr;
        bool valid = false;
        bool hiddenWindow = false;
        bool ownsContext = true;

        ShaderLibrary shaders;
        ShadowSystem shadowSystem;
        IblEnvironment iblEnvironment;

        RenderProfileStore profileStore;
        std::filesystem::path profileStorePath;
        std::string activeFieldKey;
        std::string activeRobotKey;

        std::vector<ArenaLight> arenaLights;
        ArenaRigParams lastLightsRig{};
        bool lightsDirty = true;
        glm::vec3 keyLightDir{ -0.26f, -0.94f, -0.20f };
        glm::vec3 keyLightColor{ 1.0f };

        std::string activeMatchAlliance;
        double matchTimeS = 0.0;
        double simClockS = 0.0;

        // HDR + Bloom offscreen targets
        GLuint hdrFbo = 0;
        GLuint hdrColorTex = 0;
        GLuint hdrDepthRbo = 0;
        int hdrWidth = 0;
        int hdrHeight = 0;

        GLuint bloomFbo = 0;
        GLuint bloomTex[2]{};
        int bloomWidth = 0;
        int bloomHeight = 0;
        GLuint postQuadVao = 0;
        GLuint black1x1Tex = 0;
        GLuint white1x1Tex = 0;

        std::unordered_map<PrimitiveShape, PrimitiveMesh> primitives;

        struct StaticMaterialBatch
        {
            int resolvedMaterialIndex = 0;
            GLuint vao = 0;
            GLuint vbo = 0;
            GLuint ebo = 0;
            GLsizei indexCount = 0;
            glm::vec3 localCenter{ 0.0f };
        };

        struct GlbCachedEntry
        {
            GlbPbrScene scene;
            std::string scopePrefix;
            std::vector<GLuint> gpuTextures;
            std::vector<ResolvedMaterial> resolvedMaterials;
            std::vector<int> instanceMaterialIndices;

            // Static geometry merged per unique ResolvedMaterial (10-35 draw calls for a whole 12,002-node field!)
            std::vector<StaticMaterialBatch> staticOpaqueBatches;
            std::vector<StaticMaterialBatch> staticTranslucentBatches;
            // Single merged opaque shadow mesh (1 draw call per shadow pass!)
            StaticMaterialBatch shadowOpaqueCombined;
            std::vector<StaticMaterialBatch> shadowMaskBatches;

            bool gpuGeometryBuilt = false;
            bool builtSmartPbrEnabled = true;
            bool builtCullHelpers = true;
        };
        std::unordered_map<std::string, GlbCachedEntry> glbCache;
        std::vector<std::string> glbLoadOrder;

        GLuint debugLineVao = 0;
        GLuint debugLineVbo = 0;
        GLuint prevModelsUbo = 0;
        uint32_t camNoiseFrame = 0;

        struct TransBatchRef
        {
            GlbCachedEntry* entry = nullptr;
            const StaticMaterialBatch* batch = nullptr;
            glm::mat4 rootModel{ 1.0f };
            glm::mat4 prevRootModel{ 1.0f };
            glm::mat3 rootNorm{ 1.0f };
            glm::vec4 tint{ 1.0f };
            float distSq = 0.0f;
        };

        std::vector<GlbCachedEntry*> opaqueGlbEntriesScratch;
        std::vector<GlbCachedEntry*> transGlbEntriesScratch;
        std::vector<MeshInstanceGpu> instanceUploadScratch;
        std::vector<glm::mat4> prevModelsScratch;
        std::vector<TransBatchRef> sortedTransScratch;
        std::vector<DebugLineVertex> extraTriVertsScratch;
        std::vector<DebugLineVertex> gridVertsScratch;
        std::vector<DebugLineVertex> triangleDrawVertsScratch;
        std::vector<GLuint> aprilTagTexScratch{ 0u };
        Utils::DebugDrawData debugDrawScratch;

        AprilTagTextureAtlas aprilTagAtlas;
        GLuint aprilTagQuadVao = 0;
        GLuint aprilTagQuadVbo = 0;
        GLuint aprilTagQuadEbo = 0;

        struct AsyncPboSlot
        {
            GLuint pbo = 0;
            GLsync fence = nullptr;
            uint32_t width = 0;
            uint32_t height = 0;
            size_t capacityBytes = 0;
            size_t readByteCount = 0;
            double captureSimTimeS = 0.0;
            uint64_t seq = 0;
            bool isGrayOnly = false;
            bool hasRgba = false;
            bool hasGray = false;
            bool pending = false;
        };

        struct CameraGpuTarget
        {
            static constexpr int kPboSlotCount = 3;
            int outWidth = 0;
            int outHeight = 0;
            int osWidth = 0;
            int osHeight = 0;

            GLuint hdrFbo = 0;
            GLuint hdrColorTex = 0;
            GLuint hdrVelTex = 0;
            GLuint hdrDepthRbo = 0;

            GLuint bloomFbo = 0;
            GLuint bloomTex[2]{};
            int bloomWidth = 0;
            int bloomHeight = 0;

            GLuint velFbo = 0;
            GLuint velTileTex = 0;
            GLuint velMaxTex = 0;
            int velTileW = 0;
            int velTileH = 0;

            GLuint outFbo = 0;
            GLuint outColorTex = 0;
            GLuint outDepthRbo = 0; // for explicit-Legacy direct geometry render into outFbo

            GLuint lumaFbo = 0;
            GLuint lumaTex = 0;
            int lumaWidth = 0;
            int lumaHeight = 0;

            AsyncPboSlot pboSlots[kPboSlotCount];
            int pboWriteIdx = 0;
            uint64_t pboNextSeq = 1;
        };
        std::unordered_map<std::string, CameraGpuTarget> camTargets;

        struct ViewportGpuTarget
        {
            int width = 0;
            int height = 0;

            GLuint hdrFbo = 0;
            GLuint hdrColorTex = 0;
            GLuint hdrDepthRbo = 0;

            GLuint bloomFbo = 0;
            GLuint bloomTex[2]{};
            int bloomWidth = 0;
            int bloomHeight = 0;

            GLuint outFbo = 0;
            GLuint outColorTex = 0;
            GLuint outDepthRbo = 0;
        };
        std::unordered_map<std::string, ViewportGpuTarget> viewportTargets;

        static void DestroyViewportTarget(ViewportGpuTarget& t)
        {
            auto delTex = [](GLuint& tex) { if (tex) { glDeleteTextures(1, &tex); tex = 0; } };
            auto delFbo = [](GLuint& fbo) { if (fbo) { glDeleteFramebuffers(1, &fbo); fbo = 0; } };
            delTex(t.hdrColorTex);
            delTex(t.bloomTex[0]);
            delTex(t.bloomTex[1]);
            delTex(t.outColorTex);
            if (t.hdrDepthRbo) { glDeleteRenderbuffers(1, &t.hdrDepthRbo); t.hdrDepthRbo = 0; }
            if (t.outDepthRbo) { glDeleteRenderbuffers(1, &t.outDepthRbo); t.outDepthRbo = 0; }
            delFbo(t.hdrFbo);
            delFbo(t.bloomFbo);
            delFbo(t.outFbo);
            t.width = t.height = t.bloomWidth = t.bloomHeight = 0;
        }

        ViewportGpuTarget& EnsureViewportTarget(const std::string& id, int w, int h)
        {
            const std::string key = id.empty() ? "default" : id;
            ViewportGpuTarget& t = viewportTargets[key];
            w = std::max(1, w);
            h = std::max(1, h);
            if (t.outFbo != 0 && t.width == w && t.height == h)
            {
                return t;
            }

            DestroyViewportTarget(t);
            t.width = w;
            t.height = h;

            glGenFramebuffers(1, &t.hdrFbo);
            glBindFramebuffer(GL_FRAMEBUFFER, t.hdrFbo);
            glGenTextures(1, &t.hdrColorTex);
            glBindTexture(GL_TEXTURE_2D, t.hdrColorTex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, w, h, 0, GL_RGBA, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.hdrColorTex, 0);

            glGenRenderbuffers(1, &t.hdrDepthRbo);
            glBindRenderbuffer(GL_RENDERBUFFER, t.hdrDepthRbo);
            glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, w, h);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, t.hdrDepthRbo);

            const int bw = std::max(1, w / 2);
            const int bh = std::max(1, h / 2);
            t.bloomWidth = bw;
            t.bloomHeight = bh;
            glGenFramebuffers(1, &t.bloomFbo);
            glGenTextures(2, t.bloomTex);
            for (int i = 0; i < 2; ++i)
            {
                glBindTexture(GL_TEXTURE_2D, t.bloomTex[i]);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, bw, bh, 0, GL_RGBA, GL_FLOAT, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            }

            glGenFramebuffers(1, &t.outFbo);
            glBindFramebuffer(GL_FRAMEBUFFER, t.outFbo);
            glGenTextures(1, &t.outColorTex);
            glBindTexture(GL_TEXTURE_2D, t.outColorTex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.outColorTex, 0);

            glGenRenderbuffers(1, &t.outDepthRbo);
            glBindRenderbuffer(GL_RENDERBUFFER, t.outDepthRbo);
            glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, w, h);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, t.outDepthRbo);

            glBindTexture(GL_TEXTURE_2D, 0);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            return t;
        }

        void DrawViewportGrid(const glm::mat4& viewMat, const glm::mat4& projMat, float halfExtentM, float stepM)
        {
            const GLuint lineProg = shaders.GetDebugLineProgram();
            if (!lineProg || debugLineVao == 0 || debugLineVbo == 0) return;

            const float step = std::max(0.1f, stepM);
            const int count = std::max(1, static_cast<int>(std::round(halfExtentM / step)));
            const float limit = static_cast<float>(count) * step;
            const float y = 0.002f;

            gridVertsScratch.clear();
            gridVertsScratch.reserve(static_cast<size_t>((count * 2 + 1) * 4 + 6));
            const glm::vec3 minorCol(0.32f, 0.36f, 0.42f);
            const glm::vec3 majorCol(0.45f, 0.50f, 0.58f);

            for (int i = -count; i <= count; ++i)
            {
                const float c = static_cast<float>(i) * step;
                const glm::vec3 col = (i == 0) ? majorCol : minorCol;
                gridVertsScratch.push_back({ { -limit, y, c }, col });
                gridVertsScratch.push_back({ {  limit, y, c }, col });
                gridVertsScratch.push_back({ { c, y, -limit }, col });
                gridVertsScratch.push_back({ { c, y,  limit }, col });
            }

            // World origin axes triad (+X Left/Red, +Y Up/Green, +Z Forward/Blue)
            gridVertsScratch.push_back({ { 0.0f, y + 0.002f, 0.0f }, { 0.90f, 0.20f, 0.20f } });
            gridVertsScratch.push_back({ { 0.6f, y + 0.002f, 0.0f }, { 0.90f, 0.20f, 0.20f } });
            gridVertsScratch.push_back({ { 0.0f, y + 0.002f, 0.0f }, { 0.20f, 0.85f, 0.25f } });
            gridVertsScratch.push_back({ { 0.0f, 0.602f,     0.0f }, { 0.20f, 0.85f, 0.25f } });
            gridVertsScratch.push_back({ { 0.0f, y + 0.002f, 0.0f }, { 0.25f, 0.45f, 0.95f } });
            gridVertsScratch.push_back({ { 0.0f, y + 0.002f, 0.6f }, { 0.25f, 0.45f, 0.95f } });

            const auto& cu = shaders.GetCommonUniformLocs();
            glUseProgram(lineProg);
            glUniformMatrix4fv(cu.debugLineView, 1, GL_FALSE, glm::value_ptr(viewMat));
            glUniformMatrix4fv(cu.debugLineProjection, 1, GL_FALSE, glm::value_ptr(projMat));

            glBindVertexArray(debugLineVao);
            glBindBuffer(GL_ARRAY_BUFFER, debugLineVbo);
            glBufferData(GL_ARRAY_BUFFER,
                static_cast<GLsizeiptr>(gridVertsScratch.size() * sizeof(DebugLineVertex)),
                gridVertsScratch.data(), GL_DYNAMIC_DRAW);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, position)));
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));

            glEnable(GL_DEPTH_TEST);
            glDepthMask(GL_FALSE);
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(gridVertsScratch.size()));
            glDepthMask(GL_TRUE);
            glBindVertexArray(0);
            glBindBuffer(GL_ARRAY_BUFFER, 0);
        }

        static void DestroyCameraTarget(CameraGpuTarget& t)
        {
            auto delTex = [](GLuint& tex) { if (tex) { glDeleteTextures(1, &tex); tex = 0; } };
            auto delFbo = [](GLuint& fbo) { if (fbo) { glDeleteFramebuffers(1, &fbo); fbo = 0; } };
            delTex(t.hdrColorTex);
            delTex(t.hdrVelTex);
            delTex(t.bloomTex[0]);
            delTex(t.bloomTex[1]);
            delTex(t.velTileTex);
            delTex(t.velMaxTex);
            delTex(t.outColorTex);
            delTex(t.lumaTex);
            if (t.hdrDepthRbo) { glDeleteRenderbuffers(1, &t.hdrDepthRbo); t.hdrDepthRbo = 0; }
            if (t.outDepthRbo) { glDeleteRenderbuffers(1, &t.outDepthRbo); t.outDepthRbo = 0; }
            delFbo(t.hdrFbo);
            delFbo(t.bloomFbo);
            delFbo(t.velFbo);
            delFbo(t.outFbo);
            delFbo(t.lumaFbo);
            for (auto& slot : t.pboSlots)
            {
                if (slot.fence) { glDeleteSync(slot.fence); slot.fence = nullptr; }
                if (slot.pbo) { glDeleteBuffers(1, &slot.pbo); slot.pbo = 0; }
                slot.width = slot.height = 0;
                slot.capacityBytes = 0;
                slot.readByteCount = 0;
                slot.pending = false;
            }
            t.pboWriteIdx = 0;
            t.outWidth = t.outHeight = t.osWidth = t.osHeight = t.bloomWidth = t.bloomHeight = t.velTileW = t.velTileH = t.lumaWidth = t.lumaHeight = 0;
        }

        CameraGpuTarget& EnsureCameraTarget(const std::string& name, int outW, int outH, int osW, int osH)
        {
            const std::string key = name.empty() ? "limelight" : name;
            CameraGpuTarget& t = camTargets[key];
            outW = std::max(1, outW);
            outH = std::max(1, outH);
            osW = std::max(1, osW);
            osH = std::max(1, osH);

            if (t.hdrFbo == 0 || t.osWidth != osW || t.osHeight != osH)
            {
                if (t.hdrColorTex) { glDeleteTextures(1, &t.hdrColorTex); t.hdrColorTex = 0; }
                if (t.hdrVelTex) { glDeleteTextures(1, &t.hdrVelTex); t.hdrVelTex = 0; }
                if (t.hdrDepthRbo) { glDeleteRenderbuffers(1, &t.hdrDepthRbo); t.hdrDepthRbo = 0; }
                if (t.hdrFbo) { glDeleteFramebuffers(1, &t.hdrFbo); t.hdrFbo = 0; }

                t.osWidth = osW;
                t.osHeight = osH;
                glGenFramebuffers(1, &t.hdrFbo);
                glBindFramebuffer(GL_FRAMEBUFFER, t.hdrFbo);

                glGenTextures(1, &t.hdrColorTex);
                glBindTexture(GL_TEXTURE_2D, t.hdrColorTex);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, osW, osH, 0, GL_RGBA, GL_FLOAT, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.hdrColorTex, 0);

                glGenTextures(1, &t.hdrVelTex);
                glBindTexture(GL_TEXTURE_2D, t.hdrVelTex);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RG16F, osW, osH, 0, GL_RG, GL_FLOAT, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, t.hdrVelTex, 0);

                glGenRenderbuffers(1, &t.hdrDepthRbo);
                glBindRenderbuffer(GL_RENDERBUFFER, t.hdrDepthRbo);
                glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, osW, osH);
                glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, t.hdrDepthRbo);

                const int bw = std::max(1, osW / 2);
                const int bh = std::max(1, osH / 2);
                if (t.bloomTex[0]) { glDeleteTextures(2, t.bloomTex); t.bloomTex[0] = t.bloomTex[1] = 0; }
                if (!t.bloomFbo) glGenFramebuffers(1, &t.bloomFbo);
                t.bloomWidth = bw;
                t.bloomHeight = bh;
                glGenTextures(2, t.bloomTex);
                for (int i = 0; i < 2; ++i)
                {
                    glBindTexture(GL_TEXTURE_2D, t.bloomTex[i]);
                    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, bw, bh, 0, GL_RGBA, GL_FLOAT, nullptr);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                }

                const int tw = std::max(1, (osW + 15) / 16);
                const int th = std::max(1, (osH + 15) / 16);
                if (t.velTileTex) { glDeleteTextures(1, &t.velTileTex); t.velTileTex = 0; }
                if (t.velMaxTex) { glDeleteTextures(1, &t.velMaxTex); t.velMaxTex = 0; }
                if (!t.velFbo) glGenFramebuffers(1, &t.velFbo);
                t.velTileW = tw;
                t.velTileH = th;
                auto makeVelTileTex = [&](GLuint& tex)
                {
                    glGenTextures(1, &tex);
                    glBindTexture(GL_TEXTURE_2D, tex);
                    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG16F, tw, th, 0, GL_RG, GL_FLOAT, nullptr);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                };
                makeVelTileTex(t.velTileTex);
                makeVelTileTex(t.velMaxTex);
            }

            if (t.outFbo == 0 || t.outWidth != outW || t.outHeight != outH)
            {
                if (t.outColorTex) { glDeleteTextures(1, &t.outColorTex); t.outColorTex = 0; }
                if (t.outFbo) { glDeleteFramebuffers(1, &t.outFbo); t.outFbo = 0; }
                t.outWidth = outW;
                t.outHeight = outH;
                glGenFramebuffers(1, &t.outFbo);
                glBindFramebuffer(GL_FRAMEBUFFER, t.outFbo);
                glGenTextures(1, &t.outColorTex);
                glBindTexture(GL_TEXTURE_2D, t.outColorTex);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, outW, outH, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.outColorTex, 0);
                if (t.outDepthRbo) { glDeleteRenderbuffers(1, &t.outDepthRbo); t.outDepthRbo = 0; }
                glGenRenderbuffers(1, &t.outDepthRbo);
                glBindRenderbuffer(GL_RENDERBUFFER, t.outDepthRbo);
                glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, outW, outH);
                glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, t.outDepthRbo);
                for (auto& slot : t.pboSlots)
                {
                    if (slot.fence) { glDeleteSync(slot.fence); slot.fence = nullptr; }
                    slot.pending = false;
                }
            }

            glBindTexture(GL_TEXTURE_2D, 0);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            return t;
        }

        glm::mat4 cachedView{ 1.0f };
        glm::mat4 cachedProj{ 1.0f };
        glm::mat4 cachedViewProj{ 1.0f };
        float cachedAspect = 16.0f / 9.0f;
        int fbWidth = 1600;
        int fbHeight = 900;

        GpuFrameStats frameStats;
        Camera camera;
        Input input;
        double lastFrameTime = 0.0;

        static void DestroyStaticBatch(StaticMaterialBatch& b)
        {
            if (b.vao) { glDeleteVertexArrays(1, &b.vao); b.vao = 0; }
            if (b.vbo) { glDeleteBuffers(1, &b.vbo); b.vbo = 0; }
            if (b.ebo) { glDeleteBuffers(1, &b.ebo); b.ebo = 0; }
            b.indexCount = 0;
        }

        static void DestroyEntryGpuGeometry(GlbCachedEntry& entry)
        {
            for (auto& b : entry.staticOpaqueBatches) DestroyStaticBatch(b);
            for (auto& b : entry.staticTranslucentBatches) DestroyStaticBatch(b);
            for (auto& b : entry.shadowMaskBatches) DestroyStaticBatch(b);
            DestroyStaticBatch(entry.shadowOpaqueCombined);
            entry.staticOpaqueBatches.clear();
            entry.staticTranslucentBatches.clear();
            entry.shadowMaskBatches.clear();
            entry.gpuGeometryBuilt = false;
        }

        static StaticMaterialBatch UploadStaticBatch(
            int matIdx,
            const std::vector<GlbVertex>& vertices,
            const std::vector<uint32_t>& indices,
            const glm::vec3& center)
        {
            StaticMaterialBatch b;
            b.resolvedMaterialIndex = matIdx;
            b.indexCount = static_cast<GLsizei>(indices.size());
            b.localCenter = center;
            if (vertices.empty() || indices.empty()) return b;

            glGenVertexArrays(1, &b.vao);
            glBindVertexArray(b.vao);

            glGenBuffers(1, &b.vbo);
            glBindBuffer(GL_ARRAY_BUFFER, b.vbo);
            glBufferData(GL_ARRAY_BUFFER,
                static_cast<GLsizeiptr>(vertices.size() * sizeof(GlbVertex)),
                vertices.data(), GL_STATIC_DRAW);

            glGenBuffers(1, &b.ebo);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, b.ebo);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)),
                indices.data(), GL_STATIC_DRAW);

            BindGlbVertexAndInstanceAttribs(b.vbo, 0);
            glBindVertexArray(0);
            return b;
        }

        void EnsureLights()
        {
            if (!lightsDirty && !(profileStore.globalProfile.rig == lastLightsRig))
            {
                lightsDirty = true;
            }
            if (!lightsDirty) return;
            arenaLights = ArenaLightingRig::GenerateArenaLights(profileStore.globalProfile.rig);
            ArenaLightingRig::ComputePrimaryKeyDirection(arenaLights, keyLightDir, keyLightColor);
            lastLightsRig = profileStore.globalProfile.rig;
            lightsDirty = false;
        }

        void EnsureHdrTargets(int w, int h)
        {
            w = std::max(1, w);
            h = std::max(1, h);
            if (hdrFbo != 0 && hdrWidth == w && hdrHeight == h) return;

            if (hdrColorTex) { glDeleteTextures(1, &hdrColorTex); hdrColorTex = 0; }
            if (hdrDepthRbo) { glDeleteRenderbuffers(1, &hdrDepthRbo); hdrDepthRbo = 0; }
            if (hdrFbo) { glDeleteFramebuffers(1, &hdrFbo); hdrFbo = 0; }

            hdrWidth = w;
            hdrHeight = h;
            glGenFramebuffers(1, &hdrFbo);
            glBindFramebuffer(GL_FRAMEBUFFER, hdrFbo);

            glGenTextures(1, &hdrColorTex);
            glBindTexture(GL_TEXTURE_2D, hdrColorTex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, hdrWidth, hdrHeight, 0, GL_RGBA, GL_FLOAT, nullptr);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, hdrColorTex, 0);

            glGenRenderbuffers(1, &hdrDepthRbo);
            glBindRenderbuffer(GL_RENDERBUFFER, hdrDepthRbo);
            glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, hdrWidth, hdrHeight);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, hdrDepthRbo);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);

            const int bw = std::max(1, hdrWidth / 2);
            const int bh = std::max(1, hdrHeight / 2);
            if (bloomWidth != bw || bloomHeight != bh || !bloomFbo)
            {
                if (bloomTex[0]) { glDeleteTextures(2, bloomTex); bloomTex[0] = bloomTex[1] = 0; }
                if (!bloomFbo) glGenFramebuffers(1, &bloomFbo);
                bloomWidth = bw;
                bloomHeight = bh;
                glGenTextures(2, bloomTex);
                for (int i = 0; i < 2; ++i)
                {
                    glBindTexture(GL_TEXTURE_2D, bloomTex[i]);
                    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, bloomWidth, bloomHeight, 0, GL_RGBA, GL_FLOAT, nullptr);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                }
            }
            glBindTexture(GL_TEXTURE_2D, 0);
        }

        void RebuildEntryMaterialsAndBatches(GlbCachedEntry& entry)
        {
            const SmartPbrSettings& smart = profileStore.globalProfile.smartPbr;
            SmartMaterialMapper::ResolveSceneMaterials(
                entry.scene,
                smart,
                &profileStore,
                activeFieldKey,
                activeRobotKey,
                entry.scopePrefix,
                entry.resolvedMaterials,
                entry.instanceMaterialIndices);

            // Fast path: if static geometry is already built with the same structural flags,
            // material slider/override edits only update resolvedMaterials in CPU memory (<0.1ms)!
            if (entry.gpuGeometryBuilt
                && entry.builtSmartPbrEnabled == smart.enabled
                && entry.builtCullHelpers == smart.cullInvisibleHelpers)
            {
                return;
            }

            DestroyEntryGpuGeometry(entry);
            entry.builtSmartPbrEnabled = smart.enabled;
            entry.builtCullHelpers = smart.cullInvisibleHelpers;

            const size_t matCount = entry.resolvedMaterials.size();
            struct CpuAccum
            {
                std::vector<GlbVertex> verts;
                std::vector<uint32_t> indices;
                glm::vec3 posSum{ 0.0f };
                size_t posCount = 0;
            };
            std::vector<CpuAccum> perMat(matCount);
            CpuAccum shadowOpaqueAccum;

            // Pre-count vertices and indices per material so we reserve() ONCE (avoiding O(N^2) reallocations)
            std::vector<size_t> matVertTotals(matCount, 0);
            std::vector<size_t> matIdxTotals(matCount, 0);
            size_t shadowVertTotal = 0;
            size_t shadowIdxTotal = 0;
            for (size_t i = 0; i < entry.scene.instances.size(); ++i)
            {
                const auto& inst = entry.scene.instances[i];
                const int matIdx = entry.instanceMaterialIndices[i];
                if (matIdx < 0 || static_cast<size_t>(matIdx) >= matCount) continue;
                const ResolvedMaterial& rm = entry.resolvedMaterials[matIdx];
                if (smart.cullInvisibleHelpers && rm.isInvisibleHelper) continue;
                if (rm.baseColorFactor.a <= 0.001f) continue;
                const auto& prim = entry.scene.meshes[inst.meshIndex].primitives[inst.primitiveIndex];
                if (prim.vertices.empty() || prim.indices.empty()) continue;
                matVertTotals[matIdx] += prim.vertices.size();
                matIdxTotals[matIdx] += prim.indices.size();
                const bool includeInShadow = (rm.alphaMode == GlbAlphaMode::Opaque && rm.baseColorFactor.a >= 0.999f)
                    && (entry.scene.instances.size() <= 64
                        || glm::length(prim.boundsMax - prim.boundsMin) * std::max({ glm::length(glm::vec3(inst.worldTransform[0])), glm::length(glm::vec3(inst.worldTransform[1])), glm::length(glm::vec3(inst.worldTransform[2])) }) >= 0.14f);
                if (includeInShadow)
                {
                    shadowVertTotal += prim.vertices.size();
                    shadowIdxTotal += prim.indices.size();
                }
            }
            for (size_t mi = 0; mi < matCount; ++mi)
            {
                perMat[mi].verts.reserve(matVertTotals[mi]);
                perMat[mi].indices.reserve(matIdxTotals[mi]);
            }
            shadowOpaqueAccum.verts.reserve(shadowVertTotal);
            shadowOpaqueAccum.indices.reserve(shadowIdxTotal);

            for (size_t i = 0; i < entry.scene.instances.size(); ++i)
            {
                const auto& inst = entry.scene.instances[i];
                const int matIdx = entry.instanceMaterialIndices[i];
                if (matIdx < 0 || static_cast<size_t>(matIdx) >= matCount) continue;
                const ResolvedMaterial& rm = entry.resolvedMaterials[matIdx];

                if (smart.cullInvisibleHelpers && rm.isInvisibleHelper) continue;
                if (rm.baseColorFactor.a <= 0.001f) continue;

                const auto& prim = entry.scene.meshes[inst.meshIndex].primitives[inst.primitiveIndex];
                if (prim.vertices.empty() || prim.indices.empty()) continue;

                const glm::mat4& M = inst.worldTransform;
                const glm::mat3 m3(M);
                if (std::abs(glm::determinant(m3)) < 1e-12f) continue;
                const glm::mat3 NMat = glm::transpose(glm::inverse(m3));

                // Append to per-resolved-material merged buffer
                {
                    CpuAccum& dst = perMat[matIdx];
                    const uint32_t base = static_cast<uint32_t>(dst.verts.size());
                    for (const GlbVertex& sv : prim.vertices)
                    {
                        GlbVertex tv = sv;
                        tv.position = glm::vec3(M * glm::vec4(sv.position, 1.0f));
                        tv.normal = glm::normalize(NMat * sv.normal);
                        const glm::vec3 t = glm::normalize(NMat * glm::vec3(sv.tangent));
                        tv.tangent = glm::vec4(t, sv.tangent.w);
                        dst.verts.push_back(tv);
                        dst.posSum += tv.position;
                        ++dst.posCount;
                    }
                    for (uint32_t idx : prim.indices)
                    {
                        dst.indices.push_back(base + idx);
                    }
                }

                // Append opaque (non-Blend, non-Mask) geometry into 1 single combined shadow buffer
                const bool includeInShadow = (rm.alphaMode == GlbAlphaMode::Opaque && rm.baseColorFactor.a >= 0.999f)
                    && (entry.scene.instances.size() <= 64
                        || glm::length(prim.boundsMax - prim.boundsMin) * std::max({ glm::length(glm::vec3(M[0])), glm::length(glm::vec3(M[1])), glm::length(glm::vec3(M[2])) }) >= 0.14f);
                if (includeInShadow)
                {
                    const uint32_t sbase = static_cast<uint32_t>(shadowOpaqueAccum.verts.size());
                    const CpuAccum& srcMatBuf = perMat[matIdx];
                    const size_t newStart = srcMatBuf.verts.size() - prim.vertices.size();
                    shadowOpaqueAccum.verts.insert(
                        shadowOpaqueAccum.verts.end(),
                        srcMatBuf.verts.begin() + static_cast<std::ptrdiff_t>(newStart),
                        srcMatBuf.verts.end());
                    for (uint32_t idx : prim.indices)
                    {
                        shadowOpaqueAccum.indices.push_back(sbase + idx);
                    }
                }
            }

            for (size_t mi = 0; mi < matCount; ++mi)
            {
                const CpuAccum& acc = perMat[mi];
                if (acc.indices.empty()) continue;
                const ResolvedMaterial& rm = entry.resolvedMaterials[mi];
                const glm::vec3 center = (acc.posCount > 0)
                    ? (acc.posSum / static_cast<float>(acc.posCount))
                    : glm::vec3(0.0f);

                const bool isTranslucent = (rm.alphaMode == GlbAlphaMode::Blend) || (rm.baseColorFactor.a < 0.999f);
                StaticMaterialBatch gpu = UploadStaticBatch(static_cast<int>(mi), acc.verts, acc.indices, center);
                if (isTranslucent)
                {
                    entry.staticTranslucentBatches.push_back(gpu);
                }
                else
                {
                    entry.staticOpaqueBatches.push_back(gpu);
                    if (rm.alphaMode == GlbAlphaMode::Mask)
                    {
                        entry.shadowMaskBatches.push_back(UploadStaticBatch(static_cast<int>(mi), acc.verts, acc.indices, center));
                    }
                }
            }

            if (!shadowOpaqueAccum.indices.empty())
            {
                entry.shadowOpaqueCombined = UploadStaticBatch(
                    -1, shadowOpaqueAccum.verts, shadowOpaqueAccum.indices, glm::vec3(0.0f));
            }
            entry.gpuGeometryBuilt = true;
        }

        GlbCachedEntry* LoadOrGetGlbModel(const std::string& path, const std::string& scopeKey = "")
        {
            if (path.empty()) return nullptr;
            auto it = glbCache.find(path);
            if (it != glbCache.end()) return &it->second;

            GlbCachedEntry entry;
            if (!LoadGlbPbrScene(path, entry.scene, true)) return nullptr;

            if (!scopeKey.empty())
            {
                entry.scopePrefix = scopeKey + ":";
            }
            else
            {
                const std::string stem = std::filesystem::path(path).stem().string();
                entry.scopePrefix = stem.empty() ? "asset:" : (stem + ":");
            }

            entry.gpuTextures.resize(entry.scene.textures.size(), 0);
            for (size_t ti = 0; ti < entry.scene.textures.size(); ++ti)
            {
                const GlbTextureData& td = entry.scene.textures[ti];
                if (td.width <= 0 || td.height <= 0 || td.rgba8.empty()) continue;

                GLuint tex = 0;
                glGenTextures(1, &tex);
                glBindTexture(GL_TEXTURE_2D, tex);
                const GLint internalFmt = td.srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8;
                glTexImage2D(GL_TEXTURE_2D, 0, internalFmt, td.width, td.height, 0, GL_RGBA, GL_UNSIGNED_BYTE, td.rgba8.data());
                glGenerateMipmap(GL_TEXTURE_2D);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, MapGlWrap(td.sampler.wrapS));
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, MapGlWrap(td.sampler.wrapT));
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, MapGlMinFilter(td.sampler.minFilter));
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, MapGlMagFilter(td.sampler.magFilter));
                entry.gpuTextures[ti] = tex;
            }
            glBindTexture(GL_TEXTURE_2D, 0);

            RebuildEntryMaterialsAndBatches(entry);
            glbLoadOrder.push_back(path);
            return &glbCache.emplace(path, std::move(entry)).first->second;
        }

        void BindMaterialUniforms(const PbrUniformLocs& loc, const ResolvedMaterial& rm, const std::vector<GLuint>& gpuTextures, bool legacyFast = false)
        {
            if (loc.uBaseColorFactor >= 0) glUniform4fv(loc.uBaseColorFactor, 1, glm::value_ptr(rm.baseColorFactor));
            if (loc.uEmissiveFactor >= 0) glUniform3fv(loc.uEmissiveFactor, 1, glm::value_ptr(rm.emissiveFactor));
            if (loc.uEmissiveStrength >= 0) glUniform1f(loc.uEmissiveStrength, rm.emissiveStrength);
            if (loc.uAlphaCutoff >= 0) glUniform1f(loc.uAlphaCutoff, rm.alphaCutoff);
            if (loc.uAlphaMode >= 0) glUniform1i(loc.uAlphaMode, static_cast<int>(rm.alphaMode));
            if (loc.uUnlit >= 0) glUniform1i(loc.uUnlit, rm.unlit ? 1 : 0);
            if (loc.uDoubleSided >= 0) glUniform1i(loc.uDoubleSided, rm.doubleSided ? 1 : 0);
            if (loc.uAllianceLink >= 0) glUniform1i(loc.uAllianceLink, static_cast<int>(rm.allianceLink));

            if (loc.uBaseColorTransform >= 0)
            {
                const glm::vec4 xform(
                    rm.baseColorTexture.offset.x,
                    rm.baseColorTexture.offset.y,
                    rm.baseColorTexture.scale.x,
                    rm.baseColorTexture.scale.y);
                glUniform4fv(loc.uBaseColorTransform, 1, glm::value_ptr(xform));
            }

            auto bindTex = [&](const GlbTextureBinding& b, int unit, GLint flagLoc)
            {
                GLuint glTex = 0;
                if (b.textureIndex >= 0 && b.textureIndex < static_cast<int>(gpuTextures.size()))
                {
                    glTex = gpuTextures[b.textureIndex];
                }
                glActiveTexture(GL_TEXTURE0 + unit);
                glBindTexture(GL_TEXTURE_2D, glTex ? glTex : white1x1Tex);
                if (flagLoc >= 0) glUniform1i(flagLoc, glTex ? 1 : 0);
            };
            bindTex(rm.baseColorTexture, 0, loc.uHasBaseColorMap);
            bindTex(rm.emissiveTexture, 4, loc.uHasEmissiveMap);

            if (!legacyFast)
            {
                if (loc.uMetallicFactor >= 0) glUniform1f(loc.uMetallicFactor, rm.metallicFactor);
                if (loc.uRoughnessFactor >= 0) glUniform1f(loc.uRoughnessFactor, rm.roughnessFactor);
                if (loc.uClearcoatFactor >= 0) glUniform1f(loc.uClearcoatFactor, rm.clearcoatFactor);
                if (loc.uClearcoatRoughnessFactor >= 0) glUniform1f(loc.uClearcoatRoughnessFactor, rm.clearcoatRoughnessFactor);
                if (loc.uIor >= 0) glUniform1f(loc.uIor, rm.ior);
                if (loc.uSpecularFactor >= 0) glUniform1f(loc.uSpecularFactor, rm.specularFactor);
                if (loc.uSpecularColorFactor >= 0) glUniform3fv(loc.uSpecularColorFactor, 1, glm::value_ptr(rm.specularColorFactor));
                if (loc.uNormalScale >= 0) glUniform1f(loc.uNormalScale, rm.normalScale);
                if (loc.uOcclusionStrength >= 0) glUniform1f(loc.uOcclusionStrength, rm.occlusionStrength);
                if (loc.uWearCategory >= 0) glUniform1i(loc.uWearCategory, static_cast<int>(rm.wearCategory));
                if (loc.uScratchMultiplier >= 0) glUniform1f(loc.uScratchMultiplier, rm.scratchMultiplier);
                if (loc.uCarpetWeaveStrength >= 0) glUniform1f(loc.uCarpetWeaveStrength, rm.carpetWeaveStrength);
                bindTex(rm.metallicRoughnessTexture, 1, loc.uHasMetRoughMap);
                bindTex(rm.normalTexture, 2, loc.uHasNormalMap);
                bindTex(rm.occlusionTexture, 3, loc.uHasOcclusionMap);
                bindTex(rm.clearcoatTexture, 5, loc.uHasClearcoatMap);
                bindTex(rm.clearcoatNormalTexture, 6, loc.uHasClearcoatNormalMap);
            }

            if (rm.doubleSided) glDisable(GL_CULL_FACE);
            else glEnable(GL_CULL_FACE);
        }

        void BindDefaultPrimitiveMaterial(const PbrUniformLocs& loc, bool legacyFast = false)
        {
            ResolvedMaterial def;
            def.baseColorFactor = glm::vec4(1.0f);
            def.metallicFactor = 0.08f;
            def.roughnessFactor = 0.45f;
            def.wearCategory = WearCategory::Metal;
            def.doubleSided = true;
            static const std::vector<GLuint> noTex;
            BindMaterialUniforms(loc, def, noTex, legacyFast);
        }

        void UploadFrameUniforms(
            const PbrUniformLocs& loc,
            const RenderProfile& profile,
            const glm::mat4& viewMat,
            const glm::mat4& viewProjMat,
            const glm::vec3& camPos,
            const glm::mat4& prevViewProjMat = glm::mat4(1.0f))
        {
            if (loc.uViewProj >= 0) glUniformMatrix4fv(loc.uViewProj, 1, GL_FALSE, glm::value_ptr(viewProjMat));
            if (loc.uPrevViewProj >= 0) glUniformMatrix4fv(loc.uPrevViewProj, 1, GL_FALSE, glm::value_ptr(prevViewProjMat));
            if (loc.uView >= 0) glUniformMatrix4fv(loc.uView, 1, GL_FALSE, glm::value_ptr(viewMat));
            if (loc.uCamPos >= 0) glUniform3fv(loc.uCamPos, 1, glm::value_ptr(camPos));
            if (loc.uTimeS >= 0) glUniform1f(loc.uTimeS, static_cast<float>(simClockS));

            glm::vec4 posRange[24]{};
            glm::vec4 dirCosOut[24]{};
            glm::vec4 colorInt[24]{};
            glm::vec4 cosInRadSlot[24]{};
            int activeCount = 0;

            for (size_t i = 0; i < arenaLights.size() && activeCount < 24; ++i)
            {
                const ArenaLight& l = arenaLights[i];
                if (!l.enabled) continue;
                posRange[activeCount] = glm::vec4(l.position, l.rangeM);
                dirCosOut[activeCount] = glm::vec4(l.direction, std::cos(glm::radians(l.outerConeDeg)));
                colorInt[activeCount] = glm::vec4(l.color, l.intensity);
                const int slot = shadowSystem.GetLightShadowSlot(static_cast<int>(i));
                cosInRadSlot[activeCount] = glm::vec4(
                    std::cos(glm::radians(l.innerConeDeg)),
                    l.virtualEmitterRadiusM,
                    static_cast<float>(slot),
                    l.castsShadow ? 1.0f : 0.0f);
                ++activeCount;
            }
            frameStats.activeLights = activeCount;

            if (loc.uLightCount >= 0) glUniform1i(loc.uLightCount, activeCount);
            if (activeCount > 0)
            {
                if (loc.uLightPosRange >= 0) glUniform4fv(loc.uLightPosRange, activeCount, glm::value_ptr(posRange[0]));
                if (loc.uLightDirCosOut >= 0) glUniform4fv(loc.uLightDirCosOut, activeCount, glm::value_ptr(dirCosOut[0]));
                if (loc.uLightColorInt >= 0) glUniform4fv(loc.uLightColorInt, activeCount, glm::value_ptr(colorInt[0]));
                if (loc.uLightCosInRadSlot >= 0) glUniform4fv(loc.uLightCosInRadSlot, activeCount, glm::value_ptr(cosInRadSlot[0]));
            }
            if (loc.uKeyDir >= 0) glUniform3fv(loc.uKeyDir, 1, glm::value_ptr(keyLightDir));
            if (loc.uKeyColor >= 0) glUniform3fv(loc.uKeyColor, 1, glm::value_ptr(keyLightColor));

            glm::vec3 matchCol(0.15f, 0.45f, 1.0f);
            if (activeMatchAlliance == "Red") matchCol = glm::vec3(1.0f, 0.12f, 0.12f);
            else if (activeMatchAlliance == "Blue") matchCol = glm::vec3(0.12f, 0.40f, 1.0f);

            const float pulse = profile.allianceEmissive.pulseDepth
                * std::sin(static_cast<float>(simClockS) * 2.0f * kPi * profile.allianceEmissive.pulseSpeedHz);
            if (loc.uAllianceEmissiveMode >= 0) glUniform1i(loc.uAllianceEmissiveMode, static_cast<int>(profile.allianceEmissive.mode));
            if (loc.uMatchActiveColor >= 0) glUniform3fv(loc.uMatchActiveColor, 1, glm::value_ptr(matchCol));
            if (loc.uAllianceCustomColor >= 0) glUniform3fv(loc.uAllianceCustomColor, 1, glm::value_ptr(profile.allianceEmissive.customRgb));
            if (loc.uAllianceEmissiveStrength >= 0) glUniform1f(loc.uAllianceEmissiveStrength, profile.allianceEmissive.emissiveStrength);
            if (loc.uAlliancePulse >= 0) glUniform1f(loc.uAlliancePulse, pulse);

            if (loc.uWearIntensity >= 0) glUniform1f(loc.uWearIntensity, profile.wear.wearIntensity);
            if (loc.uScratchScale >= 0) glUniform1f(loc.uScratchScale, profile.wear.scratchScale);
            if (loc.uScuffScale >= 0) glUniform1f(loc.uScuffScale, profile.wear.scuffScale);
            if (loc.uWearMask >= 0)
            {
                const glm::vec3 wearMask(
                    profile.wear.applyToPolycarbonate ? 1.0f : 0.0f,
                    profile.wear.applyToMetals ? 1.0f : 0.0f,
                    profile.wear.applyToField ? 1.0f : 0.0f);
                glUniform3fv(loc.uWearMask, 1, glm::value_ptr(wearMask));
            }
            if (loc.uDiagnosticMode >= 0)
            {
                const int diagInt = (profile.diagnosticMode != DiagnosticChannelMode::None)
                    ? static_cast<int>(profile.diagnosticMode)
                    : ((profile.fidelityTier == RenderFidelityTier::DiagnosticClay) ? 1 : 0);
                glUniform1i(loc.uDiagnosticMode, diagInt);
            }
            if (loc.uIblEnabled >= 0) glUniform1i(loc.uIblEnabled, profile.ibl.enabled ? 1 : 0);
            if (loc.uIblIntensity >= 0) glUniform1f(loc.uIblIntensity, profile.ibl.intensity);
        }

        void RenderGeometryPass(
            const RenderFrameSubmission& submission,
            const std::vector<GlbCachedEntry*>& opaqueGlbEntries,
            const std::vector<GlbCachedEntry*>& transGlbEntries,
            const RenderProfile& profile,
            ShadowProjectionMode effectiveShadowProj,
            RenderFidelityTier effectiveTier,
            const glm::mat4& viewMat,
            const glm::mat4& viewProjMat,
            const glm::vec3& camPos,
            const glm::mat4& prevViewProjMat,
            bool writeVelocity,
            float exposureS,
            bool countStats)
        {
            const bool legacyFast = (effectiveTier == RenderFidelityTier::LowLegacy);
            const ShadowProjectionMode shadowProj = effectiveShadowProj;
            const ShadowFilterMode shadowFilter = profile.shadows.filterMode;

            glEnable(GL_DEPTH_TEST);
            glDepthMask(GL_TRUE);
            glDisable(GL_BLEND);

#if !FRCBANANASIM_USE_GLES
            if (!writeVelocity && profile.diagnosticMode == DiagnosticChannelMode::WireframeOverlay)
            {
                glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
            }
#endif

            auto uploadPrevModels = [&](const PrimitiveInstance* instances, size_t count, const PbrUniformLocs& loc)
            {
                if (!writeVelocity) return;
                if (instances && count > 0 && prevModelsUbo != 0)
                {
                    const size_t n = std::min<size_t>(count, 256);
                    prevModelsScratch.resize(n);
                    for (size_t i = 0; i < n; ++i)
                    {
                        prevModelsScratch[i] = ComputePrevModel(
                            instances[i].model,
                            instances[i].linearVelocity,
                            instances[i].angularVelocity,
                            exposureS);
                    }
                    glBindBuffer(GL_UNIFORM_BUFFER, prevModelsUbo);
                    glBufferSubData(GL_UNIFORM_BUFFER, 0, static_cast<GLsizeiptr>(n * sizeof(glm::mat4)), prevModelsScratch.data());
                    glBindBufferBase(GL_UNIFORM_BUFFER, 0, prevModelsUbo);
                    if (loc.uHasPrevModels >= 0) glUniform1i(loc.uHasPrevModels, 1);
                }
                else if (loc.uHasPrevModels >= 0)
                {
                    glUniform1i(loc.uHasPrevModels, 0);
                }
            };

            if (!submission.opaquePrimitives.empty())
            {
                const PbrShaderKey instKey{ effectiveTier, shadowProj, shadowFilter, true, writeVelocity };
                const GLuint instProg = shaders.GetPbrProgram(instKey);
                if (instProg)
                {
                    const auto& loc = shaders.GetPbrUniformLocs(instProg);
                    glUseProgram(instProg);
                    UploadFrameUniforms(loc, profile, viewMat, viewProjMat, camPos, prevViewProjMat);
                    if (!legacyFast) iblEnvironment.BindForPbrPass();
                    if (shadowProj != ShadowProjectionMode::Off) shadowSystem.BindForPbrPass(loc, profile.shadows);
                    BindDefaultPrimitiveMaterial(loc, legacyFast);

                    for (const auto& pv : submission.opaquePrimitives)
                    {
                        auto pit = primitives.find(pv.shape);
                        if (pit == primitives.end() || pit->second.uploadedInstanceCount == 0) continue;
                        uploadPrevModels(pv.instances, pv.count, loc);
                        glBindVertexArray(pit->second.vao);
                        glDrawArraysInstanced(GL_TRIANGLES, 0, pit->second.vertexCount, pit->second.uploadedInstanceCount);
                        if (countStats)
                        {
                            ++frameStats.drawCalls;
                            ++frameStats.instancedBatches;
                            frameStats.trianglesSubmitted += static_cast<uint64_t>(pit->second.vertexCount / 3) * pit->second.uploadedInstanceCount;
                        }
                    }
                }
            }

            if (!submission.opaqueGlbs.empty())
            {
                const PbrShaderKey staticKey{ effectiveTier, shadowProj, shadowFilter, false, writeVelocity };
                const GLuint staticProg = shaders.GetPbrProgram(staticKey);
                if (staticProg)
                {
                    const auto& loc = shaders.GetPbrUniformLocs(staticProg);
                    glUseProgram(staticProg);
                    UploadFrameUniforms(loc, profile, viewMat, viewProjMat, camPos, prevViewProjMat);
                    if (!legacyFast) iblEnvironment.BindForPbrPass();
                    if (shadowProj != ShadowProjectionMode::Off) shadowSystem.BindForPbrPass(loc, profile.shadows);

                    for (size_t gi = 0; gi < submission.opaqueGlbs.size(); ++gi)
                    {
                        auto* entry = opaqueGlbEntries[gi];
                        if (!entry) continue;
                        const auto& sub = submission.opaqueGlbs[gi];
                        const glm::mat4 rootModel = glm::translate(glm::mat4(1.0f), sub.position)
                            * glm::mat4_cast(sub.rotation)
                            * glm::scale(glm::mat4(1.0f), sub.scale);
                        const glm::mat3 rootNorm = glm::transpose(glm::inverse(glm::mat3(rootModel)));

                        if (loc.uModel >= 0) glUniformMatrix4fv(loc.uModel, 1, GL_FALSE, glm::value_ptr(rootModel));
                        if (writeVelocity && loc.uPrevModel >= 0)
                        {
                            const glm::mat4 prevModel = ComputePrevModel(rootModel, sub.linearVelocity, sub.angularVelocity, exposureS);
                            glUniformMatrix4fv(loc.uPrevModel, 1, GL_FALSE, glm::value_ptr(prevModel));
                        }
                        if (loc.uNormalMat >= 0) glUniformMatrix3fv(loc.uNormalMat, 1, GL_FALSE, glm::value_ptr(rootNorm));
                        if (loc.uColorTint >= 0) glUniform4fv(loc.uColorTint, 1, glm::value_ptr(sub.tint));

                        for (const auto& batch : entry->staticOpaqueBatches)
                        {
                            if (batch.indexCount == 0) continue;
                            const auto& rm = entry->resolvedMaterials[batch.resolvedMaterialIndex];
                            BindMaterialUniforms(loc, rm, entry->gpuTextures, legacyFast);
                            glBindVertexArray(batch.vao);
                            glDrawElements(GL_TRIANGLES, batch.indexCount, GL_UNSIGNED_INT, nullptr);
                            if (countStats)
                            {
                                ++frameStats.drawCalls;
                                frameStats.trianglesSubmitted += static_cast<uint64_t>(batch.indexCount / 3);
                            }
                        }
                    }
                }
            }

            if (submission.aprilTagQuads && !submission.aprilTagQuads->empty() && aprilTagQuadVao != 0)
            {
                const PbrShaderKey staticKey{ effectiveTier, shadowProj, shadowFilter, false, writeVelocity };
                const GLuint staticProg = shaders.GetPbrProgram(staticKey);
                if (staticProg)
                {
                    const auto& loc = shaders.GetPbrUniformLocs(staticProg);
                    glUseProgram(staticProg);
                    UploadFrameUniforms(loc, profile, viewMat, viewProjMat, camPos, prevViewProjMat);
                    if (!legacyFast) iblEnvironment.BindForPbrPass();
                    if (shadowProj != ShadowProjectionMode::Off) shadowSystem.BindForPbrPass(loc, profile.shadows);

                    glBindVertexArray(aprilTagQuadVao);
                    for (const auto& q : *submission.aprilTagQuads)
                    {
                        const auto* texEntry = aprilTagAtlas.GetOrCreateTexture(q.family, q.tagId);
                        if (!texEntry || texEntry->textureId == 0) continue;

                        const float fullSize = q.tagSizeM * static_cast<float>(texEntry->totalWidth)
                            / static_cast<float>(std::max(1, texEntry->widthAtBorder));
                        glm::mat4 model(1.0f);
                        model[0] = glm::vec4(q.rightEngine * fullSize, 0.0f);
                        model[1] = glm::vec4(q.upEngine * fullSize, 0.0f);
                        model[2] = glm::vec4(q.normalEngine, 0.0f);
                        model[3] = glm::vec4(q.centerEngine + q.normalEngine * 0.002f, 1.0f);
                        const glm::mat3 normMat = glm::transpose(glm::inverse(glm::mat3(model)));

                        if (loc.uModel >= 0) glUniformMatrix4fv(loc.uModel, 1, GL_FALSE, glm::value_ptr(model));
                        if (writeVelocity && loc.uPrevModel >= 0)
                        {
                            glUniformMatrix4fv(loc.uPrevModel, 1, GL_FALSE, glm::value_ptr(model));
                        }
                        if (loc.uNormalMat >= 0) glUniformMatrix3fv(loc.uNormalMat, 1, GL_FALSE, glm::value_ptr(normMat));
                        const glm::vec4 whiteTint(1.0f);
                        if (loc.uColorTint >= 0) glUniform4fv(loc.uColorTint, 1, glm::value_ptr(whiteTint));

                        ResolvedMaterial rm;
                        rm.baseColorFactor = glm::vec4(1.0f);
                        rm.metallicFactor = q.metallic;
                        rm.roughnessFactor = q.roughness;
                        rm.wearCategory = WearCategory::None;
                        rm.doubleSided = false;
                        rm.baseColorTexture.textureIndex = 0;
                        aprilTagTexScratch[0] = texEntry->textureId;
                        BindMaterialUniforms(loc, rm, aprilTagTexScratch, legacyFast);

                        glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_INT, nullptr);
                        if (countStats)
                        {
                            ++frameStats.drawCalls;
                            frameStats.trianglesSubmitted += 2;
                        }
                    }
                    glBindVertexArray(0);
                    glEnable(GL_CULL_FACE);
                }
            }

            if (submission.extraTriangles && !submission.extraTriangles->empty())
            {
                const GLuint triProg = shaders.GetSceneTriProgram(writeVelocity);
                if (triProg)
                {
                    const auto& cu = shaders.GetCommonUniformLocs();
                    glUseProgram(triProg);
                    if (writeVelocity)
                    {
                        glUniformMatrix4fv(cu.sceneTriVelViewProj, 1, GL_FALSE, glm::value_ptr(viewProjMat));
                        glUniformMatrix4fv(cu.sceneTriVelPrevViewProj, 1, GL_FALSE, glm::value_ptr(prevViewProjMat));
                    }
                    else
                    {
                        glUniformMatrix4fv(cu.sceneTriViewProj, 1, GL_FALSE, glm::value_ptr(viewProjMat));
                    }
                    glDisable(GL_CULL_FACE);
                    glBindVertexArray(debugLineVao);
                    glBindBuffer(GL_ARRAY_BUFFER, debugLineVbo);

                    extraTriVertsScratch.clear();
                    for (const auto& tb : *submission.extraTriangles)
                    {
                        if (tb.positions.size() < 3) continue;
                        extraTriVertsScratch.reserve(extraTriVertsScratch.size() + tb.positions.size());
                        for (const auto& p : tb.positions)
                        {
                            extraTriVertsScratch.push_back({ p, tb.color });
                        }
                    }
                    if (!extraTriVertsScratch.empty())
                    {
                        glBufferData(GL_ARRAY_BUFFER,
                            static_cast<GLsizeiptr>(extraTriVertsScratch.size() * sizeof(DebugLineVertex)),
                            extraTriVertsScratch.data(), GL_DYNAMIC_DRAW);
                        glEnableVertexAttribArray(0);
                        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, position)));
                        glEnableVertexAttribArray(1);
                        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));
                        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(extraTriVertsScratch.size()));
                        if (countStats)
                        {
                            ++frameStats.drawCalls;
                            frameStats.trianglesSubmitted += static_cast<uint64_t>(extraTriVertsScratch.size() / 3);
                        }
                    }
                    glBindVertexArray(0);
                }
            }

            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);

            if (!submission.translucentPrimitives.empty())
            {
                const PbrShaderKey instKey{ effectiveTier, shadowProj, shadowFilter, true, writeVelocity };
                const GLuint instProg = shaders.GetPbrProgram(instKey);
                if (instProg)
                {
                    const auto& loc = shaders.GetPbrUniformLocs(instProg);
                    glUseProgram(instProg);
                    UploadFrameUniforms(loc, profile, viewMat, viewProjMat, camPos, prevViewProjMat);
                    if (!legacyFast) iblEnvironment.BindForPbrPass();
                    if (shadowProj != ShadowProjectionMode::Off) shadowSystem.BindForPbrPass(loc, profile.shadows);
                    BindDefaultPrimitiveMaterial(loc, legacyFast);

                    for (const auto& pv : submission.translucentPrimitives)
                    {
                        auto pit = primitives.find(pv.shape);
                        if (pit == primitives.end() || !pv.instances || pv.count == 0) continue;
                        UploadPrimitiveInstances(pit->second, pv.instances, pv.count, instanceUploadScratch);
                        uploadPrevModels(pv.instances, pv.count, loc);
                        glBindVertexArray(pit->second.vao);
                        glDrawArraysInstanced(GL_TRIANGLES, 0, pit->second.vertexCount, pit->second.uploadedInstanceCount);
                        if (countStats)
                        {
                            ++frameStats.drawCalls;
                            ++frameStats.instancedBatches;
                            frameStats.trianglesSubmitted += static_cast<uint64_t>(pit->second.vertexCount / 3) * pit->second.uploadedInstanceCount;
                        }
                    }
                }
            }

            if (!submission.opaqueGlbs.empty() || !submission.translucentGlbs.empty())
            {
                sortedTransScratch.clear();
                auto collect = [&](GlbCachedEntry* entry, const GlbSubmission& sub, bool includeOpaque)
                {
                    if (!entry) return;
                    const glm::mat4 rootModel = glm::translate(glm::mat4(1.0f), sub.position)
                        * glm::mat4_cast(sub.rotation)
                        * glm::scale(glm::mat4(1.0f), sub.scale);
                    const glm::mat4 prevRootModel = writeVelocity
                        ? ComputePrevModel(rootModel, sub.linearVelocity, sub.angularVelocity, exposureS)
                        : rootModel;
                    const glm::mat3 rootNorm = glm::transpose(glm::inverse(glm::mat3(rootModel)));
                    if (includeOpaque)
                    {
                        for (const auto& batch : entry->staticOpaqueBatches)
                        {
                            const glm::vec3 worldCtr = glm::vec3(rootModel * glm::vec4(batch.localCenter, 1.0f));
                            const glm::vec3 diff = worldCtr - camPos;
                            sortedTransScratch.push_back({ entry, &batch, rootModel, prevRootModel, rootNorm, sub.tint, glm::dot(diff, diff) });
                        }
                    }
                    for (const auto& batch : entry->staticTranslucentBatches)
                    {
                        const glm::vec3 worldCtr = glm::vec3(rootModel * glm::vec4(batch.localCenter, 1.0f));
                        const glm::vec3 diff = worldCtr - camPos;
                        sortedTransScratch.push_back({ entry, &batch, rootModel, prevRootModel, rootNorm, sub.tint, glm::dot(diff, diff) });
                    }
                };
                for (size_t gi = 0; gi < submission.opaqueGlbs.size(); ++gi)
                    collect(opaqueGlbEntries[gi], submission.opaqueGlbs[gi], false);
                for (size_t gi = 0; gi < submission.translucentGlbs.size(); ++gi)
                    collect(transGlbEntries[gi], submission.translucentGlbs[gi], true);

                if (!sortedTransScratch.empty())
                {
                    std::sort(sortedTransScratch.begin(), sortedTransScratch.end(), [](const TransBatchRef& a, const TransBatchRef& b)
                    {
                        return a.distSq > b.distSq;
                    });

                    const PbrShaderKey staticKey{ effectiveTier, shadowProj, shadowFilter, false, writeVelocity };
                    const GLuint staticProg = shaders.GetPbrProgram(staticKey);
                    if (staticProg)
                    {
                        const auto& loc = shaders.GetPbrUniformLocs(staticProg);
                        glUseProgram(staticProg);
                        UploadFrameUniforms(loc, profile, viewMat, viewProjMat, camPos, prevViewProjMat);
                        if (!legacyFast) iblEnvironment.BindForPbrPass();
                        if (shadowProj != ShadowProjectionMode::Off) shadowSystem.BindForPbrPass(loc, profile.shadows);

                        for (const auto& tb : sortedTransScratch)
                        {
                            if (tb.batch->indexCount == 0) continue;
                            const auto& rm = tb.entry->resolvedMaterials[tb.batch->resolvedMaterialIndex];
                            BindMaterialUniforms(loc, rm, tb.entry->gpuTextures, legacyFast);
                            if (loc.uModel >= 0) glUniformMatrix4fv(loc.uModel, 1, GL_FALSE, glm::value_ptr(tb.rootModel));
                            if (writeVelocity && loc.uPrevModel >= 0) glUniformMatrix4fv(loc.uPrevModel, 1, GL_FALSE, glm::value_ptr(tb.prevRootModel));
                            if (loc.uNormalMat >= 0) glUniformMatrix3fv(loc.uNormalMat, 1, GL_FALSE, glm::value_ptr(tb.rootNorm));
                            if (loc.uColorTint >= 0) glUniform4fv(loc.uColorTint, 1, glm::value_ptr(tb.tint));
                            glBindVertexArray(tb.batch->vao);
                            glDrawElements(GL_TRIANGLES, tb.batch->indexCount, GL_UNSIGNED_INT, nullptr);
                            if (countStats)
                            {
                                ++frameStats.drawCalls;
                                frameStats.trianglesSubmitted += static_cast<uint64_t>(tb.batch->indexCount / 3);
                            }
                        }
                    }
                }
            }

            glDepthMask(GL_TRUE);
            glDisable(GL_CULL_FACE);
#if !FRCBANANASIM_USE_GLES
            glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
#endif
            glBindVertexArray(0);
        }

        void RenderShadowPassForView(
            const RenderFrameSubmission& submission,
            const std::vector<GlbCachedEntry*>& opaqueGlbEntries,
            const RenderProfile& profile,
            const glm::mat4& viewMat,
            float fovDeg,
            float aspect,
            float nearPlane)
        {
            if (profile.shadows.projectionMode == ShadowProjectionMode::Off) return;
            auto drawShadowGeometry = [&](const ShadowRenderPassInfo& info, GLuint progInst, GLuint progStatic)
            {
                glDisable(GL_CULL_FACE);

                if (progInst)
                {
                    const auto& sloc = shaders.GetShadowUniformLocs(progInst);
                    glUseProgram(progInst);
                    if (sloc.uLightViewProj >= 0) glUniformMatrix4fv(sloc.uLightViewProj, 1, GL_FALSE, glm::value_ptr(info.lightViewProj));
                    if (sloc.uLightPos >= 0) glUniform3fv(sloc.uLightPos, 1, glm::value_ptr(info.lightPos));
                    if (sloc.uLightFar >= 0) glUniform1f(sloc.uLightFar, info.lightFar);
                    if (sloc.uAlphaMode >= 0) glUniform1i(sloc.uAlphaMode, 0);
                    if (sloc.uHasBaseColorMap >= 0) glUniform1i(sloc.uHasBaseColorMap, 0);
                    if (sloc.uBaseAlpha >= 0) glUniform1f(sloc.uBaseAlpha, 1.0f);

                    for (const auto& pv : submission.opaquePrimitives)
                    {
                        auto pit = primitives.find(pv.shape);
                        if (pit == primitives.end() || pit->second.uploadedInstanceCount == 0) continue;
                        glBindVertexArray(pit->second.vao);
                        glDrawArraysInstanced(GL_TRIANGLES, 0, pit->second.vertexCount, pit->second.uploadedInstanceCount);
                    }
                }

                if (progStatic && !submission.opaqueGlbs.empty())
                {
                    const auto& sloc = shaders.GetShadowUniformLocs(progStatic);
                    glUseProgram(progStatic);
                    if (sloc.uLightViewProj >= 0) glUniformMatrix4fv(sloc.uLightViewProj, 1, GL_FALSE, glm::value_ptr(info.lightViewProj));
                    if (sloc.uLightPos >= 0) glUniform3fv(sloc.uLightPos, 1, glm::value_ptr(info.lightPos));
                    if (sloc.uLightFar >= 0) glUniform1f(sloc.uLightFar, info.lightFar);
                    if (sloc.uBaseColorMap >= 0) glUniform1i(sloc.uBaseColorMap, 0);

                    for (size_t gi = 0; gi < submission.opaqueGlbs.size(); ++gi)
                    {
                        auto* entry = opaqueGlbEntries[gi];
                        if (!entry) continue;
                        const auto& sub = submission.opaqueGlbs[gi];
                        const glm::mat4 rootModel = glm::translate(glm::mat4(1.0f), sub.position)
                            * glm::mat4_cast(sub.rotation)
                            * glm::scale(glm::mat4(1.0f), sub.scale);
                        if (sloc.uModel >= 0) glUniformMatrix4fv(sloc.uModel, 1, GL_FALSE, glm::value_ptr(rootModel));

                        if (entry->shadowOpaqueCombined.indexCount > 0)
                        {
                            if (sloc.uAlphaMode >= 0) glUniform1i(sloc.uAlphaMode, 0);
                            if (sloc.uHasBaseColorMap >= 0) glUniform1i(sloc.uHasBaseColorMap, 0);
                            if (sloc.uBaseAlpha >= 0) glUniform1f(sloc.uBaseAlpha, 1.0f);
                            glBindVertexArray(entry->shadowOpaqueCombined.vao);
                            glDrawElements(GL_TRIANGLES, entry->shadowOpaqueCombined.indexCount, GL_UNSIGNED_INT, nullptr);
                        }

                        for (const auto& mb : entry->shadowMaskBatches)
                        {
                            if (mb.indexCount == 0) continue;
                            const auto& rm = entry->resolvedMaterials[mb.resolvedMaterialIndex];
                            if (sloc.uAlphaMode >= 0) glUniform1i(sloc.uAlphaMode, 1);
                            if (sloc.uAlphaCutoff >= 0) glUniform1f(sloc.uAlphaCutoff, rm.alphaCutoff);
                            if (sloc.uBaseAlpha >= 0) glUniform1f(sloc.uBaseAlpha, rm.baseColorFactor.a);
                            GLuint tex = 0;
                            if (rm.baseColorTexture.textureIndex >= 0 && rm.baseColorTexture.textureIndex < static_cast<int>(entry->gpuTextures.size()))
                                tex = entry->gpuTextures[rm.baseColorTexture.textureIndex];
                            glActiveTexture(GL_TEXTURE0);
                            glBindTexture(GL_TEXTURE_2D, tex ? tex : white1x1Tex);
                            if (sloc.uHasBaseColorMap >= 0) glUniform1i(sloc.uHasBaseColorMap, tex ? 1 : 0);
                            glBindVertexArray(mb.vao);
                            glDrawElements(GL_TRIANGLES, mb.indexCount, GL_UNSIGNED_INT, nullptr);
                        }
                    }
                }
                glBindVertexArray(0);
            };

            shadowSystem.RenderShadows(
                profile.shadows,
                viewMat,
                fovDeg,
                aspect,
                nearPlane,
                keyLightDir,
                arenaLights,
                shaders,
                drawShadowGeometry);
        }
        bool InitializeSharedGpuResources()
        {
            profileStorePath = ResolveDefaultRenderProfilesPath();
            LoadRenderProfileStore(profileStorePath, profileStore);
            lightsDirty = true;

            if (!shaders.InitializeCoreShaders()
                || !shadowSystem.Initialize()
                || !iblEnvironment.Initialize(shaders))
            {
                SIM_LOG_FATAL("Block 9 Renderer core shaders/systems failed to initialize: " << shaders.LastError());
                return false;
            }

            glGenVertexArrays(1, &postQuadVao);

            auto createSolid1x1 = [](uint8_t r, uint8_t g, uint8_t b, uint8_t a) -> GLuint
            {
                GLuint tex = 0;
                const uint8_t px[4] = { r, g, b, a };
                glGenTextures(1, &tex);
                glBindTexture(GL_TEXTURE_2D, tex);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                glBindTexture(GL_TEXTURE_2D, 0);
                return tex;
            };
            white1x1Tex = createSolid1x1(255, 255, 255, 255);
            black1x1Tex = createSolid1x1(0, 0, 0, 255);

            primitives[PrimitiveShape::Cube] = UploadPrimitiveMesh(GenerateCube());
            primitives[PrimitiveShape::Sphere] = UploadPrimitiveMesh(GenerateSphere());
            primitives[PrimitiveShape::Plane] = UploadPrimitiveMesh(GeneratePlane());
            primitives[PrimitiveShape::Cylinder] = UploadPrimitiveMesh(GenerateCylinderY());
            primitives[PrimitiveShape::CylinderX] = UploadPrimitiveMesh(GenerateCylinderX());
            primitives[PrimitiveShape::Cone] = UploadPrimitiveMesh(GenerateCone());
            primitives[PrimitiveShape::Torus] = UploadPrimitiveMesh(GenerateTorus());

            glGenVertexArrays(1, &debugLineVao);
            glGenBuffers(1, &debugLineVbo);

            // Unit quad in (X=right, Y=up, Z=normal) for PBR AprilTag boards
            {
                const GlbVertex qVerts[4] = {
                    GlbVertex{ { -0.5f, -0.5f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 0.0f, 0.0f }, { 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f, 1.0f }, { 1.0f, 1.0f, 1.0f, 1.0f } },
                    GlbVertex{ {  0.5f, -0.5f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 1.0f, 0.0f }, { 1.0f, 0.0f }, { 1.0f, 0.0f, 0.0f, 1.0f }, { 1.0f, 1.0f, 1.0f, 1.0f } },
                    GlbVertex{ {  0.5f,  0.5f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 1.0f, 1.0f }, { 1.0f, 1.0f }, { 1.0f, 0.0f, 0.0f, 1.0f }, { 1.0f, 1.0f, 1.0f, 1.0f } },
                    GlbVertex{ { -0.5f,  0.5f, 0.0f }, { 0.0f, 0.0f, 1.0f }, { 0.0f, 1.0f }, { 0.0f, 1.0f }, { 1.0f, 0.0f, 0.0f, 1.0f }, { 1.0f, 1.0f, 1.0f, 1.0f } }
                };
                const uint32_t qIdx[6] = { 0, 1, 2, 0, 2, 3 };
                glGenVertexArrays(1, &aprilTagQuadVao);
                glGenBuffers(1, &aprilTagQuadVbo);
                glGenBuffers(1, &aprilTagQuadEbo);
                glBindVertexArray(aprilTagQuadVao);
                glBindBuffer(GL_ARRAY_BUFFER, aprilTagQuadVbo);
                glBufferData(GL_ARRAY_BUFFER, sizeof(qVerts), qVerts, GL_STATIC_DRAW);
                glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, aprilTagQuadEbo);
                glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(qIdx), qIdx, GL_STATIC_DRAW);
                BindGlbVertexAndInstanceAttribs(aprilTagQuadVbo, 0);
                glBindVertexArray(0);
            }
            glGenBuffers(1, &prevModelsUbo);
            glBindBuffer(GL_UNIFORM_BUFFER, prevModelsUbo);
            glBufferData(GL_UNIFORM_BUFFER, static_cast<GLsizeiptr>(256 * sizeof(glm::mat4)), nullptr, GL_STREAM_DRAW);
            glBindBuffer(GL_UNIFORM_BUFFER, 0);
            return true;
        }

        void RenderSceneInternal(
            GLuint targetFbo,
            GLuint targetHdrFbo,
            GLuint targetHdrColorTex,
            int targetHdrW,
            int targetHdrH,
            GLuint targetBloomFbo,
            GLuint targetBloomTex0,
            GLuint targetBloomTex1,
            int targetBloomW,
            int targetBloomH,
            int outW,
            int outH,
            const glm::mat4& viewMat,
            const glm::mat4& projMat,
            const glm::vec3& camPos,
            float fovDeg,
            float nearPlane,
            const RenderFrameSubmission& submission,
            bool updateShadows,
            bool sampleShadows,
            bool targetIsSrgb,
            bool blitDepthToTarget,
            bool showGrid,
            float gridHalfExtentM,
            float gridStepM)
        {
            frameStats = GpuFrameStats{};
            const bool frameProf = Telemetry::SliceProfiler::IsFrameEnabled();
            const auto tPrepStart = frameProf ? std::chrono::high_resolution_clock::now()
                                              : std::chrono::high_resolution_clock::time_point{};
            const RenderProfile& profile = profileStore.globalProfile;
            const ShadowProjectionMode effectiveShadowProj = sampleShadows
                ? profile.shadows.projectionMode
                : ShadowProjectionMode::Off;
            EnsureLights();

            const RenderFidelityTier effectiveTier = (profile.diagnosticMode != DiagnosticChannelMode::None)
                ? RenderFidelityTier::DiagnosticClay
                : profile.fidelityTier;

            opaqueGlbEntriesScratch.resize(submission.opaqueGlbs.size());
            for (size_t i = 0; i < submission.opaqueGlbs.size(); ++i)
            {
                opaqueGlbEntriesScratch[i] = LoadOrGetGlbModel(submission.opaqueGlbs[i].path, submission.opaqueGlbs[i].scopeKey);
            }
            transGlbEntriesScratch.resize(submission.translucentGlbs.size());
            for (size_t i = 0; i < submission.translucentGlbs.size(); ++i)
            {
                transGlbEntriesScratch[i] = LoadOrGetGlbModel(submission.translucentGlbs[i].path, submission.translucentGlbs[i].scopeKey);
            }

            for (auto& [shape, mesh] : primitives) mesh.uploadedInstanceCount = 0;
            for (const auto& pv : submission.opaquePrimitives)
            {
                auto pit = primitives.find(pv.shape);
                if (pit != primitives.end()) UploadPrimitiveInstances(pit->second, pv.instances, pv.count, instanceUploadScratch);
            }

            if (effectiveTier == RenderFidelityTier::Ultra || effectiveTier == RenderFidelityTier::High)
            {
                iblEnvironment.UpdateIfDirty(profile.ibl, arenaLights, shaders);
            }

            const float aspect = static_cast<float>(std::max(1, outW)) / static_cast<float>(std::max(1, outH));
            const glm::mat4 viewProjMat = projMat * viewMat;

            const auto tShadowStart = std::chrono::high_resolution_clock::now();
            if (frameProf)
            {
                Telemetry::SliceProfiler::Mutable().rendererPrepNs += static_cast<uint64_t>(
                    std::chrono::duration_cast<std::chrono::nanoseconds>(tShadowStart - tPrepStart).count());
            }
            if (updateShadows && effectiveShadowProj != ShadowProjectionMode::Off)
            {
                RenderShadowPassForView(
                    submission,
                    opaqueGlbEntriesScratch,
                    profile,
                    viewMat,
                    fovDeg,
                    aspect,
                    nearPlane);
            }
            const auto tShadowEnd = std::chrono::high_resolution_clock::now();
            frameStats.shadowMs = std::chrono::duration<double, std::milli>(tShadowEnd - tShadowStart).count();
            frameStats.shadowPasses = (updateShadows && effectiveShadowProj != ShadowProjectionMode::Off) ? shadowSystem.GetLastPassCount() : 0;

            const bool useHdrPipeline = (effectiveTier != RenderFidelityTier::LowLegacy
                && effectiveTier != RenderFidelityTier::DiagnosticClay);

            const auto tMainStart = std::chrono::high_resolution_clock::now();
            if (useHdrPipeline)
            {
                glBindFramebuffer(GL_FRAMEBUFFER, targetHdrFbo);
                glViewport(0, 0, targetHdrW, targetHdrH);
                glClearColor(0.04f, 0.045f, 0.055f, 1.0f);
                glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                iblEnvironment.RenderSkybox(viewMat, projMat, profile.ibl, shaders);
            }
            else
            {
                glBindFramebuffer(GL_FRAMEBUFFER, targetFbo);
                glViewport(0, 0, outW, outH);
#if !defined(__ANDROID__) && !defined(FRCBANANASIM_GLES)
                if (targetIsSrgb) glEnable(GL_FRAMEBUFFER_SRGB);
#endif
                if (targetFbo != 0)
                {
                    glClearColor(0.06f, 0.065f, 0.08f, 1.0f);
                    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                }
            }

            RenderGeometryPass(
                submission,
                opaqueGlbEntriesScratch,
                transGlbEntriesScratch,
                profile,
                effectiveShadowProj,
                effectiveTier,
                viewMat,
                viewProjMat,
                camPos,
                viewProjMat,
                false,
                0.0f,
                true);

            if (showGrid)
            {
                DrawViewportGrid(viewMat, projMat, gridHalfExtentM, gridStepM);
            }

            const auto tMainEnd = std::chrono::high_resolution_clock::now();
            frameStats.mainPassMs = std::chrono::duration<double, std::milli>(tMainEnd - tMainStart).count();

            const auto tPostStart = std::chrono::high_resolution_clock::now();
            if (useHdrPipeline)
            {
                const bool doBloom = profile.postProcess.bloomEnabled && targetBloomFbo != 0;
                const auto& cu = shaders.GetCommonUniformLocs();
                if (doBloom)
                {
                    glBindFramebuffer(GL_FRAMEBUFFER, targetBloomFbo);
                    glViewport(0, 0, targetBloomW, targetBloomH);
                    glDisable(GL_DEPTH_TEST);
                    glDisable(GL_BLEND);

                    const GLuint extractProg = shaders.GetBloomExtractProgram();
                    glUseProgram(extractProg);
                    glUniform1i(cu.bloomExtractHdrColor, 0);
                    glUniform1f(cu.bloomExtractThreshold, profile.postProcess.bloomThreshold);
                    glActiveTexture(GL_TEXTURE0);
                    glBindTexture(GL_TEXTURE_2D, targetHdrColorTex);
                    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, targetBloomTex0, 0);
                    glBindVertexArray(postQuadVao);
                    glDrawArrays(GL_TRIANGLES, 0, 3);

                    const GLuint blurProg = shaders.GetBloomBlurProgram();
                    glUseProgram(blurProg);
                    glUniform1i(cu.bloomBlurSource, 0);
                    GLuint bloomPair[2] = { targetBloomTex0, targetBloomTex1 };
                    for (int iter = 0; iter < 4; ++iter)
                    {
                        const int srcIdx = (iter % 2 == 0) ? 0 : 1;
                        const int dstIdx = 1 - srcIdx;
                        const glm::vec2 off = (iter % 2 == 0)
                            ? glm::vec2(1.0f / targetBloomW, 0.0f)
                            : glm::vec2(0.0f, 1.0f / targetBloomH);
                        glUniform2fv(cu.bloomBlurTexelOffset, 1, glm::value_ptr(off));
                        glBindTexture(GL_TEXTURE_2D, bloomPair[srcIdx]);
                        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, bloomPair[dstIdx], 0);
                        glDrawArrays(GL_TRIANGLES, 0, 3);
                    }
                }

                glBindFramebuffer(GL_FRAMEBUFFER, targetFbo);
                glViewport(0, 0, outW, outH);
                glDisable(GL_DEPTH_TEST);
                glDisable(GL_BLEND);
#if !defined(__ANDROID__) && !defined(FRCBANANASIM_GLES)
                if (targetIsSrgb) glEnable(GL_FRAMEBUFFER_SRGB);
#endif

                const GLuint postProg = shaders.GetPostCompositeProgram();
                glUseProgram(postProg);
                glUniform1i(cu.postHdrColor, 0);
                glUniform1i(cu.postBloomColor, 1);
                glUniform1i(cu.postToneMapMode, static_cast<int>(profile.postProcess.toneMapMode));
                glUniform1f(cu.postExposure, profile.postProcess.exposureEv);
                glUniform1f(cu.postBloomIntensity, doBloom ? profile.postProcess.bloomIntensity : 0.0f);
                glUniform1f(cu.postGamma, targetIsSrgb ? 1.0f : profile.postProcess.gamma);

                glActiveTexture(GL_TEXTURE0);
                glBindTexture(GL_TEXTURE_2D, targetHdrColorTex);
                glActiveTexture(GL_TEXTURE1);
                glBindTexture(GL_TEXTURE_2D, doBloom ? targetBloomTex0 : black1x1Tex);

                glBindVertexArray(postQuadVao);
                glDrawArrays(GL_TRIANGLES, 0, 3);
                glBindVertexArray(0);
#if !defined(__ANDROID__) && !defined(FRCBANANASIM_GLES)
                if (targetIsSrgb) glDisable(GL_FRAMEBUFFER_SRGB);
#endif

                if (blitDepthToTarget)
                {
                    // Blit HDR scene depth buffer to target FBO
                    glBindFramebuffer(GL_READ_FRAMEBUFFER, targetHdrFbo);
                    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, targetFbo);
                    glBlitFramebuffer(0, 0, targetHdrW, targetHdrH, 0, 0, outW, outH, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
                    glBindFramebuffer(GL_FRAMEBUFFER, targetFbo);
                }

                glEnable(GL_DEPTH_TEST);
                glEnable(GL_BLEND);
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            }
            else
            {
#if !defined(__ANDROID__) && !defined(FRCBANANASIM_GLES)
                if (targetIsSrgb) glDisable(GL_FRAMEBUFFER_SRGB);
#endif
            }

            const auto tPostEnd = std::chrono::high_resolution_clock::now();
            frameStats.postMs = std::chrono::duration<double, std::milli>(tPostEnd - tPostStart).count();
            frameStats.cachedPbrShaders = shaders.CachedPbrProgramCount();
            if (frameProf)
            {
                auto& fs = Telemetry::SliceProfiler::Mutable();
                fs.rendererShadowNs += static_cast<uint64_t>(std::llround(frameStats.shadowMs * 1e6));
                fs.rendererMainPassNs += static_cast<uint64_t>(std::llround(frameStats.mainPassMs * 1e6));
                fs.rendererPostNs += static_cast<uint64_t>(std::llround(frameStats.postMs * 1e6));
            }
        }
    };

    Renderer::Renderer(int width, int height, const char* title, bool hiddenWindow)
        : impl(std::make_unique<Impl>())
    {
#if FRCBANANASIM_USE_GLES
        (void)width; (void)height; (void)title; (void)hiddenWindow;
        SIM_LOG_FATAL("Renderer(width, height, title) requires GLFW; use Renderer(ExternalContext) on GLES/Android");
        return;
#else
        impl->hiddenWindow = hiddenWindow;
        impl->ownsContext = true;

        if (!glfwInit())
        {
            SIM_LOG_FATAL("glfwInit() failed");
            return;
        }

        // Request OpenGL 4.5 -> 4.3 Core first so OpenXR (Meta Quest Link requires >= 4.3)
        // works out of the box, falling back gracefully to 3.3 Core on older drivers.
        constexpr int kGlCandidates[][2] = { { 4, 5 }, { 4, 3 }, { 3, 3 } };
        for (const auto& ver : kGlCandidates)
        {
            glfwDefaultWindowHints();
            glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, ver[0]);
            glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, ver[1]);
            glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
            glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
            glfwWindowHint(GLFW_VISIBLE, hiddenWindow ? GLFW_FALSE : GLFW_TRUE);
            impl->window = glfwCreateWindow(width, height, title, nullptr, nullptr);
            if (impl->window) break;
        }
        if (!impl->window)
        {
            SIM_LOG_FATAL("glfwCreateWindow() failed - check driver/GL 3.3+ core support");
            glfwTerminate();
            return;
        }

        glfwMakeContextCurrent(impl->window);
        glfwSwapInterval(0);
        glfwSetFramebufferSizeCallback(impl->window, FramebufferSizeCallback);

        impl->input.AttachWindow(impl->window);

        if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)))
        {
            SIM_LOG_FATAL("gladLoadGLLoader() failed - could not load OpenGL function pointers");
            glfwDestroyWindow(impl->window);
            impl->window = nullptr;
            glfwTerminate();
            return;
        }
        const char* glVendor = reinterpret_cast<const char*>(glGetString(GL_VENDOR));
        const char* glRenderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        SIM_LOG_INFO("OpenGL " << GLVersion.major << "." << GLVersion.minor << " loaded ("
            << (glVendor ? glVendor : "unknown") << " / " << (glRenderer ? glRenderer : "unknown") << ")");

        if (!impl->InitializeSharedGpuResources())
        {
            glfwDestroyWindow(impl->window);
            impl->window = nullptr;
            glfwTerminate();
            return;
        }

        glfwGetFramebufferSize(impl->window, &impl->fbWidth, &impl->fbHeight);

        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glViewport(0, 0, std::max(1, impl->fbWidth), std::max(1, impl->fbHeight));

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImPlot::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        ImGui::StyleColorsDark();
        ImGui_ImplGlfw_InitForOpenGL(impl->window, true);
        ImGui_ImplOpenGL3_Init("#version 330 core");

        impl->valid = true;
        impl->lastFrameTime = glfwGetTime();

        glClearColor(0.08f, 0.08f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glfwSwapBuffers(impl->window);
        glfwPollEvents();
#endif
    }

    Renderer::Renderer(ExternalContext externalContext)
        : impl(std::make_unique<Impl>())
    {
        impl->ownsContext = false;
        impl->hiddenWindow = false;
#if FRCBANANASIM_USE_GLES
        (void)externalContext;
        impl->window = nullptr;
        if (!impl->InitializeSharedGpuResources())
        {
            return;
        }
        impl->valid = true;
        impl->lastFrameTime = 0.0;
#else
        impl->window = externalContext.window ? externalContext.window : glfwGetCurrentContext();

        if (!glfwGetCurrentContext())
        {
            SIM_LOG_FATAL("Renderer(ExternalContext) requires an active OpenGL 3.3+ context");
            return;
        }

        if (GLVersion.major == 0)
        {
            if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)))
            {
                SIM_LOG_FATAL("gladLoadGLLoader() failed in ExternalContext mode");
                return;
            }
        }

        if (!impl->InitializeSharedGpuResources())
        {
            return;
        }

        if (impl->window)
        {
            glfwGetFramebufferSize(impl->window, &impl->fbWidth, &impl->fbHeight);
        }
        impl->valid = true;
        impl->lastFrameTime = glfwGetTime();
#endif
    }

    Renderer::~Renderer()
    {
        if (impl && impl->valid)
        {
#if !FRCBANANASIM_USE_GLES
            if (impl->ownsContext && ImGui::GetCurrentContext())
            {
                ImGuiContext& g = *GImGui;
                if (g.WithinFrameScope)
                {
                    ImGui::EndFrame();
                }
                ImGui_ImplOpenGL3_Shutdown();
                ImGui_ImplGlfw_Shutdown();
                ImPlot::DestroyContext();
                ImGui::DestroyContext();
            }

            if (impl->ownsContext || glfwGetCurrentContext() != nullptr)
#else
            if (true)
#endif
            {
                impl->iblEnvironment.Shutdown();
                impl->shadowSystem.Shutdown();
                impl->shaders.Shutdown();

                auto delTex = [](GLuint& t) { if (t) { glDeleteTextures(1, &t); t = 0; } };
                delTex(impl->hdrColorTex);
                delTex(impl->bloomTex[0]);
                delTex(impl->bloomTex[1]);
                delTex(impl->white1x1Tex);
                delTex(impl->black1x1Tex);
                if (impl->hdrDepthRbo) { glDeleteRenderbuffers(1, &impl->hdrDepthRbo); impl->hdrDepthRbo = 0; }
                if (impl->hdrFbo) { glDeleteFramebuffers(1, &impl->hdrFbo); impl->hdrFbo = 0; }
                if (impl->bloomFbo) { glDeleteFramebuffers(1, &impl->bloomFbo); impl->bloomFbo = 0; }
                if (impl->postQuadVao) { glDeleteVertexArrays(1, &impl->postQuadVao); impl->postQuadVao = 0; }

                for (auto& [shape, mesh] : impl->primitives)
                {
                    if (mesh.vao) glDeleteVertexArrays(1, &mesh.vao);
                    if (mesh.vbo) glDeleteBuffers(1, &mesh.vbo);
                    if (mesh.instanceVbo) glDeleteBuffers(1, &mesh.instanceVbo);
                }

                for (auto& [path, entry] : impl->glbCache)
                {
                    for (GLuint t : entry.gpuTextures)
                    {
                        if (t) glDeleteTextures(1, &t);
                    }
                    Impl::DestroyEntryGpuGeometry(entry);
                }
                impl->glbCache.clear();

                for (auto& [k, t] : impl->camTargets)
                {
                    Impl::DestroyCameraTarget(t);
                }
                impl->camTargets.clear();

                for (auto& [k, v] : impl->viewportTargets)
                {
                    Impl::DestroyViewportTarget(v);
                }
                impl->viewportTargets.clear();

                impl->aprilTagAtlas.Clear();
                if (impl->aprilTagQuadVao) { glDeleteVertexArrays(1, &impl->aprilTagQuadVao); impl->aprilTagQuadVao = 0; }
                if (impl->aprilTagQuadVbo) { glDeleteBuffers(1, &impl->aprilTagQuadVbo); impl->aprilTagQuadVbo = 0; }
                if (impl->aprilTagQuadEbo) { glDeleteBuffers(1, &impl->aprilTagQuadEbo); impl->aprilTagQuadEbo = 0; }

                glDeleteVertexArrays(1, &impl->debugLineVao);
                glDeleteBuffers(1, &impl->debugLineVbo);
                if (impl->prevModelsUbo) { glDeleteBuffers(1, &impl->prevModelsUbo); impl->prevModelsUbo = 0; }
            }

#if !FRCBANANASIM_USE_GLES
            if (impl->ownsContext)
            {
                if (impl->window)
                {
                    glfwDestroyWindow(impl->window);
                    impl->window = nullptr;
                }
                glfwTerminate();
            }
#endif
            impl->valid = false;
        }
    }

    bool Renderer::IsValid() const { return impl->valid; }
    bool Renderer::ShouldClose() const
    {
#if FRCBANANASIM_USE_GLES
        return !impl->valid;
#else
        return !impl->valid || (impl->window && glfwWindowShouldClose(impl->window));
#endif
    }
    Camera& Renderer::GetCamera() { return impl->camera; }
    const Camera& Renderer::GetCamera() const { return impl->camera; }
    Input& Renderer::GetInput() { return impl->input; }
    const Input& Renderer::GetInput() const { return impl->input; }
    GLFWwindow* Renderer::GetWindow() { return impl->window; }
    const GLFWwindow* Renderer::GetWindow() const { return impl->window; }

    RenderProfileStore& Renderer::GetProfileStore() { return impl->profileStore; }
    const RenderProfileStore& Renderer::GetProfileStore() const { return impl->profileStore; }
    RenderProfile& Renderer::GetRenderSettings() { return impl->profileStore.globalProfile; }
    const RenderProfile& Renderer::GetRenderSettings() const { return impl->profileStore.globalProfile; }
    const GpuFrameStats& Renderer::GetGpuFrameStats() const { return impl->frameStats; }
    ShaderLibrary& Renderer::GetShaderLibrary() { return impl->shaders; }

    void Renderer::ApplyRenderSettings(const RenderProfile& profile)
    {
        impl->profileStore.globalProfile = profile;
        impl->lightsDirty = true;
        impl->iblEnvironment.MarkDirty();
        RebuildSceneMaterials();
    }

    void Renderer::ApplyVenuePreset(VenuePresetId presetId, bool resetToFactory)
    {
        impl->profileStore.SwitchToPreset(presetId, resetToFactory);
        ApplyRenderSettings(impl->profileStore.globalProfile);
    }

    void Renderer::SetActiveAssetKeys(const std::string& fieldKey, const std::string& robotKey)
    {
        if (impl->activeFieldKey != fieldKey || impl->activeRobotKey != robotKey)
        {
            impl->activeFieldKey = fieldKey;
            impl->activeRobotKey = robotKey;
            RebuildSceneMaterials();
        }
    }

    void Renderer::RebuildSceneMaterials()
    {
        impl->lightsDirty = true;
        for (auto& [path, entry] : impl->glbCache)
        {
            impl->RebuildEntryMaterialsAndBatches(entry);
        }
    }

    bool Renderer::SaveProfileStore(std::string* outError)
    {
        if (impl->profileStorePath.empty())
        {
            impl->profileStorePath = ResolveDefaultRenderProfilesPath();
        }
        impl->profileStore.StashActiveProfile();
        return SaveRenderProfileStore(impl->profileStorePath, impl->profileStore, outError);
    }

    bool Renderer::ReloadProfileStore(std::string* outError)
    {
        if (impl->profileStorePath.empty())
        {
            impl->profileStorePath = ResolveDefaultRenderProfilesPath();
        }
        const bool ok = LoadRenderProfileStore(impl->profileStorePath, impl->profileStore, outError);
        impl->lightsDirty = true;
        impl->iblEnvironment.MarkDirty();
        RebuildSceneMaterials();
        return ok;
    }

    const std::vector<ArenaLight>& Renderer::GetArenaLights() const
    {
        impl->EnsureLights();
        return impl->arenaLights;
    }

    void Renderer::SyncAllianceState(const std::string& activeAlliance, double matchTimeS)
    {
        impl->activeMatchAlliance = activeAlliance;
        impl->matchTimeS = matchTimeS;
    }

    std::vector<LoadedGlbMaterialListView> Renderer::GetLoadedGlbMaterials() const
    {
        std::vector<LoadedGlbMaterialListView> out;
        out.reserve(impl->glbLoadOrder.size());
        for (const std::string& path : impl->glbLoadOrder)
        {
            auto it = impl->glbCache.find(path);
            if (it == impl->glbCache.end()) continue;
            LoadedGlbMaterialListView view;
            view.assetPath = path;
            view.assetLabel = std::filesystem::path(path).filename().string();
            view.materials = it->second.resolvedMaterials;
            out.push_back(std::move(view));
        }
        return out;
    }

    bool Renderer::CheckGlErrors(std::string* outError) const
    {
        GLenum err = glGetError();
        if (err == GL_NO_ERROR) return true;
        if (outError)
        {
            std::ostringstream ss;
            ss << "GL error 0x" << std::hex << err;
            while ((err = glGetError()) != GL_NO_ERROR)
            {
                ss << ", 0x" << std::hex << err;
            }
            *outError = ss.str();
        }
        return false;
    }

    void Renderer::BeginFrame()
    {
#if FRCBANANASIM_USE_GLES
        return;
#else
        if (!impl->valid || !impl->ownsContext) return;

        glfwPollEvents();
        impl->input.Update();

        if (impl->input.WasKeyPressed(GLFW_KEY_F1))
        {
            impl->input.SetCursorCaptured(!impl->input.IsCursorCaptured());
        }

        const double now = glfwGetTime();
        const float dt = static_cast<float>(now - impl->lastFrameTime);
        impl->lastFrameTime = now;
        impl->simClockS = now;
        impl->camera.ProcessInput(impl->input, dt);

        glClearColor(0.08f, 0.08f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glfwGetFramebufferSize(impl->window, &impl->fbWidth, &impl->fbHeight);
        impl->fbWidth = std::max(1, impl->fbWidth);
        impl->fbHeight = std::max(1, impl->fbHeight);
        impl->cachedAspect = static_cast<float>(impl->fbWidth) / static_cast<float>(impl->fbHeight);
        impl->cachedView = impl->camera.GetViewMatrix();
        impl->cachedProj = impl->camera.GetProjectionMatrix(impl->cachedAspect);
        impl->cachedViewProj = impl->cachedProj * impl->cachedView;

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();
#endif
    }

    bool Renderer::GetGlbFieldTransform(
        const std::string& path,
        const glm::dvec3& visualOffsetM,
        double visualYawDeg,
        glm::vec3& outPos,
        glm::quat& outRot)
    {
        if (!impl->valid) return false;
        const auto* entry = impl->LoadOrGetGlbModel(path, "field");
        if (!entry || entry->scene.Empty()) return false;

        // Robust bounds MUST match FieldBuilder's non-decimated LoadGlbModel() pass so
        // field.json's visualOffsetM aligns visual.glb with physics colliders, balls, and lights.
        glm::vec3 bMin = entry->scene.boundsMin;
        glm::vec3 bMax = entry->scene.boundsMax;
        GlbRobustBounds rBounds = entry->scene.robustBounds;
        LoadedGlbModel full;
        if (LoadGlbModel(path, full) && !full.Empty())
        {
            bMin = full.boundsMin;
            bMax = full.boundsMax;
            rBounds = ComputeRobustGlbBounds(full);
        }

        const glm::mat4 model = GlbFieldModelMatrix(bMin, bMax, rBounds, visualOffsetM, visualYawDeg);
        outPos = glm::vec3(model[3]);
        outRot = glm::normalize(glm::quat_cast(glm::mat3(model)));
        return true;
    }

    void Renderer::RenderSceneFrame(const RenderFrameSubmission& submission)
    {
        if (!impl->valid) return;
        SIM_PROFILE_SCOPE("Renderer::RenderSceneFrame");

        const RenderProfile& profile = impl->profileStore.globalProfile;
        const RenderFidelityTier effectiveTier = (profile.diagnosticMode != DiagnosticChannelMode::None)
            ? RenderFidelityTier::DiagnosticClay
            : profile.fidelityTier;
        const bool useHdrPipeline = (effectiveTier != RenderFidelityTier::LowLegacy
            && effectiveTier != RenderFidelityTier::DiagnosticClay);
        if (useHdrPipeline)
        {
            impl->EnsureHdrTargets(impl->fbWidth, impl->fbHeight);
        }

        impl->RenderSceneInternal(
            0,
            impl->hdrFbo,
            impl->hdrColorTex,
            impl->hdrWidth,
            impl->hdrHeight,
            impl->bloomFbo,
            impl->bloomTex[0],
            impl->bloomTex[1],
            impl->bloomWidth,
            impl->bloomHeight,
            impl->fbWidth,
            impl->fbHeight,
            impl->cachedView,
            impl->cachedProj,
            impl->camera.position,
            impl->camera.fovDegrees,
            impl->camera.nearPlane,
            submission,
            true,
            true,
            false,
            true,
            false,
            10.0f,
            1.0f);
    }

    void Renderer::PrepareSharedShadowPass(
        const RenderFrameSubmission& submission,
        const glm::mat4& cyclopeanViewMat,
        float unionFovDeg,
        float unionAspect,
        float nearPlane)
    {
        if (!impl->valid) return;
        const RenderProfile& profile = impl->profileStore.globalProfile;
        if (profile.shadows.projectionMode == ShadowProjectionMode::Off) return;

        impl->EnsureLights();
        impl->opaqueGlbEntriesScratch.resize(submission.opaqueGlbs.size());
        for (size_t i = 0; i < submission.opaqueGlbs.size(); ++i)
        {
            impl->opaqueGlbEntriesScratch[i] = impl->LoadOrGetGlbModel(
                submission.opaqueGlbs[i].path, submission.opaqueGlbs[i].scopeKey);
        }
        for (auto& [shape, mesh] : impl->primitives) mesh.uploadedInstanceCount = 0;
        for (const auto& pv : submission.opaquePrimitives)
        {
            auto pit = impl->primitives.find(pv.shape);
            if (pit != impl->primitives.end())
            {
                UploadPrimitiveInstances(pit->second, pv.instances, pv.count, impl->instanceUploadScratch);
            }
        }

        GLint prevFbo = 0;
        GLint prevViewport[4] = { 0, 0, impl->fbWidth, impl->fbHeight };
        glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
        glGetIntegerv(GL_VIEWPORT, prevViewport);

        impl->RenderShadowPassForView(
            submission,
            impl->opaqueGlbEntriesScratch,
            profile,
            cyclopeanViewMat,
            unionFovDeg,
            std::max(0.1f, unionAspect),
            std::max(0.01f, nearPlane));

        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
        glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);
    }

    void Renderer::RenderExternalView(
        const std::string& scratchTargetId,
        const ExternalViewRenderDesc& view,
        const RenderFrameSubmission& submission)
    {
        if (!impl->valid) return;
        const int w = std::max(1, view.width);
        const int h = std::max(1, view.height);

        GLint prevFbo = 0;
        GLint prevViewport[4] = { 0, 0, impl->fbWidth, impl->fbHeight };
        glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
        glGetIntegerv(GL_VIEWPORT, prevViewport);

        Impl::ViewportGpuTarget& vp = impl->EnsureViewportTarget(scratchTargetId, w, h);

        impl->RenderSceneInternal(
            static_cast<GLuint>(view.targetFbo),
            vp.hdrFbo,
            vp.hdrColorTex,
            vp.width,
            vp.height,
            vp.bloomFbo,
            vp.bloomTex[0],
            vp.bloomTex[1],
            vp.bloomWidth,
            vp.bloomHeight,
            w,
            h,
            view.viewMat,
            view.projMat,
            view.cameraPos,
            view.fovDeg,
            view.nearPlane,
            submission,
            view.updateShadows,
            view.sampleShadows,
            view.targetIsSrgb,
            view.blitDepthToTarget,
            view.showGrid,
            view.gridHalfExtentM,
            view.gridStepM);

        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
        glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);
        glDisable(GL_CULL_FACE);
#if !defined(__ANDROID__) && !defined(FRCBANANASIM_GLES)
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
#endif
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_TRUE);
    }

    void Renderer::FlushDebugDrawForView(const glm::mat4& viewMat, const glm::mat4& projMat, bool clearQueue)
    {
        if (!impl->valid) return;
        const GLuint lineProg = impl->shaders.GetDebugLineProgram();
        if (!lineProg) return;

        auto& debugData = impl->debugDrawScratch;
        if (clearQueue)
        {
            DebugDraw::SwapLines(debugData);
        }
        if (debugData.depthTestedLines.empty() && debugData.alwaysOnTopLines.empty()) return;

        const auto& cu = impl->shaders.GetCommonUniformLocs();
        glUseProgram(lineProg);
        glUniformMatrix4fv(cu.debugLineView, 1, GL_FALSE, glm::value_ptr(viewMat));
        glUniformMatrix4fv(cu.debugLineProjection, 1, GL_FALSE, glm::value_ptr(projMat));

        glBindVertexArray(impl->debugLineVao);
        glBindBuffer(GL_ARRAY_BUFFER, impl->debugLineVbo);

        const GLsizei depthTestedCount = static_cast<GLsizei>(debugData.depthTestedLines.size());
        const GLsizei alwaysOnTopCount = static_cast<GLsizei>(debugData.alwaysOnTopLines.size());

        std::vector<DebugLineVertex> combined;
        combined.reserve(debugData.depthTestedLines.size() + debugData.alwaysOnTopLines.size());
        combined.insert(combined.end(), debugData.depthTestedLines.begin(), debugData.depthTestedLines.end());
        combined.insert(combined.end(), debugData.alwaysOnTopLines.begin(), debugData.alwaysOnTopLines.end());

        glBufferData(GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(combined.size() * sizeof(DebugLineVertex)),
            combined.data(), GL_DYNAMIC_DRAW);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));

        if (depthTestedCount > 0)
        {
            glEnable(GL_DEPTH_TEST);
            glDrawArrays(GL_LINES, 0, depthTestedCount);
        }
        if (alwaysOnTopCount > 0)
        {
            glDisable(GL_DEPTH_TEST);
            glDrawArrays(GL_LINES, depthTestedCount, alwaysOnTopCount);
            glEnable(GL_DEPTH_TEST);
        }

        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }

    void Renderer::ClearDebugDrawQueue()
    {
        auto& debugData = impl->debugDrawScratch;
        DebugDraw::SwapLines(debugData);
        debugData.depthTestedLines.clear();
        debugData.alwaysOnTopLines.clear();
    }

    uint32_t Renderer::RenderViewport(
        const std::string& viewportId,
        const Camera& cam,
        const RenderFrameSubmission& sub,
        int width,
        int height,
        const ViewportOptions& opt)
    {
        if (!impl->valid) return 0u;
        const int w = std::max(1, width);
        const int h = std::max(1, height);

        GLint prevFbo = 0;
        GLint prevViewport[4] = { 0, 0, impl->fbWidth, impl->fbHeight };
        glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);
        glGetIntegerv(GL_VIEWPORT, prevViewport);

        Impl::ViewportGpuTarget& vp = impl->EnsureViewportTarget(viewportId, w, h);

        const float aspect = static_cast<float>(w) / static_cast<float>(h);
        const glm::mat4 viewMat = cam.GetViewMatrix();
        const glm::mat4 projMat = cam.GetProjectionMatrix(aspect);

        RenderFrameSubmission mergedSub = sub;
        std::vector<std::vector<PrimitiveInstance>> ghostPrimitiveStorage;
        if (opt.ghostOverlay != nullptr)
        {
            const RenderFrameSubmission& g = *opt.ghostOverlay;
            auto appendGhostPrimitives = [&](const std::vector<PrimitiveBatchView>& batches)
            {
                for (const auto& bv : batches)
                {
                    if (!bv.instances || bv.count == 0) continue;
                    ghostPrimitiveStorage.emplace_back(bv.instances, bv.instances + bv.count);
                    auto& vec = ghostPrimitiveStorage.back();
                    for (auto& inst : vec)
                    {
                        const glm::vec3 tinted = glm::mix(glm::vec3(inst.color), glm::vec3(opt.ghostTint), 0.75f);
                        inst.color = glm::vec4(tinted, inst.color.a * opt.ghostTint.a);
                    }
                    mergedSub.translucentPrimitives.push_back(PrimitiveBatchView{
                        bv.shape, vec.data(), vec.size() });
                }
            };
            appendGhostPrimitives(g.opaquePrimitives);
            appendGhostPrimitives(g.translucentPrimitives);

            auto appendGhostGlbs = [&](const std::vector<GlbSubmission>& glbs)
            {
                for (GlbSubmission gs : glbs)
                {
                    gs.tint = glm::vec4(
                        opt.ghostTint.r,
                        opt.ghostTint.g,
                        opt.ghostTint.b,
                        gs.tint.a * opt.ghostTint.a);
                    mergedSub.translucentGlbs.push_back(std::move(gs));
                }
            };
            appendGhostGlbs(g.opaqueGlbs);
            appendGhostGlbs(g.translucentGlbs);
        }

        impl->RenderSceneInternal(
            vp.outFbo,
            vp.hdrFbo,
            vp.hdrColorTex,
            vp.width,
            vp.height,
            vp.bloomFbo,
            vp.bloomTex[0],
            vp.bloomTex[1],
            vp.bloomWidth,
            vp.bloomHeight,
            vp.width,
            vp.height,
            viewMat,
            projMat,
            cam.position,
            cam.fovDegrees,
            cam.nearPlane,
            mergedSub,
            opt.shadowsEnabled,
            opt.shadowsEnabled,
            false,
            true,
            opt.showGrid,
            opt.gridHalfExtentM,
            opt.gridStepM);

        glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
        glViewport(prevViewport[0], prevViewport[1], prevViewport[2], prevViewport[3]);
        glDisable(GL_CULL_FACE);
#if !FRCBANANASIM_USE_GLES
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
#endif
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_TRUE);

        return vp.outColorTex;
    }

    void Renderer::RemoveViewport(const std::string& viewportId)
    {
        if (!impl || !impl->valid) return;
        const std::string key = viewportId.empty() ? "default" : viewportId;
        auto it = impl->viewportTargets.find(key);
        if (it != impl->viewportTargets.end())
        {
            Impl::DestroyViewportTarget(it->second);
            impl->viewportTargets.erase(it);
        }
    }

    void Renderer::ClearViewports()
    {
        if (!impl || !impl->valid) return;
        for (auto& [k, v] : impl->viewportTargets)
        {
            Impl::DestroyViewportTarget(v);
        }
        impl->viewportTargets.clear();
    }

    bool Renderer::RenderSimCamera(
        const SimCameraConfig& cam,
        const CameraWorldPoseAndMotion& camPose,
        const RenderFrameSubmission& submission)
    {
        if (!impl->valid || !cam.enabled) return false;
        const int outW = std::max(1, cam.intrinsics.width);
        const int outH = std::max(1, cam.intrinsics.height);
        const int osW = std::max(1, camPose.overscanWidth);
        const int osH = std::max(1, camPose.overscanHeight);

        const RenderProfile& profile = impl->profileStore.globalProfile;
        impl->EnsureLights();

        const CameraPassPlan plan = ComputeCameraPassPlan(
            cam.optics, profile.fidelityTier,
            profile.shadows.projectionMode != ShadowProjectionMode::Off);
        const RenderFidelityTier camTier = plan.tier;

        impl->opaqueGlbEntriesScratch.resize(submission.opaqueGlbs.size());
        for (size_t i = 0; i < submission.opaqueGlbs.size(); ++i)
        {
            impl->opaqueGlbEntriesScratch[i] = impl->LoadOrGetGlbModel(submission.opaqueGlbs[i].path, submission.opaqueGlbs[i].scopeKey);
        }
        impl->transGlbEntriesScratch.resize(submission.translucentGlbs.size());
        for (size_t i = 0; i < submission.translucentGlbs.size(); ++i)
        {
            impl->transGlbEntriesScratch[i] = impl->LoadOrGetGlbModel(submission.translucentGlbs[i].path, submission.translucentGlbs[i].scopeKey);
        }
        for (auto& [shape, mesh] : impl->primitives) mesh.uploadedInstanceCount = 0;
        for (const auto& pv : submission.opaquePrimitives)
        {
            auto pit = impl->primitives.find(pv.shape);
            if (pit != impl->primitives.end()) UploadPrimitiveInstances(pit->second, pv.instances, pv.count, impl->instanceUploadScratch);
        }

        if (plan.iblUpdate)
        {
            impl->iblEnvironment.UpdateIfDirty(profile.ibl, impl->arenaLights, impl->shaders);
        }

        if (plan.shadowPass)
        {
            const float aspect = static_cast<float>(osW) / static_cast<float>(osH);
            const float vfov = static_cast<float>(cam.intrinsics.VerticalFovDeg());
            impl->RenderShadowPassForView(
                submission,
                impl->opaqueGlbEntriesScratch,
                profile,
                camPose.viewMatrix,
                vfov,
                aspect,
                cam.intrinsics.nearPlane);
        }

        auto& target = impl->EnsureCameraTarget(cam.name, outW, outH, osW, osH);

        if (plan.legacyDirect)
        {
            // Explicit Legacy camera: cheap LDR geometry straight into the RGBA8 output
            // (same texture preview + PBO readback + detector consume). No HDR target,
            // bloom, velocity, vel-max, or optics pass. Pinhole projection without
            // overscan/distortion so pixels map 1:1 to intrinsics.
            glBindFramebuffer(GL_FRAMEBUFFER, target.outFbo);
            const GLenum outBuf = GL_COLOR_ATTACHMENT0;
            glDrawBuffers(1, &outBuf);
            glViewport(0, 0, target.outWidth, target.outHeight);
            glClearColor(0.04f, 0.045f, 0.055f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            const glm::mat4 proj = cam.intrinsics.BuildOpenGLProjectionMatrix(1.0f);
            const glm::mat4 viewProj = proj * camPose.viewMatrix;
            impl->RenderGeometryPass(
                submission,
                impl->opaqueGlbEntriesScratch,
                impl->transGlbEntriesScratch,
                profile,
                ShadowProjectionMode::Off,
                camTier,
                camPose.viewMatrix,
                viewProj,
                camPose.worldPosEngine,
                viewProj,
                false,
                0.0f,
                false);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            glViewport(0, 0, impl->fbWidth, impl->fbHeight);
            glEnable(GL_DEPTH_TEST);
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            return true;
        }

        glBindFramebuffer(GL_FRAMEBUFFER, target.hdrFbo);
        const GLenum drawBufs[2] = { GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1 };
        glDrawBuffers(2, drawBufs);
        glViewport(0, 0, target.osWidth, target.osHeight);
        const float clearColor[4] = { 0.04f, 0.045f, 0.055f, 1.0f };
        const float clearVel[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        glClearBufferfv(GL_COLOR, 0, clearColor);
        glClearBufferfv(GL_COLOR, 1, clearVel);
        glClear(GL_DEPTH_BUFFER_BIT);

        impl->iblEnvironment.RenderSkyboxWithVelocity(
            camPose.viewMatrix,
            camPose.exposureStartViewMatrix,
            camPose.projectionMatrix,
            profile.ibl,
            impl->shaders);

        const float exposureS = std::max(0.0f, cam.optics.exposureTimeMs * 0.001f);
        // Non-Ultra cameras skip RenderShadowPassForView, so disable shadow map sampling
        // instead of reading a stale shadow map from another view/pass.
        const ShadowProjectionMode camShadowProj = (camTier == RenderFidelityTier::Ultra)
            ? profile.shadows.projectionMode
            : ShadowProjectionMode::Off;
        impl->RenderGeometryPass(
            submission,
            impl->opaqueGlbEntriesScratch,
            impl->transGlbEntriesScratch,
            profile,
            camShadowProj,
            camTier,
            camPose.viewMatrix,
            camPose.viewProjMatrix,
            camPose.worldPosEngine,
            camPose.exposureStartViewProjMatrix,
            true,
            exposureS,
            false);

        const bool doBloom = plan.bloom;
        const auto& cu = impl->shaders.GetCommonUniformLocs();
        if (doBloom)
        {
            glBindFramebuffer(GL_FRAMEBUFFER, target.bloomFbo);
            const GLenum singleBuf = GL_COLOR_ATTACHMENT0;
            glDrawBuffers(1, &singleBuf);
            glViewport(0, 0, target.bloomWidth, target.bloomHeight);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);

            const GLuint extractProg = impl->shaders.GetBloomExtractProgram();
            glUseProgram(extractProg);
            glUniform1i(cu.bloomExtractHdrColor, 0);
            glUniform1f(cu.bloomExtractThreshold, cam.optics.bloomThreshold);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, target.hdrColorTex);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, target.bloomTex[0], 0);
            glBindVertexArray(impl->postQuadVao);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            const GLuint blurProg = impl->shaders.GetBloomBlurProgram();
            glUseProgram(blurProg);
            glUniform1i(cu.bloomBlurSource, 0);
            for (int iter = 0; iter < 4; ++iter)
            {
                const int srcIdx = (iter % 2 == 0) ? 0 : 1;
                const int dstIdx = 1 - srcIdx;
                const glm::vec2 off = (iter % 2 == 0)
                    ? glm::vec2(1.0f / target.bloomWidth, 0.0f)
                    : glm::vec2(0.0f, 1.0f / target.bloomHeight);
                glUniform2fv(cu.bloomBlurTexelOffset, 1, glm::value_ptr(off));
                glBindTexture(GL_TEXTURE_2D, target.bloomTex[srcIdx]);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, target.bloomTex[dstIdx], 0);
                glDrawArrays(GL_TRIANGLES, 0, 3);
            }
        }

        const bool doVelMax = plan.velMax;
        if (doVelMax && impl->shaders.GetVelTileProgram() && impl->shaders.GetVelNeighborMaxProgram())
        {
            glBindFramebuffer(GL_FRAMEBUFFER, target.velFbo);
            const GLenum singleBuf = GL_COLOR_ATTACHMENT0;
            glDrawBuffers(1, &singleBuf);
            glViewport(0, 0, target.velTileW, target.velTileH);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);

            const GLuint tileProg = impl->shaders.GetVelTileProgram();
            glUseProgram(tileProg);
            glUniform1i(cu.velTileVelocityTex, 0);
            glUniform2i(cu.velTileInputSize, target.osWidth, target.osHeight);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, target.hdrVelTex);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, target.velTileTex, 0);
            glBindVertexArray(impl->postQuadVao);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            const GLuint nbProg = impl->shaders.GetVelNeighborMaxProgram();
            glUseProgram(nbProg);
            glUniform1i(cu.velNbTileTex, 0);
            glUniform2i(cu.velNbTileSize, target.velTileW, target.velTileH);
            glBindTexture(GL_TEXTURE_2D, target.velTileTex);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, target.velMaxTex, 0);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            glBindVertexArray(0);
        }

        glBindFramebuffer(GL_FRAMEBUFFER, target.outFbo);
        const GLenum outBuf = GL_COLOR_ATTACHMENT0;
        glDrawBuffers(1, &outBuf);
        glViewport(0, 0, target.outWidth, target.outHeight);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);

        const GLuint opticsProg = impl->shaders.GetCameraOpticsProgram();
        if (opticsProg)
        {
            const float cxOs = static_cast<float>(cam.intrinsics.cx + (target.osWidth - target.outWidth) * 0.5);
            const float cyOs = static_cast<float>(cam.intrinsics.cy + (target.osHeight - target.outHeight) * 0.5);

            glUseProgram(opticsProg);
            glUniform1i(cu.optHdrColor, 0);
            glUniform1i(cu.optVelocityTex, 1);
            glUniform1i(cu.optBloomColor, 2);
            glUniform1i(cu.optVelMaxTex, 3);

            glUniform2f(cu.optResolution, static_cast<float>(target.outWidth), static_cast<float>(target.outHeight));
            glUniform2f(cu.optOverscanSize, static_cast<float>(target.osWidth), static_cast<float>(target.osHeight));
            glUniform2f(cu.optFocal, static_cast<float>(cam.intrinsics.fx), static_cast<float>(cam.intrinsics.fy));
            glUniform2f(cu.optPrincipal, static_cast<float>(cam.intrinsics.cx), static_cast<float>(cam.intrinsics.cy));
            glUniform2f(cu.optOverscanPrincipal, cxOs, cyOs);
            glUniform3f(cu.optDistK123,
                static_cast<float>(cam.intrinsics.k1),
                static_cast<float>(cam.intrinsics.k2),
                static_cast<float>(cam.intrinsics.k3));
            glUniform2f(cu.optDistP12,
                static_cast<float>(cam.intrinsics.p1),
                static_cast<float>(cam.intrinsics.p2));

            glUniform1i(cu.optEnableDistortion, cam.optics.enableDistortion ? 1 : 0);
            glUniform1i(cu.optEnableMotionBlur, cam.optics.enableMotionBlur ? 1 : 0);
            glUniform1i(cu.optMotionBlurSamples, cam.optics.motionBlurSamples);
            glUniform1i(cu.optRollingShutterEnabled, cam.optics.rollingShutterEnabled ? 1 : 0);
            glUniform1f(cu.optRollingShutterReadoutMs, cam.optics.rollingShutterReadoutMs);
            glUniform1f(cu.optExposureMs, cam.optics.exposureTimeMs);
            glUniform1i(cu.optAutoNormalizeExposure, cam.optics.autoNormalizeExposure ? 1 : 0);
            glUniform1f(cu.optReferenceExposureMs, cam.optics.referenceExposureMs);
            glUniform1f(cu.optExposureCompEv, cam.optics.exposureCompensationEv);
            glUniform1f(cu.optGainDb, cam.optics.gainDb);
            glUniform1f(cu.optBlackLevel, cam.optics.blackLevel);
            glUniform1f(cu.optShotNoiseStrength, cam.optics.shotNoiseStrength);
            glUniform1f(cu.optSensorNoiseStdDev, cam.optics.sensorNoiseStdDev);
            glUniform1i(cu.optMonochromeNoise, cam.optics.monochromeNoise ? 1 : 0);
            glUniform1f(cu.optNoiseSeed, static_cast<float>((++impl->camNoiseFrame) % 1024));
            glUniform1i(cu.optToneMapMode, static_cast<int>(cam.optics.toneMapMode));
            glUniform1f(cu.optBloomIntensity, doBloom ? cam.optics.bloomIntensity : 0.0f);
            glUniform1f(cu.optGamma, cam.optics.gamma);

            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, target.hdrColorTex);
            glActiveTexture(GL_TEXTURE1);
            glBindTexture(GL_TEXTURE_2D, target.hdrVelTex);
            glActiveTexture(GL_TEXTURE2);
            glBindTexture(GL_TEXTURE_2D, doBloom ? target.bloomTex[0] : impl->black1x1Tex);
            glActiveTexture(GL_TEXTURE3);
            glBindTexture(GL_TEXTURE_2D, doVelMax ? target.velMaxTex : target.hdrVelTex);

            glBindVertexArray(impl->postQuadVao);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            glBindVertexArray(0);
        }

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, impl->fbWidth, impl->fbHeight);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        return true;
    }

    uint32_t Renderer::GetCameraOutputTexture(const std::string& cameraName) const
    {
        const std::string key = cameraName.empty() ? "limelight" : cameraName;
        auto it = impl->camTargets.find(key);
        return (it != impl->camTargets.end()) ? it->second.outColorTex : 0u;
    }

    AprilTagTextureAtlas& Renderer::GetAprilTagAtlas()
    {
        return impl->aprilTagAtlas;
    }

    bool Renderer::BeginAsyncCameraReadback(
        const std::string& cameraName,
        double captureSimTimeS,
        bool needRgba,
        bool needGray)
    {
        if (!impl->valid) return false;
        if (!needRgba && !needGray) return false;
        const std::string key = cameraName.empty() ? "limelight" : cameraName;
        auto it = impl->camTargets.find(key);
        if (it == impl->camTargets.end() || !it->second.outFbo) return false;

        auto& t = it->second;
        if (t.outWidth <= 0 || t.outHeight <= 0) return false;

        const GLuint lumaProg = (!needRgba && needGray) ? impl->shaders.GetLumaFlipProgram() : 0u;
        const bool grayOnlyGpu = (!needRgba && needGray && lumaProg != 0u);
        const size_t byteCount = static_cast<size_t>(t.outWidth) * static_cast<size_t>(t.outHeight)
            * (grayOnlyGpu ? 1u : 4u);

        // Prefer a free (non-pending) slot in the 3-slot ring; otherwise evict the next sequential slot.
        int slotIdx = -1;
        for (int k = 0; k < Impl::CameraGpuTarget::kPboSlotCount; ++k)
        {
            const int candidate = (t.pboWriteIdx + k) % Impl::CameraGpuTarget::kPboSlotCount;
            if (!t.pboSlots[candidate].pending)
            {
                slotIdx = candidate;
                break;
            }
        }
        if (slotIdx < 0) slotIdx = t.pboWriteIdx;

        auto& slot = t.pboSlots[slotIdx];
        if (slot.fence)
        {
            glDeleteSync(slot.fence);
            slot.fence = nullptr;
        }
        if (slot.pbo == 0)
        {
            glGenBuffers(1, &slot.pbo);
        }

        if (grayOnlyGpu)
        {
            if (t.lumaFbo == 0 || t.lumaWidth != t.outWidth || t.lumaHeight != t.outHeight)
            {
                if (t.lumaTex) { glDeleteTextures(1, &t.lumaTex); t.lumaTex = 0; }
                if (t.lumaFbo) { glDeleteFramebuffers(1, &t.lumaFbo); t.lumaFbo = 0; }
                glGenFramebuffers(1, &t.lumaFbo);
                glBindFramebuffer(GL_FRAMEBUFFER, t.lumaFbo);
                glGenTextures(1, &t.lumaTex);
                glBindTexture(GL_TEXTURE_2D, t.lumaTex);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, t.outWidth, t.outHeight, 0, GL_RED, GL_UNSIGNED_BYTE, nullptr);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t.lumaTex, 0);
                t.lumaWidth = t.outWidth;
                t.lumaHeight = t.outHeight;
            }
            else
            {
                glBindFramebuffer(GL_FRAMEBUFFER, t.lumaFbo);
            }
            glViewport(0, 0, t.outWidth, t.outHeight);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);
            glUseProgram(lumaProg);
            glUniform1i(impl->shaders.GetCommonUniformLocs().lumaSourceTex, 0);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, t.outColorTex);
            glBindVertexArray(impl->postQuadVao);
            glDrawArrays(GL_TRIANGLES, 0, 3);
            glBindVertexArray(0);
            glEnable(GL_DEPTH_TEST);
            glEnable(GL_BLEND);
            glViewport(0, 0, impl->fbWidth, impl->fbHeight);
        }

        glBindBuffer(GL_PIXEL_PACK_BUFFER, slot.pbo);
        // Orphan previous buffer storage to avoid driver stall if still in flight
        glBufferData(GL_PIXEL_PACK_BUFFER, static_cast<GLsizeiptr>(byteCount), nullptr, GL_STREAM_READ);
        slot.capacityBytes = byteCount;

        glBindFramebuffer(GL_READ_FRAMEBUFFER, grayOnlyGpu ? t.lumaFbo : t.outFbo);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadPixels(
            0, 0, t.outWidth, t.outHeight,
            grayOnlyGpu ? GL_RED : GL_RGBA,
            GL_UNSIGNED_BYTE,
            nullptr);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);

        slot.width = static_cast<uint32_t>(t.outWidth);
        slot.height = static_cast<uint32_t>(t.outHeight);
        slot.readByteCount = byteCount;
        slot.captureSimTimeS = captureSimTimeS;
        slot.seq = t.pboNextSeq++;
        slot.fence = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
        slot.isGrayOnly = grayOnlyGpu;
        slot.hasRgba = needRgba;
        slot.hasGray = needGray;
        slot.pending = true;
        t.pboWriteIdx = (slotIdx + 1) % Impl::CameraGpuTarget::kPboSlotCount;
        return true;
    }

    bool Renderer::ConsumeCompletedCameraReadback(
        const std::string& cameraName,
        CompletedCameraFrame& outFrame,
        bool waitIfPending)
    {
        if (!impl->valid) return false;
        const std::string key = cameraName.empty() ? "limelight" : cameraName;
        auto it = impl->camTargets.find(key);
        if (it == impl->camTargets.end()) return false;

        auto& t = it->second;
        int bestSlot = -1;
        uint64_t oldestSeq = UINT64_MAX;
        for (int i = 0; i < Impl::CameraGpuTarget::kPboSlotCount; ++i)
        {
            if (t.pboSlots[i].pending && t.pboSlots[i].seq < oldestSeq)
            {
                oldestSeq = t.pboSlots[i].seq;
                bestSlot = i;
            }
        }
        if (bestSlot < 0) return false;

        auto& slot = t.pboSlots[bestSlot];
        if (slot.fence)
        {
            const GLuint64 timeoutNs = waitIfPending ? 2000000000ULL : 0ULL;
            const GLenum waitRes = glClientWaitSync(slot.fence, GL_SYNC_FLUSH_COMMANDS_BIT, timeoutNs);
            if (waitRes != GL_ALREADY_SIGNALED && waitRes != GL_CONDITION_SATISFIED)
            {
                return false;
            }
            glDeleteSync(slot.fence);
            slot.fence = nullptr;
        }

        const auto tStart = std::chrono::steady_clock::now();
        const int w = static_cast<int>(slot.width);
        const int h = static_cast<int>(slot.height);
        const size_t pxCount = static_cast<size_t>(w) * static_cast<size_t>(h);
        const size_t byteCount = slot.isGrayOnly ? pxCount : (pxCount * 4u);

        glBindBuffer(GL_PIXEL_PACK_BUFFER, slot.pbo);
        const uint8_t* mapped = static_cast<const uint8_t*>(
            glMapBufferRange(GL_PIXEL_PACK_BUFFER, 0, static_cast<GLsizeiptr>(byteCount), GL_MAP_READ_BIT));
        if (!mapped)
        {
            glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
            slot.pending = false;
            return false;
        }

        if (slot.isGrayOnly)
        {
            outFrame.rgba8TopToBottom.clear();
            outFrame.gray8TopToBottom.resize(pxCount);
            std::memcpy(outFrame.gray8TopToBottom.data(), mapped, pxCount);
        }
        else
        {
            const size_t rowBytes = static_cast<size_t>(w) * 4u;
            if (slot.hasRgba)
            {
                outFrame.rgba8TopToBottom.resize(byteCount);
            }
            else
            {
                outFrame.rgba8TopToBottom.clear();
            }
            if (slot.hasGray)
            {
                outFrame.gray8TopToBottom.resize(pxCount);
            }
            else
            {
                outFrame.gray8TopToBottom.clear();
            }

            if (slot.hasRgba && slot.hasGray)
            {
                for (int y = 0; y < h; ++y)
                {
                    const int srcY = h - 1 - y;
                    const uint8_t* srcRow = mapped + static_cast<size_t>(srcY) * rowBytes;
                    uint8_t* dstRgba = outFrame.rgba8TopToBottom.data() + static_cast<size_t>(y) * rowBytes;
                    uint8_t* dstGray = outFrame.gray8TopToBottom.data() + static_cast<size_t>(y) * static_cast<size_t>(w);
                    // Copy from Write-Combined PBO into cached RAM once, then read cached dstRgba for luma.
                    std::memcpy(dstRgba, srcRow, rowBytes);
                    for (int x = 0; x < w; ++x)
                    {
                        const uint32_t r = dstRgba[x * 4 + 0];
                        const uint32_t g = dstRgba[x * 4 + 1];
                        const uint32_t b = dstRgba[x * 4 + 2];
                        dstGray[x] = static_cast<uint8_t>((77u * r + 150u * g + 29u * b + 128u) >> 8);
                    }
                }
            }
            else if (slot.hasRgba)
            {
                for (int y = 0; y < h; ++y)
                {
                    const int srcY = h - 1 - y;
                    const uint8_t* srcRow = mapped + static_cast<size_t>(srcY) * rowBytes;
                    uint8_t* dstRgba = outFrame.rgba8TopToBottom.data() + static_cast<size_t>(y) * rowBytes;
                    std::memcpy(dstRgba, srcRow, rowBytes);
                }
            }
            else if (slot.hasGray)
            {
                std::vector<uint8_t> rowBuf(rowBytes);
                for (int y = 0; y < h; ++y)
                {
                    const int srcY = h - 1 - y;
                    const uint8_t* srcRow = mapped + static_cast<size_t>(srcY) * rowBytes;
                    std::memcpy(rowBuf.data(), srcRow, rowBytes);
                    uint8_t* dstGray = outFrame.gray8TopToBottom.data() + static_cast<size_t>(y) * static_cast<size_t>(w);
                    for (int x = 0; x < w; ++x)
                    {
                        const uint32_t r = rowBuf[x * 4 + 0];
                        const uint32_t g = rowBuf[x * 4 + 1];
                        const uint32_t b = rowBuf[x * 4 + 2];
                        dstGray[x] = static_cast<uint8_t>((77u * r + 150u * g + 29u * b + 128u) >> 8);
                    }
                }
            }
        }

        glUnmapBuffer(GL_PIXEL_PACK_BUFFER);
        glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
        slot.pending = false;

        const auto tEnd = std::chrono::steady_clock::now();
        outFrame.cameraName = key;
        outFrame.width = w;
        outFrame.height = h;
        outFrame.captureSimTimeS = slot.captureSimTimeS;
        outFrame.readbackMs = std::chrono::duration<double, std::milli>(tEnd - tStart).count();
        return true;
    }

    bool Renderer::ReadCameraImageRgba8(
        const std::string& cameraName,
        int& outWidth,
        int& outHeight,
        std::vector<uint8_t>& outRgba8TopToBottom) const
    {
        const std::string key = cameraName.empty() ? "limelight" : cameraName;
        auto it = impl->camTargets.find(key);
        if (it == impl->camTargets.end() || !it->second.outFbo) return false;

        const auto& t = it->second;
        outWidth = t.outWidth;
        outHeight = t.outHeight;
        if (outWidth <= 0 || outHeight <= 0) return false;

        std::vector<uint8_t> bottomToTop(static_cast<size_t>(outWidth) * static_cast<size_t>(outHeight) * 4u);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, t.outFbo);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        // TODO(Block 11): Upgrade synchronous glReadPixels to double-buffered async GL_PIXEL_PACK_BUFFER readback feeding the latency ring buffer and AprilTag detector.
        glReadPixels(0, 0, outWidth, outHeight, GL_RGBA, GL_UNSIGNED_BYTE, bottomToTop.data());
        glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);

        outRgba8TopToBottom.resize(bottomToTop.size());
        const size_t rowBytes = static_cast<size_t>(outWidth) * 4u;
        for (int y = 0; y < outHeight; ++y)
        {
            const int srcY = outHeight - 1 - y;
            std::memcpy(
                outRgba8TopToBottom.data() + static_cast<size_t>(y) * rowBytes,
                bottomToTop.data() + static_cast<size_t>(srcY) * rowBytes,
                rowBytes);
        }
        return true;
    }

    void Renderer::ClearSimCameras()
    {
        for (auto& [k, t] : impl->camTargets)
        {
            Impl::DestroyCameraTarget(t);
        }
        impl->camTargets.clear();
    }

    void Renderer::RemoveSimCamera(const std::string& cameraName)
    {
        const std::string key = cameraName.empty() ? "limelight" : cameraName;
        auto it = impl->camTargets.find(key);
        if (it != impl->camTargets.end())
        {
            Impl::DestroyCameraTarget(it->second);
            impl->camTargets.erase(it);
        }
    }

    void Renderer::PruneSimCameras(const std::vector<std::string>& activeCameraNames)
    {
        for (auto it = impl->camTargets.begin(); it != impl->camTargets.end(); )
        {
            if (std::find(activeCameraNames.begin(), activeCameraNames.end(), it->first) == activeCameraNames.end())
            {
                Impl::DestroyCameraTarget(it->second);
                it = impl->camTargets.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }

    void Renderer::DrawMesh(const MeshComponent& mesh, const WorldTransformComponent& worldTransform)
    {
        if (!impl->valid || mesh.alpha <= 0.001f) return;

        RenderFrameSubmission sub;
        if (mesh.shape == PrimitiveShape::GlbMesh)
        {
            GlbSubmission gs{ mesh.glbAssetPath, mesh.assetScopeKey, worldTransform.worldPosition, worldTransform.worldRotation, worldTransform.worldScale, glm::vec4(mesh.color, mesh.alpha) };
            if (mesh.alpha < 0.999f) sub.translucentGlbs.push_back(gs);
            else sub.opaqueGlbs.push_back(gs);
            RenderSceneFrame(sub);
            return;
        }

        const glm::mat3 rotMat = glm::mat3_cast(worldTransform.worldRotation);
        const glm::vec3& s = worldTransform.worldScale;
        PrimitiveInstance inst;
        inst.model[0] = glm::vec4(rotMat[0] * s.x, 0.0f);
        inst.model[1] = glm::vec4(rotMat[1] * s.y, 0.0f);
        inst.model[2] = glm::vec4(rotMat[2] * s.z, 0.0f);
        inst.model[3] = glm::vec4(worldTransform.worldPosition, 1.0f);
        const glm::vec3 invS(
            std::abs(s.x) > 1e-6f ? (1.0f / s.x) : 1.0f,
            std::abs(s.y) > 1e-6f ? (1.0f / s.y) : 1.0f,
            std::abs(s.z) > 1e-6f ? (1.0f / s.z) : 1.0f);
        inst.normalMatrix[0] = rotMat[0] * invS.x;
        inst.normalMatrix[1] = rotMat[1] * invS.y;
        inst.normalMatrix[2] = rotMat[2] * invS.z;
        inst.color = glm::vec4(mesh.color, mesh.alpha);

        DrawPrimitiveInstanced(mesh.shape, &inst, 1, mesh.alpha >= 0.999f);
    }

    void Renderer::DrawPrimitiveInstanced(
        Components::PrimitiveShape shape,
        const PrimitiveInstance* instances,
        size_t count,
        bool depthWrite)
    {
        if (!impl->valid || !instances || count == 0) return;
        auto it = impl->primitives.find(shape);
        if (it == impl->primitives.end()) return;

        impl->EnsureLights();
        const RenderProfile& profile = impl->profileStore.globalProfile;
        const PbrShaderKey key{ profile.fidelityTier, ShadowProjectionMode::Off, ShadowFilterMode::Hard, true };
        const GLuint prog = impl->shaders.GetPbrProgram(key);
        if (!prog) return;

        const auto& loc = impl->shaders.GetPbrUniformLocs(prog);
        glUseProgram(prog);
        impl->UploadFrameUniforms(loc, profile, impl->cachedView, impl->cachedViewProj, impl->camera.position, impl->cachedViewProj);
        impl->BindDefaultPrimitiveMaterial(loc);

        UploadPrimitiveInstances(it->second, instances, count, impl->instanceUploadScratch);
        if (!depthWrite) glDepthMask(GL_FALSE);
        glBindVertexArray(it->second.vao);
        glDrawArraysInstanced(GL_TRIANGLES, 0, it->second.vertexCount, it->second.uploadedInstanceCount);
        if (!depthWrite) glDepthMask(GL_TRUE);
        glBindVertexArray(0);
    }

    void Renderer::DrawTriangles(const std::vector<glm::vec3>& positions, const glm::vec3& color)
    {
        if (!impl->valid || positions.size() < 3) return;
        const GLuint lineProg = impl->shaders.GetDebugLineProgram();
        if (!lineProg) return;

        impl->triangleDrawVertsScratch.clear();
        impl->triangleDrawVertsScratch.reserve(positions.size());
        for (const auto& p : positions) impl->triangleDrawVertsScratch.push_back({ p, color });

        const auto& cu = impl->shaders.GetCommonUniformLocs();
        glUseProgram(lineProg);
        glUniformMatrix4fv(cu.debugLineView, 1, GL_FALSE, glm::value_ptr(impl->cachedView));
        glUniformMatrix4fv(cu.debugLineProjection, 1, GL_FALSE, glm::value_ptr(impl->cachedProj));

        glBindVertexArray(impl->debugLineVao);
        glBindBuffer(GL_ARRAY_BUFFER, impl->debugLineVbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(impl->triangleDrawVertsScratch.size() * sizeof(DebugLineVertex)), impl->triangleDrawVertsScratch.data(), GL_DYNAMIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));
        glDisable(GL_CULL_FACE);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(impl->triangleDrawVertsScratch.size()));
        glBindVertexArray(0);
    }

    void Renderer::FlushDebugDraw()
    {
        if (!impl->valid) return;
        const GLuint lineProg = impl->shaders.GetDebugLineProgram();
        if (!lineProg) return;

        auto& debugData = impl->debugDrawScratch;
        DebugDraw::SwapLines(debugData);
        if (debugData.depthTestedLines.empty() && debugData.alwaysOnTopLines.empty()) return;

        const auto& cu = impl->shaders.GetCommonUniformLocs();
        glUseProgram(lineProg);
        glUniformMatrix4fv(cu.debugLineView, 1, GL_FALSE, glm::value_ptr(impl->cachedView));
        glUniformMatrix4fv(cu.debugLineProjection, 1, GL_FALSE, glm::value_ptr(impl->cachedProj));

        glBindVertexArray(impl->debugLineVao);
        glBindBuffer(GL_ARRAY_BUFFER, impl->debugLineVbo);

        const GLsizei depthTestedCount = static_cast<GLsizei>(debugData.depthTestedLines.size());
        const GLsizei alwaysOnTopCount = static_cast<GLsizei>(debugData.alwaysOnTopLines.size());

        debugData.depthTestedLines.insert(
            debugData.depthTestedLines.end(),
            debugData.alwaysOnTopLines.begin(),
            debugData.alwaysOnTopLines.end());

        glBufferData(GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(debugData.depthTestedLines.size() * sizeof(DebugLineVertex)),
            debugData.depthTestedLines.data(), GL_DYNAMIC_DRAW);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));

        if (depthTestedCount > 0)
        {
            glEnable(GL_DEPTH_TEST);
            glDrawArrays(GL_LINES, 0, depthTestedCount);
        }
        if (alwaysOnTopCount > 0)
        {
            glDisable(GL_DEPTH_TEST);
            glDrawArrays(GL_LINES, depthTestedCount, alwaysOnTopCount);
            glEnable(GL_DEPTH_TEST);
        }

        glBindVertexArray(0);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }

    void Renderer::EndFrame()
    {
#if FRCBANANASIM_USE_GLES
        return;
#else
        if (!impl->valid || !impl->ownsContext) return;
        const bool frameProf = Telemetry::SliceProfiler::IsFrameEnabled();
        auto& fs = Telemetry::SliceProfiler::Mutable();
        {
            Telemetry::SliceProfiler::ScopedNs imguiScope(frameProf, fs.presentImGuiDrawNs);
            ImGui::Render();
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        }
        {
            Telemetry::SliceProfiler::ScopedNs swapScope(frameProf, fs.presentSwapBuffersNs);
            glfwSwapBuffers(impl->window);
        }
#endif
    }

    void Renderer::SwapDesktopBuffersOnly()
    {
#if !FRCBANANASIM_USE_GLES
        if (!impl->valid || !impl->ownsContext) return;
        glfwSwapBuffers(impl->window);
#endif
    }

    int Renderer::GetGlMajorVersion() const
    {
#if defined(__ANDROID__) || defined(FRCBANANASIM_GLES)
        return 3;
#else
        return GLVersion.major;
#endif
    }

    int Renderer::GetGlMinorVersion() const
    {
#if defined(__ANDROID__) || defined(FRCBANANASIM_GLES)
        return 2;
#else
        return GLVersion.minor;
#endif
    }
} // namespace FRCBananaSim::Renderer
