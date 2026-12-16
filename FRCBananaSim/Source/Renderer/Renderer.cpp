/**
 * @file Renderer.cpp
 * @brief OpenGL 3.3 Core Block 9 PBR renderer, GPU instancing, shadows, IBL, and HDR post-processing.
 */

#include "Renderer/Renderer.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/GlbMeshLoader.h"
#include "Renderer/IblEnvironment.h"
#include "Renderer/ShaderLibrary.h"
#include "Renderer/ShadowSystem.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#include <imgui/backend/imgui_impl_glfw.h>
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

        std::vector<GlbVertex> GenerateSphere(int rings = 12, int segments = 20)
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

        std::vector<GlbVertex> GenerateCylinderY(int segments = 20)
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

        std::vector<GlbVertex> GenerateCylinderX(int segments = 20)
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

        void BindGlbVertexAndInstanceAttribs(GLuint instanceVbo)
        {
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
            GLsizei vertexCount = 0;
        };

        PrimitiveMesh UploadPrimitiveMesh(const std::vector<GlbVertex>& vertices, GLuint instanceVbo)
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
            BindGlbVertexAndInstanceAttribs(instanceVbo);
            glBindVertexArray(0);
            return mesh;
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

        ShaderLibrary shaders;
        ShadowSystem shadowSystem;
        IblEnvironment iblEnvironment;

        RenderProfileStore profileStore;
        std::filesystem::path profileStorePath;
        std::string activeFieldKey;
        std::string activeRobotKey;

        std::vector<ArenaLight> arenaLights;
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

        // Shared dynamic instance buffer
        GLuint instanceVbo = 0;
        size_t instanceVboCapacityBytes = 0;
        std::unordered_map<PrimitiveShape, PrimitiveMesh> primitives;

        struct GlbPrimGpu
        {
            GLuint vao = 0;
            GLuint vbo = 0;
            GLuint ebo = 0;
            GLsizei indexCount = 0;
        };

        struct GlbBatch
        {
            int meshIndex = 0;
            int primitiveIndex = 0;
            int resolvedMaterialIndex = 0;
            std::vector<glm::mat4> localTransforms;
            std::vector<glm::mat3> localNormalMats;
            glm::vec3 localCenter{ 0.0f };

            // Cached world transforms when root transform is unchanged
            glm::mat4 cachedRootModel{ 0.0f };
            glm::vec4 cachedTint{ 0.0f };
            std::vector<MeshInstanceGpu> cachedWorldInstances;
        };

        struct GlbCachedEntry
        {
            GlbPbrScene scene;
            std::string scopePrefix;
            std::vector<GLuint> gpuTextures;
            std::vector<std::vector<GlbPrimGpu>> meshPrims;
            std::vector<ResolvedMaterial> resolvedMaterials;
            std::vector<int> instanceMaterialIndices;
            std::vector<GlbBatch> opaqueBatches;
            std::vector<GlbBatch> translucentBatches;
        };
        std::unordered_map<std::string, GlbCachedEntry> glbCache;
        std::vector<std::string> glbLoadOrder;

        GLuint debugLineVao = 0;
        GLuint debugLineVbo = 0;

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

        void EnsureLights()
        {
            if (!lightsDirty) return;
            arenaLights = ArenaLightingRig::GenerateArenaLights(profileStore.globalProfile.rig);
            ArenaLightingRig::ComputePrimaryKeyDirection(arenaLights, keyLightDir, keyLightColor);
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

            // Half-res bloom targets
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
            SmartMaterialMapper::ResolveSceneMaterials(
                entry.scene,
                profileStore.globalProfile.smartPbr,
                &profileStore,
                activeFieldKey,
                activeRobotKey,
                entry.scopePrefix,
                entry.resolvedMaterials,
                entry.instanceMaterialIndices);

            entry.opaqueBatches.clear();
            entry.translucentBatches.clear();

            struct BatchKey
            {
                int meshIdx;
                int primIdx;
                int matIdx;
                bool operator==(const BatchKey& o) const
                {
                    return meshIdx == o.meshIdx && primIdx == o.primIdx && matIdx == o.matIdx;
                }
            };
            struct BatchKeyHash
            {
                size_t operator()(const BatchKey& k) const
                {
                    return (static_cast<size_t>(k.meshIdx) * 73856093u)
                        ^ (static_cast<size_t>(k.primIdx) * 19349663u)
                        ^ (static_cast<size_t>(k.matIdx) * 83492791u);
                }
            };

            std::unordered_map<BatchKey, size_t, BatchKeyHash> opaqueMap;
            std::unordered_map<BatchKey, size_t, BatchKeyHash> transMap;
            const bool cullHelpers = profileStore.globalProfile.smartPbr.cullInvisibleHelpers;

            for (size_t i = 0; i < entry.scene.instances.size(); ++i)
            {
                const auto& inst = entry.scene.instances[i];
                const int matIdx = entry.instanceMaterialIndices[i];
                const ResolvedMaterial& rm = entry.resolvedMaterials[matIdx];

                if (cullHelpers && rm.isInvisibleHelper) continue;
                if (rm.baseColorFactor.a <= 0.001f) continue;

                const bool isTranslucent = (rm.alphaMode == GlbAlphaMode::Blend) || (rm.baseColorFactor.a < 0.999f);
                const BatchKey bkey{ inst.meshIndex, inst.primitiveIndex, matIdx };

                std::vector<GlbBatch>& targetVec = isTranslucent ? entry.translucentBatches : entry.opaqueBatches;
                auto& targetMap = isTranslucent ? transMap : opaqueMap;

                auto it = targetMap.find(bkey);
                size_t bIdx = 0;
                if (it == targetMap.end())
                {
                    bIdx = targetVec.size();
                    targetMap[bkey] = bIdx;
                    GlbBatch b;
                    b.meshIndex = inst.meshIndex;
                    b.primitiveIndex = inst.primitiveIndex;
                    b.resolvedMaterialIndex = matIdx;
                    targetVec.push_back(std::move(b));
                }
                else
                {
                    bIdx = it->second;
                }

                GlbBatch& batch = targetVec[bIdx];
                batch.localTransforms.push_back(inst.worldTransform);
                const glm::mat3 m3(inst.worldTransform);
                const glm::mat3 nm = (std::abs(glm::determinant(m3)) > 1e-12f)
                    ? glm::transpose(glm::inverse(m3))
                    : glm::mat3(1.0f);
                batch.localNormalMats.push_back(nm);
            }

            auto finalizeCenters = [&](std::vector<GlbBatch>& batches)
            {
                for (auto& b : batches)
                {
                    const auto& prim = entry.scene.meshes[b.meshIndex].primitives[b.primitiveIndex];
                    const glm::vec3 pMid = 0.5f * (prim.boundsMin + prim.boundsMax);
                    glm::vec3 sum(0.0f);
                    for (const auto& m : b.localTransforms)
                    {
                        sum += glm::vec3(m * glm::vec4(pMid, 1.0f));
                    }
                    b.localCenter = b.localTransforms.empty() ? glm::vec3(0.0f) : (sum / static_cast<float>(b.localTransforms.size()));
                    b.cachedRootModel = glm::mat4(0.0f); // force world cache refresh
                }
            };
            finalizeCenters(entry.opaqueBatches);
            finalizeCenters(entry.translucentBatches);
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

            // Upload GPU textures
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

            // Upload unique mesh primitives
            entry.meshPrims.resize(entry.scene.meshes.size());
            for (size_t mi = 0; mi < entry.scene.meshes.size(); ++mi)
            {
                const auto& mesh = entry.scene.meshes[mi];
                entry.meshPrims[mi].resize(mesh.primitives.size());
                for (size_t pi = 0; pi < mesh.primitives.size(); ++pi)
                {
                    const auto& prim = mesh.primitives[pi];
                    if (prim.vertices.empty() || prim.indices.empty()) continue;

                    GlbPrimGpu g;
                    g.indexCount = static_cast<GLsizei>(prim.indices.size());
                    glGenVertexArrays(1, &g.vao);
                    glBindVertexArray(g.vao);

                    glGenBuffers(1, &g.vbo);
                    glBindBuffer(GL_ARRAY_BUFFER, g.vbo);
                    glBufferData(GL_ARRAY_BUFFER,
                        static_cast<GLsizeiptr>(prim.vertices.size() * sizeof(GlbVertex)),
                        prim.vertices.data(), GL_STATIC_DRAW);

                    glGenBuffers(1, &g.ebo);
                    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.ebo);
                    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                        static_cast<GLsizeiptr>(prim.indices.size() * sizeof(uint32_t)),
                        prim.indices.data(), GL_STATIC_DRAW);

                    BindGlbVertexAndInstanceAttribs(instanceVbo);
                    glBindVertexArray(0);
                    entry.meshPrims[mi][pi] = g;
                }
            }

            RebuildEntryMaterialsAndBatches(entry);
            glbLoadOrder.push_back(path);
            return &glbCache.emplace(path, std::move(entry)).first->second;
        }

        void UploadInstancesToVbo(const MeshInstanceGpu* data, size_t count)
        {
            const size_t bytes = count * sizeof(MeshInstanceGpu);
            glBindBuffer(GL_ARRAY_BUFFER, instanceVbo);
            if (bytes > instanceVboCapacityBytes)
            {
                instanceVboCapacityBytes = std::max(bytes, std::max<size_t>(4096, instanceVboCapacityBytes * 2));
                glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(instanceVboCapacityBytes), nullptr, GL_STREAM_DRAW);
            }
            else
            {
                glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(instanceVboCapacityBytes), nullptr, GL_STREAM_DRAW);
            }
            glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), data);
        }

        const std::vector<MeshInstanceGpu>& EnsureBatchWorldInstances(
            GlbBatch& batch,
            const glm::mat4& rootModel,
            const glm::mat3& rootNormalMat,
            const glm::vec4& tint)
        {
            if (batch.cachedRootModel != rootModel || batch.cachedTint != tint
                || batch.cachedWorldInstances.size() != batch.localTransforms.size())
            {
                batch.cachedRootModel = rootModel;
                batch.cachedTint = tint;
                batch.cachedWorldInstances.resize(batch.localTransforms.size());
                for (size_t i = 0; i < batch.localTransforms.size(); ++i)
                {
                    batch.cachedWorldInstances[i].model = rootModel * batch.localTransforms[i];
                    batch.cachedWorldInstances[i].normalMatrix = rootNormalMat * batch.localNormalMats[i];
                    batch.cachedWorldInstances[i].colorTint = tint;
                }
            }
            return batch.cachedWorldInstances;
        }

        void BindMaterialUniforms(GLuint prog, const ResolvedMaterial& rm, const std::vector<GLuint>& gpuTextures)
        {
            glUniform4fv(glGetUniformLocation(prog, "uBaseColorFactor"), 1, glm::value_ptr(rm.baseColorFactor));
            glUniform1f(glGetUniformLocation(prog, "uMetallicFactor"), rm.metallicFactor);
            glUniform1f(glGetUniformLocation(prog, "uRoughnessFactor"), rm.roughnessFactor);
            glUniform3fv(glGetUniformLocation(prog, "uEmissiveFactor"), 1, glm::value_ptr(rm.emissiveFactor));
            glUniform1f(glGetUniformLocation(prog, "uEmissiveStrength"), rm.emissiveStrength);
            glUniform1f(glGetUniformLocation(prog, "uClearcoatFactor"), rm.clearcoatFactor);
            glUniform1f(glGetUniformLocation(prog, "uClearcoatRoughnessFactor"), rm.clearcoatRoughnessFactor);
            glUniform1f(glGetUniformLocation(prog, "uIor"), rm.ior);
            glUniform1f(glGetUniformLocation(prog, "uSpecularFactor"), rm.specularFactor);
            glUniform3fv(glGetUniformLocation(prog, "uSpecularColorFactor"), 1, glm::value_ptr(rm.specularColorFactor));
            glUniform1f(glGetUniformLocation(prog, "uNormalScale"), rm.normalScale);
            glUniform1f(glGetUniformLocation(prog, "uOcclusionStrength"), rm.occlusionStrength);
            glUniform1f(glGetUniformLocation(prog, "uAlphaCutoff"), rm.alphaCutoff);
            glUniform1i(glGetUniformLocation(prog, "uAlphaMode"), static_cast<int>(rm.alphaMode));
            glUniform1i(glGetUniformLocation(prog, "uUnlit"), rm.unlit ? 1 : 0);
            glUniform1i(glGetUniformLocation(prog, "uDoubleSided"), rm.doubleSided ? 1 : 0);
            glUniform1i(glGetUniformLocation(prog, "uWearCategory"), static_cast<int>(rm.wearCategory));
            glUniform1f(glGetUniformLocation(prog, "uScratchMultiplier"), rm.scratchMultiplier);
            glUniform1f(glGetUniformLocation(prog, "uCarpetWeaveStrength"), rm.carpetWeaveStrength);
            glUniform1i(glGetUniformLocation(prog, "uAllianceLink"), static_cast<int>(rm.allianceLink));

            const glm::vec4 xform(
                rm.baseColorTexture.offset.x,
                rm.baseColorTexture.offset.y,
                rm.baseColorTexture.scale.x,
                rm.baseColorTexture.scale.y);
            glUniform4fv(glGetUniformLocation(prog, "uBaseColorTransform"), 1, glm::value_ptr(xform));

            auto bindTex = [&](const GlbTextureBinding& b, int unit, const char* hasFlagName)
            {
                GLuint glTex = 0;
                if (b.textureIndex >= 0 && b.textureIndex < static_cast<int>(gpuTextures.size()))
                {
                    glTex = gpuTextures[b.textureIndex];
                }
                glActiveTexture(GL_TEXTURE0 + unit);
                glBindTexture(GL_TEXTURE_2D, glTex ? glTex : white1x1Tex);
                glUniform1i(glGetUniformLocation(prog, hasFlagName), glTex ? 1 : 0);
            };
            bindTex(rm.baseColorTexture, 0, "uHasBaseColorMap");
            bindTex(rm.metallicRoughnessTexture, 1, "uHasMetRoughMap");
            bindTex(rm.normalTexture, 2, "uHasNormalMap");
            bindTex(rm.occlusionTexture, 3, "uHasOcclusionMap");
            bindTex(rm.emissiveTexture, 4, "uHasEmissiveMap");
            bindTex(rm.clearcoatTexture, 5, "uHasClearcoatMap");
            bindTex(rm.clearcoatNormalTexture, 6, "uHasClearcoatNormalMap");

            if (rm.doubleSided) glDisable(GL_CULL_FACE);
            else glEnable(GL_CULL_FACE);
        }

        void BindDefaultPrimitiveMaterial(GLuint prog)
        {
            ResolvedMaterial def;
            def.baseColorFactor = glm::vec4(1.0f);
            def.metallicFactor = 0.08f;
            def.roughnessFactor = 0.45f;
            def.wearCategory = WearCategory::Metal;
            def.doubleSided = true;
            static const std::vector<GLuint> noTex;
            BindMaterialUniforms(prog, def, noTex);
        }

        void UploadFrameUniforms(GLuint prog, const RenderProfile& profile)
        {
            glUniformMatrix4fv(glGetUniformLocation(prog, "uViewProj"), 1, GL_FALSE, glm::value_ptr(cachedViewProj));
            glUniformMatrix4fv(glGetUniformLocation(prog, "uView"), 1, GL_FALSE, glm::value_ptr(cachedView));
            glUniform3fv(glGetUniformLocation(prog, "uCamPos"), 1, glm::value_ptr(camera.position));
            glUniform1f(glGetUniformLocation(prog, "uTimeS"), static_cast<float>(simClockS));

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

            glUniform1i(glGetUniformLocation(prog, "uLightCount"), activeCount);
            if (activeCount > 0)
            {
                glUniform4fv(glGetUniformLocation(prog, "uLightPosRange"), activeCount, glm::value_ptr(posRange[0]));
                glUniform4fv(glGetUniformLocation(prog, "uLightDirCosOut"), activeCount, glm::value_ptr(dirCosOut[0]));
                glUniform4fv(glGetUniformLocation(prog, "uLightColorInt"), activeCount, glm::value_ptr(colorInt[0]));
                glUniform4fv(glGetUniformLocation(prog, "uLightCosInRadSlot"), activeCount, glm::value_ptr(cosInRadSlot[0]));
            }
            glUniform3fv(glGetUniformLocation(prog, "uKeyDir"), 1, glm::value_ptr(keyLightDir));
            glUniform3fv(glGetUniformLocation(prog, "uKeyColor"), 1, glm::value_ptr(keyLightColor));

            // Alliance Emissive State
            glm::vec3 matchCol(0.15f, 0.45f, 1.0f);
            if (activeMatchAlliance == "Red") matchCol = glm::vec3(1.0f, 0.12f, 0.12f);
            else if (activeMatchAlliance == "Blue") matchCol = glm::vec3(0.12f, 0.40f, 1.0f);

            const float pulse = profile.allianceEmissive.pulseDepth
                * std::sin(static_cast<float>(simClockS) * 2.0f * kPi * profile.allianceEmissive.pulseSpeedHz);
            glUniform1i(glGetUniformLocation(prog, "uAllianceEmissiveMode"), static_cast<int>(profile.allianceEmissive.mode));
            glUniform3fv(glGetUniformLocation(prog, "uMatchActiveColor"), 1, glm::value_ptr(matchCol));
            glUniform3fv(glGetUniformLocation(prog, "uAllianceCustomColor"), 1, glm::value_ptr(profile.allianceEmissive.customRgb));
            glUniform1f(glGetUniformLocation(prog, "uAllianceEmissiveStrength"), profile.allianceEmissive.emissiveStrength);
            glUniform1f(glGetUniformLocation(prog, "uAlliancePulse"), pulse);

            // Wear & Diagnostics
            glUniform1f(glGetUniformLocation(prog, "uWearIntensity"), profile.wear.wearIntensity);
            glUniform1f(glGetUniformLocation(prog, "uScratchScale"), profile.wear.scratchScale);
            glUniform1f(glGetUniformLocation(prog, "uScuffScale"), profile.wear.scuffScale);
            const glm::vec3 wearMask(
                profile.wear.applyToPolycarbonate ? 1.0f : 0.0f,
                profile.wear.applyToMetals ? 1.0f : 0.0f,
                profile.wear.applyToField ? 1.0f : 0.0f);
            glUniform3fv(glGetUniformLocation(prog, "uWearMask"), 1, glm::value_ptr(wearMask));
            const int diagInt = (profile.diagnosticMode != DiagnosticChannelMode::None)
                ? static_cast<int>(profile.diagnosticMode)
                : ((profile.fidelityTier == RenderFidelityTier::DiagnosticClay) ? 1 : 0);
            glUniform1i(glGetUniformLocation(prog, "uDiagnosticMode"), diagInt);
            glUniform1i(glGetUniformLocation(prog, "uIblEnabled"), profile.ibl.enabled ? 1 : 0);
            glUniform1f(glGetUniformLocation(prog, "uIblIntensity"), profile.ibl.intensity);
        }
    };

    Renderer::Renderer(int width, int height, const char* title, bool hiddenWindow)
        : impl(std::make_unique<Impl>())
    {
        impl->hiddenWindow = hiddenWindow;

        if (!glfwInit())
        {
            SIM_LOG_FATAL("glfwInit() failed");
            return;
        }

        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
        glfwWindowHint(GLFW_VISIBLE, hiddenWindow ? GLFW_FALSE : GLFW_TRUE);

        impl->window = glfwCreateWindow(width, height, title, nullptr, nullptr);
        if (!impl->window)
        {
            SIM_LOG_FATAL("glfwCreateWindow() failed - check driver/GL 3.3 core support");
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
        SIM_LOG_INFO("OpenGL " << GLVersion.major << "." << GLVersion.minor << " loaded");

        impl->profileStorePath = ResolveDefaultRenderProfilesPath();
        LoadRenderProfileStore(impl->profileStorePath, impl->profileStore);
        impl->lightsDirty = true;

        if (!impl->shaders.InitializeCoreShaders()
            || !impl->shadowSystem.Initialize()
            || !impl->iblEnvironment.Initialize(impl->shaders))
        {
            SIM_LOG_FATAL("Block 9 Renderer core shaders/systems failed to initialize: " << impl->shaders.LastError());
            glfwDestroyWindow(impl->window);
            impl->window = nullptr;
            glfwTerminate();
            return;
        }

        glGenVertexArrays(1, &impl->postQuadVao);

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
        impl->white1x1Tex = createSolid1x1(255, 255, 255, 255);
        impl->black1x1Tex = createSolid1x1(0, 0, 0, 255);

        glGenBuffers(1, &impl->instanceVbo);
        impl->primitives[PrimitiveShape::Cube] = UploadPrimitiveMesh(GenerateCube(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::Sphere] = UploadPrimitiveMesh(GenerateSphere(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::Plane] = UploadPrimitiveMesh(GeneratePlane(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::Cylinder] = UploadPrimitiveMesh(GenerateCylinderY(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::CylinderX] = UploadPrimitiveMesh(GenerateCylinderX(), impl->instanceVbo);

        glGenVertexArrays(1, &impl->debugLineVao);
        glGenBuffers(1, &impl->debugLineVbo);

        glfwGetFramebufferSize(impl->window, &impl->fbWidth, &impl->fbHeight);
        impl->EnsureHdrTargets(impl->fbWidth, impl->fbHeight);

        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glViewport(0, 0, std::max(1, impl->fbWidth), std::max(1, impl->fbHeight));

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
        ImGui::StyleColorsDark();
        ImGui_ImplGlfw_InitForOpenGL(impl->window, true);
        ImGui_ImplOpenGL3_Init("#version 330 core");

        impl->valid = true;
        impl->lastFrameTime = glfwGetTime();

        glClearColor(0.05f, 0.06f, 0.08f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glfwSwapBuffers(impl->window);
        glfwPollEvents();
    }

    Renderer::~Renderer()
    {
        if (impl && impl->valid)
        {
            if (ImGui::GetCurrentContext())
            {
                ImGuiContext& g = *GImGui;
                if (g.WithinFrameScope)
                {
                    ImGui::EndFrame();
                }
                ImGui_ImplOpenGL3_Shutdown();
                ImGui_ImplGlfw_Shutdown();
                ImGui::DestroyContext();
            }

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

            if (impl->instanceVbo != 0)
            {
                glDeleteBuffers(1, &impl->instanceVbo);
                impl->instanceVbo = 0;
            }

            for (auto& [shape, mesh] : impl->primitives)
            {
                glDeleteVertexArrays(1, &mesh.vao);
                glDeleteBuffers(1, &mesh.vbo);
            }

            for (auto& [path, entry] : impl->glbCache)
            {
                for (GLuint t : entry.gpuTextures)
                {
                    if (t) glDeleteTextures(1, &t);
                }
                for (const auto& primList : entry.meshPrims)
                {
                    for (const auto& g : primList)
                    {
                        if (g.vao) glDeleteVertexArrays(1, &g.vao);
                        if (g.vbo) glDeleteBuffers(1, &g.vbo);
                        if (g.ebo) glDeleteBuffers(1, &g.ebo);
                    }
                }
            }
            impl->glbCache.clear();

            glDeleteVertexArrays(1, &impl->debugLineVao);
            glDeleteBuffers(1, &impl->debugLineVbo);

            if (impl->window)
            {
                glfwDestroyWindow(impl->window);
                impl->window = nullptr;
            }
            glfwTerminate();
            impl->valid = false;
        }
    }

    bool Renderer::IsValid() const { return impl->valid; }
    bool Renderer::ShouldClose() const { return !impl->valid || glfwWindowShouldClose(impl->window); }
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

    void Renderer::ApplyVenuePreset(VenuePresetId presetId)
    {
        RenderProfile preset = CreateVenuePreset(presetId);
        // Preserve existing user material overrides when switching venue lighting presets
        preset.materialOverrides = impl->profileStore.globalProfile.materialOverrides;
        impl->profileStore.activePresetName = preset.profileName;
        ApplyRenderSettings(preset);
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
        if (!impl->valid) return;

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

        glClearColor(0.05f, 0.06f, 0.08f, 1.0f);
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
        const glm::mat4 model = GlbFieldModelMatrix(
            entry->scene.boundsMin, entry->scene.boundsMax, entry->scene.robustBounds,
            visualOffsetM, visualYawDeg);
        outPos = glm::vec3(model[3]);
        outRot = glm::normalize(glm::quat_cast(glm::mat3(model)));
        return true;
    }

    void Renderer::RenderSceneFrame(const RenderFrameSubmission& submission)
    {
        if (!impl->valid) return;
        SIM_PROFILE_SCOPE("Renderer::RenderSceneFrame");

        impl->frameStats = GpuFrameStats{};
        const RenderProfile& profile = impl->profileStore.globalProfile;
        impl->lightsDirty = true; // cheap (~24 lights), guarantees live UI slider edits apply immediately
        impl->EnsureLights();

        const RenderFidelityTier effectiveTier = (profile.diagnosticMode != DiagnosticChannelMode::None)
            ? RenderFidelityTier::DiagnosticClay
            : profile.fidelityTier;

        // Pre-resolve all GLBs in submission so shadow pass & main pass share cached entries
        std::vector<Impl::GlbCachedEntry*> opaqueGlbEntries(submission.opaqueGlbs.size(), nullptr);
        for (size_t i = 0; i < submission.opaqueGlbs.size(); ++i)
        {
            opaqueGlbEntries[i] = impl->LoadOrGetGlbModel(submission.opaqueGlbs[i].path, submission.opaqueGlbs[i].scopeKey);
        }
        std::vector<Impl::GlbCachedEntry*> transGlbEntries(submission.translucentGlbs.size(), nullptr);
        for (size_t i = 0; i < submission.translucentGlbs.size(); ++i)
        {
            transGlbEntries[i] = impl->LoadOrGetGlbModel(submission.translucentGlbs[i].path, submission.translucentGlbs[i].scopeKey);
        }

        if (effectiveTier == RenderFidelityTier::Ultra || effectiveTier == RenderFidelityTier::High)
        {
            impl->iblEnvironment.UpdateIfDirty(profile.ibl, impl->arenaLights, impl->shaders);
        }

        // 1. Shadow Pass(es)
        const auto tShadowStart = std::chrono::high_resolution_clock::now();
        {
            auto drawShadowGeometry = [&](const ShadowRenderPassInfo& info, GLuint prog)
            {
                if (!prog) return;
                glUseProgram(prog);
                glUniformMatrix4fv(glGetUniformLocation(prog, "uLightViewProj"), 1, GL_FALSE, glm::value_ptr(info.lightViewProj));
                glUniform3fv(glGetUniformLocation(prog, "uLightPos"), 1, glm::value_ptr(info.lightPos));
                glUniform1f(glGetUniformLocation(prog, "uLightFar"), info.lightFar);
                glUniform1i(glGetUniformLocation(prog, "uAlphaMode"), 0);
                glUniform1i(glGetUniformLocation(prog, "uHasBaseColorMap"), 0);
                glUniform1f(glGetUniformLocation(prog, "uBaseAlpha"), 1.0f);
                glDisable(GL_CULL_FACE);

                // Primitives
                for (const auto& pv : submission.opaquePrimitives)
                {
                    auto pit = impl->primitives.find(pv.shape);
                    if (pit == impl->primitives.end() || !pv.instances || pv.count == 0) continue;
                    std::vector<MeshInstanceGpu> gpuInst(pv.count);
                    for (size_t i = 0; i < pv.count; ++i)
                    {
                        gpuInst[i].model = pv.instances[i].model;
                        gpuInst[i].normalMatrix = pv.instances[i].normalMatrix;
                        gpuInst[i].colorTint = pv.instances[i].color;
                    }
                    impl->UploadInstancesToVbo(gpuInst.data(), gpuInst.size());
                    glBindVertexArray(pit->second.vao);
                    glDrawArraysInstanced(GL_TRIANGLES, 0, pit->second.vertexCount, static_cast<GLsizei>(gpuInst.size()));
                }

                // Opaque GLB batches
                for (size_t gi = 0; gi < submission.opaqueGlbs.size(); ++gi)
                {
                    auto* entry = opaqueGlbEntries[gi];
                    if (!entry) continue;
                    const auto& sub = submission.opaqueGlbs[gi];
                    const glm::mat4 rootModel = glm::translate(glm::mat4(1.0f), sub.position)
                        * glm::mat4_cast(sub.rotation)
                        * glm::scale(glm::mat4(1.0f), sub.scale);
                    const glm::mat3 rootNorm = glm::transpose(glm::inverse(glm::mat3(rootModel)));

                    for (auto& batch : entry->opaqueBatches)
                    {
                        const auto& g = entry->meshPrims[batch.meshIndex][batch.primitiveIndex];
                        if (g.indexCount == 0 || batch.localTransforms.empty()) continue;
                        const auto& rm = entry->resolvedMaterials[batch.resolvedMaterialIndex];
                        if (rm.alphaMode == GlbAlphaMode::Mask)
                        {
                            glUniform1i(glGetUniformLocation(prog, "uAlphaMode"), 1);
                            glUniform1f(glGetUniformLocation(prog, "uAlphaCutoff"), rm.alphaCutoff);
                            glUniform1f(glGetUniformLocation(prog, "uBaseAlpha"), rm.baseColorFactor.a);
                            GLuint tex = 0;
                            if (rm.baseColorTexture.textureIndex >= 0 && rm.baseColorTexture.textureIndex < static_cast<int>(entry->gpuTextures.size()))
                                tex = entry->gpuTextures[rm.baseColorTexture.textureIndex];
                            glActiveTexture(GL_TEXTURE0);
                            glBindTexture(GL_TEXTURE_2D, tex ? tex : impl->white1x1Tex);
                            glUniform1i(glGetUniformLocation(prog, "uBaseColorMap"), 0);
                            glUniform1i(glGetUniformLocation(prog, "uHasBaseColorMap"), tex ? 1 : 0);
                        }
                        else
                        {
                            glUniform1i(glGetUniformLocation(prog, "uAlphaMode"), 0);
                        }

                        const auto& insts = impl->EnsureBatchWorldInstances(batch, rootModel, rootNorm, sub.tint);
                        impl->UploadInstancesToVbo(insts.data(), insts.size());
                        glBindVertexArray(g.vao);
                        glDrawElementsInstanced(GL_TRIANGLES, g.indexCount, GL_UNSIGNED_INT, nullptr, static_cast<GLsizei>(insts.size()));
                    }
                }
                glBindVertexArray(0);
            };

            impl->shadowSystem.RenderShadows(
                profile.shadows,
                impl->cachedView,
                impl->camera.fovDegrees,
                impl->cachedAspect,
                impl->camera.nearPlane,
                impl->keyLightDir,
                impl->arenaLights,
                impl->shaders,
                drawShadowGeometry);
        }
        const auto tShadowEnd = std::chrono::high_resolution_clock::now();
        impl->frameStats.shadowMs = std::chrono::duration<double, std::milli>(tShadowEnd - tShadowStart).count();
        impl->frameStats.shadowPasses = impl->shadowSystem.GetLastPassCount();

        // 2. Main HDR Pass
        const auto tMainStart = std::chrono::high_resolution_clock::now();
        impl->EnsureHdrTargets(impl->fbWidth, impl->fbHeight);
        glBindFramebuffer(GL_FRAMEBUFFER, impl->hdrFbo);
        glViewport(0, 0, impl->hdrWidth, impl->hdrHeight);
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glClearColor(0.04f, 0.045f, 0.055f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        if (effectiveTier != RenderFidelityTier::LowLegacy && effectiveTier != RenderFidelityTier::DiagnosticClay)
        {
            impl->iblEnvironment.RenderSkybox(impl->cachedView, impl->cachedProj, profile.ibl, impl->shaders);
        }

        const PbrShaderKey shaderKey{
            effectiveTier,
            profile.shadows.projectionMode,
            profile.shadows.filterMode,
            true
        };
        const GLuint pbrProg = impl->shaders.GetPbrProgram(shaderKey);
        if (pbrProg)
        {
            if (profile.diagnosticMode == DiagnosticChannelMode::WireframeOverlay)
            {
                glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
            }

            glUseProgram(pbrProg);
            impl->UploadFrameUniforms(pbrProg, profile);
            impl->iblEnvironment.BindForPbrPass();
            impl->shadowSystem.BindForPbrPass(pbrProg, profile.shadows);

            // Opaque Primitives
            impl->BindDefaultPrimitiveMaterial(pbrProg);
            for (const auto& pv : submission.opaquePrimitives)
            {
                auto pit = impl->primitives.find(pv.shape);
                if (pit == impl->primitives.end() || !pv.instances || pv.count == 0) continue;
                std::vector<MeshInstanceGpu> gpuInst(pv.count);
                for (size_t i = 0; i < pv.count; ++i)
                {
                    gpuInst[i].model = pv.instances[i].model;
                    gpuInst[i].normalMatrix = pv.instances[i].normalMatrix;
                    gpuInst[i].colorTint = pv.instances[i].color;
                }
                impl->UploadInstancesToVbo(gpuInst.data(), gpuInst.size());
                glBindVertexArray(pit->second.vao);
                glDrawArraysInstanced(GL_TRIANGLES, 0, pit->second.vertexCount, static_cast<GLsizei>(gpuInst.size()));
                ++impl->frameStats.drawCalls;
                ++impl->frameStats.instancedBatches;
                impl->frameStats.trianglesSubmitted += static_cast<uint64_t>(pit->second.vertexCount / 3) * gpuInst.size();
            }

            // Opaque GLBs (GPU Instanced by unique mesh+primitive+material)
            for (size_t gi = 0; gi < submission.opaqueGlbs.size(); ++gi)
            {
                auto* entry = opaqueGlbEntries[gi];
                if (!entry) continue;
                const auto& sub = submission.opaqueGlbs[gi];
                const glm::mat4 rootModel = glm::translate(glm::mat4(1.0f), sub.position)
                    * glm::mat4_cast(sub.rotation)
                    * glm::scale(glm::mat4(1.0f), sub.scale);
                const glm::mat3 rootNorm = glm::transpose(glm::inverse(glm::mat3(rootModel)));

                for (auto& batch : entry->opaqueBatches)
                {
                    const auto& g = entry->meshPrims[batch.meshIndex][batch.primitiveIndex];
                    if (g.indexCount == 0 || batch.localTransforms.empty()) continue;

                    const auto& rm = entry->resolvedMaterials[batch.resolvedMaterialIndex];
                    impl->BindMaterialUniforms(pbrProg, rm, entry->gpuTextures);
                    const auto& insts = impl->EnsureBatchWorldInstances(batch, rootModel, rootNorm, sub.tint);
                    impl->UploadInstancesToVbo(insts.data(), insts.size());

                    glBindVertexArray(g.vao);
                    glDrawElementsInstanced(GL_TRIANGLES, g.indexCount, GL_UNSIGNED_INT, nullptr, static_cast<GLsizei>(insts.size()));
                    ++impl->frameStats.drawCalls;
                    ++impl->frameStats.instancedBatches;
                    impl->frameStats.trianglesSubmitted += static_cast<uint64_t>(g.indexCount / 3) * insts.size();
                }
            }

            // Translucent Pass (depthMask = false, back-to-front sorted)
            glDepthMask(GL_FALSE);

            impl->BindDefaultPrimitiveMaterial(pbrProg);
            for (const auto& pv : submission.translucentPrimitives)
            {
                auto pit = impl->primitives.find(pv.shape);
                if (pit == impl->primitives.end() || !pv.instances || pv.count == 0) continue;
                std::vector<MeshInstanceGpu> gpuInst(pv.count);
                for (size_t i = 0; i < pv.count; ++i)
                {
                    gpuInst[i].model = pv.instances[i].model;
                    gpuInst[i].normalMatrix = pv.instances[i].normalMatrix;
                    gpuInst[i].colorTint = pv.instances[i].color;
                }
                impl->UploadInstancesToVbo(gpuInst.data(), gpuInst.size());
                glBindVertexArray(pit->second.vao);
                glDrawArraysInstanced(GL_TRIANGLES, 0, pit->second.vertexCount, static_cast<GLsizei>(gpuInst.size()));
                ++impl->frameStats.drawCalls;
                ++impl->frameStats.instancedBatches;
                impl->frameStats.trianglesSubmitted += static_cast<uint64_t>(pit->second.vertexCount / 3) * gpuInst.size();
            }

            struct TransBatchRef
            {
                Impl::GlbCachedEntry* entry = nullptr;
                Impl::GlbBatch* batch = nullptr;
                glm::mat4 rootModel{ 1.0f };
                glm::mat3 rootNorm{ 1.0f };
                glm::vec4 tint{ 1.0f };
                float distSq = 0.0f;
            };
            std::vector<TransBatchRef> sortedTrans;
            auto collectTrans = [&](Impl::GlbCachedEntry* entry, const GlbSubmission& sub)
            {
                if (!entry) return;
                const glm::mat4 rootModel = glm::translate(glm::mat4(1.0f), sub.position)
                    * glm::mat4_cast(sub.rotation)
                    * glm::scale(glm::mat4(1.0f), sub.scale);
                const glm::mat3 rootNorm = glm::transpose(glm::inverse(glm::mat3(rootModel)));
                for (auto& batch : entry->translucentBatches)
                {
                    const glm::vec3 worldCtr = glm::vec3(rootModel * glm::vec4(batch.localCenter, 1.0f));
                    const glm::vec3 diff = worldCtr - impl->camera.position;
                    sortedTrans.push_back({ entry, &batch, rootModel, rootNorm, sub.tint, glm::dot(diff, diff) });
                }
            };
            for (size_t gi = 0; gi < submission.opaqueGlbs.size(); ++gi)
                collectTrans(opaqueGlbEntries[gi], submission.opaqueGlbs[gi]);
            for (size_t gi = 0; gi < submission.translucentGlbs.size(); ++gi)
            {
                auto* entry = transGlbEntries[gi];
                if (!entry) continue;
                const auto& sub = submission.translucentGlbs[gi];
                const glm::mat4 rootModel = glm::translate(glm::mat4(1.0f), sub.position)
                    * glm::mat4_cast(sub.rotation)
                    * glm::scale(glm::mat4(1.0f), sub.scale);
                const glm::mat3 rootNorm = glm::transpose(glm::inverse(glm::mat3(rootModel)));
                for (auto& batch : entry->opaqueBatches)
                {
                    const glm::vec3 worldCtr = glm::vec3(rootModel * glm::vec4(batch.localCenter, 1.0f));
                    const glm::vec3 diff = worldCtr - impl->camera.position;
                    sortedTrans.push_back({ entry, &batch, rootModel, rootNorm, sub.tint, glm::dot(diff, diff) });
                }
                collectTrans(entry, sub);
            }

            std::sort(sortedTrans.begin(), sortedTrans.end(), [](const TransBatchRef& a, const TransBatchRef& b)
            {
                return a.distSq > b.distSq;
            });

            for (const auto& tb : sortedTrans)
            {
                const auto& g = tb.entry->meshPrims[tb.batch->meshIndex][tb.batch->primitiveIndex];
                if (g.indexCount == 0 || tb.batch->localTransforms.empty()) continue;
                const auto& rm = tb.entry->resolvedMaterials[tb.batch->resolvedMaterialIndex];
                impl->BindMaterialUniforms(pbrProg, rm, tb.entry->gpuTextures);
                const auto& insts = impl->EnsureBatchWorldInstances(*tb.batch, tb.rootModel, tb.rootNorm, tb.tint);
                impl->UploadInstancesToVbo(insts.data(), insts.size());
                glBindVertexArray(g.vao);
                glDrawElementsInstanced(GL_TRIANGLES, g.indexCount, GL_UNSIGNED_INT, nullptr, static_cast<GLsizei>(insts.size()));
                ++impl->frameStats.drawCalls;
                ++impl->frameStats.instancedBatches;
                impl->frameStats.trianglesSubmitted += static_cast<uint64_t>(g.indexCount / 3) * insts.size();
            }

            glDepthMask(GL_TRUE);
            glDisable(GL_CULL_FACE);
            glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
            glBindVertexArray(0);
        }
        const auto tMainEnd = std::chrono::high_resolution_clock::now();
        impl->frameStats.mainPassMs = std::chrono::duration<double, std::milli>(tMainEnd - tMainStart).count();

        // 3. HDR Post-Processing (Optional Bloom + Tone Mapping + Gamma) -> Default FBO 0
        const auto tPostStart = std::chrono::high_resolution_clock::now();
        const bool doBloom = profile.postProcess.bloomEnabled
            && effectiveTier != RenderFidelityTier::LowLegacy
            && effectiveTier != RenderFidelityTier::DiagnosticClay;

        if (doBloom)
        {
            glBindFramebuffer(GL_FRAMEBUFFER, impl->bloomFbo);
            glViewport(0, 0, impl->bloomWidth, impl->bloomHeight);
            glDisable(GL_DEPTH_TEST);
            glDisable(GL_BLEND);

            const GLuint extractProg = impl->shaders.GetBloomExtractProgram();
            glUseProgram(extractProg);
            glUniform1i(glGetUniformLocation(extractProg, "uHdrColor"), 0);
            glUniform1f(glGetUniformLocation(extractProg, "uThreshold"), profile.postProcess.bloomThreshold);
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, impl->hdrColorTex);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, impl->bloomTex[0], 0);
            glBindVertexArray(impl->postQuadVao);
            glDrawArrays(GL_TRIANGLES, 0, 3);

            const GLuint blurProg = impl->shaders.GetBloomBlurProgram();
            glUseProgram(blurProg);
            glUniform1i(glGetUniformLocation(blurProg, "uSource"), 0);
            for (int iter = 0; iter < 4; ++iter)
            {
                const int srcIdx = (iter % 2 == 0) ? 0 : 1;
                const int dstIdx = 1 - srcIdx;
                const glm::vec2 off = (iter % 2 == 0)
                    ? glm::vec2(1.0f / impl->bloomWidth, 0.0f)
                    : glm::vec2(0.0f, 1.0f / impl->bloomHeight);
                glUniform2fv(glGetUniformLocation(blurProg, "uTexelOffset"), 1, glm::value_ptr(off));
                glBindTexture(GL_TEXTURE_2D, impl->bloomTex[srcIdx]);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, impl->bloomTex[dstIdx], 0);
                glDrawArrays(GL_TRIANGLES, 0, 3);
            }
        }

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, impl->fbWidth, impl->fbHeight);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_BLEND);

        const GLuint postProg = impl->shaders.GetPostCompositeProgram();
        glUseProgram(postProg);
        glUniform1i(glGetUniformLocation(postProg, "uHdrColor"), 0);
        glUniform1i(glGetUniformLocation(postProg, "uBloomColor"), 1);
        const int toneMode = (effectiveTier == RenderFidelityTier::DiagnosticClay)
            ? static_cast<int>(ToneMapMode::LinearOff)
            : static_cast<int>(profile.postProcess.toneMapMode);
        glUniform1i(glGetUniformLocation(postProg, "uToneMapMode"), toneMode);
        glUniform1f(glGetUniformLocation(postProg, "uExposure"), profile.postProcess.exposureEv);
        glUniform1f(glGetUniformLocation(postProg, "uBloomIntensity"), doBloom ? profile.postProcess.bloomIntensity : 0.0f);
        glUniform1f(glGetUniformLocation(postProg, "uGamma"),
            (effectiveTier == RenderFidelityTier::DiagnosticClay || effectiveTier == RenderFidelityTier::LowLegacy)
            ? 1.0f : profile.postProcess.gamma);

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, impl->hdrColorTex);
        glActiveTexture(GL_TEXTURE1);
        glBindTexture(GL_TEXTURE_2D, doBloom ? impl->bloomTex[0] : impl->black1x1Tex);

        glBindVertexArray(impl->postQuadVao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);

        // Blit HDR scene depth buffer to Default FBO 0 so subsequent DebugDraw / net strands depth-test cleanly
        glBindFramebuffer(GL_READ_FRAMEBUFFER, impl->hdrFbo);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
        glBlitFramebuffer(0, 0, impl->hdrWidth, impl->hdrHeight, 0, 0, impl->fbWidth, impl->fbHeight, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);

        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

        const auto tPostEnd = std::chrono::high_resolution_clock::now();
        impl->frameStats.postMs = std::chrono::duration<double, std::milli>(tPostEnd - tPostStart).count();
        impl->frameStats.cachedPbrShaders = impl->shaders.CachedPbrProgramCount();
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

        glUseProgram(prog);
        impl->UploadFrameUniforms(prog, profile);
        impl->BindDefaultPrimitiveMaterial(prog);

        std::vector<MeshInstanceGpu> gpuInst(count);
        for (size_t i = 0; i < count; ++i)
        {
            gpuInst[i].model = instances[i].model;
            gpuInst[i].normalMatrix = instances[i].normalMatrix;
            gpuInst[i].colorTint = instances[i].color;
        }
        impl->UploadInstancesToVbo(gpuInst.data(), gpuInst.size());
        if (!depthWrite) glDepthMask(GL_FALSE);
        glBindVertexArray(it->second.vao);
        glDrawArraysInstanced(GL_TRIANGLES, 0, it->second.vertexCount, static_cast<GLsizei>(count));
        if (!depthWrite) glDepthMask(GL_TRUE);
        glBindVertexArray(0);
    }

    void Renderer::DrawTriangles(const std::vector<glm::vec3>& positions, const glm::vec3& color)
    {
        if (!impl->valid || positions.size() < 3) return;
        const GLuint lineProg = impl->shaders.GetDebugLineProgram();
        if (!lineProg) return;

        std::vector<DebugLineVertex> verts;
        verts.reserve(positions.size());
        for (const auto& p : positions) verts.push_back({ p, color });

        glUseProgram(lineProg);
        glUniformMatrix4fv(glGetUniformLocation(lineProg, "uView"), 1, GL_FALSE, glm::value_ptr(impl->cachedView));
        glUniformMatrix4fv(glGetUniformLocation(lineProg, "uProjection"), 1, GL_FALSE, glm::value_ptr(impl->cachedProj));

        glBindVertexArray(impl->debugLineVao);
        glBindBuffer(GL_ARRAY_BUFFER, impl->debugLineVbo);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(verts.size() * sizeof(DebugLineVertex)), verts.data(), GL_DYNAMIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex), reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));
        glDisable(GL_CULL_FACE);
        glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(verts.size()));
        glBindVertexArray(0);
    }

    void Renderer::FlushDebugDraw()
    {
        if (!impl->valid) return;
        const GLuint lineProg = impl->shaders.GetDebugLineProgram();
        if (!lineProg) return;

        DebugDrawData debugData = DebugDraw::TakeLines();
        if (debugData.depthTestedLines.empty() && debugData.alwaysOnTopLines.empty()) return;

        glUseProgram(lineProg);
        glUniformMatrix4fv(glGetUniformLocation(lineProg, "uView"), 1, GL_FALSE, glm::value_ptr(impl->cachedView));
        glUniformMatrix4fv(glGetUniformLocation(lineProg, "uProjection"), 1, GL_FALSE, glm::value_ptr(impl->cachedProj));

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
        if (!impl->valid) return;
        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(impl->window);
    }
} // namespace FRCBananaSim::Renderer
