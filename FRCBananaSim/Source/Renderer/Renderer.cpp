/**
 * @file Renderer.cpp
 * @brief Implementation of OpenGL 3.3 Core rendering backend and primitive buffers.
 */

#include "Renderer/Renderer.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/GlbMeshLoader.h"
#include "Core/ECS/Components/TransformComponent.h"
#include "Telemetry/TelemeteryViewer/TelemetryMacros.h"
#include "Utils/DebugDraw.h"
#include "Utils/Log.h"

 // GLAD must be included before GLFW to prevent header redefinition conflicts
#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <imgui/imgui.h>
#include <imgui/imgui_internal.h>
#include <imgui/backend/imgui_impl_glfw.h>
#include <imgui/backend/imgui_impl_opengl3.h>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <cmath>
#include <cstddef>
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

        const char* kMeshVertexSrc = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;

uniform mat4 uModel;
uniform mat3 uNormalMat;
uniform mat4 uViewProj;

out vec3 vNormal;

void main()
{
    vec4 worldPos = uModel * vec4(aPos, 1.0);
    vNormal = uNormalMat * aNormal;
    gl_Position = uViewProj * worldPos;
}
)";

        const char* kMeshFragmentSrc = R"(
#version 330 core
in vec3 vNormal;

uniform vec4 uColor;
uniform vec3 uLightDir;

out vec4 FragColor;

void main()
{
    vec3 normal = normalize(vNormal);
    float diff = max(dot(normal, -uLightDir), 0.0);
    vec3 ambient = 0.3 * uColor.rgb;
    vec3 diffuse = 0.7 * diff * uColor.rgb;
    FragColor = vec4(ambient + diffuse, uColor.a);
}
)";

        const char* kInstancedVertexSrc = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in mat4 iModel;
layout (location = 6) in mat3 iNormalMat;
layout (location = 9) in vec4 iColor;

uniform mat4 uViewProj;

out vec3 vNormal;
out vec4 vColor;

void main()
{
    vec4 worldPos = iModel * vec4(aPos, 1.0);
    vNormal = iNormalMat * aNormal;
    vColor = iColor;
    gl_Position = uViewProj * worldPos;
}
)";

        const char* kInstancedFragmentSrc = R"(
#version 330 core
in vec3 vNormal;
in vec4 vColor;

uniform vec3 uLightDir;

out vec4 FragColor;

void main()
{
    vec3 normal = normalize(vNormal);
    float diff = max(dot(normal, -uLightDir), 0.0);
    vec3 ambient = 0.3 * vColor.rgb;
    vec3 diffuse = 0.7 * diff * vColor.rgb;
    FragColor = vec4(ambient + diffuse, vColor.a);
}
)";

        const char* kDebugLineVertexSrc = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;

uniform mat4 uView;
uniform mat4 uProjection;

out vec3 vColor;

void main()
{
    vColor = aColor;
    gl_Position = uProjection * uView * vec4(aPos, 1.0);
}
)";

        const char* kDebugLineFragmentSrc = R"(
#version 330 core
in vec3 vColor;
out vec4 FragColor;

void main()
{
    FragColor = vec4(vColor, 1.0);
}
)";

        struct MeshVertex
        {
            glm::vec3 position;
            glm::vec3 normal;
        };

        struct ColoredMeshVertex
        {
            glm::vec3 position;
            glm::vec3 normal;
            glm::vec4 color;
        };

        const char* kGlbBatchVertexSrc = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec4 aColor;

uniform mat4 uModel;
uniform mat3 uNormalMat;
uniform mat4 uViewProj;

out vec3 vNormal;
out vec4 vColor;

void main()
{
    vec4 worldPos = uModel * vec4(aPos, 1.0);
    vNormal = uNormalMat * aNormal;
    vColor = aColor;
    gl_Position = uViewProj * worldPos;
}
)";

        std::vector<MeshVertex> GenerateCube()
        {
            std::vector<MeshVertex> v;
            auto face = [&](glm::vec3 n, glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d)
                {
                    v.push_back({ a, n }); v.push_back({ b, n }); v.push_back({ c, n });
                    v.push_back({ a, n }); v.push_back({ c, n }); v.push_back({ d, n });
                };
            face({ 0,0,1 }, { -0.5f,-0.5f,0.5f }, { 0.5f,-0.5f,0.5f }, { 0.5f,0.5f,0.5f }, { -0.5f,0.5f,0.5f });
            face({ 0,0,-1 }, { 0.5f,-0.5f,-0.5f }, { -0.5f,-0.5f,-0.5f }, { -0.5f,0.5f,-0.5f }, { 0.5f,0.5f,-0.5f });
            face({ 1,0,0 }, { 0.5f,-0.5f,0.5f }, { 0.5f,-0.5f,-0.5f }, { 0.5f,0.5f,-0.5f }, { 0.5f,0.5f,0.5f });
            face({ -1,0,0 }, { -0.5f,-0.5f,-0.5f }, { -0.5f,-0.5f,0.5f }, { -0.5f,0.5f,0.5f }, { -0.5f,0.5f,-0.5f });
            face({ 0,1,0 }, { -0.5f,0.5f,0.5f }, { 0.5f,0.5f,0.5f }, { 0.5f,0.5f,-0.5f }, { -0.5f,0.5f,-0.5f });
            face({ 0,-1,0 }, { -0.5f,-0.5f,-0.5f }, { 0.5f,-0.5f,-0.5f }, { 0.5f,-0.5f,0.5f }, { -0.5f,-0.5f,0.5f });
            return v;
        }

        std::vector<MeshVertex> GeneratePlane()
        {
            std::vector<MeshVertex> v;
            glm::vec3 n(0.0f, 1.0f, 0.0f);
            v.push_back({ {-0.5f, 0.0f, -0.5f}, n });
            v.push_back({ { 0.5f, 0.0f,  0.5f}, n });
            v.push_back({ { 0.5f, 0.0f, -0.5f}, n });
            v.push_back({ {-0.5f, 0.0f, -0.5f}, n });
            v.push_back({ {-0.5f, 0.0f,  0.5f}, n });
            v.push_back({ { 0.5f, 0.0f,  0.5f}, n });
            return v;
        }

        std::vector<MeshVertex> GenerateSphere(int rings = 10, int segments = 16)
        {
            std::vector<MeshVertex> v;
            const float radius = 0.5f;

            for (int i = 0; i < rings; ++i)
            {
                float lat0 = kPi * (-0.5f + static_cast<float>(i) / rings);
                float lat1 = kPi * (-0.5f + static_cast<float>(i + 1) / rings);
                float y0 = std::sin(lat0), r0 = std::cos(lat0);
                float y1 = std::sin(lat1), r1 = std::cos(lat1);

                for (int j = 0; j < segments; ++j)
                {
                    float lon0 = 2.0f * kPi * static_cast<float>(j) / segments;
                    float lon1 = 2.0f * kPi * static_cast<float>(j + 1) / segments;

                    glm::vec3 p00(r0 * std::cos(lon0), y0, r0 * std::sin(lon0));
                    glm::vec3 p01(r0 * std::cos(lon1), y0, r0 * std::sin(lon1));
                    glm::vec3 p10(r1 * std::cos(lon0), y1, r1 * std::sin(lon0));
                    glm::vec3 p11(r1 * std::cos(lon1), y1, r1 * std::sin(lon1));

                    v.push_back({ p00 * radius, glm::normalize(p00) });
                    v.push_back({ p10 * radius, glm::normalize(p10) });
                    v.push_back({ p11 * radius, glm::normalize(p11) });

                    v.push_back({ p00 * radius, glm::normalize(p00) });
                    v.push_back({ p11 * radius, glm::normalize(p11) });
                    v.push_back({ p01 * radius, glm::normalize(p01) });
                }
            }
            return v;
        }

        std::vector<MeshVertex> GenerateCylinderY(int segments = 16)
        {
            std::vector<MeshVertex> v;
            const float radius = 0.5f;
            const float halfHeight = 0.5f;

            for (int j = 0; j < segments; ++j)
            {
                float theta0 = 2.0f * kPi * static_cast<float>(j) / segments;
                float theta1 = 2.0f * kPi * static_cast<float>(j + 1) / segments;

                float c0 = std::cos(theta0), s0 = std::sin(theta0);
                float c1 = std::cos(theta1), s1 = std::sin(theta1);

                glm::vec3 n0(c0, 0.0f, s0);
                glm::vec3 n1(c1, 0.0f, s1);

                glm::vec3 p00(c0 * radius, -halfHeight, s0 * radius);
                glm::vec3 p01(c0 * radius, halfHeight, s0 * radius);
                glm::vec3 p10(c1 * radius, -halfHeight, s1 * radius);
                glm::vec3 p11(c1 * radius, halfHeight, s1 * radius);

                // Cylinder wall
                v.push_back({ p00, n0 });
                v.push_back({ p10, n1 });
                v.push_back({ p11, n1 });

                v.push_back({ p00, n0 });
                v.push_back({ p11, n1 });
                v.push_back({ p01, n0 });

                // Top cap (+Y)
                v.push_back({ { 0.0f, halfHeight, 0.0f }, { 0.0f, 1.0f, 0.0f } });
                v.push_back({ p01, { 0.0f, 1.0f, 0.0f } });
                v.push_back({ p11, { 0.0f, 1.0f, 0.0f } });

                // Bottom cap (-Y)
                v.push_back({ { 0.0f, -halfHeight, 0.0f }, { 0.0f, -1.0f, 0.0f } });
                v.push_back({ p10, { 0.0f, -1.0f, 0.0f } });
                v.push_back({ p00, { 0.0f, -1.0f, 0.0f } });
            }
            return v;
        }

        std::vector<MeshVertex> GenerateCylinderX(int segments = 16)
        {
            std::vector<MeshVertex> v;
            const float radius = 0.5f;
            const float halfWidth = 0.5f;

            for (int j = 0; j < segments; ++j)
            {
                float theta0 = 2.0f * kPi * static_cast<float>(j) / segments;
                float theta1 = 2.0f * kPi * static_cast<float>(j + 1) / segments;

                float c0 = std::cos(theta0), s0 = std::sin(theta0);
                float c1 = std::cos(theta1), s1 = std::sin(theta1);

                glm::vec3 n0(0.0f, c0, s0);
                glm::vec3 n1(0.0f, c1, s1);

                glm::vec3 p00(-halfWidth, c0 * radius, s0 * radius);
                glm::vec3 p01(halfWidth, c0 * radius, s0 * radius);
                glm::vec3 p10(-halfWidth, c1 * radius, s1 * radius);
                glm::vec3 p11(halfWidth, c1 * radius, s1 * radius);

                // Cylinder tread wall
                v.push_back({ p00, n0 });
                v.push_back({ p10, n1 });
                v.push_back({ p11, n1 });

                v.push_back({ p00, n0 });
                v.push_back({ p11, n1 });
                v.push_back({ p01, n0 });

                // Right cap (+X)
                v.push_back({ { halfWidth, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f } });
                v.push_back({ p01, { 1.0f, 0.0f, 0.0f } });
                v.push_back({ p11, { 1.0f, 0.0f, 0.0f } });

                // Left cap (-X)
                v.push_back({ { -halfWidth, 0.0f, 0.0f }, { -1.0f, 0.0f, 0.0f } });
                v.push_back({ p10, { -1.0f, 0.0f, 0.0f } });
                v.push_back({ p00, { -1.0f, 0.0f, 0.0f } });
            }
            return v;
        }

        GLuint CompileShader(GLenum type, const char* src, const char* label)
        {
            GLuint shader = glCreateShader(type);
            glShaderSource(shader, 1, &src, nullptr);
            glCompileShader(shader);
            GLint success = 0;
            glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
            if (!success)
            {
                char log[1024];
                glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
                SIM_LOG_ERROR("Shader compile error (" << label << "): " << log);
            }
            return shader;
        }

        GLuint LinkProgram(GLuint vs, GLuint fs, const char* label)
        {
            GLuint program = glCreateProgram();
            glAttachShader(program, vs);
            glAttachShader(program, fs);
            glLinkProgram(program);
            GLint success = 0;
            glGetProgramiv(program, GL_LINK_STATUS, &success);
            if (!success)
            {
                char log[1024];
                glGetProgramInfoLog(program, sizeof(log), nullptr, log);
                SIM_LOG_ERROR("Shader link error (" << label << "): " << log);
            }
            return program;
        }

        struct PrimitiveMesh
        {
            GLuint vao = 0;
            GLuint vbo = 0;
            GLsizei vertexCount = 0;
        };

        PrimitiveMesh UploadMesh(const std::vector<MeshVertex>& vertices, GLuint instanceVbo)
        {
            PrimitiveMesh mesh;
            mesh.vertexCount = static_cast<GLsizei>(vertices.size());
            glGenVertexArrays(1, &mesh.vao);
            glBindVertexArray(mesh.vao);
            glGenBuffers(1, &mesh.vbo);
            glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
            glBufferData(GL_ARRAY_BUFFER,
                static_cast<GLsizeiptr>(vertices.size() * sizeof(MeshVertex)),
                vertices.data(), GL_STATIC_DRAW);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex),
                reinterpret_cast<void*>(offsetof(MeshVertex, position)));
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex),
                reinterpret_cast<void*>(offsetof(MeshVertex, normal)));
            glEnableVertexAttribArray(1);

            if (instanceVbo != 0)
            {
                glBindBuffer(GL_ARRAY_BUFFER, instanceVbo);
                for (GLuint col = 0; col < 4; ++col)
                {
                    const GLuint loc = 2 + col;
                    glEnableVertexAttribArray(loc);
                    glVertexAttribPointer(loc, 4, GL_FLOAT, GL_FALSE, sizeof(PrimitiveInstance),
                        reinterpret_cast<void*>(offsetof(PrimitiveInstance, model) + col * sizeof(glm::vec4)));
                    glVertexAttribDivisor(loc, 1);
                }
                for (GLuint col = 0; col < 3; ++col)
                {
                    const GLuint loc = 6 + col;
                    glEnableVertexAttribArray(loc);
                    glVertexAttribPointer(loc, 3, GL_FLOAT, GL_FALSE, sizeof(PrimitiveInstance),
                        reinterpret_cast<void*>(offsetof(PrimitiveInstance, normalMatrix) + col * sizeof(glm::vec3)));
                    glVertexAttribDivisor(loc, 1);
                }
                glEnableVertexAttribArray(9);
                glVertexAttribPointer(9, 4, GL_FLOAT, GL_FALSE, sizeof(PrimitiveInstance),
                    reinterpret_cast<void*>(offsetof(PrimitiveInstance, color)));
                glVertexAttribDivisor(9, 1);
            }

            glBindVertexArray(0);
            return mesh;
        }

        void FramebufferSizeCallback(GLFWwindow*, int width, int height)
        {
            glViewport(0, 0, width, height);
        }
    } // namespace

    struct Renderer::Impl
    {
        GLFWwindow* window = nullptr;
        bool valid = false;

        GLuint meshProgram = 0;
        GLuint instancedProgram = 0;
        GLuint glbBatchProgram = 0;
        GLuint debugLineProgram = 0;
        GLint meshLocModel = -1;
        GLint meshLocNormalMat = -1;
        GLint meshLocViewProj = -1;
        GLint meshLocColor = -1;
        GLint meshLocLightDir = -1;
        GLint instLocViewProj = -1;
        GLint instLocLightDir = -1;
        GLint glbLocModel = -1;
        GLint glbLocNormalMat = -1;
        GLint glbLocViewProj = -1;
        GLint glbLocLightDir = -1;
        GLint lineLocView = -1;
        GLint lineLocProjection = -1;

        glm::mat4 cachedView{ 1.0f };
        glm::mat4 cachedProj{ 1.0f };
        glm::mat4 cachedViewProj{ 1.0f };
        glm::vec3 cachedLightDir = glm::normalize(glm::vec3(-0.4f, -1.0f, -0.3f));
        bool meshFrameUniformsSet = false;
        bool instancedFrameUniformsSet = false;
        bool glbBatchFrameUniformsSet = false;

        GLuint instanceVbo = 0;
        size_t instanceVboCapacityBytes = 0;
        std::unordered_map<PrimitiveShape, PrimitiveMesh> primitives;
        struct GlbGpu { GLuint vao=0,vbo=0,ebo=0; GLsizei indexCount=0; glm::vec4 color{1,1,1,1}; };
        struct GlbCachedEntry {
            GlbGpu opaqueCombined;
            std::vector<GlbGpu> subs;
            glm::vec3 boundsMin{0.0f}, boundsMax{0.0f};
            GlbRobustBounds robustBounds;
        };
        std::unordered_map<std::string, GlbCachedEntry> glbCache;
        const GlbCachedEntry* LoadOrGetGlbModel(const std::string& path) {
            auto it=glbCache.find(path); if(it!=glbCache.end()) return &it->second;
            LoadedGlbModel model; if(!LoadGlbForRender(path,model)) return nullptr;
            GlbCachedEntry entry;
            entry.boundsMin = model.boundsMin;
            entry.boundsMax = model.boundsMax;
            // Robust bounds MUST come from the full (non-decimated)
            // load: FieldBuilder tunes visualOffsetM against robust
            // bounds sampled from LoadGlbModel, and decimation
            // changes triangle areas enough that the dense-cluster
            // bounds land meters away, shifting the visual off the
            // colliders/pieces in Main.
            {
                LoadedGlbModel full;
                if (LoadGlbModel(path, full) && !full.Empty()) {
                    entry.boundsMin = full.boundsMin;
                    entry.boundsMax = full.boundsMax;
                    entry.robustBounds = ComputeRobustGlbBounds(full);
                } else {
                    entry.robustBounds = ComputeRobustGlbBounds(model);
                }
            }

            size_t opaqueVerts = 0, opaqueIndices = 0;
            for (const auto& sub : model.subMeshes) {
                if (sub.baseColor.a >= 0.999f) {
                    opaqueVerts += sub.positions.size();
                    opaqueIndices += sub.indices.size();
                }
            }
            if (opaqueIndices > 0) {
                std::vector<ColoredMeshVertex> vtx;
                std::vector<uint32_t> idx;
                vtx.reserve(opaqueVerts);
                idx.reserve(opaqueIndices);
                for (const auto& sub : model.subMeshes) {
                    if (sub.baseColor.a < 0.999f) continue;
                    const uint32_t base = static_cast<uint32_t>(vtx.size());
                    for (size_t i = 0; i < sub.positions.size(); ++i)
                        vtx.push_back({ sub.positions[i], sub.normals[i], sub.baseColor });
                    for (uint32_t k : sub.indices)
                        idx.push_back(base + k);
                }
                GlbGpu& g = entry.opaqueCombined;
                g.indexCount = static_cast<GLsizei>(idx.size());
                glGenVertexArrays(1, &g.vao); glBindVertexArray(g.vao);
                glGenBuffers(1, &g.vbo); glBindBuffer(GL_ARRAY_BUFFER, g.vbo);
                glBufferData(GL_ARRAY_BUFFER, vtx.size() * sizeof(ColoredMeshVertex), vtx.data(), GL_STATIC_DRAW);
                glGenBuffers(1, &g.ebo); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, g.ebo);
                glBufferData(GL_ELEMENT_ARRAY_BUFFER, idx.size() * sizeof(uint32_t), idx.data(), GL_STATIC_DRAW);
                glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(ColoredMeshVertex), reinterpret_cast<void*>(offsetof(ColoredMeshVertex, position)));
                glEnableVertexAttribArray(0);
                glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(ColoredMeshVertex), reinterpret_cast<void*>(offsetof(ColoredMeshVertex, normal)));
                glEnableVertexAttribArray(1);
                glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(ColoredMeshVertex), reinterpret_cast<void*>(offsetof(ColoredMeshVertex, color)));
                glEnableVertexAttribArray(2);
                glBindVertexArray(0);
            }

            for(auto& sub: model.subMeshes){
                std::vector<MeshVertex> vtx(sub.positions.size());
                for(size_t i=0;i<sub.positions.size();++i) vtx[i]={sub.positions[i],sub.normals[i]};
                GlbGpu g; g.color=sub.baseColor; g.indexCount=(GLsizei)sub.indices.size();
                glGenVertexArrays(1,&g.vao); glBindVertexArray(g.vao);
                glGenBuffers(1,&g.vbo); glBindBuffer(GL_ARRAY_BUFFER,g.vbo);
                glBufferData(GL_ARRAY_BUFFER,vtx.size()*sizeof(MeshVertex),vtx.data(),GL_STATIC_DRAW);
                glGenBuffers(1,&g.ebo); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,g.ebo);
                glBufferData(GL_ELEMENT_ARRAY_BUFFER,sub.indices.size()*sizeof(uint32_t),sub.indices.data(),GL_STATIC_DRAW);
                glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(MeshVertex),(void*)offsetof(MeshVertex,position));
                glEnableVertexAttribArray(0);
                glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(MeshVertex),(void*)offsetof(MeshVertex,normal));
                glEnableVertexAttribArray(1); glBindVertexArray(0); entry.subs.push_back(g);
            }
            return &glbCache.emplace(path,std::move(entry)).first->second;
        }

        GLuint debugLineVao = 0;
        GLuint debugLineVbo = 0;

        Camera camera;
        Input input;
        double lastFrameTime = 0.0;
    };

    Renderer::Renderer(int width, int height, const char* title)
        : impl(std::make_unique<Impl>())
    {
        if (!glfwInit())
        {
            SIM_LOG_FATAL("glfwInit() failed");
            return;
        }

        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);

        impl->window = glfwCreateWindow(width, height, title, nullptr, nullptr);
        if (!impl->window)
        {
            SIM_LOG_FATAL("glfwCreateWindow() failed - check driver/GL 3.3 core support");
            glfwTerminate();
            return;
        }

        glfwMakeContextCurrent(impl->window);
        glfwSwapInterval(0); // Disable VSync by default so software frame limiter has full control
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

        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glViewport(0, 0, width, height);

        GLuint meshVS = CompileShader(GL_VERTEX_SHADER, kMeshVertexSrc, "mesh vertex");
        GLuint meshFS = CompileShader(GL_FRAGMENT_SHADER, kMeshFragmentSrc, "mesh fragment");
        impl->meshProgram = LinkProgram(meshVS, meshFS, "mesh");
        glDeleteShader(meshVS);
        glDeleteShader(meshFS);

        GLuint instVS = CompileShader(GL_VERTEX_SHADER, kInstancedVertexSrc, "instanced mesh vertex");
        GLuint instFS = CompileShader(GL_FRAGMENT_SHADER, kInstancedFragmentSrc, "instanced mesh fragment");
        impl->instancedProgram = LinkProgram(instVS, instFS, "instanced mesh");
        glDeleteShader(instVS);

        GLuint glbVS = CompileShader(GL_VERTEX_SHADER, kGlbBatchVertexSrc, "glb batch vertex");
        impl->glbBatchProgram = LinkProgram(glbVS, instFS, "glb batch");
        glDeleteShader(glbVS);
        glDeleteShader(instFS);

        GLuint lineVS = CompileShader(GL_VERTEX_SHADER, kDebugLineVertexSrc, "debug line vertex");
        GLuint lineFS = CompileShader(GL_FRAGMENT_SHADER, kDebugLineFragmentSrc, "debug line fragment");
        impl->debugLineProgram = LinkProgram(lineVS, lineFS, "debug line");
        glDeleteShader(lineVS);
        glDeleteShader(lineFS);

        impl->meshLocModel = glGetUniformLocation(impl->meshProgram, "uModel");
        impl->meshLocNormalMat = glGetUniformLocation(impl->meshProgram, "uNormalMat");
        impl->meshLocViewProj = glGetUniformLocation(impl->meshProgram, "uViewProj");
        impl->meshLocColor = glGetUniformLocation(impl->meshProgram, "uColor");
        impl->meshLocLightDir = glGetUniformLocation(impl->meshProgram, "uLightDir");

        impl->instLocViewProj = glGetUniformLocation(impl->instancedProgram, "uViewProj");
        impl->instLocLightDir = glGetUniformLocation(impl->instancedProgram, "uLightDir");

        impl->glbLocModel = glGetUniformLocation(impl->glbBatchProgram, "uModel");
        impl->glbLocNormalMat = glGetUniformLocation(impl->glbBatchProgram, "uNormalMat");
        impl->glbLocViewProj = glGetUniformLocation(impl->glbBatchProgram, "uViewProj");
        impl->glbLocLightDir = glGetUniformLocation(impl->glbBatchProgram, "uLightDir");

        impl->lineLocView = glGetUniformLocation(impl->debugLineProgram, "uView");
        impl->lineLocProjection = glGetUniformLocation(impl->debugLineProgram, "uProjection");

        glGenBuffers(1, &impl->instanceVbo);
        impl->primitives[PrimitiveShape::Cube] = UploadMesh(GenerateCube(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::Sphere] = UploadMesh(GenerateSphere(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::Plane] = UploadMesh(GeneratePlane(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::Cylinder] = UploadMesh(GenerateCylinderY(), impl->instanceVbo);
        impl->primitives[PrimitiveShape::CylinderX] = UploadMesh(GenerateCylinderX(), impl->instanceVbo);

        glGenVertexArrays(1, &impl->debugLineVao);
        glGenBuffers(1, &impl->debugLineVbo);

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGuiIO& io = ImGui::GetIO();
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

        ImGui::StyleColorsDark();
        ImGui_ImplGlfw_InitForOpenGL(impl->window, true);
        ImGui_ImplOpenGL3_Init("#version 330 core");

        impl->valid = true;
        impl->lastFrameTime = glfwGetTime();

        // Immediately clear and present dark background so window never appears white on creation
        glClearColor(0.08f, 0.08f, 0.10f, 1.0f);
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

            glDeleteProgram(impl->meshProgram);
            glDeleteProgram(impl->instancedProgram);
            glDeleteProgram(impl->glbBatchProgram);
            glDeleteProgram(impl->debugLineProgram);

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
                if (entry.opaqueCombined.vao != 0)
                {
                    glDeleteVertexArrays(1, &entry.opaqueCombined.vao);
                    glDeleteBuffers(1, &entry.opaqueCombined.vbo);
                    glDeleteBuffers(1, &entry.opaqueCombined.ebo);
                }
                for (const auto& g : entry.subs)
                {
                    glDeleteVertexArrays(1, &g.vao);
                    glDeleteBuffers(1, &g.vbo);
                    glDeleteBuffers(1, &g.ebo);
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

    bool Renderer::IsValid() const
    {
        return impl->valid;
    }

    bool Renderer::ShouldClose() const
    {
        return !impl->valid || glfwWindowShouldClose(impl->window);
    }

    const GLFWwindow* Renderer::GetWindow() const
    {
        return impl->window;
    }

    Camera& Renderer::GetCamera()
    {
        return impl->camera;
    }

    const Camera& Renderer::GetCamera() const
    {
        return impl->camera;
    }

    Input& Renderer::GetInput()
    {
        return impl->input;
    }

    const Input& Renderer::GetInput() const
    {
        return impl->input;
    }

    GLFWwindow* Renderer::GetWindow()
    {
        return impl->window;
    }

    void Renderer::BeginFrame()
    {
        if (!impl->valid)
        {
            return;
        }

        glfwPollEvents();
        impl->input.Update();

        // Right-click toggles free-look cursor lock for Camera
        if (impl->input.WasKeyPressed(GLFW_KEY_F1))
        {
            impl->input.SetCursorCaptured(!impl->input.IsCursorCaptured());
        }

        double now = glfwGetTime();
        float dt = static_cast<float>(now - impl->lastFrameTime);
        impl->lastFrameTime = now;
        impl->camera.ProcessInput(impl->input, dt);

        glClearColor(0.08f, 0.08f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        int fbWidth = 1, fbHeight = 1;
        glfwGetFramebufferSize(impl->window, &fbWidth, &fbHeight);
        float aspect = fbHeight > 0 ? static_cast<float>(fbWidth) / static_cast<float>(fbHeight) : 1.0f;
        impl->cachedView = impl->camera.GetViewMatrix();
        impl->cachedProj = impl->camera.GetProjectionMatrix(aspect);
        impl->cachedViewProj = impl->cachedProj * impl->cachedView;
        impl->meshFrameUniformsSet = false;
        impl->instancedFrameUniformsSet = false;
        impl->glbBatchFrameUniformsSet = false;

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
        const auto* entry = impl->LoadOrGetGlbModel(path);
        if (!entry || entry->subs.empty()) return false;
        const glm::mat4 model = GlbFieldModelMatrix(
            entry->boundsMin, entry->boundsMax, entry->robustBounds,
            visualOffsetM, visualYawDeg);
        outPos = glm::vec3(model[3]);
        outRot = glm::normalize(glm::quat_cast(glm::mat3(model)));
        return true;
    }

    void Renderer::DrawMesh(const MeshComponent& mesh, const WorldTransformComponent& worldTransform)
    {
        if (!impl->valid)
        {
            return;
        }

        const bool isGlb = mesh.shape == PrimitiveShape::GlbMesh;
        auto it = impl->primitives.find(mesh.shape);
        if (!isGlb && it == impl->primitives.end()) return;
        const auto* glbEntry = isGlb ? impl->LoadOrGetGlbModel(mesh.glbAssetPath) : nullptr;
        if (isGlb && (!glbEntry || glbEntry->subs.empty())) return;

        glm::mat4 model = glm::translate(glm::mat4(1.0f), worldTransform.worldPosition)
            * glm::mat4_cast(worldTransform.worldRotation)
            * glm::scale(glm::mat4(1.0f), worldTransform.worldScale);

        glm::mat3 normalMat = glm::transpose(glm::inverse(glm::mat3(model)));
        glUseProgram(impl->meshProgram);
        if (!impl->meshFrameUniformsSet)
        {
            glUniformMatrix4fv(impl->meshLocViewProj, 1, GL_FALSE, glm::value_ptr(impl->cachedViewProj));
            glUniform3fv(impl->meshLocLightDir, 1, glm::value_ptr(impl->cachedLightDir));
            impl->meshFrameUniformsSet = true;
        }
        glUniformMatrix4fv(impl->meshLocModel, 1, GL_FALSE, glm::value_ptr(model));
        glUniformMatrix3fv(impl->meshLocNormalMat, 1, GL_FALSE, glm::value_ptr(normalMat));
        glm::vec4 color4(mesh.color, mesh.alpha);
        glUniform4fv(impl->meshLocColor, 1, glm::value_ptr(color4));

        if (mesh.alpha < 0.999f)
        {
            glDepthMask(GL_FALSE);
        }

        if (isGlb) {
            if (mesh.alpha >= 0.999f && glbEntry->opaqueCombined.indexCount > 0) {
                glUseProgram(impl->glbBatchProgram);
                if (!impl->glbBatchFrameUniformsSet) {
                    glUniformMatrix4fv(impl->glbLocViewProj, 1, GL_FALSE, glm::value_ptr(impl->cachedViewProj));
                    glUniform3fv(impl->glbLocLightDir, 1, glm::value_ptr(impl->cachedLightDir));
                    impl->glbBatchFrameUniformsSet = true;
                }
                glUniformMatrix4fv(impl->glbLocModel, 1, GL_FALSE, glm::value_ptr(model));
                glUniformMatrix3fv(impl->glbLocNormalMat, 1, GL_FALSE, glm::value_ptr(normalMat));
                glBindVertexArray(glbEntry->opaqueCombined.vao);
                glDrawElements(GL_TRIANGLES, glbEntry->opaqueCombined.indexCount, GL_UNSIGNED_INT, nullptr);

                glUseProgram(impl->meshProgram);
                for (const auto& sub : glbEntry->subs) {
                    if (sub.color.a >= 0.999f) continue;
                    glUniform4fv(impl->meshLocColor, 1, glm::value_ptr(sub.color));
                    glBindVertexArray(sub.vao);
                    glDrawElements(GL_TRIANGLES, sub.indexCount, GL_UNSIGNED_INT, nullptr);
                }
            } else {
                for (const auto& sub : glbEntry->subs) {
                    glm::vec4 c = sub.color; c.a *= mesh.alpha;
                    glUniform4fv(impl->meshLocColor, 1, glm::value_ptr(c));
                    glBindVertexArray(sub.vao);
                    glDrawElements(GL_TRIANGLES, sub.indexCount, GL_UNSIGNED_INT, nullptr);
                }
            }
        } else {
            glBindVertexArray(it->second.vao);
            glDrawArrays(GL_TRIANGLES, 0, it->second.vertexCount);
        }

        if (mesh.alpha < 0.999f)
        {
            glDepthMask(GL_TRUE);
        }
    }

    void Renderer::DrawPrimitiveInstanced(
        Components::PrimitiveShape shape,
        const PrimitiveInstance* instances,
        size_t count,
        bool depthWrite)
    {
        if (!impl->valid || !instances || count == 0)
        {
            return;
        }
        auto it = impl->primitives.find(shape);
        if (it == impl->primitives.end())
        {
            return;
        }

        glUseProgram(impl->instancedProgram);
        if (!impl->instancedFrameUniformsSet)
        {
            glUniformMatrix4fv(impl->instLocViewProj, 1, GL_FALSE, glm::value_ptr(impl->cachedViewProj));
            glUniform3fv(impl->instLocLightDir, 1, glm::value_ptr(impl->cachedLightDir));
            impl->instancedFrameUniformsSet = true;
        }

        const size_t bytes = count * sizeof(PrimitiveInstance);
        glBindBuffer(GL_ARRAY_BUFFER, impl->instanceVbo);
        if (bytes > impl->instanceVboCapacityBytes)
        {
            impl->instanceVboCapacityBytes = std::max(bytes, impl->instanceVboCapacityBytes * 2);
            glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(impl->instanceVboCapacityBytes), nullptr, GL_STREAM_DRAW);
        }
        else
        {
            glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(impl->instanceVboCapacityBytes), nullptr, GL_STREAM_DRAW);
        }
        glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(bytes), instances);

        if (!depthWrite)
        {
            glDepthMask(GL_FALSE);
        }

        glBindVertexArray(it->second.vao);
        glDrawArraysInstanced(GL_TRIANGLES, 0, it->second.vertexCount, static_cast<GLsizei>(count));

        if (!depthWrite)
        {
            glDepthMask(GL_TRUE);
        }
    }

    void Renderer::DrawTriangles(const std::vector<glm::vec3>& positions,
                                 const glm::vec3& color)
    {
        if (!impl->valid || positions.size()<3) return;
        std::vector<DebugLineVertex> verts;
        verts.reserve(positions.size());
        for (auto& p: positions) verts.push_back({p,color});
        glUseProgram(impl->debugLineProgram);
        glUniformMatrix4fv(impl->lineLocView,1,GL_FALSE,glm::value_ptr(impl->cachedView));
        glUniformMatrix4fv(impl->lineLocProjection,1,GL_FALSE,glm::value_ptr(impl->cachedProj));
        glBindVertexArray(impl->debugLineVao);
        glBindBuffer(GL_ARRAY_BUFFER,impl->debugLineVbo);
        glBufferData(GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(verts.size()*sizeof(DebugLineVertex)),
            verts.data(),GL_DYNAMIC_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,sizeof(DebugLineVertex),
            reinterpret_cast<void*>(offsetof(DebugLineVertex,position)));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,sizeof(DebugLineVertex),
            reinterpret_cast<void*>(offsetof(DebugLineVertex,color)));
        glDisable(GL_CULL_FACE);
        glDrawArrays(GL_TRIANGLES,0,static_cast<GLsizei>(verts.size()));
        glBindVertexArray(0);
    }

    void Renderer::FlushDebugDraw()
    {
        if (!impl->valid)
        {
            return;
        }

        DebugDrawData debugData = DebugDraw::TakeLines();
        if (debugData.depthTestedLines.empty() && debugData.alwaysOnTopLines.empty())
        {
            return;
        }

        glUseProgram(impl->debugLineProgram);
        glUniformMatrix4fv(impl->lineLocView, 1, GL_FALSE, glm::value_ptr(impl->cachedView));
        glUniformMatrix4fv(impl->lineLocProjection, 1, GL_FALSE, glm::value_ptr(impl->cachedProj));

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

        // Configure vertex attributes (Location 0: Position, Location 1: Color)
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex),
            reinterpret_cast<void*>(offsetof(DebugLineVertex, position)));

        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(DebugLineVertex),
            reinterpret_cast<void*>(offsetof(DebugLineVertex, color)));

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
        if (!impl->valid)
        {
            return;
        }

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(impl->window);
    }
}