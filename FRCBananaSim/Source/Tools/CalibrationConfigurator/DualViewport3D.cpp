#include "DualViewport3D.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

namespace FRCBananaSim::Tools::CalibrationConfigurator
{
    namespace
    {
        constexpr float PI_F = 3.14159265359f;

        const char* kLitVertexShader = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;

uniform mat4 uMVP;
uniform mat4 uModel;

out vec3 vNormalWorld;
out vec3 vPosWorld;

void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vPosWorld = wp.xyz;
    vNormalWorld = mat3(transpose(inverse(uModel))) * aNormal;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

        const char* kLitFragmentShader = R"(
#version 330 core
in vec3 vNormalWorld;
in vec3 vPosWorld;

uniform vec4 uColor;
uniform vec3 uCamPos;

out vec4 FragColor;

void main() {
    vec3 N = normalize(vNormalWorld);
    vec3 L1 = normalize(vec3(0.55, 0.85, 0.45));
    vec3 L2 = normalize(vec3(-0.65, 0.40, -0.55));
    float diff1 = max(dot(N, L1), 0.0);
    float diff2 = max(dot(N, L2), 0.0) * 0.35;
    float hemi = 0.25 + 0.15 * max(N.y, 0.0);
    vec3 lit = uColor.rgb * (hemi + diff1 * 0.72 + diff2);
    FragColor = vec4(lit, uColor.a);
}
)";

        const char* kLineVertexShader = R"(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;

uniform mat4 uVP;
out vec3 vColor;

void main() {
    vColor = aColor;
    gl_Position = uVP * vec4(aPos, 1.0);
}
)";

        const char* kLineFragmentShader = R"(
#version 330 core
in vec3 vColor;
out vec4 FragColor;

void main() {
    FragColor = vec4(vColor, 1.0);
}
)";

        GLuint CompileProgram(const char* vsSrc, const char* fsSrc)
        {
            auto compile = [](GLenum type, const char* src) -> GLuint {
                GLuint s = glCreateShader(type);
                glShaderSource(s, 1, &src, nullptr);
                glCompileShader(s);
                GLint ok = 0;
                glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
                if (!ok)
                {
                    char log[512];
                    glGetShaderInfoLog(s, sizeof(log), nullptr, log);
                    std::fprintf(stderr, "DualViewport3D shader error: %s\n", log);
                    glDeleteShader(s);
                    return 0;
                }
                return s;
            };
            GLuint vs = compile(GL_VERTEX_SHADER, vsSrc);
            GLuint fs = compile(GL_FRAGMENT_SHADER, fsSrc);
            if (!vs || !fs)
            {
                if (vs) glDeleteShader(vs);
                if (fs) glDeleteShader(fs);
                return 0;
            }
            GLuint prog = glCreateProgram();
            glAttachShader(prog, vs);
            glAttachShader(prog, fs);
            glLinkProgram(prog);
            glDeleteShader(vs);
            glDeleteShader(fs);
            GLint ok = 0;
            glGetProgramiv(prog, GL_LINK_STATUS, &ok);
            if (!ok)
            {
                glDeleteProgram(prog);
                return 0;
            }
            return prog;
        }
    } // namespace

    DualViewport3D::~DualViewport3D()
    {
        Shutdown();
    }

    bool DualViewport3D::Initialize()
    {
        if (m_initialized) return true;

        m_litProgram = CompileProgram(kLitVertexShader, kLitFragmentShader);
        m_lineProgram = CompileProgram(kLineVertexShader, kLineFragmentShader);
        if (!m_litProgram || !m_lineProgram)
        {
            return false;
        }

        // Unit Box [-1..1]^3 with explicit per-face normals
        struct LitVtx { float px, py, pz, nx, ny, nz; };
        const std::vector<LitVtx> boxVerts = {
            // +Z front
            {-1,-1, 1, 0,0,1}, { 1,-1, 1, 0,0,1}, { 1, 1, 1, 0,0,1}, {-1, 1, 1, 0,0,1},
            // -Z back
            { 1,-1,-1, 0,0,-1}, {-1,-1,-1, 0,0,-1}, {-1, 1,-1, 0,0,-1}, { 1, 1,-1, 0,0,-1},
            // +X right
            { 1,-1, 1, 1,0,0}, { 1,-1,-1, 1,0,0}, { 1, 1,-1, 1,0,0}, { 1, 1, 1, 1,0,0},
            // -X left
            {-1,-1,-1,-1,0,0}, {-1,-1, 1,-1,0,0}, {-1, 1, 1,-1,0,0}, {-1, 1,-1,-1,0,0},
            // +Y top
            {-1, 1, 1, 0,1,0}, { 1, 1, 1, 0,1,0}, { 1, 1,-1, 0,1,0}, {-1, 1,-1, 0,1,0},
            // -Y bottom
            {-1,-1,-1, 0,-1,0}, { 1,-1,-1, 0,-1,0}, { 1,-1, 1, 0,-1,0}, {-1,-1, 1, 0,-1,0}
        };
        std::vector<unsigned int> boxIdx;
        for (unsigned int f = 0; f < 6; ++f)
        {
            const unsigned int b = f * 4;
            boxIdx.insert(boxIdx.end(), {b, b + 1, b + 2, b, b + 2, b + 3});
        }

        glGenVertexArrays(1, &m_boxVao);
        glGenBuffers(1, &m_boxVbo);
        glGenBuffers(1, &m_boxEbo);
        glBindVertexArray(m_boxVao);
        glBindBuffer(GL_ARRAY_BUFFER, m_boxVbo);
        glBufferData(GL_ARRAY_BUFFER, boxVerts.size() * sizeof(LitVtx), boxVerts.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_boxEbo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, boxIdx.size() * sizeof(unsigned int), boxIdx.data(), GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LitVtx), (void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(LitVtx), (void*)(3 * sizeof(float)));
        glEnableVertexAttribArray(1);

        // Unit Cylinder (radius=1, Y=[-1..1], 24 segments)
        constexpr int segs = 24;
        std::vector<LitVtx> cylVerts;
        std::vector<unsigned int> cylIdx;
        for (int i = 0; i <= segs; ++i)
        {
            const float th = (2.0f * PI_F * i) / segs;
            const float cx = std::cos(th), cz = std::sin(th);
            cylVerts.push_back({cx, -1.0f, cz, cx, 0.0f, cz});
            cylVerts.push_back({cx,  1.0f, cz, cx, 0.0f, cz});
        }
        for (int i = 0; i < segs; ++i)
        {
            const unsigned int a = i * 2, b = i * 2 + 1, c = i * 2 + 2, d = i * 2 + 3;
            cylIdx.insert(cylIdx.end(), {a, c, b, b, c, d});
        }
        const unsigned int topCenter = static_cast<unsigned int>(cylVerts.size());
        cylVerts.push_back({0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f});
        const unsigned int botCenter = static_cast<unsigned int>(cylVerts.size());
        cylVerts.push_back({0.0f, -1.0f, 0.0f, 0.0f, -1.0f, 0.0f});
        for (int i = 0; i < segs; ++i)
        {
            const float t0 = (2.0f * PI_F * i) / segs;
            const float t1 = (2.0f * PI_F * (i + 1)) / segs;
            const unsigned int baseT = static_cast<unsigned int>(cylVerts.size());
            cylVerts.push_back({std::cos(t0), 1.0f, std::sin(t0), 0, 1, 0});
            cylVerts.push_back({std::cos(t1), 1.0f, std::sin(t1), 0, 1, 0});
            cylIdx.insert(cylIdx.end(), {topCenter, baseT + 1, baseT});
            const unsigned int baseB = static_cast<unsigned int>(cylVerts.size());
            cylVerts.push_back({std::cos(t0), -1.0f, std::sin(t0), 0, -1, 0});
            cylVerts.push_back({std::cos(t1), -1.0f, std::sin(t1), 0, -1, 0});
            cylIdx.insert(cylIdx.end(), {botCenter, baseB, baseB + 1});
        }
        m_cylIndexCount = static_cast<GLsizei>(cylIdx.size());

        glGenVertexArrays(1, &m_cylVao);
        glGenBuffers(1, &m_cylVbo);
        glGenBuffers(1, &m_cylEbo);
        glBindVertexArray(m_cylVao);
        glBindBuffer(GL_ARRAY_BUFFER, m_cylVbo);
        glBufferData(GL_ARRAY_BUFFER, cylVerts.size() * sizeof(LitVtx), cylVerts.data(), GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m_cylEbo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER, cylIdx.size() * sizeof(unsigned int), cylIdx.data(), GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LitVtx), (void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(LitVtx), (void*)(3 * sizeof(float)));
        glEnableVertexAttribArray(1);

        // Carpet Metric Grid + World Origin Axes
        struct LineVtx { float px, py, pz, r, g, b; };
        std::vector<LineVtx> lines;
        for (int i = -16; i <= 16; ++i)
        {
            const float coord = i * 0.5f;
            const bool major = (i % 2 == 0);
            const float c = major ? 0.30f : 0.19f;
            lines.push_back({coord, 0.0f, -8.0f, c, c, c + 0.02f});
            lines.push_back({coord, 0.0f,  8.0f, c, c, c + 0.02f});
            lines.push_back({-8.0f, 0.0f, coord, c, c, c + 0.02f});
            lines.push_back({ 8.0f, 0.0f, coord, c, c, c + 0.02f});
        }
        // Origin triad (+X Right Red, +Y Up Green, +Z Front Blue)
        lines.push_back({0, 0.004f, 0, 0.95f, 0.25f, 0.25f}); lines.push_back({0.45f, 0.004f, 0, 0.95f, 0.25f, 0.25f});
        lines.push_back({0, 0.004f, 0, 0.25f, 0.95f, 0.35f}); lines.push_back({0, 0.45f, 0, 0.25f, 0.95f, 0.35f});
        lines.push_back({0, 0.004f, 0, 0.28f, 0.62f, 1.00f}); lines.push_back({0, 0.004f, 0.45f, 0.28f, 0.62f, 1.00f});
        m_gridVertexCount = static_cast<GLsizei>(lines.size());

        glGenVertexArrays(1, &m_gridVao);
        glGenBuffers(1, &m_gridVbo);
        glBindVertexArray(m_gridVao);
        glBindBuffer(GL_ARRAY_BUFFER, m_gridVbo);
        glBufferData(GL_ARRAY_BUFFER, lines.size() * sizeof(LineVtx), lines.data(), GL_STATIC_DRAW);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(LineVtx), (void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(LineVtx), (void*)(3 * sizeof(float)));
        glEnableVertexAttribArray(1);

        glBindVertexArray(0);
        m_initialized = true;
        FlushPendingMeshLoads();
        return true;
    }

    void DualViewport3D::Shutdown()
    {
        ClearRobotMeshes();
        m_pendingMeshLoads.clear();
        if (!m_initialized) return;
        DestroyFramebuffer(m_leftFbo);
        DestroyFramebuffer(m_rightFbo);
        if (m_boxVao) glDeleteVertexArrays(1, &m_boxVao);
        if (m_boxVbo) glDeleteBuffers(1, &m_boxVbo);
        if (m_boxEbo) glDeleteBuffers(1, &m_boxEbo);
        if (m_cylVao) glDeleteVertexArrays(1, &m_cylVao);
        if (m_cylVbo) glDeleteBuffers(1, &m_cylVbo);
        if (m_cylEbo) glDeleteBuffers(1, &m_cylEbo);
        if (m_gridVao) glDeleteVertexArrays(1, &m_gridVao);
        if (m_gridVbo) glDeleteBuffers(1, &m_gridVbo);
        if (m_litProgram) glDeleteProgram(m_litProgram);
        if (m_lineProgram) glDeleteProgram(m_lineProgram);
        m_litProgram = m_lineProgram = 0;
        m_boxVao = m_cylVao = m_gridVao = 0;
        m_initialized = false;
    }

    void DualViewport3D::ClearRobotMeshes()
    {
        if (m_initialized)
        {
            for (auto& [name, subs] : m_linkMeshes)
            {
                (void)name;
                for (auto& sub : subs)
                {
                    if (sub.vao) glDeleteVertexArrays(1, &sub.vao);
                    if (sub.vbo) glDeleteBuffers(1, &sub.vbo);
                    if (sub.ebo) glDeleteBuffers(1, &sub.ebo);
                }
            }
        }
        m_linkMeshes.clear();
    }

    void DualViewport3D::LoadRobotMeshes(
        const std::filesystem::path& robotDir,
        const Robot::Schema::RobotManifest& manifest)
    {
        ClearRobotMeshes();
        m_pendingMeshLoads.clear();

        auto pickLinkColor = [](const std::string& rawName) -> glm::vec4 {
            std::string low = rawName;
            for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            if (low.find("elev") != std::string::npos || low.find("stage") != std::string::npos || low.find("carriage") != std::string::npos)
                return glm::vec4(0.18f, 0.72f, 0.76f, 1.0f);
            if (low.find("arm") != std::string::npos || low.find("wrist") != std::string::npos || low.find("shoulder") != std::string::npos)
                return glm::vec4(0.92f, 0.70f, 0.22f, 1.0f);
            if (low.find("shooter") != std::string::npos || low.find("flywheel") != std::string::npos || low.find("hood") != std::string::npos)
                return glm::vec4(0.92f, 0.42f, 0.20f, 1.0f);
            if (low.find("intake") != std::string::npos || low.find("roller") != std::string::npos)
                return glm::vec4(0.35f, 0.80f, 0.42f, 1.0f);
            if (low.find("turret") != std::string::npos)
                return glm::vec4(0.75f, 0.55f, 0.90f, 1.0f);
            return glm::vec4(0.55f, 0.62f, 0.70f, 1.0f);
        };

        for (const auto& link : manifest.links)
        {
            if (link.visualMesh.empty())
            {
                continue;
            }
            const std::filesystem::path meshPath = robotDir / std::filesystem::path(link.visualMesh);
            if (!std::filesystem::exists(meshPath))
            {
                continue;
            }
            m_pendingMeshLoads.emplace_back(link.name, meshPath, pickLinkColor(link.name));
        }

        if (m_initialized)
        {
            FlushPendingMeshLoads();
        }
    }

    void DualViewport3D::FlushPendingMeshLoads()
    {
        if (!m_initialized || m_pendingMeshLoads.empty())
        {
            return;
        }
        auto pending = std::move(m_pendingMeshLoads);
        m_pendingMeshLoads.clear();
        for (const auto& [linkName, glbPath, color] : pending)
        {
            std::vector<GpuSubMesh> subMeshes;
            if (LoadGlbIntoSubMeshes(glbPath, color, subMeshes) && !subMeshes.empty())
            {
                m_linkMeshes[linkName] = std::move(subMeshes);
            }
        }
    }

    bool DualViewport3D::LoadGlbIntoSubMeshes(
        const std::filesystem::path& glbPath,
        const glm::vec4& defaultColor,
        std::vector<GpuSubMesh>& outSubMeshes)
    {
        std::ifstream f(glbPath, std::ios::binary | std::ios::ate);
        if (!f.is_open()) return false;
        const std::streamsize fileSize = f.tellg();
        if (fileSize < 20) return false;
        f.seekg(0, std::ios::beg);
        std::vector<uint8_t> bytes(static_cast<size_t>(fileSize));
        if (!f.read(reinterpret_cast<char*>(bytes.data()), fileSize)) return false;

        auto readU32 = [&](size_t off) -> uint32_t {
            uint32_t v = 0;
            std::memcpy(&v, bytes.data() + off, sizeof(uint32_t));
            return v;
        };

        if (readU32(0) != 0x46546C67u || readU32(4) != 2u) // "glTF", v2
        {
            return false;
        }

        const uint8_t* jsonPtr = nullptr;
        size_t jsonLen = 0;
        const uint8_t* binPtr = nullptr;
        size_t binLen = 0;

        size_t cursor = 12;
        while (cursor + 8 <= bytes.size())
        {
            const uint32_t chunkLen = readU32(cursor);
            const uint32_t chunkType = readU32(cursor + 4);
            cursor += 8;
            if (cursor + chunkLen > bytes.size()) break;
            if (chunkType == 0x4E4F534Au && !jsonPtr)
            {
                jsonPtr = bytes.data() + cursor;
                jsonLen = chunkLen;
            }
            else if (chunkType == 0x004E4942u && !binPtr)
            {
                binPtr = bytes.data() + cursor;
                binLen = chunkLen;
            }
            cursor += chunkLen;
        }
        if (!jsonPtr || !binPtr) return false;

        nlohmann::json gltf;
        try
        {
            gltf = nlohmann::json::parse(jsonPtr, jsonPtr + jsonLen);
        }
        catch (...)
        {
            return false;
        }

        // FusionAddin exports glTF vertices in (+y_N, z_N, x_N) whereas C++ RobotFrame is (-y_N, z_N, x_N).
        const std::string generator = gltf.contains("asset") && gltf["asset"].is_object()
            ? gltf["asset"].value("generator", "")
            : "";
        const bool flipXFromFusion =
            (generator.find("FRCBananaSim") != std::string::npos) ||
            (generator.find("Fusion") != std::string::npos);

        if (!gltf.contains("meshes") || !gltf["meshes"].is_array() ||
            !gltf.contains("accessors") || !gltf.contains("bufferViews"))
        {
            return false;
        }
        const auto& accessors = gltf["accessors"];
        const auto& bufferViews = gltf["bufferViews"];

        struct GlbVtx { float px, py, pz, nx, ny, nz; };

        auto readVec3Accessor = [&](int accIdx, std::vector<glm::vec3>& out) -> bool {
            if (accIdx < 0 || accIdx >= static_cast<int>(accessors.size())) return false;
            const auto& acc = accessors[accIdx];
            const int bvIdx = acc.value("bufferView", -1);
            if (bvIdx < 0 || bvIdx >= static_cast<int>(bufferViews.size())) return false;
            if (acc.value("componentType", 0) != 5126 || acc.value("type", "") != "VEC3") return false;
            const auto& bv = bufferViews[bvIdx];
            const size_t count = acc.value("count", 0u);
            const size_t baseOff = bv.value("byteOffset", 0u) + acc.value("byteOffset", 0u);
            const size_t stride = std::max<size_t>(12u, bv.value("byteStride", 12u));
            out.resize(count);
            for (size_t i = 0; i < count; ++i)
            {
                const size_t off = baseOff + i * stride;
                if (off + 12 > binLen) return false;
                std::memcpy(&out[i].x, binPtr + off, 12);
            }
            return true;
        };

        auto readIndexAccessor = [&](int accIdx, std::vector<uint32_t>& out) -> bool {
            if (accIdx < 0 || accIdx >= static_cast<int>(accessors.size())) return false;
            const auto& acc = accessors[accIdx];
            const int bvIdx = acc.value("bufferView", -1);
            if (bvIdx < 0 || bvIdx >= static_cast<int>(bufferViews.size())) return false;
            const auto& bv = bufferViews[bvIdx];
            const int compType = acc.value("componentType", 0);
            const size_t count = acc.value("count", 0u);
            const size_t baseOff = bv.value("byteOffset", 0u) + acc.value("byteOffset", 0u);
            out.resize(count);
            if (compType == 5125) // UNSIGNED_INT
            {
                const size_t stride = std::max<size_t>(4u, bv.value("byteStride", 4u));
                for (size_t i = 0; i < count; ++i)
                {
                    const size_t off = baseOff + i * stride;
                    if (off + 4 > binLen) return false;
                    std::memcpy(&out[i], binPtr + off, 4);
                }
                return true;
            }
            if (compType == 5123) // UNSIGNED_SHORT
            {
                const size_t stride = std::max<size_t>(2u, bv.value("byteStride", 2u));
                for (size_t i = 0; i < count; ++i)
                {
                    const size_t off = baseOff + i * stride;
                    if (off + 2 > binLen) return false;
                    uint16_t v = 0;
                    std::memcpy(&v, binPtr + off, 2);
                    out[i] = v;
                }
                return true;
            }
            if (compType == 5121) // UNSIGNED_BYTE
            {
                const size_t stride = std::max<size_t>(1u, bv.value("byteStride", 1u));
                for (size_t i = 0; i < count; ++i)
                {
                    const size_t off = baseOff + i * stride;
                    if (off + 1 > binLen) return false;
                    out[i] = binPtr[off];
                }
                return true;
            }
            return false;
        };

        for (const auto& mesh : gltf["meshes"])
        {
            if (!mesh.contains("primitives") || !mesh["primitives"].is_array()) continue;
            for (const auto& prim : mesh["primitives"])
            {
                if (!prim.contains("attributes")) continue;
                const auto& attrs = prim["attributes"];
                if (!attrs.contains("POSITION")) continue;

                std::vector<glm::vec3> positions;
                if (!readVec3Accessor(attrs.value("POSITION", -1), positions) || positions.empty())
                    continue;

                std::vector<glm::vec3> normals;
                if (!attrs.contains("NORMAL") || !readVec3Accessor(attrs.value("NORMAL", -1), normals) ||
                    normals.size() != positions.size())
                {
                    normals.assign(positions.size(), glm::vec3(0.0f, 1.0f, 0.0f));
                }

                std::vector<uint32_t> indices;
                if (prim.contains("indices"))
                {
                    if (!readIndexAccessor(prim.value("indices", -1), indices) || indices.empty())
                        continue;
                }
                else
                {
                    indices.resize(positions.size());
                    for (uint32_t i = 0; i < static_cast<uint32_t>(positions.size()); ++i)
                        indices[i] = i;
                }

                if (flipXFromFusion)
                {
                    for (auto& p : positions) p.x = -p.x;
                    for (auto& n : normals) n.x = -n.x;
                    for (size_t i = 0; i + 2 < indices.size(); i += 3)
                    {
                        std::swap(indices[i + 1], indices[i + 2]);
                    }
                }

                std::vector<GlbVtx> vtx(positions.size());
                for (size_t i = 0; i < positions.size(); ++i)
                {
                    vtx[i] = {positions[i].x, positions[i].y, positions[i].z,
                              normals[i].x, normals[i].y, normals[i].z};
                }

                glm::vec4 primCol = defaultColor;
                if (prim.contains("material") && gltf.contains("materials"))
                {
                    const int matIdx = prim.value("material", -1);
                    if (matIdx >= 0 && matIdx < static_cast<int>(gltf["materials"].size()))
                    {
                        const auto& mat = gltf["materials"][matIdx];
                        if (mat.contains("pbrMetallicRoughness") &&
                            mat["pbrMetallicRoughness"].contains("baseColorFactor"))
                        {
                            const auto& bcf = mat["pbrMetallicRoughness"]["baseColorFactor"];
                            if (bcf.is_array() && bcf.size() >= 4)
                            {
                                primCol = glm::vec4(bcf[0].get<float>(), bcf[1].get<float>(),
                                                    bcf[2].get<float>(), bcf[3].get<float>());
                            }
                        }
                    }
                }

                GpuSubMesh sub;
                sub.color = primCol;
                sub.indexCount = static_cast<GLsizei>(indices.size());
                glGenVertexArrays(1, &sub.vao);
                glGenBuffers(1, &sub.vbo);
                glGenBuffers(1, &sub.ebo);
                glBindVertexArray(sub.vao);
                glBindBuffer(GL_ARRAY_BUFFER, sub.vbo);
                glBufferData(GL_ARRAY_BUFFER, vtx.size() * sizeof(GlbVtx), vtx.data(), GL_STATIC_DRAW);
                glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, sub.ebo);
                glBufferData(GL_ELEMENT_ARRAY_BUFFER, indices.size() * sizeof(uint32_t), indices.data(), GL_STATIC_DRAW);
                glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GlbVtx), (void*)0);
                glEnableVertexAttribArray(0);
                glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(GlbVtx), (void*)(3 * sizeof(float)));
                glEnableVertexAttribArray(1);
                glBindVertexArray(0);

                outSubMeshes.push_back(sub);
            }
        }
        return !outSubMeshes.empty();
    }

    void DualViewport3D::ApplyCameraPreset(SplitCameraPreset preset)
    {
        auto setCam = [&](float yaw, float pitch, float dist) {
            m_leftCam.yawDeg = yaw; m_leftCam.pitchDeg = pitch; m_leftCam.distanceM = dist;
            m_rightCam = m_leftCam;
        };
        switch (preset)
        {
        case SplitCameraPreset::IsoNWU: setCam(38.0f, 26.0f, 2.5f); break;
        case SplitCameraPreset::TopDown: setCam(0.0f, 86.0f, 3.4f); break;
        case SplitCameraPreset::Front: setCam(0.0f, 10.0f, 2.3f); break;
        case SplitCameraPreset::Side: setCam(90.0f, 10.0f, 2.3f); break;
        }
    }

    void DualViewport3D::DestroyFramebuffer(FramebufferTarget& fb)
    {
        if (fb.colorTex) glDeleteTextures(1, &fb.colorTex);
        if (fb.depthRbo) glDeleteRenderbuffers(1, &fb.depthRbo);
        if (fb.fbo) glDeleteFramebuffers(1, &fb.fbo);
        fb = FramebufferTarget{};
    }

    void DualViewport3D::EnsureFramebuffer(FramebufferTarget& fb, int width, int height)
    {
        width = std::max(64, width);
        height = std::max(64, height);
        if (fb.fbo != 0 && fb.width == width && fb.height == height)
        {
            return;
        }
        DestroyFramebuffer(fb);
        fb.width = width;
        fb.height = height;

        glGenFramebuffers(1, &fb.fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, fb.fbo);

        glGenTextures(1, &fb.colorTex);
        glBindTexture(GL_TEXTURE_2D, fb.colorTex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, fb.colorTex, 0);

        glGenRenderbuffers(1, &fb.depthRbo);
        glBindRenderbuffer(GL_RENDERBUFFER, fb.depthRbo);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, fb.depthRbo);

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    void DualViewport3D::DrawLinkCadMesh(
        const std::string& linkName,
        const glm::vec3& posWorld,
        const glm::quat& rotWorld,
        const glm::mat4& viewProj,
        bool isGhost)
    {
        auto it = m_linkMeshes.find(linkName);
        if (it == m_linkMeshes.end() || it->second.empty())
        {
            return;
        }
        glm::mat4 model(1.0f);
        model = glm::translate(model, posWorld);
        model *= glm::mat4_cast(rotWorld);
        const glm::mat4 mvp = viewProj * model;
        glUniformMatrix4fv(glGetUniformLocation(m_litProgram, "uMVP"), 1, GL_FALSE, glm::value_ptr(mvp));
        glUniformMatrix4fv(glGetUniformLocation(m_litProgram, "uModel"), 1, GL_FALSE, glm::value_ptr(model));

        for (const auto& sub : it->second)
        {
            glm::vec4 col = sub.color;
            if (isGhost)
            {
                col = glm::vec4(0.28f, 0.85f, 1.0f, 0.24f);
            }
            glUniform4fv(glGetUniformLocation(m_litProgram, "uColor"), 1, glm::value_ptr(col));
            glBindVertexArray(sub.vao);
            glDrawElements(GL_TRIANGLES, sub.indexCount, GL_UNSIGNED_INT, nullptr);
        }
    }

    void DualViewport3D::DrawPrimitive(
        const Calibration::ReconstructedPrimitive& prim,
        const glm::mat4& viewProj,
        bool isGhost)
    {
        glm::mat4 model(1.0f);
        model = glm::translate(model, prim.centerWorld);
        model *= glm::mat4_cast(prim.rotWorld);
        model = glm::scale(model, prim.sizeParam);

        const glm::mat4 mvp = viewProj * model;
        glUniformMatrix4fv(glGetUniformLocation(m_litProgram, "uMVP"), 1, GL_FALSE, glm::value_ptr(mvp));
        glUniformMatrix4fv(glGetUniformLocation(m_litProgram, "uModel"), 1, GL_FALSE, glm::value_ptr(model));

        glm::vec4 col = prim.rgba;
        if (isGhost)
        {
            col = glm::vec4(0.28f, 0.85f, 1.0f, 0.24f);
        }
        glUniform4fv(glGetUniformLocation(m_litProgram, "uColor"), 1, glm::value_ptr(col));

        if (prim.type == Calibration::PrimitiveShapeType::Cylinder || prim.type == Calibration::PrimitiveShapeType::Sphere)
        {
            glBindVertexArray(m_cylVao);
            glDrawElements(GL_TRIANGLES, m_cylIndexCount, GL_UNSIGNED_INT, nullptr);
        }
        else
        {
            glBindVertexArray(m_boxVao);
            glDrawElements(GL_TRIANGLES, 36, GL_UNSIGNED_INT, nullptr);
        }
    }

    void DualViewport3D::RenderSceneToFbo(
        FramebufferTarget& fb,
        const Calibration::ReconstructedRobotScene& primary,
        const Calibration::ReconstructedRobotScene* ghost,
        const CameraState& cam,
        const glm::vec3& bgClear)
    {
        glBindFramebuffer(GL_FRAMEBUFFER, fb.fbo);
        glViewport(0, 0, fb.width, fb.height);
        glEnable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glClearColor(bgClear.r, bgClear.g, bgClear.b, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        const float yawR = glm::radians(cam.yawDeg);
        const float pitchR = glm::radians(std::clamp(cam.pitchDeg, -88.0f, 88.0f));
        const glm::vec3 camOffset(
            cam.distanceM * std::cos(pitchR) * std::sin(yawR),
            cam.distanceM * std::sin(pitchR),
            cam.distanceM * std::cos(pitchR) * std::cos(yawR));
        const glm::vec3 camPos = cam.target + camOffset;

        const float aspect = static_cast<float>(fb.width) / static_cast<float>(std::max(1, fb.height));
        const glm::mat4 proj = glm::perspective(glm::radians(46.0f), aspect, 0.04f, 60.0f);
        const glm::mat4 view = glm::lookAt(camPos, cam.target, glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::mat4 vp = proj * view;

        if (showGrid)
        {
            glUseProgram(m_lineProgram);
            glUniformMatrix4fv(glGetUniformLocation(m_lineProgram, "uVP"), 1, GL_FALSE, glm::value_ptr(vp));
            glBindVertexArray(m_gridVao);
            glDrawArrays(GL_LINES, 0, m_gridVertexCount);
        }

        glUseProgram(m_litProgram);
        glUniform3fv(glGetUniformLocation(m_litProgram, "uCamPos"), 1, glm::value_ptr(camPos));
        glDisable(GL_CULL_FACE);

        if (showCadMeshes)
        {
            for (const auto& [linkName, pose] : primary.linkWorldPosesGL)
            {
                DrawLinkCadMesh(linkName, pose.first, pose.second, vp, false);
            }
        }

        for (const auto& prim : primary.primitives)
        {
            const bool hasCadForOwner = showCadMeshes &&
                !prim.ownerLinkName.empty() &&
                (m_linkMeshes.find(prim.ownerLinkName) != m_linkMeshes.end());
            if (hasCadForOwner && !showColliderBoxes)
            {
                continue;
            }
            DrawPrimitive(prim, vp, false);
        }

        if (ghost && showGhostOverlay)
        {
            glDepthMask(GL_FALSE);
            if (showCadMeshes)
            {
                for (const auto& [linkName, pose] : ghost->linkWorldPosesGL)
                {
                    DrawLinkCadMesh(linkName, pose.first, pose.second, vp, true);
                }
            }
            for (const auto& gp : ghost->primitives)
            {
                const bool hasCadForOwner = showCadMeshes &&
                    !gp.ownerLinkName.empty() &&
                    (m_linkMeshes.find(gp.ownerLinkName) != m_linkMeshes.end());
                if (hasCadForOwner && !showColliderBoxes)
                {
                    continue;
                }
                DrawPrimitive(gp, vp, true);
            }
            glDepthMask(GL_TRUE);
        }

        glBindVertexArray(0);
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
    }

    void DualViewport3D::HandleViewportInput(
        CameraState& activeCam,
        bool isHovered,
        const ImVec2&,
        const ImVec2&)
    {
        if (!isHovered) return;
        ImGuiIO& io = ImGui::GetIO();

        if (ImGui::IsMouseDragging(ImGuiMouseButton_Left) && !io.KeyShift)
        {
            activeCam.yawDeg -= io.MouseDelta.x * 0.45f;
            activeCam.pitchDeg = std::clamp(activeCam.pitchDeg + io.MouseDelta.y * 0.45f, -88.0f, 88.0f);
        }
        else if (ImGui::IsMouseDragging(ImGuiMouseButton_Right) ||
                 (ImGui::IsMouseDragging(ImGuiMouseButton_Left) && io.KeyShift))
        {
            const float scale = activeCam.distanceM * 0.002f;
            const float yr = glm::radians(activeCam.yawDeg);
            const glm::vec3 right(std::cos(yr), 0.0f, -std::sin(yr));
            activeCam.target -= right * (io.MouseDelta.x * scale);
            activeCam.target.y += io.MouseDelta.y * scale;
        }

        if (std::abs(io.MouseWheel) > 1e-4f)
        {
            activeCam.distanceM = std::clamp(activeCam.distanceM * std::pow(0.88f, io.MouseWheel), 0.6f, 20.0f);
        }

        if (syncCameras)
        {
            m_leftCam = activeCam;
            m_rightCam = activeCam;
        }
    }

    void DualViewport3D::RenderSideBySideUI(
        const Calibration::ReconstructedRobotScene& realScene,
        const Calibration::ReconstructedRobotScene& simScene,
        double currentTimeS,
        const Calibration::CalibrationLogSample& realSample,
        const Calibration::CalibrationLogSample& simSample)
    {
        if (!Initialize())
        {
            ImGui::TextColored(ImVec4(1, 0.3f, 0.3f, 1), "3D Renderer initialization failed.");
            return;
        }

        // Toolbar row
        ImGui::Checkbox("Sync Cameras", &syncCameras);
        ImGui::SameLine();
        ImGui::Checkbox("Follow Chassis", &followChassis);
        ImGui::SameLine();
        ImGui::Checkbox("Ghost Diff Overlay", &showGhostOverlay);
        ImGui::SameLine();
        ImGui::Checkbox("Grid", &showGrid);
        ImGui::SameLine();
        ImGui::Checkbox("CAD", &showCadMeshes);
        ImGui::SameLine();
        ImGui::Checkbox("Colliders", &showColliderBoxes);
        ImGui::SameLine();
        if (ImGui::SmallButton("Iso")) ApplyCameraPreset(SplitCameraPreset::IsoNWU);
        ImGui::SameLine();
        if (ImGui::SmallButton("Top")) ApplyCameraPreset(SplitCameraPreset::TopDown);
        ImGui::SameLine();
        if (ImGui::SmallButton("Front")) ApplyCameraPreset(SplitCameraPreset::Front);
        ImGui::SameLine();
        if (ImGui::SmallButton("Side")) ApplyCameraPreset(SplitCameraPreset::Side);

        if (followChassis)
        {
            m_leftCam.target = realScene.chassisPosWorld + glm::vec3(0.0f, 0.16f, 0.0f);
            m_rightCam.target = syncCameras ? m_leftCam.target : (simScene.chassisPosWorld + glm::vec3(0.0f, 0.16f, 0.0f));
        }

        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float paneW = std::max(120.0f, (avail.x - 10.0f) * 0.5f);
        const float paneH = std::max(180.0f, avail.y - 4.0f);
        const int fboW = static_cast<int>(paneW);
        const int fboH = static_cast<int>(paneH);

        EnsureFramebuffer(m_leftFbo, fboW, fboH);
        EnsureFramebuffer(m_rightFbo, fboW, fboH);

        RenderSceneToFbo(m_leftFbo, realScene, nullptr, m_leftCam, glm::vec3(0.08f, 0.10f, 0.13f));
        RenderSceneToFbo(m_rightFbo, simScene, showGhostOverlay ? &realScene : nullptr, m_rightCam, glm::vec3(0.09f, 0.11f, 0.15f));

        // Left Pane: Real Robot Log
        ImGui::BeginChild("##LeftRealViewport", ImVec2(paneW, paneH), true, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        {
            ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f),
                               "REAL ROBOT (Log @ t = %.3f s)  |  Vbat %.2f V  |  Chassis (%.2f, %.2f) m  Yaw %.1f deg",
                               currentTimeS,
                               realSample.batteryVoltageV,
                               realSample.chassisX_m,
                               realSample.chassisY_m,
                               glm::degrees(realSample.chassisYawRad));
            const ImVec2 imgSize = ImGui::GetContentRegionAvail();
            const ImVec2 origin = ImGui::GetCursorScreenPos();
            ImGui::Image((ImTextureID)(intptr_t)m_leftFbo.colorTex, imgSize, ImVec2(0, 1), ImVec2(1, 0));
            HandleViewportInput(m_leftCam, ImGui::IsItemHovered(), origin, imgSize);
        }
        ImGui::EndChild();

        ImGui::SameLine();

        // Right Pane: 1 kHz Sim Replay (+ Ghost Real Diff Overlay)
        ImGui::BeginChild("##RightSimViewport", ImVec2(paneW, paneH), true, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        {
            const double posErrMm = 1000.0 * std::hypot(simSample.chassisX_m - realSample.chassisX_m,
                                                        simSample.chassisY_m - realSample.chassisY_m);
            const double steer0ErrDeg = glm::degrees(simSample.steerPosRad[0] - realSample.steerPosRad[0]);
            const double mechErr = simSample.mechPosSI - realSample.mechPosSI;

            ImGui::TextColored(ImVec4(0.95f, 0.80f, 0.35f, 1.0f),
                               "SIM 1 kHz REPLAY  |  dPos %.1f mm  dSteer0 %.2f deg  dMech %.4f SI",
                               posErrMm, steer0ErrDeg, mechErr);
            const ImVec2 imgSize = ImGui::GetContentRegionAvail();
            const ImVec2 origin = ImGui::GetCursorScreenPos();
            ImGui::Image((ImTextureID)(intptr_t)m_rightFbo.colorTex, imgSize, ImVec2(0, 1), ImVec2(1, 0));
            HandleViewportInput(m_rightCam, ImGui::IsItemHovered(), origin, imgSize);
        }
        ImGui::EndChild();
    }

    void DualViewport3D::RenderSingleViewportUI(
        const char* headerText,
        const Calibration::ReconstructedRobotScene& scene)
    {
        if (!Initialize())
        {
            ImGui::TextColored(ImVec4(1, 0.3f, 0.3f, 1), "3D Renderer initialization failed.");
            return;
        }

        ImGui::Checkbox("Follow Chassis", &followChassis);
        ImGui::SameLine();
        ImGui::Checkbox("Grid", &showGrid);
        ImGui::SameLine();
        ImGui::Checkbox("CAD", &showCadMeshes);
        ImGui::SameLine();
        ImGui::Checkbox("Colliders", &showColliderBoxes);
        ImGui::SameLine();
        if (ImGui::SmallButton("Iso##Single")) ApplyCameraPreset(SplitCameraPreset::IsoNWU);
        ImGui::SameLine();
        if (ImGui::SmallButton("Top##Single")) ApplyCameraPreset(SplitCameraPreset::TopDown);
        ImGui::SameLine();
        if (ImGui::SmallButton("Front##Single")) ApplyCameraPreset(SplitCameraPreset::Front);
        ImGui::SameLine();
        if (ImGui::SmallButton("Side##Single")) ApplyCameraPreset(SplitCameraPreset::Side);

        if (followChassis)
        {
            m_leftCam.target = scene.chassisPosWorld + glm::vec3(0.0f, 0.16f, 0.0f);
        }

        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const int fboW = std::max(120, static_cast<int>(avail.x));
        const int fboH = std::max(180, static_cast<int>(avail.y - 26.0f));
        EnsureFramebuffer(m_leftFbo, fboW, fboH);
        RenderSceneToFbo(m_leftFbo, scene, nullptr, m_leftCam, glm::vec3(0.08f, 0.10f, 0.14f));

        ImGui::BeginChild("##SingleLiveSimViewport", avail, true,
            ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        {
            ImGui::TextColored(ImVec4(0.45f, 0.92f, 0.65f, 1.0f), "%s", headerText ? headerText : "LIVE SIMULATED ROBOT");
            const ImVec2 imgSize = ImGui::GetContentRegionAvail();
            const ImVec2 origin = ImGui::GetCursorScreenPos();
            ImGui::Image((ImTextureID)(intptr_t)m_leftFbo.colorTex, imgSize, ImVec2(0, 1), ImVec2(1, 0));
            HandleViewportInput(m_leftCam, ImGui::IsItemHovered(), origin, imgSize);
        }
        ImGui::EndChild();
    }
}
