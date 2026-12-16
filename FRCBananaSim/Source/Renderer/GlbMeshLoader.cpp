/**
 * @file GlbMeshLoader.cpp
 * @brief Binary glTF 2.0 (.glb) parser supporting legacy submesh extraction and full instanced PBR + KHR extensions.
 */

#include "Renderer/GlbMeshLoader.h"

#include <glm/common.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>

#include <nlohmann/json.hpp>

#define STB_IMAGE_IMPLEMENTATION
#include "stb/stb_image.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace FRCBananaSim::Renderer
{
namespace
{
    struct ColorKey
    {
        uint32_t r, g, b, a;
        bool operator==(const ColorKey& o) const
        {
            return r == o.r && g == o.g && b == o.b && a == o.a;
        }
    };

    struct ColorHash
    {
        size_t operator()(const ColorKey& k) const
        {
            size_t h = k.r * 2654435761u;
            h ^= k.g * 40503u;
            h ^= k.b * 65599u;
            h ^= k.a;
            return h;
        }
    };

    ColorKey MakeColorKey(const glm::vec4& c)
    {
        auto bits = [](float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; };
        return { bits(c.r), bits(c.g), bits(c.b), bits(c.a) };
    }

    struct ClusterKey
    {
        int32_t x, y, z;
        int8_t nx, ny, nz;
        bool operator==(const ClusterKey& o) const
        {
            return x == o.x && y == o.y && z == o.z && nx == o.nx && ny == o.ny && nz == o.nz;
        }
    };

    struct ClusterHash
    {
        size_t operator()(const ClusterKey& k) const
        {
            size_t h = static_cast<uint32_t>(k.x) * 73856093u;
            h ^= static_cast<uint32_t>(k.y) * 19349663u;
            h ^= static_cast<uint32_t>(k.z) * 83492791u;
            h ^= (static_cast<uint32_t>(static_cast<uint8_t>(k.nx)) << 16)
                ^ (static_cast<uint32_t>(static_cast<uint8_t>(k.ny)) << 8)
                ^ static_cast<uint32_t>(static_cast<uint8_t>(k.nz));
            return h;
        }
    };

    struct TriKey
    {
        uint32_t a, b, c;
        bool operator==(const TriKey& o) const { return a == o.a && b == o.b && c == o.c; }
    };

    struct TriHash
    {
        size_t operator()(const TriKey& t) const
        {
            size_t h = t.a * 73856093u;
            h ^= t.b * 19349663u;
            h ^= t.c * 83492791u;
            return h;
        }
    };

    TriKey CanonicalTri(uint32_t a, uint32_t b, uint32_t c)
    {
        if (b < a && b < c) return { b, c, a };
        if (c < a && c < b) return { c, a, b };
        return { a, b, c };
    }

    struct RawGlbChunks
    {
        std::vector<uint8_t> bytes;
        nlohmann::json gltf;
        const uint8_t* binPtr = nullptr;
        size_t binLen = 0;
        std::string generator;
        bool flipX = false;
        bool isOnshape = false;
    };

    bool ReadGlbFileAndJson(const std::filesystem::path& path, RawGlbChunks& out)
    {
        std::ifstream f(path, std::ios::binary | std::ios::ate);
        if (!f) return false;
        const auto size = f.tellg();
        if (size < 20) return false;
        f.seekg(0);
        out.bytes.resize(static_cast<size_t>(size));
        if (!f.read(reinterpret_cast<char*>(out.bytes.data()), size)) return false;

        auto u32 = [&](size_t o)
        {
            uint32_t v;
            std::memcpy(&v, out.bytes.data() + o, 4);
            return v;
        };
        if (u32(0) != 0x46546C67u || u32(4) != 2u) return false;

        const uint8_t* jsonPtr = nullptr;
        size_t jsonLen = 0;
        for (size_t cur = 12; cur + 8 <= out.bytes.size();)
        {
            const uint32_t len = u32(cur);
            const uint32_t type = u32(cur + 4);
            cur += 8;
            if (cur + len > out.bytes.size()) break;
            if (type == 0x4E4F534Au && !jsonPtr) { jsonPtr = out.bytes.data() + cur; jsonLen = len; }
            else if (type == 0x004E4942u && !out.binPtr) { out.binPtr = out.bytes.data() + cur; out.binLen = len; }
            cur += len;
        }
        if (!jsonPtr || !out.binPtr) return false;

        try
        {
            out.gltf = nlohmann::json::parse(jsonPtr, jsonPtr + jsonLen);
        }
        catch (...)
        {
            return false;
        }

        if (out.gltf.contains("asset") && out.gltf["asset"].is_object())
        {
            out.generator = out.gltf["asset"].value("generator", "");
        }
        // FRCBananaSim Fusion 360 Exporter writes vertices directly in Engine (Y_nwu, Z_nwu, X_nwu) coordinates.
        const bool isBananaSimExporter = out.generator.find("FRCBananaSim") != std::string::npos;
        out.flipX = !isBananaSimExporter && (out.generator.find("Fusion") != std::string::npos);
        out.isOnshape = out.generator.find("ONSHAPE") != std::string::npos
            || out.generator.find("Onshape") != std::string::npos;
        return out.gltf.contains("meshes") && out.gltf.contains("accessors") && out.gltf.contains("bufferViews");
    }

    float ReadNormalizedComponent(const uint8_t* ptr, int componentType, bool normalized)
    {
        if (componentType == 5126) // FLOAT
        {
            float v = 0.0f;
            std::memcpy(&v, ptr, 4);
            return v;
        }
        if (componentType == 5121) // UNSIGNED_BYTE
        {
            uint8_t v = *ptr;
            return normalized ? (static_cast<float>(v) / 255.0f) : static_cast<float>(v);
        }
        if (componentType == 5123) // UNSIGNED_SHORT
        {
            uint16_t v = 0;
            std::memcpy(&v, ptr, 2);
            return normalized ? (static_cast<float>(v) / 65535.0f) : static_cast<float>(v);
        }
        if (componentType == 5120) // BYTE
        {
            int8_t v = static_cast<int8_t>(*ptr);
            return normalized ? std::max(-1.0f, static_cast<float>(v) / 127.0f) : static_cast<float>(v);
        }
        if (componentType == 5122) // SHORT
        {
            int16_t v = 0;
            std::memcpy(&v, ptr, 2);
            return normalized ? std::max(-1.0f, static_cast<float>(v) / 32767.0f) : static_cast<float>(v);
        }
        return 0.0f;
    }

    size_t ComponentByteSize(int componentType)
    {
        switch (componentType)
        {
        case 5120:
        case 5121: return 1;
        case 5122:
        case 5123: return 2;
        case 5125:
        case 5126: return 4;
        default: return 0;
        }
    }

    bool ReadVec2Accessor(const nlohmann::json& accessors, const nlohmann::json& views, const uint8_t* binPtr, size_t binLen,
        int idx, std::vector<glm::vec2>& out)
    {
        if (idx < 0 || idx >= static_cast<int>(accessors.size())) return false;
        const auto& a = accessors[idx];
        const int bv = a.value("bufferView", -1);
        if (bv < 0 || bv >= static_cast<int>(views.size())) return false;
        if (a.value("type", "") != "VEC2") return false;
        const int ct = a.value("componentType", 0);
        const size_t compSz = ComponentByteSize(ct);
        if (compSz == 0) return false;
        const bool norm = a.value("normalized", false);
        const size_t count = a.value("count", 0u);
        const size_t base = views[bv].value("byteOffset", 0u) + a.value("byteOffset", 0u);
        const size_t elemBytes = compSz * 2;
        const size_t stride = std::max(elemBytes, static_cast<size_t>(views[bv].value("byteStride", static_cast<unsigned>(elemBytes))));
        out.resize(count);
        for (size_t i = 0; i < count; ++i)
        {
            const size_t off = base + i * stride;
            if (off + elemBytes > binLen) return false;
            out[i].x = ReadNormalizedComponent(binPtr + off, ct, norm);
            out[i].y = ReadNormalizedComponent(binPtr + off + compSz, ct, norm);
        }
        return true;
    }

    bool ReadVec3Accessor(const nlohmann::json& accessors, const nlohmann::json& views, const uint8_t* binPtr, size_t binLen,
        int idx, std::vector<glm::vec3>& out)
    {
        if (idx < 0 || idx >= static_cast<int>(accessors.size())) return false;
        const auto& a = accessors[idx];
        const int bv = a.value("bufferView", -1);
        if (bv < 0 || bv >= static_cast<int>(views.size())) return false;
        if (a.value("componentType", 0) != 5126 || a.value("type", "") != "VEC3") return false;
        const size_t count = a.value("count", 0u);
        const size_t base = views[bv].value("byteOffset", 0u) + a.value("byteOffset", 0u);
        const size_t stride = std::max<size_t>(12, views[bv].value("byteStride", 12u));
        out.resize(count);
        for (size_t i = 0; i < count; ++i)
        {
            const size_t off = base + i * stride;
            if (off + 12 > binLen) return false;
            std::memcpy(&out[i].x, binPtr + off, 12);
        }
        return true;
    }

    bool ReadVec4OrVec3ColorAccessor(const nlohmann::json& accessors, const nlohmann::json& views, const uint8_t* binPtr, size_t binLen,
        int idx, std::vector<glm::vec4>& out, bool forceVec4)
    {
        if (idx < 0 || idx >= static_cast<int>(accessors.size())) return false;
        const auto& a = accessors[idx];
        const int bv = a.value("bufferView", -1);
        if (bv < 0 || bv >= static_cast<int>(views.size())) return false;
        const std::string type = a.value("type", "");
        const int numComps = (type == "VEC4") ? 4 : ((!forceVec4 && type == "VEC3") ? 3 : 0);
        if (numComps == 0) return false;
        const int ct = a.value("componentType", 0);
        const size_t compSz = ComponentByteSize(ct);
        if (compSz == 0) return false;
        const bool norm = a.value("normalized", ct != 5126);
        const size_t count = a.value("count", 0u);
        const size_t base = views[bv].value("byteOffset", 0u) + a.value("byteOffset", 0u);
        const size_t elemBytes = compSz * static_cast<size_t>(numComps);
        const size_t stride = std::max(elemBytes, static_cast<size_t>(views[bv].value("byteStride", static_cast<unsigned>(elemBytes))));
        out.resize(count);
        for (size_t i = 0; i < count; ++i)
        {
            const size_t off = base + i * stride;
            if (off + elemBytes > binLen) return false;
            out[i].x = ReadNormalizedComponent(binPtr + off, ct, norm);
            out[i].y = ReadNormalizedComponent(binPtr + off + compSz, ct, norm);
            out[i].z = ReadNormalizedComponent(binPtr + off + compSz * 2, ct, norm);
            out[i].w = (numComps == 4) ? ReadNormalizedComponent(binPtr + off + compSz * 3, ct, norm) : 1.0f;
        }
        return true;
    }

    bool ReadIndexAccessor(const nlohmann::json& accessors, const nlohmann::json& views, const uint8_t* binPtr, size_t binLen,
        int idx, std::vector<uint32_t>& out)
    {
        if (idx < 0 || idx >= static_cast<int>(accessors.size())) return false;
        const auto& a = accessors[idx];
        const int bv = a.value("bufferView", -1);
        if (bv < 0 || bv >= static_cast<int>(views.size())) return false;
        const int ct = a.value("componentType", 0);
        const size_t count = a.value("count", 0u);
        const size_t base = views[bv].value("byteOffset", 0u) + a.value("byteOffset", 0u);
        const size_t elem = ct == 5125 ? 4 : ct == 5123 ? 2 : ct == 5121 ? 1 : 0;
        if (!elem) return false;
        const size_t stride = std::max(elem, static_cast<size_t>(views[bv].value("byteStride", static_cast<unsigned>(elem))));
        out.resize(count);
        for (size_t i = 0; i < count; ++i)
        {
            const size_t off = base + i * stride;
            if (off + elem > binLen) return false;
            uint32_t v = 0;
            std::memcpy(&v, binPtr + off, elem);
            out[i] = v;
        }
        return true;
    }

    struct NodeTraversalItem
    {
        int meshIdx = -1;
        glm::mat4 world{ 1.0f };
        std::string nodeName;
        std::string parentName;
    };

    void CollectNodePlacements(const nlohmann::json& gltf, std::vector<NodeTraversalItem>& out)
    {
        out.clear();
        if (gltf.contains("nodes") && !gltf["nodes"].empty())
        {
            const auto& nodes = gltf["nodes"];
            std::function<void(int, const glm::mat4&, const std::string&)> walk =
                [&](int idx, const glm::mat4& parent, const std::string& parentName)
            {
                if (idx < 0 || idx >= static_cast<int>(nodes.size())) return;
                const auto& node = nodes[idx];
                glm::mat4 local(1.0f);
                if (node.contains("matrix") && node["matrix"].is_array() && node["matrix"].size() == 16)
                {
                    for (int c = 0; c < 4; ++c)
                        for (int r = 0; r < 4; ++r)
                            local[c][r] = node["matrix"][c * 4 + r].get<float>();
                }
                else
                {
                    glm::vec3 t{ 0, 0, 0 }, sc{ 1, 1, 1 };
                    glm::quat q{ 1, 0, 0, 0 };
                    if (node.contains("translation") && node["translation"].size() >= 3)
                    {
                        const auto& a = node["translation"];
                        t = { a[0].get<float>(), a[1].get<float>(), a[2].get<float>() };
                    }
                    if (node.contains("scale") && node["scale"].size() >= 3)
                    {
                        const auto& a = node["scale"];
                        sc = { a[0].get<float>(), a[1].get<float>(), a[2].get<float>() };
                    }
                    if (node.contains("rotation") && node["rotation"].size() >= 4)
                    {
                        const auto& a = node["rotation"];
                        q = glm::quat(a[3].get<float>(), a[0].get<float>(), a[1].get<float>(), a[2].get<float>());
                    }
                    local = glm::translate(glm::mat4(1.0f), t) * glm::mat4_cast(q) * glm::scale(glm::mat4(1.0f), sc);
                }

                const glm::mat4 world = parent * local;
                const std::string name = node.value("name", "");
                if (node.contains("mesh"))
                {
                    out.push_back({ node.value("mesh", -1), world, name, parentName });
                }
                if (node.contains("children"))
                {
                    for (const auto& ch : node["children"])
                    {
                        walk(ch.get<int>(), world, name.empty() ? parentName : name);
                    }
                }
            };

            std::vector<int> roots;
            if (gltf.contains("scenes") && !gltf["scenes"].empty() && gltf["scenes"][0].contains("nodes"))
            {
                for (const auto& n : gltf["scenes"][0]["nodes"]) roots.push_back(n.get<int>());
            }
            if (roots.empty()) roots.push_back(0);
            for (int r : roots) walk(r, glm::mat4(1.0f), "");
        }
        else
        {
            for (int i = 0; i < static_cast<int>(gltf["meshes"].size()); ++i)
            {
                const auto& m = gltf["meshes"][i];
                out.push_back({ i, glm::mat4(1.0f), m.value("name", ""), "" });
            }
        }
    }

    glm::vec4 BuildOrthonormalTangent(const glm::vec3& n)
    {
        const glm::vec3 up = (std::abs(n.y) < 0.99f) ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 t = glm::normalize(glm::cross(up, n));
        return glm::vec4(t, 1.0f);
    }

    void ComputeSmoothTangents(std::vector<GlbVertex>& vertices, const std::vector<uint32_t>& indices, bool hasUvs)
    {
        if (vertices.empty()) return;
        if (!hasUvs || indices.size() < 3)
        {
            for (auto& v : vertices)
            {
                const glm::vec3 n = glm::length(v.normal) > 1e-6f ? glm::normalize(v.normal) : glm::vec3(0.0f, 1.0f, 0.0f);
                v.tangent = BuildOrthonormalTangent(n);
            }
            return;
        }

        std::vector<glm::vec3> tanAccum(vertices.size(), glm::vec3(0.0f));
        std::vector<glm::vec3> bitanAccum(vertices.size(), glm::vec3(0.0f));

        for (size_t i = 0; i + 2 < indices.size(); i += 3)
        {
            const uint32_t i0 = indices[i];
            const uint32_t i1 = indices[i + 1];
            const uint32_t i2 = indices[i + 2];
            if (i0 >= vertices.size() || i1 >= vertices.size() || i2 >= vertices.size()) continue;

            const glm::vec3& p0 = vertices[i0].position;
            const glm::vec3& p1 = vertices[i1].position;
            const glm::vec3& p2 = vertices[i2].position;
            const glm::vec2& w0 = vertices[i0].texCoord0;
            const glm::vec2& w1 = vertices[i1].texCoord0;
            const glm::vec2& w2 = vertices[i2].texCoord0;

            const glm::vec3 e1 = p1 - p0;
            const glm::vec3 e2 = p2 - p0;
            const glm::vec2 d1 = w1 - w0;
            const glm::vec2 d2 = w2 - w0;

            const float denom = d1.x * d2.y - d2.x * d1.y;
            if (std::abs(denom) < 1e-10f) continue;
            const float r = 1.0f / denom;

            const glm::vec3 t = (e1 * d2.y - e2 * d1.y) * r;
            const glm::vec3 b = (e2 * d1.x - e1 * d2.x) * r;

            tanAccum[i0] += t; tanAccum[i1] += t; tanAccum[i2] += t;
            bitanAccum[i0] += b; bitanAccum[i1] += b; bitanAccum[i2] += b;
        }

        for (size_t i = 0; i < vertices.size(); ++i)
        {
            const glm::vec3 n = glm::length(vertices[i].normal) > 1e-6f
                ? glm::normalize(vertices[i].normal)
                : glm::vec3(0.0f, 1.0f, 0.0f);
            const glm::vec3 t = tanAccum[i];
            const glm::vec3 ortho = t - n * glm::dot(n, t);
            const float len = glm::length(ortho);
            if (len > 1e-6f)
            {
                const glm::vec3 tn = ortho / len;
                const float w = (glm::dot(glm::cross(n, tn), bitanAccum[i]) < 0.0f) ? -1.0f : 1.0f;
                vertices[i].tangent = glm::vec4(tn, w);
            }
            else
            {
                vertices[i].tangent = BuildOrthonormalTangent(n);
            }
        }
    }

    GlbTextureBinding ParseTextureBinding(const nlohmann::json& obj, const char* key)
    {
        GlbTextureBinding b;
        if (!obj.contains(key) || !obj[key].is_object()) return b;
        const auto& t = obj[key];
        b.textureIndex = t.value("index", -1);
        b.texCoord = t.value("texCoord", 0);
        if (t.contains("extensions") && t["extensions"].is_object())
        {
            const auto& ext = t["extensions"];
            if (ext.contains("KHR_texture_transform") && ext["KHR_texture_transform"].is_object())
            {
                const auto& xf = ext["KHR_texture_transform"];
                b.hasTransform = true;
                if (xf.contains("offset") && xf["offset"].is_array() && xf["offset"].size() >= 2)
                {
                    b.offset = glm::vec2(xf["offset"][0].get<float>(), xf["offset"][1].get<float>());
                }
                if (xf.contains("scale") && xf["scale"].is_array() && xf["scale"].size() >= 2)
                {
                    b.scale = glm::vec2(xf["scale"][0].get<float>(), xf["scale"][1].get<float>());
                }
                b.rotationRad = xf.value("rotation", 0.0f);
                if (xf.contains("texCoord"))
                {
                    b.texCoord = xf.value("texCoord", b.texCoord);
                }
            }
        }
        return b;
    }

    std::vector<uint8_t> DecodeBase64Payload(const std::string& uri)
    {
        const size_t comma = uri.find(',');
        if (comma == std::string::npos) return {};
        static const int kLut[256] = {
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,62,-1,-1,-1,63,
            52,53,54,55,56,57,58,59,60,61,-1,-1,-1,-1,-1,-1,
            -1, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,
            15,16,17,18,19,20,21,22,23,24,25,-1,-1,-1,-1,-1,
            -1,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,
            41,42,43,44,45,46,47,48,49,50,51,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,
            -1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1
        };
        std::vector<uint8_t> out;
        uint32_t val = 0;
        int valb = -8;
        for (size_t i = comma + 1; i < uri.size(); ++i)
        {
            const unsigned char c = static_cast<unsigned char>(uri[i]);
            if (c == '=') break;
            const int d = kLut[c];
            if (d == -1) continue;
            val = (val << 6) + static_cast<uint32_t>(d);
            valb += 6;
            if (valb >= 0)
            {
                out.push_back(static_cast<uint8_t>((val >> valb) & 0xFF));
                valb -= 8;
            }
        }
        return out;
    }

    GlbMeshPrimitive SimplifyPrimitiveForRender(const GlbMeshPrimitive& src, float cellSize, float normalQuantScale = 1.5f, bool allowSubcellRetry = true)
    {
        if (src.vertices.empty() || src.indices.size() < 3) return src;
        const float invC = 1.0f / std::max(cellSize, 1e-5f);

        std::unordered_map<ClusterKey, uint32_t, ClusterHash> vmap;
        vmap.reserve(std::min<size_t>(src.vertices.size(), 262144));
        std::vector<glm::vec3> sumPos;
        std::vector<glm::vec3> sumNrm;
        std::vector<glm::vec2> sumUv0;
        std::vector<glm::vec2> sumUv1;
        std::vector<glm::vec4> sumCol;
        std::vector<uint32_t> counts;
        std::unordered_set<TriKey, TriHash> kept;
        kept.reserve(std::min<size_t>(src.indices.size() / 3, 262144));
        std::vector<uint32_t> remap(src.vertices.size());

        for (size_t i = 0; i < src.vertices.size(); ++i)
        {
            const GlbVertex& v = src.vertices[i];
            const ClusterKey key{
                static_cast<int32_t>(std::lround(v.position.x * invC)),
                static_cast<int32_t>(std::lround(v.position.y * invC)),
                static_cast<int32_t>(std::lround(v.position.z * invC)),
                static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(v.normal.x * normalQuantScale)), -2, 2)),
                static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(v.normal.y * normalQuantScale)), -2, 2)),
                static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(v.normal.z * normalQuantScale)), -2, 2))
            };
            auto it = vmap.find(key);
            if (it == vmap.end())
            {
                const uint32_t nv = static_cast<uint32_t>(sumPos.size());
                vmap[key] = nv;
                sumPos.push_back(v.position);
                sumNrm.push_back(v.normal);
                sumUv0.push_back(v.texCoord0);
                sumUv1.push_back(v.texCoord1);
                sumCol.push_back(v.color0);
                counts.push_back(1);
                remap[i] = nv;
            }
            else
            {
                const uint32_t nv = it->second;
                sumPos[nv] += v.position;
                sumNrm[nv] += v.normal;
                sumUv0[nv] += v.texCoord0;
                sumUv1[nv] += v.texCoord1;
                sumCol[nv] += v.color0;
                ++counts[nv];
                remap[i] = nv;
            }
        }

        GlbMeshPrimitive dst;
        dst.materialIndex = src.materialIndex;
        dst.boundsMin = src.boundsMin;
        dst.boundsMax = src.boundsMax;
        dst.sourceTriangleCount = src.sourceTriangleCount;
        dst.hasTexCoord0 = src.hasTexCoord0;
        dst.hasVertexColors = src.hasVertexColors;

        for (size_t t = 0; t + 2 < src.indices.size(); t += 3)
        {
            const uint32_t a = remap[src.indices[t]];
            const uint32_t b = remap[src.indices[t + 1]];
            const uint32_t c = remap[src.indices[t + 2]];
            if (a != b && b != c && c != a)
            {
                const TriKey tk = CanonicalTri(a, b, c);
                if (kept.insert(tk).second)
                {
                    dst.indices.push_back(tk.a);
                    dst.indices.push_back(tk.b);
                    dst.indices.push_back(tk.c);
                }
            }
        }

        if (dst.indices.empty())
        {
            if (allowSubcellRetry && src.indices.size() > 24)
            {
                const float primDiag = glm::length(src.boundsMax - src.boundsMin);
                const float subCell = std::clamp(primDiag * 0.22f, 1e-4f, cellSize * 0.4f);
                if (primDiag > 1e-4f && subCell < cellSize * 0.9f)
                {
                    return SimplifyPrimitiveForRender(src, subCell, normalQuantScale, false);
                }
            }
            return src;
        }

        dst.vertices.resize(sumPos.size());
        for (size_t i = 0; i < sumPos.size(); ++i)
        {
            const float invCount = 1.0f / static_cast<float>(counts[i]);
            dst.vertices[i].position = sumPos[i] * invCount;
            const float nlen = glm::length(sumNrm[i]);
            dst.vertices[i].normal = (nlen > 1e-6f) ? (sumNrm[i] / nlen) : glm::vec3(0.0f, 1.0f, 0.0f);
            dst.vertices[i].texCoord0 = sumUv0[i] * invCount;
            dst.vertices[i].texCoord1 = sumUv1[i] * invCount;
            dst.vertices[i].color0 = sumCol[i] * invCount;
        }
        ComputeSmoothTangents(dst.vertices, dst.indices, dst.hasTexCoord0);
        return dst;
    }

    bool LoadGlbInternal(const std::filesystem::path& path, LoadedGlbModel& out, bool renderLod)
    {
        out = LoadedGlbModel{};
        RawGlbChunks raw;
        if (!ReadGlbFileAndJson(path, raw)) return false;

        const auto& gltf = raw.gltf;
        const auto& accessors = gltf["accessors"];
        const auto& views = gltf["bufferViews"];
        const bool flipX = raw.flipX;

        auto vec3Acc = [&](int idx, std::vector<glm::vec3>& o)
        {
            return ReadVec3Accessor(accessors, views, raw.binPtr, raw.binLen, idx, o);
        };
        auto idxAcc = [&](int idx, std::vector<uint32_t>& o)
        {
            return ReadIndexAccessor(accessors, views, raw.binPtr, raw.binLen, idx, o);
        };

        glm::vec3 mn(std::numeric_limits<float>::max()), mx(-std::numeric_limits<float>::max());
        auto resolveBaseColor = [&](const nlohmann::json& prim) -> glm::vec4
        {
            glm::vec4 baseColor{ 0.62f, 0.66f, 0.72f, 1.0f };
            if (prim.contains("material") && gltf.contains("materials"))
            {
                const int mi = prim.value("material", -1);
                if (mi >= 0 && mi < static_cast<int>(gltf["materials"].size()))
                {
                    const auto& mat = gltf["materials"][mi];
                    if (mat.contains("pbrMetallicRoughness") && mat["pbrMetallicRoughness"].contains("baseColorFactor"))
                    {
                        const auto& b = mat["pbrMetallicRoughness"]["baseColorFactor"];
                        if (b.is_array() && b.size() >= 4)
                        {
                            baseColor = { b[0].get<float>(), b[1].get<float>(), b[2].get<float>(), b[3].get<float>() };
                        }
                    }
                }
            }
            return baseColor;
        };

        std::vector<NodeTraversalItem> placements;
        CollectNodePlacements(gltf, placements);

        const size_t meshCount = gltf["meshes"].size();
        std::vector<size_t> meshUseCount(meshCount, 0);
        std::vector<float> meshMaxScale(meshCount, 0.0f);
        for (const auto& pl : placements)
        {
            if (pl.meshIdx >= 0 && static_cast<size_t>(pl.meshIdx) < meshCount)
            {
                ++meshUseCount[pl.meshIdx];
                const float sx = glm::length(glm::vec3(pl.world[0]));
                const float sy = glm::length(glm::vec3(pl.world[1]));
                const float sz = glm::length(glm::vec3(pl.world[2]));
                meshMaxScale[pl.meshIdx] = std::max(meshMaxScale[pl.meshIdx], std::max({ sx, sy, sz }));
            }
        }

        size_t estInstancedTris = 0;
        if (renderLod)
        {
            for (size_t mi = 0; mi < meshCount; ++mi)
            {
                if (meshUseCount[mi] == 0) continue;
                const auto& mesh = gltf["meshes"][mi];
                if (!mesh.contains("primitives")) continue;
                size_t mtris = 0;
                for (const auto& prim : mesh["primitives"])
                {
                    if (!prim.contains("attributes") || !prim["attributes"].contains("POSITION")) continue;
                    const int pi = prim["attributes"].value("POSITION", -1);
                    const int ii = prim.contains("indices") ? prim.value("indices", -1) : -1;
                    if (ii >= 0 && ii < static_cast<int>(accessors.size()))
                        mtris += accessors[ii].value("count", 0u) / 3;
                    else if (pi >= 0 && pi < static_cast<int>(accessors.size()))
                        mtris += accessors[pi].value("count", 0u) / 3;
                }
                estInstancedTris += mtris * meshUseCount[mi];
            }
        }

        if (renderLod && estInstancedTris >= 25000)
        {
            std::vector<std::vector<GlbSubMesh>> lodCache(meshCount);
            std::vector<bool> lodReady(meshCount, false);

            for (size_t mi = 0; mi < meshCount; ++mi)
            {
                if (meshUseCount[mi] == 0) continue;
                const auto& mesh = gltf["meshes"][mi];
                if (!mesh.contains("primitives")) continue;

                glm::vec3 lmn(std::numeric_limits<float>::max()), lmx(-std::numeric_limits<float>::max());
                size_t totalMeshTris = 0;
                std::unordered_map<ColorKey, std::vector<GlbSubMesh>, ColorHash> byColor;
                std::vector<ColorKey> colorOrder;

                for (const auto& prim : mesh["primitives"])
                {
                    if (!prim.contains("attributes") || !prim["attributes"].contains("POSITION")) continue;
                    GlbSubMesh primRaw;
                    if (!vec3Acc(prim["attributes"].value("POSITION", -1), primRaw.positions) || primRaw.positions.empty()) continue;
                    if (!prim["attributes"].contains("NORMAL") ||
                        !vec3Acc(prim["attributes"].value("NORMAL", -1), primRaw.normals) ||
                        primRaw.normals.size() != primRaw.positions.size())
                    {
                        primRaw.normals.assign(primRaw.positions.size(), { 0, 1, 0 });
                    }
                    if (prim.contains("indices"))
                    {
                        if (!idxAcc(prim.value("indices", -1), primRaw.indices) || primRaw.indices.empty()) continue;
                    }
                    else
                    {
                        primRaw.indices.resize(primRaw.positions.size());
                        for (uint32_t i = 0; i < primRaw.positions.size(); ++i) primRaw.indices[i] = i;
                    }
                    primRaw.baseColor = resolveBaseColor(prim);
                    for (const auto& p : primRaw.positions) { lmn = glm::min(lmn, p); lmx = glm::max(lmx, p); }
                    totalMeshTris += primRaw.indices.size() / 3;
                    const ColorKey ck = MakeColorKey(primRaw.baseColor);
                    if (!byColor.count(ck)) colorOrder.push_back(ck);
                    byColor[ck].push_back(std::move(primRaw));
                }
                if (totalMeshTris == 0) continue;

                const float diag = glm::length(lmx - lmn) * std::max(meshMaxScale[mi], 1e-4f);
                lodReady[mi] = true;
                if (diag < 0.04f) continue;

                const bool decimate = (totalMeshTris > 200);
                const float divs = (meshUseCount[mi] >= 8 || totalMeshTris > 6000) ? 12.0f : 20.0f;
                const float localDiag = glm::length(lmx - lmn);
                const float scale = std::max(meshMaxScale[mi], 1e-4f);
                const float cell = std::clamp(localDiag / divs, 0.018f / scale, 0.030f / scale);
                const float invC = 1.0f / std::max(cell, 1e-5f);

                for (const ColorKey& ck : colorOrder)
                {
                    const auto& prims = byColor[ck];
                    GlbSubMesh outSub;
                    outSub.baseColor = prims[0].baseColor;

                    if (!decimate)
                    {
                        for (const auto& p : prims)
                        {
                            const uint32_t base = static_cast<uint32_t>(outSub.positions.size());
                            outSub.positions.insert(outSub.positions.end(), p.positions.begin(), p.positions.end());
                            outSub.normals.insert(outSub.normals.end(), p.normals.begin(), p.normals.end());
                            for (uint32_t idx : p.indices) outSub.indices.push_back(base + idx);
                        }
                    }
                    else
                    {
                        std::unordered_map<ClusterKey, uint32_t, ClusterHash> vmap;
                        std::vector<glm::vec3> sumPos;
                        std::vector<glm::vec3> sumNrm;
                        std::vector<uint32_t> counts;
                        std::unordered_set<TriKey, TriHash> kept;
                        std::vector<uint32_t> remap;

                        for (const auto& p : prims)
                        {
                            remap.resize(p.positions.size());
                            for (size_t i = 0; i < p.positions.size(); ++i)
                            {
                                const glm::vec3& pos = p.positions[i];
                                const glm::vec3& nrm = p.normals[i];
                                const ClusterKey key{
                                    static_cast<int32_t>(std::lround(pos.x * invC)),
                                    static_cast<int32_t>(std::lround(pos.y * invC)),
                                    static_cast<int32_t>(std::lround(pos.z * invC)),
                                    static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(nrm.x * 1.5f)), -2, 2)),
                                    static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(nrm.y * 1.5f)), -2, 2)),
                                    static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(nrm.z * 1.5f)), -2, 2))
                                };
                                auto it = vmap.find(key);
                                if (it == vmap.end())
                                {
                                    const uint32_t nv = static_cast<uint32_t>(sumPos.size());
                                    vmap[key] = nv;
                                    sumPos.push_back(pos);
                                    sumNrm.push_back(nrm);
                                    counts.push_back(1);
                                    remap[i] = nv;
                                }
                                else
                                {
                                    const uint32_t nv = it->second;
                                    sumPos[nv] += pos;
                                    sumNrm[nv] += nrm;
                                    ++counts[nv];
                                    remap[i] = nv;
                                }
                            }
                            for (size_t t = 0; t + 2 < p.indices.size(); t += 3)
                            {
                                const uint32_t a = remap[p.indices[t]];
                                const uint32_t b = remap[p.indices[t + 1]];
                                const uint32_t c = remap[p.indices[t + 2]];
                                if (a != b && b != c && c != a)
                                {
                                    const TriKey tk = CanonicalTri(a, b, c);
                                    if (kept.insert(tk).second)
                                    {
                                        outSub.indices.push_back(tk.a);
                                        outSub.indices.push_back(tk.b);
                                        outSub.indices.push_back(tk.c);
                                    }
                                }
                            }
                        }
                        outSub.positions.resize(sumPos.size());
                        outSub.normals.resize(sumNrm.size());
                        for (size_t i = 0; i < sumPos.size(); ++i)
                        {
                            outSub.positions[i] = sumPos[i] / static_cast<float>(counts[i]);
                            const float nlen = glm::length(sumNrm[i]);
                            outSub.normals[i] = (nlen > 1e-6f) ? (sumNrm[i] / nlen) : glm::vec3(0.0f, 1.0f, 0.0f);
                        }
                    }
                    if (!outSub.indices.empty())
                    {
                        lodCache[mi].push_back(std::move(outSub));
                    }
                }
            }

            for (const auto& pl : placements)
            {
                if (pl.meshIdx < 0 || static_cast<size_t>(pl.meshIdx) >= meshCount) continue;
                if (!lodReady[pl.meshIdx]) continue;
                const glm::mat3 m3(pl.world);
                if (std::abs(glm::determinant(m3)) < 1e-12f) continue;
                const glm::mat3 normalMat = glm::transpose(glm::inverse(m3));
                for (const auto& src : lodCache[pl.meshIdx])
                {
                    GlbSubMesh inst;
                    inst.baseColor = src.baseColor;
                    inst.positions.resize(src.positions.size());
                    inst.normals.resize(src.normals.size());
                    inst.indices = src.indices;
                    for (size_t i = 0; i < src.positions.size(); ++i)
                    {
                        glm::vec3 pos = glm::vec3(pl.world * glm::vec4(src.positions[i], 1.0f));
                        glm::vec3 nrm = glm::normalize(normalMat * src.normals[i]);
                        if (flipX) { pos.x = -pos.x; nrm.x = -nrm.x; }
                        inst.positions[i] = pos;
                        inst.normals[i] = nrm;
                        mn = glm::min(mn, pos);
                        mx = glm::max(mx, pos);
                    }
                    if (flipX)
                    {
                        for (size_t i = 0; i + 2 < inst.indices.size(); i += 3)
                            std::swap(inst.indices[i + 1], inst.indices[i + 2]);
                    }
                    out.subMeshes.push_back(std::move(inst));
                }
            }
        }
        else
        {
            auto addMesh = [&](int meshIdx, const glm::mat4& world)
            {
                if (meshIdx < 0 || meshIdx >= static_cast<int>(gltf["meshes"].size())) return;
                const auto& mesh = gltf["meshes"][meshIdx];
                if (!mesh.contains("primitives")) return;
                const glm::mat3 m3(world);
                if (std::abs(glm::determinant(m3)) < 1e-12f) return;
                const glm::mat3 normalMat = glm::transpose(glm::inverse(m3));
                for (const auto& prim : mesh["primitives"])
                {
                    if (!prim.contains("attributes") || !prim["attributes"].contains("POSITION")) continue;
                    GlbSubMesh sub;
                    if (!vec3Acc(prim["attributes"].value("POSITION", -1), sub.positions) || sub.positions.empty()) continue;
                    if (!prim["attributes"].contains("NORMAL") ||
                        !vec3Acc(prim["attributes"].value("NORMAL", -1), sub.normals) ||
                        sub.normals.size() != sub.positions.size())
                    {
                        sub.normals.assign(sub.positions.size(), { 0, 1, 0 });
                    }
                    if (prim.contains("indices"))
                    {
                        if (!idxAcc(prim.value("indices", -1), sub.indices) || sub.indices.empty()) continue;
                    }
                    else
                    {
                        sub.indices.resize(sub.positions.size());
                        for (uint32_t i = 0; i < sub.positions.size(); ++i) sub.indices[i] = i;
                    }
                    for (auto& pos : sub.positions) pos = glm::vec3(world * glm::vec4(pos, 1.0f));
                    for (auto& n : sub.normals) n = glm::normalize(normalMat * n);
                    if (flipX)
                    {
                        for (auto& pos : sub.positions) pos.x = -pos.x;
                        for (auto& n : sub.normals) n.x = -n.x;
                        for (size_t i = 0; i + 2 < sub.indices.size(); i += 3) std::swap(sub.indices[i + 1], sub.indices[i + 2]);
                    }
                    sub.baseColor = resolveBaseColor(prim);
                    for (const auto& pos : sub.positions) { mn = glm::min(mn, pos); mx = glm::max(mx, pos); }
                    out.subMeshes.push_back(std::move(sub));
                }
            };
            for (const auto& pl : placements) addMesh(pl.meshIdx, pl.world);
        }

        if (out.subMeshes.empty()) return false;

        {
            std::vector<GlbSubMesh> merged;
            std::unordered_map<ColorKey, size_t, ColorHash> byColor;
            std::vector<size_t> vertCounts, idxCounts;
            for (const auto& sub : out.subMeshes)
            {
                const ColorKey key = MakeColorKey(sub.baseColor);
                auto it = byColor.find(key);
                size_t dst;
                if (it == byColor.end())
                {
                    dst = merged.size();
                    byColor[key] = dst;
                    merged.push_back(GlbSubMesh{});
                    merged.back().baseColor = sub.baseColor;
                    vertCounts.push_back(0);
                    idxCounts.push_back(0);
                }
                else
                {
                    dst = it->second;
                }
                vertCounts[dst] += sub.positions.size();
                idxCounts[dst] += sub.indices.size();
            }
            for (size_t i = 0; i < merged.size(); ++i)
            {
                merged[i].positions.reserve(vertCounts[i]);
                merged[i].normals.reserve(vertCounts[i]);
                merged[i].indices.reserve(idxCounts[i]);
            }
            for (const auto& sub : out.subMeshes)
            {
                const ColorKey key = MakeColorKey(sub.baseColor);
                GlbSubMesh& m = merged[byColor[key]];
                const uint32_t base = static_cast<uint32_t>(m.positions.size());
                m.positions.insert(m.positions.end(), sub.positions.begin(), sub.positions.end());
                m.normals.insert(m.normals.end(), sub.normals.begin(), sub.normals.end());
                for (uint32_t i : sub.indices) m.indices.push_back(base + i);
            }
            out.subMeshes = std::move(merged);
        }
        out.boundsMin = mn;
        out.boundsMax = mx;
        return true;
    }
} // namespace

bool LoadGlbModel(const std::filesystem::path& path, LoadedGlbModel& out)
{
    return LoadGlbInternal(path, out, false);
}

bool LoadGlbForRender(const std::filesystem::path& path, LoadedGlbModel& out)
{
    return LoadGlbInternal(path, out, true);
}

bool LoadGlbPbrScene(const std::filesystem::path& path, GlbPbrScene& outScene, bool enableRenderLod)
{
    outScene = GlbPbrScene{};
    outScene.sourcePath = path.string();

    RawGlbChunks raw;
    if (!ReadGlbFileAndJson(path, raw)) return false;

    const auto& gltf = raw.gltf;
    const auto& accessors = gltf["accessors"];
    const auto& views = gltf["bufferViews"];

    outScene.generator = raw.generator;
    outScene.isOnshape = raw.isOnshape;
    outScene.flippedX = raw.flipX;

    // 1. Decode embedded images once
    struct DecodedImg
    {
        int width = 0;
        int height = 0;
        std::vector<uint8_t> rgba8;
        std::string name;
    };
    std::vector<DecodedImg> decodedImages;
    if (gltf.contains("images") && gltf["images"].is_array())
    {
        decodedImages.resize(gltf["images"].size());
        for (size_t i = 0; i < gltf["images"].size(); ++i)
        {
            const auto& img = gltf["images"][i];
            decodedImages[i].name = img.value("name", "");
            const uint8_t* srcBytes = nullptr;
            size_t srcLen = 0;
            std::vector<uint8_t> uriBytes;

            if (img.contains("bufferView"))
            {
                const int bv = img.value("bufferView", -1);
                if (bv >= 0 && bv < static_cast<int>(views.size()))
                {
                    const size_t off = views[bv].value("byteOffset", 0u);
                    const size_t len = views[bv].value("byteLength", 0u);
                    if (off + len <= raw.binLen)
                    {
                        srcBytes = raw.binPtr + off;
                        srcLen = len;
                    }
                }
            }
            else if (img.contains("uri") && img["uri"].is_string())
            {
                const std::string uri = img["uri"].get<std::string>();
                if (uri.rfind("data:", 0) == 0)
                {
                    uriBytes = DecodeBase64Payload(uri);
                    if (!uriBytes.empty())
                    {
                        srcBytes = uriBytes.data();
                        srcLen = uriBytes.size();
                    }
                }
            }

            if (srcBytes && srcLen > 0)
            {
                int w = 0, h = 0, ch = 0;
                stbi_uc* pixels = stbi_load_from_memory(srcBytes, static_cast<int>(srcLen), &w, &h, &ch, 4);
                if (pixels && w > 0 && h > 0)
                {
                    decodedImages[i].width = w;
                    decodedImages[i].height = h;
                    decodedImages[i].rgba8.assign(pixels, pixels + static_cast<size_t>(w) * static_cast<size_t>(h) * 4);
                    stbi_image_free(pixels);
                }
            }
        }
    }

    // 2. Parse samplers & textures
    std::vector<GlbSamplerDesc> samplers;
    if (gltf.contains("samplers") && gltf["samplers"].is_array())
    {
        for (const auto& s : gltf["samplers"])
        {
            GlbSamplerDesc sd;
            sd.minFilter = s.value("minFilter", 9987);
            sd.magFilter = s.value("magFilter", 9729);
            sd.wrapS = s.value("wrapS", 10497);
            sd.wrapT = s.value("wrapT", 10497);
            samplers.push_back(sd);
        }
    }

    if (gltf.contains("textures") && gltf["textures"].is_array())
    {
        outScene.textures.resize(gltf["textures"].size());
        for (size_t i = 0; i < gltf["textures"].size(); ++i)
        {
            const auto& t = gltf["textures"][i];
            GlbTextureData& td = outScene.textures[i];
            td.name = t.value("name", "");
            const int sampIdx = t.value("sampler", -1);
            if (sampIdx >= 0 && sampIdx < static_cast<int>(samplers.size()))
            {
                td.sampler = samplers[sampIdx];
            }
            const int imgIdx = t.value("source", -1);
            if (imgIdx >= 0 && imgIdx < static_cast<int>(decodedImages.size()))
            {
                td.width = decodedImages[imgIdx].width;
                td.height = decodedImages[imgIdx].height;
                td.rgba8 = decodedImages[imgIdx].rgba8;
                if (td.name.empty()) td.name = decodedImages[imgIdx].name;
            }
        }
    }

    // 3. Parse materials + KHR extensions
    if (gltf.contains("materials") && gltf["materials"].is_array())
    {
        outScene.materials.reserve(gltf["materials"].size());
        for (size_t mi = 0; mi < gltf["materials"].size(); ++mi)
        {
            const auto& mat = gltf["materials"][mi];
            GlbMaterialDesc desc;
            desc.name = mat.value("name", "");
            if (desc.name.empty()) desc.name = "material_" + std::to_string(mi);
            desc.doubleSided = mat.value("doubleSided", false);
            desc.alphaCutoff = mat.value("alphaCutoff", 0.5f);

            const std::string alphaStr = mat.value("alphaMode", "OPAQUE");
            if (alphaStr == "MASK") desc.alphaMode = GlbAlphaMode::Mask;
            else if (alphaStr == "BLEND") desc.alphaMode = GlbAlphaMode::Blend;
            else desc.alphaMode = GlbAlphaMode::Opaque;

            if (mat.contains("pbrMetallicRoughness") && mat["pbrMetallicRoughness"].is_object())
            {
                const auto& pbr = mat["pbrMetallicRoughness"];
                if (pbr.contains("baseColorFactor") && pbr["baseColorFactor"].is_array() && pbr["baseColorFactor"].size() >= 4)
                {
                    const auto& b = pbr["baseColorFactor"];
                    desc.baseColorFactor = { b[0].get<float>(), b[1].get<float>(), b[2].get<float>(), b[3].get<float>() };
                }
                else
                {
                    desc.baseColorFactor = glm::vec4(1.0f);
                }
                desc.metallicFactor = pbr.value("metallicFactor", 1.0f);
                desc.roughnessFactor = pbr.value("roughnessFactor", 1.0f);
                desc.baseColorTexture = ParseTextureBinding(pbr, "baseColorTexture");
                desc.metallicRoughnessTexture = ParseTextureBinding(pbr, "metallicRoughnessTexture");
            }
            else
            {
                desc.baseColorFactor = glm::vec4(1.0f);
            }

            desc.normalTexture = ParseTextureBinding(mat, "normalTexture");
            if (mat.contains("normalTexture") && mat["normalTexture"].is_object())
            {
                desc.normalScale = mat["normalTexture"].value("scale", 1.0f);
            }
            desc.occlusionTexture = ParseTextureBinding(mat, "occlusionTexture");
            if (mat.contains("occlusionTexture") && mat["occlusionTexture"].is_object())
            {
                desc.occlusionStrength = mat["occlusionTexture"].value("strength", 1.0f);
            }
            desc.emissiveTexture = ParseTextureBinding(mat, "emissiveTexture");
            if (mat.contains("emissiveFactor") && mat["emissiveFactor"].is_array() && mat["emissiveFactor"].size() >= 3)
            {
                const auto& e = mat["emissiveFactor"];
                desc.emissiveFactor = { e[0].get<float>(), e[1].get<float>(), e[2].get<float>() };
            }

            if (mat.contains("extensions") && mat["extensions"].is_object())
            {
                const auto& ext = mat["extensions"];
                if (ext.contains("KHR_materials_clearcoat") && ext["KHR_materials_clearcoat"].is_object())
                {
                    const auto& cc = ext["KHR_materials_clearcoat"];
                    desc.hasClearcoat = true;
                    desc.clearcoatFactor = cc.value("clearcoatFactor", 0.0f);
                    desc.clearcoatRoughnessFactor = cc.value("clearcoatRoughnessFactor", 0.0f);
                    desc.clearcoatTexture = ParseTextureBinding(cc, "clearcoatTexture");
                    desc.clearcoatRoughnessTexture = ParseTextureBinding(cc, "clearcoatRoughnessTexture");
                    desc.clearcoatNormalTexture = ParseTextureBinding(cc, "clearcoatNormalTexture");
                }
                if (ext.contains("KHR_materials_emissive_strength") && ext["KHR_materials_emissive_strength"].is_object())
                {
                    desc.emissiveStrength = ext["KHR_materials_emissive_strength"].value("emissiveStrength", 1.0f);
                }
                if (ext.contains("KHR_materials_unlit"))
                {
                    desc.unlit = true;
                }
                if (ext.contains("KHR_materials_ior") && ext["KHR_materials_ior"].is_object())
                {
                    desc.ior = ext["KHR_materials_ior"].value("ior", 1.5f);
                }
                if (ext.contains("KHR_materials_specular") && ext["KHR_materials_specular"].is_object())
                {
                    const auto& sp = ext["KHR_materials_specular"];
                    desc.specularFactor = sp.value("specularFactor", 1.0f);
                    if (sp.contains("specularColorFactor") && sp["specularColorFactor"].is_array() && sp["specularColorFactor"].size() >= 3)
                    {
                        desc.specularColorFactor = {
                            sp["specularColorFactor"][0].get<float>(),
                            sp["specularColorFactor"][1].get<float>(),
                            sp["specularColorFactor"][2].get<float>()
                        };
                    }
                    desc.specularTexture = ParseTextureBinding(sp, "specularTexture");
                    desc.specularColorTexture = ParseTextureBinding(sp, "specularColorTexture");
                }
            }

            // Mark linear/sRGB color spaces on bound textures
            auto markLinear = [&](const GlbTextureBinding& b)
            {
                if (b.textureIndex >= 0 && b.textureIndex < static_cast<int>(outScene.textures.size()))
                {
                    outScene.textures[b.textureIndex].srgb = false;
                }
            };
            markLinear(desc.metallicRoughnessTexture);
            markLinear(desc.normalTexture);
            markLinear(desc.occlusionTexture);
            markLinear(desc.clearcoatTexture);
            markLinear(desc.clearcoatRoughnessTexture);
            markLinear(desc.clearcoatNormalTexture);
            markLinear(desc.specularTexture);

            desc.isInvisibleHelper = (desc.alphaMode == GlbAlphaMode::Blend && desc.baseColorFactor.a <= 0.001f);
            outScene.materials.push_back(std::move(desc));
        }
    }
    if (outScene.materials.empty())
    {
        GlbMaterialDesc defMat;
        defMat.name = path.stem().string();
        if (defMat.name.empty()) defMat.name = "default_material";
        outScene.materials.push_back(defMat);
    }

    // 4. Collect node placements (preserving hierarchy transforms & node names without duplicating meshes)
    std::vector<NodeTraversalItem> placements;
    CollectNodePlacements(gltf, placements);

    const size_t meshCount = gltf["meshes"].size();
    std::vector<size_t> meshUseCount(meshCount, 0);
    std::vector<float> meshMaxScale(meshCount, 0.0f);
    for (const auto& pl : placements)
    {
        if (pl.meshIdx >= 0 && static_cast<size_t>(pl.meshIdx) < meshCount)
        {
            ++meshUseCount[pl.meshIdx];
            const float sx = glm::length(glm::vec3(pl.world[0]));
            const float sy = glm::length(glm::vec3(pl.world[1]));
            const float sz = glm::length(glm::vec3(pl.world[2]));
            meshMaxScale[pl.meshIdx] = std::max(meshMaxScale[pl.meshIdx], std::max({ sx, sy, sz }));
        }
    }

    size_t estInstancedTris = 0;
    for (size_t mi = 0; mi < meshCount; ++mi)
    {
        if (meshUseCount[mi] == 0) continue;
        const auto& mesh = gltf["meshes"][mi];
        if (!mesh.contains("primitives")) continue;
        size_t mtris = 0;
        for (const auto& prim : mesh["primitives"])
        {
            if (!prim.contains("attributes") || !prim["attributes"].contains("POSITION")) continue;
            const int pi = prim["attributes"].value("POSITION", -1);
            const int ii = prim.contains("indices") ? prim.value("indices", -1) : -1;
            if (ii >= 0 && ii < static_cast<int>(accessors.size()))
                mtris += accessors[ii].value("count", 0u) / 3;
            else if (pi >= 0 && pi < static_cast<int>(accessors.size()))
                mtris += accessors[pi].value("count", 0u) / 3;
        }
        estInstancedTris += mtris * meshUseCount[mi];
    }

    // 5. Parse unique meshes & primitives once, compute robust bounds from full geometry
    outScene.meshes.resize(meshCount);
    std::vector<bool> meshVisible(meshCount, false);

    std::vector<glm::vec3> tmpPos;
    std::vector<glm::vec3> tmpNrm;
    std::vector<glm::vec2> tmpUv0;
    std::vector<glm::vec2> tmpUv1;
    std::vector<glm::vec4> tmpTan;
    std::vector<glm::vec4> tmpCol;
    std::vector<uint32_t> tmpIdx;

    std::vector<glm::vec3> fullMeshMin(meshCount, glm::vec3(std::numeric_limits<float>::max()));
    std::vector<glm::vec3> fullMeshMax(meshCount, glm::vec3(-std::numeric_limits<float>::max()));

    // Keep lightweight pre-LOD full-detail triangle samples for ComputeRobustGlbBounds
    struct RawTriSample { glm::vec3 a, b, c; };
    std::vector<std::vector<RawTriSample>> rawSamplesPerMesh(meshCount);
    std::vector<GlbSamplePoint> boundSamples;
    const size_t sampleStride = std::max<size_t>(1, estInstancedTris / 300000);
    size_t seenTris = 0;

    for (size_t mi = 0; mi < meshCount; ++mi)
    {
        if (meshUseCount[mi] == 0) continue;
        const auto& meshJson = gltf["meshes"][mi];
        GlbMeshData& meshOut = outScene.meshes[mi];
        meshOut.name = meshJson.value("name", "");
        if (!meshJson.contains("primitives")) continue;

        size_t totalMeshTris = 0;
        std::vector<GlbMeshPrimitive> rawPrims;

        for (const auto& primJson : meshJson["primitives"])
        {
            if (!primJson.contains("attributes") || !primJson["attributes"].contains("POSITION")) continue;
            const auto& attrs = primJson["attributes"];
            if (!ReadVec3Accessor(accessors, views, raw.binPtr, raw.binLen, attrs.value("POSITION", -1), tmpPos) || tmpPos.empty())
                continue;

            const bool hasNrm = attrs.contains("NORMAL")
                && ReadVec3Accessor(accessors, views, raw.binPtr, raw.binLen, attrs.value("NORMAL", -1), tmpNrm)
                && tmpNrm.size() == tmpPos.size();
            const bool hasUv0 = attrs.contains("TEXCOORD_0")
                && ReadVec2Accessor(accessors, views, raw.binPtr, raw.binLen, attrs.value("TEXCOORD_0", -1), tmpUv0)
                && tmpUv0.size() == tmpPos.size();
            const bool hasUv1 = attrs.contains("TEXCOORD_1")
                && ReadVec2Accessor(accessors, views, raw.binPtr, raw.binLen, attrs.value("TEXCOORD_1", -1), tmpUv1)
                && tmpUv1.size() == tmpPos.size();
            const bool hasTan = attrs.contains("TANGENT")
                && ReadVec4OrVec3ColorAccessor(accessors, views, raw.binPtr, raw.binLen, attrs.value("TANGENT", -1), tmpTan, true)
                && tmpTan.size() == tmpPos.size();
            const bool hasCol = attrs.contains("COLOR_0")
                && ReadVec4OrVec3ColorAccessor(accessors, views, raw.binPtr, raw.binLen, attrs.value("COLOR_0", -1), tmpCol, false)
                && tmpCol.size() == tmpPos.size();

            if (primJson.contains("indices"))
            {
                if (!ReadIndexAccessor(accessors, views, raw.binPtr, raw.binLen, primJson.value("indices", -1), tmpIdx) || tmpIdx.empty())
                    continue;
            }
            else
            {
                tmpIdx.resize(tmpPos.size());
                for (uint32_t i = 0; i < tmpPos.size(); ++i) tmpIdx[i] = i;
            }

            GlbMeshPrimitive p;
            p.materialIndex = primJson.contains("material")
                ? std::clamp(primJson.value("material", 0), 0, static_cast<int>(outScene.materials.size()) - 1)
                : 0;
            p.hasTexCoord0 = hasUv0;
            p.hasVertexColors = hasCol;
            p.sourceTriangleCount = tmpIdx.size() / 3;
            p.vertices.resize(tmpPos.size());
            p.indices = std::move(tmpIdx);

            glm::vec3 pMin(std::numeric_limits<float>::max()), pMax(-std::numeric_limits<float>::max());
            for (size_t vi = 0; vi < tmpPos.size(); ++vi)
            {
                GlbVertex& v = p.vertices[vi];
                v.position = tmpPos[vi];
                v.normal = hasNrm ? tmpNrm[vi] : glm::vec3(0.0f, 1.0f, 0.0f);
                v.texCoord0 = hasUv0 ? tmpUv0[vi] : glm::vec2(0.0f);
                v.texCoord1 = hasUv1 ? tmpUv1[vi] : glm::vec2(0.0f);
                v.color0 = hasCol ? tmpCol[vi] : glm::vec4(1.0f);
                if (hasTan) v.tangent = tmpTan[vi];

                if (raw.flipX)
                {
                    v.position.x = -v.position.x;
                    v.normal.x = -v.normal.x;
                    if (hasTan)
                    {
                        v.tangent.x = -v.tangent.x;
                        v.tangent.w = -v.tangent.w;
                    }
                }
                pMin = glm::min(pMin, v.position);
                pMax = glm::max(pMax, v.position);
            }

            if (raw.flipX)
            {
                for (size_t i = 0; i + 2 < p.indices.size(); i += 3)
                {
                    std::swap(p.indices[i + 1], p.indices[i + 2]);
                }
            }

            if (!hasTan)
            {
                ComputeSmoothTangents(p.vertices, p.indices, hasUv0);
            }

            p.boundsMin = pMin;
            p.boundsMax = pMax;
            fullMeshMin[mi] = glm::min(fullMeshMin[mi], pMin);
            fullMeshMax[mi] = glm::max(fullMeshMax[mi], pMax);
            totalMeshTris += p.sourceTriangleCount;
            if (meshUseCount[mi] > 0)
            {
                auto& meshSamples = rawSamplesPerMesh[mi];
                for (size_t ti = 0; ti + 2 < p.indices.size(); ti += 3)
                {
                    if (seenTris++ % sampleStride != 0) continue;
                    meshSamples.push_back({
                        p.vertices[p.indices[ti]].position,
                        p.vertices[p.indices[ti + 1]].position,
                        p.vertices[p.indices[ti + 2]].position
                    });
                }
            }
            rawPrims.push_back(std::move(p));
        }

        if (rawPrims.empty()) continue;

        const float scale = std::max(meshMaxScale[mi], 1e-4f);
        const float localDiag = glm::length(fullMeshMax[mi] - fullMeshMin[mi]);
        const float worldDiag = localDiag * scale;

        // Drop microscopic fasteners (< 6 cm) on giant multi-part assemblies
        if (enableRenderLod && estInstancedTris >= 25000 && meshCount > 8 && worldDiag < 0.06f)
        {
            continue;
        }

        meshVisible[mi] = true;
        const bool isLargeAssembly = (meshCount > 8 && estInstancedTris >= 25000);
        const bool shouldSimplifySingleMassive = (enableRenderLod && totalMeshTris > 60000 && !isLargeAssembly);
        const bool shouldSimplifyAssembly = (enableRenderLod && isLargeAssembly && totalMeshTris > 80);

        // CAD exports frequently split one body/color into hundreds of tiny face primitives sharing 1 material.
        // Weld same-material primitives before simplifying so adjacent faces merge cleanly without sub-cell fallbacks.
        if (shouldSimplifyAssembly && rawPrims.size() > 20)
        {
            std::unordered_map<int, size_t> matToGroup;
            struct GroupSize { size_t verts = 0; size_t indices = 0; };
            std::vector<GroupSize> groupSizes;
            std::vector<GlbMeshPrimitive> mergedPrims;
            for (const auto& p : rawPrims)
            {
                auto [it, inserted] = matToGroup.emplace(p.materialIndex, groupSizes.size());
                if (inserted) groupSizes.push_back({});
                groupSizes[it->second].verts += p.vertices.size();
                groupSizes[it->second].indices += p.indices.size();
            }
            mergedPrims.resize(groupSizes.size());
            for (size_t gi = 0; gi < groupSizes.size(); ++gi)
            {
                mergedPrims[gi].vertices.reserve(groupSizes[gi].verts);
                mergedPrims[gi].indices.reserve(groupSizes[gi].indices);
                mergedPrims[gi].boundsMin = glm::vec3(std::numeric_limits<float>::max());
                mergedPrims[gi].boundsMax = glm::vec3(-std::numeric_limits<float>::max());
            }
            for (const auto& p : rawPrims)
            {
                auto& dst = mergedPrims[matToGroup[p.materialIndex]];
                dst.materialIndex = p.materialIndex;
                dst.boundsMin = glm::min(dst.boundsMin, p.boundsMin);
                dst.boundsMax = glm::max(dst.boundsMax, p.boundsMax);
                dst.sourceTriangleCount += p.sourceTriangleCount;
                dst.hasTexCoord0 = dst.hasTexCoord0 || p.hasTexCoord0;
                dst.hasVertexColors = dst.hasVertexColors || p.hasVertexColors;
                const uint32_t base = static_cast<uint32_t>(dst.vertices.size());
                dst.vertices.insert(dst.vertices.end(), p.vertices.begin(), p.vertices.end());
                for (uint32_t idx : p.indices) dst.indices.push_back(base + idx);
            }
            rawPrims = std::move(mergedPrims);
        }

        for (size_t pi = 0; pi < rawPrims.size(); ++pi)
        {
            auto& prim = rawPrims[pi];
            if (shouldSimplifyAssembly)
            {
                const float primWorldDiag = glm::length(prim.boundsMax - prim.boundsMin) * scale;
                if (rawPrims.size() > 4 && estInstancedTris >= 100000 && primWorldDiag < 0.025f
                    && !(meshOut.primitives.empty() && pi + 1 == rawPrims.size()))
                {
                    continue;
                }
                const float divs = (meshUseCount[mi] >= 8 || totalMeshTris > 6000) ? 12.0f : 20.0f;
                const float cell = std::clamp(localDiag / divs, 0.018f / scale, 0.030f / scale);
                const float nq = (meshUseCount[mi] >= 4 || totalMeshTris > 1500) ? 0.78f : 1.05f;
                prim = SimplifyPrimitiveForRender(prim, cell, nq);
            }
            else if (shouldSimplifySingleMassive)
            {
                // Preserve crisp robot mechanisms, wheels, and gears while keeping massive CAD exports fast
                const float divs = (totalMeshTris > 500000) ? 105.0f : 180.0f;
                const float minCell = (totalMeshTris > 500000) ? 0.008f : 0.005f;
                const float maxCell = (totalMeshTris > 500000) ? 0.011f : 0.008f;
                const float nq = 1.05f;
                const float cell = std::clamp(localDiag / divs, minCell / scale, maxCell / scale);
                prim = SimplifyPrimitiveForRender(prim, cell, nq);
            }

            outScene.totalUniqueTriangles += prim.indices.size() / 3;
            meshOut.primitives.push_back(std::move(prim));
        }
    }

    // 6. Build instanced placements and compute exact world bounds + robust bounds
    glm::vec3 sceneMin(std::numeric_limits<float>::max()), sceneMax(-std::numeric_limits<float>::max());
    const glm::mat4 flipMat = glm::scale(glm::mat4(1.0f), glm::vec3(-1.0f, 1.0f, 1.0f));

    for (const auto& pl : placements)
    {
        if (pl.meshIdx < 0 || static_cast<size_t>(pl.meshIdx) >= meshCount) continue;
        const glm::mat3 m3(pl.world);
        if (std::abs(glm::determinant(m3)) < 1e-12f) continue;

        glm::mat4 instTransform = pl.world;
        if (raw.flipX)
        {
            instTransform = flipMat * pl.world * flipMat;
        }

        // Transform pre-LOD full AABB corners and samples so GlbFieldModelMatrix matches LoadGlbModel exactly
        const glm::vec3& fMin = fullMeshMin[pl.meshIdx];
        const glm::vec3& fMax = fullMeshMax[pl.meshIdx];
        if (fMin.x <= fMax.x)
        {
            for (int c = 0; c < 8; ++c)
            {
                const glm::vec3 corner(
                    (c & 1) ? fMax.x : fMin.x,
                    (c & 2) ? fMax.y : fMin.y,
                    (c & 4) ? fMax.z : fMin.z);
                const glm::vec3 wp = glm::vec3(instTransform * glm::vec4(corner, 1.0f));
                sceneMin = glm::min(sceneMin, wp);
                sceneMax = glm::max(sceneMax, wp);
            }
        }
        for (const auto& tri : rawSamplesPerMesh[pl.meshIdx])
        {
            const glm::vec3 a = glm::vec3(instTransform * glm::vec4(tri.a, 1.0f));
            const glm::vec3 b = glm::vec3(instTransform * glm::vec4(tri.b, 1.0f));
            const glm::vec3 c = glm::vec3(instTransform * glm::vec4(tri.c, 1.0f));
            const float area = 0.5f * glm::length(glm::cross(b - a, c - a));
            boundSamples.push_back({ (a + b + c) / 3.0f, area });
        }

        if (!meshVisible[pl.meshIdx]) continue;

        const auto& mesh = outScene.meshes[pl.meshIdx];
        for (size_t pi = 0; pi < mesh.primitives.size(); ++pi)
        {
            const auto& prim = mesh.primitives[pi];
            if (prim.indices.empty()) continue;

            GlbMeshInstance inst;
            inst.nodeName = pl.nodeName.empty() ? mesh.name : pl.nodeName;
            inst.parentName = pl.parentName;
            inst.worldTransform = instTransform;
            inst.meshIndex = pl.meshIdx;
            inst.primitiveIndex = static_cast<int>(pi);
            inst.materialIndex = prim.materialIndex;
            inst.isOnshapeBody = raw.isOnshape;

            outScene.totalInstancedTriangles += prim.indices.size() / 3;
            outScene.instances.push_back(std::move(inst));
        }
    }

    if (outScene.instances.empty()) return false;
    outScene.boundsMin = sceneMin;
    outScene.boundsMax = sceneMax;
    outScene.robustBounds = ComputeRobustGlbBounds(boundSamples);
    return true;
}

namespace
{
    glm::mat4 GlbAxisRotation(glm::vec3 mn, glm::vec3 mx)
    {
        const glm::vec3 ext = mx - mn;
        if (ext.z <= ext.x && ext.z <= ext.y)
        {
            return glm::mat4(glm::vec4{ 0, 0, -1, 0 }, glm::vec4{ -1, 0, 0, 0 },
                glm::vec4{ 0, 1, 0, 0 }, glm::vec4{ 0, 0, 0, 1 });
        }
        if (ext.y <= ext.x && ext.y <= ext.z)
        {
            return glm::mat4(glm::vec4{ 0, 0, -1, 0 }, glm::vec4{ 0, 1, 0, 0 },
                glm::vec4{ 1, 0, 0, 0 }, glm::vec4{ 0, 0, 0, 1 });
        }
        return glm::mat4(1.0f);
    }

    float TransformedMinY(const glm::mat4& rot, glm::vec3 mn, glm::vec3 mx)
    {
        float baseY = 1e30f;
        for (int i = 0; i < 8; ++i)
        {
            const glm::vec3 c{ i & 1 ? mx.x : mn.x, i & 2 ? mx.y : mn.y, i & 4 ? mx.z : mn.z };
            baseY = std::min(baseY, (rot * glm::vec4(c, 1.0f)).y);
        }
        return baseY;
    }
} // namespace

GlbRobustBounds ComputeRobustGlbBounds(const std::vector<GlbSamplePoint>& samples)
{
    GlbRobustBounds out;
    if (samples.size() < 16) return out;
    glm::vec3 mn = samples[0].pos, mx = samples[0].pos;
    double totalWeight = 0;
    for (const auto& sp : samples)
    {
        mn = glm::min(mn, sp.pos);
        mx = glm::max(mx, sp.pos);
        totalWeight += sp.weight;
    }
    if (totalWeight <= 0) return out;
    const double threshold = totalWeight * 0.00005;
    const float binM = 0.10f;
    for (int axis = 0; axis < 3; ++axis)
    {
        const float lo = mn[axis], hi = mx[axis];
        if (hi - lo < binM) { out.mn[axis] = lo; out.mx[axis] = hi; continue; }
        const int nb = static_cast<int>((hi - lo) / binM) + 1;
        std::vector<double> hist(nb, 0.0);
        for (const auto& sp : samples)
        {
            const int b = std::clamp(static_cast<int>((sp.pos[axis] - lo) / binM), 0, nb - 1);
            hist[b] += sp.weight;
        }
        int bestStart = 0, bestEnd = nb - 1;
        double bestWeight = -1;
        int runStart = -1, gap = 0;
        double runWeight = 0;
        auto closeRun = [&](int endExclusive)
        {
            if (runStart >= 0 && runWeight > bestWeight)
            {
                bestWeight = runWeight;
                bestStart = runStart;
                bestEnd = endExclusive - 1 - gap;
            }
            runStart = -1;
            gap = 0;
            runWeight = 0;
        };
        for (int b = 0; b < nb; ++b)
        {
            if (hist[b] >= threshold)
            {
                if (runStart < 0) runStart = b;
                gap = 0;
                runWeight += hist[b];
            }
            else if (runStart >= 0)
            {
                if (++gap > 2) closeRun(b);
            }
        }
        closeRun(nb);
        out.mn[axis] = lo + bestStart * binM;
        out.mx[axis] = std::min(hi, lo + (bestEnd + 1) * binM);
    }
    out.valid = true;
    return out;
}

GlbRobustBounds ComputeRobustGlbBounds(const LoadedGlbModel& model)
{
    size_t totalTris = 0;
    for (const auto& sm : model.subMeshes) totalTris += sm.indices.size() / 3;
    if (totalTris < 16) return {};
    const size_t stride = std::max<size_t>(1, totalTris / 300000);
    std::vector<GlbSamplePoint> samples;
    samples.reserve(totalTris / stride + 1);
    size_t seen = 0;
    for (const auto& sm : model.subMeshes)
    {
        for (size_t i = 0; i + 2 < sm.indices.size(); i += 3)
        {
            if (seen++ % stride != 0) continue;
            const glm::vec3& a = sm.positions[sm.indices[i]];
            const glm::vec3& b = sm.positions[sm.indices[i + 1]];
            const glm::vec3& c = sm.positions[sm.indices[i + 2]];
            const float area = 0.5f * glm::length(glm::cross(b - a, c - a));
            samples.push_back({ (a + b + c) / 3.0f, area });
        }
    }
    return ComputeRobustGlbBounds(samples);
}

glm::mat4 GlbFieldModelMatrix(glm::vec3 mn, glm::vec3 mx)
{
    const glm::mat4 rot = GlbAxisRotation(mn, mx);
    const glm::vec3 ctr = (mn + mx) * 0.5f;
    const glm::vec3 c2 = glm::vec3(rot * glm::vec4(ctr, 1.0f));
    return glm::translate(glm::mat4(1.0f),
        glm::vec3{ -c2.x, -TransformedMinY(rot, mn, mx), -c2.z }) * rot;
}

glm::mat4 GlbFieldModelMatrix(glm::vec3 mn, glm::vec3 mx,
    const GlbRobustBounds& robust,
    glm::dvec3 visualOffsetM, double visualYawDeg)
{
    const glm::mat4 rot = GlbAxisRotation(mn, mx);
    const glm::vec3 ctr = robust.valid ? (robust.mn + robust.mx) * 0.5f : (mn + mx) * 0.5f;
    const glm::vec3 c2 = glm::vec3(rot * glm::vec4(ctr, 1.0f));
    const float baseY = robust.valid ? TransformedMinY(rot, robust.mn, robust.mx)
                                     : TransformedMinY(rot, mn, mx);
    glm::mat4 model = glm::translate(glm::mat4(1.0f),
        glm::vec3{ -c2.x, -baseY, -c2.z }) * rot;
    if (visualYawDeg != 0.0)
    {
        model = glm::rotate(glm::mat4(1.0f),
            glm::radians(static_cast<float>(visualYawDeg)), glm::vec3{ 0, 1, 0 }) * model;
    }
    const glm::vec3 engOff{ static_cast<float>(visualOffsetM.y),
        static_cast<float>(visualOffsetM.z),
        static_cast<float>(visualOffsetM.x) };
    return glm::translate(glm::mat4(1.0f), engOff) * model;
}
} // namespace FRCBananaSim::Renderer
