
#include "Renderer/GlbMeshLoader.h"
#include <glm/common.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <functional>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <unordered_map>
#include <unordered_set>
namespace FRCBananaSim::Renderer {
namespace {
    struct ColorKey {
        uint32_t r, g, b, a;
        bool operator==(const ColorKey& o) const {
            return r == o.r && g == o.g && b == o.b && a == o.a;
        }
    };
    struct ColorHash {
        size_t operator()(const ColorKey& k) const {
            size_t h = k.r * 2654435761u;
            h ^= k.g * 40503u;
            h ^= k.b * 65599u;
            h ^= k.a;
            return h;
        }
    };
    ColorKey MakeColorKey(const glm::vec4& c) {
        auto bits = [](float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; };
        return {bits(c.r), bits(c.g), bits(c.b), bits(c.a)};
    }

    struct ClusterKey {
        int32_t x, y, z;
        int8_t nx, ny, nz;
        bool operator==(const ClusterKey& o) const {
            return x == o.x && y == o.y && z == o.z && nx == o.nx && ny == o.ny && nz == o.nz;
        }
    };
    struct ClusterHash {
        size_t operator()(const ClusterKey& k) const {
            size_t h = static_cast<uint32_t>(k.x) * 73856093u;
            h ^= static_cast<uint32_t>(k.y) * 19349663u;
            h ^= static_cast<uint32_t>(k.z) * 83492791u;
            h ^= (static_cast<uint32_t>(static_cast<uint8_t>(k.nx)) << 16)
               ^ (static_cast<uint32_t>(static_cast<uint8_t>(k.ny)) << 8)
               ^ static_cast<uint32_t>(static_cast<uint8_t>(k.nz));
            return h;
        }
    };

    struct TriKey {
        uint32_t a, b, c;
        bool operator==(const TriKey& o) const { return a == o.a && b == o.b && c == o.c; }
    };
    struct TriHash {
        size_t operator()(const TriKey& t) const {
            size_t h = t.a * 73856093u;
            h ^= t.b * 19349663u;
            h ^= t.c * 83492791u;
            return h;
        }
    };
    TriKey CanonicalTri(uint32_t a, uint32_t b, uint32_t c) {
        if (b < a && b < c) return {b, c, a};
        if (c < a && c < b) return {c, a, b};
        return {a, b, c};
    }

    bool LoadGlbInternal(const std::filesystem::path& path, LoadedGlbModel& out, bool renderLod) {
    out = LoadedGlbModel{};
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return false;
    auto size = f.tellg(); if (size < 20) return false;
    f.seekg(0); std::vector<uint8_t> bytes((size_t)size);
    if (!f.read((char*)bytes.data(), size)) return false;
    auto u32=[&](size_t o){ uint32_t v; std::memcpy(&v,bytes.data()+o,4); return v; };
    if (u32(0)!=0x46546C67u || u32(4)!=2u) return false;
    const uint8_t* jsonPtr=nullptr; size_t jsonLen=0;
    const uint8_t* binPtr=nullptr; size_t binLen=0;
    for (size_t cur=12; cur+8<=bytes.size();) {
        uint32_t len=u32(cur), type=u32(cur+4); cur+=8;
        if (cur+len>bytes.size()) break;
        if (type==0x4E4F534Au && !jsonPtr){ jsonPtr=bytes.data()+cur; jsonLen=len; }
        else if (type==0x004E4942u && !binPtr){ binPtr=bytes.data()+cur; binLen=len; }
        cur+=len;
    }
    if (!jsonPtr||!binPtr) return false;
    nlohmann::json gltf;
    try { gltf=nlohmann::json::parse(jsonPtr,jsonPtr+jsonLen); } catch(...){ return false; }
    std::string gen = gltf.contains("asset")&&gltf["asset"].is_object()
        ? gltf["asset"].value("generator","") : "";
    bool flipX = gen.find("FRCBananaSim")!=std::string::npos || gen.find("Fusion")!=std::string::npos;
    if (!gltf.contains("meshes")||!gltf.contains("accessors")||!gltf.contains("bufferViews")) return false;
    const auto& accessors=gltf["accessors"]; const auto& views=gltf["bufferViews"];
    auto vec3Acc=[&](int idx,std::vector<glm::vec3>& o)->bool{
        if(idx<0||idx>=(int)accessors.size()) return false;
        const auto& a=accessors[idx]; int bv=a.value("bufferView",-1);
        if(bv<0||bv>=(int)views.size()) return false;
        if(a.value("componentType",0)!=5126||a.value("type","")!="VEC3") return false;
        size_t count=a.value("count",0u);
        size_t base=views[bv].value("byteOffset",0u)+a.value("byteOffset",0u);
        size_t stride=std::max<size_t>(12,views[bv].value("byteStride",12u));
        o.resize(count);
        for(size_t i=0;i<count;++i){ size_t off=base+i*stride;
            if(off+12>binLen) return false; std::memcpy(&o[i].x,binPtr+off,12); }
        return true; };
    auto idxAcc=[&](int idx,std::vector<uint32_t>& o)->bool{
        if(idx<0||idx>=(int)accessors.size()) return false;
        const auto& a=accessors[idx]; int bv=a.value("bufferView",-1);
        if(bv<0||bv>=(int)views.size()) return false;
        int ct=a.value("componentType",0); size_t count=a.value("count",0u);
        size_t base=views[bv].value("byteOffset",0u)+a.value("byteOffset",0u);
        size_t elem = ct==5125?4:ct==5123?2:ct==5121?1:0; if(!elem) return false;
        size_t stride=std::max(elem,(size_t)views[bv].value("byteStride",(unsigned)elem));
        o.resize(count);
        for(size_t i=0;i<count;++i){ size_t off=base+i*stride;
            if(off+elem>binLen) return false;
            uint32_t v=0; std::memcpy(&v,binPtr+off,elem); o[i]=v; }
        return true; };
    glm::vec3 mn(std::numeric_limits<float>::max()), mx(-std::numeric_limits<float>::max());
    auto resolveBaseColor = [&](const nlohmann::json& prim) -> glm::vec4 {
        glm::vec4 baseColor{0.62f, 0.66f, 0.72f, 1.0f};
        if (prim.contains("material") && gltf.contains("materials")) {
            int mi = prim.value("material", -1);
            if (mi >= 0 && mi < static_cast<int>(gltf["materials"].size())) {
                const auto& mat = gltf["materials"][mi];
                if (mat.contains("pbrMetallicRoughness") && mat["pbrMetallicRoughness"].contains("baseColorFactor")) {
                    const auto& b = mat["pbrMetallicRoughness"]["baseColorFactor"];
                    if (b.is_array() && b.size() >= 4)
                        baseColor = {b[0].get<float>(), b[1].get<float>(), b[2].get<float>(), b[3].get<float>()};
                }
            }
        }
        return baseColor;
    };

    struct NodePlacement { int meshIdx; glm::mat4 world; };
    std::vector<NodePlacement> placements;
    if (gltf.contains("nodes") && !gltf["nodes"].empty()) {
        const auto& nodes = gltf["nodes"];
        std::function<void(int, const glm::mat4&)> walk = [&](int idx, const glm::mat4& parent) {
            if (idx < 0 || idx >= static_cast<int>(nodes.size())) return;
            const auto& node = nodes[idx];
            glm::mat4 local(1.0f);
            if (node.contains("matrix") && node["matrix"].is_array() && node["matrix"].size() == 16) {
                for (int c = 0; c < 4; ++c) for (int r = 0; r < 4; ++r)
                    local[c][r] = node["matrix"][c * 4 + r].get<float>();
            } else {
                glm::vec3 t{0, 0, 0}, sc{1, 1, 1};
                glm::quat q{1, 0, 0, 0};
                if (node.contains("translation")) { const auto& a = node["translation"]; t = {a[0].get<float>(), a[1].get<float>(), a[2].get<float>()}; }
                if (node.contains("scale")) { const auto& a = node["scale"]; sc = {a[0].get<float>(), a[1].get<float>(), a[2].get<float>()}; }
                if (node.contains("rotation")) { const auto& a = node["rotation"]; q = glm::quat(a[3].get<float>(), a[0].get<float>(), a[1].get<float>(), a[2].get<float>()); }
                local = glm::translate(glm::mat4(1.0f), t) * glm::mat4_cast(q) * glm::scale(glm::mat4(1.0f), sc);
            }
            glm::mat4 world = parent * local;
            if (node.contains("mesh")) placements.push_back({node.value("mesh", -1), world});
            if (node.contains("children")) for (const auto& ch : node["children"]) walk(ch.get<int>(), world);
        };
        std::vector<int> roots;
        if (gltf.contains("scenes") && !gltf["scenes"].empty() && gltf["scenes"][0].contains("nodes"))
            for (const auto& n : gltf["scenes"][0]["nodes"]) roots.push_back(n.get<int>());
        if (roots.empty()) roots.push_back(0);
        for (int r : roots) walk(r, glm::mat4(1.0f));
    } else {
        for (int i = 0; i < static_cast<int>(gltf["meshes"].size()); ++i)
            placements.push_back({i, glm::mat4(1.0f)});
    }

    const size_t meshCount = gltf["meshes"].size();
    std::vector<size_t> meshUseCount(meshCount, 0);
    std::vector<float> meshMaxScale(meshCount, 0.0f);
    for (const auto& pl : placements) {
        if (pl.meshIdx >= 0 && static_cast<size_t>(pl.meshIdx) < meshCount) {
            ++meshUseCount[pl.meshIdx];
            float sx = glm::length(glm::vec3(pl.world[0]));
            float sy = glm::length(glm::vec3(pl.world[1]));
            float sz = glm::length(glm::vec3(pl.world[2]));
            meshMaxScale[pl.meshIdx] = std::max(meshMaxScale[pl.meshIdx], std::max({sx, sy, sz}));
        }
    }

    size_t estInstancedTris = 0;
    if (renderLod) {
        for (size_t mi = 0; mi < meshCount; ++mi) {
            if (meshUseCount[mi] == 0) continue;
            const auto& mesh = gltf["meshes"][mi];
            if (!mesh.contains("primitives")) continue;
            size_t mtris = 0;
            for (const auto& prim : mesh["primitives"]) {
                if (!prim.contains("attributes") || !prim["attributes"].contains("POSITION")) continue;
                int pi = prim["attributes"].value("POSITION", -1);
                int ii = prim.contains("indices") ? prim.value("indices", -1) : -1;
                if (ii >= 0 && ii < static_cast<int>(accessors.size()))
                    mtris += accessors[ii].value("count", 0u) / 3;
                else if (pi >= 0 && pi < static_cast<int>(accessors.size()))
                    mtris += accessors[pi].value("count", 0u) / 3;
            }
            estInstancedTris += mtris * meshUseCount[mi];
        }
    }

    if (renderLod && estInstancedTris >= 25000) {
        // Build per-unique-mesh simplified submeshes grouped by material color,
        // then instantiate them into color-merged output buffers.
        std::vector<std::vector<GlbSubMesh>> lodCache(meshCount);
        std::vector<bool> lodReady(meshCount, false);

        for (size_t mi = 0; mi < meshCount; ++mi) {
            if (meshUseCount[mi] == 0) continue;
            const auto& mesh = gltf["meshes"][mi];
            if (!mesh.contains("primitives")) continue;

            glm::vec3 lmn(std::numeric_limits<float>::max()), lmx(-std::numeric_limits<float>::max());
            size_t totalMeshTris = 0;
            struct PrimRef { size_t pIdx; GlbSubMesh raw; };
            std::unordered_map<ColorKey, std::vector<GlbSubMesh>, ColorHash> byColor;
            std::vector<ColorKey> colorOrder;

            for (const auto& prim : mesh["primitives"]) {
                if (!prim.contains("attributes") || !prim["attributes"].contains("POSITION")) continue;
                GlbSubMesh raw;
                if (!vec3Acc(prim["attributes"].value("POSITION", -1), raw.positions) || raw.positions.empty()) continue;
                if (!prim["attributes"].contains("NORMAL") ||
                    !vec3Acc(prim["attributes"].value("NORMAL", -1), raw.normals) ||
                    raw.normals.size() != raw.positions.size())
                    raw.normals.assign(raw.positions.size(), {0, 1, 0});
                if (prim.contains("indices")) {
                    if (!idxAcc(prim.value("indices", -1), raw.indices) || raw.indices.empty()) continue;
                } else {
                    raw.indices.resize(raw.positions.size());
                    for (uint32_t i = 0; i < raw.positions.size(); ++i) raw.indices[i] = i;
                }
                raw.baseColor = resolveBaseColor(prim);
                for (const auto& p : raw.positions) { lmn = glm::min(lmn, p); lmx = glm::max(lmx, p); }
                totalMeshTris += raw.indices.size() / 3;
                ColorKey ck = MakeColorKey(raw.baseColor);
                if (!byColor.count(ck)) colorOrder.push_back(ck);
                byColor[ck].push_back(std::move(raw));
            }
            if (totalMeshTris == 0) continue;

            const float diag = glm::length(lmx - lmn) * std::max(meshMaxScale[mi], 1e-4f);
            lodReady[mi] = true;
            if (diag < 0.04f) continue; // drop tiny hardware/fasteners (< 4 cm)

            const bool decimate = (totalMeshTris > 200);
            const float divs = (meshUseCount[mi] >= 8 || totalMeshTris > 6000) ? 12.0f : 20.0f;
            const float localDiag = glm::length(lmx - lmn);
            // Cap the cluster cell at 30 mm world-space: diag/divs alone
            // gives long thin parts (e.g. a 1.8 m trench arm with a
            // 0.15x0.10 m cross-section) a ~0.15 m cell, collapsing the
            // whole cross-section into one cluster row and rendering the
            // tube as a flat sheet. Clustering error must stay bounded
            // in absolute terms, not scale with part length.
            const float scale = std::max(meshMaxScale[mi], 1e-4f);
            const float cell = std::clamp(localDiag / divs, 0.018f / scale, 0.030f / scale);
            const float invC = 1.0f / std::max(cell, 1e-5f);

            for (const ColorKey& ck : colorOrder) {
                const auto& prims = byColor[ck];
                GlbSubMesh outSub;
                outSub.baseColor = prims[0].baseColor;

                if (!decimate) {
                    for (const auto& p : prims) {
                        const uint32_t base = static_cast<uint32_t>(outSub.positions.size());
                        outSub.positions.insert(outSub.positions.end(), p.positions.begin(), p.positions.end());
                        outSub.normals.insert(outSub.normals.end(), p.normals.begin(), p.normals.end());
                        for (uint32_t idx : p.indices) outSub.indices.push_back(base + idx);
                    }
                } else {
                    std::unordered_map<ClusterKey, uint32_t, ClusterHash> vmap;
                    std::vector<glm::vec3> sumPos;
                    std::vector<glm::vec3> sumNrm;
                    std::vector<uint32_t> counts;
                    std::unordered_set<TriKey, TriHash> kept;
                    std::vector<uint32_t> remap;

                    for (const auto& p : prims) {
                        remap.resize(p.positions.size());
                        for (size_t i = 0; i < p.positions.size(); ++i) {
                            const glm::vec3& pos = p.positions[i];
                            const glm::vec3& nrm = p.normals[i];
                            ClusterKey key{
                                static_cast<int32_t>(std::lround(pos.x * invC)),
                                static_cast<int32_t>(std::lround(pos.y * invC)),
                                static_cast<int32_t>(std::lround(pos.z * invC)),
                                static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(nrm.x * 1.5f)), -2, 2)),
                                static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(nrm.y * 1.5f)), -2, 2)),
                                static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(nrm.z * 1.5f)), -2, 2))
                            };
                            auto it = vmap.find(key);
                            if (it == vmap.end()) {
                                const uint32_t nv = static_cast<uint32_t>(sumPos.size());
                                vmap[key] = nv;
                                sumPos.push_back(pos);
                                sumNrm.push_back(nrm);
                                counts.push_back(1);
                                remap[i] = nv;
                            } else {
                                const uint32_t nv = it->second;
                                sumPos[nv] += pos;
                                sumNrm[nv] += nrm;
                                ++counts[nv];
                                remap[i] = nv;
                            }
                        }
                        for (size_t t = 0; t + 2 < p.indices.size(); t += 3) {
                            const uint32_t a = remap[p.indices[t]];
                            const uint32_t b = remap[p.indices[t + 1]];
                            const uint32_t c = remap[p.indices[t + 2]];
                            if (a != b && b != c && c != a) {
                                const TriKey tk = CanonicalTri(a, b, c);
                                if (kept.insert(tk).second) {
                                    outSub.indices.push_back(tk.a);
                                    outSub.indices.push_back(tk.b);
                                    outSub.indices.push_back(tk.c);
                                }
                            }
                        }
                    }
                    outSub.positions.resize(sumPos.size());
                    outSub.normals.resize(sumNrm.size());
                    for (size_t i = 0; i < sumPos.size(); ++i) {
                        outSub.positions[i] = sumPos[i] / static_cast<float>(counts[i]);
                        const float nlen = glm::length(sumNrm[i]);
                        outSub.normals[i] = (nlen > 1e-6f) ? (sumNrm[i] / nlen) : glm::vec3(0.0f, 1.0f, 0.0f);
                    }
                }
                if (!outSub.indices.empty()) {
                    lodCache[mi].push_back(std::move(outSub));
                }
            }
        }

        for (const auto& pl : placements) {
            if (pl.meshIdx < 0 || static_cast<size_t>(pl.meshIdx) >= meshCount) continue;
            if (!lodReady[pl.meshIdx]) continue;
            const glm::mat3 m3(pl.world);
            if (std::abs(glm::determinant(m3)) < 1e-12f) continue;
            const glm::mat3 normalMat = glm::transpose(glm::inverse(m3));
            for (const auto& src : lodCache[pl.meshIdx]) {
                GlbSubMesh inst;
                inst.baseColor = src.baseColor;
                inst.positions.resize(src.positions.size());
                inst.normals.resize(src.normals.size());
                inst.indices = src.indices;
                for (size_t i = 0; i < src.positions.size(); ++i) {
                    glm::vec3 pos = glm::vec3(pl.world * glm::vec4(src.positions[i], 1.0f));
                    glm::vec3 nrm = glm::normalize(normalMat * src.normals[i]);
                    if (flipX) { pos.x = -pos.x; nrm.x = -nrm.x; }
                    inst.positions[i] = pos;
                    inst.normals[i] = nrm;
                    mn = glm::min(mn, pos);
                    mx = glm::max(mx, pos);
                }
                if (flipX) {
                    for (size_t i = 0; i + 2 < inst.indices.size(); i += 3)
                        std::swap(inst.indices[i + 1], inst.indices[i + 2]);
                }
                out.subMeshes.push_back(std::move(inst));
            }
        }
    } else {
        auto addMesh = [&](int meshIdx, const glm::mat4& world) {
            if (meshIdx < 0 || meshIdx >= static_cast<int>(gltf["meshes"].size())) return;
            const auto& mesh = gltf["meshes"][meshIdx];
            if (!mesh.contains("primitives")) return;
            glm::mat3 m3(world);
            if (std::abs(glm::determinant(m3)) < 1e-12f) return;
            glm::mat3 normalMat = glm::transpose(glm::inverse(m3));
            for (const auto& prim : mesh["primitives"]) {
                if (!prim.contains("attributes") || !prim["attributes"].contains("POSITION")) continue;
                GlbSubMesh sub;
                if (!vec3Acc(prim["attributes"].value("POSITION", -1), sub.positions) || sub.positions.empty()) continue;
                if (!prim["attributes"].contains("NORMAL") ||
                    !vec3Acc(prim["attributes"].value("NORMAL", -1), sub.normals) ||
                    sub.normals.size() != sub.positions.size())
                    sub.normals.assign(sub.positions.size(), {0, 1, 0});
                if (prim.contains("indices")) {
                    if (!idxAcc(prim.value("indices", -1), sub.indices) || sub.indices.empty()) continue;
                } else {
                    sub.indices.resize(sub.positions.size());
                    for (uint32_t i = 0; i < sub.positions.size(); ++i) sub.indices[i] = i;
                }
                for (auto& pos : sub.positions) pos = glm::vec3(world * glm::vec4(pos, 1.0f));
                for (auto& n : sub.normals) n = glm::normalize(normalMat * n);
                if (flipX) {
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
    // Batch by exact base color so consumers issue one draw call per material color.
    {
        std::vector<GlbSubMesh> merged;
        std::unordered_map<ColorKey, size_t, ColorHash> byColor;
        std::vector<size_t> vertCounts, idxCounts;
        for (const auto& sub : out.subMeshes) {
            ColorKey key = MakeColorKey(sub.baseColor);
            auto it = byColor.find(key);
            size_t dst;
            if (it == byColor.end()) {
                dst = merged.size();
                byColor[key] = dst;
                merged.push_back(GlbSubMesh{});
                merged.back().baseColor = sub.baseColor;
                vertCounts.push_back(0);
                idxCounts.push_back(0);
            } else {
                dst = it->second;
            }
            vertCounts[dst] += sub.positions.size();
            idxCounts[dst] += sub.indices.size();
        }
        for (size_t i = 0; i < merged.size(); ++i) {
            merged[i].positions.reserve(vertCounts[i]);
            merged[i].normals.reserve(vertCounts[i]);
            merged[i].indices.reserve(idxCounts[i]);
        }
        for (const auto& sub : out.subMeshes) {
            ColorKey key = MakeColorKey(sub.baseColor);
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

bool LoadGlbModel(const std::filesystem::path& path, LoadedGlbModel& out) {
    return LoadGlbInternal(path, out, false);
}

bool LoadGlbForRender(const std::filesystem::path& path, LoadedGlbModel& out) {
    return LoadGlbInternal(path, out, true);
}

namespace {
glm::mat4 GlbAxisRotation(glm::vec3 mn, glm::vec3 mx) {
    glm::vec3 ext = mx - mn;
    if (ext.z <= ext.x && ext.z <= ext.y) {
        // Z-up source -> engine (-y, z, -x) proper rotation (det +1).
        return glm::mat4(glm::vec4{0, 0, -1, 0}, glm::vec4{-1, 0, 0, 0},
                         glm::vec4{0, 1, 0, 0}, glm::vec4{0, 0, 0, 1});
    }
    if (ext.y <= ext.x && ext.y <= ext.z) {
        // Y-up source, x=length -> engine (z, y, -x) proper rotation (det +1).
        return glm::mat4(glm::vec4{0, 0, -1, 0}, glm::vec4{0, 1, 0, 0},
                         glm::vec4{1, 0, 0, 0}, glm::vec4{0, 0, 0, 1});
    }
    return glm::mat4(1.0f);
}

float TransformedMinY(const glm::mat4& rot, glm::vec3 mn, glm::vec3 mx) {
    float baseY = 1e30f;
    for (int i = 0; i < 8; ++i) {
        glm::vec3 c{i & 1 ? mx.x : mn.x, i & 2 ? mx.y : mn.y, i & 4 ? mx.z : mn.z};
        baseY = std::min(baseY, (rot * glm::vec4(c, 1.0f)).y);
    }
    return baseY;
}
} // namespace

GlbRobustBounds ComputeRobustGlbBounds(const std::vector<GlbSamplePoint>& samples) {
    GlbRobustBounds out;
    if (samples.size() < 16) return out;
    glm::vec3 mn = samples[0].pos, mx = samples[0].pos;
    double totalWeight = 0;
    for (const auto& sp : samples) {
        mn = glm::min(mn, sp.pos);
        mx = glm::max(mx, sp.pos);
        totalWeight += sp.weight;
    }
    if (totalWeight <= 0) return out;
    const double threshold = totalWeight * 0.00005;
    const float binM = 0.10f;
    for (int axis = 0; axis < 3; ++axis) {
        float lo = mn[axis], hi = mx[axis];
        if (hi - lo < binM) { out.mn[axis] = lo; out.mx[axis] = hi; continue; }
        int nb = static_cast<int>((hi - lo) / binM) + 1;
        std::vector<double> hist(nb, 0.0);
        for (const auto& sp : samples) {
            int b = std::clamp(static_cast<int>((sp.pos[axis] - lo) / binM), 0, nb - 1);
            hist[b] += sp.weight;
        }
        int bestStart = 0, bestEnd = nb - 1;
        double bestWeight = -1;
        int runStart = -1, gap = 0;
        double runWeight = 0;
        auto closeRun = [&](int endExclusive) {
            if (runStart >= 0 && runWeight > bestWeight) {
                bestWeight = runWeight;
                bestStart = runStart;
                bestEnd = endExclusive - 1 - gap;
            }
            runStart = -1;
            gap = 0;
            runWeight = 0;
        };
        for (int b = 0; b < nb; ++b) {
            if (hist[b] >= threshold) {
                if (runStart < 0) runStart = b;
                gap = 0;
                runWeight += hist[b];
            } else if (runStart >= 0) {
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

GlbRobustBounds ComputeRobustGlbBounds(const LoadedGlbModel& model) {
    size_t totalTris = 0;
    for (const auto& sm : model.subMeshes) totalTris += sm.indices.size() / 3;
    if (totalTris < 16) return {};
    size_t stride = std::max<size_t>(1, totalTris / 300000);
    std::vector<GlbSamplePoint> samples;
    samples.reserve(totalTris / stride + 1);
    size_t seen = 0;
    for (const auto& sm : model.subMeshes) {
        for (size_t i = 0; i + 2 < sm.indices.size(); i += 3) {
            if (seen++ % stride != 0) continue;
            const glm::vec3& a = sm.positions[sm.indices[i]];
            const glm::vec3& b = sm.positions[sm.indices[i + 1]];
            const glm::vec3& c = sm.positions[sm.indices[i + 2]];
            float area = 0.5f * glm::length(glm::cross(b - a, c - a));
            samples.push_back({(a + b + c) / 3.0f, area});
        }
    }
    return ComputeRobustGlbBounds(samples);
}

glm::mat4 GlbFieldModelMatrix(glm::vec3 mn, glm::vec3 mx) {
    glm::mat4 rot = GlbAxisRotation(mn, mx);
    glm::vec3 ctr = (mn + mx) * 0.5f;
    glm::vec3 c2 = glm::vec3(rot * glm::vec4(ctr, 1.0f));
    return glm::translate(glm::mat4(1.0f),
        glm::vec3{-c2.x, -TransformedMinY(rot, mn, mx), -c2.z}) * rot;
}

glm::mat4 GlbFieldModelMatrix(glm::vec3 mn, glm::vec3 mx,
                              const GlbRobustBounds& robust,
                              glm::dvec3 visualOffsetM, double visualYawDeg) {
    glm::mat4 rot = GlbAxisRotation(mn, mx);
    // Center on robust bounds (dense field cluster, ignoring
    // scoring-table/carpet-apron outliers): visualOffsetM was
    // tuned against this in FieldBuilder, and Main shares it.
    glm::vec3 ctr = robust.valid ? (robust.mn + robust.mx) * 0.5f : (mn + mx) * 0.5f;
    glm::vec3 c2 = glm::vec3(rot * glm::vec4(ctr, 1.0f));
    float baseY = robust.valid ? TransformedMinY(rot, robust.mn, robust.mx)
                               : TransformedMinY(rot, mn, mx);
    glm::mat4 model = glm::translate(glm::mat4(1.0f),
        glm::vec3{-c2.x, -baseY, -c2.z}) * rot;
    if (visualYawDeg != 0.0) {
        model = glm::rotate(glm::mat4(1.0f),
            glm::radians(static_cast<float>(visualYawDeg)), glm::vec3{0, 1, 0}) * model;
    }
    // NWU offset (x length, y width, z up) -> engine (y, z, x).
    glm::vec3 engOff{static_cast<float>(visualOffsetM.y),
                     static_cast<float>(visualOffsetM.z),
                     static_cast<float>(visualOffsetM.x)};
    return glm::translate(glm::mat4(1.0f), engOff) * model;
}
}
