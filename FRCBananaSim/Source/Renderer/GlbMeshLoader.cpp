
#include "Renderer/GlbMeshLoader.h"
#include <glm/common.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <functional>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <limits>
#include <unordered_map>
namespace FRCBananaSim::Renderer {
bool LoadGlbModel(const std::filesystem::path& path, LoadedGlbModel& out) {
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
    auto addMesh=[&](int meshIdx, const glm::mat4& world){
        if(meshIdx<0||meshIdx>=(int)gltf["meshes"].size()) return;
        const auto& mesh=gltf["meshes"][meshIdx];
        if(!mesh.contains("primitives")) return;
        glm::mat3 normalMat=glm::transpose(glm::inverse(glm::mat3(world)));
        for (auto& prim: mesh["primitives"]) {
            if(!prim.contains("attributes")||!prim["attributes"].contains("POSITION")) continue;
            GlbSubMesh sub;
            if(!vec3Acc(prim["attributes"].value("POSITION",-1),sub.positions)||sub.positions.empty()) continue;
            if(!prim["attributes"].contains("NORMAL")||
               !vec3Acc(prim["attributes"].value("NORMAL",-1),sub.normals)||
               sub.normals.size()!=sub.positions.size())
                sub.normals.assign(sub.positions.size(),{0,1,0});
            if(prim.contains("indices")){ if(!idxAcc(prim.value("indices",-1),sub.indices)||sub.indices.empty()) continue; }
            else { sub.indices.resize(sub.positions.size());
                   for(uint32_t i=0;i<sub.positions.size();++i) sub.indices[i]=i; }
            // Node world transform: Onshape GLB places every instance
            // via node matrices; ignoring them renders a vertical wall.
            for(auto&pos:sub.positions) pos=glm::vec3(world*glm::vec4(pos,1.0f));
            for(auto&n:sub.normals) n=glm::normalize(normalMat*n);
            if(flipX){ for(auto&pos:sub.positions)pos.x=-pos.x; for(auto&n:sub.normals)n.x=-n.x;
                for(size_t i=0;i+2<sub.indices.size();i+=3) std::swap(sub.indices[i+1],sub.indices[i+2]); }
            if(prim.contains("material")&&gltf.contains("materials")){
                int mi=prim.value("material",-1);
                if(mi>=0&&mi<(int)gltf["materials"].size()){
                    const auto& mat=gltf["materials"][mi];
                    if(mat.contains("pbrMetallicRoughness")&&mat["pbrMetallicRoughness"].contains("baseColorFactor")){
                        const auto& b=mat["pbrMetallicRoughness"]["baseColorFactor"];
                        if(b.is_array()&&b.size()>=4) sub.baseColor={b[0].get<float>(),b[1].get<float>(),b[2].get<float>(),b[3].get<float>()};
                    } } }
            for(auto&pos:sub.positions){ mn=glm::min(mn,pos); mx=glm::max(mx,pos); }
            out.subMeshes.push_back(std::move(sub));
        }
    };
    if(gltf.contains("nodes") && !gltf["nodes"].empty()){
        const auto& nodes=gltf["nodes"];
        std::function<void(int,const glm::mat4&)> walk=[&](int idx,const glm::mat4& parent){
            if(idx<0||idx>=(int)nodes.size()) return;
            const auto& node=nodes[idx];
            glm::mat4 local(1.0f);
            if(node.contains("matrix")&&node["matrix"].is_array()&&node["matrix"].size()==16){
                for(int c=0;c<4;++c) for(int r=0;r<4;++r)
                    local[c][r]=node["matrix"][c*4+r].get<float>();
            } else {
                glm::vec3 t{0,0,0}, sc{1,1,1}; glm::quat q{1,0,0,0};
                if(node.contains("translation")){ auto&a=node["translation"]; t={a[0].get<float>(),a[1].get<float>(),a[2].get<float>()}; }
                if(node.contains("scale")){ auto&a=node["scale"]; sc={a[0].get<float>(),a[1].get<float>(),a[2].get<float>()}; }
                if(node.contains("rotation")){ auto&a=node["rotation"]; q=glm::quat(a[3].get<float>(),a[0].get<float>(),a[1].get<float>(),a[2].get<float>()); }
                local=glm::translate(glm::mat4(1.0f),t)*glm::mat4_cast(q)*glm::scale(glm::mat4(1.0f),sc);
            }
            glm::mat4 world=parent*local;
            if(node.contains("mesh")) addMesh(node.value("mesh",-1),world);
            if(node.contains("children")) for(auto&ch:node["children"]) walk(ch.get<int>(),world);
        };
        std::vector<int> roots;
        if(gltf.contains("scenes")&&!gltf["scenes"].empty()&&gltf["scenes"][0].contains("nodes"))
            for(auto&n:gltf["scenes"][0]["nodes"]) roots.push_back(n.get<int>());
        if(roots.empty()) roots.push_back(0);
        for(int r:roots) walk(r,glm::mat4(1.0f));
    } else {
        for(int i=0;i<(int)gltf["meshes"].size();++i) addMesh(i,glm::mat4(1.0f));
    }
    if(out.subMeshes.empty()) return false;
    // Batch by exact base color. CAD GLBs (Onshape field: 122,730
    // submeshes, ~47 tris each) otherwise become one draw call per
    // primitive per instance in every consumer. Positions/normals are
    // already world-transformed and color is the only per-submesh
    // state, so merging same-color submeshes is lossless: same verts,
    // tris, colors, and bounds, a handful of buffers instead.
    {
        struct ColorKey {
            uint32_t r,g,b,a;
            bool operator==(const ColorKey& o) const {
                return r==o.r&&g==o.g&&b==o.b&&a==o.a; }
        };
        struct ColorHash {
            size_t operator()(const ColorKey& k) const {
                size_t h=k.r*2654435761u; h^=k.g*40503u; h^=k.b*65599u; h^=k.a;
                return h; }
        };
        auto bits=[](float f){ uint32_t u; std::memcpy(&u,&f,4); return u; };
        std::vector<GlbSubMesh> merged;
        std::unordered_map<ColorKey,size_t,ColorHash> byColor;
        // Reserve pass: avoid realloc-copying multi-million-vert buffers.
        std::vector<size_t> vertCounts, idxCounts;
        for(auto& sub: out.subMeshes){
            ColorKey key{bits(sub.baseColor.r),bits(sub.baseColor.g),
                         bits(sub.baseColor.b),bits(sub.baseColor.a)};
            auto it=byColor.find(key); size_t dst;
            if(it==byColor.end()){ dst=merged.size(); byColor[key]=dst;
                merged.push_back(GlbSubMesh{}); merged.back().baseColor=sub.baseColor;
                vertCounts.push_back(0); idxCounts.push_back(0); }
            else dst=it->second;
            vertCounts[dst]+=sub.positions.size(); idxCounts[dst]+=sub.indices.size();
        }
        for(size_t i=0;i<merged.size();++i){
            merged[i].positions.reserve(vertCounts[i]);
            merged[i].normals.reserve(vertCounts[i]);
            merged[i].indices.reserve(idxCounts[i]);
        }
        for(auto& sub: out.subMeshes){
            ColorKey key{bits(sub.baseColor.r),bits(sub.baseColor.g),
                         bits(sub.baseColor.b),bits(sub.baseColor.a)};
            GlbSubMesh& m=merged[byColor[key]];
            uint32_t base=(uint32_t)m.positions.size();
            m.positions.insert(m.positions.end(),sub.positions.begin(),sub.positions.end());
            m.normals.insert(m.normals.end(),sub.normals.begin(),sub.normals.end());
            for(uint32_t i:sub.indices) m.indices.push_back(base+i);
        }
        out.subMeshes=std::move(merged);
    }
    out.boundsMin=mn; out.boundsMax=mx; return true;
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
