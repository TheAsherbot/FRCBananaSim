
#include "Renderer/GlbMeshLoader.h"
#include <glm/common.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cstring>
#include <fstream>
#include <limits>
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
    for (auto& mesh: gltf["meshes"]) {
        if(!mesh.contains("primitives")) continue;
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
            if(flipX){ for(auto&p:sub.positions)p.x=-p.x; for(auto&n:sub.normals)n.x=-n.x;
                for(size_t i=0;i+2<sub.indices.size();i+=3) std::swap(sub.indices[i+1],sub.indices[i+2]); }
            if(prim.contains("material")&&gltf.contains("materials")){
                int mi=prim.value("material",-1);
                if(mi>=0&&mi<(int)gltf["materials"].size()){
                    const auto& mat=gltf["materials"][mi];
                    if(mat.contains("pbrMetallicRoughness")&&mat["pbrMetallicRoughness"].contains("baseColorFactor")){
                        const auto& b=mat["pbrMetallicRoughness"]["baseColorFactor"];
                        if(b.is_array()&&b.size()>=4) sub.baseColor={b[0].get<float>(),b[1].get<float>(),b[2].get<float>(),b[3].get<float>()};
                    } } }
            for(auto&p:sub.positions){ mn=glm::min(mn,p); mx=glm::max(mx,p); }
            out.subMeshes.push_back(std::move(sub));
        }
    }
    if(out.subMeshes.empty()) return false;
    out.boundsMin=mn; out.boundsMax=mx; return true;
}
}
