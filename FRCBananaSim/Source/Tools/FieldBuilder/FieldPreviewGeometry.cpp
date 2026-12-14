#include "Tools/FieldBuilder/FieldPreviewGeometry.h"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <unordered_map>
#include <unordered_set>
namespace FRCBananaSim::Tools::FieldBuilder {
namespace {
glm::vec3 Eng(glm::dvec3 p,double L,double W){
    auto e=Field::FieldCoords::WpiNwuToEngine(p,L,W);
    return {(float)e.x,(float)e.y,(float)e.z};
}
// NWU half extents (x=length,y=width,z=up) -> engine (x=width,y=up,z=length)
glm::vec3 EngHalf(glm::dvec3 h){
    return {(float)std::max(0.01,h.y),(float)std::max(0.01,h.z),
            (float)std::max(0.01,h.x)};
}
} // namespace

PreviewScene BuildPreviewScene(const Field::FieldManifest& m,
                               const std::vector<Field::AprilTag>& tags,
                               PreviewSelection selection,
                               int booleanCutterIndex,
                               const std::vector<int>&
                                   booleanOverlapIndices,
                               const std::vector<PreviewSelection>&
                                   multiSelection){
    auto isSelected=[&](PickKind k,int i){
        PreviewSelection self{k,i};
        return selection==self||
            std::find(multiSelection.begin(),
                      multiSelection.end(),self)!=
                multiSelection.end(); };
    auto highlight=[&](PickKind k,int i,glm::vec4 c){
        return isSelected(k,i)
            ? glm::vec4{1.0f,0.85f,0.15f,0.92f} : c; };
    PreviewScene s;
    const double L=m.fieldLengthM, W=m.fieldWidthM;
    if(L<=0||W<=0) return s;
    // Carpet plane, center line, alliance walls.
    s.boxes.push_back({PreviewLayer::Carpet,{0,-0.025f,0},{(float)W/2,0.025f,(float)L/2},0,
                       {0.12f,0.35f,0.16f,1.0f},false});
    s.boxes.push_back({PreviewLayer::Carpet,{0,0.005f,0},{(float)W/2,0.005f,0.03f},0,
                       {1,1,1,0.8f},true});
    s.boxes.push_back({PreviewLayer::Carpet,{0,0.25f,(float)-L/2},{(float)W/2,0.25f,0.03f},0,
                       {0.15f,0.3f,0.9f,1.0f},false});   // Blue wall
    s.boxes.push_back({PreviewLayer::Carpet,{0,0.25f,(float)L/2},{(float)W/2,0.25f,0.03f},0,
                       {0.9f,0.2f,0.2f,1.0f},false});    // Red wall
    // Colliders: real height and yaw, not flat rectangles.
    for(size_t i=0;i<m.colliders.size();++i){ auto&c=m.colliders[i];
        glm::dvec3 ctr=c.centerM, half=c.halfExtentsM;
        if(half.z<=0){ half.z=0.25; ctr.z=std::max(ctr.z,0.25); }
        glm::vec4 col=highlight(PickKind::Collider,(int)i,{0.70f,0.70f,0.75f,1.0f});
        // Hidden (kept Boolean originals): ghosted, still
        // pickable so it can be selected and unhidden.
        if(c.hidden&&!isSelected(PickKind::Collider,(int)i))
            col={0.55f,0.55f,0.60f,0.22f};
        // Boolean Cut feedback wins over hidden ghosting:
        // cutter magenta, overlapped bases orange, selected
        // base keeps its yellow highlight.
        bool isCutter=(int)i==booleanCutterIndex;
        bool isOverlap=std::find(booleanOverlapIndices.begin(),
            booleanOverlapIndices.end(),(int)i)!=
            booleanOverlapIndices.end();
        if(isOverlap&&!isSelected(PickKind::Collider,(int)i))
            col={1.0f,0.55f,0.10f,0.90f};
        if(isCutter) col={1.0f,0.15f,0.85f,0.55f};
        if(c.shape=="Compound"&&!c.subHullsM.empty()){
            // One entry, every sub-hull drawn, all picking
            // as the same collider index.
            glm::dmat3 rot=Field::ColliderRotationDeg(c);
            bool any=false;
            for(size_t pi=0;pi<c.subHullsM.size();++pi){
                auto faces=Field::ConvexHullFaces(
                    c.subHullsM[pi]);
                if(faces.empty()) continue;
                PreviewHull ph;
                ph.center=Eng(c.centerM,L,W); ph.color=col;
                ph.pickKind=PickKind::Collider;
                ph.pickIndex=(int)i;
                ph.faceKind=FaceKind::Collider;
                ph.faceIndex=(int)i;
                ph.faceLabel="Collider \""+c.name+
                    "\" (compound part "+
                    std::to_string(pi+1)+"/"+
                    std::to_string(c.subHullsM.size())+")";
                for(auto&f:faces) for(int k=0;k<3;++k)
                    ph.tris.push_back(Eng(c.centerM+
                        rot*c.subHullsM[pi][f.v[k]],L,W));
                s.hulls.push_back(std::move(ph));
                any=true;
            }
            if(any) continue;
        }
        if(c.shape=="Hull"&&c.hullVerticesM.size()>=4){
            // Hull faces in local NWU, rotated/translated to
            // world NWU, then engine. Invalid verts fall
            // through to the box branch below.
            auto faces=Field::ConvexHullFaces(c.hullVerticesM);
            if(!faces.empty()){
                glm::dmat3 rot=Field::ColliderRotationDeg(c);
                PreviewHull ph;
                ph.center=Eng(c.centerM,L,W); ph.color=col;
                ph.pickKind=PickKind::Collider; ph.pickIndex=(int)i;
                ph.faceKind=FaceKind::Collider; ph.faceIndex=(int)i;
                ph.faceLabel="Collider \""+c.name+"\" (hull)";
                for(auto&f:faces) for(int k=0;k<3;++k)
                    ph.tris.push_back(Eng(
                        c.centerM+rot*c.hullVerticesM[f.v[k]],L,W));
                s.hulls.push_back(std::move(ph));
                continue;
            }
        }
        if(c.shape=="Cylinder"||c.shape=="Capsule"||
           c.shape=="Bar"||c.shape=="Sphere"){
            // Bar used to fall through to the box branch and
            // render as a box. Axis: Bar horizontal along NWU
            // local +Y (halfHeight = half length); Cylinder/
            // Capsule vertical along Z up. Matches physics.
            bool bar=c.shape=="Bar";
            float r=(float)(c.radiusM>0?c.radiusM
                :bar?half.x:std::max(half.x,half.y));
            float hh=c.shape=="Sphere"?r
                :(float)(c.halfHeightM>0?c.halfHeightM
                :bar?half.y:half.z);
            PreviewCylinder pc{PreviewLayer::Colliders,
                Eng(ctr,L,W),r,hh,col,isCutter,
                PickKind::Collider,(int)i};
            pc.horizontal=bar; pc.yawDeg=(float)c.yawDeg;
            pc.pitchDeg=(float)c.pitchDeg; pc.rollDeg=(float)c.rollDeg;
            pc.faceKind=FaceKind::Collider; pc.faceIndex=(int)i;
            pc.faceLabel="Collider \""+c.name+"\"";
            s.cylinders.push_back(pc);
        }else{
            PreviewBox b{PreviewLayer::Colliders,Eng(ctr,L,W),EngHalf(half),
                         (float)c.yawDeg,col,isCutter,PickKind::Collider,(int)i};
            b.pitchDeg=(float)c.pitchDeg; b.rollDeg=(float)c.rollDeg;
            if(c.shape=="Wedge"||c.shape=="Ramp") b.shape=PreviewShape::Wedge;
            b.faceKind=FaceKind::Collider; b.faceIndex=(int)i;
            b.faceLabel="Collider \""+c.name+"\"";
            s.boxes.push_back(b);
        }
    }
    // One-way gates: green arrow along the allowed travel
    // direction through the collider center (shaft + head
    // as hull triangles), so the pass direction reads at a
    // glance. Picking it selects the collider.
    for(size_t i=0;i<m.colliders.size();++i){ auto&c=m.colliders[i];
        if(!c.oneWay||c.hidden) continue;
        glm::dvec3 dir=Field::OneWayDirectionNwu(c);
        glm::dvec3 up=std::abs(dir.z)>0.9
            ? glm::dvec3{1,0,0} : glm::dvec3{0,0,1};
        glm::dvec3 side=glm::normalize(glm::cross(dir,up));
        glm::dvec3 side2=glm::cross(dir,side);
        // Scale to the extent ALONG travel, capped: using
        // the largest half-extent made a wide thin gate
        // (half Y 0.60, half Z 0.14, arrow down) draw a
        // 1.7 m arrow spanning the hub. Support extent of
        // the (unrotated) box along dir, then clamp.
        double extent=std::abs(dir.x)*c.halfExtentsM.x+
            std::abs(dir.y)*c.halfExtentsM.y+
            std::abs(dir.z)*c.halfExtentsM.z;
        double reach=std::clamp(extent+0.16,0.26,0.52);
        double headLen=std::min(0.16,reach*0.42);
        glm::dvec3 tail=c.centerM-dir*reach;
        glm::dvec3 tip=c.centerM+dir*reach;
        glm::dvec3 neck=tip-dir*headLen;
        PreviewHull ph;
        ph.center=Eng(c.centerM,L,W);
        ph.color={0.15f,0.95f,0.35f,0.95f};
        ph.pickKind=PickKind::Collider; ph.pickIndex=(int)i;
        ph.faceLabel="One-way arrow: "+c.name;
        auto quad=[&](glm::dvec3 a,glm::dvec3 b,
                      glm::dvec3 cc,glm::dvec3 d){
            for(auto&p:{a,b,cc,a,cc,d})
                ph.tris.push_back(Eng(p,L,W)); };
        double sw=std::clamp(reach*0.07,0.018,0.035);
        double hw=sw*2.6;
        // Shaft: two crossed quads tail->neck.
        quad(tail+side*sw,neck+side*sw,neck-side*sw,
             tail-side*sw);
        quad(tail+side2*sw,neck+side2*sw,neck-side2*sw,
             tail-side2*sw);
        // Head: pyramid neck square -> tip.
        glm::dvec3 corners[4]={neck+side*hw+side2*hw,
            neck-side*hw+side2*hw,neck-side*hw-side2*hw,
            neck+side*hw-side2*hw};
        for(int k=0;k<4;++k){
            glm::dvec3 a=corners[k],b=corners[(k+1)%4];
            for(auto&p:{a,b,tip}) ph.tris.push_back(Eng(p,L,W));
        }
        quad(corners[0],corners[1],corners[2],corners[3]);
        s.hulls.push_back(std::move(ph));
        // Label beside the arrow midpoint, not at the tip
        // (tip of a down arrow projected to the panel
        // bottom, detached from the gate).
        glm::dvec3 labelPos=c.centerM+dir*(reach*0.35)+
            side*(hw+0.10);
        s.labels.push_back({Eng(labelPos,L,W),
            "ONE-WAY: "+c.name,35});
    }
    if(booleanCutterIndex>=0&&
       booleanCutterIndex<(int)m.colliders.size()){
        auto&cc=m.colliders[booleanCutterIndex];
        s.labels.push_back({Eng(cc.centerM,L,W)+
            glm::vec3{0,(float)std::max(0.3,cc.halfExtentsM.z)+0.15f,0},
            "CUTTER: "+cc.name,40});
    }
    // Scoring zones, translucent alliance color.
    for(size_t i=0;i<m.scoringZones.size();++i){ auto&z=m.scoringZones[i];
        glm::vec4 col=highlight(PickKind::Zone,(int)i,
            z.alliance=="Red"?glm::vec4{0.9f,0.25f,0.25f,0.45f}
                             :glm::vec4{0.25f,0.4f,0.95f,0.45f});
        glm::dvec3 ctr=z.centerM;
        if(z.shape=="Cylinder"||z.shape=="Sphere"||
           (z.shape.empty()&&z.radiusM>0)){
            double r=z.radiusM>0?z.radiusM
                :std::max(z.halfExtentsM.x,z.halfExtentsM.y);
            float hh=(float)(z.shape=="Sphere"?r
                :z.halfHeightM>0?z.halfHeightM:z.halfExtentsM.z);
            PreviewCylinder pc{PreviewLayer::Zones,Eng(ctr,L,W),(float)r,hh,col,true,
                                   PickKind::Zone,(int)i};
            pc.faceKind=FaceKind::Zone; pc.faceIndex=(int)i;
            pc.faceLabel="Scoring zone \""+(z.name.empty()?z.id:z.name)+"\"";
            s.cylinders.push_back(pc);
        }else{
            glm::dvec3 half=z.halfExtentsM;
            if(half.z<=0){ half.z=0.5; ctr.z=std::max(ctr.z,0.5); }
            PreviewBox b{PreviewLayer::Zones,Eng(ctr,L,W),EngHalf(half),(float)z.yawDeg,col,true,
                               PickKind::Zone,(int)i};
            if(z.shape=="Wedge"||z.shape=="Ramp") b.shape=PreviewShape::Wedge;
            b.faceKind=FaceKind::Zone; b.faceIndex=(int)i;
            b.faceLabel="Scoring zone \""+(z.name.empty()?z.id:z.name)+"\"";
            s.boxes.push_back(b);
        }
        s.labels.push_back({Eng(ctr,L,W)+glm::vec3{0,0.4f,0},z.id,30});
    }
    // Piece spawns: sized/colored from their piece type config.
    for(size_t i=0;i<m.pieceSpawns.size();++i){ auto&sp=m.pieceSpawns[i];
        glm::dvec3 p=sp.positionM;
        glm::vec3 half{0.075f,0.075f,0.075f}; glm::vec4 col{1.0f,0.78f,0.16f,1.0f};
        for(auto&t2:m.pieceTypes) if(t2.id==sp.typeId){
            glm::dvec3 sz=t2.EffectiveSizeM(); // size XYZ, diameter fallback
            half={(float)(sz.y/2),(float)(sz.z/2),(float)(sz.x/2)};
            if(p.z<=0) p.z=t2.RestHeightM();
            col={(float)t2.colorRgb.x,(float)t2.colorRgb.y,(float)t2.colorRgb.z,1.0f};
        }
        if(p.z<=0) p.z=0.075;
        const Field::PieceType* typePtr=nullptr;
        for(auto&t2:m.pieceTypes) if(t2.id==sp.typeId) typePtr=&t2;
        if(typePtr&&!typePtr->subShapes.empty()){
            for(auto&sub:typePtr->subShapes){
                glm::dvec3 ctr=p+sub.offsetM;
                glm::dvec3 sz=sub.sizeM;
                if(sub.shape=="Sphere"||sub.shape=="Cylinder"||
                   sub.shape=="Cone"||sub.shape=="Frustum"){
                    sz.x=sz.y=2*std::max(sub.radiusM,sub.topRadiusM);
                }
                PreviewBox b{PreviewLayer::Spawns,Eng(ctr,L,W),
                    EngHalf(sz*0.5),(float)sub.yawDeg,
                    highlight(PickKind::Spawn,(int)i,col),true,
                    PickKind::Spawn,(int)i};
                if(sub.shape=="Wedge") b.shape=PreviewShape::Wedge;
                b.faceKind=FaceKind::Spawn; b.faceIndex=(int)i;
                b.faceLabel="Spawn \""+(sp.name.empty()?sp.typeId:sp.name)+"\"";
                s.boxes.push_back(b);
            }
        }else{
            PreviewBox b{PreviewLayer::Spawns,Eng(p,L,W),half,0,
                               highlight(PickKind::Spawn,(int)i,col),true,
                               PickKind::Spawn,(int)i};
            b.faceKind=FaceKind::Spawn; b.faceIndex=(int)i;
            b.faceLabel="Spawn \""+(sp.name.empty()?sp.typeId:sp.name)+"\"";
            s.boxes.push_back(b);
        }
    }
    // Spawn grids expand to piece boxes (same as sim load).
    for(size_t gi=0;gi<m.spawnGrids.size();++gi){ auto&g=m.spawnGrids[gi];
        glm::vec3 half{0.075f,0.075f,0.075f}; glm::vec4 col{1.0f,0.78f,0.16f,1.0f};
        double restZ=0.075;
        for(auto&t2:m.pieceTypes) if(t2.id==g.typeId){
            glm::dvec3 sz=t2.EffectiveSizeM();
            half={(float)(sz.y/2),(float)(sz.z/2),(float)(sz.x/2)};
            restZ=t2.RestHeightM();
            col={(float)t2.colorRgb.x,(float)t2.colorRgb.y,(float)t2.colorRgb.z,1.0f};
        }
        int pieceNo=0;
        for(auto pos:Field::ExpandSpawnGrid(g)){
            if(pos.z<=0) pos.z=restZ;
            PreviewBox b{PreviewLayer::Spawns,Eng(pos,L,W),half,0,col,true};
            b.faceKind=FaceKind::SpawnGrid; b.faceIndex=(int)gi;
            b.faceSubIndex=pieceNo++;
            b.faceLabel="Grid \""+(g.name.empty()?g.typeId:g.name)+
                        "\" piece "+std::to_string(pieceNo);
            s.boxes.push_back(b);
        }
    }
    // Piece Spawners: translucent piece-sized box at the
    // spawn point + label with stock/capacity.
    for(size_t hi=0;hi<m.pieceSpawners.size();++hi){
        auto&h=m.pieceSpawners[hi];
        double radius=0.075;
        glm::vec4 col{1.0f,0.78f,0.16f,0.55f};
        for(auto&t2:m.pieceTypes) if(t2.id==h.typeId){
            glm::dvec3 sz=t2.EffectiveSizeM();
            radius=std::max({sz.x,sz.y,sz.z})*0.5;
            col={(float)t2.colorRgb.x,(float)t2.colorRgb.y,
                 (float)t2.colorRgb.z,0.55f};
        }
        col=highlight(PickKind::Spawner,(int)hi,col);
        if(!h.enabled) col={0.5f,0.5f,0.5f,0.35f};
        PreviewBox b{PreviewLayer::Stations,
            Eng(h.positionM,L,W),
            {(float)radius,(float)radius,(float)radius},
            (float)h.yawDeg,col,true,
            PickKind::Spawner,(int)hi};
        b.faceKind=FaceKind::Spawner; b.faceIndex=(int)hi;
        b.pitchDeg=(float)h.pitchDeg;
        b.rollDeg=(float)h.rollDeg;
        b.faceLabel="Spawner \""+
            (h.name.empty()?h.typeId:h.name)+"\"";
        s.boxes.push_back(b);
        PreviewBox area{PreviewLayer::Stations,
            Eng(h.positionM,L,W),
            EngHalf(h.spawnAreaSizeM/2.0),
            (float)h.yawDeg,
            {col.x,col.y,col.z,0.18f},true,
            PickKind::Spawner,(int)hi};
        area.faceKind=FaceKind::Spawner;
        area.faceIndex=(int)hi; area.faceSubIndex=1;
        area.pitchDeg=(float)h.pitchDeg;
        area.rollDeg=(float)h.rollDeg;
        area.faceLabel="Spawner area \""+
            (h.name.empty()?h.typeId:h.name)+"\"";
        s.boxes.push_back(area);
        char stock[64];
        if(h.capacity>0)
            std::snprintf(stock,sizeof(stock)," %d/%d",
                          h.startingStock,h.capacity);
        else
            std::snprintf(stock,sizeof(stock)," %d/inf",
                          h.startingStock);
        s.labels.push_back({Eng(h.positionM,L,W)+
            glm::vec3{0,(float)radius+0.25f,0},
            "SPAWNER: "+
            (h.name.empty()?h.typeId:h.name)+stock,34});
    }
    // Start zones: translucent alliance slab on the floor.
    for(size_t zi=0;zi<m.startZones.size();++zi){
        auto&z=m.startZones[zi];
        glm::vec4 col=highlight(PickKind::StartZone,(int)zi,
            z.alliance=="Red"
                ?glm::vec4{0.9f,0.25f,0.25f,0.30f}
                :glm::vec4{0.25f,0.4f,0.95f,0.30f});
        if(!z.enabled) col={0.5f,0.5f,0.5f,0.20f};
        glm::dvec3 ctr=z.centerM;
        PreviewBox b{PreviewLayer::Zones,Eng(ctr,L,W),
            EngHalf({z.sizeM.x/2,z.sizeM.y/2,
                     std::max(0.05,z.sizeM.z/2)}),
            (float)z.yawDeg,col,true,
            PickKind::StartZone,(int)zi};
        b.faceKind=FaceKind::StartZone; b.faceIndex=(int)zi;
        b.faceLabel="Start zone \""+
            (z.name.empty()?z.alliance:z.name)+"\"";
        s.boxes.push_back(b);
        s.labels.push_back({Eng(ctr,L,W)+glm::vec3{0,0.3f,0},
            "START: "+(z.name.empty()?z.alliance:z.name),34});
    }
    // Alliance stations: white post + heading tick.
    int stationNo=0;
    for(auto&[k,v]:m.allianceStations){
        if(!v.hasStartPose){ ++stationNo; continue; }
        glm::vec3 base=Eng({v.xM,v.yM,0},L,W);
        PreviewBox post{PreviewLayer::Stations,base+glm::vec3{0,0.25f,0},{0.09f,0.25f,0.09f},0,
                           {1,1,1,1},true};
        post.faceKind=FaceKind::Station; post.faceIndex=stationNo;
        post.faceLabel="Station "+k;
        s.boxes.push_back(post);
        double h=v.headingDeg*3.14159265358979/180.0;
        glm::vec3 tip=Eng({v.xM+0.6*std::cos(h),v.yM+0.6*std::sin(h),0.05},L,W);
        glm::vec3 mid=(base+tip)*0.5f; mid.y=0.05f;
        float len=glm::length(tip-base);
        PreviewBox tick{PreviewLayer::Stations,mid,{0.03f,0.03f,len/2},(float)v.headingDeg,
                           {1,1,1,0.9f},true};
        tick.faceKind=FaceKind::Station; tick.faceIndex=stationNo;
        tick.faceLabel="Station "+k+" heading";
        s.boxes.push_back(tick);
        s.labels.push_back({base+glm::vec3{0,0.65f,0},k,20});
        ++stationNo;
    }
    // Driver-station cameras: small cyan boxes at saved eye position.
    stationNo=0;
    for(auto&[k,v]:m.allianceStations){
        PreviewBox cam{PreviewLayer::Stations,Eng({v.camXM,v.camYM,v.camZM},L,W),
                           {0.06f,0.06f,0.06f},(float)v.camHeadingDeg,
                           {0.2f,0.9f,0.9f,1.0f},true};
        cam.faceKind=FaceKind::Station; cam.faceIndex=stationNo++;
        cam.faceSubIndex=1; cam.faceLabel="Station "+k+" camera";
        s.boxes.push_back(cam);
    }
    // AprilTags: dark plates at tag pose.
    for(size_t ti=0;ti<tags.size();++ti){ auto&t=tags[ti];
        glm::dvec3 p=t.pos; if(p.z<=0) p.z=0.5;
        PreviewBox plate{PreviewLayer::AprilTags,Eng(p,L,W),{0.09f,0.09f,0.01f},(float)t.yawDeg,
                           {0.05f,0.05f,0.05f,1.0f},true};
        plate.faceKind=FaceKind::AprilTag; plate.faceIndex=(int)ti;
        plate.faceLabel="AprilTag "+std::to_string(t.id);
        s.boxes.push_back(plate);
        s.labels.push_back({Eng(p,L,W)+glm::vec3{0,0.18f,0},
                            "Tag "+std::to_string(t.id),10});
    }
    return s;
}

namespace {
glm::mat4 GlbAxisRotation(glm::vec3 mn, glm::vec3 mx){
    glm::vec3 ext=mx-mn;
    if(ext.z<=ext.x && ext.z<=ext.y){
        // Z-up source -> engine (-y, z, -x). Onshape field GLB:
        // red at -x, blue at +x, so NWU x = L/2 - x_glb; a
        // proper rotation then also flips width (NWU y =
        // W/2 - y_glb). The old (y,z,-x) was a mirror (det -1):
        // trenches looked switchable by Yaw 180 while towers
        // stayed 0.58 m off in y, because no rotation can match
        // a mirrored visual.
        return glm::mat4(glm::vec4{0,0,-1,0},glm::vec4{-1,0,0,0},
                         glm::vec4{0,1,0,0},glm::vec4{0,0,0,1});
    }
    if(ext.y<=ext.x && ext.y<=ext.z){
        // Y-up source, x=length -> engine (z, y, -x)
        return glm::mat4(glm::vec4{0,0,-1,0},glm::vec4{0,1,0,0},
                         glm::vec4{1,0,0,0},glm::vec4{0,0,0,1});
    }
    return glm::mat4(1.0f);
}
float TransformedMinY(const glm::mat4& rot,glm::vec3 mn,glm::vec3 mx){
    float baseY=1e30f;
    for(int i=0;i<8;++i){
        glm::vec3 c{i&1?mx.x:mn.x,i&2?mx.y:mn.y,i&4?mx.z:mn.z};
        baseY=std::min(baseY,(rot*glm::vec4(c,1.0f)).y);
    }
    return baseY;
}
} // namespace
GlbRobustBounds RobustGlbBounds(const std::vector<GlbSamplePoint>& samples){
    GlbRobustBounds out;
    if(samples.size()<16) return out;
    glm::vec3 mn=samples[0].pos, mx=samples[0].pos;
    double totalWeight=0;
    for(auto&sp:samples){ mn=glm::min(mn,sp.pos); mx=glm::max(mx,sp.pos);
                          totalWeight+=sp.weight; }
    if(totalWeight<=0) return out;
    // A bin counts as populated above a tiny fraction of total
    // area; runs break on (near-)empty bins, which is exactly the
    // gap between the field and a detached scoring table.
    const double threshold=totalWeight*0.00005;
    const float binM=0.10f;
    for(int axis=0;axis<3;++axis){
        float lo=mn[axis], hi=mx[axis];
        if(hi-lo<binM){ out.mn[axis]=lo; out.mx[axis]=hi; continue; }
        int nb=(int)((hi-lo)/binM)+1;
        std::vector<double> hist(nb,0.0);
        for(auto&sp:samples){
            int b=std::clamp((int)((sp.pos[axis]-lo)/binM),0,nb-1);
            hist[b]+=sp.weight;
        }
        // Largest run (by area) of populated bins, allowing up to
        // two empty bins inside (doorways/gaps in the perimeter).
        int bestStart=0,bestEnd=nb-1; double bestWeight=-1;
        int runStart=-1,gap=0; double runWeight=0;
        auto closeRun=[&](int endExclusive){
            if(runStart>=0&&runWeight>bestWeight){
                bestWeight=runWeight; bestStart=runStart;
                bestEnd=endExclusive-1-gap; // trim trailing gap bins
            }
            runStart=-1; gap=0; runWeight=0;
        };
        for(int b=0;b<nb;++b){
            if(hist[b]>=threshold){
                if(runStart<0) runStart=b;
                gap=0; runWeight+=hist[b];
            }else if(runStart>=0){
                if(++gap>2) closeRun(b);
            }
        }
        closeRun(nb);
        out.mn[axis]=lo+bestStart*binM;
        out.mx[axis]=std::min(hi,lo+(bestEnd+1)*binM);
    }
    out.valid=true;
    return out;
}
glm::mat4 GlbPreviewModelMatrix(glm::vec3 mn, glm::vec3 mx){
    glm::mat4 rot=GlbAxisRotation(mn,mx);
    glm::vec3 ctr=(mn+mx)*0.5f;
    glm::vec3 c2=glm::vec3(rot*glm::vec4(ctr,1.0f));
    return glm::translate(glm::mat4(1.0f),
        glm::vec3{-c2.x,-TransformedMinY(rot,mn,mx),-c2.z})*rot;
}
glm::mat4 GlbPreviewModelMatrix(glm::vec3 mn, glm::vec3 mx,
                                const GlbRobustBounds& robust,
                                glm::dvec3 visualOffsetM, double visualYawDeg){
    glm::mat4 rot=GlbAxisRotation(mn,mx);
    glm::vec3 ctr=robust.valid?(robust.mn+robust.mx)*0.5f:(mn+mx)*0.5f;
    glm::vec3 c2=glm::vec3(rot*glm::vec4(ctr,1.0f));
    float baseY=robust.valid?TransformedMinY(rot,robust.mn,robust.mx)
                            :TransformedMinY(rot,mn,mx);
    glm::mat4 model=glm::translate(glm::mat4(1.0f),
        glm::vec3{-c2.x,-baseY,-c2.z})*rot;
    if(visualYawDeg!=0.0)
        model=glm::rotate(glm::mat4(1.0f),
            glm::radians((float)visualYawDeg),glm::vec3{0,1,0})*model;
    // NWU offset (x length, y width, z up) -> engine (y, z, x).
    glm::vec3 engOff{(float)visualOffsetM.y,(float)visualOffsetM.z,
                     (float)visualOffsetM.x};
    return glm::translate(glm::mat4(1.0f),engOff)*model;
}
glm::vec3 FreeFlyCamera::Forward() const {
    double yaw=yawDeg*3.14159265358979/180.0;
    double pitch=pitchDeg*3.14159265358979/180.0;
    return {(float)(std::sin(yaw)*std::cos(pitch)),
            (float)std::sin(pitch),
            (float)(-std::cos(yaw)*std::cos(pitch))};
}
glm::mat4 FreeFlyCamera::View() const {
    glm::vec3 fwd=Forward();
    glm::vec3 up{0,1,0};
    if(std::abs(fwd.y)>0.99f) up={0,0,-1};
    return glm::lookAt(eyePos,eyePos+fwd,up);
}
glm::mat4 FreeFlyCamera::Projection(float aspect) const {
    return glm::perspective(glm::radians(fovDeg),
                            std::max(0.1f,aspect),0.05f,300.0f);
}
void FreeFlyCamera::LookFrom(glm::vec3 eye,glm::vec3 tgt,float fov){
    eyePos=eye; SetFov(fov);
    glm::vec3 dir=tgt-eye;
    if(glm::length(dir)<1e-6f) return;
    dir=glm::normalize(dir);
    pitchDeg=std::clamp((float)std::asin(std::clamp(dir.y,-1.0f,1.0f))*57.29578f,-89.0f,89.0f);
    yawDeg=(float)std::atan2(dir.x,-dir.z)*57.29578f;
}
void FreeFlyCamera::SetFov(float f){ fovDeg=std::clamp(f,15.0f,120.0f); }
void FreeFlyCamera::Look(float dx,float dy){
    yawDeg+=dx*0.25f;
    pitchDeg=std::clamp(pitchDeg-dy*0.25f,-89.0f,89.0f);
}
void FreeFlyCamera::MoveLocal(float forward,float right,float up,
                            float dt,float speedMps){
    if(dt<=0||speedMps<=0) return;
    glm::vec3 fwd=Forward();
    glm::vec3 rgt=glm::cross(fwd,glm::vec3{0,1,0});
    rgt=glm::length(rgt)<1e-6f?glm::vec3{1,0,0}:glm::normalize(rgt);
    eyePos+=(fwd*forward+rgt*right+glm::vec3{0,1,0}*up)*(speedMps*dt);
}
void FreeFlyCamera::AdjustFlySpeed(float wheelSteps){
    flySpeedMps=std::clamp(flySpeedMps*std::pow(1.2f,wheelSteps),0.5f,30.0f);
}
void FreeFlyCamera::FrameField(double lengthM,double widthM){
    // Same starting viewpoint the old orbit default framed:
    // eye up and to the Red side, looking at field center.
    float distance=std::clamp((float)std::max(lengthM,widthM)*1.15f,6.0f,60.0f);
    double yaw=-35.0*3.14159265358979/180.0;
    double pitch=38.0*3.14159265358979/180.0;
    glm::vec3 eye{(float)(std::cos(pitch)*std::sin(yaw)),
                  (float)std::sin(pitch),
                  (float)(std::cos(pitch)*std::cos(yaw))};
    LookFrom(eye*distance,{0,0,0},fovDeg);
}
void FreeFlyCamera::PresetTop(double lengthM,double widthM){
    float distance=std::clamp((float)std::max(lengthM,widthM)*1.05f,6.0f,60.0f);
    // Nearly straight down (pitch -85) so view up stays defined.
    LookFrom({0,distance*0.996f,distance*0.087f},{0,0,0},fovDeg);
}
bool FreeFlyCamera::PresetStationCamera(const Field::FieldManifest& m,
                                      const std::string& stationKey){
    auto it=m.allianceStations.find(stationKey);
    if(it==m.allianceStations.end()) return false;
    auto&v=it->second; double L=m.fieldLengthM,W=m.fieldWidthM;
    auto eyeE=Field::FieldCoords::WpiNwuToEngine({v.camXM,v.camYM,v.camZM},L,W);
    double h=v.camHeadingDeg*3.14159265358979/180.0;
    double p=v.camPitchDeg*3.14159265358979/180.0;
    glm::dvec3 dir{std::cos(p)*std::cos(h),std::cos(p)*std::sin(h),std::sin(p)};
    auto tgtE=Field::FieldCoords::WpiNwuToEngine(
        {v.camXM+dir.x*10,v.camYM+dir.y*10,v.camZM+dir.z*10},L,W);
    LookFrom({(float)eyeE.x,(float)eyeE.y,(float)eyeE.z},
             {(float)tgtE.x,(float)tgtE.y,(float)tgtE.z},(float)v.camFovDeg);
    return true;
}

namespace {
void PushTri(PreviewMesh& m,glm::vec3 a,glm::vec3 b,glm::vec3 c){
    glm::vec3 n=glm::normalize(glm::cross(b-a,c-a));
    unsigned base=(unsigned)(m.verts.size()/6);
    for(auto v:{a,b,c})
        m.verts.insert(m.verts.end(),{v.x,v.y,v.z,n.x,n.y,n.z});
    m.indices.insert(m.indices.end(),{base,base+1,base+2});
}
void PushQuad(PreviewMesh& m,glm::vec3 a,glm::vec3 b,glm::vec3 c,glm::vec3 d){
    PushTri(m,a,b,c); PushTri(m,a,c,d);
}
} // namespace
PreviewMesh MakeBoxMesh(){
    PreviewMesh m; const float h=0.5f;
    // Outward-wound faces (CCW seen from outside).
    PushQuad(m,{-h,-h,h},{h,-h,h},{h,h,h},{-h,h,h});       // +Z
    PushQuad(m,{h,-h,-h},{-h,-h,-h},{-h,h,-h},{h,h,-h});   // -Z
    PushQuad(m,{h,-h,h},{h,-h,-h},{h,h,-h},{h,h,h});       // +X
    PushQuad(m,{-h,-h,-h},{-h,-h,h},{-h,h,h},{-h,h,-h});   // -X
    PushQuad(m,{-h,h,h},{h,h,h},{h,h,-h},{-h,h,-h});       // +Y
    PushQuad(m,{-h,-h,-h},{h,-h,-h},{h,-h,h},{-h,-h,h});   // -Y
    return m;
}
PreviewMesh MakeWedgeMesh(){
    // High edge at +Z top, slope down to -Z bottom edge.
    PreviewMesh m; const float h=0.5f;
    glm::vec3 a{-h,-h,-h},b{h,-h,-h},c{h,-h,h},d{-h,-h,h};
    glm::vec3 e{h,h,h},f{-h,h,h};
    PushQuad(m,a,b,c,d);          // bottom -Y
    PushQuad(m,d,c,e,f);          // back +Z
    PushTri(m,a,d,f);             // left triangle -X
    PushTri(m,b,e,c);             // right triangle +X
    PushQuad(m,a,f,e,b);          // slope
    return m;
}
PreviewMesh MakeCylinderMesh(){
    PreviewMesh m; const int SEG=24;
    for(int i=0;i<SEG;++i){
        float a0=(float)i/SEG*6.2831853f, a1=(float)(i+1)/SEG*6.2831853f;
        glm::vec3 p0{std::cos(a0),-0.5f,std::sin(a0)},p1{std::cos(a1),-0.5f,std::sin(a1)};
        glm::vec3 p2{std::cos(a1),0.5f,std::sin(a1)},p3{std::cos(a0),0.5f,std::sin(a0)};
        PushQuad(m,p0,p3,p2,p1);
        PushTri(m,{0,0.5f,0},p3,p2);
        PushTri(m,{0,-0.5f,0},p1,p0);
    }
    return m;
}
PreviewScene FilterPreviewScene(const PreviewScene& s,const PreviewLayers& layers){
    PreviewScene out;
    for(auto&b:s.boxes) if(layers.Visible(b.layer)) out.boxes.push_back(b);
    for(auto&c:s.cylinders) if(layers.Visible(c.layer)) out.cylinders.push_back(c);
    for(auto&h:s.hulls) if(layers.Visible(h.layer)) out.hulls.push_back(h);
    if(layers.labels) out.labels=s.labels;
    return out;
}
bool ProjectToScreen(const glm::vec3& world,const glm::mat4& vp,
                     glm::vec2 vpMin,glm::vec2 vpSize,glm::vec2& out){
    glm::vec4 clip=vp*glm::vec4(world,1.0f);
    if(clip.w<=0.0f) return false;
    glm::vec3 ndc=glm::vec3(clip)/clip.w;
    if(ndc.z<-1.0f||ndc.z>1.0f) return false;
    out={vpMin.x+(ndc.x*0.5f+0.5f)*vpSize.x,
         vpMin.y+(0.5f-ndc.y*0.5f)*vpSize.y};
    return true;
}

bool RayFromScreen(glm::vec2 screen,glm::vec2 vpMin,glm::vec2 vpSize,
                   const glm::mat4& vp,glm::vec3& outOrigin,glm::vec3& outDir){
    if(vpSize.x<=0||vpSize.y<=0) return false;
    float ndcX=((screen.x-vpMin.x)/vpSize.x)*2.0f-1.0f;
    float ndcY=1.0f-((screen.y-vpMin.y)/vpSize.y)*2.0f;
    glm::mat4 inv=glm::inverse(vp);
    glm::vec4 nearP=inv*glm::vec4(ndcX,ndcY,-1.0f,1.0f);
    glm::vec4 farP=inv*glm::vec4(ndcX,ndcY,1.0f,1.0f);
    if(std::abs(nearP.w)<1e-9f||std::abs(farP.w)<1e-9f) return false;
    outOrigin=glm::vec3(nearP)/nearP.w;
    glm::vec3 far3=glm::vec3(farP)/farP.w;
    glm::vec3 d=far3-outOrigin;
    if(glm::length(d)<1e-9f) return false;
    outDir=glm::normalize(d);
    return true;
}
namespace {
// Engine-frame rotation for a preview item from NWU
// yaw/pitch/roll: Ry(yaw) * Rx(-pitch) * Rz(roll). Columns
// are local engine axes (x=width,y=up,z=length) in world.
glm::mat3 PreviewRotation(float yawDeg,float pitchDeg,float rollDeg){
    float y=glm::radians(yawDeg), p=glm::radians(-pitchDeg),
          r=glm::radians(rollDeg);
    glm::mat3 ry{glm::vec3{std::cos(y),0,-std::sin(y)},
                 glm::vec3{0,1,0},
                 glm::vec3{std::sin(y),0,std::cos(y)}};
    glm::mat3 rx{glm::vec3{1,0,0},
                 glm::vec3{0,std::cos(p),std::sin(p)},
                 glm::vec3{0,-std::sin(p),std::cos(p)}};
    glm::mat3 rz{glm::vec3{std::cos(r),std::sin(r),0},
                 glm::vec3{-std::sin(r),std::cos(r),0},
                 glm::vec3{0,0,1}};
    return ry*rx*rz;
}
glm::vec3 CylinderAxis(const PreviewCylinder& cy){
    // Local axis NWU: Bar +Y, Cylinder/Capsule +Z. Rotate by
    // full orientation, then NWU->engine (y,z,x).
    glm::dmat3 r=Field::ColliderRotationDeg(
        cy.yawDeg,cy.pitchDeg,cy.rollDeg);
    glm::dvec3 a=r*(cy.horizontal?glm::dvec3{0,1,0}
                                 :glm::dvec3{0,0,1});
    return glm::normalize(glm::vec3{(float)a.y,(float)a.z,(float)a.x});
}
// Ray vs rotated box (slab test in box space). t>0 hit distance.
bool RayBox(glm::vec3 o,glm::vec3 d,const PreviewBox& b,float& outT){
    glm::mat3 rot=PreviewRotation(b.yawDeg,b.pitchDeg,b.rollDeg);
    glm::vec3 rel=o-b.center;
    glm::vec3 lo=glm::transpose(rot)*rel;
    glm::vec3 ld=glm::transpose(rot)*d;
    glm::vec3 half=glm::max(b.halfExtents,glm::vec3{0.12f,0.12f,0.12f});
    float tMin=0.0f,tMax=1e30f;
    for(int axis=0;axis<3;++axis){
        if(std::abs(ld[axis])<1e-9f){
            if(lo[axis]<-half[axis]||lo[axis]>half[axis]) return false;
        }else{
            float t1=(-half[axis]-lo[axis])/ld[axis];
            float t2=( half[axis]-lo[axis])/ld[axis];
            if(t1>t2) std::swap(t1,t2);
            tMin=std::max(tMin,t1); tMax=std::min(tMax,t2);
            if(tMin>tMax) return false;
        }
    }
    outT=tMin; return true;
}
bool RayCylinder(glm::vec3 o,glm::vec3 d,const PreviewCylinder& cy,float& outT,bool exact=false){
    // Finite cylinder, any axis: vertical = engine +Y (Z up);
    // Bar = horizontal, NWU local +Y turned by yaw, which is
    // engine (cos yaw, 0, -sin yaw). Same axis the renderer
    // and physics use, so picking matches what is drawn.
    glm::vec3 axis=CylinderAxis(cy);
    glm::vec3 rel=o-cy.center;
    float hh=exact?cy.halfHeight:std::max(cy.halfHeight,0.12f);
    float r=exact?cy.radius:std::max(cy.radius,0.05f);
    // Decompose into axial + perpendicular parts; circle test
    // in the perpendicular plane, slab test along the axis.
    glm::vec3 dPerp=d-axis*glm::dot(d,axis);
    glm::vec3 relPerp=rel-axis*glm::dot(rel,axis);
    float a=glm::dot(dPerp,dPerp);
    float tEnter=0.0f,tExit=1e30f;
    if(a<1e-12f){
        if(glm::dot(relPerp,relPerp)>r*r) return false;
    }else{
        float b=2.0f*glm::dot(relPerp,dPerp);
        float cc=glm::dot(relPerp,relPerp)-r*r;
        float disc=b*b-4.0f*a*cc;
        if(disc<0) return false;
        float sq=std::sqrt(disc);
        tEnter=std::max(0.0f,(-b-sq)/(2.0f*a));
        tExit=(-b+sq)/(2.0f*a);
        if(tExit<0) return false;
    }
    float dAx=glm::dot(d,axis), relAx=glm::dot(rel,axis);
    if(std::abs(dAx)<1e-9f){
        if(relAx<-hh||relAx>hh) return false;
    }else{
        float t1=(-hh-relAx)/dAx, t2=(hh-relAx)/dAx;
        if(t1>t2) std::swap(t1,t2);
        tEnter=std::max(tEnter,t1); tExit=std::min(tExit,t2);
        if(tEnter>tExit) return false;
    }
    outT=tEnter; return true;
}
// Ray vs one triangle (Moller-Trumbore, both windings).
bool RayTriangle(glm::vec3 o,glm::vec3 d,glm::vec3 a,glm::vec3 b,
                 glm::vec3 c,float& outT){
    glm::vec3 e1=b-a,e2=c-a;
    glm::vec3 p=glm::cross(d,e2);
    float det=glm::dot(e1,p);
    if(std::abs(det)<1e-12f) return false;
    float inv=1.0f/det;
    glm::vec3 tv=o-a;
    float u=glm::dot(tv,p)*inv;
    if(u<0||u>1) return false;
    glm::vec3 q=glm::cross(tv,e1);
    float w=glm::dot(d,q)*inv;
    if(w<0||u+w>1) return false;
    float t=glm::dot(e2,q)*inv;
    if(t<=0) return false;
    outT=t; return true;
}
} // namespace
PreviewSelection PickPreview(const PreviewScene& scene,glm::vec3 o,glm::vec3 d){
    PreviewSelection best; float bestT=1e30f;
    for(auto&b:scene.boxes){
        if(b.pickKind==PickKind::None) continue;
        float t; if(RayBox(o,d,b,t)&&t<bestT){ bestT=t; best={b.pickKind,b.pickIndex}; }
    }
    for(auto&cy:scene.cylinders){
        if(cy.pickKind==PickKind::None) continue;
        float t; if(RayCylinder(o,d,cy,t)&&t<bestT){ bestT=t; best={cy.pickKind,cy.pickIndex}; }
    }
    for(auto&h:scene.hulls){
        if(h.pickKind==PickKind::None) continue;
        for(size_t t=0;t+2<h.tris.size();t+=3){
            float dist;
            if(RayTriangle(o,d,h.tris[t],h.tris[t+1],h.tris[t+2],dist)&&
               dist<bestT){ bestT=dist; best={h.pickKind,h.pickIndex}; }
        }
    }
    return best;
}
namespace {
// Measure identity of a preview item, falling back to the
// editor pick identity for hand-built test scenes.
FaceKind ItemFaceKind(FaceKind fk,PickKind pk){
    if(fk!=FaceKind::None) return fk;
    switch(pk){ case PickKind::Collider: return FaceKind::Collider;
        case PickKind::Zone: return FaceKind::Zone;
        case PickKind::Spawn: return FaceKind::Spawn;
        default: return FaceKind::None; }
}
FaceHit PickSceneFaceImpl(const PreviewScene& scene,glm::vec3 o,
                          glm::vec3 d,bool collidersOnly){
    FaceHit best; float bestT=1e30f;
    for(auto&b:scene.boxes){
        FaceKind fk=ItemFaceKind(b.faceKind,b.pickKind);
        if(fk==FaceKind::None) continue;
        if(collidersOnly&&fk!=FaceKind::Collider) continue;
        glm::mat3 rot=PreviewRotation(b.yawDeg,b.pitchDeg,b.rollDeg);
        glm::vec3 rel=o-b.center;
        glm::vec3 lo=glm::transpose(rot)*rel;
        glm::vec3 ld=glm::transpose(rot)*d;
        float tMin=0.0f,tMax=1e30f; int hitAxis=-1; float hitSign=0;
        bool miss=false;
        for(int axis=0;axis<3&&!miss;++axis){
            float half=b.halfExtents[axis];
            if(std::abs(ld[axis])<1e-9f){
                if(lo[axis]<-half||lo[axis]>half) miss=true;
            }else{
                float t1=(-half-lo[axis])/ld[axis];
                float t2=( half-lo[axis])/ld[axis];
                float sign=-1.0f;
                if(t1>t2){ std::swap(t1,t2); sign=1.0f; }
                if(t1>tMin){ tMin=t1; hitAxis=axis; hitSign=sign; }
                tMax=std::min(tMax,t2);
                if(tMin>tMax) miss=true;
            }
        }
        if(miss||hitAxis<0||tMin>=bestT) continue;
        bestT=tMin;
        glm::vec3 nLocal{0,0,0}; nLocal[hitAxis]=hitSign;
        auto toWorld=[&](glm::vec3 p){ return b.center+rot*p; };
        best.kind=fk;
        best.index=b.faceIndex>=0?b.faceIndex:b.pickIndex;
        best.subIndex=b.faceSubIndex; best.label=b.faceLabel;
        best.point=o+d*tMin;
        best.normal=glm::normalize(toWorld(nLocal)-b.center);
        // Face quad corners (local, then world).
        int a1=(hitAxis+1)%3, a2=(hitAxis+2)%3;
        best.cornerCount=4;
        const float s[4][2]={{-1,-1},{1,-1},{1,1},{-1,1}};
        for(int k=0;k<4;++k){
            glm::vec3 p{0,0,0};
            p[hitAxis]=hitSign*b.halfExtents[hitAxis];
            p[a1]=s[k][0]*b.halfExtents[a1];
            p[a2]=s[k][1]*b.halfExtents[a2];
            best.corners[k]=toWorld(p);
        }
        best.center=(best.corners[0]+best.corners[1]+
                     best.corners[2]+best.corners[3])*0.25f;
        best.distance=bestT;
    }
    // Cylinder / Bar / Capsule colliders: exact surface, radial
    // or cap normal, face center at mid-height / cap center.
    for(auto&cy:scene.cylinders){
        FaceKind fk=ItemFaceKind(cy.faceKind,cy.pickKind);
        if(fk==FaceKind::None) continue;
        if(collidersOnly&&fk!=FaceKind::Collider) continue;
        float t; if(!RayCylinder(o,d,cy,t,true)||t>=bestT) continue;
        glm::vec3 axis=CylinderAxis(cy);
        glm::vec3 pt=o+d*t;
        float ax=glm::dot(pt-cy.center,axis);
        glm::vec3 radial=pt-cy.center-axis*ax;
        float rl=glm::length(radial);
        bool cap=std::abs(ax)>=cy.halfHeight-1e-5f&&rl<cy.radius-1e-5f;
        bestT=t; best={}; best.kind=fk;
        best.index=cy.faceIndex>=0?cy.faceIndex:cy.pickIndex;
        best.subIndex=cy.faceSubIndex; best.label=cy.faceLabel;
        best.point=pt; best.distance=t;
        if(cap){
            float sign=ax>=0?1.0f:-1.0f;
            best.normal=axis*sign;
            best.center=cy.center+axis*(sign*cy.halfHeight);
        }else{
            best.normal=rl>1e-9f?radial/rl:glm::vec3{1,0,0};
            best.center=cy.center+best.normal*cy.radius;
        }
        // Highlight quad tangent at the hit point.
        glm::vec3 u=glm::normalize(glm::cross(best.normal,
            std::abs(best.normal.y)<0.9f?glm::vec3{0,1,0}
                                        :glm::vec3{1,0,0}));
        glm::vec3 v=glm::cross(best.normal,u);
        float q=std::max(cy.radius,0.05f);
        best.cornerCount=4;
        best.corners[0]=pt-u*q-v*q; best.corners[1]=pt+u*q-v*q;
        best.corners[2]=pt+u*q+v*q; best.corners[3]=pt-u*q+v*q;
    }
    // Hull colliders: exact hull face triangle, outward normal.
    for(auto&h:scene.hulls){
        FaceKind fk=ItemFaceKind(h.faceKind,h.pickKind);
        if(fk==FaceKind::None) continue;
        if(collidersOnly&&fk!=FaceKind::Collider) continue;
        for(size_t t=0;t+2<h.tris.size();t+=3){
            float dist;
            if(!RayTriangle(o,d,h.tris[t],h.tris[t+1],
                            h.tris[t+2],dist)||dist>=bestT)
                continue;
            bestT=dist; best={}; best.kind=fk;
            best.index=h.faceIndex>=0?h.faceIndex:h.pickIndex;
            best.subIndex=h.faceSubIndex; best.label=h.faceLabel;
            best.point=o+d*dist; best.distance=dist;
            glm::vec3 n=glm::cross(h.tris[t+1]-h.tris[t],
                                   h.tris[t+2]-h.tris[t]);
            float len=glm::length(n);
            best.normal=len>1e-12f?n/len:glm::vec3{0,1,0};
            if(glm::dot(best.normal,d)>0) best.normal=-best.normal;
            best.cornerCount=3;
            best.corners[0]=h.tris[t]; best.corners[1]=h.tris[t+1];
            best.corners[2]=h.tris[t+2];
            best.center=(h.tris[t]+h.tris[t+1]+h.tris[t+2])/3.0f;
        }
    }
    return best;
}
} // namespace
FaceHit PickColliderFace(const PreviewScene& scene,glm::vec3 o,glm::vec3 d){
    return PickSceneFaceImpl(scene,o,d,true);
}
FaceHit PickSceneFace(const PreviewScene& scene,glm::vec3 o,glm::vec3 d){
    return PickSceneFaceImpl(scene,o,d,false);
}
FaceHit NearestFaceHit(const FaceHit& a,const FaceHit& b){
    if(!a.Valid()) return b;
    if(!b.Valid()) return a;
    return b.distance<a.distance?b:a;
}
FaceHit PickVisualFace(const std::vector<glm::vec3>& v,
                       glm::vec3 o,glm::vec3 d){
    FaceHit best; float bestT=1e30f;
    for(size_t i=0;i+2<v.size();i+=3){
        glm::vec3 a=v[i],b=v[i+1],cc=v[i+2];
        glm::vec3 e1=b-a,e2=cc-a;
        glm::vec3 p=glm::cross(d,e2);
        float det=glm::dot(e1,p);
        if(std::abs(det)<1e-12f) continue;
        float inv=1.0f/det;
        glm::vec3 tv=o-a;
        float u=glm::dot(tv,p)*inv;
        if(u<0||u>1) continue;
        glm::vec3 q=glm::cross(tv,e1);
        float w=glm::dot(d,q)*inv;
        if(w<0||u+w>1) continue;
        float t=glm::dot(e2,q)*inv;
        if(t<=0||t>=bestT) continue;
        bestT=t;
        best.kind=FaceKind::Visual; best.index=(int)(i/3);
        best.point=o+d*t;
        glm::vec3 n=glm::cross(e1,e2);
        float len=glm::length(n);
        best.normal=len>1e-12f?n/len:glm::vec3{0,1,0};
        if(glm::dot(best.normal,d)>0) best.normal=-best.normal;
        best.cornerCount=3;
        best.corners[0]=a; best.corners[1]=b; best.corners[2]=cc;
        best.center=(a+b+cc)/3.0f; best.distance=t;
    }
    return best;
}
FaceGroup ConnectedObjectGroup(const std::vector<glm::vec3>& positions,
                               const std::vector<unsigned>& indices,
                               int seedTri){
    FaceGroup g;
    std::vector<int> tris=ExpandConnectedTriangles(
        positions,indices,{seedTri},2.0,100000);
    if(tris.empty()) return g;
    glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
    for(int t:tris) for(int k=0;k<3;++k){
        glm::dvec3 v=positions[indices[t*3+k]];
        mn=glm::min(mn,v); mx=glm::max(mx,v);
    }
    g.valid=true; g.triIndices=tris;
    g.boundsMin=mn; g.boundsMax=mx;
    g.boundsCenter=(mn+mx)*0.5;
    g.centroid=g.boundsCenter;
    return g;
}
FaceMeasure MeasureFaces(const FaceHit& first,const FaceHit& second){
    FaceMeasure r;
    if(!first.Valid()||!second.Valid()) return r;
    r.valid=true;
    r.deltaEngineM=glm::dvec3(second.point)-glm::dvec3(first.point);
    auto engToNwu=[](glm::dvec3 e){ return glm::dvec3{e.z,e.x,e.y}; };
    // Engine (x=width,y=up,z=length) -> NWU (x=length,y=width,z=up).
    r.deltaNwuM=engToNwu(r.deltaEngineM);
    r.distanceM=glm::length(r.deltaEngineM);
    glm::dvec3 cd=glm::dvec3(second.center)-glm::dvec3(first.center);
    r.centerDeltaNwuM=engToNwu(cd);
    r.centerDistanceM=glm::length(cd);
    glm::dvec3 n=glm::dvec3(first.normal);
    double nl=glm::length(n);
    n=nl>1e-12?n/nl:glm::dvec3{0,1,0};
    r.planeDistanceM=glm::dot(r.deltaEngineM,n);
    // Project onto the first face normal only: tangential click
    // offset (different spots on parallel faces) is discarded.
    // Moving the second face by -plane*n lands it ON the first;
    // moving the first by +plane*n lands it on the second.
    r.moveSecondDeltaNwuM=engToNwu(-r.planeDistanceM*n);
    r.moveFirstDeltaNwuM=engToNwu(r.planeDistanceM*n);
    // Legacy mixed-pair fields: the visual side moves onto the
    // collider face, colliders move onto the visual face,
    // whichever order they were clicked in.
    if(first.kind==FaceKind::Collider&&second.kind==FaceKind::Visual){
        r.snapVisualDeltaNwuM=r.moveSecondDeltaNwuM;
        r.snapColliderDeltaNwuM=r.moveFirstDeltaNwuM;
    }else if(first.kind==FaceKind::Visual&&
             second.kind==FaceKind::Collider){
        r.snapVisualDeltaNwuM=r.moveFirstDeltaNwuM;
        r.snapColliderDeltaNwuM=r.moveSecondDeltaNwuM;
    }else{
        r.snapVisualDeltaNwuM=r.moveSecondDeltaNwuM;
        r.snapColliderDeltaNwuM=r.moveSecondDeltaNwuM;
    }
    r.snapAxis=0;
    for(int i=1;i<3;++i)
        if(std::abs(r.snapVisualDeltaNwuM[i])>
           std::abs(r.snapVisualDeltaNwuM[r.snapAxis])) r.snapAxis=i;
    r.snapAmountM=r.snapVisualDeltaNwuM[r.snapAxis];
    int nonzero=0;
    for(int i=0;i<3;++i)
        if(std::abs(r.snapVisualDeltaNwuM[i])>1e-9) ++nonzero;
    r.snapAxisAligned=nonzero<=1;
    if(nonzero==0){ r.snapAxis=-1; r.snapAmountM=0; }
    return r;
}
FaceGroup GroupCoplanarFace(const std::vector<glm::vec3>& pos,
                            const std::vector<unsigned>& idx,
                            int seedTri,double planeTolM){
    FaceGroup g;
    size_t triCount=idx.size()/3;
    if(seedTri<0||(size_t)seedTri>=triCount) return g;
    auto tri=[&](size_t t,int k)->glm::dvec3{
        return glm::dvec3(pos[idx[t*3+k]]); };
    glm::dvec3 a=tri(seedTri,0),b=tri(seedTri,1),cc=tri(seedTri,2);
    glm::dvec3 n=glm::cross(b-a,cc-a);
    double nl=glm::length(n);
    if(nl<1e-14) return g;
    n/=nl;
    double planeD=glm::dot(n,a);
    const double cosTol=0.9995; // ~1.8 degrees
    // Coplanar candidates.
    std::vector<char> cand(triCount,0);
    std::vector<int> candList;
    for(size_t t=0;t<triCount;++t){
        glm::dvec3 p0=tri(t,0);
        if(std::abs(glm::dot(n,p0)-planeD)>planeTolM) continue;
        glm::dvec3 p1=tri(t,1),p2=tri(t,2);
        if(std::abs(glm::dot(n,p1)-planeD)>planeTolM) continue;
        if(std::abs(glm::dot(n,p2)-planeD)>planeTolM) continue;
        glm::dvec3 m=glm::cross(p1-p0,p2-p0);
        double ml=glm::length(m);
        if(ml<1e-14) continue;
        if(std::abs(glm::dot(n,m/ml))<cosTol) continue;
        cand[t]=1; candList.push_back((int)t);
    }
    if(!cand[seedTri]) return g;
    // Quantized vertex key (0.1 mm) -> candidate triangles.
    struct Key{ long long x,y,z;
        bool operator==(const Key&o) const {
            return x==o.x&&y==o.y&&z==o.z; } };
    struct KeyHash{ size_t operator()(const Key&k) const {
        size_t h=(size_t)(k.x*1000003LL^k.y);
        return h*1000003u^(size_t)k.z; } };
    auto keyOf=[&](glm::dvec3 p){
        return Key{llround(p.x*10000.0),llround(p.y*10000.0),
                   llround(p.z*10000.0)}; };
    std::unordered_map<Key,std::vector<int>,KeyHash> byVert;
    byVert.reserve(candList.size()*3);
    for(int t:candList)
        for(int k=0;k<3;++k) byVert[keyOf(tri(t,k))].push_back(t);
    // BFS over edge-sharing (>=2 shared vertices) neighbors.
    std::vector<char> inGroup(triCount,0);
    std::vector<int> stack{seedTri};
    inGroup[seedTri]=1;
    std::unordered_map<int,int> shared;
    while(!stack.empty()){
        int t=stack.back(); stack.pop_back();
        g.triIndices.push_back(t);
        shared.clear();
        for(int k=0;k<3;++k){
            auto it=byVert.find(keyOf(tri(t,k)));
            if(it==byVert.end()) continue;
            for(int nb:it->second)
                if(nb!=t&&!inGroup[nb]) shared[nb]++;
        }
        for(auto&[nb,count]:shared){
            if(inGroup[nb]) continue;
            // Adjacent = shared edge. Either 2 shared vertices,
            // or a T-junction: collinear overlapping edge parts
            // (one face's corner lands mid-edge of the other,
            // common in CAD tessellation). Corner-touching
            // triangles have zero overlap and stay separate.
            bool adjacent=count>=2;
            if(!adjacent){
                for(int e1=0;e1<3&&!adjacent;++e1){
                    glm::dvec3 a1=tri(t,e1),a2=tri(t,(e1+1)%3);
                    glm::dvec3 da=a2-a1; double la=glm::length(da);
                    if(la<1e-12) continue;
                    da/=la;
                    for(int e2=0;e2<3;++e2){
                        glm::dvec3 b1=tri(nb,e2),b2=tri(nb,(e2+1)%3);
                        glm::dvec3 db=b2-b1; double lb=glm::length(db);
                        if(lb<1e-12) continue;
                        if(std::abs(glm::dot(da,db/lb))<0.9995) continue;
                        // b1 on a's line?
                        glm::dvec3 rel=b1-a1;
                        if(glm::length(rel-da*glm::dot(rel,da))>1e-4)
                            continue;
                        double s1=glm::dot(b1-a1,da);
                        double s2=glm::dot(b2-a1,da);
                        double lo=std::max(0.0,std::min(s1,s2));
                        double hi=std::min(la,std::max(s1,s2));
                        if(hi-lo>1e-4){ adjacent=true; break; }
                    }
                }
            }
            if(adjacent){ inGroup[nb]=1; stack.push_back(nb); }
        }
    }
    // Area-weighted centroid + bounds.
    glm::dvec3 weighted{0,0,0};
    bool first=true;
    for(int t:g.triIndices){
        glm::dvec3 p0=tri(t,0),p1=tri(t,1),p2=tri(t,2);
        double area=0.5*glm::length(glm::cross(p1-p0,p2-p0));
        weighted+=area*(p0+p1+p2)/3.0;
        g.areaM2+=area;
        for(glm::dvec3 p:{p0,p1,p2}){
            if(first){ g.boundsMin=g.boundsMax=p; first=false; }
            g.boundsMin=glm::min(g.boundsMin,p);
            g.boundsMax=glm::max(g.boundsMax,p);
        }
    }
    if(g.areaM2<1e-14) return FaceGroup{};
    g.centroid=weighted/g.areaM2;
    g.boundsCenter=(g.boundsMin+g.boundsMax)*0.5;
    g.normal=n;
    g.valid=true;
    return g;
}
// --- Generate collider from visual faces ----------------------
namespace {
// Quantized vertex key (0.1 mm), shared by expansion adjacency.
struct VKey{ long long x,y,z;
    bool operator==(const VKey&o) const {
        return x==o.x&&y==o.y&&z==o.z; } };
struct VKeyHash{ size_t operator()(const VKey&k) const {
    size_t h=(size_t)(k.x*1000003LL^k.y);
    return h*1000003u^(size_t)k.z; } };
VKey KeyOf(glm::dvec3 p){
    return {llround(p.x*10000.0),llround(p.y*10000.0),
            llround(p.z*10000.0)}; }
constexpr double kPi=3.141592653589793;
// Largest eigenvector of a symmetric 3x3 (power iteration with
// shifts so a zero/negative-dominant spectrum still converges).
glm::dvec3 LargestEigenvector(double m[3][3]){
    double shift=std::abs(m[0][0])+std::abs(m[1][1])+std::abs(m[2][2])+1e-12;
    glm::dvec3 v{1,0.37,0.73};
    for(int it=0;it<200;++it){
        glm::dvec3 w{m[0][0]*v.x+m[0][1]*v.y+m[0][2]*v.z+shift*v.x,
                     m[1][0]*v.x+m[1][1]*v.y+m[1][2]*v.z+shift*v.y,
                     m[2][0]*v.x+m[2][1]*v.y+m[2][2]*v.z+shift*v.z};
        double l=glm::length(w);
        if(l<1e-18) break;
        w/=l;
        if(glm::length(w-v)<1e-12||glm::length(w+v)<1e-12){ v=w; break; }
        v=w;
    }
    return v;
}
// Algebraic (Kasa) circle fit; false when degenerate.
bool FitCircle2D(const std::vector<glm::dvec2>& pts,
                 const std::vector<double>& wts,
                 glm::dvec2& center,double& radius){
    double sw=0,sx=0,sy=0,sxx=0,syy=0,sxy=0,sxz=0,syz=0,sz=0;
    for(size_t i=0;i<pts.size();++i){
        double w=wts[i],x=pts[i].x,y=pts[i].y,z=x*x+y*y;
        sw+=w; sx+=w*x; sy+=w*y; sxx+=w*x*x; syy+=w*y*y;
        sxy+=w*x*y; sxz+=w*x*z; syz+=w*y*z; sz+=w*z;
    }
    if(sw<=0) return false;
    // Solve [sxx sxy sx; sxy syy sy; sx sy sw] [A B C]^T =
    // [sxz syz sz]^T, center=(A/2,B/2), r=sqrt(C+|center|^2).
    double a[3][4]={{sxx,sxy,sx,sxz},{sxy,syy,sy,syz},{sx,sy,sw,sz}};
    for(int col=0;col<3;++col){
        int piv=col;
        for(int r=col+1;r<3;++r)
            if(std::abs(a[r][col])>std::abs(a[piv][col])) piv=r;
        if(std::abs(a[piv][col])<1e-18) return false;
        if(piv!=col) for(int k=0;k<4;++k) std::swap(a[piv][k],a[col][k]);
        for(int r=0;r<3;++r){ if(r==col) continue;
            double f=a[r][col]/a[col][col];
            for(int k=col;k<4;++k) a[r][k]-=f*a[col][k]; }
    }
    center={a[0][3]/a[0][0]/2,a[1][3]/a[1][1]/2};
    double r2=a[2][3]/a[2][2]+glm::dot(center,center);
    if(r2<=0) return false;
    radius=std::sqrt(r2);
    return radius>1e-6&&radius<100.0;
}
struct Sample{ glm::dvec3 p; double w; };
double PercentileRadius(std::vector<double> d,double q=0.95){
    if(d.empty()) return 0;
    std::sort(d.begin(),d.end());
    size_t i=std::min(d.size()-1,(size_t)(q*d.size()));
    return d[i];
}

double BoxSdf(glm::dvec3 local,glm::dvec3 half){
    glm::dvec3 q=glm::abs(local)-half;
    glm::dvec3 o=glm::max(q,glm::dvec3{0,0,0});
    return glm::length(o)+std::min(std::max(q.x,std::max(q.y,q.z)),0.0);
}
} // namespace

std::vector<int> ExpandConnectedTriangles(
        const std::vector<glm::vec3>& pos,
        const std::vector<unsigned>& idx,
        const std::vector<int>& seedTris,double marginM,
        size_t maxTris){
    std::vector<int> out;
    size_t triCount=idx.size()/3;
    if(triCount==0||seedTris.empty()) return out;
    auto tri=[&](size_t t,int k)->glm::dvec3{
        return glm::dvec3(pos[idx[t*3+k]]); };
    glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
    std::unordered_set<int> seeds;
    for(int t:seedTris){
        if(t<0||(size_t)t>=triCount) continue;
        seeds.insert(t);
        for(int k=0;k<3;++k){ glm::dvec3 p=tri(t,k);
            mn=glm::min(mn,p); mx=glm::max(mx,p); }
    }
    if(seeds.empty()) return out;
    double margin=std::max(0.0,marginM);
    // Hard distance bound from the seed center as well as the
    // expanded bounds: one face must not crawl across a whole
    // connected assembly (the 40k-triangle hub grab).
    glm::dvec3 seedCenter=(mn+mx)*0.5;
    double maxDist=std::max(1.0,1.25*glm::length(mx-mn)+margin);
    mn-=margin; mx+=margin;
    // Candidates: centroid inside the expanded seed bounds
    // (seeds always in). Adjacency only among candidates, so a
    // multi-million-triangle submesh stays one scan + small BFS.
    std::vector<char> cand(triCount,0);
    std::vector<int> candList;
    for(size_t t=0;t<triCount;++t){
        bool in=seeds.count((int)t)>0;
        if(!in){
            glm::dvec3 c=(tri(t,0)+tri(t,1)+tri(t,2))/3.0;
            in=c.x>=mn.x&&c.x<=mx.x&&c.y>=mn.y&&c.y<=mx.y&&
               c.z>=mn.z&&c.z<=mx.z&&
               glm::length(c-seedCenter)<=maxDist;
        }
        if(in){ cand[t]=1; candList.push_back((int)t); }
    }
    std::unordered_map<VKey,std::vector<int>,VKeyHash> byVert;
    byVert.reserve(candList.size()*3);
    for(int t:candList)
        for(int k=0;k<3;++k) byVert[KeyOf(tri(t,k))].push_back(t);
    // Face normals for the sharp-edge gate (abs dot: GLB
    // winding is not consistent across parts).
    auto triNormal=[&](int t)->glm::dvec3{
        glm::dvec3 cr=glm::cross(tri(t,1)-tri(t,0),
                                 tri(t,2)-tri(t,0));
        double l=glm::length(cr);
        return l>1e-14?cr/l:glm::dvec3{0,0,1}; };
    std::vector<char> inGroup(triCount,0);
    std::vector<int> stack(seeds.begin(),seeds.end());
    for(int t:stack) inGroup[t]=1;
    std::unordered_map<int,int> shared;
    while(!stack.empty()&&out.size()<maxTris){
        int t=stack.back(); stack.pop_back();
        out.push_back(t);
        shared.clear();
        for(int k=0;k<3;++k){
            auto it=byVert.find(KeyOf(tri(t,k)));
            if(it==byVert.end()) continue;
            for(int nb:it->second)
                if(nb!=t&&!inGroup[nb]) shared[nb]++;
        }
        glm::dvec3 n=triNormal(t);
        for(auto&[nb,count]:shared)
            if(count>=2&&!inGroup[nb]&&
               std::abs(glm::dot(n,triNormal(nb)))>0.259){
                // cos(75 deg): smooth/curved surface of the
                // same part; sharper = part boundary.
                inGroup[nb]=1; stack.push_back(nb); }
    }
    return out;
}

std::vector<ColliderCandidate> FitColliderCandidates(
        const std::vector<FitTriangle>& tris,bool autoRotate,
        double hullTolM,size_t hullMaxVerts,
        const std::vector<FitTriangle>& seedTris){
    std::vector<ColliderCandidate> out;
    if(tris.empty()) return out;
    // Area-weighted surface samples (centroid + vertices),
    // strided so huge expansions stay fast; bounds/normals use
    // every triangle.
    std::vector<Sample> samples;
    glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
    glm::dvec3 centroid{0,0,0}; double totalArea=0;
    struct TriInfo{ glm::dvec3 n; double area; glm::dvec3 c; };
    std::vector<TriInfo> infos; infos.reserve(tris.size());
    size_t stride=std::max<size_t>(1,tris.size()/20000);
    for(size_t i=0;i<tris.size();++i){
        auto&a=tris[i].v[0]; auto&b=tris[i].v[1]; auto&c=tris[i].v[2];
        glm::dvec3 cr=glm::cross(b-a,c-a);
        double area=0.5*glm::length(cr);
        glm::dvec3 n=area>1e-14?cr/(2*area):glm::dvec3{0,0,1};
        glm::dvec3 ctr=(a+b+c)/3.0;
        infos.push_back({n,area,ctr});
        centroid+=area*ctr; totalArea+=area;
        for(auto&p:tris[i].v){ mn=glm::min(mn,p); mx=glm::max(mx,p); }
        if(i%stride==0&&area>0){
            samples.push_back({ctr,area});
            for(auto&p:tris[i].v) samples.push_back({p,area/3.0});
        }
    }
    if(totalArea<1e-12||samples.empty()) return out;
    centroid/=totalArea;
    glm::dvec3 extent=mx-mn;
    double diag=std::max(1e-6,glm::length(extent));
    double tol=std::max(0.003,0.003*diag);
    auto score=[&](ColliderCandidate& cand,auto&& sdf){
        double sw=0,se=0,covered=0;
        for(auto&s:samples){
            double d=std::abs(sdf(s.p));
            sw+=s.w; se+=s.w*d*d;
            if(d<=tol) covered+=s.w;
        }
        cand.rmsM=std::sqrt(se/std::max(1e-18,sw));
        cand.coverage=covered/std::max(1e-18,sw);
        cand.score=cand.rmsM+(1.0-cand.coverage)*0.10*diag;
    };
    // Horizontal PCA yaw (points, area-weighted samples).
    double cov[3][3]={};
    for(auto&s:samples){
        glm::dvec3 d=s.p-centroid;
        double v[3]={d.x,d.y,d.z};
        for(int i=0;i<3;++i) for(int j=0;j<3;++j)
            cov[i][j]+=s.w*v[i]*v[j];
    }
    double covXY[3][3]={{cov[0][0],cov[0][1],0},
                        {cov[1][0],cov[1][1],0},{0,0,0}};
    glm::dvec3 pca=LargestEigenvector(covXY);
    double pcaYaw=std::atan2(pca.y,pca.x);
    auto localBounds=[&](double yaw,glm::dvec3& center,
                         glm::dvec3& half){
        double cs=std::cos(-yaw),sn=std::sin(-yaw);
        glm::dvec3 lmn{1e30,1e30,1e30},lmx{-1e30,-1e30,-1e30};
        for(auto&t:tris) for(auto&p:t.v){
            glm::dvec3 l{cs*p.x-sn*p.y,sn*p.x+cs*p.y,p.z};
            lmn=glm::min(lmn,l); lmx=glm::max(lmx,l);
        }
        glm::dvec3 lc=(lmn+lmx)*0.5;
        half=glm::max((lmx-lmn)*0.5,glm::dvec3{0.005,0.005,0.005});
        double c2=std::cos(yaw),s2=std::sin(yaw);
        center={c2*lc.x-s2*lc.y,s2*lc.x+c2*lc.y,lc.z};
    };
    auto toLocal=[&](glm::dvec3 p,glm::dvec3 center,double yaw){
        glm::dvec3 d=p-center;
        double cs=std::cos(-yaw),sn=std::sin(-yaw);
        return glm::dvec3{cs*d.x-sn*d.y,sn*d.x+cs*d.y,d.z};
    };
    // Full-orientation frame bounds/scoring (R columns = local
    // axes in NWU). This is what lets a sloped face fit a
    // pitched box instead of a flat yaw-only bounding box.
    auto frameBounds=[&](const glm::dmat3& r,glm::dvec3& center,
                         glm::dvec3& half){
        glm::dvec3 lmn{1e30,1e30,1e30},lmx{-1e30,-1e30,-1e30};
        glm::dmat3 rt=glm::transpose(r);
        for(auto&tr:tris) for(auto&pt:tr.v){
            glm::dvec3 l=rt*pt;
            lmn=glm::min(lmn,l); lmx=glm::max(lmx,l);
        }
        glm::dvec3 lc=(lmn+lmx)*0.5;
        half=glm::max((lmx-lmn)*0.5,glm::dvec3{0.005,0.005,0.005});
        center=r*lc;
    };
    // Dominant sloped normal (area-weighted, sign-aligned,
    // z>0): the ramp face Asher clicked. slopeN valid when
    // slopeArea>0.
    glm::dvec3 slopeN{0,0,1}; double slopeArea=0;
    if(autoRotate){
        // Reference = largest sloped face; only near-parallel
        // normals join the cluster (side faces of a pitched
        // box are also "sloped" and would skew the average).
        glm::dvec3 ref{0,0,1}; double refArea=0;
        for(auto&in:infos){
            double nz=std::abs(in.n.z);
            if(nz<0.15||nz>0.97) continue;
            if(in.area>refArea){ refArea=in.area;
                ref=in.n.z<0?-in.n:in.n; }
        }
        glm::dvec3 acc{0,0,0};
        if(refArea>0) for(auto&in:infos){
            double nz=std::abs(in.n.z);
            if(nz<0.15||nz>0.97) continue;
            glm::dvec3 n=in.n.z<0?-in.n:in.n;
            if(glm::dot(n,ref)<0.99) continue;
            acc+=n*in.area; slopeArea+=in.area;
        }
        if(slopeArea>0&&glm::length(acc)>1e-12)
            slopeN=glm::normalize(acc);
        else slopeArea=0;
    }
    // --- Box (best yaw of PCA / axis-aligned) ---
    {
        ColliderCandidate best; bool have=false;
        // Yaw candidates: PCA, axis-aligned, and the dominant
        // horizontal face normals (exact for a rotated box,
        // where sample PCA is biased by tessellation).
        std::vector<double> boxYaws=autoRotate
            ?std::vector<double>{pcaYaw,0.0}
            :std::vector<double>{0.0};
        if(autoRotate){
            std::vector<std::pair<double,double>> byArea;
            for(auto&in:infos){
                if(std::abs(in.n.z)>0.3) continue;
                byArea.push_back({in.area,
                    std::atan2(in.n.y,in.n.x)});
            }
            std::sort(byArea.rbegin(),byArea.rend());
            for(size_t i=0;i<byArea.size()&&i<8;++i){
                boxYaws.push_back(byArea[i].second);
                boxYaws.push_back(byArea[i].second+kPi/2);
            }
        }
        for(double yaw:boxYaws){
            glm::dvec3 center,half; localBounds(yaw,center,half);
            ColliderCandidate cand;
            cand.collider.shape="Box"; cand.collider.centerM=center;
            cand.collider.halfExtentsM=half;
            cand.collider.yawDeg=yaw*180.0/kPi;
            cand.volumeM3=8*half.x*half.y*half.z;
            score(cand,[&](glm::dvec3 p){
                return BoxSdf(toLocal(p,center,yaw),half); });
            if(!have||cand.score<best.score){ best=cand; have=true; }
        }
        std::string bestNote=autoRotate
            ?"bounding box at PCA/axis yaw"
            :"axis-aligned bounding box (auto-rotate off)";
        if(autoRotate){
            // Oriented frames: dominant face normal as local Z
            // (X = uphill in the face plane) and 3D PCA axes.
            std::vector<std::pair<glm::dmat3,std::string>> frames;
            {
                glm::dvec3 n{0,0,1}; double ba=-1;
                for(auto&in:infos)
                    if(in.area>ba){ ba=in.area;
                        n=in.n.z<0?-in.n:in.n; }
                if(slopeArea>0) n=slopeN;
                glm::dvec3 up{0,0,1};
                glm::dvec3 x=up-n*glm::dot(up,n);
                if(glm::length(x)<1e-6)
                    x={std::cos(pcaYaw),std::sin(pcaYaw),0};
                else x=glm::normalize(x);
                // x must be perpendicular to n; re-orthogonalize
                // after the PCA fallback too.
                x=glm::normalize(x-n*glm::dot(x,n));
                glm::dvec3 y=glm::cross(n,x);
                frames.push_back({glm::dmat3{x,y,n},
                    slopeArea>0?"pitched box matched to sloped face"
                               :"box matched to dominant face"});
            }
            {
                glm::dvec3 a1=LargestEigenvector(cov);
                double lam=0;
                for(int i=0;i<3;++i) for(int j=0;j<3;++j)
                    lam+=a1[i]*cov[i][j]*a1[j];
                double def[3][3];
                for(int i=0;i<3;++i) for(int j=0;j<3;++j)
                    def[i][j]=cov[i][j]-lam*a1[i]*a1[j];
                glm::dvec3 a2=LargestEigenvector(def);
                a2=glm::normalize(a2-a1*glm::dot(a2,a1));
                glm::dvec3 a3=glm::cross(a1,a2);
                frames.push_back({glm::dmat3{a1,a2,a3},
                                  "box at 3D PCA orientation"});
                frames.push_back({glm::dmat3{a2,a3,a1},
                                  "box at 3D PCA orientation"});
            }
            for(auto&[r,note]:frames){
                glm::dvec3 center,half; frameBounds(r,center,half);
                ColliderCandidate cand;
                cand.collider.shape="Box";
                cand.collider.centerM=center;
                cand.collider.halfExtentsM=half;
                Field::ColliderEulerDeg(r,cand.collider.yawDeg,
                    cand.collider.pitchDeg,cand.collider.rollDeg);
                cand.volumeM3=8*half.x*half.y*half.z;
                glm::dmat3 rt=glm::transpose(r);
                score(cand,[&](glm::dvec3 pt){
                    return BoxSdf(rt*(pt-center),half); });
                if(cand.score<best.score){
                    best=cand; bestNote=note; }
            }
        }
        best.note=bestNote;
        out.push_back(best);
    }
    // --- Wedge (slope direction from slanted normals) ---
    {
        glm::dvec2 slopeDir{0,0}; double slopeW=0;
        for(auto&in:infos){
            double nz=std::abs(in.n.z);
            if(nz<0.15||nz>0.97) continue;
            glm::dvec2 h{in.n.x,in.n.y};
            double hl=glm::length(h);
            if(hl<1e-9) continue;
            // Slope normal tilts downhill; sign-align to first.
            glm::dvec2 u=h/hl;
            if(slopeW>0&&glm::dot(u,slopeDir)<0) u=-u;
            slopeDir+=u*in.area; slopeW+=in.area;
        }
        std::vector<double> yaws=autoRotate
            ?std::vector<double>{pcaYaw,0,kPi/2,kPi,3*kPi/2}
            :std::vector<double>{0.0};
        if(autoRotate&&slopeW>0){
            // High edge local +X = uphill = -downhill normal.
            double uphill=std::atan2(-slopeDir.y,-slopeDir.x);
            yaws.insert(yaws.begin(),uphill);
        }
        ColliderCandidate best; bool have=false;
        for(double yaw:yaws){
            glm::dvec3 center,half; localBounds(yaw,center,half);
            if(half.z<0.01) continue;
            ColliderCandidate cand;
            cand.collider.shape="Wedge"; cand.collider.centerM=center;
            cand.collider.halfExtentsM=half;
            cand.collider.yawDeg=yaw*180.0/kPi;
            cand.volumeM3=4*half.x*half.y*half.z;
            score(cand,[&](glm::dvec3 p){
                glm::dvec3 l=toLocal(p,center,yaw);
                double slope=-(half.z*l.x-half.x*l.z)/
                    std::sqrt(half.x*half.x+half.z*half.z);
                return std::max({-(l.z+half.z),l.x-half.x,
                                 std::abs(l.y)-half.y,slope});
            });
            if(!have||cand.score<best.score){ best=cand; have=true; }
        }
        std::string wedgeNote=autoRotate
            ?"ramp, high edge toward yaw"
            :"ramp, high edge toward +X (auto-rotate off)";
        if(autoRotate&&slopeArea>0){
            // Slope-matched wedge: slope angle/direction from
            // the face normal itself, not from the bounding
            // box (which made the slope as steep as the whole
            // hub is tall). Slope plane passes through the
            // sloped-face centroid.
            glm::dvec2 downhill{slopeN.x,slopeN.y};
            double hl=glm::length(downhill);
            if(hl>1e-9&&slopeN.z>1e-9){
                downhill/=hl;
                glm::dvec2 uphill=-downhill;
                double tanSlope=hl/slopeN.z;
                double yaw=std::atan2(uphill.y,uphill.x);
                glm::dvec3 fc{0,0,0}; double fw=0;
                for(auto&in:infos){
                    glm::dvec3 n=in.n.z<0?-in.n:in.n;
                    if(glm::dot(n,slopeN)>0.99){
                        fc+=in.c*in.area; fw+=in.area; }
                }
                if(fw>0) fc/=fw; else fc=centroid;
                double umn=1e30,umx=-1e30,vmn=1e30,vmx=-1e30;
                glm::dvec2 side{-uphill.y,uphill.x};
                for(auto&tr:tris) for(auto&pt:tr.v){
                    double u=uphill.x*pt.x+uphill.y*pt.y;
                    double v=side.x*pt.x+side.y*pt.y;
                    umn=std::min(umn,u); umx=std::max(umx,u);
                    vmn=std::min(vmn,v); vmx=std::max(vmx,v);
                }
                glm::dvec3 half{std::max(0.005,(umx-umn)/2),
                                std::max(0.005,(vmx-vmn)/2),0};
                half.z=std::max(0.005,half.x*tanSlope);
                double umid=(umn+umx)/2, vmid=(vmn+vmx)/2;
                double fcu=uphill.x*fc.x+uphill.y*fc.y;
                glm::dvec3 center{
                    uphill.x*umid+side.x*vmid,
                    uphill.y*umid+side.y*vmid,
                    fc.z-tanSlope*(fcu-umid)};
                ColliderCandidate cand;
                cand.collider.shape="Wedge";
                cand.collider.centerM=center;
                cand.collider.halfExtentsM=half;
                cand.collider.yawDeg=yaw*180.0/kPi;
                cand.volumeM3=4*half.x*half.y*half.z;
                score(cand,[&](glm::dvec3 pt){
                    glm::dvec3 l=toLocal(pt,center,yaw);
                    double slope=-(half.z*l.x-half.x*l.z)/
                        std::sqrt(half.x*half.x+half.z*half.z);
                    return std::max({-(l.z+half.z),l.x-half.x,
                                     std::abs(l.y)-half.y,slope});
                });
                // A ramp face is the top of a solid wedge far
                // more often than a floating sloped plate: when
                // the slope-matched wedge fits about as well as
                // the pitched slab, prefer the wedge. The slab
                // stays in the list as the Box candidate.
                cand.score-=0.01;
                if(!have||cand.score<best.score){
                    best=cand; have=true;
                    char buf[96];
                    std::snprintf(buf,sizeof(buf),
                        "ramp, slope %.1f deg matched to face, "
                        "high edge toward yaw",
                        std::atan(tanSlope)*180.0/kPi);
                    wedgeNote=buf;
                }
            }
        }
        if(have){ best.note=wedgeNote; out.push_back(best); }
    }
    // --- Vertical cylinder + capsule (circle fit in XY) ---
    {
        std::vector<glm::dvec2> pts; std::vector<double> wts;
        for(size_t i=0;i<tris.size();i+=stride){
            if(std::abs(infos[i].n.z)>0.6) continue; // caps/top
            for(auto&p:tris[i].v){
                pts.push_back({p.x,p.y}); wts.push_back(infos[i].area);
            }
        }
        if(pts.size()<12){ // fall back to all points
            pts.clear(); wts.clear();
            for(auto&s:samples){ pts.push_back({s.p.x,s.p.y});
                                 wts.push_back(s.w); }
        }
        glm::dvec2 cc; double r=0;
        if(FitCircle2D(pts,wts,cc,r)){
            // Kasa radius is biased low when cap/sphere points
            // creep in; the surface radius is the outer shell.
            std::vector<double> radial;
            for(auto&q:pts) radial.push_back(glm::length(q-cc));
            r=std::max(r,PercentileRadius(radial));
            double hh=std::max(0.005,extent.z/2);
            double cz=(mn.z+mx.z)/2;
            ColliderCandidate cyl;
            cyl.collider.shape="Cylinder";
            cyl.collider.centerM={cc.x,cc.y,cz};
            cyl.collider.halfExtentsM={r,r,hh};
            cyl.collider.radiusM=r; cyl.collider.halfHeightM=hh;
            cyl.volumeM3=kPi*r*r*2*hh;
            score(cyl,[&](glm::dvec3 p){
                double radial=glm::length(glm::dvec2{p.x-cc.x,p.y-cc.y})-r;
                double axial=std::abs(p.z-cz)-hh;
                glm::dvec2 q{radial,axial};
                return glm::length(glm::max(q,glm::dvec2{0,0}))+
                       std::min(std::max(q.x,q.y),0.0);
            });
            cyl.note="vertical cylinder (axis Z up), circle fit "
                     "to side faces";
            if(hh<0.25*r)
                cyl.note+=" - FLAT DISC, not along a bar";
            out.push_back(cyl);
            // Capsule: same radius, hemispherical ends; a
            // sphere-ish selection lands here (no Sphere shape).
            double capHh=std::max(0.005,extent.z/2-r);
            ColliderCandidate cap=cyl;
            cap.collider.shape="Capsule";
            cap.collider.halfHeightM=capHh;
            cap.collider.halfExtentsM={r,r,capHh+r};
            cap.volumeM3=kPi*r*r*2*capHh+4.0/3.0*kPi*r*r*r;
            score(cap,[&](glm::dvec3 p){
                double dz=std::max(0.0,std::abs(p.z-cz)-capHh);
                double radial=glm::length(glm::dvec2{p.x-cc.x,p.y-cc.y});
                return std::sqrt(radial*radial+dz*dz)-r;
            });
            cap.note="vertical capsule, axis Z up (sphere "
                     "approximation)";
            // Sphere-ish: radius from 3D distance to center
            // (XY circle fit underestimates a ball).
            {
                std::vector<double> dist;
                for(auto&sm:samples)
                    dist.push_back(glm::length(sm.p-
                        glm::dvec3{cc.x,cc.y,cz}));
                double rSph=PercentileRadius(dist);
                if(rSph>r*1.01&&std::abs(extent.z-2*rSph)<
                        0.35*std::max(extent.z,2*rSph)){
                    ColliderCandidate sph=cap;
                    double hh2=std::max(0.005,extent.z/2-rSph);
                    sph.collider.radiusM=rSph;
                    sph.collider.halfHeightM=hh2;
                    sph.collider.halfExtentsM={rSph,rSph,hh2+rSph};
                    sph.volumeM3=kPi*rSph*rSph*2*hh2+
                                 4.0/3.0*kPi*rSph*rSph*rSph;
                    score(sph,[&](glm::dvec3 p){
                        double dz=std::max(0.0,
                            std::abs(p.z-cz)-hh2);
                        double radial=glm::length(
                            glm::dvec2{p.x-cc.x,p.y-cc.y});
                        return std::sqrt(radial*radial+dz*dz)-rSph;
                    });
                    if(sph.score<cap.score) cap=sph;
                }
            }
            out.push_back(cap);
        }
    }
    // --- Bar: horizontal cylinder, axis from normals + PCA ---
    {
        glm::dvec3 axis=LargestEigenvector(cov);
        for(int iter=0;iter<3;++iter){
            // Side normals are perpendicular to the axis: axis =
            // smallest eigenvector of their covariance =
            // largest eigenvector of (trace*I - covN).
            double covN[3][3]={}; double used=0;
            for(auto&in:infos){
                if(std::abs(glm::dot(in.n,axis))>0.5) continue;
                double v[3]={in.n.x,in.n.y,in.n.z};
                for(int i=0;i<3;++i) for(int j=0;j<3;++j)
                    covN[i][j]+=in.area*v[i]*v[j];
                used+=in.area;
            }
            if(used<=0) break;
            double tr=covN[0][0]+covN[1][1]+covN[2][2];
            double m[3][3];
            for(int i=0;i<3;++i) for(int j=0;j<3;++j)
                m[i][j]=(i==j?tr:0.0)-covN[i][j];
            glm::dvec3 next=LargestEigenvector(m);
            if(glm::dot(next,axis)<0) next=-next;
            axis=next;
        }
        // Bars can incline now (pitch/roll): keep the full 3D
        // axis. Auto-rotate off: axis forced along Y (yaw 0).
        if(!autoRotate) axis={0,1,0};
        if(glm::length(axis)>1e-9){
            glm::dvec3 a=glm::normalize(axis);
            // Axis is undirected: pick the sign with +Y so
            // yaw lands in (-90,90] instead of 135 for a
            // 45-degree bar.
            if(a.y<0||(a.y==0&&a.x<0)) a=-a;
            glm::dvec3 ref=std::abs(a.z)<0.9?glm::dvec3{0,0,1}
                                            :glm::dvec3{1,0,0};
            glm::dvec3 perp=glm::normalize(glm::cross(ref,a));
            glm::dvec3 perp2=glm::cross(perp,a); // X cross Y = Z
            double tmn=1e30,tmx=-1e30;
            std::vector<glm::dvec2> pts; std::vector<double> wts;
            for(size_t i=0;i<tris.size();i+=stride){
                bool side=std::abs(glm::dot(infos[i].n,a))<0.6;
                for(auto&p:tris[i].v){
                    double t=glm::dot(p,a);
                    tmn=std::min(tmn,t); tmx=std::max(tmx,t);
                    if(side){ pts.push_back({glm::dot(p,perp),
                                             glm::dot(p,perp2)});
                              wts.push_back(infos[i].area); }
                }
            }
            glm::dvec2 cc; double r=0;
            if(pts.size()>=12&&FitCircle2D(pts,wts,cc,r)){
                std::vector<double> radial;
                for(auto&q:pts) radial.push_back(glm::length(q-cc));
                r=std::max(r,PercentileRadius(radial));
                double tmid=(tmn+tmx)/2;
                double halfLen=std::max(0.005,(tmx-tmn)/2);
                glm::dvec3 center=a*tmid+perp*cc.x+perp2*cc.y;
                ColliderCandidate bar;
                bar.collider.shape="Bar";
                bar.collider.centerM=center;
                bar.collider.halfExtentsM={r,halfLen,r};
                bar.collider.radiusM=r;
                bar.collider.halfHeightM=halfLen;
                // Local +Y = bar axis; X/Z = perp/perp2 frame.
                Field::ColliderEulerDeg(
                    glm::dmat3{perp,a,perp2},bar.collider.yawDeg,
                    bar.collider.pitchDeg,bar.collider.rollDeg);
                bar.volumeM3=kPi*r*r*2*halfLen;
                score(bar,[&](glm::dvec3 p){
                    glm::dvec3 d=p-center;
                    double t=glm::clamp(glm::dot(d,a),-halfLen,halfLen);
                    return glm::length(d-a*t)-r;
                });
                bar.note=autoRotate
                    ?"bar (axis from surface normals, may incline)"
                    :"horizontal bar along Y (auto-rotate off)";
                out.push_back(bar);
            }
        }
    }
    // --- Hull: convex hull of the selection vertices ---
    if(autoRotate)
    // The weird-shaped cover pieces (hub back covers) no
    // primitive fits. Simplified at the editor tolerance,
    // plus an exact-ish 1 mm hull when simplification loses
    // vertices. Flat selections extrude to a thin solid.
    {
        // Hull from the clicked faces only when surrounding
        // geometry was mixed in: hulling the surrounding
        // assembly is what made the hub cover a diamond.
        const std::vector<FitTriangle>& hullTris=
            seedTris.empty()?tris:seedTris;
        std::vector<glm::dvec3> points;
        points.reserve(hullTris.size()*3);
        for(auto&tr:hullTris) for(auto&p:tr.v) points.push_back(p);
        // Seed surface samples for scoring the hull against
        // what the user selected (not the assembly).
        std::vector<Sample> seedSamples;
        double seedArea=0;
        if(!seedTris.empty()){
            size_t sstride=std::max<size_t>(1,seedTris.size()/20000);
            for(size_t i=0;i<seedTris.size();i+=sstride){
                auto&a=seedTris[i].v[0]; auto&b=seedTris[i].v[1];
                auto&c=seedTris[i].v[2];
                double area=0.5*glm::length(glm::cross(b-a,c-a));
                if(area<=0) continue;
                seedArea+=area*(double)sstride;
                seedSamples.push_back({(a+b+c)/3.0,area});
                for(auto&p:seedTris[i].v)
                    seedSamples.push_back({p,area/3.0});
            }
        }
        auto addHull=[&](double tolM,const char* kind){
            Field::Collider c; std::string note;
            if(!Field::BuildHullCollider(points,hullMaxVerts,
                                         tolM,0.012,c,note))
                return;
            auto faces=Field::ConvexHullFaces(c.hullVerticesM);
            if(faces.empty()) return;
            ColliderCandidate cand;
            cand.collider=c;
            cand.volumeM3=Field::HullVolumeM3(c.hullVerticesM,
                                              faces);
            glm::dvec3 ctr=c.centerM;
            if(seedSamples.empty()){
                score(cand,[&](glm::dvec3 p){
                    return Field::HullSignedDistanceM(faces,p-ctr); });
            }else{
                double sw=0,se=0,covered=0;
                for(auto&s:seedSamples){
                    double d=std::abs(
                        Field::HullSignedDistanceM(faces,s.p-ctr));
                    sw+=s.w; se+=s.w*d*d;
                    if(d<=tol) covered+=s.w;
                }
                cand.rmsM=std::sqrt(se/std::max(1e-18,sw));
                cand.coverage=covered/std::max(1e-18,sw);
                cand.score=cand.rmsM+
                    (1.0-cand.coverage)*0.10*diag;
            }
            // Small complexity penalty: a clean primitive
            // that fits well beats a faceted hull of itself.
            // Extra penalty when the seed is a small facet of
            // a big surrounding part (one bar facet): the
            // primitive inferred from surrounding wins; a
            // cover selection still beats the assembly box.
            cand.score+=0.008;
            if(!seedTris.empty()&&totalArea>0)
                cand.score+=0.02*std::max(0.0,
                    1.0-seedArea/totalArea);
            // But when the hull follows the outline tighter
            // than the bounding box (much less volume, no
            // worse surface fit - the cover case, where RMS
            // ties because both contain the selection), the
            // hull is the better collider and ranks first.
            for(auto&other:out)
                if(other.collider.shape=="Box"&&
                   other.coverage>=0.9&&
                   cand.volumeM3<0.92*other.volumeM3&&
                   cand.rmsM<=other.rmsM+0.002)
                    cand.score=std::min(cand.score,
                                        other.score-0.001);
            cand.note=std::string(kind)+": "+note+
                (seedTris.empty()?"":" of selected faces only")+
                " (convex - notches filled)";
            out.push_back(cand);
        };
        size_t hullCandIdx=out.size();
        addHull(hullTolM,"hull");
        // Compound decomposition: a concave/curved selection
        // (funnel cover segment, L) split into overlapping
        // hull parts that hug the notch one convex hull
        // fills. Offered only when it actually beats the
        // single hull's volume.
        {
            std::vector<Field::Collider> parts;
            std::string note;
            if(Field::BuildHullDecomposition(
                   points,4,hullMaxVerts,hullTolM,0.012,
                   parts,note)&&parts.size()>=2){
                struct PartFaces{
                    std::vector<Field::HullFace> faces;
                    glm::dvec3 ctr; };
                std::vector<PartFaces> pf;
                double vol=0; bool ok=true;
                glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
                for(auto&part:parts){
                    auto faces=Field::ConvexHullFaces(
                        part.hullVerticesM);
                    if(faces.empty()){ ok=false; break; }
                    vol+=Field::HullVolumeM3(
                        part.hullVerticesM,faces);
                    pf.push_back({faces,part.centerM});
                    mn=glm::min(mn,part.centerM-part.halfExtentsM);
                    mx=glm::max(mx,part.centerM+part.halfExtentsM);
                }
                double singleVol=hullCandIdx<out.size()
                    ?out[hullCandIdx].volumeM3:0.0;
                if(ok&&(singleVol<=0||vol<0.92*singleVol)){
                    ColliderCandidate cand;
                    cand.parts=parts;
                    cand.collider.shape="Hull";
                    cand.collider.centerM=(mn+mx)*0.5;
                    cand.collider.halfExtentsM=(mx-mn)*0.5;
                    cand.volumeM3=vol;
                    auto dist=[&](glm::dvec3 pt){
                        double best=1e30;
                        for(auto&part:pf)
                            best=std::min(best,
                                Field::HullSignedDistanceM(
                                    part.faces,pt-part.ctr));
                        return best;
                    };
                    if(seedSamples.empty()){
                        score(cand,dist);
                    }else{
                        double sw=0,se=0,covered=0;
                        for(auto&sm:seedSamples){
                            double d=std::abs(dist(sm.p));
                            sw+=sm.w; se+=sm.w*d*d;
                            if(d<=tol) covered+=sm.w;
                        }
                        cand.rmsM=std::sqrt(se/std::max(1e-18,sw));
                        cand.coverage=covered/std::max(1e-18,sw);
                        cand.score=cand.rmsM+
                            (1.0-cand.coverage)*0.10*diag;
                    }
                    cand.score+=0.004+0.002*double(parts.size());
                    if(!seedTris.empty()&&totalArea>0)
                        cand.score+=0.02*std::max(0.0,
                            1.0-seedArea/totalArea);
                    for(auto&other:out)
                        if(other.collider.shape=="Box"&&
                           other.coverage>=0.9&&
                           cand.volumeM3<0.92*other.volumeM3&&
                           cand.rmsM<=other.rmsM+0.002)
                            cand.score=std::min(cand.score,
                                                other.score-0.001);
                    cand.note="compound hull x"+
                        std::to_string(parts.size())+": "+note+
                        (seedTris.empty()?""
                            :" of selected faces only")+
                        " (parts overlap at seams)";
                    out.push_back(cand);
                }
            }
        }
        if(hullTolM>0.0015){
            size_t before=out.size();
            addHull(0.001,"exact hull");
            // Drop the exact one if it is the same hull as
            // the simplified single hull (compound candidate
            // may sit between them in the list).
            if(out.size()>before&&
               hullCandIdx<out.size()&&
               out.back().collider.shape=="Hull"&&
               out[hullCandIdx].collider.shape=="Hull"&&
               out[hullCandIdx].parts.empty()&&
               out.back().collider.hullVerticesM.size()==
                   out[hullCandIdx].collider
                       .hullVerticesM.size())
                out.pop_back();
        }
    }
    for(auto&cand:out){
        // Bar Euler can come out yaw+180/roll 180 for the
        // same axis: fold it back.
        if(cand.collider.shape=="Bar"&&
           std::abs(std::abs(cand.collider.rollDeg)-180)<1e-6){
            cand.collider.yawDeg-=180;
            cand.collider.rollDeg=0;
        }
        // Box/bar axis sign is irrelevant: yaw into (-90,90].
        if((cand.collider.shape=="Box"||
            cand.collider.shape=="Bar")&&
           std::abs(cand.collider.pitchDeg)<1e-9&&
           std::abs(cand.collider.rollDeg)<1e-9){
            double y=cand.collider.yawDeg;
            while(y<=-90) y+=180;
            while(y>90) y-=180;
            cand.collider.yawDeg=y;
        }
    }
    std::sort(out.begin(),out.end(),
              [](const ColliderCandidate&a,const ColliderCandidate&b){
                  return a.score<b.score; });
    return out;
}

std::vector<glm::dvec3> ColliderGhostTriangles(
        const Field::Collider& c){
    std::vector<glm::dvec3> out;
    glm::dmat3 rot=Field::ColliderRotationDeg(c);
    auto xf=[&](glm::dvec3 l){ return c.centerM+rot*l; };
    glm::dvec3 h=glm::max(c.halfExtentsM,
                          glm::dvec3{0.005,0.005,0.005});
    auto quad=[&](glm::dvec3 a,glm::dvec3 b,glm::dvec3 d,glm::dvec3 e){
        out.insert(out.end(),{xf(a),xf(b),xf(d),xf(a),xf(d),xf(e)}); };
    if(c.shape=="Hull"&&c.hullVerticesM.size()>=4){
        for(auto&f:Field::ConvexHullFaces(c.hullVerticesM))
            for(int k=0;k<3;++k)
                out.push_back(xf(c.hullVerticesM[f.v[k]]));
        if(!out.empty()) return out;
    }
    if(c.shape=="Compound"){
        for(auto&part:c.subHullsM)
            for(auto&f:Field::ConvexHullFaces(part))
                for(int k=0;k<3;++k)
                    out.push_back(xf(part[f.v[k]]));
        if(!out.empty()) return out;
    }
    if(c.shape=="Wedge"||c.shape=="Ramp"){
        glm::dvec3 p[6]={{-h.x,-h.y,-h.z},{h.x,-h.y,-h.z},
            {h.x,h.y,-h.z},{-h.x,h.y,-h.z},
            {h.x,-h.y,h.z},{h.x,h.y,h.z}};
        quad(p[0],p[1],p[2],p[3]);       // bottom
        quad(p[1],p[4],p[5],p[2]);       // back
        quad(p[0],p[3],p[5],p[4]);       // slope (approx quad)
        out.insert(out.end(),{xf(p[0]),xf(p[4]),xf(p[1]),
                              xf(p[3]),xf(p[2]),xf(p[5])});
        return out;
    }
    if(c.shape=="Cylinder"||c.shape=="Capsule"||c.shape=="Bar"){
        double r=c.radiusM>0?c.radiusM:std::max(h.x,h.y);
        double hh=c.halfHeightM>0?c.halfHeightM:h.z;
        const int seg=24;
        // Local frame: cylinder/capsule axis +Z; bar axis +Y.
        bool bar=c.shape=="Bar";
        auto ring=[&](double along,double rad){
            std::vector<glm::dvec3> pts;
            for(int i=0;i<seg;++i){
                double t=2*kPi*i/seg;
                double u=rad*std::cos(t),v=rad*std::sin(t);
                pts.push_back(bar?glm::dvec3{u,along,v}
                                  :glm::dvec3{u,v,along});
            }
            return pts;
        };
        std::vector<std::pair<double,double>> profile;
        if(c.shape=="Capsule"){
            for(int i=0;i<=4;++i){ double t=-kPi/2+kPi/2*i/4;
                profile.push_back({-hh+r*std::sin(t),r*std::cos(t)}); }
            for(int i=1;i<=4;++i){ double t=kPi/2*i/4;
                profile.push_back({hh+r*std::sin(t),r*std::cos(t)}); }
        }else{
            profile.push_back({-hh,r});
            profile.push_back({hh,r});
        }
        for(size_t s=0;s+1<profile.size();++s){
            auto r0=ring(profile[s].first,profile[s].second);
            auto r1=ring(profile[s+1].first,profile[s+1].second);
            for(int i=0;i<seg;++i){
                int j=(i+1)%seg;
                out.insert(out.end(),{xf(r0[i]),xf(r0[j]),xf(r1[j]),
                                      xf(r0[i]),xf(r1[j]),xf(r1[i])});
            }
        }
        if(c.shape!="Capsule"){
            auto r0=ring(-hh,r),r1=ring(hh,r);
            glm::dvec3 c0=bar?glm::dvec3{0,-hh,0}:glm::dvec3{0,0,-hh};
            glm::dvec3 c1=bar?glm::dvec3{0,hh,0}:glm::dvec3{0,0,hh};
            for(int i=0;i<seg;++i){
                int j=(i+1)%seg;
                out.insert(out.end(),{xf(c0),xf(r0[j]),xf(r0[i]),
                                      xf(c1),xf(r1[i]),xf(r1[j])});
            }
        }
        return out;
    }
    // Box.
    glm::dvec3 p[8];
    for(int i=0;i<8;++i)
        p[i]={(i&1?h.x:-h.x),(i&2?h.y:-h.y),(i&4?h.z:-h.z)};
    quad(p[0],p[1],p[3],p[2]); quad(p[4],p[6],p[7],p[5]);
    quad(p[0],p[4],p[5],p[1]); quad(p[2],p[3],p[7],p[6]);
    quad(p[0],p[2],p[6],p[4]); quad(p[1],p[5],p[7],p[3]);
    return out;
}
std::vector<glm::dvec3> CandidateGhostTriangles(
        const ColliderCandidate& cand){
    if(cand.parts.size()<=1)
        return ColliderGhostTriangles(cand.collider);
    std::vector<glm::dvec3> out;
    for(auto&part:cand.parts){
        auto tris=ColliderGhostTriangles(part);
        out.insert(out.end(),tris.begin(),tris.end());
    }
    return out;
}

std::vector<TranslucentItem> SortTranslucentBackToFront(
        const PreviewScene& scene,glm::vec3 eye,bool includeOpaqueBoxes){
    std::vector<TranslucentItem> out;
    for(size_t i=0;i<scene.boxes.size();++i){
        auto&b=scene.boxes[i];
        if(b.color.a>=0.99f&&!includeOpaqueBoxes) continue;
        if(b.color.a>=0.99f&&b.layer!=PreviewLayer::Colliders) continue;
        glm::vec3 d=b.center-eye;
        out.push_back({false,false,i,glm::dot(d,d)});
    }
    for(size_t i=0;i<scene.cylinders.size();++i){
        glm::vec3 d=scene.cylinders[i].center-eye;
        out.push_back({true,false,i,glm::dot(d,d)});
    }
    for(size_t i=0;i<scene.hulls.size();++i){
        auto&h=scene.hulls[i];
        if(h.color.a>=0.99f&&!includeOpaqueBoxes) continue;
        if(h.color.a>=0.99f&&h.layer!=PreviewLayer::Colliders)
            continue;
        glm::vec3 d=h.center-eye;
        out.push_back({false,true,i,glm::dot(d,d)});
    }
    std::sort(out.begin(),out.end(),
              [](const TranslucentItem&a,const TranslucentItem&b){
                  return a.distSq>b.distSq; }); // far first
    return out;
}
std::vector<ScreenLabel> DeclutterLabels(std::vector<ScreenLabel> labels){
    std::sort(labels.begin(),labels.end(),[](const ScreenLabel&a,const ScreenLabel&b){
        if(a.priority!=b.priority) return a.priority>b.priority;
        return a.distanceM<b.distanceM;
    });
    struct Rect{ float x0,y0,x1,y1; };
    std::vector<Rect> placed;
    std::vector<ScreenLabel> out;
    for(auto&l:labels){
        float w=7.0f*(float)l.text.size()+10.0f, h=16.0f;
        // Try beside, below, left, above the anchor before hiding.
        const glm::vec2 offsets[]={{4,-6},{4,10},{-w-4,-6},{4,-24},{-w-4,10}};
        bool done=false;
        for(auto off:offsets){
            Rect r{l.pos.x+off.x,l.pos.y+off.y,l.pos.x+off.x+w,l.pos.y+off.y+h};
            bool clash=false;
            for(auto&p:placed)
                if(r.x0<p.x1&&r.x1>p.x0&&r.y0<p.y1&&r.y1>p.y0){ clash=true; break; }
            if(!clash){
                placed.push_back(r);
                ScreenLabel kept=l; kept.pos={r.x0,r.y0};
                out.push_back(kept); done=true; break;
            }
        }
        (void)done; // no free slot: label hidden (decluttered)
    }
    return out;
}
}
