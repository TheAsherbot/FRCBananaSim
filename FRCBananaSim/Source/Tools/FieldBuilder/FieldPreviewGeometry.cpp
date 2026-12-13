#include "Tools/FieldBuilder/FieldPreviewGeometry.h"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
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
                               PreviewSelection selection){
    auto highlight=[&](PickKind k,int i,glm::vec4 c){
        return selection==PreviewSelection{k,i}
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
        if(c.shape=="Cylinder"||c.shape=="Capsule"){
            float r=(float)(c.radiusM>0?c.radiusM:std::max(half.x,half.y));
            float hh=(float)(c.halfHeightM>0?c.halfHeightM:half.z);
            s.cylinders.push_back({PreviewLayer::Colliders,Eng(ctr,L,W),r,hh,
                                   col,false,PickKind::Collider,(int)i});
        }else{
            PreviewBox b{PreviewLayer::Colliders,Eng(ctr,L,W),EngHalf(half),
                         (float)c.yawDeg,col,false,PickKind::Collider,(int)i};
            if(c.shape=="Wedge"||c.shape=="Ramp") b.shape=PreviewShape::Wedge;
            s.boxes.push_back(b);
        }
    }
    // Scoring zones, translucent alliance color.
    for(size_t i=0;i<m.scoringZones.size();++i){ auto&z=m.scoringZones[i];
        glm::vec4 col=highlight(PickKind::Zone,(int)i,
            z.alliance=="Red"?glm::vec4{0.9f,0.25f,0.25f,0.45f}
                             :glm::vec4{0.25f,0.4f,0.95f,0.45f});
        glm::dvec3 ctr=z.centerM;
        if(z.radiusM>0){
            float hh=(float)(z.halfHeightM>0?z.halfHeightM:0.5);
            s.cylinders.push_back({PreviewLayer::Zones,Eng(ctr,L,W),(float)z.radiusM,hh,col,true,
                                   PickKind::Zone,(int)i});
        }else{
            glm::dvec3 half=z.halfExtentsM;
            if(half.z<=0){ half.z=0.5; ctr.z=std::max(ctr.z,0.5); }
            s.boxes.push_back({PreviewLayer::Zones,Eng(ctr,L,W),EngHalf(half),0,col,true,
                               PickKind::Zone,(int)i});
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
                s.boxes.push_back(b);
            }
        }else{
            s.boxes.push_back({PreviewLayer::Spawns,Eng(p,L,W),half,0,
                               highlight(PickKind::Spawn,(int)i,col),true,
                               PickKind::Spawn,(int)i});
        }
    }
    // Spawn grids expand to piece boxes (same as sim load).
    for(auto&g:m.spawnGrids){
        glm::vec3 half{0.075f,0.075f,0.075f}; glm::vec4 col{1.0f,0.78f,0.16f,1.0f};
        double restZ=0.075;
        for(auto&t2:m.pieceTypes) if(t2.id==g.typeId){
            glm::dvec3 sz=t2.EffectiveSizeM();
            half={(float)(sz.y/2),(float)(sz.z/2),(float)(sz.x/2)};
            restZ=t2.RestHeightM();
            col={(float)t2.colorRgb.x,(float)t2.colorRgb.y,(float)t2.colorRgb.z,1.0f};
        }
        for(auto pos:Field::ExpandSpawnGrid(g)){
            if(pos.z<=0) pos.z=restZ;
            s.boxes.push_back({PreviewLayer::Spawns,Eng(pos,L,W),half,0,col,true});
        }
    }
    // Alliance stations: white post + heading tick.
    for(auto&[k,v]:m.allianceStations){
        glm::vec3 base=Eng({v.xM,v.yM,0},L,W);
        s.boxes.push_back({PreviewLayer::Stations,base+glm::vec3{0,0.25f,0},{0.09f,0.25f,0.09f},0,
                           {1,1,1,1},true});
        double h=v.headingDeg*3.14159265358979/180.0;
        glm::vec3 tip=Eng({v.xM+0.6*std::cos(h),v.yM+0.6*std::sin(h),0.05},L,W);
        glm::vec3 mid=(base+tip)*0.5f; mid.y=0.05f;
        float len=glm::length(tip-base);
        s.boxes.push_back({PreviewLayer::Stations,mid,{0.03f,0.03f,len/2},(float)v.headingDeg,
                           {1,1,1,0.9f},true});
        s.labels.push_back({base+glm::vec3{0,0.65f,0},k,20});
    }
    // Driver-station cameras: small cyan boxes at saved eye position.
    for(auto&[k,v]:m.allianceStations){
        s.boxes.push_back({PreviewLayer::Stations,Eng({v.camXM,v.camYM,v.camZM},L,W),
                           {0.06f,0.06f,0.06f},(float)v.camHeadingDeg,
                           {0.2f,0.9f,0.9f,1.0f},true});
    }
    // AprilTags: dark plates at tag pose.
    for(auto&t:tags){
        glm::dvec3 p=t.pos; if(p.z<=0) p.z=0.5;
        s.boxes.push_back({PreviewLayer::AprilTags,Eng(p,L,W),{0.09f,0.09f,0.01f},(float)t.yawDeg,
                           {0.05f,0.05f,0.05f,1.0f},true});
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
glm::vec3 OrbitCamera::Eye() const {
    if(freeEye) return eyePos;
    double yaw=yawDeg*3.14159265358979/180.0;
    double pitch=pitchDeg*3.14159265358979/180.0;
    glm::vec3 off{(float)(std::cos(pitch)*std::sin(yaw)),
                  (float)std::sin(pitch),
                  (float)(std::cos(pitch)*std::cos(yaw))};
    return target+off*distance;
}
glm::mat4 OrbitCamera::View() const {
    if(freeEye){
        glm::vec3 up{0,1,0};
        if(std::abs(glm::normalize(lookTarget-eyePos).y)>0.99f) up={0,0,-1};
        return glm::lookAt(eyePos,lookTarget,up);
    }
    return glm::lookAt(Eye(),target,glm::vec3{0,1,0});
}
glm::mat4 OrbitCamera::Projection(float aspect) const {
    return glm::perspective(glm::radians(fovDeg),
                            std::max(0.1f,aspect),0.05f,300.0f);
}
void OrbitCamera::LookFrom(glm::vec3 eye,glm::vec3 tgt,float fov){
    freeEye=true; eyePos=eye; lookTarget=tgt; SetFov(fov);
}
void OrbitCamera::SetFov(float f){ fovDeg=std::clamp(f,15.0f,120.0f); }
static void ToOrbit(OrbitCamera& c){
    if(!c.freeEye) return;
    glm::vec3 off=c.eyePos-c.lookTarget;
    c.target=c.lookTarget;
    c.distance=std::clamp(glm::length(off),3.0f,80.0f);
    c.pitchDeg=std::clamp((float)std::asin(std::clamp(off.y/std::max(0.001f,glm::length(off)),-1.0f,1.0f))*57.29578f,5.0f,85.0f);
    c.yawDeg=(float)std::atan2(off.x,off.z)*57.29578f;
    c.freeEye=false;
}
void OrbitCamera::MoveLocal(float forward,float right,float up,
                            float dt,float speedMps){
    if(dt<=0||speedMps<=0) return;
    glm::vec3 eye=Eye();
    glm::vec3 fwd=LookTarget()-eye;
    if(glm::length(fwd)<1e-6f) return;
    fwd=glm::normalize(fwd);
    glm::vec3 rgt=glm::cross(fwd,glm::vec3{0,1,0});
    rgt=glm::length(rgt)<1e-6f?glm::vec3{1,0,0}:glm::normalize(rgt);
    glm::vec3 delta=(fwd*forward+rgt*right+
                     glm::vec3{0,1,0}*up)*(speedMps*dt);
    if(freeEye){ eyePos+=delta; lookTarget+=delta; }
    else target+=delta; // eye is derived from target: moves too
}
void OrbitCamera::Drag(float dx,float dy){
    ToOrbit(*this);
    yawDeg-=dx*0.35f;
    pitchDeg=std::clamp(pitchDeg+dy*0.35f,5.0f,85.0f);
}
void OrbitCamera::Pan(float dx,float dy){
    ToOrbit(*this);
    glm::vec3 fwd=glm::normalize(target-Eye());
    glm::vec3 right=glm::normalize(glm::cross(fwd,glm::vec3{0,1,0}));
    glm::vec3 up=glm::cross(right,fwd);
    float scale=distance*0.0016f;
    target+=(-right*dx+up*dy)*scale;
}
void OrbitCamera::Zoom(float wheelSteps){
    ToOrbit(*this);
    distance=std::clamp(distance*std::pow(0.88f,wheelSteps),3.0f,80.0f);
}
void OrbitCamera::FrameField(double lengthM,double widthM){
    freeEye=false; target={0,0,0};
    distance=std::clamp((float)std::max(lengthM,widthM)*1.15f,6.0f,60.0f);
    yawDeg=-35.0f; pitchDeg=38.0f;
}
void OrbitCamera::PresetTop(double lengthM,double widthM){
    freeEye=false; target={0,0,0}; yawDeg=0.0f; pitchDeg=85.0f;
    distance=std::clamp((float)std::max(lengthM,widthM)*1.05f,6.0f,60.0f);
}
bool OrbitCamera::PresetStationCamera(const Field::FieldManifest& m,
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
// Ray vs yaw-rotated box (slab test in box space). t>0 hit distance.
bool RayBox(glm::vec3 o,glm::vec3 d,const PreviewBox& b,float& outT){
    float yaw=glm::radians(b.yawDeg);
    float c=std::cos(-yaw), sn=std::sin(-yaw);
    glm::vec3 rel=o-b.center;
    glm::vec3 lo{c*rel.x+sn*rel.z,rel.y,-sn*rel.x+c*rel.z};
    glm::vec3 ld{c*d.x+sn*d.z,d.y,-sn*d.x+c*d.z};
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
bool RayCylinder(glm::vec3 o,glm::vec3 d,const PreviewCylinder& cy,float& outT){
    // Vertical cylinder: circle in XZ + height slab in Y.
    glm::vec3 rel=o-cy.center;
    float a=d.x*d.x+d.z*d.z;
    float tEnter=0.0f,tExit=1e30f;
    if(a<1e-12f){
        if(rel.x*rel.x+rel.z*rel.z>cy.radius*cy.radius) return false;
    }else{
        float b=2.0f*(rel.x*d.x+rel.z*d.z);
        float cc=rel.x*rel.x+rel.z*rel.z-cy.radius*cy.radius;
        float disc=b*b-4.0f*a*cc;
        if(disc<0) return false;
        float sq=std::sqrt(disc);
        tEnter=std::max(0.0f,(-b-sq)/(2.0f*a));
        tExit=(-b+sq)/(2.0f*a);
        if(tExit<0) return false;
    }
    float hh=std::max(cy.halfHeight,0.12f);
    if(std::abs(d.y)<1e-9f){
        if(rel.y<-hh||rel.y>hh) return false;
    }else{
        float t1=(-hh-rel.y)/d.y, t2=(hh-rel.y)/d.y;
        if(t1>t2) std::swap(t1,t2);
        tEnter=std::max(tEnter,t1); tExit=std::min(tExit,t2);
        if(tEnter>tExit) return false;
    }
    outT=tEnter; return true;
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
    return best;
}
FaceHit PickColliderFace(const PreviewScene& scene,glm::vec3 o,glm::vec3 d){
    FaceHit best; float bestT=1e30f;
    for(auto&b:scene.boxes){
        if(b.pickKind!=PickKind::Collider) continue;
        float yaw=glm::radians(b.yawDeg);
        float c=std::cos(-yaw), sn=std::sin(-yaw);
        glm::vec3 rel=o-b.center;
        glm::vec3 lo{c*rel.x+sn*rel.z,rel.y,-sn*rel.x+c*rel.z};
        glm::vec3 ld{c*d.x+sn*d.z,d.y,-sn*d.x+c*d.z};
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
        float cy=std::cos(yaw), sy=std::sin(yaw);
        auto toWorld=[&](glm::vec3 p){
            return b.center+glm::vec3{cy*p.x+sy*p.z,p.y,-sy*p.x+cy*p.z}; };
        best.kind=FaceKind::Collider; best.index=b.pickIndex;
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
    }
    return best;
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
    }
    return best;
}
FaceMeasure MeasureFaces(const FaceHit& collider,const FaceHit& visual){
    FaceMeasure r;
    if(!collider.Valid()||!visual.Valid()) return r;
    r.valid=true;
    r.deltaEngineM=glm::dvec3(visual.point)-glm::dvec3(collider.point);
    // Engine (x=width,y=up,z=length) -> NWU (x=length,y=width,z=up).
    r.deltaNwuM={r.deltaEngineM.z,r.deltaEngineM.x,r.deltaEngineM.y};
    r.distanceM=glm::length(r.deltaEngineM);
    glm::dvec3 n=glm::dvec3(collider.normal);
    double nl=glm::length(n);
    n=nl>1e-12?n/nl:glm::dvec3{0,1,0};
    r.planeDistanceM=glm::dot(r.deltaEngineM,n);
    // Project onto the face normal only: tangential click offset
    // (different Y/Z click spots on parallel faces) is discarded.
    glm::dvec3 snapVisualEng=-r.planeDistanceM*n;
    glm::dvec3 snapColliderEng=r.planeDistanceM*n;
    auto engToNwu=[](glm::dvec3 e){ return glm::dvec3{e.z,e.x,e.y}; };
    r.snapVisualDeltaNwuM=engToNwu(snapVisualEng);
    r.snapColliderDeltaNwuM=engToNwu(snapColliderEng);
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
std::vector<TranslucentItem> SortTranslucentBackToFront(
        const PreviewScene& scene,glm::vec3 eye,bool includeOpaqueBoxes){
    std::vector<TranslucentItem> out;
    for(size_t i=0;i<scene.boxes.size();++i){
        auto&b=scene.boxes[i];
        if(b.color.a>=0.99f&&!includeOpaqueBoxes) continue;
        if(b.color.a>=0.99f&&b.layer!=PreviewLayer::Colliders) continue;
        glm::vec3 d=b.center-eye;
        out.push_back({false,i,glm::dot(d,d)});
    }
    for(size_t i=0;i<scene.cylinders.size();++i){
        glm::vec3 d=scene.cylinders[i].center-eye;
        out.push_back({true,i,glm::dot(d,d)});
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
