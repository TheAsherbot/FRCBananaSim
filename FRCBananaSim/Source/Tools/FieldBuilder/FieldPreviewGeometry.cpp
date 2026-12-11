#include "Tools/FieldBuilder/FieldPreviewGeometry.h"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cmath>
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
                               const std::vector<Field::AprilTag>& tags){
    PreviewScene s;
    const double L=m.fieldLengthM, W=m.fieldWidthM;
    if(L<=0||W<=0) return s;
    // Carpet plane, center line, alliance walls.
    s.boxes.push_back({{0,-0.025f,0},{(float)W/2,0.025f,(float)L/2},0,
                       {0.12f,0.35f,0.16f,1.0f},false});
    s.boxes.push_back({{0,0.005f,0},{(float)W/2,0.005f,0.03f},0,
                       {1,1,1,0.8f},true});
    s.boxes.push_back({{0,0.25f,(float)-L/2},{(float)W/2,0.25f,0.03f},0,
                       {0.15f,0.3f,0.9f,1.0f},false});   // Blue wall
    s.boxes.push_back({{0,0.25f,(float)L/2},{(float)W/2,0.25f,0.03f},0,
                       {0.9f,0.2f,0.2f,1.0f},false});    // Red wall
    // Colliders: real height and yaw, not flat rectangles.
    for(auto&c:m.colliders){
        glm::dvec3 ctr=c.centerM, half=c.halfExtentsM;
        if(half.z<=0){ half.z=0.25; ctr.z=std::max(ctr.z,0.25); }
        s.boxes.push_back({Eng(ctr,L,W),EngHalf(half),(float)c.yawDeg,
                           {0.70f,0.70f,0.75f,1.0f},false});
    }
    // Scoring zones, translucent alliance color.
    for(auto&z:m.scoringZones){
        glm::vec4 col=z.alliance=="Red"?glm::vec4{0.9f,0.25f,0.25f,0.45f}
                                        :glm::vec4{0.25f,0.4f,0.95f,0.45f};
        glm::dvec3 ctr=z.centerM;
        if(z.radiusM>0){
            float hh=(float)(z.halfHeightM>0?z.halfHeightM:0.5);
            s.cylinders.push_back({Eng(ctr,L,W),(float)z.radiusM,hh,col,true});
        }else{
            glm::dvec3 half=z.halfExtentsM;
            if(half.z<=0){ half.z=0.5; ctr.z=std::max(ctr.z,0.5); }
            s.boxes.push_back({Eng(ctr,L,W),EngHalf(half),0,col,true});
        }
        s.labels.push_back({Eng(ctr,L,W)+glm::vec3{0,0.4f,0},z.id});
    }
    // Piece spawns: small yellow cubes at spawn height.
    for(auto&sp:m.pieceSpawns){
        glm::dvec3 p=sp.positionM; if(p.z<=0) p.z=0.1;
        s.boxes.push_back({Eng(p,L,W),{0.075f,0.075f,0.075f},0,
                           {1.0f,0.78f,0.16f,1.0f},true});
    }
    // Alliance stations: white post + heading tick.
    for(auto&[k,v]:m.allianceStations){
        glm::vec3 base=Eng({v.xM,v.yM,0},L,W);
        s.boxes.push_back({base+glm::vec3{0,0.25f,0},{0.09f,0.25f,0.09f},0,
                           {1,1,1,1},true});
        double h=v.headingDeg*3.14159265358979/180.0;
        glm::vec3 tip=Eng({v.xM+0.6*std::cos(h),v.yM+0.6*std::sin(h),0.05},L,W);
        glm::vec3 mid=(base+tip)*0.5f; mid.y=0.05f;
        float len=glm::length(tip-base);
        s.boxes.push_back({mid,{0.03f,0.03f,len/2},(float)v.headingDeg,
                           {1,1,1,0.9f},true});
        s.labels.push_back({base+glm::vec3{0,0.65f,0},k});
    }
    // AprilTags: dark plates at tag pose.
    for(auto&t:tags){
        glm::dvec3 p=t.pos; if(p.z<=0) p.z=0.5;
        s.boxes.push_back({Eng(p,L,W),{0.09f,0.09f,0.01f},(float)t.yawDeg,
                           {0.05f,0.05f,0.05f,1.0f},true});
        s.labels.push_back({Eng(p,L,W)+glm::vec3{0,0.18f,0},
                            "Tag "+std::to_string(t.id)});
    }
    return s;
}

glm::mat4 GlbPreviewModelMatrix(glm::vec3 mn, glm::vec3 mx){
    glm::vec3 ext=mx-mn, ctr=(mn+mx)*0.5f;
    glm::mat4 rot(1.0f);
    if(ext.z<=ext.x && ext.z<=ext.y){
        // Z-up source -> engine (y, z, -x)
        rot=glm::mat4(glm::vec4{0,0,-1,0},glm::vec4{1,0,0,0},
                      glm::vec4{0,1,0,0},glm::vec4{0,0,0,1});
    } else if(ext.y<=ext.x && ext.y<=ext.z){
        // Y-up source, x=length -> engine (z, y, -x)
        rot=glm::mat4(glm::vec4{0,0,-1,0},glm::vec4{0,1,0,0},
                      glm::vec4{1,0,0,0},glm::vec4{0,0,0,1});
    }
    glm::vec3 c2=glm::vec3(rot*glm::vec4(ctr,1.0f));
    float baseY=std::min({(rot*glm::vec4(mn.x,mn.y,mn.z,1)).y,
        (rot*glm::vec4(mx.x,mx.y,mx.z,1)).y,
        (rot*glm::vec4(mn.x,mx.y,mn.z,1)).y,
        (rot*glm::vec4(mx.x,mn.y,mx.z,1)).y});
    return glm::translate(glm::mat4(1.0f),glm::vec3{-c2.x,-baseY,-c2.z})*rot;
}
glm::vec3 OrbitCamera::Eye() const {
    double yaw=yawDeg*3.14159265358979/180.0;
    double pitch=pitchDeg*3.14159265358979/180.0;
    glm::vec3 off{(float)(std::cos(pitch)*std::sin(yaw)),
                  (float)std::sin(pitch),
                  (float)(std::cos(pitch)*std::cos(yaw))};
    return target+off*distance;
}
glm::mat4 OrbitCamera::View() const {
    return glm::lookAt(Eye(),target,glm::vec3{0,1,0});
}
glm::mat4 OrbitCamera::Projection(float aspect) const {
    return glm::perspective(glm::radians(fovDeg),
                            std::max(0.1f,aspect),0.1f,300.0f);
}
void OrbitCamera::Drag(float dx,float dy){
    yawDeg-=dx*0.35f;
    pitchDeg=std::clamp(pitchDeg+dy*0.35f,5.0f,85.0f);
}
void OrbitCamera::Zoom(float wheelSteps){
    distance=std::clamp(distance*std::pow(0.88f,wheelSteps),3.0f,80.0f);
}
void OrbitCamera::FrameField(double lengthM,double widthM){
    target={0,0,0};
    distance=std::clamp((float)std::max(lengthM,widthM)*1.15f,6.0f,60.0f);
    yawDeg=-35.0f; pitchDeg=38.0f;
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
}
