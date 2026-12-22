// FieldBuilder GUI: season pack manager + collider/zone/spawn/timing
// editors over FieldBuilderState. Zero JSON typing.
//
// Layout matches Sidecar Configurator / CalibrationConfigurator: one
// fullscreen root window, top toolbar (field pack dropdown), fixed
// left panel (import + season settings), center field preview, right
// panel with editor tabs. No free-floating draggable windows.
#include "Tools/FieldBuilder/FieldBuilderState.h"
#include "Tools/FieldBuilder/FieldPreviewGeometry.h"
#include "Tools/FieldBuilder/ExpressionEval.h"
#include "Core/Units/Units.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include "Renderer/GlbMeshLoader.h"
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <imgui/backend/imgui_impl_glfw.h>
#include <imgui/backend/imgui_impl_opengl3.h>
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <vector>
using namespace FRCBananaSim::Tools::FieldBuilder;

// Labeled numeric row: label on the LEFT, box on the right.
// (ImGui's own label renders right of the box and long labels
// ran off the panel - Asher saw only a stray "x" between boxes
// with no idea which box was X, Y or Z.)
// Numeric field that accepts math expressions: type
// "0.901700 / 2" (also + - * / % ^, parentheses, pi) and
// press Enter or click away to evaluate. The value only
// changes on commit, so undo coalescing (which polls the
// manifest) sees one edit per commit. Invalid input turns
// red on Enter and stays editable; clicking away reverts.
static const char* UnitForLabel(const char* label){
    std::string l=label;
    if(l.find("(deg")!=std::string::npos) return "deg";
    if(l.find("(kg")!=std::string::npos) return "kg";
    if(l.find("(s)")!=std::string::npos) return "s";
    if(l.find("(m")!=std::string::npos) return "m";
    return "";
}
static bool ExprInputDouble(const char* id,double* v,
                            const char* unit=""){
    struct EditState{ char buf[160]=""; bool invalid=false;
                      bool refocus=false; std::string error; };
    static std::map<ImGuiID,EditState> edits;
    EditState& st=edits[ImGui::GetID(id)];
    if(st.refocus){ ImGui::SetKeyboardFocusHere(0); st.refocus=false; }
    if(st.invalid)
        ImGui::PushStyleColor(ImGuiCol_FrameBg,
                              ImVec4(0.45f,0.12f,0.12f,1.0f));
    bool entered=ImGui::InputText(id,st.buf,sizeof(st.buf),
                                  ImGuiInputTextFlags_EnterReturnsTrue);
    if(st.invalid) ImGui::PopStyleColor();
    if(ImGui::IsItemEdited()) st.invalid=false;
    bool changed=false;
    if(entered||ImGui::IsItemDeactivatedAfterEdit()){
        double result=0.0; std::string err;
        // Units first (5mm + 7", 1/4rad + 72deg), plain
        // math parser as fallback (^, %, 2pi).
        bool ok=FRCBananaSim::Core::Units::Units::
            EvaluateExpression(st.buf,unit,result,err);
        if(!ok) ok=EvaluateExpression(st.buf,result,&err);
        if(ok){
            if(result!=*v){ *v=result; changed=true; }
            st.invalid=false;
        }else if(entered){
            // Keep the text so it can be fixed; refocus.
            st.invalid=true; st.error=err; st.refocus=true;
        }
        // Invalid on blur: fall through to the reseed below,
        // which reverts the text to the current value.
    }
    if(st.invalid&&ImGui::IsItemHovered())
        ImGui::SetTooltip("Invalid expression: %s",st.error.c_str());
    if(!ImGui::IsItemActive()&&!st.refocus){
        // Not editing: always show the live value (covers
        // undo/align/rotate changing it, Esc, invalid blur).
        std::snprintf(st.buf,sizeof(st.buf),"%.10g",*v);
        st.invalid=false;
    }
    return changed;
}
// Long labels stack ABOVE the box instead of running under
// it (fixed 210px label column overlapped one-way yaw/pitch
// labels in the 420px right panel).
static bool LabelStacks(const char* label){
    return ImGui::CalcTextSize(label).x>
        ImGui::GetContentRegionAvail().x-130.0f;
}
static void LabeledInputDouble(const char* label,double* v){
    ImGui::PushID(label);
    if(LabelStacks(label)){
        ImGui::TextWrapped("%s",label);
        ImGui::SetNextItemWidth(
            std::min(180.0f,ImGui::GetContentRegionAvail().x));
    }else{
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(label);
        ImGui::SameLine(210.0f);
        ImGui::SetNextItemWidth(std::max(80.0f,
            ImGui::GetContentRegionAvail().x));
    }
    ExprInputDouble("##v",v,UnitForLabel(label));
    ImGui::PopID();
}
static void LabeledInputInt(const char* label,int* v){
    ImGui::PushID(label);
    if(LabelStacks(label)){
        ImGui::TextWrapped("%s",label);
        ImGui::SetNextItemWidth(
            std::min(180.0f,ImGui::GetContentRegionAvail().x));
    }else{
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(label);
        ImGui::SameLine(210.0f);
        ImGui::SetNextItemWidth(std::max(80.0f,
            ImGui::GetContentRegionAvail().x));
    }
    double d=(double)*v;
    if(ExprInputDouble("##v",&d)){
        double r=std::round(d);
        if(r>= -2147483648.0&&r<=2147483647.0) *v=(int)r;
    }
    ImGui::PopID();
}
// XYZ stacked, axis named BEFORE each box (one per line so
// nothing runs off the panel):
//   Center (m)
//     X Blue->Red    [ ]
//     Y South->North [ ]
//     Z up           [ ]
static void InputDouble3(const char* label,double* v){
    ImGui::PushID(label);
    ImGui::TextDisabled("%s",label);
    const char* axes[3]={"  X Blue->Red","  Y South->North",
                         "  Z up"};
    for(int i=0;i<3;++i){
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s",axes[i]);
        ImGui::SameLine(150.0f);
        ImGui::SetNextItemWidth(std::max(80.0f,
            ImGui::GetContentRegionAvail().x));
        char id[8]; std::snprintf(id,sizeof(id),"##a%d",i);
        ExprInputDouble(id,&v[i],UnitForLabel(label));
    }
    ImGui::PopID();
}
// Wrapped dim text (TextDisabled does not wrap: long hull/
// compound info ran off the right panel).
static void WrappedDisabled(const char* fmt,...){
    char buf[512]; va_list ap; va_start(ap,fmt);
    std::vsnprintf(buf,sizeof(buf),fmt,ap); va_end(ap);
    ImGui::PushStyleColor(ImGuiCol_Text,
        ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
    ImGui::TextWrapped("%s",buf);
    ImGui::PopStyleColor();
}
// SameLine only when the next button actually fits the
// remaining panel width; otherwise it wraps to a new row.
static void SameLineIfFits(const char* nextLabel){
    float need=ImGui::CalcTextSize(nextLabel).x+
        ImGui::GetStyle().FramePadding.x*2.0f+
        ImGui::GetStyle().ItemSpacing.x;
    if(need<=ImGui::GetContentRegionAvail().x)
        ImGui::SameLine();
}
static void CopyPath(char* dst,size_t cap,const std::filesystem::path& p){
    std::snprintf(dst,cap,"%s",p.string().c_str());
}
// Click-to-select state shared by preview + editors.
struct EditorUiState {
    PreviewSelection selection;
    std::vector<PreviewSelection> multiSelection;
    bool scrollPending=false; // scroll editor to selection next render
    // Per-tab Expand All / Collapse All request for next render:
    // 0 = none, 1 = expand all, -1 = collapse all. Consumed (reset
    // to 0) after the tab renders.
    int forceColliders=0, forceZones=0, forcePieces=0, forceStations=0;
    // Face measure tool: click any two faces - visual-visual,
    // collider-collider, or mixed, in any order. Each click
    // takes the nearest hit of either kind.
    bool measureMode=false;
    // Plane creation picking: 0=off 1=face1 2=face2 3=edge
    int pickTarget=0;
    bool edgeValid=false;
    glm::dvec3 edgePointNwu{0,0,0}, edgeAxisNwu{1,0,0};
    int indicatorPick=-1; // indicator index awaiting face pick
    bool alignMode=false; // Align to Face button: same picking,
                          // align panel is the goal
    FaceHit measureFirst, measureSecond;
    // Grouped visual face per slot (all coplanar connected
    // triangles of a clicked visual face, engine frame).
    FaceGroup groupFirst, groupSecond;
    // Whole visual object (connected triangles) per slot:
    // bounds center = object center, e.g. one Fuel ball.
    FaceGroup objectFirst, objectSecond;
    std::vector<glm::vec3> groupFirstTris, groupSecondTris;
    bool alignAxis[3]={true,true,true};
    int selectedPlane=0;
    bool showPlanes=true;
    double planeOffsetM=0.0, planeAngleDeg=45.0;
    void ClearMeasure(){ measureFirst={}; measureSecond={};
        groupFirst={}; groupSecond={};
        objectFirst={}; objectSecond={};
        groupFirstTris.clear(); groupSecondTris.clear(); }
    // Generate Collider tool: click visual faces to select
    // them (plain click adds, Shift/Ctrl click toggles), fit
    // primitives to the selection + surrounding geometry.
    bool genMode=false;
    struct GenSel{ int subIndex=-1; std::vector<int> triIndices; };
    std::vector<GenSel> genSelection;
    bool genExpand=true;      // include surrounding geometry
    bool genAutoRotate=true;  // rotate fit to match selection
    float genHullTolMm=10.0f; // hull simplification tolerance
    bool genDirty=false;      // refit needed
    std::vector<ColliderCandidate> genCandidates;
    int genChoice=0;
    int genFitTris=0;         // triangles the fit used
    std::vector<glm::vec3> genSelTris; // engine, highlight
    void ClearGen(){ genSelection.clear(); genCandidates.clear();
        genChoice=0; genFitTris=0; genSelTris.clear();
        genDirty=false; }
    // Boolean Cut panel state (shared with the preview so the
    // cutter draws magenta and overlapped bases orange).
    int boolCutter=-1;
    int boolSegments=24;
    bool boolKeepHidden=true;
    std::string boolStatus;
    // Cached overlap list for boolCutter (index, volume m3),
    // recomputed only when the hash of cutter/segments/
    // collider transforms changes - clipping every hull
    // every frame would be wasteful.
    std::vector<std::pair<size_t,double>> boolOverlaps;
    size_t boolOverlapHash=0;
};
// Wrap a discrete edit (add/delete/...) in one undo step.
template<typename F>
static void DiscreteEdit(FieldBuilderState& state,F&& fn){
    state.PushUndoSnapshot(); fn(); state.SyncHistoryBaseline();
}

// Left panel: automatic import + season settings.
static void RenderLeftPanel(FieldBuilderState& state,char* packPath,size_t packPathCap,
                            std::vector<FieldPackEntry>& packs){
    auto& m=state.manifest;
    ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"Season Pack");
    ImGui::Separator();
    ImGui::TextWrapped("Automatic setup: export the field from Fusion "
        "(Field mode), then import that folder here. Colliders, AprilTags "
        "and field size are automatic. Scoring zones, pieces, timing and "
        "stations are seeded defaults - edit those on the right.");
    static char importPath[512]="";
    ImGui::InputText("Fusion export folder",importPath,sizeof(importPath));
    if(ImGui::Button("Import Fusion Export")){
        if(state.ImportFusionExport(importPath,FindFieldsRoot())){
            CopyPath(packPath,packPathCap,state.packDir);
            packs=DiscoverFieldPacks(FindFieldsRoot());
        }
    }
    if(state.lastImport.occurrencesSeen>0)
        ImGui::TextWrapped("Imported: %d colliders, %d skipped visual, %d AprilTags, glb %s",
            state.lastImport.collidersCreated,state.lastImport.skippedVisual,
            state.lastImport.aprilTagsFound,state.lastImport.visualGlbFound?"yes":"no");
    ImGui::Separator();
    if(ImGui::Button("Import AprilTags from WPILib")) state.ScanWpilibAprilTags();
    if(!state.aprilTagStatus.empty()) ImGui::TextWrapped("%s",state.aprilTagStatus.c_str());
    for(size_t i=0;i<state.wpilibLayouts.size();++i){
        auto&c=state.wpilibLayouts[i]; ImGui::PushID(2000+(int)i);
        if(ImGui::Button("Use")){ state.packDir=packPath; state.ImportWpilibAprilTags(i); }
        ImGui::SameLine();
        ImGui::TextWrapped("%s (%d tags, %.2f x %.2f m)",c.displayName.c_str(),
                    c.tagCount,c.fieldLengthM,c.fieldWidthM);
        ImGui::PopID(); }
    ImGui::Separator();
    ImGui::InputText("Pack dir",packPath,packPathCap);
    if(ImGui::Button("Open")) state.LoadPack(packPath);
    ImGui::SameLine(); if(ImGui::Button("Save")){ state.packDir=packPath; state.SavePack(); }
    if(!state.packWarning.empty())
        ImGui::TextColored({1,0.7f,0.25f,1},"Warning: %s",state.packWarning.c_str());
    if(FRCBananaSim::Field::IsLegacyScrambledPack(state.manifest)){
        if(ImGui::Button("Repair Legacy Pack")) state.RepairLegacyPack();
        ImGui::TextWrapped("Scrambled axes / root slab detected. "
                           "Repair permutes colliders to NWU and reseeds "
                           "zones/spawns/stations (undoable).");
    }
    if(!state.lastError.empty()) ImGui::TextColored({1,0.4f,0.4f,1},"%s",state.lastError.c_str());
    if(!state.lastValidationErrors.empty()){
        ImGui::TextColored({1,0.4f,0.4f,1},"Save blocked by %zu error(s):",
                           state.lastValidationErrors.size());
        for(size_t i=0;i<state.lastValidationErrors.size();++i)
            ImGui::TextColored({1,0.55f,0.45f,1},"  %zu. %s",i+1,
                               state.lastValidationErrors[i].c_str());
    }
    ImGui::Separator();
    { char name[128]; std::snprintf(name,sizeof(name),"%s",m.seasonName.c_str());
      if(ImGui::InputText("Season name",name,sizeof(name))) m.seasonName=name; }
    LabeledInputDouble("Field length X (m)",&m.fieldLengthM);
    LabeledInputDouble("Field width Y (m)",&m.fieldWidthM);
    ImGui::Checkbox("Spawn pieces on load",&m.spawnPiecesOnLoad);
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("Off: field loads with no game pieces (bare geometry). Default on.");
    { char glb[256]; std::snprintf(glb,sizeof(glb),"%s",m.visualGlb.c_str());
      if(ImGui::InputText("Visual GLB file",glb,sizeof(glb))) m.visualGlb=glb; }
    // Visual alignment nudge: automatic alignment centers the
    // GLB's dense field cluster (scoring table ignored); these
    // dial in any residual offset. Saved only when Asher saves.
    ImGui::TextDisabled("Moves GLB only, not colliders:");
    { double off[3]={m.visualOffsetM.x,m.visualOffsetM.y,m.visualOffsetM.z};
      InputDouble3("Visual offset (m)",off);
      m.visualOffsetM={off[0],off[1],off[2]}; }
    LabeledInputDouble("Visual yaw (deg)",&m.visualYawDeg);
    if(ImGui::SmallButton("Reset visual offset")){
        m.visualOffsetM={0,0,0}; m.visualYawDeg=0; }
    for(auto&e:state.Validate()) ImGui::TextColored({1,0.7f,0.3f,1},"Validator: %s",e.c_str());
    for(auto&w:state.ValidateWarnings())
        ImGui::TextColored({1,0.85f,0.3f,1},"Warning (save still allowed): %s",w.c_str());
    for(auto&w:state.CountMismatchWarnings())
        ImGui::TextColored({1,0.85f,0.3f,1},"Count warning: %s",w.c_str());
}

// Center panel: real 3D preview. Renders BuildPreviewScene boxes/
// cylinders (or visual.glb via the shared GlbMeshLoader) into an FBO
// with the same lit-shader pattern as CalibrationConfigurator's
// DualViewport3D, shown as an ImGui image. Drag = look, WASD = fly, wheel = fly speed.
struct Preview3D {
    GLuint prog=0,fbo=0,colorTex=0,depthRbo=0; int fbW=0,fbH=0;
    GLint uMvp=-1,uModel=-1,uColor=-1; // cached at Init, not per draw
    GLuint cubeVao=0,cubeVbo=0,cubeEbo=0; int cubeIdx=0;
    GLuint cylVao=0,cylVbo=0,cylEbo=0; int cylIdx=0;
    GLuint wedgeVao=0,wedgeVbo=0,wedgeEbo=0; int wedgeIdx=0;
    FreeFlyCamera cam; bool camInit=false;
    PreviewLayers layers;
    struct GlbBuf{ GLuint vao=0,vbo=0,ebo=0; int idx=0; glm::vec4 color{1,1,1,1}; };
    std::vector<GlbBuf> glb; glm::vec3 glbMin{0,0,0},glbMax{0,0,0};
    // CPU copy for face picking (positions+indices per submesh).
    struct GlbCpu{ std::vector<glm::vec3> pos; std::vector<unsigned> idx;
                   glm::vec3 mn{0,0,0},mx{0,0,0}; };
    std::vector<GlbCpu> glbCpu;
    glm::mat4 glbModel{1.0f}; bool glbModelValid=false;
    // Highlight triangles (engine frame) drawn bright on top.
    std::vector<glm::vec3> highlightTris;
    std::vector<glm::vec4> highlightColors; // per triangle
    GlbRobustBounds glbRobust; // dense-cluster bounds (table ignored)
    std::string glbPath; std::filesystem::file_time_type glbTime{};
    bool glbLoaded=false;

    static GLuint Compile(const char* vs,const char* fs){
        auto sh=[&](GLenum ty,const char* src){ GLuint s=glCreateShader(ty);
            glShaderSource(s,1,&src,nullptr); glCompileShader(s);
            GLint ok=0; glGetShaderiv(s,GL_COMPILE_STATUS,&ok);
            if(!ok){ glDeleteShader(s); return 0u; } return s; };
        GLuint v=sh(GL_VERTEX_SHADER,vs), f=sh(GL_FRAGMENT_SHADER,fs);
        if(!v||!f) return 0;
        GLuint pr=glCreateProgram(); glAttachShader(pr,v); glAttachShader(pr,f);
        glLinkProgram(pr); glDeleteShader(v); glDeleteShader(f);
        GLint ok=0; glGetProgramiv(pr,GL_LINK_STATUS,&ok);
        if(!ok){ glDeleteProgram(pr); return 0; } return pr;
    }
    static void Upload(GLuint& vao,GLuint& vbo,GLuint& ebo,
                       const std::vector<float>& verts,
                       const std::vector<unsigned>& idx){
        glGenVertexArrays(1,&vao); glGenBuffers(1,&vbo); glGenBuffers(1,&ebo);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER,vbo);
        glBufferData(GL_ARRAY_BUFFER,verts.size()*sizeof(float),verts.data(),GL_STATIC_DRAW);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,ebo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER,idx.size()*sizeof(unsigned),idx.data(),GL_STATIC_DRAW);
        glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,6*sizeof(float),(void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,6*sizeof(float),(void*)(3*sizeof(float)));
        glEnableVertexAttribArray(1);
        glBindVertexArray(0);
    }
    bool Init(){
        if(prog) return true;
        prog=Compile(
          "#version 330 core\nlayout(location=0) in vec3 aPos;\n"
          "layout(location=1) in vec3 aNormal;\nuniform mat4 uMVP;\nuniform mat4 uModel;\n"
          "out vec3 vN;\nvoid main(){ vN=mat3(transpose(inverse(uModel)))*aNormal;\n"
          " gl_Position=uMVP*vec4(aPos,1.0); }\n",
          "#version 330 core\nin vec3 vN;\nuniform vec4 uColor;\nout vec4 FragColor;\n"
          "void main(){ vec3 N=normalize(vN);\n"
          " float d=max(dot(N,normalize(vec3(0.55,0.85,0.45))),0.0);\n"
          " float d2=max(dot(N,normalize(vec3(-0.65,0.40,-0.55))),0.0)*0.35;\n"
          " float hemi=0.25+0.15*max(N.y,0.0);\n"
          " FragColor=vec4(uColor.rgb*(hemi+d*0.72+d2),uColor.a); }\n");
        if(!prog) return false;
        uMvp=glGetUniformLocation(prog,"uMVP");
        uModel=glGetUniformLocation(prog,"uModel");
        uColor=glGetUniformLocation(prog,"uColor");
        // Unit meshes from headless geometry (winding tested).
        auto box=MakeBoxMesh();
        cubeIdx=(int)box.indices.size();
        Upload(cubeVao,cubeVbo,cubeEbo,box.verts,box.indices);
        auto wedge=MakeWedgeMesh();
        wedgeIdx=(int)wedge.indices.size();
        Upload(wedgeVao,wedgeVbo,wedgeEbo,wedge.verts,wedge.indices);
        auto cyl=MakeCylinderMesh();
        cylIdx=(int)cyl.indices.size();
        Upload(cylVao,cylVbo,cylEbo,cyl.verts,cyl.indices);
        return true;
    }
    void EnsureFbo(int w,int h){
        if(w==fbW&&h==fbH&&fbo) return;
        if(fbo){ glDeleteFramebuffers(1,&fbo); glDeleteTextures(1,&colorTex);
                 glDeleteRenderbuffers(1,&depthRbo); }
        fbW=w; fbH=h;
        glGenFramebuffers(1,&fbo); glBindFramebuffer(GL_FRAMEBUFFER,fbo);
        glGenTextures(1,&colorTex); glBindTexture(GL_TEXTURE_2D,colorTex);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA,w,h,0,GL_RGBA,GL_UNSIGNED_BYTE,nullptr);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glFramebufferTexture2D(GL_FRAMEBUFFER,GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,colorTex,0);
        glGenRenderbuffers(1,&depthRbo); glBindRenderbuffer(GL_RENDERBUFFER,depthRbo);
        glRenderbufferStorage(GL_RENDERBUFFER,GL_DEPTH24_STENCIL8,w,h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER,GL_DEPTH_STENCIL_ATTACHMENT,GL_RENDERBUFFER,depthRbo);
        glBindFramebuffer(GL_FRAMEBUFFER,0);
    }
    bool LoadGlb(const std::filesystem::path& path){
        std::error_code ec;
        auto mt=std::filesystem::last_write_time(path,ec);
        if(glbLoaded&&glbPath==path.string()&&mt==glbTime) return true;
        for(auto&b:glb){ glDeleteVertexArrays(1,&b.vao);
            glDeleteBuffers(1,&b.vbo); glDeleteBuffers(1,&b.ebo); }
        glb.clear(); glbCpu.clear(); glbLoaded=false;
        glbPath=path.string(); glbTime=mt;
        FRCBananaSim::Renderer::LoadedGlbModel model;
        if(!FRCBananaSim::Renderer::LoadGlbModel(path,model)||model.Empty())
            return false;
        glbMin=model.boundsMin; glbMax=model.boundsMax;
        { // Sample triangles (centroid + area, cap ~300k) for
          // dense-cluster bounds; area weighting makes the field
          // rectangle dominate over detailed mechanisms/tables.
          size_t totalTris=0;
          for(auto&sm:model.subMeshes) totalTris+=sm.indices.size()/3;
          size_t stride=std::max<size_t>(1,totalTris/300000);
          std::vector<GlbSamplePoint> sample;
          sample.reserve(totalTris/stride+1);
          size_t seen=0;
          for(auto&sm:model.subMeshes)
              for(size_t i=0;i+2<sm.indices.size();i+=3){
                  if(seen++%stride!=0) continue;
                  glm::vec3 a=sm.positions[sm.indices[i]];
                  glm::vec3 b=sm.positions[sm.indices[i+1]];
                  glm::vec3 c=sm.positions[sm.indices[i+2]];
                  float area=0.5f*glm::length(glm::cross(b-a,c-a));
                  sample.push_back({(a+b+c)/3.0f,area});
              }
          glbRobust=RobustGlbBounds(sample); }
        for(auto&sm:model.subMeshes){
            std::vector<float> verts; verts.reserve(sm.positions.size()*6);
            for(size_t i=0;i<sm.positions.size();++i){
                glm::vec3 n=i<sm.normals.size()?sm.normals[i]:glm::vec3{0,1,0};
                verts.insert(verts.end(),{sm.positions[i].x,sm.positions[i].y,
                    sm.positions[i].z,n.x,n.y,n.z});
            }
            GlbBuf b; b.idx=(int)sm.indices.size(); b.color=sm.baseColor;
            Upload(b.vao,b.vbo,b.ebo,verts,sm.indices);
            glb.push_back(b);
            GlbCpu cpu; cpu.pos=sm.positions; cpu.idx=sm.indices;
            if(!cpu.pos.empty()){ cpu.mn=cpu.mx=cpu.pos[0];
                for(auto&v:cpu.pos){ cpu.mn=glm::min(cpu.mn,v);
                                     cpu.mx=glm::max(cpu.mx,v); } }
            glbCpu.push_back(std::move(cpu));
        }
        glbLoaded=!glb.empty();
        return glbLoaded;
    }
    // Ray vs visual GLB faces (engine frame). Per-submesh AABB
    // cull first so a 5M-triangle field stays clickable.
    FaceHit PickVisual(glm::vec3 o,glm::vec3 d) const {
        FaceHit best; float bestDist=1e30f;
        if(!glbModelValid) return best;
        for(size_t si=0;si<glbCpu.size();++si){
            auto&cpu=glbCpu[si];
            // Transformed AABB slab test.
            glm::vec3 mn{1e30f},mx{-1e30f};
            for(int k=0;k<8;++k){
                glm::vec3 corner{k&1?cpu.mx.x:cpu.mn.x,
                                 k&2?cpu.mx.y:cpu.mn.y,
                                 k&4?cpu.mx.z:cpu.mn.z};
                glm::vec3 w=glm::vec3(glbModel*glm::vec4(corner,1.0f));
                mn=glm::min(mn,w); mx=glm::max(mx,w);
            }
            float t0=0,t1=1e30f; bool miss=false;
            for(int a=0;a<3&&!miss;++a){
                if(std::abs(d[a])<1e-9f){ if(o[a]<mn[a]||o[a]>mx[a]) miss=true; }
                else{ float ta=(mn[a]-o[a])/d[a],tb=(mx[a]-o[a])/d[a];
                      if(ta>tb) std::swap(ta,tb);
                      t0=std::max(t0,ta); t1=std::min(t1,tb);
                      if(t0>t1) miss=true; }
            }
            if(miss||t0>bestDist) continue;
            std::vector<glm::vec3> tris;
            tris.reserve(cpu.idx.size());
            for(unsigned id:cpu.idx)
                tris.push_back(glm::vec3(glbModel*glm::vec4(cpu.pos[id],1.0f)));
            FaceHit hit=PickVisualFace(tris,o,d);
            if(hit.Valid()){
                float dist=glm::length(hit.point-o);
                if(dist<bestDist){ bestDist=dist; best=hit;
                                   best.subIndex=(int)si; }
            }
        }
        return best;
    }
    // Group the clicked visual triangle's whole CAD face
    // (connected coplanar triangles) in GLB-local space, then
    // transform centroid/bounds/triangles to engine frame.
    FaceGroup GroupVisual(const FaceHit& hit,
                          std::vector<glm::vec3>& outTrisEngine,
                          bool wholeObject=false) const {
        outTrisEngine.clear();
        if(!hit.Valid()||hit.subIndex<0||
           hit.subIndex>=(int)glbCpu.size()||!glbModelValid)
            return {};
        auto&cpu=glbCpu[hit.subIndex];
        FaceGroup g=wholeObject
            ?ConnectedObjectGroup(cpu.pos,cpu.idx,hit.index)
            :GroupCoplanarFace(cpu.pos,cpu.idx,hit.index);
        if(!g.valid) return g;
        auto xf=[&](glm::dvec3 p){
            return glm::dvec3(glbModel*glm::vec4(glm::vec3(p),1.0f)); };
        glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
        for(int k=0;k<8;++k){
            glm::dvec3 corner{k&1?g.boundsMax.x:g.boundsMin.x,
                              k&2?g.boundsMax.y:g.boundsMin.y,
                              k&4?g.boundsMax.z:g.boundsMin.z};
            glm::dvec3 w=xf(corner);
            mn=glm::min(mn,w); mx=glm::max(mx,w);
        }
        g.centroid=xf(g.centroid);
        g.boundsCenter=xf(g.boundsCenter);
        g.boundsMin=mn; g.boundsMax=mx;
        glm::mat3 rot(glbModel);
        g.normal=glm::normalize(glm::dvec3(rot*glm::vec3(g.normal)));
        outTrisEngine.reserve(g.triIndices.size()*3);
        for(int t:g.triIndices)
            for(int k=0;k<3;++k)
                outTrisEngine.push_back(glm::vec3(
                    glbModel*glm::vec4(cpu.pos[cpu.idx[t*3+k]],1.0f)));
        return g;
    }
    // Nearest triangle edge to a visual hit: midpoint +
    // axis in engine frame.
    bool EdgeNear(const FaceHit& hit,glm::dvec3& mid,
                  glm::dvec3& axis) const {
        if(!hit.Valid()||hit.subIndex<0||
           hit.subIndex>=(int)glbCpu.size()||!glbModelValid)
            return false;
        auto&cpu=glbCpu[hit.subIndex];
        if(hit.index<0||hit.index*3+2>=(int)cpu.idx.size())
            return false;
        glm::dvec3 v[3];
        for(int k=0;k<3;++k)
            v[k]=glm::dvec3(glbModel*glm::vec4(
                cpu.pos[cpu.idx[hit.index*3+k]],1.0f));
        glm::dvec3 p=hit.point;
        double best=1e30;
        for(int e=0;e<3;++e){
            glm::dvec3 a=v[e],b=v[(e+1)%3];
            glm::dvec3 ab=b-a;
            double t=glm::dot(p-a,ab)/glm::dot(ab,ab);
            t=std::clamp(t,0.0,1.0);
            double d=glm::length(p-(a+ab*t));
            if(d<best){ best=d; mid=(a+b)*0.5;
                        axis=glm::normalize(ab); }
        }
        return true;
    }
    // Collect NWU fit triangles for the Generate Collider
    // selection: selected faces, optionally expanded to the
    // connected surrounding geometry (bounded by the selection
    // bounds + margin so the whole field is not swallowed).
    // Also fills engine-frame highlight triangles (selected
    // faces only). Returns triangles used for the fit.
    int CollectGenTriangles(
            const std::vector<EditorUiState::GenSel>& selection,
            bool expand,double fieldLengthM,double fieldWidthM,
            std::vector<FitTriangle>& outNwu,
            std::vector<glm::vec3>& outHighlightEngine,
            std::vector<FitTriangle>& outSeedNwu) const {
        outNwu.clear(); outHighlightEngine.clear();
        outSeedNwu.clear();
        if(!glbModelValid) return 0;
        for(auto&sel:selection){
            if(sel.subIndex<0||sel.subIndex>=(int)glbCpu.size())
                continue;
            auto&cpu=glbCpu[sel.subIndex];
            for(int t:sel.triIndices)
                for(int k=0;k<3;++k)
                    outHighlightEngine.push_back(glm::vec3(
                        glbModel*glm::vec4(
                            cpu.pos[cpu.idx[t*3+k]],1.0f)));
            std::vector<int> tris=sel.triIndices;
            if(expand){
                glm::dvec3 mn{1e30,1e30,1e30},mx{-1e30,-1e30,-1e30};
                for(int t:sel.triIndices)
                    for(int k=0;k<3;++k){
                        glm::dvec3 v(cpu.pos[cpu.idx[t*3+k]]);
                        mn=glm::min(mn,v); mx=glm::max(mx,v); }
                double diag=glm::length(mx-mn);
                // Tight bound: a big sloped face used to expand
                // by its whole diagonal and swallow the entire
                // hub (40k triangles). Surrounding = the part
                // touching the selection, not the whole assembly.
                double margin=std::clamp(0.15*diag,0.05,0.15);
                tris=ExpandConnectedTriangles(cpu.pos,cpu.idx,
                                              sel.triIndices,margin,
                                              20000);
            }
            auto toFit=[&](int t){
                FitTriangle ft;
                for(int k=0;k<3;++k){
                    glm::vec3 e=glm::vec3(glbModel*glm::vec4(
                        cpu.pos[cpu.idx[t*3+k]],1.0f));
                    ft.v[k]=FRCBananaSim::Field::FieldCoords::
                        EngineToWpiNwu(glm::dvec3(e),
                                       fieldLengthM,fieldWidthM);
                }
                return ft; };
            for(int t:tris) outNwu.push_back(toFit(t));
            // Clicked faces only: the Hull candidate follows
            // these, never the surrounding assembly.
            for(int t:sel.triIndices)
                outSeedNwu.push_back(toFit(t));
        }
        return (int)outNwu.size();
    }
    // Stream-draw world triangles (hull colliders): solid
    // faces plus brighter wireframe edges so the outline of
    // a weird-shaped cover reads against the GLB.
    void DrawTris(const glm::mat4& vp,
                  const std::vector<glm::vec3>& tris,
                  const glm::vec4& color,bool wire){
        if(tris.size()<3) return;
        std::vector<float> verts;
        verts.reserve(tris.size()*6);
        for(size_t t=0;t+2<tris.size();t+=3){
            glm::vec3 n=glm::normalize(glm::cross(
                tris[t+1]-tris[t],tris[t+2]-tris[t])
                +glm::vec3{0,1e-6f,0});
            for(int k=0;k<3;++k){
                auto&v=tris[t+k];
                verts.insert(verts.end(),
                    {v.x,v.y,v.z,n.x,n.y,n.z});
            }
        }
        glm::mat4 ident(1.0f);
        glUniformMatrix4fv(uMvp,1,GL_FALSE,glm::value_ptr(vp));
        glUniformMatrix4fv(uModel,1,GL_FALSE,glm::value_ptr(ident));
        GLuint vao,vbo; glGenVertexArrays(1,&vao);
        glGenBuffers(1,&vbo);
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER,vbo);
        glBufferData(GL_ARRAY_BUFFER,
            verts.size()*sizeof(float),verts.data(),
            GL_STREAM_DRAW);
        glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,
            6*sizeof(float),(void*)0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,
            6*sizeof(float),(void*)(3*sizeof(float)));
        glEnableVertexAttribArray(1);
        glUniform4fv(uColor,1,glm::value_ptr(color));
        glDrawArrays(GL_TRIANGLES,0,(GLsizei)(verts.size()/6));
        if(wire){
            glm::vec4 edge{std::min(1.0f,color.r+0.35f),
                           std::min(1.0f,color.g+0.35f),
                           std::min(1.0f,color.b+0.35f),
                           std::min(1.0f,color.a+0.1f)};
            glUniform4fv(uColor,1,glm::value_ptr(edge));
            glPolygonMode(GL_FRONT_AND_BACK,GL_LINE);
            glDrawArrays(GL_TRIANGLES,0,
                         (GLsizei)(verts.size()/6));
            glPolygonMode(GL_FRONT_AND_BACK,GL_FILL);
        }
        glDeleteVertexArrays(1,&vao); glDeleteBuffers(1,&vbo);
    }
    void Draw(const glm::mat4& vp,GLuint vao,int idx,const glm::mat4& model,
              const glm::vec4& color){
        glm::mat4 mvp=vp*model;
        glUniformMatrix4fv(uMvp,1,GL_FALSE,glm::value_ptr(mvp));
        glUniformMatrix4fv(uModel,1,GL_FALSE,glm::value_ptr(model));
        glUniform4fv(uColor,1,glm::value_ptr(color));
        glBindVertexArray(vao);
        glDrawElements(GL_TRIANGLES,idx,GL_UNSIGNED_INT,nullptr);
    }
    // Renders scene into FBO; returns view-proj for label projection.
    glm::mat4 Render(FieldBuilderState& state,const char* packPath,int w,int h,bool& usedGlb,PreviewSelection selection={},
                     int booleanCutterIndex=-1,
                     const std::vector<int>& booleanOverlapIndices={},
                     const std::vector<PreviewSelection>& multiSelection={}){
        usedGlb=false;
        EnsureFbo(w,h);
        auto& m=state.manifest;
        PreviewScene scene=FilterPreviewScene(
            BuildPreviewScene(m,state.aprilTags,selection,
                              booleanCutterIndex,
                              booleanOverlapIndices,
                              multiSelection),layers);
        std::error_code ec;
        auto glbFile=std::filesystem::path(packPath)/m.visualGlb;
        if(layers.visuals&&!m.visualGlb.empty()&&std::filesystem::exists(glbFile,ec))
            usedGlb=LoadGlb(glbFile);
        glm::mat4 vp=cam.Projection((float)w/(float)std::max(1,h))*cam.View();
        glBindFramebuffer(GL_FRAMEBUFFER,fbo);
        glViewport(0,0,w,h);
        glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LEQUAL);
        glDisable(GL_CULL_FACE); // never cull preview faces
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);
        glClearColor(0.10f,0.12f,0.16f,1.0f);
        glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        glUseProgram(prog);
        auto boxModel=[&](const PreviewBox& b){
            glm::mat4 model=glm::translate(glm::mat4(1.0f),b.center);
            // NWU yaw/pitch/roll -> engine Ry(yaw) Rx(-pitch) Rz(roll)
            model=glm::rotate(model,glm::radians(b.yawDeg),glm::vec3{0,1,0});
            model=glm::rotate(model,glm::radians(-b.pitchDeg),glm::vec3{1,0,0});
            model=glm::rotate(model,glm::radians(b.rollDeg),glm::vec3{0,0,1});
            return glm::scale(model,b.halfExtents*2.0f);
        };
        // Opaque first (GLB replaces primitive colliders/plane), then
        // translucent overlays without depth writes.
        glbModelValid=false;
        if(usedGlb){
            glm::mat4 model=GlbPreviewModelMatrix(glbMin,glbMax,glbRobust,
                m.visualOffsetM,m.visualYawDeg);
            glbModel=model; glbModelValid=true;
            for(auto&b:glb) Draw(vp,b.vao,b.idx,model,b.color);
        }
        for(auto&b:scene.boxes){
            if(usedGlb&&b.layer==PreviewLayer::Carpet) continue;
            if(b.color.a<0.99f) continue;
            if(usedGlb&&b.layer==PreviewLayer::Colliders) continue; // below, translucent
            if(b.shape==PreviewShape::Wedge)
                Draw(vp,wedgeVao,wedgeIdx,boxModel(b),b.color);
            else
                Draw(vp,cubeVao,cubeIdx,boxModel(b),b.color);
        }
        if(!usedGlb)
            for(auto&h:scene.hulls)
                if(h.color.a>=0.99f) DrawTris(vp,h.tris,h.color,true);
        // Translucent pass sorted back-to-front (far first) so
        // overlapping collider/zone overlays blend correctly.
        glDepthMask(GL_FALSE);
        for(auto&item:SortTranslucentBackToFront(scene,cam.Eye(),usedGlb)){
            if(item.isHull){
                auto&h=scene.hulls[item.index];
                glm::vec4 c=h.color;
                bool colliderOverlay=usedGlb&&
                    h.layer==PreviewLayer::Colliders;
                if(colliderOverlay&&c.a>=0.99f) c.a=0.88f;
                if(c.a>=0.99f) continue;
                if(colliderOverlay) glDepthMask(GL_TRUE);
                DrawTris(vp,h.tris,c,true);
                if(colliderOverlay) glDepthMask(GL_FALSE);
            }else if(item.isCylinder){
                auto&cy=scene.cylinders[item.index];
                // Unit cylinder axis is engine +Y. Vertical
                // cylinder/capsule: axis up. Bar: tip axis to
                // engine +X (= NWU +Y width) then yaw, matching
                // physics (FieldColliderBodies) and the ghost.
                glm::mat4 model=glm::translate(glm::mat4(1.0f),cy.center);
                model=glm::rotate(model,glm::radians(cy.yawDeg),
                                  glm::vec3{0,1,0});
                model=glm::rotate(model,glm::radians(-cy.pitchDeg),
                                  glm::vec3{1,0,0});
                model=glm::rotate(model,glm::radians(cy.rollDeg),
                                  glm::vec3{0,0,1});
                if(cy.horizontal)
                    model=glm::rotate(model,-1.5707963f,
                                      glm::vec3{0,0,1});
                model=glm::scale(model,glm::vec3{cy.radius,cy.halfHeight*2.0f,cy.radius});
                Draw(vp,cylVao,cylIdx,model,cy.color);
            }else{
                auto&b=scene.boxes[item.index];
                if(usedGlb&&b.layer==PreviewLayer::Carpet) continue;
                glm::vec4 c=b.color;
                // Collider overlay nearly solid + depth-written so
                // faces don't vanish through each other (sorting is
                // per-box, not per-triangle).
                bool colliderOverlay=usedGlb&&b.layer==PreviewLayer::Colliders;
                if(colliderOverlay&&c.a>=0.99f) c.a=0.88f;
                if(c.a>=0.99f) continue;
                if(colliderOverlay) glDepthMask(GL_TRUE);
                if(b.shape==PreviewShape::Wedge)
                    Draw(vp,wedgeVao,wedgeIdx,boxModel(b),c);
                else
                    Draw(vp,cubeVao,cubeIdx,boxModel(b),c);
                if(colliderOverlay) glDepthMask(GL_FALSE);
            }
        }
        // Face-measure highlights: bright, depth-test off so the
        // picked faces are visible even inside the overlay.
        if(highlightTris.size()>=3){
            glDisable(GL_DEPTH_TEST);
            glm::mat4 ident(1.0f);
            glUniformMatrix4fv(uMvp,1,GL_FALSE,glm::value_ptr(vp));
            glUniformMatrix4fv(uModel,1,GL_FALSE,glm::value_ptr(ident));
            size_t t=0;
            while(t+2<highlightTris.size()){
                glm::vec4 col=(t/3<highlightColors.size())
                    ?highlightColors[t/3]:glm::vec4{1,0.2f,1,0.85f};
                std::vector<float> verts;
                size_t run=t;
                while(run+2<highlightTris.size()&&
                      (run/3>=highlightColors.size()||
                       highlightColors[run/3]==col)){
                    glm::vec3 n=glm::normalize(glm::cross(
                        highlightTris[run+1]-highlightTris[run],
                        highlightTris[run+2]-highlightTris[run])
                        +glm::vec3{0,1e-6f,0});
                    for(int k=0;k<3;++k){
                        auto&v=highlightTris[run+k];
                        verts.insert(verts.end(),
                            {v.x,v.y,v.z,n.x,n.y,n.z});
                    }
                    run+=3;
                }
                GLuint vao,vbo; glGenVertexArrays(1,&vao);
                glGenBuffers(1,&vbo);
                glBindVertexArray(vao);
                glBindBuffer(GL_ARRAY_BUFFER,vbo);
                glBufferData(GL_ARRAY_BUFFER,
                    verts.size()*sizeof(float),verts.data(),
                    GL_STREAM_DRAW);
                glVertexAttribPointer(0,3,GL_FLOAT,GL_FALSE,
                    6*sizeof(float),(void*)0);
                glEnableVertexAttribArray(0);
                glVertexAttribPointer(1,3,GL_FLOAT,GL_FALSE,
                    6*sizeof(float),(void*)(3*sizeof(float)));
                glEnableVertexAttribArray(1);
                glUniform4fv(uColor,1,glm::value_ptr(col));
                glDrawArrays(GL_TRIANGLES,0,(GLsizei)(verts.size()/6));
                glDeleteVertexArrays(1,&vao); glDeleteBuffers(1,&vbo);
                t=run;
            }
            glEnable(GL_DEPTH_TEST);
        }
        glDepthMask(GL_TRUE);
        glBindVertexArray(0); glUseProgram(0);
        glBindFramebuffer(GL_FRAMEBUFFER,0);
        return vp;
    }
};

static void RenderPreview(FieldBuilderState& state,const char* packPath,Preview3D& pv,EditorUiState& ui){
    auto& m=state.manifest;
    ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"Field Preview 3D");
    ImGui::SameLine();
    if(ImGui::SmallButton("Reset View")) pv.cam.FrameField(m.fieldLengthM,m.fieldWidthM);
    ImGui::SameLine(); if(ImGui::SmallButton("Top")) pv.cam.PresetTop(m.fieldLengthM,m.fieldWidthM);
    for(auto&[k,v]:m.allianceStations){
        ImGui::SameLine(); ImGui::PushID(k.c_str());
        if(ImGui::SmallButton((k+" cam").c_str())) pv.cam.PresetStationCamera(m,k);
        ImGui::PopID();
    }
    ImGui::SameLine();
    ImGui::TextDisabled("drag=look, WASD+Q/E/Space=fly, wheel=fly speed (%.1f m/s), click=select, Shift=fast Alt=slow",pv.cam.flySpeedMps);
    // Layer toggles.
    auto& ly=pv.layers;
    ImGui::Checkbox("Visuals",&ly.visuals); ImGui::SameLine();
    ImGui::Checkbox("Colliders",&ly.colliders); ImGui::SameLine();
    ImGui::Checkbox("Zones",&ly.zones); ImGui::SameLine();
    ImGui::Checkbox("Pieces",&ly.spawns); ImGui::SameLine();
    ImGui::Checkbox("Tags",&ly.aprilTags); ImGui::SameLine();
    ImGui::Checkbox("Stations",&ly.stations); ImGui::SameLine();
    ImGui::Checkbox("Labels",&ly.labels); ImGui::SameLine();
    ImGui::Checkbox("Planes",&ui.showPlanes); ImGui::SameLine();
    ImGui::Checkbox("Carpet",&ly.carpet); ImGui::SameLine();
    ImGui::SetNextItemWidth(110.0f);
    if(ImGui::SliderFloat("FOV",&pv.cam.fovDeg,20.0f,100.0f,"%.0f"))
        pv.cam.SetFov(pv.cam.fovDeg);
    ImGui::Separator();
    // Face measure: click a collider face, then a visual face.
    if(ImGui::SmallButton(ui.measureMode&&!ui.alignMode
            ?"Measure: ON (click faces)":"Measure Faces")){
        ui.measureMode=!ui.measureMode||ui.alignMode;
        ui.alignMode=false;
        if(ui.measureMode) ui.genMode=false;
        if(!ui.measureMode) ui.ClearMeasure();
    }
    ImGui::SameLine();
    if(ImGui::SmallButton(ui.measureMode&&ui.alignMode
            ?"Align to Face: ON":"Align to Face")){
        ui.measureMode=!ui.measureMode||!ui.alignMode;
        ui.alignMode=ui.measureMode;
        if(ui.measureMode) ui.genMode=false;
        if(!ui.measureMode) ui.ClearMeasure();
    }
    ImGui::SameLine();
    if(ImGui::SmallButton(ui.genMode
            ?"Generate Collider: ON (click visual faces)"
            :"Generate Collider")){
        ui.genMode=!ui.genMode;
        if(ui.genMode){ ui.measureMode=false; ui.alignMode=false; ui.ClearMeasure(); }
    }
    if(ui.genMode){
        ImGui::SameLine();
        ImGui::TextDisabled("click visual faces to add, "
            "Shift/Ctrl+click toggles");
        if(ImGui::Checkbox("Include surrounding geometry",
                           &ui.genExpand))
            ui.genDirty=true;
        ImGui::SameLine();
        if(ImGui::Checkbox(
                "Automatically rotate to fit selection",
                &ui.genAutoRotate))
            ui.genDirty=true;
        if(!ui.genAutoRotate){
            ImGui::SameLine();
            ImGui::TextDisabled("(axis-aligned, no rotation)");
        }
        ImGui::SameLine();
        if(ImGui::SmallButton("Clear selection")) ui.ClearGen();
        ImGui::SetNextItemWidth(180.0f);
        if(ImGui::SliderFloat("Hull simplification (mm)",
                              &ui.genHullTolMm,0.0f,50.0f,"%.0f"))
            ui.genDirty=true;
        ImGui::SameLine();
        ImGui::TextDisabled("Hull candidate follows the "
            "selected faces only (covers), even with "
            "surrounding on; lower = more vertices");
        if(!ui.genSelection.empty())
            ImGui::Text("%zu face(s) selected, fit uses %d "
                        "triangles%s",ui.genSelection.size(),
                        ui.genFitTris,
                        ui.genExpand?" (with surrounding)":"");
        if(ui.genExpand&&ui.genFitTris>8000)
            ImGui::TextColored({1.0f,0.65f,0.2f,1.0f},
                "Surrounding grabbed %d triangles - that is a "
                "whole assembly, not one part. Uncheck Include "
                "surrounding geometry or select more faces.",
                ui.genFitTris);
        if(ui.genCandidates.empty()&&!ui.genSelection.empty())
            ImGui::TextDisabled("No fit yet - is the GLB loaded?");
        for(size_t i=0;i<ui.genCandidates.size();++i){
            auto&cand=ui.genCandidates[i];
            char label[256];
            std::string shapeLabel=cand.parts.size()>1
                ?"Hull x"+std::to_string(cand.parts.size())
                :cand.collider.shape;
            std::snprintf(label,sizeof(label),
                "%s%s  rms %.1f mm, coverage %.0f%%, vol %.3f m3"
                " - %s##gencand%zu",
                i==0?"Best: ":"",shapeLabel.c_str(),
                cand.rmsM*1000.0,cand.coverage*100.0,
                cand.volumeM3,cand.note.c_str(),i);
            if(ImGui::RadioButton(label,ui.genChoice==(int)i))
                ui.genChoice=(int)i;
        }
        if(!ui.genCandidates.empty()){
            auto&cand=ui.genCandidates[std::min(
                ui.genChoice,(int)ui.genCandidates.size()-1)];
            auto&c=cand.collider;
            std::string hullDesc;
            if(cand.parts.size()>1){
                size_t totalVerts=0;
                for(auto&part:cand.parts)
                    totalVerts+=part.hullVerticesM.size();
                char hb[96];
                std::snprintf(hb,sizeof(hb),
                    "%zu hull parts, %zu vertices total",
                    cand.parts.size(),totalVerts);
                hullDesc=hb;
            }else if(c.shape=="Hull"){
                char hb[64];
                std::snprintf(hb,sizeof(hb),"%zu hull vertices",
                              c.hullVerticesM.size());
                hullDesc=hb;
            }
            const char* axisDesc=
                c.shape=="Bar"?"axis horizontal (along yaw)"
                :c.shape=="Cylinder"||c.shape=="Capsule"
                    ?"axis vertical (Z up)"
                :c.shape=="Hull"?hullDesc.c_str():"";
            ImGui::Text("Ghost: %s %s | center X %.3f Y %.3f "
                        "Z %.3f | half-size X %.3f Y %.3f Z %.3f "
                        "| yaw %.1f pitch %.1f roll %.1f deg "
                        "| radius %.3f",
                        c.shape.c_str(),axisDesc,c.centerM.x,
                        c.centerM.y,c.centerM.z,c.halfExtentsM.x,
                        c.halfExtentsM.y,c.halfExtentsM.z,
                        c.yawDeg,c.pitchDeg,c.rollDeg,c.radiusM);
            if(ImGui::Button("Generate collider")){
                size_t idx=cand.parts.size()>1
                    ?state.AddGeneratedColliders(cand.parts)
                    :state.AddGeneratedCollider(c);
                ui.selection={PickKind::Collider,(int)idx};
                ui.scrollPending=true;
            }
            ImGui::SameLine();
            ImGui::TextDisabled("creates it in the Colliders "
                                "tab, undoable; edit freely after");
        }
    }
    if(ui.measureMode){
        ImGui::SameLine();
        ImGui::TextDisabled(!ui.measureFirst.Valid()
            ?"click face 1 - visual, collider, zone, spawn, grid, station or tag"
            :!ui.measureSecond.Valid()
                ?"click face 2 - visual, collider, zone, spawn, grid, station or tag"
                :"measured - click to restart");
        auto faceLabel=[&](const FaceHit& h)->std::string{
            if(!h.Valid()) return "(none)";
            if(!h.label.empty()) return h.label;
            if(h.kind==FaceKind::Collider){
                std::string n=h.index>=0&&
                    h.index<(int)m.colliders.size()
                    ?m.colliders[h.index].name:std::string("?");
                return "Collider \""+n+"\"";
            }
            return "Visual face";
        };
        auto moveKind=[](FaceKind k)->const char*{
            switch(k){ case FaceKind::Collider: return "collider";
                case FaceKind::Zone: return "zone";
                case FaceKind::Spawn: return "spawn";
                case FaceKind::SpawnGrid: return "grid";
                case FaceKind::Station: return "station";
                case FaceKind::Spawner: return "spawner";
                case FaceKind::StartZone: return "start zone";
                default: return ""; } };
        if(ui.measureFirst.Valid())
            ImGui::Text("Face 1 (magenta): %s%s",faceLabel(ui.measureFirst).c_str(),
                ui.groupFirst.valid?" (whole CAD face)":"");
        if(ui.measureSecond.Valid())
            ImGui::Text("Face 2 (green): %s%s",faceLabel(ui.measureSecond).c_str(),
                ui.groupSecond.valid?" (whole CAD face)":"");
        // Center distance uses grouped visual centroids when a
        // visual face grouped, else the picked face centers.
        FaceHit firstC=ui.measureFirst, secondC=ui.measureSecond;
        if(ui.groupFirst.valid) firstC.center=glm::vec3(ui.groupFirst.centroid);
        if(ui.groupSecond.valid) secondC.center=glm::vec3(ui.groupSecond.centroid);
        auto meas=MeasureFaces(firstC,secondC);
        if(meas.valid){
            const char* axisName=meas.snapAxis==0?"X (Blue->Red)"
                                :meas.snapAxis==1?"Y (South->North)"
                                :meas.snapAxis==2?"Z (up)":"none";
            ImGui::Text("Face separation %.4f m along face 1 normal | "
                        "center-to-center %.4f m | click-to-click %.4f m",
                        meas.planeDistanceM,meas.centerDistanceM,
                        meas.distanceM);
            ImGui::TextDisabled("Delta face1->face2 (NWU): x %+.4f "
                        "y %+.4f z %+.4f m | center delta x %+.4f "
                        "y %+.4f z %+.4f m",
                        meas.deltaNwuM.x,meas.deltaNwuM.y,meas.deltaNwuM.z,
                        meas.centerDeltaNwuM.x,meas.centerDeltaNwuM.y,
                        meas.centerDeltaNwuM.z);
            char buf[192];
            if(ImGui::SmallButton("Copy plane distance")){
                std::snprintf(buf,sizeof(buf),"%.6f",
                              std::abs(meas.planeDistanceM));
                ImGui::SetClipboardText(buf); }
            ImGui::SameLine();
            if(ImGui::SmallButton("Copy center distance")){
                std::snprintf(buf,sizeof(buf),"%.6f",
                              meas.centerDistanceM);
                ImGui::SetClipboardText(buf); }
            ImGui::SameLine();
            if(ImGui::SmallButton("Copy delta XYZ")){
                std::snprintf(buf,sizeof(buf),"%.6f %.6f %.6f",
                    meas.deltaNwuM.x,meas.deltaNwuM.y,meas.deltaNwuM.z);
                ImGui::SetClipboardText(buf); }
            bool oneVisual=(ui.measureFirst.kind==FaceKind::Visual)!=
                           (ui.measureSecond.kind==FaceKind::Visual);
            bool bothVisual=ui.measureFirst.kind==FaceKind::Visual&&
                            ui.measureSecond.kind==FaceKind::Visual;
            if(oneVisual){
                if(meas.snapAxis<0)
                    ImGui::TextDisabled("Faces already coincide - "
                                        "snap would move 0.");
                else if(meas.snapAxisAligned)
                    ImGui::Text("Snap moves %s only: visuals %+.4f m",
                                axisName,meas.snapAmountM);
                else
                    ImGui::Text("Snap along face normal (mainly %s): "
                                "visuals x %+.4f y %+.4f z %+.4f m",
                                axisName,meas.snapVisualDeltaNwuM.x,
                                meas.snapVisualDeltaNwuM.y,
                                meas.snapVisualDeltaNwuM.z);
                ImGui::SameLine();
                if(ImGui::SmallButton("Copy snap delta XYZ")){
                    std::snprintf(buf,sizeof(buf),"%.6f %.6f %.6f",
                        meas.snapVisualDeltaNwuM.x,
                        meas.snapVisualDeltaNwuM.y,
                        meas.snapVisualDeltaNwuM.z);
                    ImGui::SetClipboardText(buf); }
                std::snprintf(buf,sizeof(buf),
                    "Snap visuals (%s %+.4f m)##snapvis",
                    meas.snapAxis<0?"-":axisName,meas.snapAmountM);
                if(ImGui::SmallButton(buf)){
                    state.ApplyMeasureSnap(meas.snapVisualDeltaNwuM,true);
                    ui.ClearMeasure(); }
                ImGui::SameLine();
            }
            if(bothVisual){
                ImGui::TextDisabled("Two visual faces: measure only - "
                    "nothing to snap (visuals move as one GLB).");
            }else{
                // Move either measured item onto the other face
                // (normal component only). Tags are official
                // layout - measure only, no move button.
                auto moveBtn=[&](const FaceHit& h,glm::dvec3 delta,
                                 const char* id){
                    const char* mk=moveKind(h.kind);
                    if(!mk[0]) return;
                    std::string lbl="Move "+faceLabel(h)+
                        " onto other face"+id;
                    if(ImGui::SmallButton(lbl.c_str())){
                        state.MoveMeasuredItem(mk,h.index,
                                               h.subIndex,delta);
                        ui.ClearMeasure(); }
                    ImGui::SameLine();
                };
                moveBtn(ui.measureSecond,meas.moveSecondDeltaNwuM,
                        "##move2");
                moveBtn(ui.measureFirst,meas.moveFirstDeltaNwuM,
                        "##move1");
                if(ui.measureFirst.kind==FaceKind::AprilTag||
                   ui.measureSecond.kind==FaceKind::AprilTag)
                    ImGui::TextDisabled("AprilTag is official layout "
                        "- measure only, it does not move.");
                ImGui::NewLine();
            }
        }
        // Align any item CENTER (collider, grid, spawn, zone,
        // spawner, start zone, station) to the visual face
        // center or whole visual object center (e.g. center
        // of one Fuel ball), whichever order clicked.
        const FaceHit* itemHit=nullptr;
        const FaceGroup* visGroup=nullptr;
        const FaceGroup* visObject=nullptr;
        auto isItem=[&](const FaceHit& h){
            return h.Valid()&&h.kind!=FaceKind::Visual&&
                   h.kind!=FaceKind::AprilTag&&
                   moveKind(h.kind)[0]; };
        if(isItem(ui.measureFirst)&&ui.groupSecond.valid){
            itemHit=&ui.measureFirst; visGroup=&ui.groupSecond;
            visObject=&ui.objectSecond;
        }else if(isItem(ui.measureSecond)&&ui.groupFirst.valid){
            itemHit=&ui.measureSecond; visGroup=&ui.groupFirst;
            visObject=&ui.objectFirst;
        }
        glm::dvec3 itemCtr;
        if(itemHit&&visGroup&&state.MeasuredItemCenter(
               moveKind(itemHit->kind),itemHit->index,
               itemHit->subIndex,itemCtr)){
            auto&g=*visGroup;
            auto toNwu=[&](glm::dvec3 e){
                return FRCBananaSim::Field::FieldCoords::
                    EngineToWpiNwu(e,m.fieldLengthM,
                                   m.fieldWidthM); };
            glm::dvec3 centNwu=toNwu(g.centroid);
            glm::dvec3 objNwu=visObject&&visObject->valid
                ?toNwu(visObject->boundsCenter):centNwu;
            ImGui::Text("Visual face: %zu triangles | face "
                        "center NWU x %.4f y %.4f z %.4f",
                        g.triIndices.size(),
                        centNwu.x,centNwu.y,centNwu.z);
            if(visObject&&visObject->valid)
                ImGui::Text("Visual object: %zu triangles | "
                            "object center x %.4f y %.4f z %.4f",
                            visObject->triIndices.size(),
                            objNwu.x,objNwu.y,objNwu.z);
            ImGui::TextDisabled("%s center x %.4f y %.4f z %.4f",
                        moveKind(itemHit->kind),
                        itemCtr.x,itemCtr.y,itemCtr.z);
            ImGui::TextDisabled("Move on axes:");
            ImGui::Checkbox("X Blue->Red##align",&ui.alignAxis[0]);
            ImGui::SameLine();
            ImGui::Checkbox("Y South->North##align",&ui.alignAxis[1]);
            ImGui::SameLine();
            ImGui::Checkbox("Z up##align",&ui.alignAxis[2]);
            auto alignBtn=[&](const char* what,glm::dvec3 target){
                char lbl[128];
                std::snprintf(lbl,sizeof(lbl),
                    "Align %s center to %s",
                    moveKind(itemHit->kind),what);
                if(ImGui::SmallButton(lbl)){
                    glm::dvec3 d=target-itemCtr;
                    for(int i=0;i<3;++i)
                        if(!ui.alignAxis[i]) d[i]=0;
                    state.MoveMeasuredItem(
                        moveKind(itemHit->kind),itemHit->index,
                        itemHit->subIndex,d);
                    ui.ClearMeasure();
                }
                ImGui::SameLine();
            };
            alignBtn("face center",centNwu);
            if(visObject&&visObject->valid)
                alignBtn("visual object center",objNwu);
            ImGui::NewLine();
        }
        // Align ALL AprilTags by center-to-center delta:
        // click a tag, click the visual face it should sit
        // on, align (axis-masked) moves every tag together.
        {
            const FaceHit* tagHit=nullptr;
            const FaceGroup* vg=nullptr;
            if(ui.measureFirst.kind==FaceKind::AprilTag&&
               ui.groupSecond.valid){
                tagHit=&ui.measureFirst; vg=&ui.groupSecond;
            }else if(ui.measureSecond.kind==FaceKind::AprilTag&&
                     ui.groupFirst.valid){
                tagHit=&ui.measureSecond; vg=&ui.groupFirst;
            }
            if(tagHit&&vg&&tagHit->index>=0&&
               (size_t)tagHit->index<state.aprilTags.size()){
                auto&tag=state.aprilTags[tagHit->index];
                glm::dvec3 faceNwu=
                    FRCBananaSim::Field::FieldCoords::
                        EngineToWpiNwu(vg->centroid,
                                       m.fieldLengthM,
                                       m.fieldWidthM);
                glm::dvec3 d=faceNwu-tag.pos;
                ImGui::Text("AprilTag %d center x %.4f y %.4f "
                            "z %.4f",tag.id,tag.pos.x,tag.pos.y,
                            tag.pos.z);
                ImGui::Text("Visual face center x %.4f y %.4f "
                            "z %.4f",faceNwu.x,faceNwu.y,
                            faceNwu.z);
                ImGui::Text("Center-to-center delta x %+.4f "
                            "y %+.4f z %+.4f m",d.x,d.y,d.z);
                ImGui::Checkbox("X##tagalign",&ui.alignAxis[0]);
                ImGui::SameLine();
                ImGui::Checkbox("Y##tagalign",&ui.alignAxis[1]);
                ImGui::SameLine();
                ImGui::Checkbox("Z##tagalign",&ui.alignAxis[2]);
                ImGui::SameLine();
                if(ImGui::SmallButton(
                       "Align ALL AprilTags to face center")){
                    for(int i=0;i<3;++i)
                        if(!ui.alignAxis[i]) d[i]=0;
                    state.MoveAllAprilTags(d.x,d.y,d.z,0.0);
                    ui.ClearMeasure();
                }
                ImGui::SameLine();
                if(ImGui::SmallButton(
                       "Align ALL AprilTags to clicked point")){
                    // Face center of a big CAD face is not
                    // where the tag sits; the exact click
                    // point on the visual is.
                    const FaceHit& vh=
                        ui.measureFirst.kind==FaceKind::AprilTag
                            ?ui.measureSecond:ui.measureFirst;
                    glm::dvec3 pt=
                        FRCBananaSim::Field::FieldCoords::
                            EngineToWpiNwu(
                                glm::dvec3(vh.point),
                                m.fieldLengthM,m.fieldWidthM);
                    glm::dvec3 pd=pt-tag.pos;
                    for(int i=0;i<3;++i)
                        if(!ui.alignAxis[i]) pd[i]=0;
                    state.MoveAllAprilTags(pd.x,pd.y,pd.z,0.0);
                    ui.ClearMeasure();
                }
            }
        }
        // Create mirror planes from measured faces.
        if(ui.measureFirst.Valid()){
            auto faceNwu=[&](const FaceHit& h,glm::dvec3& pt,
                             glm::dvec3& n){
                pt=FRCBananaSim::Field::FieldCoords::
                    EngineToWpiNwu(glm::dvec3(h.center),
                        m.fieldLengthM,m.fieldWidthM);
                n={h.normal.z,h.normal.x,h.normal.y};
                double l=glm::length(n);
                if(l>1e-9) n/=l;
            };
            glm::dvec3 p1,n1; faceNwu(ui.measureFirst,p1,n1);
            ImGui::Separator();
            ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},
                               "Create Mirror Plane");
            LabeledInputDouble("Offset from face/plane (m)",
                               &ui.planeOffsetM);
            LabeledInputDouble("Angle from face/edge (deg)",
                               &ui.planeAngleDeg);
            if(ImGui::SmallButton("Plane offset from face 1"))
                ui.selectedPlane=state.AddMirrorPlane(
                    p1+n1*ui.planeOffsetM,n1);
            ImGui::SameLine();
            if(ImGui::SmallButton("Plane at angle from face 1")){
                // Rotate normal around the face's horizontal
                // edge axis (perpendicular to normal and up;
                // falls back to X for horizontal faces).
                glm::dvec3 axis=glm::cross(n1,glm::dvec3{0,0,1});
                if(glm::length(axis)<1e-6) axis={1,0,0};
                axis=glm::normalize(axis);
                double a=ui.planeAngleDeg*3.141592653589793/180.0;
                glm::dvec3 n2=n1*cos(a)+
                    glm::cross(axis,n1)*sin(a)+
                    axis*glm::dot(axis,n1)*(1-cos(a));
                ui.selectedPlane=state.AddMirrorPlane(p1,n2);
            }
            if(ui.measureSecond.Valid()){
                glm::dvec3 p2,n2; faceNwu(ui.measureSecond,p2,n2);
                if(ImGui::SmallButton("Plane between faces 1-2")){
                    glm::dvec3 n=n1+n2;
                    if(glm::length(n)<1e-6) n=n1;
                    ui.selectedPlane=state.AddMirrorPlane(
                        (p1+p2)*0.5,n);
                }
                ImGui::SameLine();
                if(ImGui::SmallButton(
                        "Plane offset from face 2"))
                    ui.selectedPlane=state.AddMirrorPlane(
                        p2+n2*ui.planeOffsetM,n2);
            }
            if(!m.mirrorPlanes.empty()&&
               ui.selectedPlane>=0&&
               ui.selectedPlane<(int)m.mirrorPlanes.size()){
                if(ImGui::SmallButton(
                        "Plane offset from selected plane")){
                    auto&sp=m.mirrorPlanes[ui.selectedPlane];
                    ui.selectedPlane=state.AddMirrorPlane(
                        sp.pointM+sp.normal*ui.planeOffsetM,
                        sp.normal);
                }
            }
        }
        if(ImGui::SmallButton("Clear measure")) ui.ClearMeasure();
    }
    if(m.fieldLengthM<=0||m.fieldWidthM<=0){
        ImGui::TextWrapped("No field loaded. Pick a pack from the dropdown at the top.");
        return;
    }
    if(!pv.camInit){ pv.cam.FrameField(m.fieldLengthM,m.fieldWidthM); pv.camInit=true; }
    if(!pv.Init()){ ImGui::TextWrapped("3D preview shader failed to compile."); return; }
    ImVec2 avail=ImGui::GetContentRegionAvail();
    ImVec2 size{std::max(200.0f,avail.x),std::max(200.0f,avail.y-28.0f)};
    bool usedGlb=false;
    pv.highlightTris.clear(); pv.highlightColors.clear();
    auto addHighlight=[&](const FaceHit& h,glm::vec4 col){
        if(!h.Valid()||h.cornerCount<3) return;
        pv.highlightTris.insert(pv.highlightTris.end(),
            {h.corners[0],h.corners[1],h.corners[2]});
        pv.highlightColors.push_back(col);
        if(h.cornerCount==4){
            pv.highlightTris.insert(pv.highlightTris.end(),
                {h.corners[0],h.corners[2],h.corners[3]});
            pv.highlightColors.push_back(col);
        }
    };
    // Face 1 magenta, face 2 green; grouped visual faces fill
    // in their slot color with a yellow center marker.
    auto addSlot=[&](const FaceHit& h,const FaceGroup& g,
                     const std::vector<glm::vec3>& tris,glm::vec4 col){
        // Layer toggles hide measured highlights too.
        bool layerOn=true;
        switch(h.kind){
            case FaceKind::Visual: layerOn=ly.visuals; break;
            case FaceKind::AprilTag: layerOn=ly.aprilTags; break;
            case FaceKind::Collider: layerOn=ly.colliders; break;
            case FaceKind::Zone: layerOn=ly.zones; break;
            case FaceKind::Spawn: case FaceKind::Spawner:
                layerOn=ly.spawns; break;
            case FaceKind::Station: layerOn=ly.stations; break;
            default: break;
        }
        if(!layerOn) return;
        if(g.valid&&tris.size()>=3){
            glm::vec4 fill=col; fill.a=0.55f;
            for(size_t t=0;t+2<tris.size();t+=3){
                pv.highlightTris.insert(pv.highlightTris.end(),
                    {tris[t],tris[t+1],tris[t+2]});
                pv.highlightColors.push_back(fill);
            }
            glm::vec3 c=glm::vec3(g.centroid);
            float r=0.06f;
            glm::vec3 u=glm::normalize(glm::cross(
                glm::vec3(g.normal),glm::vec3{0,1,0})
                +glm::vec3{1e-6f,0,0});
            glm::vec3 v=glm::cross(glm::vec3(g.normal),u);
            pv.highlightTris.insert(pv.highlightTris.end(),
                {c-u*r-v*r,c+u*r-v*r,c+u*r+v*r,
                 c-u*r-v*r,c+u*r+v*r,c-u*r+v*r});
            pv.highlightColors.push_back({1.0f,0.9f,0.1f,0.95f});
            pv.highlightColors.push_back({1.0f,0.9f,0.1f,0.95f});
        }else addHighlight(h,col);
    };
    // Indicator picked faces glow in preview.
    for(auto&o:m.indicatorLights){
        if(!o.enabled||o.faceTrianglesM.empty()) continue;
        glm::vec4 col=o.alliance=="Red"
            ?glm::vec4{1.0f,0.15f,0.15f,0.95f}
            :glm::vec4{0.15f,0.35f,1.0f,0.95f};
        for(size_t k=0;k+2<o.faceTrianglesM.size();k+=3){
            for(int j=0;j<3;++j){
                auto e=FRCBananaSim::Field::FieldCoords::WpiNwuToEngine(
                    o.faceTrianglesM[k+j],m.fieldLengthM,m.fieldWidthM);
                pv.highlightTris.push_back(
                    {(float)e.x,(float)e.y+0.002f,(float)e.z});
            }
            pv.highlightColors.push_back(col);
        }
    }
    addSlot(ui.measureFirst,ui.groupFirst,ui.groupFirstTris,
            {1.0f,0.2f,1.0f,0.85f});
    addSlot(ui.measureSecond,ui.groupSecond,ui.groupSecondTris,
            {0.2f,1.0f,0.4f,0.85f});
    // Selected mirror plane: translucent quad (NWU -> engine:
    // x=width, y=up, z=length, centered).
    if(ui.showPlanes&&ui.selectedPlane>=0&&
       ui.selectedPlane<(int)m.mirrorPlanes.size()){
        auto&plane=m.mirrorPlanes[ui.selectedPlane];
        glm::dvec3 n=plane.normal;
        double nl=glm::length(n);
        if(nl>1e-9){
            n/=nl;
            glm::dvec3 u=glm::cross(n,glm::dvec3{0,0,1});
            if(glm::length(u)<1e-6) u={1,0,0};
            u=glm::normalize(u);
            glm::dvec3 v=glm::cross(n,u);
            auto toEngine=[&](glm::dvec3 p){
                return glm::vec3(
                    p.y-m.fieldWidthM/2,p.z,
                    p.x-m.fieldLengthM/2); };
            double r=3.0;
            glm::dvec3 c=plane.pointM;
            glm::vec3 a=toEngine(c-u*r-v*r),b=toEngine(c+u*r-v*r),
                      d=toEngine(c+u*r+v*r),e=toEngine(c-u*r+v*r);
            pv.highlightTris.insert(pv.highlightTris.end(),
                {a,b,d,a,d,e});
            pv.highlightColors.push_back({0.3f,0.8f,1.0f,0.35f});
            pv.highlightColors.push_back({0.3f,0.8f,1.0f,0.35f});
        }
    }
    if(ui.genMode&&ui.genDirty&&pv.glbModelValid){
        std::vector<FitTriangle> fitTris,seedTris;
        ui.genFitTris=pv.CollectGenTriangles(ui.genSelection,
            ui.genExpand,m.fieldLengthM,m.fieldWidthM,fitTris,
            ui.genSelTris,seedTris);
        std::string prevShape=
            ui.genChoice>=0&&
            ui.genChoice<(int)ui.genCandidates.size()
            ?ui.genCandidates[ui.genChoice].collider.shape
            :std::string{};
        bool prevCompound=
            ui.genChoice>=0&&
            ui.genChoice<(int)ui.genCandidates.size()&&
            ui.genCandidates[ui.genChoice].parts.size()>1;
        ui.genCandidates=FitColliderCandidates(fitTris,
            ui.genAutoRotate,ui.genHullTolMm/1000.0,64,
            ui.genExpand?seedTris
                         :std::vector<FitTriangle>{});
        ui.genChoice=0;
        for(size_t i=0;i<ui.genCandidates.size();++i)
            if(ui.genCandidates[i].collider.shape==prevShape&&
               (ui.genCandidates[i].parts.size()>1)==prevCompound){
                ui.genChoice=(int)i; break; }
        ui.genDirty=false;
    }
    if(ui.genMode){
        for(size_t t=0;t+2<ui.genSelTris.size();t+=3){
            pv.highlightTris.insert(pv.highlightTris.end(),
                {ui.genSelTris[t],ui.genSelTris[t+1],
                 ui.genSelTris[t+2]});
            pv.highlightColors.push_back({1.0f,0.55f,0.1f,0.75f});
        }
        if(!ui.genCandidates.empty()){
            auto&cand=ui.genCandidates[std::min(
                ui.genChoice,(int)ui.genCandidates.size()-1)];
            for(auto&v:CandidateGhostTriangles(cand)){
                auto e=FRCBananaSim::Field::FieldCoords::
                    WpiNwuToEngine(v,m.fieldLengthM,m.fieldWidthM);
                pv.highlightTris.push_back(glm::vec3(e));
                if(pv.highlightTris.size()%3==0)
                    pv.highlightColors.push_back(
                        {0.1f,0.9f,1.0f,0.35f});
            }
        }
    }
    std::vector<int> boolOverlapIdx;
    for(auto&[idx,vol]:ui.boolOverlaps){
        (void)vol; boolOverlapIdx.push_back((int)idx); }
    glm::mat4 vp=pv.Render(state,packPath,(int)size.x,(int)size.y,usedGlb,ui.selection,
                           ui.boolCutter,boolOverlapIdx,ui.multiSelection);
    ImVec2 pos=ImGui::GetCursorScreenPos();
    ImGui::Image((ImTextureID)(intptr_t)pv.colorTex,size,ImVec2(0,1),ImVec2(1,0));
    ImGui::SetCursorScreenPos(pos);
    ImGui::InvisibleButton("##PreviewFly",size);
    if(ImGui::IsItemActive()||(ImGui::IsItemHovered()&&
        (ImGui::IsMouseDown(ImGuiMouseButton_Right)||ImGui::IsMouseDown(ImGuiMouseButton_Middle)))){
        ImVec2 d=ImGui::GetIO().MouseDelta;
        pv.cam.Look(d.x,d.y); // free-fly look, eye stays put
    }
    if(ImGui::IsItemHovered()&&ImGui::GetIO().MouseWheel!=0.0f)
        pv.cam.AdjustFlySpeed(ImGui::GetIO().MouseWheel);
    // WASD fly, only while hovering the preview and not typing
    // in a text field, so editor inputs keep their keys.
    if(ImGui::IsItemHovered()&&!ImGui::GetIO().WantTextInput){
        auto& io=ImGui::GetIO();
        float fwd=(ImGui::IsKeyDown(ImGuiKey_W)?1.0f:0.0f)-
                  (ImGui::IsKeyDown(ImGuiKey_S)?1.0f:0.0f);
        float rgt=(ImGui::IsKeyDown(ImGuiKey_D)?1.0f:0.0f)-
                  (ImGui::IsKeyDown(ImGuiKey_A)?1.0f:0.0f);
        float up=(ImGui::IsKeyDown(ImGuiKey_E)||ImGui::IsKeyDown(ImGuiKey_Space)?1.0f:0.0f)-
                 (ImGui::IsKeyDown(ImGuiKey_Q)?1.0f:0.0f);
        if(fwd!=0||rgt!=0||up!=0){
            float speed=pv.cam.flySpeedMps*(io.KeyShift?3.0f:1.0f)*
                        (io.KeyAlt?0.25f:1.0f);
            pv.cam.MoveLocal(fwd,rgt,up,io.DeltaTime,speed);
        }
    }
    // Click (press+release without drag) selects collider/zone/spawn.
    static ImVec2 pressPos{0,0}; static bool pressValid=false;
    if(ImGui::IsItemHovered()&&ImGui::IsMouseClicked(ImGuiMouseButton_Left)){
        pressPos=ImGui::GetIO().MousePos; pressValid=true;
    }
    if(pressValid&&ImGui::IsMouseReleased(ImGuiMouseButton_Left)){
        pressValid=false;
        ImVec2 mp=ImGui::GetIO().MousePos;
        float moved=std::abs(mp.x-pressPos.x)+std::abs(mp.y-pressPos.y);
        if(moved<6.0f&&ImGui::IsItemHovered()){
            PreviewScene pickScene=FilterPreviewScene(
                BuildPreviewScene(m,state.aprilTags),pv.layers);
            glm::vec3 origin,dir;
            if(RayFromScreen({mp.x,mp.y},{pos.x,pos.y},{size.x,size.y},vp,origin,dir)){
                if(ui.genMode){
                    FaceHit hit=pv.PickVisual(origin,dir);
                    if(hit.Valid()){
                        std::vector<glm::vec3> groupTris;
                        FaceGroup g=pv.GroupVisual(hit,groupTris);
                        std::vector<int> faceTris=
                            g.valid?g.triIndices
                                   :std::vector<int>{hit.index};
                        bool toggle=ImGui::GetIO().KeyShift||
                                    ImGui::GetIO().KeyCtrl;
                        int found=-1;
                        for(size_t i=0;i<ui.genSelection.size();++i){
                            auto&sel=ui.genSelection[i];
                            if(sel.subIndex!=hit.subIndex) continue;
                            for(int t:sel.triIndices)
                                if(t==hit.index) found=(int)i;
                        }
                        if(found>=0&&toggle){
                            ui.genSelection.erase(
                                ui.genSelection.begin()+found);
                            ui.genDirty=true;
                        }else if(found<0){
                            ui.genSelection.push_back(
                                {hit.subIndex,faceTris});
                            ui.genDirty=true;
                        }
                    }
                }else if(ui.measureMode){
                    // Any pair, any order: nearest hit wins.
                    // Layer toggles respected - hidden layers
                    // (incl. visuals) are not pickable, so turn
                    // a layer off to measure behind it.
                    PreviewScene cs=FilterPreviewScene(
                        BuildPreviewScene(m,state.aprilTags),
                        pv.layers);
                    FaceHit hit=NearestFaceHit(
                        PickSceneFace(cs,origin,dir),
                        pv.layers.visuals
                            ?pv.PickVisual(origin,dir):FaceHit{});
                    if(hit.Valid()&&ui.indicatorPick>=0&&
                       ui.indicatorPick<(int)m.indicatorLights.size()){
                        // Whole face, not one triangle: visual
                        // clicks grow the connected coplanar
                        // CAD face; collider clicks take the
                        // full box-face quad.
                        std::vector<glm::vec3> trisEngine;
                        if(hit.kind==FaceKind::Visual){
                            pv.GroupVisual(hit,trisEngine);
                        }else if(hit.cornerCount>=3){
                            trisEngine={hit.corners[0],hit.corners[1],
                                        hit.corners[2]};
                            if(hit.cornerCount==4){
                                trisEngine.push_back(hit.corners[0]);
                                trisEngine.push_back(hit.corners[2]);
                                trisEngine.push_back(hit.corners[3]);
                            }
                        }
                        if(trisEngine.size()>=3){
                            int idx=ui.indicatorPick;
                            DiscreteEdit(state,[&]{
                                auto&o=m.indicatorLights[idx];
                                // Append: multiple faces per light.
                                for(auto&v:trisEngine)
                                    o.faceTrianglesM.push_back(
                                        FRCBananaSim::Field::FieldCoords::
                                        EngineToWpiNwu(glm::dvec3(v),
                                            m.fieldLengthM,
                                            m.fieldWidthM));
                            });
                        }
                        ui.indicatorPick=-1;
                    }else if(hit.Valid()&&ui.pickTarget==3){
                        glm::dvec3 mid,axis;
                        if(pv.EdgeNear(hit,mid,axis)){
                            ui.edgePointNwu=
                                FRCBananaSim::Field::FieldCoords::
                                EngineToWpiNwu(mid,m.fieldLengthM,
                                               m.fieldWidthM);
                            ui.edgeAxisNwu={axis.z,axis.x,axis.y};
                            ui.edgeValid=true;
                        }
                        ui.pickTarget=0;
                    }else if(hit.Valid()&&ui.pickTarget!=0){
                        bool first=ui.pickTarget==1;
                        FaceHit& slot=first?ui.measureFirst
                                           :ui.measureSecond;
                        FaceGroup& grp=first?ui.groupFirst
                                            :ui.groupSecond;
                        FaceGroup& obj=first?ui.objectFirst
                                            :ui.objectSecond;
                        std::vector<glm::vec3>& gtris=
                            first?ui.groupFirstTris
                                 :ui.groupSecondTris;
                        slot=hit;
                        if(hit.kind==FaceKind::Visual){
                            grp=pv.GroupVisual(hit,gtris);
                            std::vector<glm::vec3> dummy;
                            obj=pv.GroupVisual(hit,dummy,true);
                        }else{ grp={}; obj={}; }
                        ui.pickTarget=0;
                    }else if(hit.Valid()){
                        bool restart=!ui.measureFirst.Valid()||
                                     ui.measureSecond.Valid();
                        if(restart) ui.ClearMeasure();
                        FaceHit& slot=restart?ui.measureFirst
                                             :ui.measureSecond;
                        FaceGroup& grp=restart?ui.groupFirst
                                              :ui.groupSecond;
                        FaceGroup& obj=restart?ui.objectFirst
                                              :ui.objectSecond;
                        std::vector<glm::vec3>& gtris=
                            restart?ui.groupFirstTris
                                   :ui.groupSecondTris;
                        slot=hit;
                        if(hit.kind==FaceKind::Visual){
                            grp=pv.GroupVisual(hit,gtris);
                            std::vector<glm::vec3> dummy;
                            obj=pv.GroupVisual(hit,dummy,true);
                        }
                        else if(hit.index>=0){
                            PickKind pk=hit.kind==FaceKind::Collider
                                ?PickKind::Collider
                                :hit.kind==FaceKind::Zone
                                ?PickKind::Zone
                                :hit.kind==FaceKind::Spawn
                                ?PickKind::Spawn
                                :hit.kind==FaceKind::Spawner
                                ?PickKind::Spawner
                                :hit.kind==FaceKind::StartZone
                                ?PickKind::StartZone
                                :PickKind::None;
                            if(pk!=PickKind::None){
                                ui.selection={pk,hit.index};
                                ui.scrollPending=true;
                            }
                        }
                    }
                }else{
                    PreviewSelection picked=
                        PickPreview(pickScene,origin,dir);
                    bool ctrl=ImGui::GetIO().KeyCtrl;
                    bool shift=ImGui::GetIO().KeyShift;
                    if(picked.Valid()&&ctrl){
                        auto it=std::find(
                            ui.multiSelection.begin(),
                            ui.multiSelection.end(),picked);
                        if(it!=ui.multiSelection.end())
                            ui.multiSelection.erase(it);
                        else ui.multiSelection.push_back(picked);
                        ui.selection=picked;
                    }else if(picked.Valid()&&shift&&
                             ui.selection.kind==picked.kind&&
                             ui.selection.index>=0){
                        int a=std::min(ui.selection.index,
                                       picked.index);
                        int b=std::max(ui.selection.index,
                                       picked.index);
                        ui.multiSelection.clear();
                        for(int i2=a;i2<=b;++i2)
                            ui.multiSelection.push_back(
                                {picked.kind,i2});
                    }else{
                        // Plain click: select only this
                        // (or nothing on empty space).
                        ui.selection=picked;
                        ui.multiSelection=picked.Valid()
                            ?std::vector<PreviewSelection>{picked}
                            :std::vector<PreviewSelection>{};
                    }
                    ui.scrollPending=ui.selection.Valid();
                }
            }
        }
    }
    // Labels projected from 3D, decluttered (priority + distance;
    // overlapping labels offset or hidden, esp. at DS views).
    auto* dl=ImGui::GetWindowDrawList();
    PreviewScene scene=FilterPreviewScene(
        BuildPreviewScene(m,state.aprilTags,ui.selection,-1,{},ui.multiSelection),pv.layers);
    std::vector<ScreenLabel> screenLabels;
    for(auto&label:scene.labels){
        glm::vec2 sp;
        if(ProjectToScreen(label.world,vp,{pos.x,pos.y},{size.x,size.y},sp))
            screenLabels.push_back({sp,label.text,label.priority,
                                    glm::length(label.world-pv.cam.Eye())});
    }
    for(auto&label:DeclutterLabels(screenLabels))
        dl->AddText({label.pos.x,label.pos.y},IM_COL32(255,255,255,255),
                    label.text.c_str());
    ImGui::Text("%s | %zu colliders, %zu zones, %zu spawns, %zu AprilTags",
        usedGlb?"visual.glb (3D)":"primitive 3D boxes",
        m.colliders.size(),m.scoringZones.size(),m.pieceSpawns.size(),
        state.aprilTags.size());
}

// Expand All / Collapse All buttons for one editor tab. Sets the
// tab's force flag; entries consume it this render.
static void ExpandCollapseButtons(int& force){
    if(ImGui::SmallButton("Expand All")) force=1;
    ImGui::SameLine();
    if(ImGui::SmallButton("Collapse All")) force=-1;
}
// Collapsible entry header like Sidecar Configurator: shows the
// entry name, collapsed by default. Selected entry is highlighted
// and auto-expanded when click-to-select scrolls to it. Clicking
// the header also selects (for pickable kinds). Returns open.
static bool EntryHeader(EditorUiState& ui,PickKind kind,size_t index,
                        const std::string& label,int force){
    PreviewSelection self{kind,(int)index};
    bool selected=(kind!=PickKind::None&&
        (ui.selection==self||
         std::find(ui.multiSelection.begin(),
                   ui.multiSelection.end(),self)!=
             ui.multiSelection.end()));
    if(force!=0) ImGui::SetNextItemOpen(force>0,ImGuiCond_Always);
    else if(selected&&ui.scrollPending)
        ImGui::SetNextItemOpen(true,ImGuiCond_Always);
    if(selected){
        ImGui::PushStyleColor(ImGuiCol_Header,{0.55f,0.42f,0.08f,1.0f});
        ImGui::PushStyleColor(ImGuiCol_HeaderHovered,{0.70f,0.54f,0.10f,1.0f});
        ImGui::PushStyleColor(ImGuiCol_HeaderActive,{0.80f,0.62f,0.12f,1.0f});
    }
    std::string hdr=label+(selected?"  (selected)":"")+"###entry";
    // Only the arrow collapses/expands; clicking the header
    // body just selects (shift = range, ctrl = toggle).
    bool open=ImGui::TreeNodeEx(hdr.c_str(),
        ImGuiTreeNodeFlags_CollapsingHeader|
        ImGuiTreeNodeFlags_OpenOnArrow|
        ImGuiTreeNodeFlags_SpanAvailWidth);
    if(selected) ImGui::PopStyleColor(3);
    if(kind!=PickKind::None&&
       ImGui::IsItemClicked(ImGuiMouseButton_Left)){
        bool ctrl=ImGui::GetIO().KeyCtrl;
        bool shift=ImGui::GetIO().KeyShift;
        if(ctrl){
            auto it=std::find(ui.multiSelection.begin(),
                              ui.multiSelection.end(),self);
            if(it!=ui.multiSelection.end())
                ui.multiSelection.erase(it);
            else ui.multiSelection.push_back(self);
            ui.selection=self;
        }else if(shift&&ui.selection.kind==kind&&
                 ui.selection.index>=0){
            int a=std::min(ui.selection.index,(int)index);
            int b=std::max(ui.selection.index,(int)index);
            ui.multiSelection.clear();
            for(int i2=a;i2<=b;++i2)
                ui.multiSelection.push_back({kind,i2});
        }else{
            ui.selection=self;
            ui.multiSelection={self};
        }
    }
    if(selected&&ui.scrollPending){
        ImGui::SetScrollHereY(0.25f); ui.scrollPending=false;
    }
    return open;
}
// Editable name field: type freely, rename commits on Enter or
// when the field loses focus (so duplicate-name uniquifying does
// not fight you mid-typing). Buffer persists per entry key and
// resyncs when the name changes elsewhere (undo, load, rename).
static void RenameField(const std::string& key,const std::string& current,
                        const std::function<void(const std::string&)>& apply){
    struct Buf{ std::string text,last; };
    static std::map<std::string,Buf> bufs;
    auto&b=bufs[key];
    if(b.last!=current){ b.text=current; b.last=current; }
    char buf[256]; std::snprintf(buf,sizeof(buf),"%s",b.text.c_str());
    if(ImGui::InputText("name",buf,sizeof(buf),
                        ImGuiInputTextFlags_EnterReturnsTrue))
        b.text=buf;
    else if(ImGui::IsItemActive()) b.text=buf;
    if(ImGui::IsItemDeactivatedAfterEdit()){
        apply(b.text);
        b.last="\x01"; // force resync to final (possibly uniquified) name
    }
}

// Right panel: editors in tabs.
static void RenderEditors(FieldBuilderState& state,Preview3D& preview,EditorUiState& ui){
    auto selected=[&](PickKind k,size_t i){
        return ui.selection==PreviewSelection{k,(int)i}; };
    (void)selected;
    auto tabFlags=[&](PickKind k){
        return (ui.scrollPending&&ui.selection.kind==k)
            ? ImGuiTabItemFlags_SetSelected : ImGuiTabItemFlags_None; };
    auto& m=state.manifest;
    if(!ImGui::BeginTabBar("##FieldEditors")) return;
    if(ImGui::BeginTabItem("Colliders",nullptr,tabFlags(PickKind::Collider))){
        // Rotate the whole collider set around the field center
        // (one undo step). 90-degree turns swap field length/width.
        static bool rotateIncludeRest=false;
        // Move All: translate colliders (visual offset in the left
        // panel moves only the GLB - independent on purpose).
        static bool moveIncludeRest=false;
        static double moveStep=0.01;
        static double moveDelta[3]={0,0,0};
        // Add/Duplicate pinned at the TOP of the tab: the old Add
        // Box button sat below the whole collider list, invisible
        // without scrolling past every entry.
        if(ImGui::Button("Add Collider")){
            size_t ni=state.AddCollider();
            ui.selection={PickKind::Collider,(int)ni};
            ui.scrollPending=true;
        }
        ImGui::SameLine();
        bool hasSel=ui.selection.kind==PickKind::Collider&&
            ui.selection.index>=0&&
            (size_t)ui.selection.index<m.colliders.size();
        ImGui::BeginDisabled(!hasSel);
        if(ImGui::Button("Duplicate Selected")){
            size_t ni=state.DuplicateCollider((size_t)ui.selection.index);
            if(ni<m.colliders.size()){
                ui.selection={PickKind::Collider,(int)ni};
                ui.scrollPending=true;
            }
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::TextDisabled("%zu colliders",m.colliders.size());
        ImGui::Separator();
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"Move All Colliders");
        ImGui::Checkbox("Also move zones/spawns/stations/grids",
                        &moveIncludeRest);
        ImGui::SetNextItemWidth(90.0f);
        ExprInputDouble("##movestep",&moveStep,"m");
        ImGui::SameLine(); ImGui::TextDisabled("step (m)");
        auto moveBtn=[&](const char* label,glm::dvec3 d){
            if(ImGui::SmallButton(label))
                state.TranslateAllColliders(d,moveIncludeRest); };
        ImGui::TextDisabled("X Blue->Red:"); ImGui::SameLine();
        moveBtn("-X##mxm",{-moveStep,0,0}); ImGui::SameLine();
        moveBtn("+X##mxp",{ moveStep,0,0}); ImGui::SameLine();
        ImGui::TextDisabled("Y South->North:"); ImGui::SameLine();
        moveBtn("-Y##mym",{0,-moveStep,0}); ImGui::SameLine();
        moveBtn("+Y##myp",{0, moveStep,0}); ImGui::SameLine();
        ImGui::TextDisabled("Z up:"); ImGui::SameLine();
        moveBtn("-Z##mzm",{0,0,-moveStep}); ImGui::SameLine();
        moveBtn("+Z##mzp",{0,0, moveStep});
        InputDouble3("Move delta (m)",moveDelta);
        if(ImGui::Button("Apply Move"))
            state.TranslateAllColliders(
                {moveDelta[0],moveDelta[1],moveDelta[2]},moveIncludeRest);
        ImGui::TextDisabled("Moves colliders only. Visual offset (left "
                            "panel) moves only the GLB visuals.");
        ImGui::Separator();
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"Rotate All Colliders 90 deg");
        ImGui::Checkbox("Also rotate zones/spawns/stations",&rotateIncludeRest);
        // Field axes are NWU: X=length Blue->Red, Y=width
        // South->North, Z=up. Labels name the motion + axis so
        // "Y" here is not confused with engine Y-up.
        using RA=FieldBuilderState::RotateAxis;
        ImGui::TextDisabled("Roll (around length, Blue->Red):");
        ImGui::SameLine();
        if(ImGui::Button("Roll +90##rxp")) state.RotateAllCollidersAxis(RA::X,1,rotateIncludeRest);
        ImGui::SameLine();
        if(ImGui::Button("Roll -90##rxm")) state.RotateAllCollidersAxis(RA::X,-1,rotateIncludeRest);
        ImGui::TextDisabled("Pitch (around width, South->North):");
        ImGui::SameLine();
        if(ImGui::Button("Pitch +90##ryp")) state.RotateAllCollidersAxis(RA::Y,1,rotateIncludeRest);
        ImGui::SameLine();
        if(ImGui::Button("Pitch -90##rym")) state.RotateAllCollidersAxis(RA::Y,-1,rotateIncludeRest);
        ImGui::TextDisabled("Yaw (around up):");
        ImGui::SameLine();
        if(ImGui::Button("Yaw 90 CW##rzcw")) state.RotateAllColliders(1,rotateIncludeRest);
        ImGui::SameLine();
        if(ImGui::Button("Yaw 90 CCW##rzccw")) state.RotateAllColliders(-1,rotateIncludeRest);
        ImGui::SameLine();
        if(ImGui::Button("Yaw 180##rz180")) state.RotateAllColliders(2,rotateIncludeRest);
        ImGui::TextWrapped("Roll/pitch lay a sideways/standing import flat: "
            "content re-centers and re-grounds, field size unchanged. "
            "Colliders keep their shape and full yaw/pitch/roll; "
            "zones may become bounding boxes (warning names them).");
        if(!state.rotateWarning.empty())
            ImGui::TextColored({1.0f,0.65f,0.2f,1.0f},"%s",
                               state.rotateWarning.c_str());
        // Boolean subtract: selected collider is the base,
        // pick a cutter (cylinder/box/sphere/...), Apply
        // replaces the base with hull pieces around the
        // cutout - a ramp with a real hole in the middle.
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},
                           "Boolean Cut (subtract)");
        int& boolCutter=ui.boolCutter;
        int& boolSegments=ui.boolSegments;
        bool& boolKeepHidden=ui.boolKeepHidden;
        std::string& boolStatus=ui.boolStatus;
        if(boolCutter>=(int)m.colliders.size()) boolCutter=-1;
        if(hasSel)
            ImGui::TextWrapped("Base (selected): %s (%s)",
                m.colliders[ui.selection.index].name.c_str(),
                m.colliders[ui.selection.index].shape.c_str());
        else
            ImGui::TextWrapped("Select the base collider in "
                "the preview or list first (e.g. the ramp), "
                "or use Cut All Overlapping below.");
        const char* cutterLabel=
            (boolCutter>=0&&boolCutter<(int)m.colliders.size())
            ?m.colliders[boolCutter].name.c_str()
            :"pick cutter collider...";
        if(ImGui::BeginCombo("Cutter",cutterLabel)){
            for(size_t ci=0;ci<m.colliders.size();++ci){
                if(hasSel&&(int)ci==ui.selection.index) continue;
                std::string lbl=m.colliders[ci].name+" ("+
                    m.colliders[ci].shape+")##cutter"+
                    std::to_string(ci);
                if(ImGui::Selectable(lbl.c_str(),
                                     boolCutter==(int)ci))
                    boolCutter=(int)ci;
            }
            ImGui::EndCombo();
        }
        ImGui::SliderInt("Segments (hole roundness)",
                         &boolSegments,6,64);
        ImGui::Checkbox("Keep originals hidden (no physics, "
                        "redo the cut later)",&boolKeepHidden);
        // What does the cutter actually touch? Cached by a
        // hash of segments + every collider transform/shape,
        // so moving the cutter updates the list but idle
        // frames do not re-clip every hull.
        if(boolCutter>=0){
            size_t h=std::hash<int>{}(boolCutter*131+boolSegments);
            auto mix=[&](double v){
                h^=std::hash<double>{}(v)+0x9e3779b9+(h<<6)+(h>>2); };
            for(auto&c:m.colliders){
                mix(c.centerM.x); mix(c.centerM.y); mix(c.centerM.z);
                mix(c.halfExtentsM.x); mix(c.halfExtentsM.y);
                mix(c.halfExtentsM.z); mix(c.yawDeg);
                mix(c.pitchDeg); mix(c.rollDeg); mix(c.radiusM);
                mix(c.halfHeightM); mix(c.hidden?1.0:0.0);
                h^=std::hash<std::string>{}(c.shape)+0x9e3779b9+(h<<6)+(h>>2);
                h^=std::hash<size_t>{}(c.hullVerticesM.size()+c.subHullsM.size()*131)+0x9e3779b9+(h<<6)+(h>>2);
            }
            if(h!=ui.boolOverlapHash){
                ui.boolOverlapHash=h;
                ui.boolOverlaps=state.BooleanOverlaps(
                    (size_t)boolCutter,boolSegments);
            }
        }else{
            ui.boolOverlaps.clear(); ui.boolOverlapHash=0;
        }
        bool selOverlaps=false;
        if(boolCutter>=0){
            ImGui::TextWrapped("Cutter \"%s\" is magenta in "
                "the preview. It overlaps %zu collider%s "
                "(orange):",
                m.colliders[boolCutter].name.c_str(),
                ui.boolOverlaps.size(),
                ui.boolOverlaps.size()==1?"":"s");
            if(ui.boolOverlaps.empty())
                ImGui::TextWrapped("  (none - move or resize "
                    "the cutter so it passes through what "
                    "you want to cut; check its center/size "
                    "in its editor entry)");
            for(auto&[idx,vol]:ui.boolOverlaps){
                if(hasSel&&(int)idx==ui.selection.index)
                    selOverlaps=true;
                ImGui::PushID((int)idx);
                if(ImGui::SmallButton("Select base"))
                    ui.selection={PickKind::Collider,(int)idx};
                ImGui::SameLine();
                ImGui::TextWrapped("%s (%s) - %.4f m3 shared",
                    m.colliders[idx].name.c_str(),
                    m.colliders[idx].shape.c_str(),vol);
                ImGui::PopID();
            }
            if(hasSel&&!selOverlaps&&!ui.boolOverlaps.empty())
                ImGui::TextWrapped("Selected base \"%s\" does "
                    "NOT overlap the cutter, so Apply Boolean "
                    "Cut would remove nothing. Pick a base "
                    "above, or Cut All Overlapping.",
                    m.colliders[ui.selection.index].name.c_str());
        }
        bool canCut=hasSel&&boolCutter>=0&&
            boolCutter<(int)m.colliders.size()&&
            boolCutter!=ui.selection.index&&selOverlaps;
        ImGui::BeginDisabled(!canCut);
        if(ImGui::Button("Apply Boolean Cut")){
            size_t firstPiece=0;
            int made=state.ApplyBooleanCut(
                (size_t)ui.selection.index,(size_t)boolCutter,
                boolSegments,boolKeepHidden,boolStatus,
                &firstPiece);
            if(made>0){
                ui.selection={PickKind::Collider,(int)firstPiece};
                ui.scrollPending=true;
                boolCutter=-1; ui.boolOverlaps.clear();
                ui.boolOverlapHash=0;
            }
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        bool canCutAll=boolCutter>=0&&!ui.boolOverlaps.empty();
        ImGui::BeginDisabled(!canCutAll);
        if(ImGui::Button("Cut All Overlapping")){
            size_t firstPiece=0;
            int made=state.ApplyBooleanCutAllOverlapping(
                (size_t)boolCutter,boolSegments,
                boolKeepHidden,boolStatus,&firstPiece);
            if(made>0){
                ui.selection={PickKind::Collider,(int)firstPiece};
                ui.scrollPending=true;
                boolCutter=-1; ui.boolOverlaps.clear();
                ui.boolOverlapHash=0;
            }
        }
        ImGui::EndDisabled();
        if(!boolStatus.empty())
            ImGui::TextWrapped("%s",boolStatus.c_str());
        ImGui::TextWrapped("Result is ONE Compound collider "
            "entry with sub-hull parts (mirror/move/rename/"
            "delete as one), hole is real physics. More "
            "segments = rounder hole, more sub-parts. "
            "Ctrl+Z undoes the whole cut.");
        ImGui::Separator();
        // Merge old grouped pieces + Hull Simplifier.
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},
                           "Compound + Hull Simplifier");
        static std::string mergeStatus;
        ImGui::BeginDisabled(!hasSel||
            m.colliders[ui.selection.index].group.empty());
        if(ImGui::Button("Merge selected group into ONE "
                         "Compound")){
            size_t firstOut=0;
            if(state.MergeGroupIntoCompound(
                    (size_t)ui.selection.index,mergeStatus,
                    &firstOut)>0){
                ui.selection={PickKind::Collider,(int)firstOut};
                ui.scrollPending=true;
            }
        }
        ImGui::EndDisabled();
        if(hasSel&&m.colliders[ui.selection.index].group.empty())
            ImGui::TextDisabled("Select a grouped piece (old "
                "Boolean/decomposition entries) to merge its "
                "whole group into one Compound entry.");
        if(!mergeStatus.empty())
            ImGui::TextWrapped("%s",mergeStatus.c_str());
        static float simpTolMm=2.0f, simpCoplanarDeg=5.0f,
                     simpMinEdgeMm=2.0f;
        static int simpMaxVerts=64, simpScope=0; // 0 sel,1 all
        static bool simpMerge=true;
        static std::string simpStatus, simpPreview;
        static size_t simpCacheKey=0;
        ImGui::RadioButton("Selected hull/compound",
                           &simpScope,0);
        ImGui::SameLine();
        ImGui::RadioButton("All hulls/compounds",&simpScope,1);
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x*0.52f);
        ImGui::SliderFloat("Tolerance (mm)",&simpTolMm,
                           0.0f,50.0f,"%.1f");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x*0.52f);
        ImGui::SliderInt("Max vertices per part",
                         &simpMaxVerts,4,128);
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x*0.52f);
        ImGui::SliderFloat("Coplanar angle (deg)",
                           &simpCoplanarDeg,0.0f,45.0f,"%.1f");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x*0.52f);
        ImGui::SliderFloat("Min edge (mm)",&simpMinEdgeMm,
                           0.0f,50.0f,"%.1f");
        ImGui::Checkbox("Merge touching parts",&simpMerge);
        WrappedDisabled("Merging never fills a hole past tolerance.");
        {
            FRCBananaSim::Field::HullSimplifyParams prm;
            prm.toleranceMm=simpTolMm;
            prm.maxVerticesPerPart=simpMaxVerts;
            prm.coplanarAngleDeg=simpCoplanarDeg;
            prm.minEdgeMm=simpMinEdgeMm;
            prm.mergeParts=simpMerge;
            int scopeIdx=simpScope==0&&hasSel
                ?ui.selection.index:-1;
            // Cache the preview: simplification is a search,
            // not per-frame work.
            size_t key=std::hash<double>{}(simpTolMm*131+
                simpCoplanarDeg*17+simpMinEdgeMm)+
                (size_t)(simpMaxVerts*1000003+scopeIdx*97+
                (simpMerge?1:0));
            for(auto&c:m.colliders){
                key^=std::hash<size_t>{}(
                    c.hullVerticesM.size()+
                    c.subHullsM.size()*131)+0x9e3779b9+
                    (key<<6)+(key>>2);
                for(auto&part:c.subHullsM)
                    key^=std::hash<size_t>{}(part.size())+
                        0x9e3779b9+(key<<6)+(key>>2);
            }
            if(key!=simpCacheKey){
                simpCacheKey=key;
                FRCBananaSim::Field::HullSimplifyStats st;
                std::string note;
                int changed=state.PreviewHullSimplify(
                    scopeIdx,prm,st,note);
                char buf[320];
                std::snprintf(buf,sizeof(buf),
                    "Preview: %zu parts / %zu verts / %zu "
                    "faces -> %zu parts / %zu verts / %zu "
                    "faces, volume %.4f -> %.4f m3, max "
                    "surface move %.1f mm (%d collider%s "
                    "would change)",
                    st.partsBefore,st.verticesBefore,
                    st.facesBefore,st.partsAfter,
                    st.verticesAfter,st.facesAfter,
                    st.volumeBeforeM3,st.volumeAfterM3,
                    st.maxErrorMm,changed,
                    changed==1?"":"s");
                simpPreview=st.partsBefore?buf:
                    "Preview: no Hull/Compound in scope";
            }
            ImGui::TextWrapped("%s",simpPreview.c_str());
            if(ImGui::Button("Apply Hull Simplifier")){
                FRCBananaSim::Field::HullSimplifyStats st;
                state.ApplyHullSimplify(scopeIdx,prm,st,
                                        simpStatus);
                simpCacheKey=0;
            }
            if(!simpStatus.empty())
                ImGui::TextWrapped("%s",simpStatus.c_str());
        }
        ImGui::Separator();
        ExpandCollapseButtons(ui.forceColliders);
        ImGui::SameLine(); ImGui::TextDisabled("%zu colliders",m.colliders.size());
        for(size_t i=0;i<m.colliders.size();++i){ auto&c=m.colliders[i]; ImGui::PushID((int)i);
            if(EntryHeader(ui,PickKind::Collider,i,
                    state.ColliderLabel(i)+"  ("+
                    (FRCBananaSim::Field::IsParametricComposite(c)
                        ?FRCBananaSim::Field::
                            ParametricCompositeLabel(
                                c.compositeType)
                        :c.shape)+")"+
                    (c.hidden?"  (hidden)":"")+
                    (c.oneWay?"  (one-way)":""),ui.forceColliders)){
            RenameField("collider"+std::to_string(i),c.name,
                [&](const std::string& n){ state.RenameCollider(i,n); });
            if(ImGui::SmallButton("Select")) ui.selection={PickKind::Collider,(int)i};
            InputDouble3("Center (m)",&c.centerM.x);
            { glm::dvec3 oldHalf=c.halfExtentsM;
              InputDouble3("Half-size (m) - full size is 2x this",
                           &c.halfExtentsM.x);
              // Parametric object: half-size is its overall
              // size; editing it regenerates the parts.
              if(FRCBananaSim::Field::IsParametricComposite(c)){
                  if(c.halfExtentsM.x!=oldHalf.x||
                     c.halfExtentsM.y!=oldHalf.y||
                     c.halfExtentsM.z!=oldHalf.z)
                      state.ResizeParametric(i,oldHalf,
                                             c.halfExtentsM);
              }
              // Hull: half-size is the vertex bounding box;
              // editing it scales the vertices to match.
              else if(c.shape=="Hull"||c.shape=="Compound")
                  for(int a=0;a<3;++a)
                      if(oldHalf[a]>1e-9&&
                         std::abs(c.halfExtentsM[a]-oldHalf[a])>1e-12){
                          double s=c.halfExtentsM[a]/oldHalf[a];
                          for(auto&v:c.hullVerticesM) v[a]*=s;
                          for(auto&part:c.subHullsM)
                              for(auto&v:part) v[a]*=s;
                      } }
            LabeledInputDouble("Yaw (deg, around Z up)",&c.yawDeg);
            LabeledInputDouble("Pitch (deg, +X side raised)",&c.pitchDeg);
            LabeledInputDouble("Roll (deg, +Y side raised)",&c.rollDeg);
            if(!c.group.empty()) ImGui::TextDisabled("group: %s",c.group.c_str());
            ImGui::Checkbox("Hidden (ghosted, no physics)",
                            &c.hidden);
            ImGui::Checkbox("One-way",&c.oneWay);
            WrappedDisabled("Pass one direction, collide the other.");
            if(c.oneWay){
                ImGui::TextWrapped("Arrow in preview = allowed "
                    "travel. Balls moving along it pass "
                    "through; moving against it they collide "
                    "(hub deposit: set pitch -90, balls drop "
                    "in but cannot be shot back out). Make "
                    "the gate thick enough that a fast ball "
                    "cannot step over it in one tick.");
                LabeledInputDouble("One-way yaw (deg, 0=+X "
                    "Blue->Red, 90=+Y South->North)",
                    &c.oneWayYawDeg);
                LabeledInputDouble("One-way pitch (deg, "
                    "-90=down, 0=level, 90=up)",
                    &c.oneWayPitchDeg);
                ImGui::TextDisabled("Applies to:");
                for(auto*ap:{"Pieces","All"}){
                    ImGui::SameLine();
                    if(ImGui::SmallButton(
                            ap==std::string("Pieces")
                            ?"Pieces only":"Pieces + robot"))
                        DiscreteEdit(state,[&]{
                            c.oneWayAppliesTo=ap; });
                }
                ImGui::TextDisabled("Current: %s",
                    c.oneWayAppliesTo.c_str());
                if(ImGui::SmallButton("Allow down (drop-in)"))
                    DiscreteEdit(state,[&]{
                        c.oneWayPitchDeg=-90; });
                SameLineIfFits("Allow toward Red (+X)");
                if(ImGui::SmallButton("Allow toward Red (+X)"))
                    DiscreteEdit(state,[&]{
                        c.oneWayYawDeg=0; c.oneWayPitchDeg=0; });
                SameLineIfFits("Allow toward Blue (-X)");
                if(ImGui::SmallButton("Allow toward Blue (-X)"))
                    DiscreteEdit(state,[&]{
                        c.oneWayYawDeg=180; c.oneWayPitchDeg=0; });
            }
            if(!c.group.empty()){
                ImGui::TextDisabled("Move whole group by step:");
                auto grpBtn=[&](const char* label,glm::dvec3 d){
                    ImGui::SameLine();
                    if(ImGui::SmallButton(label))
                        state.MoveColliderGroup(i,d); };
                grpBtn("-X##gmxm",{-moveStep,0,0});
                grpBtn("+X##gmxp",{ moveStep,0,0});
                grpBtn("-Y##gmym",{0,-moveStep,0});
                grpBtn("+Y##gmyp",{0, moveStep,0});
                grpBtn("-Z##gmzm",{0,0,-moveStep});
                grpBtn("+Z##gmzp",{0,0, moveStep});
            }
            ImGui::TextDisabled("shape:");
            for(auto*sh:{"Box","Wedge","Cylinder","Bar","Capsule","Sphere","Hull","Compound"}){
                SameLineIfFits(sh);
                if(ImGui::SmallButton(sh)) DiscreteEdit(state,[&]{
                    // Picking a plain shape by hand ends the
                    // parametric object (parts stay as-is).
                    c.compositeType.clear();
                    c.compositeParams.clear();
                    c.shape=sh;
                    // Hull needs vertices: seed from the
                    // current box corners, then Generate
                    // Collider refits the real outline.
                    if(c.shape=="Compound"&&c.subHullsM.empty()){
                        // Seed one sub-hull from the hull
                        // vertices or box corners.
                        std::vector<glm::dvec3> seed=
                            c.hullVerticesM;
                        if(seed.size()<4){
                            glm::dvec3 h=glm::max(
                                c.halfExtentsM,
                                glm::dvec3{0.01,0.01,0.01});
                            seed.clear();
                            for(int k=0;k<8;++k)
                                seed.push_back(
                                    {(k&1?h.x:-h.x),
                                     (k&2?h.y:-h.y),
                                     (k&4?h.z:-h.z)});
                        }
                        c.subHullsM={seed};
                    }
                    if(c.shape=="Hull"&&c.hullVerticesM.size()<4){
                        c.hullVerticesM.clear();
                        glm::dvec3 h=glm::max(c.halfExtentsM,
                            glm::dvec3{0.01,0.01,0.01});
                        for(int k=0;k<8;++k)
                            c.hullVerticesM.push_back(
                                {(k&1?h.x:-h.x),(k&2?h.y:-h.y),
                                 (k&4?h.z:-h.z)});
                    }
                });
            }
            if(c.shape=="Hull"){
                auto faces=FRCBananaSim::Field::ConvexHullFaces(
                    c.hullVerticesM);
                WrappedDisabled(
                    "Hull: %zu vertices, %zu faces, volume %.4f m3. "
                    "Convex outline (notches filled). Move/rotate/"
                    "mirror like any collider; half-size scales it; "
                    "refit the outline with Generate Collider.",
                    c.hullVerticesM.size(),faces.size(),
                    FRCBananaSim::Field::HullVolumeM3(
                        c.hullVerticesM,faces));
                if(ImGui::SmallButton("Reset hull to box")){
                    DiscreteEdit(state,[&]{
                        c.hullVerticesM.clear();
                        glm::dvec3 h=glm::max(c.halfExtentsM,
                            glm::dvec3{0.01,0.01,0.01});
                        for(int k=0;k<8;++k)
                            c.hullVerticesM.push_back(
                                {(k&1?h.x:-h.x),(k&2?h.y:-h.y),
                                 (k&4?h.z:-h.z)});
                    });
                }
            }
            if(c.shape=="Compound"){
                size_t totalVerts=0,totalFaces=0;
                for(auto&part:c.subHullsM){
                    totalVerts+=part.size();
                    totalFaces+=FRCBananaSim::Field::ConvexHullFaces(
                        part).size();
                }
                WrappedDisabled(
                    "Compound: %zu sub-hull parts, %zu "
                    "vertices, %zu faces, volume %.4f m3. "
                    "ONE entry / one physics body; "
                    "mirror/move/rename/delete as one. "
                    "Condense with Hull Simplifier above.",
                    c.subHullsM.size(),totalVerts,totalFaces,
                    FRCBananaSim::Field::ColliderVolumeM3(c));
            }
            // Generic composite object: ONE entry edited by
            // parameters, not a pile of pieces. No game-
            // specific presets.
            if(FRCBananaSim::Field::IsParametricComposite(c)){
                WrappedDisabled(
                    "%s object: edit the parameters or the "
                    "half-size above and the parts regenerate "
                    "live. It mirrors/moves/deletes as one "
                    "thing. Split it only if you need to "
                    "hand-edit the individual pieces.",
                    FRCBananaSim::Field::
                        ParametricCompositeLabel(
                            c.compositeType).c_str());
                for(auto&spec:FRCBananaSim::Field::
                        ParametricCompositeParams(
                            c.compositeType,c.halfExtentsM)){
                    double v=c.compositeParams.count(spec.key)
                        ?c.compositeParams[spec.key]
                        :spec.defaultValue;
                    double old=v;
                    LabeledInputDouble(spec.label.c_str(),&v);
                    if(v!=old)
                        state.SetParametricParam(i,spec.key,v);
                }
            }else{
                if(ImGui::Button(
                        "Convert to Two-Way Ramp")){
                    state.ConvertToParametricComposite(
                        i,"TwoWayRamp");
                    ui.selection={PickKind::Collider,(int)i};
                    ImGui::PopID(); break; }
                WrappedDisabled(
                    "Two wedges meeting at a ridge, as ONE "
                    "object edited by ridge offset/height/"
                    "flat top. Slope runs along local X; "
                    "yaw turns it.");
            }
            if(FRCBananaSim::Field::IsParametricComposite(c)||
               (c.shape=="Compound"&&c.subHullsM.size()>1)){
                if(ImGui::Button("Split into parts")){
                    state.SplitColliderIntoParts(i);
                    ui.selection={};
                    ImGui::PopID(); break; }
                WrappedDisabled(
                    "Split into ordinary grouped pieces you "
                    "can edit one by one (they still mirror/"
                    "move together as a group).");
            }
            if(c.shape=="Sphere"){
                WrappedDisabled("Sphere: radius only. "
                    "Handy as a Boolean cutter.");
                LabeledInputDouble("Radius (m)",&c.radiusM);
            }
            if(c.shape=="Bar"||c.shape=="Cylinder"||
               c.shape=="Capsule"){
                WrappedDisabled("%s",c.shape=="Bar"
                    ?"Bar: horizontal cylinder, axis along local Y "
                     "(width), turned by yaw. Height = center Z."
                    :"Vertical: axis along Z (up), radius in X/Y.");
                LabeledInputDouble("Radius (m)",&c.radiusM);
                LabeledInputDouble(c.shape=="Bar"
                    ?"Half length (m, along bar)"
                    :"Half height (m, along Z up)",&c.halfHeightM);
            }
            if(ImGui::Button("Convert to Wedge"))
                DiscreteEdit(state,[&]{
                    c.compositeType.clear();
                    c.compositeParams.clear();
                    c.shape="Wedge"; });
            SameLineIfFits("Add Piece");
            if(ImGui::Button("Add Piece")){ state.AddColliderPiece(i);
                ImGui::PopID(); break; }
            WrappedDisabled("Wedge slopes down toward yaw+180.");
            if(ImGui::Button("Mirror across plane"))
                state.MirrorItemAcrossPlane("collider",i,
                    (size_t)std::max(0,ui.selectedPlane),true);
            SameLineIfFits("Delete"); if(ImGui::Button("Delete")){
                DiscreteEdit(state,[&]{ m.colliders.erase(m.colliders.begin()+i); });
                ui.selection={}; ImGui::PopID(); break; }
            }
            ImGui::PopID(); }
        ui.forceColliders=0;
        ImGui::EndTabItem();
    }
    if(ImGui::BeginTabItem("Scoring Zones",nullptr,tabFlags(PickKind::Zone))){
        ExpandCollapseButtons(ui.forceZones);
        ImGui::SameLine(); ImGui::TextDisabled("%zu zones",m.scoringZones.size());
        for(size_t i=0;i<m.scoringZones.size();++i){ auto&z=m.scoringZones[i]; ImGui::PushID((int)i);
            if(EntryHeader(ui,PickKind::Zone,i,
                    state.ZoneLabel(i)+"  ("+z.alliance+" "+z.type+")",ui.forceZones)){
            RenameField("zone"+std::to_string(i),state.ZoneLabel(i),
                [&](const std::string& n){ state.RenameZone(i,n); });
            if(ImGui::SmallButton("Select")) ui.selection={PickKind::Zone,(int)i};
            ImGui::TextDisabled("Alliance (side):");
            for(auto*al:{"Blue","Red"}){ ImGui::SameLine();
                if(ImGui::SmallButton(al)) DiscreteEdit(state,[&]{ z.alliance=al; }); }
            ImGui::TextDisabled("Scores when:");
            for(auto*tp:{"PieceEntersZone","RobotInZone"}){ ImGui::SameLine();
                if(ImGui::SmallButton(tp)) DiscreteEdit(state,[&]{ z.type=tp; }); }
            ImGui::TextDisabled("Shape:");
            for(auto*sh:{"Box","Cylinder","Wedge","Sphere"}){ ImGui::SameLine();
                if(ImGui::SmallButton(sh)) DiscreteEdit(state,[&]{
                    z.shape=sh;
                    // Seed size fields the new shape reads.
                    if((z.shape=="Cylinder"||z.shape=="Sphere")&&z.radiusM<=0)
                        z.radiusM=std::max(z.halfExtentsM.x,z.halfExtentsM.y);
                    if(z.shape=="Cylinder"&&z.halfHeightM<=0)
                        z.halfHeightM=z.halfExtentsM.z;
                }); }
            ImGui::TextDisabled("Current: %s / %s / %s",z.alliance.c_str(),
                                z.type.c_str(),z.shape.c_str());
            InputDouble3("Center (m)",&z.centerM.x);
            if(z.shape=="Cylinder"){
                LabeledInputDouble("Radius (m)",&z.radiusM);
                LabeledInputDouble("Half height (m, full height is 2x this)",&z.halfHeightM);
            }else if(z.shape=="Sphere"){
                LabeledInputDouble("Radius (m)",&z.radiusM);
            }else{
                InputDouble3("Half-size (m) - full size is 2x this",&z.halfExtentsM.x);
                if(z.shape=="Wedge"||z.shape=="Ramp")
                    ImGui::TextWrapped("Ramp: high edge toward yaw direction, "
                        "slope falls to zero height opposite. Yaw 0 = high "
                        "edge toward Red (+X).");
            }
            LabeledInputDouble("Yaw (deg, around Z up)",&z.yawDeg);
            LabeledInputInt("Auto points",&z.pointsAuto);
            LabeledInputInt("Teleop points",&z.pointsTeleop);
            LabeledInputInt("Endgame points",&z.pointsEndgame);
            ImGui::Checkbox("Gated by match timeline",&z.gatedByTimeline);
            ImGui::Checkbox("Require entry direction",&z.requireEntryDirection);
            if(z.requireEntryDirection){
                ImGui::TextWrapped("Only scores when the piece "
                    "enters moving along this NWU direction "
                    "(0,0,-1 = dropping in from above; a shot "
                    "in from the deposit side does not score).");
                InputDouble3("Entry direction (NWU)",
                             &z.entryPlaneNormal.x);
            }
            LabeledInputDouble("Min robot Z height (m)",
                               &z.minRobotZHeightM);
            { char nm[128]; std::snprintf(nm,sizeof(nm),"%s",z.id.c_str());
              if(ImGui::InputText("Zone ID",nm,sizeof(nm))) z.id=nm; }
            if(ImGui::Button("Mirror across plane"))
                state.MirrorItemAcrossPlane("zone",i,
                    (size_t)std::max(0,ui.selectedPlane),true);
            SameLineIfFits("Delete"); if(ImGui::Button("Delete")){
                DiscreteEdit(state,[&]{ m.scoringZones.erase(m.scoringZones.begin()+i); });
                ui.selection={}; ImGui::PopID(); break; }
            }
            ImGui::PopID(); }
        ui.forceZones=0;
        if(ImGui::Button("Add Zone")) DiscreteEdit(state,[&]{
            FRCBananaSim::Field::ScoringZone z;
            z.id="zone"; int k=1;
            auto taken=[&](const std::string& n){ for(auto&z2:m.scoringZones) if(z2.id==n) return true; return false; };
            while(taken(z.id)) z.id="zone_"+std::to_string(++k);
            z.name=z.id;
            z.alliance="Blue"; z.type="PieceEntersZone"; z.shape="Box";
            z.centerM={m.fieldLengthM/2,m.fieldWidthM/2,1}; m.scoringZones.push_back(z); });
        ImGui::Separator();
        ImGui::TextDisabled("Indicator lights (pick timeframe + hub)");
        for(size_t i=0;i<m.indicatorLights.size();++i){
            auto&o=m.indicatorLights[i]; ImGui::PushID((int)(10000+i));
            std::string hdr=(o.name.empty()?"indicator":o.name)
                +"  ("+o.alliance+" hub, "
                +(o.segmentNames.empty()?"always on"
                    :std::to_string(o.segmentNames.size())+" timeframe(s)")+")";
            // Stable ###id: header text changes when
            // timeframes/hub are picked, and ImGui keys
            // open state by ID - without this, every
            // checkbox click collapsed the entry.
            hdr+="###indicator"+std::to_string(i);
            if(ImGui::CollapsingHeader(hdr.c_str())){
            { char nm[128]; std::snprintf(nm,sizeof(nm),"%s",o.name.c_str());
              if(ImGui::InputText("Name",nm,sizeof(nm))) o.name=nm; }
            ImGui::TextDisabled("Which hub:");
            for(auto*al:{"Blue","Red"}){ ImGui::SameLine();
                bool sel=o.alliance==al;
                if(sel) ImGui::PushStyleColor(ImGuiCol_Button,
                    ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
                if(ImGui::SmallButton(al)) DiscreteEdit(state,[&]{ o.alliance=al; });
                if(sel) ImGui::PopStyleColor(); }
            ImGui::TextDisabled("On during timeframes (pick any):");
            if(m.matchTiming.segments.empty())
                ImGui::TextDisabled("No timeframes yet - add segments in Timing & Stations.");
            for(auto&seg:m.matchTiming.segments){
                bool on=std::find(o.segmentNames.begin(),
                    o.segmentNames.end(),seg.name)!=o.segmentNames.end();
                if(ImGui::Checkbox(seg.name.c_str(),&on))
                    DiscreteEdit(state,[&]{
                        if(on) o.segmentNames.push_back(seg.name);
                        else o.segmentNames.erase(std::remove(
                            o.segmentNames.begin(),o.segmentNames.end(),
                            seg.name),o.segmentNames.end());
                    });
            }
            if(o.segmentNames.empty())
                ImGui::TextDisabled("(none picked = always on)");
            ImGui::TextDisabled("And while gated zone is active:");
            {
                std::vector<std::string> zones={"(any - no zone condition)"};
                for(auto&z:m.scoringZones) zones.push_back(z.id);
                int cur=0;
                for(int k=1;k<(int)zones.size();++k)
                    if(zones[k]==o.zoneId) cur=k;
                ImGui::SetNextItemWidth(-1);
                if(ImGui::BeginCombo("##gatedzone",zones[cur].c_str())){
                    for(int k=0;k<(int)zones.size();++k){
                        bool sel=(k==cur);
                        if(ImGui::Selectable(zones[k].c_str(),sel))
                            DiscreteEdit(state,[&]{
                                o.zoneId=k==0?"":zones[k]; });
                        if(sel) ImGui::SetItemDefaultFocus();
                    }
                    ImGui::EndCombo();
                }
            }
            if(o.faceTrianglesM.empty()){
                ImGui::TextDisabled("Face: none (own box below)");
            }else{
                ImGui::TextDisabled("Face: %zu triangles (whole picked face)",
                    o.faceTrianglesM.size()/3);
            }
            if(ImGui::Button(ui.indicatorPick==(int)i
                    ?"Click a visual/collider face in preview..."
                    :"Add face (visual or collider)")){
                ui.indicatorPick=(int)i;
                ui.measureMode=true; ui.alignMode=false;
                ui.genMode=false; ui.pickTarget=0;
            }
            if(!o.faceTrianglesM.empty()){
                SameLineIfFits("Clear face");
                if(ImGui::Button("Clear faces"))
                    DiscreteEdit(state,[&]{ o.faceTrianglesM.clear(); });
            }
            if(o.faceTrianglesM.empty()) {
            InputDouble3("Center (m)",&o.centerM.x);
            InputDouble3("Half-size (m) - full size is 2x this",&o.halfExtentsM.x);
            LabeledInputDouble("Yaw (deg)",&o.yawDeg);
            LabeledInputDouble("Pitch (deg)",&o.pitchDeg);
            LabeledInputDouble("Roll (deg)",&o.rollDeg);
            }
            LabeledInputDouble("Flash last (s, 0 = steady)",&o.flashLastS);
            LabeledInputDouble("Flash speed (Hz)",&o.flashHz);
            ImGui::Checkbox("Enabled",&o.enabled);
            if(ImGui::Button("Mirror across plane"))
                state.MirrorItemAcrossPlane("indicator",i,
                    (size_t)std::max(0,ui.selectedPlane),
                    true,false);
            SameLineIfFits("Delete"); if(ImGui::Button("Delete")){
                DiscreteEdit(state,[&]{ m.indicatorLights.erase(m.indicatorLights.begin()+i); });
                ImGui::PopID(); break; }
            }
            ImGui::PopID(); }
        if(ImGui::Button("Add Indicator Light")) DiscreteEdit(state,[&]{
            FRCBananaSim::Field::IndicatorLight o;
            o.name="Blue Hub Light";
            if(!m.matchTiming.segments.empty())
                o.segmentNames={m.matchTiming.segments[0].name};
            o.alliance="Blue";
            o.centerM={m.fieldLengthM/4,m.fieldWidthM/2,1.8};
            o.flashLastS=3.0; o.flashHz=2.0;
            m.indicatorLights.push_back(o); });
        ImGui::EndTabItem();
    }
    if(ImGui::BeginTabItem("Game Pieces",nullptr,
            (tabFlags(PickKind::Spawn)!=0||
             tabFlags(PickKind::Spawner)!=0)
                ?ImGuiTabItemFlags_SetSelected:0)){
        ImGui::TextWrapped("Piece configuration lives in the field pack. "
            "Calibrate mass/friction/restitution in the calibration app.");
        ImGui::Checkbox("Use Custom Sphere Solver (Level 3)", &m.customSpherePhysics);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Optimized spatial-hash sphere physics for games with many balls (100-500+). Off = default Jolt physics.");
        ExpandCollapseButtons(ui.forcePieces);
        ImGui::SameLine();
        ImGui::TextDisabled("%zu piece types, %zu spawns",
                            m.pieceTypes.size(),m.pieceSpawns.size());
        for(auto&w:state.CountMismatchWarnings())
            ImGui::TextColored({1,0.85f,0.3f,1},"Count warning: %s",w.c_str());
        // Persistent spawn grids: Add Grid creates ONE editable
        // grid object (not individual spawns); preview/sim expand
        // it to pieces at load. Edit it any time below.
        static int gridType=0;
        if(!m.pieceTypes.empty()){
            gridType=std::clamp(gridType,0,(int)m.pieceTypes.size()-1);
            if(ImGui::BeginCombo("Grid piece type",m.pieceTypes[gridType].id.c_str())){
                for(size_t i=0;i<m.pieceTypes.size();++i)
                    if(ImGui::Selectable(m.pieceTypes[i].id.c_str(),(int)i==gridType)) gridType=(int)i;
                ImGui::EndCombo();
            }
            ImGui::SameLine();
            if(ImGui::Button("Add Grid"))
                state.AddSpawnGrid(m.pieceTypes[gridType].id);
        }
        for(size_t gi=0;gi<m.spawnGrids.size();++gi){ auto&g=m.spawnGrids[gi];
            ImGui::PushID(3000+(int)gi);
            std::string header=state.GridLabel(gi)+"  ("+g.typeId+" "+
                std::to_string(g.countX)+"x"+std::to_string(g.countY)+")";
            if(EntryHeader(ui,PickKind::None,gi,header,ui.forcePieces)){
            RenameField("grid"+std::to_string(gi),state.GridLabel(gi),
                [&](const std::string& n){ state.RenameGrid(gi,n); });
            if(ImGui::BeginCombo("piece type",g.typeId.c_str())){
                for(auto&t:m.pieceTypes)
                    if(ImGui::Selectable(t.id.c_str(),t.id==g.typeId)) g.typeId=t.id;
                ImGui::EndCombo(); }
            if(ImGui::BeginCombo("anchor",g.anchor.c_str())){
                for(auto*a:{"Center","Corner"})
                    if(ImGui::Selectable(a,g.anchor==a)) g.anchor=a;
                ImGui::EndCombo(); }
            InputDouble3("Grid position (m)",&g.positionM.x);
            LabeledInputDouble("Grid yaw (deg)",&g.yawDeg);
            LabeledInputDouble("Spacing X Blue->Red (m)",&g.spacingXM);
            LabeledInputDouble("Spacing Y South->North (m)",&g.spacingYM);
            LabeledInputInt("Count along X",&g.countX);
            LabeledInputInt("Count along Y",&g.countY);
            g.countX=std::max(1,g.countX); g.countY=std::max(1,g.countY);
            ImGui::TextDisabled("%d pieces when expanded; Z<=0 = resting height",
                                g.countX*g.countY);
            if(ImGui::Button("Mirror across plane"))
                state.MirrorItemAcrossPlane("grid",gi,
                    (size_t)std::max(0,ui.selectedPlane),true);
            SameLineIfFits("Delete grid");
            if(ImGui::Button("Delete grid")){
                DiscreteEdit(state,[&]{ m.spawnGrids.erase(m.spawnGrids.begin()+gi); });
                ImGui::PopID(); break; }
            }
            ImGui::PopID(); }
        // Piece Spawners: stocked sections released by
        // events. Add event stocks one (up to capacity),
        // spawn event releases one at the position with
        // the caller's velocity (default zero).
        ImGui::Separator();
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},
                           "Piece Spawners");
        ImGui::TextWrapped("Fire the add event to stock "
            "one piece (up to capacity), fire the spawn "
            "event to release one here. Velocity is set by "
            "whoever fires it, default none - build a ramp "
            "if it should roll out.");
        if(!m.pieceTypes.empty()&&
           ImGui::Button("Add Piece Spawner")){
            int ni=state.AddPieceSpawner(
                m.pieceTypes[gridType].id);
            if(ni>=0) ui.selection={PickKind::Spawner,ni};
        }
        for(size_t hi=0;hi<m.pieceSpawners.size();++hi){
            auto&h=m.pieceSpawners[hi];
            ImGui::PushID(7000+(int)hi);
            std::string header=state.PieceSpawnerLabel(hi)+
                "  ("+h.typeId+")";
            if(EntryHeader(ui,PickKind::Spawner,hi,header,
                           ui.forcePieces)){
            RenameField("spawner"+std::to_string(hi),
                state.PieceSpawnerLabel(hi),
                [&](const std::string& n){
                    state.RenamePieceSpawner(hi,n); });
            if(ImGui::SmallButton("Select"))
                ui.selection={PickKind::Spawner,(int)hi};
            ImGui::Checkbox("Enabled",&h.enabled);
            if(ImGui::BeginCombo("piece type",h.typeId.c_str())){
                for(auto&t:m.pieceTypes)
                    if(ImGui::Selectable(t.id.c_str(),
                                         t.id==h.typeId))
                        h.typeId=t.id;
                ImGui::EndCombo(); }
            InputDouble3("Spawn area center (m)",&h.positionM.x);
            InputDouble3("Spawn area size (m)",
                         &h.spawnAreaSizeM.x);
            WrappedDisabled("A spawn position sent with "
                "the event (specific or random drop) is "
                "clamped so the whole piece fits in here.");
            LabeledInputDouble("Yaw (deg)",&h.yawDeg);
            LabeledInputDouble("Pitch (deg)",&h.pitchDeg);
            LabeledInputDouble("Roll (deg)",&h.rollDeg);
            { char ev[128];
              std::snprintf(ev,sizeof(ev),"%s",
                            h.spawnEvent.c_str());
              if(ImGui::InputText("Spawn event",ev,
                                  sizeof(ev)))
                  h.spawnEvent=ev; }
            { char ev[128];
              std::snprintf(ev,sizeof(ev),"%s",
                            h.addEvent.c_str());
              if(ImGui::InputText("Add event",ev,
                                  sizeof(ev)))
                  h.addEvent=ev; }
            LabeledInputInt("Capacity (0 = unlimited)",
                            &h.capacity);
            LabeledInputInt("Starting stock",
                            &h.startingStock);
            if(ImGui::Button("Mirror across plane"))
                state.MirrorItemAcrossPlane("spawner",hi,
                    (size_t)std::max(0,ui.selectedPlane),true);
            SameLineIfFits("Delete spawner");
            if(ImGui::Button("Delete spawner")){
                DiscreteEdit(state,[&]{
                    m.pieceSpawners.erase(
                        m.pieceSpawners.begin()+hi); });
                ui.selection={}; ImGui::PopID(); break; }
            }
            ImGui::PopID(); }
        ImGui::Separator();
        for(size_t i=0;i<m.pieceTypes.size();++i){ auto&t=m.pieceTypes[i];
            ImGui::PushID(1000+(int)i);
            if(EntryHeader(ui,PickKind::None,i,
                    state.PieceTypeLabel(i)+"  ("+t.id+", "+
                    std::to_string(state.SpawnCountForType(t.id))+" spawns)",
                    ui.forcePieces)){
            if(t.count>0&&t.count!=state.SpawnCountForType(t.id))
                ImGui::TextColored({1,0.85f,0.3f,1},
                    "Warning: intended count %d, actual spawns %d",
                    t.count,state.SpawnCountForType(t.id));
            if(t.id=="fuel")
                ImGui::TextWrapped("Fuel values are documented estimates "
                    "(approx 5.91 in / 0.150 m ball, 0.22 kg, friction 0.65, "
                    "restitution 0.35) - edit here, calibrate in the "
                    "calibration app.");
            RenameField("piece"+std::to_string(i),state.PieceTypeLabel(i),
                [&](const std::string& n){ state.RenamePieceType(i,n); });
            { char idb[128]; std::snprintf(idb,sizeof(idb),"%s",t.id.c_str());
              if(ImGui::InputText("id",idb,sizeof(idb))){
                  for(auto&s:m.pieceSpawns) if(s.typeId==t.id) s.typeId=idb;
                  for(auto&g:m.spawnGrids) if(g.typeId==t.id) g.typeId=idb;
                  for(auto&h:m.pieceSpawners)
                      if(h.typeId==t.id) h.typeId=idb;
                  t.id=idb; } }
            if(ImGui::BeginCombo("shape",t.shape.c_str())){
                for(auto*sh:{"Sphere","Box","Cylinder","Capsule"})
                    if(ImGui::Selectable(sh,t.shape==sh)) t.shape=sh;
                ImGui::EndCombo(); }
            LabeledInputDouble("Diameter (m)",&t.diameterM);
            InputDouble3("Full size (m, 0 = use diameter)",
                         &t.sizeM.x);
            LabeledInputDouble("Size tolerance +/- (m)",
                               &t.sizeToleranceM);
            LabeledInputDouble("Size min (m, 0=auto)",&t.sizeMinM);
            LabeledInputDouble("Size max (m, 0=auto)",&t.sizeMaxM);
            ImGui::TextDisabled("Sim spawns each piece at a seeded size in %.3f..%.3f m",
                                t.SizeMinM(),t.SizeMaxM());
            LabeledInputDouble("Mass (kg)",&t.massKg);
            LabeledInputDouble("Friction",&t.friction);
            LabeledInputDouble("Restitution (bounciness)",
                               &t.restitution);
            LabeledInputDouble("Compliance (stiffness K)",
                               &t.complianceK);
            LabeledInputInt("Intended count",&t.count);
            { float col[3]={(float)t.colorRgb.x,(float)t.colorRgb.y,(float)t.colorRgb.z};
              if(ImGui::ColorEdit3("color",col)) t.colorRgb={col[0],col[1],col[2]}; }
            { char mat[128]; std::snprintf(mat,sizeof(mat),"%s",t.material.c_str());
              if(ImGui::InputText("material",mat,sizeof(mat))) t.material=mat; }
            ImGui::Separator();
            ImGui::TextDisabled("Compound sub-shapes (%zu) - gripper contact uses these",
                                t.subShapes.size());
            if(ImGui::SmallButton("Preset: Cone")) state.ApplyConePreset(i);
            ImGui::SameLine();
            if(ImGui::SmallButton("Preset: Indented Prism"))
                state.ApplyIndentedPrismPreset(i);
            for(size_t si=0;si<t.subShapes.size();++si){
                auto&sub=t.subShapes[si]; ImGui::PushID(5000+(int)si);
                if(ImGui::BeginCombo("sub shape",sub.shape.c_str())){
                    for(auto*sh:{"Box","Sphere","Cylinder","Cone","Frustum","Wedge"})
                        if(ImGui::Selectable(sh,sub.shape==sh)) sub.shape=sh;
                    ImGui::EndCombo(); }
                InputDouble3("Offset from piece center (m)",
                             &sub.offsetM.x);
                InputDouble3("Full size (m)",&sub.sizeM.x);
                LabeledInputDouble("Radius, bottom (m)",
                                   &sub.radiusM);
                LabeledInputDouble("Radius, top (m)",
                                   &sub.topRadiusM);
                LabeledInputDouble("Yaw (deg)",&sub.yawDeg);
                if(ImGui::SmallButton("Delete sub-shape")){
                    DiscreteEdit(state,[&]{ t.subShapes.erase(t.subShapes.begin()+si); });
                    ImGui::PopID(); break; }
                ImGui::PopID(); }
            if(ImGui::SmallButton("Add sub-shape")) DiscreteEdit(state,[&]{
                t.subShapes.push_back(FRCBananaSim::Field::PieceSubShape{}); });
            if(ImGui::Button("Add spawn at field center"))
                state.AddSpawn(t.id,m.fieldLengthM/2,m.fieldWidthM/2);
            ImGui::SameLine();
            if(ImGui::Button("Delete piece type")){
                DiscreteEdit(state,[&]{
                    m.pieceSpawns.erase(std::remove_if(m.pieceSpawns.begin(),m.pieceSpawns.end(),
                        [&](const FRCBananaSim::Field::PieceSpawn& sp){ return sp.typeId==t.id; }),
                        m.pieceSpawns.end());
                    m.spawnGrids.erase(std::remove_if(m.spawnGrids.begin(),m.spawnGrids.end(),
                        [&](const FRCBananaSim::Field::SpawnGrid& g){ return g.typeId==t.id; }),
                        m.spawnGrids.end());
                    m.pieceSpawners.erase(
                        std::remove_if(m.pieceSpawners.begin(),
                            m.pieceSpawners.end(),
                            [&](const FRCBananaSim::Field::
                                    PieceSpawner& h){
                                return h.typeId==t.id; }),
                        m.pieceSpawners.end());
                    m.pieceTypes.erase(m.pieceTypes.begin()+i); });
                ui.selection={}; ImGui::PopID(); break; }
            }
            ImGui::PopID(); }
        if(ImGui::Button("Add piece type")) DiscreteEdit(state,[&]{
            FRCBananaSim::Field::PieceType t;
            t.id="piece_"+std::to_string(m.pieceTypes.size()+1); int k=(int)m.pieceTypes.size()+1;
            auto taken=[&](const std::string& n){ for(auto&t2:m.pieceTypes) if(t2.id==n) return true; return false; };
            while(taken(t.id)) t.id="piece_"+std::to_string(++k);
            t.name=t.id;
            t.sizeM={t.diameterM,t.diameterM,t.diameterM};
            m.pieceTypes.push_back(t); });
        ImGui::Separator();
        ImGui::Text("Spawns: %zu",m.pieceSpawns.size());
        for(size_t i=0;i<m.pieceSpawns.size();++i){ ImGui::PushID(3000+(int)i);
            if(EntryHeader(ui,PickKind::Spawn,i,
                    state.SpawnLabel(i)+"  ("+m.pieceSpawns[i].typeId+")",
                    ui.forcePieces)){
            RenameField("spawn"+std::to_string(i),state.SpawnLabel(i),
                [&](const std::string& n){ state.RenameSpawn(i,n); });
            if(ImGui::SmallButton("Select")) ui.selection={PickKind::Spawn,(int)i};
            InputDouble3("Spawn position (m)",&m.pieceSpawns[i].positionM.x);
            if(ImGui::Button("Mirror across plane"))
                state.MirrorItemAcrossPlane("spawn",i,
                    (size_t)std::max(0,ui.selectedPlane),true);
            SameLineIfFits("Delete spawn");
            if(ImGui::Button("Delete spawn")){
                DiscreteEdit(state,[&]{ m.pieceSpawns.erase(m.pieceSpawns.begin()+i); });
                ui.selection={}; ImGui::PopID(); break; }
            }
            ImGui::PopID(); }
        ui.forcePieces=0;
        ImGui::EndTabItem();
    }
    if(ImGui::BeginTabItem("Timing & Stations")){
        ExpandCollapseButtons(ui.forceStations);
        if(ImGui::CollapsingHeader("Match Timing###timing",
                                   ImGuiTreeNodeFlags_DefaultOpen)){
            LabeledInputDouble("Auto duration (s)",
                               &m.matchTiming.autoDurationS);
            LabeledInputDouble("Post-auto grace (s)",
                               &m.matchTiming.postAutoGraceS);
            LabeledInputDouble("Teleop duration (s)",
                               &m.matchTiming.teleopDurationS);
            ImGui::TextWrapped("Timeline segments (any season): "
                "mark a scoring zone 'Gated by match timeline', "
                "then segments control which alliance it is "
                "active for and its points multiplier - hub "
                "shifts, amplification windows, etc. Times are "
                "match seconds from auto start.");
            if(ImGui::Button("Add Timeline Segment")){
                state.PushUndoSnapshot();
                auto&segs=m.matchTiming.segments;
                double start=segs.empty()?0:segs.back().endS;
                FRCBananaSim::Field::TimelineSegment seg;
                seg.name="Segment "+
                    std::to_string(segs.size()+1);
                seg.phase="Teleop";
                seg.startS=start; seg.endS=start+25;
                segs.push_back(seg);
                state.SyncHistoryBaseline();
            }
            for(size_t si=0;si<m.matchTiming.segments.size();
                ++si){
                auto&seg=m.matchTiming.segments[si];
                ImGui::PushID((int)si+7000);
                if(EntryHeader(ui,PickKind::None,si,
                               seg.name,0)){
                RenameField("segment:"+std::to_string(si),
                    seg.name,[&](const std::string& n){
                        seg.name=n; });
                { const char* phases[4]={"Auto","AutoGrace",
                                         "Teleop","Endgame"};
                  int pi=seg.phase=="Auto"?0
                        :seg.phase=="AutoGrace"?1
                        :seg.phase=="Endgame"?3:2;
                  ImGui::TextDisabled("Phase");
                  ImGui::SetNextItemWidth(-1);
                  if(ImGui::Combo("##phase",&pi,phases,4))
                      seg.phase=phases[pi]; }
                { const char* allies[6]={"Both","Blue","Red",
                        "AutoWinner","AutoLoser","None"};
                  int ai=0;
                  for(int i=0;i<6;++i)
                      if(seg.activeAlliance==allies[i]) ai=i;
                  ImGui::TextDisabled(
                      "Gated zones active for");
                  ImGui::SetNextItemWidth(-1);
                  if(ImGui::Combo("##activefor",&ai,allies,6))
                      seg.activeAlliance=allies[ai]; }
                LabeledInputDouble("Points multiplier",
                                   &seg.pointsMultiplier);
                { char buf[64];
                  std::snprintf(buf,sizeof(buf),"%s",
                                seg.zoneTypeFilter.c_str());
                  ImGui::TextDisabled(
                      "Zone type filter (blank = all)");
                  ImGui::SetNextItemWidth(-1);
                  if(ImGui::InputText("##zonefilter",
                         buf,sizeof(buf)))
                      seg.zoneTypeFilter=buf; }
                LabeledInputDouble("Start (s)",&seg.startS);
                LabeledInputDouble("End (s)",&seg.endS);
                if(ImGui::Button("Delete segment")){
                    state.PushUndoSnapshot();
                    m.matchTiming.segments.erase(
                        m.matchTiming.segments.begin()+si);
                    state.SyncHistoryBaseline();
                    ImGui::PopID(); break;
                }
                }
                ImGui::PopID();
            }
        }
        ImGui::Separator();
        ImGui::TextWrapped("Alliance stations: robot start pose + driver-station "
            "camera (position, heading, pitch, FOV). Cyan box in preview = camera.");
        { std::vector<std::string> stationKeys;
          for(auto&[k,v]:m.allianceStations) stationKeys.push_back(k);
          size_t stationIdx=0;
          for(auto&k:stationKeys){ auto it=m.allianceStations.find(k);
            if(it==m.allianceStations.end()) continue;
            auto&v=it->second; ImGui::PushID(k.c_str());
            if(EntryHeader(ui,PickKind::None,stationIdx,k,ui.forceStations)){
            RenameField("station:"+k,k,
                [&](const std::string& n){ state.RenameStation(k,n); });
            // Rename re-keys the map: `v` now dangles. Bail out of
            // this entry; next frame renders it under the new name.
            if(m.allianceStations.find(k)==m.allianceStations.end()){
                ImGui::PopID(); ++stationIdx; continue; }
            ImGui::Checkbox("Has robot start pose (optional - "
                            "user picks start at match time)",
                            &v.hasStartPose);
            ImGui::BeginDisabled(!v.hasStartPose);
            LabeledInputDouble("Robot start X Blue->Red (m)",&v.xM);
            LabeledInputDouble("Robot start Y South->North (m)",&v.yM);
            LabeledInputDouble("Robot start heading (deg)",
                               &v.headingDeg);
            ImGui::EndDisabled();
            LabeledInputDouble("Camera X Blue->Red (m)",&v.camXM);
            LabeledInputDouble("Camera Y South->North (m)",&v.camYM);
            LabeledInputDouble("Camera Z height (m)",&v.camZM);
            LabeledInputDouble("Camera heading (deg)",
                               &v.camHeadingDeg);
            LabeledInputDouble("Camera pitch (deg)",&v.camPitchDeg);
            LabeledInputDouble("Camera FOV (deg)",&v.camFovDeg);
            if(ImGui::Button("View from this camera"))
                preview.cam.PresetStationCamera(m,k);
            ImGui::SameLine();
            if(ImGui::Button("Set alliance camera to current view")){
                glm::vec3 eye=preview.cam.Eye();
                glm::vec3 tgt=preview.cam.LookTarget();
                state.SetStationCameraFromView(k,
                    {eye.x,eye.y,eye.z},{tgt.x,tgt.y,tgt.z},
                    preview.cam.fovDeg);
            }
            ImGui::TextDisabled("Fly with WASD+Q/E over the preview, "
                                "then set this station's camera to it.");
            if(ImGui::Button("Delete this station (camera + pose)")){
                state.DeleteStation(k);
                ImGui::PopID(); ++stationIdx; continue;
            }
            }
            ImGui::PopID(); ++stationIdx; }
          ui.forceStations=0; }
        { const char* allKeys[6]={"Blue1","Blue2","Blue3",
                                  "Red1","Red2","Red3"};
          for(auto key:allKeys)
              if(!m.allianceStations.count(key)){
                  std::string label=
                      std::string("Add ")+key+" station";
                  if(ImGui::Button(label.c_str()))
                      state.AddStation(key);
                  ImGui::SameLine();
              }
          ImGui::NewLine(); }
        ImGui::Separator();
        ImGui::TextWrapped("Start zones: where each alliance may "
            "start + that season's rules. Checked warn-only "
            "against the robot footprint - never blocks.");
        if(ImGui::Button("Add Start Zone")){
            int ni=state.AddStartZone();
            if(ni>=0) ui.selection={PickKind::StartZone,ni};
        }
        for(size_t zi=0;zi<m.startZones.size();++zi){
            auto&z=m.startZones[zi];
            ImGui::PushID((int)zi+9000);
            if(EntryHeader(ui,PickKind::StartZone,zi,
                           state.StartZoneLabel(zi),0)){
            RenameField("startzone:"+std::to_string(zi),z.name,
                [&](const std::string& n){
                    state.RenameStartZone(zi,n); });
            { const char* allies[2]={"Blue","Red"};
              int ai=z.alliance=="Red"?1:0;
              if(ImGui::Combo("Alliance",&ai,allies,2))
                  z.alliance=allies[ai]; }
            double ctr[3]={z.centerM.x,z.centerM.y,z.centerM.z};
            InputDouble3("Center (m)",ctr);
            z.centerM={ctr[0],ctr[1],ctr[2]};
            double sz[3]={z.sizeM.x,z.sizeM.y,z.sizeM.z};
            InputDouble3("Full size (m)",sz);
            z.sizeM={sz[0],sz[1],sz[2]};
            LabeledInputDouble("Yaw (deg)",&z.yawDeg);
            ImGui::Checkbox("Fully inside zone",&z.fullyInside);
            { const char* edges[5]={"(none)","MinX","MaxX",
                                    "MinY","MaxY"};
              int ei=z.mustTouchEdge=="MinX"?1
                    :z.mustTouchEdge=="MaxX"?2
                    :z.mustTouchEdge=="MinY"?3
                    :z.mustTouchEdge=="MaxY"?4:0;
              if(ImGui::Combo("Must touch edge",&ei,edges,5))
                  z.mustTouchEdge=ei==0?"":edges[ei]; }
            LabeledInputDouble("Touch tolerance (m)",
                               &z.touchToleranceM);
            ImGui::Checkbox("No overlap with other robots",
                            &z.noOverlap);
            ImGui::Checkbox("Enabled",&z.enabled);
            if(ImGui::Button("Mirror across plane"))
                state.MirrorItemAcrossPlane("start zone",zi,
                    (size_t)std::max(0,ui.selectedPlane),true);
            ImGui::SameLine();
            if(ImGui::Button("Delete")){
                state.PushUndoSnapshot();
                m.startZones.erase(m.startZones.begin()+zi);
                state.SyncHistoryBaseline();
                ImGui::PopID(); break;
            }
            }
            ImGui::PopID();
        }
        ImGui::EndTabItem();
    }
    if(ImGui::BeginTabItem("Mirror Planes")){
        ImGui::Separator();
        // Mirror red<->blue (180 deg about field center, the
        // rotational symmetry real fields have) and left<->right
        // (across the width centerline). Selected mirrors the
        // selected collider plus its whole group; All mirrors
        // every collider on one side to the other.
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"Mirror Planes");
        static bool mirrorReplace=true;
        static bool mirrorIncludeRest=false;
        ImGui::Checkbox("Replace existing counterpart",&mirrorReplace);
        static bool mirrorInPlace=false;
        ImGui::Checkbox("Mirror in place (no copy)",&mirrorInPlace);
        ImGui::Checkbox("Mirror All also zones/spawns/grids/spawners",
                        &mirrorIncludeRest);
        if(m.mirrorPlanes.empty())
            ImGui::TextWrapped("No mirror planes yet. Add one here, "
                "or create one from measured faces (Measure Faces: "
                "offset from a face, between two faces, at an angle "
                "from a face/edge, offset from another plane).");
        for(size_t pi=0;pi<m.mirrorPlanes.size();++pi){
            auto&plane=m.mirrorPlanes[pi];
            ImGui::PushID(7000+(int)pi);
            if(ImGui::RadioButton(plane.name.c_str(),
                                  ui.selectedPlane==(int)pi))
                ui.selectedPlane=(int)pi;
            if(ui.selectedPlane==(int)pi){
                InputDouble3("Plane point (m)",&plane.pointM.x);
                InputDouble3("Plane normal (NWU)",&plane.normal.x);
                double nl=glm::length(plane.normal);
                if(nl>1e-9) plane.normal/=nl;
                if(ImGui::SmallButton("Delete plane")){
                    DiscreteEdit(state,[&]{
                        m.mirrorPlanes.erase(
                            m.mirrorPlanes.begin()+pi); });
                    ui.selectedPlane=0; ImGui::PopID(); break;
                }
            }
            ImGui::PopID();
        }
        // Create a plane by definition. Face modes use the
        // faces clicked in Measure Faces mode.
        ImGui::Separator();
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},
                           "Create Plane");
        static int planeMode=0;
        const char* planeModes[7]={
            "Offset from face 1","Between faces 1-2",
            "At angle from face 1 (around its edge)",
            "At angle from edge",
            "Offset from selected plane",
            "Custom point + normal yaw/pitch",
            "Field center (normal +X)"};
        ImGui::SetNextItemWidth(-1);
        ImGui::Combo("##planemode",&planeMode,planeModes,7);
        if(planeMode==0||planeMode==4)
            LabeledInputDouble("Offset (m)",&ui.planeOffsetM);
        if(planeMode==2||planeMode==3)
            LabeledInputDouble("Angle (deg)",&ui.planeAngleDeg);
        static double custPt[3]={0,0,0};
        static double custYaw=0,custPitch=0;
        if(planeMode==5){
            InputDouble3("Point (m)",custPt);
            LabeledInputDouble("Normal yaw (deg)",&custYaw);
            LabeledInputDouble("Normal pitch (deg)",&custPitch);
        }
        bool face1=ui.measureFirst.Valid();
        bool face2=ui.measureSecond.Valid();
        bool needFace1=planeMode==0||planeMode==1||planeMode==2;
        bool needFace2=planeMode==1;
        bool needEdge=planeMode==3;
        if(needFace1){
            if(ImGui::Button(ui.pickTarget==1
                    ?"Click a face for Face 1..."
                    :"Select Face 1")){
                ui.measureMode=true; ui.pickTarget=1; }
            ImGui::SameLine();
            ImGui::TextDisabled(face1?"picked":"not picked");
        }
        if(needFace2){
            if(ImGui::Button(ui.pickTarget==2
                    ?"Click a face for Face 2..."
                    :"Select Face 2")){
                ui.measureMode=true; ui.pickTarget=2; }
            ImGui::SameLine();
            ImGui::TextDisabled(face2?"picked":"not picked");
        }
        if(needEdge){
            if(ImGui::Button(ui.pickTarget==3
                    ?"Click near an edge..."
                    :"Select Edge")){
                ui.measureMode=true; ui.pickTarget=3; }
            ImGui::SameLine();
            ImGui::TextDisabled(ui.edgeValid?"picked":"not picked");
        }
        if(planeMode==4)
            ImGui::TextDisabled(ui.selectedPlane>=0&&
                ui.selectedPlane<(int)m.mirrorPlanes.size()
                ?"Uses the selected plane above"
                :"Select a plane above first");
        auto faceNwu=[&](const FaceHit& h,glm::dvec3& pt,
                         glm::dvec3& n){
            pt=FRCBananaSim::Field::FieldCoords::
                EngineToWpiNwu(glm::dvec3(h.center),
                    m.fieldLengthM,m.fieldWidthM);
            n={h.normal.z,h.normal.x,h.normal.y};
            double l=glm::length(n); if(l>1e-9) n/=l;
        };
        bool canCreate=planeMode==5||planeMode==6||
            (planeMode==0&&face1)||(planeMode==1&&face1&&face2)||
            (planeMode==2&&face1)||(planeMode==3&&ui.edgeValid)||
            (planeMode==4&&ui.selectedPlane>=0&&
             ui.selectedPlane<(int)m.mirrorPlanes.size());
        ImGui::BeginDisabled(!canCreate);
        if(ImGui::Button("Create plane")){
            glm::dvec3 p1{0,0,0},n1{1,0,0},p2{0,0,0},n2{1,0,0};
            if(face1) faceNwu(ui.measureFirst,p1,n1);
            if(face2) faceNwu(ui.measureSecond,p2,n2);
            if(planeMode==0)
                ui.selectedPlane=state.AddMirrorPlane(
                    p1+n1*ui.planeOffsetM,n1);
            else if(planeMode==1){
                glm::dvec3 n=n1+n2;
                if(glm::length(n)<1e-6) n=n1;
                ui.selectedPlane=state.AddMirrorPlane(
                    (p1+p2)*0.5,n);
            }else if(planeMode==2){
                glm::dvec3 axis=glm::cross(n1,glm::dvec3{0,0,1});
                if(glm::length(axis)<1e-6) axis={1,0,0};
                axis=glm::normalize(axis);
                double a=ui.planeAngleDeg*3.141592653589793/180.0;
                glm::dvec3 n=n1*cos(a)+
                    glm::cross(axis,n1)*sin(a)+
                    axis*glm::dot(axis,n1)*(1-cos(a));
                ui.selectedPlane=state.AddMirrorPlane(p1,n);
            }else if(planeMode==3){
                // Plane containing the edge, normal rotated
                // by angle around the edge axis from the
                // horizontal-perpendicular reference.
                glm::dvec3 axis=glm::normalize(ui.edgeAxisNwu);
                glm::dvec3 ref=glm::cross(axis,glm::dvec3{0,0,1});
                if(glm::length(ref)<1e-6) ref={1,0,0};
                ref=glm::normalize(ref);
                double a=ui.planeAngleDeg*3.141592653589793/180.0;
                glm::dvec3 n=ref*cos(a)+
                    glm::cross(axis,ref)*sin(a);
                ui.selectedPlane=state.AddMirrorPlane(
                    ui.edgePointNwu,n);
            }else if(planeMode==4){
                auto&sp=m.mirrorPlanes[ui.selectedPlane];
                ui.selectedPlane=state.AddMirrorPlane(
                    sp.pointM+sp.normal*ui.planeOffsetM,sp.normal);
            }else if(planeMode==5){
                double y=custYaw*3.141592653589793/180.0;
                double pp=custPitch*3.141592653589793/180.0;
                glm::dvec3 n{cos(pp)*cos(y),cos(pp)*sin(y),
                              sin(pp)};
                ui.selectedPlane=state.AddMirrorPlane(
                    {custPt[0],custPt[1],custPt[2]},n);
            }else
                ui.selectedPlane=state.AddMirrorPlane(
                    {m.fieldLengthM/2,m.fieldWidthM/2,0},{1,0,0});
        }
        ImGui::EndDisabled();
        bool hasPlane=ui.selectedPlane>=0&&
            ui.selectedPlane<(int)m.mirrorPlanes.size();
        ImGui::TextDisabled("%zu item(s) selected (shift/ctrl "
            "click headers to multi-select)",
            ui.multiSelection.size());
        ImGui::BeginDisabled(ui.multiSelection.empty()||!hasPlane);
        if(ImGui::Button("Mirror Selected Across Plane")){
            auto kindName=[](PickKind k)->const char*{
                switch(k){
                    case PickKind::Collider: return "collider";
                    case PickKind::Zone: return "zone";
                    case PickKind::Spawn: return "spawn";
                    case PickKind::Spawner: return "spawner";
                    case PickKind::StartZone: return "start zone";
                    default: return ""; } };
            for(auto&sel:ui.multiSelection)
                if(kindName(sel.kind)[0]&&sel.index>=0)
                    state.MirrorItemAcrossPlane(kindName(sel.kind),
                        (size_t)sel.index,
                        (size_t)ui.selectedPlane,mirrorReplace,
                        mirrorInPlace);
        }
        ImGui::EndDisabled();
        ImGui::BeginDisabled(!hasPlane);
        if(ImGui::Button("Mirror All Across Plane"))
            state.MirrorAllAcrossPlane((size_t)ui.selectedPlane,
                                       mirrorIncludeRest,
                                       mirrorReplace);
        ImGui::EndDisabled();
        ImGui::TextWrapped("Reflection across the selected plane. "
            "Names/alliance/event tokens swap when the copy lands "
            "on the other field half. Group pieces mirror "
            "together. One undo step per item.");
        ImGui::Separator();
        ImGui::Separator();
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"AprilTags");
        ImGui::Text("%zu tags loaded",state.aprilTags.size());
        static double tagDx=0,tagDy=0,tagDz=0,tagYaw=0;
        LabeledInputDouble("Move all X Blue->Red (m)",&tagDx);
        LabeledInputDouble("Move all Y South->North (m)",&tagDy);
        LabeledInputDouble("Move all Z up (m)",&tagDz);
        LabeledInputDouble("Rotate all yaw (deg, about field center)",&tagYaw);
        ImGui::BeginDisabled(state.aprilTags.empty());
        if(ImGui::Button("Move All AprilTags"))
            state.MoveAllAprilTags(tagDx,tagDy,tagDz,tagYaw);
        ImGui::SameLine();
        if(ImGui::Button("Undo tag move")) state.UndoAprilTagMove();
        ImGui::EndDisabled();
        ImGui::TextWrapped("Moves every tag together. Saved to "
            "apriltags.json when you Save the pack (previous file "
            "backed up first).");
        ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
}

int main(int argc,char**argv){
    if(!glfwInit()) return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
    glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* win=glfwCreateWindow(1600,900,"BananaSim FieldBuilder",nullptr,nullptr);
    if(!win){ glfwTerminate(); return 1; }
    glfwMakeContextCurrent(win);
    gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);
    IMGUI_CHECKVERSION(); ImGui::CreateContext(); ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(win,true); ImGui_ImplOpenGL3_Init("#version 330 core");
    FieldBuilderState state;
    std::vector<FieldPackEntry> packs=DiscoverFieldPacks(FindFieldsRoot());
    char packPath[512]="";
    if(argc>1){
#ifdef _MSC_VER
        strncpy_s(packPath,sizeof(packPath),argv[1],_TRUNCATE);
#else
        std::strncpy(packPath,argv[1],sizeof(packPath)-1);
#endif
    }else if(!packs.empty()){
        // Default to a real pack (never auto-import an export folder
        // on startup); REBUILT_2026 preferred when present.
        bool picked=false;
        for(auto&p:packs) if(!p.isImport&&p.name=="REBUILT_2026"){
            CopyPath(packPath,sizeof(packPath),p.dir); picked=true; }
        if(!picked) for(auto&p:packs) if(!p.isImport){
            CopyPath(packPath,sizeof(packPath),p.dir); picked=true; break; }
        if(!picked) CopyPath(packPath,sizeof(packPath),FindFieldsRoot()/"REBUILT_2026");
    }else{
        CopyPath(packPath,sizeof(packPath),FindFieldsRoot()/"REBUILT_2026");
    }
    state.LoadPack(packPath);
    float leftWidth=340.0f, rightWidth=420.0f;
    Preview3D preview;
    EditorUiState ui;
    std::string lastPackPath;
    while(!glfwWindowShouldClose(win)){
        glfwPollEvents();
        ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplGlfw_NewFrame(); ImGui::NewFrame();
        int fbWidth=0,fbHeight=0; glfwGetFramebufferSize(win,&fbWidth,&fbHeight);
        // Fullscreen root, same pattern as Sidecar/Calibration configurators.
        ImGui::SetNextWindowPos(ImVec2(0.0f,0.0f));
        ImGui::SetNextWindowSize(ImVec2((float)fbWidth,(float)fbHeight));
        constexpr ImGuiWindowFlags rootFlags =
            ImGuiWindowFlags_NoTitleBar|ImGuiWindowFlags_NoResize|
            ImGuiWindowFlags_NoMove|ImGuiWindowFlags_NoBringToFrontOnFocus|
            ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse;
        ImGui::Begin("##FieldBuilderRoot",nullptr,rootFlags);

        // Top toolbar: title + field pack dropdown + refresh + save.
        ImGui::BeginChild("##TopToolbar",ImVec2(0.0f,44.0f),false);
        ImGui::AlignTextToFramePadding();
        ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"FRC BananaSim FieldBuilder");
        ImGui::SameLine(0.0f,16.0f);
        ImGui::Text("Field pack:");
        ImGui::SameLine();
        std::string currentLabel="(none found)";
        for(auto&p:packs) if(p.dir==std::filesystem::path(packPath)) currentLabel=p.Label();
        ImGui::SetNextItemWidth(260.0f);
        if(ImGui::BeginCombo("##FieldPackDropdown",currentLabel.c_str())){
            if(packs.empty()) ImGui::TextDisabled("No packs under Resources/Fields");
            for(auto&p:packs){
                bool selected=(p.dir==std::filesystem::path(packPath));
                if(ImGui::Selectable(p.Label().c_str(),selected)){
                    if(p.isImport){
                        // Fusion export folder: import it right now,
                        // then switch to the pack it created.
                        if(state.ImportFusionExport(p.dir,FindFieldsRoot())){
                            CopyPath(packPath,sizeof(packPath),state.packDir);
                            packs=DiscoverFieldPacks(FindFieldsRoot());
                        }
                    }else{
                        CopyPath(packPath,sizeof(packPath),p.dir);
                        state.LoadPack(packPath);
                    }
                }
                if(selected) ImGui::SetItemDefaultFocus();
            }
            ImGui::EndCombo();
        }
        ImGui::SameLine();
        if(ImGui::Button("Refresh")) packs=DiscoverFieldPacks(FindFieldsRoot());
        ImGui::SameLine();
        if(ImGui::Button("Save")){ state.packDir=packPath; state.SavePack(); }
        ImGui::SameLine(0.0f,16.0f);
        ImGui::BeginDisabled(!state.CanUndo());
        if(ImGui::Button("Undo")){ state.Undo(); ui.selection={}; }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::BeginDisabled(!state.CanRedo());
        if(ImGui::Button("Redo")){ state.Redo(); ui.selection={}; }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::TextDisabled("Ctrl+Z / Ctrl+Y");
        ImGui::SameLine(0.0f,16.0f);
        ImGui::TextDisabled("%s",packPath);
        ImGui::EndChild();
        ImGui::Separator();

        // Bounded panels: left | center preview | right editors.
        const float availW=ImGui::GetContentRegionAvail().x;
        const float availH=ImGui::GetContentRegionAvail().y;
        constexpr float splitterW=6.0f;
        leftWidth=std::clamp(leftWidth,260.0f,std::max(260.0f,availW-rightWidth-360.0f));
        rightWidth=std::clamp(rightWidth,320.0f,std::max(320.0f,availW-leftWidth-360.0f));
        const float centerW=std::max(340.0f,availW-leftWidth-rightWidth-2.0f*splitterW-12.0f);

        ImGui::BeginChild("##LeftPanel",ImVec2(leftWidth,availH),true);
        RenderLeftPanel(state,packPath,sizeof(packPath),packs);
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::InvisibleButton("##SplitterLeft",ImVec2(splitterW,availH));
        if(ImGui::IsItemHovered()||ImGui::IsItemActive())
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        if(ImGui::IsItemActive()) leftWidth+=ImGui::GetIO().MouseDelta.x;
        ImGui::SameLine();
        if(lastPackPath!=packPath){ lastPackPath=packPath; preview.camInit=false; }
        ImGui::BeginChild("##CenterPanel",ImVec2(centerW,availH),true,
                          ImGuiWindowFlags_NoScrollbar|ImGuiWindowFlags_NoScrollWithMouse);
        RenderPreview(state,packPath,preview,ui);
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::InvisibleButton("##SplitterRight",ImVec2(splitterW,availH));
        if(ImGui::IsItemHovered()||ImGui::IsItemActive())
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        if(ImGui::IsItemActive()) rightWidth-=ImGui::GetIO().MouseDelta.x;
        ImGui::SameLine();
        ImGui::BeginChild("##RightPanel",ImVec2(0.0f,availH),true);
        RenderEditors(state,preview,ui);
        ImGui::EndChild();

        // Undo/redo shortcuts (not while typing in a text field,
        // where Ctrl+Z is the field's own text undo).
        if(!ImGui::GetIO().WantTextInput&&ImGui::GetIO().KeyCtrl){
            if(ImGui::IsKeyPressed(ImGuiKey_Z,false)){
                if(ImGui::GetIO().KeyShift){ if(state.Redo()) ui.selection={}; }
                else if(state.Undo()) ui.selection={};
            }
            if(ImGui::IsKeyPressed(ImGuiKey_Y,false)&&state.Redo())
                ui.selection={};
        }
        state.ObserveManifestEdit(ImGui::GetTime());
        ImGui::End(); // ##FieldBuilderRoot
        glViewport(0,0,fbWidth,fbHeight);
        glClearColor(0.08f,0.09f,0.11f,1); glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        ImGui::Render(); ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }
    ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown(); ImGui::DestroyContext();
    glfwDestroyWindow(win); glfwTerminate(); return 0;
}
