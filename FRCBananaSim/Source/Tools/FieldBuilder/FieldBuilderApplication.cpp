// FieldBuilder GUI: season pack manager + collider/zone/spawn/timing
// editors over FieldBuilderState. Zero JSON typing.
//
// Layout matches Sidecar Configurator / CalibrationConfigurator: one
// fullscreen root window, top toolbar (field pack dropdown), fixed
// left panel (import + season settings), center field preview, right
// panel with editor tabs. No free-floating draggable windows.
#include "Tools/FieldBuilder/FieldBuilderState.h"
#include "Renderer/GlbMeshLoader.h"
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <imgui/backend/imgui_impl_glfw.h>
#include <imgui/backend/imgui_impl_opengl3.h>
#include <algorithm>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>
using namespace FRCBananaSim::Tools::FieldBuilder;

static void InputDouble3(const char* label,double* v){
    ImGui::PushID(label);
    ImGui::InputDouble("x",&v[0]); ImGui::SameLine();
    ImGui::InputDouble("y",&v[1]); ImGui::SameLine();
    ImGui::InputDouble("z",&v[2]);
    ImGui::PopID();
}
static void CopyPath(char* dst,size_t cap,const std::filesystem::path& p){
    std::snprintf(dst,cap,"%s",p.string().c_str());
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
    if(!state.lastError.empty()) ImGui::TextColored({1,0.4f,0.4f,1},"%s",state.lastError.c_str());
    ImGui::Separator();
    { char name[128]; std::snprintf(name,sizeof(name),"%s",m.seasonName.c_str());
      if(ImGui::InputText("Season name",name,sizeof(name))) m.seasonName=name; }
    ImGui::InputDouble("Field length (m)",&m.fieldLengthM);
    ImGui::InputDouble("Field width (m)",&m.fieldWidthM);
    { char glb[256]; std::snprintf(glb,sizeof(glb),"%s",m.visualGlb.c_str());
      if(ImGui::InputText("Visual GLB file",glb,sizeof(glb))) m.visualGlb=glb; }
    for(auto&e:state.Validate()) ImGui::TextColored({1,0.7f,0.3f,1},"Validator: %s",e.c_str());
}

// Center panel: top-down primitive preview, scaled to fit.
static void RenderPreview(FieldBuilderState& state,const char* packPath){
    auto& m=state.manifest;
    ImGui::TextColored({0.95f,0.85f,0.30f,1.0f},"Field Preview");
    ImGui::Separator();
    if(m.fieldLengthM<=0||m.fieldWidthM<=0){
        ImGui::TextWrapped("No field loaded. Pick a pack from the dropdown at the top.");
        return;
    }
    ImVec2 avail=ImGui::GetContentRegionAvail();
    float scale=std::min(avail.x/(float)m.fieldLengthM,
                         (avail.y-30.0f)/(float)m.fieldWidthM);
    float pw=std::max(50.0f,(float)m.fieldLengthM*scale);
    float ph=std::max(50.0f,(float)m.fieldWidthM*scale);
    ImVec2 o=ImGui::GetCursorScreenPos();
    auto* dl=ImGui::GetWindowDrawList();
    auto X=[&](double x){ return o.x+(float)(x/m.fieldLengthM)*pw; };
    auto Y=[&](double y){ return o.y+ph-(float)(y/m.fieldWidthM)*ph; };
    dl->AddRectFilled(o,{o.x+pw,o.y+ph},IM_COL32(30,90,40,255));
    dl->AddRect(o,{o.x+pw,o.y+ph},IM_COL32(255,255,255,255));
    dl->AddLine({X(m.fieldLengthM/2),o.y},{X(m.fieldLengthM/2),o.y+ph},IM_COL32(255,255,255,160));
    for(auto&c:m.colliders)
        dl->AddRectFilled({X(c.centerM.x-c.halfExtentsM.x),Y(c.centerM.y+c.halfExtentsM.y)},
                          {X(c.centerM.x+c.halfExtentsM.x),Y(c.centerM.y-c.halfExtentsM.y)},
                          IM_COL32(180,180,190,220));
    for(auto&z:m.scoringZones){
        ImU32 col=z.alliance=="Red"?IM_COL32(220,60,60,200):IM_COL32(60,90,230,200);
        if(z.radiusM>0) dl->AddCircleFilled({X(z.centerM.x),Y(z.centerM.y)},
            (float)(z.radiusM/m.fieldLengthM)*pw,col);
        else dl->AddRectFilled({X(z.centerM.x-z.halfExtentsM.x),Y(z.centerM.y+z.halfExtentsM.y)},
            {X(z.centerM.x+z.halfExtentsM.x),Y(z.centerM.y-z.halfExtentsM.y)},col);
        dl->AddText({X(z.centerM.x)+4,Y(z.centerM.y)-6},IM_COL32(255,255,255,255),z.id.c_str());
    }
    for(auto&sp:m.pieceSpawns)
        dl->AddCircleFilled({X(sp.positionM.x),Y(sp.positionM.y)},4,IM_COL32(255,200,40,255));
    for(auto&[k,v]:m.allianceStations){
        dl->AddCircleFilled({X(v.xM),Y(v.yM)},5,IM_COL32(255,255,255,255));
        dl->AddText({X(v.xM)+6,Y(v.yM)-6},IM_COL32(255,255,255,255),k.c_str());
    }
    ImGui::Dummy({pw,ph});
    std::error_code ec;
    bool hasGlb=!m.visualGlb.empty()&&std::filesystem::exists(
        std::filesystem::path(packPath)/m.visualGlb,ec);
    ImGui::Text(hasGlb?"visual.glb present (primitive preview above)":
                        "no visual.glb - primitive preview");
}

// Right panel: editors in tabs.
static void RenderEditors(FieldBuilderState& state){
    auto& m=state.manifest;
    if(!ImGui::BeginTabBar("##FieldEditors")) return;
    if(ImGui::BeginTabItem("Colliders")){
        for(size_t i=0;i<m.colliders.size();++i){ auto&c=m.colliders[i]; ImGui::PushID((int)i);
            ImGui::Text("%s (%s)",c.name.c_str(),c.shape.c_str());
            InputDouble3("center",&c.centerM.x); InputDouble3("halfExtents",&c.halfExtentsM.x);
            ImGui::InputDouble("yawDeg",&c.yawDeg);
            { char nm[128]; std::snprintf(nm,sizeof(nm),"%s",c.name.c_str());
              if(ImGui::InputText("name",nm,sizeof(nm))) c.name=nm; }
            if(ImGui::Button("Mirror X")) state.MirrorColliderX(i);
            ImGui::SameLine(); if(ImGui::Button("Mirror XY")) state.MirrorColliderXY(i);
            ImGui::SameLine(); if(ImGui::Button("Delete")){
                m.colliders.erase(m.colliders.begin()+i); ImGui::PopID(); break; }
            ImGui::Separator();
            ImGui::PopID(); }
        if(ImGui::Button("Add Box")) m.colliders.push_back({"Collider","Box","polycarbonate",{1,1,0.25},{0.5,0.05,0.25}});
        ImGui::EndTabItem();
    }
    if(ImGui::BeginTabItem("Scoring Zones")){
        for(size_t i=0;i<m.scoringZones.size();++i){ auto&z=m.scoringZones[i]; ImGui::PushID((int)i);
            ImGui::Text("%s %s %s",z.id.c_str(),z.alliance.c_str(),z.type.c_str());
            InputDouble3("center",&z.centerM.x);
            ImGui::InputInt("auto pts",&z.pointsAuto); ImGui::InputInt("teleop pts",&z.pointsTeleop);
            ImGui::InputInt("endgame pts",&z.pointsEndgame);
            ImGui::Checkbox("gatedByTimeline",&z.gatedByTimeline);
            ImGui::Checkbox("requireEntryDirection",&z.requireEntryDirection);
            ImGui::InputDouble("minRobotZHeightM",&z.minRobotZHeightM);
            { char nm[128]; std::snprintf(nm,sizeof(nm),"%s",z.id.c_str());
              if(ImGui::InputText("id",nm,sizeof(nm))) z.id=nm; }
            if(ImGui::Button("Mirror X")) state.MirrorZoneX(i);
            ImGui::SameLine(); if(ImGui::Button("Delete")){
                m.scoringZones.erase(m.scoringZones.begin()+i); ImGui::PopID(); break; }
            ImGui::Separator();
            ImGui::PopID(); }
        if(ImGui::Button("Add Zone")){ FRCBananaSim::Field::ScoringZone z;
            z.id="zone"; z.alliance="Blue"; z.type="PieceEntersZone"; z.shape="Box";
            z.centerM={m.fieldLengthM/2,m.fieldWidthM/2,1}; m.scoringZones.push_back(z); }
        ImGui::EndTabItem();
    }
    if(ImGui::BeginTabItem("Pieces & Timing")){
        ImGui::Text("Spawns: %zu (seeded - edit positions)",m.pieceSpawns.size());
        for(size_t i=0;i<m.pieceSpawns.size();++i){ ImGui::PushID((int)i);
            InputDouble3("spawn",&m.pieceSpawns[i].positionM.x);
            if(ImGui::Button("Delete spawn")){
                m.pieceSpawns.erase(m.pieceSpawns.begin()+i); ImGui::PopID(); break; }
            ImGui::PopID(); }
        for(size_t i=0;i<m.pieceTypes.size();++i){ auto&t=m.pieceTypes[i];
            ImGui::PushID(1000+(int)i); ImGui::Text("Piece %s",t.id.c_str());
            ImGui::InputDouble("diameterM",&t.diameterM);
            ImGui::InputDouble("massKg",&t.massKg);
            ImGui::InputDouble("friction",&t.friction);
            ImGui::InputDouble("restitution",&t.restitution); ImGui::PopID(); }
        if(ImGui::Button("Add spawn")&&!m.pieceTypes.empty())
            m.pieceSpawns.push_back({m.pieceTypes[0].id,{m.fieldLengthM/2,m.fieldWidthM/2,0.1}});
        ImGui::Separator();
        ImGui::InputDouble("autoDurationS",&m.matchTiming.autoDurationS);
        ImGui::InputDouble("postAutoGraceS",&m.matchTiming.postAutoGraceS);
        ImGui::InputDouble("teleopDurationS",&m.matchTiming.teleopDurationS);
        ImGui::Separator();
        ImGui::Text("Alliance stations");
        for(auto&[k,v]:m.allianceStations){ ImGui::PushID(k.c_str());
            ImGui::Text("%s",k.c_str());
            ImGui::InputDouble("xM",&v.xM); ImGui::InputDouble("yM",&v.yM);
            ImGui::InputDouble("headingDeg",&v.headingDeg); ImGui::PopID(); }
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
        // Default to the first discovered pack (REBUILT_2026 sorts first
        // among current packs); dropdown switches from there.
        CopyPath(packPath,sizeof(packPath),packs[0].dir);
        for(auto&p:packs) if(p.name=="REBUILT_2026") CopyPath(packPath,sizeof(packPath),p.dir);
    }else{
        CopyPath(packPath,sizeof(packPath),FindFieldsRoot()/"REBUILT_2026");
    }
    state.LoadPack(packPath);
    float leftWidth=340.0f, rightWidth=420.0f;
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
        for(auto&p:packs) if(p.dir==std::filesystem::path(packPath)) currentLabel=p.name;
        ImGui::SetNextItemWidth(260.0f);
        if(ImGui::BeginCombo("##FieldPackDropdown",currentLabel.c_str())){
            if(packs.empty()) ImGui::TextDisabled("No packs under Resources/Fields");
            for(auto&p:packs){
                bool selected=(p.dir==std::filesystem::path(packPath));
                if(ImGui::Selectable(p.name.c_str(),selected)){
                    CopyPath(packPath,sizeof(packPath),p.dir);
                    state.LoadPack(packPath);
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
        ImGui::BeginChild("##CenterPanel",ImVec2(centerW,availH),true);
        RenderPreview(state,packPath);
        ImGui::EndChild();
        ImGui::SameLine();
        ImGui::InvisibleButton("##SplitterRight",ImVec2(splitterW,availH));
        if(ImGui::IsItemHovered()||ImGui::IsItemActive())
            ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        if(ImGui::IsItemActive()) rightWidth-=ImGui::GetIO().MouseDelta.x;
        ImGui::SameLine();
        ImGui::BeginChild("##RightPanel",ImVec2(0.0f,availH),true);
        RenderEditors(state);
        ImGui::EndChild();

        ImGui::End(); // ##FieldBuilderRoot
        glViewport(0,0,fbWidth,fbHeight);
        glClearColor(0.08f,0.09f,0.11f,1); glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        ImGui::Render(); ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }
    ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown(); ImGui::DestroyContext();
    glfwDestroyWindow(win); glfwTerminate(); return 0;
}
