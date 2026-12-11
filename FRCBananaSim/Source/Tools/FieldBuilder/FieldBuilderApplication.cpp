
// FieldBuilder GUI: season pack manager + collider/zone/spawn/timing
// editors over FieldBuilderState. Zero JSON typing.
#include "Tools/FieldBuilder/FieldBuilderState.h"
#include "Renderer/GlbMeshLoader.h"
#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui/imgui.h>
#include <imgui/backend/imgui_impl_glfw.h>
#include <imgui/backend/imgui_impl_opengl3.h>
#include <cstring>
#include <filesystem>
using namespace FRCBananaSim::Tools::FieldBuilder;
static void InputDouble3(const char* label,double* v){
    ImGui::PushID(label);
    ImGui::InputDouble("x",&v[0]); ImGui::SameLine();
    ImGui::InputDouble("y",&v[1]); ImGui::SameLine();
    ImGui::InputDouble("z",&v[2]);
    ImGui::PopID();
}
int main(int argc,char**argv){
    if(!glfwInit()) return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR,3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR,3);
    glfwWindowHint(GLFW_OPENGL_PROFILE,GLFW_OPENGL_CORE_PROFILE);
    GLFWwindow* win=glfwCreateWindow(1280,800,"BananaSim FieldBuilder",nullptr,nullptr);
    if(!win){ glfwTerminate(); return 1; }
    glfwMakeContextCurrent(win);
    gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);
    IMGUI_CHECKVERSION(); ImGui::CreateContext(); ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(win,true); ImGui_ImplOpenGL3_Init("#version 330 core");
    FieldBuilderState state;
    char packPath[512]="FRCBananaSim/Resources/Fields/REBUILT_2026";
    if(argc>1){
#ifdef _MSC_VER
        strncpy_s(packPath,sizeof(packPath),argv[1],_TRUNCATE);
#else
        std::strncpy(packPath,argv[1],sizeof(packPath)-1);
#endif
    }
    if(argc<=1){
        for(auto cand:{"FRCBananaSim/Resources/Fields/REBUILT_2026",
                       "../FRCBananaSim/Resources/Fields/REBUILT_2026",
                       "../../FRCBananaSim/Resources/Fields/REBUILT_2026",
                       "Resources/Fields/REBUILT_2026"}){
            std::error_code ec;
            if(std::filesystem::exists(std::filesystem::path(cand)/"field.json",ec)){
                std::snprintf(packPath,sizeof(packPath),"%s",cand); break; }
        }
    }
    state.LoadPack(packPath);
    while(!glfwWindowShouldClose(win)){
        glfwPollEvents();
        ImGui_ImplOpenGL3_NewFrame(); ImGui_ImplGlfw_NewFrame(); ImGui::NewFrame();
        auto& m=state.manifest;
        ImGui::Begin("Season Pack");
        ImGui::InputText("Pack dir",packPath,sizeof(packPath));
        if(ImGui::Button("Open")) state.LoadPack(packPath);
        ImGui::SameLine(); if(ImGui::Button("Save")){ state.packDir=packPath; state.SavePack(); }
        if(!state.lastError.empty()) ImGui::TextColored({1,0.4f,0.4f,1},"%s",state.lastError.c_str());
        { char name[128]; std::snprintf(name,sizeof(name),"%s",m.seasonName.c_str());
          if(ImGui::InputText("Season name",name,sizeof(name))) m.seasonName=name; }
        ImGui::InputDouble("Field length (m)",&m.fieldLengthM);
        ImGui::InputDouble("Field width (m)",&m.fieldWidthM);
        { char glb[256]; std::snprintf(glb,sizeof(glb),"%s",m.visualGlb.c_str());
          if(ImGui::InputText("Visual GLB file",glb,sizeof(glb))) m.visualGlb=glb; }
        for(auto&e:state.Validate()) ImGui::TextColored({1,0.7f,0.3f,1},"Validator: %s",e.c_str());
        ImGui::End();
        ImGui::Begin("Colliders");
        for(size_t i=0;i<m.colliders.size();++i){ auto&c=m.colliders[i]; ImGui::PushID((int)i);
            ImGui::Text("%s (%s)",c.name.c_str(),c.shape.c_str());
            InputDouble3("center",&c.centerM.x); InputDouble3("halfExtents",&c.halfExtentsM.x);
            ImGui::InputDouble("yawDeg",&c.yawDeg);
            if(ImGui::Button("Mirror X")) state.MirrorColliderX(i);
            ImGui::SameLine(); if(ImGui::Button("Mirror XY")) state.MirrorColliderXY(i);
            ImGui::PopID(); }
        if(ImGui::Button("Add Box")) m.colliders.push_back({"Collider","Box","polycarbonate",{1,1,0.25},{0.5,0.05,0.25}});
        ImGui::End();
        ImGui::Begin("Scoring Zones");
        for(size_t i=0;i<m.scoringZones.size();++i){ auto&z=m.scoringZones[i]; ImGui::PushID((int)i);
            ImGui::Text("%s %s %s",z.id.c_str(),z.alliance.c_str(),z.type.c_str());
            InputDouble3("center",&z.centerM.x);
            ImGui::InputInt("auto pts",&z.pointsAuto); ImGui::InputInt("teleop pts",&z.pointsTeleop);
            ImGui::InputInt("endgame pts",&z.pointsEndgame);
            ImGui::Checkbox("gatedByTimeline",&z.gatedByTimeline);
            ImGui::Checkbox("requireEntryDirection",&z.requireEntryDirection);
            ImGui::InputDouble("minRobotZHeightM",&z.minRobotZHeightM);
            if(ImGui::Button("Mirror X")) state.MirrorZoneX(i);
            ImGui::PopID(); }
        ImGui::End();
        ImGui::Begin("Pieces & Timing");
        ImGui::Text("Spawns: %zu",m.pieceSpawns.size());
        if(ImGui::Button("Add spawn")&&!m.pieceTypes.empty())
            m.pieceSpawns.push_back({m.pieceTypes[0].id,{m.fieldLengthM/2,m.fieldWidthM/2,0.1}});
        ImGui::InputDouble("autoDurationS",&m.matchTiming.autoDurationS);
        ImGui::InputDouble("postAutoGraceS",&m.matchTiming.postAutoGraceS);
        ImGui::InputDouble("teleopDurationS",&m.matchTiming.teleopDurationS);
        for(auto&[k,v]:m.allianceStations){ ImGui::Text("%s",k.c_str());
            ImGui::InputDouble("xM",&v.xM); ImGui::InputDouble("yM",&v.yM);
            ImGui::InputDouble("headingDeg",&v.headingDeg); }
        ImGui::End();
        int w,h; glfwGetFramebufferSize(win,&w,&h); glViewport(0,0,w,h);
        glClearColor(0.08f,0.09f,0.11f,1); glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        ImGui::Render(); ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(win);
    }
    ImGui_ImplOpenGL3_Shutdown(); ImGui_ImplGlfw_Shutdown(); ImGui::DestroyContext();
    glfwDestroyWindow(win); glfwTerminate(); return 0;
}
