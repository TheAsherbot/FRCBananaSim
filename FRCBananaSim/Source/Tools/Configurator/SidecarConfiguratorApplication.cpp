/** *
@file SidecarConfiguratorApplication.cpp
 * @brief Standalone Dear ImGui application for the FRC Sidecar Configurator & CAD Ingestion Suite.
 */

#include <glad/glad.h>
#include <GLFW/glfw3.h>

#include <imgui/imgui.h>
#include <imgui/backend/imgui_impl_glfw.h>
#include <imgui/backend/imgui_impl_opengl3.h>

#include <fstream>
#include <functional>
#include <filesystem>
#include <iostream>

#include "Tools/Configurator/ConfiguratorState.h"
#include "Tools/Configurator/Panels/CADHierarchyPanel.h"
#include "Tools/Configurator/Panels/CADViewportPanel.h"
#include "Tools/Configurator/Panels/InspectorPanel.h"
#include "Tools/Configurator/Panels/LinterPanel.h"
#include "Tools/Configurator/Panels/ConfiguratorWidgets.h"
#include <nlohmann/json.hpp>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifdef APIENTRY
#undef APIENTRY
#endif
#include <windows.h>
#include <shlobj.h>

static int CALLBACK BrowseCallbackProc(HWND hwnd, UINT uMsg, LPARAM lParam, LPARAM lpData)
{
    if (uMsg == BFFM_INITIALIZED && lpData != 0)
    {
        SendMessageA(hwnd, BFFM_SETSELECTIONA, TRUE, lpData);
    }
    return 0;
}

static std::string ShowBrowseFolderDialog(const std::string& defaultDir = "")
{
    std::string result;
    BROWSEINFOA bi = { 0 };
    bi.lpszTitle = "Select CAD Robot Folder (containing manifest.json)";
    bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE;
    if (!defaultDir.empty() && std::filesystem::exists(defaultDir))
    {
        bi.lpfn = BrowseCallbackProc;
        bi.lParam = reinterpret_cast<LPARAM>(defaultDir.c_str());
    }
    LPITEMIDLIST pidl = SHBrowseForFolderA(&bi);
    if (pidl != nullptr)
    {
        char path[MAX_PATH];
        if (SHGetPathFromIDListA(pidl, path))
        {
            result = path;
        }
        CoTaskMemFree(pidl);
    }
    return result;
}
#endif

#include <filesystem>
#include <iostream>

using namespace FRCBananaSim::Tools::Configurator;

int main(int argc, char* argv[])
{
    // 1. Initialize GLFW
    if (!glfwInit())
    {
        std::cerr << "Failed to initialize GLFW\n";
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);

    GLFWwindow* window = glfwCreateWindow(1600, 920, "FRC Banana Simulator — Sidecar Configurator & CAD Ingestion Suite", nullptr, nullptr);
    if (!window)
    {
        std::cerr << "Failed to create GLFW window\n";
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1); // Enable VSync

    // 2. Initialize GLAD
    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)))
    {
        std::cerr << "Failed to initialize GLAD\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    // 3. Initialize Dear ImGui
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;

    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 4.0f;
    style.FrameRounding = 3.0f;
    style.GrabRounding = 3.0f;
    style.Colors[ImGuiCol_WindowBg] = ImVec4(0.12f, 0.12f, 0.14f, 1.0f);
    style.Colors[ImGuiCol_ChildBg] = ImVec4(0.15f, 0.15f, 0.18f, 1.0f);
    style.Colors[ImGuiCol_Header] = ImVec4(0.24f, 0.28f, 0.38f, 1.0f);
    style.Colors[ImGuiCol_HeaderHovered] = ImVec4(0.30f, 0.36f, 0.48f, 1.0f);
    style.Colors[ImGuiCol_Button] = ImVec4(0.22f, 0.28f, 0.40f, 1.0f);
    style.Colors[ImGuiCol_ButtonHovered] = ImVec4(0.28f, 0.36f, 0.52f, 1.0f);

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    // 4. Instantiate Application State & Panels
    ConfiguratorState state;
    CADHierarchyPanel hierarchyPanel;
    CADViewportPanel viewportPanel;
    InspectorPanel inspectorPanel;
    LinterPanel linterPanel;

    // Panel Dimensions & Splitter State
    constexpr float kDefaultHierarchyWidth = 340.0f;
    constexpr float kDefaultInspectorWidth = 490.0f;
    constexpr float kDefaultBottomHeight = 150.0f;

    float hierarchyWidth = kDefaultHierarchyWidth;
    float inspectorWidth = kDefaultInspectorWidth;
    float bottomHeight = kDefaultBottomHeight;

    std::string settingsPath = "FRCBananaSim/Resources/Config/configurator_settings.json";
    if (!std::filesystem::exists(settingsPath))
    {
        settingsPath = "../FRCBananaSim/Resources/Config/configurator_settings.json";
    }
    if (!std::filesystem::exists(settingsPath))
    {
        settingsPath = "../../FRCBananaSim/Resources/Config/configurator_settings.json";
    }
    if (std::filesystem::exists(settingsPath))
    {
        try
        {
            std::ifstream sf(settingsPath);
            if (sf.is_open())
            {
                nlohmann::json sj;
                sf >> sj;
                if (sj.contains("hierarchyWidth")) hierarchyWidth = sj["hierarchyWidth"].get<float>();
                if (sj.contains("inspectorWidth")) inspectorWidth = sj["inspectorWidth"].get<float>();
                if (sj.contains("bottomHeight")) bottomHeight = sj["bottomHeight"].get<float>();
            }
        }
        catch (...) {}
    }

    auto savePanelSizes = [&]() {
        try
        {
            nlohmann::json sj;
            if (std::filesystem::exists(settingsPath))
            {
                std::ifstream sf(settingsPath);
                if (sf.is_open()) sf >> sj;
            }
            sj["hierarchyWidth"] = hierarchyWidth;
            sj["inspectorWidth"] = inspectorWidth;
            sj["bottomHeight"] = bottomHeight;
            std::ofstream sf(settingsPath);
            if (sf.is_open()) sf << sj.dump(2);
        }
        catch (...) {}
    };

    // Buffer for folder opening
    char folderPathBuf[512] = "FRCBananaSim/Resources/Robots/Reference2026";

    // Discover available robot folders in Resources/Robots
    std::string robotsDir = "FRCBananaSim/Resources/Robots";
    if (!std::filesystem::exists(robotsDir))
    {
        robotsDir = "../FRCBananaSim/Resources/Robots";
    }
    if (!std::filesystem::exists(robotsDir))
    {
        robotsDir = "../../FRCBananaSim/Resources/Robots";
    }

    std::vector<std::pair<std::string, std::string>> availableRobots;
    if (std::filesystem::exists(robotsDir))
    {
        for (const auto& entry : std::filesystem::directory_iterator(robotsDir))
        {
            if (entry.is_directory() && std::filesystem::exists(entry.path() / "manifest.json"))
            {
                availableRobots.push_back({ entry.path().filename().string(), ConfiguratorState::ResolveRobotPath(entry.path().string()) });
            }
        }
    }

    // Parse optional CLI launch arguments (--folder, --robot, --manifest, --sidecar, --no-swerve)
    std::string cliFolderArg;
    std::string cliManifestArg;
    std::string cliSidecarArg;
    bool cliNoSwerve = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i] ? argv[i] : "";
        auto nextVal = [&](std::string& out) {
            if (i + 1 < argc && argv[i + 1]) out = argv[++i];
        };
        if (arg == "--folder" || arg == "--robot") nextVal(cliFolderArg);
        else if (arg.rfind("--folder=", 0) == 0) cliFolderArg = arg.substr(9);
        else if (arg.rfind("--robot=", 0) == 0) cliFolderArg = arg.substr(8);
        else if (arg == "--manifest") nextVal(cliManifestArg);
        else if (arg.rfind("--manifest=", 0) == 0) cliManifestArg = arg.substr(11);
        else if (arg == "--sidecar") nextVal(cliSidecarArg);
        else if (arg.rfind("--sidecar=", 0) == 0) cliSidecarArg = arg.substr(10);
        else if (arg == "--no-swerve") cliNoSwerve = true;
    }

    // Load recent robots history (persisted in configurator_settings.json)
    std::vector<std::string> recentRobots = ConfiguratorState::GetRecentRobots();

    int selectedRobotIndex = 0;
    std::string initialRobotPath;
    if (!recentRobots.empty())
    {
        initialRobotPath = recentRobots[0];
    }
    else
    {
        for (size_t i = 0; i < availableRobots.size(); ++i)
        {
            if (availableRobots[i].first == "Reference2026")
            {
                selectedRobotIndex = static_cast<int>(i);
                initialRobotPath = availableRobots[i].second;
                break;
            }
        }
        if (initialRobotPath.empty() && !availableRobots.empty())
        {
            initialRobotPath = availableRobots[0].second;
        }
    }

    std::string pendingDestructiveAction;
    std::string pendingOpenPath;
    std::function<void(const std::string&, bool)> openRobotImpl;
    auto openRobot = [&](const std::string& path, bool updateRecents = true) {
        if (path.empty()) return;
        if (updateRecents && state.IsSidecarDirty())
        {
            pendingDestructiveAction = "open";
            pendingOpenPath = path;
            return; // modal opened in toolbar render below
        }
        openRobotImpl(path, updateRecents);
    };
    openRobotImpl = [&](const std::string& path, bool updateRecents) {
        bool loaded = state.LoadCADFolder(path);
        if (!loaded) return;

        std::snprintf(folderPathBuf, sizeof(folderPathBuf), "%s", state.cadFolderPath.c_str());

        // Update MRU and persist
        if (updateRecents)
        {
            ConfiguratorState::AddRecentRobot(state.cadFolderPath);
            recentRobots = ConfiguratorState::GetRecentRobots();
        }

        // Sync selectedRobotIndex with availableRobots if matching
        for (size_t i = 0; i < availableRobots.size(); ++i)
        {
            if (ConfiguratorState::ArePathsEquivalent(availableRobots[i].second, state.cadFolderPath) || availableRobots[i].first == path)
            {
                selectedRobotIndex = static_cast<int>(i);
                break;
            }
        }
    };

    // Auto-load CLI target or initial robot if available (without re-ordering recents on passive startup)
    if (!cliFolderArg.empty())
    {
        openRobot(ConfiguratorState::ResolveRobotPath(cliFolderArg), true);
        if (cliNoSwerve && state.isCadLoaded && !state.isSidecarLoaded && !state.sidecarLoadFailed)
        {
            state.AutoGenerateStarterSidecar(false);
        }
    }
    else if (!cliManifestArg.empty())
    {
        if (state.LoadManifest(cliManifestArg))
        {
            if (!cliSidecarArg.empty()) state.LoadSidecar(cliSidecarArg);
            else if (cliNoSwerve) state.AutoGenerateStarterSidecar(false);
        }
    }
    else if (!initialRobotPath.empty())
    {
        openRobot(initialRobotPath, false);
    }
    if (!state.isCadLoaded && !availableRobots.empty())
    {
        openRobot(availableRobots[selectedRobotIndex].second, false);
    }

    // Unsaved-changes confirmation for destructive actions.
    auto requestDestructive = [&](const std::string& action, const std::string& openPath = "") {
        if (state.IsSidecarDirty())
        {
            pendingDestructiveAction = action;
            pendingOpenPath = openPath;
            ImGui::OpenPopup("Discard unsaved sidecar changes?");
            return false;
        }
        return true;
    };

    // 5. Main Application Loop
    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();

        // Window close (title-bar X, Alt+F4, ...) only sets GLFW's
        // should-close flag; it does not go through the in-app destructive
        // actions above. Cancel the close while the sidecar is dirty and
        // route it through the same discard-confirm modal instead. When
        // clean the flag is left set and the loop exits after this frame.
        // An already-pending destructive action keeps its modal; the close
        // is still cancelled and can be retried once that resolves.
        if (glfwWindowShouldClose(window) && state.IsSidecarDirty())
        {
            glfwSetWindowShouldClose(window, GLFW_FALSE);
            if (pendingDestructiveAction.empty())
            {
                pendingDestructiveAction = "close";
                pendingOpenPath.clear();
            }
        }

        state.ClearHoverState();

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        int fbWidth = 0, fbHeight = 0;
        glfwGetFramebufferSize(window, &fbWidth, &fbHeight);

        // Fill entire screen with root dock frame
        ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
        ImGui::SetNextWindowSize(ImVec2(static_cast<float>(fbWidth), static_cast<float>(fbHeight)));
        ImGuiWindowFlags rootFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus |
            ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;

        ImGui::Begin("RootConfiguratorWindow", nullptr, rootFlags);
        ImGui::SetScrollY(0.0f);

        // -------------------------------------------------------------
        // A. Top Toolbar (Height ~ 44px)
        // -------------------------------------------------------------
        ImGui::BeginChild("TopToolbar", ImVec2(0.0f, 44.0f), false);
        ImGui::AlignTextToFramePadding();
        ImGui::Text("CAD Folder:");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(240.0f);
        if (ImGui::InputText("##FolderPath", folderPathBuf, sizeof(folderPathBuf), ImGuiInputTextFlags_EnterReturnsTrue))
        {
            openRobot(folderPathBuf, true);
        }
        ImGui::SameLine();
        if (ImGui::Button("Open"))
        {
            openRobot(folderPathBuf, true);
        }
#ifdef _WIN32
        ImGui::SameLine();
        if (ImGui::Button("Browse..."))
        {
            std::string startDir = !robotsDir.empty() && std::filesystem::exists(robotsDir) ?
                std::filesystem::canonical(robotsDir).string() : "";
            std::string picked = ShowBrowseFolderDialog(startDir);
            if (!picked.empty())
            {
                openRobot(picked, true);
            }
        }
#endif

        if (!recentRobots.empty())
        {
            ImGui::SameLine(0.0f, 12.0f);
            ImGui::Text("Recent:");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(170.0f);

            int selectedRecentIndex = -1;
            std::vector<std::string> recentDisplayLabels;
            std::vector<const char*> recentItems;

            for (size_t i = 0; i < recentRobots.size(); ++i)
            {
                std::filesystem::path p(recentRobots[i]);
                std::string stem = p.filename().string();
                if (stem.empty()) stem = p.string();
                recentDisplayLabels.push_back(std::to_string(i + 1) + ". " + stem);
                if (ConfiguratorState::ArePathsEquivalent(recentRobots[i], folderPathBuf))
                {
                    selectedRecentIndex = static_cast<int>(i);
                }
            }
            for (const auto& lbl : recentDisplayLabels)
            {
                recentItems.push_back(lbl.c_str());
            }

            const char* previewText = (selectedRecentIndex >= 0) ? recentItems[selectedRecentIndex] : "Select Recent...";
            std::string recentToOpen;
            if (ImGui::BeginCombo("##RecentRobotsCombo", previewText))
            {
                for (int i = 0; i < static_cast<int>(recentItems.size()); ++i)
                {
                    const bool isSelected = (selectedRecentIndex == i);
                    if (ImGui::Selectable(recentItems[i], isSelected))
                    {
                        recentToOpen = recentRobots[i];
                    }
                    if (ImGui::IsItemHovered())
                    {
                        ImGui::SetTooltip("%s", recentRobots[i].c_str());
                    }
                    if (isSelected)
                    {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }
            if (!recentToOpen.empty())
            {
                openRobot(recentToOpen, true);
            }
            if (ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("Quickly switch between the last 3 opened robot folders without typing.");
            }
        }

        if (!availableRobots.empty())
        {
            ImGui::SameLine(0.0f, 12.0f);
            ImGui::Text("Samples:");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(140.0f);
            std::vector<const char*> robotNames;
            for (const auto& r : availableRobots)
            {
                robotNames.push_back(r.first.c_str());
            }
            if (ImGui::Combo("##PresetRobots", &selectedRobotIndex, robotNames.data(), static_cast<int>(robotNames.size())))
            {
                const auto& chosen = availableRobots[selectedRobotIndex];
                openRobot(chosen.second, true);
            }
            if (ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("Included sample CAD assemblies in Resources/Robots");
            }
        }

        ImGui::SameLine(0.0f, 12.0f);
        if (ImGui::Button("Camera Settings"))
        {
            viewportPanel.OpenCameraSettings();
        }
        ImGui::SameLine();
        if (ImGui::Button("Auto-Generate Starter"))
        {
            if (requestDestructive("autogenerate")) state.AutoGenerateStarterSidecar(true);
        }
        ImGui::SameLine();
        if (ImGui::Button("Auto-Generate Mech-Only"))
        {
            if (requestDestructive("autogenerate_mech_only")) state.AutoGenerateStarterSidecar(false);
        }
        ImGui::SameLine();
        if (ImGui::Button(state.IsSidecarDirty() ? "Save sidecar.json *" : "Save sidecar.json"))
        {
            state.SaveSidecar();
        }
        if (state.sidecarLoadFailed)
        {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                "sidecar failed to load: save over it is blocked");
        }
        else if (state.IsSidecarDirty())
        {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.4f, 1.0f), "unsaved changes");
        }
        ImGui::SameLine();
        if (ImGui::Button("Clear"))
        {
            if (requestDestructive("clear")) state.Clear();
        }

        // Open-robot and window-close requests while dirty land here
        // (openRobot and the close intercept above defer them).
        if (pendingDestructiveAction == "open" || pendingDestructiveAction == "close")
        {
            ImGui::OpenPopup("Discard unsaved sidecar changes?");
        }
        if (ImGui::BeginPopupModal("Discard unsaved sidecar changes?", nullptr,
                ImGuiWindowFlags_AlwaysAutoResize))
        {
            ImGui::Text("The sidecar has unsaved changes. Discard them?");
            if (ImGui::Button(pendingDestructiveAction == "close"
                    ? "Discard and close" : "Discard and continue"))
            {
                std::string action = pendingDestructiveAction;
                std::string openPath = pendingOpenPath;
                pendingDestructiveAction.clear();
                pendingOpenPath.clear();
                ImGui::CloseCurrentPopup();
                if (action == "clear") state.Clear();
                else if (action == "autogenerate") state.AutoGenerateStarterSidecar(true);
                else if (action == "autogenerate_mech_only") state.AutoGenerateStarterSidecar(false);
                else if (action == "open") openRobotImpl(openPath, true);
                else if (action == "close") glfwSetWindowShouldClose(window, GLFW_TRUE);
            }
            ImGui::SameLine();
            if (ImGui::Button("Keep editing"))
            {
                pendingDestructiveAction.clear();
                pendingOpenPath.clear();
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }

        ImGui::EndChild();
        ImGui::Separator();

        // -------------------------------------------------------------
        // B. Main Middle Area (3 Columns + 2 Draggable Vertical Splitters)
        // -------------------------------------------------------------
        constexpr float splitterThickness = 6.0f;
        float spacing = ImGui::GetStyle().ItemSpacing.x;
        float ySpacing = ImGui::GetStyle().ItemSpacing.y;

        float topH = 44.0f + ySpacing + 1.0f + ySpacing;
        float totalAvailH = static_cast<float>(fbHeight) - topH;
        float maxBottomH = std::max(60.0f, totalAvailH - 180.0f);
        bottomHeight = std::clamp(bottomHeight, 60.0f, maxBottomH);

        float middleHeight = totalAvailH - bottomHeight - splitterThickness - (2.0f * ySpacing);
        if (middleHeight < 150.0f) middleHeight = 150.0f;

        float totalAvailWidth = ImGui::GetContentRegionAvail().x;
        float minHierarchyW = 180.0f;
        float minInspectorW = 280.0f;
        float minViewportW = 200.0f;

        float maxHierarchyW = std::max(minHierarchyW, totalAvailWidth - minInspectorW - minViewportW - (2.0f * splitterThickness) - (4.0f * spacing));
        hierarchyWidth = std::clamp(hierarchyWidth, minHierarchyW, maxHierarchyW);

        float maxInspectorW = std::max(minInspectorW, totalAvailWidth - hierarchyWidth - minViewportW - (2.0f * splitterThickness) - (4.0f * spacing));
        inspectorWidth = std::clamp(inspectorWidth, minInspectorW, maxInspectorW);

        float viewportWidth = totalAvailWidth - hierarchyWidth - inspectorWidth - (2.0f * splitterThickness) - (4.0f * spacing);
        if (viewportWidth < minViewportW)
        {
            viewportWidth = minViewportW;
            inspectorWidth = std::max(minInspectorW, totalAvailWidth - hierarchyWidth - viewportWidth - (2.0f * splitterThickness) - (4.0f * spacing));
        }

        // 1. Left Column: CAD Hierarchy
        ImGui::BeginChild("HierarchyChild", ImVec2(hierarchyWidth, middleHeight), true);
        hierarchyPanel.Render(state);
        ImGui::EndChild();

        ImGui::SameLine(0.0f, spacing);

        // Splitter 1: Hierarchy <-> Viewport
        if (Splitter("##SplitterHV", true, splitterThickness, &hierarchyWidth,
            minHierarchyW, maxHierarchyW, kDefaultHierarchyWidth, false, middleHeight))
        {
            savePanelSizes();
        }

        ImGui::SameLine(0.0f, spacing);

        // 2. Middle Column: 3D CAD Preview Viewport
        ImGui::BeginChild("ViewportChild", ImVec2(viewportWidth, middleHeight), true);
        viewportPanel.Render(state);
        ImGui::EndChild();

        ImGui::SameLine(0.0f, spacing);

        // Splitter 2: Viewport <-> Inspector (Invert delta: dragging left widens inspector out!)
        if (Splitter("##SplitterVI", true, splitterThickness, &inspectorWidth,
            minInspectorW, maxInspectorW, kDefaultInspectorWidth, true, middleHeight))
        {
            savePanelSizes();
        }

        ImGui::SameLine(0.0f, spacing);

        // 3. Right Column: Subsystem Inspector
        ImGui::BeginChild("InspectorChild", ImVec2(0.0f, middleHeight), true);
        inspectorPanel.Render(state);
        ImGui::EndChild();

        // -------------------------------------------------------------
        // Horizontal Splitter: Middle Area <-> Bottom Linter
        // -------------------------------------------------------------
        if (Splitter("##SplitterMB", false, splitterThickness, &bottomHeight,
            60.0f, maxBottomH, kDefaultBottomHeight, true))
        {
            savePanelSizes();
        }

        // -------------------------------------------------------------
        // C. Bottom Dock: Diagnostics & Schema Linter
        // -------------------------------------------------------------
        ImGui::BeginChild("LinterChild", ImVec2(0.0f, ImGui::GetContentRegionAvail().y), true);
        linterPanel.Render(state);
        ImGui::EndChild();

        ImGui::End(); // RootConfiguratorWindow

        // 6. Presentation
        ImGui::Render();
        glViewport(0, 0, fbWidth, fbHeight);
        glClearColor(0.10f, 0.10f, 0.12f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        glfwSwapBuffers(window);
    }

    // 7. Cleanup
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
