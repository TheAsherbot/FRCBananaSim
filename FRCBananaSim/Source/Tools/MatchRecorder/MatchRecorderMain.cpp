/**
 * @file MatchRecorderMain.cpp
 * @brief Entry point and headless smoke test for MatchRecorder.
 */

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <implot.h>
#include "backend/imgui_impl_glfw.h"
#include "backend/imgui_impl_opengl3.h"

#include "MatchRecorderApp.h"
#include "Recording/RecordingStore.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>

namespace
{
    void GlfwErrorCallback(int error, const char* description)
    {
        std::fprintf(stderr, "GLFW error (%d): %s\n", error, description ? description : "(null)");
    }

    int RunSmokeTest()
    {
        IMGUI_CHECKVERSION();
        ImGuiContext* imguiCtx = ImGui::CreateContext();
        ImPlotContext* implotCtx = ImPlot::CreateContext();
        if (!imguiCtx || !implotCtx)
        {
            std::fprintf(stderr, "MatchRecorder smoke test failed: ImGui/ImPlot init failed.\n");
            if (implotCtx) ImPlot::DestroyContext(implotCtx);
            if (imguiCtx) ImGui::DestroyContext(imguiCtx);
            return 1;
        }

        {
            FRCBananaSim::Tools::MatchRecorder::MatchRecorderApp app;
            auto& session = app.GetSession();

            FRCBananaSim::Recording::RecordingSchema schema;
            schema.robotName = "SmokeBot";
            schema.hash = 0x12345678u;
            schema.bootId = 1u;
            schema.hasPose = true;
            schema.mechanisms.push_back({ "Battery", "battery", { { "vbat", "V" } } });
            session.SetSchema(schema);
            session.SetUtcNowOverride("20261219_130000Z");

            std::vector<FRCBananaSim::Recording::Frame> batch;
            for (uint32_t i = 0; i < 10; ++i)
            {
                FRCBananaSim::Recording::Frame f;
                f.seq = i;
                f.fpgaTimeS = 1.0 + i * 0.02;
                f.matchTimeS = 135.0f;
                f.flags = FRCBananaSim::Recording::kFrameEnabled | FRCBananaSim::Recording::kFrameTeleop;
                f.values.assign(schema.ChannelCount(), 12.5f);
                batch.push_back(f);
            }
            session.Update(1.2, true, true, batch, {});
            if (!session.HasOpenRecording() || session.Current().frames.size() != 10)
            {
                std::fprintf(stderr, "MatchRecorder smoke test failed: session did not record 10 frames.\n");
                ImPlot::DestroyContext(implotCtx);
                ImGui::DestroyContext(imguiCtx);
                return 1;
            }
            session.FinalizeNow("smoke-test");

            FRCBananaSim::Recording::FinishedMatchRecording done;
            if (!session.TakeFinished(done) || done.recording.frames.size() != 10)
            {
                std::fprintf(stderr, "MatchRecorder smoke test failed: finalized recording missing.\n");
                ImPlot::DestroyContext(implotCtx);
                ImGui::DestroyContext(imguiCtx);
                return 1;
            }

            const auto tmpDir = std::filesystem::temp_directory_path() / "bananasim_mr_smoke" / done.folderName;
            std::error_code ec;
            std::filesystem::remove_all(tmpDir.parent_path(), ec);
            std::string err;
            if (!FRCBananaSim::Recording::SaveRecording(tmpDir.string(), done.recording, &err) ||
                !app.OpenPlaybackRecording(tmpDir.string(), &err))
            {
                std::fprintf(stderr, "MatchRecorder smoke test failed: Save/Open playback error: %s\n", err.c_str());
                std::filesystem::remove_all(tmpDir.parent_path(), ec);
                ImPlot::DestroyContext(implotCtx);
                ImGui::DestroyContext(imguiCtx);
                return 1;
            }
            std::filesystem::remove_all(tmpDir.parent_path(), ec);
        }

        ImPlot::DestroyContext(implotCtx);
        ImGui::DestroyContext(imguiCtx);
        std::printf("MatchRecorder smoke test passed.\n");
        return 0;
    }
} // namespace

int main(int argc, char** argv)
{
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--smoke-test") == 0)
        {
            return RunSmokeTest();
        }
    }

    glfwSetErrorCallback(GlfwErrorCallback);
    if (!glfwInit())
    {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1520, 900, "FRC BananaSim - Match Recorder", nullptr, nullptr);
    if (!window)
    {
        std::fprintf(stderr, "Failed to create GLFW window.\n");
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)))
    {
        std::fprintf(stderr, "Failed to load OpenGL functions via GLAD.\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGui::StyleColorsDark();

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330");

    {
        FRCBananaSim::Tools::MatchRecorder::MatchRecorderApp app;
        app.Initialize();

        double prevTime = glfwGetTime();
        while (!glfwWindowShouldClose(window))
        {
            glfwPollEvents();
            const double now = glfwGetTime();
            const double dt = std::min(0.1, std::max(0.0, now - prevTime));
            prevTime = now;

            app.Tick(dt);

            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();

            app.RenderUI();

            ImGui::Render();
            int displayW = 0;
            int displayH = 0;
            glfwGetFramebufferSize(window, &displayW, &displayH);
            glViewport(0, 0, displayW, displayH);
            glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

            glfwSwapBuffers(window);
        }

        app.Shutdown();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
