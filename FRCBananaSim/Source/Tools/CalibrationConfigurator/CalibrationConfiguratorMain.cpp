#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <implot.h>
#include "backend/imgui_impl_glfw.h"
#include "backend/imgui_impl_opengl3.h"

#include <networktables/NetworkTableInstance.h>

#include "CalibrationConfiguratorApp.h"
#include "Calibration/CalibrationParameterRegistry.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

using namespace FRCBananaSim::Calibration;

void GlfwErrorCallback(int error, const char* description) {
    std::fprintf(stderr, "GLFW error (%d): %s\n", error, description ? description : "(null)");
}

CalibrationLogBundle BuildFlywheelExampleBundle() {
    CalibrationLogBundle bundle;
    bundle.schemaVersion = "1.0.0";
    bundle.robotName = "Reference2026";
    bundle.subsystem = "mechanisms.shooter";
    bundle.testType = LogTestType::Flywheel;
    bundle.holdoutFraction = 0.25;

    FRCBananaSim::Robot::Mechanisms::Model::FlywheelPlantParams trueParams;
    trueParams.flywheelInertiaKgm2 = 0.0058;
    trueParams.coulombFrictionNm = 0.14;
    trueParams.viscousDampingNms = 0.0030;
    FRCBananaSim::Robot::Mechanisms::Model::FlywheelPlantState st;
    const FRCBananaSim::Actuation::BatteryModel bat(12.6, 0.023, 1.5);

    for (int step = 0; step <= 4800; ++step) {
        const double t = step * 0.001;
        FRCBananaSim::Control::MotorCommand cmd;
        cmd.mode = FRCBananaSim::Control::MotorControlMode::Voltage;
        if (t < 0.8) cmd.demand = 4.5;
        else if (t < 2.2) cmd.demand = 0.0;
        else if (t < 3.1) cmd.demand = 8.5;
        else if (t < 4.0) cmd.demand = 0.0;
        else cmd.demand = 5.5;

        const double vbat = bat.CalculateTerminalVoltage(st.statorCurrentA);
        if (step % 10 == 0) {
            CalibrationLogSample s;
            s.timestampS = t;
            s.batteryVoltageV = vbat;
            s.totalCurrentA = st.statorCurrentA;
            s.mechCmd = cmd;
            s.mechPosSI = st.angularPositionRad;
            s.mechVelSI = st.angularVelocityRadps;
            s.mechCurrentA = st.statorCurrentA;
            bundle.samples.push_back(s);
        }
        FRCBananaSim::Robot::Mechanisms::Model::FlywheelPlantModel::Step(
            trueParams, st, cmd, vbat, 0.001, 0.0);
    }
    return bundle;
}

CalibrationLogBundle BuildSwerveScrubExampleBundle() {
    CalibrationLogBundle bundle;
    bundle.schemaVersion = "1.0.0";
    bundle.robotName = "Reference2026";
    bundle.subsystem = "swerve";
    bundle.testType = LogTestType::SteerScrub;
    bundle.holdoutFraction = 0.25;

    auto trueCfg = FRCBananaSim::Robot::Drivetrain::Model::SwerveDrivetrainConfig::CreateMK5nR3Reference();
    trueCfg.steer.coulombFrictionTorque = 0.18;
    trueCfg.steer.viscousDamping = 0.032;
    trueCfg.steer.steerHousingInertia = 0.0075;
    trueCfg.steer.scrubEffectiveRadius = 0.024;
    trueCfg.steer.scrubStaticToKineticRatio = 1.45;

    const FRCBananaSim::Actuation::BatteryModel bat(12.6, 0.023, 1.5);
    FRCBananaSim::Robot::Drivetrain::Model::SwerveDrivetrainModel model(trueCfg, bat);
    FlatCarpetTerrainProvider carpet(0.0);

    for (int step = 0; step <= 4500; ++step) {
        const double t = step * 0.001;
        double steerV = 0.0;
        if (t < 1.2) steerV = 6.5 * std::sin(2.0 * 3.1415926535 * 0.8 * t);
        else if (t < 2.2) steerV = -5.5;
        else if (t < 3.4) steerV = 8.0 * std::sin(2.0 * 3.1415926535 * 1.4 * t);
        else steerV = 7.0 * std::sin(2.0 * 3.1415926535 * 1.1 * t);

        std::array<FRCBananaSim::Control::MotorCommand, 4> cmds{};
        for (auto& c : cmds) {
            c.mode = FRCBananaSim::Control::MotorControlMode::Voltage;
            c.demand = steerV;
        }

        FRCBananaSim::Control::SimInputs inputs{};
        inputs.robotEnabled = true;
        for (uint32_t m = 0; m < 4; ++m) {
            inputs.motorCommands[m] = cmds[m];
            inputs.motorCommands[4 + m] = FRCBananaSim::Control::MotorCommand{};
        }

        if (step % 10 == 0) {
            CalibrationLogSample s;
            s.timestampS = t;
            s.batteryVoltageV = model.GetBatteryTerminalVoltage();
            double totI = 0.0;
            for (uint32_t m = 0; m < 4; ++m) {
                const auto& ms = model.GetModule(m).GetState();
                s.steerCmds[m] = cmds[m];
                s.steerPosRad[m] = ms.unwrappedSteerAngle;
                s.steerVelRadps[m] = ms.steerVelocity;
                s.steerCurrentA[m] = ms.steerStatorCurrent;
                totI += std::abs(ms.steerStatorCurrent);
            }
            s.totalCurrentA = totI;
            const auto& cs = model.GetChassisState();
            s.chassisX_m = cs.position.x;
            s.chassisY_m = cs.position.y;
            bundle.samples.push_back(s);
        }

        model.Step(0.001, inputs, carpet, 1);
        model.GetBatteryBus()->Update(0.001, model.GetTotalSupplyCurrent());
    }
    return bundle;
}

CalibrationLogBundle BuildElevatorExampleBundle() {
    CalibrationLogBundle bundle;
    bundle.schemaVersion = "1.0.0";
    bundle.robotName = "Reference2026";
    bundle.subsystem = "mechanisms.elevator";
    bundle.testType = LogTestType::Elevator;
    bundle.holdoutFraction = 0.25;

    FRCBananaSim::Robot::Mechanisms::Model::ElevatorPlantParams trueParams;
    trueParams.effectiveMassKg = 8.5;
    trueParams.gravityMassKg = 8.5;
    trueParams.staticFrictionN = 6.2;
    trueParams.viscousDampingNspm = 14.0;
    FRCBananaSim::Robot::Mechanisms::Model::ElevatorPlantState st;
    const FRCBananaSim::Actuation::BatteryModel bat(12.6, 0.023, 1.5);

    for (int step = 0; step <= 4000; ++step) {
        const double t = step * 0.001;
        FRCBananaSim::Control::MotorCommand cmd;
        cmd.mode = FRCBananaSim::Control::MotorControlMode::Voltage;
        if (t < 1.2) cmd.demand = 4.5;
        else if (t < 2.2) cmd.demand = 1.2;
        else if (t < 3.1) cmd.demand = 5.2;
        else cmd.demand = 1.0;

        const double vbat = bat.CalculateTerminalVoltage(st.statorCurrentA);
        if (step % 10 == 0) {
            CalibrationLogSample s;
            s.timestampS = t;
            s.batteryVoltageV = vbat;
            s.totalCurrentA = st.statorCurrentA;
            s.mechCmd = cmd;
            s.mechPosSI = st.positionM;
            s.mechVelSI = st.velocityMps;
            s.mechCurrentA = st.statorCurrentA;
            bundle.samples.push_back(s);
        }
        FRCBananaSim::Robot::Mechanisms::Model::ElevatorPlantModel::Step(trueParams, st, cmd, vbat, 0.001);
    }
    return bundle;
}

int WriteExamples(const std::string& outDir) {
    std::error_code ec;
    std::filesystem::create_directories(outDir, ec);
    auto writeOne = [&](const std::string& filename, const CalibrationLogBundle& b) -> bool {
        const std::filesystem::path p = std::filesystem::path(outDir) / filename;
        std::ofstream f(p, std::ios::binary | std::ios::trunc);
        if (!f.is_open()) return false;
        f << LogBundleImporter::ToJsonString(b);
        return true;
    };

    if (!writeOne("example_swerve_steer_scrub.json", BuildSwerveScrubExampleBundle()) ||
        !writeOne("example_flywheel_step_coast.json", BuildFlywheelExampleBundle()) ||
        !writeOne("example_elevator_sweep.json", BuildElevatorExampleBundle())) {
        std::fprintf(stderr, "Failed writing example bundles to %s\n", outDir.c_str());
        return 1;
    }
    std::printf("Wrote 3 CalibrationExamples bundles to %s.\n", outDir.c_str());
    return 0;
}

int RunSmokeTest() {
    using namespace FRCBananaSim::Tools::CalibrationConfigurator;

    const auto& specs = CalibrationParameterRegistry::GetAllSpecs();
    if (specs.empty()) {
        std::fprintf(stderr, "Smoke test failed: CalibrationParameterRegistry is empty.\n");
        return 1;
    }

    IMGUI_CHECKVERSION();
    ImGuiContext* imguiCtx = ImGui::CreateContext();
    ImPlotContext* implotCtx = ImPlot::CreateContext();
    if (!imguiCtx || !implotCtx) {
        std::fprintf(stderr, "Smoke test failed: failed to create ImGui/ImPlot context.\n");
        if (implotCtx) ImPlot::DestroyContext(implotCtx);
        if (imguiCtx) ImGui::DestroyContext(imguiCtx);
        return 1;
    }

    CalibrationConfiguratorApp app;
    app.LoadBundle(BuildFlywheelExampleBundle());
    const double initialHoldoutRms = app.GetHoldoutRms().mechVelRmsSI;

    const auto rSample = CalibrationPoseReconstructor::SampleBundleAtTime(app.GetRealBundle(), 1.5);
    const auto sSample = CalibrationPoseReconstructor::SampleBundleAtTime(app.GetSimBundle(), 1.5);
    const auto rScene = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, rSample, LogTestType::Flywheel, false);
    const auto sScene = CalibrationPoseReconstructor::ReconstructScene(nullptr, nullptr, sSample, LogTestType::Flywheel, false);
    if (rScene.primitives.empty() || sScene.primitives.empty()) {
        std::fprintf(stderr, "Smoke test failed: 3D pose reconstruction returned empty primitives.\n");
        return 1;
    }

    std::string fitErr;
    if (!app.RunAutoFitNow(&fitErr)) {
        std::fprintf(stderr, "Smoke test failed: RunAutoFitNow failed: %s\n", fitErr.c_str());
        return 1;
    }
    const double fittedHoldoutRms = app.GetHoldoutRms().mechVelRmsSI;
    if (!(fittedHoldoutRms < initialHoldoutRms * 0.25)) {
        std::fprintf(stderr, "Smoke test failed: holdout RMS did not improve cleanly (before=%.4f, after=%.4f, sub=%s).\n",
                     initialHoldoutRms, fittedHoldoutRms, app.GetRealBundle().subsystem.c_str());
        for (const auto& kv : app.GetDraftOverlay().subsystems) {
            std::fprintf(stderr, "  overlay sub=%s params=%zu\n", kv.first.c_str(), kv.second.parameters.size());
            for (const auto& p : kv.second.parameters) {
                std::fprintf(stderr, "    param %s = %.6f\n", p.first.c_str(), p.second.siValue);
            }
        }
        return 1;
    }

    // Exercise Manual Comparison Mode (Baseline Snapshot -> Candidate Edit -> Farther Delta -> Discard)
    app.EnterManualCompareMode();
    if (!app.IsManualCompareActive()) {
        std::fprintf(stderr, "Smoke test failed: EnterManualCompareMode did not activate compare mode.\n");
        return 1;
    }
    app.SetDraftParamSI("mechanisms.shooter", "mechanisms.shooter.momentOfInertiaKgM2", 0.0080);
    const double editedHoldoutRms = app.GetHoldoutRms().mechVelRmsSI;
    if (!(std::abs(editedHoldoutRms - fittedHoldoutRms) > 1e-3)) {
        std::fprintf(stderr, "Smoke test failed: manual draft parameter edit did not recompute 1 kHz replay.\n");
        return 1;
    }
    if (!(app.GetCompareRmsDelta() > 1e-3)) {
        std::fprintf(stderr, "Smoke test failed: expected positive compare RMS delta when detuning from fit (delta=%.6f).\n",
                     app.GetCompareRmsDelta());
        return 1;
    }
    app.DiscardManualChanges();
    if (app.IsManualCompareActive() || std::abs(app.GetHoldoutRms().mechVelRmsSI - fittedHoldoutRms) > 1e-3) {
        std::fprintf(stderr, "Smoke test failed: DiscardManualChanges did not restore fitted baseline.\n");
        return 1;
    }

    ImPlot::DestroyContext(implotCtx);
    ImGui::DestroyContext(imguiCtx);
    std::printf("CalibrationConfigurator smoke test passed (specs=%zu, holdoutRMS %.3f -> %.4f rad/s, 3D prims=%zu).\n",
                specs.size(), initialHoldoutRms, fittedHoldoutRms, rScene.primitives.size());
    return 0;
}

int RunHeadlessFit(const std::string& robotDir, const std::string& bundlePath) {
    using namespace FRCBananaSim::Tools::CalibrationConfigurator;
    IMGUI_CHECKVERSION();
    ImGuiContext* imguiCtx = ImGui::CreateContext();
    ImPlotContext* implotCtx = ImPlot::CreateContext();
    CalibrationConfiguratorApp app;
    std::string err;
    if (!app.LoadRobotDirectory(robotDir, &err)) {
        std::fprintf(stderr, "LoadRobotDirectory failed: %s\n", err.c_str());
        ImPlot::DestroyContext(implotCtx);
        ImGui::DestroyContext(imguiCtx);
        return 1;
    }
    if (!app.LoadBundleFile(bundlePath, &err)) {
        std::fprintf(stderr, "LoadBundleFile failed: %s\n", err.c_str());
        ImPlot::DestroyContext(implotCtx);
        ImGui::DestroyContext(imguiCtx);
        return 1;
    }
    const auto beforeFull = app.GetFullRms();
    const auto beforeHold = app.GetHoldoutRms();
    std::printf("=== Headless Fit: %s ===\n", bundlePath.c_str());
    std::printf("BEFORE full   : steerPos=%.2f deg, steerVel=%.1f deg/s, driveVel=%.2f rad/s, speed=%.3f m/s, yawRate=%.1f deg/s\n",
                beforeFull.steerPosRmsDeg, beforeFull.steerVelRmsDegps, beforeFull.driveVelRmsRadps,
                beforeFull.chassisSpeedRmsMps, beforeFull.chassisYawRateRmsDegps);
    std::printf("BEFORE holdout: steerPos=%.2f deg, steerVel=%.1f deg/s, driveVel=%.2f rad/s, speed=%.3f m/s, yawRate=%.1f deg/s\n",
                beforeHold.steerPosRmsDeg, beforeHold.steerVelRmsDegps, beforeHold.driveVelRmsRadps,
                beforeHold.chassisSpeedRmsMps, beforeHold.chassisYawRateRmsDegps);

    if (!app.RunAutoFitNow(&err)) {
        std::fprintf(stderr, "RunAutoFitNow failed: %s\n", err.c_str());
        ImPlot::DestroyContext(implotCtx);
        ImGui::DestroyContext(imguiCtx);
        return 1;
    }
    const auto afterFull = app.GetFullRms();
    const auto afterHold = app.GetHoldoutRms();
    std::printf("AFTER  full   : steerPos=%.2f deg, steerVel=%.1f deg/s, driveVel=%.2f rad/s, speed=%.3f m/s, yawRate=%.1f deg/s\n",
                afterFull.steerPosRmsDeg, afterFull.steerVelRmsDegps, afterFull.driveVelRmsRadps,
                afterFull.chassisSpeedRmsMps, afterFull.chassisYawRateRmsDegps);
    std::printf("AFTER  holdout: steerPos=%.2f deg, steerVel=%.1f deg/s, driveVel=%.2f rad/s, speed=%.3f m/s, yawRate=%.1f deg/s\n",
                afterHold.steerPosRmsDeg, afterHold.steerVelRmsDegps, afterHold.driveVelRmsRadps,
                afterHold.chassisSpeedRmsMps, afterHold.chassisYawRateRmsDegps);
    for (const auto& [subName, subCal] : app.GetDraftOverlay().subsystems) {
        std::printf("Overlay [%s]:\n", subName.c_str());
        for (const auto& [k, entry] : subCal.parameters) {
            std::printf("  %-42s = %.6f %s (sigma=%.6f)\n", k.c_str(), entry.siValue, entry.unit.c_str(), entry.sigma);
        }
    }
    ImPlot::DestroyContext(implotCtx);
    ImGui::DestroyContext(imguiCtx);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--smoke-test") == 0) {
            return RunSmokeTest();
        }
        if (std::strcmp(argv[i], "--write-examples") == 0 && i + 1 < argc) {
            return WriteExamples(argv[i + 1]);
        }
        if (std::strcmp(argv[i], "--fit-headless") == 0 && i + 2 < argc) {
            return RunHeadlessFit(argv[i + 1], argv[i + 2]);
        }
    }

    glfwSetErrorCallback(GlfwErrorCallback);
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW.\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1600, 920, "FRC BananaSim - Calibration Configurator", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Failed to create GLFW window.\n");
        glfwTerminate();
        return 1;
    }

    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress))) {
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
        FRCBananaSim::Tools::CalibrationConfigurator::CalibrationConfiguratorApp app;
        // Paint one frame before Initialize() loads robot/field GLBs
        // synchronously, so startup is a dark loading screen instead of a
        // white unresponsive window.
        {
            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();
            ImGui::SetNextWindowPos(ImVec2(24.0f, 24.0f));
            ImGui::Begin("##Loading", nullptr,
                         ImGuiWindowFlags_NoDecoration |
                             ImGuiWindowFlags_AlwaysAutoResize);
            ImGui::Text("Loading robot and field...");
            ImGui::End();
            ImGui::Render();
            int w = 0, h = 0;
            glfwGetFramebufferSize(window, &w, &h);
            glViewport(0, 0, w, h);
            glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            glfwSwapBuffers(window);
            glfwPollEvents();
        }
        app.Initialize();

        double prevTime = glfwGetTime();
        while (!glfwWindowShouldClose(window)) {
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
