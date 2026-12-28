/**
 * @file VrSession.cpp
 * @brief Cross-platform Khronos OpenXR session implementation for Windows OpenGL 4.3+ PCVR and Android Quest GLES 3.2.
 */

#include "VR/VrSession.h"
#include "VR/VrStationRig.h"
#include "Utils/Log.h"

#ifndef FRCBANANASIM_HAS_OPENXR
#define FRCBANANASIM_HAS_OPENXR 0
#endif

#if FRCBANANASIM_HAS_OPENXR
    #if defined(_WIN32)
        #define WIN32_LEAN_AND_MEAN
        #define NOMINMAX
        #include <windows.h>
        #include <unknwn.h>
        #define XR_USE_PLATFORM_WIN32
        #define XR_USE_GRAPHICS_API_OPENGL
    #elif defined(__ANDROID__)
        #include <jni.h>
        #include <EGL/egl.h>
        #define XR_USE_PLATFORM_ANDROID
        #define XR_USE_GRAPHICS_API_OPENGL_ES
    #endif
    #include "Renderer/GlApi.h"
    #include <openxr/openxr.h>
    #include <openxr/openxr_platform.h>
#else
    #include "Renderer/GlApi.h"
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace
{
    template <size_t N>
    void SafeCopyStr(char (&dst)[N], const char* src)
    {
        if (!src || N == 0) return;
        const size_t len = std::min(std::strlen(src), N - 1);
        std::memcpy(dst, src, len);
        dst[len] = '\0';
    }
}

namespace FRCBananaSim::VR
{
    struct VrSession::Impl
    {
        bool initialized = false;
        bool sessionRunning = false;
        bool frameBegun = false;
        bool shouldRender = false;
        bool exitRequested = false;

        VrPose lastHeadPoseStage{};
        VrControllerState rightCtrl{};
        VrControllerState leftCtrl{};
        VrFrameTelemetry telemetry{};
        std::string lastError;

#if FRCBANANASIM_HAS_OPENXR
        XrInstance instance = XR_NULL_HANDLE;
        XrSystemId systemId = XR_NULL_SYSTEM_ID;
        XrSession session = XR_NULL_HANDLE;
        XrSessionState sessionState = XR_SESSION_STATE_UNKNOWN;
        XrSpace refSpace = XR_NULL_HANDLE;
        XrSpace viewSpace = XR_NULL_HANDLE;
        XrFrameState frameState{ XR_TYPE_FRAME_STATE };

        struct SwapchainBundle
        {
            XrSwapchain handle = XR_NULL_HANDLE;
            int width = 0;
            int height = 0;
            bool isSrgb = false;
            std::vector<GLuint> colorTextures;
            std::vector<GLuint> depthRbos;
            std::vector<GLuint> fbos;
            uint32_t acquiredIndex = 0;
            bool acquired = false;
        };

        std::array<SwapchainBundle, 2> eyeSwapchains{};
        SwapchainBundle hudSwapchain{};
        std::array<XrView, 2> xrViews{
            XrView{ XR_TYPE_VIEW },
            XrView{ XR_TYPE_VIEW }
        };
        std::array<XrCompositionLayerProjectionView, 2> projViews{
            XrCompositionLayerProjectionView{ XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW },
            XrCompositionLayerProjectionView{ XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW }
        };
        bool eyesLocatedThisFrame = false;

        // Input actions (Oculus Touch / Simple Controller)
        XrActionSet actionSet = XR_NULL_HANDLE;
        XrAction aimPoseAction = XR_NULL_HANDLE;
        XrAction triggerAction = XR_NULL_HANDLE;
        XrAction gripAction = XR_NULL_HANDLE;
        XrAction thumbstickAction = XR_NULL_HANDLE;
        XrAction thumbstickClickAction = XR_NULL_HANDLE;
        XrAction primaryBtnAction = XR_NULL_HANDLE;
        XrAction secondaryBtnAction = XR_NULL_HANDLE;
        XrAction menuBtnAction = XR_NULL_HANDLE;
        XrAction simpleRecenterAction = XR_NULL_HANDLE;
        XrPath handPaths[2]{ XR_NULL_PATH, XR_NULL_PATH }; // 0 = left, 1 = right
        XrSpace handAimSpaces[2]{ XR_NULL_HANDLE, XR_NULL_HANDLE };

        bool prevTriggerPressed[2]{ false, false };
        bool prevGripPressed[2]{ false, false };
        bool prevSecondaryBtn[2]{ false, false };
        bool prevSimpleRecenter = false;

        std::string XrErrorString(XrResult res, const char* where) const
        {
            char buf[XR_MAX_RESULT_STRING_SIZE]{};
            if (instance != XR_NULL_HANDLE && XR_SUCCEEDED(xrResultToString(instance, res, buf)))
            {
                return std::string(where) + " failed (" + buf + ")";
            }
            return std::string(where) + " failed (XrResult=" + std::to_string(static_cast<int>(res)) + ")";
        }

        void DestroySwapchain(SwapchainBundle& sb)
        {
            for (GLuint fbo : sb.fbos) if (fbo) glDeleteFramebuffers(1, &fbo);
            for (GLuint rbo : sb.depthRbos) if (rbo) glDeleteRenderbuffers(1, &rbo);
            sb.fbos.clear();
            sb.depthRbos.clear();
            sb.colorTextures.clear();
            if (sb.handle != XR_NULL_HANDLE)
            {
                xrDestroySwapchain(sb.handle);
                sb.handle = XR_NULL_HANDLE;
            }
            sb.width = sb.height = 0;
            sb.acquired = false;
        }

        bool CreateSwapchain(SwapchainBundle& sb, int w, int h, bool preferSrgb, bool needDepth)
        {
            uint32_t fmtCount = 0;
            if (XR_FAILED(xrEnumerateSwapchainFormats(session, 0, &fmtCount, nullptr)) || fmtCount == 0)
            {
                lastError = "xrEnumerateSwapchainFormats returned no formats";
                return false;
            }
            std::vector<int64_t> formats(fmtCount);
            xrEnumerateSwapchainFormats(session, fmtCount, &fmtCount, formats.data());

            int64_t chosenFormat = formats[0];
            bool isSrgb = false;
            auto hasFmt = [&](int64_t f) {
                return std::find(formats.begin(), formats.end(), f) != formats.end();
            };

            if (preferSrgb && hasFmt(GL_SRGB8_ALPHA8))
            {
                chosenFormat = GL_SRGB8_ALPHA8;
                isSrgb = true;
            }
            else if (hasFmt(GL_RGBA8))
            {
                chosenFormat = GL_RGBA8;
                isSrgb = false;
            }
            else if (hasFmt(GL_SRGB8_ALPHA8))
            {
                chosenFormat = GL_SRGB8_ALPHA8;
                isSrgb = true;
            }

            XrSwapchainCreateInfo sci{ XR_TYPE_SWAPCHAIN_CREATE_INFO };
            sci.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_SAMPLED_BIT;
            sci.format = chosenFormat;
            sci.sampleCount = 1;
            sci.width = static_cast<uint32_t>(std::max(1, w));
            sci.height = static_cast<uint32_t>(std::max(1, h));
            sci.faceCount = 1;
            sci.arraySize = 1;
            sci.mipCount = 1;

            XrResult r = xrCreateSwapchain(session, &sci, &sb.handle);
            if (XR_FAILED(r))
            {
                lastError = XrErrorString(r, "xrCreateSwapchain");
                return false;
            }

            sb.width = static_cast<int>(sci.width);
            sb.height = static_cast<int>(sci.height);
            sb.isSrgb = isSrgb;

            uint32_t imgCount = 0;
            xrEnumerateSwapchainImages(sb.handle, 0, &imgCount, nullptr);
            if (imgCount == 0)
            {
                lastError = "xrEnumerateSwapchainImages returned 0 images";
                DestroySwapchain(sb);
                return false;
            }

#if defined(__ANDROID__)
            std::vector<XrSwapchainImageOpenGLESKHR> imgs(imgCount, { XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR });
#else
            std::vector<XrSwapchainImageOpenGLKHR> imgs(imgCount, { XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_KHR });
#endif
            r = xrEnumerateSwapchainImages(sb.handle, imgCount, &imgCount,
                reinterpret_cast<XrSwapchainImageBaseHeader*>(imgs.data()));
            if (XR_FAILED(r))
            {
                lastError = XrErrorString(r, "xrEnumerateSwapchainImages");
                DestroySwapchain(sb);
                return false;
            }

            sb.colorTextures.resize(imgCount, 0);
            sb.depthRbos.resize(imgCount, 0);
            sb.fbos.resize(imgCount, 0);

            GLint prevFbo = 0;
            glGetIntegerv(GL_FRAMEBUFFER_BINDING, &prevFbo);

            for (uint32_t i = 0; i < imgCount; ++i)
            {
                sb.colorTextures[i] = imgs[i].image;
                glGenFramebuffers(1, &sb.fbos[i]);
                glBindFramebuffer(GL_FRAMEBUFFER, sb.fbos[i]);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                    GL_TEXTURE_2D, sb.colorTextures[i], 0);
                if (needDepth)
                {
                    glGenRenderbuffers(1, &sb.depthRbos[i]);
                    glBindRenderbuffer(GL_RENDERBUFFER, sb.depthRbos[i]);
                    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, sb.width, sb.height);
                    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT,
                        GL_RENDERBUFFER, sb.depthRbos[i]);
                }
            }
            glBindFramebuffer(GL_FRAMEBUFFER, static_cast<GLuint>(prevFbo));
            return true;
        }

        void SetupActions()
        {
            XrActionSetCreateInfo asci{ XR_TYPE_ACTION_SET_CREATE_INFO };
            SafeCopyStr(asci.actionSetName, "bananasim_vr");
            SafeCopyStr(asci.localizedActionSetName, "BananaSim VR Controls");
            asci.priority = 0;
            if (XR_FAILED(xrCreateActionSet(instance, &asci, &actionSet))) return;

            xrStringToPath(instance, "/user/hand/left", &handPaths[0]);
            xrStringToPath(instance, "/user/hand/right", &handPaths[1]);

            auto makeAction = [&](XrActionType type, const char* name, const char* label,
                                  uint32_t subCount, const XrPath* subs, XrAction& out) {
                XrActionCreateInfo aci{ XR_TYPE_ACTION_CREATE_INFO };
                aci.actionType = type;
                SafeCopyStr(aci.actionName, name);
                SafeCopyStr(aci.localizedActionName, label);
                aci.countSubactionPaths = subCount;
                aci.subactionPaths = subs;
                xrCreateAction(actionSet, &aci, &out);
            };

            makeAction(XR_ACTION_TYPE_POSE_INPUT, "aim_pose", "Controller Aim", 2, handPaths, aimPoseAction);
            makeAction(XR_ACTION_TYPE_FLOAT_INPUT, "trigger", "Trigger", 2, handPaths, triggerAction);
            makeAction(XR_ACTION_TYPE_FLOAT_INPUT, "grip", "Grip", 2, handPaths, gripAction);
            makeAction(XR_ACTION_TYPE_VECTOR2F_INPUT, "thumbstick", "Thumbstick", 2, handPaths, thumbstickAction);
            makeAction(XR_ACTION_TYPE_BOOLEAN_INPUT, "thumbstick_click", "Thumbstick Click", 2, handPaths, thumbstickClickAction);
            makeAction(XR_ACTION_TYPE_BOOLEAN_INPUT, "primary_btn", "Primary Button (A/X)", 2, handPaths, primaryBtnAction);
            makeAction(XR_ACTION_TYPE_BOOLEAN_INPUT, "secondary_btn", "Secondary Button (B/Y)", 2, handPaths, secondaryBtnAction);
            makeAction(XR_ACTION_TYPE_BOOLEAN_INPUT, "menu_btn", "Menu Button", 0, nullptr, menuBtnAction);
            makeAction(XR_ACTION_TYPE_BOOLEAN_INPUT, "simple_recenter", "Simple Recenter", 0, nullptr, simpleRecenterAction);

            auto pathOf = [&](const char* p) {
                XrPath out = XR_NULL_PATH;
                xrStringToPath(instance, p, &out);
                return out;
            };

            // Oculus / Meta Touch Controller profile
            {
                std::vector<XrActionSuggestedBinding> bindings = {
                    { aimPoseAction, pathOf("/user/hand/left/input/aim/pose") },
                    { aimPoseAction, pathOf("/user/hand/right/input/aim/pose") },
                    { triggerAction, pathOf("/user/hand/left/input/trigger/value") },
                    { triggerAction, pathOf("/user/hand/right/input/trigger/value") },
                    { gripAction, pathOf("/user/hand/left/input/squeeze/value") },
                    { gripAction, pathOf("/user/hand/right/input/squeeze/value") },
                    { thumbstickAction, pathOf("/user/hand/left/input/thumbstick") },
                    { thumbstickAction, pathOf("/user/hand/right/input/thumbstick") },
                    { thumbstickClickAction, pathOf("/user/hand/left/input/thumbstick/click") },
                    { thumbstickClickAction, pathOf("/user/hand/right/input/thumbstick/click") },
                    { primaryBtnAction, pathOf("/user/hand/left/input/x/click") },
                    { primaryBtnAction, pathOf("/user/hand/right/input/a/click") },
                    { secondaryBtnAction, pathOf("/user/hand/left/input/y/click") },
                    { secondaryBtnAction, pathOf("/user/hand/right/input/b/click") },
                    { menuBtnAction, pathOf("/user/hand/left/input/menu/click") },
                };
                XrInteractionProfileSuggestedBinding sb{ XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING };
                sb.interactionProfile = pathOf("/interaction_profiles/oculus/touch_controller");
                sb.suggestedBindings = bindings.data();
                sb.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
                XrResult sr = xrSuggestInteractionProfileBindings(instance, &sb);
                if (XR_FAILED(sr))
                {
                    SIM_LOG_WARN("VR: " << XrErrorString(sr, "xrSuggestInteractionProfileBindings (oculus/touch_controller)"));
                }
            }

            // Generic KHR Simple Controller fallback
            {
                std::vector<XrActionSuggestedBinding> bindings = {
                    { aimPoseAction, pathOf("/user/hand/left/input/aim/pose") },
                    { aimPoseAction, pathOf("/user/hand/right/input/aim/pose") },
                    { triggerAction, pathOf("/user/hand/right/input/select/click") },
                    { simpleRecenterAction, pathOf("/user/hand/left/input/menu/click") },
                };
                XrInteractionProfileSuggestedBinding sb{ XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING };
                sb.interactionProfile = pathOf("/interaction_profiles/khr/simple_controller");
                sb.suggestedBindings = bindings.data();
                sb.countSuggestedBindings = static_cast<uint32_t>(bindings.size());
                xrSuggestInteractionProfileBindings(instance, &sb);
            }

            XrSessionActionSetsAttachInfo attach{ XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO };
            attach.countActionSets = 1;
            attach.actionSets = &actionSet;
            xrAttachSessionActionSets(session, &attach);

            for (int h = 0; h < 2; ++h)
            {
                XrActionSpaceCreateInfo asci2{ XR_TYPE_ACTION_SPACE_CREATE_INFO };
                asci2.action = aimPoseAction;
                asci2.subactionPath = handPaths[h];
                asci2.poseInActionSpace.orientation = { 0.0f, 0.0f, 0.0f, 1.0f };
                xrCreateActionSpace(session, &asci2, &handAimSpaces[h]);
            }
        }

        void SyncAndReadControllers(const VrStageAnchor& anchor)
        {
            leftCtrl.recenterJustPressed = false;
            rightCtrl.recenterJustPressed = false;
            leftCtrl.modeToggleJustPressed = false;
            rightCtrl.modeToggleJustPressed = false;

            if (actionSet == XR_NULL_HANDLE || sessionState != XR_SESSION_STATE_FOCUSED)
            {
                leftCtrl.active = false;
                leftCtrl.aimPoseValid = false;
                rightCtrl.active = false;
                rightCtrl.aimPoseValid = false;
                return;
            }

            XrActiveActionSet active{ actionSet, XR_NULL_PATH };
            XrActionsSyncInfo syncInfo{ XR_TYPE_ACTIONS_SYNC_INFO };
            syncInfo.countActiveActionSets = 1;
            syncInfo.activeActionSets = &active;
            if (XR_FAILED(xrSyncActions(session, &syncInfo))) return;

            auto readHand = [&](int idx, VrControllerState& dst) {
                bool aimValid = false;
                XrSpaceLocation loc{ XR_TYPE_SPACE_LOCATION };
                if (handAimSpaces[idx] != XR_NULL_HANDLE &&
                    XR_SUCCEEDED(xrLocateSpace(handAimSpaces[idx], refSpace, frameState.predictedDisplayTime, &loc)) &&
                    (loc.locationFlags & XR_SPACE_LOCATION_POSITION_VALID_BIT) &&
                    (loc.locationFlags & XR_SPACE_LOCATION_ORIENTATION_VALID_BIT))
                {
                    aimValid = true;
                    dst.aimPoseStage.position = glm::vec3(loc.pose.position.x, loc.pose.position.y, loc.pose.position.z);
                    dst.aimPoseStage.orientation = glm::quat(
                        loc.pose.orientation.w, loc.pose.orientation.x,
                        loc.pose.orientation.y, loc.pose.orientation.z);
                    dst.aimPoseWorld = TransformStagePoseToWorld(anchor, dst.aimPoseStage);
                }
                dst.aimPoseValid = aimValid;

                bool anyActionActive = aimValid;
                XrActionStateGetInfo gi{ XR_TYPE_ACTION_STATE_GET_INFO };
                gi.action = triggerAction;
                gi.subactionPath = handPaths[idx];
                XrActionStateFloat trig{ XR_TYPE_ACTION_STATE_FLOAT };
                if (XR_SUCCEEDED(xrGetActionStateFloat(session, &gi, &trig)) && trig.isActive)
                {
                    dst.triggerValue = trig.currentState;
                    anyActionActive = true;
                }
                else
                {
                    dst.triggerValue = 0.0f;
                }
                const bool pressed = dst.triggerValue > 0.65f;
                dst.triggerJustPressed = pressed && !prevTriggerPressed[idx];
                dst.triggerJustReleased = !pressed && prevTriggerPressed[idx];
                dst.triggerPressed = pressed;
                prevTriggerPressed[idx] = pressed;

                gi.action = gripAction;
                XrActionStateFloat grip{ XR_TYPE_ACTION_STATE_FLOAT };
                const bool gripOk = (XR_SUCCEEDED(xrGetActionStateFloat(session, &gi, &grip)) && grip.isActive);
                if (gripOk) anyActionActive = true;
                dst.gripValue = gripOk ? grip.currentState : 0.0f;
                const bool gripDown = dst.gripValue > 0.65f;
                dst.gripJustPressed = gripDown && !prevGripPressed[idx];
                dst.gripPressed = gripDown;
                prevGripPressed[idx] = gripDown;

                gi.action = thumbstickAction;
                XrActionStateVector2f stick{ XR_TYPE_ACTION_STATE_VECTOR2F };
                if (XR_SUCCEEDED(xrGetActionStateVector2f(session, &gi, &stick)) && stick.isActive)
                {
                    dst.thumbstick = glm::vec2(stick.currentState.x, stick.currentState.y);
                    anyActionActive = true;
                }
                else
                {
                    dst.thumbstick = glm::vec2(0.0f);
                }

                gi.action = thumbstickClickAction;
                XrActionStateBoolean stickClk{ XR_TYPE_ACTION_STATE_BOOLEAN };
                const bool stickClkOk = (XR_SUCCEEDED(xrGetActionStateBoolean(session, &gi, &stickClk)) && stickClk.isActive);
                if (stickClkOk) anyActionActive = true;
                dst.thumbstickClick = stickClkOk && (stickClk.currentState == XR_TRUE);

                gi.action = primaryBtnAction;
                XrActionStateBoolean prim{ XR_TYPE_ACTION_STATE_BOOLEAN };
                const bool primOk = (XR_SUCCEEDED(xrGetActionStateBoolean(session, &gi, &prim)) && prim.isActive);
                if (primOk) anyActionActive = true;
                dst.primaryButton = primOk && (prim.currentState == XR_TRUE);

                gi.action = secondaryBtnAction;
                XrActionStateBoolean sec{ XR_TYPE_ACTION_STATE_BOOLEAN };
                const bool secOk = (XR_SUCCEEDED(xrGetActionStateBoolean(session, &gi, &sec)) && sec.isActive);
                if (secOk) anyActionActive = true;
                const bool secDown = secOk && (sec.currentState == XR_TRUE);
                const bool secJust = secDown && !prevSecondaryBtn[idx];
                prevSecondaryBtn[idx] = secDown;
                dst.secondaryButton = secDown;
                dst.active = anyActionActive;

                if (idx == 0)
                {
                    dst.modeToggleJustPressed = secJust;
                }
                else
                {
                    dst.recenterJustPressed = secJust;
                }
            };

            readHand(0, leftCtrl);
            readHand(1, rightCtrl);

            rightCtrl.modeToggleJustPressed = leftCtrl.modeToggleJustPressed;
            leftCtrl.recenterJustPressed = rightCtrl.recenterJustPressed;

            {
                XrActionStateGetInfo gi{ XR_TYPE_ACTION_STATE_GET_INFO };
                gi.action = menuBtnAction;
                XrActionStateBoolean st{ XR_TYPE_ACTION_STATE_BOOLEAN };
                leftCtrl.menuButton = (XR_SUCCEEDED(xrGetActionStateBoolean(session, &gi, &st)) &&
                                       st.isActive && st.currentState == XR_TRUE);
                rightCtrl.menuButton = leftCtrl.menuButton;
            }
            {
                XrActionStateGetInfo gi{ XR_TYPE_ACTION_STATE_GET_INFO };
                gi.action = simpleRecenterAction;
                XrActionStateBoolean st{ XR_TYPE_ACTION_STATE_BOOLEAN };
                if (XR_SUCCEEDED(xrGetActionStateBoolean(session, &gi, &st)) && st.isActive)
                {
                    const bool pressed = (st.currentState == XR_TRUE);
                    const bool just = pressed && !prevSimpleRecenter;
                    prevSimpleRecenter = pressed;
                    if (just)
                    {
                        rightCtrl.recenterJustPressed = true;
                        leftCtrl.recenterJustPressed = true;
                    }
                }
            }
        }
#endif
    };

    VrSession::VrSession() : impl_(std::make_unique<Impl>())
    {
        impl_->telemetry.openXrBuilt = IsOpenXrCompiledIn();
    }

    VrSession::~VrSession()
    {
        Shutdown();
    }

    bool VrSession::IsOpenXrCompiledIn()
    {
#if FRCBANANASIM_HAS_OPENXR
        return true;
#else
        return false;
#endif
    }

    bool VrSession::Initialize(const VrSessionInitDesc& desc)
    {
        Shutdown();
        impl_->telemetry.openXrBuilt = IsOpenXrCompiledIn();
        impl_->telemetry.resolutionScale = std::clamp(desc.resolutionScale, 0.5f, 1.25f);

#if !FRCBANANASIM_HAS_OPENXR
        impl_->lastError = "OpenXR SDK not linked into this build (FRCBANANASIM_HAS_OPENXR=0)";
        impl_->telemetry.lastError = impl_->lastError;
        return false;
#else
        // Android requires xrInitializeLoaderKHR before xrCreateInstance.
#if defined(__ANDROID__)
        {
            PFN_xrInitializeLoaderKHR initLoader = nullptr;
            xrGetInstanceProcAddr(XR_NULL_HANDLE, "xrInitializeLoaderKHR",
                reinterpret_cast<PFN_xrVoidFunction*>(&initLoader));
            if (initLoader && desc.androidVm && desc.androidActivity)
            {
                XrLoaderInitInfoAndroidKHR initInfo{ XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR };
                initInfo.applicationVM = desc.androidVm;
                initInfo.applicationContext = desc.androidActivity;
                initLoader(reinterpret_cast<const XrLoaderInitInfoBaseHeaderKHR*>(&initInfo));
            }
        }
#endif

        // 1. Create XrInstance
        std::vector<const char*> extensions;
#if defined(__ANDROID__)
        extensions.push_back(XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME);
        extensions.push_back(XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME);
#else
        extensions.push_back(XR_KHR_OPENGL_ENABLE_EXTENSION_NAME);
#endif

        XrInstanceCreateInfo ici{ XR_TYPE_INSTANCE_CREATE_INFO };
        SafeCopyStr(ici.applicationInfo.applicationName, desc.appName.c_str());
        ici.applicationInfo.applicationVersion = 1;
        SafeCopyStr(ici.applicationInfo.engineName, "FRCBananaSim");
        ici.applicationInfo.engineVersion = 1;
        ici.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 0, 0);
        ici.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
        ici.enabledExtensionNames = extensions.data();

#if defined(__ANDROID__)
        XrInstanceCreateInfoAndroidKHR androidIci{ XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR };
        androidIci.applicationVM = desc.androidVm;
        androidIci.applicationActivity = desc.androidActivity;
        ici.next = &androidIci;
#endif

        XrResult r = xrCreateInstance(&ici, &impl_->instance);
        if (XR_FAILED(r))
        {
            impl_->lastError = impl_->XrErrorString(r, "xrCreateInstance (is Meta Quest Link / SteamVR OpenXR runtime active?)");
            impl_->telemetry.lastError = impl_->lastError;
            SIM_LOG_WARN("VR: " << impl_->lastError);
            return false;
        }

        XrInstanceProperties instProps{ XR_TYPE_INSTANCE_PROPERTIES };
        if (XR_SUCCEEDED(xrGetInstanceProperties(impl_->instance, &instProps)))
        {
            impl_->telemetry.runtimeName = instProps.runtimeName;
        }

        // 2. Get HMD System
        XrSystemGetInfo sgi{ XR_TYPE_SYSTEM_GET_INFO };
        sgi.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
        r = xrGetSystem(impl_->instance, &sgi, &impl_->systemId);
        if (XR_FAILED(r))
        {
            impl_->lastError = impl_->XrErrorString(r, "xrGetSystem (no VR headset detected)");
            impl_->telemetry.lastError = impl_->lastError;
            SIM_LOG_WARN("VR: " << impl_->lastError);
            Shutdown();
            return false;
        }

        XrSystemProperties sysProps{ XR_TYPE_SYSTEM_PROPERTIES };
        if (XR_SUCCEEDED(xrGetSystemProperties(impl_->instance, impl_->systemId, &sysProps)))
        {
            impl_->telemetry.systemName = sysProps.systemName;
        }

        // 3. Query OpenGL / OpenGL ES Graphics Requirements (required before xrCreateSession)
#if defined(__ANDROID__)
        {
            PFN_xrGetOpenGLESGraphicsRequirementsKHR pfnReq = nullptr;
            xrGetInstanceProcAddr(impl_->instance, "xrGetOpenGLESGraphicsRequirementsKHR",
                reinterpret_cast<PFN_xrVoidFunction*>(&pfnReq));
            if (!pfnReq) { impl_->lastError = "Missing xrGetOpenGLESGraphicsRequirementsKHR"; Shutdown(); return false; }
            XrGraphicsRequirementsOpenGLESKHR req{ XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR };
            r = pfnReq(impl_->instance, impl_->systemId, &req);
            if (XR_FAILED(r)) { impl_->lastError = impl_->XrErrorString(r, "xrGetOpenGLESGraphicsRequirementsKHR"); Shutdown(); return false; }
        }
        XrGraphicsBindingOpenGLESAndroidKHR binding{ XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR };
        binding.display = eglGetCurrentDisplay();
        binding.config = static_cast<EGLConfig>(desc.androidEglConfig);
        binding.context = eglGetCurrentContext();
#else
        {
            PFN_xrGetOpenGLGraphicsRequirementsKHR pfnReq = nullptr;
            xrGetInstanceProcAddr(impl_->instance, "xrGetOpenGLGraphicsRequirementsKHR",
                reinterpret_cast<PFN_xrVoidFunction*>(&pfnReq));
            if (!pfnReq) { impl_->lastError = "Missing xrGetOpenGLGraphicsRequirementsKHR"; Shutdown(); return false; }
            XrGraphicsRequirementsOpenGLKHR req{ XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_KHR };
            r = pfnReq(impl_->instance, impl_->systemId, &req);
            if (XR_FAILED(r)) { impl_->lastError = impl_->XrErrorString(r, "xrGetOpenGLGraphicsRequirementsKHR"); Shutdown(); return false; }
            const char* glVendor = reinterpret_cast<const char*>(glGetString(GL_VENDOR));
            const char* glRenderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
            const char* glVer = reinterpret_cast<const char*>(glGetString(GL_VERSION));
            SIM_LOG_INFO("VR OpenGL req: min=" << XR_VERSION_MAJOR(req.minApiVersionSupported) << "."
                << XR_VERSION_MINOR(req.minApiVersionSupported)
                << " max=" << XR_VERSION_MAJOR(req.maxApiVersionSupported) << "."
                << XR_VERSION_MINOR(req.maxApiVersionSupported)
                << " | active GL=" << (glVer ? glVer : "?")
                << " (" << (glVendor ? glVendor : "?") << " / " << (glRenderer ? glRenderer : "?") << ")");
        }
        XrGraphicsBindingOpenGLWin32KHR binding{ XR_TYPE_GRAPHICS_BINDING_OPENGL_WIN32_KHR };
        binding.hDC = wglGetCurrentDC();
        binding.hGLRC = wglGetCurrentContext();
        if (!binding.hDC || !binding.hGLRC)
        {
            impl_->lastError = "No active WGL OpenGL context when creating OpenXR session";
            impl_->telemetry.lastError = impl_->lastError;
            Shutdown();
            return false;
        }
#endif

        // 4. Create XrSession
        XrSessionCreateInfo sci{ XR_TYPE_SESSION_CREATE_INFO };
        sci.next = &binding;
        sci.systemId = impl_->systemId;
        r = xrCreateSession(impl_->instance, &sci, &impl_->session);
        if (XR_FAILED(r))
        {
            impl_->lastError = impl_->XrErrorString(r, "xrCreateSession");
            if (r == XR_ERROR_GRAPHICS_DEVICE_INVALID)
            {
                const char* glRenderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
                std::string exeName = "this executable";
#if defined(_WIN32)
                char modPath[MAX_PATH] = {};
                if (GetModuleFileNameA(nullptr, modPath, MAX_PATH) > 0)
                {
                    const std::string fullPath(modPath);
                    const size_t slash = fullPath.find_last_of("\\/");
                    exeName = (slash == std::string::npos) ? fullPath : fullPath.substr(slash + 1);
                }
#endif
                impl_->lastError += std::string(" [Active GL: ") + (glRenderer ? glRenderer : "unknown") +
                    " - on dual-GPU laptops, set " + exeName +
                    " to High Performance (NVIDIA/AMD GPU) in Windows Graphics Settings and ensure Quest Link is active/awake]";
            }
            impl_->telemetry.lastError = impl_->lastError;
            SIM_LOG_WARN("VR: " << impl_->lastError);
            Shutdown();
            return false;
        }

        // 5. Create STAGE reference space (1:1 standing floor height + 6-DOF walking), fallback LOCAL
        XrReferenceSpaceCreateInfo rsci{ XR_TYPE_REFERENCE_SPACE_CREATE_INFO };
        rsci.poseInReferenceSpace.orientation = { 0.0f, 0.0f, 0.0f, 1.0f };
        rsci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_STAGE;
        if (XR_SUCCEEDED(xrCreateReferenceSpace(impl_->session, &rsci, &impl_->refSpace)))
        {
            impl_->telemetry.usingStageSpace = true;
        }
        else
        {
            rsci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
            r = xrCreateReferenceSpace(impl_->session, &rsci, &impl_->refSpace);
            if (XR_FAILED(r))
            {
                impl_->lastError = impl_->XrErrorString(r, "xrCreateReferenceSpace");
                impl_->telemetry.lastError = impl_->lastError;
                Shutdown();
                return false;
            }
            impl_->telemetry.usingStageSpace = false;
        }

        rsci.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
        xrCreateReferenceSpace(impl_->session, &rsci, &impl_->viewSpace);

        // 6. Query Stereo View Configurations and Create Eye + HUD Swapchains
        uint32_t viewCount = 0;
        xrEnumerateViewConfigurationViews(impl_->instance, impl_->systemId,
            XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, 0, &viewCount, nullptr);
        if (viewCount < 2)
        {
            impl_->lastError = "OpenXR runtime does not expose PRIMARY_STEREO 2-view configuration";
            impl_->telemetry.lastError = impl_->lastError;
            Shutdown();
            return false;
        }

        std::vector<XrViewConfigurationView> viewConfigs(viewCount, { XR_TYPE_VIEW_CONFIGURATION_VIEW });
        xrEnumerateViewConfigurationViews(impl_->instance, impl_->systemId,
            XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, viewCount, &viewCount, viewConfigs.data());

        for (int eye = 0; eye < 2; ++eye)
        {
            const int w = std::max(256, static_cast<int>(std::lround(
                viewConfigs[eye].recommendedImageRectWidth * impl_->telemetry.resolutionScale)));
            const int h = std::max(256, static_cast<int>(std::lround(
                viewConfigs[eye].recommendedImageRectHeight * impl_->telemetry.resolutionScale)));
            if (!impl_->CreateSwapchain(impl_->eyeSwapchains[eye], w, h, true, true))
            {
                impl_->telemetry.lastError = impl_->lastError;
                Shutdown();
                return false;
            }
        }

        impl_->telemetry.eyeWidth = impl_->eyeSwapchains[0].width;
        impl_->telemetry.eyeHeight = impl_->eyeSwapchains[0].height;

        // HUD Quad swapchain (non-sRGB RGBA8 for crisp ImGui rendering via XrCompositionLayerQuad)
        if (!impl_->CreateSwapchain(impl_->hudSwapchain,
                std::max(320, desc.hudQuadWidth),
                std::max(240, desc.hudQuadHeight),
                false, false))
        {
            SIM_LOG_WARN("VR: HUD quad swapchain failed (" << impl_->lastError << "); Solo-HUD quad disabled");
            impl_->lastError.clear();
        }

        impl_->SetupActions();

        impl_->initialized = true;
        impl_->exitRequested = false;
        impl_->telemetry.sessionActive = true;
        impl_->telemetry.lastError.clear();
        SIM_LOG_INFO("VR OpenXR initialized: runtime='" << impl_->telemetry.runtimeName
            << "' system='" << impl_->telemetry.systemName
            << "' eye=" << impl_->telemetry.eyeWidth << "x" << impl_->telemetry.eyeHeight
            << " space=" << (impl_->telemetry.usingStageSpace ? "STAGE" : "LOCAL"));
        return true;
#endif
    }

    void VrSession::Shutdown()
    {
#if FRCBANANASIM_HAS_OPENXR
        if (impl_->frameBegun && impl_->session != XR_NULL_HANDLE)
        {
            XrFrameEndInfo fei{ XR_TYPE_FRAME_END_INFO };
            fei.displayTime = impl_->frameState.predictedDisplayTime;
            fei.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
            xrEndFrame(impl_->session, &fei);
            impl_->frameBegun = false;
        }
        impl_->DestroySwapchain(impl_->eyeSwapchains[0]);
        impl_->DestroySwapchain(impl_->eyeSwapchains[1]);
        impl_->DestroySwapchain(impl_->hudSwapchain);

        for (int h = 0; h < 2; ++h)
        {
            if (impl_->handAimSpaces[h] != XR_NULL_HANDLE)
            {
                xrDestroySpace(impl_->handAimSpaces[h]);
                impl_->handAimSpaces[h] = XR_NULL_HANDLE;
            }
        }
        if (impl_->actionSet != XR_NULL_HANDLE)
        {
            xrDestroyActionSet(impl_->actionSet);
            impl_->actionSet = XR_NULL_HANDLE;
        }
        if (impl_->viewSpace != XR_NULL_HANDLE)
        {
            xrDestroySpace(impl_->viewSpace);
            impl_->viewSpace = XR_NULL_HANDLE;
        }
        if (impl_->refSpace != XR_NULL_HANDLE)
        {
            xrDestroySpace(impl_->refSpace);
            impl_->refSpace = XR_NULL_HANDLE;
        }
        if (impl_->session != XR_NULL_HANDLE)
        {
            if (impl_->sessionRunning) xrEndSession(impl_->session);
            xrDestroySession(impl_->session);
            impl_->session = XR_NULL_HANDLE;
        }
        if (impl_->instance != XR_NULL_HANDLE)
        {
            xrDestroyInstance(impl_->instance);
            impl_->instance = XR_NULL_HANDLE;
        }
        impl_->systemId = XR_NULL_SYSTEM_ID;
        impl_->sessionState = XR_SESSION_STATE_UNKNOWN;
#endif
        impl_->initialized = false;
        impl_->sessionRunning = false;
        impl_->frameBegun = false;
        impl_->shouldRender = false;
        impl_->telemetry.sessionActive = false;
        impl_->telemetry.hmdFocused = false;
    }

    bool VrSession::IsActive() const { return impl_->initialized; }
    bool VrSession::IsSessionRunning() const { return impl_->sessionRunning; }
    bool VrSession::IsFocused() const { return impl_->telemetry.hmdFocused; }
    bool VrSession::ShouldRenderFrame() const { return impl_->frameBegun && impl_->shouldRender; }

    bool VrSession::PollEvents()
    {
#if !FRCBANANASIM_HAS_OPENXR
        return false;
#else
        if (!impl_->initialized || impl_->instance == XR_NULL_HANDLE) return false;

        XrEventDataBuffer ev{ XR_TYPE_EVENT_DATA_BUFFER };
        while (xrPollEvent(impl_->instance, &ev) == XR_SUCCESS)
        {
            if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
            {
                const auto* sc = reinterpret_cast<const XrEventDataSessionStateChanged*>(&ev);
                impl_->sessionState = sc->state;
                impl_->telemetry.hmdFocused = (sc->state == XR_SESSION_STATE_FOCUSED);
                if (sc->state == XR_SESSION_STATE_READY)
                {
                    XrSessionBeginInfo sbi{ XR_TYPE_SESSION_BEGIN_INFO };
                    sbi.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
                    if (XR_SUCCEEDED(xrBeginSession(impl_->session, &sbi)))
                    {
                        impl_->sessionRunning = true;
                        SIM_LOG_INFO("VR OpenXR session began");
                    }
                }
                else if (sc->state == XR_SESSION_STATE_STOPPING)
                {
                    if (impl_->sessionRunning)
                    {
                        xrEndSession(impl_->session);
                        impl_->sessionRunning = false;
                        SIM_LOG_INFO("VR OpenXR session stopped");
                    }
                }
                else if (sc->state == XR_SESSION_STATE_EXITING || sc->state == XR_SESSION_STATE_LOSS_PENDING)
                {
                    impl_->exitRequested = true;
                    return false;
                }
            }
            else if (ev.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING)
            {
                impl_->exitRequested = true;
                return false;
            }
            ev = { XR_TYPE_EVENT_DATA_BUFFER };
        }
        return !impl_->exitRequested;
#endif
    }

    bool VrSession::WaitAndBeginFrame()
    {
#if !FRCBANANASIM_HAS_OPENXR
        return false;
#else
        if (!impl_->initialized || !impl_->sessionRunning) return false;

        XrFrameWaitInfo waitInfo{ XR_TYPE_FRAME_WAIT_INFO };
        impl_->frameState = { XR_TYPE_FRAME_STATE };
        if (XR_FAILED(xrWaitFrame(impl_->session, &waitInfo, &impl_->frameState)))
        {
            return false;
        }

        XrFrameBeginInfo beginInfo{ XR_TYPE_FRAME_BEGIN_INFO };
        if (XR_FAILED(xrBeginFrame(impl_->session, &beginInfo)))
        {
            return false;
        }

        impl_->frameBegun = true;
        impl_->shouldRender = (impl_->frameState.shouldRender == XR_TRUE);
        impl_->eyesLocatedThisFrame = false;
        impl_->telemetry.predictedDisplayPeriodMs =
            static_cast<double>(impl_->frameState.predictedDisplayPeriod) * 1e-6;
        return true;
#endif
    }

    bool VrSession::LocateViewsAndControllers(
        const VrStageAnchor& anchor,
        float nearPlane,
        float farPlane,
        std::array<VrEyeView, 2>& outEyes,
        glm::mat4& outCyclopeanView,
        float& outUnionFovDeg,
        float& outUnionAspect)
    {
#if !FRCBANANASIM_HAS_OPENXR
        (void)anchor; (void)nearPlane; (void)farPlane;
        (void)outEyes; (void)outCyclopeanView; (void)outUnionFovDeg; (void)outUnionAspect;
        return false;
#else
        if (!impl_->frameBegun || !impl_->shouldRender) return false;

        XrViewLocateInfo vli{ XR_TYPE_VIEW_LOCATE_INFO };
        vli.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
        vli.displayTime = impl_->frameState.predictedDisplayTime;
        vli.space = impl_->refSpace;

        XrViewState vs{ XR_TYPE_VIEW_STATE };
        uint32_t viewCount = 2;
        impl_->xrViews[0] = { XR_TYPE_VIEW };
        impl_->xrViews[1] = { XR_TYPE_VIEW };

        if (XR_FAILED(xrLocateViews(impl_->session, &vli, &vs, 2, &viewCount, impl_->xrViews.data())) || viewCount < 2)
        {
            return false;
        }
        if ((vs.viewStateFlags & XR_VIEW_STATE_POSITION_VALID_BIT) == 0 ||
            (vs.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) == 0)
        {
            return false;
        }

        std::array<VrPose, 2> stagePoses{};
        std::array<VrFov, 2> fovs{};
        for (int i = 0; i < 2; ++i)
        {
            const XrPosef& p = impl_->xrViews[i].pose;
            stagePoses[i].position = glm::vec3(p.position.x, p.position.y, p.position.z);
            stagePoses[i].orientation = glm::quat(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
            fovs[i] = {
                impl_->xrViews[i].fov.angleLeft,
                impl_->xrViews[i].fov.angleRight,
                impl_->xrViews[i].fov.angleUp,
                impl_->xrViews[i].fov.angleDown
            };
        }

        // If runtime only provided LOCAL space (origin at eye instead of floor), elevate by defaultEyeHeightM.
        VrStageAnchor effectiveAnchor = anchor;
        if (!impl_->telemetry.usingStageSpace)
        {
            effectiveAnchor.floorOriginEngine.y += anchor.defaultEyeHeightM;
        }

        impl_->lastHeadPoseStage.position = 0.5f * (stagePoses[0].position + stagePoses[1].position);
        impl_->lastHeadPoseStage.orientation = glm::normalize(
            glm::slerp(stagePoses[0].orientation, stagePoses[1].orientation, 0.5f));

        BuildStereoEyeViews(
            effectiveAnchor,
            stagePoses,
            fovs,
            nearPlane,
            farPlane,
            outEyes,
            outCyclopeanView,
            outUnionFovDeg,
            outUnionAspect);

        impl_->telemetry.headPosStage = impl_->lastHeadPoseStage.position;
        impl_->telemetry.headPosWorld = 0.5f * (outEyes[0].eyePosWorld + outEyes[1].eyePosWorld);
        impl_->eyesLocatedThisFrame = true;

        impl_->SyncAndReadControllers(effectiveAnchor);
        return true;
#endif
    }

    bool VrSession::AcquireEyeSwapchainFbo(int eyeIdx, uint32_t& outFbo, int& outWidth, int& outHeight, bool& outIsSrgb)
    {
#if !FRCBANANASIM_HAS_OPENXR
        (void)eyeIdx; (void)outFbo; (void)outWidth; (void)outHeight; (void)outIsSrgb;
        return false;
#else
        if (eyeIdx < 0 || eyeIdx > 1 || !impl_->frameBegun) return false;
        auto& sb = impl_->eyeSwapchains[eyeIdx];
        if (sb.handle == XR_NULL_HANDLE) return false;

        XrSwapchainImageAcquireInfo ai{ XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO };
        if (XR_FAILED(xrAcquireSwapchainImage(sb.handle, &ai, &sb.acquiredIndex))) return false;

        XrSwapchainImageWaitInfo wi{ XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO };
        wi.timeout = XR_INFINITE_DURATION;
        if (XR_FAILED(xrWaitSwapchainImage(sb.handle, &wi))) return false;

        sb.acquired = true;
        outFbo = sb.fbos[sb.acquiredIndex];
        outWidth = sb.width;
        outHeight = sb.height;
        outIsSrgb = sb.isSrgb;
        return true;
#endif
    }

    void VrSession::ReleaseEyeSwapchain(int eyeIdx)
    {
#if FRCBANANASIM_HAS_OPENXR
        if (eyeIdx < 0 || eyeIdx > 1) return;
        auto& sb = impl_->eyeSwapchains[eyeIdx];
        if (sb.handle == XR_NULL_HANDLE || !sb.acquired) return;
        XrSwapchainImageReleaseInfo ri{ XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
        xrReleaseSwapchainImage(sb.handle, &ri);
        sb.acquired = false;
#else
        (void)eyeIdx;
#endif
    }

    bool VrSession::AcquireHudQuadFbo(uint32_t& outFbo, int& outWidth, int& outHeight)
    {
#if !FRCBANANASIM_HAS_OPENXR
        (void)outFbo; (void)outWidth; (void)outHeight;
        return false;
#else
        auto& sb = impl_->hudSwapchain;
        if (sb.handle == XR_NULL_HANDLE || !impl_->frameBegun) return false;

        XrSwapchainImageAcquireInfo ai{ XR_TYPE_SWAPCHAIN_IMAGE_ACQUIRE_INFO };
        if (XR_FAILED(xrAcquireSwapchainImage(sb.handle, &ai, &sb.acquiredIndex))) return false;

        XrSwapchainImageWaitInfo wi{ XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO };
        wi.timeout = XR_INFINITE_DURATION;
        if (XR_FAILED(xrWaitSwapchainImage(sb.handle, &wi))) return false;

        sb.acquired = true;
        outFbo = sb.fbos[sb.acquiredIndex];
        outWidth = sb.width;
        outHeight = sb.height;
        return true;
#endif
    }

    void VrSession::ReleaseHudQuad()
    {
#if FRCBANANASIM_HAS_OPENXR
        auto& sb = impl_->hudSwapchain;
        if (sb.handle == XR_NULL_HANDLE || !sb.acquired) return;
        XrSwapchainImageReleaseInfo ri{ XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO };
        xrReleaseSwapchainImage(sb.handle, &ri);
        sb.acquired = false;
#endif
    }

    void VrSession::EndFrame(bool submitHudQuadLayer, const VrHudQuadTransform& hudQuad)
    {
#if !FRCBANANASIM_HAS_OPENXR
        (void)submitHudQuadLayer; (void)hudQuad;
#else
        if (!impl_->frameBegun) return;

        std::vector<const XrCompositionLayerBaseHeader*> layers;
        XrCompositionLayerProjection projLayer{ XR_TYPE_COMPOSITION_LAYER_PROJECTION };
        XrCompositionLayerQuad quadLayer{ XR_TYPE_COMPOSITION_LAYER_QUAD };

        if (impl_->shouldRender && impl_->eyesLocatedThisFrame)
        {
            for (int i = 0; i < 2; ++i)
            {
                auto& pv = impl_->projViews[i];
                pv = { XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW };
                pv.pose = impl_->xrViews[i].pose;
                pv.fov = impl_->xrViews[i].fov;
                pv.subImage.swapchain = impl_->eyeSwapchains[i].handle;
                pv.subImage.imageRect.offset = { 0, 0 };
                pv.subImage.imageRect.extent = {
                    impl_->eyeSwapchains[i].width,
                    impl_->eyeSwapchains[i].height
                };
            }
            projLayer.space = impl_->refSpace;
            projLayer.viewCount = 2;
            projLayer.views = impl_->projViews.data();
            layers.push_back(reinterpret_cast<const XrCompositionLayerBaseHeader*>(&projLayer));

            // Solo-HUD mode submits the crisp hardware-composited virtual Driver Station console.
            // Competition Realism (Coach) mode omits this layer completely -> zero HUD in headset.
            if (submitHudQuadLayer && impl_->hudSwapchain.handle != XR_NULL_HANDLE)
            {
                quadLayer.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
                quadLayer.space = impl_->refSpace;
                quadLayer.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
                quadLayer.subImage.swapchain = impl_->hudSwapchain.handle;
                quadLayer.subImage.imageRect.offset = { 0, 0 };
                quadLayer.subImage.imageRect.extent = {
                    impl_->hudSwapchain.width,
                    impl_->hudSwapchain.height
                };
                quadLayer.pose.position = { hudQuad.posInStage.x, hudQuad.posInStage.y, hudQuad.posInStage.z };
                quadLayer.pose.orientation = {
                    hudQuad.rotInStage.x, hudQuad.rotInStage.y,
                    hudQuad.rotInStage.z, hudQuad.rotInStage.w
                };
                quadLayer.size = { hudQuad.sizeMeters.x, hudQuad.sizeMeters.y };
                layers.push_back(reinterpret_cast<const XrCompositionLayerBaseHeader*>(&quadLayer));
            }
        }

        XrFrameEndInfo fei{ XR_TYPE_FRAME_END_INFO };
        fei.displayTime = impl_->frameState.predictedDisplayTime;
        fei.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        fei.layerCount = static_cast<uint32_t>(layers.size());
        fei.layers = layers.empty() ? nullptr : layers.data();

        xrEndFrame(impl_->session, &fei);
        impl_->frameBegun = false;
#endif
    }

    const VrPose& VrSession::GetLastHeadPoseStage() const { return impl_->lastHeadPoseStage; }
    const VrControllerState& VrSession::GetRightController() const { return impl_->rightCtrl; }
    const VrControllerState& VrSession::GetLeftController() const { return impl_->leftCtrl; }
    const VrFrameTelemetry& VrSession::GetTelemetry() const { return impl_->telemetry; }
    const std::string& VrSession::GetLastError() const { return impl_->lastError; }
}
