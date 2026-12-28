/**
 * @file Renderer.h
 * @brief OpenGL 3.3 Core Block 9 PBR rendering backend managing windowing, shaders, shadows, IBL, and HDR post-processing.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include "Renderer/AprilTagTextureAtlas.h"
#include "Renderer/ArenaLightingRig.h"
#include "Renderer/Camera.h"
#include "Renderer/CameraOptics.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Input.h"
#include "Renderer/RenderSettings.h"
#include "Renderer/SmartMaterialMapper.h"

struct GLFWwindow;

namespace FRCBananaSim::Core::ECS::Components
{
    struct WorldTransformComponent;
}

namespace FRCBananaSim::Renderer
{
    class ShaderLibrary;

    struct PrimitiveInstance
    {
        glm::mat4 model{ 1.0f };
        glm::mat3 normalMatrix{ 1.0f };
        glm::vec4 color{ 1.0f };
        glm::vec3 linearVelocity{ 0.0f };
        glm::vec3 angularVelocity{ 0.0f };
    };

    struct PrimitiveBatchView
    {
        Components::PrimitiveShape shape{ Components::PrimitiveShape::Cube };
        const PrimitiveInstance* instances = nullptr;
        size_t count = 0;
    };

    struct GlbSubmission
    {
        std::string path;
        std::string scopeKey;
        glm::vec3 position{ 0.0f };
        glm::quat rotation{ 1.0f, 0.0f, 0.0f, 0.0f };
        glm::vec3 scale{ 1.0f };
        glm::vec4 tint{ 1.0f };
        glm::vec3 linearVelocity{ 0.0f };
        glm::vec3 angularVelocity{ 0.0f };
    };

    struct SceneTriangleBatch
    {
        std::vector<glm::vec3> positions;
        glm::vec3 color{ 1.0f };
    };

    struct AprilTagQuadSubmission
    {
        glm::vec3 centerEngine{ 0.0f };
        glm::vec3 rightEngine{ 1.0f, 0.0f, 0.0f };
        glm::vec3 upEngine{ 0.0f, 1.0f, 0.0f };
        glm::vec3 normalEngine{ 0.0f, 0.0f, 1.0f };
        float tagSizeM = 0.1651f; // black border size in meters (6.5" FRC tag36h11)
        int tagId = 0;
        std::string family = "tag36h11";
        float roughness = 0.42f;
        float metallic = 0.0f;
    };

    struct CompletedCameraFrame
    {
        std::string cameraName;
        int width = 0;
        int height = 0;
        double captureSimTimeS = 0.0;
        double readbackMs = 0.0;
        std::vector<uint8_t> rgba8TopToBottom;
        std::vector<uint8_t> gray8TopToBottom;
    };

    struct RenderFrameSubmission
    {
        std::vector<PrimitiveBatchView> opaquePrimitives;
        std::vector<PrimitiveBatchView> translucentPrimitives;
        std::vector<GlbSubmission> opaqueGlbs;
        std::vector<GlbSubmission> translucentGlbs;
        const std::vector<SceneTriangleBatch>* extraTriangles = nullptr;
        const std::vector<AprilTagQuadSubmission>* aprilTagQuads = nullptr;
    };

    struct GpuFrameStats
    {
        uint32_t drawCalls = 0;
        uint32_t instancedBatches = 0;
        uint64_t trianglesSubmitted = 0;
        int shadowPasses = 0;
        int activeLights = 0;
        size_t cachedPbrShaders = 0;
        double shadowMs = 0.0;
        double mainPassMs = 0.0;
        double postMs = 0.0;
    };

    struct LoadedGlbMaterialListView
    {
        std::string assetPath;
        std::string assetLabel;
        std::vector<ResolvedMaterial> materials;
    };

    struct ExternalContext
    {
        GLFWwindow* window = nullptr;
    };

    struct ViewportOptions
    {
        bool showGrid = true;
        bool shadowsEnabled = true;
        float gridHalfExtentM = 10.0f;
        float gridStepM = 1.0f;
        const RenderFrameSubmission* ghostOverlay = nullptr;
        glm::vec4 ghostTint{ 0.15f, 0.85f, 1.0f, 0.35f };
    };

    struct ExternalViewRenderDesc
    {
        uint32_t targetFbo = 0;         ///< Target framebuffer (OpenXR swapchain FBO, or 0 for default backbuffer).
        int width = 0;                  ///< Target viewport width in pixels.
        int height = 0;                 ///< Target viewport height in pixels.
        glm::mat4 viewMat{ 1.0f };      ///< World -> Eye view matrix.
        glm::mat4 projMat{ 1.0f };      ///< Asymmetric (OpenXR) or symmetric projection matrix.
        glm::vec3 cameraPos{ 0.0f };    ///< Eye position in Engine world meters.
        float fovDeg = 90.0f;           ///< Reference vertical FOV (used only when updateShadows == true).
        float nearPlane = 0.05f;        ///< Near clip distance in meters.
        bool updateShadows = false;     ///< True to re-render shadow maps from this view.
        bool sampleShadows = true;      ///< True to sample already-rendered shadow maps during PBR shading.
        bool targetIsSrgb = false;      ///< True for OpenXR GL_SRGB8_ALPHA8 swapchains (avoids double-gamma).
        bool showGrid = false;          ///< Optional ground reference grid.
        float gridHalfExtentM = 10.0f;
        float gridStepM = 1.0f;
        bool blitDepthToTarget = true;  ///< Blit HDR depth buffer to targetFbo (set false if target has no depth).
    };

    /**
     * @class Renderer
     * @brief Manages the GLFW window context, PBR shaders, shadows, IBL, HDR FBO, and frame presentation.
     */
    class Renderer
    {
    public:
        using WorldTransformComponent = Core::ECS::Components::WorldTransformComponent;
        using MeshComponent = Components::MeshComponent;

        Renderer(int width, int height, const char* title, bool hiddenWindow = false);
        explicit Renderer(ExternalContext externalContext);
        ~Renderer();

        Renderer(const Renderer&) = delete;
        Renderer& operator=(const Renderer&) = delete;

        bool IsValid() const;
        bool ShouldClose() const;

        void BeginFrame();
        void RenderSceneFrame(const RenderFrameSubmission& submission);

        // Stereo VR / multi-view helpers: compute shadows once from a cyclopean view,
        // then render each eye into its own OpenXR swapchain FBO reusing those shadows.
        void PrepareSharedShadowPass(
            const RenderFrameSubmission& submission,
            const glm::mat4& cyclopeanViewMat,
            float unionFovDeg,
            float unionAspect,
            float nearPlane);

        void RenderExternalView(
            const std::string& scratchTargetId,
            const ExternalViewRenderDesc& view,
            const RenderFrameSubmission& submission);

        void FlushDebugDrawForView(const glm::mat4& viewMat, const glm::mat4& projMat, bool clearQueue = true);
        void ClearDebugDrawQueue();

        uint32_t RenderViewport(
            const std::string& viewportId,
            const Camera& cam,
            const RenderFrameSubmission& sub,
            int width,
            int height,
            const ViewportOptions& opt = {});
        void RemoveViewport(const std::string& viewportId);
        void ClearViewports();

        // Block 10/11 Offscreen Camera Optics & Async PBO Pipeline
        bool RenderSimCamera(
            const SimCameraConfig& cam,
            const CameraWorldPoseAndMotion& camPose,
            const RenderFrameSubmission& submission);
        bool BeginAsyncCameraReadback(
            const std::string& cameraName,
            double captureSimTimeS,
            bool needRgba = true,
            bool needGray = true);
        bool ConsumeCompletedCameraReadback(
            const std::string& cameraName,
            CompletedCameraFrame& outFrame,
            bool waitIfPending = false);
        uint32_t GetCameraOutputTexture(const std::string& cameraName) const;
        bool ReadCameraImageRgba8(
            const std::string& cameraName,
            int& outWidth,
            int& outHeight,
            std::vector<uint8_t>& outRgba8TopToBottom) const;
        void ClearSimCameras();
        void RemoveSimCamera(const std::string& cameraName);
        void PruneSimCameras(const std::vector<std::string>& activeCameraNames);
        AprilTagTextureAtlas& GetAprilTagAtlas();

        void DrawMesh(const MeshComponent& mesh, const WorldTransformComponent& worldTransform);

        void DrawPrimitiveInstanced(
            Components::PrimitiveShape shape,
            const PrimitiveInstance* instances,
            size_t count,
            bool depthWrite = true);

        bool GetGlbFieldTransform(
            const std::string& path,
            const glm::dvec3& visualOffsetM,
            double visualYawDeg,
            glm::vec3& outPos,
            glm::quat& outRot);

        void FlushDebugDraw();

        void DrawTriangles(const std::vector<glm::vec3>& positions,
                           const glm::vec3& color);

        void EndFrame();
        void SwapDesktopBuffersOnly();
        int GetGlMajorVersion() const;
        int GetGlMinorVersion() const;

        // Block 9 Rendering Studio & Settings API
        RenderProfileStore& GetProfileStore();
        const RenderProfileStore& GetProfileStore() const;
        RenderProfile& GetRenderSettings();
        const RenderProfile& GetRenderSettings() const;

        void ApplyRenderSettings(const RenderProfile& profile);
        void ApplyVenuePreset(VenuePresetId presetId, bool resetToFactory = false);
        void SetActiveAssetKeys(const std::string& fieldKey, const std::string& robotKey);
        void RebuildSceneMaterials();
        bool SaveProfileStore(std::string* outError = nullptr);
        bool ReloadProfileStore(std::string* outError = nullptr);

        const std::vector<ArenaLight>& GetArenaLights() const;
        void SyncAllianceState(const std::string& activeAlliance, double matchTimeS);
        std::vector<LoadedGlbMaterialListView> GetLoadedGlbMaterials() const;
        const GpuFrameStats& GetGpuFrameStats() const;

        ShaderLibrary& GetShaderLibrary();
        bool CheckGlErrors(std::string* outError = nullptr) const;

        Camera& GetCamera();
        const Camera& GetCamera() const;
        Input& GetInput();
        const Input& GetInput() const;
        GLFWwindow* GetWindow();
        const GLFWwindow* GetWindow() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl;
    };
}
