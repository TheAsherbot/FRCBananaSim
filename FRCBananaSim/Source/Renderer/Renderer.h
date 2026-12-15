/**
 * @file Renderer.h
 * @brief OpenGL 3.3 Core rendering backend managing windowing, shaders, and draw passes.
 */

#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>
#include <glm/gtc/quaternion.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>
#include "Renderer/Camera.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Input.h"

struct GLFWwindow;

namespace FRCBananaSim::Core::ECS::Components
{
    struct WorldTransformComponent;
}

namespace FRCBananaSim::Renderer::Components
{
    struct MeshComponent;
}

namespace FRCBananaSim::Renderer
{
    struct PrimitiveInstance
    {
        glm::mat4 model{ 1.0f };
        glm::mat3 normalMatrix{ 1.0f };
        glm::vec4 color{ 1.0f };
    };

    /**
     * @class Renderer
     * @brief Manages the GLFW window context, primitive meshes, shaders, and frame presentation.
     *
     * Encapsulates all direct graphics API calls and third-party OpenGL headers behind a Pimpl
     * boundary, decoupling the rest of the engine from GLAD and GLFW.
     */
    class Renderer
    {
    public:
        using WorldTransformComponent = Core::ECS::Components::WorldTransformComponent;
        using MeshComponent = Components::MeshComponent;

        /**
         * @brief Initializes the GLFW window, loads OpenGL 3.3 function pointers, and compiles shaders.
         * @param width Viewport width in pixels.
         * @param height Viewport height in pixels.
         * @param title Window caption string.
         */
        Renderer(int width, int height, const char* title);

        /**
         * @brief Destructor. Destroys GL resources, programs, and terminates GLFW.
         */
        ~Renderer();

        Renderer(const Renderer&) = delete;
        Renderer& operator=(const Renderer&) = delete;

        /**
         * @brief Checks if the window and OpenGL context initialized successfully.
         * @return True if operational; false if window creation or shader compile failed.
         */
        bool IsValid() const;

        /**
         * @brief Checks if the GLFW window has received an exit request.
         * @return True if the window should close.
         */
        bool ShouldClose() const;

        /**
         * @brief Controls vertical synchronization (VSync).
         * @param enabled True to lock frame swaps to monitor refresh; false for uncapped/software-limited rates.
         */

        /**
         * @brief Polls events, updates camera/input, clears color and depth buffers.
         */
        void BeginFrame();

        /**
         * @brief Renders a single entity mesh transformed into world space.
         * @param mesh The visual shape and color descriptor.
         * @param worldTransform Global world position, rotation, and scale.
         */
        void DrawMesh(const MeshComponent& mesh, const WorldTransformComponent& worldTransform);

        /**
         * @brief Renders a batch of identical primitive shapes in a single instanced draw call.
         */
        void DrawPrimitiveInstanced(
            Components::PrimitiveShape shape,
            const PrimitiveInstance* instances,
            size_t count,
            bool depthWrite = true);

        /**
         * @brief Loads/caches a field GLB and computes its aligned engine-space transform.
         */
        bool GetGlbFieldTransform(
            const std::string& path,
            const glm::dvec3& visualOffsetM,
            double visualYawDeg,
            glm::vec3& outPos,
            glm::quat& outRot);

        /**
         * @brief Drains the DebugDraw line queue and submits line segments to the GPU.
         */
        void FlushDebugDraw();

        // Immediate-mode filled triangles (engine frame,
        // flat color) - indicator-light picked faces.
        void DrawTriangles(const std::vector<glm::vec3>& positions,
                           const glm::vec3& color);

        /**
         * @brief Swaps the OpenGL front and back buffers to present the frame.
         */
        void EndFrame();

        /**
         * @brief Provides mutable access to the active scene Camera.
         * @return Reference to Camera.
         */
        Camera& GetCamera();

        /**
         * @brief Provides read-only access to the active scene Camera.
         * @return Const reference to Camera.
         */
        const Camera& GetCamera() const;

        /**
         * @brief Provides access to the window Input subsystem.
         * @return Reference to Input.
         */
        Input& GetInput();

        /**
         * @brief Provides read-only access to the window Input subsystem.
         * @return Const reference to Input.
         */
        const Input& GetInput() const;

        /**
         * @brief Retrieves the active underlying GLFW window handle.
         * @return Pointer to the GLFWwindow instance.
         */
        GLFWwindow* GetWindow();

        /**
         * @brief Retrieves the active underlying GLFW window handle.
         * @return Const pointer to the GLFWwindow instance.
         */
        const GLFWwindow* GetWindow() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl;
    };
}