#include "Renderer/OffscreenViewportTest.h"

#include "Renderer/Camera.h"
#include "Renderer/Renderer.h"

#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <iostream>
#include <vector>

namespace FRCBananaSim::Tests
{
    void RunOffscreenViewportTest(TestContext& ctx)
    {
        std::cout << "[Test] Running OffscreenViewportTest...\n";

        Renderer::Renderer hostRenderer(640, 480, "OffscreenViewportTest", /*hiddenWindow=*/true);
        if (!hostRenderer.IsValid())
        {
            std::cout << "  [SKIP] OpenGL 3.3 context unavailable on this runner.\n";
            TEST_EXPECT_TRUE(ctx, true);
            return;
        }

        // 1. RenderViewport on the hidden-window Renderer + ghostOverlay
        Renderer::PrimitiveInstance cube;
        cube.model = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.25f, 0.0f)) *
                     glm::scale(glm::mat4(1.0f), glm::vec3(0.6f, 0.5f, 0.6f));
        cube.normalMatrix = glm::mat3(1.0f);
        cube.color = glm::vec4(0.85f, 0.25f, 0.20f, 1.0f);

        Renderer::RenderFrameSubmission sub;
        sub.opaquePrimitives.push_back(Renderer::PrimitiveBatchView{
            Renderer::Components::PrimitiveShape::Cube, &cube, 1 });

        Renderer::PrimitiveInstance ghostCube = cube;
        ghostCube.model = glm::translate(glm::mat4(1.0f), glm::vec3(0.4f, 0.25f, 0.0f)) *
                          glm::scale(glm::mat4(1.0f), glm::vec3(0.6f, 0.5f, 0.6f));
        Renderer::RenderFrameSubmission ghostSub;
        ghostSub.opaquePrimitives.push_back(Renderer::PrimitiveBatchView{
            Renderer::Components::PrimitiveShape::Cube, &ghostCube, 1 });

        Renderer::Camera cam(glm::vec3(0.0f, 1.4f, 2.8f));
        cam.SetMode(Renderer::Camera::Mode::Orbit);
        cam.orbitTarget = glm::vec3(0.0f, 0.25f, 0.0f);
        cam.orbitDistance = 2.6f;
        cam.yawDegrees = -90.0f;
        cam.pitchDegrees = -22.0f;

        Renderer::ViewportOptions opt;
        opt.showGrid = true;
        opt.shadowsEnabled = true;
        opt.ghostOverlay = &ghostSub;
        opt.ghostTint = glm::vec4(0.15f, 0.85f, 1.0f, 0.40f);

        const uint32_t texId = hostRenderer.RenderViewport("vp_left", cam, sub, 320, 240, opt);
        TEST_EXPECT_TRUE(ctx, texId != 0u);

        // Verify texture pixels are non-empty and not all zero
        std::vector<uint8_t> pixels(static_cast<size_t>(320) * 240u * 4u, 0);
        glBindTexture(GL_TEXTURE_2D, texId);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        glBindTexture(GL_TEXTURE_2D, 0);

        bool hasNonZeroRgb = false;
        for (size_t i = 0; i + 3 < pixels.size(); i += 4)
        {
            if (pixels[i] > 15 || pixels[i + 1] > 15 || pixels[i + 2] > 15)
            {
                hasNonZeroRgb = true;
                break;
            }
        }
        TEST_EXPECT_TRUE(ctx, hasNonZeroRgb);

        // 2. Verify main-sim backbuffer path still renders cleanly
        hostRenderer.BeginFrame();
        hostRenderer.RenderSceneFrame(sub);
        hostRenderer.FlushDebugDraw();
        hostRenderer.EndFrame();

        std::string glErr;
        TEST_EXPECT_TRUE(ctx, hostRenderer.CheckGlErrors(&glErr));

        // 3. Verify Renderer(ExternalContext) attaches to existing GL context and renders a viewport
        {
            Renderer::ExternalContext ext;
            ext.window = hostRenderer.GetWindow();
            Renderer::Renderer extRenderer(ext);
            TEST_EXPECT_TRUE(ctx, extRenderer.IsValid());
            const uint32_t extTex = extRenderer.RenderViewport("ext_vp", cam, sub, 256, 192, opt);
            TEST_EXPECT_TRUE(ctx, extTex != 0u);
            TEST_EXPECT_TRUE(ctx, extRenderer.CheckGlErrors(&glErr));
        }
    }
}
