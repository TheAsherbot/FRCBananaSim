/**
 * @file FieldVisualBuilder.cpp
 * @brief Shared ECS visual builder for FRC FieldManifest packs.
 */

#include "Renderer/Scene/FieldVisualBuilder.h"

#include <algorithm>
#include <system_error>

#include "Core/ECS/Components/TransformComponent.h"
#include "Core/ECS/Core/Scene.h"
#include "Field/FieldSchema.h"
#include "Physics/Components/ColliderComponent.h"
#include "Renderer/Components/MeshComponent.h"
#include "Renderer/Renderer.h"

namespace FRCBananaSim::Renderer
{
    using Core::ECS::Components::TransformComponent;
    using Core::ECS::Components::WorldTransformComponent;
    using Core::ECS::Core::Entity;
    using Core::ECS::Core::Scene;
    using Core::ECS::Core::invalidEntity;
    using Physics::Components::ColliderComponent;
    using Components::MeshComponent;
    using Components::PrimitiveShape;

    glm::quat FieldColliderEngineRotation(const Field::Collider& c)
    {
        const glm::quat qYaw = glm::angleAxis(glm::radians(static_cast<float>(c.yawDeg)), glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::quat qPitch = glm::angleAxis(glm::radians(static_cast<float>(-c.pitchDeg)), glm::vec3(1.0f, 0.0f, 0.0f));
        const glm::quat qRoll = glm::angleAxis(glm::radians(static_cast<float>(c.rollDeg)), glm::vec3(0.0f, 0.0f, 1.0f));
        glm::quat rot = qYaw * qPitch * qRoll;
        if (c.shape == "Bar")
        {
            rot = rot * glm::angleAxis(glm::radians(90.0f), glm::vec3(0.0f, 0.0f, 1.0f));
        }
        return rot;
    }

    void SetGroundVisualAlpha(Scene& scene, float alpha)
    {
        auto entities = scene.Query<ColliderComponent, MeshComponent>();
        for (Entity e : entities)
        {
            auto* col = scene.GetComponent<ColliderComponent>(e);
            auto* mesh = scene.GetComponent<MeshComponent>(e);
            if (col && mesh && col->isGround)
            {
                mesh->alpha = alpha;
            }
        }
    }

    void BuildFieldVisuals(
        Scene& scene,
        Renderer& renderer,
        const Field::FieldManifest& manifest,
        const std::filesystem::path& packDir,
        bool hideSolidMeshes,
        std::vector<Entity>& outVisualEntities,
        bool& outHasGlb,
        std::vector<std::pair<Entity, int>>& outIndicators)
    {
        outIndicators.clear();
        for (Entity vis : outVisualEntities)
        {
            if (vis != invalidEntity && scene.IsEntityValid(vis))
            {
                scene.DestroyEntity(vis);
            }
        }
        outVisualEntities.clear();
        outHasGlb = false;

        auto addVisualEntity = [&](const glm::vec3& pos, const glm::quat& rot, const glm::vec3& scale,
                                   PrimitiveShape shape, const glm::vec3& color, float alpha,
                                   const std::string& glbPath = std::string())
        {
            Entity vis = scene.CreateEntity();
            TransformComponent t;
            t.position = pos;
            t.rotation = rot;
            t.scale = scale;
            scene.AddComponent(vis, t);

            WorldTransformComponent wt;
            wt.worldPosition = pos;
            wt.worldRotation = rot;
            wt.worldScale = scale;
            scene.AddComponent(vis, wt);

            MeshComponent m;
            m.shape = shape;
            m.color = color;
            m.alpha = alpha;
            m.glbAssetPath = glbPath;
            scene.AddComponent(vis, m);
            outVisualEntities.push_back(vis);
        };

        if (!manifest.visualGlb.empty())
        {
            std::error_code ec;
            const std::filesystem::path glbPath = packDir / manifest.visualGlb;
            if (std::filesystem::exists(glbPath, ec))
            {
                glm::vec3 pos(0.0f);
                glm::quat rot(1.0f, 0.0f, 0.0f, 0.0f);
                if (renderer.GetGlbFieldTransform(
                        glbPath.string(), manifest.visualOffsetM, manifest.visualYawDeg, pos, rot))
                {
                    addVisualEntity(pos, rot, glm::vec3(1.0f), PrimitiveShape::GlbMesh,
                        glm::vec3(1.0f), hideSolidMeshes ? 0.0f : 1.0f, glbPath.string());
                    outHasGlb = true;
                }
            }
        }

        // Indicator lights render on top of GLB or colliders.
        for (int i = 0; i < static_cast<int>(manifest.indicatorLights.size()); ++i)
        {
            const auto& o = manifest.indicatorLights[i];
            if (!o.enabled) continue;
            if (!o.faceTrianglesM.empty()) continue; // face drawn per-frame
            glm::dvec3 ctr = o.centerM;
            glm::dvec3 half = o.halfExtentsM;
            double yaw = o.yawDeg, pitch = o.pitchDeg, roll = o.rollDeg;
            const glm::dvec3 engD = Field::FieldCoords::WpiNwuToEngine(
                ctr, manifest.fieldLengthM, manifest.fieldWidthM);
            glm::vec3 pos(static_cast<float>(engD.x), static_cast<float>(engD.y), static_cast<float>(engD.z));
            Field::Collider fake;
            fake.yawDeg = yaw;
            fake.pitchDeg = pitch;
            fake.rollDeg = roll;
            glm::quat rot = FieldColliderEngineRotation(fake);
            glm::vec3 scale(
                static_cast<float>(std::max(0.005, half.y) * 2.0),
                static_cast<float>(std::max(0.005, half.z) * 2.0),
                static_cast<float>(std::max(0.005, half.x) * 2.0));
            glm::vec3 col = o.alliance == "Red"
                ? glm::vec3(1.0f, 0.15f, 0.15f)
                : glm::vec3(0.15f, 0.35f, 1.0f);
            size_t before = outVisualEntities.size();
            addVisualEntity(pos, rot, scale, PrimitiveShape::Cube, col, 1.0f);
            if (outVisualEntities.size() > before)
            {
                outIndicators.push_back({ outVisualEntities.back(), i });
            }
        }

        if (outHasGlb)
        {
            // Hide the flat green ground mesh to prevent Z-fighting with the GLB carpet.
            SetGroundVisualAlpha(scene, 0.0f);
            return;
        }

        SetGroundVisualAlpha(scene, hideSolidMeshes ? 0.0f : 1.0f);

        for (const auto& c : manifest.colliders)
        {
            if (c.hidden) continue;

            const glm::dvec3 engD = Field::FieldCoords::WpiNwuToEngine(
                c.centerM, manifest.fieldLengthM, manifest.fieldWidthM);
            const glm::vec3 pos(static_cast<float>(engD.x), static_cast<float>(engD.y), static_cast<float>(engD.z));
            const glm::quat rot = FieldColliderEngineRotation(c);

            glm::dvec3 h = c.halfExtentsM;
            h.x = std::max(0.005, h.x);
            h.y = std::max(0.005, h.y);
            h.z = std::max(0.005, h.z);

            PrimitiveShape shape = PrimitiveShape::Cube;
            glm::vec3 scale(
                static_cast<float>(h.y * 2.0),
                static_cast<float>(h.z * 2.0),
                static_cast<float>(h.x * 2.0));

            if (c.shape == "Sphere")
            {
                const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max({ h.x, h.y, h.z }));
                shape = PrimitiveShape::Sphere;
                scale = glm::vec3(r * 2.0f);
            }
            else if (c.shape == "Bar")
            {
                const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : h.x);
                const float hh = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : h.y);
                shape = PrimitiveShape::Cylinder;
                scale = glm::vec3(r * 2.0f, hh * 2.0f, r * 2.0f);
            }
            else if (c.shape == "Cylinder")
            {
                const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
                const float hh = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : h.z);
                shape = PrimitiveShape::Cylinder;
                scale = glm::vec3(r * 2.0f, hh * 2.0f, r * 2.0f);
            }
            else if (c.shape == "Capsule")
            {
                const float r = static_cast<float>(c.radiusM > 0 ? c.radiusM : std::max(h.x, h.y));
                const float hh = static_cast<float>(c.halfHeightM > 0 ? c.halfHeightM : std::max(0.01, h.z - r));
                shape = PrimitiveShape::Cylinder;
                scale = glm::vec3(r * 2.0f, (hh + r) * 2.0f, r * 2.0f);
            }

            addVisualEntity(pos, rot, scale, shape,
                c.oneWay ? glm::vec3(0.30f, 0.72f, 0.88f) : glm::vec3(0.55f, 0.60f, 0.68f),
                hideSolidMeshes ? 0.0f : (c.oneWay ? 0.35f : 0.85f));
        }
    }
}
