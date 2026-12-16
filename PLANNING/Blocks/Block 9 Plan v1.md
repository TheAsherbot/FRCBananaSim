# Block 9 Implementation Plan: Rendering 1 — PBR, GlTF 2.0 Assets, Arena Lighting, Shadows & Visual Studio

> [!NOTE]
> **Scope Context (Block 8C Skipped):** Block 8C (6-robot refactor, headless fleet runner, season-pack scoring rules) is intentionally deferred. Block 9 builds directly on the existing OpenGL 3.3 Core `Renderer`, `RenderSystem`, `GlbMeshLoader`, `MatchController`, and `Main.cpp` ImGui HUD already in the repository, with zero dependency on Block 8C.

---

## Design Philosophy

Block 9 is architected around four core rendering and UX principles:

1. **Maximum Fidelity with Zero-Friction Configurability (Progressive Disclosure)**
   The engine ships with a reference-grade Physically Based Rendering (PBR) pipeline—full glTF 2.0 metallic-roughness + KHR material extensions, multi-mode dynamic shadows, live Image-Based Lighting (IBL), and HDR tone mapping—enabled cleanly out of the box. Every subsystem exposes both **curated 1-click presets** and **full low-level overrides** directly inside the live simulator, eliminating any need to bounce between external tools (`FieldBuilder`, `SidecarConfigurator`, or `CalibrationConfigurator`) just to dial in visuals for a robot or venue.
2. **Parametric Abstraction Over Manual Placement**
   Users should never have to place 12 ceiling lights by hand in 3D space. Instead, overhead lighting is driven by **Parametric Arena Rig Synthesis** rooted in real FRC venue standards (ceiling height, fixture form factor, ceiling arrangement pattern, fixture count, correlated color temperature in Kelvin, and beam spread). An explicit **"Fine-Tune Individual Lights"** pop-out remains one click away at the bottom for surgical adjustments.
3. **Graceful Degradation & Fidelity Tiering**
   Every heavy rendering feature (Cook-Torrance PBR, IBL, normal/AO maps, clearcoat, multi-light shadows, PCSS/VSM filtering, procedural wear) scales down cleanly across **five switchable fidelity tiers** (*Ultra → High → Medium → Low/Legacy → Diagnostic Clay*). Users can trade visual realism for framerate on any hardware or isolate geometry/lighting issues during robot testing.
4. **Non-Destructive, CAD-Resilient Material Intelligence**
   Inspecting `FE-2026- REBUILT™ Playing Field MAX QUALITY.glb` (`ONSHAPE BY PTC INC, 1.225`) confirms that even at maximum export quality, native Onshape `.glb` exports emit `TEXCOORD_0`, `alphaMode: BLEND`, and rich semantic node names across `12,002` nodes (`429` unique meshes), **while emitting `0` textures and setting `metallicFactor = 0.0`, `roughnessFactor = 1.0` on all 41 materials**. Block 9 resolves this without altering CAD workflows: it supports the **complete glTF 2.0 PBR specification** for textured assets (e.g., Blender-polished or official field `.glb`s) while applying **Semantic Material Inference**, **Tri-Planar/UV Procedural Match Wear (Scratches & Scuffs)**, and **Non-Destructive In-Sim Material Overrides** stored strictly in simulator render profiles—never modifying `manifest.json`, `sidecar.json`, or `calibrated.json`.

---

## User Review Required

> [!IMPORTANT]
> **Key Architectural Decisions Locked In:**
> 1. **Config Persistence:** Global Render Profiles + optional non-destructive per-field / per-robot visual overrides are stored in a new `FRCBananaSim/Resources/Config/render_profiles.json` file. `manifest.json`, `sidecar.json`, and `calibrated.json` are never modified.
> 2. **Third-Party Dependency Addition:** Adds single-header `stb_image.h` under `External/stb/` to decode embedded PNG/JPEG glTF textures and optional custom `.hdr` equirectangular environment maps.
> 3. **Onshape `.glb` Scaling (`239.5 MB`, `12,002` nodes):** Upgrades `GlbMeshLoader` and `Renderer` from node-flattening to **instanced mesh+material batching** and culls `alpha == 0.0` CAD helper volumes (e.g., Onshape material index `26`) so large fields render smoothly across shadow passes.
> 4. **Zero-Change to `FusionAddin`:** All material inference, glTF loading, and visual overrides live inside the C++ engine (`FRCBananaEngine` / `FRCBananaSim`).

---

## System Architecture Overview

```mermaid
flowchart TD
    subgraph Assets ["Asset & Config Inputs"]
        GLB["Onshape / Textured .glb\n(Fields & Robots)"]
        CFG["render_profiles.json\n(Global + Per-Field/Robot Overrides)"]
        HDR["Optional Custom .hdr"]
    end

    subgraph Engine ["Block 9 C++ Rendering Core (FRCBananaEngine)"]
        LOADER["GlbMeshLoader v2\n(glTF 2.0 + KHR + stb_image + Instancing)"]
        MAPPER["SmartMaterialMapper\n(Onshape Semantic PBR + Scratches)"]
        RIG["ArenaLightingRig\n(Parametric Venue Generator + Individual Edits)"]
        SHADOW["ShadowSystem\n(CSM / Spot Atlas / Cubemap / Hybrid\nHard / PCF / Poisson / PCSS / VSM)"]
        IBL["IblEnvironment\n(Live Procedural Arena Cubemap\nIrradiance + Prefilter + BRDF LUT)"]
        PBR["PBR & Alliance Emissive Pipeline\n(5 Tiers + Clearcoat + Match Wear)"]
        POST["HDR FBO & Post Pass\n(ACES / AgX / Reinhard / Bloom)"]
    end

    subgraph UI ["Main Simulator In-App UI (Main.cpp)"]
        STUDIO["Visual & Lighting Studio\n(Quick Setup w/ Tooltips | Materials | Expert)"]
        FINETUNE["Pop-Out: Fine-Tune Individual Lights"]
    end

    GLB --> LOADER --> MAPPER --> PBR
    CFG <--> STUDIO
    STUDIO --> RIG
    STUDIO --> SHADOW
    STUDIO --> PBR
    STUDIO --> POST
    FINETUNE <--> RIG
    RIG --> SHADOW
    RIG --> IBL
    HDR --> IBL
    IBL --> PBR
    SHADOW --> PBR
    PBR --> POST
```

---

## Proposed Changes

### Component 1: External Dependencies & Render Profile Persistence

Add image decoding support and a clean, non-destructive profile storage layer so user settings survive across sessions and support per-field / per-robot overrides without touching protected config files.

#### [NEW] `External/stb/stb_image.h`
- Vendor standard single-header `stb_image.h` (public domain / MIT) and include `External/stb` in root `CMakeLists.txt`.
- Used for decoding embedded glTF PNG/JPEG images (`stbi_load_from_memory`) and custom HDR equirectangular maps (`stbi_loadf`).

#### [NEW] `FRCBananaSim/Source/Renderer/RenderSettings.h`
#### [NEW] `FRCBananaSim/Source/Renderer/RenderSettings.cpp`
- Defines the unified configuration structs serialized via `nlohmann/json` to `FRCBananaSim/Resources/Config/render_profiles.json`:
  - `enum class RenderFidelityTier { Ultra, High, Medium, LowLegacy, DiagnosticClay };`
  - `enum class DiagnosticChannelMode { None, Clay, Albedo, Normals, Roughness, Metallic, AmbientOcclusion, ShadowCascades, WireframeOverlay };`
  - `enum class ShadowProjectionMode { Off, CascadedDirectional, MultiSpotAtlas, PointCubemap, HybridCsmPlusSpotAtlas };`
  - `enum class ShadowFilterMode { Hard, Pcf3x3, Pcf5x5, RotatedPoisson, Pcss, Vsm };`
  - `enum class ToneMapMode { AcesFilmic, AgX, Reinhard, NeutralUncharted2, LinearOff };`
  - `enum class FixtureType { UfoHighBay, LinearHighBay, StadiumNarrowSpot, PerimeterTruss, SkylightPanel };`
  - `enum class RigArrangement { UniformGrid, ParallelTrussRows, PerimeterRing, ChampionshipCluster, SingleOverheadKey };`
  - `enum class SurfaceWearPreset { FactoryNew, LightPractice, RegionalScratched, ChampionshipWorn, Custom };`
  - `enum class AllianceEmissiveMode { MatchSync, ForceRed, ForceBlue, CustomRgb, RainbowCycle, Off };`
  - `struct RenderProfile`: bundles `ArenaRigParams`, `ShadowSettings`, `IblSettings`, `SurfaceWearSettings`, `PostProcessSettings`, `AllianceEmissiveSettings`, `SmartPbrSettings`, and a map of `MaterialOverrideEntry` keyed by material name / semantic ID.
  - Built-in presets factory (`CreateVenuePreset(...)`):
    - **Championship Arena** (5000K, 12 UFO High-Bays in Uniform Grid at 11m, Hybrid CSM + Spot Atlas, PCSS, ACES, Light Practice wear)
    - **High School Gymnasium** (4000K, 8 Linear High-Bays in Parallel Rows at 8.5m, Spot Atlas, VSM soft shadows)
    - **Team Machine Shop** (3500K–4500K, 4 Linear Shop Strips at 4.5m, Regional Scratched wear)
    - **Broadcast Studio** (5500K, Perimeter Truss + Key, High-res PCSS, strong IBL)
    - **Performance / Legacy Fast** (`LowLegacy` tier, Shadows Off or single CSM Hard, no IBL convolution)
  - Supports saving/loading global active profile plus optional per-field (`fieldKey`) and per-robot (`robotKey`) overrides.

---

### Component 2: Full glTF 2.0 (`.glb`) Loader, GPU Instancing & Smart Onshape PBR Mapper

Upgrade the existing `GlbMeshLoader` from basic vertex+baseColor extraction to full glTF 2.0 material/texture/extension parsing while preserving instancing for massive Onshape assemblies (`12,002` nodes).

#### [MODIFY] `FRCBananaSim/Source/Renderer/GlbMeshLoader.h`
#### [MODIFY] `FRCBananaSim/Source/Renderer/GlbMeshLoader.cpp`
- **Extended Vertex & Primitive Support:**
  - Parse `POSITION`, `NORMAL`, `TEXCOORD_0`, `TEXCOORD_1`, `TANGENT` (vec4 with handedness `w`), and `COLOR_0` (vec3/vec4 normalized integer or float).
  - When `TANGENT` is absent (such as in Onshape `.glb`s) and `TEXCOORD_0` is present, compute smooth per-vertex tangents from triangle edges & UVs; otherwise build an orthonormal basis from `NORMAL`.
- **Full glTF 2.0 Material, Texture & KHR Extension Parsing:**
  - `GlbTextureData`: raw decoded RGBA8 pixels (or kept encoded until GPU upload), width, height, sRGB flag, and `GlbSamplerDesc` (`minFilter`, `magFilter`, `wrapS`, `wrapT`).
  - `GlbMaterialDesc`:
    - Core PBR: `baseColorFactor`, `metallicFactor`, `roughnessFactor`, `emissiveFactor`, `alphaMode` (`Opaque`, `Mask`, `Blend`), `alphaCutoff`, `doubleSided`.
    - Texture bindings (index + `texCoord` set + `KHR_texture_transform` offset/scale/rotation): `baseColorTexture`, `metallicRoughnessTexture`, `normalTexture` (+ `normalScale`), `occlusionTexture` (+ `occlusionStrength`), `emissiveTexture`.
    - KHR extensions:
      - `KHR_materials_clearcoat` (`clearcoatFactor`, `clearcoatRoughnessFactor`, textures, normal texture)
      - `KHR_materials_emissive_strength` (`emissiveStrength`)
      - `KHR_materials_unlit` (`unlit`)
      - `KHR_materials_specular` & `KHR_materials_ior` (`ior`, `specularFactor`, `specularColorFactor`)
  - **Node Hierarchy & Semantic Metadata Extraction:**
    - Instead of flattening all `12,002` nodes into giant duplicated mesh arrays, store unique `GlbMeshPrimitive` entries and `GlbMeshInstance` entries (`nodeName`, `parentName`, `worldTransform`, `meshIndex`, `primitiveIndex`, `materialIndex`, `isOnshapeBody`).
    - Retain backward-compatible `LoadedGlbModel` helper bounds (`ComputeRobustGlbBounds`, `GlbFieldModelMatrix`) so `GetGlbFieldTransform` and `FieldLoader` continue working seamlessly.
    - Automatically flag/skip `alphaMode == Blend && baseColorFactor.a <= 0.001f` helper geometry (e.g., Onshape invisible CAD bounding volumes) unless diagnostic visibility is toggled on.

#### [NEW] `FRCBananaSim/Source/Renderer/SmartMaterialMapper.h`
#### [NEW] `FRCBananaSim/Source/Renderer/SmartMaterialMapper.cpp`
- **Semantic PBR Inference for Raw CAD `.glb`s (Onshape):**
  - Triggers when a material has `no textures`, `metallicFactor == 0.0f`, `roughnessFactor >= 0.99f` (or when Onshape generator `"ONSHAPE"` is detected) and Smart Onshape PBR is enabled.
  - Classifies each `(materialName, nodeNameHint, baseColorFactor, alphaMode)` into realistic FRC material archetypes:
    - **Polycarbonate / Clear Guardrail** (`alpha < 0.99` or name matches `polycarb|lexan|window|shield|acrylic`): `metallic=0.0`, `roughness=0.08`, `clearcoat=0.9`, `clearcoatRoughness=0.05`, `ior=1.58`, `wearCategory=Plastic`.
    - **FRC Bilinear Carpet** (name matches `carpet|turf|floor`): `metallic=0.0`, `roughness=0.92`, subtle procedural fabric weave micro-normal/roughness boost, `wearCategory=Carpet`.
    - **Anodized / Machined Aluminum & Metals** (name matches `aluminum|al |frame|extrusion|gusset|plate|bracket|shaft|gear|sprocket|steel|bearing|hub` or near-neutral mid-grey metallic palette): `metallic=0.88`, `roughness=0.30`, `wearCategory=Metal`.
    - **Gaffer / Electrical Tape & Bumpers** (name matches `tape|bumper|cordura|fabric|vinyl`): `metallic=0.0`, `roughness=0.72` (tape `0.45` with sheen), `wearCategory=Matte`.
    - **Rubber / Urethane Wheels & Rollers** (name matches `rubber|wheel|tread|colson|urethane|roller|silicone`): `metallic=0.0`, `roughness=0.68`, `wearCategory=Matte`.
    - **Alliance LEDs / Scoring Panels** (name matches `alliance|led|light|emissive|strip|beacon` + bright red/blue hue): tagged as Alliance Emissive candidate.
  - Produces a non-destructive `ResolvedMaterial` list inspectable and editable live in the Material Studio tab.

---

### Component 3: Parametric Overhead Arena Lighting Rig & All Shadow Mapping Configurations

Build an industry-accurate FRC arena lighting synthesizer and a multi-configuration GPU shadow backend.

#### [NEW] `FRCBananaSim/Source/Renderer/ArenaLightingRig.h`
#### [NEW] `FRCBananaSim/Source/Renderer/ArenaLightingRig.cpp`
- **Parametric Generator (`GenerateArenaLights(const ArenaRigParams& params)`):**
  - Computes light positions, aim vectors, beam angles (`innerConeDeg`, `outerConeDeg`), area radii, and RGB color from Kelvin (`2700K–6500K` Tanner/Planckian locus approximation + CRI tint) without manual coordinates:
    - `UniformGrid`: Automatically factors `lightCount` into `(cols, rows)` matching the arena aspect ratio (`~16.5m × 8.2m` scalable footprint), enforcing even overlap (inspired by the IES 1.5× spacing-to-height uniformity rule).
    - `ParallelTrussRows`: Splits lights across 2 or 3 longitudinal overhead trusses with slight inward tilt for vertical robot illumination.
    - `PerimeterRing`: Distributes lights around a rectangular overhead catwalk perimeter aimed inward toward the field center, minimizing top-down center glare.
    - `ChampionshipCluster`: Dense central competition rig + 4 corner fill fixtures.
    - `SingleOverheadKey`: Classic 1-light directional/spot setup for maximum speed or sharp diagnostic shadows.
  - Supports **Fixture Type Profiles**:
    - `UfoHighBay`: `105°` symmetric cone, crisp falloff.
    - `LinearHighBay`: `120°` wide soft fill, gentle attenuation, larger virtual blocker size for softer PCSS/VSM penumbras.
    - `StadiumNarrowSpot`: `50°` focused punch, higher peak candela, dramatic shadows.
    - `PerimeterTruss`: `75°` aimed inward at field centerline.
    - `SkylightPanel`: `150°` ultra-soft diffused fill.
  - **Individual Light Overrides:** Stores optional per-index deltas (`enabled`, `posOffset`, `aimOffset`, `colorOverride`, `intensityScale`, `castsShadow`) edited in the **"Fine-Tune Individual Lights"** pop-out window. Re-running parametric generation preserves or resets deltas cleanly via an explicit *"Reset Fine-Tuning"* action.

#### [NEW] `FRCBananaSim/Source/Renderer/ShadowSystem.h`
#### [NEW] `FRCBananaSim/Source/Renderer/ShadowSystem.cpp`
- **Unified Multi-Mode GPU Shadow Backend (OpenGL 3.3 Core):**
  - **Shadow Projection Modes:**
    1. **Cascaded Shadow Map (`CascadedDirectional`)**: `GL_TEXTURE_2D_ARRAY` with 2–4 logarithmic/practical cascades centered around the camera frustum + texel-grid snapping to prevent shadow swimming.
    2. **Multi-Spot Perspective Shadow Atlas (`MultiSpotAtlas`)**: Single large depth (or RG32F for VSM) texture atlas (`2048²` or `4096²`) subdivided into a `2×2`, `3×3`, or `4×4` tile grid supporting up to **16 simultaneous shadow-casting overhead arena fixtures**, each rendering a frustum-culled depth pass into its assigned tile!
    3. **Omnidirectional Point Cubemap (`PointCubemap`)**: `GL_TEXTURE_CUBE_MAP` (or cubemap atlas / top-slots for up to 4 point lights) using 6 face passes with world-space distance depth for `360°` wide bare bulbs.
    4. **Hybrid (`HybridCsmPlusSpotAtlas`)**: Combines 2-cascade global arena key + up to 8 local high-bay spot tiles in the atlas—delivering both crisp close-up robot shadows and realistic multi-fixture overlapping field shadows.
    5. **Off (`Off`)**: Bypasses all shadow passes.
  - **Shadow Filtering Modes** (compiled via shader `#define` variants or runtime mode switch):
    - `Hard`: Single depth compare.
    - `Pcf3x3` / `Pcf5x5`: Hardware/manual bilinear PCF kernel.
    - `RotatedPoisson`: 16-tap per-pixel rotated Poisson disk (eliminates PCF banding without excessive taps).
    - `Pcss`: 2-stage blocker search + variable-radius Poisson PCF scaled by fixture virtual emitter size (realistic contact-hardening arena shadows!).
    - `Vsm`: 2-channel `(depth, depth²)` moments rendered to `GL_RG32F` atlas/cascades + separable 2-pass Gaussian blur + Chebyshev upper-bound test with light-bleed reduction.

---

### Component 4: Live Procedural Arena IBL, PBR Shaders, Match Wear & Alliance Emissives

Upgrade the core OpenGL 3.3 shader pipeline and `Renderer` to support full Cook-Torrance PBR, tri-planar surface scratches, dynamic IBL, alliance emissives, and HDR post-processing.

#### [NEW] `FRCBananaSim/Source/Renderer/IblEnvironment.h`
#### [NEW] `FRCBananaSim/Source/Renderer/IblEnvironment.cpp`
- **Live Procedural Arena Cubemap Synthesizer:**
  - Whenever `ArenaLightingRig` or `IblSettings` changes (debounced cleanly on parameter edit), renders a 6-face floating-point HDR cubemap (`GL_RGBA16F`) representing the virtual FRC venue: ceiling trusses + glowing overhead fixtures at their exact parametric positions/Kelvin colors, dark arena rafters, perimeter walls, and subtle bounced carpet floor tint.
  - Optionally loads a user-specified `.hdr` equirectangular image (`stbi_loadf`) and converts it to the HDR environment cubemap.
- **GPU IBL Precomputation Passes:**
  - `IrradianceCubemap` (`32×32×6` `GL_RGBA16F`): Hemisphere cosine convolution for diffuse IBL.
  - `PrefilteredEnvMap` (`128×128×6` mip-chain `GL_RGBA16F`): GGX importance-sampled specular reflections across roughness `0.0 → 1.0`.
  - `BrdfLut` (`256×256` `GL_RG16F`): Split-sum environment BRDF lookup table generated once at startup.

#### [NEW] `FRCBananaSim/Source/Renderer/ShaderLibrary.h`
#### [NEW] `FRCBananaSim/Source/Renderer/ShaderLibrary.cpp`
- Manages GLSL 3.30 shader compilation with `#define` permutation caching (fidelity tier, shadow projection, shadow filter, instanced vs static mesh) and clean error logging.
- **Core Fragment Pipeline (`pbr_main.frag`):**
  - **5 Fidelity Tiers:**
    - `Ultra`: Full Cook-Torrance (GGX/Smith/Schlick) + `KHR_materials_clearcoat` + `KHR_materials_specular/ior` + IBL + Normal/AO/Emissive maps + `KHR_texture_transform` + Procedural Match Wear/Scratches.
    - `High`: Cook-Torrance PBR + IBL + Normal/AO maps.
    - `Medium`: Direct analytical Cook-Torrance PBR only (no IBL cubemaps, no normal maps).
    - `LowLegacy`: Blinn-Phong / hemisphere basic lit (`baseColorFactor` + optional diffuse texture)—matching legacy Block 8 look & speed.
    - `DiagnosticClay`: White-clay Lambert + optional channel inspectors (Albedo / Normal / Roughness / Metallic / AO / Cascade tint / Wireframe).
  - **Procedural Match Wear & Micro-Scratch Layer:**
    - Evaluates multi-scale directional 3D tri-planar / object-space scratch & scuff noise (works identically on textured `.glb`s and UV-less CAD parts!).
    - Increases effective `roughness` along micro-scratches, attenuates `clearcoat` gloss in scuffed zones, and injects subtle scratch tangent-normal perturbations—breaking up overly sterile mirror reflections on polycarbonate shields, chassis rails, and field walls.
    - Controlled by `SurfaceWearPreset` (`FactoryNew`, `LightPractice`, `RegionalScratched`, `ChampionshipWorn`, `Custom`), `wearIntensity` (`0..1`), `scratchScale`, and `wearTargetMask`.
  - **Dual-Source Alliance Emissive Panels:**
    - Applies per-material / per-node alliance emissive overrides (`MatchSync`, `ForceRed`, `ForceBlue`, `CustomRgb`, `RainbowCycle`, `Off`) + HDR `emissiveStrength` multiplier + subtle pulse waveform.
    - `RenderSystem` also renders procedural alliance emissive strips on driver-station / bumper indicators when present.

#### [MODIFY] `FRCBananaSim/Source/Renderer/Renderer.h`
#### [MODIFY] `FRCBananaSim/Source/Renderer/Renderer.cpp`
#### [MODIFY] `FRCBananaSim/Source/Renderer/Systems/RenderSystem.h`
#### [MODIFY] `FRCBananaSim/Source/Renderer/Systems/RenderSystem.cpp`
#### [MODIFY] `FRCBananaSim/Source/Renderer/Components/MeshComponent.h`
- Replace single forward-pass default framebuffer rendering with:
  1. **Shadow Pass(es)** via `ShadowSystem` (instanced GLB batches + instanced robot/piece primitives).
  2. **HDR Offscreen Framebuffer (`GL_RGBA16F` + MSAA resolve or depth-stencil)** for the main viewport.
  3. **Optional Arena Skybox / Venue Backdrop** pass.
  4. **Opaque Instanced Pass** (both `PrimitiveShape` buckets and `GlbMesh` `(mesh, primitive)` GPU-instanced batches!).
  5. **Transparent (`alphaMode::Blend`) Back-to-Front Sorted Pass** (e.g., polycarbonate shields on `FE-2026- REBUILT™ Playing Field MAX QUALITY.glb` and translucent robot covers) with `depthWrite = false`.
  6. **HDR Post-Processing Pass**: Optional separable Bloom (for bright LEDs/alliance panels/ceiling lights) + selectable Tone Mapping (`ACES`, `AgX`, `Reinhard`, `Neutral`, `Linear`) + sRGB gamma output.
  7. **Debug Lines & ImGui Pass** (drawn cleanly on top of the tone-mapped frame).
- Expose clean public methods on `Renderer` for `RenderSettings& GetRenderSettings()`, `ApplyRenderSettings(...)`, `ArenaLightingRig& GetLightingRig()`, `SmartMaterialMapper& GetMaterialMapper()`, `GetGpuFrameStats()`, and `SyncAllianceState(AllianceState)`.

---

### Component 5: Two-Tier "Visual & Lighting Studio" UI (`Main.cpp`)

Deliver maximum configurability inside the simulator with approachable presets, plain-English tooltips, and zero clutter.

#### [NEW] `FRCBananaSim/Source/Renderer/UI/VisualStudioPanel.h`
#### [NEW] `FRCBananaSim/Source/Renderer/UI/VisualStudioPanel.cpp`
- **Accessible directly from `Main.cpp` Top Menu Bar (`View -> Visual & Lighting Studio`) & compact HUD pill.**
- **Tab 1 — Quick Setup (Tooltip-Rich, Beginner-Friendly):**
  - **1-Click Venue Preset Dropdown** (*Championship Arena*, *High School Gym*, *Machine Shop*, *Broadcast Studio*, *Legacy Fast*) + Save/Reset Profile buttons.
  - **Graphics & Material Quality** (*Ultra PBR + Clearcoat*, *High PBR*, *Medium Fast PBR*, *Low / Legacy Basic Lit*, *Clay Diagnostic*) + Smart Onshape PBR toggle.
  - **Arena Ceiling Lights (No Manual Coordinates!)**:
    - *Fixture Type* (`UFO High-Bay`, `Linear High-Bay`, `Stadium Spot`, `Perimeter Truss`, `Skylight Panel`)
    - *Ceiling Arrangement* (`Uniform Grid`, `Parallel Truss Rows`, `Perimeter Ring`, `Championship Cluster`, `Single Key`)
    - *Number of Lights* (`1–24`), *Ceiling Height* (`5–18 m`), *Beam Angle*, *Light Color (Kelvin 2700K–6500K with color swatch preview or Custom RGB)*, *Brightness / Dimmer*
  - **Shadows**:
    - *Shadow Mode* (`Off`, `Cascaded (CSM)`, `Multi-Spot Atlas`, `Point Cubemap`, `Hybrid CSM + Spot Atlas`)
    - *Shadow Softness / Filter* (`Hard`, `PCF 3×3`, `PCF 5×5`, `Rotated Poisson`, `PCSS (Contact-Hardening)`, `VSM (Ultra-Soft)`)
    - *Shadow Quality / Resolution* (`512`–`4096`)
  - **Match Wear & Scratches**:
    - *Surface Condition* (`Brand New`, `Light Practice`, `Regional Scratched`, `Championship Battle-Worn`, `Custom`) + *Scratch Intensity* slider & *Apply To* checkboxes (Polycarbonate / Metals / Field).
  - **Alliance Emissive Panels**:
    - *Mode* (`Sync to Match`, `Force Red`, `Force Blue`, `Custom Color`, `Rainbow`, `Off`) + *Brightness* slider.
  - **Every single control in Tab 1 includes a clear `(?)` / hover tooltip** explaining in plain English what it changes visually and its GPU cost (e.g., *"PCSS softens shadows the farther an object is from the floor, just like real overhead gym lights—moderate GPU cost"*).
  - Bottom action bar: **"Fine-Tune Individual Lights..."** button → opens the standalone collapsible `IndividualLightEditorWindow` listing each generated ceiling fixture (`Light #1..N`) with toggles for `Enabled`, `Cast Shadow`, `Position Nudge`, `Aim Nudge`, `Color/Intensity`.
- **Tab 2 — Materials & Overrides:**
  - Lists every material found in the active Field & Robot `.glb`s (with color swatch, source tag `[Onshape Inferred]` vs `[glTF Texture]`, and live node match count).
  - Clicking a material opens inline PBR sliders (`Base Color`, `Metallic`, `Roughness`, `Clearcoat`, `Emissive`, `Alpha`, `Scratch Multiplier`, `Double-Sided`, `Alliance Link`) + *"Save as Field/Robot Override"* (persisted in `render_profiles.json`).
- **Tab 3 — Expert & Diagnostics:**
  - IBL Environment controls (*Live Procedural Arena*, *Custom `.hdr` Browse*, *Skybox Backdrop Style*, *IBL Intensity*).
  - Tone Mapping (`ACES`, `AgX`, `Reinhard`, `Neutral`, `Off`), Exposure EV, HDR Bloom toggle/threshold.
  - Shadow Bias / Normal Offset / Cascade Split Lambda / VSM Bleed Reduction.
  - Diagnostic Channel View (`Clay`, `Albedo`, `Normals`, `Roughness`, `Metallic`, `AO`, `Shadow Cascades`, `Wireframe`) + per-pass GPU timing readout.

#### [MODIFY] `FRCBananaSim/Source/Main.cpp`
#### [MODIFY] `FRCBananaSim/CMakeLists.txt`
- Wire `VisualStudioPanel` into `Main.cpp`'s ImGui loop and pass active `MatchController` alliance state into `Renderer::SyncAllianceState(...)`.
- Add new source files under `FRCBananaEngine` in `FRCBananaSim/CMakeLists.txt` and add `External/stb` include path.

---

## Verification Plan

### Automated Tests
1. **Build Verification (Windows CMake + MSVC):**
   - Configure and build `FRCBananaEngine`, `FRCBananaSim`, and `FRCBananaSim_Tests`:
     `cmake --build build --config Debug --target FRCBananaSim FRCBananaSim_Tests` (exact build directory checked before running).
2. **New Unit & Integration Tests (`FRCBananaSim/Tests/Renderer/Block9RenderTests.cpp` registered in `CMakeLists.txt`):**
   - **glTF 2.0 Loader & KHR Extensions Test:** Verify parsing of `TEXCOORD_0`, `TANGENT` synthesis, embedded PNG texture decoding via `stb_image`, `KHR_materials_clearcoat`, `KHR_materials_emissive_strength`, `KHR_texture_transform`, `alphaMode` (`OPAQUE`/`MASK`/`BLEND`), and instancing preservation on `FRCBananaSim/Resources/Fields/FE-2026- REBUILT™ Playing Field MAX QUALITY.glb` (confirming `429` meshes, `41` materials, `alpha == 0` helper culling, and sub-second/bounded memory footprint).
   - **Smart Onshape Semantic Mapper Test:** Verify that Onshape's `metallic=0, roughness=1` materials in `FE-2026- REBUILT™ Playing Field MAX QUALITY.glb` map accurately to Polycarbonate (`alpha < 1`), Carpet, Tape, and Metal archetypes without mutating any `.glb` or JSON config file.
   - **Parametric Arena Rig & Kelvin Math Test:** Verify `UniformGrid`, `ParallelTrussRows`, `PerimeterRing`, `ChampionshipCluster`, and `SingleOverheadKey` across `lightCount` `1..24`, valid non-NaN aim vectors, Kelvin-to-RGB accuracy (`2700K` warm vs `5000K` neutral-white), and non-destructive merge with individual light overrides.
   - **RenderSettings Persistence & Rule Compliance Test:** Verify JSON round-trip of `render_profiles.json` (global + per-field/robot overrides) and assert `sidecar.json`, `manifest.json`, and `calibrated.json` remain untouched.
   - **GPU Shader & Offscreen Pipeline Smoke Test:** Instantiate `Renderer` (or headless OpenGL 3.3 context), compile **every** shader permutation (all 5 fidelity tiers × all 5 shadow projection modes × all 6 filter modes), generate the procedural IBL cubemaps + BRDF LUT, and execute a frame with `ShadowSystem` + `IblEnvironment` + HDR Tone Mapping checking `glGetError() == GL_NO_ERROR`.
3. **Full Existing Regression Suite:**
   - Run `ctest --test-dir build -C Debug --output-on-failure` to ensure zero regressions across existing tests.

### Manual Verification
1. Launch `FRCBananaSim` with `FE-2026- REBUILT™ Playing Field MAX QUALITY.glb` and an active robot (`Robot Comp 2`):
   - Verify smooth interactive framerate (`60+ FPS` target on GPU) and confirm translucent polycarbonate field walls render cleanly over the carpet and game pieces.
2. Open **Visual & Lighting Studio** (`Quick Setup` tab):
   - Hover controls to verify plain-English tooltips appear and explain each option clearly.
   - Switch **Venue Presets** (*Championship Arena* → *High School Gym* → *Machine Shop*) and adjust **Number of Lights**, **Fixture Type**, **Ceiling Arrangement**, and **Kelvin**—confirming overhead light positions, shadow angles, and IBL reflections on metallic/polycarbonate parts update live.
   - Cycle all **Shadow Modes** (`CSM`, `Multi-Spot Atlas`, `Point Cubemap`, `Hybrid`) and **Filter Modes** (`Hard`, `PCF`, `Rotated Poisson`, `PCSS`, `VSM`)—confirming zero shader/render artifacts and realistic contact-hardening vs soft shadows.
   - Click **"Fine-Tune Individual Lights..."** at the bottom and toggle/nudge an individual light in the pop-out window.
3. Test **Surface Wear & Scratches** (*Brand New* → *Championship Battle-Worn*) and verify excessive specular highlights on polycarbonate and aluminum break up realistically.
4. Test **Shader Fidelity Tiers** (*Ultra* → *Low/Legacy* → *Diagnostic Clay*) and **Alliance Emissive Modes** (*Match Sync*, *Force Red*, *Force Blue*, *Custom RGB*).
5. Open **Materials & Overrides** tab, tweak a field or robot material live, save an override, restart the simulator, and verify the override persists in `render_profiles.json` while `sidecar.json`, `manifest.json`, and `calibrated.json` remain untouched.
