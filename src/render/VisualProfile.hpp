#pragma once

#include "core/MeshLoader.hpp"
#include "core/MeshWorldLoader.hpp"
#include "math/MathTypes.hpp"
#include "physics/CollisionWorld.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace hb::render {

enum class BackdropStyle : uint8_t {
    Gradient = 0,
    SolidVoid = 1,
    CloudSky = 2,
    CrimsonAbyss = 3,
};

struct RaceBackdropConfig {
    BackdropStyle style = BackdropStyle::Gradient;
    hb::core::ColorRGB zenith_color{0.34f, 0.54f, 0.86f};
    hb::core::ColorRGB horizon_color{0.72f, 0.84f, 0.96f};
    hb::core::ColorRGB nadir_color{0.26f, 0.36f, 0.50f};
    hb::core::ColorRGB fog_color{0.68f, 0.80f, 0.94f};
    float fog_strength = 0.35f;
    std::string sky_texture;
    float cloud_opacity = 0.0f;
    float cloud_tile_scale = 0.65f;
};

struct RaceTextureMapping {
    std::string floor_checker_texture;
    std::string wall_stripe_texture;
    bool has_glass_surface = false;
    bool has_tar_surface = false;
    bool has_neon_emissive = false;
    std::vector<std::string> unique_world_textures;
};

enum class LightingProfileKind : uint8_t {
    BrightPastel = 0,
    StandardArcade = 1,
    RichDark = 2,
    NeonDark = 3,
};

struct LightingProfile {
    LightingProfileKind kind = LightingProfileKind::StandardArcade;
    float exposure = 1.00f;
    float key_intensity = 0.96f;
    float ambient_intensity = 0.85f;
    float contrast_bias = 0.08f;
    float specular_scale = 1.00f;
};

struct RaceLightingConfig {
    LightingProfile profile{};
    hb::core::ColorRGB sky_bounce_color{0.58f, 0.62f, 0.70f};
    hb::core::ColorRGB ground_bounce_color{0.25f, 0.27f, 0.32f};
    hb::core::ColorRGB sky_ambient{0.46f, 0.48f, 0.54f};
    hb::core::ColorRGB ground_ambient{0.30f, 0.30f, 0.34f};
    float directional_scale = 1.0f;
    bool enable_ball_spotlight = false;
    float spotlight_radius = 0.0f;
    hb::core::ColorRGB spotlight_color{1.0f, 0.96f, 0.84f};
    float spotlight_intensity = 0.0f;
    float neon_emissive_boost = 1.0f;
};

struct SurfaceMaterialParams {
    float spec_intensity = 0.22f;
    float spec_power = 26.0f;
    float fresnel_strength = 0.0f;
    float emissive_boost = 1.0f;
};

struct BallShadowParams {
    bool valid = false;
    hb::math::Vec3 position{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 normal{0.0f, 1.0f, 0.0f};
    float radius = 26.0f;
    float opacity = 0.0f;
    float softness = 0.0f;
    float air_height = 0.0f;
};

/** Resolves the authentic per-race backdrop/skybox & distance fog profile. */
[[nodiscard]] RaceBackdropConfig resolve_race_backdrop(std::string_view level_stem,
                                                       hb::core::ColorRGB world_bg_color);

/** Summarizes the authentic floor/wall/special texture mapping of a loaded MeshWorld. */
[[nodiscard]] RaceTextureMapping resolve_race_textures(const hb::core::MeshWorld& world,
                                                       std::string_view level_stem = "");

/**
 * Returns true when a tiny checkerboard/vertical-stripe source texture (e.g. 2x2 *Checker,
 * 4x4 *brick, or 64x64 BlackChecker/VeryBlueChecker) should be nearest-neighbor expanded to
 * 256x256 before uploading with mipmaps + anisotropic filtering so edges stay razor-sharp.
 */
[[nodiscard]] bool should_nearest_expand_pattern(std::string_view filename,
                                                 int width,
                                                 int height,
                                                 bool is_hd_override);

/** Nearest-neighbor integer upscales an RGBA8 texture up to target_size (e.g. 2x2 -> 256x256). */
[[nodiscard]] std::vector<uint8_t> expand_pattern_nearest_rgba(const uint8_t* src_rgba,
                                                               int src_w,
                                                               int src_h,
                                                               int target_size,
                                                               int& out_w,
                                                               int& out_h);

/**
 * Returns true when a decal geom's UVs stay inside [0, 1] (safe for GL_CLAMP_TO_EDGE),
 * or false when shifted/tiled UVs require GL_REPEAT (e.g. goal.png in [-1..0, 1..2]).
 */
[[nodiscard]] bool classify_decal_wrap_clamp(const hb::core::MeshWorld& world,
                                             const hb::core::MeshGeom& geom);

/** Resolves one of the 4 calibrated per-race exposure/lighting profiles (BrightPastel, StandardArcade, RichDark, NeonDark). */
[[nodiscard]] LightingProfile resolve_lighting_profile(std::string_view level_stem);

/** Resolves hemisphere bounce, Neon dynamic ball spotlight, and per-race LightingProfile. */
[[nodiscard]] RaceLightingConfig resolve_race_lighting(std::string_view level_stem,
                                                       const RaceBackdropConfig& backdrop,
                                                       hb::core::ColorRGB world_ambient);

/**
 * Computes fast O(V) load-time vertex ambient occlusion for static .MESHWORLD geometry
 * using a quantized spatial hash. Values are clamped safely to [0.78, 1.0].
 */
[[nodiscard]] std::vector<float> compute_world_vertex_ao(const hb::core::MeshWorld& world);

/**
 * Evaluates effective face lighting luminance (matches kWorldFragmentShaderSrc ambient +
 * directional + side-face contrast model) for deterministic top-vs-side contrast checks.
 */
[[nodiscard]] float evaluate_face_lighting_luma(const RaceLightingConfig& lt,
                                                const hb::math::Vec3& normal,
                                                const hb::math::Vec3& light_dir,
                                                float mat_ambient = 0.45f);

/** Classifies Blinn-Phong specular, Fresnel rim, and emissive boost per MeshGeom surface. */
[[nodiscard]] SurfaceMaterialParams classify_surface_material(const hb::core::MeshGeom& geom,
                                                              bool is_neon_race);

/** Flags exact coplanar duplicate static geoms so Z-fighting copies are skipped during rendering. */
[[nodiscard]] std::vector<bool> find_duplicate_static_geom_indices(const hb::core::MeshWorld& world);

/**
 * Computes gravity-aligned dynamic ball contact/drop shadow parameters via downward raycast
 * against static + dynamic collision geometry. Works on tilted ramps, shifted gravity (Race 9),
 * shrunk mini balls, voids (valid=false), and shattered state (valid=false).
 */
[[nodiscard]] BallShadowParams compute_ball_shadow(
    const hb::math::Vec3& ball_center,
    const hb::math::Vec3& gravity_dir,
    float ball_radius,
    float ball_alpha,
    bool is_shattered,
    const hb::physics::CollisionWorld& collision_world,
    const std::vector<hb::physics::DynamicColliderInstance>& dynamic_colliders);

/**
 * Builds a solid, watertight extruded 3D brushed-steel handsaw blade mesh for Race 10
 * (TOOB RACE / Level8-Saw.MESHWORLD), replacing the legacy flat zero-thickness 2D O:SAW card
 * that produced a solid black cutout box around saw.png.
 *
 * Dimensions match the Race 10 Handsaw hitbox (X in [-0.8, 3.8], Y in [-131.6, 65.6],
 * Z in [-32.0, 31.0], 14 beveled 3D geometric teeth along the -Z cutting edge).
 * When source_world is provided, authentic non-blade 3D geoms (e.g. O:HANDLE) are preserved.
 */
[[nodiscard]] hb::core::MeshModel build_race10_extruded_sawblade_model(
    const hb::core::MeshWorld* source_world = nullptr);

/**
 * Builds a smooth 3D machined golden-chrome sphere mesh (base radius 25.0u) with
 * brushed silver-steel equatorial/meridian bands so 3D quaternion rolling reads clearly
 * for the 3 pipe-launched chrome balls in Race 9 (ODD RACE / Level6.MESHWORLD).
 */
[[nodiscard]] hb::core::MeshModel build_race9_chrome_ball_model();

}  // namespace hb::render
