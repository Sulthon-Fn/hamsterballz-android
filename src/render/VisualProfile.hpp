#pragma once

#include "core/MeshWorldLoader.hpp"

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

}  // namespace hb::render
