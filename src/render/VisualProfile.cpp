#include "render/VisualProfile.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <tuple>
#include <unordered_map>

namespace hb::render {

namespace {

std::string to_upper(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string to_lower(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string extract_basename(std::string_view path) {
    const size_t pos = path.find_last_of("/\\");
    return std::string((pos == std::string_view::npos) ? path : path.substr(pos + 1));
}

bool contains_ci(std::string_view haystack, std::string_view needle_lower) {
    const std::string low = to_lower(haystack);
    return low.find(needle_lower) != std::string::npos;
}

float clamp01(float v) noexcept {
    return std::clamp(v, 0.0f, 1.0f);
}

hb::core::ColorRGB clamp_rgb(hb::core::ColorRGB c) noexcept {
    return {clamp01(c.r), clamp01(c.g), clamp01(c.b)};
}

}  // namespace

RaceBackdropConfig resolve_race_backdrop(std::string_view level_stem,
                                         hb::core::ColorRGB world_bg_color) {
    const std::string stem = to_upper(level_stem);
    const hb::core::ColorRGB bg = clamp_rgb(world_bg_color);

    if (stem == "LEVELDARK" || stem == "LEVEL10") {
        RaceBackdropConfig cfg;
        cfg.style = BackdropStyle::SolidVoid;
        cfg.zenith_color = {0.0f, 0.0f, 0.0f};
        cfg.horizon_color = {0.0f, 0.0f, 0.0f};
        cfg.nadir_color = {0.0f, 0.0f, 0.0f};
        cfg.fog_color = {0.0f, 0.0f, 0.0f};
        cfg.fog_strength = 0.15f;
        return cfg;
    }

    if (stem == "LEVEL9") {
        RaceBackdropConfig cfg;
        cfg.style = BackdropStyle::CloudSky;
        cfg.zenith_color = {0.44f, 0.75f, 0.99f};
        cfg.horizon_color = {0.80f, 0.93f, 1.00f};
        cfg.nadir_color = {0.88f, 0.96f, 1.00f};
        cfg.fog_color = {0.82f, 0.93f, 1.00f};
        cfg.fog_strength = 0.34f;
        cfg.sky_texture = "Clouds.png";
        cfg.cloud_opacity = 0.92f;
        cfg.cloud_tile_scale = 0.55f;
        return cfg;
    }

    if (stem == "LEVELIMPOSSIBLE") {
        RaceBackdropConfig cfg;
        cfg.style = BackdropStyle::CrimsonAbyss;
        cfg.zenith_color = {0.14f, 0.00f, 0.00f};
        cfg.horizon_color = {0.36f, 0.01f, 0.01f};
        cfg.nadir_color = {0.06f, 0.00f, 0.00f};
        cfg.fog_color = {0.24f, 0.00f, 0.00f};
        cfg.fog_strength = 0.40f;
        return cfg;
    }

    if (stem == "LEVEL5") {
        RaceBackdropConfig cfg;
        cfg.style = BackdropStyle::Gradient;
        cfg.zenith_color = {0.34f, 0.00f, 0.00f};
        cfg.horizon_color = {0.64f, 0.03f, 0.03f};
        cfg.nadir_color = {0.20f, 0.00f, 0.00f};
        cfg.fog_color = {0.48f, 0.02f, 0.02f};
        cfg.fog_strength = 0.36f;
        return cfg;
    }

    if (stem == "LEVELUP") {
        RaceBackdropConfig cfg;
        cfg.style = BackdropStyle::Gradient;
        cfg.zenith_color = {0.28f, 0.00f, 0.34f};
        cfg.horizon_color = {0.56f, 0.05f, 0.58f};
        cfg.nadir_color = {0.18f, 0.00f, 0.22f};
        cfg.fog_color = {0.46f, 0.04f, 0.48f};
        cfg.fog_strength = 0.35f;
        return cfg;
    }

    const float max_c = std::max({bg.r, bg.g, bg.b});
    if (max_c <= 0.01f) {
        RaceBackdropConfig cfg;
        cfg.style = BackdropStyle::SolidVoid;
        cfg.zenith_color = {0.0f, 0.0f, 0.0f};
        cfg.horizon_color = {0.0f, 0.0f, 0.0f};
        cfg.nadir_color = {0.0f, 0.0f, 0.0f};
        cfg.fog_color = {0.0f, 0.0f, 0.0f};
        cfg.fog_strength = 0.15f;
        return cfg;
    }

    RaceBackdropConfig cfg;
    cfg.style = BackdropStyle::Gradient;
    // Gently lift horizon toward soft daylight air, deepen zenith for vertical depth, darken nadir.
    cfg.horizon_color = clamp_rgb({
        bg.r * 0.80f + 0.94f * 0.20f,
        bg.g * 0.80f + 0.96f * 0.20f,
        bg.b * 0.80f + 1.00f * 0.20f,
    });
    cfg.zenith_color = clamp_rgb({
        bg.r * 0.72f,
        bg.g * 0.76f,
        bg.b * 0.84f,
    });
    cfg.nadir_color = clamp_rgb({
        bg.r * 0.54f,
        bg.g * 0.54f,
        bg.b * 0.58f,
    });
    cfg.fog_color = clamp_rgb({
        cfg.horizon_color.r * 0.92f,
        cfg.horizon_color.g * 0.92f,
        cfg.horizon_color.b * 0.94f,
    });
    cfg.fog_strength = 0.35f;
    return cfg;
}

RaceTextureMapping resolve_race_textures(const hb::core::MeshWorld& world,
                                         std::string_view level_stem) {
    RaceTextureMapping out;
    const std::string stem = to_upper(level_stem);

    std::unordered_map<std::string, size_t> checker_non_goal_counts;
    std::unordered_map<std::string, size_t> checker_all_counts;
    std::unordered_map<std::string, size_t> brick_counts;
    std::set<std::string> unique_set;
    size_t emissive_tris = 0;

    for (const auto& geom : world.geoms) {
        if (geom.flags.no_render) {
            continue;
        }
        const size_t tri_count = geom.indices.size() / 3;
        const std::string gname_upper = to_upper(geom.name);

        if (geom.flags.is_alpha_test || gname_upper.rfind("N:GLASS", 0) == 0) {
            out.has_glass_surface = true;
        }
        if (gname_upper.rfind("N:TARPIT", 0) == 0) {
            out.has_tar_surface = true;
        }
        const float max_emi = std::max({geom.material.emissive.r,
                                        geom.material.emissive.g,
                                        geom.material.emissive.b});
        if (max_emi > 0.05f) {
            emissive_tris += tri_count;
        }

        if (!geom.material.has_texture || geom.material.texture_filename.empty()) {
            continue;
        }

        const std::string base = extract_basename(geom.material.texture_filename);
        const std::string low = to_lower(base);
        unique_set.insert(base);

        if (low == "tar.png") {
            out.has_tar_surface = true;
        }

        if (geom.flags.is_decal) {
            continue;
        }

        if (low.find("checker") != std::string::npos) {
            checker_all_counts[base] += tri_count;
            const bool is_goal_geom = (gname_upper.rfind("N:GOAL", 0) == 0);
            if (!is_goal_geom && low != "greyoutlinechecker.png") {
                checker_non_goal_counts[base] += tri_count;
            }
        }
        if (low.find("brick") != std::string::npos) {
            brick_counts[base] += tri_count;
        }
    }

    auto pick_dominant = [](const std::unordered_map<std::string, size_t>& counts) -> std::string {
        std::string best;
        size_t best_n = 0;
        for (const auto& [name, cnt] : counts) {
            if (cnt > best_n || (cnt == best_n && !name.empty() && (best.empty() || name < best))) {
                best_n = cnt;
                best = name;
            }
        }
        return best;
    };

    out.floor_checker_texture = pick_dominant(checker_non_goal_counts);
    if (out.floor_checker_texture.empty()) {
        out.floor_checker_texture = pick_dominant(checker_all_counts);
    }
    out.wall_stripe_texture = pick_dominant(brick_counts);
    out.has_neon_emissive = (stem == "LEVELDARK") || (emissive_tris > 100);
    out.unique_world_textures.assign(unique_set.begin(), unique_set.end());
    return out;
}

bool should_nearest_expand_pattern(std::string_view filename,
                                   int width,
                                   int height,
                                   bool is_hd_override) {
    if (is_hd_override || width < 2 || height < 2 || width > 64 || height > 64) {
        return false;
    }
    if (width <= 8 && height <= 8) {
        return true;
    }
    const std::string base = extract_basename(filename);
    const std::string low = to_lower(base);
    if (contains_ci(low, "flag") || contains_ci(low, "mip")) {
        return false;
    }
    return low.find("checker") != std::string::npos || low.find("brick") != std::string::npos;
}

std::vector<uint8_t> expand_pattern_nearest_rgba(const uint8_t* src_rgba,
                                                 int src_w,
                                                 int src_h,
                                                 int target_size,
                                                 int& out_w,
                                                 int& out_h) {
    out_w = 0;
    out_h = 0;
    if (src_rgba == nullptr || src_w <= 0 || src_h <= 0 || target_size <= 0) {
        return {};
    }

    const int max_dim = std::max(src_w, src_h);
    const int scale = std::max(1, target_size / max_dim);
    out_w = src_w * scale;
    out_h = src_h * scale;

    std::vector<uint8_t> dst(static_cast<size_t>(out_w) * static_cast<size_t>(out_h) * 4U);
    for (int dy = 0; dy < out_h; ++dy) {
        const int sy = dy / scale;
        for (int dx = 0; dx < out_w; ++dx) {
            const int sx = dx / scale;
            const size_t src_off = (static_cast<size_t>(sy) * static_cast<size_t>(src_w) +
                                    static_cast<size_t>(sx)) * 4U;
            const size_t dst_off = (static_cast<size_t>(dy) * static_cast<size_t>(out_w) +
                                    static_cast<size_t>(dx)) * 4U;
            std::memcpy(dst.data() + dst_off, src_rgba + src_off, 4U);
        }
    }
    return dst;
}

bool classify_decal_wrap_clamp(const hb::core::MeshWorld& world,
                               const hb::core::MeshGeom& geom) {
    if (geom.indices.empty() || world.vertices.empty()) {
        return false;
    }
    constexpr float kMinUv = -0.05f;
    constexpr float kMaxUv = 1.05f;
    for (uint32_t idx : geom.indices) {
        if (idx >= world.vertices.size()) {
            continue;
        }
        const auto& v = world.vertices[idx];
        if (v.u < kMinUv || v.u > kMaxUv || v.v < kMinUv || v.v > kMaxUv) {
            return false;
        }
    }
    return true;
}

LightingProfile resolve_lighting_profile(std::string_view level_stem) {
    const std::string stem = to_upper(level_stem);

    // Neon Dark (Race 7: NEON RACE)
    if (stem == "LEVELDARK") {
        return LightingProfile{
            LightingProfileKind::NeonDark,
            1.00f,   // exposure
            0.045f,  // key_intensity (linear -> truly dark ambient outside ball spotlight)
            0.02f,   // ambient_intensity
            0.02f,   // contrast_bias
            1.00f,   // specular_scale
        };
    }

    // Bright / Pastel (Races 1, 5, 12, 13)
    if (stem == "LEVEL1" || stem == "LEVEL4" || stem == "LEVELGLASS" || stem == "LEVEL9") {
        return LightingProfile{
            LightingProfileKind::BrightPastel,
            0.94f,  // exposure
            0.86f,  // key_intensity
            0.78f,  // ambient_intensity
            0.06f,  // contrast_bias
            0.90f,  // specular_scale
        };
    }

    // Rich / Dark (Races 4, 14, 15)
    if (stem == "LEVEL3" || stem == "LEVEL10" || stem == "LEVELIMPOSSIBLE") {
        return LightingProfile{
            LightingProfileKind::RichDark,
            1.06f,  // exposure
            0.94f,  // key_intensity
            0.95f,  // ambient_intensity
            0.05f,  // contrast_bias
            1.05f,  // specular_scale
        };
    }

    // Standard Arcade (Races 2, 3, 6, 8, 9, 10, 11, and fallback)
    return LightingProfile{
        LightingProfileKind::StandardArcade,
        1.00f,  // exposure
        0.96f,  // key_intensity
        0.85f,  // ambient_intensity
        0.08f,  // contrast_bias
        1.00f,  // specular_scale
    };
}

RaceLightingConfig resolve_race_lighting(std::string_view level_stem,
                                         const RaceBackdropConfig& backdrop,
                                         hb::core::ColorRGB world_ambient) {
    (void)world_ambient;
    RaceLightingConfig cfg;
    cfg.profile = resolve_lighting_profile(level_stem);

    if (cfg.profile.kind == LightingProfileKind::NeonDark) {
        // Truly dark Race 7 Neon atmosphere with focused ball spotlight and glowing emissive strips.
        cfg.sky_bounce_color = {0.035f, 0.040f, 0.055f};
        cfg.ground_bounce_color = {0.012f, 0.014f, 0.022f};
        cfg.sky_ambient = cfg.sky_bounce_color;
        cfg.ground_ambient = cfg.ground_bounce_color;
        cfg.directional_scale = cfg.profile.key_intensity;
        cfg.enable_ball_spotlight = true;
        cfg.spotlight_radius = 360.0f;
        cfg.spotlight_color = {1.0f, 0.96f, 0.84f};
        cfg.spotlight_intensity = 0.90f;
        cfg.neon_emissive_boost = 1.25f;
        return cfg;
    }

    // Derive soft hemisphere sky & ground bounce colors automatically from the race backdrop.
    const hb::core::ColorRGB raw_sky{
        backdrop.zenith_color.r * 0.45f + backdrop.horizon_color.r * 0.55f,
        backdrop.zenith_color.g * 0.45f + backdrop.horizon_color.g * 0.55f,
        backdrop.zenith_color.b * 0.45f + backdrop.horizon_color.b * 0.55f,
    };
    const hb::core::ColorRGB raw_gnd{
        backdrop.nadir_color.r * 0.65f + backdrop.horizon_color.r * 0.35f,
        backdrop.nadir_color.g * 0.65f + backdrop.horizon_color.g * 0.35f,
        backdrop.nadir_color.b * 0.65f + backdrop.horizon_color.b * 0.35f,
    };

    const float sky_peak = std::max({raw_sky.r, raw_sky.g, raw_sky.b});
    const bool dark_void_backdrop = (sky_peak < 0.08f);
    if (dark_void_backdrop) {
        // Master Race (Level10) uses a black backdrop — keep clean neutral silver bounce instead of black.
        cfg.sky_bounce_color = {0.62f, 0.65f, 0.72f};
        cfg.ground_bounce_color = {0.26f, 0.27f, 0.32f};
    } else {
        cfg.sky_bounce_color = clamp_rgb({
            std::clamp(raw_sky.r * 0.62f + 0.74f * 0.38f, 0.46f, 0.84f),
            std::clamp(raw_sky.g * 0.62f + 0.78f * 0.38f, 0.49f, 0.86f),
            std::clamp(raw_sky.b * 0.62f + 0.84f * 0.38f, 0.55f, 0.90f),
        });
        cfg.ground_bounce_color = clamp_rgb({
            std::clamp(raw_gnd.r * 0.60f + 0.30f * 0.40f, 0.18f, 0.36f),
            std::clamp(raw_gnd.g * 0.60f + 0.31f * 0.40f, 0.18f, 0.37f),
            std::clamp(raw_gnd.b * 0.60f + 0.36f * 0.40f, 0.20f, 0.39f),
        });
    }

    cfg.sky_ambient = clamp_rgb({
        cfg.sky_bounce_color.r * cfg.profile.ambient_intensity,
        cfg.sky_bounce_color.g * cfg.profile.ambient_intensity,
        cfg.sky_bounce_color.b * cfg.profile.ambient_intensity,
    });
    cfg.ground_ambient = clamp_rgb({
        cfg.ground_bounce_color.r * cfg.profile.ambient_intensity,
        cfg.ground_bounce_color.g * cfg.profile.ambient_intensity,
        cfg.ground_bounce_color.b * cfg.profile.ambient_intensity,
    });
    cfg.directional_scale = cfg.profile.key_intensity;
    cfg.enable_ball_spotlight = false;
    cfg.spotlight_radius = 0.0f;
    cfg.spotlight_intensity = 0.0f;
    cfg.neon_emissive_boost = 1.0f;
    return cfg;
}

float evaluate_face_lighting_luma(const RaceLightingConfig& lt,
                                  const hb::math::Vec3& normal,
                                  const hb::math::Vec3& light_dir,
                                  float mat_ambient) {
    auto srgb_to_lin = [](float c) -> float {
        return std::pow(std::max(c, 0.0f), 2.2f);
    };
    auto lin_to_srgb = [](float c) -> float {
        return std::pow(std::max(c, 0.0f), 1.0f / 2.2f);
    };
    auto soft_tm = [](float x) -> float {
        constexpr float kStart = 0.78f;
        const float v = std::max(x, 0.0f);
        if (v < kStart) {
            return v;
        }
        const float d = 1.0f - kStart;
        return 1.0f - (d * d) / (v + d - kStart);
    };

    const hb::math::Vec3 n = normal.normalized({0.0f, 1.0f, 0.0f});
    const hb::math::Vec3 l = light_dir.normalized({0.45f, 0.78f, -0.43f});
    const float ndotl = std::max(n.dot(l), 0.0f);
    const float wrap_diff = std::max((n.dot(l) + 0.16f) / 1.16f, 0.0f);
    const float key_diff = ndotl * 0.80f + wrap_diff * 0.20f;
    const hb::math::Vec3 fill_dir = hb::math::Vec3{-l.x, 0.35f, -l.z}.normalized({0.0f, 1.0f, 0.0f});
    const float fill_term = 0.10f * std::max(n.dot(fill_dir), 0.0f);

    const float hemi_mix = clamp01(n.y * 0.5f + 0.5f);
    const float side_mask = 1.0f - std::abs(n.y);
    const float side_scale = 1.0f + ((0.82f + 0.12f * ndotl) - 1.0f) * side_mask;
    const float base_amb = srgb_to_lin(std::max(mat_ambient, 0.40f));

    const float sky_r = srgb_to_lin(lt.sky_bounce_color.r);
    const float sky_g = srgb_to_lin(lt.sky_bounce_color.g);
    const float sky_b = srgb_to_lin(lt.sky_bounce_color.b);
    const float gnd_r = srgb_to_lin(lt.ground_bounce_color.r);
    const float gnd_g = srgb_to_lin(lt.ground_bounce_color.g);
    const float gnd_b = srgb_to_lin(lt.ground_bounce_color.b);

    const float amb_mult = side_scale * lt.profile.ambient_intensity * (0.45f + 0.55f * base_amb);
    const float ar = (gnd_r + (sky_r - gnd_r) * hemi_mix) * amb_mult;
    const float ag = (gnd_g + (sky_g - gnd_g) * hemi_mix) * amb_mult;
    const float ab = (gnd_b + (sky_b - gnd_b) * hemi_mix) * amb_mult;

    const float direct = lt.profile.key_intensity * (key_diff + fill_term);
    const float r = lin_to_srgb(soft_tm((ar + direct) * lt.profile.exposure));
    const float g = lin_to_srgb(soft_tm((ag + direct) * lt.profile.exposure));
    const float b = lin_to_srgb(soft_tm((ab + direct) * lt.profile.exposure));
    return clamp01(0.299f * r + 0.587f * g + 0.114f * b);
}

std::vector<float> compute_world_vertex_ao(const hb::core::MeshWorld& world) {
    const size_t n_verts = world.vertices.size();
    std::vector<float> ao(n_verts, 1.0f);
    if (n_verts == 0 || world.geoms.empty()) {
        return ao;
    }

    std::vector<uint8_t> used(n_verts, 0);
    for (const auto& geom : world.geoms) {
        if (geom.flags.is_hidden() || geom.flags.no_render || geom.flags.is_decal ||
            geom.flags.is_translucent || geom.material.diffuse.a < 0.99f) {
            continue;
        }
        for (uint32_t idx : geom.indices) {
            if (idx < n_verts) {
                used[idx] = 1;
            }
        }
    }

    constexpr float kCellSize = 24.0f;
    constexpr float kInvCell = 1.0f / kCellSize;
    constexpr float kMaxDist = 44.0f;
    constexpr float kMaxDistSq = kMaxDist * kMaxDist;

    auto pack_cell = [](int64_t ix, int64_t iy, int64_t iz) -> uint64_t {
        const uint64_t ux = static_cast<uint64_t>(ix + 1048576) & 0x1FFFFFULL;
        const uint64_t uy = static_cast<uint64_t>(iy + 1048576) & 0x1FFFFFULL;
        const uint64_t uz = static_cast<uint64_t>(iz + 1048576) & 0x1FFFFFULL;
        return (ux << 42) | (uy << 21) | uz;
    };

    struct AoCell {
        float px = 0.0f;
        float py = 0.0f;
        float pz = 0.0f;
        float nx = 0.0f;
        float ny = 0.0f;
        float nz = 0.0f;
        float max_y = -1e30f;
        uint32_t count = 0;
        uint8_t dir_mask = 0;
    };

    std::unordered_map<uint64_t, AoCell> grid;
    grid.reserve(n_verts / 2 + 16);

    for (size_t i = 0; i < n_verts; ++i) {
        if (!used[i]) {
            continue;
        }
        const auto& v = world.vertices[i];
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
            !std::isfinite(v.nx) || !std::isfinite(v.ny) || !std::isfinite(v.nz)) {
            continue;
        }
        const int64_t ix = static_cast<int64_t>(std::floor(v.x * kInvCell));
        const int64_t iy = static_cast<int64_t>(std::floor(v.y * kInvCell));
        const int64_t iz = static_cast<int64_t>(std::floor(v.z * kInvCell));
        AoCell& cell = grid[pack_cell(ix, iy, iz)];
        cell.px += v.x;
        cell.py += v.y;
        cell.pz += v.z;
        cell.nx += v.nx;
        cell.ny += v.ny;
        cell.nz += v.nz;
        cell.max_y = std::max(cell.max_y, v.y);
        ++cell.count;
        if (v.ny > 0.5f)       cell.dir_mask |= 0x01;
        else if (v.ny < -0.5f) cell.dir_mask |= 0x02;
        if (v.nx > 0.5f)       cell.dir_mask |= 0x04;
        else if (v.nx < -0.5f) cell.dir_mask |= 0x08;
        if (v.nz > 0.5f)       cell.dir_mask |= 0x10;
        else if (v.nz < -0.5f) cell.dir_mask |= 0x20;
    }

    for (auto& [key, c] : grid) {
        if (c.count > 0) {
            const float inv_n = 1.0f / static_cast<float>(c.count);
            c.px *= inv_n;
            c.py *= inv_n;
            c.pz *= inv_n;
            const float nlen = std::sqrt(c.nx * c.nx + c.ny * c.ny + c.nz * c.nz);
            if (nlen > 1e-4f) {
                c.nx /= nlen;
                c.ny /= nlen;
                c.nz /= nlen;
            }
        }
    }

    for (size_t i = 0; i < n_verts; ++i) {
        if (!used[i]) {
            continue;
        }
        const auto& v = world.vertices[i];
        if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
            continue;
        }
        const float nlen = std::sqrt(v.nx * v.nx + v.ny * v.ny + v.nz * v.nz);
        const float vnx = (nlen > 1e-4f) ? (v.nx / nlen) : 0.0f;
        const float vny = (nlen > 1e-4f) ? (v.ny / nlen) : 1.0f;
        const float vnz = (nlen > 1e-4f) ? (v.nz / nlen) : 0.0f;

        const int64_t ix0 = static_cast<int64_t>(std::floor(v.x * kInvCell));
        const int64_t iy0 = static_cast<int64_t>(std::floor(v.y * kInvCell));
        const int64_t iz0 = static_cast<int64_t>(std::floor(v.z * kInvCell));

        float occ = 0.0f;
        if (const auto self_it = grid.find(pack_cell(ix0, iy0, iz0)); self_it != grid.end()) {
            const uint8_t m = self_it->second.dir_mask;
            const bool has_vert = ((m & 0x03) != 0);
            const bool has_side = ((m & 0x3C) != 0);
            if (has_vert && has_side && vny > 0.5f && self_it->second.max_y > v.y + 4.0f) {
                occ += 0.08f;
            }
        }

        for (int64_t dz = -1; dz <= 1; ++dz) {
            for (int64_t dy = -1; dy <= 1; ++dy) {
                for (int64_t dx = -1; dx <= 1; ++dx) {
                    const auto it = grid.find(pack_cell(ix0 + dx, iy0 + dy, iz0 + dz));
                    if (it == grid.end()) {
                        continue;
                    }
                    const AoCell& c = it->second;
                    const float rx = c.px - v.x;
                    const float ry = c.py - v.y;
                    const float rz = c.pz - v.z;
                    const float d2 = rx * rx + ry * ry + rz * rz;
                    if (d2 < 1.0f || d2 >= kMaxDistSq) {
                        continue;
                    }
                    const float dist = std::sqrt(d2);
                    const float inv_d = 1.0f / dist;
                    const float front = (rx * vnx + ry * vny + rz * vnz) * inv_d;
                    if (front <= 0.18f) {
                        continue;
                    }
                    const float n_dot = std::clamp(vnx * c.nx + vny * c.ny + vnz * c.nz, -1.0f, 1.0f);
                    const float div = 0.35f + 0.65f * (1.0f - n_dot);
                    const float falloff = 1.0f - dist / kMaxDist;
                    occ += front * div * falloff * 0.075f;
                }
            }
        }

        const float clamped_ao = std::clamp(1.0f - std::min(occ, 0.22f), 0.78f, 1.0f);
        ao[i] = std::isfinite(clamped_ao) ? clamped_ao : 1.0f;
    }

    return ao;
}

SurfaceMaterialParams classify_surface_material(const hb::core::MeshGeom& geom,
                                                bool is_neon_race) {
    SurfaceMaterialParams p;
    const float max_emi = std::max({geom.material.emissive.r,
                                    geom.material.emissive.g,
                                    geom.material.emissive.b});
    const float emi_boost = (is_neon_race && max_emi > 0.05f) ? 1.30f : 1.0f;

    const std::string gname_upper = to_upper(geom.name);
    const std::string tex_low = to_lower(extract_basename(geom.material.texture_filename));

    if (geom.material.has_reflection &&
        (geom.material.diffuse.a < 0.99f || geom.flags.is_alpha_test)) {
        p.spec_intensity = 0.55f;
        p.spec_power = 48.0f;
        p.fresnel_strength = 0.55f;
        p.emissive_boost = emi_boost;
        return p;
    }

    if (geom.flags.is_translucent && !geom.material.has_texture && geom.material.diffuse.a < 0.99f) {
        p.spec_intensity = 0.48f;
        p.spec_power = 42.0f;
        p.fresnel_strength = 0.48f;
        p.emissive_boost = emi_boost;
        return p;
    }

    if (tex_low == "tar.png" || gname_upper.rfind("N:TARPIT", 0) == 0) {
        p.spec_intensity = 0.45f;
        p.spec_power = 42.0f;
        p.fresnel_strength = 0.0f;
        p.emissive_boost = 1.0f;
        return p;
    }

    // Keep checkerboards, brick walls, and solid track surfaces rich & vivid (authored specular only).
    p.spec_intensity = 0.0f;
    p.spec_power = 24.0f;
    p.fresnel_strength = 0.0f;
    p.emissive_boost = emi_boost;
    return p;
}

std::vector<bool> find_duplicate_static_geom_indices(const hb::core::MeshWorld& world) {
    std::vector<bool> is_dup(world.geoms.size(), false);
    using SigKey = std::tuple<int, size_t, int64_t, int64_t, int64_t, int64_t, int64_t, int64_t,
                              int, int, int, int, std::string>;
    std::set<SigKey> seen;

    auto q_pos = [](float v) -> int64_t { return static_cast<int64_t>(std::llround(v * 2.0f)); };
    auto q_col = [](float v) -> int { return static_cast<int>(std::lround(v * 20.0f)); };

    for (size_t i = 0; i < world.geoms.size(); ++i) {
        const auto& g = world.geoms[i];
        if (g.indices.empty() || g.flags.is_hidden() || g.material.diffuse.a <= 0.01f) {
            continue;
        }
        int bucket = 0;
        if (g.flags.is_decal) {
            bucket = 1;
        } else if (g.flags.is_translucent || g.flags.is_alpha_test || g.material.diffuse.a < 0.99f) {
            bucket = 2;
        }

        float min_x = std::numeric_limits<float>::infinity();
        float min_y = std::numeric_limits<float>::infinity();
        float min_z = std::numeric_limits<float>::infinity();
        float max_x = -std::numeric_limits<float>::infinity();
        float max_y = -std::numeric_limits<float>::infinity();
        float max_z = -std::numeric_limits<float>::infinity();
        bool has_vert = false;

        for (uint32_t idx : g.indices) {
            if (idx >= world.vertices.size()) {
                continue;
            }
            const auto& v = world.vertices[idx];
            min_x = std::min(min_x, v.x);
            min_y = std::min(min_y, v.y);
            min_z = std::min(min_z, v.z);
            max_x = std::max(max_x, v.x);
            max_y = std::max(max_y, v.y);
            max_z = std::max(max_z, v.z);
            has_vert = true;
        }
        if (!has_vert) {
            continue;
        }

        const std::string tex_low =
            g.material.has_texture ? to_lower(extract_basename(g.material.texture_filename)) : std::string{};
        const SigKey key{
            bucket,
            g.indices.size(),
            q_pos(min_x), q_pos(max_x),
            q_pos(min_y), q_pos(max_y),
            q_pos(min_z), q_pos(max_z),
            q_col(g.material.diffuse.r), q_col(g.material.diffuse.g),
            q_col(g.material.diffuse.b), q_col(g.material.diffuse.a),
            tex_low,
        };
        if (!seen.insert(key).second) {
            is_dup[i] = true;
        }
    }
    return is_dup;
}

BallShadowParams compute_ball_shadow(
    const hb::math::Vec3& ball_center,
    const hb::math::Vec3& gravity_dir,
    float ball_radius,
    float ball_alpha,
    bool is_shattered,
    const hb::physics::CollisionWorld& collision_world,
    const std::vector<hb::physics::DynamicColliderInstance>& dynamic_colliders) {
    BallShadowParams sh;
    if (is_shattered || ball_alpha <= 0.05f || ball_radius <= 1.0f) {
        return sh;
    }
    const hb::math::Vec3 g_dir = gravity_dir.normalized({0.0f, -1.0f, 0.0f});
    constexpr float kMaxShadowDist = 420.0f;
    const auto hit = collision_world.raycast_with_dynamics(
        ball_center, g_dir, kMaxShadowDist, dynamic_colliders, false);
    if (!hit.has_value()) {
        return sh;
    }
    const float air_height = std::max(0.0f, hit->distance - ball_radius);
    const float t = std::clamp(air_height / 260.0f, 0.0f, 1.0f);
    const float fade = (1.0f - t) * (1.0f - 0.55f * t);
    if (t >= 1.0f || fade <= 0.02f) {
        return sh;
    }
    sh.valid = true;
    sh.position = hit->point;
    sh.normal = hit->normal;
    sh.radius = ball_radius * (1.28f + t * 0.62f);
    sh.opacity = 0.78f * fade * ball_alpha;
    sh.softness = t;
    sh.air_height = air_height;
    return sh;
}

hb::core::MeshModel build_race10_extruded_sawblade_model(const hb::core::MeshWorld* source_world) {
    hb::core::MeshModel model;

    // Local-space dimensions aligned 1:1 with Race 10 Handsaw hitbox & Level8-Saw.MESHWORLD:
    //   Hitbox: X=[-4.5, 7.5], Y=[-132.0, 66.0], Z=[-34.0, 32.0]
    //   Teeth point along -Z (cutting direction); tapered spine sits along +Z.
    constexpr int kToothCount = 14;
    constexpr float kCenterX = 1.5f;
    constexpr float kHalfThick = 2.3f;      // 4.6u solid blade body thickness
    constexpr float kTipHalfThick = 0.7f;   // 1.4u beveled sharp tooth edge thickness
    constexpr float kYBottom = -131.6f;
    constexpr float kYTop = 65.6f;
    constexpr float kZRoot = -23.0f;
    constexpr float kZTip = -32.0f;
    constexpr float kZBackBottom = 31.0f;
    constexpr float kZBackTop = 15.0f;

    constexpr float xL = kCenterX - kHalfThick;
    constexpr float xR = kCenterX + kHalfThick;
    constexpr float xTL = kCenterX - kTipHalfThick;
    constexpr float xTR = kCenterX + kTipHalfThick;

    auto z_back_at = [&](float y) -> float {
        const float u = std::clamp((y - kYBottom) / (kYTop - kYBottom), 0.0f, 1.0f);
        return kZBackBottom + (kZBackTop - kZBackBottom) * u;
    };

    // In Direct3D LH space with GL_CW front faces, outward normal = normalize((b - a) x (c - a)).
    auto push_tri = [](hb::core::MeshSubObject& obj,
                       const hb::math::Vec3& a,
                       const hb::math::Vec3& b,
                       const hb::math::Vec3& c) {
        const hb::math::Vec3 n = (b - a).cross(c - a).normalized({0.0f, 1.0f, 0.0f});
        const auto base = static_cast<uint32_t>(obj.vertices.size());
        const hb::math::Vec3 pts[3] = {a, b, c};
        for (const auto& p : pts) {
            hb::core::MeshVertex v{};
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            v.nx = n.x;
            v.ny = n.y;
            v.nz = n.z;
            v.u = 0.5f;
            v.v = 0.5f;
            obj.vertices.push_back(v);
        }
        obj.indices.push_back(base);
        obj.indices.push_back(base + 1U);
        obj.indices.push_back(base + 2U);
        ++obj.triangle_count;
    };

    auto push_quad = [&](hb::core::MeshSubObject& obj,
                         const hb::math::Vec3& a,
                         const hb::math::Vec3& b,
                         const hb::math::Vec3& c,
                         const hb::math::Vec3& d) {
        push_tri(obj, a, b, c);
        push_tri(obj, a, c, d);
    };

    hb::core::MeshSubObject body_obj;
    body_obj.name = "SawBladeBody";
    body_obj.material.has_texture = false;
    body_obj.material.ambient = {0.60f, 0.65f, 0.72f, 1.0f};
    body_obj.material.diffuse = {0.80f, 0.85f, 0.90f, 1.0f};
    body_obj.material.specular = {0.95f, 0.98f, 1.00f, 1.0f};
    body_obj.material.emissive = {0.0f, 0.0f, 0.0f, 1.0f};
    body_obj.material.power = 48.0f;

    hb::core::MeshSubObject teeth_obj;
    teeth_obj.name = "SawBladeTeeth";
    teeth_obj.material.has_texture = false;
    teeth_obj.material.ambient = {0.68f, 0.72f, 0.78f, 1.0f};
    teeth_obj.material.diffuse = {0.91f, 0.94f, 0.98f, 1.0f};
    teeth_obj.material.specular = {1.00f, 1.00f, 1.00f, 1.0f};
    teeth_obj.material.emissive = {0.0f, 0.0f, 0.0f, 1.0f};
    teeth_obj.material.power = 64.0f;

    hb::core::MeshSubObject spine_obj;
    spine_obj.name = "SawBladeSpine";
    spine_obj.material.has_texture = false;
    spine_obj.material.ambient = {0.38f, 0.43f, 0.50f, 1.0f};
    spine_obj.material.diffuse = {0.50f, 0.56f, 0.64f, 1.0f};
    spine_obj.material.specular = {0.88f, 0.92f, 0.96f, 1.0f};
    spine_obj.material.emissive = {0.0f, 0.0f, 0.0f, 1.0f};
    spine_obj.material.power = 42.0f;

    const float pitch = (kYTop - kYBottom) / static_cast<float>(kToothCount);
    for (int i = 0; i < kToothCount; ++i) {
        const float y0 = kYBottom + static_cast<float>(i) * pitch;
        const float y1 = (i + 1 == kToothCount) ? kYTop : (kYBottom + static_cast<float>(i + 1) * pitch);
        const float y_peak = y0 + 0.34f * (y1 - y0);
        const float zb0 = z_back_at(y0);
        const float zb1 = z_back_at(y1);

        // Blade slab left (-X) and right (+X) flat faces
        const hb::math::Vec3 r_root0{xR, y0, kZRoot};
        const hb::math::Vec3 r_root1{xR, y1, kZRoot};
        const hb::math::Vec3 r_back1{xR, y1, zb1};
        const hb::math::Vec3 r_back0{xR, y0, zb0};
        push_quad(body_obj, r_root0, r_root1, r_back1, r_back0);

        const hb::math::Vec3 l_root0{xL, y0, kZRoot};
        const hb::math::Vec3 l_root1{xL, y1, kZRoot};
        const hb::math::Vec3 l_back1{xL, y1, zb1};
        const hb::math::Vec3 l_back0{xL, y0, zb0};
        push_quad(body_obj, l_root0, l_back0, l_back1, l_root1);

        // Closed back spine wall (+Z tapered rim)
        push_quad(spine_obj, l_back0, r_back0, r_back1, l_back1);

        // Beveled 3D geometric tooth wedge protruding toward -Z
        const hb::math::Vec3 tip_l{xTL, y_peak, kZTip};
        const hb::math::Vec3 tip_r{xTR, y_peak, kZTip};

        // Right bevel flank (+X, -Z) & Left bevel flank (-X, -Z)
        push_tri(teeth_obj, r_root0, tip_r, r_root1);
        push_tri(teeth_obj, l_root0, l_root1, tip_l);
        // Lower cutting bite face (-Y, -Z) & Upper tooth rake face (+Y, -Z)
        push_quad(teeth_obj, l_root0, tip_l, tip_r, r_root0);
        push_quad(teeth_obj, l_root1, r_root1, tip_r, tip_l);
    }

    // Solid top (+Y) and bottom (-Y) end caps closing the blade slab completely
    push_quad(spine_obj,
              {xL, kYTop, kZRoot},
              {xL, kYTop, kZBackTop},
              {xR, kYTop, kZBackTop},
              {xR, kYTop, kZRoot});
    push_quad(spine_obj,
              {xL, kYBottom, kZRoot},
              {xR, kYBottom, kZRoot},
              {xR, kYBottom, kZBackBottom},
              {xL, kYBottom, kZBackBottom});

    model.objects.push_back(std::move(body_obj));
    model.objects.push_back(std::move(teeth_obj));
    model.objects.push_back(std::move(spine_obj));

    // Preserve authentic 3D wooden handle geoms (e.g. O:HANDLE) when source MeshWorld is provided.
    if (source_world != nullptr) {
        for (const auto& geom : source_world->geoms) {
            if (geom.flags.is_hidden() || geom.material.diffuse.a <= 0.01f || geom.indices.empty()) {
                continue;
            }
            const std::string g_upper = to_upper(geom.name);
            const std::string tex_low = to_lower(extract_basename(geom.material.texture_filename));
            if (g_upper.find("SAW") != std::string::npos || tex_low == "saw.png") {
                continue;
            }

            hb::core::MeshSubObject handle_obj;
            handle_obj.name = geom.name.empty() ? "SawHandle" : geom.name;
            handle_obj.material = geom.material;
            if (!handle_obj.material.has_texture) {
                handle_obj.material.specular = {0.25f, 0.18f, 0.10f, 1.0f};
                handle_obj.material.power = 18.0f;
            }

            std::unordered_map<uint32_t, uint32_t> remap;
            remap.reserve(geom.indices.size());
            bool valid_geom = true;
            for (uint32_t src_idx : geom.indices) {
                if (src_idx >= source_world->vertices.size()) {
                    valid_geom = false;
                    break;
                }
                const auto it = remap.find(src_idx);
                if (it == remap.end()) {
                    const auto dst_idx = static_cast<uint32_t>(handle_obj.vertices.size());
                    handle_obj.vertices.push_back(source_world->vertices[src_idx]);
                    remap.emplace(src_idx, dst_idx);
                    handle_obj.indices.push_back(dst_idx);
                } else {
                    handle_obj.indices.push_back(it->second);
                }
            }
            if (!valid_geom || handle_obj.vertices.empty() || handle_obj.indices.empty()) {
                continue;
            }
            handle_obj.triangle_count = static_cast<uint32_t>(handle_obj.indices.size() / 3U);
            model.objects.push_back(std::move(handle_obj));
        }
    }

    // Recompute exact model bounds and totals.
    hb::core::Vec3 bmin{
        std::numeric_limits<float>::infinity(),
        std::numeric_limits<float>::infinity(),
        std::numeric_limits<float>::infinity(),
    };
    hb::core::Vec3 bmax{
        -std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
        -std::numeric_limits<float>::infinity(),
    };
    for (const auto& obj : model.objects) {
        model.total_vertex_count += obj.vertices.size();
        model.total_triangle_count += obj.triangle_count;
        for (const auto& v : obj.vertices) {
            bmin.x = std::min(bmin.x, v.x);
            bmin.y = std::min(bmin.y, v.y);
            bmin.z = std::min(bmin.z, v.z);
            bmax.x = std::max(bmax.x, v.x);
            bmax.y = std::max(bmax.y, v.y);
            bmax.z = std::max(bmax.z, v.z);
        }
    }
    model.computed_bounds = {bmin, bmax};
    model.file_bounds = model.computed_bounds;
    return model;
}

hb::core::MeshModel build_race9_chrome_ball_model() {
    hb::core::MeshModel model;

    constexpr int kLatSegs = 16;
    constexpr int kLonSegs = 24;
    constexpr float kRadius = 25.0f;

    hb::core::MeshSubObject gold_obj;
    gold_obj.name = "ChromeShellGold";
    gold_obj.material.has_texture = false;
    gold_obj.material.ambient = {0.72f, 0.50f, 0.14f, 1.0f};
    gold_obj.material.diffuse = {0.96f, 0.72f, 0.24f, 1.0f};
    gold_obj.material.specular = {1.00f, 0.94f, 0.72f, 1.0f};
    gold_obj.material.emissive = {0.0f, 0.0f, 0.0f, 1.0f};
    gold_obj.material.power = 72.0f;

    hb::core::MeshSubObject band_obj;
    band_obj.name = "ChromeBandSilver";
    band_obj.material.has_texture = false;
    band_obj.material.ambient = {0.68f, 0.72f, 0.78f, 1.0f};
    band_obj.material.diffuse = {0.88f, 0.91f, 0.96f, 1.0f};
    band_obj.material.specular = {1.00f, 1.00f, 1.00f, 1.0f};
    band_obj.material.emissive = {0.0f, 0.0f, 0.0f, 1.0f};
    band_obj.material.power = 84.0f;

    auto sphere_pt = [&](int lat_i, int lon_i) -> hb::math::Vec3 {
        const float v = static_cast<float>(lat_i) / static_cast<float>(kLatSegs);
        const float u = static_cast<float>(lon_i) / static_cast<float>(kLonSegs);
        const float phi = hb::math::kPi * v;         // 0 (+Y pole) .. pi (-Y pole)
        const float theta = 2.0f * hb::math::kPi * u;
        const float sp = std::sin(phi);
        return {
            kRadius * sp * std::cos(theta),
            kRadius * std::cos(phi),
            kRadius * sp * std::sin(theta),
        };
    };

    // Enforce outward LH GL_CW winding: ((b - a) x (c - a)) . centroid > 0.
    auto push_outward_tri = [&](hb::core::MeshSubObject& dst,
                                const hb::math::Vec3& a_in,
                                const hb::math::Vec3& b_in,
                                const hb::math::Vec3& c_in) {
        const hb::math::Vec3 e1 = b_in - a_in;
        const hb::math::Vec3 e2 = c_in - a_in;
        const hb::math::Vec3 cr = e1.cross(e2);
        if (cr.length_sq() <= 1e-8f) {
            return;
        }
        const hb::math::Vec3 centroid = (a_in + b_in + c_in) * (1.0f / 3.0f);
        hb::math::Vec3 b = b_in;
        hb::math::Vec3 c = c_in;
        if (cr.dot(centroid) < 0.0f) {
            std::swap(b, c);
        }
        const auto base = static_cast<uint32_t>(dst.vertices.size());
        const hb::math::Vec3 pts[3] = {a_in, b, c};
        for (const auto& p : pts) {
            const hb::math::Vec3 n = p.normalized({0.0f, 1.0f, 0.0f});
            hb::core::MeshVertex vert{};
            vert.x = p.x;
            vert.y = p.y;
            vert.z = p.z;
            vert.nx = n.x;
            vert.ny = n.y;
            vert.nz = n.z;
            vert.u = 0.5f;
            vert.v = 0.5f;
            dst.vertices.push_back(vert);
        }
        dst.indices.push_back(base);
        dst.indices.push_back(base + 1U);
        dst.indices.push_back(base + 2U);
        ++dst.triangle_count;
    };

    for (int lat = 0; lat < kLatSegs; ++lat) {
        for (int lon = 0; lon < kLonSegs; ++lon) {
            const bool is_band =
                (lat == 7 || lat == 8 || lon == 0 || lon == 12 || lat == 0 || lat == kLatSegs - 1);
            hb::core::MeshSubObject& dst = is_band ? band_obj : gold_obj;

            const hb::math::Vec3 p00 = sphere_pt(lat, lon);
            const hb::math::Vec3 p01 = sphere_pt(lat, lon + 1);
            const hb::math::Vec3 p10 = sphere_pt(lat + 1, lon);
            const hb::math::Vec3 p11 = sphere_pt(lat + 1, lon + 1);

            if (lat > 0) {
                push_outward_tri(dst, p00, p01, p11);
            }
            if (lat < kLatSegs - 1) {
                push_outward_tri(dst, p00, p11, p10);
            }
        }
    }

    model.objects.push_back(std::move(gold_obj));
    model.objects.push_back(std::move(band_obj));

    for (const auto& obj : model.objects) {
        model.total_vertex_count += obj.vertices.size();
        model.total_triangle_count += obj.triangle_count;
    }
    model.computed_bounds = {{-kRadius, -kRadius, -kRadius}, {kRadius, kRadius, kRadius}};
    model.file_bounds = model.computed_bounds;
    return model;
}

}  // namespace hb::render
