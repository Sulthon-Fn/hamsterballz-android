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

RaceLightingConfig resolve_race_lighting(std::string_view level_stem,
                                         const RaceBackdropConfig& /*backdrop*/,
                                         hb::core::ColorRGB world_ambient) {
    const std::string stem = to_upper(level_stem);
    RaceLightingConfig cfg;

    if (stem == "LEVELDARK") {
        // Restore genuinely dark Race 7 Neon atmosphere with focused spotlight around the ball.
        cfg.sky_ambient = {0.04f, 0.04f, 0.05f};
        cfg.ground_ambient = {0.015f, 0.015f, 0.02f};
        cfg.directional_scale = 0.20f;
        cfg.enable_ball_spotlight = true;
        cfg.spotlight_radius = 360.0f;
        cfg.spotlight_color = {1.0f, 0.96f, 0.84f};
        cfg.spotlight_intensity = 0.95f;
        cfg.neon_emissive_boost = 1.30f;
        return cfg;
    }

    // Non-Neon races: stronger top-vs-side hemisphere contrast so checkerboards and plain walls read with crisp 3D depth.
    const hb::core::ColorRGB base{
        std::max(clamp01(world_ambient.r), 0.28f),
        std::max(clamp01(world_ambient.g), 0.28f),
        std::max(clamp01(world_ambient.b), 0.28f),
    };
    cfg.sky_ambient = clamp_rgb({
        std::clamp(base.r * 0.96f, 0.30f, 0.72f),
        std::clamp(base.g * 0.98f, 0.31f, 0.74f),
        std::clamp(base.b * 1.03f, 0.33f, 0.78f),
    });
    cfg.ground_ambient = clamp_rgb({
        std::clamp(base.r * 0.44f, 0.14f, 0.34f),
        std::clamp(base.g * 0.45f, 0.14f, 0.35f),
        std::clamp(base.b * 0.50f, 0.16f, 0.38f),
    });
    cfg.directional_scale = 1.0f;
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
    const hb::math::Vec3 n = normal.normalized({0.0f, 1.0f, 0.0f});
    const hb::math::Vec3 l = light_dir.normalized({0.45f, 0.78f, -0.43f});
    const float ndotl = std::max(n.dot(l), 0.0f);
    const hb::math::Vec3 fill_dir = hb::math::Vec3{-l.x, 0.35f, -l.z}.normalized({0.0f, 1.0f, 0.0f});
    const float fill_term = 0.13f * std::max(n.dot(fill_dir), 0.0f);

    const float base_amb = std::max(mat_ambient, 0.30f);
    const float hemi_mix = clamp01(n.y * 0.5f + 0.5f);
    const float side_mask = 1.0f - std::abs(n.y);
    const float side_amb_scale = 1.0f + ((0.80f + 0.14f * ndotl) - 1.0f) * side_mask;

    const float ar = base_amb * (lt.ground_ambient.r + (lt.sky_ambient.r - lt.ground_ambient.r) * hemi_mix) * side_amb_scale;
    const float ag = base_amb * (lt.ground_ambient.g + (lt.sky_ambient.g - lt.ground_ambient.g) * hemi_mix) * side_amb_scale;
    const float ab = base_amb * (lt.ground_ambient.b + (lt.sky_ambient.b - lt.ground_ambient.b) * hemi_mix) * side_amb_scale;

    const float d = lt.directional_scale * (ndotl + fill_term);
    const float r = clamp01(ar + d);
    const float g = clamp01(ag + d);
    const float b = clamp01(ab + d);
    return 0.299f * r + 0.587f * g + 0.114f * b;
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

}  // namespace hb::render
