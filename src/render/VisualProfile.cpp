#include "render/VisualProfile.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <set>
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

}  // namespace hb::render
