#include "game/DynamicWorld.hpp"
#include "game/TagParser.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include <unordered_map>
#include <unordered_set>

namespace hb::game {

namespace {

constexpr float kDt = hb::physics::BallState::kFixedDt;  // 0.01s @ 100 Hz

std::string to_upper(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

bool starts_with(std::string_view s, std::string_view prefix) {
    return s.size() >= prefix.size() && s.substr(0, prefix.size()) == prefix;
}

bool contains(std::string_view s, std::string_view needle) {
    return s.find(needle) != std::string_view::npos;
}

float smoothstep(float u) noexcept {
    const float c = std::clamp(u, 0.0f, 1.0f);
    return c * c * (3.0f - 2.0f * c);
}

float smootherstep(float u) noexcept {
    const float c = std::clamp(u, 0.0f, 1.0f);
    return c * c * c * (c * (c * 6.0f - 15.0f) + 10.0f);
}

void trigger_visual_recoil(DynamicEntity& e) noexcept {
    e.visual_recoil_ticks = DynamicWorld::kVisualRecoilDurTicks;
}

void advance_visual_recoil(DynamicEntity& e) noexcept {
    e.prev_visual_scale_mult = e.visual_scale_mult;
    if (e.visual_recoil_ticks > 0) {
        --e.visual_recoil_ticks;
        const float u = 1.0f - static_cast<float>(e.visual_recoil_ticks) /
                                   static_cast<float>(DynamicWorld::kVisualRecoilDurTicks);
        e.visual_scale_mult =
            1.0f + 0.11f * std::sin(hb::math::kPi * 2.5f * u) * std::exp(-3.5f * u);
    } else {
        e.visual_scale_mult = 1.0f;
    }
}

bool is_finite_vec(const hb::math::Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

hb::math::Vec3 rotate_xz(const hb::math::Vec3& v, float angle_rad) noexcept {
    const float c = std::cos(angle_rad);
    const float s = std::sin(angle_rad);
    return {v.x * c - v.z * s, 0.0f, v.x * s + v.z * c};
}

void sweep_ai_ball_horizontal(const hb::physics::CollisionWorld& world,
                              hb::math::Vec3& pos,
                              hb::math::Vec3& vel,
                              float radius,
                              float bounce_restitution) {
    hb::math::Vec3 rem{vel.x, 0.0f, vel.z};
    for (int iter = 0; iter < 2; ++iter) {
        if (rem.length_sq() <= 1e-10f) {
            break;
        }
        const auto wh = world.sweep_sphere(pos, rem, radius);
        if (!wh.hit) {
            pos.x += rem.x;
            pos.z += rem.z;
            break;
        }
        const float n_xz_len = std::hypot(wh.normal.x, wh.normal.z);
        const bool is_wall_or_rail =
            (n_xz_len > 0.25f && wh.normal.y < 0.78f) ||
            (wh.contact_point.y > (pos.y - radius) + 6.0f && wh.normal.y < 0.85f);
        if (!is_wall_or_rail) {
            pos.x += rem.x;
            pos.z += rem.z;
            break;
        }
        const hb::math::Vec3 wn_xz = (n_xz_len > 1e-4f)
            ? hb::math::Vec3{wh.normal.x / n_xz_len, 0.0f, wh.normal.z / n_xz_len}
            : hb::math::Vec3{1.0f, 0.0f, 0.0f};
        if (wh.penetration > 0.0f) {
            pos.x += wn_xz.x * (wh.penetration + 0.03f);
            pos.z += wn_xz.z * (wh.penetration + 0.03f);
        } else {
            const float safe_toi = std::max(0.0f, wh.toi - 1e-4f);
            pos.x += rem.x * safe_toi + wn_xz.x * 0.02f;
            pos.z += rem.z * safe_toi + wn_xz.z * 0.02f;
            rem *= std::max(0.0f, 1.0f - wh.toi);
        }
        const float vn = vel.x * wn_xz.x + vel.z * wn_xz.z;
        if (vn < 0.0f) {
            vel.x -= (1.0f + bounce_restitution) * vn * wn_xz.x;
            vel.z -= (1.0f + bounce_restitution) * vn * wn_xz.z;
        }
        const float rem_vn = rem.x * wn_xz.x + rem.z * wn_xz.z;
        if (rem_vn < 0.0f) {
            rem.x -= rem_vn * wn_xz.x;
            rem.z -= rem_vn * wn_xz.z;
        }
    }
}

bool has_safe_floor_at(const hb::physics::CollisionWorld& world,
                       float x,
                       float ref_floor_y,
                       float z,
                       float radius) {
    const auto fh = world.raycast(
        {x, ref_floor_y + radius * 1.5f, z},
        {0.0f, -1.0f, 0.0f},
        radius * 2.8f,
        false);
    return fh.has_value() && fh->normal.y > 0.40f && fh->point.y >= ref_floor_y - radius * 0.9f;
}

void apply_ai_ball_roll_from_delta(DynamicEntity& e) {
    const hb::math::Vec3 actual_delta = e.position - e.prev_position;
    const hb::math::Vec3 roll_up = e.flag_up
        ? e.ground_normal.normalized({0.0f, 1.0f, 0.0f})
        : hb::math::Vec3{0.0f, 1.0f, 0.0f};
    const hb::math::Vec3 delta_tan = actual_delta - roll_up * actual_delta.dot(roll_up);
    const float roll_dist = delta_tan.length();
    if (roll_dist > 1e-4f && e.radius > 1e-3f) {
        const hb::math::Vec3 roll_axis = roll_up.cross(delta_tan).normalized();
        if (roll_axis.length_sq() > 0.5f) {
            const hb::math::Quat q_delta =
                hb::math::Quat::from_axis_angle(roll_axis, roll_dist / e.radius);
            e.roll_quat = (q_delta * e.roll_quat).normalized();
        }
    }
    e.world_rot = e.roll_quat;
}

std::optional<float> parse_float_tag(const std::vector<TagNode>& tags, std::string_view name) {
    if (const auto val = TagParser::find_child_value(tags, name)) {
        char* end = nullptr;
        const float parsed = std::strtof(val->c_str(), &end);
        if (end != val->c_str() && std::isfinite(parsed)) {
            return parsed;
        }
    }
    return std::nullopt;
}

int parse_trailing_digit(std::string_view upper_name, std::string_view prefix, int fallback = 1) {
    if (upper_name.size() <= prefix.size()) {
        return fallback;
    }
    const char ch = upper_name[prefix.size()];
    if (ch >= '1' && ch <= '9') {
        return ch - '0';
    }
    return fallback;
}

std::vector<hb::math::Vec3> find_spline_points(const hb::core::MeshWorld& world,
                                               std::string_view name_upper) {
    for (const auto& sp : world.splines) {
        if (to_upper(sp.name) == name_upper) {
            std::vector<hb::math::Vec3> pts;
            pts.reserve(sp.points.size());
            for (const auto& p : sp.points) {
                pts.emplace_back(p);
            }
            return pts;
        }
    }
    return {};
}

std::string to_lower(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string resolve_file_ci_local(const std::string& dir, const std::string& filename) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path direct = fs::path(dir) / filename;
    if (fs::exists(direct, ec) && fs::is_regular_file(direct, ec)) {
        return direct.string();
    }
    const std::string needle = to_lower(filename);
    if (!dir.empty() && fs::exists(dir, ec) && fs::is_directory(dir, ec)) {
        for (const auto& entry : fs::directory_iterator(dir, ec)) {
            if (entry.is_regular_file(ec) &&
                to_lower(entry.path().filename().string()) == needle) {
                return entry.path().string();
            }
        }
    }
    return {};
}

hb::math::Quat base_rotation_quat(const hb::math::Vec3& rot_rad) {
    return (hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, rot_rad.y) *
            hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, rot_rad.x) *
            hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, rot_rad.z))
        .normalized();
}

// Gear / BigGear (LevelImpossible) base orientation: Rz(rot.x) * Ry(-rot.y) * Rx(rot.z).
// Local +X is the gear axle (prefab discs lie in the YZ plane), so rot.x = +-90 deg lays
// the spiral discs flat (axle = world +-Y), BIGGEAR-TOUCH (-105.7, 90, 0) stays Z-axial,
// and negating rot.y converts DX LH yaw to RH (fixing BIGGEAR08/09 at 45/135 deg so they
// sit parallel to the diagonal wall instead of clipping the spherical pipe junction).
hb::math::Quat entity_base_rotation_quat(const DynamicEntity& e) {
    if (e.kind == DynamicEntityKind::Gear || e.kind == DynamicEntityKind::BigGear) {
        return (hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, e.base_rot_rad.x) *
                hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, -e.base_rot_rad.y) *
                hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, e.base_rot_rad.z))
            .normalized();
    }
    return base_rotation_quat(e.base_rot_rad);
}

hb::math::Quat anim_rotation_quat(const DynamicEntity& e, float angle1, float angle2) {
    switch (e.kind) {
        case DynamicEntityKind::Wobbly:
            return (hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, angle2) *
                    hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, angle1))
                .normalized();
        case DynamicEntityKind::Wavy:
        case DynamicEntityKind::SpeedCylinder:
        case DynamicEntityKind::Sawblade:
        case DynamicEntityKind::Gear:
        case DynamicEntityKind::BigGear:
        case DynamicEntityKind::WaterWheel:
        case DynamicEntityKind::Windmill:
        case DynamicEntityKind::Chomper:
        case DynamicEntityKind::Catapult:
        case DynamicEntityKind::Bonk:
        case DynamicEntityKind::Trapdoor:
        case DynamicEntityKind::Looper:
            return hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, angle1);
        case DynamicEntityKind::Mace:
        case DynamicEntityKind::Pendulum:
        case DynamicEntityKind::Bell:
        case DynamicEntityKind::Tipper:
            return hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, angle1);
        case DynamicEntityKind::Bridge: {
            if (e.is_spinner_bridge) {
                // Dropping half pitches local -Z downward toward -Y around +X with subtle outward roll around Z.
                return (hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, -angle1) *
                        hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, angle2))
                    .normalized();
            }
            if (e.is_break_bridge) {
                return (hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, angle1) *
                        hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, angle2))
                    .normalized();
            }
            const bool is_x_hinge =
                (e.primary_asset.find("Level10-Bridge") != std::string::npos);
            return is_x_hinge
                ? hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, angle1)
                : hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, angle1);
        }
        case DynamicEntityKind::Swirl:
        case DynamicEntityKind::Spinny:
        case DynamicEntityKind::Rotator:
        case DynamicEntityKind::Secret:
        case DynamicEntityKind::SecretUnlock:
        case DynamicEntityKind::GlassBonus:
        case DynamicEntityKind::Gluebie:
        case DynamicEntityKind::Trode:
        case DynamicEntityKind::Handsaw:
            return hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, angle1);
        default:
            return hb::math::Quat::identity();
    }
}

hb::math::Quat compute_entity_world_rot(const DynamicEntity& e, float angle1, float angle2) {
    return (entity_base_rotation_quat(e) * anim_rotation_quat(e, angle1, angle2)).normalized();
}

bool is_walkable_meshworld_kind(DynamicEntityKind kind) noexcept {
    switch (kind) {
        case DynamicEntityKind::Wobbly:
        case DynamicEntityKind::Wavy:
        case DynamicEntityKind::Bridge:
        case DynamicEntityKind::Tipper:
        case DynamicEntityKind::WaterWheel:
        case DynamicEntityKind::Swirl:
        case DynamicEntityKind::Trapdoor:
        case DynamicEntityKind::Catapult:
        case DynamicEntityKind::Lifter:
        case DynamicEntityKind::TimeButton:
        case DynamicEntityKind::NeonPlatform:
        case DynamicEntityKind::DFloor:
        case DynamicEntityKind::Spinny:
        case DynamicEntityKind::Fallout:
        case DynamicEntityKind::PopCylinder:
        case DynamicEntityKind::Gear:
        case DynamicEntityKind::BigGear:
        case DynamicEntityKind::Rotator:
        case DynamicEntityKind::Looper:
        case DynamicEntityKind::MouseTrap:
        case DynamicEntityKind::Bonk:
        case DynamicEntityKind::BlockDawg:
        case DynamicEntityKind::Mace:
        case DynamicEntityKind::Windmill:
        case DynamicEntityKind::Pendulum:
        case DynamicEntityKind::Sawblade:
        case DynamicEntityKind::Handsaw:
            return true;
        default:
            return false;
    }
}

hb::math::Mat4 base_rotation_matrix(const hb::math::Vec3& rot_rad) {
    return hb::math::Mat4::from_quat(base_rotation_quat(rot_rad));
}

bool is_ignored_marker(std::string_view upper_name) {
    static constexpr std::string_view kIgnoredPrefixes[] = {
        "START",
        "SAFESPOT",
        "SAFEPOS",
        "FLAG",
        "JUMPPIPE",
        "PIPERANDOM",
        "SHRINKCENTER",
        "HAMMERAREA",
        "HAMMERSAFESMACK",
        "LAUNCHPOINT",
        "EXPLODEHELPER",
        "NOTHING",
        "BIGNOTHING",
        "BRANCH",
        "VAC-",
        "SIGN-",
        "CAMERA",
    };
    for (const std::string_view p : kIgnoredPrefixes) {
        if (starts_with(upper_name, p)) {
            return true;
        }
    }
    if (contains(upper_name, "-BREAK")) {
        return true;
    }
    return false;
}

std::optional<float> find_static_floor_y_in_meshworld(const hb::core::MeshWorld& world,
                                                      float x,
                                                      float y_hint,
                                                      float z) {
    bool found = false;
    float best_y = -1e9f;
    constexpr float kEps = 1e-3f;
    for (const auto& g : world.geoms) {
        if (g.flags.no_render || g.flags.no_collide || g.flags.is_decal) {
            continue;
        }
        const auto& idx = g.indices;
        for (size_t i = 0; i + 2 < idx.size(); i += 3) {
            const auto& v0 = world.vertices[idx[i]];
            const auto& v1 = world.vertices[idx[i + 1]];
            const auto& v2 = world.vertices[idx[i + 2]];

            // Geometric normal (match CollisionWorld winding convention)
            const float e1x = v1.x - v0.x, e1y = v1.y - v0.y, e1z = v1.z - v0.z;
            const float e2x = v2.x - v0.x, e2y = v2.y - v0.y, e2z = v2.z - v0.z;
            const float nx = e1y * e2z - e1z * e2y;
            const float ny = e1z * e2x - e1x * e2z;
            const float nz = e1x * e2y - e1y * e2x;
            const float nlen_sq = nx * nx + ny * ny + nz * nz;
            if (nlen_sq < 1e-8f) {
                continue;
            }
            if (std::abs(ny) <= 0.5f * std::sqrt(nlen_sq)) {
                continue;
            }

            // 2D barycentric check in XZ plane
            const float d00 = (v1.x - v0.x) * (v1.x - v0.x) + (v1.z - v0.z) * (v1.z - v0.z);
            const float d01 = (v1.x - v0.x) * (v2.x - v0.x) + (v1.z - v0.z) * (v2.z - v0.z);
            const float d11 = (v2.x - v0.x) * (v2.x - v0.x) + (v2.z - v0.z) * (v2.z - v0.z);
            const float denom = d00 * d11 - d01 * d01;
            if (std::abs(denom) < 1e-6f) {
                continue;
            }
            const float dx = x - v0.x;
            const float dz = z - v0.z;
            const float d20 = dx * (v1.x - v0.x) + dz * (v1.z - v0.z);
            const float d21 = dx * (v2.x - v0.x) + dz * (v2.z - v0.z);
            const float inv_denom = 1.0f / denom;
            const float v = (d11 * d20 - d01 * d21) * inv_denom;
            const float w = (d00 * d21 - d01 * d20) * inv_denom;
            const float u = 1.0f - v - w;
            if (u >= -kEps && v >= -kEps && w >= -kEps) {
                const float tri_y = u * v0.y + v * v1.y + w * v2.y;
                if (tri_y >= y_hint - 120.0f && tri_y <= y_hint + 120.0f) {
                    if (!found || tri_y > best_y) {
                        found = true;
                        best_y = tri_y;
                    }
                }
            }
        }
    }
    return found ? std::optional<float>(best_y) : std::nullopt;
}

float wrap_angle_delta(float d) {
    while (d > hb::math::kPi) {
        d -= 2.0f * hb::math::kPi;
    }
    while (d < -hb::math::kPi) {
        d += 2.0f * hb::math::kPi;
    }
    return d;
}

float compute_handsaw_spline_length(const std::vector<hb::math::Vec3>& pts, bool closed) {
    if (pts.size() < 2) {
        return 0.0f;
    }
    float total = 0.0f;
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
        total += (pts[i + 1] - pts[i]).length();
    }
    if (closed) {
        total += (pts.front() - pts.back()).length();
    }
    return total;
}

void sample_smooth_spline(const std::vector<hb::math::Vec3>& pts,
                          bool closed,
                          float path_t,
                          hb::math::Vec3& out_pos,
                          hb::math::Vec3& out_tan,
                          float& out_total_len) {
    out_total_len = compute_handsaw_spline_length(pts, closed);
    if (pts.empty()) {
        out_pos = {};
        out_tan = {0.0f, 0.0f, -1.0f};
        return;
    }
    if (pts.size() == 1 || out_total_len <= 1e-4f) {
        out_pos = pts.front();
        out_tan = {0.0f, 0.0f, -1.0f};
        return;
    }

    float t_clamped = path_t;
    if (closed) {
        t_clamped = std::fmod(t_clamped, 1.0f);
        if (t_clamped < 0.0f) {
            t_clamped += 1.0f;
        }
    } else {
        t_clamped = std::clamp(t_clamped, 0.0f, 1.0f);
    }

    const float target_s = t_clamped * out_total_len;
    const size_t n = pts.size();
    const size_t seg_count = closed ? n : (n - 1);
    float accum = 0.0f;
    for (size_t i = 0; i < seg_count; ++i) {
        const hb::math::Vec3& p1 = pts[i];
        const hb::math::Vec3& p2 = pts[(i + 1) % n];
        const hb::math::Vec3 d = p2 - p1;
        const float seg_len = d.length();
        if (seg_len > 1e-5f && (accum + seg_len >= target_s || i + 1 == seg_count)) {
            const float u = std::clamp((target_s - accum) / seg_len, 0.0f, 1.0f);
            const hb::math::Vec3 p0 = closed
                ? pts[(i + n - 1) % n]
                : (i > 0 ? pts[i - 1] : (p1 + (p1 - p2)));
            const hb::math::Vec3 p3 = closed
                ? pts[(i + 2) % n]
                : (i + 2 < n ? pts[i + 2] : (p2 + (p2 - p1)));

            const float u2 = u * u;
            const float u3 = u2 * u;
            // Standard Catmull-Rom position (exact p1 at u=0, p2 at u=1, constant Y when flat)
            out_pos = 0.5f * ((2.0f * p1) +
                              (-p0 + p2) * u +
                              (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * u2 +
                              (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * u3);
            // Analytical Catmull-Rom tangent dP/du for smooth continuous yaw tracking
            const hb::math::Vec3 deriv =
                0.5f * ((-p0 + p2) +
                        2.0f * (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * u +
                        3.0f * (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * u2);
            hb::math::Vec3 tan_xz{deriv.x, 0.0f, deriv.z};
            if (tan_xz.length_sq() <= 1e-6f) {
                tan_xz = {d.x, 0.0f, d.z};
            }
            out_tan = (tan_xz.length_sq() > 1e-6f)
                ? tan_xz.normalized()
                : hb::math::Vec3{0.0f, 0.0f, -1.0f};
            return;
        }
        accum += seg_len;
    }
    out_pos = pts.back();
    out_tan = {0.0f, 0.0f, -1.0f};
}

void push_event(std::vector<GameEvent>* out_events,
                GameEvent::Kind kind,
                std::string message,
                int32_t score_delta,
                const hb::math::Vec3& pos,
                std::string sfx_hint = {}) {
    if (out_events != nullptr) {
        out_events->push_back(
            GameEvent{kind, std::move(message), score_delta, pos, 1.0f, std::move(sfx_hint)});
    }
}

void apply_radial_knockback(hb::physics::BallState& ball,
                            const hb::math::Vec3& center,
                            float push_speed,
                            float up_boost,
                            bool dizzy_bump) {
    hb::math::Vec3 dir = ball.position - center;
    dir.y = 0.0f;
    if (dir.length_sq() < 1e-4f) {
        dir = {1.0f, 0.0f, 0.0f};
    } else {
        dir = dir.normalized();
    }
    ball.velocity.x += dir.x * push_speed;
    ball.velocity.z += dir.z * push_speed;
    if (up_boost > 0.0f) {
        ball.velocity.y = std::max(ball.velocity.y, up_boost);
    }
    if (dizzy_bump && ball.dizzy_immunity_timer == 0 && !ball.is_shrunk) {
        ball.impact_count = std::max(ball.impact_count, 35);
    }
}

}  // namespace

void DynamicWorld::clear() {
    initial_entities_.clear();
    entities_.clear();
    initial_vanishing_segments_.clear();
    vanishing_segments_.clear();
    trode_sfx_cooldown_ticks_ = 0;
    prefab_colliders_.clear();
    wavy_colliders_.clear();
    level_stem_upper_.clear();
    reset_pokey_scheduler();
    reset_bridge_scheduler();
}

void DynamicWorld::add_vanishing_floor_segment(const VanishingFloorSegment& seg) {
    initial_vanishing_segments_.push_back(seg);
    vanishing_segments_.push_back(seg);
}

bool DynamicWorld::is_dfloor_solid(const DynamicEntity& e) noexcept {
    if (e.kind != DynamicEntityKind::DFloor) {
        return true;
    }
    if (e.is_border_only) {
        return false;
    }
    return e.state_ticks < (kDFloorVisibleTicks + kDFloorBlinkTicks);
}

bool DynamicWorld::is_dfloor_blinking(const DynamicEntity& e) noexcept {
    return e.kind == DynamicEntityKind::DFloor && !e.is_border_only &&
           e.state_ticks >= kDFloorVisibleTicks &&
           e.state_ticks < (kDFloorVisibleTicks + kDFloorBlinkTicks);
}

bool DynamicWorld::is_dfloor_visible(const DynamicEntity& e) noexcept {
    if (e.kind != DynamicEntityKind::DFloor || e.is_border_only) {
        return true;
    }
    if (e.state_ticks < kDFloorVisibleTicks) {
        return true;
    }
    if (e.state_ticks < kDFloorVisibleTicks + kDFloorBlinkTicks) {
        return (((e.state_ticks - kDFloorVisibleTicks) / kDFloorBlinkHalfPeriodTicks) % 2) == 0;
    }
    return false;
}

bool DynamicWorld::is_vanishing_segment_visible(uint8_t group_id) const noexcept {
    for (const auto& seg : vanishing_segments_) {
        if (seg.group_id != group_id) {
            continue;
        }
        if (seg.state == VanishSegmentState::Visible || seg.state == VanishSegmentState::Delay) {
            return true;
        }
        if (seg.state == VanishSegmentState::Blinking) {
            return ((seg.state_ticks / kVanishBlinkHalfPeriodTicks) % 2) == 0;
        }
        return false;
    }
    return true;
}

uint32_t DynamicWorld::hidden_visual_group_mask() const noexcept {
    uint32_t mask = 0u;
    for (const auto& seg : vanishing_segments_) {
        if (seg.group_id == 0 || seg.group_id >= 32) {
            continue;
        }
        const bool visible =
            (seg.state == VanishSegmentState::Visible || seg.state == VanishSegmentState::Delay) ||
            (seg.state == VanishSegmentState::Blinking &&
             ((seg.state_ticks / kVanishBlinkHalfPeriodTicks) % 2) == 0);
        if (!visible) {
            mask |= (1u << seg.group_id);
        }
    }
    return mask;
}

uint8_t DynamicWorld::classify_vanishing_floor_group(std::string_view level_stem,
                                                     const hb::core::MeshGeom& geom,
                                                     const hb::math::Vec3& v0,
                                                     const hb::math::Vec3& v1,
                                                     const hb::math::Vec3& v2) noexcept {
    if (level_stem.empty() || geom.flags.no_render) {
        return 0;
    }
    if (to_upper(level_stem) != "LEVELDARK") {
        return 0;
    }
    if (to_lower(geom.material.texture_filename) != "blackchecker.png") {
        return 0;
    }
    const hb::math::Vec3 e1 = v1 - v0;
    const hb::math::Vec3 e2 = v2 - v0;
    const hb::math::Vec3 n = e1.cross(e2).normalized();
    if (n.y <= 0.4f) {
        return 0;
    }
    const hb::math::Vec3 c = (v0 + v1 + v2) * (1.0f / 3.0f);
    // Segment 1: curved checkerboard track leading into vertical loop/ring (E:ZOOP)
    if (c.x >= 3165.0f && c.x <= 3960.0f &&
        c.y >= -3705.0f && c.y <= -3485.0f &&
        c.z >= -3895.0f && c.z <= -3593.0f) {
        return 1;
    }
    // Segment 2: curved/angled checkerboard floor in CP (A) area (outlined by permanent DFLOOR4)
    if (c.x >= 3468.0f && c.x <= 4427.0f &&
        c.y >= -4200.0f && c.y <= -3980.0f &&
        c.z >= -4340.0f && c.z <= -3790.0f) {
        return 2;
    }
    return 0;
}

void DynamicWorld::set_pokey_seed(uint32_t seed) noexcept {
    pokey_rng_seed_ = (seed != 0u) ? seed : 0x51A79EEDu;
    pokey_rng_state_ = pokey_rng_seed_;
}

uint32_t DynamicWorld::next_pokey_rand() noexcept {
    uint32_t x = (pokey_rng_state_ != 0u) ? pokey_rng_state_ : 0x51A79EEDu;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    pokey_rng_state_ = x;
    return x;
}

void DynamicWorld::reset_pokey_scheduler() noexcept {
    pokey_rng_state_ = (pokey_rng_seed_ != 0u) ? pokey_rng_seed_ : 0x51A79EEDu;
    pokey_cycle_ticks_ = 0;
    pokey_wave_count_ = 0;
    pokey_wave_sfx_pending_ = false;
}

void DynamicWorld::set_bridge_seed(uint32_t seed) noexcept {
    bridge_rng_seed_ = (seed != 0u) ? seed : 0xB81D9E51u;
    bridge_rng_state_ = bridge_rng_seed_;
}

uint32_t DynamicWorld::next_bridge_rand() noexcept {
    uint32_t x = (bridge_rng_state_ != 0u) ? bridge_rng_state_ : 0xB81D9E51u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    bridge_rng_state_ = x;
    return x;
}

void DynamicWorld::reset_bridge_scheduler() noexcept {
    bridge_rng_state_ = (bridge_rng_seed_ != 0u) ? bridge_rng_seed_ : 0xB81D9E51u;
}

void DynamicWorld::set_bonk_ambush_trigger(const hb::math::Vec3& trig_min,
                                           const hb::math::Vec3& trig_max) {
    auto apply = [&](std::vector<DynamicEntity>& list) {
        for (auto& e : list) {
            if (e.kind != DynamicEntityKind::Bonk) {
                continue;
            }
            e.bonk_requires_trigger = true;
            e.bonk_revealed = false;
            e.bonk_needs_retarget = false;
            e.has_bonk_trigger_box = true;
            e.bonk_trigger_min = trig_min;
            e.bonk_trigger_max = trig_max;
            e.bonk_move_start = e.home_pos;
            e.bonk_move_target = e.home_pos;
            e.sub_state = 0;
            e.state_ticks = 0;
            e.anim_angle = -0.05f;
            e.prev_anim_angle = -0.05f;
        }
    };
    apply(initial_entities_);
    apply(entities_);
}

void DynamicWorld::advance_pop_cylinder_wave() {
    std::vector<size_t> pop_indices;
    for (size_t i = 0; i < entities_.size(); ++i) {
        if (entities_[i].active && entities_[i].kind == DynamicEntityKind::PopCylinder) {
            pop_indices.push_back(i);
        }
    }
    if (pop_indices.empty()) {
        return;
    }

    if (pokey_wave_count_ == 0 || pokey_cycle_ticks_ >= kPopCylinderCycleTicks) {
        pokey_cycle_ticks_ = 0;
        ++pokey_wave_count_;

        const size_t n = pop_indices.size();
        const size_t min_k = (n >= 16)
                                 ? kPopCylinderMinActive
                                 : std::max<size_t>(1, n / 4);
        const size_t max_k = (n >= 16)
                                 ? std::min(kPopCylinderMaxActive, n)
                                 : std::max<size_t>(min_k, (3 * n) / 4);
        const size_t span = (max_k >= min_k) ? (max_k - min_k + 1) : 1;
        const size_t k = min_k + (static_cast<size_t>(next_pokey_rand()) % span);

        std::vector<size_t> order(n);
        for (size_t i = 0; i < n; ++i) {
            order[i] = i;
        }
        for (size_t i = 0; i < k && i < n; ++i) {
            const size_t j = i + (static_cast<size_t>(next_pokey_rand()) % (n - i));
            std::swap(order[i], order[j]);
        }

        std::vector<bool> next_sel(n, false);
        for (size_t i = 0; i < k && i < n; ++i) {
            next_sel[order[i]] = true;
        }

        // Ensure every wave after the first flips at least one tube so old retract & new extend simultaneously.
        if (pokey_wave_count_ > 1 && n >= 2) {
            bool any_diff = false;
            size_t first_sel = n;
            size_t first_unsel = n;
            for (size_t j = 0; j < n; ++j) {
                const bool cur_sel = entities_[pop_indices[j]].pop_selected;
                if (next_sel[j] != cur_sel) {
                    any_diff = true;
                    break;
                }
                if (next_sel[j] && first_sel == n) {
                    first_sel = j;
                }
                if (!next_sel[j] && first_unsel == n) {
                    first_unsel = j;
                }
            }
            if (!any_diff && first_sel < n && first_unsel < n) {
                next_sel[first_sel] = false;
                next_sel[first_unsel] = true;
            }
        }

        bool any_moving = false;
        for (size_t j = 0; j < n; ++j) {
            DynamicEntity& e = entities_[pop_indices[j]];
            const bool want_up = next_sel[j];
            const float new_target = want_up ? e.pop_extended_y : e.pop_retracted_y;
            e.pop_selected = want_up;
            if (std::abs(e.position.y - new_target) > 0.05f) {
                e.pop_start_y = e.position.y;
                e.pop_target_y = new_target;
                e.pop_anim_ticks = 0;
                any_moving = true;
            } else {
                e.pop_start_y = new_target;
                e.pop_target_y = new_target;
                e.pop_anim_ticks = kPopCylinderTransitionTicks;
            }
        }
        if (any_moving) {
            pokey_wave_sfx_pending_ = true;
        }
    }

    ++pokey_cycle_ticks_;
}

void DynamicWorld::reset() {
    entities_ = initial_entities_;
    vanishing_segments_ = initial_vanishing_segments_;
    trode_sfx_cooldown_ticks_ = 0;
    reset_pokey_scheduler();
    reset_bridge_scheduler();
    rebuild_all_wavy_colliders();
}

void DynamicWorld::reset_ball_interactions() {
    for (auto& e : entities_) {
        e.prev_scale = e.scale;
        e.visual_recoil_ticks = 0;
        e.prev_visual_scale_mult = 1.0f;
        e.visual_scale_mult = 1.0f;
        switch (e.kind) {
            case DynamicEntityKind::Catapult:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.action_ticks = 0;
                e.cooldown_ticks = 0;
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::VacuumTube:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                break;
            case DynamicEntityKind::NeonPlatform:
                e.sub_state = 0;
                e.flag_up = false;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                break;
            case DynamicEntityKind::Wobbly:
                e.anim_angle = 0.0f;
                e.anim_angle_secondary = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.prev_anim_angle_secondary = 0.0f;
                e.ang_vel_primary = 0.0f;
                e.ang_vel_secondary = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, 0.0f);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::Wavy:
                e.phase = e.initial_phase;
                e.prev_phase = e.initial_phase;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, 0.0f);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::Bridge:
                if (e.is_one_shot_drawbridge) {
                    // One-shot drawbridge stays open across mid-race SAFESPOT respawns;
                    // only full DynamicWorld::reset() closes it on RESET / level reload.
                    break;
                }
                e.sub_state = 0;
                e.state_ticks = 0;
                e.drop_vel_y = 0.0f;
                e.cooldown_ticks = 0;
                e.phase = e.initial_phase;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.anim_angle_secondary = 0.0f;
                e.prev_anim_angle_secondary = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, 0.0f);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::Trapdoor:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                e.flag_up = false;
                e.phase = e.initial_phase;
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::BadBall:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                e.flag_up = true;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                e.ai_steer_dir = {};
                e.ground_normal = {0.0f, 1.0f, 0.0f};
                e.ai_fall_vel_y = 0.0f;
                e.ai_respawn_ticks = 0;
                e.ai_alpha = 1.0f;
                e.prev_ai_alpha = 1.0f;
                e.prev_world_rot = e.roll_quat;
                e.world_rot = e.roll_quat;
                break;
            case DynamicEntityKind::FollowBall:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                e.flag_up = false;
                e.path_index = 0;
                e.velocity = {};
                e.ai_steer_dir = {};
                e.ground_normal = {0.0f, 1.0f, 0.0f};
                e.ai_fall_vel_y = 0.0f;
                e.ai_respawn_ticks = 0;
                e.ai_alpha = 1.0f;
                e.prev_ai_alpha = 1.0f;
                e.position = {e.home_pos.x, e.home_pos.y + e.radius, e.home_pos.z};
                e.prev_position = e.position;
                e.roll_quat = hb::math::Quat::identity();
                e.prev_world_rot = e.roll_quat;
                e.world_rot = e.roll_quat;
                break;
            case DynamicEntityKind::PipeBall:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                e.flag_up = false;
                e.ai_respawn_ticks = e.action_ticks;
                e.position = {e.home_pos.x, e.home_pos.y + 8.0f, e.home_pos.z};
                e.prev_position = e.position;
                e.velocity = {};
                e.ai_steer_dir = e.aux_dir;
                e.ground_normal = {0.0f, 1.0f, 0.0f};
                e.ai_fall_vel_y = 0.0f;
                e.ai_alpha = 0.0f;
                e.prev_ai_alpha = 0.0f;
                e.roll_quat = hb::math::Quat::identity();
                e.prev_world_rot = e.roll_quat;
                e.world_rot = e.roll_quat;
                e.phase = e.initial_phase;
                e.prev_phase = e.initial_phase;
                break;
            case DynamicEntityKind::Mace:
                e.phase = e.initial_phase;
                e.prev_phase = e.initial_phase;
                e.anim_angle = eval_mace_angle(e.initial_phase);
                e.prev_anim_angle = e.anim_angle;
                e.world_rot = compute_entity_world_rot(e, e.anim_angle, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
                e.cooldown_ticks = 0;
                break;
            case DynamicEntityKind::Windmill:
                e.cooldown_ticks = 0;
                break;
            case DynamicEntityKind::Handsaw: {
                e.phase = e.initial_phase;
                e.prev_phase = e.initial_phase;
                e.cooldown_ticks = 0;
                e.path_t = e.initial_path_t;
                e.path_dir = 1.0f;
                e.anim_angle = e.initial_anim_angle;
                e.prev_anim_angle = e.initial_anim_angle;
                const float stroke =
                    kHandsawStrokeCenterOffsetY + std::sin(e.phase * kHandsawStrokeFreq) * kHandsawStrokeAmp;
                if (e.path_points.size() >= 2) {
                    hb::math::Vec3 sp{};
                    hb::math::Vec3 tan{};
                    float total_len = 0.0f;
                    sample_smooth_spline(e.path_points, e.flag_up, e.path_t, sp, tan, total_len);
                    e.position = {sp.x, sp.y + e.param_home + stroke, sp.z};
                } else {
                    const hb::math::Vec3 blade_axis = base_rotation_quat(e.base_rot_rad).rotate({0.0f, 1.0f, 0.0f});
                    e.position = e.home_pos + blade_axis * stroke;
                }
                e.prev_position = e.position;
                e.velocity = {};
                e.world_rot = compute_entity_world_rot(e, e.anim_angle, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
                break;
            }
            case DynamicEntityKind::Bonk:
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                e.flag_up = false;
                e.bonk_revealed = !e.bonk_requires_trigger;
                e.bonk_needs_retarget = e.bonk_revealed;
                e.bonk_move_start = e.home_pos;
                e.bonk_move_target = e.home_pos;
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                e.anim_angle = -0.05f;
                e.prev_anim_angle = -0.05f;
                e.world_rot = compute_entity_world_rot(e, -0.05f, 0.0f);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::Lifter:
                e.phase = e.initial_phase;
                e.sub_state = 0;
                e.state_ticks = 0;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                e.cooldown_ticks = 0;
                break;
            case DynamicEntityKind::Looper:
                e.phase = e.initial_phase;
                e.prev_phase = e.initial_phase;
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
                e.cooldown_ticks = 0;
                break;
            case DynamicEntityKind::Sawblade:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                e.flag_up = false;
                e.path_t = 0.0f;
                e.path_dir = 1.0f;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.aux_start = e.home_pos;
                e.velocity = {};
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, 0.0f);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::PopCylinder:
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                e.pop_start_y = e.pop_retracted_y;
                e.pop_target_y = e.pop_retracted_y;
                e.pop_anim_ticks = kPopCylinderTransitionTicks;
                e.pop_selected = false;
                e.cooldown_ticks = 0;
                break;
            case DynamicEntityKind::DFloor:
                if (!e.is_border_only) {
                    e.state_ticks = 0;
                    e.phase = 0.0f;
                    e.prev_phase = 0.0f;
                    e.cooldown_ticks = 0;
                }
                break;
            case DynamicEntityKind::MouseTrap:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.action_ticks = 0;
                e.cooldown_ticks = 0;
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.world_rot = compute_entity_world_rot(e, 0.0f, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::BlockDawg:
                e.path_t = e.initial_path_t;
                e.path_dir = 1.0f;
                e.state_ticks = 0;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.velocity = {};
                e.world_rot = compute_entity_world_rot(e, e.anim_angle, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
                break;
            case DynamicEntityKind::SpeedCylinder:
                e.sub_state = 0;
                e.state_ticks = 0;
                e.cooldown_ticks = 0;
                break;
            case DynamicEntityKind::WaterWheel:
            case DynamicEntityKind::Swirl:
            case DynamicEntityKind::Tipper:
                e.cooldown_ticks = 0;
                break;
            default:
                break;
        }
    }
    for (auto& seg : vanishing_segments_) {
        seg.state = VanishSegmentState::Visible;
        seg.state_ticks = 0;
        seg.triggered = false;
    }
    trode_sfx_cooldown_ticks_ = 0;
    reset_pokey_scheduler();
    rebuild_all_wavy_colliders();
}

void DynamicWorld::register_prefab_collider(const std::string& asset_path,
                                            std::shared_ptr<hb::physics::CollisionWorld> collider) {
    if (!asset_path.empty() && collider != nullptr) {
        prefab_colliders_[to_lower(asset_path)] = std::move(collider);
        refresh_entity_local_bounds();
        rebuild_all_wavy_colliders();
    }
}

void DynamicWorld::refresh_entity_local_bounds() {
    auto update_list = [this](std::vector<DynamicEntity>& list) {
        for (auto& e : list) {
            if (e.primary_asset.empty()) {
                continue;
            }
            const auto it = prefab_colliders_.find(to_lower(e.primary_asset));
            if (it == prefab_colliders_.end() || it->second == nullptr) {
                continue;
            }
            const auto& cw = *it->second;
            bool found_floor = false;
            hb::math::Vec3 mn{1e9f, 1e9f, 1e9f};
            hb::math::Vec3 mx{-1e9f, -1e9f, -1e9f};
            for (const auto& t : cw.solid_triangles()) {
                if (t.normal.y > 0.4f) {
                    found_floor = true;
                    for (const auto& v : {t.v0, t.v1, t.v2}) {
                        mn.x = std::min(mn.x, v.x);
                        mn.y = std::min(mn.y, v.y);
                        mn.z = std::min(mn.z, v.z);
                        mx.x = std::max(mx.x, v.x);
                        mx.y = std::max(mx.y, v.y);
                        mx.z = std::max(mx.z, v.z);
                    }
                }
            }
            if (!found_floor && !cw.solid_triangles().empty()) {
                const auto wb = cw.world_bounds();
                mn = wb.min;
                mx = wb.max;
                found_floor = true;
            }
            if (found_floor) {
                e.local_bounds_min = mn;
                e.local_bounds_max = mx;
                e.local_floor_center = (mn + mx) * 0.5f;
                e.has_local_bounds = true;
            }
        }
    };
    update_list(entities_);
    update_list(initial_entities_);
}

void DynamicWorld::load_prefab_colliders(const std::string& levels_dir) {
    prefab_colliders_.clear();
    if (levels_dir.empty()) {
        return;
    }
    for (const auto& e : initial_entities_) {
        if (!e.is_walkable_collider || e.primary_asset.empty()) {
            continue;
        }
        const std::string key = to_lower(e.primary_asset);
        if (key.size() < 10 || key.compare(key.size() - 10, 10, ".meshworld") != 0) {
            continue;
        }
        if (prefab_colliders_.find(key) != prefab_colliders_.end()) {
            continue;
        }
        const std::string fname = std::filesystem::path(e.primary_asset).filename().string();
        const std::string full_path = resolve_file_ci_local(levels_dir, fname);
        if (full_path.empty()) {
            continue;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(full_path);
        if (!wres.ok) {
            continue;
        }
        auto cw = std::make_shared<hb::physics::CollisionWorld>();
        cw->build_from_meshworld(wres.world, /*single_sided_all=*/true);
        if (!cw->solid_triangles().empty()) {
            prefab_colliders_.emplace(key, std::move(cw));
        }
    }
    refresh_entity_local_bounds();
    rebuild_all_wavy_colliders();
}

float DynamicWorld::eval_wavy_offset_y(float local_z,
                                       float phase,
                                       float min_z,
                                       float max_z) noexcept {
    const float len = std::max(1.0f, max_z - min_z);
    const float u = std::clamp((max_z - local_z) / len, 0.0f, 1.0f);
    const float env = std::sin(hb::math::kPi * u);
    return kWavyAmplitude * env * std::sin(u * kWavySpatialFreq - phase * kWavyTemporalFreq);
}

void DynamicWorld::rebuild_wavy_collider(size_t entity_idx) {
    if (entity_idx >= entities_.size()) {
        return;
    }
    const DynamicEntity& e = entities_[entity_idx];
    if (e.kind != DynamicEntityKind::Wavy) {
        return;
    }
    const auto it = prefab_colliders_.find(to_lower(e.primary_asset));
    if (it == prefab_colliders_.end() || it->second == nullptr) {
        return;
    }
    const float min_z = e.has_local_bounds ? e.local_bounds_min.z : -700.0f;
    const float max_z = e.has_local_bounds ? e.local_bounds_max.z : 0.0f;
    std::vector<hb::physics::CollisionTriangle> deformed = it->second->solid_triangles();
    for (auto& tri : deformed) {
        tri.v0.y += eval_wavy_offset_y(tri.v0.z, e.phase, min_z, max_z);
        tri.v1.y += eval_wavy_offset_y(tri.v1.z, e.phase, min_z, max_z);
        tri.v2.y += eval_wavy_offset_y(tri.v2.z, e.phase, min_z, max_z);
    }
    auto& cw = wavy_colliders_[entity_idx];
    if (!cw) {
        cw = std::make_shared<hb::physics::CollisionWorld>();
    }
    cw->build_from_triangles(std::move(deformed), {}, {}, /*single_sided_all=*/true);
}

void DynamicWorld::rebuild_all_wavy_colliders() {
    wavy_colliders_.clear();
    for (size_t i = 0; i < entities_.size(); ++i) {
        if (entities_[i].kind == DynamicEntityKind::Wavy) {
            rebuild_wavy_collider(i);
        }
    }
}

size_t DynamicWorld::count_kind(DynamicEntityKind kind) const noexcept {
    size_t n = 0;
    for (const auto& e : entities_) {
        if (e.kind == kind) {
            ++n;
        }
    }
    return n;
}

float DynamicWorld::nearest_fan_proximity(const hb::math::Vec3& listener_pos,
                                          float min_rolloff,
                                          float max_rolloff) const noexcept {
    float best = 0.0f;
    const float range = (max_rolloff > min_rolloff) ? (max_rolloff - min_rolloff) : 1.0f;
    for (const auto& e : entities_) {
        if (!e.active || e.kind != DynamicEntityKind::Fan) {
            continue;
        }
        const float dist = (e.position - listener_pos).length();
        float gain = 0.0f;
        if (dist <= min_rolloff) {
            gain = 1.0f;
        } else if (dist < max_rolloff) {
            gain = 1.0f - (dist - min_rolloff) / range;
        }
        if (e.flag_super) {
            gain = std::min(1.0f, gain * 1.15f);
        } else if (e.flag_slow) {
            gain *= 0.65f;
        }
        best = std::max(best, gain);
    }
    return best;
}

std::vector<std::string> DynamicWorld::unique_asset_paths() const {
    std::unordered_set<std::string> seen;
    std::vector<std::string> out;
    auto push = [&](const std::string& p) {
        if (!p.empty() && seen.insert(p).second) {
            out.push_back(p);
        }
    };
    for (const auto& e : initial_entities_) {
        push(e.primary_asset);
        push(e.secondary_asset);
        if (e.kind == DynamicEntityKind::MouseTrap) {
            push("Levels/MouseTrap.MESHWORLD#base");
            push("Levels/MouseTrap.MESHWORLD#bar");
        }
    }
    return out;
}

hb::math::Quat DynamicWorld::fan_facing_quat(const DynamicEntity& e) {
    // Matches TowerLevel_Ctor (0x00438C20): 360 - rotY converts DX LH yaw to RH world yaw.
    return hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, -e.base_rot_rad.y);
}

hb::math::Vec3 DynamicWorld::fan_forward_dir(const DynamicEntity& e) {
    // FanBody.MESH open grille faces local -X; Fanblades.MESH sits near x=0 facing -X.
    return fan_facing_quat(e).rotate({-1.0f, 0.0f, 0.0f}).normalized({-1.0f, 0.0f, 0.0f});
}

hb::math::Vec3 DynamicWorld::gear_axle_world_dir(const DynamicEntity& e) {
    return entity_base_rotation_quat(e).rotate({1.0f, 0.0f, 0.0f}).normalized({1.0f, 0.0f, 0.0f});
}

hb::math::Vec3 DynamicWorld::bonk_head_world_pos(const DynamicEntity& e) {
    // Level5-Bonk.MESHWORLD mallet head center (matches IMPACT refpoint (0, -82.99, -254.32) and head AABB).
    return e.position + e.world_rot.rotate({0.0f, -40.0f, -254.32f});
}

hb::math::Vec3 DynamicWorld::speed_cylinder_boost_dir(const DynamicEntity& e) {
    return base_rotation_quat(e.base_rot_rad)
        .rotate({0.0f, 0.0f, 1.0f})
        .normalized({0.0f, 0.0f, 1.0f});
}

float DynamicWorld::eval_mace_angle(float phase) noexcept {
    const float t_mod = std::fmod(std::max(0.0f, phase), kMaceCycleSec);
    constexpr float t_top = kMaceRaiseDurSec;                    // 1.50 s
    constexpr float t_slam = t_top + kMaceTopHoldSec;            // 1.70 s
    constexpr float t_bot = t_slam + kMaceSlamDurSec;            // 1.92 s
    if (t_mod < t_top) {
        // Quintic slow wind-up raise with smooth anticipation
        const float u = std::clamp(t_mod / kMaceRaiseDurSec, 0.0f, 1.0f);
        return kMaceRaisedAngleRad * smootherstep(u);
    }
    if (t_mod < t_slam) {
        // Weighted apex hover overhang before heavy drop
        const float u = std::clamp((t_mod - t_top) / kMaceTopHoldSec, 0.0f, 1.0f);
        return kMaceRaisedAngleRad + 0.03f * std::sin(hb::math::kPi * u);
    }
    if (t_mod < t_bot) {
        // Gravity-weighted accelerating slam down to track surface
        const float u = std::clamp((t_mod - t_slam) / kMaceSlamDurSec, 0.0f, 1.0f);
        return kMaceRaisedAngleRad * (1.0f - u * u * (0.25f + 0.75f * u));
    }
    // Brief damped impact settle bounce before resting flat at 0.0
    const float elapsed_bot = t_mod - t_bot;
    if (elapsed_bot < 0.18f) {
        const float b = elapsed_bot / 0.18f;
        return 0.09f * std::sin(hb::math::kPi * b) * std::exp(-3.0f * b);
    }
    return 0.0f;
}

hb::math::Vec3 DynamicWorld::mace_head_world_pos(const DynamicEntity& e) {
    // Level4-Mace.MESHWORLD spiked head / BREAKER refpoint center along local +X.
    return e.position + e.world_rot.rotate({98.1f, 18.0f, 0.0f}) * e.scale;
}

bool DynamicWorld::sawblade_disc_hits_sphere(const DynamicEntity& e,
                                             const hb::math::Vec3& center,
                                             float sphere_radius) {
    const hb::math::Quat base_q = base_rotation_quat(e.base_rot_rad);
    const hb::math::Quat inv_base_q{base_q.w, -base_q.x, -base_q.y, -base_q.z};
    const hb::math::Vec3 lp = inv_base_q.rotate(center - e.position);
    const float r_disc = kSawbladeDiscRadius * e.scale;
    const float half_t = kSawbladeDiscHalfThickness * e.scale;
    const float cx = std::clamp(lp.x, -half_t, half_t);
    const float yz_len = std::hypot(lp.y, lp.z);
    float cy = lp.y;
    float cz = lp.z;
    if (yz_len > r_disc && yz_len > 1e-5f) {
        const float sc = r_disc / yz_len;
        cy *= sc;
        cz *= sc;
    }
    const float dx = lp.x - cx;
    const float dy = lp.y - cy;
    const float dz = lp.z - cz;
    return (dx * dx + dy * dy + dz * dz) <= (sphere_radius * sphere_radius);
}

void DynamicWorld::clamp_vec_finite(hb::math::Vec3& v, float max_len) {
    if (!is_finite_vec(v)) {
        v = {};
        return;
    }
    const float len_sq = v.length_sq();
    if (len_sq > max_len * max_len && len_sq > 1e-8f) {
        v *= (max_len / std::sqrt(len_sq));
    }
}

void DynamicWorld::build_from_meshworld(const hb::core::MeshWorld& world,
                                        std::string_view level_stem) {
    clear();
    const std::string stem_upper = to_upper(level_stem);
    level_stem_upper_ = stem_upper;

    // Derive active race theme color & dominant checker texture for per-race dynamic platforms.
    race_checker_texture_.clear();
    race_theme_color_ = {0.42f, 0.62f, 0.91f};
    {
        std::unordered_map<std::string, size_t> checker_counts;
        hb::math::Vec3 sat_sum{};
        size_t sat_n = 0;
        hb::math::Vec3 all_sum{};
        size_t all_n = 0;
        for (const auto& g : world.geoms) {
            if (g.flags.no_render || g.flags.is_decal) {
                continue;
            }
            const size_t tris = g.indices.size() / 3;
            if (!g.material.texture_filename.empty()) {
                if (contains(to_upper(g.material.texture_filename), "CHECKER")) {
                    checker_counts[g.material.texture_filename] += tris;
                }
            } else {
                const float r = g.material.diffuse.r;
                const float gr = g.material.diffuse.g;
                const float b = g.material.diffuse.b;
                const float mx = std::max({r, gr, b});
                const float mn = std::min({r, gr, b});
                all_sum += hb::math::Vec3{r, gr, b};
                ++all_n;
                if (mx - mn > 0.08f) {
                    sat_sum += hb::math::Vec3{r, gr, b};
                    ++sat_n;
                }
            }
        }
        size_t best_tris = 0;
        for (const auto& [tex, cnt] : checker_counts) {
            if (cnt > best_tris) {
                best_tris = cnt;
                race_checker_texture_ = tex;
            }
        }
        if (sat_n > 0) {
            race_theme_color_ = sat_sum * (1.0f / static_cast<float>(sat_n));
        } else if (all_n > 0) {
            race_theme_color_ = all_sum * (1.0f / static_cast<float>(all_n));
        } else if (stem_upper == "LEVEL1" || stem_upper == "LEVELGLASS") {
            race_theme_color_ = {0.88f, 0.48f, 0.90f};
        } else if (stem_upper == "LEVELCASCADE" || stem_upper == "LEVEL6") {
            race_theme_color_ = {0.92f, 0.48f, 0.10f};
        } else if (stem_upper == "LEVEL2") {
            race_theme_color_ = {0.35f, 0.56f, 0.90f};
        } else if (stem_upper == "LEVEL3") {
            race_theme_color_ = {0.45f, 0.78f, 0.50f};
        } else if (stem_upper == "LEVEL4") {
            race_theme_color_ = {0.95f, 0.84f, 0.15f};
        } else if (stem_upper == "LEVELUP") {
            race_theme_color_ = {0.62f, 0.14f, 0.58f};
        } else if (stem_upper == "LEVELDARK") {
            race_theme_color_ = {0.95f, 0.92f, 0.10f};
        } else if (stem_upper == "LEVEL5" || stem_upper == "LEVELIMPOSSIBLE") {
            race_theme_color_ = {0.82f, 0.12f, 0.12f};
        } else if (stem_upper == "LEVEL8") {
            race_theme_color_ = {0.50f, 0.48f, 0.78f};
        } else if (stem_upper == "LEVEL7") {
            race_theme_color_ = {0.56f, 0.76f, 0.27f};
        } else if (stem_upper == "LEVEL9") {
            race_theme_color_ = {0.14f, 0.62f, 0.94f};
        } else if (stem_upper == "LEVEL10") {
            race_theme_color_ = {0.84f, 0.70f, 0.31f};
        }
        // Master Race (Level10): calibrate theme color so theme_color * mx (0.91) on cross-level
        // prefabs (Level3-Tipper, Level2-Bridge) matches static S:WALLS gold (0.84, 0.70, 0.31)
        // and dark trim (0.42, 0.37, 0.15) per Level_AssignTexturesAndScales (0x00411BA0).
        if (stem_upper == "LEVEL10") {
            race_theme_color_ = {0.923f, 0.769f, 0.341f};
            if (race_checker_texture_.empty()) {
                race_checker_texture_ = "GreyOutlineChecker.png";
            }
        }
    }

    int tarbubble_idx = 0;
    size_t mace_idx = 0;
    int entity_idx = 0;

    for (const auto& rp : world.ref_points) {
        const std::string upper_name = to_upper(rp.name);
        if (upper_name.empty()) {
            continue;
        }

        const auto tags = TagParser::parse_tags(rp.name);
        std::string match_name = upper_name;
        if (const auto ent_tag = TagParser::find_child_value(tags, "ENTITY")) {
            // Vanilla Level1.MESHWORLD has 0 dynamic objects (refs/hamsterball-re/docs/S1_COMPLETE_LIST.md);
            // skip tampered custom-mod entries like "cEnt_001 <ENTITY>Chomper</ENTITY>" completely.
            if (stem_upper == "LEVEL1" && starts_with(upper_name, "CENT_")) {
                continue;
            }
            match_name = to_upper(*ent_tag);
        } else if (is_ignored_marker(upper_name)) {
            continue;
        }
        if (stem_upper == "LEVEL1" && starts_with(match_name, "CHOMPER")) {
            continue;
        }

        // Trim whitespace/tag suffix to inspect primary prefix cleanly.
        DynamicEntity e;
        e.name = rp.name;
        e.home_pos = hb::math::Vec3(rp.position);
        e.position = e.home_pos;
        e.prev_position = e.home_pos;
        auto finite_or_zero = [](float v) { return std::isfinite(v) ? v : 0.0f; };
        e.base_rot_rad = {
            finite_or_zero(rp.rotation.x) * hb::math::kDegToRad,
            finite_or_zero(rp.rotation.y) * hb::math::kDegToRad,
            finite_or_zero(rp.rotation.z) * hb::math::kDegToRad,
        };
        e.phase = static_cast<float>(entity_idx) * 0.65f;

        if (!is_finite_vec(e.home_pos)) {
            continue;
        }

        bool matched = true;
        std::optional<DynamicEntity> companion_entity;

        if (starts_with(match_name, "BADBALL")) {
            e.kind = DynamicEntityKind::BadBall;
            e.primary_asset = "Meshes/8Ball.MESH";
            e.radius = hb::physics::BallState::kEightBallRadius;
            if (auto sz = parse_float_tag(tags, "SIZE")) {
                e.radius = std::clamp(*sz, 10.0f, 60.0f);
            }
            // Exact visual-to-collision parity: 8Ball.MESH vertex radius == 25.0 units.
            e.scale = e.radius / kBadBallMeshBaseRadius;
            // CreateBadBall (0x40BCA0): center Y sits at floor refpoint Y + radius (never sunk).
            e.home_pos.y = rp.position.y + e.radius;
            e.position = e.home_pos;
            e.prev_position = e.home_pos;
            e.roll_quat = hb::math::Quat::identity();
            e.world_rot = e.roll_quat;
            e.prev_world_rot = e.roll_quat;
            e.ground_normal = {0.0f, 1.0f, 0.0f};
            e.ai_steer_dir = {};
            e.ai_fall_vel_y = 0.0f;
            e.ai_respawn_ticks = 0;
            e.ai_alpha = 1.0f;
            e.prev_ai_alpha = 1.0f;
            e.flag_up = true;
            e.sub_state = 0;
            if (auto c = parse_float_tag(tags, "CHASE")) {
                e.param_chase = *c;
            }
            if (auto h = parse_float_tag(tags, "HOME")) {
                e.param_home = *h;
            }
        } else if (starts_with(match_name, "FOLLOWBALLSPOT")) {
            e.kind = DynamicEntityKind::FollowBall;
            e.primary_asset = "Meshes/8Ball.MESH";
            e.radius = kFollowBallRadius;
            e.scale = e.radius / kBadBallMeshBaseRadius;
            e.base_rot_rad = {0.0f, 0.0f, 0.0f};
            e.home_pos = hb::math::Vec3(rp.position);
            e.position = {e.home_pos.x, e.home_pos.y + e.radius, e.home_pos.z};
            e.prev_position = e.position;
            e.roll_quat = hb::math::Quat::identity();
            e.world_rot = e.roll_quat;
            e.prev_world_rot = e.roll_quat;
            e.ground_normal = {0.0f, 1.0f, 0.0f};
            e.ai_steer_dir = {};
            e.ai_fall_vel_y = 0.0f;
            e.ai_respawn_ticks = 0;
            e.ai_alpha = 1.0f;
            e.prev_ai_alpha = 1.0f;
            e.path_points = find_spline_points(world, "BALLPATH");
            e.path_index = 0;
            e.sub_state = 0;   // 0=DORMANT (hidden), 1=LAUNCHING, 2=CHASING, 3=FALLEN
            e.state_ticks = 0;
            e.cooldown_ticks = 0;
            e.flag_up = false; // true once grounded after launch
        } else if (starts_with(match_name, "LAUNCH") && match_name.size() >= 7 &&
                   std::isdigit(static_cast<unsigned char>(match_name[6])) != 0) {
            // Race 9 (Level6 / Odd Race): LAUNCH01..03 vertical-pipe chrome ball spawners
            // (explicitly ignores Race 14 LAUNCHPOINT).
            int32_t pipe_idx = 0;
            size_t d_end = 6;
            while (d_end < match_name.size() &&
                   std::isdigit(static_cast<unsigned char>(match_name[d_end])) != 0) {
                ++d_end;
            }
            const int32_t parsed_num = std::atoi(match_name.substr(6, d_end - 6).c_str());
            if (parsed_num >= 1) {
                pipe_idx = parsed_num - 1;
            } else {
                for (const auto& prev_e : initial_entities_) {
                    if (prev_e.kind == DynamicEntityKind::PipeBall) {
                        ++pipe_idx;
                    }
                }
            }
            e.kind = DynamicEntityKind::PipeBall;
            e.primary_asset = "Procedural/ChromeBall";
            e.radius = kPipeBallRadius;
            e.scale = e.radius / kBadBallMeshBaseRadius;
            e.base_rot_rad = {0.0f, 0.0f, 0.0f};
            e.home_pos = hb::math::Vec3(rp.position);
            e.position = {e.home_pos.x, e.home_pos.y + 8.0f, e.home_pos.z};
            e.prev_position = e.position;
            e.roll_quat = hb::math::Quat::identity();
            e.world_rot = e.roll_quat;
            e.prev_world_rot = e.roll_quat;
            e.ground_normal = {0.0f, 1.0f, 0.0f};
            e.ai_steer_dir = {1.0f, 0.0f, 0.0f};
            e.aux_dir = {1.0f, 0.0f, 0.0f};
            e.ai_fall_vel_y = 0.0f;
            e.action_ticks = 25 + pipe_idx * kPipeBallInitialStaggerTicks;
            e.ai_respawn_ticks = e.action_ticks;
            e.initial_phase = static_cast<float>(pipe_idx) * (2.0f * hb::math::kPi / 3.0f);
            e.phase = e.initial_phase;
            e.prev_phase = e.initial_phase;
            e.ai_alpha = 0.0f;
            e.prev_ai_alpha = 0.0f;
            e.sub_state = 0;   // 0=WAITING_IN_PIPE, 1=RISING_IN_PIPE, 2=ARCING_OUT, 3=ACTIVE_ON_DECK
            e.state_ticks = 0;
            e.cooldown_ticks = 0;
            e.flag_up = false;
        } else if (starts_with(match_name, "MOUSETRAP")) {
            e.kind = DynamicEntityKind::MouseTrap;
            e.primary_asset = "Levels/MouseTrap.MESHWORLD";
            // CreateMouseTrap (0x0040BF50): 360 - rotY converts DX LH yaw to OpenGL RH world yaw.
            e.base_rot_rad = {0.0f, -rp.rotation.y * hb::math::kDegToRad, 0.0f};
            e.radius = 58.0f;
            e.sub_state = 0;
            e.state_ticks = 0;
            e.anim_angle = 0.0f;
            e.prev_anim_angle = 0.0f;
        } else if (starts_with(match_name, "DRAWBRIDGE")) {
            e.kind = DynamicEntityKind::Bridge;
            e.primary_asset = "Levels/Level4-Drawbridge.MESHWORLD";
            e.radius = 90.0f;
            e.hinge_open_sign = 1.0f;  // +X deck lifts to +Y under +angle around Z
            e.is_one_shot_drawbridge = true;
            e.sub_state = 0;           // 0=closed upright, 1=lowering, 2=permanently open flat
            e.state_ticks = 0;
            e.phase = 0.0f;
            e.initial_phase = 0.0f;
            e.anim_angle = e.hinge_open_sign * kDrawbridgeClosedRad;
            e.prev_anim_angle = e.anim_angle;
        } else if (starts_with(match_name, "BBRIDGE1")) {
            e.kind = DynamicEntityKind::Bridge;
            e.primary_asset = "Levels/Level10-Bridge1.MESHWORLD";
            e.radius = 90.0f;
            e.is_break_bridge = true;
            e.direction_sign = 1.0f;  // right half
            e.sub_state = 0;
            e.state_ticks = 0;
            e.drop_vel_y = 0.0f;
            e.anim_angle = 0.0f;
            e.prev_anim_angle = 0.0f;
            e.anim_angle_secondary = 0.0f;
            e.prev_anim_angle_secondary = 0.0f;
            e.hinge_open_sign = 1.0f;  // -Z deck lifts to +Y under +angle around X
            e.phase = 0.0f;
            e.initial_phase = 0.0f;
        } else if (starts_with(match_name, "BBRIDGE2")) {
            e.kind = DynamicEntityKind::Bridge;
            e.primary_asset = "Levels/Level10-Bridge2.MESHWORLD";
            e.radius = 90.0f;
            e.is_break_bridge = true;
            e.direction_sign = -1.0f;  // left half
            e.sub_state = 0;
            e.state_ticks = 0;
            e.drop_vel_y = 0.0f;
            e.anim_angle = 0.0f;
            e.prev_anim_angle = 0.0f;
            e.anim_angle_secondary = 0.0f;
            e.prev_anim_angle_secondary = 0.0f;
            e.hinge_open_sign = 1.0f;  // -Z deck lifts to +Y under +angle around X
            e.phase = 0.0f;
            e.initial_phase = 0.0f;
        } else if (starts_with(match_name, "BRIDGE")) {
            e.kind = DynamicEntityKind::Bridge;
            e.is_spinner_bridge = (stem_upper == "LEVEL5");
            e.primary_asset = e.is_spinner_bridge
                                  ? "Levels/Level5-Bridge.MESHWORLD"
                                  : "Levels/Level2-Bridge.MESHWORLD";
            if (e.is_spinner_bridge) {
                // Convert DX LH yaw to OpenGL RH so BRIDGE1 spans -Z and BRIDGE2 (rotY=+90) spans +X across gap.
                e.base_rot_rad.y = -rp.rotation.y * hb::math::kDegToRad;
                if (contains(upper_name, "BRIDGE2")) {
                    e.bridge_pair_id = 2;
                } else if (contains(upper_name, "BRIDGE1")) {
                    e.bridge_pair_id = 1;
                }
                e.sub_state = 0;
                e.state_ticks = 0;
                e.drop_vel_y = 0.0f;
                e.anim_angle = 0.0f;
                e.anim_angle_secondary = 0.0f;
            }
            e.radius = 90.0f;
            e.hinge_open_sign = -1.0f;  // -X deck lifts to +Y under -angle around Z
            e.phase = 0.0f;
            e.initial_phase = 0.0f;
            if (contains(upper_name, "NEG")) {
                e.direction_sign = -1.0f;
            }
        } else if (starts_with(match_name, "TIPPER")) {
            e.kind = DynamicEntityKind::Tipper;
            e.primary_asset = "Levels/Level3-Tipper.MESHWORLD";
            e.radius = 95.0f;
        } else if (starts_with(match_name, "WATERWHEEL")) {
            e.kind = DynamicEntityKind::WaterWheel;
            e.primary_asset = "Levels/Level3-WaterWheel.MESHWORLD";
            e.radius = 310.0f;  // actual Level3-WaterWheel radius = 301.3
        } else if (starts_with(match_name, "SWIRL")) {
            e.kind = DynamicEntityKind::Swirl;
            e.primary_asset = "Levels/Level3-Swirl.MESHWORLD";
            e.radius = 210.0f;  // actual Level3-Swirl radius = 205.7
        } else if (starts_with(match_name, "GLUEBIE")) {
            e.kind = DynamicEntityKind::Gluebie;
            e.primary_asset = "Levels/Level3-Gluebie.MESHWORLD";
            e.radius = 45.0f;
        } else if (starts_with(match_name, "TARBUBBLE")) {
            e.kind = DynamicEntityKind::TarBubble;
            e.primary_asset = "Meshes/TarBubble.MESH";
            e.radius = 20.0f;
            e.scale = 0.22f;
            e.phase = static_cast<float>(tarbubble_idx++) * 0.85f;
        } else if (starts_with(match_name, "CATAPULT")) {
            e.kind = DynamicEntityKind::Catapult;
            e.primary_asset = "Levels/Level4-Catapult.MESHWORLD";
            e.radius = 52.0f;
        } else if (starts_with(match_name, "MACE")) {
            e.kind = DynamicEntityKind::Mace;
            e.primary_asset = "Levels/Level4-Mace.MESHWORLD";
            e.initial_phase = static_cast<float>(mace_idx++) * 0.80f;
            e.phase = e.initial_phase;
            e.prev_phase = e.initial_phase;
            e.anim_angle = eval_mace_angle(e.initial_phase);
            e.prev_anim_angle = e.anim_angle;
            e.radius = 48.0f;
        } else if (starts_with(match_name, "WINDMILL")) {
            e.kind = DynamicEntityKind::Windmill;
            e.primary_asset = "Levels/Level4-Windmill.MESHWORLD";
            e.param_speed = (stem_upper == "LEVEL4")
                                ? kRace5WindmillAngularSpeed
                                : kWindmillDefaultAngularSpeed;
            e.radius = 85.0f;
        } else if (starts_with(match_name, "TRAPDOOR")) {
            const hb::math::Quat base_q = base_rotation_quat(e.base_rot_rad);
            e.kind = DynamicEntityKind::Trapdoor;
            e.phase = 0.0f;
            e.initial_phase = 0.0f;
            if (stem_upper == "LEVEL9") {
                e.primary_asset = "Levels/Level9-TrapDoor.MESHWORLD";
                // Convert DX LH yaw (-7.504 deg) to OpenGL RH (+7.504 deg) so hatch sits flush in square hole.
                e.base_rot_rad = {0.0f, -rp.rotation.y * hb::math::kDegToRad, 0.0f};
                const hb::math::Quat sky_q = base_rotation_quat(e.base_rot_rad);
                e.radius = 75.0f;
                e.hinge_open_sign = 1.0f;  // -Z leaf swings UPWARD (+120 deg around +X) on E:TRAPPOP
                e.trapdoor_pop_spawner = true;
                e.sub_state = 0;           // 0=closed flat, 1=popping to 120 deg, 2=closing back, 3=triggered/done
                e.state_ticks = 0;
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                e.aux_pos = e.home_pos + sky_q.rotate({0.0f, 0.0f, -50.0f});
            } else {
                // Tower Race (Level4) double-leaf trapdoor per GlassStands_Ctor (0x438290):
                // hole is 95x95 centered at RefPoint + (0, +9.5, 0) flush with floor surface.
                const hb::math::Vec3 hole_center =
                    e.home_pos + base_q.rotate({0.0f, kTowerTrapdoorFloorOffsetY, 0.0f});
                e.primary_asset = "Levels/Level4-Trapdoor1.MESHWORLD";
                e.home_pos = hole_center + base_q.rotate({0.0f, 0.0f, -kTowerTrapdoorHalfSpan});
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.aux_pos = hole_center;
                e.radius = 52.0f;
                e.hinge_open_sign = 1.0f;  // +Z leaf swings 90 deg downward under +pi/2 around +X

                DynamicEntity leaf2 = e;
                leaf2.name = rp.name + "#Leaf2";
                leaf2.primary_asset = "Levels/Level4-Trapdoor2.MESHWORLD";
                leaf2.home_pos = hole_center + base_q.rotate({0.0f, 0.0f, kTowerTrapdoorHalfSpan});
                leaf2.position = leaf2.home_pos;
                leaf2.prev_position = leaf2.home_pos;
                leaf2.hinge_open_sign = -1.0f;  // -Z leaf swings 90 deg downward under -pi/2 around +X
                companion_entity = std::move(leaf2);
            }
        } else if (starts_with(match_name, "CHOMPER")) {
            e.kind = DynamicEntityKind::Chomper;
            e.primary_asset = "Meshes/Chomper.MESH";
            e.radius = 58.0f;
        } else if (starts_with(match_name, "LIFTER")) {
            e.kind = DynamicEntityKind::Lifter;
            e.phase = 0.0f;
            e.initial_phase = 0.0f;
            e.lifter_fast_drop = (stem_upper == "LEVELUP");
            if (stem_upper == "LEVEL6") {
                // Race 9 (Odd Race) spring/piston platform: starts flush at top (rp.y = -1322.93),
                // descends only when player lands on it, holds 3.0s at bottom, then returns to top.
                e.primary_asset = "Levels/Level6-Lifter.MESHWORLD";
                e.lifter_player_triggered = true;
                e.param_home = kLevel6LifterTravel;
                e.sub_state = 0;  // 0=IDLE_TOP, 1=DESCENDING, 2=HOLD_BOTTOM, 3=ASCENDING
                e.state_ticks = 0;
            } else if (stem_upper == "LEVELIMPOSSIBLE") {
                e.primary_asset = "Levels/Level6-Lifter.MESHWORLD";
                e.home_pos.y -= kLevel6LifterTravel;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.param_home = kLevel6LifterTravel;
            } else {
                e.primary_asset = "Levels/LevelUp-Lifter.MESHWORLD";
                // CreateUpLevelObjects (0x4117B0) / Rotator_ctor_sound (0x436920): parse travel suffix (default 150).
                const std::string suffix = match_name.substr(6);
                char* end = nullptr;
                const long parsed = suffix.empty() ? 0L : std::strtol(suffix.c_str(), &end, 10);
                e.param_home = (parsed > 1L && parsed < 2000L)
                                   ? static_cast<float>(parsed)
                                   : kLifterDefaultTravel;
            }
            e.radius = 75.0f;
        } else if (starts_with(match_name, "SPEEDCYLINDER")) {
            e.kind = DynamicEntityKind::SpeedCylinder;
            e.primary_asset = "Levels/LevelUp-SpeedCylinder.MESHWORLD";
            // Convert DirectX LH yaw to OpenGL RH so SPEEDCYLINDER01 (rotY=+90) launches along -X matching T:ARROW01.
            e.base_rot_rad.y = -rp.rotation.y * hb::math::kDegToRad;
            e.radius = 75.0f;
            e.sub_state = 0;
            e.state_ticks = 0;
            e.cooldown_ticks = 0;
        } else if (starts_with(match_name, "TIMEBUTTON")) {
            e.kind = DynamicEntityKind::TimeButton;
            e.primary_asset = "Levels/LevelUp-Button.MESHWORLD";
            e.radius = 38.0f;
        } else if (starts_with(match_name, "FAN")) {
            e.kind = DynamicEntityKind::Fan;
            e.primary_asset = "Meshes/FanBody.MESH";
            e.secondary_asset = "Meshes/Fanblades.MESH";
            e.radius = 70.0f;
            e.flag_slow = contains(upper_name, "SLOW");
            e.flag_super = contains(upper_name, "SUPER");
            e.flag_up = contains(upper_name, "UP");
        } else if (starts_with(match_name, "SAWBLADE")) {
            e.kind = DynamicEntityKind::Sawblade;
            e.primary_asset = "Meshes/Sawblade.MESH";
            e.radius = kSawbladeDiscRadius;
            e.bridge_pair_id = static_cast<uint8_t>(parse_trailing_digit(match_name, "SAWBLADE", 1));
            e.aux_dir = {0.0f, 0.0f, -1.0f};
            e.aux_start = e.home_pos;
            e.base_rot_rad = {0.0f, 0.0f, 0.0f};
            e.param_chase = kSawbladeDefaultPatrolDist;
            e.param_home = kSawbladeDefaultPatrolDist;
            e.sub_state = 0;
            e.state_ticks = 0;
            e.path_t = 0.0f;
            e.initial_path_t = 0.0f;
            e.path_dir = 1.0f;
            e.flag_up = false;
        } else if (starts_with(match_name, "SAW") || starts_with(match_name, "HANDSAW")) {
            e.kind = DynamicEntityKind::Handsaw;
            e.primary_asset = "Levels/Level8-Saw.MESHWORLD";
            e.radius = 40.0f;
            const bool is_saw2 = starts_with(match_name, "SAW2");
            e.path_points = find_spline_points(world, is_saw2 ? "SMALLSAWPATH" : "SAWPATH");
            e.initial_phase = is_saw2 ? 0.14f : 0.0f;
            e.phase = e.initial_phase;
            e.prev_phase = e.initial_phase;
            e.param_speed = is_saw2 ? kHandsawSmallPathSpeed : kHandsawPathSpeed;
            const float stroke =
                kHandsawStrokeCenterOffsetY + std::sin(e.phase * kHandsawStrokeFreq) * kHandsawStrokeAmp;
            if (e.path_points.size() >= 2) {
                e.flag_up = (e.path_points.size() >= 3 &&
                             (e.path_points.front() - e.path_points.back()).length() < 30.0f);
                size_t closest_idx = 0;
                float best_d2 = 1e30f;
                for (size_t pi = 0; pi < e.path_points.size(); ++pi) {
                    const float dx = e.path_points[pi].x - rp.position.x;
                    const float dz = e.path_points[pi].z - rp.position.z;
                    const float d2 = dx * dx + dz * dz;
                    if (d2 < best_d2) {
                        best_d2 = d2;
                        closest_idx = pi;
                    }
                }
                const float total_len = compute_handsaw_spline_length(e.path_points, e.flag_up);
                float accum = 0.0f;
                for (size_t pi = 0; pi < closest_idx; ++pi) {
                    accum += (e.path_points[pi + 1] - e.path_points[pi]).length();
                }
                e.initial_path_t = (total_len > 1e-4f) ? (accum / total_len) : 0.0f;
                e.path_t = e.initial_path_t;
                e.path_dir = 1.0f;
                e.param_home = rp.position.y - e.path_points[closest_idx].y;
                e.base_rot_rad = {0.0f, 0.0f, 0.0f};
                hb::math::Vec3 sp{};
                hb::math::Vec3 tan{};
                float out_len = 0.0f;
                sample_smooth_spline(e.path_points, e.flag_up, e.path_t, sp, tan, out_len);
                const float yaw = std::atan2(-tan.x, -tan.z);
                e.initial_anim_angle = yaw;
                e.anim_angle = yaw;
                e.prev_anim_angle = yaw;
                e.position = {sp.x, sp.y + e.param_home + stroke, sp.z};
                e.prev_position = e.position;
            } else {
                e.initial_path_t = 0.0f;
                e.initial_anim_angle = 0.0f;
                e.anim_angle = 0.0f;
                e.prev_anim_angle = 0.0f;
                const hb::math::Vec3 blade_axis = base_rotation_quat(e.base_rot_rad).rotate({0.0f, 1.0f, 0.0f});
                e.position = e.home_pos + blade_axis * stroke;
                e.prev_position = e.position;
            }
        } else if (starts_with(match_name, "BONK")) {
            e.kind = DynamicEntityKind::Bonk;
            e.primary_asset = "Levels/Level5-Bonk.MESHWORLD";
            // Bonk_ctor (0x00438850) ignores 3dsMax RefPoint pitch/roll; keep hammer upright.
            const bool tilted_ref =
                (std::abs(rp.rotation.x) > 1.0f || std::abs(rp.rotation.z) > 1.0f);
            e.base_rot_rad.x = 0.0f;
            e.base_rot_rad.z = 0.0f;
            // Align local -Z mallet head forward from DX LH ref yaw (Level5 rotY=-135 -> -45 deg).
            e.base_rot_rad.y = tilted_ref ? 0.0f : (hb::math::kPi - e.base_rot_rad.y);
            e.bonk_trigger_on_call_hammer = (stem_upper == "LEVEL10");
            e.radius = 66.0f;
            e.flag_up = false;
            e.anim_angle = -0.05f;
            e.prev_anim_angle = -0.05f;
        } else if (starts_with(match_name, "BELL")) {
            e.kind = DynamicEntityKind::Bell;
            e.primary_asset = "Meshes/Bell.MESH";
            e.radius = 36.0f;
        } else if (starts_with(match_name, "JUDGE")) {
            e.kind = DynamicEntityKind::Judge;
            e.primary_asset = "Meshes/HammyJudge.MESH";
            e.radius = 35.0f;
        } else if (starts_with(match_name, "GLASSBONUS") || starts_with(match_name, "SMASHER")) {
            e.kind = DynamicEntityKind::GlassBonus;
            e.primary_asset = "Meshes/GlassBonus.MESH";
            e.secondary_asset = "Meshes/GlassBonus-Smashed.MESH";
            e.radius = 45.0f;
        } else if (starts_with(match_name, "SECRETUNLOCK")) {
            e.kind = DynamicEntityKind::SecretUnlock;
            e.primary_asset = "Levels/Secret-Unlock.MESHWORLD";
            e.radius = 36.0f;
        } else if (starts_with(match_name, "SECRET")) {
            e.kind = DynamicEntityKind::Secret;
            e.primary_asset = "Levels/Secret.MESHWORLD";
            e.radius = 36.0f;
        } else if (starts_with(match_name, "SPINNY")) {
            e.kind = DynamicEntityKind::Spinny;
            e.primary_asset = "Levels/Level8-Spinny.MESHWORLD";
            e.radius = 90.0f;
        } else if (starts_with(match_name, "BLOCKDAWG")) {
            e.kind = DynamicEntityKind::BlockDawg;
            const bool is_two = starts_with(match_name, "BLOCKDAWG2");
            e.primary_asset = is_two ? "Levels/Level8-BlockDawg2.MESHWORLD"
                                     : "Levels/Level8-BlockDawg1.MESHWORLD";
            e.path_points = find_spline_points(world, is_two ? "DAWGPATH2" : "DAWGPATH1");
            e.radius = 52.0f;
            e.initial_path_t = 0.0f;
            e.path_t = 0.0f;
            e.path_dir = 1.0f;
            e.state_ticks = 0;
            if (e.path_points.size() >= 2) {
                size_t closest_idx = 0;
                float best_d2 = 1e30f;
                for (size_t pi = 0; pi < e.path_points.size(); ++pi) {
                    const float d2 = (e.path_points[pi] - e.home_pos).length_sq();
                    if (d2 < best_d2) {
                        best_d2 = d2;
                        closest_idx = pi;
                    }
                }
                const float total_len = compute_handsaw_spline_length(e.path_points, false);
                float accum = 0.0f;
                for (size_t pi = 0; pi < closest_idx; ++pi) {
                    accum += (e.path_points[pi + 1] - e.path_points[pi]).length();
                }
                e.initial_path_t = (total_len > 1e-4f) ? (accum / total_len) : 0.0f;
                e.path_t = e.initial_path_t;
                hb::math::Vec3 sp{};
                hb::math::Vec3 tan{};
                float out_len = 0.0f;
                sample_smooth_spline(e.path_points, false, e.path_t, sp, tan, out_len);
                e.home_pos = sp;
                e.position = sp;
                e.prev_position = sp;
            }
        } else if (starts_with(match_name, "WOBBLY")) {
            e.kind = DynamicEntityKind::Wobbly;
            const int idx = std::clamp(parse_trailing_digit(match_name, "WOBBLY", 1), 1, 8);
            e.primary_asset = "Levels/Level7-Wobbly" + std::to_string(idx) + ".MESHWORLD";
            e.radius = 90.0f;
            // Level7 RefPoint rotations on WOBBLY3/4/5 are initial rest poses that offset elevated
            // decks sideways off their pillars; keep base_rot_rad zero so decks sit flush on supports.
            e.base_rot_rad = {0.0f, 0.0f, 0.0f};
            switch (idx) {
                case 1:  // 600x600 warning '!' square near start: 2-axis capped for smooth lip transitions
                    e.wobbly_min_tilt_x = -0.14f;
                    e.wobbly_max_tilt_x = 0.14f;
                    e.wobbly_min_tilt_z = -0.14f;
                    e.wobbly_max_tilt_z = 0.14f;
                    break;
                case 2:  // Long Z-aligned platforms (#1 & #2): single-axis X only (diag SW-NE), exact -8.0 deg flush at green-post seam
                    e.wobbly_min_tilt_x = -8.0f * hb::math::kDegToRad;
                    e.wobbly_max_tilt_x =  8.0f * hb::math::kDegToRad;
                    e.wobbly_min_tilt_z = 0.0f;
                    e.wobbly_max_tilt_z = 0.0f;
                    break;
                case 3:  // Stepped L-shaped X-aligned platform after FLAG04/05: single-axis Z only,
                         // exact -25.0 deg flush at g[25] sloped track lip (FLAG07/08) and ~0 deg flush at g[56] entry
                    e.wobbly_min_tilt_x = 0.0f;
                    e.wobbly_max_tilt_x = 0.0f;
                    e.wobbly_min_tilt_z = -25.0f * hb::math::kDegToRad;
                    e.wobbly_max_tilt_z = 0.02f;
                    e.wobbly_torque_gain = kWobbly3TorqueGain;
                    break;
                case 4:  // First block left of GO! arrow: single-axis X only (diag NE-SW)
                    e.wobbly_min_tilt_x = -0.262f;
                    e.wobbly_max_tilt_x = 0.02f;
                    e.wobbly_min_tilt_z = 0.0f;
                    e.wobbly_max_tilt_z = 0.0f;
                    break;
                case 5:  // Second block after GO! arrow: single-axis X only (diag NE-SW)
                    e.wobbly_min_tilt_x = -0.262f;
                    e.wobbly_max_tilt_x = 0.16f;
                    e.wobbly_min_tilt_z = 0.0f;
                    e.wobbly_max_tilt_z = 0.0f;
                    break;
                case 6:  // Lower warning '!' stepped platform: 2-axis with exact (-10, -10) deg flush V-corner seam into CP (B)
                    e.wobbly_min_tilt_x = -10.0f * hb::math::kDegToRad;
                    e.wobbly_max_tilt_x = 0.10f;
                    e.wobbly_min_tilt_z = -10.0f * hb::math::kDegToRad;
                    e.wobbly_max_tilt_z = 0.10f;
                    break;
                case 7:  // Curved bridge after CP (B): single-axis X only (diag SW-NE / kiri-bawah <-> kanan-atas), Z locked to 0
                    e.wobbly_min_tilt_x = -7.0f * hb::math::kDegToRad;
                    e.wobbly_max_tilt_x =  7.0f * hb::math::kDegToRad;
                    e.wobbly_min_tilt_z = 0.0f;
                    e.wobbly_max_tilt_z = 0.0f;
                    break;
                default:
                    e.wobbly_min_tilt_x = -kWobblyMaxTiltRad;
                    e.wobbly_max_tilt_x = kWobblyMaxTiltRad;
                    e.wobbly_min_tilt_z = -kWobblyMaxTiltRad;
                    e.wobbly_max_tilt_z = kWobblyMaxTiltRad;
                    break;
            }
        } else if (starts_with(match_name, "WAVY")) {
            e.kind = DynamicEntityKind::Wavy;
            e.primary_asset = "Levels/Level7-Wavy1.MESHWORLD";
            e.radius = 90.0f;
            e.phase = 0.0f;
            e.prev_phase = 0.0f;
            e.initial_phase = 0.0f;
        } else if (starts_with(match_name, "DFLOOR")) {
            e.kind = DynamicEntityKind::DFloor;
            const int idx = std::clamp(parse_trailing_digit(match_name, "DFLOOR", 1), 1, 4);
            e.primary_asset = "Levels/LevelDark-DFloor" + std::to_string(idx) + ".MESHWORLD";
            e.radius = 90.0f;
            e.state_ticks = 0;
            // DFLOOR4 is exclusively the permanent yellow neon border outline around CP (A);
            // static g[129] provides the solid floor collision underneath.
            e.is_border_only = (idx == 4);
        } else if (starts_with(match_name, "NEONPLATFORM")) {
            e.kind = DynamicEntityKind::NeonPlatform;
            e.primary_asset = "Levels/LevelDark-NeonPlatform.MESHWORLD";
            e.radius = 90.0f;
            e.param_home = 0.0f;  // 0 = resolve exact lower floor Y via raycast on first step
            e.aux_pos = {e.home_pos.x, e.home_pos.y - kNeonPlatformDefaultDrop, e.home_pos.z};
            e.flag_up = false;    // true while actively carrying the player ball downward
        } else if (starts_with(match_name, "FALLOUT")) {
            e.kind = DynamicEntityKind::Fallout;
            e.primary_asset = "Levels/Level8-Fallout.MESHWORLD";
            e.radius = 90.0f;
            e.sub_state = 0;       // 0=INTACT, 1=COUNTDOWN (4.0s), 2=OPENED (permanent)
            e.state_ticks = 0;
            e.drop_vel_y = 0.0f;
            e.flag_up = false;     // true once opened until drop SFX is emitted
        } else if (starts_with(match_name, "TRODE")) {
            e.kind = DynamicEntityKind::Trode;
            e.primary_asset = "Levels/LevelDark-Trode.MESHWORLD";
            e.radius = 45.0f;
        } else if (starts_with(match_name, "POPCYLINDER")) {
            e.kind = DynamicEntityKind::PopCylinder;
            e.primary_asset = "Levels/Level9-PopCylinder1.MESHWORLD";
            e.radius = kPopCylinderMeshRadius;
            e.aux_start = e.home_pos;
            const auto floor_opt =
                find_static_floor_y_in_meshworld(world, rp.position.x, rp.position.y, rp.position.z);
            const float floor_y = floor_opt.has_value() ? *floor_opt : (rp.position.y + 4.8f);
            e.pop_floor_resolved = floor_opt.has_value();
            e.pop_retracted_y = floor_y - kPopCylinderMeshHeight + kPopCylinderFlushBias;
            e.pop_extended_y = e.pop_retracted_y + kPopCylinderStrokeHeight;
            e.home_pos.y = e.pop_retracted_y;
            e.position.y = e.pop_retracted_y;
            e.prev_position.y = e.pop_retracted_y;
            e.pop_start_y = e.pop_retracted_y;
            e.pop_target_y = e.pop_retracted_y;
            e.pop_anim_ticks = kPopCylinderTransitionTicks;
            e.pop_selected = false;
        } else if (starts_with(match_name, "PILLAR")) {
            e.kind = DynamicEntityKind::SkyPillar;
            e.primary_asset = "Meshes/SkyPillar.MESH";
            e.radius = 35.0f;
        } else if (starts_with(match_name, "BIGGEAR")) {
            e.kind = DynamicEntityKind::BigGear;
            e.primary_asset = "Levels/LevelImpossible-BigGear.MESHWORLD";
            // CreateMechanicalObjects (0x417FE0): obj+0x10F4 = 0.5f is the spin rate (deg/tick), NOT mesh scale.
            // Prefab is 64 units wide: BIGGEAR-TOUCH triplets are spaced 64 apart and tile the yellow-arrow gap.
            e.scale = 1.0f;
            e.radius = 293.0f;
            e.param_speed = kBigGearAngularSpeed;
            // Match Gear_Update (0x0043E600) decrement; preserves BIGGEAR-TOUCH world spin after Ry(-rot.y).
            e.direction_sign = -1.0f;
        } else if (starts_with(match_name, "GEAR")) {
            e.kind = DynamicEntityKind::Gear;
            e.primary_asset = "Levels/LevelImpossible-Gear.MESHWORLD";
            e.radius = 146.5f;
            e.param_speed = kGearAngularSpeed;
            // Match Gear_Update (0x0043E600): decrement angle so flanking left gears spin CW
            // and right gears spin CCW from the Race 15 top-down LH camera view.
            e.direction_sign = -1.0f;
        } else if (starts_with(match_name, "ROTATOR")) {
            e.kind = DynamicEntityKind::Rotator;
            e.primary_asset = "Levels/LevelImpossible-Rotator.MESHWORLD";
            e.direction_sign = ((entity_idx & 1) == 0) ? 1.0f : -1.0f;
            e.radius = 95.0f;
        } else if (starts_with(match_name, "PENDULUM")) {
            e.kind = DynamicEntityKind::Pendulum;
            e.primary_asset = "Levels/LevelImpossible-Pendulum.MESHWORLD";
            e.radius = 65.0f;
        } else if (starts_with(match_name, "LOOPER")) {
            e.kind = DynamicEntityKind::Looper;
            e.primary_asset = "Levels/LevelImpossible-Looper.MESHWORLD";
            e.direction_sign = -1.0f;  // counter-clockwise from 135-deg race camera (+X into screen)
            e.radius = 138.0f;
        } else {
            matched = false;
        }

        if (matched) {
            const std::string asset_low = to_lower(e.primary_asset);
            const bool is_mw = (asset_low.size() >= 10 &&
                                asset_low.compare(asset_low.size() - 10, 10, ".meshworld") == 0);
            e.is_walkable_collider = is_mw && is_walkable_meshworld_kind(e.kind) && !e.is_border_only;
            e.prev_scale = e.scale;
            e.visual_recoil_ticks = 0;
            e.prev_visual_scale_mult = 1.0f;
            e.visual_scale_mult = 1.0f;
            e.world_rot = compute_entity_world_rot(e, e.anim_angle, e.anim_angle_secondary);
            e.prev_world_rot = e.world_rot;
            initial_entities_.push_back(std::move(e));
            if (companion_entity.has_value()) {
                DynamicEntity& ce = *companion_entity;
                const std::string ce_asset_low = to_lower(ce.primary_asset);
                const bool ce_is_mw =
                    (ce_asset_low.size() >= 10 &&
                     ce_asset_low.compare(ce_asset_low.size() - 10, 10, ".meshworld") == 0);
                ce.is_walkable_collider = ce_is_mw && is_walkable_meshworld_kind(ce.kind);
                ce.prev_scale = ce.scale;
                ce.visual_recoil_ticks = 0;
                ce.prev_visual_scale_mult = 1.0f;
                ce.visual_scale_mult = 1.0f;
                ce.world_rot = compute_entity_world_rot(ce, ce.anim_angle, ce.anim_angle_secondary);
                ce.prev_world_rot = ce.world_rot;
                initial_entities_.push_back(std::move(ce));
            }
            ++entity_idx;
        }
    }

    // Spawn Up Race vacuum tubes from VAC-IN<suffix> / VAC-OUT<suffix> / VAC-VEC<suffix> markers
    // (Scene_SetupLevelUp 0x00411540 / CollisionFace_Update 0x0043D160).
    auto trim_upper = [](std::string_view s) -> std::string {
        size_t a = 0;
        size_t b = s.size();
        while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) {
            ++a;
        }
        while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {
            --b;
        }
        return to_upper(s.substr(a, b - a));
    };
    auto find_ref_by_upper = [&](const std::string& needle) -> std::optional<hb::math::Vec3> {
        for (const auto& rp : world.ref_points) {
            if (trim_upper(rp.name) == needle) {
                return hb::math::Vec3(rp.position);
            }
        }
        return std::nullopt;
    };
    for (const auto& rp : world.ref_points) {
        const std::string up_name = trim_upper(rp.name);
        if (!starts_with(up_name, "VAC-IN")) {
            continue;
        }
        const std::string suffix = up_name.substr(6);
        const auto out_opt = find_ref_by_upper("VAC-OUT" + suffix);
        if (!out_opt.has_value()) {
            continue;
        }
        const hb::math::Vec3 vac_in(rp.position);
        const hb::math::Vec3 vac_out = *out_opt;
        const auto vec_opt = find_ref_by_upper("VAC-VEC" + suffix);
        const hb::math::Vec3 vac_dir = vec_opt.has_value()
            ? (*vec_opt - vac_out).normalized({0.0f, 0.0f, 1.0f})
            : hb::math::Vec3{0.0f, 0.0f, 1.0f};
        if (!is_finite_vec(vac_in) || !is_finite_vec(vac_out) || !is_finite_vec(vac_dir)) {
            continue;
        }
        DynamicEntity e;
        e.kind = DynamicEntityKind::VacuumTube;
        e.name = rp.name;
        e.home_pos = vac_in;
        e.position = vac_in;
        e.prev_position = vac_in;
        e.aux_pos = vac_out;
        e.aux_dir = vac_dir;
        e.aux_start = vac_in;
        e.radius = 36.0f;
        e.is_walkable_collider = false;
        initial_entities_.push_back(std::move(e));
    }

    // Align Race 8 circular sawblades (SAWBLADE1 at CP C, SAWBLADE2 at CP D) along their
    // SAW1-BREAK / SAW2-BREAK cut axes and BRIDGE1 / BRIDGE2 seams.
    for (auto& e : initial_entities_) {
        if (e.kind != DynamicEntityKind::Sawblade) {
            continue;
        }
        const uint8_t pid = e.bridge_pair_id;
        const auto break_opt = find_ref_by_upper(
            pid == 2 ? "SAW2-BREAK" : "SAW1-BREAK");
        if (break_opt.has_value()) {
            hb::math::Vec3 cut_xz{break_opt->x - e.home_pos.x, 0.0f, break_opt->z - e.home_pos.z};
            if (cut_xz.length_sq() > 1e-4f) {
                cut_xz = cut_xz.normalized();
                // Snap nearly cardinal cut axes exactly so the disc runs dead-center along the bridge seam.
                if (std::abs(cut_xz.x) > 0.985f) {
                    cut_xz = {cut_xz.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f};
                } else if (std::abs(cut_xz.z) > 0.985f) {
                    cut_xz = {0.0f, 0.0f, cut_xz.z >= 0.0f ? 1.0f : -1.0f};
                }
                e.aux_dir = cut_xz;
                e.base_rot_rad = {0.0f, std::atan2(e.aux_dir.x, -e.aux_dir.z), 0.0f};
                e.param_chase = (pid == 2) ? 325.0f : 330.0f;
                e.param_home = (pid == 2) ? 880.0f : 890.0f;
                e.aux_pos = e.home_pos + e.aux_dir * e.param_home;
                e.aux_start = e.home_pos;
                e.position = e.home_pos;
                e.prev_position = e.home_pos;
                e.world_rot = compute_entity_world_rot(e, e.anim_angle, e.anim_angle_secondary);
                e.prev_world_rot = e.world_rot;
            }
        }
    }

    // Attach optional HAMMERSAFESMACK target and HAMMERAREA1..4 corridor bounds to Bonk hammers (Level5/Level10).
    const auto smack_opt = find_ref_by_upper("HAMMERSAFESMACK");
    const auto ha1 = find_ref_by_upper("HAMMERAREA1");
    const auto ha2 = find_ref_by_upper("HAMMERAREA2");
    const auto ha3 = find_ref_by_upper("HAMMERAREA3");
    const auto ha4 = find_ref_by_upper("HAMMERAREA4");
    bool has_hammer_chase_geom = false;
    for (const auto& g : world.geoms) {
        if (starts_with(trim_upper(g.name), "E:HAMMERCHASE")) {
            has_hammer_chase_geom = true;
            break;
        }
    }
    for (auto& e : initial_entities_) {
        if (e.kind == DynamicEntityKind::Bonk) {
            if (smack_opt.has_value()) {
                e.aux_pos = *smack_opt;
                e.aux_start = e.home_pos;
                if (stem_upper == "LEVEL10" || std::abs(e.base_rot_rad.y) < 1e-4f) {
                    const float dx = smack_opt->x - e.home_pos.x;
                    const float dz = smack_opt->z - e.home_pos.z;
                    if (dx * dx + dz * dz > 1e-4f) {
                        e.base_rot_rad.y = std::atan2(-dx, -dz);
                    }
                }
            }
            if (ha1.has_value() && ha2.has_value() && ha3.has_value() && ha4.has_value()) {
                e.path_points = {*ha1, *ha2, *ha3, *ha4};
            }
            e.bonk_move_start = e.home_pos;
            e.bonk_move_target = e.home_pos;
            e.world_rot = compute_entity_world_rot(e, e.anim_angle, 0.0f);
            e.prev_world_rot = e.world_rot;
            if (has_hammer_chase_geom) {
                e.bonk_requires_trigger = true;
                e.bonk_revealed = false;
                e.bonk_needs_retarget = false;
            } else {
                e.bonk_requires_trigger = false;
                e.bonk_revealed = true;
                e.bonk_needs_retarget = true;
            }
        }
    }

    // Race 7 (LevelDark): register the two visual-only vanishing bordered checkerboard track segments.
    if (stem_upper == "LEVELDARK") {
        // Segment 1: curved track toward vertical loop/ring — blinks immediately for 500 ms, then hides floor only.
        initial_vanishing_segments_.push_back(VanishingFloorSegment{
            1,
            {3800.0f, -3545.0f, -3710.0f},
            {3970.0f, -3450.0f, -3595.0f},
            kSeg1DelayTicks,
            kSeg1BlinkTicks,
            VanishSegmentState::Visible,
            0,
            false,
        });
        // Segment 2: CP (A) curved/angled track — waits 500 ms, blinks 500 ms, then hides floor only (DFLOOR4 border stays visible).
        initial_vanishing_segments_.push_back(VanishingFloorSegment{
            2,
            {3420.0f, -4070.0f, -4230.0f},
            {3515.0f, -3940.0f, -3990.0f},
            kSeg2DelayTicks,
            kSeg2BlinkTicks,
            VanishSegmentState::Visible,
            0,
            false,
        });
        vanishing_segments_ = initial_vanishing_segments_;
    }

    // Aim Race 9 (Level6) pipe-launched chrome balls from LAUNCH01..03 toward CHROMESHADOW arena center.
    const auto chrome_shadow_opt = find_ref_by_upper("CHROMESHADOW");
    for (auto& e : initial_entities_) {
        if (e.kind == DynamicEntityKind::PipeBall) {
            if (chrome_shadow_opt.has_value()) {
                e.aux_pos = *chrome_shadow_opt;
                const hb::math::Vec3 d{
                    chrome_shadow_opt->x - e.home_pos.x,
                    0.0f,
                    chrome_shadow_opt->z - e.home_pos.z,
                };
                e.aux_dir = (d.length_sq() > 1e-4f)
                    ? d.normalized({1.0f, 0.0f, 0.0f})
                    : hb::math::Vec3{1.0f, 0.0f, 0.0f};
            } else {
                e.aux_dir = {1.0f, 0.0f, 0.0f};
                e.aux_pos = e.home_pos + e.aux_dir * 200.0f;
            }
            e.ai_steer_dir = e.aux_dir;
        }
    }

    entities_ = initial_entities_;
    reset_pokey_scheduler();
    reset_bridge_scheduler();
}

void DynamicWorld::step_kinematic_only(DynamicEntity& e) {
    if (e.kind == DynamicEntityKind::BadBall ||
        e.kind == DynamicEntityKind::FollowBall ||
        e.kind == DynamicEntityKind::PipeBall) {
        e.prev_position = e.position;
        e.prev_scale = e.scale;
        e.prev_world_rot = e.roll_quat;
        e.world_rot = e.roll_quat;
        e.prev_ai_alpha = e.ai_alpha;
        return;
    }
    e.prev_position = e.position;
    e.prev_scale = e.scale;
    advance_visual_recoil(e);
    e.prev_anim_angle = e.anim_angle;
    e.prev_anim_angle_secondary = e.anim_angle_secondary;
    e.prev_world_rot = e.world_rot;
    if (e.cooldown_ticks > 0) {
        --e.cooldown_ticks;
    }
    if (e.action_ticks > 0) {
        --e.action_ticks;
    }
    e.prev_phase = e.phase;
    e.phase += kDt;

    switch (e.kind) {
        case DynamicEntityKind::Fan: {
            const float spin = e.flag_slow ? 0.12f : (e.flag_super ? 0.36f : 0.24f);
            e.anim_angle += spin;
            break;
        }
        case DynamicEntityKind::SpeedCylinder: {
            float spin = 0.24f;
            if (e.sub_state == 1) {
                const float charge = std::clamp(
                    static_cast<float>(e.state_ticks) / static_cast<float>(kSpeedCylinderChargeTicks),
                    0.0f, 1.0f);
                spin = 0.24f + 0.96f * charge;
            }
            e.anim_angle += spin;
            break;
        }
        case DynamicEntityKind::Secret:
        case DynamicEntityKind::SecretUnlock:
            e.anim_angle += 0.045f;
            e.position.y = e.home_pos.y + std::sin(e.phase * 3.0f) * 8.0f;
            break;
        case DynamicEntityKind::GlassBonus:
            if (!e.consumed) {
                e.anim_angle += 0.03f;
                e.position.y = e.home_pos.y + std::sin(e.phase * 2.5f) * 5.0f;
            }
            break;
        case DynamicEntityKind::TarBubble:
            e.scale = 0.14f + 0.14f * (0.5f + 0.5f * std::sin(e.phase * 3.2f));
            break;
        case DynamicEntityKind::Lifter: {
            const float travel = (e.param_home > 1.0f) ? e.param_home : kLifterDefaultTravel;
            if (e.lifter_player_triggered) {
                // Race 9 player-triggered piston platform:
                // 0=IDLE_TOP -> 1=DESCENDING (0.90s) -> 2=HOLD_BOTTOM (3.00s) -> 3=ASCENDING (1.00s) -> 0=IDLE_TOP.
                switch (e.sub_state) {
                    case 0:
                        e.position.y = e.home_pos.y;
                        break;
                    case 1: {
                        ++e.state_ticks;
                        const float s = std::clamp(
                            static_cast<float>(e.state_ticks) / static_cast<float>(kLevel6LifterDescendTicks),
                            0.0f, 1.0f);
                        const float u = smootherstep(s);
                        e.position.y = e.home_pos.y - travel * u;
                        if (e.state_ticks >= kLevel6LifterDescendTicks) {
                            e.position.y = e.home_pos.y - travel;
                            e.sub_state = 2;
                            e.state_ticks = 0;
                        }
                        break;
                    }
                    case 2:
                        e.position.y = e.home_pos.y - travel;
                        ++e.state_ticks;
                        if (e.state_ticks >= kLevel6LifterBottomHoldTicks) {
                            e.sub_state = 3;
                            e.state_ticks = 0;
                        }
                        break;
                    case 3: {
                        ++e.state_ticks;
                        const float s = std::clamp(
                            static_cast<float>(e.state_ticks) / static_cast<float>(kLevel6LifterAscendTicks),
                            0.0f, 1.0f);
                        const float u = smootherstep(s);
                        e.position.y = (e.home_pos.y - travel) + travel * u;
                        if (e.state_ticks >= kLevel6LifterAscendTicks) {
                            e.position.y = e.home_pos.y;
                            e.sub_state = 0;
                            e.state_ticks = 0;
                            e.cooldown_ticks = 20;  // brief 0.20s window to roll off before re-triggering
                        }
                        break;
                    }
                    default:
                        e.position.y = e.home_pos.y;
                        e.sub_state = 0;
                        e.state_ticks = 0;
                        break;
                }
                break;
            }
            // Oscillating elevator cycle [home_pos.y, home_pos.y + travel]:
            // [0.0..1.5s) dwell flush at bottom -> [1.5..3.5s) smooth rise ->
            // [3.5..5.0s) dwell flush at top -> [5.0..5.0+drop_dur) lower (50 ms on Race 6, 2.0 s default).
            const float drop_dur = e.lifter_fast_drop ? kLevelUpLifterDropDurSec : kLifterDefaultDropDurSec;
            constexpr float t_rise_start = kLifterBottomHoldSec;
            constexpr float t_rise_end = kLifterBottomHoldSec + kLifterRiseDurSec;
            constexpr float t_top_end = t_rise_end + kLifterTopHoldSec;
            const float cycle_sec = t_top_end + drop_dur;
            const float t_mod = std::fmod(std::max(0.0f, e.phase), cycle_sec);
            float u = 0.0f;
            if (t_mod < t_rise_start) {
                u = 0.0f;
            } else if (t_mod < t_rise_end) {
                const float s = (t_mod - t_rise_start) / kLifterRiseDurSec;
                u = smootherstep(s);
            } else if (t_mod < t_top_end) {
                u = 1.0f;
            } else {
                const float s = std::clamp((t_mod - t_top_end) / drop_dur, 0.0f, 1.0f);
                u = e.lifter_fast_drop ? (1.0f - s) : (1.0f - smootherstep(s));
                if (u < 1e-3f) {
                    u = 0.0f;
                }
            }
            e.position.y = e.home_pos.y + travel * u;
            break;
        }
        case DynamicEntityKind::WaterWheel:
            e.anim_angle -= 0.010f * e.direction_sign;  // ~57 deg/s around X (DizzyBoard_Update)
            break;
        case DynamicEntityKind::Swirl:
            e.anim_angle += 0.016f * e.direction_sign;
            break;
        case DynamicEntityKind::Spinny:
            e.anim_angle += kToobSpinnyAngularSpeed * e.direction_sign;
            break;
        case DynamicEntityKind::Looper:
            e.anim_angle += kImpossibleLooperAngularSpeed * e.direction_sign;
            break;
        case DynamicEntityKind::Gluebie:
            e.position.y = e.home_pos.y + std::sin(e.phase * 2.2f) * 6.0f;
            e.anim_angle += 0.015f;
            break;
        case DynamicEntityKind::Chomper:
            e.anim_angle = std::sin(e.phase * 3.6f) * 0.45f;
            break;
        case DynamicEntityKind::Mace:
            e.anim_angle = eval_mace_angle(e.phase);
            break;
        case DynamicEntityKind::Windmill:
            e.anim_angle += e.param_speed * e.direction_sign;
            break;
        case DynamicEntityKind::Sawblade: {
            if (e.sub_state == 0) {
                e.anim_angle += kSawbladeIdleSpinSpeed * e.direction_sign;
                if (e.state_ticks > 0) {
                    --e.state_ticks;
                } else {
                    e.path_t += kSawbladePatrolRate * e.path_dir;
                    if (e.path_t >= 1.0f) {
                        e.path_t = 1.0f;
                        e.path_dir = -1.0f;
                        e.state_ticks = kSawbladeEndDwellTicks;
                    } else if (e.path_t <= 0.0f) {
                        e.path_t = 0.0f;
                        e.path_dir = 1.0f;
                        e.state_ticks = kSawbladeEndDwellTicks;
                    }
                }
                const float u = smootherstep(e.path_t);
                e.position = e.home_pos + e.aux_dir * (e.param_chase * u);
            } else if (e.sub_state == 1) {
                // High-speed continuous bridge-slice surge from aux_start -> home_pos + aux_dir * param_home (zero snap).
                e.anim_angle += kSawbladeChargeSpinSpeed * e.direction_sign;
                e.path_t = std::min(1.0f, e.path_t + kSawbladeChargeRate);
                const float u = smootherstep(e.path_t);
                const hb::math::Vec3 target_end = e.home_pos + e.aux_dir * e.param_home;
                e.position = hb::math::Vec3::lerp(e.aux_start, target_end, u);
                if (e.path_t >= 1.0f) {
                    e.position = target_end;
                    e.sub_state = 2;
                    e.path_t = 1.0f;
                    e.path_dir = -1.0f;
                    e.state_ticks = kSawbladeEndDwellTicks;
                }
            } else {
                // Post-slice full-corridor continuous sweep across platform and surviving bridge half.
                e.anim_angle += kSawbladeIdleSpinSpeed * e.direction_sign;
                if (e.state_ticks > 0) {
                    --e.state_ticks;
                } else {
                    e.path_t += (kSawbladePatrolRate * 0.65f) * e.path_dir;
                    if (e.path_t >= 1.0f) {
                        e.path_t = 1.0f;
                        e.path_dir = -1.0f;
                        e.state_ticks = kSawbladeEndDwellTicks;
                    } else if (e.path_t <= 0.0f) {
                        e.path_t = 0.0f;
                        e.path_dir = 1.0f;
                        e.state_ticks = kSawbladeEndDwellTicks;
                    }
                }
                const float u = smootherstep(e.path_t);
                e.position = e.home_pos + e.aux_dir * (e.param_home * u);
            }
            break;
        }
        case DynamicEntityKind::Handsaw: {
            const float stroke =
                kHandsawStrokeCenterOffsetY + std::sin(e.phase * kHandsawStrokeFreq) * kHandsawStrokeAmp;
            if (e.path_points.size() >= 2) {
                const float total_len = compute_handsaw_spline_length(e.path_points, e.flag_up);
                if (total_len > 1e-4f) {
                    float speed_mult = 1.0f;
                    if (!e.flag_up) {
                        const float edge_dist = std::min(e.path_t, 1.0f - e.path_t);
                        if (edge_dist < 0.12f) {
                            speed_mult = 0.25f + 0.75f * smoothstep(edge_dist / 0.12f);
                        }
                    }
                    const float step_t = (e.param_speed * speed_mult) / total_len;
                    if (e.flag_up) {
                        e.path_t = std::fmod(e.path_t + step_t, 1.0f);
                        if (e.path_t < 0.0f) {
                            e.path_t += 1.0f;
                        }
                    } else {
                        e.path_t += step_t * e.path_dir;
                        if (e.path_t >= 1.0f) {
                            e.path_t = 1.0f - (e.path_t - 1.0f);
                            e.path_dir = -1.0f;
                        } else if (e.path_t <= 0.0f) {
                            e.path_t = -e.path_t;
                            e.path_dir = 1.0f;
                        }
                        e.path_t = std::clamp(e.path_t, 0.0f, 1.0f);
                    }
                }
                hb::math::Vec3 sp{};
                hb::math::Vec3 tan{};
                float out_len = 0.0f;
                sample_smooth_spline(e.path_points, e.flag_up, e.path_t, sp, tan, out_len);
                e.position = {sp.x, sp.y + e.param_home + stroke, sp.z};
                const float raw_yaw = std::atan2(-tan.x, -tan.z);
                e.anim_angle = e.prev_anim_angle + wrap_angle_delta(raw_yaw - e.prev_anim_angle) * 0.30f;
            } else {
                const hb::math::Vec3 blade_axis = base_rotation_quat(e.base_rot_rad).rotate({0.0f, 1.0f, 0.0f});
                e.position = e.home_pos + blade_axis * stroke;
            }
            break;
        }
        case DynamicEntityKind::Bonk:
            // Stay hidden/frozen at home_pos until ambush doorway trigger reveals the hammer.
            if (e.bonk_requires_trigger && !e.bonk_revealed) {
                e.position = e.home_pos;
                e.sub_state = 0;
                e.state_ticks = 0;
                e.anim_angle = -0.05f;
                break;
            }
            // 4-phase mallet slam cycle (139 ticks = 1.39s):
            //   0 (Raise, 55 ticks): ONLY phase where hammer XZ moves toward target.
            //   1 (Peak hold, 25 ticks): XZ locked.
            //   2 (Slam, 14 ticks): XZ locked.
            //   3 (Impact hold, 45 ticks): XZ locked; schedules fresh target sample on 3->0.
            ++e.state_ticks;
            if (e.sub_state == 0) {
                const float u = std::clamp(
                    static_cast<float>(e.state_ticks) / static_cast<float>(kBonkRaiseTicks), 0.0f, 1.0f);
                const float s = smootherstep(u);
                e.anim_angle = -0.05f + 0.90f * s;
                e.position.x = e.bonk_move_start.x + (e.bonk_move_target.x - e.bonk_move_start.x) * s;
                e.position.z = e.bonk_move_start.z + (e.bonk_move_target.z - e.bonk_move_start.z) * s;
                e.position.y = e.home_pos.y;
                if (e.state_ticks >= kBonkRaiseTicks) {
                    e.position.x = e.bonk_move_target.x;
                    e.position.z = e.bonk_move_target.z;
                    e.sub_state = 1;
                    e.state_ticks = 0;
                }
            } else if (e.sub_state == 1) {
                const float u = std::clamp(
                    static_cast<float>(e.state_ticks) / static_cast<float>(kBonkPeakHoldTicks), 0.0f, 1.0f);
                e.anim_angle = 0.85f + 0.035f * std::sin(hb::math::kPi * u);
                if (e.state_ticks >= kBonkPeakHoldTicks) {
                    e.sub_state = 2;
                    e.state_ticks = 0;
                }
            } else if (e.sub_state == 2) {
                const float u = std::clamp(
                    static_cast<float>(e.state_ticks) / static_cast<float>(kBonkSlamTicks), 0.0f, 1.0f);
                e.anim_angle = 0.85f - 0.90f * (u * u * (0.35f + 0.65f * u));
                if (e.state_ticks >= kBonkSlamTicks) {
                    e.sub_state = 3;
                    e.state_ticks = 0;
                }
            } else {
                if (e.state_ticks <= 18) {
                    const float b = std::clamp(static_cast<float>(e.state_ticks) / 18.0f, 0.0f, 1.0f);
                    e.anim_angle = -0.05f + 0.08f * std::sin(hb::math::kPi * b) * std::exp(-3.5f * b);
                } else {
                    e.anim_angle = -0.05f;
                }
                if (e.state_ticks >= kBonkImpactHoldTicks) {
                    e.sub_state = 0;
                    e.state_ticks = 0;
                    e.bonk_needs_retarget = true;
                }
            }
            break;
        case DynamicEntityKind::Bell:
            if (e.action_ticks > 0) {
                const float decay = static_cast<float>(e.action_ticks) / 60.0f;
                e.anim_angle = std::sin(e.phase * 14.0f) * 0.55f * decay;
            } else {
                e.anim_angle *= 0.92f;
            }
            break;
        case DynamicEntityKind::MouseTrap:
            if (e.sub_state == 0) {
                e.anim_angle = 0.0f;
                e.state_ticks = 0;
            } else if (e.sub_state == 1) {
                ++e.state_ticks;
                const float u = std::clamp(
                    static_cast<float>(e.state_ticks) / static_cast<float>(kMouseTrapSnapTicks),
                    0.0f, 1.0f);
                e.anim_angle = hb::math::kPi * (u * u);
                if (e.state_ticks >= kMouseTrapSnapTicks) {
                    e.sub_state = 2;
                    e.state_ticks = 0;
                    e.anim_angle = hb::math::kPi;
                }
            } else if (e.sub_state == 2) {
                ++e.state_ticks;
                if (e.state_ticks <= 22) {
                    const float b = std::clamp(static_cast<float>(e.state_ticks) / 22.0f, 0.0f, 1.0f);
                    e.anim_angle =
                        hb::math::kPi - 0.14f * std::sin(hb::math::kPi * 2.0f * b) * std::exp(-3.5f * b);
                } else {
                    e.anim_angle = hb::math::kPi;
                }
                if (e.state_ticks >= kMouseTrapHoldTicks) {
                    e.sub_state = 3;
                    e.state_ticks = 0;
                }
            } else {
                ++e.state_ticks;
                const float u = std::clamp(
                    static_cast<float>(e.state_ticks) / static_cast<float>(kMouseTrapRearmTicks),
                    0.0f, 1.0f);
                const float s = smootherstep(u);
                e.anim_angle = hb::math::kPi * (1.0f - s);
                if (e.state_ticks >= kMouseTrapRearmTicks) {
                    e.sub_state = 0;
                    e.state_ticks = 0;
                    e.anim_angle = 0.0f;
                }
            }
            break;
        case DynamicEntityKind::Catapult:
            if (e.sub_state == 2 || e.action_ticks > 0) {
                const float t = static_cast<float>(e.action_ticks) / 35.0f;
                e.anim_angle = std::sin(t * hb::math::kPi) * 0.85f;
            } else if (e.sub_state == 1) {
                const float charge = std::clamp(static_cast<float>(e.state_ticks) / 100.0f, 0.0f, 1.0f);
                e.anim_angle = -0.10f * charge;
            } else {
                e.anim_angle *= 0.85f;
            }
            break;
        case DynamicEntityKind::PopCylinder: {
            if (e.pop_anim_ticks < kPopCylinderTransitionTicks) {
                ++e.pop_anim_ticks;
                const float u = static_cast<float>(e.pop_anim_ticks) /
                                static_cast<float>(kPopCylinderTransitionTicks);
                const float s = smootherstep(u);
                e.position.y = e.pop_start_y + (e.pop_target_y - e.pop_start_y) * s;
                if (e.pop_anim_ticks >= kPopCylinderTransitionTicks) {
                    e.position.y = e.pop_target_y;
                }
            } else {
                e.position.y = e.pop_target_y;
            }
            break;
        }
        case DynamicEntityKind::Gear:
            e.anim_angle += kGearAngularSpeed * e.direction_sign;
            break;
        case DynamicEntityKind::BigGear:
            e.anim_angle += kBigGearAngularSpeed * e.direction_sign;
            break;
        case DynamicEntityKind::Rotator:
            e.anim_angle += kImpossibleRotatorAngularSpeed * e.direction_sign;
            break;
        case DynamicEntityKind::Pendulum: {
            const float s = std::sin(e.phase * 1.9f);
            e.anim_angle = 0.90f * (s + 0.10f * s * (1.0f - s * s));
            break;
        }
        case DynamicEntityKind::Tipper: {
            const float s = std::sin(e.phase * 1.4f);
            e.anim_angle = 0.35f * (s + 0.08f * s * (1.0f - s * s));
            break;
        }
        case DynamicEntityKind::Bridge:
            if (e.is_spinner_bridge) {
                // Race 8 split-drop bridge halves (BRIDGE1* & BRIDGE2*):
                //   0 = intact idle, 1 = 1.0s delay countdown (still flush & solid),
                //   2 = randomly chosen dropping half, 3 = surviving solid half.
                if (e.sub_state == 2) {
                    ++e.state_ticks;
                    e.drop_vel_y += kSplitBridgeDropGravity;
                    e.position.y = std::max(
                        e.home_pos.y - kSplitBridgeMaxDropDepth,
                        e.position.y - e.drop_vel_y);
                    e.anim_angle = std::min(1.15f, e.anim_angle + 0.024f);
                    e.anim_angle_secondary = e.direction_sign * std::min(0.32f, e.anim_angle * 0.28f);
                } else {
                    e.position = e.home_pos;
                    e.drop_vel_y = 0.0f;
                    e.anim_angle = 0.0f;
                    e.anim_angle_secondary = 0.0f;
                }
            } else if (e.is_break_bridge) {
                // Race 14 (Level10 / Master): CP (A) one-shot break bridge (500 ms collapse, stays broken).
                if (e.sub_state == 0) {
                    e.position = e.home_pos;
                    e.anim_angle = 0.0f;
                    e.anim_angle_secondary = 0.0f;
                    e.state_ticks = 0;
                } else if (e.sub_state == 1) {
                    ++e.state_ticks;
                    const float u = std::clamp(
                        static_cast<float>(e.state_ticks) / static_cast<float>(kBreakBridgeDurTicks),
                        0.0f, 1.0f);
                    e.position.x = e.home_pos.x + e.direction_sign * 32.0f * u;
                    e.position.y = e.home_pos.y - kBreakBridgeDropDepth * (u * u);
                    e.position.z = e.home_pos.z;
                    e.anim_angle = -1.15f * (u * u);
                    e.anim_angle_secondary = -e.direction_sign * 0.65f * u;
                    if (e.state_ticks >= kBreakBridgeDurTicks) {
                        e.sub_state = 2;
                    }
                } else {
                    e.position.x = e.home_pos.x + e.direction_sign * 32.0f;
                    e.position.y = e.home_pos.y - kBreakBridgeDropDepth;
                    e.position.z = e.home_pos.z;
                    e.anim_angle = -1.15f;
                    e.anim_angle_secondary = -e.direction_sign * 0.65f;
                }
            } else if (e.is_one_shot_drawbridge) {
                if (e.sub_state == 0) {
                    e.anim_angle = e.hinge_open_sign * kDrawbridgeClosedRad;
                } else if (e.sub_state == 1) {
                    ++e.state_ticks;
                    const float u = std::clamp(
                        static_cast<float>(e.state_ticks) / static_cast<float>(kDrawbridgeOpenTicks),
                        0.0f, 1.0f);
                    const float s = u * u * (3.0f - 2.0f * u);
                    e.anim_angle = e.hinge_open_sign * kDrawbridgeClosedRad * (1.0f - s);
                    if (e.state_ticks >= kDrawbridgeOpenTicks) {
                        e.sub_state = 2;
                        e.anim_angle = 0.0f;
                    }
                } else {
                    e.anim_angle = 0.0f;
                }
            } else {
                // Automatic upward-opening cycle: closed hold (2.0s) -> open UP (+Y, 0.8s) ->
                // open hold (1.8s) -> fast close (0.25s = 250ms).
                const float t_mod = std::fmod(std::max(0.0f, e.phase), kHingedBridgeCycleSec);
                constexpr float t_open_start = kHingedBridgeClosedHoldSec;                    // 2.00s
                constexpr float t_open_end = t_open_start + kHingedBridgeOpenDurSec;          // 2.80s
                constexpr float t_close_start = t_open_end + kHingedBridgeOpenHoldSec;        // 4.60s
                float open_t = 0.0f;
                if (t_mod < t_open_start) {
                    open_t = 0.0f;
                } else if (t_mod < t_open_end) {
                    const float u = std::clamp((t_mod - t_open_start) / kHingedBridgeOpenDurSec, 0.0f, 1.0f);
                    open_t = u * u * (3.0f - 2.0f * u);
                } else if (t_mod < t_close_start) {
                    open_t = 1.0f;
                } else {
                    const float u = std::clamp((t_mod - t_close_start) / kHingedBridgeCloseDurSec, 0.0f, 1.0f);
                    const float s = u * u * (3.0f - 2.0f * u);
                    open_t = 1.0f - s;
                }
                e.anim_angle = e.hinge_open_sign * kHingedBridgeMaxOpenRad * open_t;
            }
            break;
        case DynamicEntityKind::Trapdoor: {
            if (e.trapdoor_pop_spawner) {
                // Sky Race (Level9) E:TRAPPOP hatch (BounceBall_Update @ 0x440840):
                // 0=closed flat -> 1=snap open (deg *= 1.5 up to 120 deg) -> 2=close (deg *= 0.95) -> 3=done flat.
                if (e.sub_state == 1) {
                    float deg = std::abs(e.anim_angle) / hb::math::kDegToRad;
                    deg = (deg < 1.0f) ? 1.0f : (deg * kSkyTrapdoorPopGrowth);
                    if (deg >= kSkyTrapdoorPopMaxDeg) {
                        deg = kSkyTrapdoorPopMaxDeg;
                        e.sub_state = 2;
                        e.flag_up = true;  // signal FollowBall launch in post-physics
                    }
                    e.anim_angle = e.hinge_open_sign * deg * hb::math::kDegToRad;
                } else if (e.sub_state == 2) {
                    float deg = (std::abs(e.anim_angle) / hb::math::kDegToRad) * kSkyTrapdoorCloseDecay;
                    if (deg < 1.0f) {
                        deg = 0.0f;
                        e.sub_state = 3;
                    }
                    e.anim_angle = e.hinge_open_sign * deg * hb::math::kDegToRad;
                } else {
                    e.anim_angle = 0.0f;
                }
                break;
            }
            // Downward 90-degree floor trapdoor cycle (distinct from upward '!' Bridge):
            // [0.0..1.8s) closed flat -> [1.8..2.25s) open to 90 deg downward ->
            // [2.25..4.55s) hold fully open at 90 deg -> [4.55..5.4s) close back to flat.
            const float t_mod = std::fmod(std::max(0.0f, e.phase), kTrapdoorCycleSec);
            float open_t = 0.0f;
            if (t_mod < 1.8f) {
                open_t = 0.0f;
            } else if (t_mod < 2.25f) {
                const float u = (t_mod - 1.8f) / 0.45f;
                open_t = u * u * (3.0f - 2.0f * u);
            } else if (t_mod < 4.55f) {
                open_t = 1.0f;
            } else {
                const float u = (t_mod - 4.55f) / 0.85f;
                const float s = u * u * (3.0f - 2.0f * u);
                open_t = 1.0f - s;
            }
            e.anim_angle = e.hinge_open_sign * kTrapdoorMaxOpenRad * open_t;
            break;
        }
        case DynamicEntityKind::Wobbly: {
            // Reactive physics-driven tilt: damped restoring spring with per-subtype single-axis locks & caps.
            const bool allow_x = (e.wobbly_max_tilt_x > e.wobbly_min_tilt_x + 1e-6f);
            const bool allow_z = (e.wobbly_max_tilt_z > e.wobbly_min_tilt_z + 1e-6f);
            if (allow_x) {
                const float span_x = e.wobbly_max_tilt_x - e.wobbly_min_tilt_x;
                const float margin_x = 0.10f * span_x;
                e.ang_vel_primary += -kWobblySpringK * e.anim_angle;
                float damp_x = kWobblyAngDamp;
                if ((e.anim_angle > e.wobbly_max_tilt_x - margin_x && e.ang_vel_primary > 0.0f) ||
                    (e.anim_angle < e.wobbly_min_tilt_x + margin_x && e.ang_vel_primary < 0.0f)) {
                    damp_x *= 0.92f;
                }
                e.ang_vel_primary *= damp_x;
                e.anim_angle += e.ang_vel_primary;
                if (e.anim_angle > e.wobbly_max_tilt_x) {
                    e.anim_angle = e.wobbly_max_tilt_x;
                    if (e.ang_vel_primary > 0.0f) e.ang_vel_primary = 0.0f;
                } else if (e.anim_angle < e.wobbly_min_tilt_x) {
                    e.anim_angle = e.wobbly_min_tilt_x;
                    if (e.ang_vel_primary < 0.0f) e.ang_vel_primary = 0.0f;
                }
                if (std::abs(e.anim_angle) < 1e-5f && std::abs(e.ang_vel_primary) < 1e-5f) {
                    e.anim_angle = 0.0f;
                    e.ang_vel_primary = 0.0f;
                }
            } else {
                e.anim_angle = 0.0f;
                e.ang_vel_primary = 0.0f;
            }
            if (allow_z) {
                const float span_z = e.wobbly_max_tilt_z - e.wobbly_min_tilt_z;
                const float margin_z = 0.10f * span_z;
                e.ang_vel_secondary += -kWobblySpringK * e.anim_angle_secondary;
                float damp_z = kWobblyAngDamp;
                if ((e.anim_angle_secondary > e.wobbly_max_tilt_z - margin_z && e.ang_vel_secondary > 0.0f) ||
                    (e.anim_angle_secondary < e.wobbly_min_tilt_z + margin_z && e.ang_vel_secondary < 0.0f)) {
                    damp_z *= 0.92f;
                }
                e.ang_vel_secondary *= damp_z;
                e.anim_angle_secondary += e.ang_vel_secondary;
                if (e.anim_angle_secondary > e.wobbly_max_tilt_z) {
                    e.anim_angle_secondary = e.wobbly_max_tilt_z;
                    if (e.ang_vel_secondary > 0.0f) e.ang_vel_secondary = 0.0f;
                } else if (e.anim_angle_secondary < e.wobbly_min_tilt_z) {
                    e.anim_angle_secondary = e.wobbly_min_tilt_z;
                    if (e.ang_vel_secondary < 0.0f) e.ang_vel_secondary = 0.0f;
                }
                if (std::abs(e.anim_angle_secondary) < 1e-5f && std::abs(e.ang_vel_secondary) < 1e-5f) {
                    e.anim_angle_secondary = 0.0f;
                    e.ang_vel_secondary = 0.0f;
                }
            } else {
                e.anim_angle_secondary = 0.0f;
                e.ang_vel_secondary = 0.0f;
            }
            break;
        }
        case DynamicEntityKind::Wavy:
            // Cloth wave deformation keeps ends pinned (no rigid-body bobbing or tilting).
            e.position = e.home_pos;
            e.anim_angle = 0.0f;
            break;
        case DynamicEntityKind::BlockDawg:
            if (e.path_points.size() >= 2) {
                if (e.state_ticks > 0) {
                    --e.state_ticks;
                } else {
                    e.path_t += kDt * 0.38f * e.path_dir;
                    if (e.path_t >= 1.0f) {
                        e.path_t = 1.0f;
                        e.path_dir = -1.0f;
                        e.state_ticks = kBlockDawgEndDwellTicks;
                    } else if (e.path_t <= 0.0f) {
                        e.path_t = 0.0f;
                        e.path_dir = 1.0f;
                        e.state_ticks = kBlockDawgEndDwellTicks;
                    }
                }
                const float eased_t = smootherstep(e.path_t);
                hb::math::Vec3 sp{};
                hb::math::Vec3 tan{};
                float out_len = 0.0f;
                sample_smooth_spline(e.path_points, false, eased_t, sp, tan, out_len);
                e.position = sp;
            } else {
                const float s = std::sin(e.phase * 1.5f);
                e.position.x = e.home_pos.x + 75.0f * (s + 0.10f * s * (1.0f - s * s));
            }
            break;
        case DynamicEntityKind::Trode:
            e.anim_angle += 0.06f;
            break;
        case DynamicEntityKind::Judge:
            e.position.y = e.home_pos.y + std::sin(e.phase * 2.8f) * 4.0f;
            break;
        case DynamicEntityKind::NeonPlatform: {
            // Drop-ride elevator inside LevelDark yellow ring tubes with smooth ease-in/cruise/ease-out.
            const float bottom_y = e.aux_pos.y;
            if (e.sub_state == 1) {
                const float dist_start = std::max(0.0f, e.home_pos.y - e.position.y);
                const float dist_end = std::max(0.0f, e.position.y - bottom_y);
                const float ease_start = (dist_start < 35.0f)
                    ? (0.35f + 0.65f * smoothstep(dist_start / 35.0f))
                    : 1.0f;
                const float ease_end = (dist_end < 45.0f)
                    ? (0.35f + 0.65f * smoothstep(dist_end / 45.0f))
                    : 1.0f;
                e.position.y -= 3.95f * std::min(ease_start, ease_end);
                if (e.position.y <= bottom_y) {
                    e.position.y = bottom_y;
                    e.sub_state = 2;
                    e.state_ticks = 45;
                }
            } else if (e.sub_state == 2) {
                // Hold flush at bottom until player rolls off (countdown managed in step_interactions_post_physics).
                e.position.y = bottom_y;
            } else if (e.sub_state == 3) {
                const float dist_start = std::max(0.0f, e.position.y - bottom_y);
                const float dist_end = std::max(0.0f, e.home_pos.y - e.position.y);
                const float ease_start = (dist_start < 35.0f)
                    ? (0.35f + 0.65f * smoothstep(dist_start / 35.0f))
                    : 1.0f;
                const float ease_end = (dist_end < 45.0f)
                    ? (0.35f + 0.65f * smoothstep(dist_end / 45.0f))
                    : 1.0f;
                e.position.y += 2.85f * std::min(ease_start, ease_end);
                if (e.position.y >= e.home_pos.y) {
                    e.position.y = e.home_pos.y;
                    e.sub_state = 0;
                    e.state_ticks = 0;
                }
            }
            break;
        }
        case DynamicEntityKind::Fallout:
            // Race 10 permanent circular floor cutout (FALLOUT1):
            // 0=INTACT -> 1=COUNTDOWN (400 ticks / 4.0s one-shot) -> 2=OPENED (drops permanently).
            if (e.sub_state == 1) {
                ++e.state_ticks;
                if (e.state_ticks >= kFalloutDelayTicks) {
                    e.sub_state = 2;
                    e.state_ticks = 0;
                    e.drop_vel_y = 0.0f;
                    e.flag_up = true;
                }
            } else if (e.sub_state >= 2) {
                const float min_y = e.home_pos.y - kFalloutMaxDropDepth;
                if (e.position.y > min_y) {
                    e.drop_vel_y += kFalloutDropGravity;
                    e.position.y = std::max(min_y, e.position.y - e.drop_vel_y);
                }
            }
            break;
        case DynamicEntityKind::BadBall:
        case DynamicEntityKind::FollowBall:
        case DynamicEntityKind::PipeBall:
        case DynamicEntityKind::TimeButton:
        case DynamicEntityKind::DFloor:
        case DynamicEntityKind::SkyPillar:
        case DynamicEntityKind::VacuumTube:
            break;
    }

    constexpr float kTwoPi = hb::math::kPi * 2.0f;
    if (e.anim_angle > hb::math::kPi * 200.0f || e.anim_angle < -hb::math::kPi * 200.0f) {
        const float shift = std::trunc(e.anim_angle / kTwoPi) * kTwoPi;
        e.anim_angle -= shift;
        e.prev_anim_angle -= shift;
    }
    e.velocity = e.position - e.prev_position;
    clamp_vec_finite(e.position, 50000.0f);
    clamp_vec_finite(e.velocity, 50.0f);
    e.world_rot = compute_entity_world_rot(e, e.anim_angle, e.anim_angle_secondary);
}

void DynamicWorld::step_idle() {
    for (size_t i = 0; i < entities_.size(); ++i) {
        auto& e = entities_[i];
        if (!e.active) {
            continue;
        }
        step_kinematic_only(e);
        if (e.kind == DynamicEntityKind::Wavy) {
            rebuild_wavy_collider(i);
        }
    }
}

void DynamicWorld::step_kinematics_pre_physics() {
    advance_pop_cylinder_wave();
    // Advance Race 8 split-drop bridge 1.0s countdowns & split 1-of-2 randomly per pair.
    for (uint8_t pid : {uint8_t{1}, uint8_t{2}}) {
        std::vector<size_t> pair_idx;
        bool counting = false;
        int32_t max_ticks = 0;
        for (size_t i = 0; i < entities_.size(); ++i) {
            auto& be = entities_[i];
            if (be.active && be.kind == DynamicEntityKind::Bridge &&
                be.is_spinner_bridge && be.bridge_pair_id == pid) {
                pair_idx.push_back(i);
                if (be.sub_state == 1) {
                    counting = true;
                    max_ticks = std::max(max_ticks, be.state_ticks);
                }
            }
        }
        if (counting && !pair_idx.empty()) {
            const int32_t next_ticks = max_ticks + 1;
            if (next_ticks >= kSplitBridgeDelayTicks) {
                const size_t drop_pick = static_cast<size_t>(next_bridge_rand()) % pair_idx.size();
                for (size_t k = 0; k < pair_idx.size(); ++k) {
                    auto& be = entities_[pair_idx[k]];
                    be.state_ticks = 0;
                    be.drop_vel_y = 0.0f;
                    be.sub_state = (k == drop_pick) ? 2 : 3;
                }
            } else {
                for (size_t idx : pair_idx) {
                    entities_[idx].state_ticks = next_ticks;
                }
            }
        }
    }
    for (size_t i = 0; i < entities_.size(); ++i) {
        auto& e = entities_[i];
        if (!e.active) {
            continue;
        }
        if (e.kind == DynamicEntityKind::BadBall ||
            e.kind == DynamicEntityKind::FollowBall ||
            e.kind == DynamicEntityKind::PipeBall) {
            e.prev_position = e.position;
            e.prev_scale = e.scale;
            advance_visual_recoil(e);
            e.prev_world_rot = e.roll_quat;
            e.prev_ai_alpha = e.ai_alpha;
            if (e.cooldown_ticks > 0) {
                --e.cooldown_ticks;
            }
            e.prev_phase = e.phase;
            e.phase += kDt;
            continue;
        }
        if (e.kind == DynamicEntityKind::DFloor && !e.is_border_only) {
            e.prev_phase = e.phase;
            e.state_ticks = (e.state_ticks + 1) % kDFloorCycleTicks;
            e.phase = static_cast<float>(e.state_ticks) * kDt;
            if (e.cooldown_ticks > 0) {
                --e.cooldown_ticks;
            }
            continue;
        }
        step_kinematic_only(e);
        if (e.kind == DynamicEntityKind::Wavy) {
            rebuild_wavy_collider(i);
        }
    }
}

void DynamicWorld::collect_colliders(
    std::vector<hb::physics::DynamicColliderInstance>& out_colliders) const {
    if (prefab_colliders_.empty() && wavy_colliders_.empty()) {
        return;
    }
    for (size_t i = 0; i < entities_.size(); ++i) {
        const auto& e = entities_[i];
        if (!e.active || !e.is_walkable_collider) {
            continue;
        }
        if (e.consumed && e.kind == DynamicEntityKind::TimeButton) {
            continue;
        }
        if (e.kind == DynamicEntityKind::PopCylinder &&
            e.pop_floor_resolved && e.position.y <= e.pop_retracted_y + 0.5f) {
            continue;
        }
        if (e.kind == DynamicEntityKind::DFloor && !is_dfloor_solid(e)) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Bonk && e.bonk_requires_trigger && !e.bonk_revealed) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Bridge && e.is_spinner_bridge && e.sub_state == 2) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Bridge && e.is_break_bridge && e.sub_state >= 2) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Fallout && e.sub_state >= 2) {
            continue;
        }
        const hb::physics::CollisionWorld* cw_ptr = nullptr;
        if (e.kind == DynamicEntityKind::Wavy) {
            const auto wit = wavy_colliders_.find(i);
            if (wit != wavy_colliders_.end() && wit->second != nullptr) {
                cw_ptr = wit->second.get();
            }
        }
        if (cw_ptr == nullptr) {
            const auto it = prefab_colliders_.find(to_lower(e.primary_asset));
            if (it == prefab_colliders_.end() || it->second == nullptr) {
                continue;
            }
            cw_ptr = it->second.get();
        }
        const bool enable_carry =
            (e.kind != DynamicEntityKind::Wobbly &&
             e.kind != DynamicEntityKind::Wavy &&
             e.kind != DynamicEntityKind::Handsaw);
        out_colliders.push_back(hb::physics::DynamicColliderInstance{
            cw_ptr,
            e.prev_position,
            e.position,
            e.prev_world_rot,
            e.world_rot,
            e.scale,
            cw_ptr->bounding_radius() * e.scale,
            true,
            enable_carry,
        });
    }
}

void DynamicWorld::step_fixed(hb::physics::BallState& ball,
                              const hb::physics::CollisionWorld& world,
                              int32_t& out_bonus_ticks,
                              std::vector<GameEvent>* out_events) {
    step_kinematics_pre_physics();
    step_interactions_post_physics(ball, world, out_bonus_ticks, out_events);
}

void DynamicWorld::step_interactions_post_physics(hb::physics::BallState& ball,
                                                  const hb::physics::CollisionWorld& world,
                                                  int32_t& out_bonus_ticks,
                                                  std::vector<GameEvent>* out_events) {
    out_bonus_ticks = 0;
    const bool ball_interactable = !ball.needs_respawn && !ball.goal_reached;

    bool hit_hammer_chase_trigger = false;
    bool hit_call_hammer_trigger = false;
    bool hit_safeswitch_a_trigger = false;
    bool hit_activate_saw1 = false;
    bool hit_activate_saw2 = false;
    bool hit_alert_saw1 = false;
    bool hit_alert_saw2 = false;
    bool hit_trappop = false;
    if (ball_interactable && !ball.is_stunned) {
        const auto trig_hits = world.query_triggers(ball.position, ball.radius);
        for (const auto& ov : trig_hits) {
            if (ov.kind == hb::physics::TriggerKind::HammerChase) {
                hit_hammer_chase_trigger = true;
            } else if (ov.kind == hb::physics::TriggerKind::CallHammer) {
                hit_call_hammer_trigger = true;
            } else if (ov.kind == hb::physics::TriggerKind::SafeSwitch && ov.param_tag == "(A") {
                hit_safeswitch_a_trigger = true;
            } else if (ov.kind == hb::physics::TriggerKind::ActivateSaw1) {
                hit_activate_saw1 = true;
            } else if (ov.kind == hb::physics::TriggerKind::ActivateSaw2) {
                hit_activate_saw2 = true;
            } else if (ov.kind == hb::physics::TriggerKind::AlertSaw1) {
                hit_alert_saw1 = true;
            } else if (ov.kind == hb::physics::TriggerKind::AlertSaw2) {
                hit_alert_saw2 = true;
            } else if (ov.kind == hb::physics::TriggerKind::TrapPop) {
                hit_trappop = true;
            }
        }

        // Emit one-shot SawStartup alert cue when approaching Race 8 CP (C) / CP (D) sawblade zones.
        if (hit_alert_saw1 || hit_alert_saw2) {
            for (auto& se : entities_) {
                if (!se.active || se.kind != DynamicEntityKind::Sawblade || se.flag_up) {
                    continue;
                }
                if ((hit_alert_saw1 && se.bridge_pair_id == 1) ||
                    (hit_alert_saw2 && se.bridge_pair_id == 2)) {
                    se.flag_up = true;
                    push_event(out_events, GameEvent::Kind::BumperHit, "", 0, se.position, "SawStartup");
                }
            }
        }

        // Check entry triggers for Race 8 split-drop bridges (pair 1 = BRIDGE1*, pair 2 = BRIDGE2*).
        for (uint8_t pid : {uint8_t{1}, uint8_t{2}}) {
            std::vector<size_t> pair_idx;
            bool any_idle = false;
            hb::math::Vec3 mid{};
            hb::math::Vec3 rot{};
            for (size_t i = 0; i < entities_.size(); ++i) {
                const auto& be = entities_[i];
                if (be.active && be.kind == DynamicEntityKind::Bridge &&
                    be.is_spinner_bridge && be.bridge_pair_id == pid) {
                    pair_idx.push_back(i);
                    mid += be.home_pos;
                    rot = be.base_rot_rad;
                    if (be.sub_state == 0) {
                        any_idle = true;
                    }
                }
            }
            if (!any_idle || pair_idx.empty()) {
                continue;
            }
            mid = mid * (1.0f / static_cast<float>(pair_idx.size()));
            const hb::math::Quat base_q = base_rotation_quat(rot);
            const hb::math::Quat inv_base_q{base_q.w, -base_q.x, -base_q.y, -base_q.z};
            const hb::math::Vec3 local = inv_base_q.rotate(ball.position - mid);
            const bool local_entry =
                (local.z <= -8.0f && local.z >= -85.0f &&
                 std::abs(local.x) <= 105.0f &&
                 local.y >= -30.0f && local.y <= 110.0f);
            const bool hit_trig = (pid == 1) ? hit_activate_saw1 : hit_activate_saw2;
            if (hit_trig || local_entry) {
                for (size_t idx : pair_idx) {
                    entities_[idx].sub_state = 1;
                    entities_[idx].state_ticks = 0;
                }
                for (auto& se : entities_) {
                    if (se.active && se.kind == DynamicEntityKind::Sawblade &&
                        se.bridge_pair_id == pid && se.sub_state == 0) {
                        se.aux_start = se.position;
                        se.sub_state = 1;
                        se.path_t = 0.0f;
                        se.path_dir = 1.0f;
                        se.state_ticks = 0;
                        se.flag_up = true;
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, se.position, "sawspeedy");
                    }
                }
                push_event(out_events, GameEvent::Kind::BumperHit, "", 0, mid, "SawStartup");
            }
        }

        // Check CP (A) entry trigger for Race 14 one-shot break bridge (BBRIDGE1 & BBRIDGE2).
        std::vector<size_t> break_idx;
        for (size_t i = 0; i < entities_.size(); ++i) {
            const auto& be = entities_[i];
            if (be.active && be.kind == DynamicEntityKind::Bridge &&
                be.is_break_bridge && be.sub_state == 0) {
                break_idx.push_back(i);
            }
        }
        if (!break_idx.empty()) {
            const auto& ref = entities_[break_idx.front()];
            const hb::math::Vec3 ref_home = ref.home_pos;
            const hb::math::Quat base_q = base_rotation_quat(ref.base_rot_rad);
            const hb::math::Quat inv_base_q{base_q.w, -base_q.x, -base_q.y, -base_q.z};
            const hb::math::Vec3 local = inv_base_q.rotate(ball.position - ref_home);
            const bool in_cp_a_platform =
                (local.z <= -225.0f && local.z >= -760.0f &&
                 local.x >= -380.0f && local.x <= 820.0f &&
                 local.y >= -40.0f && local.y <= 150.0f);
            if (hit_call_hammer_trigger || hit_safeswitch_a_trigger || in_cp_a_platform) {
                for (size_t idx : break_idx) {
                    entities_[idx].sub_state = 1;
                    entities_[idx].state_ticks = 0;
                }
                push_event(out_events, GameEvent::Kind::BumperHit, "", 0, ref_home, "BreakBridge");
            }
        }
    }

    if (trode_sfx_cooldown_ticks_ > 0) {
        --trode_sfx_cooldown_ticks_;
    }

    // Advance already-triggered visual-only vanishing floor segments (Race 7) before checking new triggers.
    for (auto& seg : vanishing_segments_) {
        if (seg.state == VanishSegmentState::Delay) {
            ++seg.state_ticks;
            if (seg.state_ticks >= seg.delay_ticks) {
                seg.state = VanishSegmentState::Blinking;
                seg.state_ticks = 0;
                push_event(out_events, GameEvent::Kind::BumperHit, "", 0, ball.position, "NeonFlicker");
            }
        } else if (seg.state == VanishSegmentState::Blinking) {
            ++seg.state_ticks;
            if (seg.state_ticks >= seg.blink_ticks) {
                seg.state = VanishSegmentState::Hidden;
                seg.state_ticks = 0;
                push_event(out_events, GameEvent::Kind::BumperHit, "", 0, ball.position, "lightsoff");
            }
        }
    }
    if (ball_interactable && !ball.is_stunned) {
        for (auto& seg : vanishing_segments_) {
            if (seg.state != VanishSegmentState::Visible || seg.triggered) {
                continue;
            }
            const float r = ball.radius;
            if (ball.position.x >= seg.trigger_min.x - r && ball.position.x <= seg.trigger_max.x + r &&
                ball.position.y >= seg.trigger_min.y - r && ball.position.y <= seg.trigger_max.y + r &&
                ball.position.z >= seg.trigger_min.z - r && ball.position.z <= seg.trigger_max.z + r) {
                seg.triggered = true;
                seg.state_ticks = 0;
                if (seg.delay_ticks > 0) {
                    seg.state = VanishSegmentState::Delay;
                } else {
                    seg.state = VanishSegmentState::Blinking;
                    push_event(out_events, GameEvent::Kind::BumperHit, "", 0, ball.position, "NeonFlicker");
                }
            }
        }
    }

    // Yellow-dot checkerboard zone (TRODE): normalized max field across nearby discs (no stacking)
    // providing mild horizontal slow and light floating hover instead of harsh knockback.
    float trode_factor = 0.0f;
    float nearest_trode_y = 0.0f;
    for (const auto& te : entities_) {
        if (!te.active || te.kind != DynamicEntityKind::Trode) {
            continue;
        }
        const float r_xz = std::hypot(ball.position.x - te.position.x,
                                      ball.position.z - te.position.z);
        const float dy = ball.position.y - te.position.y;
        if (dy < -10.0f || dy > 110.0f || r_xz > kTrodeFieldRadius) {
            continue;
        }
        const float f = (r_xz <= kTrodeFullEffectRadius)
            ? 1.0f
            : (kTrodeFieldRadius - r_xz) / (kTrodeFieldRadius - kTrodeFullEffectRadius);
        if (f > trode_factor) {
            trode_factor = f;
            nearest_trode_y = te.position.y;
        }
    }
    if (ball_interactable && !ball.is_stunned && !ball.in_tube && trode_factor > 0.0f) {
        const float h_damp = 1.0f - (1.0f - kTrodeHorizontalDamping) * trode_factor;
        ball.velocity.x *= h_damp;
        ball.velocity.z *= h_damp;

        const float hover_clearance = (ball.position.y - ball.radius) - nearest_trode_y;
        const float height_err = kTrodeTargetHoverHeight - hover_clearance;
        const float lift_accel = std::clamp(
            kTrodeGravityCounter + height_err * kTrodeHoverSpringK - ball.velocity.y * kTrodeVerticalDamp,
            0.04f, 0.21f);
        ball.velocity.y += lift_accel * trode_factor;
        ball.velocity.y = std::clamp(ball.velocity.y, -1.8f, 1.35f);
        ball.gravity_state = std::min(ball.gravity_state, 2.0f);
        if (ball.velocity.y > 0.05f && hover_clearance > 0.5f) {
            ball.on_ground = false;
        }
        ball.fall_distance = 0.0f;
        hb::physics::BallPhysics::grant_dizzy_immunity(ball, 20);
        if (trode_sfx_cooldown_ticks_ == 0) {
            trode_sfx_cooldown_ticks_ = 90;
            if (out_events != nullptr) {
                out_events->push_back(GameEvent{
                    GameEvent::Kind::SpeedPad, "", 0, ball.position, 0.40f, "sizzle"});
            }
        }
    }

    if (pokey_wave_sfx_pending_) {
        pokey_wave_sfx_pending_ = false;
        hb::math::Vec3 sum{0.0f, 0.0f, 0.0f};
        size_t pop_cnt = 0;
        for (const auto& pe : entities_) {
            if (pe.active && pe.kind == DynamicEntityKind::PopCylinder) {
                sum += pe.position;
                ++pop_cnt;
            }
        }
        if (pop_cnt > 0) {
            const hb::math::Vec3 centroid = sum * (1.0f / static_cast<float>(pop_cnt));
            if ((ball.position - centroid).length() <= 1400.0f) {
                if (out_events != nullptr) {
                    out_events->push_back(GameEvent{
                        GameEvent::Kind::BumperHit, "", 0, centroid, 0.70f, "popup"});
                }
            }
        }
    }

    // Sky Race (Level9) E:TRAPPOP hatch pop & FollowBallSpot chaser launch sequence.
    {
        bool has_pop_trapdoor = false;
        bool launch_followballs_now = false;
        for (auto& te : entities_) {
            if (!te.active || te.kind != DynamicEntityKind::Trapdoor || !te.trapdoor_pop_spawner) {
                continue;
            }
            has_pop_trapdoor = true;
            if (hit_trappop && te.sub_state == 0) {
                te.sub_state = 1;
                te.state_ticks = 0;
                te.flag_up = false;
                push_event(out_events, GameEvent::Kind::BumperHit, "", 0, te.position, "Trapdoor");
            }
            if (te.flag_up) {
                te.flag_up = false;
                launch_followballs_now = true;
            }
        }
        if (hit_trappop && !has_pop_trapdoor) {
            launch_followballs_now = true;
        }
        if (launch_followballs_now) {
            for (auto& fe : entities_) {
                if (!fe.active || fe.kind != DynamicEntityKind::FollowBall || fe.sub_state != 0) {
                    continue;
                }
                fe.sub_state = 1;
                fe.state_ticks = 0;
                fe.cooldown_ticks = 0;
                fe.path_index = 0;
                fe.flag_up = false;
                fe.roll_quat = hb::math::Quat::identity();
                fe.prev_world_rot = fe.roll_quat;
                fe.world_rot = fe.roll_quat;
                fe.ground_normal = {0.0f, 1.0f, 0.0f};
                fe.ai_fall_vel_y = 0.0f;
                fe.ai_respawn_ticks = 0;
                fe.ai_alpha = 1.0f;
                fe.prev_ai_alpha = 1.0f;
                fe.position = {fe.home_pos.x, fe.home_pos.y + fe.radius, fe.home_pos.z};
                fe.prev_position = fe.position;
                fe.prev_scale = fe.scale;
                fe.visual_recoil_ticks = 0;
                fe.prev_visual_scale_mult = 1.0f;
                fe.visual_scale_mult = 1.0f;
                hb::math::Vec3 dir{0.0f, 0.0f, -1.0f};
                if (fe.path_points.size() >= 2) {
                    dir = fe.path_points[1] - fe.position;
                    dir.y = 0.0f;
                } else {
                    dir = ball.position - fe.position;
                    dir.y = 0.0f;
                }
                if (dir.length_sq() > 1e-4f) {
                    dir = dir.normalized({0.0f, 0.0f, -1.0f});
                } else {
                    dir = {0.0f, 0.0f, -1.0f};
                }
                fe.ai_steer_dir = dir;
                fe.velocity = {
                    dir.x * kFollowBallLaunchHorizSpeed,
                    kFollowBallLaunchUpSpeed,
                    dir.z * kFollowBallLaunchHorizSpeed,
                };
                push_event(out_events, GameEvent::Kind::BumperHit, "", 0, fe.position, "Popout");
            }
        }
    }

    for (size_t ent_idx = 0; ent_idx < entities_.size(); ++ent_idx) {
        auto& e = entities_[ent_idx];
        if (!e.active) {
            continue;
        }

        if (e.kind == DynamicEntityKind::PopCylinder && !e.pop_floor_resolved &&
            !world.solid_triangles().empty()) {
            const auto hit = world.raycast(
                {e.position.x, e.aux_start.y + 120.0f, e.position.z},
                {0.0f, -1.0f, 0.0f}, 240.0f);
            if (hit.has_value() && hit->normal.y > 0.5f) {
                const float mesh_top = e.has_local_bounds ? e.local_bounds_max.y : kPopCylinderMeshHeight;
                const float new_ret = hit->point.y - mesh_top + kPopCylinderFlushBias;
                const float new_ext = new_ret + kPopCylinderStrokeHeight;
                const float old_span = e.pop_extended_y - e.pop_retracted_y;
                const float t = (old_span > 1e-4f)
                                    ? std::clamp((e.position.y - e.pop_retracted_y) / old_span, 0.0f, 1.0f)
                                    : 0.0f;
                const float t_start = (old_span > 1e-4f)
                                          ? std::clamp((e.pop_start_y - e.pop_retracted_y) / old_span, 0.0f, 1.0f)
                                          : 0.0f;
                e.pop_retracted_y = new_ret;
                e.pop_extended_y = new_ext;
                e.home_pos.y = new_ret;
                e.pop_start_y = new_ret + (new_ext - new_ret) * t_start;
                e.pop_target_y = e.pop_selected ? new_ext : new_ret;
                e.position.y = new_ret + (new_ext - new_ret) * t;
                e.prev_position.y = e.position.y;
                e.pop_floor_resolved = true;
                if (ent_idx < initial_entities_.size() &&
                    initial_entities_[ent_idx].kind == DynamicEntityKind::PopCylinder) {
                    auto& ie = initial_entities_[ent_idx];
                    ie.pop_retracted_y = new_ret;
                    ie.pop_extended_y = new_ext;
                    ie.home_pos.y = new_ret;
                    ie.position.y = new_ret;
                    ie.prev_position.y = new_ret;
                    ie.pop_start_y = new_ret;
                    ie.pop_target_y = new_ret;
                    ie.pop_floor_resolved = true;
                }
            }
        }

        if (e.kind == DynamicEntityKind::BadBall) {
            const bool player_protected = ball.needs_respawn || ball.has_ai_respawn_protection();
            const bool ai_can_hit_player = ball_interactable && !player_protected;
            const float safe_standoff =
                std::max(kAiRespawnSafeStandoffMin, (e.radius + ball.radius) * kAiRespawnSafeStandoffMult);

            // State 2: hidden while waiting to respawn cleanly back at home_pos
            if (e.sub_state == 2) {
                if (e.ai_respawn_ticks > 0) {
                    --e.ai_respawn_ticks;
                }
                const float dist_home_player = std::hypot(
                    ball.position.x - e.home_pos.x, ball.position.z - e.home_pos.z);
                if (e.ai_respawn_ticks <= 0 &&
                    (player_protected || dist_home_player > e.radius + ball.radius + 20.0f)) {
                    e.position = e.home_pos;
                    e.prev_position = e.home_pos;
                    e.velocity = {};
                    e.ai_steer_dir = {};
                    e.ground_normal = {0.0f, 1.0f, 0.0f};
                    e.ai_fall_vel_y = 0.0f;
                    e.roll_quat = hb::math::Quat::identity();
                    e.prev_world_rot = e.roll_quat;
                    e.world_rot = e.roll_quat;
                    e.ai_alpha = 0.0f;
                    e.prev_ai_alpha = 0.0f;
                    e.sub_state = 0;
                    e.state_ticks = 0;
                    e.flag_up = true;
                }
                continue;
            }

            // State 1: falling into void under real gravity (never floats indefinitely)
            if (e.sub_state == 1) {
                e.ai_fall_vel_y -= kBadBallGravity;
                e.velocity.x *= 0.992f;
                e.velocity.z *= 0.992f;
                e.position.x += e.velocity.x;
                e.position.z += e.velocity.z;
                e.position.y += e.ai_fall_vel_y;
                e.flag_up = false;
                apply_ai_ball_roll_from_delta(e);
                ++e.state_ticks;
                if (e.position.y < e.home_pos.y - kBadBallFallDespawnDepth || e.state_ticks >= 220) {
                    e.sub_state = 2;
                    e.state_ticks = 0;
                    e.ai_respawn_ticks = kBadBallRespawnDelayTicks;
                    e.ai_alpha = 0.0f;
                    e.prev_ai_alpha = 0.0f;
                    e.velocity = {};
                }
                continue;
            }

            // State 0: active rolling AI with respawn disengagement, smooth steering & edge/rail safety
            if (e.ai_alpha < 1.0f) {
                e.ai_alpha = std::min(
                    1.0f, e.ai_alpha + 1.0f / static_cast<float>(kBadBallRespawnFadeTicks));
            }

            hb::math::Vec3 to_ball = ball.position - e.position;
            to_ball.y = 0.0f;
            hb::math::Vec3 to_home = e.home_pos - e.position;
            to_home.y = 0.0f;
            const float dist_ball = to_ball.length();
            const float dist_home = to_home.length();
            const hb::math::Vec3 to_home_dir =
                (dist_home > 1e-3f) ? (to_home * (1.0f / dist_home)) : hb::math::Vec3{};

            hb::math::Vec3 raw_desired_dir{0.0f, 0.0f, 0.0f};
            float accel_gain = 0.0f;
            if (player_protected) {
                if (dist_ball < safe_standoff) {
                    const hb::math::Vec3 away = (dist_ball > 1e-3f)
                        ? (-to_ball * (1.0f / dist_ball))
                        : ((dist_home > 1e-3f) ? to_home_dir : hb::math::Vec3{1.0f, 0.0f, 0.0f});
                    const float home_to_player = std::hypot(
                        ball.position.x - e.home_pos.x, ball.position.z - e.home_pos.z);
                    hb::math::Vec3 retreat = away;
                    if (home_to_player >= safe_standoff * 0.85f && dist_home > 6.0f) {
                        retreat = (away * 0.55f + to_home_dir * 0.45f).normalized(away);
                    }
                    if (dist_home > e.param_home * 0.92f && dist_home > 1e-3f) {
                        retreat = to_home_dir;
                    }
                    raw_desired_dir = retreat;
                    accel_gain = kBadBallRetreatAccel;
                } else if (dist_home > 6.0f) {
                    raw_desired_dir = to_home_dir;
                    accel_gain = kBadBallReturnAccel * std::clamp(dist_home / 45.0f, 0.20f, 1.0f);
                }
            } else if (ai_can_hit_player && dist_ball < e.param_chase && dist_home < e.param_home &&
                       dist_ball > 1e-3f && std::abs(ball.position.y - e.position.y) < 160.0f) {
                raw_desired_dir = to_ball * (1.0f / dist_ball);
                accel_gain = kBadBallChaseAccel;
            } else if (dist_home > 6.0f) {
                raw_desired_dir = to_home_dir;
                accel_gain = kBadBallReturnAccel * std::clamp(dist_home / 45.0f, 0.20f, 1.0f);
            }

            // Proactive cliff/edge lookahead so the 8-ball steers cleanly along decks instead of diving off
            if (!world.solid_triangles().empty()) {
                const float ref_floor_y = e.position.y - e.radius;
                const float hspd_cur = std::hypot(e.velocity.x, e.velocity.z);
                const float look_d = e.radius * 1.15f + hspd_cur * 5.5f;
                if (raw_desired_dir.length_sq() > 1e-4f &&
                    !has_safe_floor_at(world, e.position.x + raw_desired_dir.x * look_d,
                                       ref_floor_y, e.position.z + raw_desired_dir.z * look_d,
                                       e.radius)) {
                    constexpr float kAvoidAngles[4] = {
                        60.0f * hb::math::kDegToRad,
                        -60.0f * hb::math::kDegToRad,
                        95.0f * hb::math::kDegToRad,
                        -95.0f * hb::math::kDegToRad,
                    };
                    hb::math::Vec3 best_dir{};
                    float best_score = -2.0f;
                    const hb::math::Vec3 pref = (dist_home > 6.0f && raw_desired_dir.dot(to_home_dir) > 0.0f)
                        ? to_home_dir
                        : raw_desired_dir;
                    for (float ang : kAvoidAngles) {
                        const hb::math::Vec3 cand = rotate_xz(raw_desired_dir, ang);
                        if (has_safe_floor_at(world, e.position.x + cand.x * look_d,
                                              ref_floor_y, e.position.z + cand.z * look_d,
                                              e.radius)) {
                            const float sc = cand.dot(pref);
                            if (sc > best_score) {
                                best_score = sc;
                                best_dir = cand;
                            }
                        }
                    }
                    if (best_dir.length_sq() > 1e-4f) {
                        raw_desired_dir = best_dir;
                    } else if (dist_home > 6.0f &&
                               has_safe_floor_at(world, e.position.x + to_home_dir.x * look_d,
                                                 ref_floor_y, e.position.z + to_home_dir.z * look_d,
                                                 e.radius)) {
                        raw_desired_dir = to_home_dir;
                    } else {
                        raw_desired_dir = {};
                        accel_gain = 0.0f;
                    }
                }
                if (hspd_cur > 0.35f) {
                    const hb::math::Vec3 vel_dir{e.velocity.x / hspd_cur, 0.0f, e.velocity.z / hspd_cur};
                    if (!has_safe_floor_at(world, e.position.x + vel_dir.x * look_d,
                                           ref_floor_y, e.position.z + vel_dir.z * look_d,
                                           e.radius)) {
                        e.velocity.x *= 0.78f;
                        e.velocity.z *= 0.78f;
                    }
                }
            }

            // Smooth exponential turn-rate damping & billiard rolling inertia
            const float steer_alpha = 1.0f - std::exp(-kBadBallTurnDampRate * kDt);
            e.ai_steer_dir.x += (raw_desired_dir.x - e.ai_steer_dir.x) * steer_alpha;
            e.ai_steer_dir.z += (raw_desired_dir.z - e.ai_steer_dir.z) * steer_alpha;
            e.ai_steer_dir.y = 0.0f;
            if (accel_gain > 0.0f) {
                e.velocity.x += e.ai_steer_dir.x * accel_gain;
                e.velocity.z += e.ai_steer_dir.z * accel_gain;
            }
            e.velocity.x *= kBadBallRollingDrag;
            e.velocity.z *= kBadBallRollingDrag;
            e.velocity.y = 0.0f;
            const float hspd = std::hypot(e.velocity.x, e.velocity.z);
            if (hspd > kBadBallMaxSpeed && hspd > 1e-4f) {
                const float soft_spd = std::max(kBadBallMaxSpeed, hspd * 0.90f);
                const float sc = soft_spd / hspd;
                e.velocity.x *= sc;
                e.velocity.z *= sc;
            }
            clamp_vec_finite(e.velocity, 5.0f);

            if (!world.solid_triangles().empty()) {
                sweep_ai_ball_horizontal(world, e.position, e.velocity, e.radius, 0.45f);
                const hb::math::Vec3 ray_origin{e.position.x, e.position.y + e.radius * 0.6f, e.position.z};
                const float ray_len = e.radius * 2.5f + std::max(0.0f, -e.ai_fall_vel_y);
                const auto floor_hit = world.raycast(ray_origin, {0.0f, -1.0f, 0.0f}, ray_len, false);
                if (floor_hit.has_value() && floor_hit->normal.y > 0.35f) {
                    const float target_y = floor_hit->point.y + e.radius;
                    if (e.position.y <= target_y + 10.0f) {
                        e.position.y = target_y;
                        e.ai_fall_vel_y = 0.0f;
                        e.ground_normal = floor_hit->normal.normalized({0.0f, 1.0f, 0.0f});
                        e.flag_up = true;
                    } else {
                        e.ai_fall_vel_y -= kBadBallGravity;
                        e.position.y += e.ai_fall_vel_y;
                        e.flag_up = false;
                    }
                } else {
                    // Never float at home_pos.y over empty void: fall under real gravity & respawn cleanly
                    e.sub_state = 1;
                    e.state_ticks = 0;
                    e.flag_up = false;
                    e.ai_fall_vel_y -= kBadBallGravity;
                    e.position.y += e.ai_fall_vel_y;
                }
            } else {
                e.position += e.velocity;
                e.position.y = e.home_pos.y;
                e.flag_up = true;
            }

            // Stuck-outside-boundary failsafe: respawn cleanly if pinned outside patrol range
            const float post_dist_home = std::hypot(e.home_pos.x - e.position.x,
                                                    e.home_pos.z - e.position.z);
            if (e.sub_state == 0 && !world.solid_triangles().empty() &&
                post_dist_home > e.param_home * 1.15f &&
                (e.position - e.prev_position).length() < 0.25f) {
                ++e.state_ticks;
                if (e.state_ticks >= 180) {
                    e.sub_state = 2;
                    e.state_ticks = 0;
                    e.ai_respawn_ticks = 30;
                    e.ai_alpha = 0.0f;
                    e.prev_ai_alpha = 0.0f;
                    e.velocity = {};
                    continue;
                }
            } else if (e.sub_state == 0) {
                e.state_ticks = 0;
            }

            apply_ai_ball_roll_from_delta(e);

            if (ai_can_hit_player && e.sub_state == 0 && e.ai_alpha >= 0.85f) {
                const hb::math::Vec3 delta = ball.position - e.position;
                const float min_dist = ball.radius + e.radius;
                const float dist_sq = delta.length_sq();
                if (dist_sq < min_dist * min_dist) {
                    const float dist = std::sqrt(std::max(dist_sq, 1e-6f));
                    const hb::math::Vec3 n =
                        (dist > 1e-3f) ? (delta * (1.0f / dist)) : hb::math::Vec3{1.0f, 0.0f, 0.0f};
                    const float overlap = min_dist - dist;
                    ball.position += n * (overlap * 0.65f);
                    if (!world.solid_triangles().empty()) {
                        hb::math::Vec3 sep_vel{-n.x * (overlap * 0.35f), 0.0f, -n.z * (overlap * 0.35f)};
                        sweep_ai_ball_horizontal(world, e.position, sep_vel, e.radius, 0.0f);
                    } else {
                        e.position -= n * (overlap * 0.35f);
                    }

                    const hb::math::Vec3 rel_vel = ball.velocity - e.velocity;
                    const float vn = rel_vel.dot(n);
                    if (vn < 0.0f) {
                        const float impulse = -1.85f * vn;
                        ball.velocity += n * (impulse * 0.70f);
                        e.velocity -= n * (impulse * 0.30f);
                    }
                    // Ensure crisp arcade bump even on slow or same-direction contact
                    const float post_vn = ball.velocity.dot(n);
                    if (post_vn < 1.8f) {
                        ball.velocity += n * (1.8f - post_vn);
                    }
                    clamp_vec_finite(ball.velocity, hb::physics::BallState::kDefaultMaxSpeed * 2.4f);
                    clamp_vec_finite(e.velocity, 5.0f);
                    ball.ai_bump_lgp_lock_ticks = hb::physics::BallState::kAiBumpLgpLockTicks;

                    if (e.cooldown_ticks == 0) {
                        e.cooldown_ticks = 20;
                        trigger_visual_recoil(e);
                        push_event(out_events, GameEvent::Kind::BumperHit, "8-BALL BUMP!", 0, e.position, "Billiard");
                    }
                }
            }
            continue;
        }

        if (e.kind == DynamicEntityKind::FollowBall) {
            if (e.sub_state == 0 || e.sub_state >= 3) {
                continue;
            }
            ++e.state_ticks;

            const bool player_protected = ball.needs_respawn || ball.has_ai_respawn_protection();
            const bool ai_can_hit_player = ball_interactable && !player_protected;
            const float safe_standoff =
                std::max(kAiRespawnSafeStandoffMin, (e.radius + ball.radius) * kAiRespawnSafeStandoffMult);

            const float dist_player_xz = std::hypot(ball.position.x - e.position.x,
                                                    ball.position.z - e.position.z);
            if (e.sub_state == 2) {
                hb::math::Vec3 target = ball.position;
                bool retreating = false;
                if (player_protected && dist_player_xz < safe_standoff) {
                    const hb::math::Vec3 away = (dist_player_xz > 1e-3f)
                        ? hb::math::Vec3{e.position.x - ball.position.x, 0.0f, e.position.z - ball.position.z} * (1.0f / dist_player_xz)
                        : hb::math::Vec3{0.0f, 0.0f, 1.0f};
                    target = e.position + away * safe_standoff;
                    retreating = true;
                } else if (e.path_points.size() >= 2) {
                    while (e.path_index + 1 < e.path_points.size()) {
                        const float dx_wp = e.path_points[e.path_index].x - e.position.x;
                        const float dz_wp = e.path_points[e.path_index].z - e.position.z;
                        const float d_cur = std::hypot(dx_wp, dz_wp);
                        const float dx_nxt = e.path_points[e.path_index + 1].x - e.position.x;
                        const float dz_nxt = e.path_points[e.path_index + 1].z - e.position.z;
                        const float d_nxt = std::hypot(dx_nxt, dz_nxt);
                        if (d_cur < 95.0f || (d_nxt < d_cur && d_nxt < 160.0f)) {
                            ++e.path_index;
                        } else {
                            break;
                        }
                    }
                    size_t player_wp = 0;
                    float best_p_dist = 1e30f;
                    for (size_t wi = 0; wi < e.path_points.size(); ++wi) {
                        const float d = std::hypot(ball.position.x - e.path_points[wi].x,
                                                   ball.position.z - e.path_points[wi].z);
                        if (d < best_p_dist) {
                            best_p_dist = d;
                            player_wp = wi;
                        }
                    }
                    if (!ai_can_hit_player ||
                        (dist_player_xz > kFollowBallDirectChaseDist && player_wp > e.path_index + 2)) {
                        const size_t look_idx = std::min(e.path_index + 2, e.path_points.size() - 1);
                        target = e.path_points[look_idx];
                    }
                }

                hb::math::Vec3 desired_dir{target.x - e.position.x, 0.0f, target.z - e.position.z};
                const float dist_target = desired_dir.length();
                if (dist_target > 1e-3f) {
                    desired_dir = desired_dir * (1.0f / dist_target);
                } else {
                    desired_dir = {0.0f, 0.0f, 0.0f};
                }
                const float steer_alpha = 1.0f - std::exp(-kFollowBallTurnDampRate * kDt);
                e.ai_steer_dir.x += (desired_dir.x - e.ai_steer_dir.x) * steer_alpha;
                e.ai_steer_dir.z += (desired_dir.z - e.ai_steer_dir.z) * steer_alpha;
                e.ai_steer_dir.y = 0.0f;

                const float base_accel = retreating ? (kFollowBallAccel * 1.1f) : kFollowBallAccel;
                const float accel = e.flag_up ? base_accel : (base_accel * 0.15f);
                const float drag = e.flag_up ? kFollowBallDrag : 0.992f;
                e.velocity.x = (e.velocity.x + e.ai_steer_dir.x * accel) * drag;
                e.velocity.z = (e.velocity.z + e.ai_steer_dir.z * accel) * drag;
                const float hspd = std::hypot(e.velocity.x, e.velocity.z);
                const float max_hspd = kFollowBallMaxSpeed * 1.15f;
                if (hspd > max_hspd && hspd > 1e-4f) {
                    const float sc = kFollowBallMaxSpeed / hspd;
                    e.velocity.x *= sc;
                    e.velocity.z *= sc;
                }
            }

            if (!world.solid_triangles().empty()) {
                sweep_ai_ball_horizontal(world, e.position, e.velocity, e.radius, 0.35f);

                e.velocity.y -= kFollowBallGravity;
                const hb::math::Vec3 ray_origin{e.position.x, e.position.y + e.radius * 0.5f, e.position.z};
                const float ray_len = e.radius * 1.8f + std::max(0.0f, -e.velocity.y) + 8.0f;
                const auto floor_hit = world.raycast(ray_origin, {0.0f, -1.0f, 0.0f}, ray_len);
                if (floor_hit.has_value() && floor_hit->normal.y > 0.35f &&
                    e.velocity.y <= 0.5f &&
                    (e.position.y + e.velocity.y) <= (floor_hit->point.y + e.radius + 1.5f)) {
                    e.position.y = floor_hit->point.y + e.radius;
                    e.velocity.y = 0.0f;
                    e.ground_normal = floor_hit->normal.normalized({0.0f, 1.0f, 0.0f});
                    e.flag_up = true;
                    if (e.sub_state == 1 && e.state_ticks >= 20) {
                        e.sub_state = 2;
                    }
                    e.velocity.x += floor_hit->normal.x * kFollowBallGravity;
                    e.velocity.z += floor_hit->normal.z * kFollowBallGravity;
                } else {
                    e.flag_up = false;
                    e.position.y += e.velocity.y;
                    if (e.position.y < e.home_pos.y - kFollowBallFallDespawnDepth) {
                        e.sub_state = 3;
                        continue;
                    }
                }
            } else {
                e.position.x += e.velocity.x;
                e.position.z += e.velocity.z;
                e.position.y = e.home_pos.y + e.radius;
                e.velocity.y = 0.0f;
                e.flag_up = true;
                if (e.sub_state == 1) {
                    e.sub_state = 2;
                }
            }

            apply_ai_ball_roll_from_delta(e);

            if (ai_can_hit_player) {
                const hb::math::Vec3 delta = ball.position - e.position;
                const float min_dist = ball.radius + e.radius;
                const float dist_sq = delta.length_sq();
                if (dist_sq < min_dist * min_dist) {
                    const float dist = std::sqrt(std::max(dist_sq, 1e-6f));
                    const hb::math::Vec3 n =
                        (dist > 1e-3f) ? (delta * (1.0f / dist)) : hb::math::Vec3{1.0f, 0.0f, 0.0f};
                    const float overlap = min_dist - dist;
                    ball.position += n * (overlap * 0.65f);
                    if (!world.solid_triangles().empty()) {
                        hb::math::Vec3 sep_vel{-n.x * (overlap * 0.35f), 0.0f, -n.z * (overlap * 0.35f)};
                        sweep_ai_ball_horizontal(world, e.position, sep_vel, e.radius, 0.0f);
                    } else {
                        e.position -= n * (overlap * 0.35f);
                    }

                    const hb::math::Vec3 rel_vel = ball.velocity - e.velocity;
                    const float vn = rel_vel.dot(n);
                    if (vn < 0.0f) {
                        const float impulse = -1.95f * vn;
                        ball.velocity += n * (impulse * 0.78f);
                        e.velocity -= n * (impulse * 0.22f);
                    }
                    const float post_vn = ball.velocity.dot(n);
                    if (post_vn < kFollowBallMinKnockback) {
                        ball.velocity += n * (kFollowBallMinKnockback - post_vn);
                    }
                    clamp_vec_finite(ball.velocity, hb::physics::BallState::kDefaultMaxSpeed * 2.4f);
                    clamp_vec_finite(e.velocity, 6.0f);
                    ball.ai_bump_lgp_lock_ticks = hb::physics::BallState::kAiBumpLgpLockTicks;

                    if (e.cooldown_ticks == 0) {
                        e.cooldown_ticks = 20;
                        trigger_visual_recoil(e);
                        push_event(out_events, GameEvent::Kind::BumperHit, "8-BALL BUMP!", 0, e.position, "Billiard");
                    }
                }
            }
            continue;
        }

        if (e.kind == DynamicEntityKind::PipeBall) {
            const bool player_protected = ball.needs_respawn || ball.has_ai_respawn_protection();
            const bool ai_can_hit_player = ball_interactable && !player_protected;
            const float safe_standoff =
                std::max(kAiRespawnSafeStandoffMin, (e.radius + ball.radius) * kAiRespawnSafeStandoffMult);

            // State 0: waiting hidden inside vertical pipe before emerging
            if (e.sub_state == 0) {
                e.ai_alpha = 0.0f;
                e.prev_ai_alpha = 0.0f;
                if (e.ai_respawn_ticks > 0) {
                    --e.ai_respawn_ticks;
                }
                if (e.ai_respawn_ticks <= 0) {
                    e.position = {e.home_pos.x, e.home_pos.y + 8.0f, e.home_pos.z};
                    e.prev_position = e.position;
                    e.roll_quat = hb::math::Quat::identity();
                    e.prev_world_rot = e.roll_quat;
                    e.world_rot = e.roll_quat;
                    e.ground_normal = {0.0f, 1.0f, 0.0f};
                    e.ai_alpha = 0.0f;
                    e.prev_ai_alpha = 0.0f;
                    e.velocity = {0.0f, kPipeBallRiseSpeed, 0.0f};
                    e.ai_fall_vel_y = kPipeBallRiseSpeed;
                    e.ai_steer_dir = e.aux_dir;
                    e.sub_state = 1;
                    e.state_ticks = 0;
                    e.flag_up = false;
                    if ((ball.position - e.home_pos).length() <= 1400.0f) {
                        push_event(out_events, GameEvent::Kind::PipePopOut, "", 0, e.home_pos, "Popout");
                    }
                }
                continue;
            }

            ++e.state_ticks;

            // State 1: smooth vertical emergence through pipe throat (no snag against inner cylinder)
            if (e.sub_state == 1) {
                e.position.x = e.home_pos.x;
                e.position.z = e.home_pos.z;
                e.position.y += kPipeBallRiseSpeed;
                e.velocity = {0.0f, kPipeBallRiseSpeed, 0.0f};
                e.ai_alpha = std::min(1.0f, e.ai_alpha + 0.12f);
                const hb::math::Vec3 spin_axis =
                    hb::math::Vec3{0.0f, 1.0f, 0.0f}.cross(e.aux_dir).normalized({1.0f, 0.0f, 0.0f});
                e.roll_quat = (hb::math::Quat::from_axis_angle(spin_axis, 0.08f) * e.roll_quat).normalized();
                e.world_rot = e.roll_quat;
                if (e.position.y >= e.home_pos.y + kPipeBallLipClearanceY) {
                    e.position.y = e.home_pos.y + kPipeBallLipClearanceY;
                    e.velocity = {
                        e.aux_dir.x * kPipeBallLaunchHorizSpeed,
                        0.0f,
                        e.aux_dir.z * kPipeBallLaunchHorizSpeed,
                    };
                    e.ai_fall_vel_y = kPipeBallLaunchUpSpeed;
                    e.sub_state = 2;
                    e.state_ticks = 0;
                }
                continue;
            }

            // State 2: parabolic launch arc over the white pipe lip down onto the arena floor
            if (e.sub_state == 2) {
                e.ai_alpha = 1.0f;
                e.ai_fall_vel_y -= kPipeBallGravity;
                e.velocity.x *= 0.996f;
                e.velocity.z *= 0.996f;
                const float dist_home_xz = std::hypot(
                    e.position.x - e.home_pos.x, e.position.z - e.home_pos.z);
                if (!world.solid_triangles().empty() && dist_home_xz > 46.0f) {
                    sweep_ai_ball_horizontal(world, e.position, e.velocity, e.radius, 0.55f);
                } else {
                    e.position.x += e.velocity.x;
                    e.position.z += e.velocity.z;
                }
                e.position.y += e.ai_fall_vel_y;

                if (!world.solid_triangles().empty()) {
                    const hb::math::Vec3 ray_origin{
                        e.position.x, e.position.y + e.radius * 0.5f, e.position.z};
                    const float ray_len = e.radius * 1.8f + std::max(0.0f, -e.ai_fall_vel_y) + 8.0f;
                    const auto floor_hit = world.raycast(ray_origin, {0.0f, -1.0f, 0.0f}, ray_len, false);
                    const float post_dist_home_xz = std::hypot(
                        e.position.x - e.home_pos.x, e.position.z - e.home_pos.z);
                    const bool is_pipe_rim =
                        floor_hit.has_value() &&
                        floor_hit->point.y > e.home_pos.y + 35.0f &&
                        post_dist_home_xz < 48.0f;
                    if (floor_hit.has_value() && !is_pipe_rim &&
                        floor_hit->normal.y > 0.35f &&
                        e.ai_fall_vel_y <= 0.5f &&
                        e.position.y <= floor_hit->point.y + e.radius + 1.5f) {
                        e.position.y = floor_hit->point.y + e.radius;
                        e.ground_normal = floor_hit->normal.normalized({0.0f, 1.0f, 0.0f});
                        if (-e.ai_fall_vel_y > 2.2f) {
                            e.ai_fall_vel_y = -e.ai_fall_vel_y * 0.38f;
                            e.flag_up = false;
                            if ((ball.position - e.position).length() <= 1400.0f) {
                                push_event(out_events, GameEvent::Kind::FloorLand, "", 0, e.position, "PipeBump1");
                            }
                        } else {
                            e.ai_fall_vel_y = 0.0f;
                            e.flag_up = true;
                            e.sub_state = 3;
                            e.state_ticks = 0;
                        }
                    }
                } else {
                    const float floor_y = e.aux_pos.y;
                    if (e.ai_fall_vel_y <= 0.0f && e.position.y <= floor_y + e.radius) {
                        e.position.y = floor_y + e.radius;
                        if (-e.ai_fall_vel_y > 2.2f) {
                            e.ai_fall_vel_y = -e.ai_fall_vel_y * 0.38f;
                        } else {
                            e.ai_fall_vel_y = 0.0f;
                            e.flag_up = true;
                            e.sub_state = 3;
                            e.state_ticks = 0;
                        }
                    }
                }

                if (e.position.y < e.home_pos.y - kPipeBallFallDespawnDepth || e.state_ticks > 260) {
                    e.sub_state = 0;
                    e.state_ticks = 0;
                    e.ai_respawn_ticks = kPipeBallRespawnDelayTicks;
                    e.ai_alpha = 0.0f;
                    e.prev_ai_alpha = 0.0f;
                    e.velocity = {};
                    e.ai_fall_vel_y = 0.0f;
                    continue;
                }
                apply_ai_ball_roll_from_delta(e);
            } else {
                // State 3: active chrome ball rolling/intercepting on arena deck
                e.ai_alpha = 1.0f;
                hb::math::Vec3 to_ball{ball.position.x - e.position.x, 0.0f,
                                       ball.position.z - e.position.z};
                const float dist_ball = to_ball.length();
                const float player_arena_dist = std::hypot(
                    ball.position.x - e.aux_pos.x, ball.position.z - e.aux_pos.z);

                hb::math::Vec3 raw_desired_dir{};
                float accel_gain = 0.0f;
                if (player_protected && dist_ball < safe_standoff) {
                    raw_desired_dir = (dist_ball > 1e-3f)
                        ? (-to_ball * (1.0f / dist_ball))
                        : -e.aux_dir;
                    accel_gain = kPipeBallRetreatAccel;
                } else if (ai_can_hit_player &&
                           std::abs(ball.position.y - e.position.y) < 180.0f &&
                           player_arena_dist < 480.0f &&
                           dist_ball > 1e-3f) {
                    raw_desired_dir = to_ball * (1.0f / dist_ball);
                    accel_gain = kPipeBallAccel;
                } else {
                    const hb::math::Vec3 patrol_target{
                        e.aux_pos.x + std::cos(e.phase * 0.75f) * 145.0f,
                        e.position.y,
                        e.aux_pos.z + std::sin(e.phase * 0.75f) * 145.0f,
                    };
                    hb::math::Vec3 to_patrol{patrol_target.x - e.position.x, 0.0f,
                                             patrol_target.z - e.position.z};
                    const float dist_patrol = to_patrol.length();
                    if (dist_patrol > 8.0f) {
                        raw_desired_dir = to_patrol * (1.0f / dist_patrol);
                        accel_gain = kPipeBallAccel * 0.72f;
                    }
                }

                // Soft edge lookahead so idle patrol stays on the checkerboard arena
                if (!world.solid_triangles().empty() && raw_desired_dir.length_sq() > 1e-4f) {
                    const float ref_floor_y = e.position.y - e.radius;
                    const float look_d = e.radius * 1.25f + std::hypot(e.velocity.x, e.velocity.z) * 5.0f;
                    if (!has_safe_floor_at(world, e.position.x + raw_desired_dir.x * look_d,
                                           ref_floor_y, e.position.z + raw_desired_dir.z * look_d,
                                           e.radius)) {
                        constexpr float kAvoidAngles[4] = {
                            60.0f * hb::math::kDegToRad,
                            -60.0f * hb::math::kDegToRad,
                            110.0f * hb::math::kDegToRad,
                            -110.0f * hb::math::kDegToRad,
                        };
                        hb::math::Vec3 best_dir{};
                        for (float ang : kAvoidAngles) {
                            const hb::math::Vec3 cand = rotate_xz(raw_desired_dir, ang);
                            if (has_safe_floor_at(world, e.position.x + cand.x * look_d,
                                                  ref_floor_y, e.position.z + cand.z * look_d,
                                                  e.radius)) {
                                best_dir = cand;
                                break;
                            }
                        }
                        if (best_dir.length_sq() > 1e-4f) {
                            raw_desired_dir = best_dir;
                        } else {
                            hb::math::Vec3 to_arena{e.aux_pos.x - e.position.x, 0.0f,
                                                    e.aux_pos.z - e.position.z};
                            if (to_arena.length_sq() > 1e-4f) {
                                raw_desired_dir = to_arena.normalized();
                            } else {
                                raw_desired_dir = {};
                                accel_gain = 0.0f;
                            }
                        }
                    }
                }

                const float steer_alpha = 1.0f - std::exp(-kPipeBallTurnDampRate * kDt);
                e.ai_steer_dir.x += (raw_desired_dir.x - e.ai_steer_dir.x) * steer_alpha;
                e.ai_steer_dir.z += (raw_desired_dir.z - e.ai_steer_dir.z) * steer_alpha;
                e.ai_steer_dir.y = 0.0f;
                if (accel_gain > 0.0f) {
                    e.velocity.x += e.ai_steer_dir.x * accel_gain;
                    e.velocity.z += e.ai_steer_dir.z * accel_gain;
                }
                e.velocity.x *= kPipeBallRollingDrag;
                e.velocity.z *= kPipeBallRollingDrag;
                e.velocity.y = 0.0f;
                const float hspd = std::hypot(e.velocity.x, e.velocity.z);
                if (hspd > kPipeBallMaxSpeed && hspd > 1e-4f) {
                    const float soft_spd = std::max(kPipeBallMaxSpeed, hspd * 0.90f);
                    const float sc = soft_spd / hspd;
                    e.velocity.x *= sc;
                    e.velocity.z *= sc;
                }
                clamp_vec_finite(e.velocity, 5.2f);

                if (!world.solid_triangles().empty()) {
                    sweep_ai_ball_horizontal(world, e.position, e.velocity, e.radius, 0.55f);
                    const hb::math::Vec3 ray_origin{
                        e.position.x, e.position.y + e.radius * 0.6f, e.position.z};
                    const float ray_len = e.radius * 2.5f + std::max(0.0f, -e.ai_fall_vel_y);
                    const auto floor_hit = world.raycast(ray_origin, {0.0f, -1.0f, 0.0f}, ray_len, false);
                    if (floor_hit.has_value() && floor_hit->normal.y > 0.35f &&
                        e.position.y <= floor_hit->point.y + e.radius + 10.0f) {
                        e.position.y = floor_hit->point.y + e.radius;
                        e.ai_fall_vel_y = 0.0f;
                        e.ground_normal = floor_hit->normal.normalized({0.0f, 1.0f, 0.0f});
                        e.flag_up = true;
                        e.velocity.x += floor_hit->normal.x * kPipeBallGravity;
                        e.velocity.z += floor_hit->normal.z * kPipeBallGravity;
                    } else {
                        e.ai_fall_vel_y -= kPipeBallGravity;
                        e.position.y += e.ai_fall_vel_y;
                        e.flag_up = false;
                        if (e.position.y < e.home_pos.y - kPipeBallFallDespawnDepth) {
                            e.sub_state = 0;
                            e.state_ticks = 0;
                            e.ai_respawn_ticks = kPipeBallRespawnDelayTicks;
                            e.ai_alpha = 0.0f;
                            e.prev_ai_alpha = 0.0f;
                            e.velocity = {};
                            e.ai_fall_vel_y = 0.0f;
                            continue;
                        }
                    }
                } else {
                    e.position += e.velocity;
                    e.position.y = e.aux_pos.y + e.radius;
                    e.flag_up = true;
                }

                apply_ai_ball_roll_from_delta(e);
            }

            // Player bump interaction (respects respawn grace protection & LGP lock)
            if (ai_can_hit_player && (e.sub_state == 2 || e.sub_state == 3) && e.ai_alpha >= 0.85f) {
                const hb::math::Vec3 delta = ball.position - e.position;
                const float min_dist = ball.radius + e.radius;
                const float dist_sq = delta.length_sq();
                if (dist_sq < min_dist * min_dist) {
                    const float dist = std::sqrt(std::max(dist_sq, 1e-6f));
                    const hb::math::Vec3 n =
                        (dist > 1e-3f) ? (delta * (1.0f / dist)) : hb::math::Vec3{1.0f, 0.0f, 0.0f};
                    const float overlap = min_dist - dist;
                    ball.position += n * (overlap * 0.60f);
                    if (!world.solid_triangles().empty()) {
                        hb::math::Vec3 sep_vel{-n.x * (overlap * 0.40f), 0.0f, -n.z * (overlap * 0.40f)};
                        sweep_ai_ball_horizontal(world, e.position, sep_vel, e.radius, 0.0f);
                    } else {
                        e.position -= n * (overlap * 0.40f);
                    }

                    const hb::math::Vec3 rel_vel = ball.velocity - e.velocity;
                    const float vn = rel_vel.dot(n);
                    if (vn < 0.0f) {
                        const float impulse = -1.85f * vn;
                        ball.velocity += n * (impulse * 0.65f);
                        e.velocity -= n * (impulse * 0.35f);
                    }
                    const float post_vn = ball.velocity.dot(n);
                    if (post_vn < 1.65f) {
                        ball.velocity += n * (1.65f - post_vn);
                    }
                    clamp_vec_finite(ball.velocity, hb::physics::BallState::kDefaultMaxSpeed * 2.4f);
                    clamp_vec_finite(e.velocity, 5.2f);
                    ball.ai_bump_lgp_lock_ticks = hb::physics::BallState::kAiBumpLgpLockTicks;

                    if (e.cooldown_ticks == 0) {
                        e.cooldown_ticks = 20;
                        trigger_visual_recoil(e);
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "Clink");
                    }
                }
            }
            continue;
        }

        if (!ball_interactable) {
            if (e.kind == DynamicEntityKind::SpeedCylinder && e.sub_state != 0) {
                e.sub_state = 0;
                e.state_ticks = 0;
            }
            continue;
        }

        const hb::math::Vec3 delta = ball.position - e.position;
        const float dist = delta.length();

        switch (e.kind) {
            case DynamicEntityKind::Fan: {
                const hb::math::Vec3 face_dir = fan_forward_dir(e);
                const hb::math::Vec3 wind_dir = e.flag_up
                    ? (face_dir + hb::math::Vec3{0.0f, 0.35f, 0.0f}).normalized(face_dir)
                    : face_dir;
                const float axial = delta.dot(wind_dir);
                const hb::math::Vec3 radial_vec = delta - wind_dir * axial;
                if (axial >= -20.0f && axial <= 380.0f && radial_vec.length() <= 120.0f) {
                    const float strength = e.flag_slow ? 0.045f : (e.flag_super ? 0.145f : 0.085f);
                    const float falloff = 1.0f - std::clamp(axial / 400.0f, 0.0f, 0.65f);
                    ball.velocity += wind_dir * (strength * falloff);
                    if (e.flag_up) {
                        ball.on_ground = false;
                    }
                }
                break;
            }
            case DynamicEntityKind::SpeedCylinder: {
                const hb::math::Quat base_q = base_rotation_quat(e.base_rot_rad);
                const hb::math::Quat inv_base_q{base_q.w, -base_q.x, -base_q.y, -base_q.z};
                const float inv_scale = (e.scale > 1e-4f) ? (1.0f / e.scale) : 1.0f;
                const hb::math::Vec3 local_p = inv_base_q.rotate(ball.position - e.position) * inv_scale;
                const bool in_trigger_zone =
                    local_p.x >= -12.0f && local_p.x <= 157.0f &&
                    local_p.y >= -28.0f && local_p.y <= 58.0f &&
                    local_p.z >= -20.0f && local_p.z <= 48.0f;
                const bool in_hold_zone =
                    local_p.x >= -55.0f && local_p.x <= 200.0f &&
                    local_p.y >= -55.0f && local_p.y <= 110.0f &&
                    local_p.z >= -85.0f && local_p.z <= 115.0f;

                if (e.sub_state == 0) {
                    if (e.cooldown_ticks == 0 && in_trigger_zone) {
                        e.sub_state = 1;
                        e.state_ticks = 0;
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "SawStartup");
                    }
                } else {
                    if (!in_hold_zone) {
                        e.sub_state = 0;
                        e.state_ticks = 0;
                    } else {
                        ++e.state_ticks;
                        if (e.state_ticks >= kSpeedCylinderChargeTicks) {
                            const hb::math::Vec3 boost_dir = speed_cylinder_boost_dir(e);
                            const float cur_along = ball.velocity.dot(boost_dir);
                            if (cur_along < kSpeedCylinderLaunchSpeed) {
                                ball.velocity += boost_dir * (kSpeedCylinderLaunchSpeed - cur_along);
                            }
                            // Keep ball hugging the curved ramp floor instead of popping airborne off the entry lip.
                            if (ball.velocity.y > 0.5f) {
                                ball.velocity.y = 0.5f;
                            }
                            // Brief no-control window protects the 180-deg overhead loop-back from accidental forward braking;
                            // dizzy immunity covers the full high-speed arc and upper-deck touchdown.
                            ball.no_control_timer = std::max(ball.no_control_timer, 110);
                            hb::physics::BallPhysics::grant_dizzy_immunity(ball, 260);
                            e.sub_state = 0;
                            e.state_ticks = 0;
                            e.cooldown_ticks = kSpeedCylinderPostLaunchLockoutTicks;
                            trigger_visual_recoil(e);
                            push_event(out_events, GameEvent::Kind::SpeedPad, "SPEED BOOST!", 0, e.position, "SpeedCylinder");
                        }
                    }
                }
                break;
            }
            case DynamicEntityKind::TimeButton:
                if (!e.consumed && dist <= 58.0f) {
                    e.consumed = true;
                    out_bonus_ticks += 1000;  // +10.0s @ 100 Hz
                    ball.score += 500;
                    push_event(out_events, GameEvent::Kind::ScoreAwarded, "+10s TIME BONUS!", 500, e.position, "buzzbonus");
                }
                break;
            case DynamicEntityKind::Secret:
            case DynamicEntityKind::SecretUnlock:
                if (!e.consumed && dist <= 55.0f) {
                    e.consumed = true;
                    ball.score += 1000;
                    push_event(out_events, GameEvent::Kind::ScoreAwarded, "SECRET BONUS! +1000", 1000, e.position, "Unlock");
                }
                break;
            case DynamicEntityKind::GlassBonus:
                if (!e.consumed && dist <= 62.0f) {
                    e.consumed = true;
                    ball.score += 500;
                    push_event(out_events, GameEvent::Kind::ScoreAwarded, "GLASS BONUS! +500", 500, e.position, "GlassBonus");
                }
                break;
            case DynamicEntityKind::MouseTrap:
                if (e.sub_state == 0 && e.cooldown_ticks == 0 && !ball.needs_respawn) {
                    const hb::math::Quat base_q = base_rotation_quat(e.base_rot_rad);
                    const hb::math::Quat inv_base_q{base_q.w, -base_q.x, -base_q.y, -base_q.z};
                    const float inv_scale = (e.scale > 1e-4f) ? (1.0f / e.scale) : 1.0f;
                    const hb::math::Vec3 local_cur = inv_base_q.rotate(ball.position - e.position) * inv_scale;
                    const hb::math::Vec3 local_prev = inv_base_q.rotate(ball.prev_position - e.position) * inv_scale;
                    const hb::math::Vec3 local_mid = (local_cur + local_prev) * 0.5f;
                    constexpr hb::math::Vec3 kTrapMin{-80.0f, 0.0f, -157.5f};
                    constexpr hb::math::Vec3 kTrapMax{80.0f, 40.0f, 157.5f};
                    const float trigger_r = (ball.radius + 5.0f) * inv_scale;
                    const float trigger_r_sq = trigger_r * trigger_r;
                    auto touches_trap = [&](const hb::math::Vec3& p) {
                        if (p.y < -15.0f || p.y > 90.0f) {
                            return false;
                        }
                        const float dx = std::max({kTrapMin.x - p.x, 0.0f, p.x - kTrapMax.x});
                        const float dy = std::max({kTrapMin.y - p.y, 0.0f, p.y - kTrapMax.y});
                        const float dz = std::max({kTrapMin.z - p.z, 0.0f, p.z - kTrapMax.z});
                        return (dx * dx + dy * dy + dz * dz) <= trigger_r_sq;
                    };
                    if (touches_trap(local_cur) || touches_trap(local_mid) || touches_trap(local_prev)) {
                        e.sub_state = 1;
                        e.state_ticks = 0;
                        e.cooldown_ticks = 30;
                        const bool was_shrunk = ball.is_shrunk;
                        hb::physics::BallPhysics::trigger_shatter(ball, "SNAPPED!", nullptr);
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "Snap");
                        push_event(out_events, GameEvent::Kind::Shatter, "SNAPPED!", 0, ball.position,
                                   was_shrunk ? "BallBreakSmall" : "BallBreak");
                    }
                }
                break;
            case DynamicEntityKind::Catapult: {
                // Inner blue cup trigger (Level4-Catapult.MESHWORLD E:CATAPULTBOTTOM center).
                constexpr hb::math::Vec3 kCupLocal{0.3f, -20.3f, 96.0f};
                const hb::math::Quat base_q = base_rotation_quat(e.base_rot_rad);
                const hb::math::Quat inv_base_q{base_q.w, -base_q.x, -base_q.y, -base_q.z};
                const float inv_scale = (e.scale > 1e-4f) ? (1.0f / e.scale) : 1.0f;
                const hb::math::Vec3 local_p = inv_base_q.rotate(ball.position - e.position) * inv_scale;
                const float cup_horiz = std::hypot(local_p.x - kCupLocal.x, local_p.z - kCupLocal.z);
                const bool in_cup = (cup_horiz <= 24.0f) && (local_p.y >= -35.0f) && (local_p.y <= 18.0f);
                const bool left_cup = (cup_horiz > 38.0f) || (local_p.y > 42.0f) || (local_p.y < -45.0f);
                const hb::math::Vec3 cup_world =
                    e.position + base_q.rotate(kCupLocal * e.scale) + hb::math::Vec3{0.0f, ball.radius + 1.0f, 0.0f};

                if (e.sub_state == 0) {
                    if (e.cooldown_ticks == 0 && in_cup) {
                        e.sub_state = 1;
                        e.state_ticks = 0;
                    }
                } else if (e.sub_state == 1) {
                    if (cup_horiz > 38.0f || local_p.y > 36.0f) {
                        e.sub_state = 0;
                        e.state_ticks = 0;
                    } else {
                        ++e.state_ticks;
                        ball.position += (cup_world - ball.position) * 0.22f;
                        ball.velocity *= 0.72f;
                        ball.on_ground = true;
                        const float charge = std::clamp(static_cast<float>(e.state_ticks) / 100.0f, 0.0f, 1.0f);
                        e.anim_angle = -0.10f * charge;
                        if (e.state_ticks >= 100) {
                            e.sub_state = 2;
                            e.state_ticks = 0;
                            e.action_ticks = 35;
                            e.cooldown_ticks = 85;
                            ball.position = cup_world + hb::math::Vec3{0.0f, 8.0f, 0.0f};
                            ball.prev_position = ball.position;
                            ball.velocity = base_q.rotate(kCatapultLaunchLocalVel);
                            ball.on_ground = false;
                            ball.no_control_timer = std::max(ball.no_control_timer, 25);
                            hb::physics::BallPhysics::grant_dizzy_immunity(ball, 240);
                            trigger_visual_recoil(e);
                            push_event(out_events, GameEvent::Kind::JumpPad, "LAUNCH!", 0, cup_world, "Catapult");
                        }
                    }
                } else if (e.sub_state == 2) {
                    if (e.action_ticks == 0) {
                        e.sub_state = 3;
                    }
                } else if (e.sub_state == 3) {
                    if (e.cooldown_ticks == 0 && left_cup) {
                        e.sub_state = 0;
                        e.state_ticks = 0;
                    }
                }
                break;
            }
            case DynamicEntityKind::VacuumTube: {
                const float vx = ball.position.x - e.home_pos.x;
                const float vz = ball.position.z - e.home_pos.z;
                const float horiz = std::hypot(vx, vz);
                const float dy = ball.position.y - e.home_pos.y;
                if (e.sub_state == 0) {
                    if (e.cooldown_ticks == 0 && !ball.in_tube) {
                        if (horiz < 56.0f && dy > -20.0f && dy < 65.0f) {
                            ball.velocity.x -= vx * 0.008f;
                            ball.velocity.z -= vz * 0.008f;
                        }
                        if (horiz < 36.0f && std::abs(dy) < 50.0f) {
                            e.sub_state = 1;
                            e.state_ticks = 0;
                            e.aux_start = ball.position;
                            ball.in_tube = true;
                            ball.on_ground = false;
                            ball.velocity = {};
                            ball.no_control_timer = 130;
                            hb::physics::BallPhysics::grant_dizzy_immunity(ball, 200);
                            push_event(out_events, GameEvent::Kind::PipeDropIn, "VACUUM LIFT!", 0, e.home_pos, "Vac-o-sux");
                        }
                    }
                } else if (e.sub_state == 1) {
                    ++e.state_ticks;
                    ball.in_tube = true;
                    ball.no_control_timer = std::max(ball.no_control_timer, 60);
                    ball.position.x += (e.home_pos.x - ball.position.x) * 0.16f;
                    ball.position.z += (e.home_pos.z - ball.position.z) * 0.16f;
                    ball.position.y += 0.35f;
                    ball.velocity = ball.position - ball.prev_position;
                    if (e.state_ticks >= 75) {
                        e.sub_state = 2;
                        e.state_ticks = 0;
                        e.aux_start = ball.position;
                    }
                } else if (e.sub_state == 2) {
                    ++e.state_ticks;
                    const float u = std::clamp(static_cast<float>(e.state_ticks) / 35.0f, 0.0f, 1.0f);
                    const float ease = u * u;
                    ball.in_tube = true;
                    ball.position = hb::math::Vec3::lerp(e.aux_start, e.aux_pos, ease);
                    ball.velocity = ball.position - ball.prev_position;
                    if (e.state_ticks >= 35) {
                        ball.position = e.aux_pos + e.aux_dir * 14.0f;
                        ball.prev_position = ball.position;
                        ball.in_tube = false;
                        ball.on_ground = false;
                        ball.no_control_timer = 10;
                        ball.radius = ball.is_shrunk ? hb::physics::BallState::kShrunkRadius
                                                     : hb::physics::BallState::kNormalRadius;
                        ball.velocity = e.aux_dir * 6.5f + hb::math::Vec3{0.0f, 1.5f, 0.0f};
                        hb::physics::BallPhysics::grant_dizzy_immunity(ball, 150);
                        push_event(out_events, GameEvent::Kind::PipePopOut, "", 0, e.aux_pos, "Popout");
                        e.sub_state = 0;
                        e.state_ticks = 0;
                        e.cooldown_ticks = 60;
                    }
                }
                break;
            }
            case DynamicEntityKind::NeonPlatform: {
                // Lazily calibrate exact flush bottom_y from static lower floor directly beneath tube.
                if (e.param_home <= 0.0f) {
                    float resolved_bottom = e.home_pos.y - kNeonPlatformDefaultDrop;
                    if (!world.solid_triangles().empty()) {
                        const auto hit = world.raycast(
                            {e.home_pos.x, e.home_pos.y - 120.0f, e.home_pos.z},
                            {0.0f, -1.0f, 0.0f}, 1500.0f);
                        if (hit.has_value() && hit->normal.y > 0.7f &&
                            hit->point.y < e.home_pos.y - 120.0f) {
                            resolved_bottom = hit->point.y - kNeonPlatformTopOffsetY;
                        }
                    }
                    e.aux_pos = {e.home_pos.x, resolved_bottom, e.home_pos.z};
                    e.param_home = std::max(100.0f, e.home_pos.y - resolved_bottom);
                }

                const float horiz = std::hypot(delta.x, delta.z);
                const bool in_mouth = (horiz <= 36.0f && delta.y >= -10.0f && delta.y <= ball.radius + 28.0f);
                if (e.sub_state == 0 && e.cooldown_ticks == 0 && !ball.in_tube && in_mouth) {
                    e.sub_state = 1;
                    e.flag_up = true;
                    e.state_ticks = 0;
                    e.cooldown_ticks = 60;
                    ball.in_tube = true;
                    ball.on_ground = false;
                    ball.velocity = {0.0f, -kNeonPlatformDescentSpeed, 0.0f};
                    ball.no_control_timer = std::max(ball.no_control_timer, 10);
                    hb::physics::BallPhysics::grant_dizzy_immunity(ball, 240);
                    push_event(out_events, GameEvent::Kind::PipeDropIn, "", 0, e.position, "NeonRide");
                }

                if (e.sub_state == 1 && e.flag_up) {
                    ball.in_tube = true;
                    ball.position.x += (e.position.x - ball.position.x) * 0.25f;
                    ball.position.z += (e.position.z - ball.position.z) * 0.25f;
                    ball.position.y = e.position.y + kNeonPlatformTopOffsetY + ball.radius;
                    ball.velocity = {0.0f, e.position.y - e.prev_position.y, 0.0f};
                    ball.no_control_timer = std::max(ball.no_control_timer, 5);
                    hb::physics::BallPhysics::grant_dizzy_immunity(ball, 180);
                } else if (e.sub_state == 2) {
                    if (e.flag_up) {
                        // Arrived flush at lower floor: release ball with immediate full control.
                        e.flag_up = false;
                        ball.in_tube = false;
                        ball.position = {
                            e.position.x,
                            e.position.y + kNeonPlatformTopOffsetY + ball.radius + 0.05f,
                            e.position.z,
                        };
                        ball.prev_position = ball.position;
                        ball.velocity = {};
                        ball.on_ground = true;
                        ball.no_control_timer = 0;
                        hb::physics::BallPhysics::grant_dizzy_immunity(ball, 120);
                    }
                    // Stay flush at bottom while player is still on/near platform; return up after they leave.
                    const bool still_on_pad =
                        (horiz <= 58.0f && std::abs(delta.y) <= ball.radius + 40.0f);
                    if (still_on_pad) {
                        e.state_ticks = 45;
                    } else if (--e.state_ticks <= 0) {
                        e.sub_state = 3;
                        e.state_ticks = 0;
                    }
                }
                break;
            }
            case DynamicEntityKind::Bell:
                if (e.cooldown_ticks == 0 && dist <= 55.0f) {
                    e.action_ticks = 60;
                    e.cooldown_ticks = 60;
                    ball.score += 250;
                    trigger_visual_recoil(e);
                    push_event(out_events, GameEvent::Kind::ScoreAwarded, "DING! +250", 250, e.position, "Bell");
                }
                break;
            case DynamicEntityKind::Lifter: {
                if (e.lifter_player_triggered && e.sub_state == 0 && e.cooldown_ticks == 0) {
                    const float horiz = std::hypot(delta.x, delta.z);
                    if (horiz <= 40.0f && delta.y >= -6.0f &&
                        delta.y <= 6.25f + ball.radius + 14.0f && ball.on_ground) {
                        e.sub_state = 1;
                        e.state_ticks = 0;
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "PlatformTick");
                    }
                }
                // Only apply legacy proximity lift when no real mesh collider is attached.
                if (prefab_colliders_.find(to_lower(e.primary_asset)) == prefab_colliders_.end()) {
                    const float horiz = std::hypot(delta.x, delta.z);
                    if (horiz <= 72.0f && delta.y >= -10.0f && delta.y <= ball.radius + 32.0f) {
                        if (e.velocity.y > 0.0f) {
                            ball.position.y += e.velocity.y;
                        }
                        ball.on_ground = true;
                    }
                }
                break;
            }
            case DynamicEntityKind::WaterWheel: {
                const float r_yz = std::hypot(delta.y, delta.z);
                if (std::abs(delta.x) <= 185.0f && r_yz >= 40.0f && r_yz <= e.radius + ball.radius) {
                    const float omega_x = -e.direction_sign;
                    const hb::math::Vec3 tangent =
                        hb::math::Vec3{0.0f, -omega_x * delta.z, omega_x * delta.y}.normalized();
                    const hb::math::Vec3 radial_yz =
                        hb::math::Vec3{0.0f, delta.y, delta.z} * (1.0f / r_yz);
                    ball.velocity += tangent * 0.08f + radial_yz * 0.05f;
                    clamp_vec_finite(ball.velocity, hb::physics::BallState::kDefaultMaxSpeed * 2.2f);
                }
                break;
            }
            case DynamicEntityKind::Swirl: {
                const float horiz = std::hypot(delta.x, delta.z);
                if (horiz <= e.radius && std::abs(delta.y) <= 85.0f) {
                    hb::math::Vec3 tangent{-delta.z, 0.0f, delta.x};
                    if (tangent.length_sq() > 1e-4f) {
                        tangent = tangent.normalized() * e.direction_sign;
                        ball.velocity += tangent * 0.055f;
                    }
                }
                break;
            }
            case DynamicEntityKind::Spinny:
                // Only apply legacy proximity tangent nudge when no mesh collider is attached;
                // real mesh colliders already apply exact omega x r surface carry.
                if (prefab_colliders_.find(to_lower(e.primary_asset)) == prefab_colliders_.end() &&
                    dist <= e.radius) {
                    hb::math::Vec3 tangent{-delta.z, 0.0f, delta.x};
                    if (tangent.length_sq() > 1e-4f) {
                        tangent = tangent.normalized() * e.direction_sign;
                        ball.velocity += tangent * 0.012f;
                    }
                }
                break;
            case DynamicEntityKind::Wobbly: {
                if (ball_interactable && (ball.on_ground || std::abs(ball.velocity.y) < 2.5f)) {
                    const hb::math::Quat inv_q{
                        e.world_rot.w, -e.world_rot.x, -e.world_rot.y, -e.world_rot.z};
                    const hb::math::Vec3 local_p = inv_q.rotate(ball.position - e.position);
                    const bool inside_x = local_p.x >= e.local_bounds_min.x - ball.radius &&
                                          local_p.x <= e.local_bounds_max.x + ball.radius;
                    const bool inside_z = local_p.z >= e.local_bounds_min.z - ball.radius &&
                                          local_p.z <= e.local_bounds_max.z + ball.radius;
                    const bool inside_y = local_p.y >= e.local_bounds_min.y - 12.0f &&
                                          local_p.y <= e.local_bounds_max.y + ball.radius + 36.0f;
                    if (inside_x && inside_z && inside_y) {
                        const bool allow_x = (e.wobbly_max_tilt_x > e.wobbly_min_tilt_x + 1e-6f);
                        const bool allow_z = (e.wobbly_max_tilt_z > e.wobbly_min_tilt_z + 1e-6f);
                        // Lever arm relative to true pivot (0, 0, 0)
                        const float span_x = std::max(
                            120.0f, std::max(std::abs(e.local_bounds_min.x), std::abs(e.local_bounds_max.x)));
                        const float span_z = std::max(
                            120.0f, std::max(std::abs(e.local_bounds_min.z), std::abs(e.local_bounds_max.z)));
                        const float norm_x = std::clamp(local_p.x / span_x, -1.0f, 1.0f);
                        const float norm_z = std::clamp(local_p.z / span_z, -1.0f, 1.0f);
                        const float torque_gain =
                            (e.wobbly_torque_gain > 0.0f) ? e.wobbly_torque_gain : kWobblyTorqueGain;
                        if (allow_x) {
                            e.ang_vel_primary += torque_gain * norm_z;     // +Z lever tilts +Z edge down
                        }
                        if (allow_z) {
                            e.ang_vel_secondary -= torque_gain * norm_x;   // +X lever tilts +X edge down
                        }
                        if (ball.on_ground) {
                            // Responsive downhill acceleration matching active wobbly tilt (don't fight uphill crossing)
                            const hb::math::Vec3 wobbly_up = e.world_rot.rotate({0.0f, 1.0f, 0.0f});
                            const float along_downhill = ball.velocity.x * wobbly_up.x + ball.velocity.z * wobbly_up.z;
                            if (along_downhill >= -0.05f) {
                                const float prev_horiz_sq =
                                    ball.velocity.x * ball.velocity.x + ball.velocity.z * ball.velocity.z;
                                ball.velocity.x += wobbly_up.x * kWobblySlopeAccel;
                                ball.velocity.z += wobbly_up.z * kWobblySlopeAccel;
                                const float max_tilt_speed = hb::physics::BallState::kDefaultMaxSpeed * 1.6f;
                                const float new_horiz_sq =
                                    ball.velocity.x * ball.velocity.x + ball.velocity.z * ball.velocity.z;
                                if (new_horiz_sq > max_tilt_speed * max_tilt_speed && new_horiz_sq > prev_horiz_sq) {
                                    const float cap = std::max(std::sqrt(prev_horiz_sq), max_tilt_speed);
                                    const float scale = cap / std::sqrt(new_horiz_sq);
                                    ball.velocity.x *= scale;
                                    ball.velocity.z *= scale;
                                }
                            }
                        }
                    }
                }
                break;
            }
            case DynamicEntityKind::Wavy: {
                if (ball_interactable) {
                    const float min_x = e.has_local_bounds ? e.local_bounds_min.x : -75.0f;
                    const float max_x = e.has_local_bounds ? e.local_bounds_max.x : 75.0f;
                    const float min_z = e.has_local_bounds ? e.local_bounds_min.z : -700.0f;
                    const float max_z = e.has_local_bounds ? e.local_bounds_max.z : 0.0f;
                    const float top_y = e.has_local_bounds ? e.local_bounds_max.y : 0.0f;
                    const hb::math::Vec3 local_p = ball.position - e.position;
                    if (local_p.x >= min_x - ball.radius && local_p.x <= max_x + ball.radius &&
                        local_p.z >= min_z - ball.radius && local_p.z <= max_z + ball.radius) {
                        const float curr_dy = eval_wavy_offset_y(local_p.z, e.phase, min_z, max_z);
                        const float prev_dy = eval_wavy_offset_y(local_p.z, e.prev_phase, min_z, max_z);
                        const float surface_top_y = e.position.y + top_y + curr_dy;
                        if (ball.position.y >= surface_top_y - ball.radius * 0.5f &&
                            ball.position.y <= surface_top_y + ball.radius + 8.0f) {
                            if (ball.position.y < surface_top_y + ball.radius) {
                                ball.position.y = surface_top_y + ball.radius;
                                ball.on_ground = true;
                            }
                            const float wave_vy = curr_dy - prev_dy;
                            if (wave_vy > 0.0f && ball.velocity.y < wave_vy) {
                                ball.velocity.y = wave_vy;
                            }
                        }
                    }
                }
                break;
            }
            case DynamicEntityKind::Gluebie:
                if (dist <= 55.0f) {
                    ball.velocity.x *= 0.92f;
                    ball.velocity.z *= 0.92f;
                }
                break;
            case DynamicEntityKind::Bonk: {
                const hb::math::Vec3 head_offset =
                    base_rotation_quat(e.base_rot_rad).rotate({0.0f, 0.0f, -254.32f});
                const hb::math::Vec3 head_offset_xz{head_offset.x, 0.0f, head_offset.z};

                bool in_corridor = false;
                float corridor_bv = -9999.0f;
                hb::math::Vec3 desired_pivot = e.home_pos;
                if (e.path_points.size() == 4) {
                    const hb::math::Vec3& a1 = e.path_points[0];
                    const hb::math::Vec3& a2 = e.path_points[1];
                    const hb::math::Vec3& a3 = e.path_points[2];
                    const hb::math::Vec3 u_vec{a2.x - a1.x, 0.0f, a2.z - a1.z};
                    const hb::math::Vec3 v_vec{a3.x - a1.x, 0.0f, a3.z - a1.z};
                    const float u_len = std::max(1.0f, u_vec.length());
                    const float v_len = std::max(1.0f, v_vec.length());
                    const hb::math::Vec3 u_hat = u_vec * (1.0f / u_len);
                    const hb::math::Vec3 v_hat = v_vec * (1.0f / v_len);
                    const hb::math::Vec3 rel{ball.position.x - a1.x, 0.0f, ball.position.z - a1.z};
                    const float bu = rel.dot(u_hat);
                    const float bv = rel.dot(v_hat);
                    corridor_bv = bv;
                    in_corridor = (bu >= -40.0f && bu <= u_len + 40.0f &&
                                   bv >= -60.0f && bv <= v_len + 40.0f &&
                                   std::abs(ball.position.y - a1.y) <= 180.0f);
                    if (in_corridor) {
                        const float tu = std::clamp(bu, 30.0f, std::max(30.0f, u_len - 30.0f));
                        const float tv = std::clamp(bv, 20.0f, std::max(20.0f, v_len - 15.0f));
                        const hb::math::Vec3 target_head_xz{
                            a1.x + u_hat.x * tu + v_hat.x * tv,
                            e.home_pos.y,
                            a1.z + u_hat.z * tu + v_hat.z * tv,
                        };
                        desired_pivot = {
                            target_head_xz.x - head_offset_xz.x,
                            e.home_pos.y,
                            target_head_xz.z - head_offset_xz.z,
                        };
                    }
                } else {
                    const hb::math::Vec3 home_head = e.home_pos + head_offset_xz;
                    const hb::math::Vec3 off_xz{ball.position.x - home_head.x, 0.0f,
                                                ball.position.z - home_head.z};
                    const float d_xz = off_xz.length();
                    in_corridor = (d_xz <= 650.0f && std::abs(ball.position.y - e.home_pos.y) <= 220.0f);
                    if (in_corridor) {
                        const hb::math::Vec3 clamped =
                            (d_xz > 450.0f && d_xz > 1e-4f) ? (off_xz * (450.0f / d_xz)) : off_xz;
                        desired_pivot = {
                            home_head.x + clamped.x - head_offset_xz.x,
                            e.home_pos.y,
                            home_head.z + clamped.z - head_offset_xz.z,
                        };
                    }
                }

                // Ambush reveal gate: stay hidden & non-lethal until player crosses doorway trigger.
                if (e.bonk_requires_trigger && !e.bonk_revealed) {
                    bool triggered =
                        hit_hammer_chase_trigger ||
                        (e.bonk_trigger_on_call_hammer && hit_call_hammer_trigger);
                    if (!triggered && e.has_bonk_trigger_box) {
                        const float r = ball.radius;
                        triggered =
                            (ball.position.x >= e.bonk_trigger_min.x - r &&
                             ball.position.x <= e.bonk_trigger_max.x + r &&
                             ball.position.y >= e.bonk_trigger_min.y - r &&
                             ball.position.y <= e.bonk_trigger_max.y + r &&
                             ball.position.z >= e.bonk_trigger_min.z - r &&
                             ball.position.z <= e.bonk_trigger_max.z + r);
                    }
                    if (!triggered && !e.has_bonk_trigger_box && e.path_points.size() == 4 &&
                        in_corridor && corridor_bv >= 0.0f) {
                        triggered = true;
                    }
                    if (triggered && !ball.is_stunned) {
                        e.bonk_revealed = true;
                        e.sub_state = 0;
                        e.state_ticks = 0;
                        e.anim_angle = -0.05f;
                        e.prev_anim_angle = -0.05f;
                        e.world_rot = compute_entity_world_rot(e, -0.05f, 0.0f);
                        e.prev_world_rot = e.world_rot;
                        e.prev_position = e.position;
                        e.prev_scale = e.scale;
                        e.visual_recoil_ticks = 0;
                        e.prev_visual_scale_mult = 1.0f;
                        e.visual_scale_mult = 1.0f;
                        e.bonk_move_start = e.home_pos;
                        e.bonk_move_target = desired_pivot;
                        e.bonk_needs_retarget = false;
                        e.flag_up = in_corridor;
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "popup");
                    }
                    break;
                }

                // Phase-gated targeting: ONLY capture a new XZ target at the start of Raise (sub_state == 0).
                // XZ stays completely locked throughout Peak Hold (1), Slam (2), and Impact Hold (3).
                if (e.bonk_needs_retarget && e.sub_state == 0) {
                    e.bonk_move_start = e.position;
                    e.bonk_move_target = desired_pivot;
                    e.flag_up = in_corridor;
                    e.bonk_needs_retarget = false;
                }

                const hb::math::Vec3 head_pos = bonk_head_world_pos(e);
                const float head_dist = (ball.position - head_pos).length();
                if (e.sub_state == 3 && e.state_ticks == 1 && head_dist < 900.0f) {
                    trigger_visual_recoil(e);
                    push_event(out_events, GameEvent::Kind::BumperHit, "", 0, head_pos, "Thwomp");
                }
                if (e.cooldown_ticks == 0 && !ball.needs_respawn && head_dist <= (ball.radius + e.radius)) {
                    e.cooldown_ticks = 30;
                    trigger_visual_recoil(e);
                    const bool was_shrunk = ball.is_shrunk;
                    hb::physics::BallPhysics::trigger_shatter(ball, "SMASHED!", nullptr);
                    push_event(out_events, GameEvent::Kind::BumperHit, "", 0, head_pos, "Thwomp");
                    push_event(out_events, GameEvent::Kind::Shatter, "SMASHED!", 0, ball.position,
                               was_shrunk ? "BallBreakSmall" : "BallBreak");
                }
                break;
            }
            case DynamicEntityKind::Bridge: {
                if (e.is_spinner_bridge) {
                    if (e.sub_state == 2 && e.state_ticks == 1) {
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.home_pos, "BreakBridge");
                    }
                } else if (e.is_one_shot_drawbridge) {
                    if (e.sub_state == 0) {
                        const float dx = ball.position.x - e.position.x;
                        const float dy = ball.position.y - e.position.y;
                        const float dz = ball.position.z - e.position.z;
                        if (dx >= -280.0f && dx <= 120.0f &&
                            dy >= -60.0f && dy <= 320.0f &&
                            std::abs(dz) <= 140.0f) {
                            e.sub_state = 1;
                            e.state_ticks = 0;
                            push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "Trapdoor");
                        }
                    } else if (e.sub_state == 2 && e.state_ticks == kDrawbridgeOpenTicks) {
                        ++e.state_ticks;
                        push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "Thwomp");
                    }
                }
                break;
            }
            case DynamicEntityKind::Mace: {
                const hb::math::Vec3 head_pos = mace_head_world_pos(e);
                const float head_dist = (ball.position - head_pos).length();
                constexpr float kSlamImpactT =
                    kMaceRaiseDurSec + kMaceTopHoldSec + kMaceSlamDurSec;
                const float prev_tm = std::fmod(std::max(0.0f, e.prev_phase), kMaceCycleSec);
                const float curr_tm = std::fmod(std::max(0.0f, e.phase), kMaceCycleSec);
                if (prev_tm < kSlamImpactT && curr_tm >= kSlamImpactT && head_dist <= 1200.0f) {
                    push_event(out_events, GameEvent::Kind::BumperHit, "", 0, head_pos, "Thwomp");
                }
                if (e.cooldown_ticks == 0 && head_dist <= (ball.radius + e.radius)) {
                    e.cooldown_ticks = 30;
                    trigger_visual_recoil(e);
                    apply_radial_knockback(ball, head_pos, 5.2f, 2.6f, true);
                    push_event(out_events, GameEvent::Kind::BumperHit, "BONK!", 0, head_pos, "Thwomp");
                }
                break;
            }
            case DynamicEntityKind::DFloor:
                if (!e.is_border_only && e.state_ticks == kDFloorVisibleTicks && dist <= 900.0f) {
                    if (out_events != nullptr) {
                        out_events->push_back(GameEvent{
                            GameEvent::Kind::BumperHit, "", 0, e.position, 0.45f, "NeonFlicker"});
                    }
                }
                break;
            case DynamicEntityKind::Handsaw: {
                const hb::math::Quat inv_q{e.world_rot.w, -e.world_rot.x, -e.world_rot.y, -e.world_rot.z};
                const hb::math::Vec3 lp = inv_q.rotate(ball.position - e.position);
                const hb::math::Vec3 bmin{-4.5f, -132.0f, -34.0f};
                const hb::math::Vec3 bmax{7.5f, 66.0f, 32.0f};
                const hb::math::Vec3 closest{
                    std::clamp(lp.x, bmin.x, bmax.x),
                    std::clamp(lp.y, bmin.y, bmax.y),
                    std::clamp(lp.z, bmin.z, bmax.z),
                };
                const hb::math::Vec3 diff = lp - closest;
                const float d = diff.length();
                if (e.cooldown_ticks == 0 && d <= ball.radius + 3.5f) {
                    hb::math::Vec3 local_n;
                    if (d > 1e-4f) {
                        local_n = diff * (1.0f / d);
                    } else {
                        const float center_x = (bmin.x + bmax.x) * 0.5f;
                        local_n = {lp.x >= center_x ? 1.0f : -1.0f, 0.0f, 0.0f};
                    }
                    hb::math::Vec3 world_n = e.world_rot.rotate(local_n);
                    world_n.y = 0.0f;
                    world_n = world_n.normalized({1.0f, 0.0f, 0.0f});

                    hb::math::Vec3 v_horiz{ball.velocity.x, 0.0f, ball.velocity.z};
                    const float vn = v_horiz.dot(world_n);
                    const hb::math::Vec3 v_tan = v_horiz - world_n * vn;
                    const float out_vn = std::max(kHandsawMildBounceSpeed, -vn * 0.35f);
                    const hb::math::Vec3 v_new_h = v_tan * 0.65f + world_n * out_vn;
                    ball.velocity.x = v_new_h.x;
                    ball.velocity.z = v_new_h.z;

                    hb::physics::BallPhysics::apply_temporary_slow(
                        ball,
                        hb::physics::BallState::kSawSlowDurationTicks,
                        hb::physics::BallState::kSawSlowSpeedMult);
                    e.cooldown_ticks = kHandsawHitCooldownTicks;
                    trigger_visual_recoil(e);
                    if (out_events != nullptr) {
                        out_events->push_back(GameEvent{
                            GameEvent::Kind::BumperHit, "", 0, e.position, 0.65f, "SawCut"});
                    }
                }
                break;
            }
            case DynamicEntityKind::Sawblade:
                if (e.cooldown_ticks == 0 && !ball.needs_respawn &&
                    sawblade_disc_hits_sphere(e, ball.position, ball.radius)) {
                    e.cooldown_ticks = 30;
                    trigger_visual_recoil(e);
                    const bool was_shrunk = ball.is_shrunk;
                    hb::physics::BallPhysics::trigger_shatter(ball, "SLICED!", nullptr);
                    push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "SawCut");
                    push_event(out_events, GameEvent::Kind::Shatter, "SLICED!", 0, ball.position,
                               was_shrunk ? "BallBreakSmall" : "BallBreak");
                }
                break;
            case DynamicEntityKind::Chomper:
            case DynamicEntityKind::Windmill:
            case DynamicEntityKind::Pendulum:
            case DynamicEntityKind::BlockDawg:
                if (e.cooldown_ticks == 0 && dist <= (ball.radius + e.radius * 0.65f)) {
                    e.cooldown_ticks = 30;
                    const bool is_sharp = (e.kind == DynamicEntityKind::Sawblade ||
                                           e.kind == DynamicEntityKind::Chomper);
                    std::string sfx = "GearClank";
                    switch (e.kind) {
                        case DynamicEntityKind::Chomper: sfx = "Chomp"; break;
                        case DynamicEntityKind::Sawblade: sfx = "SawCut"; break;
                        case DynamicEntityKind::Bonk: sfx = "Thwomp"; break;
                        case DynamicEntityKind::BlockDawg: sfx = "DawgSmash"; break;
                        default: break;
                    }
                    apply_radial_knockback(ball, e.position, 4.2f, 2.2f, is_sharp);
                    trigger_visual_recoil(e);
                    push_event(out_events, GameEvent::Kind::BumperHit, "BONK!", 0, e.position, std::move(sfx));
                }
                break;
            case DynamicEntityKind::Trapdoor: {
                if (e.trapdoor_pop_spawner) {
                    break;  // Sky Race hatch triggers exclusively via E:TRAPPOP.
                }
                const float dx = std::abs(ball.position.x - e.aux_pos.x);
                const float dz = std::abs(ball.position.z - e.aux_pos.z);
                const float dy = ball.position.y - e.aux_pos.y;
                if (ball.on_ground && dx <= 48.0f && dz <= 48.0f &&
                    dy >= -6.0f && dy <= ball.radius + 4.0f) {
                    const float t_mod = std::fmod(std::max(0.0f, e.phase), kTrapdoorCycleSec);
                    if (t_mod < 1.70f) {
                        e.phase += (1.70f - t_mod);
                    }
                }
                break;
            }
            case DynamicEntityKind::PopCylinder: {
                if (e.position.y > e.pop_retracted_y + 0.5f) {
                    const float mesh_top =
                        e.has_local_bounds ? e.local_bounds_max.y : kPopCylinderMeshHeight;
                    const float top_y = e.position.y + mesh_top;
                    const float floor_y = e.pop_retracted_y + mesh_top - kPopCylinderFlushBias;
                    const float dx = ball.position.x - e.position.x;
                    const float dz = ball.position.z - e.position.z;
                    const float r_xz = std::hypot(dx, dz);
                    const float cyl_r = kPopCylinderMeshRadius;
                    if (r_xz <= cyl_r + ball.radius * 0.45f &&
                        ball.position.y - ball.radius < top_y &&
                        ball.position.y >= floor_y - ball.radius) {
                        ball.position.y = top_y + ball.radius;
                        ball.velocity.y =
                            std::max(ball.velocity.y, std::max(0.0f, e.velocity.y) + 1.2f);
                        ball.on_ground = (e.velocity.y <= 0.1f);
                        ball.dizzy_immunity_timer = std::max(ball.dizzy_immunity_timer, 25);
                    } else if (r_xz < cyl_r + ball.radius &&
                               ball.position.y < top_y + ball.radius * 0.35f &&
                               ball.position.y + ball.radius > floor_y) {
                        const float inv_r = (r_xz > 1e-4f) ? (1.0f / r_xz) : 0.0f;
                        const float nx = (r_xz > 1e-4f) ? (dx * inv_r) : 1.0f;
                        const float nz = (r_xz > 1e-4f) ? (dz * inv_r) : 0.0f;
                        const float target_r = cyl_r + ball.radius + 0.05f;
                        ball.position.x = e.position.x + nx * target_r;
                        ball.position.z = e.position.z + nz * target_r;
                        const float vn = ball.velocity.x * nx + ball.velocity.z * nz;
                        if (vn < 0.0f) {
                            ball.velocity.x -= 1.5f * vn * nx;
                            ball.velocity.z -= 1.5f * vn * nz;
                        }
                        if (e.cooldown_ticks == 0) {
                            e.cooldown_ticks = 12;
                            trigger_visual_recoil(e);
                            push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.position, "Bumper");
                        }
                    }
                }
                break;
            }
            case DynamicEntityKind::Fallout: {
                if (e.sub_state == 0 && !ball.is_stunned) {
                    const float horiz = std::hypot(ball.position.x - e.home_pos.x,
                                                   ball.position.z - e.home_pos.z);
                    const bool near_cutout =
                        (horiz <= kFalloutTriggerRadius &&
                         std::abs(ball.position.y - e.home_pos.y) <= 120.0f);
                    if (hit_alert_saw2 || near_cutout) {
                        e.sub_state = 1;
                        e.state_ticks = 0;
                    }
                }
                if (e.sub_state >= 2 && e.flag_up) {
                    e.flag_up = false;
                    push_event(out_events, GameEvent::Kind::BumperHit, "", 0, e.home_pos, "BreakBridge");
                }
                break;
            }
            case DynamicEntityKind::Judge: {
                const float target_yaw = std::atan2(ball.position.x - e.position.x,
                                                    ball.position.z - e.position.z);
                e.base_rot_rad.y += wrap_angle_delta(target_yaw - e.base_rot_rad.y) * 0.25f;
                e.world_rot = compute_entity_world_rot(e, e.anim_angle, e.anim_angle_secondary);
                break;
            }
            default:
                break;
        }

        if (!is_finite_vec(ball.velocity)) {
            ball.velocity = {};
        }
    }

    // Pairwise elastic collision between active Race 9 PipeBall chrome spheres (never stack/overlap).
    for (size_t i = 0; i < entities_.size(); ++i) {
        auto& a = entities_[i];
        if (!a.active || a.kind != DynamicEntityKind::PipeBall || (a.sub_state != 2 && a.sub_state != 3)) {
            continue;
        }
        for (size_t j = i + 1; j < entities_.size(); ++j) {
            auto& b = entities_[j];
            if (!b.active || b.kind != DynamicEntityKind::PipeBall || (b.sub_state != 2 && b.sub_state != 3)) {
                continue;
            }
            const hb::math::Vec3 delta = b.position - a.position;
            const float min_d = a.radius + b.radius;
            const float d2 = delta.length_sq();
            if (d2 >= min_d * min_d) {
                continue;
            }
            const float d = std::sqrt(std::max(d2, 1e-6f));
            const hb::math::Vec3 n =
                (d > 1e-3f) ? (delta * (1.0f / d)) : hb::math::Vec3{1.0f, 0.0f, 0.0f};
            const float overlap = (min_d - d) * 0.5f;
            if (!world.solid_triangles().empty()) {
                hb::math::Vec3 sep_a{-n.x * overlap, 0.0f, -n.z * overlap};
                hb::math::Vec3 sep_b{n.x * overlap, 0.0f, n.z * overlap};
                sweep_ai_ball_horizontal(world, a.position, sep_a, a.radius, 0.0f);
                sweep_ai_ball_horizontal(world, b.position, sep_b, b.radius, 0.0f);
            } else {
                a.position.x -= n.x * overlap;
                a.position.z -= n.z * overlap;
                b.position.x += n.x * overlap;
                b.position.z += n.z * overlap;
            }
            const float vn = (b.velocity.x - a.velocity.x) * n.x +
                             (b.velocity.z - a.velocity.z) * n.z;
            if (vn < 0.0f) {
                const float jimp = -0.92f * vn;
                a.velocity.x -= n.x * jimp;
                a.velocity.z -= n.z * jimp;
                b.velocity.x += n.x * jimp;
                b.velocity.z += n.z * jimp;
            }
        }
    }
}

void DynamicWorld::collect_render_items(float interp_alpha,
                                        std::vector<DynamicRenderItem>& out_items) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    size_t entity_idx = 0;
    for (const auto& e : entities_) {
        const size_t current_idx = entity_idx++;
        if (!e.active || e.primary_asset.empty()) {
            continue;
        }
        if (e.consumed &&
            (e.kind == DynamicEntityKind::Secret ||
             e.kind == DynamicEntityKind::SecretUnlock ||
             e.kind == DynamicEntityKind::TimeButton)) {
            continue;
        }
        if (e.kind == DynamicEntityKind::DFloor && !is_dfloor_visible(e)) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Bonk && e.bonk_requires_trigger && !e.bonk_revealed) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Bridge && e.is_spinner_bridge &&
            e.sub_state == 2 && e.position.y <= e.home_pos.y - kSplitBridgeMaxDropDepth + 1.0f) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Bridge && e.is_break_bridge && e.sub_state >= 2) {
            continue;
        }
        if (e.kind == DynamicEntityKind::Fallout && e.sub_state >= 2 &&
            e.position.y <= e.home_pos.y - kFalloutMaxDropDepth + 1.0f) {
            continue;
        }
        if (e.kind == DynamicEntityKind::BadBall && e.sub_state == 2) {
            continue;
        }
        if (e.kind == DynamicEntityKind::FollowBall && (e.sub_state == 0 || e.sub_state >= 3)) {
            continue;
        }
        if (e.kind == DynamicEntityKind::PipeBall && e.sub_state == 0) {
            continue;
        }

        const hb::math::Vec3 pos = hb::math::Vec3::lerp(e.prev_position, e.position, t);
        const float interp_phase = e.prev_phase + (e.phase - e.prev_phase) * t;
        const float s0 = e.prev_scale * e.prev_visual_scale_mult;
        const float s1 = e.scale * e.visual_scale_mult;
        const float interp_scale = s0 + (s1 - s0) * t;
        const hb::math::Quat interp_rot = hb::math::Quat::slerp(e.prev_world_rot, e.world_rot, t);
        const hb::math::Mat4 base_m = hb::math::Mat4::translate(pos) *
                                      ((e.kind == DynamicEntityKind::Gear || e.kind == DynamicEntityKind::BigGear)
                                           ? hb::math::Mat4::from_quat(entity_base_rotation_quat(e))
                                           : base_rotation_matrix(e.base_rot_rad));

        if (e.kind == DynamicEntityKind::BadBall ||
            e.kind == DynamicEntityKind::FollowBall ||
            e.kind == DynamicEntityKind::PipeBall) {
            const hb::math::Quat ball_rot = hb::math::Quat::slerp(e.prev_world_rot, e.roll_quat, t);
            const float vis_alpha = std::clamp(
                e.prev_ai_alpha + (e.ai_alpha - e.prev_ai_alpha) * t, 0.0f, 1.0f);
            const bool is_chrome = (e.kind == DynamicEntityKind::PipeBall);
            out_items.push_back(DynamicRenderItem{
                e.primary_asset,
                hb::math::Mat4::translate(pos) *
                    hb::math::Mat4::from_quat(ball_rot) *
                    hb::math::Mat4::scale(interp_scale),
                vis_alpha,
                false,
                {1.0f, 1.0f, 1.0f},
                false,
                {},
                {0.0f, 0.0f, 0.0f, 0.0f},
                is_chrome ? kChromeBallSpecIntensity : kEightBallSpecIntensity,
                is_chrome ? kChromeBallSpecPower : kEightBallSpecPower,
            });
            continue;
        }

        if (e.kind == DynamicEntityKind::Fan) {
            const hb::math::Mat4 fan_m =
                hb::math::Mat4::translate(pos) * hb::math::Mat4::from_quat(fan_facing_quat(e));
            // Static fan housing oriented to match wind direction
            out_items.push_back(DynamicRenderItem{
                e.primary_asset,
                fan_m * hb::math::Mat4::scale(interp_scale),
                1.0f,
                false,
                {1.0f, 1.0f, 1.0f},
                false,
                {},
            });
            // Spinning fan blades (shortest-path quaternion slerp around local X)
            const hb::math::Quat blade_rot = hb::math::Quat::slerp(
                hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, e.prev_anim_angle),
                hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, e.anim_angle),
                t);
            out_items.push_back(DynamicRenderItem{
                e.secondary_asset,
                fan_m * hb::math::Mat4::from_quat(blade_rot) * hb::math::Mat4::scale(interp_scale),
                1.0f,
                false,
                {1.0f, 1.0f, 1.0f},
                false,
                {},
            });
            continue;
        }

        if (e.kind == DynamicEntityKind::MouseTrap) {
            out_items.push_back(DynamicRenderItem{
                "Levels/MouseTrap.MESHWORLD#base",
                base_m * hb::math::Mat4::scale(interp_scale),
                1.0f,
                false,
                {1.0f, 1.0f, 1.0f},
                false,
                {},
            });
            const hb::math::Quat bar_rot = hb::math::Quat::slerp(
                hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, e.prev_anim_angle),
                hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, e.anim_angle),
                t);
            const hb::math::Mat4 bar_pivot =
                hb::math::Mat4::translate({0.0f, 33.5f, 0.0f}) *
                hb::math::Mat4::from_quat(bar_rot) *
                hb::math::Mat4::translate({0.0f, -33.5f, 0.0f});
            out_items.push_back(DynamicRenderItem{
                "Levels/MouseTrap.MESHWORLD#bar",
                base_m * bar_pivot * hb::math::Mat4::scale(interp_scale),
                1.0f,
                false,
                {1.0f, 1.0f, 1.0f},
                false,
                {},
            });
            continue;
        }

        if (e.kind == DynamicEntityKind::GlassBonus) {
            const std::string& asset = e.consumed ? e.secondary_asset : e.primary_asset;
            out_items.push_back(DynamicRenderItem{
                asset,
                hb::math::Mat4::translate(pos) *
                    hb::math::Mat4::from_quat(interp_rot) *
                    hb::math::Mat4::scale(interp_scale),
                e.consumed ? 0.85f : 0.78f,
                !e.consumed,
                {1.0f, 1.0f, 1.0f},
                false,
                {},
            });
            continue;
        }

        if (e.kind == DynamicEntityKind::NeonPlatform) {
            hb::math::Vec3 render_pos = pos;
            if (e.sub_state == 2 || render_pos.y <= e.aux_pos.y + 4.0f) {
                render_pos.y += kNeonPlatformRenderBottomBias;
            }
            hb::math::Mat4 np_scale = hb::math::Mat4::identity();
            const float np_s = e.prev_scale + (e.scale - e.prev_scale) * t;
            const float r_scale = np_s * kNeonPlatformRenderRadiusScale;
            np_scale.at(0, 0) = r_scale;
            np_scale.at(1, 1) = np_s;
            np_scale.at(2, 2) = r_scale;
            out_items.push_back(DynamicRenderItem{
                e.primary_asset,
                hb::math::Mat4::translate(render_pos) * base_rotation_matrix(e.base_rot_rad) * np_scale,
                1.0f,
                false,
                {1.0f, 1.0f, 1.0f},
                false,
                {},
            });
            continue;
        }

        hb::math::Vec3 render_pos = pos;
        // Micro-offset overlapping gears visually along local spin axis to prevent Z-fighting
        // without altering physics positions.
        if (e.kind == DynamicEntityKind::Gear || e.kind == DynamicEntityKind::BigGear) {
            const float axis_bias = static_cast<float>(static_cast<int>(current_idx % 7U) - 3) * 0.45f;
            render_pos += gear_axle_world_dir(e) * axis_bias;
        } else if (e.kind == DynamicEntityKind::Handsaw) {
            // Purely cosmetic high-frequency cut vibration (zero collision effect).
            const float vib = std::sin(interp_phase * 95.0f) * 0.75f *
                              std::abs(std::cos(interp_phase * kHandsawStrokeFreq));
            render_pos += interp_rot.rotate({1.0f, 0.0f, 0.0f}) * vib;
        } else if (e.kind == DynamicEntityKind::Sawblade) {
            // Purely cosmetic subtle blade hum vibration (zero collision effect).
            const float vib = std::sin(interp_phase * 110.0f) * 0.55f;
            render_pos += interp_rot.rotate({1.0f, 0.0f, 0.0f}) * vib;
        }

        DynamicRenderItem render_item{
            e.primary_asset,
            hb::math::Mat4::translate(render_pos) *
                hb::math::Mat4::from_quat(interp_rot) *
                hb::math::Mat4::scale(interp_scale),
            1.0f,
            false,
            {1.0f, 1.0f, 1.0f},
            false,
            {},
        };
        const bool recolor_bridge =
            (e.kind == DynamicEntityKind::Bridge && !e.is_spinner_bridge &&
             contains(to_upper(e.primary_asset), "LEVEL2-BRIDGE"));
        const bool recolor_tipper =
            (e.kind == DynamicEntityKind::Tipper &&
             contains(to_upper(e.primary_asset), "LEVEL3-TIPPER") &&
             level_stem_upper_ != "LEVEL3");
        if (recolor_bridge || recolor_tipper) {
            render_item.theme_color = race_theme_color_;
            render_item.use_theme_recolor = true;
            render_item.override_texture = race_checker_texture_;
        }
        if (e.kind == DynamicEntityKind::Wavy) {
            const float interp_phase = e.prev_phase + (e.phase - e.prev_phase) * t;
            const float min_z = e.has_local_bounds ? e.local_bounds_min.z : -700.0f;
            const float max_z = e.has_local_bounds ? e.local_bounds_max.z : 0.0f;
            const float inv_len = 1.0f / std::max(1.0f, max_z - min_z);
            render_item.wave_params = {kWavyAmplitude, interp_phase, max_z, inv_len};
        }
        out_items.push_back(std::move(render_item));
    }
}

void DynamicWorld::collect_ai_ball_poses(float interp_alpha,
                                         std::vector<AiBallShadowSample>& out_poses) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    for (const auto& e : entities_) {
        if (!e.active) {
            continue;
        }
        if (e.kind == DynamicEntityKind::BadBall) {
            if (e.sub_state == 2) {
                continue;
            }
        } else if (e.kind == DynamicEntityKind::FollowBall) {
            if (e.sub_state == 0 || e.sub_state >= 3) {
                continue;
            }
        } else if (e.kind == DynamicEntityKind::PipeBall) {
            if (!(e.sub_state >= 2 ||
                  (e.sub_state == 1 && e.position.y > e.home_pos.y + 60.0f))) {
                continue;
            }
        } else {
            continue;
        }
        const hb::math::Vec3 pos = hb::math::Vec3::lerp(e.prev_position, e.position, t);
        const float s0 = e.prev_scale * e.prev_visual_scale_mult;
        const float s1 = e.scale * e.visual_scale_mult;
        const float interp_scale = s0 + (s1 - s0) * t;
        const float vis_alpha = std::clamp(
            e.prev_ai_alpha + (e.ai_alpha - e.prev_ai_alpha) * t, 0.0f, 1.0f);
        if (vis_alpha <= 0.05f) {
            continue;
        }
        out_poses.push_back(AiBallShadowSample{
            pos,
            kBadBallMeshBaseRadius * interp_scale,
            vis_alpha,
        });
    }
}

}  // namespace hb::game
