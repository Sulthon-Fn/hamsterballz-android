#include "camera/FollowCamera.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>

namespace hb::camera {

namespace {

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

/** Catmull-Rom cubic evaluation matching Spline_EvalCubic (0x00467B40) polynomial form. */
float catmull_rom(float p0, float p1, float p2, float p3, float u) {
    const float u2 = u * u;
    const float u3 = u2 * u;
    return 0.5f * ((2.0f * p1) +
                   (-p0 + p2) * u +
                   (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * u2 +
                   (-p0 + 3.0f * p1 - 3.0f * p2 + p3) * u3);
}

}  // namespace

float FollowCamera::lookup_race_cam_angle(const std::string& level_filename) {
    // Board_ctor (0x00419030) initializes board+0x29BC to 135.0 deg (0x43070000) for ALL races.
    // Note: RaceData.xml <CAM> is stored at board+0x299C ("CamStart") for the initial CameraLocus
    // spline parameter (Level_InitScene 0x0040B090), NOT the orbital camera yaw angle.
    const std::string low = to_lower(level_filename);
    if (low.find("arena") != std::string::npos) {
        return kArenaOrbitAngleRad;
    }
    return kDefaultRaceOrbitAngleRad;
}

void FollowCamera::configure_for_world(const hb::core::MeshWorld& world,
                                       const std::string& level_filename_hint) {
    locus_points_.clear();
    locus_param_ = 0.0f;
    locus_initialized_ = false;
    locus_offset_ = {};
    look_ahead_offset_ = {};
    base_target_ = {};
    target_initialized_ = false;
    shake_amplitude_ = 0.0f;
    mode_ = FollowMode::RaceFollow;

    orbit_angle_ = lookup_race_cam_angle(level_filename_hint);
    orbit_dist_ = kRaceOrbitDist;
    tilt_y_ = kDefaultTiltY;

    // Look for Arena CAMERALOOKAT refpoint (CameraLookAt 0x00413280).
    for (const auto& rp : world.ref_points) {
        if (to_lower(rp.name).find("cameralookat") != std::string::npos) {
            mode_ = FollowMode::ArenaFixed;
            orbit_angle_ = kArenaOrbitAngleRad;
            orbit_dist_ = kArenaOrbitDist;
            target_ = hb::math::Vec3(rp.position);
            recompute_eye();
            break;
        }
    }

    // Load CameraLocus spline if present in Section 2 splines.
    for (const auto& sp : world.splines) {
        if (to_lower(sp.name).find("cameralocus") != std::string::npos && sp.points.size() >= 2) {
            locus_points_.reserve(sp.points.size());
            for (const auto& pt : sp.points) {
                locus_points_.emplace_back(pt);
            }
            break;
        }
    }
}

void FollowCamera::set_orbit(float angle_rad, float distance) {
    orbit_angle_ = angle_rad;
    orbit_dist_ = std::max(distance, 80.0f);
    recompute_eye();
}

void FollowCamera::snap_to(const hb::math::Vec3& focus_pos) {
    if (mode_ == FollowMode::ArenaFixed) {
        recompute_eye();
        return;
    }
    base_target_ = focus_pos;
    look_ahead_offset_ = {};
    target_initialized_ = true;
    target_ = focus_pos;
    locus_offset_ = {};
    if (has_camera_locus()) {
        advance_locus_param(focus_pos, true);
        locus_initialized_ = true;
    }
    recompute_eye();
}

void FollowCamera::hold_at(const hb::math::Vec3& focus_pos, float dt_seconds) {
    if (mode_ == FollowMode::ArenaFixed) {
        recompute_eye();
        return;
    }
    const float dt = std::clamp(dt_seconds, 0.0f, 0.1f);
    base_target_ = focus_pos;
    look_ahead_offset_ = {};
    locus_offset_ = {};
    target_initialized_ = true;
    target_ = focus_pos;

    if (shake_amplitude_ > 0.05f && dt > 0.0f) {
        shake_phase_ += dt * 65.0f;
        target_ += hb::math::Vec3{
            std::sin(shake_phase_ * 1.7f) * shake_amplitude_,
            std::cos(shake_phase_ * 2.3f) * shake_amplitude_ * 0.5f,
            std::sin(shake_phase_ * 1.3f + 1.1f) * shake_amplitude_,
        };
        shake_amplitude_ *= std::exp(-kShakeDecayRate * dt);
    } else if (shake_amplitude_ <= 0.05f) {
        shake_amplitude_ = 0.0f;
    }

    recompute_eye();
}

void FollowCamera::add_shake(float amplitude) {
    shake_amplitude_ = std::max(shake_amplitude_, std::clamp(amplitude, 0.0f, 120.0f));
}

hb::math::Vec3 FollowCamera::evaluate_locus_spline(float t) const {
    if (locus_points_.empty()) {
        return {};
    }
    if (locus_points_.size() == 1) {
        return locus_points_.front();
    }

    const int n = static_cast<int>(locus_points_.size());
    const float clamped = std::clamp(t, 0.0f, static_cast<float>(n - 1));
    int seg = static_cast<int>(std::floor(clamped));
    if (seg >= n - 1) {
        seg = n - 2;
    }
    const float u = clamped - static_cast<float>(seg);

    const auto& p0 = locus_points_[static_cast<size_t>(std::max(0, seg - 1))];
    const auto& p1 = locus_points_[static_cast<size_t>(seg)];
    const auto& p2 = locus_points_[static_cast<size_t>(std::min(n - 1, seg + 1))];
    const auto& p3 = locus_points_[static_cast<size_t>(std::min(n - 1, seg + 2))];

    return {
        catmull_rom(p0.x, p1.x, p2.x, p3.x, u),
        catmull_rom(p0.y, p1.y, p2.y, p3.y, u),
        catmull_rom(p0.z, p1.z, p2.z, p3.z, u),
    };
}

void FollowCamera::advance_locus_param(const hb::math::Vec3& target_pos,
                                       bool global_init,
                                       bool use_3d_dist) {
    if (!has_camera_locus()) {
        return;
    }

    const float max_t = static_cast<float>(locus_points_.size() - 1);

    auto dist_sq = [&](const hb::math::Vec3& pt) -> float {
        const float dx = pt.x - target_pos.x;
        const float dz = pt.z - target_pos.z;
        if (use_3d_dist) {
            const float dy = pt.y - target_pos.y;
            return dx * dx + dy * dy + dz * dz;
        }
        return dx * dx + dz * dz;
    };

    if (global_init) {
        // Coarse global search across the entire spline on first frame (Gear_AdvanceAlongPath init)
        float best_t = 0.0f;
        float best_d2 = std::numeric_limits<float>::max();
        const int samples = static_cast<int>(locus_points_.size()) * 16;
        for (int i = 0; i <= samples; ++i) {
            const float cand_t = (max_t * static_cast<float>(i)) / static_cast<float>(samples);
            const hb::math::Vec3 pt = evaluate_locus_spline(cand_t);
            const float d2 = dist_sq(pt);
            if (d2 < best_d2) {
                best_d2 = d2;
                best_t = cand_t;
            }
        }
        locus_param_ = best_t;
    }

    // 8-sample local gradient descent around locus_param_ (Gear_AdvanceAlongPath 0x00418930)
    constexpr float kOffsets[8] = {-0.001f, 0.001f, -0.01f, 0.01f, -0.05f, 0.05f, -0.2f, 0.2f};
    const int iters = global_init ? 16 : 2;
    for (int it = 0; it < iters; ++it) {
        const hb::math::Vec3 cur_pt = evaluate_locus_spline(locus_param_);
        float best_t = locus_param_;
        float best_d2 = dist_sq(cur_pt);
        for (float off : kOffsets) {
            const float cand_t = std::clamp(locus_param_ + off, 0.0f, max_t);
            const hb::math::Vec3 pt = evaluate_locus_spline(cand_t);
            const float d2 = dist_sq(pt);
            if (d2 < best_d2) {
                best_d2 = d2;
                best_t = cand_t;
            }
        }
        if (best_t == locus_param_) {
            break;
        }
        locus_param_ = best_t;
    }
}

void FollowCamera::update(const hb::math::Vec3& ball_display_pos,
                          float dt_seconds,
                          const hb::math::Vec3& ball_velocity,
                          const hb::math::Vec3& gravity_up) {
    if (mode_ == FollowMode::ArenaFixed) {
        recompute_eye();
        return;
    }
    if (!std::isfinite(ball_display_pos.x) || !std::isfinite(ball_display_pos.y) ||
        !std::isfinite(ball_display_pos.z) || !std::isfinite(dt_seconds)) {
        return;
    }

    const float dt = std::clamp(dt_seconds, 0.0f, 0.1f);
    if (!target_initialized_) {
        base_target_ = ball_display_pos;
        target_ = ball_display_pos;
        target_initialized_ = true;
        recompute_eye();
        if (dt <= 0.0f) {
            return;
        }
    }
    if (dt <= 0.0f) {
        return;
    }

    // 1. Framerate-independent exponential chase with hard max lag leash
    const float alpha_xz = 1.0f - std::exp(-kChaseStiffnessXZ * dt);
    const float alpha_y = 1.0f - std::exp(-kChaseStiffnessY * dt);
    base_target_.x += (ball_display_pos.x - base_target_.x) * alpha_xz;
    base_target_.y += (ball_display_pos.y - base_target_.y) * alpha_y;
    base_target_.z += (ball_display_pos.z - base_target_.z) * alpha_xz;

    const hb::math::Vec3 lag = base_target_ - ball_display_pos;
    const float lag_dist = lag.length();
    if (lag_dist > kMaxLagDistance) {
        base_target_ = ball_display_pos + lag * (kMaxLagDistance / lag_dist);
    }

    // 2. Subtle velocity look-ahead on the active gravity plane
    const hb::math::Vec3 up = gravity_up.normalized({0.0f, 1.0f, 0.0f});
    const bool tilted = (up.y < 0.9f);
    const hb::math::Vec3 safe_vel =
        (std::isfinite(ball_velocity.x) && std::isfinite(ball_velocity.y) && std::isfinite(ball_velocity.z))
            ? ball_velocity
            : hb::math::Vec3{};
    const hb::math::Vec3 vel_plane = safe_vel - up * safe_vel.dot(up);
    hb::math::Vec3 desired_la = vel_plane * kLookAheadScale;
    const float la_dist = desired_la.length();
    if (la_dist > kMaxLookAhead) {
        desired_la = desired_la * (kMaxLookAhead / la_dist);
    }
    const float alpha_la = 1.0f - std::exp(-kLookAheadStiffness * dt);
    look_ahead_offset_ += (desired_la - look_ahead_offset_) * alpha_la;

    // 3. Gentle, capped CameraLocus spline bias (relaxed when turning/moving fast)
    hb::math::Vec3 desired_offset{};
    if (has_camera_locus()) {
        advance_locus_param(ball_display_pos, !locus_initialized_, tilted);
        locus_initialized_ = true;

        const hb::math::Vec3 rail_pt = evaluate_locus_spline(locus_param_);
        hb::math::Vec3 to_rail{};
        if (tilted) {
            const hb::math::Vec3 delta = rail_pt - ball_display_pos;
            to_rail = delta - up * delta.dot(up);
        } else {
            to_rail = {rail_pt.x - ball_display_pos.x, 0.0f, rail_pt.z - ball_display_pos.z};
        }
        const float dist = to_rail.length();
        if (dist > kPathMaxOffset) {
            to_rail = to_rail * (kPathMaxOffset / dist);
        }
        desired_offset = to_rail * kRailBiasWeight;
        const float bias_dist = desired_offset.length();
        if (bias_dist > kMaxRailBias) {
            desired_offset = desired_offset * (kMaxRailBias / bias_dist);
        }
        const float speed_plane = vel_plane.length();
        const float turn_relax = 1.0f / (1.0f + speed_plane * 0.25f);
        desired_offset *= turn_relax;
    }

    const float alpha_rail = 1.0f - std::exp(-4.0f * dt);
    locus_offset_ += (desired_offset - locus_offset_) * alpha_rail;
    target_ = base_target_ + look_ahead_offset_ + locus_offset_;

    // Framerate-independent camera shake decay
    if (shake_amplitude_ > 0.05f) {
        shake_phase_ += dt * 65.0f;
        const hb::math::Vec3 shake_vec{
            std::sin(shake_phase_ * 1.7f) * shake_amplitude_,
            std::cos(shake_phase_ * 2.3f) * shake_amplitude_ * 0.5f,
            std::sin(shake_phase_ * 1.3f + 1.1f) * shake_amplitude_,
        };
        target_ += shake_vec;
        shake_amplitude_ *= std::exp(-kShakeDecayRate * dt);
    } else {
        shake_amplitude_ = 0.0f;
    }

    // 4. Framerate-independent eye smoothing toward desired orbital offset
    const hb::math::Vec3 orbit_dir =
        hb::math::Vec3{std::sin(orbit_angle_), tilt_y_, std::cos(orbit_angle_)}.normalized(
            {0.7071f, 0.7071f, -0.7071f});
    const hb::math::Vec3 desired_eye = target_ + orbit_dir * orbit_dist_;
    const float alpha_eye = 1.0f - std::exp(-kEyeSmoothStiffness * dt);
    eye_ += (desired_eye - eye_) * alpha_eye;
}

void FollowCamera::recompute_eye() {
    // Scene_SetCamera (0x00419FA0) Mode 5: orbit_dir = normalize(sin(angle), 0.9, cos(angle))
    const hb::math::Vec3 orbit_dir =
        hb::math::Vec3{std::sin(orbit_angle_), tilt_y_, std::cos(orbit_angle_)}.normalized(
            {0.7071f, 0.7071f, -0.7071f});
    eye_ = target_ + orbit_dir * orbit_dist_;
}

hb::math::Vec3 FollowCamera::forward_vector() const {
    return (target_ - eye_).normalized({0.0f, 0.0f, 1.0f});
}

hb::math::Vec3 FollowCamera::right_vector() const {
    const hb::math::Vec3 up{0.0f, 1.0f, 0.0f};
    return up.cross(forward_vector()).normalized({1.0f, 0.0f, 0.0f});
}

hb::math::Mat4 FollowCamera::view_matrix() const {
    return hb::math::Mat4::look_at_lh(eye_, target_, {0.0f, 1.0f, 0.0f});
}

hb::math::Mat4 FollowCamera::proj_matrix(float aspect) const {
    return hb::math::Mat4::perspective_lh_gl(kFovYDeg * hb::math::kDegToRad, aspect,
                                             kNearPlane, kFarPlane);
}

}  // namespace hb::camera
