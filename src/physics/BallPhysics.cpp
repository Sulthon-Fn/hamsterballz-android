#include "physics/BallPhysics.hpp"

#include <algorithm>
#include <cmath>

namespace hb::physics {

namespace {

float wrap_angle_pi(float a) {
    while (a > hb::math::kPi) {
        a -= 2.0f * hb::math::kPi;
    }
    while (a < -hb::math::kPi) {
        a += 2.0f * hb::math::kPi;
    }
    return a;
}

hb::math::Quat quat_conjugate(const hb::math::Quat& q) {
    return {q.w, -q.x, -q.y, -q.z};
}

hb::math::Quat quat_align_y_to_up(const hb::math::Vec3& up) {
    const hb::math::Vec3 default_up{0.0f, 1.0f, 0.0f};
    const float d = std::clamp(default_up.dot(up), -1.0f, 1.0f);
    if (d > 0.9999f) {
        return hb::math::Quat::identity();
    }
    if (d < -0.9999f) {
        return hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, hb::math::kPi);
    }
    const hb::math::Vec3 axis = default_up.cross(up).normalized();
    return hb::math::Quat::from_axis_angle(axis, std::acos(d));
}

hb::math::Vec3 slerp_unit_vec(const hb::math::Vec3& a_in, const hb::math::Vec3& b_in, float t_in) {
    const float t = std::clamp(t_in, 0.0f, 1.0f);
    const hb::math::Vec3 a = a_in.normalized({0.0f, 1.0f, 0.0f});
    const hb::math::Vec3 b = b_in.normalized({0.0f, 1.0f, 0.0f});
    const float d = std::clamp(a.dot(b), -1.0f, 1.0f);
    if (d > 0.9999f) {
        return hb::math::Vec3::lerp(a, b, t).normalized(b);
    }
    if (d < -0.9999f) {
        const hb::math::Vec3 ortho_ref = (std::abs(a.x) < 0.8f)
            ? hb::math::Vec3{1.0f, 0.0f, 0.0f}
            : hb::math::Vec3{0.0f, 0.0f, 1.0f};
        const hb::math::Vec3 axis = a.cross(ortho_ref).normalized({1.0f, 0.0f, 0.0f});
        return hb::math::Quat::from_axis_angle(axis, hb::math::kPi * t).rotate(a).normalized(b);
    }
    const float theta = std::acos(d);
    const float sin_theta = std::sin(theta);
    const float inv_sin = 1.0f / std::max(sin_theta, 1e-6f);
    const float wa = std::sin((1.0f - t) * theta) * inv_sin;
    const float wb = std::sin(t * theta) * inv_sin;
    return (a * wa + b * wb).normalized(b);
}

hb::math::Vec3 up_for_gravity_plane(GravityPlane plane) {
    switch (plane) {
        case GravityPlane::StandardY:
            return {0.0f, 1.0f, 0.0f};
        case GravityPlane::TiltedX:
            return {1.0f, 0.0f, 0.0f};
        case GravityPlane::PlaneZ:
            return {0.0f, 0.0f, -1.0f};
    }
    return {0.0f, 1.0f, 0.0f};
}

float compute_facing_yaw(GravityPlane plane, const hb::math::Vec3& v) {
    // Hamster-*.MESH local nose faces (0, 0, -1).
    // Mat4::rotate_y(yaw) maps (0, 0, -1) -> (-sin(yaw), 0, -cos(yaw)).
    // Transform v into plane-local space so all 3 gravity planes face +v consistently.
    const hb::math::Vec3 up = up_for_gravity_plane(plane);
    const hb::math::Vec3 v_local = quat_conjugate(quat_align_y_to_up(up)).rotate(v);
    return std::atan2(-v_local.x, -v_local.z);
}

}  // namespace

hb::math::Vec3 BallState::gravity_dir() const {
    switch (gravity_plane) {
        case GravityPlane::StandardY:
            return {0.0f, -1.0f, 0.0f};
        case GravityPlane::TiltedX:
            return {-1.0f, 0.0f, 0.0f};
        case GravityPlane::PlaneZ:
            return {0.0f, 0.0f, 1.0f};
    }
    return {0.0f, -1.0f, 0.0f};
}

hb::math::Vec3 BallState::interpolated_up_dir(float interp_alpha) const {
    if (tick_count == 0 && (visual_up - prev_visual_up).length_sq() < 1e-8f) {
        return up_dir();
    }
    return slerp_unit_vec(prev_visual_up, visual_up, interp_alpha);
}

void BallState::sync_render_prev_to_curr(bool snap_visual_smoothers) noexcept {
    prev_position = position;
    prev_display_pos = display_pos;
    prev_sphere_rotation = sphere_rotation;
    prev_alpha = alpha;
    prev_hamster_yaw = hamster_yaw;
    prev_hamster_pitch = hamster_pitch;
    prev_hamster_bank = hamster_bank;
    prev_hamster_bob = hamster_bob;
    prev_landing_squash = landing_squash;
    prev_dizzy_halo_angle = dizzy_halo_angle;
    prev_victory_anim_time = victory_anim_time;
    prev_star_orbit_angle = star_orbit_angle;
    prev_star_orbit_time = star_orbit_time;
    if (snap_visual_smoothers) {
        visual_scale = mesh_scale();
        prev_visual_scale = visual_scale;
        visual_up = up_dir();
        prev_visual_up = visual_up;
    } else {
        prev_visual_scale = visual_scale;
        prev_visual_up = visual_up;
    }
}

hb::math::Mat4 make_squash_matrix(const hb::math::Vec3& up, float squash) {
    if (std::abs(squash) < 1e-4f) {
        return hb::math::Mat4::identity();
    }
    const float sy = std::clamp(1.0f - squash, 0.78f, 1.12f);
    const float sxz = 1.0f / std::sqrt(sy);  // volume-preserving squash & stretch
    const hb::math::Quat align = quat_align_y_to_up(up);
    hb::math::Mat4 s = hb::math::Mat4::identity();
    s.at(0, 0) = sxz;
    s.at(1, 1) = sy;
    s.at(2, 2) = sxz;
    return hb::math::Mat4::from_quat(align) * s * hb::math::Mat4::from_quat(quat_conjugate(align));
}

hb::math::Mat4 BallState::sphere_model_matrix(float interp_alpha) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const hb::math::Vec3 pos = interpolated_position(t);
    const hb::math::Quat rot = interpolated_sphere_rotation(t);
    const float sq = prev_landing_squash + (landing_squash - prev_landing_squash) * t;
    const hb::math::Vec3 up = interpolated_up_dir(t);
    const float sc = interpolated_scale(t);
    const float vis_r = sc * kMeshBaseRadius;
    const hb::math::Vec3 shift = up * (-sq * vis_r * 0.45f);
    return hb::math::Mat4::translate(pos + shift) *
           make_squash_matrix(up, sq) *
           hb::math::Mat4::from_quat(rot) *
           hb::math::Mat4::scale(sc);
}

hb::math::Mat4 BallState::glare_model_matrix(float interp_alpha) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const hb::math::Vec3 pos = interpolated_position(t);
    const float sq = prev_landing_squash + (landing_squash - prev_landing_squash) * t;
    const hb::math::Vec3 up = interpolated_up_dir(t);
    const float sc = interpolated_scale(t);
    const float vis_r = sc * kMeshBaseRadius;
    const hb::math::Vec3 shift = up * (-sq * vis_r * 0.45f);
    return hb::math::Mat4::translate(pos + shift) *
           make_squash_matrix(up, sq) *
           hb::math::Mat4::from_quat(quat_align_y_to_up(up)) *
           hb::math::Mat4::scale(sc);
}

hb::math::Mat4 BallState::hamster_model_matrix(float interp_alpha) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const hb::math::Vec3 up = interpolated_up_dir(t);
    const float sc = interpolated_scale(t);
    const float vis_r = sc * kMeshBaseRadius;
    hb::math::Vec3 pos = interpolated_position(t);
    float yaw = wrap_angle_pi(prev_hamster_yaw + wrap_angle_pi(hamster_yaw - prev_hamster_yaw) * t);
    const float pitch = prev_hamster_pitch + (hamster_pitch - prev_hamster_pitch) * t;
    const float bank = prev_hamster_bank + (hamster_bank - prev_hamster_bank) * t;
    const float bob = prev_hamster_bob + (hamster_bob - prev_hamster_bob) * t;
    const float sq = prev_landing_squash + (landing_squash - prev_landing_squash) * t;
    if (goal_reached) {
        const float vtime = prev_victory_anim_time + (victory_anim_time - prev_victory_anim_time) * t;
        pos += up * (std::abs(std::sin(vtime * 7.0f)) * 5.0f * sc);
        yaw = wrap_angle_pi(yaw + vtime * 2.5f);
    } else {
        pos += up * ((bob * sc) - sq * vis_r * 0.45f);
    }
    const hb::math::Mat4 align_up = hb::math::Mat4::from_quat(quat_align_y_to_up(up));
    return hb::math::Mat4::translate(pos) *
           align_up *
           hb::math::Mat4::rotate_y(yaw) *
           hb::math::Mat4::rotate_z(bank) *
           hb::math::Mat4::rotate_x(pitch) *
           hb::math::Mat4::scale(sc);
}

hb::math::Mat4 BallState::dizzy_halo_model_matrix(float interp_alpha) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const hb::math::Vec3 up = interpolated_up_dir(t);
    const float sc = interpolated_scale(t);
    const float vis_r = sc * kMeshBaseRadius;
    const hb::math::Vec3 pos = interpolated_position(t) + up * (vis_r * 1.18f);
    const float halo_ang = wrap_angle_pi(
        prev_dizzy_halo_angle + wrap_angle_pi(dizzy_halo_angle - prev_dizzy_halo_angle) * t);
    const hb::math::Mat4 align_up = hb::math::Mat4::from_quat(quat_align_y_to_up(up));
    return hb::math::Mat4::translate(pos) *
           align_up *
           hb::math::Mat4::rotate_y(halo_ang) *
           hb::math::Mat4::scale(sc * 0.65f);
}

hb::math::Mat4 BallState::shatter_half_model_matrix(int half_index, float interp_alpha) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const float span = static_cast<float>(kShatterHoldTicks);
    const float ticks_f = std::max(0.0f, static_cast<float>(shatter_fx_ticks) + (1.0f - t));
    const float progress = std::clamp(1.0f - ticks_f / span, 0.0f, 1.0f);
    const float spread = std::min(1.0f, progress * 1.6f);
    const hb::math::Vec3 offset = (half_index == 0)
        ? hb::math::Vec3{24.0f, 30.0f, 14.0f} * spread
        : hb::math::Vec3{-24.0f, -12.0f, -14.0f} * spread;
    const float rot_z = (half_index == 0 ? 1.0f : -1.0f) * spread * 1.8f;
    return hb::math::Mat4::translate(shatter_origin + offset) *
           hb::math::Mat4::rotate_z(rot_z) *
           hb::math::Mat4::scale(interpolated_scale(t));
}

float BallState::shatter_fx_alpha(float interp_alpha) const noexcept {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const float ticks_f = std::max(0.0f, static_cast<float>(shatter_fx_ticks) + (1.0f - t));
    return std::clamp(ticks_f / static_cast<float>(kShatterHoldTicks), 0.0f, 1.0f);
}

std::vector<OrbitingStarPose> BallState::compute_orbiting_stars(float interp_alpha) const {
    if (!orbit_stars_active()) {
        return {};
    }

    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const float angle = prev_star_orbit_angle + (star_orbit_angle - prev_star_orbit_angle) * t;
    const float time = prev_star_orbit_time + (star_orbit_time - prev_star_orbit_time) * t;

    const int32_t rem = std::max({star_orbit_ticks, show_stars ? stun_timer : 0, impact_count});
    const int32_t dur = std::max(star_orbit_duration, std::max(rem, 1));
    const int32_t elapsed = std::max(0, dur - rem);

    const float t_in = std::clamp(
        (static_cast<float>(elapsed) + t) / static_cast<float>(kStarScaleInTicks), 0.0f, 1.0f);
    const float ease_in = 1.0f - (1.0f - t_in) * (1.0f - t_in);

    const float t_out = std::clamp(
        (static_cast<float>(rem) - (1.0f - t)) / static_cast<float>(kStarScaleOutTicks), 0.0f, 1.0f);
    const float ease_out = t_out * t_out * (3.0f - 2.0f * t_out);

    const float env = std::clamp(ease_in * ease_out, 0.0f, 1.0f);

    const hb::math::Vec3 up = interpolated_up_dir(t);
    const hb::math::Quat q_up = quat_align_y_to_up(up);
    const hb::math::Vec3 right = q_up.rotate({1.0f, 0.0f, 0.0f}).normalized({1.0f, 0.0f, 0.0f});
    const hb::math::Vec3 fwd = q_up.rotate({0.0f, 0.0f, 1.0f}).normalized({0.0f, 0.0f, 1.0f});

    const hb::math::Vec3 center = interpolated_position(t);
    const float sc = interpolated_scale(t);
    const float vis_r = sc * kMeshBaseRadius;
    const float orbit_radius = vis_r * 1.18f * (0.65f + 0.35f * ease_in);
    const float base_height = vis_r * 1.12f;
    const float bob_amp = vis_r * 0.12f;
    const float star_scale = sc * env;

    std::vector<OrbitingStarPose> out;
    out.reserve(static_cast<size_t>(kOrbitStarCount));
    const float step = (2.0f * hb::math::kPi) / static_cast<float>(kOrbitStarCount);
    for (int i = 0; i < kOrbitStarCount; ++i) {
        const float fi = static_cast<float>(i);
        const float theta = angle + fi * step;
        const float bob = std::sin(time * 7.5f + fi * 1.0471975f) * bob_amp;
        OrbitingStarPose pose;
        pose.world_pos = center +
                         (right * std::cos(theta) + fwd * std::sin(theta)) * orbit_radius +
                         up * (base_height + bob);
        pose.self_spin_rad = time * 4.2f + fi * 0.785398f;
        pose.scale = star_scale;
        pose.alpha = env;
        out.push_back(pose);
    }
    return out;
}

hb::math::Vec3 BallState::hamster_forward_world(float interp_alpha) const {
    const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
    const float yaw = wrap_angle_pi(prev_hamster_yaw + wrap_angle_pi(hamster_yaw - prev_hamster_yaw) * t);
    const hb::math::Mat4 rot =
        hb::math::Mat4::from_quat(quat_align_y_to_up(interpolated_up_dir(t))) *
        hb::math::Mat4::rotate_y(yaw);
    return rot.transform_point(kHamsterLocalForward).normalized();
}

void BallPhysics::reset(BallState& ball, const hb::math::Vec3& spawn_pos) {
    const int32_t saved_dizzy = ball.dizzy_total_count;
    const int32_t saved_broken = ball.broken_total_count;
    ball = BallState{};
    ball.dizzy_total_count = saved_dizzy;
    ball.broken_total_count = saved_broken;
    ball.position = spawn_pos;
    ball.prev_position = spawn_pos;
    ball.last_grounded_pos = spawn_pos;
    ball.has_lgp = true;
    ball.last_valid_safespot = spawn_pos;
    ball.has_last_valid_safespot = true;
    ball.last_valid_safespot_filter.clear();
    ball.air_peak_height = spawn_pos.dot(ball.up_dir());
    ball.has_air_peak = true;
    ball.display_pos = spawn_pos;
    ball.prev_display_pos = spawn_pos;
    ball.cam_follow_factor = 1.0f;
    ball.cam_snap_flag = true;
    ball.sync_render_prev_to_curr(true);
}

void BallPhysics::apply_force_v2(BallState& ball,
                                 const hb::math::Vec3& dir,
                                 float magnitude) {
    // Verified guard conditions (Ball_ApplyForceV2 0x004016F0, SPEC_M2.md §1.5)
    if (ball.is_stunned || ball.needs_respawn || ball.in_tarpit ||
        ball.no_control_timer > 0 || ball.impact_count >= 81) {
        return;
    }

    float mult = magnitude;
    if (ball.impact_count != 0) {
        mult *= 0.25f;  // _DAT_004CF380: quarter control while recovering from impact/dizzy
    }
    if (ball.in_tube) {
        mult *= 0.0f;   // _DAT_004CF378: zero force in tube / respawn sequence
    }
    if (ball.on_ice) {
        mult *= BallState::kIceInputTraction;  // slippery ice/glass traction (halved slip vs RE 0.20)
    }
    if (ball.is_shrunk) {
        mult *= 0.75f;  // _DAT_004CF36C: shrunk force reduction
    }

    ball.force_accum += dir * (mult * ball.speed_scale);

    if (dir.length_sq() > 1e-8f) {
        ball.hamster_target_yaw = compute_facing_yaw(ball.gravity_plane, dir);
        ball.hamster_yaw_forced = true;
    }
}

void BallPhysics::grant_dizzy_immunity(BallState& ball, int32_t frames) {
    ball.bounce_count = 0;
    ball.dizzy_immunity_timer = std::max(ball.dizzy_immunity_timer, frames);
}

void BallPhysics::apply_temporary_slow(BallState& ball,
                                       int32_t duration_ticks,
                                       float factor,
                                       int32_t recovery_ticks) {
    if (duration_ticks <= 0) {
        return;
    }
    ball.slow_timer = std::max(ball.slow_timer, duration_ticks);
    ball.slow_factor = std::min(ball.slow_factor, std::clamp(factor, 0.25f, 1.0f));
    ball.slow_recovery_ticks = std::max<int32_t>(0, recovery_ticks);
}

void BallPhysics::shrink(BallState& ball) {
    ball.is_shrunk = true;
    ball.radius = BallState::kShrunkRadius;
    ball.max_speed = BallState::kShrunkMaxSpeed;
    ball.last_valid_is_shrunk = true;
}

void BallPhysics::grow(BallState& ball) {
    ball.is_shrunk = false;
    ball.radius = BallState::kNormalRadius;
    ball.max_speed = BallState::kDefaultMaxSpeed;
    ball.last_valid_is_shrunk = false;
}

void BallPhysics::apply_dizzy_trajectory(BallState& ball,
                                         std::vector<PhysicsEvent>* out_events) {
    // Ball_ApplyTrajectory (0x00403750, SPEC_M2.md §1.7)
    const hb::math::Vec3 up = ball.up_dir();
    const float v_up = ball.velocity.dot(up);
    ball.velocity = (ball.velocity - up * v_up) * 0.5f + up * (v_up * 0.625f);
    ball.impact_count = 100;
    ball.death_pending = true;
    ball.bounce_count = 0;
    ++ball.dizzy_total_count;

    if (out_events != nullptr) {
        out_events->push_back(PhysicsEvent{
            PhysicsEvent::Type::DizzyTriggered,
            TriggerKind::None,
            "Dizzy trajectory triggered",
            ball.position,
            ball.ground_normal,
            ball.velocity.length(),
        });
    }
}

void BallPhysics::trigger_shatter(BallState& ball,
                                  const char* reason,
                                  std::vector<PhysicsEvent>* out_events) {
    if (ball.needs_respawn) {
        return;
    }
    ball.needs_respawn = true;
    ball.death_pending = true;
    ball.in_tube = true;  // Shattered/respawn state blocks input
    ball.velocity = {};
    ball.force_accum = {};
    ball.on_curved_adhesion = false;
    ball.slow_timer = 0;
    ball.slow_factor = 1.0f;
    ball.slow_recovery_ticks = BallState::kSawSlowRecoveryTicks;
    ball.show_stars = false;
    ball.stun_timer = 0;
    ball.respawn_grace_ticks = 0;
    ball.ai_bump_lgp_lock_ticks = 0;
    ball.star_orbit_ticks = 0;
    ball.star_orbit_duration = 0;
    ball.star_orbit_angle = 0.0f;
    ball.prev_star_orbit_angle = 0.0f;
    ball.star_orbit_time = 0.0f;
    ball.prev_star_orbit_time = 0.0f;
    ball.shatter_hold_ticks = BallState::kShatterHoldTicks;
    ball.shatter_fx_ticks = BallState::kShatterHoldTicks;
    ball.shatter_origin = ball.position;
    ball.display_pos = ball.position;
    ball.prev_display_pos = ball.position;
    ball.cam_follow_factor = 0.0f;
    ball.sync_render_prev_to_curr(false);
    ++ball.broken_total_count;

    if (out_events != nullptr) {
        out_events->push_back(PhysicsEvent{
            PhysicsEvent::Type::Shattered,
            TriggerKind::None,
            reason ? reason : "Shattered",
            ball.position,
            ball.ground_normal,
            ball.velocity.length(),
        });
    }
}

bool BallPhysics::respawn_at_safespot(BallState& ball,
                                      const CollisionWorld& world,
                                      std::vector<PhysicsEvent>* out_events) {
    if (ball.has_last_valid_safespot &&
        ball.last_valid_gravity_plane != ball.gravity_plane &&
        ball.safespot_filter == ball.last_valid_safespot_filter) {
        ball.gravity_plane = ball.last_valid_gravity_plane;
    }
    bool respawn_shrunk = ball.is_shrunk;
    if (ball.has_last_valid_safespot &&
        ball.safespot_filter == ball.last_valid_safespot_filter) {
        respawn_shrunk = ball.last_valid_is_shrunk || ball.is_shrunk;
    }
    float active_radius = respawn_shrunk ? BallState::kShrunkRadius : BallState::kNormalRadius;

    const hb::math::Vec3 query_pos = ball.has_lgp ? ball.last_grounded_pos : ball.position;
    auto spot = world.find_closest_safespot(
        query_pos, active_radius, ball.safespot_filter, static_cast<int32_t>(ball.gravity_plane));
    if (ball.has_last_valid_safespot &&
        ball.safespot_filter == ball.last_valid_safespot_filter &&
        ball.last_valid_gravity_plane == ball.gravity_plane) {
        const hb::math::Vec3 up = ball.up_dir();
        if (!spot.has_value() ||
            spot->dot(up) < ball.last_valid_safespot.dot(up) - 120.0f) {
            const float rad_delta = active_radius - ball.last_valid_safespot_radius;
            spot = ball.last_valid_safespot + up * rad_delta;
        }
    }
    if (!spot.has_value() && ball.has_last_valid_safespot) {
        ball.gravity_plane = ball.last_valid_gravity_plane;
        respawn_shrunk = ball.last_valid_is_shrunk;
        active_radius = respawn_shrunk ? BallState::kShrunkRadius : BallState::kNormalRadius;
        const float rad_delta = active_radius - ball.last_valid_safespot_radius;
        spot = ball.last_valid_safespot + ball.up_dir() * rad_delta;
    }
    if (!spot.has_value()) {
        respawn_shrunk = false;
        active_radius = BallState::kNormalRadius;
        spot = world.find_spawn_position(active_radius, {0.0f, -1.0f, 0.0f});
        if (spot.has_value()) {
            ball.gravity_plane = GravityPlane::StandardY;
        }
    }
    if (!spot.has_value()) {
        return false;
    }

    // Ball_FindClosestRespawnPoint (0x00405190, SPEC_M2.md §1.7)
    ball.position = *spot;
    ball.prev_position = *spot;
    ball.last_grounded_pos = *spot;
    ball.has_lgp = true;
    ball.last_valid_safespot = *spot;
    ball.has_last_valid_safespot = true;
    ball.last_valid_safespot_filter = ball.safespot_filter;
    ball.last_valid_gravity_plane = ball.gravity_plane;
    ball.last_valid_is_shrunk = respawn_shrunk;
    ball.last_valid_safespot_radius = active_radius;
    ball.velocity = {};
    ball.force_accum = {};
    ball.on_ground = true;
    ball.on_curved_adhesion = false;
    ball.in_tarpit = false;
    ball.in_tube = false;
    ball.on_ice = false;
    ball.ice_timer = 0;
    ball.in_water = false;
    ball.water_timer = 0;
    ball.death_pending = false;
    ball.needs_respawn = false;
    ball.bounce_count = 0;
    ball.impact_count = 0;
    ball.dizzy_immunity_timer = std::max(ball.dizzy_immunity_timer, 150);
    ball.no_control_timer = 0;
    ball.jump_cooldown = 0;
    ball.low_gravity_ticks = 0;
    ball.dropin_cooldown = 0;
    ball.popout_cooldown = 0;
    ball.pipebonk_cooldown = 0;
    ball.launch_cooldown = 0;
    ball.zoop_cooldown = 0;
    ball.gravity_shift_cooldown = 15;
    ball.branch_cooldown = 0;
    ball.is_shrunk = respawn_shrunk;
    ball.radius = active_radius;
    ball.max_speed = respawn_shrunk ? BallState::kShrunkMaxSpeed : BallState::kDefaultMaxSpeed;
    ball.gravity_state = BallState::kGravityStateGroundMin;
    ball.gravity_magnitude = BallState::kGravityStateAirMax;
    ball.sweat_flag = false;
    ball.hamster_anim_phase = 0.0f;
    ball.hamster_stride_phase = 0.0f;
    ball.hamster_frame = HamsterAnimFrame::Waiting;
    ball.hamster_spin_speed = 0.0f;
    ball.hamster_pitch = 0.0f;
    ball.hamster_bank = 0.0f;
    ball.hamster_bob = 0.0f;
    ball.hamster_run_blend = 0.0f;
    ball.hamster_air_blend = 0.0f;
    ball.hamster_dizzy_blend = 0.0f;
    ball.prev_horiz_speed = 0.0f;
    ball.landing_squash = 0.0f;
    ball.landing_squash_vel = 0.0f;
    ball.ground_normal = ball.up_dir();
    ball.tarpit_timer = 0;
    ball.death_pending_ticks = 0;
    ball.shatter_hold_ticks = 0;
    ball.shatter_fx_ticks = 0;
    ball.slow_timer = 0;
    ball.slow_factor = 1.0f;
    ball.slow_recovery_ticks = BallState::kSawSlowRecoveryTicks;
    ball.airborne_ticks = 0;
    ball.fall_distance = 0.0f;
    ball.air_peak_height = spot->dot(ball.up_dir());
    ball.has_air_peak = true;

    // Respawn stun state: 100 ticks fade-in (1.0s), 150 ticks stars (1.5s)
    ball.is_stunned = true;
    ball.show_stars = true;
    ball.alpha = 0.0f;
    ball.stun_timer = 150;
    ball.respawn_grace_ticks = BallState::kRespawnGraceTicks;
    ball.ai_bump_lgp_lock_ticks = 0;
    ball.star_orbit_ticks = BallState::kRespawnStarsTotalTicks;
    ball.star_orbit_duration = BallState::kRespawnStarsTotalTicks;
    ball.star_orbit_angle = 0.0f;
    ball.star_orbit_time = 0.0f;

    // Snap camera & all prev_* render states immediately on respawn (zero teleport smear)
    ball.display_pos = *spot;
    ball.cam_follow_factor = 1.0f;
    ball.cam_snap_flag = true;
    ball.sync_render_prev_to_curr(true);

    if (out_events != nullptr) {
        out_events->push_back(PhysicsEvent{
            PhysicsEvent::Type::Respawned,
            TriggerKind::None,
            "Respawned at closest SAFESPOT via LGP",
            ball.position,
            ball.up_dir(),
            0.0f,
        });
    }
    return true;
}

void BallPhysics::process_triggers(BallState& ball,
                                   const CollisionWorld& world,
                                   std::vector<PhysicsEvent>* out_events,
                                   std::span<const DynamicColliderInstance> dynamic_colliders) {
    const auto overlaps = dynamic_colliders.empty()
        ? world.query_triggers(ball.position, ball.radius)
        : world.query_triggers_with_dynamics(ball.position, ball.radius, dynamic_colliders);
    bool gravity_shifted_this_tick = false;
    for (const auto& ov : overlaps) {
        // Skip already-consumed E:ACTION<ONCE>TRUE</ONCE> triggers without spamming events.
        if (ov.kind == TriggerKind::Action && ov.param_once &&
            std::find(ball.once_triggered_geoms.begin(), ball.once_triggered_geoms.end(),
                      ov.geom_index) != ball.once_triggered_geoms.end()) {
            continue;
        }

        // Skip cooldown-gated triggers while on cooldown so HUD/SFX events don't spam every tick.
        if (((ov.kind == TriggerKind::Jump || ov.kind == TriggerKind::JumpFirst ||
              ov.kind == TriggerKind::JumpSecond) && ball.jump_cooldown > 0) ||
            ((ov.kind == TriggerKind::DropIn || ov.kind == TriggerKind::PipeRandom) &&
             ball.dropin_cooldown > 0) ||
            (ov.kind == TriggerKind::PopOut && ball.popout_cooldown > 0) ||
            (ov.kind == TriggerKind::PipeBonk && ball.pipebonk_cooldown > 0) ||
            (ov.kind == TriggerKind::Launch && ball.launch_cooldown > 0) ||
            (ov.kind == TriggerKind::Zoop && ball.zoop_cooldown > 0) ||
            (ov.kind == TriggerKind::Branch && ball.branch_cooldown > 0)) {
            continue;
        }

        // Skip E:LIMIT volumes that do not match the active gravity plane (or shrunk pipe mode).
        if (ov.kind == TriggerKind::Limit) {
            if (ov.param_time == -1) {
                if (!ball.is_shrunk) {
                    continue;
                }
            } else if (static_cast<int32_t>(ball.gravity_plane) != ov.param_time) {
                continue;
            }
            const hb::math::Vec3 up = ball.up_dir();
            if (ov.plane_normal.dot(up) > 0.3f) {
                const float signed_curr = (ball.position - ov.contact_point).dot(ov.plane_normal);
                const float signed_prev = (ball.prev_position - ov.contact_point).dot(ov.plane_normal);
                const bool grazing_underside =
                    (signed_prev < 0.0f) &&
                    (signed_curr < -ball.radius * 0.25f || (ball.on_ground && signed_curr < 0.0f));
                if (grazing_underside) {
                    continue;
                }
            }
        }

        // Skip redundant or unsafe mid-fall E:SAFESWITCH / E:GRAVITY events.
        if (ov.kind == TriggerKind::SafeSwitch) {
            const bool mid_fatal_fall =
                ball.death_pending || ball.needs_respawn || ball.in_tarpit ||
                (!ball.on_ground && ball.fall_distance > ball.radius * 4.0f);
            if (mid_fatal_fall || ball.safespot_filter == ov.param_tag) {
                continue;
            }
        }
        if (ov.kind == TriggerKind::Gravity) {
            if (ball.gravity_shift_cooldown > 0 || gravity_shifted_this_tick) {
                continue;
            }
            const GravityPlane target_plane =
                static_cast<GravityPlane>(std::clamp(ov.param_time, 0, 2));
            if (ball.gravity_plane == target_plane) {
                continue;
            }
            bool paired = false;
            for (const auto& other : overlaps) {
                if (other.kind == TriggerKind::Gravity &&
                    other.geom_index != ov.geom_index &&
                    other.plane_normal.dot(ov.plane_normal) < -0.5f) {
                    paired = true;
                    break;
                }
            }
            if (paired) {
                const hb::math::Vec3 disp = ball.position - ball.prev_position;
                const hb::math::Vec3 move_ref =
                    (ball.velocity.length_sq() > 1e-6f) ? ball.velocity : disp;
                if (move_ref.dot(ov.plane_normal) >= -0.02f) {
                    continue;
                }
            }
        }

        if (out_events != nullptr) {
            out_events->push_back(PhysicsEvent{
                PhysicsEvent::Type::TriggerEntered,
                ov.kind,
                ov.geom_name,
                ov.contact_point,
                ov.normal,
                ball.velocity.length(),
            });
        }

        switch (ov.kind) {
            case TriggerKind::Goal:
                if (!ball.in_tarpit && !ball.goal_reached) {
                    ball.goal_reached = true;
                    if (out_events != nullptr) {
                        out_events->push_back(PhysicsEvent{
                            PhysicsEvent::Type::GoalReached,
                            ov.kind,
                            ov.geom_name,
                            ov.contact_point,
                            ov.normal,
                            ball.velocity.length(),
                        });
                    }
                }
                break;

            case TriggerKind::Water:
                ball.in_water = true;
                ball.water_timer = 10;
                break;

            case TriggerKind::Tarpit:
                ball.in_tarpit = true;
                ball.on_ground = false;
                ball.velocity = {};
                break;

            case TriggerKind::NoControl:
                ball.no_control_timer = std::max(ball.no_control_timer, 10);
                break;

            case TriggerKind::Ice:
                ball.ice_timer = 15;
                ball.on_ice = true;
                break;

            case TriggerKind::Bumper: {
                // Deflect ball away from bumper normal with crisp impulse.
                const hb::math::Vec3 push = ov.normal.normalized(ball.up_dir());
                ball.velocity += push * 4.0f;
                break;
            }

            case TriggerKind::Limit:
                ball.death_pending = true;
                break;

            case TriggerKind::NoDizzy:
                grant_dizzy_immunity(ball, ov.param_time > 0 ? ov.param_time : 100);
                break;

            case TriggerKind::Jump:
                if (ball.velocity.dot(ball.up_dir()) < 1.0f) {
                    ball.velocity += ball.up_dir() * 2.0f;
                }
                ball.jump_cooldown = 10;
                ball.no_control_timer = std::max(ball.no_control_timer, 10);
                ball.low_gravity_ticks = 20;
                grant_dizzy_immunity(ball, 200);
                break;

            case TriggerKind::DropIn:
                ball.dropin_cooldown = 50;
                grant_dizzy_immunity(ball, 200);
                break;

            case TriggerKind::PopOut:
                ball.popout_cooldown = 50;
                if (!ball.is_shrunk && ball.radius < BallState::kNormalRadius) {
                    ball.radius = BallState::kNormalRadius;
                }
                grant_dizzy_immunity(ball, 100);
                break;

            case TriggerKind::Launch:
                ball.launch_cooldown = 80;
                if (const auto lp = world.find_ref_point("LAUNCHPOINT")) {
                    ball.position = *lp + hb::math::Vec3{0.0f, 6.0f, 0.0f};
                    ball.display_pos = ball.position;
                    ball.sync_render_prev_to_curr(false);
                    ball.air_peak_height = ball.position.dot(ball.up_dir());
                    ball.has_air_peak = true;
                    ball.fall_distance = 0.0f;
                }
                ball.velocity = {0.0f, 22.0f, 0.0f};
                ball.on_ground = false;
                ball.no_control_timer = std::max(ball.no_control_timer, 50);
                grant_dizzy_immunity(ball, 200);
                break;

            case TriggerKind::Zoop:
                ball.zoop_cooldown = 100;
                break;

            case TriggerKind::PipeBonk:
                ball.pipebonk_cooldown = 10;
                grant_dizzy_immunity(ball, 100);
                break;

            case TriggerKind::SafeSwitch:
                // Keep mini-area CP (A) lock while shrunk inside the orange pipe entrance before exit.
                if (ball.is_shrunk && ov.param_tag.empty() && ball.safespot_filter == "(A") {
                    break;
                }
                // DispatchCollisionEvents (0x40C6FC L79-93): ONLY updates safespot_filter.
                ball.safespot_filter = ov.param_tag;
                if (auto sp = world.find_closest_safespot(
                        ball.position, ball.radius, ball.safespot_filter,
                        static_cast<int32_t>(ball.gravity_plane))) {
                    ball.last_valid_safespot = *sp;
                    ball.has_last_valid_safespot = true;
                    ball.last_valid_safespot_filter = ball.safespot_filter;
                    ball.last_valid_gravity_plane = ball.gravity_plane;
                    ball.last_valid_is_shrunk = ball.is_shrunk;
                    ball.last_valid_safespot_radius = ball.radius;
                }
                break;

            case TriggerKind::Gravity:
                ball.gravity_plane = static_cast<GravityPlane>(std::clamp(ov.param_time, 0, 2));
                ball.ground_normal = ball.up_dir();
                ball.gravity_shift_cooldown = 15;
                ball.branch_cooldown = 0;
                ball.air_peak_height = ball.position.dot(ball.up_dir());
                ball.has_air_peak = true;
                ball.fall_distance = 0.0f;
                gravity_shifted_this_tick = true;
                break;

            case TriggerKind::HelpInertia:
                ball.gravity_magnitude = BallState::kGravityStateHelpInertiaMax;
                break;

            case TriggerKind::UnhelpInertia:
                ball.gravity_magnitude = BallState::kGravityStateAirMax;
                break;

            case TriggerKind::Action:
                ball.score += ov.param_score;
                if (ov.param_once) {
                    ball.once_triggered_geoms.push_back(ov.geom_index);
                }
                break;

            case TriggerKind::Shrink:
                if (!ball.is_shrunk) {
                    shrink(ball);
                    if (const auto sc = world.find_ref_point("SHRINKCENTER")) {
                        ball.position = *sc;
                        ball.display_pos = *sc;
                        ball.sync_render_prev_to_curr(false);
                        ball.air_peak_height = ball.position.dot(ball.up_dir());
                        ball.has_air_peak = true;
                        ball.fall_distance = 0.0f;
                        ball.velocity = {0.0f, -1.0f, 0.0f};
                        ball.cam_snap_flag = true;
                    }
                    if (auto sp = world.find_closest_safespot(
                            ball.position, ball.radius, ball.safespot_filter,
                            static_cast<int32_t>(ball.gravity_plane))) {
                        ball.last_valid_safespot = *sp;
                        ball.has_last_valid_safespot = true;
                        ball.last_valid_safespot_filter = ball.safespot_filter;
                        ball.last_valid_gravity_plane = ball.gravity_plane;
                        ball.last_valid_is_shrunk = true;
                        ball.last_valid_safespot_radius = ball.radius;
                    }
                }
                break;

            case TriggerKind::Grow:
                if (ball.is_shrunk) {
                    const float old_r = ball.radius;
                    grow(ball);
                    const hb::math::Vec3 up = ball.up_dir();
                    const hb::math::Vec3 gdir = ball.gravity_dir();
                    if (const auto floor_hit = world.raycast(
                            ball.position + up * ball.radius, gdir, ball.radius * 3.0f, false)) {
                        const float min_h = floor_hit->point.dot(up) + ball.radius + 0.5f;
                        const float cur_h = ball.position.dot(up);
                        if (cur_h < min_h) {
                            ball.position += up * (min_h - cur_h);
                        }
                    } else if (ball.on_ground) {
                        ball.position += up * (ball.radius - old_r);
                    }
                    const SweepHit depen = world.sweep_sphere(ball.position, {}, ball.radius);
                    if (depen.hit && depen.penetration > 0.0f) {
                        ball.position += depen.normal * (depen.penetration + 0.25f);
                    }
                    ball.prev_position = ball.position;
                    ball.prev_display_pos = ball.display_pos;
                    ball.air_peak_height = ball.position.dot(up);
                    ball.has_air_peak = true;
                    ball.fall_distance = 0.0f;
                    grant_dizzy_immunity(ball, 120);
                    if (auto sp = world.find_closest_safespot(
                            ball.position, ball.radius, ball.safespot_filter,
                            static_cast<int32_t>(ball.gravity_plane))) {
                        ball.last_valid_safespot = *sp;
                        ball.has_last_valid_safespot = true;
                        ball.last_valid_safespot_filter = ball.safespot_filter;
                        ball.last_valid_gravity_plane = ball.gravity_plane;
                        ball.last_valid_is_shrunk = false;
                        ball.last_valid_safespot_radius = ball.radius;
                    }
                }
                break;

            case TriggerKind::JumpFirst:
            case TriggerKind::JumpSecond: {
                const char* target =
                    (ov.kind == TriggerKind::JumpFirst) ? "JUMPPIPE1" : "JUMPPIPE2";
                if (const auto pt = world.find_ref_point(target)) {
                    ball.position = *pt;
                    ball.display_pos = *pt;
                    ball.sync_render_prev_to_curr(false);
                    ball.air_peak_height = ball.position.dot(ball.up_dir());
                    ball.has_air_peak = true;
                    ball.fall_distance = 0.0f;
                    ball.velocity = {0.0f, 16.0f, 0.0f};
                    ball.jump_cooldown = 30;
                    grant_dizzy_immunity(ball, 200);
                    ball.cam_snap_flag = true;
                }
                break;
            }

            case TriggerKind::PipeRandom: {
                const char* target =
                    ((ball.tick_count & 1U) == 0U) ? "PIPERANDOM1" : "PIPERANDOM2";
                if (const auto pt = world.find_ref_point(target)) {
                    ball.position = *pt;
                    ball.display_pos = *pt;
                    ball.sync_render_prev_to_curr(false);
                    ball.air_peak_height = ball.position.dot(ball.up_dir());
                    ball.has_air_peak = true;
                    ball.fall_distance = 0.0f;
                    ball.velocity = {0.0f, -1.0f, 0.0f};
                    ball.dropin_cooldown = 50;
                    grant_dizzy_immunity(ball, 200);
                    ball.cam_snap_flag = true;
                }
                break;
            }

            case TriggerKind::Branch: {
                // ToobCollisionEvents (0x00410020): paired BRANCH(tag)-POS01/VECTOR01 & POS02/VECTOR02
                const std::string base = "BRANCH" + ov.param_tag;
                const bool prefer_second = ((ball.tick_count & 1U) != 0U);
                const std::string first_pos = base + (prefer_second ? "-POS02" : "-POS01");
                const std::string first_vec = base + (prefer_second ? "-VECTOR02" : "-VECTOR01");
                const std::string second_pos = base + (prefer_second ? "-POS01" : "-POS02");
                const std::string second_vec = base + (prefer_second ? "-VECTOR01" : "-VECTOR02");

                auto exit_pos = world.find_ref_point(first_pos);
                auto exit_vec = world.find_ref_point(first_vec);
                if (!exit_pos.has_value()) {
                    exit_pos = world.find_ref_point(second_pos);
                    exit_vec = world.find_ref_point(second_vec);
                }
                if (exit_pos.has_value()) {
                    hb::math::Vec3 exit_dir{1.0f, 0.0f, 0.0f};
                    if (exit_vec.has_value()) {
                        exit_dir = (*exit_vec - *exit_pos).normalized(exit_dir);
                    }
                    const hb::math::Vec3 up_vec = ball.up_dir();
                    ball.position = *exit_pos + up_vec * (ball.radius + 0.5f);
                    ball.display_pos = ball.position;
                    ball.sync_render_prev_to_curr(false);
                    ball.air_peak_height = ball.position.dot(up_vec);
                    ball.has_air_peak = true;
                    ball.velocity = exit_dir * 4.5f;
                    ball.on_ground = false;
                    ball.in_tube = false;
                    ball.death_pending = false;
                    ball.fall_distance = 0.0f;
                    ball.airborne_ticks = 0;
                    ball.branch_cooldown = 50;
                    ball.popout_cooldown = 50;
                    ball.no_control_timer = std::max(ball.no_control_timer, 15);
                    grant_dizzy_immunity(ball, 200);
                    ball.cam_snap_flag = true;
                }
                break;
            }

            case TriggerKind::Swallow:
                trigger_shatter(ball, "E:SWALLOW", out_events);
                break;

            case TriggerKind::Trajectory:
                if (ov.param_vec.length_sq() > 1e-6f) {
                    ball.velocity = ov.param_vec;
                }
                break;

            case TriggerKind::Break:
                trigger_shatter(ball, "E:BREAK", out_events);
                break;

            default:
                break;
        }
    }
}

void BallPhysics::update_visual_transforms(BallState& ball, const hb::math::Vec3& displacement) {
    constexpr float dt = BallState::kFixedDt;
    const hb::math::Vec3 up = ball.up_dir();
    const hb::math::Vec3 roll_normal =
        (ball.on_ground && ball.ground_normal.length_sq() > 0.5f)
            ? ball.ground_normal.normalized()
            : up;

    // 0. Smooth visual scale (Race 9 shrink/grow) & smoothed gravity up-vector (Race 9 gravity shifts).
    const float scale_alpha = 1.0f - std::exp(-14.0f * dt);
    ball.visual_scale += (ball.mesh_scale() - ball.visual_scale) * scale_alpha;
    const float up_alpha = 1.0f - std::exp(-12.0f * dt);
    ball.visual_up = slerp_unit_vec(ball.visual_up, up, up_alpha);

    // 1. True 3D quaternion rolling aligned to active surface normal / gravity plane.
    const hb::math::Vec3 dp_tan = displacement - roll_normal * displacement.dot(roll_normal);
    const float tan_dist = dp_tan.length();
    if (tan_dist > 1e-5f && ball.radius > 1e-3f) {
        const hb::math::Vec3 roll_axis = roll_normal.cross(dp_tan).normalized();
        if (roll_axis.length_sq() > 0.5f) {
            const float dtheta = tan_dist / ball.radius;
            const hb::math::Quat q_delta = hb::math::Quat::from_axis_angle(roll_axis, dtheta);
            ball.sphere_rotation = (q_delta * ball.sphere_rotation).normalized();
        }
    }

    // 2. Continuous monotonic stride phase, smooth crossfade weights, & hamster animation frame selection.
    ball.hamster_idle_time += dt;
    if (ball.impact_count > 0 || ball.show_stars) {
        ball.dizzy_halo_angle = wrap_angle_pi(ball.dizzy_halo_angle + 0.14f);
    }
    if (ball.orbit_stars_active()) {
        ball.star_orbit_angle += 0.068f;  // ~6.8 rad/s (~1.08 rev/s) @ 100 Hz
        ball.star_orbit_time += dt;
    }

    const hb::math::Vec3 dp_horiz = displacement - up * displacement.dot(up);
    const float horiz_dist = dp_horiz.length();
    constexpr float kIdleSpeedDist = 0.06f;
    const bool dizzy_slow_active = (ball.slow_timer > 0);

    // Framerate-independent damped state blend weights (zero stiff jumps over small bumps/gaps).
    const float target_run_blend = std::clamp((horiz_dist - 0.04f) / 0.35f, 0.0f, 1.0f);
    const float target_air_blend =
        (!ball.on_ground && !ball.in_tube && !ball.goal_reached && ball.airborne_ticks >= 3) ? 1.0f : 0.0f;
    const float target_dizzy_blend =
        (ball.impact_count > 0) ? 1.0f : (dizzy_slow_active ? 0.55f : 0.0f);

    ball.hamster_run_blend += (target_run_blend - ball.hamster_run_blend) * (1.0f - std::exp(-12.0f * dt));
    const float air_rate = (target_air_blend > ball.hamster_air_blend) ? 10.0f : 18.0f;
    ball.hamster_air_blend += (target_air_blend - ball.hamster_air_blend) * (1.0f - std::exp(-air_rate * dt));
    ball.hamster_dizzy_blend += (target_dizzy_blend - ball.hamster_dizzy_blend) * (1.0f - std::exp(-14.0f * dt));

    if (ball.goal_reached) {
        ball.hamster_frame = HamsterAnimFrame::Victory;
        ball.victory_anim_time += dt;
    } else if (ball.impact_count > 0) {
        ball.hamster_frame = HamsterAnimFrame::Dizzy;
    } else if (horiz_dist < kIdleSpeedDist && ball.on_ground) {
        ball.hamster_frame = HamsterAnimFrame::Waiting;
    } else {
        // Strictly monotonic stride integration: stride_phase += speed_rate * dt (never jumps backward).
        const float speed_rate = std::clamp(horiz_dist * 24.0f, 2.0f, 34.0f);
        ball.hamster_stride_phase += speed_rate * dt;
        ball.hamster_anim_phase = std::fmod(ball.hamster_stride_phase, 4.0f);
        if (ball.hamster_anim_phase < 0.0f) {
            ball.hamster_anim_phase += 4.0f;
        }
        const int idx = static_cast<int>(ball.hamster_anim_phase) % 4;
        // 0->Trot1, 1->Trot2, 2->Trot3, 3->StrideNeutral (Hamster.MESH)
        ball.hamster_frame = static_cast<HamsterAnimFrame>(1 + idx);
    }

    // Blended vertical bob: smooth crossfade across Idle breathing -> Run stride -> Airborne -> Dizzy.
    const float idle_bob = std::sin(ball.hamster_idle_time * 3.4f) * 0.55f;
    const float run_bob = std::abs(std::sin(ball.hamster_stride_phase * hb::math::kPi * 0.5f)) *
                          std::clamp(horiz_dist * 0.52f, 0.0f, 2.0f);
    const float dizzy_bob = std::sin(ball.hamster_idle_time * 10.0f) * 0.55f;
    const float ground_bob = idle_bob + (run_bob - idle_bob) * ball.hamster_run_blend;
    const float active_bob = ground_bob * (1.0f - ball.hamster_air_blend);
    const float target_bob = active_bob + (dizzy_bob - active_bob) * (ball.hamster_dizzy_blend * 0.85f);
    ball.hamster_bob += (target_bob - ball.hamster_bob) * (1.0f - std::exp(-18.0f * dt));

    // 3. Framerate-independent exponential heading damping + low-speed deadzone (anti-snap, anti-jitter).
    if (horiz_dist > BallState::kHeadingDeadzoneSpeed && !ball.hamster_yaw_forced) {
        ball.hamster_target_yaw = compute_facing_yaw(ball.gravity_plane, dp_horiz);
    }
    const float yaw_diff = wrap_angle_pi(ball.hamster_target_yaw - ball.hamster_yaw);
    const float turn_rate = ball.hamster_yaw_forced
                                ? BallState::kYawDampRateInput
                                : BallState::kYawDampRateCoast;
    const float yaw_alpha = 1.0f - std::exp(-turn_rate * dt);
    const float max_yaw_step = ball.hamster_yaw_forced ? 0.26f : 0.16f;
    const float yaw_step = std::clamp(yaw_diff * yaw_alpha, -max_yaw_step, max_yaw_step);
    ball.hamster_yaw = wrap_angle_pi(ball.hamster_yaw + yaw_step);
    ball.hamster_yaw_forced = false;

    // 4. Organic banking lean & blended forward pitch (accel lean + run lean + airborne balance + dizzy sway).
    const float turn_bank = std::clamp(yaw_step * 2.1f, -0.30f, 0.30f) *
                            std::clamp(horiz_dist * 0.35f, 0.0f, 1.0f) *
                            (1.0f - ball.hamster_air_blend * 0.55f);
    const float air_bank = std::sin(ball.hamster_idle_time * 7.2f) * 0.075f * ball.hamster_air_blend;
    const float dizzy_bank = std::sin(ball.hamster_idle_time * 16.0f) * 0.23f * ball.hamster_dizzy_blend;
    const float target_bank = turn_bank + air_bank + dizzy_bank;
    ball.hamster_bank += (target_bank - ball.hamster_bank) * (1.0f - std::exp(-14.0f * dt));

    const float accel_horiz = std::clamp((horiz_dist - ball.prev_horiz_speed) * 16.0f, -0.12f, 0.12f);
    ball.prev_horiz_speed = horiz_dist;
    const float run_pitch =
        -(std::clamp(horiz_dist * 0.052f, 0.0f, 0.22f) + std::max(0.0f, accel_horiz) * 0.55f) *
        ball.hamster_run_blend;
    const float air_pitch = std::clamp(ball.velocity.dot(up) * 0.045f, -0.24f, 0.26f);
    const float base_pitch = run_pitch + (air_pitch - run_pitch) * ball.hamster_air_blend;
    const float dizzy_pitch = std::sin(ball.hamster_idle_time * 13.0f) * 0.20f;
    const float target_pitch = base_pitch + (dizzy_pitch - base_pitch) * (ball.hamster_dizzy_blend * 0.85f);
    ball.hamster_spin_speed *= std::exp(-10.0f * dt);
    ball.hamster_pitch += (target_pitch - ball.hamster_pitch) * (1.0f - std::exp(-14.0f * dt));
    if (horiz_dist < kIdleSpeedDist && ball.hamster_dizzy_blend < 0.02f &&
        ball.hamster_air_blend < 0.02f && std::abs(ball.hamster_pitch) < 1e-3f) {
        ball.hamster_pitch = 0.0f;
    }

    // Damped harmonic spring settle for visual landing & wall-bounce squash/recoil (zero physics impact).
    ball.landing_squash_vel += (-ball.landing_squash * 28.0f) * dt;
    ball.landing_squash_vel *= std::exp(-24.0f * dt);
    ball.landing_squash = std::clamp(ball.landing_squash + ball.landing_squash_vel, -0.04f, 0.18f);
    if (std::abs(ball.landing_squash) < 1e-4f && std::abs(ball.landing_squash_vel) < 1e-4f) {
        ball.landing_squash = 0.0f;
        ball.landing_squash_vel = 0.0f;
    }

    // 5. Camera smooth target display_pos (Ball_Update L1042-1074)
    // Note: original ball+0x768 is active flag (cleared only on fall-off/limit/tarpit),
    // NOT on_ground — damping while merely bouncing or going down a steep slope caused huge lag.
    const bool ball_active = !ball.death_pending && !ball.needs_respawn && !ball.in_tarpit;
    if (!ball_active) {
        ball.cam_follow_factor *= 0.85f;  // _DAT_004CF4C0
    } else {
        ball.cam_follow_factor = std::min(1.0f, std::max(ball.cam_follow_factor, 0.25f) * 1.25f);
    }
    ball.display_pos += (ball.position - ball.display_pos) * ball.cam_follow_factor;
}

void BallPhysics::step_fixed(BallState& ball,
                             const CollisionWorld& world,
                             std::vector<PhysicsEvent>* out_events,
                             std::span<const DynamicColliderInstance> dynamic_colliders) {
    ++ball.tick_count;
    ball.prev_sphere_rotation = ball.sphere_rotation;
    ball.prev_visual_scale = ball.visual_scale;
    ball.prev_visual_up = ball.visual_up;
    ball.prev_alpha = ball.alpha;
    ball.prev_display_pos = ball.display_pos;
    ball.prev_hamster_yaw = ball.hamster_yaw;
    ball.prev_hamster_pitch = ball.hamster_pitch;
    ball.prev_hamster_bank = ball.hamster_bank;
    ball.prev_hamster_bob = ball.hamster_bob;
    ball.prev_landing_squash = ball.landing_squash;
    ball.prev_dizzy_halo_angle = ball.dizzy_halo_angle;
    ball.prev_victory_anim_time = ball.victory_anim_time;
    ball.prev_star_orbit_angle = ball.star_orbit_angle;
    ball.prev_star_orbit_time = ball.star_orbit_time;
    constexpr float dt = BallState::kFixedDt;
    const hb::math::Vec3 g_dir = ball.gravity_dir();
    const hb::math::Vec3 up = -g_dir;

    // --- Phase 1: Timer decay & respawn stun recovery ---
    if (ball.impact_count > 0) {
        --ball.impact_count;
    }
    if (ball.dizzy_immunity_timer > 0) {
        --ball.dizzy_immunity_timer;
    }
    if (ball.no_control_timer > 0) {
        --ball.no_control_timer;
    }
    if (ball.jump_cooldown > 0) {
        --ball.jump_cooldown;
    }
    if (ball.low_gravity_ticks > 0) {
        --ball.low_gravity_ticks;
    }
    if (ball.dropin_cooldown > 0) {
        --ball.dropin_cooldown;
    }
    if (ball.popout_cooldown > 0) {
        --ball.popout_cooldown;
    }
    if (ball.pipebonk_cooldown > 0) {
        --ball.pipebonk_cooldown;
    }
    if (ball.launch_cooldown > 0) {
        --ball.launch_cooldown;
    }
    if (ball.zoop_cooldown > 0) {
        --ball.zoop_cooldown;
    }
    if (ball.gravity_shift_cooldown > 0) {
        --ball.gravity_shift_cooldown;
    }
    if (ball.branch_cooldown > 0) {
        --ball.branch_cooldown;
    }
    if (ball.water_timer > 0) {
        --ball.water_timer;
        if (ball.water_timer == 0) {
            ball.in_water = false;
        }
    }
    if (ball.ice_timer > 0) {
        --ball.ice_timer;
    }
    ball.on_ice = (ball.ice_timer > 0);

    if (ball.is_stunned) {
        ball.alpha += 0.01f;  // _DAT_004CF524 (100 ticks = 1.0s at 100 Hz)
        if (ball.alpha >= 1.0f) {
            ball.alpha = 1.0f;
            ball.is_stunned = false;
        }
    }
    if (ball.stun_timer > 0) {
        --ball.stun_timer;
        if (ball.stun_timer == 0) {
            ball.show_stars = false;
        }
    }
    if (ball.respawn_grace_ticks > 0) {
        --ball.respawn_grace_ticks;
    }
    if (ball.ai_bump_lgp_lock_ticks > 0) {
        --ball.ai_bump_lgp_lock_ticks;
    }
    if (ball.star_orbit_ticks > 0) {
        --ball.star_orbit_ticks;
        if (ball.star_orbit_ticks == 0 && !ball.show_stars && ball.impact_count == 0) {
            ball.star_orbit_duration = 0;
        }
    }
    if (ball.shatter_fx_ticks > 0) {
        --ball.shatter_fx_ticks;
    }
    float active_slow_mult = 1.0f;
    if (ball.slow_timer > 0) {
        if (ball.slow_recovery_ticks <= 0 || ball.slow_timer > ball.slow_recovery_ticks) {
            active_slow_mult = ball.slow_factor;
        } else {
            const float blend = std::clamp(
                static_cast<float>(ball.slow_timer) / static_cast<float>(ball.slow_recovery_ticks),
                0.0f, 1.0f);
            active_slow_mult = 1.0f - (1.0f - ball.slow_factor) * blend;
        }
        --ball.slow_timer;
        if (ball.slow_timer == 0) {
            ball.slow_factor = 1.0f;
            ball.slow_recovery_ticks = BallState::kSawSlowRecoveryTicks;
        }
    }

    // Sweat flashing ToggleTimer (period = 20 ticks, SPEC_M2.md §5.3)
    if (++ball.sweat_flash_counter >= 20) {
        ball.sweat_flash_counter = 0;
        ball.sweat_flash_active = !ball.sweat_flash_active;
    }

    // --- Phase 2: Consume ephemeral force accumulator & save prev_position ---
    const hb::math::Vec3 input_vel = ball.force_accum;
    ball.force_accum = {};
    ball.prev_position = ball.position;

    // Frozen states (shattered hold / tarpit / respawn stun) lock position cleanly.
    if (ball.needs_respawn) {
        ball.position = ball.shatter_origin;
        ball.prev_position = ball.shatter_origin;
        ball.display_pos = ball.shatter_origin;
        ball.velocity = {};
        ball.force_accum = {};
        return;
    }
    if (ball.in_tarpit || ball.is_stunned) {
        ball.velocity = {};
        if (ball.in_tarpit && !ball.needs_respawn) {
            if (++ball.tarpit_timer >= 150) {
                trigger_shatter(ball, "N:TARPIT timeout", out_events);
            }
        }
        update_visual_transforms(ball, {});
        return;
    }

    // Active vacuum tube transport (Up Race CollisionFace_Update): skip gravity & static lip collision.
    // Guard with !ball.needs_respawn because trigger_shatter() also sets in_tube=true to lock input.
    if (ball.in_tube && !ball.needs_respawn) {
        ball.on_ground = false;
        ball.fall_distance = 0.0f;
        ball.airborne_ticks = 0;
        update_visual_transforms(ball, ball.position - ball.prev_position);
        return;
    }

    const bool was_on_curved_adhesion = ball.on_curved_adhesion;
    const hb::math::Vec3 prev_ground_normal = ball.ground_normal;
    hb::math::Vec3 steered_input_vec{};

    // --- Phase 3: Add input velocity & clamp (Ball_AdvancePositionOrCollision Phase 2) ---
    if (input_vel.length_sq() > 0.0f) {
        const float old_speed = ball.velocity.length();
        hb::math::Vec3 effective_input = input_vel * (BallState::kInputDriveGain * active_slow_mult);
        if (was_on_curved_adhesion && ball.on_ground && prev_ground_normal.length_sq() > 0.5f) {
            const float in_len = effective_input.length();
            const hb::math::Vec3 tan_in =
                effective_input - prev_ground_normal * effective_input.dot(prev_ground_normal);
            const float tan_len = tan_in.length();
            if (in_len > 1e-6f && tan_len > 1e-6f) {
                effective_input = tan_in * (in_len / tan_len);
            }
        }
        steered_input_vec = effective_input;
        // Horizontal driving speed soft-cap respects ball.max_speed (5.0 normal, 2.5 shrunk).
        const float effective_max = ball.max_speed * active_slow_mult;
        const hb::math::Vec3 horiz_before = ball.velocity - up * ball.velocity.dot(up);
        const hb::math::Vec3 horiz_input = effective_input - up * effective_input.dot(up);
        const hb::math::Vec3 horiz_after = horiz_before + horiz_input;
        const float horiz_speed = horiz_after.length();

        if (horiz_speed > effective_max && horiz_speed > horiz_before.length()) {
            const float cap = std::max(horiz_before.length(), effective_max);
            const hb::math::Vec3 clamped_horiz = horiz_after * (cap / horiz_speed);
            ball.velocity = clamped_horiz + up * (ball.velocity.dot(up) + effective_input.dot(up));
        } else {
            ball.velocity += effective_input;
        }

        // Hard limit cap (CollisionMesh+0xC70 = 1000.0)
        const float new_speed = ball.velocity.length();
        if (new_speed > BallState::kHardSpeedLimit) {
            const float cap = std::max(old_speed, BallState::kHardSpeedLimit);
            ball.velocity = ball.velocity * (cap / new_speed);
        }
    }

    // --- Phase 4: Damping (air vs grounded rolling resistance) ---
    // air_damping = (1 - dt) + (1 - friction_damping) * dt = 0.99445f at dt=0.01, friction=0.555
    const float air_damping = (1.0f - dt) + (1.0f - ball.friction_damping) * dt;
    if (ball.on_ground) {
        const hb::math::Vec3 v_norm = up * ball.velocity.dot(up);
        const hb::math::Vec3 v_tan = ball.velocity - v_norm;
        const float tan_damp = ball.on_ice
            ? BallState::kIceRollingDamping
            : BallState::kGroundRollingDamping;
        ball.velocity = v_tan * tan_damp + v_norm * air_damping;
    } else {
        ball.velocity *= air_damping;
    }
    if (active_slow_mult < 0.999f) {
        const hb::math::Vec3 v_norm = up * ball.velocity.dot(up);
        const hb::math::Vec3 v_horiz = ball.velocity - v_norm;
        const float h_speed = v_horiz.length();
        const float slow_cap = ball.max_speed * active_slow_mult;
        if (h_speed > slow_cap && h_speed > 1e-6f) {
            const float damped_speed =
                (ball.slow_recovery_ticks <= 0) ? slow_cap : std::max(slow_cap, h_speed * 0.93f);
            ball.velocity = v_horiz * (damped_speed / h_speed) + v_norm;
        }
    }

    // --- Phase 5: Apply dynamic gravity before swept move (Ball_Update L771-888) ---
    float g_tick = 0.0f;
    if (ball.gravity_state <= BallState::kGravityStateGroundMin) {
        g_tick = BallState::kGravityPerTick *
                 (ball.gravity_state / BallState::kGravityStateGroundMin);
    } else {
        const float span = BallState::kGravityStateAirMax - BallState::kGravityStateGroundMin;
        const float alpha = std::clamp(
            (ball.gravity_state - BallState::kGravityStateGroundMin) / span, 0.0f, 1.0f);
        g_tick = BallState::kGravityPerTick +
                 (BallState::kAirGravityPerTick - BallState::kGravityPerTick) * alpha;
    }
    const float jump_grav_mult = (ball.low_gravity_ticks > 0) ? 0.002f : 1.0f;
    ball.velocity += g_dir * (g_tick * ball.gravity_scale * jump_grav_mult);
    if (was_on_curved_adhesion && !ball.needs_respawn &&
        ball.low_gravity_ticks == 0 && ball.jump_cooldown == 0 &&
        prev_ground_normal.length_sq() > 0.5f) {
        const float adhesion =
            BallState::kCurvedAdhesionBase +
            BallState::kCurvedAdhesionSpeedGain * std::min(ball.velocity.length(), 5.0f);
        ball.velocity -= prev_ground_normal * adhesion;
    }

    // --- Phase 6: Multi-iteration swept-sphere slide-and-collide (up to 3 iterations) ---
    hb::math::Vec3 pos = ball.position;
    hb::math::Vec3 remaining = ball.velocity;
    bool hit_ground = false;
    bool hit_curved_adhesion = false;
    bool hit_steep = false;
    bool applied_slope_assist = false;
    bool applied_dynamic_carry = false;
    float sweep_t_start = 0.0f;
    hb::math::Vec3 best_ground_normal = up;
    float max_impact_normal_speed = 0.0f;

    constexpr float kSkinEps = 0.02f;

    for (int iter = 0; iter < BallState::kMaxSlideIterations; ++iter) {
        const SweepHit hit = dynamic_colliders.empty()
            ? world.sweep_sphere(pos, remaining, ball.radius)
            : world.sweep_sphere_with_dynamics(
                  pos, remaining, ball.radius, dynamic_colliders, sweep_t_start);
        if (!hit.hit) {
            pos += remaining;
            break;
        }

        const hb::math::Vec3 n = hit.normal.normalized(up);

        // Depenetrate or advance up to contact point with tiny skin epsilon
        if (hit.penetration > 0.0f) {
            pos += n * (hit.penetration + kSkinEps);
        } else {
            const float safe_toi = std::max(0.0f, hit.toi - 1e-4f);
            pos += remaining * safe_toi;
            pos += n * kSkinEps;
        }

        // Measure inward impact speed relative to moving surface normal
        const hb::math::Vec3 rel_vel = hit.is_dynamic ? (ball.velocity - hit.surface_velocity) : ball.velocity;
        const float vn = rel_vel.dot(n);
        const float impact_speed = (vn < 0.0f) ? -vn : 0.0f;
        max_impact_normal_speed = std::max(max_impact_normal_speed, impact_speed);

        if (hit.trigger == TriggerKind::Ice) {
            ball.ice_timer = 15;
            ball.on_ice = true;
        }

        const bool hit_is_curved = (!hit.is_dynamic && hit.is_curved_adhesion);
        const float up_align = n.dot(up);
        const bool is_floor_like =
            up_align > (hit_is_curved ? BallState::kCurvedMinFloorNormalY : 0.35f);
        const bool is_steep_slope = (up_align >= 0.08f && up_align <= 0.78f);

        if (is_floor_like) {
            hit_ground = true;
            best_ground_normal = n;
            if (hit_is_curved) {
                hit_curved_adhesion = true;
            }
        }
        if (is_steep_slope) {
            hit_steep = true;
        }

        // Emit collision event
        if (out_events != nullptr && impact_speed > 0.25f) {
            out_events->push_back(PhysicsEvent{
                is_floor_like ? PhysicsEvent::Type::FloorContact : PhysicsEvent::Type::WallBounce,
                hit.trigger,
                hit.is_dynamic ? "DYNAMIC_SURFACE" : world.geom_name(hit.geom_index),
                hit.contact_point,
                n,
                impact_speed,
            });
        }

        // Reflect / slide relative velocity along surface normal
        if (vn < 0.0f) {
            const float pre_speed = ball.velocity.length();
            // Only preserve momentum across genuine curved-ramp facet bends (not flat-ground gravity).
            const bool changing_facet = (n.dot(ball.ground_normal) < 0.998f);
            const bool curved_seam_suppress =
                hit_is_curved && is_floor_like && impact_speed < 4.5f;
            const bool curved_ramp_transition =
                !hit_is_curved && is_floor_like && !hit.is_dynamic && changing_facet &&
                up_align < 0.995f && pre_speed > 0.5f &&
                ((-vn) / pre_speed) < 0.35f;
            const float restitution = (curved_seam_suppress || curved_ramp_transition)
                ? 0.0f
                : (is_floor_like
                    ? (impact_speed > 1.2f ? BallState::kFloorRestitution : 0.0f)
                    : (impact_speed > 0.35f ? BallState::kWallRestitution : 0.0f));
            ball.velocity -= n * ((1.0f + restitution) * vn);
            if (curved_ramp_transition) {
                const float post_speed = ball.velocity.length();
                if (post_speed > 1e-4f && post_speed < pre_speed) {
                    ball.velocity *= std::min(1.06f, pre_speed / post_speed);
                }
            }
        }

        // Dynamic platform carry: gentle tangential carry (once per tick, disabled on Wobbly/Wavy) & rising-surface lift
        if (hit.is_dynamic && is_floor_like) {
            if (!applied_dynamic_carry && hit.apply_tangential_carry) {
                const hb::math::Vec3 surf_tan = hit.surface_velocity - n * hit.surface_velocity.dot(n);
                if (surf_tan.length_sq() > 1e-6f) {
                    const hb::math::Vec3 vel_tan = ball.velocity - n * ball.velocity.dot(n);
                    ball.velocity += (surf_tan - vel_tan) * 0.025f;
                }
                applied_dynamic_carry = true;
            }
            const float surf_vn = hit.surface_velocity.dot(n);
            if (surf_vn > 0.0f) {
                const float ball_vn = ball.velocity.dot(n);
                if (ball_vn < surf_vn) {
                    ball.velocity += n * (surf_vn - ball_vn);
                }
            }
        }

        // Unified two-regime slope climbing (Speed Climbing + Sweat Mode, SWEAT_MODE.md)
        if (!applied_slope_assist && !ball.on_ice && !hit_is_curved &&
            up_align >= 0.08f && up_align < 0.985f &&
            input_vel.length_sq() > 1e-6f) {
            const hb::math::Vec3 slope_input = input_vel - n * input_vel.dot(n);
            const hb::math::Vec3 slope_up = up - n * up_align;
            if (slope_input.length_sq() > 1e-8f && slope_up.length_sq() > 1e-8f) {
                const hb::math::Vec3 slope_up_dir = slope_up.normalized();
                const float uphill_align = slope_input.normalized().dot(slope_up_dir);
                if (uphill_align > 0.05f) {
                    const float sin_slope = std::sqrt(std::max(0.0f, 1.0f - up_align * up_align));
                    const float g_slope = g_tick * ball.gravity_scale * sin_slope;
                    const float input_ratio = std::clamp(input_vel.length() / 0.12f, 0.0f, 1.25f);
                    const float drive_factor = std::min(input_ratio, 1.0f) * uphill_align;
                    const float shrunk_scale = ball.is_shrunk ? 0.55f : 1.0f;
                    if (up_align >= 0.78f) {
                        // Regime 1: Speed Climbing (10..38.7 deg — matches RE ~37 deg limit)
                        ball.velocity += slope_up_dir * (0.78f * g_slope * drive_factor * shrunk_scale);
                    } else {
                        // Regime 2: Sweat/Grip Climbing (38.7..85.4 deg)
                        if (ball.velocity.length() < 1.50f) {
                            ball.sweat_flag = true;
                            const float crawl = ball.is_shrunk ? 0.015f : 0.030f;
                            ball.velocity += slope_up_dir * ((0.85f * g_slope + crawl) * drive_factor);
                        } else if (ball.velocity.length() >= 2.20f) {
                            ball.sweat_flag = false;
                        }
                    }
                    applied_slope_assist = true;
                }
            }
        }

        // Project remaining displacement onto sliding plane (relative to moving surface velocity)
        const float new_sweep_t = std::clamp(
            sweep_t_start + (1.0f - sweep_t_start) * hit.toi, 0.0f, 1.0f);
        const float remaining_frac = std::max(0.0f, 1.0f - hit.toi);
        const hb::math::Vec3 rem_vec = remaining * remaining_frac;
        const float rem_time = 1.0f - new_sweep_t;
        const hb::math::Vec3 surf_rem =
            hit.is_dynamic ? (hit.surface_velocity * rem_time) : hb::math::Vec3{};
        const float rem_vn = (rem_vec - surf_rem).dot(n);
        remaining = (rem_vn < 0.0f) ? (rem_vec - n * rem_vn) : rem_vec;
        sweep_t_start = new_sweep_t;

        // Collision-resolved break condition: dot(vel, gravity_dir) >= -0.01 (_DAT_004CF4E0)
        if (remaining.length_sq() <= 1e-6f) {
            break;
        }
    }

    // --- Phase 6.5: Convex-seam ground-snap probe for Race 15 CP (A) curved ribbon ---
    if (was_on_curved_adhesion && !hit_ground &&
        !ball.needs_respawn && !ball.death_pending &&
        ball.low_gravity_ticks == 0 && ball.jump_cooldown == 0 &&
        ball.velocity.dot(prev_ground_normal) < 1.0f &&
        prev_ground_normal.length_sq() > 0.5f) {
        const hb::math::Vec3 probe_dir =
            (-prev_ground_normal * 0.75f + g_dir * 0.25f).normalized(g_dir);
        const auto snap_hit = world.raycast(
            pos, probe_dir, ball.radius + BallState::kCurvedSnapMaxGap, false);
        if (snap_hit.has_value() && snap_hit->is_curved_adhesion) {
            const hb::math::Vec3 sn = snap_hit->normal.normalized(up);
            if (sn.dot(up) > BallState::kCurvedMinFloorNormalY &&
                sn.dot(prev_ground_normal) > 0.68f) {
                const hb::math::Vec3 snap_pos =
                    snap_hit->point + sn * (ball.radius + kSkinEps);
                const SweepHit dep = dynamic_colliders.empty()
                    ? world.sweep_sphere(snap_pos, {}, ball.radius)
                    : world.sweep_sphere_with_dynamics(
                          snap_pos, {}, ball.radius, dynamic_colliders, 1.0f);
                if (!dep.hit || dep.penetration < 2.0f) {
                    pos = snap_pos;
                    hit_ground = true;
                    hit_curved_adhesion = true;
                    best_ground_normal = sn;
                    const float vn_out = ball.velocity.dot(sn);
                    if (vn_out > 0.0f) {
                        ball.velocity -= sn * vn_out;
                    }
                }
            }
        }
    }

    // --- Phase 7: Commit position & derive post-collision displacement ---
    ball.position = pos;
    const hb::math::Vec3 displacement = ball.position - ball.prev_position;
    const float cur_h = ball.position.dot(up);
    const float impact_fall_distance = ball.has_air_peak
        ? std::max(ball.fall_distance, std::max(0.0f, ball.air_peak_height - cur_h))
        : ball.fall_distance;
    ball.on_ground = hit_ground;
    ball.on_curved_adhesion = (hit_ground && hit_curved_adhesion);
    if (hit_ground && hit_curved_adhesion) {
        const hb::math::Vec3 gn = best_ground_normal;
        const float ua = gn.dot(up);
        const bool is_steering = (steered_input_vec.length_sq() > 1e-8f);
        if (ua >= BallState::kCurvedMinFloorNormalY && ua < 0.992f) {
            const hb::math::Vec3 g_vec = g_dir * (g_tick * ball.gravity_scale);
            const hb::math::Vec3 g_tan = g_vec - gn * g_vec.dot(gn);
            const float comp = is_steering
                ? BallState::kCurvedSlopeSlipCompSteer
                : BallState::kCurvedSlopeSlipCompCoast;
            ball.velocity -= g_tan * comp;

            if (is_steering) {
                const hb::math::Vec3 steer_tan =
                    steered_input_vec - gn * steered_input_vec.dot(gn);
                if (steer_tan.length_sq() > 1e-8f) {
                    const hb::math::Vec3 fwd = steer_tan.normalized();
                    const hb::math::Vec3 v_tan = ball.velocity - gn * ball.velocity.dot(gn);
                    const hb::math::Vec3 v_fwd = fwd * v_tan.dot(fwd);
                    const hb::math::Vec3 v_lat = v_tan - v_fwd;
                    ball.velocity -= v_lat * BallState::kCurvedLateralGripRate;
                }
            } else {
                const hb::math::Vec3 g_tan_dir = g_tan.normalized();
                if (g_tan_dir.length_sq() > 0.5f) {
                    const float vd = ball.velocity.dot(g_tan_dir);
                    if (vd > 0.0f) {
                        ball.velocity -= g_tan_dir * (vd * BallState::kCurvedCoastDownhillDamp);
                    }
                }
            }
        }
    }
    if (hit_ground) {
        ball.ground_normal = best_ground_normal;
        ball.airborne_ticks = 0;
        ball.fall_distance = 0.0f;
        ball.air_peak_height = cur_h;
        ball.has_air_peak = true;
        ball.low_gravity_ticks = 0;
        ball.gravity_state *= 0.5f;
        if (hit_steep && ball.velocity.length() < 1.50f) {
            const float sweat_min = ball.is_shrunk
                ? (BallState::kGravityStateSweatMin * 0.25f)
                : BallState::kGravityStateSweatMin;
            ball.gravity_state = std::max(ball.gravity_state, sweat_min);
        } else {
            ball.gravity_state = std::max(ball.gravity_state, BallState::kGravityStateGroundMin);
        }
        if (best_ground_normal.dot(up) >= 0.95f || ball.velocity.length() >= 2.20f) {
            ball.sweat_flag = false;
        }
    } else {
        ++ball.airborne_ticks;
        if (!ball.has_air_peak) {
            ball.air_peak_height = std::max(ball.prev_position.dot(up), cur_h);
            ball.has_air_peak = true;
        } else {
            ball.air_peak_height = std::max(ball.air_peak_height, cur_h);
        }
        const float peak_drop = std::max(0.0f, ball.air_peak_height - cur_h);
        const float fall_step = displacement.dot(g_dir);
        if (fall_step > 0.0f) {
            ball.fall_distance += fall_step;
        }
        ball.fall_distance = std::max(ball.fall_distance, peak_drop);
        ball.gravity_state *= 1.5f;
        const float air_cap = ball.is_shrunk
            ? (ball.gravity_magnitude * 0.25f)
            : ball.gravity_magnitude;
        ball.gravity_state = std::min(ball.gravity_state, air_cap);
    }

    // --- Phase 8: Fall-height landing slow / fatal shatter state machine ---
    if (!ball.needs_respawn) {
        if (hit_ground && max_impact_normal_speed > 2.2f) {
            const float target_sq = std::clamp((max_impact_normal_speed - 2.0f) * 0.025f, 0.0f, 0.16f);
            ball.landing_squash = std::max(ball.landing_squash, target_sq);
        } else if (!hit_ground && max_impact_normal_speed > 1.8f) {
            // Subtle damped spring recoil on crisp wall/bumper rebounds (visual only).
            const float wall_sq = std::clamp((max_impact_normal_speed - 1.6f) * 0.015f, 0.0f, 0.08f);
            ball.landing_squash = std::max(ball.landing_squash, wall_sq);
        }
    }
    if (hit_ground && !ball.is_shrunk && ball.dizzy_immunity_timer == 0 && !ball.needs_respawn) {
        if (impact_fall_distance >= BallState::kFatalFallHeight ||
            (max_impact_normal_speed > BallState::kFatalImpactNormalSpeed &&
             impact_fall_distance > ball.radius * BallState::kFatalImpactSpeedMinFallRadii)) {
            trigger_shatter(ball, "OUT!", out_events);
        } else if (impact_fall_distance >= BallState::kMediumFallHeight) {
            apply_temporary_slow(ball,
                                 BallState::kMediumFallSlowTicks,
                                 BallState::kMediumFallSlowFactor,
                                 0);
            ball.star_orbit_ticks = std::max(ball.star_orbit_ticks, BallState::kMediumFallStarsTicks);
            ball.star_orbit_duration = std::max(ball.star_orbit_duration, BallState::kMediumFallStarsTicks);
            const hb::math::Vec3 v_up = up * ball.velocity.dot(up);
            const hb::math::Vec3 v_horiz = ball.velocity - v_up;
            const float h_speed = v_horiz.length();
            const float slow_cap = ball.max_speed * BallState::kMediumFallSlowFactor;
            if (h_speed > slow_cap && h_speed > 1e-6f) {
                ball.velocity = v_horiz * (slow_cap / h_speed) + v_up;
            }
            if (out_events != nullptr) {
                out_events->push_back(PhysicsEvent{
                    PhysicsEvent::Type::DizzyTriggered,
                    TriggerKind::None,
                    "Medium fall slow",
                    ball.position,
                    ball.ground_normal,
                    max_impact_normal_speed,
                });
            }
        }
    }

    // Fall-off detection: gravity-plane aware out-of-bounds or immediate shatter on death_pending impact
    if (!world.solid_triangles().empty()) {
        const auto& bounds = world.world_bounds();
        bool fell_out = false;
        switch (ball.gravity_plane) {
            case GravityPlane::StandardY:
                fell_out = (ball.position.y < world.dead_border_y());
                break;
            case GravityPlane::TiltedX:
                fell_out = (ball.position.x < bounds.min.x - 250.0f);
                break;
            case GravityPlane::PlaneZ:
                fell_out = (ball.position.z > bounds.max.z + 250.0f);
                break;
        }
        if (fell_out) {
            ball.death_pending = true;
            trigger_shatter(ball, "OUT!", out_events);
        }
    }

    if (ball.death_pending && !ball.needs_respawn) {
        ++ball.death_pending_ticks;
        if (hit_ground || ball.death_pending_ticks >= 120) {
            trigger_shatter(ball, "OUT!", out_events);
        }
    }

    // Clear stale non-lethal bounce_count once ball has settled smoothly on solid ground.
    if (hit_ground && !ball.death_pending && !ball.needs_respawn &&
        impact_fall_distance <= 0.01f && max_impact_normal_speed < 0.5f) {
        ball.bounce_count = 0;
    }

    // Anti-skip LGP & valid SAFESPOT lock: only update during stable, non-fatal grounded rolling.
    const bool stable_ground_contact =
        hit_ground &&
        !ball.in_tarpit &&
        !ball.death_pending &&
        !ball.needs_respawn &&
        !ball.is_stunned &&
        ball.ai_bump_lgp_lock_ticks == 0 &&
        ball.bounce_count == 0 &&
        ball.impact_count == 0 &&
        impact_fall_distance <= ball.radius * 3.0f &&
        max_impact_normal_speed < 6.0f;
    if (stable_ground_contact) {
        ball.last_grounded_pos = ball.position;
        ball.has_lgp = true;
        if (auto sp = world.find_closest_safespot(
                ball.position, ball.radius, ball.safespot_filter,
                static_cast<int32_t>(ball.gravity_plane))) {
            const bool same_zone =
                (ball.safespot_filter == ball.last_valid_safespot_filter &&
                 ball.gravity_plane == ball.last_valid_gravity_plane);
            const bool huge_drop_without_switch =
                ball.has_last_valid_safespot && same_zone &&
                (sp->dot(up) < ball.last_valid_safespot.dot(up) - 180.0f) &&
                (ball.position.dot(up) > sp->dot(up) + 120.0f);
            if (!huge_drop_without_switch) {
                ball.last_valid_safespot = *sp;
                ball.has_last_valid_safespot = true;
                ball.last_valid_safespot_filter = ball.safespot_filter;
                ball.last_valid_gravity_plane = ball.gravity_plane;
                ball.last_valid_is_shrunk = ball.is_shrunk;
                ball.last_valid_safespot_radius = ball.radius;
            }
        }
    }

    // --- Phase 9: Evaluate E: and N: trigger volumes ---
    process_triggers(ball, world, out_events, dynamic_colliders);
    if (ball.death_pending && !ball.needs_respawn && hit_ground) {
        trigger_shatter(ball, "OUT!", out_events);
    }

    // --- Phase 10: Visual rolling quaternion, hamster yaw/trot/pitch, & camera target ---
    update_visual_transforms(ball, displacement);
}

int BallPhysics::advance_frame(BallState& ball,
                               const CollisionWorld& world,
                               float frame_dt_seconds,
                               float& accumulator_seconds,
                               const hb::math::Vec3& input_dir_3d,
                               float input_magnitude,
                               std::vector<PhysicsEvent>* out_events) {
    // Cap incoming frame dt to 0.25s to prevent spiral of death on hitches.
    const float clamped_dt = std::clamp(frame_dt_seconds, 0.0f, 0.25f);
    accumulator_seconds += clamped_dt;

    int steps = 0;
    while (accumulator_seconds >= BallState::kFixedDt &&
           steps < BallState::kMaxSubstepsPerFrame) {
        if (input_magnitude > 0.0f && input_dir_3d.length_sq() > 1e-8f) {
            apply_force_v2(ball, input_dir_3d.normalized(), input_magnitude);
        }
        step_fixed(ball, world, out_events);
        accumulator_seconds -= BallState::kFixedDt;
        ++steps;
    }
    return steps;
}

}  // namespace hb::physics
