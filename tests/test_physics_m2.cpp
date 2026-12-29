#include "camera/FollowCamera.hpp"
#include "core/MeshWorldLoader.hpp"
#include "game/EventDispatcher.hpp"
#include "input/InputMapper.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void expect_true(bool cond, const std::string& msg) {
    if (!cond) {
        std::cerr << "[FAIL] " << msg << "\n";
        ++g_failures;
    } else {
        std::cout << "[PASS] " << msg << "\n";
    }
}

bool is_finite_vec(const hb::math::Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

std::string locate_level_cascade(int argc, char** argv) {
    if (argc >= 2 && std::filesystem::exists(argv[1])) {
        return argv[1];
    }
#ifdef HAMSTERBALL_LEVEL_CASCADE_PATH
    if (std::filesystem::exists(HAMSTERBALL_LEVEL_CASCADE_PATH)) {
        return HAMSTERBALL_LEVEL_CASCADE_PATH;
    }
#endif
    const char* candidates[] = {
        "assets/Levels/LevelCascade.MESHWORLD",
        "../assets/Levels/LevelCascade.MESHWORLD",
        "../../assets/Levels/LevelCascade.MESHWORLD",
        "originals/installed/extracted/Levels/LevelCascade.MESHWORLD",
        "../originals/installed/extracted/Levels/LevelCascade.MESHWORLD",
        "../../originals/installed/extracted/Levels/LevelCascade.MESHWORLD",
        "../hamsterball-re/originals/installed/extracted/Levels/LevelCascade.MESHWORLD",
    };
    for (const char* p : candidates) {
        if (std::filesystem::exists(p)) {
            return p;
        }
    }
    return {};
}

void test_input_mapper_and_camera() {
    std::cout << "\n=== Test 1: InputMapper & FollowCamera ===\n";

    hb::input::InputMapper mapper;
    // Verify Board_GetInputForce3D verified sensitivity formula: sens * 0.16 + 0.10
    expect_true(std::abs(mapper.mouse_force_scale() - 0.18f) < 1e-4f,
                "Default mouse_sensitivity=0.5 yields force_scale=0.18");

    // Keyboard diagonal normalization
    mapper.set_keyboard_directions(true, false, false, true);  // Up + Right
    const auto kb = mapper.sample();
    expect_true(kb.source == hb::input::InputSourceKind::Keyboard, "Keyboard source active");
    expect_true(std::abs(std::hypot(kb.move_x, kb.move_y) - 1.0f) < 1e-4f,
                "Diagonal keyboard vector normalized to unit circle");
    expect_true(std::abs(kb.force_scale - 0.12f) < 1e-5f, "Keyboard force_scale == 0.12");

    // Relative mouse delta overrides keyboard when stronger
    mapper.feed_mouse_delta(30.0f, 0.0f);
    const auto ms = mapper.sample();
    expect_true(ms.source == hb::input::InputSourceKind::Mouse && ms.move_x > 0.99f,
                "Stronger relative mouse delta wins arbitration over keyboard");

    // Touch trackpad relative drag (Android)
    mapper.reset_all();
    mapper.feed_touch_down(7, 0.5f, 0.5f);
    mapper.feed_touch_motion(7, 0.54f, 0.46f, 0.04f, -0.04f);
    const auto tc = mapper.sample();
    expect_true(tc.source == hb::input::InputSourceKind::TouchTrackpad &&
                    tc.move_x > 0.6f && tc.move_y < -0.6f,
                "Android relative touch trackpad produces diagonal up-right vector");

    // Top-left corner tap -> Reset (no trackpad movement)
    mapper.reset_all();
    mapper.feed_touch_down(11, 0.05f, 0.05f);
    mapper.feed_touch_motion(11, 0.06f, 0.05f, 0.01f, 0.0f);
    mapper.feed_touch_up(11);
    const auto reset_tap = mapper.sample();
    expect_true(reset_tap.respawn_pressed && !reset_tap.camera_toggle_pressed &&
                    reset_tap.source == hb::input::InputSourceKind::None,
                "Top-left corner tap triggers respawn without trackpad drift");

    // Top-right corner tap -> Camera toggle (no trackpad movement)
    mapper.reset_all();
    mapper.feed_touch_down(12, 0.95f, 0.05f);
    mapper.feed_touch_motion(12, 0.94f, 0.05f, -0.01f, 0.0f);
    mapper.feed_touch_up(12);
    const auto cam_tap = mapper.sample();
    expect_true(cam_tap.camera_toggle_pressed && !cam_tap.respawn_pressed &&
                    cam_tap.source == hb::input::InputSourceKind::None,
                "Top-right corner tap triggers camera toggle without trackpad drift");

    // Two-finger quick tap anywhere -> Reset
    mapper.reset_all();
    mapper.feed_touch_down(21, 0.40f, 0.50f);
    mapper.feed_touch_down(22, 0.60f, 0.50f);
    mapper.feed_touch_up(21);
    mapper.feed_touch_up(22);
    const auto two_tap = mapper.sample();
    expect_true(two_tap.respawn_pressed, "Two-finger quick tap triggers respawn");

    // Canceled touch must NOT fire tap or gesture edges
    mapper.reset_all();
    mapper.feed_touch_down(31, 0.05f, 0.05f);
    mapper.feed_touch_cancel(31);
    const auto cancel_reset = mapper.sample();
    expect_true(!cancel_reset.respawn_pressed && !cancel_reset.camera_toggle_pressed,
                "Canceled corner touch does not trigger respawn or camera toggle");

    // Gamepad deadzone filtering
    mapper.reset_all();
    mapper.feed_gamepad_axes(0.08f, -0.05f);
    expect_true(mapper.sample().source == hb::input::InputSourceKind::None,
                "Gamepad micro-drift inside 0.15 radial deadzone is ignored");
    mapper.feed_gamepad_axes(0.0f, -0.9f);
    const auto gp = mapper.sample();
    expect_true(gp.source == hb::input::InputSourceKind::Gamepad && gp.move_y < -0.99f,
                "Gamepad stick outside deadzone produces clean forward vector");

    // Camera projection onto tilted gravity plane
    const auto wf = hb::input::InputMapper::project_to_world_force(
        gp, {1.0f, 0.0f, 0.0f}, {0.0f, -0.6f, 0.8f}, {0.0f, 1.0f, 0.0f});
    expect_true(std::abs(wf.direction.y) < 1e-4f && wf.direction.z > 0.99f && wf.magnitude > 0.05f,
                "InputMapper projects screen-up onto horizontal XZ plane");

    // Authentic Hamsterball.exe orbital camera angle (Board_ctor +0x29BC = 135 deg)
    expect_true(std::abs(hb::camera::FollowCamera::lookup_race_cam_angle("LevelCascade.MESHWORLD") -
                         hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad) < 1e-4f,
                "FollowCamera orbit lookup matches authentic 135 deg (3*pi/4 rad)");
}

void test_level_cascade_simulation(const std::string& level_path) {
    std::cout << "\n=== Loading LevelCascade.MESHWORLD ===\n";
    const auto res = hb::core::MeshWorldLoader::load_from_file(level_path);
    expect_true(res.ok, "Parsed LevelCascade.MESHWORLD cleanly");
    if (!res.ok) {
        return;
    }

    hb::physics::CollisionWorld world;
    world.build_from_meshworld(res.world);
    std::cout << "  Solid triangles  : " << world.solid_triangles().size() << "\n"
              << "  Trigger triangles: " << world.trigger_triangles().size() << "\n"
              << "  Octree nodes     : " << world.octree_node_count() << "\n"
              << "  Safespots        : " << world.safespots().size() << "\n";

    expect_true(world.solid_triangles().size() > 2000, "CollisionWorld built solid triangles");
    expect_true(world.octree_node_count() > 10, "CollisionWorld built multi-level octree");
    expect_true(world.safespots().size() >= 30, "CollisionWorld indexed SAFESPOT refpoints");

    // --- Test 2: Raycast Spawn Probe & Drop Test to Floor ---
    std::cout << "\n=== Test 2: Drop Test to Floor (LevelCascade) ===\n";
    const auto spawn_opt = world.find_spawn_position(hb::physics::BallState::kNormalRadius);
    expect_true(spawn_opt.has_value(), "Found START1-1 spawn position via downward raycast");
    const hb::math::Vec3 spawn_pos = *spawn_opt;

    const auto floor_hit = world.raycast(spawn_pos + hb::math::Vec3{0.0f, 80.0f, 0.0f},
                                         {0.0f, -1.0f, 0.0f}, 300.0f);
    expect_true(floor_hit.has_value(), "Downward raycast hits LevelCascade start platform floor");
    const float floor_y = floor_hit->point.y;

    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, spawn_pos + hb::math::Vec3{0.0f, 120.0f, 0.0f});
    std::vector<hb::physics::PhysicsEvent> events;
    for (int i = 0; i < 200; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
    }

    const float expected_rest_y = floor_y + ball.radius;
    const float rest_err = std::abs(ball.position.y - expected_rest_y);
    std::cout << "  Drop settled at y=" << ball.position.y
              << " (floor=" << floor_y << ", expected=" << expected_rest_y
              << ", err=" << rest_err << ")\n";
    expect_true(is_finite_vec(ball.position) && is_finite_vec(ball.velocity),
                "Drop test produced finite position and velocity");
    expect_true(ball.on_ground && rest_err < 2.0f,
                "Ball landed on LevelCascade start platform without tunneling");
    expect_true(ball.has_lgp && std::abs(ball.last_grounded_pos.y - expected_rest_y) < 3.0f,
                "Type-2 floor hit recorded valid Last Grounded Position (LGP)");

    // --- Test 3: Rolling Test with InputMapper + FollowCamera + CameraLocus ---
    std::cout << "\n=== Test 3: Rolling Test with InputMapper & FollowCamera ===\n";
    hb::camera::FollowCamera cam;
    cam.configure_for_world(res.world, level_path);
    expect_true(cam.has_camera_locus(), "FollowCamera loaded LevelCascade CameraLocus spline");

    hb::physics::BallPhysics::reset(ball, spawn_pos);
    cam.snap_to(ball.display_pos);

    // Let ball settle 20 ticks first
    for (int i = 0; i < 20; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    const hb::math::Vec3 start_roll_pos = ball.position;
    const float start_quat_w = ball.sphere_rotation.w;

    hb::input::InputMapper mapper;
    mapper.set_keyboard_directions(true, false, false, false);  // Push forward in camera space
    float accum = 0.0f;
    bool saw_trot = false;
    for (int frame = 0; frame < 60; ++frame) {  // 60 frames at 60Hz = 1.0s (~100 fixed ticks)
        const auto in2d = mapper.sample();
        const auto wf = hb::input::InputMapper::project_to_world_force(
            in2d, cam.right_vector(), cam.forward_vector(), ball.up_dir());
        const int steps = hb::physics::BallPhysics::advance_frame(
            ball, world, 1.0f / 60.0f, accum, wf.direction, wf.magnitude);
        for (int s = 0; s < steps; ++s) {
            cam.update(ball.display_pos, hb::physics::BallState::kFixedDt);
        }
        if (ball.hamster_frame != hb::physics::HamsterAnimFrame::Waiting) {
            saw_trot = true;
        }
    }

    const float rolled_dist = (ball.position - start_roll_pos).length();
    std::cout << "  Rolled distance = " << rolled_dist << " units, quat.w = "
              << ball.sphere_rotation.w << ", locus_t = " << cam.locus_param() << "\n";
    expect_true(rolled_dist > 80.0f, "Ball rolled > 80 units on LevelCascade under InputMapper drive");
    expect_true(std::abs(ball.sphere_rotation.w - start_quat_w) > 0.05f,
                "Sphere rolling quaternion rotated proportionally to travel distance");
    expect_true(saw_trot, "Hamster inner mesh transitioned from Waiting to Trot animation frames");
    expect_true((cam.target() - ball.display_pos).length() < hb::camera::FollowCamera::kPathMaxOffset + 1.0f,
                "FollowCamera target stayed within CameraLocus 700-unit clamp");

    // --- Test 4: Wall Bounce Test (real vertical wall in LevelCascade.MESHWORLD) ---
    std::cout << "\n=== Test 4: Wall Bounce Test (LevelCascade) ===\n";
    // LevelCascade's start platform is open-edged; scan actual level geometry for a
    // vertical wall/riser triangle (|n.y| < 0.20) with clear approach space in front of it.
    hb::math::Vec3 wall_launch_pos{};
    hb::math::Vec3 wall_dir{1.0f, 0.0f, 0.0f};
    hb::math::Vec3 expected_wall_n{};
    bool found_wall = false;
    for (const auto& tri : world.solid_triangles()) {
        if (std::abs(tri.normal.y) > 0.20f) {
            continue;
        }
        const hb::math::Vec3 e1 = tri.v1 - tri.v0;
        const hb::math::Vec3 e2 = tri.v2 - tri.v0;
        if (e1.cross(e2).length() < 600.0f) {
            continue;  // Prefer substantial wall faces, not tiny bevels
        }
        const hb::math::Vec3 tri_center = (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
        {
            const float sign = 1.0f;
            const hb::math::Vec3 n_out = tri.normal * sign;
            const hb::math::Vec3 candidate_pos = tri_center + n_out * 90.0f;
            // Verify clear ray from candidate_pos straight to tri_center
            if (const auto hit = world.raycast(candidate_pos, -n_out, 110.0f)) {
                if (hit->distance > 60.0f && hit->distance < 105.0f &&
                    std::abs(hit->normal.y) < 0.25f) {
                    wall_launch_pos = candidate_pos;
                    wall_dir = -n_out;
                    expected_wall_n = hit->normal;
                    found_wall = true;
                }
            }
        }
        if (found_wall) {
            break;
        }
    }
    expect_true(found_wall, "Located real vertical wall face in LevelCascade.MESHWORLD");

    hb::physics::BallPhysics::reset(ball, wall_launch_pos);
    ball.gravity_scale = 0.0f;  // Pure horizontal wall-impact test (isolates vertical wall bounce)
    ball.velocity = wall_dir * 6.0f;
    events.clear();
    bool wall_bounced = false;
    hb::math::Vec3 vel_after_bounce{};
    hb::math::Vec3 bounce_normal{};
    for (int i = 0; i < 60; ++i) {
        const size_t prev_ev = events.size();
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
        for (size_t e = prev_ev; e < events.size(); ++e) {
            if (events[e].type == hb::physics::PhysicsEvent::Type::WallBounce) {
                wall_bounced = true;
                vel_after_bounce = ball.velocity;
                bounce_normal = events[e].normal;
                break;
            }
        }
        if (wall_bounced) {
            break;
        }
    }
    std::cout << "  Wall bounce hit=" << wall_bounced
              << ", dot(v_after, n)=" << vel_after_bounce.dot(bounce_normal)
              << ", expected_n_dot=" << bounce_normal.dot(expected_wall_n) << "\n";
    expect_true(wall_bounced, "Ball triggered WallBounce event on LevelCascade wall");
    expect_true(vel_after_bounce.dot(bounce_normal) > 0.5f,
                "Wall bounce reflected velocity outward along wall normal");

    // --- Test 5: Trigger Detection (E:NODIZZY, E:LIMIT, N:GOAL) & Fall-Off / LGP Respawn ---
    std::cout << "\n=== Test 5: Trigger Detection & Fall-Off / LGP Respawn ===\n";
    auto find_trigger_center = [&](hb::physics::TriggerKind kind) -> std::optional<hb::math::Vec3> {
        for (const auto& tri : world.trigger_triangles()) {
            if (tri.trigger == kind) {
                return (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
            }
        }
        return std::nullopt;
    };

    const auto nodizzy_pt = find_trigger_center(hb::physics::TriggerKind::NoDizzy);
    const auto limit_pt = find_trigger_center(hb::physics::TriggerKind::Limit);
    const auto goal_pt = find_trigger_center(hb::physics::TriggerKind::Goal);
    expect_true(nodizzy_pt.has_value() && limit_pt.has_value() && goal_pt.has_value(),
                "LevelCascade contains E:NODIZZY, E:LIMIT, and N:GOAL trigger geometry");

    if (nodizzy_pt.has_value()) {
        hb::physics::BallPhysics::reset(ball, *nodizzy_pt);
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(ball.dizzy_immunity_timer >= 99,
                    "Entering E:NODIZZY<TIME>100</TIME> grants 100-tick dizzy immunity");
    }

    if (goal_pt.has_value()) {
        hb::physics::BallPhysics::reset(ball, *goal_pt + hb::math::Vec3{0.0f, 10.0f, 0.0f});
        events.clear();
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
        expect_true(ball.goal_reached, "Contacting N:GOAL sets goal_reached = true");
    }

    // Fall-off & LGP Respawn test: start grounded on platform, then drop off into void
    hb::physics::BallPhysics::reset(ball, spawn_pos);
    for (int i = 0; i < 10; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    const hb::math::Vec3 saved_lgp = ball.last_grounded_pos;
    // Move ball horizontally far outside platform over empty void while preserving LGP
    ball.position = hb::math::Vec3{world.world_bounds().min.x - 400.0f,
                                   world.world_bounds().min.y - 100.0f,
                                   spawn_pos.z};
    ball.prev_position = ball.position;
    ball.velocity = {0.0f, -15.0f, 0.0f};
    events.clear();

    bool shattered = false;
    for (int i = 0; i < 120; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
        if (ball.needs_respawn) {
            shattered = true;
            break;
        }
    }
    expect_true(shattered && ball.death_pending,
                "Falling into void triggers death_pending and needs_respawn");

    const bool respawned = hb::physics::BallPhysics::respawn_at_safespot(ball, world, &events);
    expect_true(respawned && !ball.needs_respawn && !ball.death_pending,
                "LGP respawn teleports ball to nearest SAFESPOT and clears death flags");
    expect_true(ball.position.y > saved_lgp.y - (ball.radius + 10.0f),
                "Respawn SAFESPOT satisfies Ball_FindClosestRespawnPoint height gate");
    expect_true(ball.is_stunned && ball.show_stars && ball.stun_timer == 150 && ball.alpha == 0.0f,
                "Respawn activates stun (is_stunned=1, alpha=0, stun_timer=150, show_stars=1)");

    // Advance 150 ticks and verify fade-in & star recovery complete
    for (int i = 0; i < 155; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    expect_true(!ball.is_stunned && !ball.show_stars && std::abs(ball.alpha - 1.0f) < 1e-4f,
                "After 150 fixed ticks, stun and circling stars clear completely");
}

hb::core::MeshWorld build_synthetic_test_world() {
    hb::core::MeshWorld mw;

    auto add_vertex = [&](float x, float y, float z, float nx, float ny, float nz,
                          float u, float v) -> uint32_t {
        const uint32_t idx = static_cast<uint32_t>(mw.vertices.size());
        mw.vertices.push_back(hb::core::MeshVertex{x, y, z, nx, ny, nz, u, v});
        return idx;
    };

    auto add_quad_geom = [&](const std::string& name,
                             hb::core::Vec3 v0, hb::core::Vec3 v1,
                             hb::core::Vec3 v2, hb::core::Vec3 v3,
                             hb::core::Vec3 n,
                             bool interactive,
                             bool no_render) {
        hb::core::MeshGeom g;
        g.name = name;
        g.flags.has_named_prefix = (name.size() >= 2 && name[1] == ':');
        g.flags.interactive = interactive;
        g.flags.no_render = no_render;

        const uint32_t i0 = add_vertex(v0.x, v0.y, v0.z, n.x, n.y, n.z, 0.0f, 0.0f);
        const uint32_t i1 = add_vertex(v1.x, v1.y, v1.z, n.x, n.y, n.z, 0.0f, 1.0f);
        const uint32_t i2 = add_vertex(v2.x, v2.y, v2.z, n.x, n.y, n.z, 1.0f, 1.0f);
        const uint32_t i3 = add_vertex(v3.x, v3.y, v3.z, n.x, n.y, n.z, 1.0f, 0.0f);

        g.indices = {i0, i1, i2, i0, i2, i3};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    // Ref points: START1-1 and SAFESPOTs
    mw.ref_points.push_back(hb::core::RefPoint{"START1-1", {0.0f, 40.0f, 0.0f}, {}, false, {}});
    mw.ref_points.push_back(hb::core::RefPoint{"SAFESPOT", {0.0f, 40.0f, 0.0f}, {}, false, {}});
    mw.ref_points.push_back(hb::core::RefPoint{"SAFESPOT", {0.0f, 40.0f, 200.0f}, {}, false, {}});

    // CameraLocus spline along +Z
    hb::core::Spline locus;
    locus.name = "CameraLocus";
    locus.points = {{0.0f, 0.0f, -200.0f}, {0.0f, 0.0f, 200.0f}, {0.0f, 0.0f, 600.0f}};
    mw.splines.push_back(std::move(locus));

    // Solid floor quad at y = 0 (outward CW normal (0, +1, 0))
    add_quad_geom("Floor",
                  {-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 700.0f},
                  {500.0f, 0.0f, 700.0f}, {500.0f, 0.0f, -500.0f},
                  {0.0f, 1.0f, 0.0f}, false, false);

    // Solid vertical wall at z = 320 (outward CW normal (0, 0, -1))
    add_quad_geom("Wall",
                  {-200.0f, 0.0f, 320.0f}, {-200.0f, 200.0f, 320.0f},
                  {200.0f, 200.0f, 320.0f}, {200.0f, 0.0f, 320.0f},
                  {0.0f, 0.0f, -1.0f}, false, false);

    // E:NODIZZY<TIME>100</TIME> trigger zone
    add_quad_geom("E:NODIZZY<TIME>100</TIME>",
                  {-60.0f, 26.0f, 150.0f}, {-60.0f, 26.0f, 250.0f},
                  {60.0f, 26.0f, 250.0f}, {60.0f, 26.0f, 150.0f},
                  {0.0f, 1.0f, 0.0f}, false, true);

    // E:LIMIT void plane
    add_quad_geom("E:LIMIT",
                  {-600.0f, -150.0f, -600.0f}, {-600.0f, -150.0f, 800.0f},
                  {600.0f, -150.0f, 800.0f}, {600.0f, -150.0f, -600.0f},
                  {0.0f, 1.0f, 0.0f}, false, true);

    // N:GOAL solid interactive zone
    add_quad_geom("N:GOAL",
                  {-50.0f, 2.0f, 500.0f}, {-50.0f, 2.0f, 560.0f},
                  {50.0f, 2.0f, 560.0f}, {50.0f, 2.0f, 500.0f},
                  {0.0f, 1.0f, 0.0f}, true, false);

    return mw;
}

void test_synthetic_arena_simulation() {
    std::cout << "\n=== Synthetic Arena Simulation (CI / Asset-Free) ===\n";
    const hb::core::MeshWorld mw = build_synthetic_test_world();

    hb::physics::CollisionWorld world;
    world.build_from_meshworld(mw);

    expect_true(world.solid_triangles().size() == 6,
                "Synthetic arena built 6 solid triangles (floor + wall + goal)");
    expect_true(world.trigger_triangles().size() == 6,
                "Synthetic arena built 6 trigger triangles (nodizzy + limit + goal)");
    expect_true(world.octree_node_count() >= 1, "Synthetic arena built valid octree");
    expect_true(world.safespots().size() == 2, "Synthetic arena indexed 2 SAFESPOT markers");

    // 1. Drop test & LGP
    const auto spawn_opt = world.find_spawn_position(hb::physics::BallState::kNormalRadius);
    expect_true(spawn_opt.has_value(), "Synthetic spawn raycast found START1-1 floor");
    const hb::math::Vec3 spawn_pos = spawn_opt.value_or(hb::math::Vec3{0.0f, 26.0f, 0.0f});

    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, spawn_pos + hb::math::Vec3{0.0f, 120.0f, 0.0f});
    for (int i = 0; i < 200; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    const float expected_rest_y = ball.radius;
    expect_true(is_finite_vec(ball.position) && is_finite_vec(ball.velocity) &&
                    ball.on_ground && std::abs(ball.position.y - expected_rest_y) < 2.0f,
                "Synthetic drop test landed cleanly at y = radius without tunneling");
    expect_true(ball.has_lgp && std::abs(ball.last_grounded_pos.y - expected_rest_y) < 3.0f,
                "Synthetic floor contact recorded valid LGP");

    // 2. Rolling + FollowCamera + CameraLocus + quaternion + hamster trot
    hb::camera::FollowCamera cam;
    cam.configure_for_world(mw, "LevelCascade.MESHWORLD");
    expect_true(cam.has_camera_locus(), "FollowCamera loaded synthetic CameraLocus spline");

    hb::physics::BallPhysics::reset(ball, spawn_pos);
    cam.snap_to(ball.display_pos);
    for (int i = 0; i < 20; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    const hb::math::Vec3 start_roll_pos = ball.position;
    const float start_quat_w = ball.sphere_rotation.w;

    hb::input::InputMapper mapper;
    mapper.set_keyboard_directions(true, false, false, false);
    float accum = 0.0f;
    bool saw_trot = false;
    for (int frame = 0; frame < 60; ++frame) {
        const auto in2d = mapper.sample();
        const auto wf = hb::input::InputMapper::project_to_world_force(
            in2d, cam.right_vector(), cam.forward_vector(), ball.up_dir());
        const int steps = hb::physics::BallPhysics::advance_frame(
            ball, world, 1.0f / 60.0f, accum, wf.direction, wf.magnitude);
        for (int s = 0; s < steps; ++s) {
            cam.update(ball.display_pos, hb::physics::BallState::kFixedDt);
        }
        if (ball.hamster_frame != hb::physics::HamsterAnimFrame::Waiting) {
            saw_trot = true;
        }
    }
    expect_true((ball.position - start_roll_pos).length() > 80.0f,
                "Synthetic ball rolled > 80 units under InputMapper drive");
    expect_true(std::abs(ball.sphere_rotation.w - start_quat_w) > 0.05f,
                "Synthetic rolling updated sphere quaternion");
    expect_true(saw_trot, "Synthetic rolling triggered hamster trot frames");

    // 3. Wall bounce against vertical quad at z = 320 (normal (0, 0, -1))
    hb::physics::BallPhysics::reset(ball, {0.0f, 50.0f, 230.0f});
    ball.gravity_scale = 0.0f;
    ball.velocity = {0.0f, 0.0f, 6.0f};
    std::vector<hb::physics::PhysicsEvent> events;
    bool wall_bounced = false;
    hb::math::Vec3 vel_after_bounce{};
    hb::math::Vec3 bounce_normal{};
    for (int i = 0; i < 60; ++i) {
        const size_t prev_ev = events.size();
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
        for (size_t e = prev_ev; e < events.size(); ++e) {
            if (events[e].type == hb::physics::PhysicsEvent::Type::WallBounce) {
                wall_bounced = true;
                vel_after_bounce = ball.velocity;
                bounce_normal = events[e].normal;
                break;
            }
        }
        if (wall_bounced) {
            break;
        }
    }
    expect_true(wall_bounced && bounce_normal.z < -0.9f &&
                    vel_after_bounce.dot(bounce_normal) > 0.5f,
                "Synthetic wall bounce reflected velocity outward along -Z");

    // 4. Trigger detection: E:NODIZZY & N:GOAL
    hb::physics::BallPhysics::reset(ball, {0.0f, 26.0f, 200.0f});
    hb::physics::BallPhysics::step_fixed(ball, world);
    expect_true(ball.dizzy_immunity_timer >= 99,
                "Synthetic E:NODIZZY<TIME>100</TIME> grants 100-tick immunity");

    hb::physics::BallPhysics::reset(ball, {0.0f, 12.0f, 530.0f});
    hb::physics::BallPhysics::step_fixed(ball, world);
    expect_true(ball.goal_reached, "Synthetic N:GOAL contact sets goal_reached = true");

    // 5. Void fall-off, LGP safespot respawn, and 150-tick stun/fade-in recovery
    hb::physics::BallPhysics::reset(ball, spawn_pos);
    for (int i = 0; i < 10; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    const hb::math::Vec3 saved_lgp = ball.last_grounded_pos;
    ball.position = hb::math::Vec3{world.world_bounds().min.x - 400.0f,
                                   world.world_bounds().min.y - 100.0f,
                                   spawn_pos.z};
    ball.prev_position = ball.position;
    ball.velocity = {0.0f, -15.0f, 0.0f};

    bool shattered = false;
    for (int i = 0; i < 120; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
        if (ball.needs_respawn) {
            shattered = true;
            break;
        }
    }
    expect_true(shattered && ball.death_pending,
                "Synthetic void fall triggers death_pending and needs_respawn");

    const bool respawned = hb::physics::BallPhysics::respawn_at_safespot(ball, world);
    expect_true(respawned && !ball.needs_respawn && !ball.death_pending &&
                    ball.position.y > saved_lgp.y - (ball.radius + 10.0f),
                "Synthetic respawn teleports ball to valid SAFESPOT");
    expect_true(ball.is_stunned && ball.show_stars && ball.stun_timer == 150 && ball.alpha == 0.0f,
                "Synthetic respawn activates 150-tick stun and fade-in");

    for (int i = 0; i < 155; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    expect_true(!ball.is_stunned && !ball.show_stars && std::abs(ball.alpha - 1.0f) < 1e-4f,
                "Synthetic stun and circling stars clear after 150 fixed ticks");
}

std::string locate_level6() {
    const char* candidates[] = {
        "assets/Levels/Level6.MESHWORLD",
        "../assets/Levels/Level6.MESHWORLD",
        "../../assets/Levels/Level6.MESHWORLD",
        "originals/installed/extracted/Levels/Level6.MESHWORLD",
        "../originals/installed/extracted/Levels/Level6.MESHWORLD",
    };
    for (const char* p : candidates) {
        if (std::filesystem::exists(p)) {
            return p;
        }
    }
    return {};
}

void add_test_quad(std::vector<hb::physics::CollisionTriangle>& tris,
                   const hb::math::Vec3& v0,
                   const hb::math::Vec3& v1,
                   const hb::math::Vec3& v2,
                   const hb::math::Vec3& v3,
                   uint32_t geom_index,
                   bool trigger_only) {
    hb::physics::CollisionTriangle t0;
    t0.v0 = v0;
    t0.v1 = v1;
    t0.v2 = v2;
    t0.geom_index = geom_index;
    t0.is_trigger_only = trigger_only;
    tris.push_back(t0);

    hb::physics::CollisionTriangle t1;
    t1.v0 = v0;
    t1.v1 = v2;
    t1.v2 = v3;
    t1.geom_index = geom_index;
    t1.is_trigger_only = trigger_only;
    tris.push_back(t1);
}

void test_dynamic_gravity_shift() {
    std::cout << "\n=== Test 3: Dynamic Gravity Shift & Gravity-Relative Physics ===\n";

    std::vector<hb::physics::CollisionTriangle> tris;
    std::vector<std::string> names = {
        "FLOOR_Y",                         // 0
        "WALL_X",                          // 1
        "WALL_Z",                          // 2
        "E:GRAVITY<TYPE>X</TYPE>",         // 3 (normal +X)
        "E:GRAVITY<TYPE>NORMAL</TYPE>",    // 4 (normal -X)
        "E:GRAVITY<TYPE>Z</TYPE>01",       // 5 (normal -Z)
        "E:GRAVITY<TYPE>NORMAL</TYPE>01",  // 6 (normal +Z)
    };

    // StandardY floor at y = 0, normal +Y
    add_test_quad(tris, {-400, 0, -400}, {-400, 0, 400}, {400, 0, 400}, {400, 0, -400}, 0, false);
    // Vertical X-wall at x = -200, normal +X (floor for TiltedX gravity (-1, 0, 0))
    add_test_quad(tris, {-200, -400, -400}, {-200, 400, -400}, {-200, 400, 400}, {-200, -400, 400}, 1, false);
    // Vertical Z-wall at z = 200, normal -Z (floor for PlaneZ gravity (0, 0, +1))
    add_test_quad(tris, {-400, -400, 200}, {-400, 400, 200}, {400, 400, 200}, {400, -400, 200}, 2, false);

    // Paired back-to-back X <-> NORMAL trigger plane at x = 0
    // Moving -X crosses E:GRAVITY<TYPE>X</TYPE> (normal +X) into TiltedX.
    add_test_quad(tris, {0, -200, -200}, {0, 200, -200}, {0, 200, 200}, {0, -200, 200}, 3, true);
    add_test_quad(tris, {0, -200, -200}, {0, -200, 200}, {0, 200, 200}, {0, 200, -200}, 4, true);

    // Paired back-to-back Z <-> NORMAL trigger plane at z = 0
    // Moving +Z crosses E:GRAVITY<TYPE>Z</TYPE>01 (normal -Z) into PlaneZ.
    add_test_quad(tris, {-200, -200, 0}, {-200, 200, 0}, {200, 200, 0}, {200, -200, 0}, 5, true);
    add_test_quad(tris, {-200, -200, 0}, {200, -200, 0}, {200, 200, 0}, {-200, 200, 0}, 6, true);

    std::vector<hb::physics::Safespot> safespots = {
        {"SAFESPOT", {100.0f, 0.0f, 0.0f}},
        {"SAFESPOT[X]", {-200.0f, 100.0f, 0.0f}},
        {"SAFESPOT[Z]", {0.0f, 100.0f, 200.0f}},
    };

    hb::physics::CollisionWorld world;
    world.build_from_triangles(std::move(tris), std::move(safespots), std::move(names));

    // 1. Cross paired X <-> NORMAL plane moving -X -> shifts cleanly to TiltedX and grounds on X-wall
    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {40.0f, 26.5f, 0.0f});
    // Avoid shatter from the synthetic 174-unit 90-degree drop (real Level6 transitions on a curved ramp).
    hb::physics::BallPhysics::grant_dizzy_immunity(ball, 200);
    ball.velocity = {-4.0f, 0.0f, 0.0f};
    ball.gravity_plane = hb::physics::GravityPlane::StandardY;
    for (int i = 0; i < 120; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    expect_true(ball.gravity_plane == hb::physics::GravityPlane::TiltedX,
                "Paired E:GRAVITY X/NORMAL shifts cleanly to TiltedX without overwriting");
    const hb::math::Vec3 gx = ball.gravity_dir();
    expect_true(std::abs(gx.x + 1.0f) < 1e-4f && std::abs(gx.y) < 1e-4f && std::abs(gx.z) < 1e-4f,
                "TiltedX gravity_dir == (-1, 0, 0)");
    expect_true(ball.on_ground && !ball.needs_respawn &&
                    std::abs(ball.position.x - (-200.0f + ball.radius)) < 2.0f,
                "Ball accelerates in -X and grounds on vertical X-wall");

    // 2. Verify InputMapper::project_to_world_force with FollowCamera (135 deg) on TiltedX and PlaneZ
    hb::camera::FollowCamera cam;
    cam.set_orbit(hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad);
    cam.snap_to(ball.position);

    hb::input::InputState2D in_w;
    in_w.move_y = -1.0f;
    in_w.analog_strength = 1.0f;
    in_w.force_scale = 0.12f;
    in_w.source = hb::input::InputSourceKind::Keyboard;

    hb::input::InputState2D in_d;
    in_d.move_x = 1.0f;
    in_d.analog_strength = 1.0f;
    in_d.force_scale = 0.12f;
    in_d.source = hb::input::InputSourceKind::Keyboard;

    const auto wf_wx = hb::input::InputMapper::project_to_world_force(
        in_w, cam.right_vector(), cam.forward_vector(), {1.0f, 0.0f, 0.0f});
    const auto wf_dx = hb::input::InputMapper::project_to_world_force(
        in_d, cam.right_vector(), cam.forward_vector(), {1.0f, 0.0f, 0.0f});
    expect_true(wf_wx.direction.y > 0.95f && std::abs(wf_wx.direction.x) < 1e-4f,
                "On TiltedX, W drives upward (+Y) on the vertical wall");
    expect_true(wf_dx.direction.z > 0.95f && std::abs(wf_dx.direction.x) < 1e-4f,
                "On TiltedX, D drives along +Z on the vertical wall");

    const auto wf_wz = hb::input::InputMapper::project_to_world_force(
        in_w, cam.right_vector(), cam.forward_vector(), {0.0f, 0.0f, -1.0f});
    const auto wf_dz = hb::input::InputMapper::project_to_world_force(
        in_d, cam.right_vector(), cam.forward_vector(), {0.0f, 0.0f, -1.0f});
    expect_true(wf_wz.direction.y > 0.95f && std::abs(wf_wz.direction.z) < 1e-4f,
                "On PlaneZ, W drives upward (+Y) on the vertical wall");
    expect_true(wf_dz.direction.x > 0.95f && std::abs(wf_dz.direction.z) < 1e-4f,
                "On PlaneZ, D drives along +X on the vertical wall");

    // Drive ball upward on the vertical X-wall with W input
    const float y_before_climb = ball.position.y;
    for (int i = 0; i < 60; ++i) {
        hb::physics::BallPhysics::apply_force_v2(ball, wf_wx.direction, wf_wx.magnitude);
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    expect_true(ball.on_ground && ball.position.y > y_before_climb + 40.0f,
                "Ball stays grounded on vertical X-wall and climbs +Y under W input");

    // 3. Respawn while on TiltedX selects SAFESPOT[X] and preserves TiltedX; reset() restores StandardY
    const bool rx_ok = hb::physics::BallPhysics::respawn_at_safespot(ball, world);
    expect_true(rx_ok && ball.gravity_plane == hb::physics::GravityPlane::TiltedX &&
                    std::abs(ball.position.x - (-200.0f + ball.radius)) < 2.0f &&
                    std::abs(ball.position.y - 100.0f) < 2.0f,
                "Respawn on TiltedX picks SAFESPOT[X] and preserves TiltedX gravity");

    hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -40.0f});
    expect_true(ball.gravity_plane == hb::physics::GravityPlane::StandardY &&
                    ball.gravity_dir().y < -0.99f,
                "BallPhysics::reset restores StandardY gravity (0, -1, 0)");

    // 4. Cross paired Z <-> NORMAL plane moving +Z -> shifts cleanly to PlaneZ and grounds on Z-wall
    hb::physics::BallPhysics::grant_dizzy_immunity(ball, 200);
    ball.velocity = {0.0f, 0.0f, 4.0f};
    for (int i = 0; i < 120; ++i) {
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    expect_true(ball.gravity_plane == hb::physics::GravityPlane::PlaneZ,
                "Paired E:GRAVITY Z/NORMAL shifts cleanly to PlaneZ without overwriting");
    const hb::math::Vec3 gz = ball.gravity_dir();
    expect_true(std::abs(gz.z - 1.0f) < 1e-4f && std::abs(gz.x) < 1e-4f && std::abs(gz.y) < 1e-4f,
                "PlaneZ gravity_dir == (0, 0, +1)");
    expect_true(ball.on_ground && std::abs(ball.position.z - (200.0f - ball.radius)) < 2.0f,
                "Ball accelerates in +Z and grounds on vertical Z-wall");
}

void test_level6_gravity_shifts(const std::string& level6_path) {
    std::cout << "\n=== Test 4: Real Level6.MESHWORLD (Odd Race) Gravity Shifts ===\n";
    const auto load_res = hb::core::MeshWorldLoader::load_from_file(level6_path);
    expect_true(load_res.ok, "Loaded Level6.MESHWORLD");
    if (!load_res.ok) {
        return;
    }

    hb::physics::CollisionWorld world;
    world.build_from_meshworld(load_res.world);

    // Pair #1 (gi=33/34): E:GRAVITY<TYPE>X</TYPE> / NORMAL around (-1193.6, -393.0, -1640.1), n_X = (0.708, -0.706, 0)
    {
        const hb::math::Vec3 c1{-1193.6f, -393.0f, -1640.1f};
        const hb::math::Vec3 n1{0.708f, -0.706f, 0.0f};
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, c1 + n1 * 45.0f);
        ball.velocity = -n1 * 4.0f;
        for (int i = 0; i < 40; ++i) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        expect_true(ball.gravity_plane == hb::physics::GravityPlane::TiltedX,
                    "Level6 Pair #1 shifts cleanly to TiltedX and stays TiltedX");
        hb::physics::BallPhysics::reset(ball, c1 + n1 * 45.0f);
        expect_true(ball.gravity_plane == hb::physics::GravityPlane::StandardY,
                    "Level6 reset restores StandardY after TiltedX");
    }

    // Pair #6 (gi=183/184): E:GRAVITY<TYPE>Z</TYPE>01 / NORMAL01 around (-327.4, -792.5, -1726.4), n_Z = (0, -0.852, -0.524)
    {
        const hb::math::Vec3 c6{-327.4f, -792.5f, -1726.4f};
        const hb::math::Vec3 n6{0.0f, -0.852f, -0.524f};
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, c6 + n6 * 45.0f);
        ball.velocity = -n6 * 4.0f;
        for (int i = 0; i < 40; ++i) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        expect_true(ball.gravity_plane == hb::physics::GravityPlane::PlaneZ,
                    "Level6 Pair #6 shifts cleanly to PlaneZ and stays PlaneZ");
        hb::physics::BallPhysics::reset(ball, c6 + n6 * 45.0f);
        expect_true(ball.gravity_plane == hb::physics::GravityPlane::StandardY,
                    "Level6 reset restores StandardY after PlaneZ");
    }
}

void test_allrace_medium_fall_slow_and_fatal_fall() {
    std::cout << "\n=== Test: AllRace Medium-Fall 40% Slow (0.5s) & Fatal Fall Shatter ===\n";

    // Build flat floor at Y=0 and a Z-wall at Z=0 for PlaneZ check
    hb::core::MeshWorld mw;
    auto add_quad = [&](const std::string& name,
                        hb::math::Vec3 a, hb::math::Vec3 b,
                        hb::math::Vec3 c, hb::math::Vec3 d) {
        hb::core::MeshGeom g;
        g.name = name;
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        auto push_v = [&](hb::math::Vec3 p) {
            hb::core::MeshVertex v{};
            v.x = p.x; v.y = p.y; v.z = p.z;
            mw.vertices.push_back(v);
        };
        push_v(a); push_v(b); push_v(c); push_v(d);
        g.indices = {base, base + 1, base + 2, base, base + 2, base + 3};
        mw.geoms.push_back(std::move(g));
    };
    add_quad("FLOOR", {-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 500.0f},
             {500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, -500.0f});
    mw.ref_points.push_back(hb::core::RefPoint{"SAFESPOT", {0.0f, 0.0f, 0.0f}, {}, false, {}});

    hb::physics::CollisionWorld world;
    world.build_from_meshworld(mw);

    constexpr float kR = hb::physics::BallState::kNormalRadius;
    std::vector<hb::physics::PhysicsEvent> events;

    // 0. Gamerule constants: fatal fall height reduced by exactly 25% (360 -> 270); medium = 0.5 * fatal
    expect_true(std::abs(hb::physics::BallState::kFatalFallHeight - 0.75f * 360.0f) < 1e-4f &&
                    std::abs(hb::physics::BallState::kFatalFallHeight - 270.0f) < 1e-4f,
                "kFatalFallHeight == 0.75 * old 360 == 270");
    expect_true(std::abs(hb::physics::BallState::kMediumFallHeight -
                         0.5f * hb::physics::BallState::kFatalFallHeight) < 1e-4f &&
                    std::abs(hb::physics::BallState::kMediumFallHeight - 135.0f) < 1e-4f,
                "kMediumFallHeight == 0.5 * new fatal == 135");
    expect_true(std::abs(hb::physics::BallState::kFatalImpactNormalSpeed -
                         std::sqrt(0.75f) * 12.0f) < 0.02f &&
                    std::abs(hb::physics::BallState::kFatalImpactSpeedMinFallRadii - 0.75f * 8.0f) < 1e-4f,
                "Impact-speed shatter fallback synced: v = sqrt(0.75)*12, min fall = 0.75*8 radii");

    // 1. Low fall (100u < 135u): no slow, no shatter
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, kR + 100.0f, 0.0f});
        for (int t = 0; t < 120; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            if (ball.on_ground) break;
        }
        expect_true(ball.on_ground && !ball.needs_respawn && ball.slow_timer == 0,
                    "Low fall (100u) causes neither slow debuff nor shatter");
    }

    // 2. Medium fall (220u, in [180, 360)): NO shatter, 40% slow (0.60x) for 50 ticks (0.5s), non-stacking, recovers cleanly
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, kR + 220.0f, 0.0f});
        ball.velocity = {4.5f, 0.0f, 0.0f};
        events.clear();
        bool saw_dizzy_event = false;
        for (int t = 0; t < 140; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            if (ball.on_ground) {
                for (const auto& ev : events) {
                    if (ev.type == hb::physics::PhysicsEvent::Type::DizzyTriggered) {
                        saw_dizzy_event = true;
                    }
                }
                break;
            }
        }
        expect_true(ball.on_ground && !ball.needs_respawn && !ball.death_pending && saw_dizzy_event,
                    "Medium fall (220u) does not kill ball and emits DizzyTriggered event");
        expect_true(ball.slow_timer == 50 &&
                        std::abs(ball.slow_factor - 0.60f) < 1e-4f &&
                        ball.slow_recovery_ticks == 0,
                    "Medium fall activates 40% slow (0.60x) for 50 ticks (0.5s)");
        expect_true(ball.velocity.x <= ball.max_speed * 0.60f + 1e-3f,
                    "Medium fall immediately caps horizontal speed to 60% of normal max_speed");

        // Re-applying medium-fall slow does NOT compound multiplicatively (0.60 * 0.60 = 0.36)
        hb::physics::BallPhysics::apply_temporary_slow(ball, 50, 0.60f, 0);
        expect_true(std::abs(ball.slow_factor - 0.60f) < 1e-4f,
                    "Repeated medium-fall slow does not stack multiplicatively");

        // Run 50 ticks and confirm clean recovery to 1.0x
        for (int t = 0; t < 50; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        expect_true(ball.slow_timer == 0 && std::abs(ball.slow_factor - 1.0f) < 1e-4f,
                    "Medium-fall slow recovers cleanly to 1.0x after 50 ticks (0.5s)");

        // Shatter/respawn clears active slow immediately
        hb::physics::BallPhysics::apply_temporary_slow(ball, 50, 0.60f, 0);
        hb::physics::BallPhysics::trigger_shatter(ball, "clear slow test");
        expect_true(ball.slow_timer == 0 && std::abs(ball.slow_factor - 1.0f) < 1e-4f,
                    "trigger_shatter clears active slow debuff immediately");
    }

    // 3. Fatal fall (400u >= 270u): triggers instant shatter with 100-tick hold
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, kR + 400.0f, 0.0f});
        events.clear();
        for (int t = 0; t < 180; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            if (ball.needs_respawn) break;
        }
        expect_true(ball.needs_respawn && ball.death_pending && ball.shatter_hold_ticks == 100,
                    "Fatal fall (400u >= 270u) triggers instant shatter with 100-tick hold");
    }

    // 3b. New 25%-lower threshold: 250u (formerly medium-adjacent, still < 270) = slow only, NO shatter;
    //     272u (>= 0.75 * old 360 = 270, previously survivable) now shatters.
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, kR + 250.0f, 0.0f});
        events.clear();
        for (int t = 0; t < 180; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            if (ball.on_ground || ball.needs_respawn) break;
        }
        expect_true(ball.on_ground && !ball.needs_respawn && ball.slow_timer == 50,
                    "Fall of 250u (< 270u fatal, >= 135u medium) is a 40% slow, not a shatter");
    }
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, kR + 272.0f, 0.0f});
        events.clear();
        for (int t = 0; t < 180; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            if (ball.needs_respawn) break;
        }
        expect_true(ball.needs_respawn && ball.death_pending && ball.shatter_hold_ticks == 100,
                    "Fall of 272u (>= 0.75 * old fatal 360) now shatters instantly");
    }
    // 3c. Medium window starts at the new 135u: 150u fall (previously safe/no slow) now slows
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, kR + 150.0f, 0.0f});
        for (int t = 0; t < 180; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
            if (ball.on_ground) break;
        }
        expect_true(ball.on_ground && !ball.needs_respawn && ball.slow_timer == 50,
                    "Fall of 150u (>= new medium 135u) triggers the 0.5s 40% slow");
    }

    // 4. Gravity-plane-aware fall height (PlaneZ: gravity is +Z, up is -Z)
    {
        hb::core::MeshWorld mwz;
        hb::core::MeshGeom g;
        g.name = "ZWALL";
        const uint32_t base = static_cast<uint32_t>(mwz.vertices.size());
        auto pv = [&](hb::math::Vec3 p) {
            hb::core::MeshVertex v{};
            v.x = p.x; v.y = p.y; v.z = p.z;
            mwz.vertices.push_back(v);
        };
        // Normal -Z (floor for PlaneZ gravity (0, 0, +1))
        pv({-400.0f, -400.0f, 0.0f}); pv({-400.0f, 400.0f, 0.0f});
        pv({400.0f, 400.0f, 0.0f}); pv({400.0f, -400.0f, 0.0f});
        g.indices = {base, base + 1, base + 2, base, base + 2, base + 3};
        mwz.geoms.push_back(std::move(g));
        hb::physics::CollisionWorld wz;
        wz.build_from_meshworld(mwz);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 0.0f, -(kR + 220.0f)});
        ball.gravity_plane = hb::physics::GravityPlane::PlaneZ;
        ball.air_peak_height = ball.position.dot(ball.up_dir());
        ball.has_air_peak = true;
        for (int t = 0; t < 140; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, wz);
            if (ball.on_ground) break;
        }
        expect_true(ball.on_ground && !ball.needs_respawn &&
                        ball.slow_timer == 50 && std::abs(ball.slow_factor - 0.60f) < 1e-4f,
                    "PlaneZ gravity-relative medium fall (220u along +Z) triggers 40% slow for 0.5s");
    }
}

void test_race12_glass_half_slipperiness() {
    std::cout << "\n=== Test: Race 12 N:GLASS slipperiness reduced by 50% ===\n";
    using hb::physics::BallState;
    constexpr float kOldTraction = 0.20f;
    constexpr float kOldIceDamp = 0.9978f;

    // Formula checks: traction & rolling-damping both moved exactly 50% toward normal floor values
    expect_true(std::abs(BallState::kIceInputTraction - (kOldTraction + 0.5f * (1.0f - kOldTraction))) < 1e-5f,
                "Glass input traction == 0.20 + 0.5*(1.00-0.20) == 0.60");
    expect_true(std::abs(BallState::kIceRollingDamping -
                         (kOldIceDamp + 0.5f * (BallState::kGroundRollingDamping - kOldIceDamp))) < 1e-5f,
                "Glass rolling damping == old + 0.5*(normal - old) == 0.9934");
    expect_true(BallState::kIceInputTraction < 1.0f &&
                    BallState::kIceRollingDamping > BallState::kGroundRollingDamping,
                "Glass is still slipperier than the normal floor (direction not inverted)");

    auto make_world = [](const char* name) {
        hb::core::MeshWorld mw;
        hb::core::MeshGeom g;
        g.name = name;
        const uint32_t base = 0;
        auto push_v = [&](float x, float y, float z) {
            hb::core::MeshVertex v{};
            v.x = x; v.y = y; v.z = z;
            mw.vertices.push_back(v);
        };
        push_v(-5000.0f, 0.0f, -5000.0f);
        push_v(-5000.0f, 0.0f, 5000.0f);
        push_v(5000.0f, 0.0f, 5000.0f);
        push_v(5000.0f, 0.0f, -5000.0f);
        g.indices = {base, base + 1, base + 2, base, base + 2, base + 3};
        mw.geoms.push_back(std::move(g));
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);
        return cw;
    };
    const auto normal_cw = make_world("FLOOR");
    const auto glass_cw = make_world("N:GLASS");

    // Input force on ice is exactly 0.60x of normal (was 0.20x)
    {
        hb::physics::BallState bn;
        hb::physics::BallState bg;
        hb::physics::BallPhysics::reset(bn, {0.0f, 26.5f, 0.0f});
        hb::physics::BallPhysics::reset(bg, {0.0f, 26.5f, 0.0f});
        bg.on_ice = true;
        hb::physics::BallPhysics::apply_force_v2(bn, {1.0f, 0.0f, 0.0f}, 0.12f);
        hb::physics::BallPhysics::apply_force_v2(bg, {1.0f, 0.0f, 0.0f}, 0.12f);
        expect_true(std::abs(bg.force_accum.x / bn.force_accum.x - 0.60f) < 1e-4f,
                    "apply_force_v2 on glass yields 0.60x of normal-floor force (was 0.20x)");
    }

    // Behavioural: acceleration/steering on glass between old (0.20x) and normal (1.0x); still slicker
    {
        hb::physics::BallState bn;
        hb::physics::BallState bg;
        hb::physics::BallPhysics::reset(bn, {0.0f, 26.5f, 0.0f});
        hb::physics::BallPhysics::reset(bg, {0.0f, 26.5f, 0.0f});
        for (int t = 0; t < 10; ++t) {
            hb::physics::BallPhysics::step_fixed(bn, normal_cw);
            hb::physics::BallPhysics::step_fixed(bg, glass_cw);
        }
        expect_true(bg.on_ice && bg.ice_timer > 0, "N:GLASS contact still sets on_ice");
        for (int t = 0; t < 60; ++t) {
            hb::physics::BallPhysics::apply_force_v2(bn, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(bn, normal_cw);
            hb::physics::BallPhysics::apply_force_v2(bg, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(bg, glass_cw);
        }
        expect_true(bg.velocity.x < bn.velocity.x && bg.velocity.x > bn.velocity.x * 0.45f,
                    "Glass acceleration is slower than normal but stronger than old 0.20x model (glass=" +
                        std::to_string(bg.velocity.x) + ", normal=" + std::to_string(bn.velocity.x) + ")");
    }
    // Coasting glide: still longer than normal, but shorter than the analytic old-damping glide
    {
        hb::physics::BallState bn;
        hb::physics::BallState bg;
        hb::physics::BallPhysics::reset(bn, {0.0f, 26.05f, 0.0f});
        hb::physics::BallPhysics::reset(bg, {0.0f, 26.05f, 0.0f});
        bn.velocity = {3.5f, 0.0f, 0.0f};
        bg.velocity = {3.5f, 0.0f, 0.0f};
        for (int t = 0; t < 250; ++t) {
            hb::physics::BallPhysics::step_fixed(bn, normal_cw);
            hb::physics::BallPhysics::step_fixed(bg, glass_cw);
        }
        const float old_glide = 3.5f * (1.0f - std::pow(kOldIceDamp, 250.0f)) / (1.0f - kOldIceDamp);
        expect_true(bg.position.x > bn.position.x * 1.2f && bg.position.x < old_glide,
                    "Glass coasting glide > 1.2x normal floor yet shorter than old glide (glass=" +
                        std::to_string(bg.position.x) + ", normal=" + std::to_string(bn.position.x) +
                        ", old=" + std::to_string(old_glide) + ")");
    }
}

void test_instant_death_pending_and_respawn_stars() {
    std::cout << "\n=== Test: Instant Fatal-Fall / death_pending Shatter & Respawn Orbiting Stars ===\n";

    std::vector<std::string> names = {"FLOOR"};
    auto make_tri_local = [](const hb::math::Vec3& a, const hb::math::Vec3& b, const hb::math::Vec3& c) {
        hb::physics::CollisionTriangle t{};
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        t.normal = (b - a).cross(c - a).normalized({0.0f, 1.0f, 0.0f});
        t.geom_index = 0;
        t.trigger = hb::physics::TriggerKind::None;
        t.is_trigger_only = false;
        return t;
    };
    std::vector<hb::physics::CollisionTriangle> tris = {
        make_tri_local({-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, 500.0f}),
        make_tri_local({-500.0f, 0.0f, -500.0f}, {500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, -500.0f}),
    };
    std::vector<hb::physics::Safespot> spots = {{"SAFESPOT", {0.0f, 0.0f, 0.0f}}};
    hb::physics::CollisionWorld world;
    world.build_from_triangles(tris, spots, names);

    // 1. Fatal fall (320u >= 270u) shatters on the EXACT first floor contact tick (0 delay)
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 320.0f, 0.0f});
        int contact_tick = -1;
        int shatter_tick = -1;
        std::vector<hb::physics::PhysicsEvent> events;
        for (int t = 1; t <= 200; ++t) {
            events.clear();
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            for (const auto& ev : events) {
                if (ev.type == hb::physics::PhysicsEvent::Type::FloorContact && contact_tick < 0) {
                    contact_tick = t;
                }
                if (ev.type == hb::physics::PhysicsEvent::Type::Shattered && shatter_tick < 0) {
                    shatter_tick = t;
                }
            }
            if (ball.needs_respawn) {
                break;
            }
        }
        expect_true(contact_tick > 0 && shatter_tick == contact_tick &&
                        ball.needs_respawn && ball.shatter_hold_ticks == 100,
                    "Fatal fall shatters on exact first floor contact tick (0 ms delay)");
    }

    // 2. death_pending with horizontal & bounce velocity shatters on exact first floor contact tick
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 80.0f, 0.0f});
        ball.velocity = {4.0f, -2.5f, 0.0f};
        ball.death_pending = true;
        int contact_tick = -1;
        int shatter_tick = -1;
        std::vector<hb::physics::PhysicsEvent> events;
        std::vector<hb::game::GameEvent> gev;
        for (int t = 1; t <= 120; ++t) {
            events.clear();
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            for (const auto& ev : events) {
                if (ev.type == hb::physics::PhysicsEvent::Type::FloorContact && contact_tick < 0) {
                    contact_tick = t;
                }
                if (ev.type == hb::physics::PhysicsEvent::Type::Shattered && shatter_tick < 0) {
                    shatter_tick = t;
                    hb::game::EventDispatcher::translate(events, ball, gev);
                }
            }
            if (ball.needs_respawn) {
                break;
            }
        }
        bool clean_out = false;
        for (const auto& ge : gev) {
            if (ge.kind == hb::game::GameEvent::Kind::Shatter && ge.message == "OUT!") {
                clean_out = true;
            }
        }
        expect_true(contact_tick > 0 && shatter_tick == contact_tick && clean_out,
                    "death_pending ball shatters on exact first floor impact with clean 'OUT!' banner (no STOPPED wait)");
    }

    // 3. Void fall past dead_border_y shatters immediately with clean 'OUT!'
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, world.dead_border_y() - 5.0f, 0.0f});
        std::vector<hb::physics::PhysicsEvent> events;
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
        std::vector<hb::game::GameEvent> gev;
        hb::game::EventDispatcher::translate(events, ball, gev);
        bool clean_out = false;
        for (const auto& ge : gev) {
            if (ge.kind == hb::game::GameEvent::Kind::Shatter && ge.message == "OUT!") {
                clean_out = true;
            }
        }
        expect_true(ball.needs_respawn && ball.shatter_hold_ticks == 100 && clean_out,
                    "Crossing dead_border_y shatters immediately with 'OUT!' and 100-tick hold");
    }

    // 4. Respawn Orbiting Stars: 6 stars, monotonic angle, smooth scale-in/out, finite poses, clean clear
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.0f, 0.0f});
        ball.needs_respawn = true;
        expect_true(hb::physics::BallPhysics::respawn_at_safespot(ball, world),
                    "respawn_at_safespot succeeds for orbiting stars test");
        expect_true(ball.orbit_stars_active(), "Orbiting stars activate immediately on respawn");
        const auto s0 = ball.compute_orbiting_stars(1.0f);
        expect_true(static_cast<int>(s0.size()) == hb::physics::BallState::kOrbitStarCount,
                    "Respawn spawns exactly 6 orbiting stars");

        bool all_finite = true;
        bool angle_monotonic = true;
        float prev_angle = ball.star_orbit_angle;
        float mid_scale = 0.0f;
        float end_scale = 1.0f;
        for (int t = 1; t <= hb::physics::BallState::kRespawnStarsTotalTicks; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
            if (t < hb::physics::BallState::kRespawnStarsTotalTicks) {
                if (ball.star_orbit_angle <= prev_angle) {
                    angle_monotonic = false;
                }
                prev_angle = ball.star_orbit_angle;
                const auto st = ball.compute_orbiting_stars(1.0f);
                for (const auto& sp : st) {
                    if (!std::isfinite(sp.world_pos.x) || !std::isfinite(sp.world_pos.y) ||
                        !std::isfinite(sp.world_pos.z) || !std::isfinite(sp.self_spin_rad) ||
                        !std::isfinite(sp.scale) || !std::isfinite(sp.alpha)) {
                        all_finite = false;
                    }
                }
                if (t == 75 && !st.empty()) {
                    mid_scale = st[0].scale;
                }
                if (t == hb::physics::BallState::kRespawnStarsTotalTicks - 1 && !st.empty()) {
                    end_scale = st[0].scale;
                }
            }
        }
        expect_true(all_finite && angle_monotonic,
                    "Orbiting star poses stay finite and orbit angle increases every tick");
        expect_true(mid_scale > ball.mesh_scale() * 0.95f && s0[0].scale < mid_scale && end_scale < mid_scale,
                    "Orbiting stars scale-in smoothly, peak mid-respawn, and scale-out before clearing");
        expect_true(!ball.orbit_stars_active() && ball.compute_orbiting_stars(1.0f).empty(),
                    "Orbiting stars deactivate cleanly after 150 ticks");

        // Reset clears stars immediately
        (void)hb::physics::BallPhysics::respawn_at_safespot(ball, world);
        expect_true(ball.orbit_stars_active(), "Stars active again after second respawn");
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.0f, 0.0f});
        expect_true(!ball.orbit_stars_active() && ball.compute_orbiting_stars(1.0f).empty(),
                    "BallPhysics::reset clears orbiting stars immediately");
    }

    // 5. Shrunk ball (Race 9) and non-Y gravity planes (TiltedX / PlaneZ)
    {
        hb::physics::BallState normal_b;
        hb::physics::BallState shrunk_b;
        hb::physics::BallPhysics::reset(normal_b, {0.0f, 26.0f, 0.0f});
        hb::physics::BallPhysics::reset(shrunk_b, {0.0f, 13.0f, 0.0f});
        hb::physics::BallPhysics::shrink(shrunk_b);
        normal_b.star_orbit_ticks = 100;
        normal_b.star_orbit_duration = 150;
        shrunk_b.star_orbit_ticks = 100;
        shrunk_b.star_orbit_duration = 150;
        const auto sn = normal_b.compute_orbiting_stars(1.0f);
        const auto ss = shrunk_b.compute_orbiting_stars(1.0f);
        const float rn = std::hypot(sn[0].world_pos.x, sn[0].world_pos.z);
        const float rs = std::hypot(ss[0].world_pos.x, ss[0].world_pos.z);
        expect_true(std::abs((rs / rn) - 0.5f) < 0.02f && std::abs((ss[0].scale / sn[0].scale) - 0.5f) < 0.02f,
                    "Orbiting stars scale orbit radius & star size proportionally for shrunk Race 9 ball");

        auto check_plane = [&](hb::physics::GravityPlane plane) {
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(b, {10.0f, 20.0f, 30.0f});
            b.gravity_plane = plane;
            b.star_orbit_ticks = 75;
            b.star_orbit_duration = 150;
            const auto up = b.up_dir();
            const auto st = b.compute_orbiting_stars(1.0f);
            bool ok = (st.size() == static_cast<size_t>(hb::physics::BallState::kOrbitStarCount));
            for (const auto& sp : st) {
                const float h = (sp.world_pos - b.position).dot(up);
                if (h < b.radius * 0.90f || h > b.radius * 1.40f) {
                    ok = false;
                }
            }
            return ok;
        };
        expect_true(check_plane(hb::physics::GravityPlane::TiltedX) &&
                        check_plane(hb::physics::GravityPlane::PlaneZ),
                    "Orbiting stars align around active up_dir() on TiltedX and PlaneZ gravity planes");
    }

    // 6. Medium-fall slow landing activates brief 0.50s orbiting stars and clears cleanly
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 220.0f, 0.0f});
        for (int t = 0; t < 120; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
            if (ball.on_ground && ball.slow_timer > 0) {
                break;
            }
        }
        expect_true(!ball.needs_respawn && ball.slow_timer == 50 &&
                        ball.star_orbit_ticks == hb::physics::BallState::kMediumFallStarsTicks &&
                        ball.orbit_stars_active(),
                    "Medium fall (220u) activates brief 0.50s orbiting stars without shattering");
        for (int t = 0; t < hb::physics::BallState::kMediumFallStarsTicks; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        expect_true(!ball.orbit_stars_active(),
                    "Medium-fall orbiting stars clear cleanly after 50 ticks (0.50s)");
    }
}

}  // namespace

int main(int argc, char** argv) {
    bool synthetic_only = false;
    std::string explicit_path;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--synthetic-only") {
            synthetic_only = true;
        } else if (explicit_path.empty()) {
            explicit_path = arg;
        }
    }

    test_input_mapper_and_camera();
    test_synthetic_arena_simulation();
    test_dynamic_gravity_shift();
    test_allrace_medium_fall_slow_and_fatal_fall();
    test_race12_glass_half_slipperiness();
    test_instant_death_pending_and_respawn_stars();

    if (synthetic_only) {
        std::cout << "\n[SKIP] --synthetic-only specified; skipping external LevelCascade test.\n";
    } else {
        std::string cascade_path;
        if (!explicit_path.empty()) {
            if (std::filesystem::exists(explicit_path)) {
                cascade_path = explicit_path;
            } else {
                std::cerr << "[FAIL] Explicit level path does not exist: " << explicit_path << "\n";
                ++g_failures;
            }
        } else {
            cascade_path = locate_level_cascade(argc, argv);
        }

        if (!cascade_path.empty()) {
            std::cout << "\nUsing LevelCascade: " << cascade_path << "\n";
            test_level_cascade_simulation(cascade_path);
        } else if (explicit_path.empty()) {
            std::cout << "\n[SKIP] LevelCascade.MESHWORLD not present (CI/asset-free mode); "
                         "synthetic physics suite passed.\n";
        }

        const std::string level6_path = locate_level6();
        if (!level6_path.empty()) {
            std::cout << "\nUsing Level6: " << level6_path << "\n";
            test_level6_gravity_shifts(level6_path);
        } else {
            std::cout << "\n[SKIP] Level6.MESHWORLD not present; skipping real-asset gravity test.\n";
        }
    }

    if (g_failures > 0) {
        std::cerr << "\nphysics_unit_tests FAILED with " << g_failures << " failure(s).\n";
        return 1;
    }
    std::cout << "\nAll physics_unit_tests PASSED (0 failures).\n";
    return 0;
}
