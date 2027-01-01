#include "camera/FollowCamera.hpp"
#include "core/MeshWorldLoader.hpp"
#include "game/DynamicWorld.hpp"
#include "game/RaceController.hpp"
#include "game/RaceData.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void expect_true(bool cond, const char* expr, const char* file, int line) {
    if (!cond) {
        std::cerr << "[FAIL] " << file << ":" << line << ": " << expr << "\n";
        ++g_failures;
    }
}

#define EXPECT_TRUE(cond) expect_true((cond), #cond, __FILE__, __LINE__)

bool is_finite_mat4(const hb::math::Mat4& m) {
    for (float v : m.m) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    return true;
}

bool is_finite_vec3(const hb::math::Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

hb::core::RefPoint make_ref(const std::string& name, float x, float y, float z,
                            float rx = 0.0f, float ry = 0.0f, float rz = 0.0f) {
    hb::core::RefPoint rp;
    rp.name = name;
    rp.position = {x, y, z};
    rp.rotation = {rx, ry, rz};
    return rp;
}

bool has_event(const std::vector<hb::game::GameEvent>& events, hb::game::GameEvent::Kind kind) {
    for (const auto& ev : events) {
        if (ev.kind == kind) {
            return true;
        }
    }
    return false;
}

void test_dynamic_spawning_and_entity_tags() {
    hb::core::MeshWorld world;
    world.ref_points.push_back(make_ref("START1-1", 0.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("SAFESPOT", 10.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("FLAG02", 20.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("BADBALL <CHASE>200</CHASE><HOME>300</HOME>", 100.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("FAN(SUPER)(UP)", 200.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("SPEEDCYLINDER", 300.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("TIMEBUTTON", 400.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("SECRET", 500.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("GLASSBONUS", 600.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("MOUSETRAP", 700.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("cEnt_001 <ENTITY>Chomper</ENTITY>", 800.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("WINDMILL", 900.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("LIFTER", 1000.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("TARBUBBLE", 1100.0f, 0.0f, 0.0f));

    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(world, "Level4");

    EXPECT_TRUE(dw.size() == 11);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::BadBall) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Fan) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::SpeedCylinder) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::TimeButton) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Secret) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::GlassBonus) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::MouseTrap) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Chomper) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Windmill) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Lifter) == 1);
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::TarBubble) == 1);

    // Check parsed BADBALL tags & FAN flags
    for (const auto& e : dw.entities()) {
        if (e.kind == hb::game::DynamicEntityKind::BadBall) {
            EXPECT_TRUE(std::abs(e.param_chase - 200.0f) < 0.01f);
            EXPECT_TRUE(std::abs(e.param_home - 300.0f) < 0.01f);
        } else if (e.kind == hb::game::DynamicEntityKind::Fan) {
            EXPECT_TRUE(e.flag_super);
            EXPECT_TRUE(e.flag_up);
        }
    }

    // Fan emits 2 items (FanBody+Fanblades) and MouseTrap emits 2 items (#base+#bar) -> 11 + 2 = 13 items total
    std::vector<hb::game::DynamicRenderItem> items;
    dw.collect_render_items(1.0f, items);
    EXPECT_TRUE(items.size() == 13);
    bool saw_blades = false;
    for (const auto& item : items) {
        EXPECT_TRUE(is_finite_mat4(item.model_matrix));
        if (item.asset_path == "Meshes/Fanblades.MESH") {
            saw_blades = true;
        }
    }
    EXPECT_TRUE(saw_blades);
}

void test_badball_collision_and_patrol() {
    hb::core::MeshWorld world;
    world.ref_points.push_back(make_ref("BADBALL <CHASE>250</CHASE><HOME>350</HOME>", 120.0f, 0.0f, 0.0f));
    hb::physics::CollisionWorld cw;
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(world, "Level2");

    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 0.0f, 0.0f});

    // Chase check: BadBall should move toward player at X=0
    const float initial_x = dw.entities().front().position.x;
    int32_t bonus_ticks = 0;
    std::vector<hb::game::GameEvent> events;
    for (int i = 0; i < 20; ++i) {
        dw.step_fixed(ball, cw, bonus_ticks, &events);
    }
    EXPECT_TRUE(dw.entities().front().position.x < initial_x);

    // Direct contact bounce check
    ball.position = dw.entities().front().position + hb::math::Vec3{40.0f, 0.0f, 0.0f};
    ball.velocity = {-2.0f, 0.0f, 0.0f};
    events.clear();
    dw.step_fixed(ball, cw, bonus_ticks, &events);
    EXPECT_TRUE(has_event(events, hb::game::GameEvent::Kind::BumperHit));
    EXPECT_TRUE(is_finite_vec3(ball.velocity));
    EXPECT_TRUE(ball.velocity.x > 0.0f);
}

void test_fan_wind_and_speed_cylinder() {
    hb::core::MeshWorld world;
    world.ref_points.push_back(make_ref("FAN(SUPER)(UP)", 0.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("SPEEDCYLINDER", 1000.0f, 0.0f, 0.0f));
    hb::physics::CollisionWorld cw;
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(world, "LevelUp");

    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 60.0f, 0.0f});
    int32_t bonus_ticks = 0;
    std::vector<hb::game::GameEvent> events;
    for (int i = 0; i < 10; ++i) {
        dw.step_fixed(ball, cw, bonus_ticks, &events);
    }
    EXPECT_TRUE(ball.velocity.y > 0.35f);
    EXPECT_TRUE(ball.velocity.x < -0.5f);  // Blows along housing forward (-X) with upward lift

    // Move near SpeedCylinder: first 5 ticks arm CHARGING without launching, then launch at tick 300 (3.0 s)
    hb::physics::BallPhysics::reset(ball, {1000.0f, 0.0f, 0.0f});
    events.clear();
    for (int i = 0; i < 5; ++i) {
        dw.step_fixed(ball, cw, bonus_ticks, &events);
    }
    EXPECT_TRUE(ball.velocity.z < 0.5f);
    EXPECT_TRUE(!has_event(events, hb::game::GameEvent::Kind::SpeedPad));

    for (int i = 0; i < 296; ++i) {
        hb::physics::BallPhysics::reset(ball, {1000.0f, 0.0f, 0.0f});
        dw.step_fixed(ball, cw, bonus_ticks, &events);
    }
    EXPECT_TRUE(ball.velocity.z >= 25.0f);
    EXPECT_TRUE(has_event(events, hb::game::GameEvent::Kind::SpeedPad));
}

void test_timebutton_secret_glassbonus_and_reset() {
    hb::core::MeshWorld world;
    world.ref_points.push_back(make_ref("TIMEBUTTON", 0.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("SECRET", 500.0f, 0.0f, 0.0f));
    world.ref_points.push_back(make_ref("GLASSBONUS", 1000.0f, 0.0f, 0.0f));
    hb::physics::CollisionWorld cw;
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(world, "LevelUp");

    hb::physics::BallState ball;
    int32_t bonus_ticks = 0;
    std::vector<hb::game::GameEvent> events;

    // Collect TimeButton once
    hb::physics::BallPhysics::reset(ball, {0.0f, 0.0f, 0.0f});
    dw.step_fixed(ball, cw, bonus_ticks, &events);
    EXPECT_TRUE(bonus_ticks == 1000);
    EXPECT_TRUE(ball.score == 500);
    // Second tick should NOT double-award
    bonus_ticks = 0;
    dw.step_fixed(ball, cw, bonus_ticks, &events);
    EXPECT_TRUE(bonus_ticks == 0);
    EXPECT_TRUE(ball.score == 500);

    // Collect Secret once
    ball.position = {500.0f, 0.0f, 0.0f};
    dw.step_fixed(ball, cw, bonus_ticks, &events);
    EXPECT_TRUE(ball.score == 1500);
    dw.step_fixed(ball, cw, bonus_ticks, &events);
    EXPECT_TRUE(ball.score == 1500);

    // Smash GlassBonus & verify render item swaps to smashed mesh
    ball.position = {1000.0f, 0.0f, 0.0f};
    dw.step_fixed(ball, cw, bonus_ticks, &events);
    EXPECT_TRUE(ball.score == 2000);
    std::vector<hb::game::DynamicRenderItem> items;
    dw.collect_render_items(1.0f, items);
    EXPECT_TRUE(items.size() == 1);  // TimeButton & Secret hidden after collection
    EXPECT_TRUE(items.front().asset_path == "Meshes/GlassBonus-Smashed.MESH");

    // Reset restores all 3 collectibles
    dw.reset();
    items.clear();
    dw.collect_render_items(1.0f, items);
    EXPECT_TRUE(items.size() == 3);
    bool restored_intact_glass = false;
    for (const auto& item : items) {
        if (item.asset_path == "Meshes/GlassBonus.MESH") {
            restored_intact_glass = true;
        }
    }
    EXPECT_TRUE(restored_intact_glass);
}

void test_mousetrap_snap_shatter_and_rearm() {
    hb::core::MeshWorld world;
    world.ref_points.push_back(make_ref("MOUSETRAP", 0.0f, 0.0f, 0.0f));
    hb::physics::CollisionWorld cw;
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(world, "Level2");

    EXPECT_TRUE(dw.entities().size() == 1);
    const auto& trap = dw.entities()[0];
    EXPECT_TRUE(trap.sub_state == 0 && std::abs(trap.anim_angle) < 1e-6f);

    // Armed renders flat base + open wire bar
    std::vector<hb::game::DynamicRenderItem> items;
    dw.collect_render_items(1.0f, items);
    EXPECT_TRUE(items.size() == 2 &&
                items[0].asset_path == "Levels/MouseTrap.MESHWORLD#base" &&
                items[1].asset_path == "Levels/MouseTrap.MESHWORLD#bar");

    // Stepping onto trigger pedal snaps bar + plays Snap + triggers instant shatter with 1s hold
    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 36.0f, 100.0f});
    int32_t bonus_ticks = 0;
    std::vector<hb::game::GameEvent> events;
    dw.step_fixed(ball, cw, bonus_ticks, &events);
    bool saw_snap = false;
    bool saw_break = false;
    for (const auto& ev : events) {
        if (ev.sfx_hint == "Snap") saw_snap = true;
        if (ev.kind == hb::game::GameEvent::Kind::Shatter && ev.sfx_hint == "BallBreak") saw_break = true;
    }
    EXPECT_TRUE(saw_snap && saw_break);
    EXPECT_TRUE(ball.needs_respawn && ball.death_pending &&
                ball.shatter_hold_ticks == hb::physics::BallState::kShatterHoldTicks);
    EXPECT_TRUE(trap.sub_state == 1);

    // Fast 6-tick (60 ms) snap closes wire bar completely to pi rad
    for (int t = 0; t < hb::game::DynamicWorld::kMouseTrapSnapTicks; ++t) {
        dw.step_kinematics_pre_physics();
    }
    EXPECT_TRUE(trap.sub_state == 2 && std::abs(trap.anim_angle - hb::math::kPi) < 1e-4f);

    // Hold closed 200 ticks then re-arm smoothly in 40 ticks
    for (int t = 0; t < hb::game::DynamicWorld::kMouseTrapHoldTicks; ++t) {
        dw.step_kinematics_pre_physics();
    }
    EXPECT_TRUE(trap.sub_state == 3);
    for (int t = 0; t < hb::game::DynamicWorld::kMouseTrapRearmTicks; ++t) {
        dw.step_kinematics_pre_physics();
    }
    EXPECT_TRUE(trap.sub_state == 0 && std::abs(trap.anim_angle) < 1e-5f);

    // Immediate re-arm on reset_ball_interactions() and reset()
    hb::physics::BallPhysics::reset(ball, {0.0f, 36.0f, 100.0f});
    dw.step_fixed(ball, cw, bonus_ticks, nullptr);
    EXPECT_TRUE(trap.sub_state == 1);
    dw.reset_ball_interactions();
    EXPECT_TRUE(trap.sub_state == 0 && std::abs(trap.anim_angle) < 1e-6f);
    dw.step_fixed(ball, cw, bonus_ticks, nullptr);
    dw.reset();
    EXPECT_TRUE(trap.sub_state == 0 && std::abs(trap.anim_angle) < 1e-6f);

#if defined(HAMSTERBALL_ASSETS_DIR)
    // Verify ALL real MouseTrap instances across Race 3 (3) and Race 14 (2)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    struct TrapCase { const char* file; const char* stem; size_t expected_count; };
    const TrapCase cases[] = {
        {"Level2.MESHWORLD", "Level2", 3},
        {"Level10.MESHWORLD", "Level10", 2},
    };
    for (const auto& tc : cases) {
        const fs::path p = levels_dir / tc.file;
        if (!fs::exists(p)) {
            continue;
        }
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(p.string());
        EXPECT_TRUE(loaded.ok);
        hb::physics::CollisionWorld rcw;
        rcw.build_from_meshworld(loaded.world);
        hb::game::DynamicWorld rdw;
        rdw.build_from_meshworld(loaded.world, tc.stem);
        EXPECT_TRUE(rdw.count_kind(hb::game::DynamicEntityKind::MouseTrap) == tc.expected_count);

        for (size_t i = 0; i < rdw.entities().size(); ++i) {
            if (rdw.entities()[i].kind != hb::game::DynamicEntityKind::MouseTrap) {
                continue;
            }
            rdw.reset();
            const auto& mt = rdw.entities()[i];
            EXPECT_TRUE(mt.sub_state == 0 && std::abs(mt.anim_angle) < 1e-6f);
            const hb::math::Quat q =
                hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, mt.base_rot_rad.y);
            const hb::math::Vec3 pedal_world = mt.position + q.rotate({0.0f, 36.0f, 100.0f});
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(b, pedal_world);
            events.clear();
            rdw.step_interactions_post_physics(b, rcw, bonus_ticks, &events);
            EXPECT_TRUE(b.needs_respawn && b.shatter_hold_ticks == hb::physics::BallState::kShatterHoldTicks);
            EXPECT_TRUE(rdw.entities()[i].sub_state == 1);
            rdw.reset();
            EXPECT_TRUE(rdw.entities()[i].sub_state == 0 && std::abs(rdw.entities()[i].anim_angle) < 1e-6f);
        }
    }
#endif
}

void test_hamster_mesh_animations_and_ball_fx() {
    hb::physics::CollisionWorld cw;
    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 50.0f, 0.0f});
    EXPECT_TRUE(ball.hamster_frame == hb::physics::HamsterAnimFrame::Waiting);

    // Rolling fast cycles through Trot1 -> Trot2 -> Trot3 -> StrideNeutral (Hamster.MESH)
    bool saw_trot1 = false;
    bool saw_trot2 = false;
    bool saw_trot3 = false;
    bool saw_neutral = false;
    for (int i = 0; i < 60; ++i) {
        ball.velocity = {0.0f, 0.0f, 4.0f};
        hb::physics::BallPhysics::step_fixed(ball, cw);
        switch (ball.hamster_frame) {
            case hb::physics::HamsterAnimFrame::Trot1: saw_trot1 = true; break;
            case hb::physics::HamsterAnimFrame::Trot2: saw_trot2 = true; break;
            case hb::physics::HamsterAnimFrame::Trot3: saw_trot3 = true; break;
            case hb::physics::HamsterAnimFrame::StrideNeutral: saw_neutral = true; break;
            default: break;
        }
    }
    EXPECT_TRUE(saw_trot1 && saw_trot2 && saw_trot3 && saw_neutral);

    // Dizzy state advances halo angle and emits finite halo matrix
    ball.impact_count = 60;
    const float prev_halo = ball.dizzy_halo_angle;
    hb::physics::BallPhysics::step_fixed(ball, cw);
    EXPECT_TRUE(ball.hamster_frame == hb::physics::HamsterAnimFrame::Dizzy);
    EXPECT_TRUE(ball.dizzy_halo_angle != prev_halo);
    EXPECT_TRUE(is_finite_mat4(ball.dizzy_halo_model_matrix(1.0f)));

    // Victory state on goal_reached advances victory_anim_time
    ball.impact_count = 0;
    ball.goal_reached = true;
    hb::physics::BallPhysics::step_fixed(ball, cw);
    EXPECT_TRUE(ball.hamster_frame == hb::physics::HamsterAnimFrame::Victory);
    EXPECT_TRUE(ball.victory_anim_time > 0.0f);
    EXPECT_TRUE(is_finite_mat4(ball.hamster_model_matrix(1.0f)));

    // Shatter FX halves
    ball.shatter_fx_ticks = hb::physics::BallState::kShatterHoldTicks;
    ball.shatter_origin = {10.0f, 20.0f, 30.0f};
    EXPECT_TRUE(ball.shatter_fx_alpha() > 0.99f);
    EXPECT_TRUE(is_finite_mat4(ball.shatter_half_model_matrix(0)));
    EXPECT_TRUE(is_finite_mat4(ball.shatter_half_model_matrix(1)));
}

void test_gear_z_fighting_micro_offset() {
    hb::core::MeshWorld world;
    world.ref_points.push_back(make_ref("GEAR", 100.0f, 200.0f, 300.0f));
    world.ref_points.push_back(make_ref("GEAR01", 100.0f, 200.0f, 300.0f));

    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(world, "LevelImpossible");
    EXPECT_TRUE(dw.size() == 2);

    // Physics positions remain identical.
    EXPECT_TRUE(std::abs(dw.entities()[0].position.x - dw.entities()[1].position.x) < 1e-4f);
    EXPECT_TRUE(std::abs(dw.entities()[0].position.y - dw.entities()[1].position.y) < 1e-4f);
    EXPECT_TRUE(std::abs(dw.entities()[0].position.z - dw.entities()[1].position.z) < 1e-4f);

    // Visual render matrices receive distinct micro-offsets along local spin axis.
    std::vector<hb::game::DynamicRenderItem> items;
    dw.collect_render_items(1.0f, items);
    EXPECT_TRUE(items.size() == 2);
    EXPECT_TRUE(std::abs(items[0].model_matrix.at(3, 0) - items[1].model_matrix.at(3, 0)) > 0.2f);
}

void test_dynamic_tilting_platform_collision_and_slide() {
    // Build a synthetic 400x400 flat slab collider centered at local origin (y = 0 top face).
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };
    auto slab_cw = std::make_shared<hb::physics::CollisionWorld>();
    std::vector<hb::physics::CollisionTriangle> tris;
    // Left-handed CW winding so geometric normal (v1 - v0) x (v2 - v0) points +Y upward.
    tris.push_back(make_tri({-200.0f, 0.0f, -200.0f}, {200.0f, 0.0f, 200.0f}, {200.0f, 0.0f, -200.0f}));
    tris.push_back(make_tri({-200.0f, 0.0f, -200.0f}, {-200.0f, 0.0f, 200.0f}, {200.0f, 0.0f, 200.0f}));
    slab_cw->build_from_triangles(std::move(tris));

    hb::core::MeshWorld world;
    world.ref_points.push_back(make_ref("WOBBLY1", 0.0f, 0.0f, 0.0f));
    hb::physics::CollisionWorld empty_world;

    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(world, "Level7");
    dw.register_prefab_collider("Levels/Level7-Wobbly1.MESHWORLD", slab_cw);
    EXPECT_TRUE(dw.size() == 1);
    EXPECT_TRUE(dw.loaded_collider_count() == 1);

    hb::game::RaceDefinition dummy_race;
    dummy_race.display_name = "SynthWobbly";
    dummy_race.time_pool_sec = 60.0f;

    hb::physics::BallState ball;
    hb::game::RaceController rc;
    // Drop slightly off-center so the reactive Wobbly platform tilts toward +X and slides the ball.
    rc.start_race(dummy_race, {60.0f, 45.0f, 0.0f}, ball, true);

    bool ever_grounded = false;
    float max_lateral_disp = 0.0f;
    for (int t = 0; t < 150; ++t) {
        rc.step_fixed(ball, empty_world, {0.0f, 0.0f, 0.0f}, 0.0f, nullptr, &dw);
        EXPECT_TRUE(is_finite_vec3(ball.position));
        EXPECT_TRUE(is_finite_vec3(ball.velocity));
        if (ball.on_ground) {
            ever_grounded = true;
        }
        max_lateral_disp = std::max(max_lateral_disp, std::hypot(ball.position.x, ball.position.z));
    }

    EXPECT_TRUE(ever_grounded);
    EXPECT_TRUE(ball.position.y > -60.0f);  // Supported on wobbling slab (no fall-through)
    EXPECT_TRUE(max_lateral_disp > 68.0f);  // Reactive tilt slides off-center ball outward
}

void test_wobbly_race_real_floor_collision() {
#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    const fs::path level7_path = levels_dir / "Level7.MESHWORLD";
    if (!fs::exists(level7_path)) {
        std::cout << "[Skip] Level7.MESHWORLD not present; skipping real Wobbly Race collision test.\n";
        return;
    }

    const auto wres = hb::core::MeshWorldLoader::load_from_file(level7_path.string());
    EXPECT_TRUE(wres.ok);

    hb::physics::CollisionWorld cw;
    cw.build_from_meshworld(wres.world);

    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(wres.world, "Level7");
    dw.load_prefab_colliders(levels_dir.string());
    EXPECT_TRUE(dw.loaded_collider_count() >= 8);

    // Drop ball directly onto the center of WOBBLY1 (-181.0, -12.5, -402.0) — top face at ~0.0.
    hb::game::RaceDefinition race;
    race.display_name = "Wobbly Race";
    race.time_pool_sec = 60.0f;

    hb::physics::BallState ball;
    hb::game::RaceController rc;
    rc.start_race(race, {-181.0f, 40.0f, -402.0f}, ball, true);

    bool ever_grounded = false;
    for (int t = 0; t < 200; ++t) {
        rc.step_fixed(ball, cw, {0.0f, 0.0f, 0.0f}, 0.0f, nullptr, &dw);
        EXPECT_TRUE(is_finite_vec3(ball.position));
        EXPECT_TRUE(is_finite_vec3(ball.velocity));
        if (ball.on_ground) {
            ever_grounded = true;
        }
    }

    std::cout << "[Wobbly] colliders=" << dw.loaded_collider_count()
              << " final_pos=(" << ball.position.x << ", " << ball.position.y << ", "
              << ball.position.z << ") grounded_seen=" << (ever_grounded ? 1 : 0) << "\n";
    EXPECT_TRUE(ever_grounded);
    EXPECT_TRUE(ball.position.y > -120.0f && ball.position.y < 140.0f);
#endif
}

void test_all_15_races_smoke_with_dynamic_entities() {
#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path assets_dir(HAMSTERBALL_ASSETS_DIR);
    const fs::path racedata_path = assets_dir / "RaceData.xml";
    const fs::path levels_dir = assets_dir / "Levels";
    if (!fs::exists(racedata_path) || !fs::exists(levels_dir)) {
        std::cout << "[Skip] Local assets/ not present; skipping 15-race dynamic entity smoke test.\n";
        return;
    }

    hb::game::RaceCatalog catalog;
    std::string err;
    EXPECT_TRUE(hb::game::RaceCatalog::load_from_file(racedata_path.string(), catalog, err));
    EXPECT_TRUE(catalog.size() == 15);

    size_t total_entities = 0;
    std::vector<hb::game::DynamicRenderItem> items;
    for (size_t i = 0; i < catalog.size(); ++i) {
        const auto* race = catalog.at(i);
        EXPECT_TRUE(race != nullptr);
        const fs::path level_path = levels_dir / race->level_file;
        const auto wres = hb::core::MeshWorldLoader::load_from_file(level_path.string());
        EXPECT_TRUE(wres.ok);

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, level_path.stem().string());
        dw.load_prefab_colliders(levels_dir.string());
        total_entities += dw.size();

        hb::physics::BallState ball;
        const auto spawn = cw.find_spawn_position(hb::physics::BallState::kNormalRadius)
                               .value_or(hb::math::Vec3{0.0f, 50.0f, 0.0f});
        hb::game::RaceController rc;
        rc.start_race(*race, spawn, ball, true);

        for (int t = 0; t < 100; ++t) {
            rc.step_fixed(ball, cw, {0.0f, 0.0f, 1.0f}, 0.25f, nullptr, &dw);
            EXPECT_TRUE(is_finite_vec3(ball.position));
            EXPECT_TRUE(is_finite_vec3(ball.velocity));
        }

        items.clear();
        dw.collect_render_items(1.0f, items);
        for (const auto& item : items) {
            EXPECT_TRUE(is_finite_mat4(item.model_matrix));
        }
    }

    std::cout << "[Smoke] 15/15 races stepped 100 ticks with " << total_entities
              << " total dynamic entities (0 NaN, 0 crash).\n";
    EXPECT_TRUE(total_entities >= 80);
#endif
}

void test_catapult_cup_delay_and_repeatable() {
    hb::core::MeshWorld mw;
    hb::core::RefPoint cat;
    cat.name = "Catapult";
    cat.position = {0.0f, 0.0f, 0.0f};
    mw.ref_points.push_back(cat);

    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(mw, "Level4");
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Catapult) == 1);

    hb::physics::CollisionWorld cw;
    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 26.0f, 5.0f});  // Outer frame/hinge (NOT inner cup)
    int32_t bonus = 0;
    std::vector<hb::game::GameEvent> evs;
    for (int t = 0; t < 150; ++t) {
        dw.step_fixed(ball, cw, bonus, &evs);
    }
    EXPECT_TRUE(ball.velocity.y < 1.0f);
    EXPECT_TRUE(evs.empty());

    // Enter inner blue cup (0.3, -20.3, 96.0) — must charge ~1.0s (100 ticks) before launching
    auto run_launch_cycle = [&](int cycle) {
        hb::physics::BallPhysics::reset(ball, {0.3f, 6.0f, 96.0f});
        bool launched = false;
        int launch_tick = -1;
        for (int t = 1; t <= 120; ++t) {
            evs.clear();
            dw.step_fixed(ball, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.sfx_hint == "Catapult") {
                    launched = true;
                    launch_tick = t;
                }
            }
            if (t == 50) {
                // At 0.5s still charging, must NOT have launched yet
                EXPECT_TRUE(!launched);
            }
            if (launched) {
                break;
            }
        }
        EXPECT_TRUE(launched);
        EXPECT_TRUE(launch_tick >= 95 && launch_tick <= 105);
        EXPECT_TRUE(ball.velocity.y > 10.0f);
        EXPECT_TRUE(ball.velocity.z < -4.0f);
        (void)cycle;
    };

    run_launch_cycle(1);

    // Move ball clear of cup while cooldown expires so catapult re-arms cleanly
    hb::physics::BallPhysics::reset(ball, {0.3f, 20.0f, -200.0f});
    for (int t = 0; t < 100; ++t) {
        dw.step_fixed(ball, cw, bonus, nullptr);
    }
    run_launch_cycle(2);

    // Verify reset_ball_interactions() cancels mid-charge cleanly
    hb::physics::BallPhysics::reset(ball, {0.3f, 6.0f, 96.0f});
    for (int t = 0; t < 40; ++t) {
        dw.step_fixed(ball, cw, bonus, nullptr);
    }
    dw.reset_ball_interactions();
    EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[0].state_ticks == 0);
}

void test_vacuum_suction_lift_and_reset() {
    hb::core::MeshWorld mw;
    mw.ref_points.push_back({"VAC-IN-1", {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, false, {}});
    mw.ref_points.push_back({"VAC-OUT-1", {0.0f, 250.0f, 50.0f}, {0.0f, 0.0f, 0.0f}, false, {}});
    mw.ref_points.push_back({"VAC-VEC-1", {0.0f, 250.0f, 70.0f}, {0.0f, 0.0f, 0.0f}, false, {}});

    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(mw, "LevelUp");
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::VacuumTube) == 1);

    hb::physics::CollisionWorld cw;
    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {10.0f, 10.0f, 0.0f});

    bool saw_suck_sfx = false;
    bool saw_popout_sfx = false;
    int32_t bonus = 0;
    std::vector<hb::game::GameEvent> evs;
    for (int t = 0; t < 150; ++t) {
        evs.clear();
        dw.step_kinematics_pre_physics();
        hb::physics::BallPhysics::step_fixed(ball, cw);
        dw.step_interactions_post_physics(ball, cw, bonus, &evs);
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "Vac-o-sux") saw_suck_sfx = true;
            if (ev.sfx_hint == "Popout") saw_popout_sfx = true;
        }
        if (saw_popout_sfx) {
            break;
        }
    }
    EXPECT_TRUE(saw_suck_sfx);
    EXPECT_TRUE(saw_popout_sfx);
    EXPECT_TRUE(ball.position.y >= 240.0f);
    EXPECT_TRUE(ball.velocity.z > 4.0f);
    EXPECT_TRUE(!ball.in_tube);

    // Control must be fully restored shortly after exit
    for (int t = 0; t < 15; ++t) {
        hb::physics::BallPhysics::step_fixed(ball, cw);
    }
    EXPECT_TRUE(ball.no_control_timer == 0);
}

void test_neon_tube_decal_platform_and_master_launch() {
    // 1. T:TUBETOP decal geom must produce 0 solid triangles
    hb::core::MeshWorld decal_mw;
    decal_mw.vertices = {
        {-50.0f, 0.0f, -50.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f},
        { 50.0f, 0.0f, -50.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f},
        { 50.0f, 0.0f,  50.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f},
    };
    hb::core::MeshGeom g;
    g.name = "T:TUBETOP";
    g.flags.is_decal = true;
    g.indices = {0, 1, 2};
    decal_mw.geoms.push_back(g);

    hb::physics::CollisionWorld decal_cw;
    decal_cw.build_from_meshworld(decal_mw);
    EXPECT_TRUE(decal_cw.solid_triangles().empty());

    // 2. NeonPlatform descends carrying ball down and resets cleanly
    hb::core::MeshWorld neon_mw;
    neon_mw.ref_points.push_back({"NEONPLATFORM", {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, false, {}});
    hb::game::DynamicWorld neon_dw;
    neon_dw.build_from_meshworld(neon_mw, "LevelDark");
    EXPECT_TRUE(neon_dw.count_kind(hb::game::DynamicEntityKind::NeonPlatform) == 1);

    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 36.0f, 0.0f});
    int32_t bonus = 0;
    std::vector<hb::game::GameEvent> evs;
    bool saw_neon_ride = false;
    for (int t = 0; t < 110; ++t) {
        evs.clear();
        neon_dw.step_fixed(ball, decal_cw, bonus, &evs);
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "NeonRide") saw_neon_ride = true;
        }
    }
    EXPECT_TRUE(saw_neon_ride);
    EXPECT_TRUE(neon_dw.entities()[0].position.y <= -300.0f);
    EXPECT_TRUE(ball.position.y < -250.0f);
    neon_dw.reset_ball_interactions();
    EXPECT_TRUE(std::abs(neon_dw.entities()[0].position.y) < 1e-3f &&
                neon_dw.entities()[0].sub_state == 0);

    // 3. E:LAUNCH + LAUNCHPOINT repeatable upward launch (Master Race cannon)
    hb::core::MeshWorld launch_mw;
    launch_mw.ref_points.push_back({"LAUNCHPOINT", {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, false, {}});
    launch_mw.vertices = {
        {-40.0f, 0.0f, -40.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f},
        { 40.0f, 0.0f, -40.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f},
        { 40.0f, 0.0f,  40.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f},
        {-40.0f, 0.0f,  40.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f},
    };
    hb::core::MeshGeom lg;
    lg.name = "E:LAUNCH";
    lg.flags.no_render = true;
    lg.indices = {0, 1, 2, 0, 2, 3};
    launch_mw.geoms.push_back(lg);

    hb::physics::CollisionWorld launch_cw;
    launch_cw.build_from_meshworld(launch_mw);
    hb::physics::BallPhysics::reset(ball, {0.0f, 10.0f, 0.0f});
    std::vector<hb::physics::PhysicsEvent> pevs;
    hb::physics::BallPhysics::step_fixed(ball, launch_cw, &pevs);
    EXPECT_TRUE(ball.velocity.y >= 20.0f);
    EXPECT_TRUE(ball.launch_cooldown > 0);
    std::vector<hb::game::GameEvent> gevs;
    hb::game::EventDispatcher::translate(pevs, ball, gevs);
    bool saw_explode = false;
    for (const auto& ge : gevs) {
        if (ge.sfx_hint == "explode") saw_explode = true;
    }
    EXPECT_TRUE(saw_explode);
}

void test_batch2_real_levels_if_available() {
#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (!fs::exists(levels_dir / "Level4.MESHWORLD") ||
        !fs::exists(levels_dir / "LevelUp.MESHWORLD") ||
        !fs::exists(levels_dir / "LevelDark.MESHWORLD") ||
        !fs::exists(levels_dir / "Level10.MESHWORLD")) {
        return;
    }

    // 1. Race 5 (Level4 / Tower): Catapult cup launch after ~1s onto far platform
    {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level4.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level4");
        dw.load_prefab_colliders(levels_dir.string());
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {1630.0f, -214.0f, -788.4f});
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        bool launched = false;
        for (int t = 0; t < 280; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            std::vector<hb::game::GameEvent> evs;
            dw.step_interactions_post_physics(ball, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.sfx_hint == "Catapult") launched = true;
            }
        }
        EXPECT_TRUE(launched);
        EXPECT_TRUE(!ball.death_pending);
        EXPECT_TRUE(ball.position.z < -1250.0f);
    }

    // 2. Race 6 (LevelUp / Up): VacuumTube lifts ball upward > 220 units with restored control
    {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "LevelUp.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "LevelUp");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::VacuumTube) == 2);
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {-122.8f, -4170.0f, 123.0f});
        int32_t bonus = 0;
        bool popped = false;
        for (int t = 0; t < 160; ++t) {
            dw.step_kinematics_pre_physics();
            hb::physics::BallPhysics::step_fixed(ball, cw);
            std::vector<hb::game::GameEvent> evs;
            dw.step_interactions_post_physics(ball, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.sfx_hint == "Popout") popped = true;
            }
        }
        EXPECT_TRUE(popped);
        EXPECT_TRUE(ball.position.y > -3960.0f);
        EXPECT_TRUE(!ball.in_tube);
    }

    // 3. Race 7 (LevelDark / Neon): Ball drops cleanly through T:TUBETOP onto NEONPLATFORM
    {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "LevelDark.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "LevelDark");
        dw.load_prefab_colliders(levels_dir.string());
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {1222.2f, -1220.0f, -1597.1f});
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        bool neon_ride = false;
        for (int t = 0; t < 130; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            std::vector<hb::game::GameEvent> evs;
            dw.step_interactions_post_physics(ball, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.sfx_hint == "NeonRide") neon_ride = true;
            }
        }
        EXPECT_TRUE(neon_ride);
        EXPECT_TRUE(ball.position.y < -1535.0f);
    }

    // 4. Race 14 (Level10 / Master): E:LAUNCH shoots ball around arch, hits POPOUT, lands safely
    {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level10.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {2328.5f, -5095.0f, -1817.7f});
        bool launched = false;
        bool popped = false;
        for (int t = 0; t < 260; ++t) {
            std::vector<hb::physics::PhysicsEvent> pevs;
            hb::physics::BallPhysics::step_fixed(ball, cw, &pevs);
            for (const auto& pe : pevs) {
                if (pe.trigger == hb::physics::TriggerKind::Launch) launched = true;
                if (pe.trigger == hb::physics::TriggerKind::PopOut) popped = true;
            }
        }
        EXPECT_TRUE(launched);
        EXPECT_TRUE(popped);
        EXPECT_TRUE(!ball.death_pending);
    }
#endif
}

void test_batch3_reactive_wobbly_and_toob_spinny() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Synthetic reactive Wobbly platform: flat when idle, tilts toward player weight, springs back, resets.
    {
        auto slab_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-250.0f, 0.0f, -250.0f}, {250.0f, 0.0f, 250.0f}, {250.0f, 0.0f, -250.0f}));
        tris.push_back(make_tri({-250.0f, 0.0f, -250.0f}, {-250.0f, 0.0f, 250.0f}, {250.0f, 0.0f, 250.0f}));
        slab_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld world;
        world.ref_points.push_back(make_ref("WOBBLY1", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld empty_world;

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "Level7");
        dw.register_prefab_collider("Levels/Level7-Wobbly1.MESHWORLD", slab_cw);
        EXPECT_TRUE(dw.size() == 1);

        // (a) 150 idle ticks with no ball -> stays perfectly level (not time-driven sine wave).
        for (int t = 0; t < 150; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f);
        EXPECT_TRUE(dw.entities()[0].anim_angle_secondary == 0.0f);

        // (b) Ball placed at +X (+100, 26, 0) -> platform tilts +X edge down (anim_angle_secondary < -0.05).
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {100.0f, 26.0f, 0.0f});
        ball.on_ground = true;
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        for (int t = 0; t < 80; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        EXPECT_TRUE(dw.entities()[0].anim_angle_secondary < -0.05f);
        EXPECT_TRUE(ball.position.y > -60.0f);

        // (c) Reset interactions zeroes angles and angular velocities immediately.
        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f);
        EXPECT_TRUE(dw.entities()[0].anim_angle_secondary == 0.0f);
        EXPECT_TRUE(dw.entities()[0].ang_vel_primary == 0.0f);
        EXPECT_TRUE(dw.entities()[0].ang_vel_secondary == 0.0f);

        // (d) Ball placed at +Z (0, 26, +100) -> tilts +Z edge down (anim_angle > +0.05).
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.0f, 100.0f});
        ball.on_ground = true;
        for (int t = 0; t < 80; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        const float tilted_z = dw.entities()[0].anim_angle;
        EXPECT_TRUE(tilted_z > 0.05f);

        // (e) Remove ball far away -> restoring spring damps tilt back toward level.
        hb::physics::BallPhysics::reset(ball, {0.0f, 500.0f, 0.0f});
        for (int t = 0; t < 350; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle) < 0.04f);
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle_secondary) < 0.04f);
    }

    // 2. Synthetic Toob Spinny calibration: gentle angular velocity (<0.008 rad/tick) & controllable ride.
    {
        EXPECT_TRUE(hb::game::DynamicWorld::kToobSpinnyAngularSpeed <= 0.008f);
        const float rim_speed_ups = hb::game::DynamicWorld::kToobSpinnyAngularSpeed * 330.0f * 100.0f;
        EXPECT_TRUE(rim_speed_ups < 250.0f);  // < 50% of player max speed (500 u/s)

        auto disc_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-330.0f, 0.0f, -330.0f}, {330.0f, 0.0f, 330.0f}, {330.0f, 0.0f, -330.0f}));
        tris.push_back(make_tri({-330.0f, 0.0f, -330.0f}, {-330.0f, 0.0f, 330.0f}, {330.0f, 0.0f, 330.0f}));
        disc_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld world;
        world.ref_points.push_back(make_ref("SPINNY", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld empty_world;

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "Level8");
        dw.register_prefab_collider("Levels/Level8-Spinny.MESHWORLD", disc_cw);
        EXPECT_TRUE(dw.size() == 1);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {120.0f, 26.5f, 0.0f});
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        for (int t = 0; t < 100; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(ball, {-1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        EXPECT_TRUE(is_finite_vec3(ball.position));
        EXPECT_TRUE(ball.position.y > -20.0f);
        EXPECT_TRUE(ball.position.x < 100.0f);  // Player input easily overcomes gentle spin
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 3. Real asset checks for Level7 (Wobbly) & Level8 (Toob Spinny)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (fs::exists(levels_dir / "Level7.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level7.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level7");
        dw.load_prefab_colliders(levels_dir.string());

        for (int t = 0; t < 100; ++t) {
            dw.step_idle();
        }
        const auto* w1 = &dw.entities()[0];
        for (const auto& e : dw.entities()) {
            if (e.name == "WOBBLY1") {
                w1 = &e;
                break;
            }
        }
        EXPECT_TRUE(w1->kind == hb::game::DynamicEntityKind::Wobbly);
        EXPECT_TRUE(w1->anim_angle == 0.0f && w1->anim_angle_secondary == 0.0f);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {-181.0f + 120.0f, 30.0f, -402.0f});
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        for (int t = 0; t < 80; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(w1->anim_angle_secondary < -0.04f);
        EXPECT_TRUE(ball.position.y > -120.0f);

        dw.reset_ball_interactions();
        EXPECT_TRUE(w1->anim_angle == 0.0f && w1->anim_angle_secondary == 0.0f);
    }

    if (fs::exists(levels_dir / "Level8.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level8.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level8");
        dw.load_prefab_colliders(levels_dir.string());
        bool found_spinny = false;
        float spin_start = 0.0f;
        float spin_after = 0.0f;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Spinny) {
                found_spinny = true;
                spin_start = e.anim_angle;
                break;
            }
        }
        EXPECT_TRUE(found_spinny);
        dw.step_idle();
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Spinny) {
                spin_after = e.anim_angle;
                break;
            }
        }
        EXPECT_TRUE(std::abs(std::abs(spin_after - spin_start) -
                             hb::game::DynamicWorld::kToobSpinnyAngularSpeed) < 1e-5f);
    }
#endif
}

void test_batch4_obstacles_and_fan_alignment() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Race 3 BRIDGE ('!' warning platform): idle level, tips on contact, full cycle, resets cleanly.
    {
        auto deck_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-300.0f, 0.0f, -100.0f}, {0.0f, 0.0f, 100.0f}, {0.0f, 0.0f, -100.0f}));
        tris.push_back(make_tri({-300.0f, 0.0f, -100.0f}, {-300.0f, 0.0f, 100.0f}, {0.0f, 0.0f, 100.0f}));
        deck_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld world;
        world.ref_points.push_back(make_ref("BRIDGE", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld empty_world;

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "Level2");
        dw.register_prefab_collider("Levels/Level2-Bridge.MESHWORLD", deck_cw);
        EXPECT_TRUE(dw.size() == 1);

        // Closed flush during [0..2.2s]
        for (int t = 0; t < 40; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f);

        // Automatically opens UPWARD (+Y) at t=3.5s without any ball stepping on it
        for (int t = 0; t < 310; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(dw.entities()[0].anim_angle < -1.0f);
        const hb::math::Vec3 raised_tip = dw.entities()[0].world_rot.rotate({-300.0f, 0.0f, 0.0f});
        EXPECT_TRUE(raised_tip.y > 200.0f);

        // Closes back flush at end of 6.0s cycle
        for (int t = 0; t < 250; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle) < 0.02f);

        // Reset immediately snaps phase and angle back to flat closed
        for (int t = 0; t < 350; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle) > 1.0f);
        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f);
        EXPECT_TRUE(dw.entities()[0].phase == 0.0f);
    }

    // 2. Race 4 WaterWheel: continuous X-axis rotation & YZ-plane tangential impulse.
    {
        auto wheel_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-50.0f, -200.0f, -200.0f}, {50.0f, -200.0f, 200.0f}, {50.0f, -200.0f, -200.0f}));
        tris.push_back(make_tri({-50.0f, -200.0f, -200.0f}, {-50.0f, -200.0f, 200.0f}, {50.0f, -200.0f, 200.0f}));
        wheel_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld world;
        world.ref_points.push_back(make_ref("WaterWheel", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld empty_world;

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "Level3");
        dw.register_prefab_collider("Levels/Level3-WaterWheel.MESHWORLD", wheel_cw);
        EXPECT_TRUE(dw.size() == 1);
        EXPECT_TRUE(dw.entities()[0].radius >= 300.0f);

        for (int t = 0; t < 60; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(dw.entities()[0].anim_angle < -0.5f);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 0.0f, 180.0f});
        int32_t bonus = 0;
        dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        EXPECT_TRUE(std::hypot(ball.velocity.y, ball.velocity.z) > 0.05f);
    }

    // 3. Race 8 Bonk hammer: yaw alignment, 4-phase slam cycle, and head-centered impact impulse.
    {
        hb::core::MeshWorld world;
        hb::core::RefPoint rp;
        rp.name = "Bonk";
        rp.position = {0.0f, 0.0f, 0.0f};
        rp.rotation = {0.0f, -135.0f, 0.0f};
        world.ref_points.push_back(rp);
        hb::physics::CollisionWorld empty_world;

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "Level5");
        EXPECT_TRUE(dw.size() == 1);

        // Verify initial mallet head extends toward (+0.707, 0, -0.707)
        const auto head0 = hb::game::DynamicWorld::bonk_head_world_pos(dw.entities()[0]);
        hb::math::Vec3 head_xz{head0.x, 0.0f, head0.z};
        head_xz = head_xz.normalized();
        const hb::math::Vec3 expected_dir = hb::math::Vec3{1.0f, 0.0f, -1.0f}.normalized();
        EXPECT_TRUE(head_xz.dot(expected_dir) > 0.99f);

        // Step full 140-tick cycle and check lift + slam angles
        float min_angle = 10.0f;
        float max_angle = -10.0f;
        for (int t = 0; t < 140; ++t) {
            dw.step_kinematics_pre_physics();
            min_angle = std::min(min_angle, dw.entities()[0].anim_angle);
            max_angle = std::max(max_angle, dw.entities()[0].anim_angle);
        }
        EXPECT_TRUE(max_angle > 0.80f);
        EXPECT_TRUE(min_angle < 0.0f);

        // Trigger active slam impact on ball placed at mallet head -> instant kill shatter
        dw.entities_mut()[0].sub_state = 2;
        dw.entities_mut()[0].state_ticks = 10;
        dw.entities_mut()[0].cooldown_ticks = 0;
        dw.entities_mut()[0].anim_angle = 0.2f;
        dw.entities_mut()[0].world_rot =
            hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, dw.entities()[0].base_rot_rad.y) *
            hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, 0.2f);
        const auto slam_head = hb::game::DynamicWorld::bonk_head_world_pos(dw.entities()[0]);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, slam_head + hb::math::Vec3{20.0f, 0.0f, 0.0f});
        int32_t bonus = 0;
        std::vector<hb::game::GameEvent> evs;
        dw.step_interactions_post_physics(ball, empty_world, bonus, &evs);
        bool got_thwomp = false;
        bool got_shatter = false;
        for (const auto& ev : evs) {
            if (ev.kind == hb::game::GameEvent::Kind::BumperHit && ev.sfx_hint == "Thwomp") {
                got_thwomp = true;
            }
            if (ev.kind == hb::game::GameEvent::Kind::Shatter && ev.sfx_hint == "BallBreak") {
                got_shatter = true;
            }
        }
        EXPECT_TRUE(got_thwomp);
        EXPECT_TRUE(got_shatter);
        EXPECT_TRUE(ball.needs_respawn && ball.death_pending);
        EXPECT_TRUE(ball.shatter_fx_ticks == hb::physics::BallState::kShatterHoldTicks &&
                    ball.broken_total_count == 1);

        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].sub_state == 0);
        EXPECT_TRUE((dw.entities()[0].position - dw.entities()[0].home_pos).length() < 1e-4f);
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle - (-0.05f)) < 1e-5f);
    }

    // 4. Fan visual-vs-wind alignment across 4 cardinal directions (horizontal & UP)
    {
        struct Case {
            float rot_y_deg;
            hb::math::Vec3 expected;
            bool is_up;
        };
        const Case cases[] = {
            {-180.0f, { 1.0f, 0.0f,  0.0f}, false},
            { -90.0f, { 0.0f, 0.0f,  1.0f}, false},
            {   0.0f, {-1.0f, 0.0f,  0.0f}, false},
            {  90.0f, { 0.0f, 0.0f, -1.0f}, false},
            {  90.0f, { 0.0f, 0.0f, -1.0f}, true},
        };
        hb::physics::CollisionWorld empty_world;
        for (const auto& c : cases) {
            hb::core::MeshWorld world;
            hb::core::RefPoint rp;
            rp.name = c.is_up ? "FAN(UP)" : "FAN";
            rp.position = {10.0f, 20.0f, 30.0f};
            rp.rotation = {0.0f, c.rot_y_deg, 0.0f};
            world.ref_points.push_back(rp);

            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(world, "Level5");
            const auto& fan = dw.entities()[0];
            const hb::math::Vec3 fwd = hb::game::DynamicWorld::fan_forward_dir(fan);
            EXPECT_TRUE(fwd.dot(c.expected) > 0.999f);

            std::vector<hb::game::DynamicRenderItem> items;
            dw.collect_render_items(1.0f, items);
            EXPECT_TRUE(items.size() == 2);
            const hb::math::Vec3 render_fwd =
                (items[0].model_matrix.transform_point({-1.0f, 0.0f, 0.0f}) - fan.position).normalized();
            EXPECT_TRUE(render_fwd.dot(fwd) > 0.999f);

            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, fan.position + fwd * 120.0f);
            int32_t bonus = 0;
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
            EXPECT_TRUE(ball.velocity.dot(fwd) > 0.03f);
            if (c.is_up) {
                EXPECT_TRUE(ball.velocity.y > 0.01f);
            }
        }
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 5. Real asset checks for Level2, Level3, Level5, Arena-Expert
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";

    if (fs::exists(levels_dir / "Level2.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level2.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level2");
        dw.load_prefab_colliders(levels_dir.string());
        bool found_bridge = false;
        hb::math::Vec3 bpos{};
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Bridge && !e.is_spinner_bridge) {
                found_bridge = true;
                bpos = e.position;
                EXPECT_TRUE(e.is_walkable_collider);
                break;
            }
        }
        EXPECT_TRUE(found_bridge);
        // Automatic upward cycle opens without requiring player ball contact.
        for (int t = 0; t < 350; ++t) {
            dw.step_idle();
        }
        bool bridge_opened_up = false;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Bridge && !e.is_spinner_bridge) {
                const auto tip = e.world_rot.rotate({-300.0f, 0.0f, 0.0f});
                bridge_opened_up = (tip.y > 200.0f);
            }
        }
        EXPECT_TRUE(bridge_opened_up);
        dw.reset_ball_interactions();
        (void)bpos;
        (void)cw;
    }

    if (fs::exists(levels_dir / "Level3.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level3.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level3");
        dw.load_prefab_colliders(levels_dir.string());
        bool has_ww = false, has_swirl = false, has_tipper = false;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::WaterWheel) {
                has_ww = (e.radius >= 300.0f && e.is_walkable_collider);
            } else if (e.kind == hb::game::DynamicEntityKind::Swirl) {
                has_swirl = (e.radius >= 200.0f && e.is_walkable_collider);
            } else if (e.kind == hb::game::DynamicEntityKind::Tipper) {
                has_tipper = e.is_walkable_collider;
            }
        }
        EXPECT_TRUE(has_ww && has_swirl && has_tipper);
    }

    if (fs::exists(levels_dir / "Level5.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level5.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level5");

        bool checked_bonk = false;
        size_t fan_count = 0;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Bonk) {
                const auto head = hb::game::DynamicWorld::bonk_head_world_pos(e);
                hb::math::Vec3 d_head{head.x - e.position.x, 0.0f, head.z - e.position.z};
                hb::math::Vec3 d_smack{e.aux_pos.x - e.position.x, 0.0f, e.aux_pos.z - e.position.z};
                if (d_head.length_sq() > 1.0f && d_smack.length_sq() > 1.0f) {
                    EXPECT_TRUE(d_head.normalized().dot(d_smack.normalized()) > 0.98f);
                    checked_bonk = true;
                }
            } else if (e.kind == hb::game::DynamicEntityKind::Fan) {
                ++fan_count;
            }
        }
        EXPECT_TRUE(checked_bonk);
        EXPECT_TRUE(fan_count == 6);

        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        size_t checked_fans = 0;
        for (const auto& e : dw.entities()) {
            if (e.kind != hb::game::DynamicEntityKind::Fan) {
                continue;
            }
            const auto fwd = hb::game::DynamicWorld::fan_forward_dir(e);
            const auto fan_m = hb::math::Mat4::translate(e.position) *
                               hb::math::Mat4::from_quat(hb::game::DynamicWorld::fan_facing_quat(e));
            const auto vis_fwd = (fan_m.transform_point({-1.0f, 0.0f, 0.0f}) - e.position).normalized();
            EXPECT_TRUE(vis_fwd.dot(fwd) > 0.999f);
            ++checked_fans;
        }
        EXPECT_TRUE(checked_fans == 6);
    }

    if (fs::exists(levels_dir / "Arena-Expert.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Arena-Expert.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Arena-Expert");
        size_t arena_fans = 0;
        for (const auto& e : dw.entities()) {
            if (e.kind != hb::game::DynamicEntityKind::Fan) {
                continue;
            }
            hb::math::Vec3 outward{e.position.x, 0.0f, e.position.z};
            if (outward.length_sq() > 1.0f) {
                outward = outward.normalized();
                const auto fwd = hb::game::DynamicWorld::fan_forward_dir(e);
                EXPECT_TRUE(fwd.dot(outward) > 0.95f);
                ++arena_fans;
            }
        }
        EXPECT_TRUE(arena_fans == 4);
    }
#endif
}

void test_allrace_badball_and_upward_bridge() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. BadBall visual-collision radius parity, floor grounding (no sinking), and bump distance.
    {
        hb::physics::CollisionWorld floor_cw;
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, 500.0f}));
        tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, -500.0f}));
        floor_cw.build_from_triangles(std::move(tris));

        hb::core::MeshWorld world;
        world.ref_points.push_back(make_ref("BADBALL", 0.0f, 0.0f, 0.0f));
        world.ref_points.push_back(make_ref("BADBALL<SIZE>18</SIZE>", 200.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "Level2");
        EXPECT_TRUE(dw.size() == 2);

        const auto& b_default = dw.entities()[0];
        const auto& b_small = dw.entities()[1];
        // Visual radius == kBadBallMeshBaseRadius * scale == collision radius
        EXPECT_TRUE(std::abs(hb::game::DynamicWorld::kBadBallMeshBaseRadius * b_default.scale - b_default.radius) < 1e-4f);
        EXPECT_TRUE(std::abs(b_default.radius - 35.0f) < 1e-4f);
        EXPECT_TRUE(std::abs(hb::game::DynamicWorld::kBadBallMeshBaseRadius * b_small.scale - b_small.radius) < 1e-4f);
        EXPECT_TRUE(std::abs(b_small.radius - 18.0f) < 1e-4f);

        // Grounded center Y == floor_y + radius (not sunk at 0)
        EXPECT_TRUE(std::abs(b_default.position.y - b_default.radius) < 1e-3f);
        EXPECT_TRUE(std::abs(b_small.position.y - b_small.radius) < 1e-3f);

        // Keep grounded after stepping physics
        hb::physics::BallState far_ball;
        hb::physics::BallPhysics::reset(far_ball, {1000.0f, 26.0f, 1000.0f});
        int32_t bonus = 0;
        for (int t = 0; t < 20; ++t) {
            dw.step_fixed(far_ball, floor_cw, bonus, nullptr);
        }
        EXPECT_TRUE(std::abs(dw.entities()[0].position.y - 35.0f) < 0.1f);
        EXPECT_TRUE(std::abs(dw.entities()[1].position.y - 18.0f) < 0.1f);

        // Exact bump contact distance == player_radius + badball_radius
        const float min_d = far_ball.radius + dw.entities()[0].radius;
        far_ball.position = dw.entities()[0].position + hb::math::Vec3{min_d + 2.0f, 0.0f, 0.0f};
        far_ball.velocity = {};
        std::vector<hb::game::GameEvent> evs;
        dw.step_interactions_post_physics(far_ball, floor_cw, bonus, &evs);
        EXPECT_TRUE(!has_event(evs, hb::game::GameEvent::Kind::BumperHit));

        far_ball.position = dw.entities()[0].position + hb::math::Vec3{min_d - 2.0f, 0.0f, 0.0f};
        far_ball.velocity = {};
        evs.clear();
        dw.step_interactions_post_physics(far_ball, floor_cw, bonus, &evs);
        EXPECT_TRUE(has_event(evs, hb::game::GameEvent::Kind::BumperHit));
    }

    // 2. Hinged '!' platform: automatic upward cycle blocks ball when raised, theme changes per race.
    {
        auto deck_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-300.0f, 0.0f, -100.0f}, {0.0f, 0.0f, 100.0f}, {0.0f, 0.0f, -100.0f}));
        tris.push_back(make_tri({-300.0f, 0.0f, -100.0f}, {-300.0f, 0.0f, 100.0f}, {0.0f, 0.0f, 100.0f}));
        deck_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld mw_l2, mw_l10, mw_l4;
        mw_l2.ref_points.push_back(make_ref("BRIDGE", 0.0f, 0.0f, 0.0f));
        mw_l10.ref_points.push_back(make_ref("BRIDGE", 0.0f, 0.0f, 0.0f));
        mw_l4.ref_points.push_back(make_ref("DRAWBRIDGE", 0.0f, 0.0f, 0.0f));

        hb::game::DynamicWorld dw2, dw10, dw4;
        dw2.build_from_meshworld(mw_l2, "Level2");
        dw10.build_from_meshworld(mw_l10, "Level10");
        dw4.build_from_meshworld(mw_l4, "Level4");
        dw2.register_prefab_collider("Levels/Level2-Bridge.MESHWORLD", deck_cw);

        // Per-race theme colors are distinct (not hardcoded blue for all races)
        EXPECT_TRUE(dw2.race_theme_color().z > dw2.race_theme_color().x);   // Level2: blue-dominant
        EXPECT_TRUE(dw10.race_theme_color().x > dw10.race_theme_color().z); // Level10: gold-dominant
        EXPECT_TRUE(dw4.race_theme_color().y > dw4.race_theme_color().z);   // Level4: yellow-dominant

        std::vector<hb::game::DynamicRenderItem> items2, items10;
        dw2.collect_render_items(1.0f, items2);
        dw10.collect_render_items(1.0f, items10);
        EXPECT_TRUE(items2.size() == 1 && items2[0].use_theme_recolor);
        EXPECT_TRUE(items10.size() == 1 && items10[0].use_theme_recolor);
        EXPECT_TRUE((items2[0].theme_color - items10[0].theme_color).length() > 0.25f);

        // Raise Level2 bridge automatically to open upward barrier, then verify ball cannot cross x=0
        for (int t = 0; t < 350; ++t) {
            dw2.step_idle();
        }
        const hb::math::Vec3 tip = dw2.entities()[0].world_rot.rotate({-300.0f, 0.0f, 0.0f});
        EXPECT_TRUE(tip.y > 200.0f);  // opened upward (+Y), never downward (-Y)

        hb::physics::CollisionWorld empty_world;
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {-160.0f, 40.0f, 0.0f});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        for (int t = 0; t < 80; ++t) {
            cols.clear();
            dw2.step_kinematics_pre_physics();
            dw2.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
        }
        EXPECT_TRUE(ball.position.x < 10.0f);  // Blocked by the upward-raised barrier wall
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 3. Real assets: verify BadBall grounding on Level2/Level6/LevelGlass & per-race bridge textures
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    for (const char* stem : {"Level2", "Level6", "LevelGlass"}) {
        const fs::path p = levels_dir / (std::string(stem) + ".MESHWORLD");
        if (!fs::exists(p)) {
            continue;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(p.string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, stem);
        hb::physics::BallState far_ball;
        hb::physics::BallPhysics::reset(far_ball, {99999.0f, 99999.0f, 99999.0f});
        int32_t bonus = 0;
        for (int t = 0; t < 10; ++t) {
            dw.step_fixed(far_ball, cw, bonus, nullptr);
        }
        for (const auto& e : dw.entities()) {
            if (e.kind != hb::game::DynamicEntityKind::BadBall) {
                continue;
            }
            const auto fh = cw.raycast(e.position + hb::math::Vec3{0.0f, e.radius, 0.0f},
                                       {0.0f, -1.0f, 0.0f}, e.radius * 3.5f);
            if (fh.has_value()) {
                EXPECT_TRUE(std::abs((e.position.y - fh->point.y) - e.radius) < 1.0f);
            }
            EXPECT_TRUE(std::abs(hb::game::DynamicWorld::kBadBallMeshBaseRadius * e.scale - e.radius) < 1e-3f);
        }
    }

    if (fs::exists(levels_dir / "Level2.MESHWORLD") && fs::exists(levels_dir / "Level10.MESHWORLD")) {
        const auto r2 = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level2.MESHWORLD").string());
        const auto r10 = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level10.MESHWORLD").string());
        EXPECT_TRUE(r2.ok && r10.ok);
        hb::game::DynamicWorld dw2, dw10;
        dw2.build_from_meshworld(r2.world, "Level2");
        dw10.build_from_meshworld(r10.world, "Level10");
        EXPECT_TRUE(dw2.race_checker_texture() == "BlueChecker.bmp");
        EXPECT_TRUE(dw10.race_checker_texture() == "GreyOutlineChecker.png");
        EXPECT_TRUE(dw2.race_checker_texture() != dw10.race_checker_texture());
    }
#endif
}

void test_race5_catapult_and_90deg_trapdoor() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Synthetic double-leaf Trapdoor (CI-safe, matches Level4-Trapdoor1/2 local bounds)
    {
        auto leaf1_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> t1;
        t1.push_back(make_tri({-47.5f, 0.0f, 0.0f}, {47.5f, 0.0f, 47.5f}, {47.5f, 0.0f, 0.0f}));
        t1.push_back(make_tri({-47.5f, 0.0f, 0.0f}, {-47.5f, 0.0f, 47.5f}, {47.5f, 0.0f, 47.5f}));
        leaf1_cw->build_from_triangles(std::move(t1));

        auto leaf2_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> t2;
        t2.push_back(make_tri({-47.5f, 0.0f, -47.5f}, {47.5f, 0.0f, 0.0f}, {47.5f, 0.0f, -47.5f}));
        t2.push_back(make_tri({-47.5f, 0.0f, -47.5f}, {-47.5f, 0.0f, 0.0f}, {47.5f, 0.0f, 0.0f}));
        leaf2_cw->build_from_triangles(std::move(t2));

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("Trapdoor", 100.0f, -10.0f, 200.0f));
        hb::physics::CollisionWorld empty_world;

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level4");
        dw.register_prefab_collider("Levels/Level4-Trapdoor1.MESHWORLD", leaf1_cw);
        dw.register_prefab_collider("Levels/Level4-Trapdoor2.MESHWORLD", leaf2_cw);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Trapdoor) == 2);

        const auto& leaf1 = dw.entities()[0];
        const auto& leaf2 = dw.entities()[1];
        EXPECT_TRUE(std::abs(leaf1.position.x - 100.0f) < 1e-3f);
        EXPECT_TRUE(std::abs(leaf1.position.y - (-0.5f)) < 1e-3f);
        EXPECT_TRUE(std::abs(leaf1.position.z - 152.5f) < 1e-3f);
        EXPECT_TRUE(leaf1.hinge_open_sign == 1.0f);
        EXPECT_TRUE(std::abs(leaf2.position.x - 100.0f) < 1e-3f);
        EXPECT_TRUE(std::abs(leaf2.position.y - (-0.5f)) < 1e-3f);
        EXPECT_TRUE(std::abs(leaf2.position.z - 247.5f) < 1e-3f);
        EXPECT_TRUE(leaf2.hinge_open_sign == -1.0f);

        // When closed (t=0), ball rests on closed doors AND triggers opening in lockstep
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {100.0f, 35.0f, 200.0f});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        for (int t = 0; t < 18; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        EXPECT_TRUE(ball.position.y >= -0.5f + 20.0f);
        EXPECT_TRUE(dw.entities()[0].phase >= 1.70f);
        EXPECT_TRUE(dw.entities()[1].phase >= 1.70f);

        // Reset and step to fully open window (t = 3.0s)
        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f && dw.entities()[0].phase == 0.0f);
        EXPECT_TRUE(dw.entities()[1].anim_angle == 0.0f && dw.entities()[1].phase == 0.0f);
        for (int t = 0; t < 300; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(std::abs(std::abs(leaf1.anim_angle) - hb::math::kPi * 0.5f) < 0.01f);
        EXPECT_TRUE(std::abs(std::abs(leaf2.anim_angle) - hb::math::kPi * 0.5f) < 0.01f);
        const hb::math::Vec3 leaf1_tip = leaf1.position + leaf1.world_rot.rotate({0.0f, 0.0f, 47.5f});
        const hb::math::Vec3 leaf2_tip = leaf2.position + leaf2.world_rot.rotate({0.0f, 0.0f, -47.5f});
        EXPECT_TRUE(leaf1_tip.y < leaf1.position.y - 46.0f);
        EXPECT_TRUE(std::abs(leaf1_tip.z - (200.0f - 47.5f)) < 1.0f);
        EXPECT_TRUE(leaf2_tip.y < leaf2.position.y - 46.0f);
        EXPECT_TRUE(std::abs(leaf2_tip.z - (200.0f + 47.5f)) < 1.0f);

        // Dropping a ball through the fully open hole falls cleanly without obstruction
        hb::physics::BallPhysics::reset(ball, {100.0f, 35.0f, 200.0f});
        for (int t = 0; t < 60; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
        }
        EXPECT_TRUE(ball.position.y < -150.0f);

        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f && dw.entities()[0].phase == 0.0f);
        EXPECT_TRUE(dw.entities()[1].anim_angle == 0.0f && dw.entities()[1].phase == 0.0f);
    }

    // 2. Synthetic Level9 TRAPDOOR spawns 1 upward-popping E:TRAPPOP hatch (closed flat until triggered)
    {
        hb::core::MeshWorld mw9;
        mw9.ref_points.push_back(make_ref("TRAPDOOR", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw9;
        dw9.build_from_meshworld(mw9, "Level9");
        EXPECT_TRUE(dw9.count_kind(hb::game::DynamicEntityKind::Trapdoor) == 1);
        EXPECT_TRUE(dw9.entities()[0].trapdoor_pop_spawner);
        EXPECT_TRUE(dw9.entities()[0].hinge_open_sign > 0.0f);
        for (int t = 0; t < 300; ++t) {
            dw9.step_idle();
        }
        EXPECT_TRUE(dw9.entities()[0].sub_state == 0 && dw9.entities()[0].anim_angle == 0.0f);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";

    // 3. Real Level4 (Race 5 / Tower): Catapult lands deep onto yellow deck + Trapdoor drops cleanly
    if (fs::exists(levels_dir / "Level4.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level4.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level4");
        dw.load_prefab_colliders(levels_dir.string());

        // Catapult extended launch test
        const hb::math::Vec3 cup{1630.0f, -214.0f, -788.4f};
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, cup);
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        bool launched = false;
        bool landed = false;
        hb::math::Vec3 land_pos{};
        hb::math::Vec3 land_norm{};
        for (int t = 0; t < 320; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            std::vector<hb::game::GameEvent> evs;
            dw.step_interactions_post_physics(ball, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.sfx_hint == "Catapult") {
                    launched = true;
                }
            }
            if (launched && !landed && t > 130 && ball.on_ground) {
                landed = true;
                land_pos = ball.position;
                land_norm = ball.ground_normal;
            }
        }
        const float horiz_dist = std::hypot(land_pos.x - cup.x, land_pos.z - cup.z);
        EXPECT_TRUE(launched);
        EXPECT_TRUE(landed);
        EXPECT_TRUE(!ball.death_pending);
        EXPECT_TRUE(horiz_dist >= 720.0f && horiz_dist <= 1050.0f);
        EXPECT_TRUE(land_norm.y > 0.9f);
        EXPECT_TRUE(std::abs(land_pos.y - (-228.2f)) < 5.0f);
        EXPECT_TRUE(ball.on_ground && ball.position.z < -1500.0f && ball.position.z > -2200.0f);

        // Trapdoor double-leaf flush alignment & open drop-through test
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Trapdoor) == 2);
        dw.reset();
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Trapdoor) {
                EXPECT_TRUE(std::abs(e.position.y - (-416.884f)) < 0.5f);
            }
        }
        for (int t = 0; t < 300; ++t) {
            dw.step_idle();
        }
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Trapdoor) {
                EXPECT_TRUE(std::abs(std::abs(e.anim_angle) - hb::math::kPi * 0.5f) < 0.01f);
            }
        }
        hb::physics::BallPhysics::reset(ball, {2078.45f, -385.0f, -1194.84f});
        for (int t = 0; t < 80; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
        }
        EXPECT_TRUE(ball.position.y < -460.0f);
    }

    // 4. Real Level10 (Race 14 / Master): Catapult still lands cleanly on upper deck
    if (fs::exists(levels_dir / "Level10.MESHWORLD")) {
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level10.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level10");
        dw.load_prefab_colliders(levels_dir.string());

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {4987.0f, -6223.0f, -3215.08f});
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        bool launched = false;
        for (int t = 0; t < 320; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            std::vector<hb::game::GameEvent> evs;
            dw.step_interactions_post_physics(ball, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.sfx_hint == "Catapult") {
                    launched = true;
                }
            }
        }
        EXPECT_TRUE(launched);
        EXPECT_TRUE(!ball.death_pending);
        EXPECT_TRUE(ball.on_ground);
        EXPECT_TRUE(ball.position.y > -6050.0f);
        EXPECT_TRUE(ball.position.z < -3750.0f && ball.position.z > -4480.0f);
    }
#endif
}

void test_race6_lifter_and_speed_cylinder() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Synthetic Lifter tests (LevelUp LIFTER + LIFTER225, and Level6 LIFTER)
    {
        auto deck_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-75.0f, 0.0f, -75.0f}, {75.0f, 0.0f, 75.0f}, {75.0f, 0.0f, -75.0f}));
        tris.push_back(make_tri({-75.0f, 0.0f, -75.0f}, {-75.0f, 0.0f, 75.0f}, {75.0f, 0.0f, 75.0f}));
        deck_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("LIFTER", 0.0f, -100.0f, 0.0f));
        mw.ref_points.push_back(make_ref("LIFTER225", 400.0f, -100.0f, 0.0f));
        hb::physics::CollisionWorld empty_world;

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "LevelUp");
        dw.register_prefab_collider("Levels/LevelUp-Lifter.MESHWORLD", deck_cw);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Lifter) == 2);
        EXPECT_TRUE(std::abs(dw.entities()[0].position.y - (-100.0f)) < 1e-3f);
        EXPECT_TRUE(std::abs(dw.entities()[1].position.y - (-100.0f)) < 1e-3f);

        float min_y0 = 1e9f, max_y0 = -1e9f;
        float min_y1 = 1e9f, max_y1 = -1e9f;
        for (int t = 0; t < 505; ++t) {
            dw.step_idle();
            const int tick = t + 1;
            min_y0 = std::min(min_y0, dw.entities()[0].position.y);
            max_y0 = std::max(max_y0, dw.entities()[0].position.y);
            min_y1 = std::min(min_y1, dw.entities()[1].position.y);
            max_y1 = std::max(max_y1, dw.entities()[1].position.y);
            if (tick == 150) {
                EXPECT_TRUE(std::abs(dw.entities()[0].position.y - (-100.0f)) < 0.1f);
            } else if (tick == 250) {
                EXPECT_TRUE(std::abs(dw.entities()[0].position.y - (-25.0f)) < 1.5f);
            } else if (tick == 350 || tick == 500) {
                EXPECT_TRUE(std::abs(dw.entities()[0].position.y - 50.0f) < 0.2f);
            } else if (tick == 501) {
                EXPECT_TRUE(dw.entities()[0].position.y < 50.0f && dw.entities()[0].position.y > -100.0f);
            } else if (tick == 505) {
                EXPECT_TRUE(std::abs(dw.entities()[0].position.y - (-100.0f)) < 0.1f);
                EXPECT_TRUE(std::abs(dw.entities()[1].position.y - (-100.0f)) < 0.1f);
            }
        }
        EXPECT_TRUE(dw.entities()[0].lifter_fast_drop && dw.entities()[1].lifter_fast_drop);
        EXPECT_TRUE(min_y0 >= -100.01f);
        EXPECT_TRUE(std::abs(max_y0 - 50.0f) < 0.5f);
        EXPECT_TRUE(min_y1 >= -100.01f);
        EXPECT_TRUE(std::abs(max_y1 - 125.0f) < 0.5f);

        dw.reset_ball_interactions();
        EXPECT_TRUE(std::abs(dw.entities()[0].position.y - (-100.0f)) < 1e-3f);
        EXPECT_TRUE(std::abs(dw.entities()[1].position.y - (-100.0f)) < 1e-3f);

        // Ride a ball smoothly from bottom (-100) to top (+50 -> ball center ~+76), then survive 50 ms drop
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, -74.0f, 0.0f});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        float max_ball_y = ball.position.y;
        for (int t = 0; t < 420; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
            max_ball_y = std::max(max_ball_y, ball.position.y);
        }
        EXPECT_TRUE(max_ball_y >= 74.0f);
        EXPECT_TRUE(ball.on_ground);
        // Step through the 50 ms drop (ticks 420..560) and confirm safe landing on lowered deck
        for (int t = 0; t < 140; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_world, nullptr, cols);
            EXPECT_TRUE(ball.position.y >= -100.0f);
        }
        EXPECT_TRUE(!ball.death_pending && !ball.needs_respawn);
        EXPECT_TRUE(ball.on_ground && std::abs(ball.position.y - (-74.0f)) < 4.0f);

        // Verify non-Race6/non-Race9 Level6-Lifter (LevelImpossible) keeps its original 7.0s cycle (2.0s drop, NOT 50 ms)
        hb::core::MeshWorld mw6;
        mw6.ref_points.push_back(make_ref("LIFTER", 0.0f, -1322.93f, 0.0f));
        hb::game::DynamicWorld dw6;
        dw6.build_from_meshworld(mw6, "LevelImpossible");
        EXPECT_TRUE(!dw6.entities()[0].lifter_fast_drop);
        const float l6_min_expected = -1322.93f - hb::game::DynamicWorld::kLevel6LifterTravel;
        EXPECT_TRUE(std::abs(dw6.entities()[0].position.y - l6_min_expected) < 1e-2f);
        float l6_min = 1e9f, l6_max = -1e9f;
        for (int t = 0; t < 700; ++t) {
            dw6.step_idle();
            const int tick = t + 1;
            l6_min = std::min(l6_min, dw6.entities()[0].position.y);
            l6_max = std::max(l6_max, dw6.entities()[0].position.y);
            if (tick == 505) {
                EXPECT_TRUE(dw6.entities()[0].position.y > -1328.0f);
            } else if (tick == 600) {
                EXPECT_TRUE(std::abs(dw6.entities()[0].position.y - (-1322.93f - hb::game::DynamicWorld::kLevel6LifterTravel * 0.5f)) < 2.0f);
            }
        }
        EXPECT_TRUE(l6_min >= l6_min_expected - 0.05f);
        EXPECT_TRUE(l6_max <= -1322.93f + 0.05f && l6_max >= -1323.5f);
    }

    // 2. Synthetic SpeedCylinder orientation, full-width trigger, 3.0s pre-launch charge & overspeed preservation
    {
        auto floor_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {500.0f, 0.0f, 1500.0f}, {500.0f, 0.0f, -500.0f}));
        tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 1500.0f}, {500.0f, 0.0f, 1500.0f}));
        floor_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld mw;
        hb::core::RefPoint rp0 = make_ref("SPEEDCYLINDER", 0.0f, 0.0f, 0.0f);
        hb::core::RefPoint rp1 = make_ref("SPEEDCYLINDER01", 0.0f, 0.0f, 500.0f);
        rp1.rotation = {0.0f, 90.0f, 0.0f};
        mw.ref_points.push_back(rp0);
        mw.ref_points.push_back(rp1);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "LevelUp");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::SpeedCylinder) == 2);

        const auto d0 = hb::game::DynamicWorld::speed_cylinder_boost_dir(dw.entities()[0]);
        const auto d1 = hb::game::DynamicWorld::speed_cylinder_boost_dir(dw.entities()[1]);
        EXPECT_TRUE(d0.dot({0.0f, 0.0f, 1.0f}) > 0.999f);
        EXPECT_TRUE(d1.dot({-1.0f, 0.0f, 0.0f}) > 0.999f);

        const float ang_before = dw.entities()[0].anim_angle;
        dw.step_idle();
        const float idle_spin = dw.entities()[0].anim_angle - ang_before;
        EXPECT_TRUE(idle_spin > 0.2f);

        // Place ball near midpoint of 145-unit cylinder width (72.5, 10, 0) -> arms CHARGING without launching
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        int32_t bonus = 0;
        std::vector<hb::game::GameEvent> evs;
        dw.step_fixed(ball, *floor_cw, bonus, &evs);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1);
        EXPECT_TRUE(ball.velocity.z < 1.0f);

        int sfx_count = 0;
        float charging_spin_late = 0.0f;
        for (int t = 1; t <= 300; ++t) {
            evs.clear();
            const float prev_ang = dw.entities()[0].anim_angle;
            dw.step_fixed(ball, *floor_cw, bonus, &evs);
            if (t == 250) {
                charging_spin_late = dw.entities()[0].anim_angle - prev_ang;
            }
            for (const auto& ev : evs) {
                if (ev.kind == hb::game::GameEvent::Kind::SpeedPad && ev.sfx_hint == "SpeedCylinder") {
                    ++sfx_count;
                }
            }
            if (t < 300) {
                EXPECT_TRUE(ball.velocity.z < 1.0f && sfx_count == 0);
            }
        }
        EXPECT_TRUE(charging_spin_late > idle_spin * 2.5f);
        EXPECT_TRUE(ball.velocity.z >= 25.0f);
        EXPECT_TRUE(sfx_count == 1);

        // Verify overspeed decays naturally over 10 ticks (not hard-clamped to max_speed=5.0) & no SFX spam
        for (int t = 0; t < 10; ++t) {
            evs.clear();
            hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, 1.0f}, 0.12f);
            dw.step_fixed(ball, *floor_cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.kind == hb::game::GameEvent::Kind::SpeedPad) {
                    ++sfx_count;
                }
            }
        }
        EXPECT_TRUE(ball.velocity.z > 18.0f);
        EXPECT_TRUE(sfx_count == 1);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (!fs::exists(levels_dir / "LevelUp.MESHWORLD")) {
        return;
    }

    const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "LevelUp.MESHWORLD").string());
    EXPECT_TRUE(wres.ok);
    hb::physics::CollisionWorld cw;
    cw.build_from_meshworld(wres.world);
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(wres.world, "LevelUp");
    dw.load_prefab_colliders(levels_dir.string());

    // 3. Real LevelUp Lifters: verify flush start, travel range, and full ride on Lifter #1
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Lifter) == 3);
    const hb::game::DynamicEntity* lifter1 = nullptr;
    const hb::game::DynamicEntity* lifter225 = nullptr;
    for (const auto& e : dw.entities()) {
        if (e.kind == hb::game::DynamicEntityKind::Lifter) {
            if (std::abs(e.home_pos.x - (-646.10f)) < 1.0f) lifter1 = &e;
            if (std::abs(e.home_pos.x - (-2545.11f)) < 1.0f) lifter225 = &e;
        }
    }
    EXPECT_TRUE(lifter1 != nullptr && lifter225 != nullptr);
    EXPECT_TRUE(std::abs(lifter1->position.y - (-3936.60f)) < 0.2f);
    EXPECT_TRUE(std::abs(lifter225->position.y - (-2938.93f)) < 0.2f);

    hb::physics::BallState lb;
    hb::physics::BallPhysics::reset(lb, {lifter1->home_pos.x, lifter1->home_pos.y + 26.0f, lifter1->home_pos.z});
    int32_t bonus = 0;
    std::vector<hb::physics::DynamicColliderInstance> cols;
    float max_lb_y = lb.position.y;
    for (int t = 0; t < 420; ++t) {
        cols.clear();
        dw.step_kinematics_pre_physics();
        dw.collect_colliders(cols);
        hb::physics::BallPhysics::step_fixed(lb, cw, nullptr, cols);
        dw.step_interactions_post_physics(lb, cw, bonus, nullptr);
        max_lb_y = std::max(max_lb_y, lb.position.y);
    }
    EXPECT_TRUE(max_lb_y >= -3762.0f);
    EXPECT_TRUE(!lb.death_pending && !lb.needs_respawn);
    EXPECT_TRUE(std::abs(lifter225->position.y - (-2713.93f)) < 0.5f);

    // Step past t = 5.05s to verify real Race 6 Lifters drop back to bottom in 50 ms (5 ticks)
    for (int t = 420; t < 505; ++t) {
        cols.clear();
        dw.step_kinematics_pre_physics();
        dw.collect_colliders(cols);
        hb::physics::BallPhysics::step_fixed(lb, cw, nullptr, cols);
        dw.step_interactions_post_physics(lb, cw, bonus, nullptr);
        if (t + 1 == 500) {
            EXPECT_TRUE(std::abs(lifter1->position.y - (-3786.60f)) < 0.5f);
            EXPECT_TRUE(std::abs(lifter225->position.y - (-2713.93f)) < 0.5f);
        }
    }
    EXPECT_TRUE(std::abs(lifter1->position.y - (-3936.60f)) < 0.2f);
    EXPECT_TRUE(std::abs(lifter225->position.y - (-2938.93f)) < 0.2f);
    for (int t = 0; t < 60; ++t) {
        cols.clear();
        dw.step_kinematics_pre_physics();
        dw.collect_colliders(cols);
        hb::physics::BallPhysics::step_fixed(lb, cw, nullptr, cols);
        dw.step_interactions_post_physics(lb, cw, bonus, nullptr);
    }
    EXPECT_TRUE(!lb.death_pending && !lb.needs_respawn);
    EXPECT_TRUE(lb.position.y >= -3936.60f);

    // 4. Real LevelUp SpeedCylinder #1 (+Z 180-deg overhead loop-back -> upper deck y=-2912.9)
    {
        dw.reset();
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {-1795.2f, -3335.0f, 1140.0f});
        int sfx = 0;
        int launch_tick = -1;
        float max_y = b.position.y;
        for (int t = 0; t < 660; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            if (sfx == 0) {
                // Roll gently onto the cylinder entry, then hold steady while charging 3.0s
                if (b.position.z < 1190.0f) {
                    hb::physics::BallPhysics::apply_force_v2(b, {0.0f, 0.0f, 1.0f}, 0.12f);
                }
            }
            hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
            std::vector<hb::game::GameEvent> evs;
            dw.step_interactions_post_physics(b, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.kind == hb::game::GameEvent::Kind::SpeedPad && ev.sfx_hint == "SpeedCylinder") {
                    ++sfx;
                    launch_tick = t;
                }
            }
            max_y = std::max(max_y, b.position.y);
            if (launch_tick >= 0 && t >= launch_tick + 320) {
                break;
            }
        }
        EXPECT_TRUE(sfx == 1 && launch_tick >= 300);
        EXPECT_TRUE(max_y > -2600.0f);
        EXPECT_TRUE(!b.death_pending && !b.needs_respawn);
        EXPECT_TRUE(b.on_ground && std::abs(b.position.y - (-2912.9f)) < 10.0f);
    }

    // 5. Real LevelUp SpeedCylinder01 #2 (-X steep curved ramp -> upper deck y>-2090)
    {
        dw.reset();
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {-2700.0f, -2687.0f, 1803.8f});
        int sfx = 0;
        int launch_tick = -1;
        for (int t = 0; t < 680; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            if (sfx == 0) {
                if (b.position.x > -2740.0f) {
                    hb::physics::BallPhysics::apply_force_v2(b, {-1.0f, 0.0f, 0.0f}, 0.12f);
                }
            } else {
                hb::physics::BallPhysics::apply_force_v2(b, {-1.0f, 0.0f, 0.0f}, 0.12f);
            }
            hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
            std::vector<hb::game::GameEvent> evs;
            dw.step_interactions_post_physics(b, cw, bonus, &evs);
            for (const auto& ev : evs) {
                if (ev.kind == hb::game::GameEvent::Kind::SpeedPad && ev.sfx_hint == "SpeedCylinder") {
                    ++sfx;
                    launch_tick = t;
                }
            }
            if (launch_tick >= 0 && t >= launch_tick + 320) {
                break;
            }
        }
        EXPECT_TRUE(sfx == 1 && launch_tick >= 300);
        EXPECT_TRUE(!b.death_pending && !b.needs_respawn);
        EXPECT_TRUE(b.on_ground && b.position.y > -2090.0f && b.position.x < -3650.0f);
    }
#endif
}

void test_race7_neon_platform_lift_flush_and_exit() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Synthetic NeonPlatform flush-landing, hold, free horizontal exit, and repeatable return (CI-safe)
    {
        hb::physics::CollisionWorld lower_cw;
        std::vector<hb::physics::CollisionTriangle> floor_tris;
        floor_tris.push_back(make_tri({-400.0f, -440.0f, -400.0f}, {400.0f, -440.0f, 400.0f}, {400.0f, -440.0f, -400.0f}));
        floor_tris.push_back(make_tri({-400.0f, -440.0f, -400.0f}, {-400.0f, -440.0f, 400.0f}, {400.0f, -440.0f, 400.0f}));
        lower_cw.build_from_triangles(std::move(floor_tris));

        auto disc_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> disc_tris;
        disc_tris.push_back(make_tri({-42.75f, 9.5f, -42.75f}, {42.75f, 9.5f, 42.75f}, {42.75f, 9.5f, -42.75f}));
        disc_tris.push_back(make_tri({-42.75f, 9.5f, -42.75f}, {-42.75f, 9.5f, 42.75f}, {42.75f, 9.5f, 42.75f}));
        disc_cw->build_from_triangles(std::move(disc_tris));

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("NEONPLATFORM", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "LevelDark");
        dw.register_prefab_collider("Levels/LevelDark-NeonPlatform.MESHWORLD", disc_cw);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::NeonPlatform) == 1);

        auto run_ride = [&]() {
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, {15.0f, 36.0f, -10.0f});
            int32_t bonus = 0;
            std::vector<hb::physics::DynamicColliderInstance> cols;
            int ride_sfx = 0;
            for (int t = 0; t < 160; ++t) {
                cols.clear();
                dw.step_kinematics_pre_physics();
                dw.collect_colliders(cols);
                hb::physics::BallPhysics::step_fixed(ball, lower_cw, nullptr, cols);
                std::vector<hb::game::GameEvent> evs;
                dw.step_interactions_post_physics(ball, lower_cw, bonus, &evs);
                for (const auto& ev : evs) {
                    if (ev.sfx_hint == "NeonRide") {
                        ++ride_sfx;
                    }
                }
            }
            const auto& plat = dw.entities()[0];
            EXPECT_TRUE(ride_sfx == 1);
            EXPECT_TRUE(std::abs((plat.position.y + 9.5f) - (-440.0f)) < 0.05f);
            EXPECT_TRUE(std::abs(ball.position.y - (-414.0f)) < 2.0f);
            EXPECT_TRUE(!ball.in_tube && ball.no_control_timer == 0 && ball.on_ground);

            // Lift remains flush at bottom while player sits stationary on it
            for (int t = 0; t < 60; ++t) {
                cols.clear();
                dw.step_kinematics_pre_physics();
                dw.collect_colliders(cols);
                hb::physics::BallPhysics::step_fixed(ball, lower_cw, nullptr, cols);
                dw.step_interactions_post_physics(ball, lower_cw, bonus, nullptr);
            }
            EXPECT_TRUE(plat.sub_state == 2);
            EXPECT_TRUE(std::abs((plat.position.y + 9.5f) - (-440.0f)) < 0.05f);

            // Roll ball freely off onto lower floor along -Z
            for (int t = 0; t < 80; ++t) {
                cols.clear();
                dw.step_kinematics_pre_physics();
                dw.collect_colliders(cols);
                hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, -1.0f}, 0.12f);
                hb::physics::BallPhysics::step_fixed(ball, lower_cw, nullptr, cols);
                dw.step_interactions_post_physics(ball, lower_cw, bonus, nullptr);
            }
            EXPECT_TRUE(ball.position.z < -90.0f);
            EXPECT_TRUE(ball.on_ground && std::abs(ball.position.y - (-414.0f)) < 2.0f);

            // Lift automatically returns to top (home_pos.y) after ball leaves
            for (int t = 0; t < 260; ++t) {
                dw.step_kinematics_pre_physics();
                dw.step_interactions_post_physics(ball, lower_cw, bonus, nullptr);
            }
            EXPECT_TRUE(std::abs(plat.position.y) < 0.1f && plat.sub_state == 0);
        };

        run_ride();
        run_ride();  // verify repeatable second ride
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (!fs::exists(levels_dir / "LevelDark.MESHWORLD")) {
        return;
    }

    const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "LevelDark.MESHWORLD").string());
    EXPECT_TRUE(wres.ok);
    hb::physics::CollisionWorld cw;
    cw.build_from_meshworld(wres.world);
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(wres.world, "LevelDark");
    dw.load_prefab_colliders(levels_dir.string());
    EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::NeonPlatform) == 4);

    // 2. Real LevelDark Tube #0: approach from upper floor -> ride down flush -> exit freely along -Z
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {1222.21f - 90.0f, -1252.6f + 26.0f, -1597.10f});
        int32_t bonus = 0;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        for (int t = 0; t < 220; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            if (t < 45) {
                hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            }
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }

        const hb::game::DynamicEntity* plat0 = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::NeonPlatform &&
                std::abs(e.home_pos.x - 1222.21f) < 1.0f) {
                plat0 = &e;
                break;
            }
        }
        EXPECT_TRUE(plat0 != nullptr);
        EXPECT_TRUE(!ball.in_tube && ball.no_control_timer == 0 && !ball.death_pending);
        EXPECT_TRUE(std::abs((plat0->position.y + 9.5f) - (-1711.334f)) < 0.5f);

        // Roll out horizontally along open -Z exit onto lower checkerboard track
        for (int t = 0; t < 90; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, -1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(ball.position.z < -1597.10f - 100.0f);
        EXPECT_TRUE(std::abs(ball.position.y - (-1711.334f + 26.0f)) < 2.5f);
        EXPECT_TRUE(ball.on_ground && !ball.death_pending);
    }

    // 3. Verify all 4 LevelDark NeonPlatforms calibrate flush with their exact lower checkerboard floors
    {
        struct ExpectedNP {
            float x;
            float lower_floor_y;
        };
        const ExpectedNP expected[4] = {
            {1222.21f, -1711.334f},
            {1651.00f, -2400.367f},
            {3090.48f, -3313.315f},
            {5275.15f, -4763.529f},
        };
        for (const auto& exp : expected) {
            const hb::game::DynamicEntity* found = nullptr;
            for (const auto& e : dw.entities()) {
                if (e.kind == hb::game::DynamicEntityKind::NeonPlatform &&
                    std::abs(e.home_pos.x - exp.x) < 1.0f) {
                    found = &e;
                    break;
                }
            }
            EXPECT_TRUE(found != nullptr);
            EXPECT_TRUE(std::abs((found->aux_pos.y + 9.5f) - exp.lower_floor_y) < 0.5f);
        }
    }
#endif
}

void test_race8_bonk_chase_instant_kill_and_static_bridge() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Synthetic Bonk ambush trigger, raise-phase-only targeting, corridor clamp, instant kill, & reset (CI-safe)
    {
        hb::core::MeshWorld mw;
        hb::core::RefPoint bonk_rp = make_ref("Bonk", 470.90f, -547.93f, -499.57f);
        bonk_rp.rotation = {0.0f, -135.0f, 0.0f};
        mw.ref_points.push_back(bonk_rp);
        mw.ref_points.push_back(make_ref("HAMMERAREA1", 526.07f, -621.82f, -836.13f));
        mw.ref_points.push_back(make_ref("HAMMERAREA2", 820.03f, -621.82f, -531.40f));
        mw.ref_points.push_back(make_ref("HAMMERAREA3", 1160.83f, -621.82f, -1457.35f));
        mw.ref_points.push_back(make_ref("HAMMERAREA4", 1443.78f, -621.82f, -1164.39f));

        hb::physics::CollisionWorld empty_world;
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level5");
        dw.set_bonk_ambush_trigger({800.0f, -640.0f, -840.0f}, {880.0f, -540.0f, -760.0f});
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Bonk) == 1);
        EXPECT_TRUE(dw.entities()[0].path_points.size() == 4);
        EXPECT_TRUE(dw.entities()[0].bonk_requires_trigger && !dw.entities()[0].bonk_revealed);

        // Hidden before crossing ambush trigger: not rendered & head hit cannot shatter player
        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.empty());
        hb::physics::BallState ball;
        int32_t bonus = 0;
        const auto hidden_head = hb::game::DynamicWorld::bonk_head_world_pos(dw.entities()[0]);
        hb::physics::BallPhysics::reset(ball, hidden_head);
        dw.step_kinematics_pre_physics();
        dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        EXPECT_TRUE(!dw.entities()[0].bonk_revealed && !ball.needs_respawn);
        EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[0].state_ticks == 0);

        // Cross ambush trigger zone -> hammer reveals & starts Raise (sub_state == 0)
        hb::physics::BallPhysics::reset(ball, {840.0f, -595.8f, -800.0f});
        dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[0].bonk_revealed && dw.entities()[0].sub_state == 0);
        items.clear();
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.size() == 1);

        // First Raise retarget: let hammer complete Raise toward corridor target (1050, -595.8, -1080)
        const hb::math::Vec3 target_ball{1050.0f, -595.8f, -1080.0f};
        hb::physics::BallPhysics::reset(ball, target_ball);
        // Run through Peak Hold -> Slam -> Impact Hold -> next Raise retarget
        while (dw.entities()[0].sub_state == 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        // Finish first cycle (1->2->3->0)
        while (dw.entities()[0].sub_state != 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        // Now at start of second Raise aimed at target_ball
        const float raise_start_dist =
            (hb::game::DynamicWorld::bonk_head_world_pos(dw.entities()[0]) - target_ball).length();
        for (int t = 0; t < hb::game::DynamicWorld::kBonkRaiseTicks; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        EXPECT_TRUE(dw.entities()[0].sub_state == 1);
        EXPECT_TRUE(dw.entities()[0].flag_up);
        const float raise_end_dist =
            (hb::game::DynamicWorld::bonk_head_world_pos(dw.entities()[0]) - target_ball).length();
        EXPECT_TRUE(raise_end_dist < raise_start_dist - 100.0f);

        // Move ball FAR away during Peak Hold (1), Slam (2), and Impact Hold (3):
        // hammer XZ MUST stay 100% locked across every single tick of phases 1, 2, and 3.
        const float locked_x = dw.entities()[0].position.x;
        const float locked_z = dw.entities()[0].position.z;
        const float moved_from_home = (dw.entities()[0].position - dw.entities()[0].home_pos).length();
        hb::physics::BallPhysics::reset(ball, {3000.0f, -595.8f, -3000.0f});
        bool saw_slam = false;
        bool saw_impact = false;
        for (int t = 0; t < 200 && dw.entities()[0].sub_state != 0; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
            if (dw.entities()[0].sub_state == 2) saw_slam = true;
            if (dw.entities()[0].sub_state == 3) saw_impact = true;
            if (dw.entities()[0].sub_state != 0) {
                EXPECT_TRUE(std::abs(dw.entities()[0].position.x - locked_x) < 1e-4f);
                EXPECT_TRUE(std::abs(dw.entities()[0].position.z - locked_z) < 1e-4f);
            }
        }
        EXPECT_TRUE(saw_slam && saw_impact && dw.entities()[0].sub_state == 0);

        // During the new Raise phase, hammer retargets toward home_pos (ball outside corridor)
        for (int t = 0; t < hb::game::DynamicWorld::kBonkRaiseTicks; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        }
        const float returned_from_home = (dw.entities()[0].position - dw.entities()[0].home_pos).length();
        EXPECT_TRUE(!dw.entities()[0].flag_up);
        EXPECT_TRUE(returned_from_home < moved_from_home);

        // Head hit while revealed triggers instant shatter / death
        dw.entities_mut()[0].cooldown_ticks = 0;
        const auto head_now = hb::game::DynamicWorld::bonk_head_world_pos(dw.entities()[0]);
        hb::physics::BallPhysics::reset(ball, head_now);
        std::vector<hb::game::GameEvent> evs;
        dw.step_interactions_post_physics(ball, empty_world, bonus, &evs);
        bool saw_shatter = false;
        for (const auto& ev : evs) {
            if (ev.kind == hb::game::GameEvent::Kind::Shatter) saw_shatter = true;
        }
        EXPECT_TRUE(saw_shatter);
        EXPECT_TRUE(ball.needs_respawn && ball.death_pending && ball.shatter_fx_ticks > 0);

        // Reset restores hammer back to home_pos and hidden ambush state
        dw.reset_ball_interactions();
        EXPECT_TRUE((dw.entities()[0].position - dw.entities()[0].home_pos).length() < 1e-4f);
        EXPECT_TRUE(!dw.entities()[0].flag_up && dw.entities()[0].sub_state == 0);
        EXPECT_TRUE(!dw.entities()[0].bonk_revealed);
    }

    // 2. Synthetic split-drop Level5 Bridges (BRIDGE1 & BRIDGE2): 1.0s delay -> drop 1 of 2 randomly
    {
        auto plank_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-45.12f, 18.05f, -541.50f}, {45.12f, 18.05f, 0.0f}, {45.12f, 18.05f, -541.50f}));
        tris.push_back(make_tri({-45.12f, 18.05f, -541.50f}, {-45.12f, 18.05f, 0.0f}, {45.12f, 18.05f, 0.0f}));
        plank_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld mw;
        hb::core::RefPoint b1a = make_ref("BRIDGE1(NEG)", -45.12f, 0.0f, 0.0f);
        hb::core::RefPoint b1b = make_ref("BRIDGE1(POS)", 45.12f, 0.0f, 0.0f);
        hb::core::RefPoint b2a = make_ref("BRIDGE2(POS)", 400.0f, 0.0f, 45.12f);
        hb::core::RefPoint b2b = make_ref("BRIDGE2(NEG)", 400.0f, 0.0f, -45.12f);
        b2a.rotation = {0.0f, 90.0f, 0.0f};
        b2b.rotation = {0.0f, 90.0f, 0.0f};
        mw.ref_points.push_back(b1a);
        mw.ref_points.push_back(b1b);
        mw.ref_points.push_back(b2a);
        mw.ref_points.push_back(b2b);

        hb::physics::CollisionWorld empty_world;
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level5");
        dw.register_prefab_collider("Levels/Level5-Bridge.MESHWORLD", plank_cw);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Bridge) == 4);

        const hb::math::Vec3 b2_far_end = dw.entities()[2].world_rot.rotate({0.0f, 0.0f, -541.50f});
        EXPECT_TRUE(b2_far_end.x > 540.0f && std::abs(b2_far_end.z) < 0.5f);

        // step_idle() keeps both pairs completely intact
        for (int t = 0; t < 150; ++t) {
            dw.step_idle();
        }
        for (size_t i = 0; i < 4; ++i) {
            EXPECT_TRUE(dw.entities()[i].sub_state == 0 && dw.entities()[i].anim_angle == 0.0f);
        }

        // Verify different seeds can drop either side (0 or 1) deterministically
        bool saw_drop_idx0 = false;
        bool saw_drop_idx1 = false;
        for (uint32_t seed = 1; seed <= 32 && !(saw_drop_idx0 && saw_drop_idx1); ++seed) {
            dw.set_bridge_seed(seed);
            dw.reset();
            hb::physics::BallState tb;
            int32_t bonus = 0;
            hb::physics::BallPhysics::reset(tb, {0.0f, 44.0f, -30.0f});
            dw.step_interactions_post_physics(tb, empty_world, bonus, nullptr);
            for (int t = 0; t < hb::game::DynamicWorld::kSplitBridgeDelayTicks; ++t) {
                dw.step_kinematics_pre_physics();
            }
            if (dw.entities()[0].sub_state == 2) saw_drop_idx0 = true;
            if (dw.entities()[1].sub_state == 2) saw_drop_idx1 = true;
        }
        EXPECT_TRUE(saw_drop_idx0 && saw_drop_idx1);

        // Full timing & physics test for BRIDGE1 (while BRIDGE2 stays untouched)
        dw.set_bridge_seed(42u);
        dw.reset();
        std::vector<hb::physics::DynamicColliderInstance> cols;
        hb::physics::BallState ball;
        int32_t bonus = 0;
        hb::physics::BallPhysics::reset(ball, {0.0f, 44.0f, -30.0f});
        dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1 && dw.entities()[1].sub_state == 1);
        EXPECT_TRUE(dw.entities()[2].sub_state == 0 && dw.entities()[3].sub_state == 0);

        // Ticks 1..99 (< 1.0s): both halves of BRIDGE1 stay flush & solid
        for (int t = 1; t < hb::game::DynamicWorld::kSplitBridgeDelayTicks; ++t) {
            dw.step_kinematics_pre_physics();
            EXPECT_TRUE(dw.entities()[0].sub_state == 1 && dw.entities()[1].sub_state == 1);
            EXPECT_TRUE(dw.entities()[0].position.y == dw.entities()[0].home_pos.y);
            EXPECT_TRUE(dw.entities()[1].position.y == dw.entities()[1].home_pos.y);
            cols.clear();
            dw.collect_colliders(cols);
            EXPECT_TRUE(cols.size() == 4);
        }

        // Tick 100 (1.0s): EXACTLY 1 drops (sub_state == 2), 1 survives (sub_state == 3)
        dw.step_kinematics_pre_physics();
        const int b1_drop_i = (dw.entities()[0].sub_state == 2) ? 0 : 1;
        const int b1_stay_i = 1 - b1_drop_i;
        EXPECT_TRUE(dw.entities()[static_cast<size_t>(b1_drop_i)].sub_state == 2);
        EXPECT_TRUE(dw.entities()[static_cast<size_t>(b1_stay_i)].sub_state == 3);
        EXPECT_TRUE(dw.entities()[2].sub_state == 0 && dw.entities()[3].sub_state == 0);

        cols.clear();
        dw.collect_colliders(cols);
        EXPECT_TRUE(cols.size() == 3);  // dropping half removed, surviving half + BRIDGE2 remain solid

        // Ball over dropping half falls through; ball along surviving half stays solid to far end
        hb::physics::BallState drop_ball;
        hb::physics::BallPhysics::reset(
            drop_ball, {dw.entities()[static_cast<size_t>(b1_drop_i)].home_pos.x, 45.0f, -200.0f});
        hb::physics::BallState stay_ball;
        hb::physics::BallPhysics::reset(
            stay_ball, {dw.entities()[static_cast<size_t>(b1_stay_i)].home_pos.x, 45.0f, -20.0f});
        for (int t = 0; t < 130; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(drop_ball, empty_world, nullptr, cols);
            hb::physics::BallPhysics::apply_force_v2(stay_ball, {0.0f, 0.0f, -1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(stay_ball, empty_world, nullptr, cols);
        }
        EXPECT_TRUE(dw.entities()[static_cast<size_t>(b1_drop_i)].position.y < -100.0f);
        EXPECT_TRUE(drop_ball.position.y < -10.0f);
        EXPECT_TRUE(stay_ball.on_ground && std::abs(stay_ball.position.y - (18.05f + 26.0f)) < 1.5f);
        EXPECT_TRUE(stay_ball.position.z < -200.0f);

        // Trigger BRIDGE2 independently
        hb::physics::BallPhysics::reset(ball, {430.0f, 44.0f, 0.0f});
        dw.step_interactions_post_physics(ball, empty_world, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[2].sub_state == 1 && dw.entities()[3].sub_state == 1);
        for (int t = 0; t < hb::game::DynamicWorld::kSplitBridgeDelayTicks; ++t) {
            dw.step_kinematics_pre_physics();
        }
        EXPECT_TRUE((dw.entities()[2].sub_state == 2 && dw.entities()[3].sub_state == 3) ||
                    (dw.entities()[2].sub_state == 3 && dw.entities()[3].sub_state == 2));

        // Reset restores all 4 halves to intact solid state
        dw.reset_ball_interactions();
        for (size_t i = 0; i < 4; ++i) {
            EXPECT_TRUE(dw.entities()[i].sub_state == 0 && dw.entities()[i].state_ticks == 0);
            EXPECT_TRUE((dw.entities()[i].position - dw.entities()[i].home_pos).length() < 1e-4f);
        }
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (!fs::exists(levels_dir / "Level5.MESHWORLD")) {
        return;
    }

    const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level5.MESHWORLD").string());
    EXPECT_TRUE(wres.ok);
    hb::physics::CollisionWorld cw;
    cw.build_from_meshworld(wres.world);
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(wres.world, "Level5");
    dw.load_prefab_colliders(levels_dir.string());

    // 3. Real Level5 Bonk ambush (E:HAMMERCHASE), raise-phase targeting, shatter, & reset
    {
        const hb::game::DynamicEntity* bonk = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Bonk) {
                bonk = &e;
                break;
            }
        }
        EXPECT_TRUE(bonk != nullptr && bonk->path_points.size() == 4);
        EXPECT_TRUE(bonk->bonk_requires_trigger && !bonk->bonk_revealed);

        // Respawn at SAFESPOT(B) must NOT prematurely reveal hammer
        hb::physics::BallState ball;
        int32_t bonus = 0;
        hb::physics::BallPhysics::reset(ball, {607.4f, -580.9f, -409.0f});
        dw.step_kinematics_pre_physics();
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(!bonk->bonk_revealed);

        // Cross E:HAMMERCHASE doorway -> reveals hammer
        hb::physics::BallPhysics::reset(ball, {625.0f, -595.8f, -655.0f});
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(bonk->bonk_revealed);

        // Complete one cycle then verify Raise moves toward (1050, -595.8, -1080) & Peak/Slam/Impact stay locked
        hb::physics::BallPhysics::reset(ball, {1050.0f, -595.8f, -1080.0f});
        while (bonk->sub_state == 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        while (bonk->sub_state != 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        const float d0 = (hb::game::DynamicWorld::bonk_head_world_pos(*bonk) - ball.position).length();
        for (int t = 0; t < hb::game::DynamicWorld::kBonkRaiseTicks; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        const float d1 = (hb::game::DynamicWorld::bonk_head_world_pos(*bonk) - ball.position).length();
        EXPECT_TRUE(d1 < d0 - 100.0f);

        const float lx = bonk->position.x;
        const float lz = bonk->position.z;
        hb::physics::BallPhysics::reset(ball, {650.0f, -595.8f, -700.0f});
        while (bonk->sub_state != 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            if (bonk->sub_state != 0) {
                EXPECT_TRUE(std::abs(bonk->position.x - lx) < 1e-4f);
                EXPECT_TRUE(std::abs(bonk->position.z - lz) < 1e-4f);
            }
        }

        const auto head_pos = hb::game::DynamicWorld::bonk_head_world_pos(*bonk);
        hb::physics::BallPhysics::reset(ball, head_pos);
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(ball.needs_respawn && ball.death_pending);

        dw.reset_ball_interactions();
        EXPECT_TRUE((bonk->position - bonk->home_pos).length() < 1e-4f);
        EXPECT_TRUE(!bonk->bonk_revealed);
    }

    // 4. Real Level5 CP (C)/(D) split-drop bridges: safe on respawn, 1.0s delay -> 1 drops / 1 solid
    {
        dw.set_bridge_seed(1337u);
        dw.reset();
        std::vector<size_t> b1, b2;
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            const auto& e = dw.entities()[i];
            if (e.kind == hb::game::DynamicEntityKind::Bridge && e.is_spinner_bridge) {
                if (e.bridge_pair_id == 1) b1.push_back(i);
                if (e.bridge_pair_id == 2) b2.push_back(i);
            }
        }
        EXPECT_TRUE(b1.size() == 2 && b2.size() == 2);

        // Respawn at SAFESPOT(C) / SAFESPOT(D) must NOT prematurely trigger either bridge
        hb::physics::BallState ball;
        int32_t bonus = 0;
        hb::physics::BallPhysics::reset(ball, {4032.6f, -1833.0f, -2083.8f});
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[b1[0]].sub_state == 0 && dw.entities()[b1[1]].sub_state == 0);
        hb::physics::BallPhysics::reset(ball, {4034.9f, -1833.0f, -2715.3f});
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[b2[0]].sub_state == 0 && dw.entities()[b2[1]].sub_state == 0);

        // Trigger BRIDGE1 at entry (E:ACTIVATESAW1 / lip)
        hb::physics::BallPhysics::reset(ball, {3898.3f, -1807.0f, -2146.0f});
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[b1[0]].sub_state == 1 && dw.entities()[b1[1]].sub_state == 1);
        for (int t = 0; t < hb::game::DynamicWorld::kSplitBridgeDelayTicks - 1; ++t) {
            dw.step_kinematics_pre_physics();
            EXPECT_TRUE(dw.entities()[b1[0]].sub_state == 1 && dw.entities()[b1[1]].sub_state == 1);
        }
        dw.step_kinematics_pre_physics();
        EXPECT_TRUE((dw.entities()[b1[0]].sub_state == 2 && dw.entities()[b1[1]].sub_state == 3) ||
                    (dw.entities()[b1[0]].sub_state == 3 && dw.entities()[b1[1]].sub_state == 2));
        EXPECT_TRUE(dw.entities()[b2[0]].sub_state == 0 && dw.entities()[b2[1]].sub_state == 0);

        // Trigger BRIDGE2 independently
        hb::physics::BallPhysics::reset(ball, {4098.0f, -1807.0f, -2897.0f});
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[b2[0]].sub_state == 1 && dw.entities()[b2[1]].sub_state == 1);
        for (int t = 0; t < hb::game::DynamicWorld::kSplitBridgeDelayTicks; ++t) {
            dw.step_kinematics_pre_physics();
        }
        EXPECT_TRUE((dw.entities()[b2[0]].sub_state == 2 && dw.entities()[b2[1]].sub_state == 3) ||
                    (dw.entities()[b2[0]].sub_state == 3 && dw.entities()[b2[1]].sub_state == 2));

        // Reset restores all 4 halves to intact
        dw.reset();
        for (size_t idx : {b1[0], b1[1], b2[0], b2[1]}) {
            EXPECT_TRUE(dw.entities()[idx].sub_state == 0);
            EXPECT_TRUE((dw.entities()[idx].position - dw.entities()[idx].home_pos).length() < 1e-4f);
        }
    }
#endif
}

void test_race10_spinny_pipe_entry_and_branch_traversal() {
    auto add_quad = [](hb::core::MeshWorld& mw, const std::string& name, bool no_render,
                       hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c, hb::math::Vec3 d) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        auto push_v = [&](const hb::math::Vec3& p) {
            hb::core::MeshVertex v{};
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            mw.vertices.push_back(v);
        };
        push_v(a);
        push_v(b);
        push_v(c);
        push_v(d);
        hb::core::MeshGeom g;
        g.name = name;
        g.flags.no_render = no_render;
        g.indices = {base, base + 1, base + 2, base, base + 2, base + 3};
        mw.geoms.push_back(std::move(g));
    };

    // 1. Trigger classification for E:BRANCH(A) / E:BRANCH(B)
    {
        std::string tag_a, tag_b;
        EXPECT_TRUE(hb::physics::CollisionWorld::classify_trigger_name(
                        "E:BRANCH(A)", nullptr, nullptr, &tag_a) == hb::physics::TriggerKind::Branch);
        EXPECT_TRUE(tag_a == "(A)");
        EXPECT_TRUE(hb::physics::CollisionWorld::classify_trigger_name(
                        "e:branch(b)", nullptr, nullptr, &tag_b) == hb::physics::TriggerKind::Branch);
        EXPECT_TRUE(tag_b == "(B)");
    }

    // 2. Synthetic CI-safe: rotating SPINNY deck with beveled hole + E:BRANCH(A) inside chute
    {
        hb::core::MeshWorld static_mw;
        // Lower exit platform receiving player after E:BRANCH(A)
        add_quad(static_mw, "O:EXITTOOB", false,
                 {150.0f, -350.0f, -150.0f}, {150.0f, -350.0f, 150.0f},
                 {750.0f, -350.0f, 150.0f}, {750.0f, -350.0f, -150.0f});
        static_mw.ref_points.push_back(make_ref("BRANCH(A)-POS01", 200.0f, -350.0f, 0.0f));
        static_mw.ref_points.push_back(make_ref("BRANCH(A)-VECTOR01", 250.0f, -350.0f, 0.0f));
        hb::physics::CollisionWorld static_cw;
        static_cw.build_from_meshworld(static_mw);

        // Rotating prefab: outer deck with open square hole [-55..55] around local (150, 0, 0)
        // plus slight beveled lip, closed chute bottom, and E:BRANCH(A) plane above the bottom.
        hb::core::MeshWorld spinny_mw;
        // Outer deck (+X, -X, +Z, -Z around hole center hx=150)
        add_quad(spinny_mw, "O:DECK_PX", false,
                 {205.0f, 0.0f, -200.0f}, {205.0f, 0.0f, 200.0f},
                 {360.0f, 0.0f, 200.0f}, {360.0f, 0.0f, -200.0f});
        add_quad(spinny_mw, "O:DECK_NX", false,
                 {-200.0f, 0.0f, -200.0f}, {-200.0f, 0.0f, 200.0f},
                 {95.0f, 0.0f, 200.0f}, {95.0f, 0.0f, -200.0f});
        add_quad(spinny_mw, "O:DECK_PZ", false,
                 {95.0f, 0.0f, 55.0f}, {95.0f, 0.0f, 200.0f},
                 {205.0f, 0.0f, 200.0f}, {205.0f, 0.0f, 55.0f});
        add_quad(spinny_mw, "O:DECK_NZ", false,
                 {95.0f, 0.0f, -200.0f}, {95.0f, 0.0f, -55.0f},
                 {205.0f, 0.0f, -55.0f}, {205.0f, 0.0f, -200.0f});
        // Beveled rim sloping slightly downward into the hole on +X side
        add_quad(spinny_mw, "O:RIM_PX", false,
                 {195.0f, -2.0f, -55.0f}, {195.0f, -2.0f, 55.0f},
                 {205.0f, 0.0f, 55.0f}, {205.0f, 0.0f, -55.0f});
        // Closed chute bottom + E:BRANCH(A) trigger above it
        add_quad(spinny_mw, "O:CHUTE_BOT", false,
                 {95.0f, -180.0f, -55.0f}, {95.0f, -180.0f, 55.0f},
                 {205.0f, -180.0f, 55.0f}, {205.0f, -180.0f, -55.0f});
        add_quad(spinny_mw, "E:BRANCH(A)", true,
                 {95.0f, -140.0f, -55.0f}, {95.0f, -140.0f, 55.0f},
                 {205.0f, -140.0f, 55.0f}, {205.0f, -140.0f, -55.0f});

        auto spinny_cw = std::make_shared<hb::physics::CollisionWorld>();
        spinny_cw->build_from_meshworld(spinny_mw);

        hb::core::MeshWorld host_mw;
        host_mw.ref_points.push_back(make_ref("SPINNY", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(host_mw, "Level8");
        dw.register_prefab_collider("Levels/Level8-Spinny.MESHWORLD", spinny_cw);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Spinny) == 1);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {260.0f, 26.5f, 0.0f});
        bool branched = false;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::physics::PhysicsEvent> pevs;
        for (int t = 0; t < 450; ++t) {
            cols.clear();
            pevs.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            if (!branched) {
                const hb::math::Vec3 hole_w = dw.entities()[0].world_rot.rotate({150.0f, 0.0f, 0.0f});
                hb::math::Vec3 dir{hole_w.x - ball.position.x, 0.0f, hole_w.z - ball.position.z};
                if (dir.length_sq() > 1e-4f) {
                    hb::physics::BallPhysics::apply_force_v2(ball, dir.normalized(), 0.12f);
                }
            }
            hb::physics::BallPhysics::step_fixed(ball, static_cw, &pevs, cols);
            for (const auto& pe : pevs) {
                if (pe.type == hb::physics::PhysicsEvent::Type::TriggerEntered &&
                    pe.trigger == hb::physics::TriggerKind::Branch) {
                    branched = true;
                }
            }
        }
        EXPECT_TRUE(branched);
        EXPECT_TRUE(ball.on_ground);
        EXPECT_TRUE(!ball.needs_respawn && !ball.death_pending);
        EXPECT_TRUE(ball.no_control_timer == 0);
        EXPECT_TRUE(ball.position.y < -300.0f && ball.position.x > 250.0f);

        // Reset clears branch_cooldown cleanly
        ball.branch_cooldown = 40;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        EXPECT_TRUE(ball.branch_cooldown == 0);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (!fs::exists(levels_dir / "Level8.MESHWORLD") ||
        !fs::exists(levels_dir / "Level8-Spinny.MESHWORLD")) {
        return;
    }

    const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level8.MESHWORLD").string());
    EXPECT_TRUE(wres.ok);
    hb::physics::CollisionWorld cw;
    cw.build_from_meshworld(wres.world);
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(wres.world, "Level8");
    dw.load_prefab_colliders(levels_dir.string());

    // 3. Real Level8 SPINNY -> yellow chute -> E:BRANCH(A) -> O:EXITTOOB / O:EXITTOOB01
    // Test all 4 approach directions around the rotating hole.
    const hb::math::Vec3 hole_local{190.0f, 67.4f, -45.0f};
    const hb::math::Vec3 offsets[4] = {
        {-110.0f, 0.0f,    0.0f},  // from-center
        { 110.0f, 0.0f,    0.0f},  // from-outer
        {   0.0f, 0.0f, -110.0f},  // from-negZ
        {   0.0f, 0.0f,  110.0f},  // from-posZ
    };
    for (int dir_idx = 0; dir_idx < 4; ++dir_idx) {
        dw.reset();
        const hb::game::DynamicEntity* spinny_ptr = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Spinny) {
                spinny_ptr = &e;
                break;
            }
        }
        EXPECT_TRUE(spinny_ptr != nullptr);
        if (spinny_ptr == nullptr) {
            break;
        }
        const hb::math::Vec3 start_local = hole_local + offsets[dir_idx];
        const hb::math::Vec3 start_world =
            spinny_ptr->position +
            spinny_ptr->world_rot.rotate({start_local.x, 93.5f + 26.5f, start_local.z});

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, start_world);
        bool hit_branch_a = false;
        float max_x_after_branch = -1e9f;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::physics::PhysicsEvent> pevs;
        for (int t = 0; t < 500; ++t) {
            cols.clear();
            pevs.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            if (!hit_branch_a) {
                const hb::math::Vec3 hole_w =
                    spinny_ptr->position + spinny_ptr->world_rot.rotate(hole_local);
                hb::math::Vec3 steer{hole_w.x - ball.position.x, 0.0f, hole_w.z - ball.position.z};
                if (steer.length_sq() > 1e-4f) {
                    hb::physics::BallPhysics::apply_force_v2(ball, steer.normalized(), 0.12f);
                }
            }
            hb::physics::BallPhysics::step_fixed(ball, cw, &pevs, cols);
            for (const auto& pe : pevs) {
                if (pe.type == hb::physics::PhysicsEvent::Type::TriggerEntered &&
                    pe.trigger == hb::physics::TriggerKind::Branch) {
                    hit_branch_a = true;
                }
            }
            if (hit_branch_a) {
                max_x_after_branch = std::max(max_x_after_branch, ball.position.x);
            }
        }
        EXPECT_TRUE(hit_branch_a);
        EXPECT_TRUE(ball.position.y < -1250.0f && max_x_after_branch > 600.0f && ball.position.x > 520.0f);
        EXPECT_TRUE(ball.on_ground && !ball.needs_respawn && !ball.death_pending);
        EXPECT_TRUE(ball.no_control_timer == 0);
    }

    // 4. Real Level8 O:TOOBY03 -> E:BRANCH(B) -> O:EXITTOOB05 / O:EXITTOOB06
    {
        dw.reset();
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {2540.0f, -2201.0f, -1480.0f});
        bool hit_branch_b = false;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::physics::PhysicsEvent> pevs;
        for (int t = 0; t < 450; ++t) {
            cols.clear();
            pevs.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            if (!hit_branch_b) {
                hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, 1.0f}, 0.12f);
            }
            hb::physics::BallPhysics::step_fixed(ball, cw, &pevs, cols);
            for (const auto& pe : pevs) {
                if (pe.type == hb::physics::PhysicsEvent::Type::TriggerEntered &&
                    pe.trigger == hb::physics::TriggerKind::Branch) {
                    hit_branch_b = true;
                }
            }
        }
        EXPECT_TRUE(hit_branch_b);
        EXPECT_TRUE(ball.position.y < -2650.0f && ball.position.x > 2750.0f);
        EXPECT_TRUE(ball.on_ground && !ball.needs_respawn && !ball.death_pending);
        EXPECT_TRUE(ball.no_control_timer == 0);
    }
#endif
}

void test_race11_wobbly_axes_speed_cloth_alignment_and_dead_border() {
    auto add_quad = [](hb::core::MeshWorld& mw, const std::string& name, bool no_render,
                       hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c, hb::math::Vec3 d) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        auto push_v = [&](const hb::math::Vec3& p) {
            hb::core::MeshVertex v{};
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            mw.vertices.push_back(v);
        };
        push_v(a);
        push_v(b);
        push_v(c);
        push_v(d);
        hb::core::MeshGeom g;
        g.name = name;
        g.flags.no_render = no_render;
        g.indices = {base, base + 1, base + 2, base, base + 2, base + 3};
        mw.geoms.push_back(std::move(g));
    };

    // 1. Synthetic single-axis locks & tilt caps
    {
        auto slab_cw = std::make_shared<hb::physics::CollisionWorld>();
        hb::core::MeshWorld slab_mw;
        add_quad(slab_mw, "N:SQUAREWOBBLY", false,
                 {-250.0f, 0.0f, -250.0f}, {-250.0f, 0.0f, 250.0f},
                 {250.0f, 0.0f, 250.0f}, {250.0f, 0.0f, -250.0f});
        slab_cw->build_from_meshworld(slab_mw);

        hb::core::MeshWorld host;
        host.ref_points.push_back(make_ref("WOBBLY1", 0.0f, 0.0f, 0.0f));
        host.ref_points.push_back(make_ref("WOBBLY2", 1000.0f, 0.0f, 0.0f));
        host.ref_points.push_back(make_ref("WOBBLY3", 2000.0f, 0.0f, 0.0f, 25.0f, 0.0f, 0.0f));
        host.ref_points.push_back(make_ref("WOBBLY4", 3000.0f, 0.0f, 0.0f, 0.0f, 0.0f, 15.0f));
        host.ref_points.push_back(make_ref("WOBBLY5", 4000.0f, 0.0f, 0.0f, 0.0f, 0.0f, 15.0f));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(host, "Level7");
        for (int i = 1; i <= 5; ++i) {
            dw.register_prefab_collider("Levels/Level7-Wobbly" + std::to_string(i) + ".MESHWORLD", slab_cw);
        }
        hb::physics::CollisionWorld empty_cw;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;

        // WOBBLY3/4/5 base_rot_rad cleared to zero
        for (size_t i = 2; i <= 4; ++i) {
            EXPECT_TRUE(dw.entities()[i].base_rot_rad.length_sq() < 1e-8f);
        }

        // Push ball off-center in both X and Z on each wobbly and verify axis lock + clamp
        for (size_t i = 0; i < 5; ++i) {
            dw.reset();
            hb::physics::BallState ball;
            const auto& ent = dw.entities()[i];
            hb::physics::BallPhysics::reset(ball, ent.position + hb::math::Vec3{150.0f, 26.5f, 150.0f});
            for (int t = 0; t < 160; ++t) {
                cols.clear();
                dw.step_kinematics_pre_physics();
                dw.collect_colliders(cols);
                hb::physics::BallPhysics::step_fixed(ball, empty_cw, nullptr, cols);
                dw.step_interactions_post_physics(ball, empty_cw, bonus, nullptr);
            }
            const auto& e = dw.entities()[i];
            if (i == 0) {  // WOBBLY1: 2-axis capped at +/-0.14
                EXPECT_TRUE(std::abs(e.anim_angle) <= 0.14f + 1e-4f);
                EXPECT_TRUE(std::abs(e.anim_angle_secondary) <= 0.14f + 1e-4f);
            } else if (i == 2) {  // WOBBLY3: Z-only (X locked to 0)
                EXPECT_TRUE(e.anim_angle == 0.0f);
                EXPECT_TRUE(e.anim_angle_secondary < -0.02f);
                EXPECT_TRUE(e.anim_angle_secondary >= e.wobbly_min_tilt_z - 1e-4f &&
                            e.anim_angle_secondary <= e.wobbly_max_tilt_z + 1e-4f);
            } else {  // WOBBLY2/4/5: X-only (Z locked to 0)
                EXPECT_TRUE(e.anim_angle_secondary == 0.0f);
                EXPECT_TRUE(e.anim_angle > 0.0f || e.wobbly_max_tilt_x <= 0.05f);
                EXPECT_TRUE(e.anim_angle >= e.wobbly_min_tilt_x - 1e-4f &&
                            e.anim_angle <= e.wobbly_max_tilt_x + 1e-4f);
            }
        }

        // 2. Responsive speed on WOBBLY1 (no extra tangential carry drag)
        dw.reset();
        hb::physics::BallState fast_ball;
        hb::physics::BallPhysics::reset(fast_ball, {-150.0f, 26.5f, 0.0f});
        for (int t = 0; t < 110; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(fast_ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(fast_ball, empty_cw, nullptr, cols);
            dw.step_interactions_post_physics(fast_ball, empty_cw, bonus, nullptr);
        }
        EXPECT_TRUE(fast_ball.velocity.x >= 1.8f);
        EXPECT_TRUE(fast_ball.position.x > -40.0f);
        for (int t = 0; t < 75; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(fast_ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(fast_ball, empty_cw, nullptr, cols);
            dw.step_interactions_post_physics(fast_ball, empty_cw, bonus, nullptr);
        }
        EXPECT_TRUE(fast_ball.velocity.length() >= 3.0f);
        EXPECT_TRUE(fast_ball.position.x > 80.0f);
    }

    // 3. Synthetic waving cloth bridge (WAVY1): pinned ends, dynamic mid-span wave, ball rides surface
    {
        hb::core::MeshWorld wavy_mw;
        constexpr int kSlices = 28;
        for (int s = 0; s < kSlices; ++s) {
            const float z0 = -700.0f * (static_cast<float>(s) / static_cast<float>(kSlices));
            const float z1 = -700.0f * (static_cast<float>(s + 1) / static_cast<float>(kSlices));
            add_quad(wavy_mw, "N:WAVY", false,
                     {-75.0f, 0.0f, z0}, {75.0f, 0.0f, z0},
                     {75.0f, 0.0f, z1}, {-75.0f, 0.0f, z1});
        }
        auto wavy_cw = std::make_shared<hb::physics::CollisionWorld>();
        wavy_cw->build_from_meshworld(wavy_mw);

        hb::core::MeshWorld host;
        host.ref_points.push_back(make_ref("WAVY1", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(host, "Level7");
        dw.register_prefab_collider("Levels/Level7-Wavy1.MESHWORLD", wavy_cw);

        EXPECT_TRUE(std::abs(hb::game::DynamicWorld::eval_wavy_offset_y(0.0f, 1.23f)) < 1e-4f);
        EXPECT_TRUE(std::abs(hb::game::DynamicWorld::eval_wavy_offset_y(-700.0f, 1.23f)) < 1e-4f);

        hb::physics::CollisionWorld empty_cw;
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 30.0f, -260.0f});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        float min_by = 1e9f;
        float max_by = -1e9f;
        for (int t = 0; t < 240; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, empty_cw, bonus, nullptr);
            if (t > 20) {
                min_by = std::min(min_by, ball.position.y);
                max_by = std::max(max_by, ball.position.y);
            }
        }
        EXPECT_TRUE(max_by - min_by > 20.0f);
        EXPECT_TRUE(ball.position.y > -40.0f && !ball.needs_respawn);
    }

    // 4. Prefab-embedded E:LIMIT must never trigger false OUT! while world dead_border_y triggers shatter
    {
        hb::core::MeshWorld pref_mw;
        add_quad(pref_mw, "N:SQUAREWOBBLY", false,
                 {-200.0f, 0.0f, -200.0f}, {-200.0f, 0.0f, 200.0f},
                 {200.0f, 0.0f, 200.0f}, {200.0f, 0.0f, -200.0f});
        add_quad(pref_mw, "E:LIMIT", true,
                 {-200.0f, 26.0f, -200.0f}, {-200.0f, 26.0f, 200.0f},
                 {200.0f, 26.0f, 200.0f}, {200.0f, 26.0f, -200.0f});
        auto pref_cw = std::make_shared<hb::physics::CollisionWorld>();
        pref_cw->build_from_meshworld(pref_mw);

        hb::core::MeshWorld static_mw;
        add_quad(static_mw, "FLOOR", false,
                 {-500.0f, -100.0f, -500.0f}, {-500.0f, -100.0f, 500.0f},
                 {500.0f, -100.0f, 500.0f}, {500.0f, -100.0f, -500.0f});
        hb::physics::CollisionWorld static_cw;
        static_cw.build_from_meshworld(static_mw);

        std::vector<hb::physics::DynamicColliderInstance> cols;
        cols.push_back(hb::physics::DynamicColliderInstance{
            pref_cw.get(), {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
            hb::math::Quat::identity(), hb::math::Quat::identity(),
            1.0f, pref_cw->bounding_radius(), true, false,
        });
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        hb::physics::BallPhysics::step_fixed(ball, static_cw, nullptr, cols);
        EXPECT_TRUE(!ball.death_pending && !ball.needs_respawn);

        ball.position = {0.0f, static_cw.dead_border_y() - 50.0f, 0.0f};
        ball.prev_position = ball.position;
        hb::physics::BallPhysics::step_fixed(ball, static_cw, nullptr, cols);
        EXPECT_TRUE(ball.death_pending && ball.needs_respawn);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (!fs::exists(levels_dir / "Level7.MESHWORLD") ||
        !fs::exists(levels_dir / "Level7-Wavy1.MESHWORLD")) {
        return;
    }

    const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level7.MESHWORLD").string());
    EXPECT_TRUE(wres.ok);
    hb::physics::CollisionWorld cw;
    cw.build_from_meshworld(wres.world);
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(wres.world, "Level7");
    dw.load_prefab_colliders(levels_dir.string());

    // 5. Real Level7 alignment & single-axis metadata verification
    size_t w4_checked = 0, w3_checked = 0, w2_checked = 0, w5_checked = 0, w7_checked = 0;
    for (const auto& e : dw.entities()) {
        if (e.kind == hb::game::DynamicEntityKind::Wobbly) {
            EXPECT_TRUE(e.base_rot_rad.length_sq() < 1e-8f);
            if (e.primary_asset.find("Wobbly2") != std::string::npos) {
                EXPECT_TRUE(e.wobbly_min_tilt_z == 0.0f && e.wobbly_max_tilt_z == 0.0f);
                ++w2_checked;
            } else if (e.primary_asset.find("Wobbly3") != std::string::npos) {
                EXPECT_TRUE(e.wobbly_min_tilt_x == 0.0f && e.wobbly_max_tilt_x == 0.0f);
                ++w3_checked;
            } else if (e.primary_asset.find("Wobbly4") != std::string::npos) {
                EXPECT_TRUE(e.wobbly_min_tilt_z == 0.0f && e.wobbly_max_tilt_z == 0.0f);
                // Top front edge sits flush with GO! static floor (y=-1729.6, x in [812.9, 1062.9])
                const float top_y = e.position.y + e.local_bounds_max.y;
                EXPECT_TRUE(std::abs(top_y - (-1729.6f)) < 1.5f);
                EXPECT_TRUE(std::abs(e.position.x - 937.9f) < 1.0f);
                ++w4_checked;
            } else if (e.primary_asset.find("Wobbly5") != std::string::npos) {
                EXPECT_TRUE(e.wobbly_min_tilt_z == 0.0f && e.wobbly_max_tilt_z == 0.0f);
                ++w5_checked;
            } else if (e.primary_asset.find("Wobbly7") != std::string::npos) {
                EXPECT_TRUE(e.wobbly_min_tilt_z == 0.0f && e.wobbly_max_tilt_z == 0.0f &&
                            e.wobbly_min_tilt_x < -0.10f && e.wobbly_max_tilt_x > 0.10f);
                ++w7_checked;
            }
        }
    }
    EXPECT_TRUE(w2_checked == 2 && w3_checked == 1 && w4_checked == 1 && w5_checked == 1 && w7_checked == 1);

    // 6. Real Level7 WAVY1 cloth bridge carries rolling ball from z=-1450 to z=-780
    {
        dw.reset();
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {687.9f, -744.2f + 28.0f, -1440.0f});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        for (int t = 0; t < 260; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, 1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(ball.position.z > -820.0f);
        EXPECT_TRUE(ball.position.y > -820.0f && !ball.death_pending && !ball.needs_respawn);
    }

    // 7. Real Level7 dead border lowered safely below lowest track floors & N:GOAL
    {
        EXPECT_TRUE(cw.dead_border_y() < -4500.0f);
        const hb::math::Vec3 safe_spots[] = {
            {1817.9f, -3876.9f + 26.5f, -2113.4f},  // WOBBLY6 lower deck
            {2314.6f, -4030.5f + 26.5f, -2620.3f},  // SAFESPOT(B)
            {2800.0f, -4031.0f + 26.5f, -2620.6f},  // WOBBLY7
            {3350.0f, -4055.5f + 26.5f, -2650.0f},  // N:GOAL
        };
        for (const auto& sp : safe_spots) {
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(b, sp);
            hb::physics::BallPhysics::step_fixed(b, cw);
            EXPECT_TRUE(!b.death_pending && !b.needs_respawn);
        }
        // Crossing lowered bottom E:LIMIT plane (~-4505.5 under N:GOAL, g[136]) triggers OUT!
        hb::physics::BallState fallen_limit;
        hb::physics::BallPhysics::reset(fallen_limit, {3350.0f, -4505.5f, -2650.0f});
        hb::physics::BallPhysics::step_fixed(fallen_limit, cw);
        EXPECT_TRUE(fallen_limit.death_pending);
        // Falling below global dead_border_y triggers OUT!
        hb::physics::BallState fallen_void;
        hb::physics::BallPhysics::reset(fallen_void, {2314.6f, cw.dead_border_y() - 50.0f, -2620.3f});
        hb::physics::BallPhysics::step_fixed(fallen_void, cw);
        EXPECT_TRUE(fallen_void.death_pending && fallen_void.needs_respawn);
    }
#endif
}

void test_race13_pokey_pipes_16_independent_cycle_and_collision() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };
    auto count_popup_sfx = [](const std::vector<hb::game::GameEvent>& events) {
        size_t n = 0;
        for (const auto& ev : events) {
            if (ev.sfx_hint == "popup") {
                ++n;
            }
        }
        return n;
    };

    constexpr float kFloorY = -462.66f;
    constexpr float kMeshH = hb::game::DynamicWorld::kPopCylinderMeshHeight;

    // 1. CI-safe synthetic 4x4 Pokey Pipes test
    {
        hb::physics::CollisionWorld cw;
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({-400.0f, kFloorY, -1300.0f}, {-400.0f, kFloorY, -400.0f}, {400.0f, kFloorY, -400.0f}));
        tris.push_back(make_tri({-400.0f, kFloorY, -1300.0f}, {400.0f, kFloorY, -400.0f}, {400.0f, kFloorY, -1300.0f}));
        cw.build_from_triangles(std::move(tris));

        hb::core::MeshWorld mw;
        const float xs[4] = {-44.0f, 6.0f, 56.0f, 106.0f};
        const float zs[4] = {-785.0f, -835.0f, -885.0f, -935.0f};
        int idx = 1;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                mw.ref_points.push_back(
                    make_ref("POPCYLINDER" + std::to_string(idx++), xs[c], -467.47f, zs[r]));
            }
        }

        hb::game::DynamicWorld dw;
        dw.set_pokey_seed(0x13579BDFu);
        dw.build_from_meshworld(mw, "Level9");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::PopCylinder) == 16);

        // Trigger deferred floor snap against synthetic CollisionWorld, then reset cleanly.
        hb::physics::BallState far_ball;
        hb::physics::BallPhysics::reset(far_ball, {2000.0f, 0.0f, 2000.0f});
        int32_t bonus = 0;
        dw.step_interactions_post_physics(far_ball, cw, bonus, nullptr);
        dw.reset();

        // All 16 tubes start retracted flush with floor and stay flush during idle/countdown.
        for (int t = 0; t < 30; ++t) {
            dw.step_idle();
        }
        for (const auto& e : dw.entities()) {
            EXPECT_TRUE(e.kind == hb::game::DynamicEntityKind::PopCylinder);
            EXPECT_TRUE(!e.pop_selected);
            EXPECT_TRUE(std::abs((e.position.y + kMeshH) - kFloorY) <= 0.15f);
        }

        // Run 10 consecutive 1.0s waves (1000 ticks @ 100 Hz)
        hb::physics::BallState near_ball;
        hb::physics::BallPhysics::reset(near_ball, {30.0f, kFloorY + 26.5f, -860.0f});
        near_ball.on_ground = true;
        std::vector<hb::game::GameEvent> wave_events;
        bool saw_simultaneous_up_and_down = false;
        size_t max_popup_per_wave = 0;
        size_t cur_wave_popups = 0;

        for (int tick = 0; tick < 1000; ++tick) {
            const int phase_tick = tick % hb::game::DynamicWorld::kPopCylinderCycleTicks;
            if (phase_tick == 0) {
                if (tick > 0) {
                    max_popup_per_wave = std::max(max_popup_per_wave, cur_wave_popups);
                }
                cur_wave_popups = 0;
            }
            wave_events.clear();
            dw.step_fixed(near_ball, cw, bonus, &wave_events);
            cur_wave_popups += count_popup_sfx(wave_events);

            if (phase_tick == 0) {
                size_t sel = 0;
                for (const auto& e : dw.entities()) {
                    if (e.pop_selected) {
                        ++sel;
                    }
                }
                EXPECT_TRUE(sel >= hb::game::DynamicWorld::kPopCylinderMinActive &&
                            sel <= hb::game::DynamicWorld::kPopCylinderMaxActive);
            } else if (phase_tick == 12 && tick >= 100) {
                bool any_rising = false;
                bool any_lowering = false;
                for (const auto& e : dw.entities()) {
                    const bool mid = (e.position.y > e.pop_retracted_y + 1.0f &&
                                      e.position.y < e.pop_extended_y - 1.0f);
                    if (mid && e.pop_target_y > e.pop_start_y + 1.0f) {
                        any_rising = true;
                    }
                    if (mid && e.pop_target_y < e.pop_start_y - 1.0f) {
                        any_lowering = true;
                    }
                }
                if (any_rising && any_lowering) {
                    saw_simultaneous_up_and_down = true;
                }
            } else if (phase_tick == hb::game::DynamicWorld::kPopCylinderTransitionTicks - 1) {
                float min_y = 1e9f;
                float max_y = -1e9f;
                for (const auto& e : dw.entities()) {
                    EXPECT_TRUE(std::abs(e.position.y - e.pop_target_y) <= 0.01f);
                    min_y = std::min(min_y, e.position.y);
                    max_y = std::max(max_y, e.position.y);
                }
                EXPECT_TRUE(max_y - min_y > 30.0f);
            }
        }
        max_popup_per_wave = std::max(max_popup_per_wave, cur_wave_popups);
        EXPECT_TRUE(saw_simultaneous_up_and_down);
        EXPECT_TRUE(max_popup_per_wave == 1);

        // Collision A: ball rolls freely over retracted tube
        dw.reset();
        const auto target_pos = dw.entities()[0].position;
        hb::physics::BallState b_ret;
        hb::physics::BallPhysics::reset(b_ret, {target_pos.x - 55.0f, kFloorY + 26.5f, target_pos.z});
        b_ret.velocity = {3.0f, 0.0f, 0.0f};
        for (int t = 0; t < 40; ++t) {
            hb::physics::BallPhysics::step_fixed(b_ret, cw);
            dw.step_interactions_post_physics(b_ret, cw, bonus, nullptr);
        }
        EXPECT_TRUE(b_ret.position.x > target_pos.x + 25.0f);
        EXPECT_TRUE(!b_ret.death_pending && !b_ret.needs_respawn);

        // Collision B: ball rolling into an extended tube is blocked laterally
        dw.reset();
        {
            auto& e0 = dw.entities_mut()[0];
            e0.pop_selected = true;
            e0.pop_start_y = e0.pop_extended_y;
            e0.pop_target_y = e0.pop_extended_y;
            e0.position.y = e0.pop_extended_y;
            e0.prev_position.y = e0.pop_extended_y;
            e0.pop_anim_ticks = hb::game::DynamicWorld::kPopCylinderTransitionTicks;
        }
        hb::physics::BallState b_ext;
        hb::physics::BallPhysics::reset(b_ext, {target_pos.x - 60.0f, kFloorY + 26.5f, target_pos.z});
        b_ext.velocity = {3.5f, 0.0f, 0.0f};
        bool reflected = false;
        for (int t = 0; t < 25; ++t) {
            hb::physics::BallPhysics::step_fixed(b_ext, cw);
            dw.step_interactions_post_physics(b_ext, cw, bonus, nullptr);
            if (b_ext.velocity.x < 0.0f) {
                reflected = true;
            }
            EXPECT_TRUE(b_ext.position.x < target_pos.x);
        }
        EXPECT_TRUE(reflected);

        // Collision C: ball sitting on top of a retracted tube is lifted safely when tube rises
        dw.reset();
        {
            auto& e0 = dw.entities_mut()[0];
            e0.pop_selected = true;
            e0.pop_start_y = e0.pop_retracted_y;
            e0.pop_target_y = e0.pop_extended_y;
            e0.pop_anim_ticks = 0;
        }
        hb::physics::BallState b_lift;
        hb::physics::BallPhysics::reset(b_lift, {target_pos.x, kFloorY + 26.5f, target_pos.z});
        b_lift.on_ground = true;
        for (int t = 0; t < 25; ++t) {
            auto& e0 = dw.entities_mut()[0];
            e0.prev_position = e0.position;
            ++e0.pop_anim_ticks;
            const float u = static_cast<float>(e0.pop_anim_ticks) /
                            static_cast<float>(hb::game::DynamicWorld::kPopCylinderTransitionTicks);
            const float s = (u < 0.5f)
                                ? (4.0f * u * u * u)
                                : (1.0f - 0.5f * std::pow(2.0f - 2.0f * u, 3.0f));
            e0.position.y = e0.pop_start_y + (e0.pop_target_y - e0.pop_start_y) * s;
            e0.velocity = e0.position - e0.prev_position;
            dw.step_interactions_post_physics(b_lift, cw, bonus, nullptr);
        }
        const float expected_top = dw.entities()[0].position.y + kMeshH;
        EXPECT_TRUE(b_lift.position.y >= expected_top + b_lift.radius - 1.0f);
        EXPECT_TRUE(!b_lift.death_pending && !b_lift.needs_respawn);

        // Reset & reset_ball_interactions restore all 16 tubes flush with floor
        dw.reset_ball_interactions();
        for (const auto& e : dw.entities()) {
            EXPECT_TRUE(!e.pop_selected);
            EXPECT_TRUE(std::abs((e.position.y + kMeshH) - kFloorY) <= 0.15f);
        }
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real Level9.MESHWORLD (SKY RACE) verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const auto mw_res =
            hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level9.MESHWORLD").string());
        EXPECT_TRUE(mw_res.ok);
        if (!mw_res.ok) {
            return;
        }
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw_res.world);

        hb::game::DynamicWorld dw;
        dw.set_pokey_seed(0xCAFEBABEu);
        dw.build_from_meshworld(mw_res.world, "Level9");
        dw.load_prefab_colliders(levels_dir.string());

        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::PopCylinder) == 16);

        // Frame 0 alignment: all 16 tubes must already be flush with static floor -462.66
        size_t first_pop_idx = dw.entities().size();
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            const auto& e = dw.entities()[i];
            if (e.kind == hb::game::DynamicEntityKind::PopCylinder) {
                if (first_pop_idx == dw.entities().size()) {
                    first_pop_idx = i;
                }
                const float top_y = e.position.y + kMeshH;
                EXPECT_TRUE(e.pop_floor_resolved);
                EXPECT_TRUE(std::abs(top_y - kFloorY) <= 0.15f);
            }
        }
        EXPECT_TRUE(first_pop_idx < dw.entities().size());

        // Run 3 waves (300 ticks) on real Level9.MESHWORLD
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {30.0f, kFloorY + 26.5f, -860.0f});
        int32_t bonus = 0;
        bool saw_simultaneous = false;
        for (int tick = 0; tick < 300; ++tick) {
            dw.step_fixed(ball, cw, bonus, nullptr);
            const int pt = tick % hb::game::DynamicWorld::kPopCylinderCycleTicks;
            if (pt == 0) {
                size_t sel = 0;
                for (const auto& e : dw.entities()) {
                    if (e.kind == hb::game::DynamicEntityKind::PopCylinder && e.pop_selected) {
                        ++sel;
                    }
                }
                EXPECT_TRUE(sel >= 4 && sel <= 12);
            } else if (pt == 12 && tick >= 100) {
                bool up = false;
                bool down = false;
                for (const auto& e : dw.entities()) {
                    if (e.kind != hb::game::DynamicEntityKind::PopCylinder) {
                        continue;
                    }
                    const bool mid = (e.position.y > e.pop_retracted_y + 1.0f &&
                                      e.position.y < e.pop_extended_y - 1.0f);
                    if (mid && e.pop_target_y > e.pop_start_y + 1.0f) {
                        up = true;
                    }
                    if (mid && e.pop_target_y < e.pop_start_y - 1.0f) {
                        down = true;
                    }
                }
                if (up && down) {
                    saw_simultaneous = true;
                }
            }
        }
        EXPECT_TRUE(saw_simultaneous);

        // Real Level9 collision check: ball rolls freely over retracted tube & is blocked by extended tube
        dw.reset();
        const hb::math::Vec3 p0 = dw.entities()[first_pop_idx].position;
        hb::physics::BallState b_pass;
        hb::physics::BallPhysics::reset(b_pass, {p0.x - 50.0f, kFloorY + 26.5f, p0.z});
        b_pass.velocity = {3.2f, 0.0f, 0.0f};
        std::vector<hb::physics::DynamicColliderInstance> cols;
        for (int t = 0; t < 35; ++t) {
            cols.clear();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(b_pass, cw, nullptr, cols);
            dw.step_interactions_post_physics(b_pass, cw, bonus, nullptr);
        }
        EXPECT_TRUE(b_pass.position.x > p0.x + 25.0f);

        dw.reset();
        {
            auto& pe = dw.entities_mut()[first_pop_idx];
            pe.pop_selected = true;
            pe.pop_start_y = pe.pop_extended_y;
            pe.pop_target_y = pe.pop_extended_y;
            pe.position.y = pe.pop_extended_y;
            pe.prev_position.y = pe.pop_extended_y;
            pe.pop_anim_ticks = hb::game::DynamicWorld::kPopCylinderTransitionTicks;
        }
        hb::physics::BallState b_block;
        hb::physics::BallPhysics::reset(b_block, {p0.x - 58.0f, kFloorY + 26.5f, p0.z});
        b_block.velocity = {3.5f, 0.0f, 0.0f};
        for (int t = 0; t < 25; ++t) {
            cols.clear();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(b_block, cw, nullptr, cols);
            dw.step_interactions_post_physics(b_block, cw, bonus, nullptr);
            EXPECT_TRUE(b_block.position.x < p0.x);
        }
    }
#endif
}

void test_race15_looper_hollow_drum_rotation_and_collision() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };
    auto is_identity_quat = [](const hb::math::Quat& q) {
        return std::abs(q.x) < 1e-5f && std::abs(q.y) < 1e-5f &&
               std::abs(q.z) < 1e-5f && std::abs(std::abs(q.w) - 1.0f) < 1e-5f;
    };

    // 1. CI-safe synthetic hollow drum aligned along local +X axis
    {
        constexpr float kHalfLen = 130.0f;
        constexpr float kInnerR = 118.0f;
        constexpr float kOuterR = 138.0f;
        constexpr int kSegs = 24;

        std::vector<hb::physics::CollisionTriangle> tris;
        tris.reserve(kSegs * 4);
        for (int i = 0; i < kSegs; ++i) {
            const float a0 = (2.0f * hb::math::kPi * static_cast<float>(i)) / static_cast<float>(kSegs);
            const float a1 = (2.0f * hb::math::kPi * static_cast<float>(i + 1)) / static_cast<float>(kSegs);
            const float c0 = std::cos(a0), s0 = std::sin(a0);
            const float c1 = std::cos(a1), s1 = std::sin(a1);

            // Outer cylinder wall
            const hb::math::Vec3 o00{-kHalfLen, kOuterR * c0, kOuterR * s0};
            const hb::math::Vec3 o01{-kHalfLen, kOuterR * c1, kOuterR * s1};
            const hb::math::Vec3 o10{kHalfLen, kOuterR * c0, kOuterR * s0};
            const hb::math::Vec3 o11{kHalfLen, kOuterR * c1, kOuterR * s1};
            tris.push_back(make_tri(o00, o10, o11));
            tris.push_back(make_tri(o00, o11, o01));

            // Inner hollow cylinder wall
            const hb::math::Vec3 i00{-kHalfLen, kInnerR * c0, kInnerR * s0};
            const hb::math::Vec3 i01{-kHalfLen, kInnerR * c1, kInnerR * s1};
            const hb::math::Vec3 i10{kHalfLen, kInnerR * c0, kInnerR * s0};
            const hb::math::Vec3 i11{kHalfLen, kInnerR * c1, kInnerR * s1};
            tris.push_back(make_tri(i00, i11, i10));
            tris.push_back(make_tri(i00, i01, i11));
        }

        auto drum_cw = std::make_shared<hb::physics::CollisionWorld>();
        drum_cw->build_from_triangles(std::move(tris));
        hb::physics::CollisionWorld empty_world;

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("LOOPER", 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "LevelImpossible");
        dw.register_prefab_collider("Levels/LevelImpossible-Looper.MESHWORLD", drum_cw);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Looper) == 1);

        // Continuous rotation check (40 ticks @ 100 Hz)
        for (int t = 0; t < 40; ++t) {
            dw.step_kinematics_pre_physics();
        }
        const auto& looper_rot = dw.entities().front();
        const float expected_ang = -40.0f * hb::game::DynamicWorld::kImpossibleLooperAngularSpeed;
        EXPECT_TRUE(std::abs(looper_rot.anim_angle - expected_ang) < 1e-4f);
        EXPECT_TRUE(looper_rot.anim_angle < 0.0f);
        const float qdiff = std::abs(looper_rot.world_rot.x - looper_rot.prev_world_rot.x) +
                            std::abs(looper_rot.world_rot.w - looper_rot.prev_world_rot.w);
        EXPECT_TRUE(qdiff > 1e-4f);

        // Reset restores angle & world_rot cleanly
        dw.reset_ball_interactions();
        EXPECT_TRUE(std::abs(dw.entities().front().anim_angle) < 1e-6f);
        EXPECT_TRUE(is_identity_quat(dw.entities().front().world_rot));

        // Outer top surface collision & -Z tangential carry (CCW): (-1,0,0) x (0,+R,0) = (0,0,-R)
        dw.reset();
        hb::physics::BallState b_top;
        hb::physics::BallPhysics::reset(b_top, {0.0f, kOuterR + 25.5f, 0.0f});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        for (int t = 0; t < 40; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(b_top, empty_world, nullptr, cols);
            dw.step_interactions_post_physics(b_top, empty_world, bonus, nullptr);
        }
        EXPECT_TRUE(is_finite_vec3(b_top.position) && is_finite_vec3(b_top.velocity));
        EXPECT_TRUE(b_top.position.y > 120.0f);
        EXPECT_TRUE(b_top.velocity.z < -0.05f);

        // Inner hollow bottom surface collision & +Z tangential carry (CCW): (-1,0,0) x (0,-R,0) = (0,0,+R)
        dw.reset();
        hb::physics::BallState b_in;
        hb::physics::BallPhysics::reset(b_in, {0.0f, -kInnerR + 25.5f, 0.0f});
        for (int t = 0; t < 40; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(b_in, empty_world, nullptr, cols);
            dw.step_interactions_post_physics(b_in, empty_world, bonus, nullptr);
        }
        EXPECT_TRUE(is_finite_vec3(b_in.position) && is_finite_vec3(b_in.velocity));
        EXPECT_TRUE(b_in.position.y > -125.0f && b_in.position.y < -40.0f);
        EXPECT_TRUE(b_in.velocity.z > 0.05f);

        // Full reset check
        dw.reset();
        EXPECT_TRUE(std::abs(dw.entities().front().anim_angle) < 1e-6f);
        EXPECT_TRUE(is_identity_quat(dw.entities().front().world_rot));
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real LevelImpossible.MESHWORLD (IMPOSSIBLE RACE) LOOPER verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const auto mw_res = hb::core::MeshWorldLoader::load_from_file(
            (levels_dir / "LevelImpossible.MESHWORLD").string());
        EXPECT_TRUE(mw_res.ok);
        if (!mw_res.ok) {
            return;
        }
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw_res.world);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw_res.world, "LevelImpossible");
        dw.load_prefab_colliders(levels_dir.string());
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Looper) == 1);

        size_t looper_idx = dw.entities().size();
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            if (dw.entities()[i].kind == hb::game::DynamicEntityKind::Looper) {
                looper_idx = i;
                break;
            }
        }
        EXPECT_TRUE(looper_idx < dw.entities().size());
        const hb::math::Vec3 lp = dw.entities()[looper_idx].position;

        // Continuous counter-clockwise rotation check & reset
        for (int t = 0; t < 30; ++t) {
            dw.step_kinematics_pre_physics();
        }
        EXPECT_TRUE(dw.entities()[looper_idx].anim_angle < -0.15f);
        dw.reset();
        EXPECT_TRUE(std::abs(dw.entities()[looper_idx].anim_angle) < 1e-6f);

        // Real outer top solid slice (X = lp.x): stays supported & carried toward -Z (CCW)
        hb::physics::BallState b_top;
        hb::physics::BallPhysics::reset(b_top, {lp.x, lp.y + 138.2f + 25.5f, lp.z});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        for (int t = 0; t < 30; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(b_top, cw, nullptr, cols);
            dw.step_interactions_post_physics(b_top, cw, bonus, nullptr);
        }
        EXPECT_TRUE(is_finite_vec3(b_top.position) && is_finite_vec3(b_top.velocity));
        EXPECT_TRUE(b_top.position.y > lp.y + 120.0f);
        EXPECT_TRUE(b_top.velocity.z < -0.05f);

        // Real inner bottom solid slice (X = lp.x - 80.0f): stays supported & carried toward +Z (CCW)
        dw.reset();
        hb::physics::BallState b_in;
        hb::physics::BallPhysics::reset(b_in, {lp.x - 80.0f, lp.y - 118.0f + 25.5f, lp.z});
        for (int t = 0; t < 30; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(b_in, cw, nullptr, cols);
            dw.step_interactions_post_physics(b_in, cw, bonus, nullptr);
        }
        EXPECT_TRUE(is_finite_vec3(b_in.position) && is_finite_vec3(b_in.velocity));
        EXPECT_TRUE(b_in.position.y > lp.y - 125.0f && b_in.position.y < lp.y - 40.0f);
        EXPECT_TRUE(b_in.velocity.z > 0.05f);
    }
#endif
}

void test_race3_hinged_bridge_250ms_close_and_2s_hold() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. CI-safe synthetic timing + fast-close edge collision safety test
    {
        auto deck_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> deck_tris;
        deck_tris.push_back(make_tri({-300.0f, 0.0f, -100.0f}, {0.0f, 0.0f, 100.0f}, {0.0f, 0.0f, -100.0f}));
        deck_tris.push_back(make_tri({-300.0f, 0.0f, -100.0f}, {-300.0f, 0.0f, 100.0f}, {0.0f, 0.0f, 100.0f}));
        deck_cw->build_from_triangles(std::move(deck_tris));

        hb::physics::CollisionWorld adj_floor;
        std::vector<hb::physics::CollisionTriangle> floor_tris;
        floor_tris.push_back(make_tri({0.0f, 0.0f, -100.0f}, {250.0f, 0.0f, 100.0f}, {250.0f, 0.0f, -100.0f}));
        floor_tris.push_back(make_tri({0.0f, 0.0f, -100.0f}, {0.0f, 0.0f, 100.0f}, {250.0f, 0.0f, 100.0f}));
        adj_floor.build_from_triangles(std::move(floor_tris));

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("BRIDGE", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level2");
        dw.register_prefab_collider("Levels/Level2-Bridge.MESHWORLD", deck_cw);
        EXPECT_TRUE(dw.size() == 1);

        const float max_open = hb::game::DynamicWorld::kHingedBridgeMaxOpenRad;
        // Walk tick-by-tick across 2 full cycles (970 ticks @ 100 Hz)
        float prev_angle = 0.0f;
        for (int tick = 1; tick <= 720; ++tick) {
            dw.step_idle();
            const float ang = dw.entities()[0].anim_angle;
            if (tick <= 199) {
                EXPECT_TRUE(ang == 0.0f);
            } else if (tick >= 201 && tick <= 279) {
                // Opening phase (0.80s, unchanged) moves monotonically upward toward -max_open
                EXPECT_TRUE(ang <= prev_angle + 1e-5f);
            } else if (tick >= 281 && tick <= 459) {
                // Open hold (1.80s, unchanged)
                EXPECT_TRUE(std::abs(ang - (-max_open)) < 1e-4f);
            } else if (tick == 472) {
                // Mid fast-close (250ms transition)
                EXPECT_TRUE(std::abs(ang) > 0.2f && std::abs(ang) < 1.1f);
            } else if (tick == 485) {
                // Close completes within 25 ticks (250ms)
                EXPECT_TRUE(std::abs(ang) < 0.02f);
            } else if (tick >= 486 && tick <= 684) {
                // Closed hold lasts 2.00s (200 ticks) flat at 0.0
                EXPECT_TRUE(ang == 0.0f);
            } else if (tick == 695) {
                // Reopens after the 2.00s closed hold
                EXPECT_TRUE(std::abs(ang) > 0.01f);
            }
            prev_angle = ang;
        }

        // Edge collision safety during fast 250ms close + crossing during 2.0s closed hold
        dw.reset();
        for (int t = 0; t < 455; ++t) {
            dw.step_idle();
        }
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {20.0f, 25.5f, 0.0f});
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        for (int t = 455; t < 510; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, adj_floor, nullptr, cols);
            dw.step_interactions_post_physics(ball, adj_floor, bonus, nullptr);
            EXPECT_TRUE(is_finite_vec3(ball.position) && is_finite_vec3(ball.velocity));
            EXPECT_TRUE(ball.velocity.length() < 10.0f);
            EXPECT_TRUE(!ball.death_pending && !ball.needs_respawn);
        }
        // Now bridge is closed flat during 2.0s hold: roll cleanly across past x=-50
        for (int t = 0; t < 120; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(ball, {-1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, adj_floor, nullptr, cols);
            dw.step_interactions_post_physics(ball, adj_floor, bonus, nullptr);
        }
        EXPECT_TRUE(ball.position.x < -50.0f && ball.position.y > -5.0f && !ball.death_pending);

        // Reset restores phase & angle cleanly
        dw.reset();
        for (int t = 0; t < 350; ++t) {
            dw.step_idle();
        }
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle) > 1.0f);
        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f && dw.entities()[0].phase == 0.0f);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real Level2.MESHWORLD (Intermediate Race) hinged '!' platform timing verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const auto mw_res =
            hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level2.MESHWORLD").string());
        EXPECT_TRUE(mw_res.ok);
        if (!mw_res.ok) {
            return;
        }
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw_res.world, "Level2");
        dw.load_prefab_colliders(levels_dir.string());

        size_t bridge_idx = dw.entities().size();
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            if (dw.entities()[i].kind == hb::game::DynamicEntityKind::Bridge &&
                !dw.entities()[i].is_spinner_bridge) {
                bridge_idx = i;
                break;
            }
        }
        EXPECT_TRUE(bridge_idx < dw.entities().size());
        if (bridge_idx >= dw.entities().size()) {
            return;
        }

        const float max_open = hb::game::DynamicWorld::kHingedBridgeMaxOpenRad;
        for (int tick = 1; tick <= 700; ++tick) {
            dw.step_idle();
            const float ang = dw.entities()[bridge_idx].anim_angle;
            if (tick == 199) {
                EXPECT_TRUE(ang == 0.0f);
            } else if (tick == 280 || tick == 460) {
                EXPECT_TRUE(std::abs(ang - (-max_open)) < 0.01f);
            } else if (tick == 485) {
                EXPECT_TRUE(std::abs(ang) < 0.02f);
            } else if (tick == 684) {
                EXPECT_TRUE(ang == 0.0f);
            } else if (tick == 700) {
                EXPECT_TRUE(std::abs(ang) > 0.02f);
            }
        }
    }
#endif
}

void test_race5_drawbridge_mace_and_windmill_75pct() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Synthetic one-shot drawbridge
    {
        auto deck_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({0.0f, 0.0f, -75.0f}, {300.0f, 0.0f, 75.0f}, {300.0f, 0.0f, -75.0f}));
        tris.push_back(make_tri({0.0f, 0.0f, -75.0f}, {0.0f, 0.0f, 75.0f}, {300.0f, 0.0f, 75.0f}));
        deck_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("DRAWBRIDGE", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level4");
        dw.register_prefab_collider("Levels/Level4-Drawbridge.MESHWORLD", deck_cw);

        hb::physics::CollisionWorld empty_cw;
        hb::physics::BallState far_ball;
        hb::physics::BallPhysics::reset(far_ball, {-900.0f, 25.5f, 0.0f});
        int32_t bonus = 0;

        // Before player arrives: stays closed upright
        for (int t = 0; t < 300; ++t) {
            dw.step_fixed(far_ball, empty_cw, bonus, nullptr);
        }
        EXPECT_TRUE(dw.entities()[0].sub_state == 0);
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle - hb::game::DynamicWorld::kDrawbridgeClosedRad) < 1e-4f);

        // Player enters trigger area: opens one time to flat
        hb::physics::BallState trigger_ball;
        hb::physics::BallPhysics::reset(trigger_ball, {-120.0f, 25.5f, 0.0f});
        for (int t = 0; t < 100; ++t) {
            dw.step_fixed(trigger_ball, empty_cw, bonus, nullptr);
        }
        EXPECT_TRUE(dw.entities()[0].sub_state == 2);
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f);

        // Player moves away & respawns at SAFESPOT: remains permanently open
        hb::physics::BallState away_ball;
        hb::physics::BallPhysics::reset(away_ball, {1200.0f, 25.5f, 0.0f});
        dw.reset_ball_interactions();
        for (int t = 0; t < 600; ++t) {
            dw.step_fixed(away_ball, empty_cw, bonus, nullptr);
        }
        EXPECT_TRUE(dw.entities()[0].sub_state == 2);
        EXPECT_TRUE(dw.entities()[0].anim_angle == 0.0f);

        // Full RESET closes gate again
        dw.reset();
        EXPECT_TRUE(dw.entities()[0].sub_state == 0);
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle - hb::game::DynamicWorld::kDrawbridgeClosedRad) < 1e-4f);
    }

    // 2. Invisible alpha==0 GeomFlags helper + asymmetric slow-raise / fast-slam Mace
    {
        hb::core::GeomFlags gf;
        gf.is_invisible_material = true;
        EXPECT_TRUE(gf.is_hidden());
        EXPECT_TRUE(!gf.no_render);

        EXPECT_TRUE(hb::game::DynamicWorld::kMaceRaiseDurSec >
                    hb::game::DynamicWorld::kMaceSlamDurSec * 4.0f);

        float max_raise_vel = 0.0f;
        float max_slam_vel = 0.0f;
        float prev_a = hb::game::DynamicWorld::eval_mace_angle(0.0f);
        for (int t = 1; t <= 240; ++t) {
            const float a = hb::game::DynamicWorld::eval_mace_angle(static_cast<float>(t) * 0.01f);
            const float da = a - prev_a;
            if (da > max_raise_vel) max_raise_vel = da;
            if (-da > max_slam_vel) max_slam_vel = -da;
            prev_a = a;
        }
        EXPECT_TRUE(max_slam_vel > max_raise_vel * 4.0f);

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("MACE", 0.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("MACE01", 0.0f, 0.0f, -190.0f));
        mw.ref_points.push_back(make_ref("MACE02", 0.0f, 0.0f, -380.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level4");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Mace) == 3);
        EXPECT_TRUE(std::abs(dw.entities()[0].initial_phase - 0.0f) < 1e-4f);
        EXPECT_TRUE(std::abs(dw.entities()[1].initial_phase - 0.80f) < 1e-4f);
        EXPECT_TRUE(std::abs(dw.entities()[2].initial_phase - 1.60f) < 1e-4f);

        // Head hit knockback + Thwomp SFX
        hb::physics::CollisionWorld empty_cw;
        const hb::math::Vec3 head = hb::game::DynamicWorld::mace_head_world_pos(dw.entities()[0]);
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, head + hb::math::Vec3{0.0f, 0.0f, 20.0f});
        std::vector<hb::game::GameEvent> events;
        int32_t bonus = 0;
        dw.step_fixed(ball, empty_cw, bonus, &events);
        EXPECT_TRUE(has_event(events, hb::game::GameEvent::Kind::BumperHit));
        EXPECT_TRUE(ball.velocity.length() > 3.0f);

        dw.reset();
        EXPECT_TRUE(std::abs(dw.entities()[0].phase - 0.0f) < 1e-6f);
        EXPECT_TRUE(std::abs(dw.entities()[1].phase - 0.80f) < 1e-6f);
        EXPECT_TRUE(std::abs(dw.entities()[2].phase - 1.60f) < 1e-6f);
    }

    // 3. Tower Race (Race 5 / Level4) calibrated windmill speed (~0.90 rad/s, ~6.98 s/rev)
    //    with 0.75x calm ratio vs default (1.20 rad/s), continuous per-tick increment,
    //    and 1:1 visual/collider/slerp synchronization.
    {
        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("WINDMILL", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw_l4, dw_other;
        dw_l4.build_from_meshworld(mw, "Level4");
        dw_other.build_from_meshworld(mw, "Level9");

        // Register synthetic collider to verify exact visual <-> collider rotation sync
        auto wm_cw = std::make_shared<hb::physics::CollisionWorld>();
        hb::physics::CollisionTriangle tri;
        tri.v0 = {0.0f, 0.0f, -10.0f};
        tri.v1 = {0.0f, 150.0f, 10.0f};
        tri.v2 = {0.0f, 150.0f, -10.0f};
        wm_cw->build_from_triangles({tri});
        dw_l4.register_prefab_collider("Levels/Level4-Windmill.MESHWORLD", wm_cw);

        constexpr float kExpectedL4RadPerSec = hb::game::DynamicWorld::kRace5WindmillAngularSpeed * 100.0f;
        constexpr float kExpectedOtherRadPerSec = hb::game::DynamicWorld::kWindmillDefaultAngularSpeed * 100.0f;
        EXPECT_TRUE(kExpectedL4RadPerSec >= 0.60f && kExpectedL4RadPerSec <= 1.20f);
        const float rev_period_sec = (2.0f * hb::math::kPi) / kExpectedL4RadPerSec;
        EXPECT_TRUE(rev_period_sec >= 5.0f && rev_period_sec <= 10.5f);

        float prev_angle = dw_l4.entities()[0].anim_angle;
        for (int t = 0; t < 100; ++t) {
            dw_l4.step_idle();
            dw_other.step_idle();
            const float cur_angle = dw_l4.entities()[0].anim_angle;
            EXPECT_TRUE(std::isfinite(cur_angle));
            EXPECT_TRUE(std::abs((cur_angle - prev_angle) -
                                 hb::game::DynamicWorld::kRace5WindmillAngularSpeed) < 1e-5f);
            prev_angle = cur_angle;
        }
        const float ratio = dw_l4.entities()[0].anim_angle / dw_other.entities()[0].anim_angle;
        EXPECT_TRUE(std::abs(ratio - 0.75f) < 1e-4f);
        EXPECT_TRUE(std::abs(dw_l4.entities()[0].anim_angle - kExpectedL4RadPerSec) < 1e-3f);
        EXPECT_TRUE(std::abs(dw_other.entities()[0].anim_angle - kExpectedOtherRadPerSec) < 1e-3f);

        // Verify collider rotation & interpolated render rotation match entity world_rot 1:1
        std::vector<hb::physics::DynamicColliderInstance> cols;
        dw_l4.collect_colliders(cols);
        EXPECT_TRUE(cols.size() == 1);
        if (cols.size() == 1) {
            const auto& e = dw_l4.entities()[0];
            EXPECT_TRUE(std::abs(cols[0].prev_rotation.dot(e.prev_world_rot)) > 0.99999f);
            EXPECT_TRUE(std::abs(cols[0].curr_rotation.dot(e.world_rot)) > 0.99999f);
            std::vector<hb::game::DynamicRenderItem> items0, items_mid, items1;
            dw_l4.collect_render_items(0.0f, items0);
            dw_l4.collect_render_items(0.5f, items_mid);
            dw_l4.collect_render_items(1.0f, items1);
            EXPECT_TRUE(items0.size() == 1 && items_mid.size() == 1 && items1.size() == 1);
            const hb::math::Vec3 probe{0.0f, 100.0f, 0.0f};
            const hb::math::Vec3 p0 = items0[0].model_matrix.transform_point(probe);
            const hb::math::Vec3 pm = items_mid[0].model_matrix.transform_point(probe);
            const hb::math::Vec3 p1 = items1[0].model_matrix.transform_point(probe);
            const hb::math::Vec3 col_p1 = cols[0].curr_rotation.rotate(probe) + cols[0].curr_position;
            EXPECT_TRUE((p1 - col_p1).length() < 1e-3f);
            EXPECT_TRUE((pm - (p0 + p1) * 0.5f).length() < 0.05f);
        }

        // Step across >1 full revolution (700 more ticks = 8.0s total) — strictly smooth, no NaN/jumps
        for (int t = 0; t < 700; ++t) {
            dw_l4.step_idle();
            const float cur_angle = dw_l4.entities()[0].anim_angle;
            EXPECT_TRUE(std::isfinite(cur_angle));
            EXPECT_TRUE(std::abs((cur_angle - prev_angle) -
                                 hb::game::DynamicWorld::kRace5WindmillAngularSpeed) < 1e-4f);
            prev_angle = cur_angle;
        }
        EXPECT_TRUE(dw_l4.entities()[0].anim_angle > 2.0f * hb::math::kPi);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 4. Real Level4-Mace.MESHWORLD & Level4.MESHWORLD verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";

        const auto mace_res =
            hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level4-Mace.MESHWORLD").string());
        EXPECT_TRUE(mace_res.ok);
        if (mace_res.ok) {
            bool found_hidden_proxy = false;
            for (const auto& g : mace_res.world.geoms) {
                if (g.material.diffuse.a <= 0.01f) {
                    found_hidden_proxy = true;
                    EXPECT_TRUE(g.flags.is_invisible_material);
                    EXPECT_TRUE(g.flags.is_hidden());
                    EXPECT_TRUE(!g.flags.no_render);
                }
            }
            EXPECT_TRUE(found_hidden_proxy);
            hb::physics::CollisionWorld mace_cw;
            mace_cw.build_from_meshworld(mace_res.world);
            EXPECT_TRUE(mace_cw.solid_triangles().size() >= 70);
        }

        const auto mw_res =
            hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level4.MESHWORLD").string());
        EXPECT_TRUE(mw_res.ok);
        if (mw_res.ok) {
            hb::physics::CollisionWorld cw;
            cw.build_from_meshworld(mw_res.world);
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(mw_res.world, "Level4");
            dw.load_prefab_colliders(levels_dir.string());

            size_t db_idx = dw.entities().size();
            size_t wm_idx = dw.entities().size();
            size_t mace_count = 0;
            for (size_t i = 0; i < dw.entities().size(); ++i) {
                const auto& e = dw.entities()[i];
                if (e.is_one_shot_drawbridge) db_idx = i;
                if (e.kind == hb::game::DynamicEntityKind::Windmill) wm_idx = i;
                if (e.kind == hb::game::DynamicEntityKind::Mace) ++mace_count;
            }
            EXPECT_TRUE(db_idx < dw.entities().size());
            EXPECT_TRUE(wm_idx < dw.entities().size());
            EXPECT_TRUE(mace_count == 3);

            // Real DRAWBRIDGE one-shot trigger at E:OPENSESAME zone (2100, -760, -1190)
            if (db_idx < dw.entities().size()) {
                EXPECT_TRUE(dw.entities()[db_idx].sub_state == 0);
                hb::physics::BallState b;
                hb::physics::BallPhysics::reset(b, {2100.0f, -760.0f, -1190.0f});
                int32_t bonus = 0;
                for (int t = 0; t < 100; ++t) {
                    dw.step_fixed(b, cw, bonus, nullptr);
                }
                EXPECT_TRUE(dw.entities()[db_idx].sub_state == 2 &&
                            dw.entities()[db_idx].anim_angle == 0.0f);
                hb::physics::BallPhysics::reset(b, {5000.0f, -1000.0f, -1000.0f});
                for (int t = 0; t < 500; ++t) {
                    dw.step_fixed(b, cw, bonus, nullptr);
                }
                EXPECT_TRUE(dw.entities()[db_idx].sub_state == 2 &&
                            dw.entities()[db_idx].anim_angle == 0.0f);
                dw.reset();
                EXPECT_TRUE(dw.entities()[db_idx].sub_state == 0);
            }

            // Real WINDMILL rotates at exact calibrated 0.009 rad/tick (0.90 rad/s, ~6.98 s/rev)
            if (wm_idx < dw.entities().size()) {
                dw.reset();
                for (int t = 0; t < 100; ++t) {
                    dw.step_idle();
                }
                EXPECT_TRUE(std::abs(dw.entities()[wm_idx].anim_angle -
                                     hb::game::DynamicWorld::kRace5WindmillAngularSpeed * 100.0f) < 1e-3f);
            }
        }
    }
#endif
}

void test_race6_speed_cylinder_3s_prelaunch_delay() {
    auto count_sc_sfx = [](const std::vector<hb::game::GameEvent>& evs) {
        int n = 0;
        for (const auto& ev : evs) {
            if (ev.kind == hb::game::GameEvent::Kind::SpeedPad && ev.sfx_hint == "SpeedCylinder") {
                ++n;
            }
        }
        return n;
    };
    auto count_charge_sfx = [](const std::vector<hb::game::GameEvent>& evs) {
        int n = 0;
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "SawStartup") {
                ++n;
            }
        }
        return n;
    };

    // 1. CI-safe synthetic 3.0s (300-tick) pre-launch charging test
    {
        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("SPEEDCYLINDER", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld empty_cw;
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "LevelUp");

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        std::vector<hb::game::GameEvent> evs;
        int32_t bonus = 0;

        // First contact (tick 0): IDLE -> CHARGING (no launch yet, 1 wind-up SFX)
        dw.step_fixed(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1);
        EXPECT_TRUE(dw.entities()[0].state_ticks == 0);
        EXPECT_TRUE(ball.velocity.z < 1.0f);
        EXPECT_TRUE(count_sc_sfx(evs) == 0);
        EXPECT_TRUE(count_charge_sfx(evs) == 1);

        // Continued contact through t=1.5s, t=2.9s, and t=2.99s: timer advances monotonically, no launch, no SFX spam
        int extra_charge_sfx = 0;
        for (int t = 1; t < 300; ++t) {
            evs.clear();
            hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
            dw.step_fixed(ball, empty_cw, bonus, &evs);
            extra_charge_sfx += count_charge_sfx(evs);
            if (t == 150 || t == 290 || t == 299) {
                EXPECT_TRUE(dw.entities()[0].sub_state == 1);
                EXPECT_TRUE(dw.entities()[0].state_ticks == t);
                EXPECT_TRUE(ball.velocity.z < 1.0f);
                EXPECT_TRUE(count_sc_sfx(evs) == 0);
            }
        }
        EXPECT_TRUE(extra_charge_sfx == 0);

        // Tick 300 (t = 3.0s): fires full launch impulse + 1 SpeedCylinder SFX + 50-tick lockout
        evs.clear();
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        dw.step_fixed(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(ball.velocity.z >= 25.0f);
        EXPECT_TRUE(count_sc_sfx(evs) == 1);
        EXPECT_TRUE(dw.entities()[0].sub_state == 0);
        EXPECT_TRUE(dw.entities()[0].state_ticks == 0);
        EXPECT_TRUE(dw.entities()[0].cooldown_ticks == hb::game::DynamicWorld::kSpeedCylinderPostLaunchLockoutTicks);

        // During 50-tick lockout: re-contact must NOT re-arm
        evs.clear();
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        dw.step_fixed(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(dw.entities()[0].sub_state == 0);
        EXPECT_TRUE(count_sc_sfx(evs) == 0 && count_charge_sfx(evs) == 0);

        // Wait out lockout: re-contact arms again
        for (int t = 0; t < 50; ++t) {
            hb::physics::BallPhysics::reset(ball, {5000.0f, 0.0f, 5000.0f});
            dw.step_fixed(ball, empty_cw, bonus, nullptr);
        }
        evs.clear();
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        dw.step_fixed(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1 && count_charge_sfx(evs) == 1);

        // Small bounce tolerance inside hold zone keeps CHARGING and still launches at tick 300
        for (int t = 1; t <= 299; ++t) {
            const float bz = (t % 2 == 0) ? -40.0f : 55.0f;
            hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, bz});
            dw.step_fixed(ball, empty_cw, bonus, nullptr);
            EXPECT_TRUE(dw.entities()[0].sub_state == 1);
        }
        evs.clear();
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 55.0f});
        dw.step_fixed(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(ball.velocity.z >= 25.0f && count_sc_sfx(evs) == 1);

        // Moving far away mid-charge cancels back to IDLE and never launches
        dw.reset();
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        dw.step_fixed(ball, empty_cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1);
        for (int t = 0; t < 100; ++t) {
            dw.step_fixed(ball, empty_cw, bonus, nullptr);
        }
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, -200.0f});
        evs.clear();
        dw.step_fixed(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[0].state_ticks == 0);
        EXPECT_TRUE(count_sc_sfx(evs) == 0 && ball.velocity.z < 1.0f);

        // reset_ball_interactions() and reset() mid-charge immediately return to IDLE (0,0,0)
        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        dw.step_fixed(ball, empty_cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1);
        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[0].state_ticks == 0 &&
                    dw.entities()[0].cooldown_ticks == 0);

        hb::physics::BallPhysics::reset(ball, {72.5f, 10.0f, 0.0f});
        dw.step_fixed(ball, empty_cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1);
        dw.reset();
        EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[0].state_ticks == 0 &&
                    dw.entities()[0].cooldown_ticks == 0);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real LevelUp.MESHWORLD SpeedCylinder 3.0s pre-launch delay verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const auto mw_res =
            hb::core::MeshWorldLoader::load_from_file((levels_dir / "LevelUp.MESHWORLD").string());
        EXPECT_TRUE(mw_res.ok);
        if (!mw_res.ok) {
            return;
        }
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw_res.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw_res.world, "LevelUp");

        size_t sc_idx = dw.entities().size();
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            if (dw.entities()[i].kind == hb::game::DynamicEntityKind::SpeedCylinder) {
                sc_idx = i;
                break;
            }
        }
        EXPECT_TRUE(sc_idx < dw.entities().size());
        if (sc_idx >= dw.entities().size()) {
            return;
        }
        const auto& sc = dw.entities()[sc_idx];
        const hb::math::Quat base_q =
            hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, sc.base_rot_rad.y);
        const hb::math::Vec3 contact_pos = sc.position + base_q.rotate({72.5f, 10.0f, 10.0f});
        const hb::math::Vec3 boost_dir = hb::game::DynamicWorld::speed_cylinder_boost_dir(sc);

        hb::physics::BallState b;
        std::vector<hb::game::GameEvent> evs;
        int32_t bonus = 0;

        hb::physics::BallPhysics::reset(b, contact_pos);
        dw.step_fixed(b, cw, bonus, &evs);
        EXPECT_TRUE(dw.entities()[sc_idx].sub_state == 1 && count_charge_sfx(evs) == 1);
        EXPECT_TRUE(b.velocity.dot(boost_dir) < 1.0f && count_sc_sfx(evs) == 0);

        for (int t = 1; t < 300; ++t) {
            evs.clear();
            hb::physics::BallPhysics::reset(b, contact_pos);
            dw.step_fixed(b, cw, bonus, &evs);
            if (t == 150 || t == 290 || t == 299) {
                EXPECT_TRUE(dw.entities()[sc_idx].sub_state == 1);
                EXPECT_TRUE(b.velocity.dot(boost_dir) < 1.0f && count_sc_sfx(evs) == 0);
            }
        }

        evs.clear();
        hb::physics::BallPhysics::reset(b, contact_pos);
        dw.step_fixed(b, cw, bonus, &evs);
        EXPECT_TRUE(b.velocity.dot(boost_dir) >= 25.0f && count_sc_sfx(evs) == 1);
        EXPECT_TRUE(dw.entities()[sc_idx].sub_state == 0 &&
                    dw.entities()[sc_idx].cooldown_ticks == 50);

        dw.reset();
        EXPECT_TRUE(dw.entities()[sc_idx].sub_state == 0 &&
                    dw.entities()[sc_idx].state_ticks == 0 &&
                    dw.entities()[sc_idx].cooldown_ticks == 0);
    }
#endif
}

std::shared_ptr<hb::physics::CollisionWorld> make_slab_collider(
    float x0, float x1, float y0, float y1, float z0, float z1) {
    auto cw = std::make_shared<hb::physics::CollisionWorld>();
    std::vector<hb::physics::CollisionTriangle> tris;
    auto push_quad = [&](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c, hb::math::Vec3 d) {
        auto add_tri = [&](hb::math::Vec3 v0, hb::math::Vec3 v1, hb::math::Vec3 v2) {
            hb::physics::CollisionTriangle tri;
            tri.v0 = v0;
            tri.v1 = v1;
            tri.v2 = v2;
            tri.normal = (v1 - v0).cross(v2 - v0).normalized();
            tri.bounds = hb::math::AABB::from_triangle(v0, v1, v2);
            tris.push_back(tri);
        };
        add_tri(a, b, c);
        add_tri(a, c, d);
    };
    // Top face (+Y normal in RH: +Z x +X = +Y)
    push_quad({x0, y1, z0}, {x0, y1, z1}, {x1, y1, z1}, {x1, y1, z0});
    // Bottom face (-Y normal in RH)
    push_quad({x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1});
    cw->build_from_triangles(std::move(tris));
    return cw;
}

void test_race7_disappearing_yellow_bridges() {
    // 1. Synthetic CI-safe verification of 6.0s repeating cycle & DFLOOR4 border-only separation
    {
        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("DFLOOR1", 0.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("DFLOOR4", 500.0f, 0.0f, 0.0f));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "LevelDark");
        auto slab = make_slab_collider(-100.0f, 100.0f, -4.0f, 0.0f, -100.0f, 100.0f);
        dw.register_prefab_collider("Levels/LevelDark-DFloor1.MESHWORLD", slab);
        dw.register_prefab_collider("Levels/LevelDark-DFloor4.MESHWORLD", slab);

        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::DFloor) == 2);
        size_t df1_idx = 0;
        size_t df4_idx = 1;
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            if (dw.entities()[i].is_border_only) {
                df4_idx = i;
            } else {
                df1_idx = i;
            }
        }
        EXPECT_TRUE(!dw.entities()[df1_idx].is_border_only);
        EXPECT_TRUE(dw.entities()[df4_idx].is_border_only);
        EXPECT_TRUE(!dw.entities()[df4_idx].is_walkable_collider);

        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::game::DynamicRenderItem> items;

        // Tick 0 initial state: visible & solid
        dw.collect_colliders(cols);
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(cols.size() == 1);
        EXPECT_TRUE(items.size() == 2);

        bool saw_blink_on = false;
        bool saw_blink_off = false;
        for (int t = 1; t <= 600; ++t) {
            dw.step_kinematics_pre_physics();
            const auto& df1 = dw.entities()[df1_idx];
            const auto& df4 = dw.entities()[df4_idx];
            cols.clear();
            items.clear();
            dw.collect_colliders(cols);
            dw.collect_render_items(1.0f, items);

            // DFLOOR4 border-only must stay visible always and never produce a dynamic collider.
            EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_visible(df4));
            EXPECT_TRUE(!hb::game::DynamicWorld::is_dfloor_solid(df4));

            if (t < 200) {
                EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_visible(df1));
                EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_solid(df1));
                EXPECT_TRUE(!hb::game::DynamicWorld::is_dfloor_blinking(df1));
                EXPECT_TRUE(cols.size() == 1 && items.size() == 2);
            } else if (t < 300) {
                EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_blinking(df1));
                EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_solid(df1));
                EXPECT_TRUE(cols.size() == 1);
                if (hb::game::DynamicWorld::is_dfloor_visible(df1)) {
                    saw_blink_on = true;
                    EXPECT_TRUE(items.size() == 2);
                } else {
                    saw_blink_off = true;
                    EXPECT_TRUE(items.size() == 1);
                }
            } else if (t < 600) {
                EXPECT_TRUE(!hb::game::DynamicWorld::is_dfloor_visible(df1));
                EXPECT_TRUE(!hb::game::DynamicWorld::is_dfloor_solid(df1));
                EXPECT_TRUE(cols.empty() && items.size() == 1);
            } else {
                // Tick 600 wraps cleanly back to 0: visible & solid
                EXPECT_TRUE(df1.state_ticks == 0);
                EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_visible(df1));
                EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_solid(df1));
                EXPECT_TRUE(cols.size() == 1 && items.size() == 2);
            }
        }
        EXPECT_TRUE(saw_blink_on && saw_blink_off);

        // Countdown / step_idle must NOT advance disappearing bridge timers before GO!
        dw.step_idle();
        EXPECT_TRUE(dw.entities()[df1_idx].state_ticks == 0);

        // Physics ball support during [0..2s) and [2..3s), fall-through during [3..6s)
        hb::physics::CollisionWorld empty_cw;
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.0f, 0.0f});
        for (int t = 0; t < 280; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_cw, nullptr, cols);
        }
        // Still supported near end of blinking warning (tick 280)
        EXPECT_TRUE(ball.position.y > 20.0f);

        for (int t = 0; t < 80; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_cw, nullptr, cols);
        }
        // By tick 360 (inside vanished window 300..599), ball must have fallen through
        EXPECT_TRUE(ball.position.y < -10.0f);

        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[df1_idx].state_ticks == 0);
        EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_solid(dw.entities()[df1_idx]));
        EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_visible(dw.entities()[df1_idx]));

        for (int t = 0; t < 350; ++t) {
            dw.step_kinematics_pre_physics();
        }
        EXPECT_TRUE(!hb::game::DynamicWorld::is_dfloor_solid(dw.entities()[df1_idx]));
        dw.reset();
        EXPECT_TRUE(dw.entities()[df1_idx].state_ticks == 0);
        EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_solid(dw.entities()[df1_idx]));
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real LevelDark.MESHWORLD check: 4 disappearing bridges (DFLOOR1 x2, DFLOOR2 x1, DFLOOR3 x1) + 1 DFLOOR4 border
    {
        const std::filesystem::path levels_dir = std::filesystem::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const auto dark_path = levels_dir / "LevelDark.MESHWORLD";
        if (std::filesystem::exists(dark_path)) {
            const auto wres = hb::core::MeshWorldLoader::load_from_file(dark_path.string());
            EXPECT_TRUE(wres.ok);
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(wres.world, "LevelDark");
            dw.load_prefab_colliders(levels_dir.string());

            size_t bridge_count = 0;
            size_t border_count = 0;
            for (const auto& e : dw.entities()) {
                if (e.kind == hb::game::DynamicEntityKind::DFloor) {
                    if (e.is_border_only) {
                        ++border_count;
                        EXPECT_TRUE(!e.is_walkable_collider);
                    } else {
                        ++bridge_count;
                        EXPECT_TRUE(e.is_walkable_collider);
                    }
                }
            }
            EXPECT_TRUE(bridge_count == 4);
            EXPECT_TRUE(border_count == 1);

            for (int t = 0; t < 320; ++t) {
                dw.step_kinematics_pre_physics();
            }
            for (const auto& e : dw.entities()) {
                if (e.kind == hb::game::DynamicEntityKind::DFloor) {
                    if (e.is_border_only) {
                        EXPECT_TRUE(hb::game::DynamicWorld::is_dfloor_visible(e));
                    } else {
                        EXPECT_TRUE(!hb::game::DynamicWorld::is_dfloor_visible(e));
                        EXPECT_TRUE(!hb::game::DynamicWorld::is_dfloor_solid(e));
                    }
                }
            }
        }
    }
#endif
}

void test_race7_trode_mild_slow_and_float() {
    // 1. Synthetic CI-safe verification: mild slow + light float, clean crossing without knockback/dizzy
    {
        auto floor_cw = make_slab_collider(-200.0f, 1200.0f, -10.0f, 0.0f, -200.0f, 200.0f);

        hb::core::MeshWorld empty_mw;
        hb::game::DynamicWorld ctrl_dw;
        ctrl_dw.build_from_meshworld(empty_mw, "LevelDark");

        hb::core::MeshWorld trode_mw;
        for (int i = 0; i < 6; ++i) {
            const float x = 120.0f + static_cast<float>(i) * 60.0f;
            const float z = (i % 2 == 0) ? -32.0f : 32.0f;
            trode_mw.ref_points.push_back(make_ref("TRODE0" + std::to_string(i + 1), x, 0.0f, z));
        }
        hb::game::DynamicWorld trode_dw;
        trode_dw.build_from_meshworld(trode_mw, "LevelDark");
        EXPECT_TRUE(trode_dw.count_kind(hb::game::DynamicEntityKind::Trode) == 6);

        hb::physics::BallState ctrl_ball;
        hb::physics::BallPhysics::reset(ctrl_ball, {0.0f, 26.0f, 0.0f});
        hb::physics::BallState trode_ball;
        hb::physics::BallPhysics::reset(trode_ball, {0.0f, 26.0f, 0.0f});

        float ctrl_vx_sum = 0.0f;
        int ctrl_in_zone = 0;
        float trode_vx_sum = 0.0f;
        int trode_in_zone = 0;
        float max_clearance = 0.0f;
        int32_t bonus = 0;

        for (int t = 0; t < 300; ++t) {
            ctrl_dw.step_kinematics_pre_physics();
            hb::physics::BallPhysics::apply_force_v2(ctrl_ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ctrl_ball, *floor_cw);
            ctrl_dw.step_interactions_post_physics(ctrl_ball, *floor_cw, bonus, nullptr);
            if (ctrl_ball.position.x >= 140.0f && ctrl_ball.position.x <= 420.0f) {
                ctrl_vx_sum += ctrl_ball.velocity.x;
                ++ctrl_in_zone;
            }

            trode_dw.step_kinematics_pre_physics();
            hb::physics::BallPhysics::apply_force_v2(trode_ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(trode_ball, *floor_cw);
            trode_dw.step_interactions_post_physics(trode_ball, *floor_cw, bonus, nullptr);
            if (trode_ball.position.x >= 140.0f && trode_ball.position.x <= 420.0f) {
                trode_vx_sum += trode_ball.velocity.x;
                ++trode_in_zone;
                max_clearance = std::max(max_clearance, (trode_ball.position.y - trode_ball.radius) - 0.0f);
            }
        }

        EXPECT_TRUE(ctrl_in_zone > 0 && trode_in_zone > 0);
        const float ctrl_avg = ctrl_vx_sum / static_cast<float>(ctrl_in_zone);
        const float trode_avg = trode_vx_sum / static_cast<float>(trode_in_zone);
        EXPECT_TRUE(trode_avg > 0.25f * ctrl_avg && trode_avg < 0.90f * ctrl_avg);
        EXPECT_TRUE(max_clearance >= 3.0f && max_clearance <= 40.0f);
        EXPECT_TRUE(trode_ball.position.x > 480.0f);
        EXPECT_TRUE(trode_ball.impact_count == 0 && !trode_ball.needs_respawn);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real LevelDark.MESHWORLD TRODE cluster traversal
    {
        const std::filesystem::path levels_dir = std::filesystem::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const auto dark_path = levels_dir / "LevelDark.MESHWORLD";
        if (std::filesystem::exists(dark_path)) {
            const auto wres = hb::core::MeshWorldLoader::load_from_file(dark_path.string());
            EXPECT_TRUE(wres.ok);
            hb::physics::CollisionWorld cw;
            cw.build_from_meshworld(wres.world);
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(wres.world, "LevelDark");
            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Trode) == 13);

            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, {3600.0f, -3487.4f + 26.0f, -3473.7f});
            int32_t bonus = 0;
            float max_clearance = 0.0f;
            float vx_sum = 0.0f;
            int in_zone = 0;
            for (int t = 0; t < 250; ++t) {
                dw.step_kinematics_pre_physics();
                hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.12f);
                hb::physics::BallPhysics::step_fixed(ball, cw);
                dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
                if (ball.position.x >= 3630.0f && ball.position.x <= 3750.0f) {
                    vx_sum += ball.velocity.x;
                    ++in_zone;
                    max_clearance = std::max(max_clearance, (ball.position.y - ball.radius) - (-3488.3f));
                }
            }
            EXPECT_TRUE(in_zone > 0);
            const float avg_vx = vx_sum / static_cast<float>(in_zone);
            EXPECT_TRUE(avg_vx > 0.8f && avg_vx < 4.3f);
            EXPECT_TRUE(max_clearance >= 3.0f && max_clearance <= 40.0f);
            EXPECT_TRUE(ball.position.x > 3800.0f);
            EXPECT_TRUE(ball.impact_count == 0 && !ball.needs_respawn);
        }
    }
#endif
}

void test_race7_visual_only_vanishing_bordered_tracks() {
    // 1. Synthetic CI-safe verification of Segment 1 (immediate 500ms blink) & Segment 2 (500ms delay + 500ms blink)
    {
        auto floor_cw = make_slab_collider(-500.0f, 1500.0f, -10.0f, 0.0f, -200.0f, 200.0f);
        hb::game::DynamicWorld dw;
        dw.add_vanishing_floor_segment(hb::game::VanishingFloorSegment{
            1, {100.0f, -10.0f, -50.0f}, {150.0f, 60.0f, 50.0f},
            0, 50, hb::game::VanishSegmentState::Visible, 0, false});
        dw.add_vanishing_floor_segment(hb::game::VanishingFloorSegment{
            2, {600.0f, -10.0f, -50.0f}, {650.0f, 60.0f, 50.0f},
            50, 50, hb::game::VanishSegmentState::Visible, 0, false});

        EXPECT_TRUE(dw.hidden_visual_group_mask() == 0u);
        int32_t bonus = 0;

        // Trigger Segment 1: immediate 500ms blink -> Hidden at tick 50
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {125.0f, 26.0f, 0.0f});
        dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
        EXPECT_TRUE(dw.vanishing_segments()[0].state == hb::game::VanishSegmentState::Blinking);
        EXPECT_TRUE(dw.is_vanishing_segment_visible(1));

        bool s1_on = dw.is_vanishing_segment_visible(1);
        bool s1_off = !s1_on;
        hb::physics::BallPhysics::reset(b, {0.0f, 26.0f, 0.0f});
        for (int t = 1; t < 50; ++t) {
            dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
            EXPECT_TRUE(dw.vanishing_segments()[0].state == hb::game::VanishSegmentState::Blinking);
            if (dw.is_vanishing_segment_visible(1)) {
                s1_on = true;
            } else {
                s1_off = true;
            }
        }
        EXPECT_TRUE(s1_on && s1_off);
        dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
        EXPECT_TRUE(dw.vanishing_segments()[0].state == hb::game::VanishSegmentState::Hidden);
        EXPECT_TRUE((dw.hidden_visual_group_mask() & (1u << 1)) != 0u);
        EXPECT_TRUE(dw.vanishing_segments()[1].state == hb::game::VanishSegmentState::Visible);

        // Trigger Segment 2: 500ms delay (visible) -> 500ms blink -> Hidden at tick 100
        hb::physics::BallPhysics::reset(b, {625.0f, 26.0f, 0.0f});
        dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
        EXPECT_TRUE(dw.vanishing_segments()[1].state == hb::game::VanishSegmentState::Delay);
        EXPECT_TRUE(dw.is_vanishing_segment_visible(2));

        hb::physics::BallPhysics::reset(b, {0.0f, 26.0f, 0.0f});
        for (int t = 1; t < 50; ++t) {
            dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
            EXPECT_TRUE(dw.vanishing_segments()[1].state == hb::game::VanishSegmentState::Delay);
            EXPECT_TRUE(dw.is_vanishing_segment_visible(2));
            EXPECT_TRUE((dw.hidden_visual_group_mask() & (1u << 2)) == 0u);
        }
        // Tick 50 enters Blinking
        dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
        EXPECT_TRUE(dw.vanishing_segments()[1].state == hb::game::VanishSegmentState::Blinking);
        bool s2_on = dw.is_vanishing_segment_visible(2);
        bool s2_off = !s2_on;
        for (int t = 1; t < 50; ++t) {
            dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
            EXPECT_TRUE(dw.vanishing_segments()[1].state == hb::game::VanishSegmentState::Blinking);
            if (dw.is_vanishing_segment_visible(2)) {
                s2_on = true;
            } else {
                s2_off = true;
            }
        }
        EXPECT_TRUE(s2_on && s2_off);
        // Tick 100 enters Hidden
        dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
        EXPECT_TRUE(dw.vanishing_segments()[1].state == hb::game::VanishSegmentState::Hidden);
        EXPECT_TRUE(dw.hidden_visual_group_mask() == ((1u << 1) | (1u << 2)));

        // Floor collision remains 100% solid while both segments are visually hidden
        for (float px : {125.0f, 625.0f}) {
            hb::physics::BallPhysics::reset(b, {px, 26.0f, 0.0f});
            for (int t = 0; t < 30; ++t) {
                hb::physics::BallPhysics::step_fixed(b, *floor_cw);
                dw.step_interactions_post_physics(b, *floor_cw, bonus, nullptr);
            }
            EXPECT_TRUE(b.on_ground && b.position.y >= 25.0f);
        }

        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.hidden_visual_group_mask() == 0u);
        EXPECT_TRUE(dw.vanishing_segments()[0].state == hb::game::VanishSegmentState::Visible);
        EXPECT_TRUE(dw.vanishing_segments()[1].state == hb::game::VanishSegmentState::Visible);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real LevelDark.MESHWORLD submesh separation, border preservation, solid floor & reset
    {
        const std::filesystem::path levels_dir = std::filesystem::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const auto dark_path = levels_dir / "LevelDark.MESHWORLD";
        if (std::filesystem::exists(dark_path)) {
            const auto wres = hb::core::MeshWorldLoader::load_from_file(dark_path.string());
            EXPECT_TRUE(wres.ok);
            const auto& mw = wres.world;

            int seg1_tris = 0;
            int seg2_tris = 0;
            int border_leaked_tris = 0;
            for (size_t gi = 0; gi < mw.geoms.size(); ++gi) {
                const auto& g = mw.geoms[gi];
                const bool is_seg1_border = (gi == 173 || gi == 170 || gi == 163 || gi == 121 || gi == 2);
                for (size_t t = 0; t + 2 < g.indices.size(); t += 3) {
                    const auto& mv0 = mw.vertices[g.indices[t]];
                    const auto& mv1 = mw.vertices[g.indices[t + 1]];
                    const auto& mv2 = mw.vertices[g.indices[t + 2]];
                    const uint8_t gid = hb::game::DynamicWorld::classify_vanishing_floor_group(
                        "LevelDark", g,
                        {mv0.x, mv0.y, mv0.z},
                        {mv1.x, mv1.y, mv1.z},
                        {mv2.x, mv2.y, mv2.z});
                    if (is_seg1_border && gid != 0) {
                        ++border_leaked_tris;
                    }
                    if (gid == 1) {
                        ++seg1_tris;
                    } else if (gid == 2) {
                        ++seg2_tris;
                    }
                }
            }
            EXPECT_TRUE(seg1_tris == 62);
            EXPECT_TRUE(seg2_tris == 144);
            EXPECT_TRUE(border_leaked_tris == 0);

            hb::physics::CollisionWorld cw;
            cw.build_from_meshworld(mw);
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(mw, "LevelDark");
            dw.load_prefab_colliders(levels_dir.string());

            int32_t bonus = 0;
            hb::physics::BallState b;
            // Trigger Segment 1 entry (right side of curve)
            hb::physics::BallPhysics::reset(b, {3880.0f, -3487.4f + 26.0f, -3650.0f});
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            // Trigger Segment 2 entry (CP A / E:LIGHTSOFF doorway)
            hb::physics::BallPhysics::reset(b, {3469.0f, -4026.5f + 26.0f, -4115.0f});
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);

            // Advance until both are Hidden
            hb::physics::BallPhysics::reset(b, {319.6f, -1067.5f + 26.0f, -695.0f});
            for (int t = 0; t < 105; ++t) {
                dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            }
            EXPECT_TRUE(dw.hidden_visual_group_mask() == ((1u << 1) | (1u << 2)));

            // DFLOOR4 yellow border for Segment 2 must still be emitted in render items
            std::vector<hb::game::DynamicRenderItem> items;
            dw.collect_render_items(1.0f, items);
            bool found_dfloor4 = false;
            for (const auto& it : items) {
                if (it.asset_path.find("DFloor4") != std::string::npos) {
                    found_dfloor4 = true;
                    break;
                }
            }
            EXPECT_TRUE(found_dfloor4);

            // Both hidden checkerboard floors must remain 100% solid
            for (const hb::math::Vec3& p : {
                     hb::math::Vec3{3794.9f, -3570.3f + 26.0f, -3771.3f},
                     hb::math::Vec3{3664.7f, -4026.5f + 26.0f, -3991.0f}}) {
                hb::physics::BallPhysics::reset(b, p);
                for (int t = 0; t < 40; ++t) {
                    hb::physics::BallPhysics::step_fixed(b, cw);
                    dw.step_interactions_post_physics(b, cw, bonus, nullptr);
                }
                EXPECT_TRUE(!b.needs_respawn && b.on_ground);
            }

            // Full reset restores floor visibility cleanly
            dw.reset();
            EXPECT_TRUE(dw.hidden_visual_group_mask() == 0u);
        }
    }
#endif
}

void test_race10_handsaw_motion_mild_bounce_and_slow() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };

    // 1. Synthetic separation: SAW/SAW2 -> Handsaw, SAWBLADE1 -> Sawblade (Race 8 circular)
    {
        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("SAW", 0.0f, 54.0f, 0.0f));
        mw.ref_points.push_back(make_ref("SAW2", 400.0f, 54.0f, 0.0f));
        mw.ref_points.push_back(make_ref("SAWBLADE1", 800.0f, 60.0f, 0.0f));

        hb::core::Spline sp;
        sp.name = "SawPath";
        sp.points.push_back({0.0f, 0.0f, 0.0f});
        sp.points.push_back({0.0f, 0.0f, -120.0f});
        sp.points.push_back({80.0f, 0.0f, -200.0f});
        mw.splines.push_back(std::move(sp));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level8");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Handsaw) == 2);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Sawblade) == 1);

        // Save initial states for reset check
        const hb::math::Vec3 init_pos0 = dw.entities()[0].position;
        const float init_phase0 = dw.entities()[0].phase;
        const float init_t0 = dw.entities()[0].path_t;
        const float init_yaw0 = dw.entities()[0].anim_angle;
        const float init_sawblade_ang = dw.entities()[2].anim_angle;

        // Verify reciprocating cutting motion & spline travel (NO circular X-axis tumble!)
        float min_y0 = init_pos0.y;
        float max_y0 = init_pos0.y;
        float min_y1 = dw.entities()[1].position.y;
        float max_y1 = dw.entities()[1].position.y;
        int dy_sign_changes = 0;
        int prev_dy_sign = 0;
        float max_xz_travel = 0.0f;
        for (int t = 0; t < 150; ++t) {
            dw.step_idle();
            const auto& s0 = dw.entities()[0];
            const auto& s1 = dw.entities()[1];
            min_y0 = std::min(min_y0, s0.position.y);
            max_y0 = std::max(max_y0, s0.position.y);
            min_y1 = std::min(min_y1, s1.position.y);
            max_y1 = std::max(max_y1, s1.position.y);
            const float dy = s0.position.y - s0.prev_position.y;
            if (std::abs(dy) > 0.05f) {
                const int sg = (dy > 0.0f) ? 1 : -1;
                if (prev_dy_sign != 0 && sg != prev_dy_sign) {
                    ++dy_sign_changes;
                }
                prev_dy_sign = sg;
            }
            const float dist_xz = std::hypot(s0.position.x - init_pos0.x, s0.position.z - init_pos0.z);
            max_xz_travel = std::max(max_xz_travel, dist_xz);
            // Local Y axis stays strictly upright for Handsaw
            const hb::math::Vec3 up0 = s0.world_rot.rotate({0.0f, 1.0f, 0.0f});
            const hb::math::Vec3 up1 = s1.world_rot.rotate({0.0f, 1.0f, 0.0f});
            EXPECT_TRUE(up0.y > 0.999f && up1.y > 0.999f);
        }
        EXPECT_TRUE((max_y0 - min_y0) >= 44.0f);
        EXPECT_TRUE((max_y1 - min_y1) >= 44.0f);
        EXPECT_TRUE(dy_sign_changes >= 4);
        EXPECT_TRUE(max_xz_travel >= 80.0f);
        // Circular SAWBLADE1 still spins around local X (Race 8 parity)
        EXPECT_TRUE(std::abs(dw.entities()[2].anim_angle - init_sawblade_ang) > 10.0f);
        EXPECT_TRUE(dw.entities()[2].world_rot.rotate({0.0f, 1.0f, 0.0f}).y < 0.999f ||
                    std::abs(dw.entities()[2].anim_angle) > 0.5f);

        // Reset restores Handsaw phase, path_t, position, and yaw exactly
        dw.reset();
        EXPECT_TRUE((dw.entities()[0].position - init_pos0).length() < 1e-3f);
        EXPECT_TRUE(std::abs(dw.entities()[0].phase - init_phase0) < 1e-5f);
        EXPECT_TRUE(std::abs(dw.entities()[0].path_t - init_t0) < 1e-5f);
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle - init_yaw0) < 1e-4f);
    }

    // 2. Synthetic collision: mild rebound, temporary slow, NO shatter/dizzy, cooldown, & respawn cleanup
    {
        std::vector<hb::physics::CollisionTriangle> floor_tris;
        floor_tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, 500.0f}));
        floor_tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, -500.0f}));
        std::vector<hb::physics::Safespot> spots = {{"SAFESPOT", {-200.0f, 0.0f, 0.0f}}};
        hb::physics::CollisionWorld cw;
        cw.build_from_triangles(floor_tris, spots);

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("SAW", 0.0f, 54.0f, 0.0f));
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level8");

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {26.0f, 26.0f, 0.0f});
        ball.velocity = {-3.0f, 0.0f, 0.0f};
        int32_t bonus = 0;
        std::vector<hb::game::GameEvent> evs;
        dw.step_interactions_post_physics(ball, cw, bonus, &evs);

        bool saw_cut_sfx = false;
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "SawCut") {
                saw_cut_sfx = true;
            }
        }
        EXPECT_TRUE(saw_cut_sfx);
        EXPECT_TRUE(ball.velocity.x > 0.5f && ball.velocity.length() < 3.5f);
        EXPECT_TRUE(ball.velocity.y <= 0.5f);
        EXPECT_TRUE(!ball.needs_respawn && !ball.death_pending);
        EXPECT_TRUE(ball.impact_count == 0 && ball.dizzy_total_count == 0);
        EXPECT_TRUE(ball.slow_timer == hb::physics::BallState::kSawSlowDurationTicks);
        EXPECT_TRUE(std::abs(ball.slow_factor - hb::physics::BallState::kSawSlowSpeedMult) < 1e-4f);

        // Cooldown prevents re-triggering on consecutive tick
        evs.clear();
        dw.step_interactions_post_physics(ball, cw, bonus, &evs);
        bool spam_sfx = false;
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "SawCut") {
                spam_sfx = true;
            }
        }
        EXPECT_TRUE(!spam_sfx);

        // Slow reduces speed cleanly vs unslowed control ball, then recovers
        hb::physics::BallState b_slow;
        hb::physics::BallState b_norm;
        hb::physics::BallPhysics::reset(b_slow, {-300.0f, 26.5f, -100.0f});
        hb::physics::BallPhysics::reset(b_norm, {-300.0f, 26.5f, 100.0f});
        hb::physics::BallPhysics::apply_temporary_slow(
            b_slow,
            hb::physics::BallState::kSawSlowDurationTicks,
            hb::physics::BallState::kSawSlowSpeedMult);
        for (int t = 0; t < 60; ++t) {
            hb::physics::BallPhysics::apply_force_v2(b_slow, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::apply_force_v2(b_norm, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(b_slow, cw);
            hb::physics::BallPhysics::step_fixed(b_norm, cw);
        }
        EXPECT_TRUE(b_slow.velocity.x < b_norm.velocity.x * 0.72f);

        for (int t = 0; t < hb::physics::BallState::kSawSlowDurationTicks; ++t) {
            hb::physics::BallPhysics::step_fixed(b_slow, cw);
        }
        EXPECT_TRUE(b_slow.slow_timer == 0 && std::abs(b_slow.slow_factor - 1.0f) < 1e-5f);

        // Respawn & full reset clear slow state immediately
        hb::physics::BallPhysics::apply_temporary_slow(b_slow);
        EXPECT_TRUE(b_slow.slow_timer > 0);
        EXPECT_TRUE(hb::physics::BallPhysics::respawn_at_safespot(b_slow, cw));
        EXPECT_TRUE(b_slow.slow_timer == 0 && std::abs(b_slow.slow_factor - 1.0f) < 1e-5f);

        hb::physics::BallPhysics::apply_temporary_slow(b_slow);
        dw.reset_ball_interactions();
        hb::physics::BallPhysics::reset(b_slow, {-200.0f, 26.5f, 0.0f});
        EXPECT_TRUE(b_slow.slow_timer == 0 && std::abs(b_slow.slow_factor - 1.0f) < 1e-5f);
        EXPECT_TRUE(dw.entities()[0].cooldown_ticks == 0);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 3. Real Level8.MESHWORLD (Race 10 / Toob Race) verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        if (fs::exists(levels_dir / "Level8.MESHWORLD") &&
            fs::exists(levels_dir / "Level8-Saw.MESHWORLD")) {
            const auto wres = hb::core::MeshWorldLoader::load_from_file(
                (levels_dir / "Level8.MESHWORLD").string());
            EXPECT_TRUE(wres.ok);
            hb::physics::CollisionWorld cw;
            cw.build_from_meshworld(wres.world);
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(wres.world, "Level8");
            dw.load_prefab_colliders(levels_dir.string());

            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Handsaw) == 2);
            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Sawblade) == 0);

            int saw_count = 0;
            std::vector<hb::math::Vec3> init_positions;
            std::vector<float> min_ys, max_ys;
            for (const auto& e : dw.entities()) {
                if (e.kind == hb::game::DynamicEntityKind::Handsaw) {
                    ++saw_count;
                    init_positions.push_back(e.position);
                    min_ys.push_back(e.position.y);
                    max_ys.push_back(e.position.y);
                }
            }
            EXPECT_TRUE(saw_count == 2);

            for (int t = 0; t < 200; ++t) {
                dw.step_idle();
                size_t k = 0;
                for (const auto& e : dw.entities()) {
                    if (e.kind == hb::game::DynamicEntityKind::Handsaw) {
                        min_ys[k] = std::min(min_ys[k], e.position.y);
                        max_ys[k] = std::max(max_ys[k], e.position.y);
                        const hb::math::Vec3 up = e.world_rot.rotate({0.0f, 1.0f, 0.0f});
                        EXPECT_TRUE(up.y > 0.999f);
                        // Blade tip (+65.6) stays well above track floor (-1470.14);
                        // handle top (-78.6) stays tucked beneath track floor (-1470.14).
                        EXPECT_TRUE(e.position.y + 65.6f > -1470.14f + 20.0f);
                        EXPECT_TRUE(e.position.y - 78.6f < -1470.14f);
                        ++k;
                    }
                }
            }
            for (size_t k = 0; k < 2; ++k) {
                EXPECT_TRUE((max_ys[k] - min_ys[k]) >= 44.0f);
            }

            // Reset & roll player ball across SAW on Level8 track floor
            dw.reset();
            const hb::game::DynamicEntity* saw0 = nullptr;
            for (const auto& e : dw.entities()) {
                if (e.kind == hb::game::DynamicEntityKind::Handsaw && e.name == "SAW") {
                    saw0 = &e;
                    break;
                }
            }
            EXPECT_TRUE(saw0 != nullptr);
            if (saw0 != nullptr) {
                const hb::math::Vec3 flat_n = saw0->world_rot.rotate({1.0f, 0.0f, 0.0f}).normalized();
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(
                    ball,
                    {saw0->position.x + flat_n.x * 28.0f,
                     -1470.14f + 26.5f,
                     saw0->position.z + flat_n.z * 28.0f});
                ball.velocity = -flat_n * 2.8f;
                int32_t bonus = 0;
                bool hit_saw = false;
                std::vector<hb::physics::DynamicColliderInstance> cols;
                for (int t = 0; t < 25; ++t) {
                    cols.clear();
                    dw.step_kinematics_pre_physics();
                    dw.collect_colliders(cols);
                    hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
                    std::vector<hb::game::GameEvent> evs;
                    dw.step_interactions_post_physics(ball, cw, bonus, &evs);
                    for (const auto& ev : evs) {
                        if (ev.sfx_hint == "SawCut") {
                            hit_saw = true;
                        }
                    }
                    if (hit_saw) {
                        break;
                    }
                }
                EXPECT_TRUE(hit_saw);
                EXPECT_TRUE(!ball.needs_respawn && !ball.death_pending);
                EXPECT_TRUE(ball.impact_count == 0 && ball.dizzy_total_count == 0);
                EXPECT_TRUE(ball.slow_timer > 0);
            }
        }
    }
#endif
}

void test_race11_wobbly_seams_and_cpb_diagonal_lock() {
    auto make_tri = [](hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
        hb::physics::CollisionTriangle t;
        t.v0 = a;
        t.v1 = b;
        t.v2 = c;
        return t;
    };
    auto make_flat_deck = [&](float xmin, float xmax, float y, float zmin, float zmax) {
        auto cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        tris.push_back(make_tri({xmin, y, zmin}, {xmin, y, zmax}, {xmax, y, zmax}));
        tris.push_back(make_tri({xmin, y, zmin}, {xmax, y, zmax}, {xmax, y, zmin}));
        cw->build_from_triangles(std::move(tris));
        return cw;
    };

    // 1. CI-safe synthetic verification of WOBBLY2 (-8 deg X), WOBBLY6 (-10,-10 deg Rz*Rx), and WOBBLY7 (X-only +/-7 deg)
    {
        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("WOBBLY2", 0.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("WOBBLY6", 1000.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("WOBBLY7", 2000.0f, 0.0f, 0.0f));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level7");
        dw.register_prefab_collider("Levels/Level7-Wobbly2.MESHWORLD", make_flat_deck(-150.0f, 150.0f, 0.0f, -350.0f, 350.0f));
        dw.register_prefab_collider("Levels/Level7-Wobbly6.MESHWORLD", make_flat_deck(-350.0f, 350.0f, 0.0f, -350.0f, 350.0f));
        dw.register_prefab_collider("Levels/Level7-Wobbly7.MESHWORLD", make_flat_deck(-200.0f, 200.0f, 0.0f, -250.0f, 250.0f));

        hb::physics::CollisionWorld empty_cw;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;

        // WOBBLY2: hold ball at -Z edge -> tilts to exact -8.0 deg with Z strictly 0
        {
            dw.reset();
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(b, {80.0f, 26.5f, -280.0f});
            float min_ax = 0.0f;
            for (int t = 0; t < 240; ++t) {
                cols.clear();
                dw.step_kinematics_pre_physics();
                dw.collect_colliders(cols);
                b.on_ground = true;
                b.position = {80.0f, 26.5f, -280.0f};
                dw.step_interactions_post_physics(b, empty_cw, bonus, nullptr);
                EXPECT_TRUE(dw.entities()[0].anim_angle_secondary == 0.0f);
                min_ax = std::min(min_ax, dw.entities()[0].anim_angle);
            }
            const auto& w2 = dw.entities()[0];
            EXPECT_TRUE(w2.anim_angle_secondary == 0.0f);
            EXPECT_TRUE(min_ax <= -8.0f * hb::math::kDegToRad + 0.005f);
            EXPECT_TRUE(min_ax >= -8.0f * hb::math::kDegToRad - 1e-4f);
        }

        // WOBBLY6: hold ball at (+X, -Z) V-corner -> reaches (-10, -10) deg and obeys Rz * Rx composition
        {
            dw.reset();
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(b, {1280.0f, 26.5f, -280.0f});
            float min_ax = 0.0f;
            float min_az = 0.0f;
            for (int t = 0; t < 260; ++t) {
                cols.clear();
                dw.step_kinematics_pre_physics();
                dw.collect_colliders(cols);
                b.on_ground = true;
                b.position = dw.entities()[1].home_pos +
                             dw.entities()[1].world_rot.rotate({280.0f, 26.5f, -280.0f});
                dw.step_interactions_post_physics(b, empty_cw, bonus, nullptr);
                min_ax = std::min(min_ax, dw.entities()[1].anim_angle);
                min_az = std::min(min_az, dw.entities()[1].anim_angle_secondary);
            }
            EXPECT_TRUE(min_ax <= -10.0f * hb::math::kDegToRad + 0.005f);
            EXPECT_TRUE(min_az <= -10.0f * hb::math::kDegToRad + 0.005f);
            const float ax = -10.0f * hb::math::kDegToRad;
            const float az = -10.0f * hb::math::kDegToRad;
            const hb::math::Quat q_rz_rx =
                (hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, az) *
                 hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, ax))
                    .normalized();
            const hb::math::Vec3 corner_rzrx = q_rz_rx.rotate({350.0f, 256.25f, -350.0f});
            EXPECT_TRUE(std::abs(corner_rzrx.x - 377.95f) < 0.5f &&
                        std::abs(corner_rzrx.y - 127.89f) < 0.5f &&
                        std::abs(corner_rzrx.z - (-389.18f)) < 0.5f);
        }

        // WOBBLY7: hold ball off-center in both +X and +Z -> tilts ONLY around X (+/-7.0 deg), Z strictly 0
        {
            dw.reset();
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(b, {2120.0f, 26.5f, 180.0f});
            float max_ax = 0.0f;
            for (int t = 0; t < 240; ++t) {
                cols.clear();
                dw.step_kinematics_pre_physics();
                dw.collect_colliders(cols);
                b.on_ground = true;
                b.position = {2120.0f, 26.5f, 180.0f};
                dw.step_interactions_post_physics(b, empty_cw, bonus, nullptr);
                EXPECT_TRUE(dw.entities()[2].anim_angle_secondary == 0.0f);
                max_ax = std::max(max_ax, dw.entities()[2].anim_angle);
            }
            const auto& w7 = dw.entities()[2];
            EXPECT_TRUE(w7.anim_angle_secondary == 0.0f);
            EXPECT_TRUE(max_ax > 0.05f &&
                        max_ax <= 7.0f * hb::math::kDegToRad + 1e-4f);
            dw.reset_ball_interactions();
            EXPECT_TRUE(w7.anim_angle == 0.0f && w7.anim_angle_secondary == 0.0f);
        }
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real Level7.MESHWORLD seam flushness & CP (B) WOBBLY7 single-axis diagonal verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        if (fs::exists(levels_dir / "Level7.MESHWORLD")) {
            const auto wres = hb::core::MeshWorldLoader::load_from_file(
                (levels_dir / "Level7.MESHWORLD").string());
            EXPECT_TRUE(wres.ok);
            hb::physics::CollisionWorld cw;
            cw.build_from_meshworld(wres.world);
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(wres.world, "Level7");
            dw.load_prefab_colliders(levels_dir.string());

            const hb::game::DynamicEntity* w2_2 = nullptr;
            const hb::game::DynamicEntity* w6 = nullptr;
            const hb::game::DynamicEntity* w7 = nullptr;
            int w2_seen = 0;
            for (const auto& e : dw.entities()) {
                if (e.kind == hb::game::DynamicEntityKind::Wobbly) {
                    if (e.primary_asset.find("Wobbly2") != std::string::npos) {
                        if (++w2_seen == 2) {
                            w2_2 = &e;
                        }
                    } else if (e.primary_asset.find("Wobbly6") != std::string::npos) {
                        w6 = &e;
                    } else if (e.primary_asset.find("Wobbly7") != std::string::npos) {
                        w7 = &e;
                    }
                }
            }
            EXPECT_TRUE(w2_2 != nullptr && w6 != nullptr && w7 != nullptr);

            // Seam 1: WOBBLY2 #2 (-Z lip at -8.0 deg) matches static ramp lip (1537.95, -2512.31, -1639.06)
            if (w2_2 != nullptr) {
                const hb::math::Quat q_seam =
                    hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, w2_2->wobbly_min_tilt_x);
                const hb::math::Vec3 lip_w =
                    w2_2->home_pos + q_seam.rotate({0.0f, 317.21f, -363.83f});
                EXPECT_TRUE(std::abs(lip_w.y - (-2512.31f)) <= 1.0f);
                EXPECT_TRUE(std::abs(lip_w.z - (-1639.06f)) <= 1.0f);

                // Roll a ball smoothly across WOBBLY2 #2's -Z seam (starting on top of surface y=-2458.6)
                dw.reset();
                hb::physics::BallState b;
                hb::physics::BallPhysics::reset(b, {1487.95f, -2458.59f + 26.5f, -1480.0f});
                b.velocity = {0.0f, 0.0f, -1.5f};
                std::vector<hb::physics::DynamicColliderInstance> cols;
                int32_t bonus = 0;
                bool crossed = false;
                for (int t = 0; t < 200; ++t) {
                    cols.clear();
                    dw.step_kinematics_pre_physics();
                    dw.collect_colliders(cols);
                    hb::physics::BallPhysics::apply_force_v2(b, {0.0f, 0.0f, -1.0f}, 0.12f);
                    hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
                    dw.step_interactions_post_physics(b, cw, bonus, nullptr);
                    if (b.position.z < -1660.0f && b.position.y > -2560.0f) {
                        crossed = true;
                        break;
                    }
                }
                EXPECT_TRUE(crossed && !b.needs_respawn && !b.death_pending);
            }

            // Seam 2: WOBBLY6 (+X, -Z) V-corner at (-10.0, -10.0) deg matches CP (B) lip (2195.82, -4005.23, -2502.55)
            if (w6 != nullptr) {
                const hb::math::Quat q_v =
                    (hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, w6->wobbly_min_tilt_z) *
                     hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, w6->wobbly_min_tilt_x))
                        .normalized();
                const hb::math::Vec3 v_w = w6->home_pos + q_v.rotate({350.0f, 256.25f, -350.0f});
                const hb::math::Vec3 target_lip{2195.82f, -4005.23f, -2502.55f};
                EXPECT_TRUE((v_w - target_lip).length() <= 1.0f);
                const hb::math::Vec3 deck_n = q_v.rotate({0.0f, 1.0f, 0.0f}).normalized();
                const hb::math::Vec3 cpb_n{0.171f, 0.970f, -0.174f};
                EXPECT_TRUE(deck_n.dot(cpb_n) > 0.999f);

                // Roll a ball smoothly from WOBBLY6 into CP (B) across the V-corner seam
                dw.reset();
                hb::physics::BallState b;
                hb::physics::BallPhysics::reset(b, {2050.0f, -3840.0f, -2340.0f});
                const hb::math::Vec3 diag_dir = hb::math::Vec3{1.0f, 0.0f, -1.0f}.normalized();
                b.velocity = diag_dir * 1.8f;
                std::vector<hb::physics::DynamicColliderInstance> cols;
                int32_t bonus = 0;
                bool crossed_v = false;
                for (int t = 0; t < 240; ++t) {
                    cols.clear();
                    dw.step_kinematics_pre_physics();
                    dw.collect_colliders(cols);
                    hb::physics::BallPhysics::apply_force_v2(b, diag_dir, 0.12f);
                    hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
                    dw.step_interactions_post_physics(b, cw, bonus, nullptr);
                    if (b.position.x > 2220.0f && b.position.z < -2510.0f && b.position.y > -4050.0f) {
                        crossed_v = true;
                        break;
                    }
                }
                EXPECT_TRUE(crossed_v && !b.needs_respawn && !b.death_pending);
            }

            // Item 3: WOBBLY7 locked strictly to X-axis (kiri-bawah <-> kanan-atas), Z locked to 0
            if (w7 != nullptr) {
                EXPECT_TRUE(w7->wobbly_min_tilt_z == 0.0f && w7->wobbly_max_tilt_z == 0.0f);
                EXPECT_TRUE(w7->wobbly_min_tilt_x < -0.12f && w7->wobbly_max_tilt_x > 0.12f);

                // Both CP (B) and CP (C) seam points stay within <= 3.5 units vertically of -4030.47 even at full +/-7 deg
                for (float ax : {w7->wobbly_min_tilt_x, 0.0f, w7->wobbly_max_tilt_x}) {
                    const hb::math::Quat q = hb::math::Quat::from_axis_angle({1.0f, 0.0f, 0.0f}, ax);
                    const hb::math::Vec3 p_b = w7->home_pos + q.rotate({0.22f, 250.0f, 0.0f});
                    const hb::math::Vec3 p_c = w7->home_pos + q.rotate({480.61f, 250.0f, 0.0f});
                    EXPECT_TRUE(std::abs(p_b.y - (-4030.47f)) <= 3.5f);
                    EXPECT_TRUE(std::abs(p_c.y - (-4030.47f)) <= 3.5f);
                }

                // Drive onto -Z lobe and +Z lobe (both offset in +X): X tilts both ways, Z stays exactly 0
                float min_ax = 0.0f, max_ax = 0.0f;
                for (float dz : {-160.0f, 150.0f}) {
                    dw.reset();
                    hb::physics::BallState b;
                    hb::physics::BallPhysics::reset(
                        b, {w7->home_pos.x + 240.0f, -3990.0f + 26.5f, w7->home_pos.z + dz});
                    std::vector<hb::physics::DynamicColliderInstance> cols;
                    int32_t bonus = 0;
                    for (int t = 0; t < 160; ++t) {
                        cols.clear();
                        dw.step_kinematics_pre_physics();
                        dw.collect_colliders(cols);
                        hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
                        dw.step_interactions_post_physics(b, cw, bonus, nullptr);
                        for (const auto& e : dw.entities()) {
                            if (e.primary_asset.find("Wobbly7") != std::string::npos) {
                                EXPECT_TRUE(e.anim_angle_secondary == 0.0f);
                                min_ax = std::min(min_ax, e.anim_angle);
                                max_ax = std::max(max_ax, e.anim_angle);
                            }
                        }
                    }
                }
                EXPECT_TRUE(min_ax < -0.02f && max_ax > 0.02f);
                dw.reset_ball_interactions();
                for (const auto& e : dw.entities()) {
                    if (e.primary_asset.find("Wobbly7") != std::string::npos) {
                        EXPECT_TRUE(e.anim_angle == 0.0f && e.anim_angle_secondary == 0.0f);
                    }
                }
            }
        }
    }
#endif
}

void test_race14_cpa_breakbridge_and_bonk() {
    auto add_box_tri = [](hb::core::MeshWorld& mw,
                          const hb::math::Vec3& a,
                          const hb::math::Vec3& b,
                          const hb::math::Vec3& c) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        auto make_v = [](const hb::math::Vec3& p) {
            hb::core::MeshVertex v{};
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            v.ny = 1.0f;
            return v;
        };
        mw.vertices.push_back(make_v(a));
        mw.vertices.push_back(make_v(b));
        mw.vertices.push_back(make_v(c));
        mw.geoms.back().indices.push_back(base);
        mw.geoms.back().indices.push_back(base + 1);
        mw.geoms.back().indices.push_back(base + 2);
    };

    // 1. Synthetic CI-safe test: BBRIDGE1/BBRIDGE2 one-shot 500 ms collapse
    {
        hb::core::MeshWorld synth;
        synth.geoms.emplace_back();
        synth.geoms.back().name = "FLOOR";
        add_box_tri(synth, {-500.0f, 0.0f, -800.0f}, {-500.0f, 0.0f, 200.0f}, {900.0f, 0.0f, 200.0f});
        add_box_tri(synth, {-500.0f, 0.0f, -800.0f}, {900.0f, 0.0f, 200.0f}, {900.0f, 0.0f, -800.0f});
        synth.ref_points.push_back(make_ref("BBRIDGE1", 0.0f, 0.0f, 0.0f));
        synth.ref_points.push_back(make_ref("BBRIDGE2", 0.0f, 0.0f, 0.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(synth);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(synth, "Level10");

        // Attach synthetic prefab colliders for Level10-Bridge1/2
        hb::core::MeshWorld pref;
        pref.geoms.emplace_back();
        pref.geoms.back().name = "DECK";
        add_box_tri(pref, {-60.0f, 10.0f, -220.0f}, {-60.0f, 10.0f, -10.0f}, {60.0f, 10.0f, -10.0f});
        add_box_tri(pref, {-60.0f, 10.0f, -220.0f}, {60.0f, 10.0f, -10.0f}, {60.0f, 10.0f, -220.0f});
        auto pref_cw = std::make_shared<hb::physics::CollisionWorld>();
        pref_cw->build_from_meshworld(pref);
        dw.register_prefab_collider("Levels/Level10-Bridge1.MESHWORLD", pref_cw);
        dw.register_prefab_collider("Levels/Level10-Bridge2.MESHWORLD", pref_cw);

        EXPECT_TRUE(dw.entities().size() == 2);
        EXPECT_TRUE(dw.entities()[0].is_break_bridge && dw.entities()[1].is_break_bridge);

        // Standing on bridge must stay intact and flat (no automatic flapping!)
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 36.5f, -100.0f});
        int32_t bonus = 0;
        std::vector<hb::game::GameEvent> gev;
        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::game::DynamicRenderItem> items;
        for (int t = 0; t < 150; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, &gev);
        }
        cols.clear();
        items.clear();
        dw.collect_colliders(cols);
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[1].sub_state == 0);
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle) < 1e-5f);
        EXPECT_TRUE(cols.size() == 2 && items.size() == 2);

        // Stepping onto CP (A) triggers one-shot break once
        gev.clear();
        hb::physics::BallPhysics::reset(ball, {0.0f, 36.5f, -260.0f});
        dw.step_interactions_post_physics(ball, cw, bonus, &gev);
        bool saw_break_sfx = false;
        for (const auto& ev : gev) {
            if (ev.sfx_hint == "BreakBridge") {
                saw_break_sfx = true;
            }
        }
        EXPECT_TRUE(saw_break_sfx);
        EXPECT_TRUE(dw.entities()[0].sub_state == 1 && dw.entities()[1].sub_state == 1);

        // After 49 ticks still collapsing; at tick 50 (500 ms) fully broken & disabled
        for (int t = 0; t < 49; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(dw.entities()[0].sub_state == 1 && dw.entities()[1].sub_state == 1);
        dw.step_kinematics_pre_physics();
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(dw.entities()[0].sub_state == 2 && dw.entities()[1].sub_state == 2);
        cols.clear();
        items.clear();
        dw.collect_colliders(cols);
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(cols.empty() && items.empty());

        // Remains broken permanently over 400 more ticks (strictly one-shot)
        for (int t = 0; t < 400; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(dw.entities()[0].sub_state == 2 && dw.entities()[1].sub_state == 2);
        cols.clear();
        items.clear();
        dw.collect_colliders(cols);
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(cols.empty() && items.empty());

        // Respawn reset & full reset both restore intact solid bridge
        dw.reset_ball_interactions();
        EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[0].state_ticks == 0);
        EXPECT_TRUE((dw.entities()[0].position - dw.entities()[0].home_pos).length() < 1e-4f);
        cols.clear();
        items.clear();
        dw.collect_colliders(cols);
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(cols.size() == 2 && items.size() == 2);

        dw.reset();
        EXPECT_TRUE(dw.entities()[0].sub_state == 0 && dw.entities()[1].sub_state == 0);
    }

    // 2. Synthetic CI-safe test: Master Race Bonk ignores garbage 3dsMax pitch/roll & uses phase-gated slam
    {
        hb::core::MeshWorld synth;
        synth.geoms.emplace_back();
        synth.geoms.back().name = "FLOOR";
        add_box_tri(synth, {-500.0f, 0.0f, -800.0f}, {-500.0f, 0.0f, 200.0f}, {1200.0f, 0.0f, 200.0f});
        add_box_tri(synth, {-500.0f, 0.0f, -800.0f}, {1200.0f, 0.0f, 200.0f}, {1200.0f, 0.0f, -800.0f});
        auto bonk_rp = make_ref("Bonk", 0.0f, 78.0f, 0.0f);
        bonk_rp.rotation = {-88.929f, -95.799f, -39.187f};
        synth.ref_points.push_back(bonk_rp);
        synth.ref_points.push_back(make_ref("HAMMERSAFESMACK", 62.0f, 0.0f, -321.0f));
        synth.ref_points.push_back(make_ref("HAMMERAREA1", -240.0f, 0.0f, -570.0f));
        synth.ref_points.push_back(make_ref("HAMMERAREA2", -240.0f, 0.0f, -60.0f));
        synth.ref_points.push_back(make_ref("HAMMERAREA3", 800.0f, 0.0f, -570.0f));
        synth.ref_points.push_back(make_ref("HAMMERAREA4", 800.0f, 0.0f, -60.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(synth);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(synth, "Level10");

        EXPECT_TRUE(dw.entities().size() == 1);
        const auto& bonk = dw.entities()[0];
        EXPECT_TRUE(std::abs(bonk.base_rot_rad.x) < 1e-4f && std::abs(bonk.base_rot_rad.z) < 1e-4f);
        const auto rest_head = hb::game::DynamicWorld::bonk_head_world_pos(bonk);
        EXPECT_TRUE(rest_head.y > 0.0f);

        hb::physics::BallState ball;
        int32_t bonus = 0;
        hb::physics::BallPhysics::reset(ball, {420.0f, 26.5f, -320.0f});
        dw.step_kinematics_pre_physics();
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);

        // Complete raise phase: head rises high above rest & XZ moves toward target
        const float start_dx = std::abs(hb::game::DynamicWorld::bonk_head_world_pos(bonk).x - ball.position.x);
        for (int t = 0; t < hb::game::DynamicWorld::kBonkRaiseTicks; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        const auto peak_head = hb::game::DynamicWorld::bonk_head_world_pos(bonk);
        EXPECT_TRUE(peak_head.y > rest_head.y + 100.0f);
        EXPECT_TRUE(std::abs(peak_head.x - ball.position.x) < start_dx - 150.0f);

        // During peak hold / slam / impact hold, XZ stays strictly locked even when player moves
        const float locked_x = bonk.position.x;
        const float locked_z = bonk.position.z;
        hb::physics::BallPhysics::reset(ball, {-150.0f, 26.5f, -150.0f});
        while (bonk.sub_state != 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            if (bonk.sub_state != 0) {
                EXPECT_TRUE(std::abs(bonk.position.x - locked_x) < 1e-4f);
                EXPECT_TRUE(std::abs(bonk.position.z - locked_z) < 1e-4f);
            }
        }

        // Direct head contact triggers instant shatter
        hb::physics::BallPhysics::reset(ball, hb::game::DynamicWorld::bonk_head_world_pos(bonk));
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(ball.needs_respawn && ball.death_pending);

        dw.reset_ball_interactions();
        EXPECT_TRUE((bonk.position - bonk.home_pos).length() < 1e-4f);
        EXPECT_TRUE(bonk.sub_state == 0 && bonk.state_ticks == 0);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 3. Real Level10.MESHWORLD (MASTER RACE) verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        if (!fs::exists(levels_dir / "Level10.MESHWORLD")) {
            return;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level10.MESHWORLD").string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level10");
        dw.load_prefab_colliders(levels_dir.string());

        const hb::game::DynamicEntity* b1 = nullptr;
        const hb::game::DynamicEntity* b2 = nullptr;
        const hb::game::DynamicEntity* bonk = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.name == "BBRIDGE1") b1 = &e;
            else if (e.name == "BBRIDGE2") b2 = &e;
            else if (e.kind == hb::game::DynamicEntityKind::Bonk) bonk = &e;
        }
        EXPECT_TRUE(b1 != nullptr && b2 != nullptr && bonk != nullptr);
        EXPECT_TRUE(b1->is_break_bridge && b2->is_break_bridge);
        EXPECT_TRUE(bonk->bonk_requires_trigger && !bonk->bonk_revealed);
        EXPECT_TRUE(bonk->bonk_trigger_on_call_hammer);
        EXPECT_TRUE(std::abs(bonk->base_rot_rad.x) < 1e-4f && std::abs(bonk->base_rot_rad.z) < 1e-4f);

        const auto rest_head = hb::game::DynamicWorld::bonk_head_world_pos(*bonk);
        EXPECT_TRUE(rest_head.y > -5377.9f);  // above CP(A) floor, NOT inverted below floor

        // Ball standing on BBRIDGE1/2 does NOT trigger break
        hb::physics::BallState ball;
        int32_t bonus = 0;
        hb::physics::BallPhysics::reset(ball, {2872.0f, -5351.0f, -2720.0f});
        for (int t = 0; t < 100; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(b1->sub_state == 0 && b2->sub_state == 0 && !bonk->bonk_revealed);

        // Stepping onto CP (A) triggers both one-shot 500 ms bridge break AND Bonk ambush reveal
        hb::physics::BallPhysics::reset(ball, {2872.0f, -5351.0f, -2880.0f});
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(b1->sub_state == 1 && b2->sub_state == 1 && bonk->bonk_revealed);

        // 50 ticks -> bridge fully broken & hidden/non-solid
        for (int t = 0; t < 50; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(b1->sub_state == 2 && b2->sub_state == 2);
        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_colliders(cols);
        dw.collect_render_items(1.0f, items);
        bool saw_bbridge_item = false;
        for (const auto& it : items) {
            if (it.asset_path.find("Level10-Bridge") != std::string::npos) {
                saw_bbridge_item = true;
            }
        }
        EXPECT_TRUE(!saw_bbridge_item);

        // Bridge stays broken for 300 more ticks; Bonk moves XZ in Raise & locks in Peak/Slam/Impact
        hb::physics::BallPhysics::reset(ball, {3300.0f, -5351.0f, -3070.0f});
        for (int t = 0; t < 300; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(b1->sub_state == 2 && b2->sub_state == 2);

        // Verify Bonk raise peak height, phase-gated tracking & instant shatter
        while (bonk->sub_state != 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        // Move player to opposite side of CP(A) arena right at start of Raise so tracking distance shrinks clearly
        hb::physics::BallPhysics::reset(ball, {2750.0f, -5351.0f, -3070.0f});
        const float d0 = std::abs(hb::game::DynamicWorld::bonk_head_world_pos(*bonk).x - ball.position.x);
        for (int t = 0; t < hb::game::DynamicWorld::kBonkRaiseTicks; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        const auto peak_head = hb::game::DynamicWorld::bonk_head_world_pos(*bonk);
        EXPECT_TRUE(peak_head.y > -5200.0f);
        EXPECT_TRUE(std::abs(peak_head.x - ball.position.x) < d0 - 100.0f);

        const float lx = bonk->position.x;
        const float lz = bonk->position.z;
        hb::physics::BallPhysics::reset(ball, {2700.0f, -5351.0f, -2950.0f});
        while (bonk->sub_state != 0) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            if (bonk->sub_state != 0) {
                EXPECT_TRUE(std::abs(bonk->position.x - lx) < 1e-4f);
                EXPECT_TRUE(std::abs(bonk->position.z - lz) < 1e-4f);
            }
        }

        hb::physics::BallPhysics::reset(ball, hb::game::DynamicWorld::bonk_head_world_pos(*bonk));
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(ball.needs_respawn && ball.death_pending);

        dw.reset_ball_interactions();
        EXPECT_TRUE(b1->sub_state == 0 && b2->sub_state == 0);
        EXPECT_TRUE(!bonk->bonk_revealed && (bonk->position - bonk->home_pos).length() < 1e-4f);
    }
#endif
}

void test_race1_no_stray_pink_chomper_and_goal_passable() {
    // 1. CI-safe synthetic check mirroring tampered Level1.MESHWORLD refpoint
    {
        hb::core::MeshWorld synth;
        synth.ref_points.push_back(make_ref("START1-1", 1326.7f, -230.4f, -561.7f));
        synth.ref_points.push_back(make_ref("SAFESPOT", 253.2f, -40.4f, -485.2f));
        synth.ref_points.push_back(make_ref("FLAG02", 1503.7f, -197.9f, -1045.3f));
        synth.ref_points.push_back(make_ref("cEnt_001 <ENTITY>Chomper</ENTITY>", 750.0f, -135.375f, -522.5f));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(synth, "Level1");
        EXPECT_TRUE(dw.size() == 0);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Chomper) == 0);

        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.empty());

        hb::physics::CollisionWorld empty_cw;
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {750.0f, -109.0f, -522.5f});
        ball.velocity = {2.5f, 0.0f, 0.0f};
        const hb::math::Vec3 initial_vel = ball.velocity;
        int32_t bonus_ticks = 0;
        std::vector<hb::game::GameEvent> events;
        dw.step_fixed(ball, empty_cw, bonus_ticks, &events);
        EXPECT_TRUE(events.empty());
        EXPECT_TRUE(ball.impact_count == 0);
        EXPECT_TRUE(ball.dizzy_total_count == 0);
        EXPECT_TRUE((ball.velocity - initial_vel).length() < 1e-4f);

        // Ensure legitimate CHOMPER on Level4 (Tower Race) is NOT filtered out.
        hb::core::MeshWorld tower_synth;
        tower_synth.ref_points.push_back(make_ref("CHOMPER", 5080.91f, -2659.58f, -3410.77f));
        hb::game::DynamicWorld tower_dw;
        tower_dw.build_from_meshworld(tower_synth, "Level4");
        EXPECT_TRUE(tower_dw.count_kind(hb::game::DynamicEntityKind::Chomper) == 1);
    }

#ifdef HAMSTERBALL_ASSETS_DIR
    // 2. Real Level1.MESHWORLD & Level4.MESHWORLD verification when local assets exist
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path level1_path = levels_dir / "Level1.MESHWORLD";
        if (!fs::exists(level1_path)) {
            return;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(level1_path.string());
        EXPECT_TRUE(wres.ok);

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level1");
        EXPECT_TRUE(dw.size() == 0);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Chomper) == 0);

        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.empty());

        // Verify trigger geoms are hidden while visible track/goal/decal geoms remain visible.
        bool saw_limit = false;
        bool saw_nodizzy = false;
        bool saw_flooring = false;
        bool saw_goal = false;
        bool saw_start_decal = false;
        bool saw_goal_decal = false;
        for (const auto& g : wres.world.geoms) {
            if (g.name == "E:LIMIT") {
                saw_limit = true;
                EXPECT_TRUE(g.flags.is_hidden());
            } else if (g.name.rfind("E:NODIZZY", 0) == 0) {
                saw_nodizzy = true;
                EXPECT_TRUE(g.flags.is_hidden());
            } else if (g.name == "Flooring") {
                saw_flooring = true;
                EXPECT_TRUE(!g.flags.is_hidden());
            } else if (g.name == "N:GOAL") {
                saw_goal = true;
                EXPECT_TRUE(!g.flags.is_hidden());
            } else if (g.name == "T:StartSpot(NOCOLLIDE)") {
                saw_start_decal = true;
                EXPECT_TRUE(!g.flags.is_hidden());
            } else if (g.name == "T:GoalImage(NOCOLLIDE)") {
                saw_goal_decal = true;
                EXPECT_TRUE(!g.flags.is_hidden());
            }
        }
        EXPECT_TRUE(saw_limit && saw_nodizzy && saw_flooring && saw_goal && saw_start_decal && saw_goal_decal);

        // Passing through the old stray Chomper coordinate causes no hazard or dizzy event.
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {750.0f, -109.0f, -522.5f});
        int32_t bonus_ticks = 0;
        std::vector<hb::game::GameEvent> events;
        dw.step_fixed(ball, cw, bonus_ticks, &events);
        EXPECT_TRUE(events.empty());
        EXPECT_TRUE(ball.impact_count == 0);
        EXPECT_TRUE(ball.dizzy_total_count == 0);

        // Verify N:GOAL remains passable and triggers GoalReached.
        hb::math::Vec3 goal_center{2310.0f, -975.0f, -1480.0f};
        size_t goal_tri_count = 0;
        hb::math::Vec3 goal_sum{};
        for (const auto& tri : cw.trigger_triangles()) {
            if (tri.trigger == hb::physics::TriggerKind::Goal) {
                goal_sum += (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
                ++goal_tri_count;
            }
        }
        EXPECT_TRUE(goal_tri_count > 0);
        if (goal_tri_count > 0) {
            goal_center = goal_sum * (1.0f / static_cast<float>(goal_tri_count));
        }

        const auto cat = hb::game::RaceCatalog::built_in_defaults();
        const auto* race1 = cat.at(0);
        EXPECT_TRUE(race1 != nullptr);
        hb::game::RaceController rc;
        rc.start_race(*race1, goal_center + hb::math::Vec3{0.0f, 10.0f, 0.0f}, ball, true);
        for (int t = 0; t < 20 && rc.phase() != hb::game::RacePhase::GoalReached; ++t) {
            rc.step_fixed(ball, cw, {0.0f, 0.0f, 0.0f}, 0.0f, nullptr, &dw);
        }
        EXPECT_TRUE(rc.phase() == hb::game::RacePhase::GoalReached);

        // Verify Race 5 (Level4.MESHWORLD) retains its legitimate CHOMPER.
        const fs::path level4_path = levels_dir / "Level4.MESHWORLD";
        if (fs::exists(level4_path)) {
            const auto r4 = hb::core::MeshWorldLoader::load_from_file(level4_path.string());
            EXPECT_TRUE(r4.ok);
            hb::game::DynamicWorld dw4;
            dw4.build_from_meshworld(r4.world, "Level4");
            EXPECT_TRUE(dw4.count_kind(hb::game::DynamicEntityKind::Chomper) == 1);
        }
    }
#endif
}

void test_race8_cpb_respawn_outside_hammer_zone() {
    auto add_quad_geom = [](hb::core::MeshWorld& mw,
                            const std::string& name,
                            const hb::math::Vec3& a,
                            const hb::math::Vec3& b,
                            const hb::math::Vec3& c,
                            const hb::math::Vec3& d,
                            bool no_render) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        auto push_v = [&](const hb::math::Vec3& p) {
            hb::core::MeshVertex v;
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            v.ny = 1.0f;
            mw.vertices.push_back(v);
        };
        push_v(a);
        push_v(b);
        push_v(c);
        push_v(d);
        hb::core::MeshGeom g;
        g.name = name;
        g.flags.no_render = no_render;
        g.indices = {base, base + 2, base + 1, base, base + 3, base + 2};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    // 1. CI-safe synthetic check mirroring Race 8 CP (B) tunnel mouth + open hammer floor
    {
        hb::core::MeshWorld mw;
        // Elevated flat tunnel floor (z: 0..200, y: -580.7) + slightly sloped lip (z: -60..0)
        add_quad_geom(mw, "TunnelFloor",
                      {-200.0f, -580.7f, 0.0f}, {200.0f, -580.7f, 0.0f},
                      {200.0f, -580.7f, 200.0f}, {-200.0f, -580.7f, 200.0f}, false);
        add_quad_geom(mw, "TunnelLip",
                      {-200.0f, -581.6f, -60.0f}, {200.0f, -581.6f, -60.0f},
                      {200.0f, -580.7f, 0.0f}, {-200.0f, -580.7f, 0.0f}, false);
        // Open lower hammer floor (z: -700..-60, y: -621.8)
        add_quad_geom(mw, "HammerFloor",
                      {-400.0f, -621.8f, -700.0f}, {400.0f, -621.8f, -700.0f},
                      {400.0f, -621.8f, -60.0f}, {-400.0f, -621.8f, -60.0f}, false);
        // E:HAMMERCHASE trigger covering the open lower floor near the tunnel mouth
        add_quad_geom(mw, "E:HAMMERCHASE",
                      {-250.0f, -621.8f, -320.0f}, {250.0f, -621.8f, -320.0f},
                      {250.0f, -621.8f, -200.0f}, {-250.0f, -621.8f, -200.0f}, true);

        mw.ref_points.push_back(make_ref("HAMMERAREA1", -200.0f, -621.8f, -280.0f));
        mw.ref_points.push_back(make_ref("HAMMERAREA2",  200.0f, -621.8f, -280.0f));
        mw.ref_points.push_back(make_ref("HAMMERAREA3", -200.0f, -621.8f, -680.0f));
        mw.ref_points.push_back(make_ref("HAMMERAREA4",  200.0f, -621.8f, -680.0f));
        mw.ref_points.push_back(make_ref("Bonk", 0.0f, -547.9f, -200.0f));
        // Safe tunnel-mouth spot slightly on sloped lip + 2 unsafe open-floor spots inside hammer zone
        mw.ref_points.push_back(make_ref("SAFESPOT(B)", 0.0f, -580.9f, -13.0f));
        mw.ref_points.push_back(make_ref("SAFESPOT(B)", 0.0f, -621.8f, -250.0f));
        mw.ref_points.push_back(make_ref("SAFESPOT(B)", 50.0f, -621.8f, -340.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level5");

        EXPECT_TRUE(cw.safespots().size() == 1);
        EXPECT_TRUE(cw.safespots()[0].position.y > -582.0f && cw.safespots()[0].position.z >= 0.0f);

        const auto sp = cw.find_closest_safespot({0.0f, -595.8f, -340.0f}, 26.0f, "(B", 0);
        EXPECT_TRUE(sp.has_value());
        if (sp.has_value()) {
            EXPECT_TRUE(sp->y > -560.0f && sp->z >= 0.0f);
            EXPECT_TRUE(cw.query_triggers(*sp, 26.0f).empty());
        }

        // Verify hammer head target stays clamped to HAMMERAREA (bv >= 20 -> z <= -300)
        const hb::game::DynamicEntity* bonk = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Bonk) bonk = &e;
        }
        EXPECT_TRUE(bonk != nullptr && bonk->bonk_requires_trigger && !bonk->bonk_revealed);

        const auto cat = hb::game::RaceCatalog::built_in_defaults();
        const auto* race8 = cat.at(7);
        EXPECT_TRUE(race8 != nullptr);
        hb::physics::BallState ball;
        hb::game::RaceController rc;
        rc.start_race(*race8, *sp, ball, true);
        ball.safespot_filter = "(B";
        ball.last_valid_safespot_filter = "(B";

        // Reveal hammer on open floor and get SMASHED!
        hb::physics::BallPhysics::reset(ball, {0.0f, -595.8f, -260.0f});
        ball.safespot_filter = "(B";
        int32_t bonus = 0;
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(bonk->bonk_revealed);
        for (int t = 0; t < hb::game::DynamicWorld::kBonkRaiseTicks; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(hb::game::DynamicWorld::bonk_head_world_pos(*bonk).z <= -300.0f + 1.0f);

        hb::physics::BallPhysics::reset(ball, hb::game::DynamicWorld::bonk_head_world_pos(*bonk));
        ball.safespot_filter = "(B";
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(ball.needs_respawn && ball.death_pending && ball.shatter_hold_ticks == 100);

        // Wait through 1.0s shatter hold + respawn
        std::vector<hb::game::GameEvent> evs;
        for (int t = 0; t < 105 && ball.needs_respawn; ++t) {
            evs.clear();
            rc.step_fixed(ball, cw, {0.0f, 0.0f, 0.0f}, 0.0f, &evs, &dw);
        }
        EXPECT_TRUE(!ball.needs_respawn && !ball.death_pending);
        EXPECT_TRUE(ball.position.y > -560.0f && ball.position.z >= 0.0f);
        EXPECT_TRUE(!bonk->bonk_revealed);

        // Idle 300 ticks (3.0s): zero additional deaths/SMASHED events
        int extra_deaths = 0;
        for (int t = 0; t < 300; ++t) {
            evs.clear();
            rc.step_fixed(ball, cw, {0.0f, 0.0f, 0.0f}, 0.0f, &evs, &dw);
            for (const auto& ev : evs) {
                if (ev.kind == hb::game::GameEvent::Kind::Shatter ||
                    ev.kind == hb::game::GameEvent::Kind::Respawn) {
                    ++extra_deaths;
                }
            }
        }
        EXPECT_TRUE(extra_deaths == 0 && !ball.needs_respawn && !ball.death_pending && !bonk->bonk_revealed);
    }

#ifdef HAMSTERBALL_ASSETS_DIR
    // 2. Real Level5.MESHWORLD (EXPERT RACE) CP (B) verification
    {
        namespace fs = std::filesystem;
        const fs::path level5_path = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels" / "Level5.MESHWORLD";
        if (!fs::exists(level5_path)) {
            return;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(level5_path.string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level5");

        const auto ha1 = cw.find_ref_point("HAMMERAREA1");
        const auto ha2 = cw.find_ref_point("HAMMERAREA2");
        const auto ha3 = cw.find_ref_point("HAMMERAREA3");
        EXPECT_TRUE(ha1.has_value() && ha2.has_value() && ha3.has_value());
        const hb::math::Vec3 v_hat =
            hb::math::Vec3{ha3->x - ha1->x, 0.0f, ha3->z - ha1->z}.normalized();

        // Only the 2 safe tunnel-mouth SAFESPOT(B)s remain (0 on open lower floor y ~ -621.8)
        size_t cpb_count = 0;
        for (const auto& sp : cw.safespots()) {
            if (sp.name.find("(B") != std::string::npos) {
                ++cpb_count;
                EXPECT_TRUE(sp.position.y > -585.0f);
                const float bv = hb::math::Vec3{sp.position.x - ha1->x, 0.0f, sp.position.z - ha1->z}.dot(v_hat);
                EXPECT_TRUE(bv < -200.0f);
                for (const auto& ov : cw.query_triggers(sp.position + hb::math::Vec3{0.0f, 26.5f, 0.0f}, 26.0f)) {
                    EXPECT_TRUE(ov.kind != hb::physics::TriggerKind::HammerChase);
                }
            }
        }
        EXPECT_TRUE(cpb_count == 2);

        // Respawn queries from open floor always resolve to safe tunnel mouths
        const hb::math::Vec3 open_queries[] = {
            {688.3f, -595.8f, -595.1f},
            {846.7f, -595.8f, -871.0f},
            {1050.0f, -595.8f, -1080.0f},
        };
        for (const auto& q : open_queries) {
            const auto sp = cw.find_closest_safespot(q, 26.0f, "(B", 0);
            EXPECT_TRUE(sp.has_value());
            if (sp.has_value()) {
                EXPECT_TRUE(sp->y > -560.0f);
                const float bv = hb::math::Vec3{sp->x - ha1->x, 0.0f, sp->z - ha1->z}.dot(v_hat);
                EXPECT_TRUE(bv < -200.0f);
                for (const auto& ov : cw.query_triggers(*sp, 26.0f)) {
                    EXPECT_TRUE(ov.kind != hb::physics::TriggerKind::HammerChase);
                }
            }
        }

        // Full RaceController flow: Tunnel 1 -> E:HAMMERCHASE -> SMASHED! -> 1.0s hold -> Respawn -> 300t idle
        const hb::game::DynamicEntity* bonk = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Bonk) bonk = &e;
        }
        EXPECT_TRUE(bonk != nullptr);

        const auto cat = hb::game::RaceCatalog::built_in_defaults();
        const auto* race8 = cat.at(7);
        EXPECT_TRUE(race8 != nullptr);
        hb::physics::BallState ball;
        hb::game::RaceController rc;
        rc.start_race(*race8, {607.4f, -554.2f, -305.4f}, ball, true);

        // Step 1 tick on E:SAFESWITCH(B)
        rc.step_fixed(ball, cw, {0.0f, 0.0f, 0.0f}, 0.0f, nullptr, &dw);
        EXPECT_TRUE(ball.safespot_filter == "(B");

        // Enter E:HAMMERCHASE on open floor -> reveal hammer
        hb::physics::BallPhysics::reset(ball, {625.0f, -595.8f, -655.0f});
        ball.safespot_filter = "(B";
        ball.last_valid_safespot_filter = "(B";
        int32_t bonus = 0;
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(bonk->bonk_revealed);

        // Get SMASHED! by hammer head
        hb::physics::BallPhysics::reset(ball, hb::game::DynamicWorld::bonk_head_world_pos(*bonk));
        ball.safespot_filter = "(B";
        ball.last_valid_safespot_filter = "(B";
        ball.last_grounded_pos = {688.3f, -595.8f, -595.1f};
        ball.has_lgp = true;
        dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        EXPECT_TRUE(ball.needs_respawn && ball.death_pending && ball.shatter_hold_ticks == 100);

        // Step through 1.0s shatter hold until respawn
        std::vector<hb::game::GameEvent> evs;
        for (int t = 0; t < 105 && ball.needs_respawn; ++t) {
            evs.clear();
            rc.step_fixed(ball, cw, {0.0f, 0.0f, 0.0f}, 0.0f, &evs, &dw);
        }
        EXPECT_TRUE(!ball.needs_respawn && !ball.death_pending);
        EXPECT_TRUE(ball.position.y > -560.0f);
        EXPECT_TRUE(!bonk->bonk_revealed);
        const float resp_bv =
            hb::math::Vec3{ball.position.x - ha1->x, 0.0f, ball.position.z - ha1->z}.dot(v_hat);
        EXPECT_TRUE(resp_bv < -200.0f);

        // 300 idle ticks (3.0s): zero additional deaths/SMASHED events and ball stays safe
        int extra_deaths = 0;
        for (int t = 0; t < 300; ++t) {
            evs.clear();
            rc.step_fixed(ball, cw, {0.0f, 0.0f, 0.0f}, 0.0f, &evs, &dw);
            for (const auto& ev : evs) {
                if (ev.kind == hb::game::GameEvent::Kind::Shatter ||
                    ev.kind == hb::game::GameEvent::Kind::Respawn) {
                    ++extra_deaths;
                }
            }
        }
        EXPECT_TRUE(extra_deaths == 0 && !ball.needs_respawn && !ball.death_pending &&
                    !bonk->bonk_revealed && ball.position.y > -560.0f);
    }
#endif
}

void test_race9_piston_lifter_and_pipe_exit_grow() {
    auto add_quad_geom = [](hb::core::MeshWorld& mw,
                            const std::string& name,
                            const hb::math::Vec3& a,
                            const hb::math::Vec3& b,
                            const hb::math::Vec3& c,
                            const hb::math::Vec3& d,
                            bool no_render) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        for (const auto& p : {a, b, c, d}) {
            hb::core::MeshVertex v;
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            v.ny = 1.0f;
            mw.vertices.push_back(v);
        }
        hb::core::MeshGeom g;
        g.name = name;
        g.flags.no_render = no_render;
        g.indices = {base, base + 2, base + 1, base, base + 3, base + 2};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    // 1. CI-safe synthetic player-triggered piston platform (Level6)
    {
        auto deck_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        hb::physics::CollisionTriangle t0, t1;
        t0.v0 = {-36.0f, 6.25f, -36.0f}; t0.v1 = {36.0f, 6.25f, 36.0f}; t0.v2 = {36.0f, 6.25f, -36.0f};
        t1.v0 = {-36.0f, 6.25f, -36.0f}; t1.v1 = {-36.0f, 6.25f, 36.0f}; t1.v2 = {36.0f, 6.25f, 36.0f};
        tris.push_back(t0);
        tris.push_back(t1);
        deck_cw->build_from_triangles(std::move(tris));

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("LIFTER", 0.0f, -100.0f, 0.0f));
        hb::physics::CollisionWorld empty_cw;
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level6");
        dw.register_prefab_collider("Levels/Level6-Lifter.MESHWORLD", deck_cw);

        const auto& lifter = dw.entities()[0];
        EXPECT_TRUE(lifter.lifter_player_triggered && lifter.sub_state == 0);
        EXPECT_TRUE(std::abs(lifter.position.y - (-100.0f)) < 1e-3f);

        // Stays stationary at top for 200 idle ticks when empty
        for (int t = 0; t < 200; ++t) {
            dw.step_idle();
            EXPECT_TRUE(lifter.sub_state == 0 && std::abs(lifter.position.y - (-100.0f)) < 1e-3f);
        }

        // Player lands on top -> DESCENDING -> HOLD_BOTTOM (300 ticks / 3.0s) -> ASCENDING -> IDLE_TOP
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, -100.0f + 6.25f + 13.5f, 0.0f});
        hb::physics::BallPhysics::shrink(ball);
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        bool saw_descend = false;
        int hold_ticks = 0;
        bool saw_ascend = false;
        bool returned_top = false;
        const float bottom_y = -100.0f - hb::game::DynamicWorld::kLevel6LifterTravel;

        for (int t = 0; t < 600; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, empty_cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, empty_cw, bonus, nullptr);
            if (lifter.sub_state == 1) saw_descend = true;
            if (lifter.sub_state == 2) {
                ++hold_ticks;
                EXPECT_TRUE(std::abs(lifter.position.y - bottom_y) < 0.1f);
            }
            if (lifter.sub_state == 3) saw_ascend = true;
            if (saw_ascend && lifter.sub_state == 0) {
                returned_top = true;
                break;
            }
        }
        EXPECT_TRUE(saw_descend && saw_ascend && returned_top);
        EXPECT_TRUE(hold_ticks == hb::game::DynamicWorld::kLevel6LifterBottomHoldTicks);
        EXPECT_TRUE(std::abs(lifter.position.y - (-100.0f)) < 0.1f);
        EXPECT_TRUE(!ball.death_pending && !ball.needs_respawn);

        // Reset mid-descent immediately snaps back to IDLE_TOP (wait out 20-tick top roll-off window first)
        for (int t = 0; t < 20; ++t) {
            dw.step_kinematics_pre_physics();
        }
        hb::physics::BallPhysics::reset(ball, {0.0f, -100.0f + 6.25f + 13.5f, 0.0f});
        hb::physics::BallPhysics::shrink(ball);
        ball.on_ground = true;
        dw.step_interactions_post_physics(ball, empty_cw, bonus, nullptr);
        EXPECT_TRUE(lifter.sub_state == 1);
        dw.step_kinematics_pre_physics();
        dw.reset_ball_interactions();
        EXPECT_TRUE(lifter.sub_state == 0 && lifter.state_ticks == 0 &&
                    std::abs(lifter.position.y - (-100.0f)) < 1e-3f);
    }

    // 2. CI-safe synthetic orange pipe: E:GROWSOUND & E:PIPERANDOM keep shrunk, exit mouth grows safely
    {
        hb::core::MeshWorld mw;
        add_quad_geom(mw, "LowerFloor",
                      {-300.0f, -100.0f, -300.0f}, {300.0f, -100.0f, -300.0f},
                      {300.0f, -100.0f, 300.0f}, {-300.0f, -100.0f, 300.0f}, false);
        add_quad_geom(mw, "E:GROWSOUND",
                      {-40.0f, 100.0f, -40.0f}, {40.0f, 100.0f, -40.0f},
                      {40.0f, 100.0f, 40.0f}, {-40.0f, 100.0f, 40.0f}, true);
        add_quad_geom(mw, "E:PIPERANDOM",
                      {-40.0f, 40.0f, -40.0f}, {40.0f, 40.0f, -40.0f},
                      {40.0f, 40.0f, 40.0f}, {-40.0f, 40.0f, 40.0f}, true);
        add_quad_geom(mw, "E:SAFESWITCH(B)",
                      {-100.0f, -100.0f, -40.0f}, {-100.0f, -50.0f, -40.0f},
                      {-100.0f, -50.0f, 40.0f}, {-100.0f, -100.0f, 40.0f}, true);
        add_quad_geom(mw, "E:SAFESWITCH(C)",
                      {100.0f, -100.0f, -40.0f}, {100.0f, -50.0f, -40.0f},
                      {100.0f, -50.0f, 40.0f}, {100.0f, -100.0f, 40.0f}, true);
        mw.ref_points.push_back(make_ref("PIPERANDOM1", -60.0f, -75.0f, 0.0f));
        mw.ref_points.push_back(make_ref("PIPERANDOM2",  60.0f, -75.0f, 0.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);

        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {0.0f, 100.0f, 0.0f});
        hb::physics::BallPhysics::shrink(b);
        b.safespot_filter = "(A";
        hb::physics::BallPhysics::step_fixed(b, cw, nullptr);
        EXPECT_TRUE(b.is_shrunk && std::abs(b.radius - 13.0f) < 1e-4f);

        // E:PIPERANDOM keeps ball shrunk while inside pipe
        hb::physics::BallPhysics::reset(b, {0.0f, 40.0f, 0.0f});
        hb::physics::BallPhysics::shrink(b);
        hb::physics::BallPhysics::step_fixed(b, cw, nullptr);
        EXPECT_TRUE(b.is_shrunk && std::abs(b.radius - 13.0f) < 1e-4f);

        // Past exit mouth (-128, -87, 0): triggers synthesized E:GROW(PIPE_EXIT) and lifts safely to floor+26
        hb::physics::BallPhysics::reset(b, {-128.0f, -87.0f, 0.0f});
        hb::physics::BallPhysics::shrink(b);
        b.on_ground = true;
        hb::physics::BallPhysics::step_fixed(b, cw, nullptr);
        EXPECT_TRUE(!b.is_shrunk && std::abs(b.radius - 26.0f) < 1e-4f);
        EXPECT_TRUE(b.position.y >= -74.0f && !b.death_pending && !b.needs_respawn);
    }

#ifdef HAMSTERBALL_ASSETS_DIR
    // 3. Real Level6.MESHWORLD (ODD RACE) verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path level6_path = levels_dir / "Level6.MESHWORLD";
        if (!fs::exists(level6_path)) {
            return;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(level6_path.string());
        EXPECT_TRUE(wres.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level6");
        dw.load_prefab_colliders(levels_dir.string());

        const hb::game::DynamicEntity* lifter = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Lifter) {
                lifter = &e;
                break;
            }
        }
        EXPECT_TRUE(lifter != nullptr && lifter->lifter_player_triggered && lifter->sub_state == 0);
        const float top_y = lifter->home_pos.y;
        const float bot_y = top_y - hb::game::DynamicWorld::kLevel6LifterTravel;
        EXPECT_TRUE(std::abs(top_y - (-1322.93f)) < 0.2f);

        // Stays still at top while empty
        for (int t = 0; t < 200; ++t) {
            dw.step_idle();
            EXPECT_TRUE(lifter->sub_state == 0 && std::abs(lifter->position.y - top_y) < 1e-3f);
        }

        // Shrunk ball lands on piston platform -> descends, holds 300 ticks, ascends back to top
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {lifter->home_pos.x, top_y + 6.25f + 13.5f, lifter->home_pos.z});
        hb::physics::BallPhysics::shrink(b);
        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        int hold_ticks = 0;
        bool saw_ascend = false;
        bool returned_top = false;
        for (int t = 0; t < 600; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            if (lifter->sub_state == 2) {
                ++hold_ticks;
                EXPECT_TRUE(std::abs(lifter->position.y - bot_y) < 0.1f);
            }
            if (lifter->sub_state == 3) saw_ascend = true;
            if (saw_ascend && lifter->sub_state == 0) {
                returned_top = true;
                break;
            }
        }
        EXPECT_TRUE(hold_ticks == 300 && returned_top && std::abs(lifter->position.y - top_y) < 0.1f);
        EXPECT_TRUE(!b.death_pending && !b.needs_respawn);

        // Orange pipe entrance (E:GROWSOUND & E:PIPERANDOM) keeps ball shrunk & preserves CP (A)
        hb::physics::BallPhysics::reset(b, {-280.0f, -1550.0f, -2600.0f});
        hb::physics::BallPhysics::shrink(b);
        b.safespot_filter = "(A";
        b.last_valid_safespot_filter = "(A";
        hb::physics::BallPhysics::step_fixed(b, cw, nullptr);
        EXPECT_TRUE(b.is_shrunk && b.safespot_filter == "(A");

        // Both orange pipe exits (PIPERANDOM1 left & PIPERANDOM2 right) grow ball cleanly after exiting
        for (const char* rpname : {"PIPERANDOM1", "PIPERANDOM2"}) {
            const auto pt = cw.find_ref_point(rpname);
            EXPECT_TRUE(pt.has_value());
            if (!pt.has_value()) continue;
            hb::physics::BallPhysics::reset(b, *pt);
            hb::physics::BallPhysics::shrink(b);
            b.safespot_filter = "(A";
            b.velocity = {0.0f, -1.0f, 0.0f};
            bool grew_inside_nozzle = false;
            for (int t = 0; t < 100; ++t) {
                hb::physics::BallPhysics::step_fixed(b, cw, nullptr);
                if (t == 0 && !b.is_shrunk) {
                    grew_inside_nozzle = true;
                }
            }
            EXPECT_TRUE(!grew_inside_nozzle);
            EXPECT_TRUE(!b.is_shrunk && std::abs(b.radius - 26.0f) < 1e-4f);
            EXPECT_TRUE(!b.death_pending && !b.needs_respawn && b.on_ground && b.position.y > -1860.0f);
        }
    }
#endif
}

void test_race10_fallout_4s_permanent_hole() {
    auto add_quad_geom = [](hb::core::MeshWorld& mw,
                            const std::string& name,
                            const hb::math::Vec3& a,
                            const hb::math::Vec3& b,
                            const hb::math::Vec3& c,
                            const hb::math::Vec3& d,
                            bool no_render) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        for (const auto& p : {a, b, c, d}) {
            hb::core::MeshVertex v;
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            v.ny = 1.0f;
            mw.vertices.push_back(v);
        }
        hb::core::MeshGeom g;
        g.name = name;
        g.flags.no_render = no_render;
        g.indices = {base, base + 2, base + 1, base, base + 3, base + 2};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    // 1. CI-safe synthetic: outer solid floor ring + open center hole + FALLOUT1 disc + E:ALERTSAW2
    {
        hb::core::MeshWorld mw;
        // Outer solid floor leaving a [-50, 50] x [-50, 50] open hole at (0, 0, 0).
        add_quad_geom(mw, "RimNorth",
                      {-200.0f, 0.0f, -200.0f}, {200.0f, 0.0f, -200.0f},
                      {200.0f, 0.0f, -50.0f}, {-200.0f, 0.0f, -50.0f}, false);
        add_quad_geom(mw, "RimSouth",
                      {-200.0f, 0.0f, 50.0f}, {200.0f, 0.0f, 50.0f},
                      {200.0f, 0.0f, 200.0f}, {-200.0f, 0.0f, 200.0f}, false);
        add_quad_geom(mw, "RimWest",
                      {-200.0f, 0.0f, -50.0f}, {-50.0f, 0.0f, -50.0f},
                      {-50.0f, 0.0f, 50.0f}, {-200.0f, 0.0f, 50.0f}, false);
        add_quad_geom(mw, "RimEast",
                      {50.0f, 0.0f, -50.0f}, {200.0f, 0.0f, -50.0f},
                      {200.0f, 0.0f, 50.0f}, {50.0f, 0.0f, 50.0f}, false);
        // Far entry trigger volume outside kFalloutTriggerRadius (vertical plane spanning ball height).
        add_quad_geom(mw, "E:ALERTSAW2",
                      {340.0f, 0.0f, -40.0f}, {420.0f, 0.0f, -40.0f},
                      {420.0f, 60.0f, 40.0f}, {340.0f, 60.0f, 40.0f}, true);
        // Floor under trigger so ball rests cleanly.
        add_quad_geom(mw, "EntryFloor",
                      {300.0f, 0.0f, -100.0f}, {460.0f, 0.0f, -100.0f},
                      {460.0f, 0.0f, 100.0f}, {300.0f, 0.0f, 100.0f}, false);

        mw.ref_points.push_back(make_ref("FALLOUT1", 0.0f, 0.0f, 0.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level8");

        auto plug_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        hb::physics::CollisionTriangle t0, t1;
        t0.v0 = {-50.0f, 0.0f, -50.0f}; t0.v1 = {50.0f, 0.0f, 50.0f}; t0.v2 = {50.0f, 0.0f, -50.0f};
        t0.normal = {0.0f, 1.0f, 0.0f};
        t1.v0 = {-50.0f, 0.0f, -50.0f}; t1.v1 = {-50.0f, 0.0f, 50.0f}; t1.v2 = {50.0f, 0.0f, 50.0f};
        t1.normal = {0.0f, 1.0f, 0.0f};
        tris.push_back(t0);
        tris.push_back(t1);
        plug_cw->build_from_triangles(std::move(tris));
        dw.register_prefab_collider("Levels/Level8-Fallout.MESHWORLD", plug_cw);

        EXPECT_TRUE(dw.size() == 1);
        if (dw.size() != 1) return;
        const auto& fallout = dw.entities()[0];
        EXPECT_TRUE(fallout.kind == hb::game::DynamicEntityKind::Fallout);
        EXPECT_TRUE(fallout.sub_state == 0 && fallout.state_ticks == 0);

        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::game::GameEvent> events;
        int32_t bonus = 0;

        // Before trigger: center plug is 100% solid and stays INTACT when ball is far away.
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {380.0f, 26.5f, 150.0f});
        for (int t = 0; t < 15; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
        }
        EXPECT_TRUE(fallout.sub_state == 0);
        EXPECT_TRUE(events.empty());

        // Enter E:ALERTSAW2 trigger -> starts one-shot 400-tick countdown.
        hb::physics::BallPhysics::reset(ball, {380.0f, 26.5f, 0.0f});
        dw.step_interactions_post_physics(ball, cw, bonus, &events);
        EXPECT_TRUE(fallout.sub_state == 1 && fallout.state_ticks == 0);

        // Advance ticks 1..399 while re-entering trigger at tick 150 and hovering center at tick 350.
        int break_sfx_count = 0;
        for (int t = 1; t < hb::game::DynamicWorld::kFalloutDelayTicks; ++t) {
            if (t == 150) {
                hb::physics::BallPhysics::reset(ball, {380.0f, 26.5f, 0.0f});
            } else if (t >= 350) {
                if (t == 350) {
                    hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
                }
            } else {
                hb::physics::BallPhysics::reset(ball, {380.0f, 26.5f, 150.0f});
            }
            cols.clear();
            events.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            for (const auto& ev : events) {
                if (ev.sfx_hint == "BreakBridge") ++break_sfx_count;
            }
            EXPECT_TRUE(fallout.sub_state == 1);
            EXPECT_TRUE(fallout.state_ticks == t);
        }
        // Still solid at tick 399 (center ball supported).
        EXPECT_TRUE(ball.on_ground && ball.position.y > 24.0f && ball.position.y < 28.0f);
        EXPECT_TRUE(break_sfx_count == 0);

        // Tick 400: opens permanently and emits BreakBridge exactly once.
        cols.clear();
        events.clear();
        dw.step_kinematics_pre_physics();
        dw.collect_colliders(cols);
        hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
        dw.step_interactions_post_physics(ball, cw, bonus, &events);
        for (const auto& ev : events) {
            if (ev.sfx_hint == "BreakBridge") ++break_sfx_count;
        }
        EXPECT_TRUE(fallout.sub_state == 2);
        EXPECT_TRUE(break_sfx_count == 1);
        EXPECT_TRUE(cols.empty());

        // Center ball falls straight through the opened hole.
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        for (int t = 0; t < 60; ++t) {
            cols.clear();
            events.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            for (const auto& ev : events) {
                if (ev.sfx_hint == "BreakBridge") ++break_sfx_count;
            }
        }
        EXPECT_TRUE(ball.position.y < -100.0f);
        EXPECT_TRUE(break_sfx_count == 1);

        // Surrounding rim floor stays 100% solid.
        hb::physics::BallPhysics::reset(ball, {90.0f, 26.5f, 0.0f});
        for (int t = 0; t < 30; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(ball.on_ground && std::abs(ball.position.y - 26.0f) < 1.0f);

        // After 600 more ticks plug is hidden and stays permanently open across mid-race respawns.
        for (int t = 0; t < 600; ++t) {
            dw.step_kinematics_pre_physics();
        }
        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.empty());

        dw.reset_ball_interactions();
        EXPECT_TRUE(fallout.sub_state == 2);
        items.clear();
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.empty());

        // Full RESET restores INTACT, visible, and solid.
        dw.reset();
        EXPECT_TRUE(fallout.sub_state == 0 && fallout.state_ticks == 0);
        items.clear();
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.size() == 1);
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        for (int t = 0; t < 20; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(ball.on_ground && std::abs(ball.position.y - 26.0f) < 1.0f);
    }

#ifdef HAMSTERBALL_ASSETS_DIR
    // 2. Real asset verification on Race 10 (Level8.MESHWORLD)
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path level_path = levels_dir / "Level8.MESHWORLD";
        if (!fs::exists(level_path)) {
            return;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(level_path.string());
        EXPECT_TRUE(wres.ok);
        if (!wres.ok) return;

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level8");
        dw.load_prefab_colliders(levels_dir.string());

        size_t fallout_idx = dw.size();
        size_t saw_idx = dw.size();
        size_t saw2_idx = dw.size();
        for (size_t i = 0; i < dw.size(); ++i) {
            const auto& e = dw.entities()[i];
            if (e.kind == hb::game::DynamicEntityKind::Fallout) fallout_idx = i;
            if (e.name == "SAW") saw_idx = i;
            if (e.name == "SAW2") saw2_idx = i;
        }
        EXPECT_TRUE(fallout_idx < dw.size());
        EXPECT_TRUE(saw_idx < dw.size() && saw2_idx < dw.size());
        if (fallout_idx >= dw.size() || saw_idx >= dw.size() || saw2_idx >= dw.size()) return;

        const auto& fallout = dw.entities()[fallout_idx];
        const auto saw_start = dw.entities()[saw_idx].position;
        const auto saw2_start = dw.entities()[saw2_idx].position;
        EXPECT_TRUE(fallout.sub_state == 0);

        std::vector<hb::physics::DynamicColliderInstance> cols;
        std::vector<hb::game::GameEvent> events;
        int32_t bonus = 0;

        // Before countdown ends, FALLOUT1 supports ball over hole center.
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {652.8f, -1443.0f, -605.2f});
        for (int t = 0; t < 20; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(ball.on_ground && ball.position.y > -1450.0f);

        // Full reset so we test clean E:ALERTSAW2 trigger -> exact 400 ticks.
        dw.reset();
        EXPECT_TRUE(fallout.sub_state == 0);
        hb::physics::BallPhysics::reset(ball, {840.0f, -1440.0f, -300.0f});
        dw.step_interactions_post_physics(ball, cw, bonus, &events);
        EXPECT_TRUE(fallout.sub_state == 1 && fallout.state_ticks == 0);

        int break_sfx_count = 0;
        for (int t = 1; t < hb::game::DynamicWorld::kFalloutDelayTicks; ++t) {
            cols.clear();
            events.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            for (const auto& ev : events) {
                if (ev.sfx_hint == "BreakBridge") ++break_sfx_count;
            }
            EXPECT_TRUE(fallout.sub_state == 1);
        }
        // SAW and SAW2 still animate continuously during countdown.
        EXPECT_TRUE((dw.entities()[saw_idx].position - saw_start).length() > 1.0f);
        EXPECT_TRUE((dw.entities()[saw2_idx].position - saw2_start).length() > 1.0f);

        // Tick 400: FALLOUT1 opens permanently.
        cols.clear();
        events.clear();
        dw.step_kinematics_pre_physics();
        dw.collect_colliders(cols);
        dw.step_interactions_post_physics(ball, cw, bonus, &events);
        for (const auto& ev : events) {
            if (ev.sfx_hint == "BreakBridge") ++break_sfx_count;
        }
        EXPECT_TRUE(fallout.sub_state == 2);
        EXPECT_TRUE(break_sfx_count == 1);

        // Ball over hole falls through permanently.
        hb::physics::BallPhysics::reset(ball, {652.8f, -1443.0f, -605.2f});
        for (int t = 0; t < 60; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(ball.position.y < -1520.0f);

        // Ball outside cutout rim stays solid on static floor.
        hb::physics::BallPhysics::reset(ball, {750.0f, -1443.0f, -605.2f});
        for (int t = 0; t < 30; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, cols);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(ball.on_ground && std::abs(ball.position.y - (-1444.0f)) < 2.5f);

        // Mid-race respawn keeps hole permanently open.
        dw.reset_ball_interactions();
        EXPECT_TRUE(fallout.sub_state == 2);

        // Full RESET restores FALLOUT1 to INTACT.
        dw.reset();
        EXPECT_TRUE(fallout.sub_state == 0 && fallout.state_ticks == 0);
    }
#endif
}

void test_race11_wobbly3_l_seam_and_crossing() {
    auto add_quad_tris = [](std::vector<hb::physics::CollisionTriangle>& tris,
                            const hb::math::Vec3& a,
                            const hb::math::Vec3& b,
                            const hb::math::Vec3& c,
                            const hb::math::Vec3& d) {
        hb::physics::CollisionTriangle t0;
        t0.v0 = a;
        t0.v1 = c;
        t0.v2 = b;
        hb::physics::CollisionTriangle t1;
        t1.v0 = a;
        t1.v1 = d;
        t1.v2 = c;
        tris.push_back(t0);
        tris.push_back(t1);
    };

    const hb::math::Vec3 w3_home{-55.9844f, -791.3948f, -1616.1133f};
    const hb::math::Vec3 entry_lip{-280.9844f, -410.9430f, -1466.1130f};
    const hb::math::Vec3 exit_lip_mid{277.7004f, -608.2007f, -1541.1130f};
    const float target_tilt_z = -25.0f * hb::math::kDegToRad;

    // 1. CI-safe synthetic verification of WOBBLY3 L-shaped deck -> 25 deg sloped track seam
    {
        hb::core::MeshWorld host;
        host.ref_points.push_back(make_ref("WOBBLY3", w3_home.x, w3_home.y, w3_home.z, 25.0f, 0.0f, 0.0f));

        std::vector<hb::physics::CollisionTriangle> static_tris;
        // Entry pad g[56] flush with WOBBLY3 entry lip at 0 deg
        add_quad_tris(static_tris,
                      {-280.9844f, -410.9430f, -1466.1130f},
                      {-130.9844f, -410.9430f, -1466.1130f},
                      {-130.9844f, -410.9430f, -1350.0f},
                      {-280.9844f, -410.9430f, -1350.0f});
        // Sloped 25 deg exit track g[25]->g[23] starting at (277.7004, -608.2007, -1616.113..-1466.113)
        const float slope_len = 250.0f;
        const float slope_dx = slope_len * std::cos(25.0f * hb::math::kDegToRad);
        const float slope_dy = -slope_len * std::sin(25.0f * hb::math::kDegToRad);
        add_quad_tris(static_tris,
                      {277.7004f, -608.2007f, -1616.1130f},
                      {277.7004f + slope_dx, -608.2007f + slope_dy, -1616.1130f},
                      {277.7004f + slope_dx, -608.2007f + slope_dy, -1466.1130f},
                      {277.7004f, -608.2007f, -1466.1130f});

        hb::physics::CollisionWorld cw;
        cw.build_from_triangles(std::move(static_tris));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(host, "Level7");

        // Actual Level7-Wobbly3 walkable deck geometry
        auto w3_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> w3_tris;
        add_quad_tris(w3_tris,
                      {-225.0f, 380.4520f, -150.0f}, {-75.0f, 380.4520f, -150.0f},
                      {-75.0f, 380.4520f, 150.0f}, {-225.0f, 380.4520f, 150.0f});
        add_quad_tris(w3_tris,
                      {-75.0f, 380.4520f, -150.0f}, {75.0f, 307.0515f, -150.0f},
                      {75.0f, 307.0515f, 0.0f}, {-75.0f, 380.4520f, 0.0f});
        add_quad_tris(w3_tris,
                      {75.0f, 307.0515f, -150.0f}, {225.0f, 307.0515f, -150.0f},
                      {225.0f, 307.0515f, 150.0f}, {75.0f, 307.0515f, 150.0f});
        w3_cw->build_from_triangles(std::move(w3_tris));
        dw.register_prefab_collider("Levels/Level7-Wobbly3.MESHWORLD", w3_cw);

        EXPECT_TRUE(dw.size() == 1);
        if (dw.size() != 1) return;
        const auto& w3 = dw.entities()[0];
        EXPECT_TRUE(w3.anim_angle == 0.0f && w3.anim_angle_secondary == 0.0f);
        EXPECT_TRUE(std::abs(w3.wobbly_min_tilt_z - target_tilt_z) < 1e-4f);
        EXPECT_TRUE(w3.wobbly_max_tilt_z <= 0.02f + 1e-5f);
        EXPECT_TRUE(w3.wobbly_torque_gain > hb::game::DynamicWorld::kWobblyTorqueGain);

        // (d) Entry seam flushness at 0 deg and cap when weighted on entry arm (X_local = -150)
        const hb::math::Vec3 entry_w0 = w3.home_pos + hb::math::Vec3{-225.0f, 380.4520f, 150.0f};
        EXPECT_TRUE(std::abs(entry_w0.x - entry_lip.x) <= 0.5f &&
                    std::abs(entry_w0.y - entry_lip.y) <= 0.5f &&
                    std::abs(entry_w0.z - entry_lip.z) <= 0.5f);

        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, w3.home_pos + hb::math::Vec3{-150.0f, 380.4520f + 26.5f, 75.0f});
        float max_pos_tilt = 0.0f;
        for (int t = 0; t < 120; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            b.on_ground = true;
            b.position = w3.home_pos + w3.world_rot.rotate({-150.0f, 380.4520f + 26.5f, 75.0f});
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            max_pos_tilt = std::max(max_pos_tilt, w3.anim_angle_secondary);
        }
        EXPECT_TRUE(w3.anim_angle == 0.0f);
        EXPECT_TRUE(max_pos_tilt <= 0.02f + 1e-4f);
        const hb::math::Vec3 entry_w_max =
            w3.home_pos + w3.world_rot.rotate({-225.0f, 380.4520f, 150.0f});
        EXPECT_TRUE(std::abs(entry_w_max.y - entry_lip.y) <= 5.0f);

        // (a)+(b) Ball held at exit lane center (X_local=+150, Z_local=+75) drives WOBBLY3 to -25 deg in <= 120 ticks
        dw.reset();
        hb::physics::BallPhysics::reset(b, w3.home_pos + hb::math::Vec3{150.0f, 307.0515f + 26.5f, 75.0f});
        int hit_tick = -1;
        for (int t = 1; t <= 120; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            b.on_ground = true;
            b.position = w3.home_pos + w3.world_rot.rotate({150.0f, 307.0515f + 26.5f, 75.0f});
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            EXPECT_TRUE(w3.anim_angle == 0.0f);
            if (hit_tick < 0 && std::abs(w3.anim_angle_secondary - target_tilt_z) < 0.005f) {
                hit_tick = t;
            }
        }
        EXPECT_TRUE(hit_tick > 0 && hit_tick <= 120);
        EXPECT_TRUE(std::abs(w3.anim_angle_secondary - target_tilt_z) < 0.005f);
        const hb::math::Vec3 exit_w =
            w3.home_pos + w3.world_rot.rotate({225.0f, 307.0515f, 75.0f});
        EXPECT_TRUE(std::abs(exit_w.x - exit_lip_mid.x) <= 0.5f);
        EXPECT_TRUE(std::abs(exit_w.y - exit_lip_mid.y) <= 0.5f);
        EXPECT_TRUE(std::abs(exit_w.z - exit_lip_mid.z) <= 0.5f);

        // (c) Ball rolls smoothly across the tilted seam onto the 25 deg sloped static track
        hb::physics::BallPhysics::reset(
            b, w3.home_pos + w3.world_rot.rotate({150.0f, 307.0515f + 26.5f, 75.0f}));
        bool crossed = false;
        for (int t = 0; t < 160; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(b, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            if (b.position.x > 340.0f && b.position.y > -670.0f && b.on_ground) {
                crossed = true;
                break;
            }
        }
        EXPECT_TRUE(crossed && !b.needs_respawn && !b.death_pending);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real Level7.MESHWORLD verification for WOBBLY3 entry (g[56]) and exit (g[25]/g[23])
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path level7_path = levels_dir / "Level7.MESHWORLD";
        if (!fs::exists(level7_path)) {
            return;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(level7_path.string());
        EXPECT_TRUE(wres.ok);
        if (!wres.ok) return;

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level7");
        dw.load_prefab_colliders(levels_dir.string());

        const hb::game::DynamicEntity* w3 = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Wobbly &&
                e.primary_asset.find("Wobbly3") != std::string::npos) {
                w3 = &e;
                break;
            }
        }
        EXPECT_TRUE(w3 != nullptr);
        if (w3 == nullptr) return;

        // Entry seam at 0 deg matches static g[56] within 0.5 u
        const hb::math::Vec3 entry_w0 = w3->home_pos + hb::math::Vec3{-225.0f, 380.4520f, 150.0f};
        EXPECT_TRUE(std::abs(entry_w0.x - entry_lip.x) <= 0.5f &&
                    std::abs(entry_w0.y - entry_lip.y) <= 0.5f &&
                    std::abs(entry_w0.z - entry_lip.z) <= 0.5f);

        std::vector<hb::physics::DynamicColliderInstance> cols;
        int32_t bonus = 0;

        // Roll ball from static g[56] in -Z onto WOBBLY3
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {-205.0f, -410.94f + 26.5f, -1410.0f});
        bool boarded = false;
        for (int t = 0; t < 180; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(b, {0.0f, 0.0f, -1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            if (b.position.z < -1520.0f && b.on_ground && !b.needs_respawn && !b.death_pending) {
                boarded = true;
                break;
            }
        }
        EXPECT_TRUE(boarded && !b.needs_respawn && !b.death_pending);

        // Reset, weight exit lane center (X_local=+150, Z_local=+75) -> exact -25.0 deg flush at g[25]
        dw.reset();
        int hit_tick = -1;
        for (int t = 1; t <= 120; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            b.on_ground = true;
            b.position = w3->home_pos + w3->world_rot.rotate({150.0f, 307.0515f + 26.5f, 75.0f});
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            EXPECT_TRUE(w3->anim_angle == 0.0f);
            if (hit_tick < 0 && w3->anim_angle_secondary <= target_tilt_z + 0.005f) {
                hit_tick = t;
            }
        }
        EXPECT_TRUE(hit_tick > 0 && hit_tick <= 120);
        EXPECT_TRUE(w3->anim_angle_secondary <= target_tilt_z + 0.005f);
        EXPECT_TRUE(w3->anim_angle_secondary >= target_tilt_z - 1e-4f);
        const hb::math::Vec3 exit_w =
            w3->home_pos + w3->world_rot.rotate({225.0f, 307.0515f, 75.0f});
        EXPECT_TRUE(std::abs(exit_w.x - exit_lip_mid.x) <= 0.5f);
        EXPECT_TRUE(std::abs(exit_w.y - exit_lip_mid.y) <= 0.5f);
        EXPECT_TRUE(std::abs(exit_w.z - exit_lip_mid.z) <= 0.5f);

        // Roll ball smoothly across the real WOBBLY3 -> g[25] -> g[23] seam
        hb::physics::BallPhysics::reset(
            b, w3->home_pos + w3->world_rot.rotate({150.0f, 307.0515f + 26.5f, 75.0f}));
        bool crossed = false;
        for (int t = 0; t < 200; ++t) {
            cols.clear();
            dw.step_kinematics_pre_physics();
            dw.collect_colliders(cols);
            hb::physics::BallPhysics::apply_force_v2(b, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(b, cw, nullptr, cols);
            dw.step_interactions_post_physics(b, cw, bonus, nullptr);
            if (b.position.x > 360.0f && b.position.y > -710.0f && b.on_ground &&
                !b.death_pending && !b.needs_respawn) {
                crossed = true;
                break;
            }
        }
        EXPECT_TRUE(crossed && !b.death_pending && !b.needs_respawn);

        // Full reset returns WOBBLY3 cleanly to 0 deg
        dw.reset();
        EXPECT_TRUE(w3->anim_angle == 0.0f && w3->anim_angle_secondary == 0.0f);
    }
#endif
}

void test_race13_sky_cp_h_chaser_ball() {
    auto add_quad_geom = [](hb::core::MeshWorld& mw,
                            const std::string& name,
                            const hb::math::Vec3& a,
                            const hb::math::Vec3& b,
                            const hb::math::Vec3& c,
                            const hb::math::Vec3& d,
                            bool no_render) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        for (const auto& p : {a, b, c, d}) {
            hb::core::MeshVertex v;
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            v.ny = 1.0f;
            mw.vertices.push_back(v);
        }
        hb::core::MeshGeom g;
        g.name = name;
        g.flags.no_render = no_render;
        g.indices = {base, base + 2, base + 1, base, base + 3, base + 2};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    // 1. CI-safe synthetic verification of E:TRAPPOP hatch + FollowBallSpot chaser + BALLPATH
    {
        hb::core::MeshWorld mw;
        // Track leaving a drop-off edge beyond Z = -700 so lured ball can fall off.
        add_quad_geom(mw, "Deck",
                      {-250.0f, 0.0f, -700.0f}, {250.0f, 0.0f, -700.0f},
                      {250.0f, 0.0f, 200.0f}, {-250.0f, 0.0f, 200.0f}, false);
        add_quad_geom(mw, "E:TRAPPOP",
                      {-150.0f, 0.0f, -320.0f}, {150.0f, 0.0f, -320.0f},
                      {150.0f, 80.0f, -280.0f}, {-150.0f, 80.0f, -280.0f}, true);

        mw.ref_points.push_back(make_ref("TRAPDOOR", 0.0f, 0.0f, 50.0f, 0.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("FollowBallSpot", 0.0f, -10.0f, 0.0f));

        hb::core::Spline bp;
        bp.name = "BALLPATH";
        bp.points = {
            {0.0f, 0.0f, -40.0f},
            {0.0f, 0.0f, -160.0f},
            {0.0f, 0.0f, -320.0f},
            {0.0f, 0.0f, -520.0f},
        };
        mw.splines.push_back(bp);

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level9");

        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Trapdoor) == 1);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::FollowBall) == 1);
        size_t td_idx = dw.size();
        size_t fb_idx = dw.size();
        for (size_t i = 0; i < dw.size(); ++i) {
            if (dw.entities()[i].kind == hb::game::DynamicEntityKind::Trapdoor) td_idx = i;
            if (dw.entities()[i].kind == hb::game::DynamicEntityKind::FollowBall) fb_idx = i;
        }
        if (td_idx >= dw.size() || fb_idx >= dw.size()) return;
        const auto& td = dw.entities()[td_idx];
        const auto& fb = dw.entities()[fb_idx];

        // (1) Before E:TRAPPOP: FollowBall dormant & hidden, hatch flat closed.
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 100.0f});
        std::vector<hb::game::DynamicRenderItem> items;
        std::vector<hb::game::GameEvent> events;
        int32_t bonus = 0;
        for (int t = 0; t < 20; ++t) {
            events.clear();
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            EXPECT_TRUE(events.empty());
        }
        EXPECT_TRUE(td.sub_state == 0 && td.anim_angle == 0.0f);
        EXPECT_TRUE(fb.sub_state == 0);
        items.clear();
        dw.collect_render_items(1.0f, items);
        bool fb_rendered = false;
        for (const auto& it : items) {
            if (it.asset_path == "Meshes/8Ball.MESH") fb_rendered = true;
        }
        EXPECT_TRUE(!fb_rendered);

        // (2) Cross E:TRAPPOP -> hatch pops to +120 deg (Trapdoor SFX), FollowBall launches (Popout SFX) and chases!
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -300.0f});
        bool saw_trapdoor_sfx = false;
        bool saw_popout_sfx = false;
        float max_td_deg = 0.0f;
        bool saw_chasing = false;
        float d_at_chase_start = 0.0f;
        for (int t = 0; t < 140; ++t) {
            events.clear();
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            max_td_deg = std::max(max_td_deg, td.anim_angle / hb::math::kDegToRad);
            for (const auto& ev : events) {
                if (ev.sfx_hint == "Trapdoor") saw_trapdoor_sfx = true;
                if (ev.sfx_hint == "Popout") saw_popout_sfx = true;
            }
            if (!saw_chasing && fb.sub_state == 2) {
                saw_chasing = true;
                d_at_chase_start = std::hypot(ball.position.x - fb.position.x,
                                              ball.position.z - fb.position.z);
            }
            if (t == 5) {
                hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -520.0f});
            }
        }
        EXPECT_TRUE(saw_trapdoor_sfx && saw_popout_sfx);
        EXPECT_TRUE(max_td_deg >= 119.0f);
        EXPECT_TRUE(saw_chasing && fb.sub_state == 2);
        const float d_after = std::hypot(ball.position.x - fb.position.x,
                                         ball.position.z - fb.position.z);
        EXPECT_TRUE(d_after < d_at_chase_start - 40.0f);
        // Rolling visual quaternion updated away from identity
        EXPECT_TRUE(std::abs(fb.roll_quat.w - 1.0f) > 1e-3f);
        items.clear();
        dw.collect_render_items(1.0f, items);
        fb_rendered = false;
        for (const auto& it : items) {
            if (it.asset_path == "Meshes/8Ball.MESH") fb_rendered = true;
        }
        EXPECT_TRUE(fb_rendered);

        // (3) Player collision emits Billiard SFX + 8-BALL BUMP! + strong knockback with cooldown
        int billiard_hits = 0;
        hb::physics::BallPhysics::reset(ball, {fb.position.x, fb.position.y, fb.position.z - 25.0f});
        ball.velocity = {0.0f, 0.0f, 0.5f};
        for (int t = 0; t < 5; ++t) {
            events.clear();
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            for (const auto& ev : events) {
                if (ev.sfx_hint == "Billiard" && ev.message == "8-BALL BUMP!") ++billiard_hits;
            }
        }
        EXPECT_TRUE(billiard_hits == 1);
        EXPECT_TRUE(ball.velocity.length() >= 3.0f);

        // (4) Luring FollowBall past Z = -700 drops it with real gravity into sub_state == 3 (FALLEN)
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -900.0f});
        for (int t = 0; t < 350; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            if (fb.sub_state == 3) break;
        }
        EXPECT_TRUE(fb.sub_state == 3);
        items.clear();
        dw.collect_render_items(1.0f, items);
        fb_rendered = false;
        for (const auto& it : items) {
            if (it.asset_path == "Meshes/8Ball.MESH") fb_rendered = true;
        }
        EXPECT_TRUE(!fb_rendered);

        // (5) Both mid-race respawn reset_ball_interactions() and full reset() restore DORMANT/CLOSED
        dw.reset_ball_interactions();
        EXPECT_TRUE(fb.sub_state == 0 && td.sub_state == 0 && td.anim_angle == 0.0f);
        dw.reset();
        EXPECT_TRUE(fb.sub_state == 0 && td.sub_state == 0 && td.anim_angle == 0.0f);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real Level9.MESHWORLD (SKY RACE) CP (H) FollowBallSpot + TRAPDOOR + BALLPATH verification
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path level9_path = levels_dir / "Level9.MESHWORLD";
        if (!fs::exists(level9_path)) {
            return;
        }
        const auto wres = hb::core::MeshWorldLoader::load_from_file(level9_path.string());
        EXPECT_TRUE(wres.ok);
        if (!wres.ok) return;

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(wres.world);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(wres.world, "Level9");
        dw.load_prefab_colliders(levels_dir.string());

        size_t td_idx = dw.size();
        size_t fb_idx = dw.size();
        for (size_t i = 0; i < dw.size(); ++i) {
            const auto& e = dw.entities()[i];
            if (e.kind == hb::game::DynamicEntityKind::Trapdoor && e.trapdoor_pop_spawner) td_idx = i;
            if (e.kind == hb::game::DynamicEntityKind::FollowBall) fb_idx = i;
        }
        EXPECT_TRUE(td_idx < dw.size() && fb_idx < dw.size());
        if (td_idx >= dw.size() || fb_idx >= dw.size()) return;

        const auto& td = dw.entities()[td_idx];
        const auto& fb = dw.entities()[fb_idx];
        EXPECT_TRUE(fb.path_points.size() == 56);
        EXPECT_TRUE(td.sub_state == 0 && fb.sub_state == 0);

        // Pass real E:TRAPPOP plane at (-60, -750, -1940)
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {-60.0f, -750.0f, -1940.0f});
        std::vector<hb::game::GameEvent> events;
        int32_t bonus = 0;
        bool saw_popout = false;
        bool saw_trapdoor = false;
        bool cleared_hole = false;
        bool reached_chase = false;
        bool saw_grounded_chase = false;
        bool saw_billiard_hit = false;
        float max_td_deg = 0.0f;
        float d_chase_start = 0.0f;

        for (int t = 0; t < 180; ++t) {
            events.clear();
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            max_td_deg = std::max(max_td_deg, td.anim_angle / hb::math::kDegToRad);
            for (const auto& ev : events) {
                if (ev.sfx_hint == "Trapdoor") saw_trapdoor = true;
                if (ev.sfx_hint == "Popout") saw_popout = true;
                if (ev.sfx_hint == "Billiard") saw_billiard_hit = true;
            }
            if (t == 1) {
                // Move player forward to SAFESPOT(H) area on the curved track
                hb::physics::BallPhysics::reset(ball, {-34.2f, -754.9f, -2064.2f});
            }
            if (fb.sub_state >= 1 && fb.position.z < -1720.0f) {
                cleared_hole = true;
            }
            if (!reached_chase && fb.sub_state == 2) {
                reached_chase = true;
                d_chase_start = std::hypot(ball.position.x - fb.position.x,
                                           ball.position.z - fb.position.z);
            }
            if (t == 115 && fb.sub_state == 2 && fb.flag_up) {
                saw_grounded_chase = true;
            }
        }
        EXPECT_TRUE(saw_trapdoor && saw_popout && saw_billiard_hit);
        EXPECT_TRUE(max_td_deg >= 119.0f);
        EXPECT_TRUE(cleared_hole && reached_chase && saw_grounded_chase);
        EXPECT_TRUE(fb.sub_state == 2);
        const float d_end = std::hypot(ball.position.x - fb.position.x,
                                       ball.position.z - fb.position.z);
        EXPECT_TRUE(d_end < d_chase_start - 30.0f);

        // Anti spawn-camp: mid-race respawn resets both FollowBall & TRAPDOOR
        dw.reset_ball_interactions();
        EXPECT_TRUE(fb.sub_state == 0 && td.sub_state == 0 && td.anim_angle == 0.0f);
        dw.reset();
        EXPECT_TRUE(fb.sub_state == 0 && td.sub_state == 0 && td.anim_angle == 0.0f);
    }
#endif
}

void test_race14_mousetraps_and_cpc_tipper_palette() {
    auto add_quad = [](hb::core::MeshWorld& mw, const std::string& name,
                       hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c, hb::math::Vec3 d) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        auto push_v = [&](const hb::math::Vec3& p) {
            hb::core::MeshVertex v{};
            v.x = p.x;
            v.y = p.y;
            v.z = p.z;
            mw.vertices.push_back(v);
        };
        push_v(a);
        push_v(b);
        push_v(c);
        push_v(d);
        hb::core::MeshGeom g;
        g.name = name;
        g.indices = {base, base + 1, base + 2, base, base + 2, base + 3};
        mw.geoms.push_back(std::move(g));
    };

    // 1. CI-safe synthetic: rotated Level10 MouseTrap with solid 25-unit board collider
    //    must snap on ground-level contact (not get blocked by its own side wall),
    //    play Snap + BallBreak, trigger 1.0s shatter hold, and re-arm cleanly.
    {
        hb::core::MeshWorld world;
        add_quad(world, "",
                 {-600.0f, 0.0f, -600.0f}, {-600.0f, 0.0f, 600.0f},
                 {600.0f, 0.0f, 600.0f}, {600.0f, 0.0f, -600.0f});
        hb::core::RefPoint mt_rp = make_ref("MOUSETRAP", 0.0f, 0.0f, 0.0f);
        mt_rp.rotation = {0.0f, -73.1f, 0.0f};
        world.ref_points.push_back(mt_rp);

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(world);

        hb::core::MeshWorld trap_mw;
        // Solid box matching real MouseTrap.MESHWORLD board footprint [-80,80] x [0,25] x [-157.5,157.5]
        add_quad(trap_mw, "N:MOUSETRAP", {-80.0f, 25.0f, -157.5f}, {-80.0f, 25.0f, 157.5f}, {80.0f, 25.0f, 157.5f}, {80.0f, 25.0f, -157.5f});
        add_quad(trap_mw, "N:MOUSETRAP", {-80.0f, 0.0f, -157.5f}, {-80.0f, 25.0f, -157.5f}, {-80.0f, 25.0f, 157.5f}, {-80.0f, 0.0f, 157.5f});
        add_quad(trap_mw, "N:MOUSETRAP", {80.0f, 0.0f, 157.5f}, {80.0f, 25.0f, 157.5f}, {80.0f, 25.0f, -157.5f}, {80.0f, 0.0f, -157.5f});
        add_quad(trap_mw, "N:MOUSETRAP", {80.0f, 0.0f, -157.5f}, {80.0f, 25.0f, -157.5f}, {-80.0f, 25.0f, -157.5f}, {-80.0f, 0.0f, -157.5f});
        add_quad(trap_mw, "N:MOUSETRAP", {-80.0f, 0.0f, 157.5f}, {-80.0f, 25.0f, 157.5f}, {80.0f, 25.0f, 157.5f}, {80.0f, 0.0f, 157.5f});
        auto trap_cw = std::make_shared<hb::physics::CollisionWorld>();
        trap_cw->build_from_meshworld(trap_mw);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "Level10");
        dw.register_prefab_collider("Levels/MouseTrap.MESHWORLD", trap_cw);

        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::MouseTrap) == 1);
        const auto& trap = dw.entities()[0];
        const hb::math::Quat q =
            hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, trap.base_rot_rad.y);

        // Standing safely outside at local_x = 135 must NOT trigger
        hb::physics::BallState safe_ball;
        hb::physics::BallPhysics::reset(safe_ball, trap.position + q.rotate({135.0f, 26.0f, 0.0f}));
        int32_t bonus = 0;
        std::vector<hb::game::GameEvent> events;
        dw.step_interactions_post_physics(safe_ball, cw, bonus, &events);
        EXPECT_TRUE(!safe_ball.needs_respawn && trap.sub_state == 0);

        // Roll from flat ground into the rotated solid trap board
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -260.0f});
        ball.velocity = {0.0f, 0.0f, 3.5f};
        bool saw_snap = false;
        bool saw_break = false;
        for (int t = 0; t < 200; ++t) {
            dw.step_kinematics_pre_physics();
            std::vector<hb::physics::DynamicColliderInstance> dcs;
            dw.collect_colliders(dcs);
            hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, 1.0f}, 1.0f);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, dcs);
            events.clear();
            dw.step_interactions_post_physics(ball, cw, bonus, &events);
            for (const auto& ev : events) {
                if (ev.sfx_hint == "Snap") saw_snap = true;
                if (ev.kind == hb::game::GameEvent::Kind::Shatter && ev.sfx_hint == "BallBreak") {
                    saw_break = true;
                }
            }
            if (ball.needs_respawn) {
                break;
            }
        }
        EXPECT_TRUE(saw_snap && saw_break);
        EXPECT_TRUE(ball.needs_respawn && ball.shatter_hold_ticks == hb::physics::BallState::kShatterHoldTicks);
        EXPECT_TRUE(trap.sub_state == 1);

        for (int t = 0; t < hb::game::DynamicWorld::kMouseTrapSnapTicks; ++t) {
            dw.step_kinematics_pre_physics();
        }
        EXPECT_TRUE(trap.sub_state == 2 && std::abs(trap.anim_angle - hb::math::kPi) < 1e-4f);

        dw.reset_ball_interactions();
        EXPECT_TRUE(trap.sub_state == 0 && std::abs(trap.anim_angle) < 1e-6f);
        dw.reset();
        EXPECT_TRUE(trap.sub_state == 0 && std::abs(trap.anim_angle) < 1e-6f);
    }

    // 2. CI-safe synthetic: Tipper palette isolation between Race 14 (Level10) and Race 4 (Level3)
    {
        hb::core::MeshWorld mw10;
        mw10.ref_points.push_back(make_ref("Tipper", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw10;
        dw10.build_from_meshworld(mw10, "Level10");
        std::vector<hb::game::DynamicRenderItem> items10;
        dw10.collect_render_items(1.0f, items10);
        EXPECT_TRUE(items10.size() == 1);
        EXPECT_TRUE(items10[0].use_theme_recolor);
        EXPECT_TRUE(items10[0].override_texture == "GreyOutlineChecker.png");
        EXPECT_TRUE(items10[0].theme_color.x > 0.85f &&
                    items10[0].theme_color.y > 0.70f &&
                    items10[0].theme_color.z < 0.40f);

        hb::core::MeshWorld mw3;
        mw3.ref_points.push_back(make_ref("Tipper", 0.0f, 0.0f, 0.0f));
        hb::game::DynamicWorld dw3;
        dw3.build_from_meshworld(mw3, "Level3");
        std::vector<hb::game::DynamicRenderItem> items3;
        dw3.collect_render_items(1.0f, items3);
        EXPECT_TRUE(items3.size() == 1);
        EXPECT_TRUE(!items3[0].use_theme_recolor);
        EXPECT_TRUE(items3[0].override_texture.empty());
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";

    // 3. Real Level10.MESHWORLD (Race 14 Master): 2 MouseTraps in CP(Q), SAFESPOT(Q) safe,
    //    8/8 cardinal ground approaches snap cleanly, 4 Tippers in CP(C) recolored to Master gold.
    if (fs::exists(levels_dir / "Level10.MESHWORLD") &&
        fs::exists(levels_dir / "MouseTrap.MESHWORLD")) {
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(
            (levels_dir / "Level10.MESHWORLD").string());
        EXPECT_TRUE(loaded.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(loaded.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(loaded.world, "Level10");
        dw.load_prefab_colliders(levels_dir.string());

        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::MouseTrap) == 2);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Tipper) == 4);

        // Verify no SAFESPOT(Q) triggers any MouseTrap
        for (const auto& rp : loaded.world.ref_points) {
            std::string u = rp.name;
            std::transform(u.begin(), u.end(), u.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            if (u.rfind("SAFESPOT(Q)", 0) != 0) {
                continue;
            }
            dw.reset();
            hb::physics::BallState sb;
            hb::physics::BallPhysics::reset(sb, {rp.position.x, rp.position.y + sb.radius + 0.5f, rp.position.z});
            int32_t bonus = 0;
            dw.step_interactions_post_physics(sb, cw, bonus, nullptr);
            EXPECT_TRUE(!sb.needs_respawn);
        }

        // Verify all 4 cardinal ground approaches trigger BOTH Level10 MouseTraps
        std::vector<size_t> trap_indices;
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            if (dw.entities()[i].kind == hb::game::DynamicEntityKind::MouseTrap) {
                trap_indices.push_back(i);
            }
        }
        const hb::math::Vec3 dirs[4] = {{1, 0, 0}, {-1, 0, 0}, {0, 0, 1}, {0, 0, -1}};
        for (size_t ti : trap_indices) {
            for (const auto& dir : dirs) {
                dw.reset();
                const auto& mt = dw.entities()[ti];
                const auto hit = cw.raycast({mt.position.x, mt.position.y + 150.0f, mt.position.z},
                                            {0.0f, -1.0f, 0.0f}, 300.0f);
                const float floor_y = hit.has_value() ? hit->point.y : mt.position.y;
                float start_dist = 220.0f;
                if (const auto wall_hit = cw.raycast(
                        {mt.position.x, floor_y + hb::physics::BallState::kNormalRadius + 0.5f, mt.position.z},
                        -dir, start_dist, false)) {
                    start_dist = std::max(100.0f, wall_hit->distance - hb::physics::BallState::kNormalRadius - 12.0f);
                }
                hb::physics::BallState b;
                hb::physics::BallPhysics::reset(
                    b, {mt.position.x - dir.x * start_dist, floor_y + b.radius + 0.5f, mt.position.z - dir.z * start_dist});
                b.velocity = dir * 3.5f;
                b.on_ground = true;
                bool snapped = false;
                for (int t = 0; t < 250; ++t) {
                    dw.step_kinematics_pre_physics();
                    std::vector<hb::physics::DynamicColliderInstance> dcs;
                    dw.collect_colliders(dcs);
                    hb::physics::BallPhysics::apply_force_v2(b, dir, 1.0f);
                    hb::physics::BallPhysics::step_fixed(b, cw, nullptr, dcs);
                    std::vector<hb::game::GameEvent> evs;
                    int32_t bonus = 0;
                    dw.step_interactions_post_physics(b, cw, bonus, &evs);
                    if (b.needs_respawn && dw.entities()[ti].sub_state == 1) {
                        snapped = true;
                        break;
                    }
                }
                EXPECT_TRUE(snapped);
                EXPECT_TRUE(b.shatter_hold_ticks == hb::physics::BallState::kShatterHoldTicks);
            }
        }
        dw.reset_ball_interactions();
        for (size_t ti : trap_indices) {
            EXPECT_TRUE(dw.entities()[ti].sub_state == 0 && std::abs(dw.entities()[ti].anim_angle) < 1e-6f);
        }

        // Verify all 4 CP(C) Tippers use Race 14 gold palette + GreyOutlineChecker.png
        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        size_t tipper_count = 0;
        for (const auto& it : items) {
            if (it.asset_path.find("Level3-Tipper") != std::string::npos) {
                ++tipper_count;
                EXPECT_TRUE(it.use_theme_recolor);
                EXPECT_TRUE(it.override_texture == "GreyOutlineChecker.png");
                EXPECT_TRUE(std::abs(it.theme_color.x * 0.91f - 0.84f) < 0.02f);
                EXPECT_TRUE(std::abs(it.theme_color.y * 0.91f - 0.70f) < 0.02f);
                EXPECT_TRUE(std::abs(it.theme_color.z * 0.91f - 0.31f) < 0.02f);
            }
        }
        EXPECT_TRUE(tipper_count == 4);
    }

    // 4. Real Level2.MESHWORLD (Race 3): no regression on ground approaches to 3 MouseTraps
    if (fs::exists(levels_dir / "Level2.MESHWORLD") &&
        fs::exists(levels_dir / "MouseTrap.MESHWORLD")) {
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(
            (levels_dir / "Level2.MESHWORLD").string());
        EXPECT_TRUE(loaded.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(loaded.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(loaded.world, "Level2");
        dw.load_prefab_colliders(levels_dir.string());
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::MouseTrap) == 3);
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            if (dw.entities()[i].kind != hb::game::DynamicEntityKind::MouseTrap) {
                continue;
            }
            dw.reset();
            const auto& mt = dw.entities()[i];
            const hb::math::Quat q =
                hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, mt.base_rot_rad.y);
            const hb::math::Vec3 dir = q.rotate({1.0f, 0.0f, 0.0f});
            const auto hit = cw.raycast({mt.position.x, mt.position.y + 150.0f, mt.position.z},
                                        {0.0f, -1.0f, 0.0f}, 300.0f);
            const float floor_y = hit.has_value() ? hit->point.y : mt.position.y;
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(
                b, {mt.position.x - dir.x * 160.0f, floor_y + b.radius + 0.5f, mt.position.z - dir.z * 160.0f});
            b.velocity = dir * 3.5f;
            b.on_ground = true;
            bool snapped = false;
            for (int t = 0; t < 200; ++t) {
                dw.step_kinematics_pre_physics();
                std::vector<hb::physics::DynamicColliderInstance> dcs;
                dw.collect_colliders(dcs);
                hb::physics::BallPhysics::apply_force_v2(b, dir, 1.0f);
                hb::physics::BallPhysics::step_fixed(b, cw, nullptr, dcs);
                int32_t bonus = 0;
                dw.step_interactions_post_physics(b, cw, bonus, nullptr);
                if (b.needs_respawn && dw.entities()[i].sub_state == 1) {
                    snapped = true;
                    break;
                }
            }
            EXPECT_TRUE(snapped);
        }
    }

    // 5. Real Level3.MESHWORLD (Race 4 Dizzy): all 3 Tippers MUST keep original green intact
    if (fs::exists(levels_dir / "Level3.MESHWORLD")) {
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(
            (levels_dir / "Level3.MESHWORLD").string());
        EXPECT_TRUE(loaded.ok);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(loaded.world, "Level3");
        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        size_t tipper_count = 0;
        for (const auto& it : items) {
            if (it.asset_path.find("Level3-Tipper") != std::string::npos) {
                ++tipper_count;
                EXPECT_TRUE(!it.use_theme_recolor);
                EXPECT_TRUE(it.override_texture.empty());
            }
        }
        EXPECT_TRUE(tipper_count == 3);
    }
#endif
}

void test_race15_horizontal_gears_and_yellow_arrow_biggear() {
    constexpr float kHalfPi = hb::math::kPi * 0.5f;
    auto project_ndc = [](const hb::math::Mat4& vp, const hb::math::Vec3& p) -> hb::math::Vec3 {
        const float x = vp.m[0] * p.x + vp.m[4] * p.y + vp.m[8] * p.z + vp.m[12];
        const float y = vp.m[1] * p.x + vp.m[5] * p.y + vp.m[9] * p.z + vp.m[13];
        const float z = vp.m[2] * p.x + vp.m[6] * p.y + vp.m[10] * p.z + vp.m[14];
        const float w = vp.m[3] * p.x + vp.m[7] * p.y + vp.m[11] * p.z + vp.m[15];
        return {x / w, y / w, z / w};
    };
    auto screen_spin_cross2d = [&](const hb::math::Mat4& vp, const hb::game::DynamicEntity& e) -> float {
        const hb::math::Vec3 axle = hb::game::DynamicWorld::gear_axle_world_dir(e);
        const float delta = e.param_speed * e.direction_sign;
        const hb::math::Vec3 r0{100.0f, 0.0f, 0.0f};
        const hb::math::Vec3 r1 = hb::math::Quat::from_axis_angle(axle, delta).rotate(r0);
        const hb::math::Vec3 c = project_ndc(vp, e.position);
        const hb::math::Vec3 s0 = project_ndc(vp, e.position + r0);
        const hb::math::Vec3 s1 = project_ndc(vp, e.position + r1);
        // In screen NDC (+X right, +Y up): < 0 is CW, > 0 is CCW.
        return (s0.x - c.x) * (s1.y - c.y) - (s0.y - c.y) * (s1.x - c.x);
    };

    // 1. CI-safe synthetic: +-90 deg gears lie flat, left=CW / right=CCW on screen; BIGGEAR-TOUCH stays Z-axial
    {
        hb::core::MeshWorld world;
        hb::core::RefPoint g8 = make_ref("GEAR08", 628.0f, -1142.0f, -1018.7f);
        g8.rotation = {-90.0f, -180.0f, 0.0f};
        hb::core::RefPoint g9 = make_ref("GEAR09", 378.3f, -1142.0f, -1237.9f);
        g9.rotation = {90.0f, 180.0f, 0.0f};
        hb::core::RefPoint bt = make_ref("BIGGEAR-TOUCH", 1893.9f, -2451.1f, -1530.1f);
        bt.rotation = {-105.7f, 90.0f, 0.0f};
        world.ref_points.push_back(g8);
        world.ref_points.push_back(g9);
        world.ref_points.push_back(bt);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "LevelImpossible");
        EXPECT_TRUE(dw.size() == 3);
        const auto& e8 = dw.entities()[0];
        const auto& e9 = dw.entities()[1];
        const auto& ebt = dw.entities()[2];
        EXPECT_TRUE(e8.kind == hb::game::DynamicEntityKind::Gear);
        EXPECT_TRUE(ebt.kind == hb::game::DynamicEntityKind::BigGear);

        const hb::math::Vec3 a8 = hb::game::DynamicWorld::gear_axle_world_dir(e8);
        const hb::math::Vec3 a9 = hb::game::DynamicWorld::gear_axle_world_dir(e9);
        const hb::math::Vec3 abt = hb::game::DynamicWorld::gear_axle_world_dir(ebt);
        EXPECT_TRUE(std::abs(a8.y) > 0.999f && std::abs(a9.y) > 0.999f);  // face normal vertical => lying flat
        EXPECT_TRUE(a8.dot(a9) < -0.999f);                                 // mirrored pair counter-rotates
        EXPECT_TRUE(std::abs(abt.z) > 0.999f);
        EXPECT_TRUE(ebt.scale == 1.0f);

        // Spin: gear -1.0 deg/tick (direction_sign = -1), BigGear -0.5 deg/tick (direction_sign = -1)
        for (int t = 0; t < 50; ++t) {
            dw.step_kinematics_pre_physics();
        }
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle + 50.0f * hb::game::DynamicWorld::kGearAngularSpeed) < 1e-4f);
        EXPECT_TRUE(std::abs(dw.entities()[2].anim_angle + 50.0f * hb::game::DynamicWorld::kBigGearAngularSpeed) < 1e-4f);
        EXPECT_TRUE(hb::game::DynamicWorld::kBigGearAngularSpeed < hb::game::DynamicWorld::kGearAngularSpeed);
        EXPECT_TRUE(hb::game::DynamicWorld::kBigGearAngularSpeed < 0.020f);

        // Verify top-down LH camera screen spin: Left (GEAR09) = CW, Right (GEAR08) = CCW
        hb::camera::FollowCamera cam;
        cam.set_orbit(hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad);
        cam.snap_to((e8.position + e9.position) * 0.5f);
        const auto vp = cam.view_proj_matrix(16.0f / 9.0f);
        const float omega_left = a9.y * e9.param_speed * e9.direction_sign;
        const float omega_right = a8.y * e8.param_speed * e8.direction_sign;
        EXPECT_TRUE(omega_left * omega_right < 0.0f);
        EXPECT_TRUE(project_ndc(vp, e9.position).x < 0.0f && screen_spin_cross2d(vp, e9) < 0.0f);  // Left = CW
        EXPECT_TRUE(project_ndc(vp, e8.position).x > 0.0f && screen_spin_cross2d(vp, e8) > 0.0f);  // Right = CCW

        // Axle stays on world Y while spinning; disc plane stays horizontal (local Y/Z map into XZ plane)
        const hb::math::Vec3 ax = dw.entities()[0].world_rot.rotate({1.0f, 0.0f, 0.0f});
        const hb::math::Vec3 ly = dw.entities()[0].world_rot.rotate({0.0f, 1.0f, 0.0f});
        const hb::math::Vec3 lz = dw.entities()[0].world_rot.rotate({0.0f, 0.0f, 1.0f});
        EXPECT_TRUE(std::abs(ax.y) > 0.999f && std::abs(ly.y) < 0.01f && std::abs(lz.y) < 0.01f);

        // Rendered matrix uses the same orientation: local +X (axle) -> world +-Y
        std::vector<hb::game::DynamicRenderItem> items;
        dw.collect_render_items(1.0f, items);
        EXPECT_TRUE(items.size() == 3);
        const float axle_y = std::abs(items[0].model_matrix.at(0, 1));  // at(col,row): column 0 = image of local X, row 1 = y
        EXPECT_TRUE(axle_y > 0.999f);
        (void)kHalfPi;

        dw.reset();
        EXPECT_TRUE(std::abs(dw.entities()[0].anim_angle) < 1e-6f);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (fs::exists(levels_dir / "LevelImpossible.MESHWORLD") &&
        fs::exists(levels_dir / "LevelImpossible-BigGear.MESHWORLD")) {
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(
            (levels_dir / "LevelImpossible.MESHWORLD").string());
        EXPECT_TRUE(loaded.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(loaded.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(loaded.world, "LevelImpossible");
        dw.load_prefab_colliders(levels_dir.string());

        // 2. Every rot.x = +-90 deg Gear lies flat (11 instances incl. GEAR08/GEAR09 flanking the narrow bridge)
        //    and Looper hollow drum stays CCW (direction_sign == -1.0f).
        size_t flat_count = 0;
        const hb::game::DynamicEntity* gear08 = nullptr;
        const hb::game::DynamicEntity* gear09 = nullptr;
        const hb::game::DynamicEntity* looper = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Looper) {
                looper = &e;
            }
            if (e.kind != hb::game::DynamicEntityKind::Gear &&
                e.kind != hb::game::DynamicEntityKind::BigGear) {
                continue;
            }
            if (std::abs(std::abs(e.base_rot_rad.x) - kHalfPi) < 1e-3f) {
                ++flat_count;
                EXPECT_TRUE(std::abs(hb::game::DynamicWorld::gear_axle_world_dir(e).y) > 0.999f);
            }
            if (e.name == "GEAR08") gear08 = &e;
            if (e.name == "GEAR09") gear09 = &e;
        }
        EXPECT_TRUE(flat_count == 11);
        EXPECT_TRUE(looper != nullptr && looper->direction_sign == -1.0f);
        EXPECT_TRUE(gear08 != nullptr && gear09 != nullptr);
        if (gear08 != nullptr && gear09 != nullptr) {
            const hb::math::Vec3 a8 = hb::game::DynamicWorld::gear_axle_world_dir(*gear08);
            const hb::math::Vec3 a9 = hb::game::DynamicWorld::gear_axle_world_dir(*gear09);
            EXPECT_TRUE(a8.dot(a9) < -0.999f);
            EXPECT_TRUE(gear08->position.y < -1100.0f && gear09->position.y < -1100.0f);

            // Screen-space verification: Left (GEAR09) = CW, Right (GEAR08) = CCW
            const hb::math::Vec3 mid = (gear08->position + gear09->position) * 0.5f;
            hb::camera::FollowCamera cam;
            cam.configure_for_world(loaded.world, "LevelImpossible.MESHWORLD");
            cam.snap_to(mid);
            const auto vp = cam.view_proj_matrix(16.0f / 9.0f);
            EXPECT_TRUE(project_ndc(vp, gear09->position).x < 0.0f && screen_spin_cross2d(vp, *gear09) < 0.0f);
            EXPECT_TRUE(project_ndc(vp, gear08->position).x > 0.0f && screen_spin_cross2d(vp, *gear08) > 0.0f);

            // Inner rim tangential velocities on both gears align positively with bridge travel direction
            const hb::math::Vec3 bridge_dir{0.660f, 0.0f, -0.752f};
            for (const hb::game::DynamicEntity* g : {gear08, gear09}) {
                const hb::math::Vec3 axle = hb::game::DynamicWorld::gear_axle_world_dir(*g);
                const hb::math::Vec3 r_in = hb::math::Vec3{mid.x - g->position.x, 0.0f, mid.z - g->position.z};
                const hb::math::Vec3 v_in = (axle * (g->param_speed * g->direction_sign)).cross(r_in);
                EXPECT_TRUE(v_in.dot(bridge_dir) > 0.0f);
            }

            // Narrow bridge crossing simulation between GEAR08 and GEAR09 at normal approach speed
            hb::physics::BallState bridge_ball;
            hb::physics::BallPhysics::reset(
                bridge_ball,
                {mid.x - bridge_dir.x * 160.0f, -1163.7f + hb::physics::BallState::kNormalRadius + 0.5f,
                 mid.z - bridge_dir.z * 160.0f});
            bridge_ball.velocity = bridge_dir * 4.5f;
            bool reached_end = false;
            bool bridge_finite = true;
            for (int t = 0; t < 250; ++t) {
                dw.step_kinematics_pre_physics();
                std::vector<hb::physics::DynamicColliderInstance> dcs;
                dw.collect_colliders(dcs);
                hb::physics::BallPhysics::apply_force_v2(bridge_ball, bridge_dir, 0.12f);
                hb::physics::BallPhysics::step_fixed(bridge_ball, cw, nullptr, dcs);
                int32_t bonus = 0;
                dw.step_interactions_post_physics(bridge_ball, cw, bonus, nullptr);
                bridge_finite = bridge_finite && std::isfinite(bridge_ball.position.x) &&
                                std::isfinite(bridge_ball.position.y) && std::isfinite(bridge_ball.position.z);
                if (bridge_ball.needs_respawn) {
                    break;
                }
                if ((bridge_ball.position - mid).dot(bridge_dir) >= 180.0f) {
                    reached_end = true;
                    break;
                }
            }
            EXPECT_TRUE(bridge_finite && reached_end && !bridge_ball.needs_respawn);
            dw.reset();
        }

        // 3. BIGGEAR-TOUCH triplet at the yellow arrow: full scale, Z-axial, slow spin, tiles the gap
        std::vector<size_t> touch_idx;
        for (size_t i = 0; i < dw.entities().size(); ++i) {
            if (dw.entities()[i].name == "BIGGEAR-TOUCH") {
                touch_idx.push_back(i);
            }
        }
        EXPECT_TRUE(touch_idx.size() == 3);
        dw.step_kinematics_pre_physics();
        float min_z = 1e9f;
        float max_z = -1e9f;
        for (size_t i : touch_idx) {
            const auto& e = dw.entities()[i];
            EXPECT_TRUE(e.scale == 1.0f);
            EXPECT_TRUE(std::abs(hb::game::DynamicWorld::gear_axle_world_dir(e).z) > 0.999f);
            EXPECT_TRUE(std::abs(e.anim_angle + hb::game::DynamicWorld::kBigGearAngularSpeed) < 1e-6f);
            min_z = std::min(min_z, e.position.z - 32.0f);
            max_z = std::max(max_z, e.position.z + 32.0f);
        }
        // 3 x 64-wide gears spaced ~64 apart => contiguous ~190-unit wide deck across the gap
        EXPECT_TRUE(max_z - min_z > 185.0f && max_z - min_z < 200.0f);

        // 4. Ball drives +Z from the yellow-arrow platform edge across the 3-wheel BIGGEAR-TOUCH deck:
        //    it must be carried (not instantly flung / sunk) and traverse the whole 190-unit span.
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {1890.0f, -2215.2f + hb::physics::BallState::kNormalRadius + 0.5f, -1982.0f});
        float max_speed_on_deck = 0.0f;
        bool finite_ok = true;
        bool crossed = false;
        bool respawned_before_cross = false;
        for (int t = 0; t < 400; ++t) {
            dw.step_kinematics_pre_physics();
            std::vector<hb::physics::DynamicColliderInstance> dcs;
            dw.collect_colliders(dcs);
            hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, 1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, cw, nullptr, dcs);
            int32_t bonus = 0;
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            finite_ok = finite_ok && std::isfinite(ball.position.x) && std::isfinite(ball.position.y) &&
                        std::isfinite(ball.position.z) && std::isfinite(ball.velocity.length());
            if (ball.position.z > -1626.0f) {
                max_speed_on_deck = std::max(max_speed_on_deck, ball.velocity.length());
            }
            if (ball.needs_respawn) {
                respawned_before_cross = !crossed;
                break;
            }
            if (ball.position.z > -1440.0f) {
                crossed = true;
                break;
            }
        }
        EXPECT_TRUE(finite_ok);
        EXPECT_TRUE(crossed && !respawned_before_cross);
        EXPECT_TRUE(max_speed_on_deck < 8.0f);
    }

    // 5. No SAFESPOT / START in Race 1-15 (except gravity-plane Level6) spawns high enough to shatter
    //    or even medium-slow on landing under the new 270u / 135u thresholds.
    for (const auto& entry : fs::directory_iterator(levels_dir)) {
        const std::string fn = entry.path().filename().string();
        if (fn.rfind("Level", 0) != 0 || fn.find('-') != std::string::npos ||
            fn == "Level6.MESHWORLD" || fn.find(".MESHWORLD") == std::string::npos) {
            continue;
        }
        const auto lv = hb::core::MeshWorldLoader::load_from_file(entry.path().string());
        if (!lv.ok) {
            continue;
        }
        hb::physics::CollisionWorld lcw;
        lcw.build_from_meshworld(lv.world);
        for (const auto& rp : lv.world.ref_points) {
            std::string u = rp.name;
            std::transform(u.begin(), u.end(), u.begin(),
                           [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            if (u.rfind("SAFESPOT", 0) != 0 && u.rfind("SAFEPOS", 0) != 0 && u.rfind("START", 0) != 0) {
                continue;
            }
            if (u.find("DEBUG") != std::string::npos) {
                continue;  // developer-only START-DEBUG markers (not real spawns)
            }
            const auto hit = lcw.raycast({rp.position.x, rp.position.y + 40.0f, rp.position.z},
                                         {0.0f, -1.0f, 0.0f}, 600.0f);
            if (hit.has_value()) {
                const float drop = rp.position.y - hit->point.y;
                EXPECT_TRUE(drop < hb::physics::BallState::kMediumFallHeight);
            }
        }
    }
#endif
}

void test_race15_pipe_junction_no_gear_clipping_and_drop() {
    const hb::math::Vec3 j_top{1230.4f, -1720.0f, -1827.3f};
    const hb::math::Vec3 j_drop{0.0f, -500.0f, 0.0f};
    constexpr float kProbeRadius = 60.0f;

    // 1. CI-safe synthetic: DX LH yaw negation puts BIGGEAR08/09 parallel to diagonal wall,
    //    keeping the 3-way spherical pipe junction interior completely clear.
    {
        hb::core::MeshWorld world;
        hb::core::RefPoint bg8 = make_ref("BIGGEAR08", 1043.4f, -1721.8f, -1633.4f);
        bg8.rotation = {0.0f, -45.0f, 0.0f};
        hb::core::RefPoint bg9 = make_ref("BIGGEAR09", 1043.4f, -2250.1f, -1633.4f);
        bg9.rotation = {0.0f, 135.0f, 0.0f};
        world.ref_points.push_back(bg8);
        world.ref_points.push_back(bg9);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(world, "LevelImpossible");
        EXPECT_TRUE(dw.size() == 2);

        const hb::math::Vec3 a8 = hb::game::DynamicWorld::gear_axle_world_dir(dw.entities()[0]);
        const hb::math::Vec3 a9 = hb::game::DynamicWorld::gear_axle_world_dir(dw.entities()[1]);
        EXPECT_TRUE(a8.x > 0.69f && a8.z < -0.69f && std::abs(a8.y) < 1e-3f);   // (+0.707, 0, -0.707)
        EXPECT_TRUE(a9.x < -0.69f && a9.z > 0.69f && std::abs(a9.y) < 1e-3f);   // (-0.707, 0, +0.707)
        EXPECT_TRUE(a8.dot(a9) < -0.999f);

        // Register synthetic disc box collider matching LevelImpossible-BigGear bounds [-32,32]x[-293,293]x[-293,293]
        auto disc_cw = std::make_shared<hb::physics::CollisionWorld>();
        std::vector<hb::physics::CollisionTriangle> tris;
        auto push_quad = [&](hb::math::Vec3 p0, hb::math::Vec3 p1, hb::math::Vec3 p2, hb::math::Vec3 p3) {
            hb::physics::CollisionTriangle t1;
            t1.v0 = p0;
            t1.v1 = p1;
            t1.v2 = p2;
            hb::physics::CollisionTriangle t2;
            t2.v0 = p0;
            t2.v1 = p2;
            t2.v2 = p3;
            tris.push_back(t1);
            tris.push_back(t2);
        };
        push_quad({-32.0f, -293.0f, -293.0f}, {-32.0f, 293.0f, -293.0f}, {-32.0f, 293.0f, 293.0f}, {-32.0f, -293.0f, 293.0f});
        push_quad({32.0f, -293.0f, 293.0f}, {32.0f, 293.0f, 293.0f}, {32.0f, 293.0f, -293.0f}, {32.0f, -293.0f, -293.0f});
        disc_cw->build_from_triangles(std::move(tris));
        dw.register_prefab_collider("Levels/LevelImpossible-BigGear.MESHWORLD", disc_cw);

        std::vector<hb::physics::DynamicColliderInstance> dcs;
        dw.collect_colliders(dcs);
        hb::physics::CollisionWorld empty_cw;
        const auto sweep = empty_cw.sweep_sphere_with_dynamics(j_top, j_drop, kProbeRadius, dcs, 0.0f);
        EXPECT_TRUE(!sweep.hit);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    namespace fs = std::filesystem;
    const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
    if (fs::exists(levels_dir / "LevelImpossible.MESHWORLD") &&
        fs::exists(levels_dir / "LevelImpossible-BigGear.MESHWORLD")) {
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(
            (levels_dir / "LevelImpossible.MESHWORLD").string());
        EXPECT_TRUE(loaded.ok);
        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(loaded.world);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(loaded.world, "LevelImpossible");
        dw.load_prefab_colliders(levels_dir.string());

        const hb::game::DynamicEntity* bg8 = nullptr;
        const hb::game::DynamicEntity* bg9 = nullptr;
        for (const auto& e : dw.entities()) {
            if (e.name == "BIGGEAR08") bg8 = &e;
            if (e.name == "BIGGEAR09") bg9 = &e;
        }
        EXPECT_TRUE(bg8 != nullptr && bg9 != nullptr);
        if (bg8 != nullptr && bg9 != nullptr) {
            const hb::math::Vec3 a8 = hb::game::DynamicWorld::gear_axle_world_dir(*bg8);
            const hb::math::Vec3 a9 = hb::game::DynamicWorld::gear_axle_world_dir(*bg9);
            EXPECT_TRUE(a8.x > 0.69f && a8.z < -0.69f && std::abs(a8.y) < 1e-2f);
            EXPECT_TRUE(a9.x < -0.69f && a9.z > 0.69f && std::abs(a9.y) < 1e-2f);
        }

        // 2. Across rotation phases t=0,90,180,270, NO Gear/BigGear intersects the downward pipe interior
        hb::physics::CollisionWorld empty_cw;
        for (int phase = 0; phase < 4; ++phase) {
            std::vector<hb::physics::DynamicColliderInstance> dcs;
            dw.collect_colliders(dcs);
            const auto sweep = empty_cw.sweep_sphere_with_dynamics(j_top, j_drop, kProbeRadius, dcs, 0.0f);
            EXPECT_TRUE(!sweep.hit);
            for (int k = 0; k < 90; ++k) {
                dw.step_kinematics_pre_physics();
            }
        }

        // 3. Full physics drop from BOTH left (G44) and right (G91) incoming pipes with live rotating gears
        struct PipeEntry {
            hb::math::Vec3 pos;
            hb::math::Vec3 vel;
        };
        const PipeEntry entries[] = {
            {{780.0f, -1240.0f, -1740.0f}, {2.0f, -1.0f, -0.5f}},
            {{1175.0f, -1260.0f, -1350.0f}, {0.5f, -1.0f, -2.0f}},
        };
        for (const auto& entry : entries) {
            dw.reset();
            hb::physics::BallState b;
            hb::physics::BallPhysics::reset(b, entry.pos);
            b.velocity = entry.vel;
            float min_y = b.position.y;
            bool hit_popout = false;
            bool hit_dyn = false;
            for (int t = 0; t < 400; ++t) {
                dw.step_kinematics_pre_physics();
                std::vector<hb::physics::DynamicColliderInstance> dcs;
                dw.collect_colliders(dcs);
                std::vector<hb::physics::PhysicsEvent> pevs;
                hb::physics::BallPhysics::step_fixed(b, cw, &pevs, dcs);
                min_y = std::min(min_y, b.position.y);
                for (const auto& ev : pevs) {
                    if (ev.detail == "DYNAMIC_SURFACE") hit_dyn = true;
                    if (ev.trigger == hb::physics::TriggerKind::PopOut) hit_popout = true;
                }
                if (b.needs_respawn) {
                    break;
                }
            }
            EXPECT_TRUE(min_y < -2300.0f);
            EXPECT_TRUE(hit_popout);
            EXPECT_TRUE(!hit_dyn);
            EXPECT_TRUE(!b.needs_respawn);
        }
    }
#endif
}

void test_subframe_interpolation_and_fluid_obstacle_motion() {
    auto mat_pos = [](const hb::math::Mat4& m) -> hb::math::Vec3 {
        return {m.at(3, 0), m.at(3, 1), m.at(3, 2)};
    };
    auto mat_col_len = [](const hb::math::Mat4& m, size_t col) -> float {
        const float x = m.at(col, 0);
        const float y = m.at(col, 1);
        const float z = m.at(col, 2);
        return std::sqrt(x * x + y * y + z * z);
    };
    auto mat_all_finite = [](const hb::math::Mat4& m) -> bool {
        for (float v : m.m) {
            if (!std::isfinite(v)) return false;
        }
        return true;
    };

    // 1. Quat::slerp: endpoints, midpoint, antipodal shortest-path, and identical-quat NaN safety
    {
        const hb::math::Quat q0 = hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, 0.0f);
        const hb::math::Quat q90 = hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, hb::math::kPi * 0.5f);
        const hb::math::Quat q90_neg{-q90.w, -q90.x, -q90.y, -q90.z};
        const hb::math::Quat q45 = hb::math::Quat::from_axis_angle({0.0f, 1.0f, 0.0f}, hb::math::kPi * 0.25f);

        const hb::math::Quat s0 = hb::math::Quat::slerp(q0, q90, 0.0f);
        const hb::math::Quat s1 = hb::math::Quat::slerp(q0, q90, 1.0f);
        const hb::math::Quat smid = hb::math::Quat::slerp(q0, q90, 0.5f);
        const hb::math::Quat santip = hb::math::Quat::slerp(q0, q90_neg, 0.5f);
        const hb::math::Quat ssame = hb::math::Quat::slerp(q90, q90, 0.5f);

        EXPECT_TRUE(std::abs(s0.dot(q0)) > 0.9999f);
        EXPECT_TRUE(std::abs(s1.dot(q90)) > 0.9999f);
        EXPECT_TRUE(std::abs(smid.dot(q45)) > 0.9999f);
        // Antipodal negated quaternion MUST still take shortest 45-deg path, never spinning >180 deg
        EXPECT_TRUE(std::abs(santip.dot(q45)) > 0.9999f);
        EXPECT_TRUE(std::isfinite(ssame.w) && std::isfinite(ssame.x) &&
                    std::isfinite(ssame.y) && std::isfinite(ssame.z));
        EXPECT_TRUE(std::abs(ssame.dot(q90)) > 0.9999f);
    }

    // 2. Sub-frame interpolation across alpha = 0.0, 0.5, 1.0 (positions, slerp rotations, sub-parts, scales, wrap)
    {
        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("LIFTER", 0.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("NEONPLATFORM", 200.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("FAN", 400.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("MOUSETRAP", 600.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("GEAR", 800.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("TARBUBBLE", 1000.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("BELL", 1200.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("BLOCKDAWG1", 1400.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("BONK", 1600.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("WOBBLY1", 1800.0f, 0.0f, 0.0f));

        hb::core::Spline dp;
        dp.name = "DAWGPATH1";
        dp.points = {
            {1400.0f, 0.0f, 0.0f},
            {1400.0f, 0.0f, -150.0f},
            {1550.0f, 0.0f, -200.0f},
        };
        mw.splines.push_back(dp);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level8");
        dw.set_bonk_ambush_trigger({1550.0f, -50.0f, -50.0f}, {1650.0f, 100.0f, 50.0f});

        // Put Lifter inside its rise phase and NeonPlatform descending
        for (int t = 0; t < 200; ++t) {
            dw.step_idle();
        }
        for (auto& e : dw.entities_mut()) {
            if (e.kind == hb::game::DynamicEntityKind::NeonPlatform) {
                e.sub_state = 1;
                e.aux_pos.y = -380.0f;
            } else if (e.kind == hb::game::DynamicEntityKind::MouseTrap) {
                e.sub_state = 1;
                e.state_ticks = 2;
            } else if (e.kind == hb::game::DynamicEntityKind::Wobbly) {
                e.ang_vel_primary = 0.015f;
            }
        }
        // Trigger Bell cosmetic recoil FX (purely visual)
        hb::physics::CollisionWorld empty_cw;
        hb::physics::BallState bell_ball;
        hb::physics::BallPhysics::reset(bell_ball, {1200.0f, 0.0f, 0.0f});
        int32_t bonus = 0;
        dw.step_fixed(bell_ball, empty_cw, bonus, nullptr);

        // Step once more so prev != curr across all active moving obstacles
        dw.step_idle();

        std::vector<hb::game::DynamicRenderItem> i0, i5, i1;
        dw.collect_render_items(0.0f, i0);
        dw.collect_render_items(0.5f, i5);
        dw.collect_render_items(1.0f, i1);
        EXPECT_TRUE(i0.size() == i5.size() && i5.size() == i1.size());

        auto find_item = [](const std::vector<hb::game::DynamicRenderItem>& list,
                            const std::string& asset) -> const hb::game::DynamicRenderItem* {
            for (const auto& it : list) {
                if (it.asset_path == asset) return &it;
            }
            return nullptr;
        };

        // Check Lifter, NeonPlatform, BlockDawg translation midpoint
        for (const char* asset : {"Levels/LevelUp-Lifter.MESHWORLD",
                                  "Levels/LevelDark-NeonPlatform.MESHWORLD",
                                  "Levels/Level8-BlockDawg1.MESHWORLD"}) {
            const auto* a = find_item(i0, asset);
            const auto* m = find_item(i5, asset);
            const auto* b = find_item(i1, asset);
            EXPECT_TRUE(a != nullptr && m != nullptr && b != nullptr);
            if (a && m && b) {
                const hb::math::Vec3 p0 = mat_pos(a->model_matrix);
                const hb::math::Vec3 pm = mat_pos(m->model_matrix);
                const hb::math::Vec3 p1 = mat_pos(b->model_matrix);
                EXPECT_TRUE((p1 - p0).length() > 0.05f);
                const hb::math::Vec3 expected_mid = (p0 + p1) * 0.5f;
                EXPECT_TRUE((pm - expected_mid).length() < 1e-3f);
            }
        }

        // Check Fan blades & MouseTrap bar sub-part slerp interpolation (midpoint strictly between 0 and 1)
        for (const char* sub : {"Meshes/Fanblades.MESH", "Levels/MouseTrap.MESHWORLD#bar"}) {
            const auto* a = find_item(i0, sub);
            const auto* m = find_item(i5, sub);
            const auto* b = find_item(i1, sub);
            EXPECT_TRUE(a != nullptr && m != nullptr && b != nullptr);
            if (a && m && b) {
                const hb::math::Vec3 u0{a->model_matrix.at(1, 0), a->model_matrix.at(1, 1), a->model_matrix.at(1, 2)};
                const hb::math::Vec3 um{m->model_matrix.at(1, 0), m->model_matrix.at(1, 1), m->model_matrix.at(1, 2)};
                const hb::math::Vec3 u1{b->model_matrix.at(1, 0), b->model_matrix.at(1, 1), b->model_matrix.at(1, 2)};
                EXPECT_TRUE(u0.dot(u1) < 0.9999f);
                EXPECT_TRUE(std::abs(um.dot(u0) - um.dot(u1)) < 1e-3f);
            }
        }

        // Check TarBubble scale interpolation & Bell cosmetic recoil scale > 1.0
        {
            const auto* t0 = find_item(i0, "Meshes/TarBubble.MESH");
            const auto* tm = find_item(i5, "Meshes/TarBubble.MESH");
            const auto* t1 = find_item(i1, "Meshes/TarBubble.MESH");
            EXPECT_TRUE(t0 && tm && t1);
            if (t0 && tm && t1) {
                const float s0 = mat_col_len(t0->model_matrix, 0);
                const float sm = mat_col_len(tm->model_matrix, 0);
                const float s1 = mat_col_len(t1->model_matrix, 0);
                EXPECT_TRUE(std::abs(s1 - s0) > 1e-5f);
                EXPECT_TRUE(std::abs(sm - (s0 + s1) * 0.5f) < 1e-4f);
            }
            const auto* bell_m = find_item(i5, "Meshes/Bell.MESH");
            EXPECT_TRUE(bell_m != nullptr && mat_col_len(bell_m->model_matrix, 0) > 1.01f);
        }

        // Check Gear wrap-safe continuity across 200*pi boundary
        for (auto& e : dw.entities_mut()) {
            if (e.kind == hb::game::DynamicEntityKind::Gear) {
                e.anim_angle = hb::math::kPi * 200.0f - 0.005f;
                e.prev_anim_angle = e.anim_angle;
                break;
            }
        }
        dw.step_idle();
        for (const auto& e : dw.entities()) {
            if (e.kind == hb::game::DynamicEntityKind::Gear) {
                EXPECT_TRUE(std::abs(e.anim_angle - e.prev_anim_angle) < 0.05f);
                break;
            }
        }

        // Check Bonk ambush reveal syncs prev == curr (no ghosting streak on frame 1)
        hb::physics::BallState reveal_ball;
        hb::physics::BallPhysics::reset(reveal_ball, {1600.0f, 20.0f, 0.0f});
        dw.step_interactions_post_physics(reveal_ball, empty_cw, bonus, nullptr);
        std::vector<hb::game::DynamicRenderItem> r0, r1;
        dw.collect_render_items(0.0f, r0);
        dw.collect_render_items(1.0f, r1);
        const auto* bonk0 = find_item(r0, "Levels/Level5-Bonk.MESHWORLD");
        const auto* bonk1 = find_item(r1, "Levels/Level5-Bonk.MESHWORLD");
        EXPECT_TRUE(bonk0 != nullptr && bonk1 != nullptr);
        if (bonk0 && bonk1) {
            EXPECT_TRUE((mat_pos(bonk0->model_matrix) - mat_pos(bonk1->model_matrix)).length() < 1e-4f);
            EXPECT_TRUE(std::abs(bonk0->model_matrix.at(1, 1) - bonk1->model_matrix.at(1, 1)) < 1e-4f);
        }

        // Check reset() syncs prev == curr identically across all visible entities
        dw.reset();
        r0.clear();
        r1.clear();
        dw.collect_render_items(0.0f, r0);
        dw.collect_render_items(1.0f, r1);
        EXPECT_TRUE(r0.size() == r1.size());
        for (size_t i = 0; i < r0.size(); ++i) {
            for (size_t k = 0; k < 16; ++k) {
                EXPECT_TRUE(std::abs(r0[i].model_matrix.m[k] - r1[i].model_matrix.m[k]) < 1e-4f);
            }
        }
    }

    // 3. Motion smoothness & continuity (no sudden jumps; continuous sawblade spin; BlockDawg dwell; Bonk/MouseTrap settle)
    {
        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("SAWBLADE1", 0.0f, 50.0f, 0.0f));
        mw.ref_points.push_back(make_ref("SAW", 200.0f, 54.0f, 0.0f));
        mw.ref_points.push_back(make_ref("BLOCKDAWG1", 400.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("BONK", 800.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("MOUSETRAP", 1000.0f, 0.0f, 0.0f));

        hb::core::Spline saw_sp;
        saw_sp.name = "SawPath";
        saw_sp.points = {{200.0f, 0.0f, 0.0f}, {200.0f, 0.0f, -100.0f}, {280.0f, 0.0f, -180.0f}};
        mw.splines.push_back(saw_sp);

        hb::core::Spline dawg_sp;
        dawg_sp.name = "DAWGPATH1";
        dawg_sp.points = {{400.0f, 0.0f, 0.0f}, {400.0f, 0.0f, -160.0f}, {560.0f, 0.0f, -160.0f}};
        mw.splines.push_back(dawg_sp);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level8");
        dw.entities_mut()[4].sub_state = 1;  // trigger MouseTrap cycle

        float prev_blade = dw.entities()[0].anim_angle;
        int dawg_dwell_ticks = 0;
        bool saw_bonk_settle = false;
        bool saw_trap_settle = false;
        for (int t = 0; t < 400; ++t) {
            dw.step_idle();
            const auto& sb = dw.entities()[0];
            const auto& hs = dw.entities()[1];
            const auto& bd = dw.entities()[2];
            const auto& bk = dw.entities()[3];
            const auto& mt = dw.entities()[4];

            // Sawblade spins strictly continuously without stalling or jumping backward
            const float d_blade = sb.anim_angle - prev_blade;
            EXPECT_TRUE(d_blade > 0.15f && d_blade < 0.30f);
            prev_blade = sb.anim_angle;

            // Handsaw curved spline motion & yaw follow are smooth with no teleports
            EXPECT_TRUE((hs.position - hs.prev_position).length() < 12.0f);
            EXPECT_TRUE(std::abs(hs.anim_angle - hs.prev_anim_angle) < 0.35f);

            // BlockDawg moves smoothly & pauses cleanly at endpoints (dwell)
            EXPECT_TRUE((bd.position - bd.prev_position).length() < 8.0f);
            if ((bd.position - bd.prev_position).length() < 1e-4f) {
                ++dawg_dwell_ticks;
            }

            // Bonk weighted angle continuity & damped floor settle bounce
            EXPECT_TRUE(std::abs(bk.anim_angle - bk.prev_anim_angle) < 0.25f);
            if (bk.sub_state == 3 && bk.state_ticks > 0 && bk.state_ticks < 16 && bk.anim_angle > -0.049f) {
                saw_bonk_settle = true;
            }

            // MouseTrap spring overshoot/settle during early hold phase
            if (mt.sub_state == 2 && mt.state_ticks > 0 && mt.state_ticks < 20 &&
                std::abs(mt.anim_angle - hb::math::kPi) > 1e-3f) {
                saw_trap_settle = true;
            }
        }
        EXPECT_TRUE(dawg_dwell_ticks >= hb::game::DynamicWorld::kBlockDawgEndDwellTicks);
        EXPECT_TRUE(saw_bonk_settle);
        EXPECT_TRUE(saw_trap_settle);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 4. Real-asset smoke check across obstacle-heavy levels (finite matrices at alpha 0.0/0.5/1.0)
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const char* stems[] = {"Level5", "Level8", "LevelDark", "Level7", "Level9", "Level10", "LevelImpossible"};
        std::vector<hb::game::DynamicRenderItem> items;
        for (const char* stem : stems) {
            const fs::path p = levels_dir / (std::string(stem) + ".MESHWORLD");
            if (!fs::exists(p)) continue;
            const auto loaded = hb::core::MeshWorldLoader::load_from_file(p.string());
            EXPECT_TRUE(loaded.ok);
            if (!loaded.ok) continue;
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(loaded.world, stem);
            for (int t = 0; t < 40; ++t) {
                dw.step_idle();
            }
            for (float a : {0.0f, 0.5f, 1.0f}) {
                items.clear();
                dw.collect_render_items(a, items);
                for (const auto& it : items) {
                    EXPECT_TRUE(mat_all_finite(it.model_matrix));
                }
            }
        }
    }
#endif
}

void test_race8_sawblade_sweep_orientation_and_shatter() {
    auto mat_pos = [](const hb::math::Mat4& m) -> hb::math::Vec3 {
        return {m.at(3, 0), m.at(3, 1), m.at(3, 2)};
    };
    auto mat_all_finite = [](const hb::math::Mat4& m) -> bool {
        for (float v : m.m) {
            if (!std::isfinite(v)) return false;
        }
        return true;
    };

    // 1. CI-safe synthetic: SAWBLADE1 (CP C, -Z) & SAWBLADE2 (CP D, rot.z=NaN, +X)
    {
        hb::core::MeshWorld mw;
        hb::core::RefPoint s1 = make_ref("SAWBLADE1", 3898.0f, -1765.0f, -1764.5f, 90.0f, 90.0f, 0.0f);
        hb::core::RefPoint s2 = make_ref("SAWBLADE2", 3724.5f, -1765.0f, -2899.0f, -180.0f, 0.0f,
                                         std::numeric_limits<float>::quiet_NaN());
        mw.ref_points.push_back(s1);
        mw.ref_points.push_back(s2);
        mw.ref_points.push_back(make_ref("SAW1-BREAK", 3863.0f, -1857.0f, -2445.0f));
        mw.ref_points.push_back(make_ref("SAW2-BREAK", 4383.0f, -1833.0f, -2898.5f));
        mw.ref_points.push_back(make_ref("BRIDGE1(NEG)", 3853.15f, -1851.05f, -2129.96f));
        mw.ref_points.push_back(make_ref("BRIDGE1(POS)", 3943.40f, -1851.05f, -2129.96f));
        hb::core::RefPoint b2p = make_ref("BRIDGE2(POS)", 4078.77f, -1851.05f, -2851.96f);
        hb::core::RefPoint b2n = make_ref("BRIDGE2(NEG)", 4078.77f, -1851.05f, -2942.21f);
        b2p.rotation = {0.0f, 90.0f, 0.0f};
        b2n.rotation = {0.0f, 90.0f, 0.0f};
        mw.ref_points.push_back(b2p);
        mw.ref_points.push_back(b2n);

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level5");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Sawblade) == 2);

        const auto& sb1 = dw.entities()[0];
        const auto& sb2 = dw.entities()[1];
        EXPECT_TRUE(sb1.bridge_pair_id == 1 && sb2.bridge_pair_id == 2);
        // Orientation: SAWBLADE1 slices along -Z (axle +X), SAWBLADE2 slices along +X (axle -Z)
        EXPECT_TRUE(sb1.aux_dir.z < -0.99f && std::abs(sb1.aux_dir.x) < 1e-4f);
        EXPECT_TRUE(sb2.aux_dir.x > 0.99f && std::abs(sb2.aux_dir.z) < 1e-4f);
        const hb::math::Vec3 ax1 = sb1.world_rot.rotate({1.0f, 0.0f, 0.0f});
        const hb::math::Vec3 ax2 = sb2.world_rot.rotate({1.0f, 0.0f, 0.0f});
        EXPECT_TRUE(std::abs(ax1.x) > 0.99f && std::abs(ax2.z) > 0.99f);

        // Patrol sweep: both sawblades translate smoothly back-and-forth with continuous spin & dwell
        float min_z1 = sb1.position.z, max_z1 = sb1.position.z;
        float min_x2 = sb2.position.x, max_x2 = sb2.position.x;
        float prev_a1 = sb1.anim_angle, prev_a2 = sb2.anim_angle;
        int dwell1 = 0;
        for (int t = 0; t < 400; ++t) {
            dw.step_idle();
            min_z1 = std::min(min_z1, sb1.position.z);
            max_z1 = std::max(max_z1, sb1.position.z);
            min_x2 = std::min(min_x2, sb2.position.x);
            max_x2 = std::max(max_x2, sb2.position.x);
            EXPECT_TRUE((sb1.position - sb1.prev_position).length() < 10.0f);
            EXPECT_TRUE((sb2.position - sb2.prev_position).length() < 10.0f);
            EXPECT_TRUE(sb1.anim_angle - prev_a1 > 0.15f);
            EXPECT_TRUE(sb2.anim_angle - prev_a2 > 0.15f);
            prev_a1 = sb1.anim_angle;
            prev_a2 = sb2.anim_angle;
            if ((sb1.position - sb1.prev_position).length() < 1e-4f) {
                ++dwell1;
            }
        }
        EXPECT_TRUE((max_z1 - min_z1) > 300.0f);
        EXPECT_TRUE((max_x2 - min_x2) > 300.0f);
        EXPECT_TRUE(dwell1 >= hb::game::DynamicWorld::kSawbladeEndDwellTicks);

        // Sub-frame interpolation check at alpha = 0.0, 0.5, 1.0
        std::vector<hb::game::DynamicRenderItem> i0, i5, i1;
        dw.collect_render_items(0.0f, i0);
        dw.collect_render_items(0.5f, i5);
        dw.collect_render_items(1.0f, i1);
        for (size_t k = 0; k < 2; ++k) {
            EXPECT_TRUE(mat_all_finite(i0[k].model_matrix) &&
                        mat_all_finite(i5[k].model_matrix) &&
                        mat_all_finite(i1[k].model_matrix));
            const hb::math::Vec3 p0 = mat_pos(i0[k].model_matrix);
            const hb::math::Vec3 pm = mat_pos(i5[k].model_matrix);
            const hb::math::Vec3 p1 = mat_pos(i1[k].model_matrix);
            EXPECT_TRUE((pm - (p0 + p1) * 0.5f).length() < 1.5f);
        }

        // Thin oriented disc hitbox: lateral miss (>50u sideways) vs direct hit triggers shatter + SawCut
        hb::physics::CollisionWorld empty_cw;
        hb::physics::BallState ball;
        int32_t bonus = 0;
        std::vector<hb::game::GameEvent> evs;
        hb::physics::BallPhysics::reset(ball, sb1.position + hb::math::Vec3{60.0f, -68.0f, 0.0f});
        dw.step_interactions_post_physics(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(!ball.needs_respawn && !ball.death_pending);

        hb::physics::BallPhysics::reset(ball, sb1.position + hb::math::Vec3{0.0f, -68.0f, 0.0f});
        evs.clear();
        dw.step_interactions_post_physics(ball, empty_cw, bonus, &evs);
        bool saw_cut = false, saw_shatter = false;
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "SawCut") saw_cut = true;
            if (ev.kind == hb::game::GameEvent::Kind::Shatter) saw_shatter = true;
        }
        EXPECT_TRUE(saw_cut && saw_shatter && ball.needs_respawn && ball.death_pending &&
                    ball.shatter_hold_ticks == hb::physics::BallState::kShatterHoldTicks);

        // Trigger BRIDGE1 -> SAWBLADE1 surges smoothly across entire bridge with ZERO discontinuity
        hb::physics::BallPhysics::reset(ball, {3898.3f, -1807.0f, -2146.0f});
        evs.clear();
        dw.step_interactions_post_physics(ball, empty_cw, bonus, &evs);
        EXPECT_TRUE(sb1.sub_state == 1);
        bool saw_speedy = false;
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "sawspeedy") saw_speedy = true;
        }
        EXPECT_TRUE(saw_speedy);
        for (int t = 0; t < 150; ++t) {
            dw.step_kinematics_pre_physics();
            EXPECT_TRUE((sb1.position - sb1.prev_position).length() < 25.0f);
        }
        EXPECT_TRUE(sb1.sub_state == 2);
        EXPECT_TRUE((sb1.home_pos.z - sb1.position.z) > 650.0f);

        // Reset restores both sawblades cleanly with prev == curr
        dw.reset_ball_interactions();
        EXPECT_TRUE(sb1.sub_state == 0 && (sb1.position - sb1.home_pos).length() < 1e-4f &&
                    (sb1.prev_position - sb1.position).length() < 1e-4f);
        EXPECT_TRUE(sb2.sub_state == 0 && (sb2.position - sb2.home_pos).length() < 1e-4f &&
                    (sb2.prev_position - sb2.position).length() < 1e-4f);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real Level5.MESHWORLD (Race 8: EXPERT RACE) verification
    {
        namespace fs = std::filesystem;
        const fs::path l5_path = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels" / "Level5.MESHWORLD";
        if (fs::exists(l5_path)) {
            const auto loaded = hb::core::MeshWorldLoader::load_from_file(l5_path.string());
            EXPECT_TRUE(loaded.ok);
            hb::physics::CollisionWorld cw;
            cw.build_from_meshworld(loaded.world);
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(loaded.world, "Level5");
            dw.load_prefab_colliders((fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels").string());

            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Sawblade) == 2);
            const hb::game::DynamicEntity* sb1 = nullptr;
            const hb::game::DynamicEntity* sb2 = nullptr;
            for (const auto& e : dw.entities()) {
                if (e.kind == hb::game::DynamicEntityKind::Sawblade) {
                    if (e.bridge_pair_id == 1) sb1 = &e;
                    if (e.bridge_pair_id == 2) sb2 = &e;
                }
            }
            EXPECT_TRUE(sb1 != nullptr && sb2 != nullptr);
            if (sb1 && sb2) {
                float min_z1 = sb1->position.z, max_z1 = sb1->position.z;
                float min_x2 = sb2->position.x, max_x2 = sb2->position.x;
                hb::physics::BallState sc_ball, sd_ball;
                hb::physics::BallPhysics::reset(sc_ball, {4032.6f, -1833.0f + 26.5f, -2083.8f});
                hb::physics::BallPhysics::reset(sd_ball, {4034.9f, -1833.0f + 26.5f, -2715.3f});
                int32_t bonus = 0;
                for (int t = 0; t < 350; ++t) {
                    dw.step_kinematics_pre_physics();
                    min_z1 = std::min(min_z1, sb1->position.z);
                    max_z1 = std::max(max_z1, sb1->position.z);
                    min_x2 = std::min(min_x2, sb2->position.x);
                    max_x2 = std::max(max_x2, sb2->position.x);
                    EXPECT_TRUE(!hb::game::DynamicWorld::sawblade_disc_hits_sphere(*sb1, sc_ball.position, sc_ball.radius));
                    EXPECT_TRUE(!hb::game::DynamicWorld::sawblade_disc_hits_sphere(*sb2, sd_ball.position, sd_ball.radius));
                    dw.step_interactions_post_physics(sc_ball, cw, bonus, nullptr);
                    dw.step_interactions_post_physics(sd_ball, cw, bonus, nullptr);
                }
                // Both sawblades sweep cleanly across their warning platforms
                EXPECT_TRUE((max_z1 - min_z1) > 300.0f);
                EXPECT_TRUE((max_x2 - min_x2) > 300.0f);
                EXPECT_TRUE(!sc_ball.needs_respawn && !sd_ball.needs_respawn);

                // Direct contact with moving SAWBLADE2 shatters ball cleanly
                hb::physics::BallState hit_ball;
                hb::physics::BallPhysics::reset(hit_ball, sb2->position + hb::math::Vec3{0.0f, -68.0f, 0.0f});
                dw.step_interactions_post_physics(hit_ball, cw, bonus, nullptr);
                EXPECT_TRUE(hit_ball.needs_respawn && hit_ball.death_pending);
            }
        }
    }
#endif
}

void test_race15_cpa_curved_track_adhesion_and_dropoff() {
    auto count_curved_tris = [](const hb::physics::CollisionWorld& cw) {
        size_t count = 0;
        for (const auto& tri : cw.solid_triangles()) {
            if (tri.is_curved_adhesion) {
                ++count;
            }
        }
        return count;
    };

    // 1. CI-safe synthetic convex banked curved ridge (24 faceted triangles, void on both sides)
    {
        constexpr int kSegs = 12;
        constexpr float kRadius = 900.0f;
        constexpr float kThetaMin = -0.30f;
        constexpr float kThetaMax = 0.30f;
        constexpr float kHalfWidth = 65.0f;
        constexpr float kBankRad = 35.0f * hb::math::kDegToRad;
        const float sin_b = std::sin(kBankRad);
        const float cos_b = std::cos(kBankRad);

        auto ridge_pt = [&](int seg, float s) -> hb::math::Vec3 {
            const float u = static_cast<float>(seg) / static_cast<float>(kSegs);
            const float theta = kThetaMin + (kThetaMax - kThetaMin) * u;
            const float cx = kRadius * std::sin(theta);
            const float cy = kRadius * (std::cos(theta) - 1.0f);
            return {cx, cy - s * sin_b, s * cos_b};
        };

        std::vector<hb::physics::CollisionTriangle> tris;
        tris.reserve(kSegs * 2);
        for (int i = 0; i < kSegs; ++i) {
            const hb::math::Vec3 p00 = ridge_pt(i, -kHalfWidth);
            const hb::math::Vec3 p01 = ridge_pt(i, kHalfWidth);
            const hb::math::Vec3 p10 = ridge_pt(i + 1, -kHalfWidth);
            const hb::math::Vec3 p11 = ridge_pt(i + 1, kHalfWidth);

            hb::physics::CollisionTriangle t0;
            t0.v0 = p00;
            t0.v1 = p01;
            t0.v2 = p11;
            t0.is_curved_adhesion = true;
            tris.push_back(t0);

            hb::physics::CollisionTriangle t1;
            t1.v0 = p00;
            t1.v1 = p11;
            t1.v2 = p10;
            t1.is_curved_adhesion = true;
            tris.push_back(t1);
        }

        hb::physics::CollisionWorld cw;
        cw.build_from_triangles(std::move(tris));
        EXPECT_TRUE(count_curved_tris(cw) == 24);
        EXPECT_TRUE(cw.solid_triangles().front().normal.y > 0.7f);

        // 1a. Centerline traversal over convex banked facets stays firmly grounded without micro-hop storms
        {
            const hb::math::Vec3 start_pt = ridge_pt(1, 0.0f);
            const hb::math::Vec3 start_n = cw.solid_triangles().front().normal;
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, start_pt + start_n * (ball.radius + 0.5f));
            const hb::math::Vec3 end_pt = ridge_pt(kSegs, 0.0f);
            int total_ticks = 0;
            int grounded_ticks = 0;
            int hops = 0;
            bool was_gnd = false;
            bool started_gnd = false;
            for (int t = 0; t < 240; ++t) {
                hb::math::Vec3 to_end{end_pt.x - ball.position.x, 0.0f, end_pt.z - ball.position.z};
                if (to_end.length_sq() < 900.0f) {
                    break;
                }
                hb::physics::BallPhysics::apply_force_v2(ball, to_end.normalized(), 0.12f);
                hb::physics::BallPhysics::step_fixed(ball, cw);
                EXPECT_TRUE(is_finite_vec3(ball.position) && is_finite_vec3(ball.velocity));
                if (ball.on_ground) {
                    started_gnd = true;
                }
                if (started_gnd) {
                    ++total_ticks;
                    if (ball.on_ground) {
                        ++grounded_ticks;
                    } else if (was_gnd) {
                        ++hops;
                    }
                    was_gnd = ball.on_ground;
                }
            }
            EXPECT_TRUE(total_ticks > 60);
            EXPECT_TRUE(static_cast<float>(grounded_ticks) / static_cast<float>(std::max(total_ticks, 1)) >= 0.90f);
            EXPECT_TRUE(hops <= 1);
            EXPECT_TRUE(ball.position.x > 180.0f);
            EXPECT_TRUE(ball.on_curved_adhesion);
        }

        // 1b. Deliberate steer off the +Z side edge detaches and drops cleanly into void
        {
            const hb::math::Vec3 mid_pt = ridge_pt(kSegs / 2, 0.0f);
            const hb::math::Vec3 mid_n = cw.solid_triangles().front().normal;
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, mid_pt + mid_n * (ball.radius + 0.5f));
            for (int t = 0; t < 140; ++t) {
                hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, 1.0f}, 0.12f);
                hb::physics::BallPhysics::step_fixed(ball, cw);
                EXPECT_TRUE(is_finite_vec3(ball.position) && is_finite_vec3(ball.velocity));
            }
            EXPECT_TRUE(!ball.on_ground);
            EXPECT_TRUE(!ball.on_curved_adhesion);
            EXPECT_TRUE(ball.position.y < -120.0f);
        }

        // 1c. Zero input on ~35 deg bank still rolls gently downhill (not frozen like a magnet)
        {
            const hb::math::Vec3 mid_pt = ridge_pt(kSegs / 2, -20.0f);
            const hb::math::Vec3 mid_n = cw.solid_triangles().front().normal;
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, mid_pt + mid_n * (ball.radius + 0.5f));
            for (int t = 0; t < 10; ++t) {
                hb::physics::BallPhysics::step_fixed(ball, cw);
            }
            const hb::math::Vec3 settle_pos = ball.position;
            for (int t = 0; t < 70; ++t) {
                hb::physics::BallPhysics::step_fixed(ball, cw);
                EXPECT_TRUE(is_finite_vec3(ball.position) && is_finite_vec3(ball.velocity));
            }
            const float moved = (ball.position - settle_pos).length();
            EXPECT_TRUE(moved > 3.0f);
            EXPECT_TRUE(ball.position.z > settle_pos.z);
        }
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real asset verification: Race 15 isolation vs Race 1..14 + CP(A) traversal & edge fall-off
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path imp_path = levels_dir / "LevelImpossible.MESHWORLD";
        const fs::path up_path = levels_dir / "LevelUp.MESHWORLD";
        const fs::path l1_path = levels_dir / "Level1.MESHWORLD";
        if (fs::exists(imp_path) && fs::exists(up_path) && fs::exists(l1_path)) {
            const auto imp_mw = hb::core::MeshWorldLoader::load_from_file(imp_path.string());
            const auto up_mw = hb::core::MeshWorldLoader::load_from_file(up_path.string());
            const auto l1_mw = hb::core::MeshWorldLoader::load_from_file(l1_path.string());
            EXPECT_TRUE(imp_mw.ok && up_mw.ok && l1_mw.ok);
            if (!imp_mw.ok || !up_mw.ok || !l1_mw.ok) {
                return;
            }

            hb::physics::CollisionWorld imp_cw;
            hb::physics::CollisionWorld up_cw;
            hb::physics::CollisionWorld l1_cw;
            imp_cw.build_from_meshworld(imp_mw.world);
            up_cw.build_from_meshworld(up_mw.world);
            l1_cw.build_from_meshworld(l1_mw.world);

            EXPECT_TRUE(count_curved_tris(imp_cw) >= 50);
            EXPECT_TRUE(count_curved_tris(up_cw) == 0);
            EXPECT_TRUE(count_curved_tris(l1_cw) == 0);

            auto run_cpa_traversal = [&](float input_mag, float min_x) {
                const hb::math::Vec3 wps[] = {
                    {1915.0f, -2215.0f, -2140.0f},
                    {1965.0f, -2200.0f, -2285.0f},
                    {2050.0f, -2205.0f, -2410.0f},
                    {2160.0f, -2210.0f, -2495.0f},
                    {2285.0f, -2212.0f, -2535.0f},
                    {2460.0f, -2215.0f, -2540.0f},
                };
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(ball, {1915.0f, -2188.0f, -1960.0f});
                size_t wp = 0;
                bool entered_curve = false;
                bool was_gnd = false;
                int curve_ticks = 0;
                int curve_gnd = 0;
                int hops = 0;
                for (int t = 0; t < 280; ++t) {
                    if (ball.needs_respawn || ball.death_pending) {
                        break;
                    }
                    while (wp < 5) {
                        const float dx = wps[wp].x - ball.position.x;
                        const float dz = wps[wp].z - ball.position.z;
                        if (dx * dx + dz * dz < 65.0f * 65.0f) {
                            ++wp;
                        } else {
                            break;
                        }
                    }
                    const hb::math::Vec3 dir{
                        wps[wp].x - ball.position.x,
                        0.0f,
                        wps[wp].z - ball.position.z,
                    };
                    if (dir.length_sq() > 1e-4f) {
                        hb::physics::BallPhysics::apply_force_v2(ball, dir.normalized(), input_mag);
                    }
                    hb::physics::BallPhysics::step_fixed(ball, imp_cw);
                    EXPECT_TRUE(is_finite_vec3(ball.position) && is_finite_vec3(ball.velocity));
                    if (ball.on_curved_adhesion) {
                        entered_curve = true;
                    }
                    if (entered_curve) {
                        ++curve_ticks;
                        if (ball.on_ground) {
                            ++curve_gnd;
                        } else if (was_gnd) {
                            ++hops;
                        }
                        was_gnd = ball.on_ground;
                    }
                }
                EXPECT_TRUE(entered_curve);
                EXPECT_TRUE(!ball.death_pending && !ball.needs_respawn);
                EXPECT_TRUE(ball.position.x > min_x);
                EXPECT_TRUE(ball.position.y > -2215.0f);
                EXPECT_TRUE(curve_ticks > 60);
                EXPECT_TRUE(static_cast<float>(curve_gnd) / static_cast<float>(std::max(curve_ticks, 1)) >= 0.95f);
                EXPECT_TRUE(hops <= 1);
            };

            run_cpa_traversal(0.12f, 2250.0f);  // keyboard drive
            run_cpa_traversal(0.18f, 2400.0f);  // fast mouse drive

            auto run_edge_dropoff = [&](const hb::math::Vec3& steer_dir) {
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(ball, {2053.0f, -2170.0f, -2376.0f});
                const hb::math::Vec3 dir = steer_dir.normalized();
                for (int t = 0; t < 120; ++t) {
                    if (ball.needs_respawn) {
                        break;
                    }
                    hb::physics::BallPhysics::apply_force_v2(ball, dir, 0.12f);
                    hb::physics::BallPhysics::step_fixed(ball, imp_cw);
                    EXPECT_TRUE(is_finite_vec3(ball.position) && is_finite_vec3(ball.velocity));
                }
                EXPECT_TRUE(!ball.on_curved_adhesion);
                EXPECT_TRUE(ball.position.y < -2350.0f || ball.needs_respawn);
            };

            run_edge_dropoff({1.0f, 0.0f, 1.0f});    // inner edge
            run_edge_dropoff({-1.0f, 0.0f, -1.0f});  // outer edge
        }
    }
#endif
}

void test_eightball_respawn_protection_smooth_roll_and_rail_safety() {
    auto add_quad = [](hb::core::MeshWorld& mw, const std::string& name,
                       const hb::math::Vec3& a, const hb::math::Vec3& b,
                       const hb::math::Vec3& c, const hb::math::Vec3& d) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        const hb::math::Vec3 n = (b - a).cross(c - a).normalized({0.0f, 1.0f, 0.0f});
        for (const auto& p : {a, b, c, d}) {
            hb::core::MeshVertex v{};
            v.x = p.x; v.y = p.y; v.z = p.z;
            v.nx = n.x; v.ny = n.y; v.nz = n.z;
            mw.vertices.push_back(v);
        }
        hb::core::MeshGeom g;
        g.name = name;
        g.indices = {base, base + 1U, base + 2U, base, base + 2U, base + 3U};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    auto quat_norm = [](const hb::math::Quat& q) {
        return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    };

    // A. Anti Spawn-Camp / Respawn Grace Protection, AI-Bump LGP Lock & Reset
    {
        hb::core::MeshWorld mw;
        // Deck from X=-400..400, Z=-400..400 with void beyond
        add_quad(mw, "Deck",
                 {-400.0f, 0.0f, -400.0f}, {-400.0f, 0.0f, 400.0f},
                 {400.0f, 0.0f, 400.0f}, {400.0f, 0.0f, -400.0f});
        mw.ref_points.push_back(make_ref("SAFESPOT", 0.0f, 0.0f, -350.0f));
        mw.ref_points.push_back(make_ref("BADBALL <CHASE>250</CHASE><HOME>400</HOME>", 40.0f, 0.0f, -350.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level2");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::BadBall) == 1);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -350.0f});
        EXPECT_TRUE(hb::physics::BallPhysics::respawn_at_safespot(ball, cw));
        EXPECT_TRUE(ball.has_ai_respawn_protection());
        EXPECT_TRUE(ball.respawn_grace_ticks == hb::physics::BallState::kRespawnGraceTicks);

        // Step 180 ticks (1.0s stun + 0.8s post-stun grace) WITHOUT calling reset_ball_interactions()
        std::vector<hb::game::GameEvent> evs;
        int32_t bonus = 0;
        const hb::math::Vec3 spawn_pos = ball.position;
        for (int t = 0; t < 180; ++t) {
            evs.clear();
            dw.step_kinematics_pre_physics();
            hb::physics::BallPhysics::step_fixed(ball, cw);
            dw.step_interactions_post_physics(ball, cw, bonus, &evs);
            EXPECT_TRUE(!has_event(evs, hb::game::GameEvent::Kind::BumperHit));
            EXPECT_TRUE(!ball.death_pending && !ball.needs_respawn);
            EXPECT_TRUE(ball.position.y > -5.0f);
        }
        const float dist_after_grace_mid =
            std::hypot(dw.entities()[0].position.x - spawn_pos.x,
                       dw.entities()[0].position.z - spawn_pos.z);
        EXPECT_TRUE(dist_after_grace_mid > 115.0f);

        // Advance past respawn_grace_ticks (total > 285) then verify normal bump & LGP lock work again
        for (int t = 0; t < 120; ++t) {
            dw.step_kinematics_pre_physics();
            hb::physics::BallPhysics::step_fixed(ball, cw);
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        EXPECT_TRUE(!ball.has_ai_respawn_protection());
        const auto& bb = dw.entities()[0];
        ball.position = bb.position + hb::math::Vec3{-(ball.radius + bb.radius - 4.0f), 0.0f, 0.0f};
        ball.velocity = {1.0f, 0.0f, 0.0f};
        evs.clear();
        dw.step_interactions_post_physics(ball, cw, bonus, &evs);
        EXPECT_TRUE(has_event(evs, hb::game::GameEvent::Kind::BumperHit));
        EXPECT_TRUE(ball.ai_bump_lgp_lock_ticks > 0);

        // LGP must stay locked right after an 8-ball bump
        const hb::math::Vec3 locked_lgp = ball.last_grounded_pos;
        ball.position = {380.0f, 26.5f, -380.0f};
        ball.velocity = {};
        ball.bounce_count = 0;
        ball.impact_count = 0;
        hb::physics::BallPhysics::step_fixed(ball, cw);
        EXPECT_TRUE((ball.last_grounded_pos - locked_lgp).length() < 1e-4f);

        // reset_ball_interactions() snaps BadBall cleanly back to home_pos with prev == curr
        dw.reset_ball_interactions();
        const auto& bb_reset = dw.entities()[0];
        EXPECT_TRUE((bb_reset.position - bb_reset.home_pos).length() < 1e-4f);
        EXPECT_TRUE((bb_reset.prev_position - bb_reset.position).length() < 1e-4f);
        EXPECT_TRUE(std::abs(bb_reset.prev_world_rot.dot(bb_reset.roll_quat)) > 0.9999f);
    }

    // B. Smooth Sub-Frame Interpolation, Turn Damping, Glossy Metadata & True 3D Quaternion Roll
    {
        hb::core::MeshWorld mw;
        add_quad(mw, "Flat",
                 {-800.0f, 0.0f, -800.0f}, {-800.0f, 0.0f, 800.0f},
                 {800.0f, 0.0f, 800.0f}, {800.0f, 0.0f, -800.0f});
        mw.ref_points.push_back(make_ref("BADBALL <CHASE>500</CHASE><HOME>700</HOME>", 0.0f, 0.0f, 0.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level2");

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {260.0f, 26.5f, 0.0f});
        int32_t bonus = 0;
        float total_dist = 0.0f;
        for (int t = 0; t < 30; ++t) {
            dw.step_kinematics_pre_physics();
            const hb::math::Vec3 p_prev = dw.entities()[0].position;
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            total_dist += (dw.entities()[0].position - p_prev).length();
        }
        const auto& bb = dw.entities()[0];
        EXPECT_TRUE(total_dist > 20.0f);
        EXPECT_TRUE(std::abs(quat_norm(bb.roll_quat) - 1.0f) < 1e-3f);
        const float expected_angle = total_dist / bb.radius;
        const float actual_angle = 2.0f * std::acos(std::clamp(std::abs(bb.roll_quat.w), 0.0f, 1.0f));
        EXPECT_TRUE(std::abs(actual_angle - expected_angle) < 0.08f);

        std::vector<hb::game::DynamicRenderItem> it0, it5, it1;
        dw.collect_render_items(0.0f, it0);
        dw.collect_render_items(0.5f, it5);
        dw.collect_render_items(1.0f, it1);
        EXPECT_TRUE(it0.size() == 1 && it5.size() == 1 && it1.size() == 1);
        const hb::math::Vec3 p0{it0[0].model_matrix.at(3, 0), it0[0].model_matrix.at(3, 1), it0[0].model_matrix.at(3, 2)};
        const hb::math::Vec3 pm{it5[0].model_matrix.at(3, 0), it5[0].model_matrix.at(3, 1), it5[0].model_matrix.at(3, 2)};
        const hb::math::Vec3 p1{it1[0].model_matrix.at(3, 0), it1[0].model_matrix.at(3, 1), it1[0].model_matrix.at(3, 2)};
        EXPECT_TRUE((pm - (p0 + p1) * 0.5f).length() < 1e-3f);
        EXPECT_TRUE(is_finite_mat4(it5[0].model_matrix));
        EXPECT_TRUE(it5[0].spec_intensity >= 0.75f && it5[0].spec_power >= 48.0f);

        std::vector<hb::game::AiBallShadowSample> poses;
        dw.collect_ai_ball_poses(0.5f, poses);
        EXPECT_TRUE(poses.size() == 1);
        EXPECT_TRUE((poses[0].position - pm).length() < 1e-3f);
        EXPECT_TRUE(std::abs(poses[0].radius - bb.radius) < 1e-3f);

        // Sudden 180-degree target reversal decelerates smoothly without spike/snap or NaN
        ball.position = {-300.0f, 26.5f, 0.0f};
        for (int t = 0; t < 15; ++t) {
            const hb::math::Vec3 v_before = dw.entities()[0].velocity;
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            const hb::math::Vec3 v_after = dw.entities()[0].velocity;
            EXPECT_TRUE(is_finite_vec3(v_after));
            EXPECT_TRUE((v_after - v_before).length() < 0.8f);
        }

        // Blocked stationary against a vertical wall: roll_quat does NOT spin in place
        hb::core::MeshWorld wall_mw;
        add_quad(wall_mw, "Flat",
                 {-400.0f, 0.0f, -400.0f}, {-400.0f, 0.0f, 400.0f},
                 {400.0f, 0.0f, 400.0f}, {400.0f, 0.0f, -400.0f});
        add_quad(wall_mw, "S:Wall",
                 {36.0f, 0.0f, -200.0f}, {36.0f, 0.0f, 200.0f},
                 {36.0f, 120.0f, 200.0f}, {36.0f, 120.0f, -200.0f});
        wall_mw.ref_points.push_back(make_ref("BADBALL <CHASE>400</CHASE><HOME>500</HOME>", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld wall_cw;
        wall_cw.build_from_meshworld(wall_mw);
        hb::game::DynamicWorld wall_dw;
        wall_dw.build_from_meshworld(wall_mw, "Level2");
        hb::physics::BallPhysics::reset(ball, {180.0f, 26.5f, 0.0f});
        for (int t = 0; t < 20; ++t) {
            wall_dw.step_kinematics_pre_physics();
            wall_dw.step_interactions_post_physics(ball, wall_cw, bonus, nullptr);
        }
        const hb::math::Quat q_blocked_a = wall_dw.entities()[0].roll_quat;
        for (int t = 0; t < 15; ++t) {
            wall_dw.step_kinematics_pre_physics();
            wall_dw.step_interactions_post_physics(ball, wall_cw, bonus, nullptr);
        }
        const hb::math::Quat q_blocked_b = wall_dw.entities()[0].roll_quat;
        EXPECT_TRUE(std::abs(q_blocked_a.dot(q_blocked_b)) > 0.9995f);
    }

    // C. Rail Containment (curved ny ~ 0.48 rail) & Void Fall / Clean Respawn
    {
        // Rounded rail ramp tilted so normal.y ~ 0.48 at Z=120
        hb::core::MeshWorld rail_mw;
        add_quad(rail_mw, "Deck",
                 {-400.0f, 0.0f, -400.0f}, {-400.0f, 0.0f, 130.0f},
                 {400.0f, 0.0f, 130.0f}, {400.0f, 0.0f, -400.0f});
        add_quad(rail_mw, "CurvedRail",
                 {-400.0f, 0.0f, 120.0f}, {400.0f, 0.0f, 120.0f},
                 {400.0f, 90.0f, 169.0f}, {-400.0f, 90.0f, 169.0f});
        rail_mw.ref_points.push_back(make_ref("BADBALL <CHASE>400</CHASE><HOME>500</HOME>", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld rail_cw;
        rail_cw.build_from_meshworld(rail_mw);
        hb::game::DynamicWorld rail_dw;
        rail_dw.build_from_meshworld(rail_mw, "Level2");

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 260.0f});
        int32_t bonus = 0;
        for (int t = 0; t < 160; ++t) {
            rail_dw.step_kinematics_pre_physics();
            rail_dw.step_interactions_post_physics(ball, rail_cw, bonus, nullptr);
        }
        EXPECT_TRUE(rail_dw.entities()[0].position.z < 125.0f);
        EXPECT_TRUE(rail_dw.entities()[0].flag_up);
        EXPECT_TRUE(rail_dw.entities()[0].sub_state == 0);

        // Void fall -> hidden waiting -> clean fade-in respawn at home_pos
        hb::core::MeshWorld void_mw;
        add_quad(void_mw, "FarDeck",
                 {2000.0f, 0.0f, 2000.0f}, {2000.0f, 0.0f, 2200.0f},
                 {2200.0f, 0.0f, 2200.0f}, {2200.0f, 0.0f, 2000.0f});
        void_mw.ref_points.push_back(make_ref("BADBALL", 0.0f, 0.0f, 0.0f));
        hb::physics::CollisionWorld void_cw;
        void_cw.build_from_meshworld(void_mw);
        hb::game::DynamicWorld void_dw;
        void_dw.build_from_meshworld(void_mw, "Level2");
        hb::physics::BallPhysics::reset(ball, {2050.0f, 26.5f, 2050.0f});
        bool saw_falling = false;
        bool saw_waiting = false;
        bool saw_respawn_fade = false;
        for (int t = 0; t < 260; ++t) {
            void_dw.step_kinematics_pre_physics();
            void_dw.step_interactions_post_physics(ball, void_cw, bonus, nullptr);
            const auto& vb = void_dw.entities()[0];
            if (vb.sub_state == 1) saw_falling = true;
            if (vb.sub_state == 2) saw_waiting = true;
            if (saw_waiting && vb.sub_state == 0 && vb.ai_alpha < 0.5f) {
                saw_respawn_fade = true;
                EXPECT_TRUE((vb.position - vb.home_pos).length() < 1e-3f);
                EXPECT_TRUE((vb.prev_position - vb.home_pos).length() < 1e-3f);
                break;
            }
        }
        EXPECT_TRUE(saw_falling && saw_waiting && saw_respawn_fade);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // D. Real Level2 (Intermediate Race) & Level6 (Odd Race) safety checks
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path l2_path = levels_dir / "Level2.MESHWORLD";
        if (fs::exists(l2_path)) {
            const auto wres = hb::core::MeshWorldLoader::load_from_file(l2_path.string());
            EXPECT_TRUE(wres.ok);
            if (wres.ok) {
                hb::physics::CollisionWorld cw;
                cw.build_from_meshworld(wres.world);
                hb::game::DynamicWorld dw;
                dw.build_from_meshworld(wres.world, "Level2");
                EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::BadBall) == 1);
                const hb::math::Vec3 home = dw.entities()[0].home_pos;

                // SAFESPOTs near Level2 BadBall should be nudged off the 30u -Z cliff lip
                const float dirs[8][2] = {
                    {1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f},
                    {0.70710678f, 0.70710678f}, {-0.70710678f, 0.70710678f},
                    {0.70710678f, -0.70710678f}, {-0.70710678f, -0.70710678f},
                };
                int checked_spots = 0;
                for (const auto& sp : cw.safespots()) {
                    if ((sp.position - home).length() <= 350.0f) {
                        ++checked_spots;
                        float min_edge = 999.0f;
                        for (const auto& d : dirs) {
                            for (float sd = 15.0f; sd <= 120.0f; sd += 15.0f) {
                                const auto fh = cw.raycast(
                                    {sp.position.x + d[0] * sd, sp.position.y + 40.0f, sp.position.z + d[1] * sd},
                                    {0.0f, -1.0f, 0.0f}, 100.0f);
                                if (!fh.has_value()) {
                                    min_edge = std::min(min_edge, sd);
                                    break;
                                }
                            }
                        }
                        EXPECT_TRUE(min_edge >= 45.0f);
                    }
                }
                EXPECT_TRUE(checked_spots >= 1);

                // Driving BadBall toward purple rail / -Z edge never leaves it floating over void
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(ball, {home.x - 160.0f, home.y, home.z - 280.0f});
                int32_t bonus = 0;
                for (int t = 0; t < 200; ++t) {
                    dw.step_kinematics_pre_physics();
                    dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
                    const auto& bb = dw.entities()[0];
                    if (bb.sub_state == 0) {
                        const auto fh = cw.raycast(
                            {bb.position.x, bb.position.y + bb.radius, bb.position.z},
                            {0.0f, -1.0f, 0.0f}, bb.radius * 3.0f);
                        EXPECT_TRUE(fh.has_value());
                    }
                }
            }
        }

        const fs::path l6_path = levels_dir / "Level6.MESHWORLD";
        if (fs::exists(l6_path)) {
            const auto wres = hb::core::MeshWorldLoader::load_from_file(l6_path.string());
            EXPECT_TRUE(wres.ok);
            if (wres.ok) {
                hb::physics::CollisionWorld cw;
                cw.build_from_meshworld(wres.world);
                hb::game::DynamicWorld dw;
                dw.build_from_meshworld(wres.world, "Level6");
                // Mini BadBall near SAFESPOT(A) (67.2u away) must disengage without hitting respawning player
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(ball, {-236.73f, -1459.0f, -2328.61f});
                ball.safespot_filter = "(A";
                EXPECT_TRUE(hb::physics::BallPhysics::respawn_at_safespot(ball, cw));
                std::vector<hb::game::GameEvent> evs;
                int32_t bonus = 0;
                for (int t = 0; t < 150; ++t) {
                    evs.clear();
                    dw.step_kinematics_pre_physics();
                    hb::physics::BallPhysics::step_fixed(ball, cw);
                    dw.step_interactions_post_physics(ball, cw, bonus, &evs);
                    EXPECT_TRUE(!has_event(evs, hb::game::GameEvent::Kind::BumperHit));
                }
            }
        }
    }
#endif
}

void test_race15_looper_and_rotator_speed_tuning() {
    auto make_simple_box_cw = []() {
        auto cw = std::make_shared<hb::physics::CollisionWorld>();
        hb::physics::CollisionTriangle t0, t1;
        t0.v0 = {-50.0f, 0.0f, -50.0f};
        t0.v1 = {-50.0f, 0.0f, 50.0f};
        t0.v2 = {50.0f, 0.0f, 50.0f};
        t1.v0 = {-50.0f, 0.0f, -50.0f};
        t1.v1 = {50.0f, 0.0f, 50.0f};
        t1.v2 = {50.0f, 0.0f, -50.0f};
        cw->build_from_triangles({t0, t1});
        return cw;
    };
    auto mat_col = [](const hb::math::Mat4& m, size_t col) {
        return hb::math::Vec3{m.at(col, 0), m.at(col, 1), m.at(col, 2)};
    };
    auto vec_angle = [](const hb::math::Vec3& a, const hb::math::Vec3& b) {
        return std::acos(std::clamp(a.normalized().dot(b.normalized()), -1.0f, 1.0f));
    };

    // 1. CI-safe synthetic check of new angular speed constants, collider sync & sub-frame slerp
    {
        EXPECT_TRUE(hb::game::DynamicWorld::kImpossibleLooperAngularSpeed > 0.0065f * 1.24f &&
                    hb::game::DynamicWorld::kImpossibleLooperAngularSpeed < 0.0065f * 1.36f);
        EXPECT_TRUE(hb::game::DynamicWorld::kImpossibleRotatorAngularSpeed > 0.024f * 0.69f &&
                    hb::game::DynamicWorld::kImpossibleRotatorAngularSpeed < 0.024f * 0.81f);

        hb::core::MeshWorld mw;
        mw.ref_points.push_back(make_ref("LOOPER", 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("ROTATOR", 500.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f));

        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "LevelImpossible");
        dw.register_prefab_collider("Levels/LevelImpossible-Looper.MESHWORLD", make_simple_box_cw());
        dw.register_prefab_collider("Levels/LevelImpossible-Rotator.MESHWORLD", make_simple_box_cw());
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Looper) == 1);
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Rotator) == 1);

        const auto& looper = dw.entities()[0];
        const auto& rotator = dw.entities()[1];
        for (int t = 0; t < 50; ++t) {
            const float lp0 = looper.anim_angle;
            const float rp0 = rotator.anim_angle;
            dw.step_kinematics_pre_physics();
            EXPECT_TRUE(std::isfinite(looper.anim_angle) && std::isfinite(rotator.anim_angle));
            EXPECT_TRUE(std::abs(std::abs(looper.anim_angle - lp0) -
                                 hb::game::DynamicWorld::kImpossibleLooperAngularSpeed) < 1e-5f);
            EXPECT_TRUE(std::abs(std::abs(rotator.anim_angle - rp0) -
                                 hb::game::DynamicWorld::kImpossibleRotatorAngularSpeed) < 1e-5f);
        }

        // Collider poses match entity prev/curr world_rot identically
        std::vector<hb::physics::DynamicColliderInstance> cols;
        dw.collect_colliders(cols);
        EXPECT_TRUE(cols.size() == 2);
        EXPECT_TRUE(std::abs(cols[0].prev_rotation.dot(looper.prev_world_rot)) > 0.99999f);
        EXPECT_TRUE(std::abs(cols[0].curr_rotation.dot(looper.world_rot)) > 0.99999f);
        EXPECT_TRUE(std::abs(cols[1].prev_rotation.dot(rotator.prev_world_rot)) > 0.99999f);
        EXPECT_TRUE(std::abs(cols[1].curr_rotation.dot(rotator.world_rot)) > 0.99999f);

        // Sub-frame slerp interpolation at alpha = 0.0 / 0.5 / 1.0 lies smoothly halfway
        std::vector<hb::game::DynamicRenderItem> it0, it5, it1;
        dw.collect_render_items(0.0f, it0);
        dw.collect_render_items(0.5f, it5);
        dw.collect_render_items(1.0f, it1);
        EXPECT_TRUE(it0.size() == 2 && it5.size() == 2 && it1.size() == 2);
        for (size_t i = 0; i < 2; ++i) {
            EXPECT_TRUE(is_finite_mat4(it0[i].model_matrix) &&
                        is_finite_mat4(it5[i].model_matrix) &&
                        is_finite_mat4(it1[i].model_matrix));
        }
        const float lp_a0 = vec_angle(mat_col(it0[0].model_matrix, 1), mat_col(it5[0].model_matrix, 1));
        const float lp_a1 = vec_angle(mat_col(it5[0].model_matrix, 1), mat_col(it1[0].model_matrix, 1));
        EXPECT_TRUE(std::abs(lp_a0 - lp_a1) < 1e-4f);
        EXPECT_TRUE(std::abs(lp_a0 - hb::game::DynamicWorld::kImpossibleLooperAngularSpeed * 0.5f) < 1e-4f);

        const float rt_a0 = vec_angle(mat_col(it0[1].model_matrix, 0), mat_col(it5[1].model_matrix, 0));
        const float rt_a1 = vec_angle(mat_col(it5[1].model_matrix, 0), mat_col(it1[1].model_matrix, 0));
        EXPECT_TRUE(std::abs(rt_a0 - rt_a1) < 1e-4f);
        EXPECT_TRUE(std::abs(rt_a0 - hb::game::DynamicWorld::kImpossibleRotatorAngularSpeed * 0.5f) < 1e-4f);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real LevelImpossible.MESHWORLD verification (Looper=0.85 rad/s, Rotator=1.80 rad/s, Gears untouched)
    {
        namespace fs = std::filesystem;
        const fs::path imp_path = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels" / "LevelImpossible.MESHWORLD";
        if (fs::exists(imp_path)) {
            const auto loaded = hb::core::MeshWorldLoader::load_from_file(imp_path.string());
            EXPECT_TRUE(loaded.ok);
            if (!loaded.ok) return;
            hb::game::DynamicWorld dw;
            dw.build_from_meshworld(loaded.world, "LevelImpossible");
            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Looper) == 1);
            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::Rotator) == 1);

            std::vector<hb::math::Quat> q0(dw.size());
            for (size_t i = 0; i < dw.size(); ++i) {
                q0[i] = dw.entities()[i].world_rot;
            }
            for (int t = 0; t < 40; ++t) {
                dw.step_kinematics_pre_physics();
            }
            bool checked_looper = false;
            bool checked_rotator = false;
            bool checked_gear = false;
            bool checked_biggear = false;
            for (size_t i = 0; i < dw.size(); ++i) {
                const auto& e = dw.entities()[i];
                const float d = std::clamp(std::abs(q0[i].dot(e.world_rot)), 0.0f, 1.0f);
                const float rad_per_sec = (2.0f * std::acos(d) / 40.0f) * 100.0f;
                EXPECT_TRUE(std::isfinite(rad_per_sec));
                if (e.kind == hb::game::DynamicEntityKind::Looper) {
                    EXPECT_TRUE(std::abs(rad_per_sec - 0.85f) < 1e-3f);
                    checked_looper = true;
                } else if (e.kind == hb::game::DynamicEntityKind::Rotator) {
                    EXPECT_TRUE(std::abs(rad_per_sec - 1.80f) < 1e-3f);
                    checked_rotator = true;
                } else if (e.kind == hb::game::DynamicEntityKind::Gear && !checked_gear) {
                    EXPECT_TRUE(std::abs(rad_per_sec - (hb::math::kDegToRad * 100.0f)) < 1e-3f);
                    checked_gear = true;
                } else if (e.kind == hb::game::DynamicEntityKind::BigGear && !checked_biggear) {
                    EXPECT_TRUE(std::abs(rad_per_sec - (hb::math::kDegToRad * 50.0f)) < 1e-3f);
                    checked_biggear = true;
                }
            }
            EXPECT_TRUE(checked_looper && checked_rotator && checked_gear && checked_biggear);
        }
    }
#endif
}

void test_race9_three_pipe_chrome_balls_launch_respawn_and_grace() {
    auto add_quad = [](hb::core::MeshWorld& mw, const std::string& name,
                       const hb::math::Vec3& a, const hb::math::Vec3& b,
                       const hb::math::Vec3& c, const hb::math::Vec3& d) {
        const uint32_t base = static_cast<uint32_t>(mw.vertices.size());
        const hb::math::Vec3 n = (b - a).cross(c - a).normalized({0.0f, 1.0f, 0.0f});
        for (const auto& p : {a, b, c, d}) {
            hb::core::MeshVertex v{};
            v.x = p.x; v.y = p.y; v.z = p.z;
            v.nx = n.x; v.ny = n.y; v.nz = n.z;
            mw.vertices.push_back(v);
        }
        hb::core::MeshGeom g;
        g.name = name;
        g.indices = {base, base + 1U, base + 2U, base, base + 2U, base + 3U};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    auto quat_norm = [](const hb::math::Quat& q) {
        return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    };

    // 1. CI-safe synthetic 3-pipe arena verification
    {
        hb::core::MeshWorld mw;
        add_quad(mw, "Deck",
                 {-450.0f, 0.0f, -450.0f}, {-450.0f, 0.0f, 450.0f},
                 {450.0f, 0.0f, 450.0f}, {450.0f, 0.0f, -450.0f});
        mw.ref_points.push_back(make_ref("LAUNCH01", -200.0f, 16.0f, -150.0f));
        mw.ref_points.push_back(make_ref("LAUNCH02", -200.0f, 16.0f, 0.0f));
        mw.ref_points.push_back(make_ref("LAUNCH03", -200.0f, 16.0f, 150.0f));
        mw.ref_points.push_back(make_ref("CHROMESHADOW", 150.0f, 0.0f, 0.0f));
        mw.ref_points.push_back(make_ref("SAFESPOT", 100.0f, 0.0f, 0.0f));

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(mw, "Level6");
        EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::PipeBall) == 3);

        // Staggered launch: tick 30 only LAUNCH01 is emerging; by tick 300 all 3 landed on deck
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {2000.0f, 2000.0f, 2000.0f});
        int32_t bonus = 0;
        int launch_order[3] = {-1, -1, -1};
        int launch_seen = 0;
        for (int t = 0; t < 310; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::PipeBall) == 3);
            for (size_t i = 0; i < 3; ++i) {
                const auto& pe = dw.entities()[i];
                EXPECT_TRUE(is_finite_vec3(pe.position) && is_finite_vec3(pe.velocity));
                if (pe.sub_state == 1) {
                    bool already = false;
                    for (int k = 0; k < launch_seen; ++k) {
                        if (launch_order[k] == static_cast<int>(i)) already = true;
                    }
                    if (!already && launch_seen < 3) {
                        launch_order[launch_seen++] = static_cast<int>(i);
                    }
                }
            }
        }
        EXPECT_TRUE(launch_seen == 3);
        EXPECT_TRUE(launch_order[0] == 0 && launch_order[1] == 1 && launch_order[2] == 2);
        for (size_t i = 0; i < 3; ++i) {
            const auto& pe = dw.entities()[i];
            EXPECT_TRUE(pe.sub_state == 3 && pe.flag_up);
            EXPECT_TRUE(std::abs(pe.position.y - pe.radius) < 1.5f);
            EXPECT_TRUE(std::abs(quat_norm(pe.roll_quat) - 1.0f) < 1e-3f);
            EXPECT_TRUE(std::abs(pe.roll_quat.w - 1.0f) > 1e-3f);
        }

        // Sub-frame interpolation & shadow pose parity for all 3 active chrome balls
        std::vector<hb::game::DynamicRenderItem> it0, it5, it1;
        dw.collect_render_items(0.0f, it0);
        dw.collect_render_items(0.5f, it5);
        dw.collect_render_items(1.0f, it1);
        std::vector<hb::game::AiBallShadowSample> poses;
        dw.collect_ai_ball_poses(0.5f, poses);
        EXPECT_TRUE(it0.size() == 3 && it5.size() == 3 && it1.size() == 3 && poses.size() == 3);
        for (size_t i = 0; i < 3; ++i) {
            const hb::math::Vec3 p0{it0[i].model_matrix.at(3, 0), it0[i].model_matrix.at(3, 1), it0[i].model_matrix.at(3, 2)};
            const hb::math::Vec3 pm{it5[i].model_matrix.at(3, 0), it5[i].model_matrix.at(3, 1), it5[i].model_matrix.at(3, 2)};
            const hb::math::Vec3 p1{it1[i].model_matrix.at(3, 0), it1[i].model_matrix.at(3, 1), it1[i].model_matrix.at(3, 2)};
            EXPECT_TRUE((pm - (p0 + p1) * 0.5f).length() < 1e-3f);
            EXPECT_TRUE((poses[i].position - pm).length() < 1e-3f);
            EXPECT_TRUE(it5[i].spec_intensity >= 0.85f && it5[i].spec_power >= 64.0f);
            EXPECT_TRUE(is_finite_mat4(it5[i].model_matrix));
        }

        // Falling off the void edge despawns and cleanly re-launches with prev == curr (no streak)
        auto& b0 = dw.entities_mut()[0];
        b0.position = {900.0f, 24.0f, 0.0f};
        b0.prev_position = b0.position;
        b0.velocity = {2.0f, 0.0f, 0.0f};
        bool saw_fall = false;
        bool saw_wait = false;
        bool saw_relaunch_snap = false;
        for (int t = 0; t < 260; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
            EXPECT_TRUE(dw.count_kind(hb::game::DynamicEntityKind::PipeBall) == 3);
            const auto& pe = dw.entities()[0];
            if (pe.position.y < -100.0f) saw_fall = true;
            if (saw_fall && pe.sub_state == 0) saw_wait = true;
            if (saw_wait && pe.sub_state == 1) {
                saw_relaunch_snap = ((pe.position - pe.prev_position).length() < 1e-3f);
                break;
            }
        }
        EXPECT_TRUE(saw_fall && saw_wait && saw_relaunch_snap);

        // Respawn grace protection: PipeBall retreats without hitting player; normal Clink bump after expiry
        for (int t = 0; t < 160; ++t) {
            dw.step_kinematics_pre_physics();
            dw.step_interactions_post_physics(ball, cw, bonus, nullptr);
        }
        auto& active_pb = dw.entities_mut()[1];
        active_pb.sub_state = 3;
        active_pb.ai_alpha = 1.0f;
        active_pb.position = {140.0f, 24.0f, 0.0f};
        active_pb.prev_position = active_pb.position;
        hb::physics::BallPhysics::reset(ball, {100.0f, 26.5f, 0.0f});
        EXPECT_TRUE(hb::physics::BallPhysics::respawn_at_safespot(ball, cw));
        std::vector<hb::game::GameEvent> evs;
        for (int t = 0; t < 120; ++t) {
            evs.clear();
            dw.step_kinematics_pre_physics();
            hb::physics::BallPhysics::step_fixed(ball, cw);
            dw.step_interactions_post_physics(ball, cw, bonus, &evs);
            for (const auto& ev : evs) {
                EXPECT_TRUE(ev.sfx_hint != "Clink");
            }
        }
        ball.is_stunned = false;
        ball.respawn_grace_ticks = 0;
        ball.position = active_pb.position + hb::math::Vec3{-(ball.radius + active_pb.radius - 4.0f), 0.0f, 0.0f};
        ball.velocity = {1.0f, 0.0f, 0.0f};
        evs.clear();
        dw.step_interactions_post_physics(ball, cw, bonus, &evs);
        bool saw_clink = false;
        for (const auto& ev : evs) {
            if (ev.sfx_hint == "Clink") saw_clink = true;
        }
        EXPECT_TRUE(saw_clink);
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 2. Real Level6.MESHWORLD (ODD RACE) 3-pipe chrome balls & Level10 exclusion check
    {
        namespace fs = std::filesystem;
        const fs::path levels_dir = fs::path(HAMSTERBALL_ASSETS_DIR) / "Levels";
        const fs::path l6_path = levels_dir / "Level6.MESHWORLD";
        const fs::path l10_path = levels_dir / "Level10.MESHWORLD";
        if (fs::exists(l6_path) && fs::exists(l10_path)) {
            const auto l6_res = hb::core::MeshWorldLoader::load_from_file(l6_path.string());
            const auto l10_res = hb::core::MeshWorldLoader::load_from_file(l10_path.string());
            EXPECT_TRUE(l6_res.ok && l10_res.ok);
            if (!l6_res.ok || !l10_res.ok) return;

            hb::game::DynamicWorld dw10;
            dw10.build_from_meshworld(l10_res.world, "Level10");
            EXPECT_TRUE(dw10.count_kind(hb::game::DynamicEntityKind::PipeBall) == 0);

            hb::physics::CollisionWorld cw6;
            cw6.build_from_meshworld(l6_res.world);
            hb::game::DynamicWorld dw6;
            dw6.build_from_meshworld(l6_res.world, "Level6");
            EXPECT_TRUE(dw6.count_kind(hb::game::DynamicEntityKind::PipeBall) == 3);

            std::vector<size_t> pb_idx;
            for (size_t i = 0; i < dw6.size(); ++i) {
                if (dw6.entities()[i].kind == hb::game::DynamicEntityKind::PipeBall) {
                    pb_idx.push_back(i);
                }
            }
            EXPECT_TRUE(pb_idx.size() == 3);

            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, {9999.0f, 9999.0f, 9999.0f});
            int32_t bonus = 0;
            float max_y[3] = {-1e9f, -1e9f, -1e9f};
            for (int t = 0; t < 360; ++t) {
                dw6.step_kinematics_pre_physics();
                dw6.step_interactions_post_physics(ball, cw6, bonus, nullptr);
                for (size_t k = 0; k < 3; ++k) {
                    const auto& pe = dw6.entities()[pb_idx[k]];
                    EXPECT_TRUE(is_finite_vec3(pe.position) && is_finite_vec3(pe.velocity));
                    max_y[k] = std::max(max_y[k], pe.position.y);
                }
            }
            for (size_t k = 0; k < 3; ++k) {
                const auto& pe = dw6.entities()[pb_idx[k]];
                // Emerged well above white pipe rim top (Y = -2072.23) and landed cleanly on Y = -2154.65 arena
                EXPECT_TRUE(max_y[k] > -2072.23f);
                EXPECT_TRUE(pe.sub_state == 3 && pe.flag_up);
                EXPECT_TRUE(std::abs(pe.position.y - (-2130.65f)) < 20.0f);
                EXPECT_TRUE(std::abs(quat_norm(pe.roll_quat) - 1.0f) < 1e-3f);
                EXPECT_TRUE(std::abs(pe.roll_quat.w - 1.0f) > 1e-3f);
            }
            for (size_t a = 0; a < 3; ++a) {
                for (size_t b = a + 1; b < 3; ++b) {
                    const float d = (dw6.entities()[pb_idx[a]].position -
                                     dw6.entities()[pb_idx[b]].position).length();
                    EXPECT_TRUE(d >= 46.0f);
                }
            }
        }
    }
#endif
}

}  // namespace

int main() {
    test_dynamic_spawning_and_entity_tags();
    test_badball_collision_and_patrol();
    test_fan_wind_and_speed_cylinder();
    test_timebutton_secret_glassbonus_and_reset();
    test_mousetrap_snap_shatter_and_rearm();
    test_hamster_mesh_animations_and_ball_fx();
    test_gear_z_fighting_micro_offset();
    test_dynamic_tilting_platform_collision_and_slide();
    test_wobbly_race_real_floor_collision();
    test_all_15_races_smoke_with_dynamic_entities();
    test_catapult_cup_delay_and_repeatable();
    test_vacuum_suction_lift_and_reset();
    test_neon_tube_decal_platform_and_master_launch();
    test_batch2_real_levels_if_available();
    test_batch3_reactive_wobbly_and_toob_spinny();
    test_batch4_obstacles_and_fan_alignment();
    test_allrace_badball_and_upward_bridge();
    test_race5_catapult_and_90deg_trapdoor();
    test_race6_lifter_and_speed_cylinder();
    test_race7_neon_platform_lift_flush_and_exit();
    test_race8_bonk_chase_instant_kill_and_static_bridge();
    test_race10_spinny_pipe_entry_and_branch_traversal();
    test_race11_wobbly_axes_speed_cloth_alignment_and_dead_border();
    test_race13_pokey_pipes_16_independent_cycle_and_collision();
    test_race15_looper_hollow_drum_rotation_and_collision();
    test_race3_hinged_bridge_250ms_close_and_2s_hold();
    test_race5_drawbridge_mace_and_windmill_75pct();
    test_race6_speed_cylinder_3s_prelaunch_delay();
    test_race7_disappearing_yellow_bridges();
    test_race7_trode_mild_slow_and_float();
    test_race7_visual_only_vanishing_bordered_tracks();
    test_race10_handsaw_motion_mild_bounce_and_slow();
    test_race11_wobbly_seams_and_cpb_diagonal_lock();
    test_race14_cpa_breakbridge_and_bonk();
    test_race1_no_stray_pink_chomper_and_goal_passable();
    test_race8_cpb_respawn_outside_hammer_zone();
    test_race9_piston_lifter_and_pipe_exit_grow();
    test_race10_fallout_4s_permanent_hole();
    test_race11_wobbly3_l_seam_and_crossing();
    test_race13_sky_cp_h_chaser_ball();
    test_race14_mousetraps_and_cpc_tipper_palette();
    test_race15_horizontal_gears_and_yellow_arrow_biggear();
    test_race15_pipe_junction_no_gear_clipping_and_drop();
    test_subframe_interpolation_and_fluid_obstacle_motion();
    test_race8_sawblade_sweep_orientation_and_shatter();
    test_race15_cpa_curved_track_adhesion_and_dropoff();
    test_eightball_respawn_protection_smooth_roll_and_rail_safety();
    test_race15_looper_and_rotator_speed_tuning();
    test_race9_three_pipe_chrome_balls_launch_respawn_and_grace();

    if (g_failures > 0) {
        std::cerr << "test_entities_m3b FAILED with " << g_failures << " failure(s).\n";
        return 1;
    }
    std::cout << "test_entities_m3b PASSED.\n";
    return 0;
}
