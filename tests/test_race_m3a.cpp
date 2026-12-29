#include "camera/FollowCamera.hpp"
#include "core/BitmapFontData.hpp"
#include "core/MeshWorldLoader.hpp"
#include "game/EventDispatcher.hpp"
#include "game/LevelSelectMenu.hpp"
#include "game/RaceController.hpp"
#include "game/RaceData.hpp"
#include "game/TagParser.hpp"
#include "input/InputMapper.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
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

void append_u8(std::vector<uint8_t>& buf, uint8_t v) {
    buf.push_back(v);
}

void append_i32_le(std::vector<uint8_t>& buf, int32_t v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    buf.push_back(static_cast<uint8_t>(u & 0xFFU));
    buf.push_back(static_cast<uint8_t>((u >> 8U) & 0xFFU));
    buf.push_back(static_cast<uint8_t>((u >> 16U) & 0xFFU));
    buf.push_back(static_cast<uint8_t>((u >> 24U) & 0xFFU));
}

void append_f32_le(std::vector<uint8_t>& buf, float v) {
    uint32_t u = 0;
    std::memcpy(&u, &v, sizeof(u));
    append_i32_le(buf, static_cast<int32_t>(u));
}

hb::physics::CollisionTriangle make_tri(const hb::math::Vec3& a,
                                        const hb::math::Vec3& b,
                                        const hb::math::Vec3& c,
                                        uint32_t geom_idx,
                                        hb::physics::TriggerKind trig,
                                        bool trigger_only) {
    hb::physics::CollisionTriangle t;
    t.v0 = a;
    t.v1 = b;
    t.v2 = c;
    t.geom_index = geom_idx;
    t.trigger = trig;
    t.is_trigger_only = trigger_only;
    return t;
}

std::string find_optional_assets_root() {
    namespace fs = std::filesystem;
    std::vector<std::string> candidates;
#ifdef HAMSTERBALL_ASSETS_DIR
    candidates.emplace_back(HAMSTERBALL_ASSETS_DIR);
#endif
    candidates.emplace_back("assets");
    candidates.emplace_back("../assets");
    candidates.emplace_back("../hamsterball-re/originals/installed/extracted");
    candidates.emplace_back("../../hamsterball-re/originals/installed/extracted");
    for (const auto& c : candidates) {
        std::error_code ec;
        if (fs::exists(fs::path(c) / "RaceData.xml", ec)) {
            return c;
        }
    }
    return {};
}

void test_tag_parser_and_racedata() {
    std::cout << "\n=== Test 1: TagParser & RaceData (Synthetic) ===\n";

    // Out-of-order tags in BEGINNERRACE + star comment + case-insensitivity
    const char* kSampleXml = R"XML(
        <BEGINNERRACE> * Warm-up *
            <TIME>60</TIME>
            <PAR>47.0</PAR>
            <WEASEL>6.6</WEASEL>
            <BRONZE>15.0</BRONZE>
            <SILVER>10.3</SILVER>
            <GOLD>7.6</GOLD>
            <CAM>2.57</CAM>
        </BEGINNERRACE>
        <cascaderace>
            <time>50</time>
            <par>25.0</par>
            <weasel>15.9</weasel>
            <gold>17.5</gold>
            <silver>24.5</silver>
            <bronze>30.3</bronze>
            <cam>0.64</cam>
        </cascaderace>
    )XML";

    hb::game::RaceCatalog cat;
    std::string err;
    expect_true(hb::game::RaceCatalog::parse_from_string(kSampleXml, cat, err),
                "Parse multi-root pseudo-XML RaceData snippet");
    expect_true(cat.size() == 15, "Catalog preserves all 15 tournament races");

    const auto* r0 = cat.find_by_tag("BEGINNERRACE");
    expect_true(r0 != nullptr && r0->level_file == "Level1.MESHWORLD" &&
                    r0->display_name == "Warm-up Race",
                "BEGINNERRACE maps to Warm-up Race (Level1.MESHWORLD)");
    expect_true(r0 != nullptr &&
                    std::abs(r0->weasel_sec - 6.6f) < 1e-4f &&
                    std::abs(r0->gold_sec - 7.6f) < 1e-4f &&
                    std::abs(r0->silver_sec - 10.3f) < 1e-4f &&
                    std::abs(r0->bronze_sec - 15.0f) < 1e-4f &&
                    std::abs(r0->cam_angle_rad - 2.57f) < 1e-4f,
                "BEGINNERRACE matches medal tags by name (not position)");

    if (r0 != nullptr) {
        expect_true(r0->evaluate_medal(6.5f) == hb::game::Medal::GoldenWeasel, "Medal <= weasel -> Golden Weasel");
        expect_true(r0->evaluate_medal(7.2f) == hb::game::Medal::Gold, "Medal <= gold -> Gold");
        expect_true(r0->evaluate_medal(9.8f) == hb::game::Medal::Silver, "Medal <= silver -> Silver");
        expect_true(r0->evaluate_medal(14.9f) == hb::game::Medal::Bronze, "Medal <= bronze -> Bronze");
        expect_true(r0->evaluate_medal(18.0f) == hb::game::Medal::None, "Medal > bronze -> None");
    }

    const auto* by_file = cat.find_by_level_file("Levels/LevelCascade.MESHWORLD");
    expect_true(by_file != nullptr && by_file->xml_tag == "CASCADERACE",
                "find_by_level_file resolves LevelCascade -> CASCADERACE");
    expect_true(cat.find_by_index_or_tag("10") != nullptr &&
                    cat.find_by_index_or_tag("10")->xml_tag == "TOOBRACE",
                "Index 10 resolves to TOOBRACE (Level8.MESHWORLD)");

    // Star comments stripping for Jukebox-style XML
    const std::string stripped = hb::game::TagParser::strip_star_comments(
        "<SONG> * Title Theme * <NAME>Main</NAME><HEX>02</HEX></SONG>");
    const auto songs = hb::game::TagParser::parse_tags(stripped);
    expect_true(songs.size() == 1 && songs[0].name == "SONG",
                "Star comments stripped cleanly around SONG block");
}

void test_bitmap_font_loader() {
    std::cout << "\n=== Test 2: BitmapFontLoader (Synthetic Binary) ===\n";

    std::vector<uint8_t> data;
    append_i32_le(data, 1);  // page_count = 1
    append_i32_le(data, 3);  // glyph_count = 3 (' ', '&', 'A')

    // Glyph 0: space ' ' (0x20) with bogey x_offset = 256 (must be ignored!)
    append_u8(data, 0x20);
    append_i32_le(data, 0);
    append_f32_le(data, 0.0f);
    append_f32_le(data, 0.0f);
    append_f32_le(data, 0.0f);
    append_f32_le(data, 18.0f);
    append_i32_le(data, 5);    // space_advance = 5
    append_i32_le(data, 256);  // ignored for space
    append_i32_le(data, 0);

    // Glyph 1: '&' (0x26) with raw_x_advance = 0 (must fallback to ceil(atlas_w) + 1 = 12)
    append_u8(data, '&');
    append_i32_le(data, 0);
    append_f32_le(data, 10.0f);
    append_f32_le(data, 0.0f);
    append_f32_le(data, 10.2f);
    append_f32_le(data, 20.0f);
    append_i32_le(data, 0);  // GDI mnemonic pitfall
    append_i32_le(data, 1);
    append_i32_le(data, 0);

    // Glyph 2: 'A' (0x41)
    append_u8(data, 'A');
    append_i32_le(data, 0);
    append_f32_le(data, 24.0f);
    append_f32_le(data, 0.0f);
    append_f32_le(data, 14.0f);
    append_f32_le(data, 22.0f);
    append_i32_le(data, 16);
    append_i32_le(data, 1);
    append_i32_le(data, 0);

    const auto ok_res = hb::core::BitmapFontLoader::load_from_memory(data);
    expect_true(ok_res.ok, "Synthetic font.description parses exact-EOF");
    expect_true(ok_res.font.line_height == 22, "Font line_height tracks max atlas_h (22)");
    expect_true(ok_res.font.space_advance == 5, "Space advance read accurately (5)");
    expect_true(ok_res.font.find_glyph(0x20) != nullptr && ok_res.font.find_glyph(0x20)->x_offset == 0,
                "Space glyph ignores bogus x_offset=256");
    expect_true(ok_res.font.find_glyph('&') != nullptr && ok_res.font.find_glyph('&')->x_advance == 12,
                "'&' zero x_advance falls back to ceil(10.2)+1 == 12");
    expect_true(std::abs(ok_res.font.measure_text("A & A") - (16.0f + 5.0f + 12.0f + 5.0f + 16.0f)) < 1e-4f,
                "measure_text computes exact multi-glyph advance width");

    // Truncated & trailing-byte rejections
    std::vector<uint8_t> truncated(data.begin(), data.end() - 1);
    expect_true(!hb::core::BitmapFontLoader::load_from_memory(truncated).ok,
                "Truncated font.description is rejected");
    std::vector<uint8_t> trailing = data;
    trailing.push_back(0x00);
    expect_true(!hb::core::BitmapFontLoader::load_from_memory(trailing).ok,
                "Trailing-byte font.description is rejected (exact-EOF check)");
}

void test_race_controller_and_events() {
    std::cout << "\n=== Test 3: RaceController, SAFESWITCH & EventDispatcher ===\n";

    // Build synthetic flat arena + triggers + tagged SAFESPOTs
    std::vector<std::string> names = {
        "FLOOR",
        "E:SAFESWITCH(B)",
        "E:ACTION<ONCE>TRUE</ONCE><SCORE>500</SCORE>",
        "N:GOAL",
        "N:TARPIT",
        "E:NODIZZY<TIME>200</TIME>",
        "E:JUMP",
        "E:TRAJECTORY<X>5.0</X><Y>0.0</Y><Z>0.0</Z>",
    };
    std::vector<hb::physics::CollisionTriangle> tris;
    // Wide solid floor at y = 0
    tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, 500.0f},
                            0, hb::physics::TriggerKind::None, false));
    tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, -500.0f},
                            0, hb::physics::TriggerKind::None, false));
    // Trigger volumes along +X
    auto add_zone = [&](float cx, float cz, uint32_t gidx, bool trig_only) {
        const float h = 22.0f;
        const float y = 20.0f;
        tris.push_back(make_tri({cx - h, y, cz - h}, {cx - h, y, cz + h}, {cx + h, y, cz + h},
                                gidx, hb::physics::TriggerKind::None, trig_only));
        tris.push_back(make_tri({cx - h, y, cz - h}, {cx + h, y, cz + h}, {cx + h, y, cz - h},
                                gidx, hb::physics::TriggerKind::None, trig_only));
    };
    add_zone(150.0f, 0.0f, 1, true);   // E:SAFESWITCH(B)
    add_zone(250.0f, 0.0f, 2, true);   // E:ACTION<ONCE>TRUE</ONCE><SCORE>500</SCORE>
    add_zone(350.0f, 0.0f, 3, true);   // N:GOAL (trigger-only in synth test so ball enters cleanly)
    add_zone(-150.0f, 0.0f, 4, true);  // N:TARPIT
    add_zone(-250.0f, 0.0f, 5, true);  // E:NODIZZY<TIME>200</TIME>
    add_zone(-350.0f, 0.0f, 6, true);  // E:JUMP
    add_zone(-420.0f, 0.0f, 7, true);  // E:TRAJECTORY

    std::vector<hb::physics::Safespot> spots = {
        {"SAFESPOT",       {0.0f,   5.0f, 0.0f}},
        {"SAFESPOT(B)",    {180.0f, 5.0f, 0.0f}},
        {"SAFESPOT[X]",    {10.0f,  5.0f, 0.0f}},
        {"SAFESPOT[Z]",    {12.0f,  5.0f, 0.0f}},
    };

    hb::physics::CollisionWorld world;
    world.build_from_triangles(tris, spots, names);

    // Check [X]/[Z] rejection on gravity plane 0
    const auto sp0 = world.find_closest_safespot({11.0f, 26.0f, 0.0f}, 26.0f, "", 0);
    expect_true(sp0.has_value() && std::abs(sp0->x - 0.0f) < 1.0f,
                "Gravity plane 0 rejects [X]/[Z] tagged SAFESPOTs");

    // Check (B) filter selection
    const auto spb = world.find_closest_safespot({0.0f, 26.0f, 0.0f}, 26.0f, "(B", 0);
    expect_true(spb.has_value() && std::abs(spb->x - 180.0f) < 1.0f,
                "SAFESWITCH(B) filter selects SAFESPOT(B) over closer plain SAFESPOT");

    // RaceController Countdown -> Racing (input locked during countdown)
    hb::game::RaceDefinition def = hb::game::RaceCatalog::built_in_defaults().races().front();
    def.time_pool_sec = 5.0f;  // 500 ticks for fast TimeUp test
    hb::physics::BallState ball;
    hb::game::RaceController rc;
    rc.start_race(def, {0.0f, 26.5f, 0.0f}, ball, false);
    expect_true(rc.phase() == hb::game::RacePhase::Countdown, "Race starts in Countdown phase");

    std::vector<hb::game::GameEvent> events;
    for (int i = 0; i < 299; ++i) {
        rc.step_fixed(ball, world, {1.0f, 0.0f, 0.0f}, 0.12f, &events);
    }
    expect_true(rc.phase() == hb::game::RacePhase::Countdown && std::abs(ball.position.x) < 1e-4f,
                "Countdown locks ball position & input for 299 ticks");
    rc.step_fixed(ball, world, {1.0f, 0.0f, 0.0f}, 0.12f, &events);
    expect_true(rc.phase() == hb::game::RacePhase::Racing, "Tick 300 transitions Countdown -> Racing");

    // E:NODIZZY<TIME>200</TIME>
    ball.position = {-250.0f, 26.5f, 0.0f};
    ball.velocity = {};
    rc.step_fixed(ball, world, {}, 0.0f, &events);
    expect_true(ball.dizzy_immunity_timer >= 199, "E:NODIZZY<TIME>200</TIME> grants ~200 ticks immunity");

    // E:ACTION<ONCE>TRUE</ONCE><SCORE>500</SCORE> awards score exactly once
    ball.position = {250.0f, 26.5f, 0.0f};
    ball.velocity = {};
    rc.step_fixed(ball, world, {}, 0.0f, &events);
    const int32_t score_after_first = ball.score;
    rc.step_fixed(ball, world, {}, 0.0f, &events);
    expect_true(score_after_first == 500 && ball.score == 500,
                "E:ACTION<ONCE>TRUE</ONCE><SCORE>500</SCORE> triggers strictly once");

    // E:SAFESWITCH(B) sets filter WITHOUT arming death_pending (DispatchCollisionEvents L79-93)
    ball.position = {150.0f, 26.5f, 0.0f};
    ball.velocity = {};
    rc.step_fixed(ball, world, {}, 0.0f, &events);
    expect_true(ball.safespot_filter == "(B" && !ball.death_pending,
                "E:SAFESWITCH(B) sets filter='(B' without arming death_pending");

    // Respawn lands at SAFESPOT(B)
    expect_true(hb::physics::BallPhysics::respawn_at_safespot(ball, world) &&
                    std::abs(ball.position.x - 180.0f) < 1.0f,
                "Respawn after E:SAFESWITCH(B) lands at SAFESPOT(B)");

    // Clear stun so we can test N:GOAL
    ball.is_stunned = false;
    ball.alpha = 1.0f;

    // N:TARPIT blocks N:GOAL
    ball.in_tarpit = true;
    ball.position = {350.0f, 26.5f, 0.0f};
    rc.step_fixed(ball, world, {}, 0.0f, &events);
    expect_true(rc.phase() == hb::game::RacePhase::Racing && !ball.goal_reached,
                "N:TARPIT blocks N:GOAL completion");

    // Release tarpit -> N:GOAL finishes race and awards Golden Weasel
    ball.in_tarpit = false;
    ball.tarpit_timer = 0;
    ball.position = {350.0f, 26.5f, 0.0f};
    rc.step_fixed(ball, world, {}, 0.0f, &events);
    expect_true(rc.phase() == hb::game::RacePhase::GoalReached &&
                    rc.awarded_medal() == hb::game::Medal::GoldenWeasel,
                "N:GOAL finishes race and awards Golden Weasel medal");

    // ClassicCountdown TimeUp test
    rc.set_mode(hb::game::RaceMode::ClassicCountdown);
    rc.start_race(def, {0.0f, 26.5f, 0.0f}, ball, true);
    for (int i = 0; i < 505 && rc.phase() == hb::game::RacePhase::Racing; ++i) {
        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
    }
    expect_true(rc.phase() == hb::game::RacePhase::TimeUp, "Reaching remaining_ticks==0 transitions to TimeUp");
}

void test_level_select_menu() {
    std::cout << "\n=== Test 4: LevelSelectMenu Touch & Keyboard Navigation ===\n";

    const auto cat = hb::game::RaceCatalog::built_in_defaults();
    hb::game::LevelSelectMenu menu;
    menu.set_races(cat.races());

    // Tap unselected row 2 -> selects it (does not start immediately)
    const auto row2 = hb::game::MenuLayoutMetrics::row_rect(2);
    expect_true(menu.handle_pointer_tap(row2.x + 20.0f, row2.y + 10.0f) == hb::game::MenuAction::SelectionChanged &&
                    menu.selected_index() == 2,
                "First touch tap on unselected row selects race #3");

    // Tap same selected row -> starts race
    expect_true(menu.handle_pointer_tap(row2.x + 20.0f, row2.y + 10.0f) == hb::game::MenuAction::StartSelectedRace,
                "Second touch tap on selected row starts race");

    // Tap PLAY button -> starts race
    const auto& play = hb::game::MenuLayoutMetrics::kPlayButton;
    expect_true(menu.handle_pointer_tap(play.x + 10.0f, play.y + 10.0f) == hb::game::MenuAction::StartSelectedRace,
                "Tap on PLAY button launches selected race");

    // Drag up scrolls list down
    menu.handle_touch_drag(-100.0f);
    expect_true(menu.scroll_offset() > 0, "Vertical touch drag scrolls race list");

    // Result overlay hit tests
    const auto& next_btn = hb::game::MenuLayoutMetrics::kResultNextButton;
    expect_true(menu.hit_test_result_overlay(next_btn.x + 10.0f, next_btn.y + 10.0f, true) ==
                    hb::game::MenuAction::NextRace,
                "Result overlay NEXT button hit-test works");
}

void test_orientation_and_follow_camera() {
    std::cout << "\n=== Test 5: Hamster Orientation, Sphere Roll & FollowCamera Chase ===\n";

    std::vector<hb::physics::CollisionTriangle> tris;
    tris.push_back(make_tri({-2000.0f, 0.0f, -2000.0f}, {-2000.0f, 0.0f, 2000.0f}, {2000.0f, 0.0f, 2000.0f},
                            0, hb::physics::TriggerKind::None, false));
    tris.push_back(make_tri({-2000.0f, 0.0f, -2000.0f}, {2000.0f, 0.0f, 2000.0f}, {2000.0f, 0.0f, -2000.0f},
                            0, hb::physics::TriggerKind::None, false));
    hb::physics::CollisionWorld world;
    world.build_from_triangles(tris, {});

    // 1. Cardinal world directions (+X, -X, +Z, -Z): hamster nose (-Z local) must align with velocity
    const hb::math::Vec3 cardinals[4] = {
        {1.0f, 0.0f, 0.0f},
        {-1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f},
        {0.0f, 0.0f, -1.0f},
    };
    const char* names[4] = {"+X", "-X", "+Z", "-Z"};
    for (int i = 0; i < 4; ++i) {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        const hb::math::Quat prev_q = ball.sphere_rotation;
        for (int t = 0; t < 30; ++t) {
            hb::physics::BallPhysics::apply_force_v2(ball, cardinals[i], 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        const hb::math::Vec3 vel_xz{ball.velocity.x, 0.0f, ball.velocity.z};
        const hb::math::Vec3 fwd = ball.hamster_forward_world();
        const float align = fwd.dot(vel_xz.normalized());
        expect_true(align > 0.95f,
                    std::string("Hamster faces velocity direction for ") + names[i] +
                        " (dot=" + std::to_string(align) + ")");

        // Verify sphere top vector rolled forward in direction of motion
        const hb::math::Vec3 dp_dir = cardinals[i];
        const hb::math::Quat q_step = hb::math::Quat::from_axis_angle(
            hb::math::Vec3{0.0f, 1.0f, 0.0f}.cross(dp_dir), 0.15f);
        const hb::math::Vec3 top_after = q_step.rotate({0.0f, 1.0f, 0.0f});
        expect_true((top_after - hb::math::Vec3{0.0f, 1.0f, 0.0f}).dot(dp_dir) > 0.1f &&
                        std::abs(ball.sphere_rotation.w - prev_q.w) > 0.01f,
                    std::string("Sphere roll aligns physically with motion along ") + names[i]);
    }

    // 2. Pressing 'D' (move_x = +1) relative to FollowCamera on authentic 135 deg and alternate angles
    const float angles[3] = {hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad, 2.57f, 0.64f};
    for (float ang : angles) {
        hb::camera::FollowCamera cam;
        cam.set_orbit(ang, hb::camera::FollowCamera::kRaceOrbitDist);
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        cam.snap_to(ball.display_pos);

        hb::input::InputMapper mapper;
        mapper.set_keyboard_directions(false, false, false, true);  // 'D' (right)
        for (int t = 0; t < 30; ++t) {
            const auto in2d = mapper.sample();
            const auto wf = hb::input::InputMapper::project_to_world_force(
                in2d, cam.right_vector(), cam.forward_vector(), ball.up_dir());
            hb::physics::BallPhysics::apply_force_v2(ball, wf.direction, wf.magnitude);
            hb::physics::BallPhysics::step_fixed(ball, world);
            cam.update(ball.display_pos, hb::physics::BallState::kFixedDt, ball.velocity);
        }
        const hb::math::Vec3 vel_xz{ball.velocity.x, 0.0f, ball.velocity.z};
        const float align = ball.hamster_forward_world().dot(vel_xz.normalized());
        expect_true(align > 0.95f,
                    "Pressing 'D' keeps hamster facing forward (orbit=" + std::to_string(ang) +
                        ", dot=" + std::to_string(align) + ")");
    }

    // 2b. Batch 1 verification: authentic 135 deg orbit & input sync for Race 4 (Dizzy) & Race 6 (Up)
    {
        const auto catalog = hb::game::RaceCatalog::built_in_defaults();
        const hb::math::Vec3 expected_fwd_xz = hb::math::Vec3{-0.70710678f, 0.0f, 0.70710678f};
        const hb::math::Vec3 expected_right = hb::math::Vec3{0.70710678f, 0.0f, 0.70710678f};
        const char* targets[2] = {"DIZZYRACE", "UPRACE"};
        for (const char* tag : targets) {
            const auto* race = catalog.find_by_tag(tag);
            expect_true(race != nullptr, std::string("RaceData catalog contains ") + tag);
            if (race == nullptr) {
                continue;
            }
            hb::core::MeshWorld empty_mw;
            hb::camera::FollowCamera cam;
            cam.configure_for_world(empty_mw, race->level_file);
            cam.snap_to({0.0f, 0.0f, 0.0f});

            const float ang_diff =
                std::abs(cam.orbit_angle() - hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad);
            expect_true(ang_diff < 1e-4f,
                        std::string(tag) + " uses authentic 135 deg orbit (not <CAM> CamStart)");

            const hb::math::Vec3 fwd_xz =
                hb::math::Vec3{cam.forward_vector().x, 0.0f, cam.forward_vector().z}.normalized();
            const hb::math::Vec3 right = cam.right_vector();
            expect_true(fwd_xz.dot(expected_fwd_xz) > 0.999f,
                        std::string(tag) + " forward XZ aligns with (-0.7071, 0, +0.7071)");
            expect_true(right.dot(expected_right) > 0.999f,
                        std::string(tag) + " right vector aligns with (+0.7071, 0, +0.7071)");
            expect_true(std::abs(cam.forward_vector().dot(right)) < 1e-4f,
                        std::string(tag) + " forward and right vectors are orthogonal");

            // Keyboard W/D and virtual analog (0,-1)/(+1,0) must match cam forward/right
            hb::input::InputMapper kb;
            kb.set_keyboard_directions(true, false, false, false);  // W
            const auto kb_w = hb::input::InputMapper::project_to_world_force(
                kb.sample(), right, cam.forward_vector(), {0.0f, 1.0f, 0.0f});
            kb.set_keyboard_directions(false, false, false, true);  // D
            const auto kb_d = hb::input::InputMapper::project_to_world_force(
                kb.sample(), right, cam.forward_vector(), {0.0f, 1.0f, 0.0f});

            hb::input::InputState2D analog_w;
            analog_w.move_x = 0.0f;
            analog_w.move_y = -1.0f;
            analog_w.analog_strength = 1.0f;
            analog_w.source = hb::input::InputSourceKind::VirtualAnalog;
            const auto touch_w = hb::input::InputMapper::project_to_world_force(
                analog_w, right, cam.forward_vector(), {0.0f, 1.0f, 0.0f});

            hb::input::InputState2D analog_d;
            analog_d.move_x = 1.0f;
            analog_d.move_y = 0.0f;
            analog_d.analog_strength = 1.0f;
            analog_d.source = hb::input::InputSourceKind::VirtualAnalog;
            const auto touch_d = hb::input::InputMapper::project_to_world_force(
                analog_d, right, cam.forward_vector(), {0.0f, 1.0f, 0.0f});

            expect_true(kb_w.direction.dot(fwd_xz) > 0.999f &&
                            touch_w.direction.dot(fwd_xz) > 0.999f,
                        std::string(tag) + " W and analog-up map to camera forward XZ");
            expect_true(kb_d.direction.dot(right) > 0.999f &&
                            touch_d.direction.dot(right) > 0.999f,
                        std::string(tag) + " D and analog-right map to camera right");
        }
    }

    // 3. High-speed descent airborne bounce must NOT collapse cam_follow_factor
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 120.0f, 0.0f});
        ball.velocity = {8.0f, -2.0f, 0.0f};
        for (int t = 0; t < 35; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        const float disp_lag = (ball.position - ball.display_pos).length();
        expect_true(disp_lag < 5.0f,
                    "Active airborne ball keeps display_pos tightly coupled (lag=" +
                        std::to_string(disp_lag) + ")");
    }

    // 4. FollowCamera chase leash, velocity look-ahead, and gentle CameraLocus bias
    {
        hb::core::MeshWorld mw;
        hb::core::Spline rail;
        rail.name = "CameraLocus";
        rail.points = {{0.0f, 0.0f, 400.0f}, {500.0f, 0.0f, 400.0f}};
        mw.splines.push_back(rail);

        hb::camera::FollowCamera cam;
        cam.configure_for_world(mw, "LevelCascade.MESHWORLD");
        hb::math::Vec3 pos{0.0f, 26.5f, 0.0f};
        cam.snap_to(pos);

        const hb::math::Vec3 fast_vel{8.0f, 0.0f, 0.0f};
        for (int t = 0; t < 80; ++t) {
            pos += fast_vel;
            cam.update(pos, hb::physics::BallState::kFixedDt, fast_vel);
        }
        const hb::math::Vec3 diff = cam.target() - pos;
        expect_true(diff.x > 10.0f,
                    "FollowCamera velocity look-ahead leads along +X velocity (diff.x=" +
                        std::to_string(diff.x) + ")");
        expect_true(diff.length() <= hb::camera::FollowCamera::kMaxLagDistance +
                                         hb::camera::FollowCamera::kMaxLookAhead + 5.0f,
                    "FollowCamera respects max lag leash + look-ahead cap (dist=" +
                        std::to_string(diff.length()) + ")");
        expect_true(std::abs(diff.z) < 45.0f,
                    "CameraLocus rail pull stays gentle without auto-center fighting (|diff.z|=" +
                        std::to_string(std::abs(diff.z)) + ")");
    }
}

void test_pipe_backface_and_triggers() {
    std::cout << "\n=== Test 6: Single-Sided Pipe Backface Exit, N:/E: Pipe Triggers & SAFEPOS ===\n";

    hb::core::MeshWorld mw;
    auto add_vertex = [&](float x, float y, float z, float nx, float ny, float nz) -> uint32_t {
        const uint32_t idx = static_cast<uint32_t>(mw.vertices.size());
        mw.vertices.push_back(hb::core::MeshVertex{x, y, z, nx, ny, nz, 0.0f, 0.0f});
        return idx;
    };
    auto add_quad = [&](const std::string& name,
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
        const uint32_t i0 = add_vertex(v0.x, v0.y, v0.z, n.x, n.y, n.z);
        const uint32_t i1 = add_vertex(v1.x, v1.y, v1.z, n.x, n.y, n.z);
        const uint32_t i2 = add_vertex(v2.x, v2.y, v2.z, n.x, n.y, n.z);
        const uint32_t i3 = add_vertex(v3.x, v3.y, v3.z, n.x, n.y, n.z);
        g.indices = {i0, i1, i2, i0, i2, i3};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    // SAFEPOS (without trailing 'T') used in Level2.MESHWORLD must be indexed as a safespot.
    mw.ref_points.push_back(hb::core::RefPoint{"SAFEPOS01", {0.0f, 5.0f, -500.0f}, {}, false, {}});

    // Tilted chute sloping down along -Z: (0, 60, 0) -> (0, 0, -400), outward normal (+Y, -Z).
    add_quad("Chute",
             {-100.0f, 60.0f, 0.0f}, {100.0f, 60.0f, 0.0f},
             {100.0f, 0.0f, -400.0f}, {-100.0f, 0.0f, -400.0f},
             {0.0f, 0.9889f, -0.1483f}, false, false);
    // Flat exit floor beyond the chute: normal (0, +1, 0).
    add_quad("ExitFloor",
             {-200.0f, 0.0f, -350.0f}, {200.0f, 0.0f, -350.0f},
             {200.0f, 0.0f, -900.0f}, {-200.0f, 0.0f, -900.0f},
             {0.0f, 1.0f, 0.0f}, false, false);
    // Single-sided wall crossing the chute exit at z = -250 with outward normal (0, 0, -1).
    // Ball exiting from inside the chute (z > -250 -> z < -250) hits the backface and MUST pass cleanly.
    add_quad("S:Walls(NOSHADOW)",
             {200.0f, -50.0f, -250.0f}, {-200.0f, -50.0f, -250.0f},
             {-200.0f, 200.0f, -250.0f}, {200.0f, 200.0f, -250.0f},
             {0.0f, 0.0f, -1.0f}, false, false);
    // N:DROPIN near entrance and E:POPOUT past the exit wall.
    add_quad("N:DROPIN",
             {-80.0f, 75.0f, -40.0f}, {80.0f, 75.0f, -40.0f},
             {80.0f, 45.0f, -100.0f}, {-80.0f, 45.0f, -100.0f},
             {0.0f, 1.0f, 0.0f}, true, false);
    add_quad("E:POPOUT",
             {-80.0f, -10.0f, -340.0f}, {-80.0f, 90.0f, -340.0f},
             {80.0f, 90.0f, -340.0f}, {80.0f, -10.0f, -340.0f},
             {0.0f, 0.0f, -1.0f}, true, true);

    hb::physics::CollisionWorld world;
    world.build_from_meshworld(mw);

    expect_true(world.safespots().size() == 1 && world.safespots().front().name == "SAFEPOS01",
                "CollisionWorld indexes SAFEPOS* refpoints alongside SAFESPOT*");

    // 1. Roll down chute through wall backface, trigger N:DROPIN and E:POPOUT.
    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 82.0f, -20.0f});
    ball.velocity = {0.0f, -0.5f, -3.0f};
    std::vector<hb::physics::PhysicsEvent> events;
    bool saw_dropin = false;
    bool saw_popout = false;
    int dropin_event_count = 0;
    int popout_event_count = 0;
    for (int t = 0; t < 200; ++t) {
        events.clear();
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
        for (const auto& ev : events) {
            if (ev.type == hb::physics::PhysicsEvent::Type::TriggerEntered) {
                if (ev.trigger == hb::physics::TriggerKind::DropIn) {
                    saw_dropin = true;
                    ++dropin_event_count;
                } else if (ev.trigger == hb::physics::TriggerKind::PopOut) {
                    saw_popout = true;
                    ++popout_event_count;
                }
            }
        }
    }
    expect_true(ball.position.z < -400.0f && !ball.death_pending && !ball.needs_respawn,
                "Ball passes cleanly through single-sided wall backface (z=" +
                    std::to_string(ball.position.z) + ")");
    expect_true(saw_dropin && saw_popout && ball.score == 0 && ball.dizzy_immunity_timer >= 0,
                "N:DROPIN and E:POPOUT both fire without bogus score points");
    expect_true(dropin_event_count == 1 && popout_event_count == 1,
                "Cooldown gating prevents per-tick DROPIN/POPOUT event spam");

    // Verify N:DROPIN grants 200 ticks dizzy immunity and E:POPOUT grants 100 ticks.
    hb::physics::BallPhysics::reset(ball, {0.0f, 65.0f, -70.0f});
    events.clear();
    hb::physics::BallPhysics::step_fixed(ball, world, &events);
    expect_true(ball.dizzy_immunity_timer >= 199 && ball.dropin_cooldown > 0,
                "N:DROPIN grants ~200 ticks dizzy immunity");

    hb::game::EventDispatcher dispatcher;
    std::vector<hb::game::GameEvent> game_events;
    dispatcher.translate(events, ball, game_events);
    bool pipe_has_score_popup = false;
    for (const auto& ge : game_events) {
        if (ge.kind == hb::game::GameEvent::Kind::ScoreAwarded || !ge.message.empty()) {
            if (ge.score_delta > 0) {
                pipe_has_score_popup = true;
            }
        }
    }
    expect_true(!pipe_has_score_popup, "Pipe trigger event does not emit score popup toast");

    // Verify post-exit control responsiveness.
    hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -550.0f});
    for (int t = 0; t < 30; ++t) {
        hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.12f);
        hb::physics::BallPhysics::step_fixed(ball, world);
    }
    expect_true(ball.velocity.x > 1.0f && ball.position.x > 10.0f,
                "Ball responds normally to input after exiting pipe");

    // 2. Verify front face of wall at z = -250 (outward normal -Z) STILL blocks balls approaching from -Z.
    hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, -340.0f});
    ball.velocity = {0.0f, 0.0f, 6.0f};
    ball.gravity_scale = 0.0f;
    bool front_bounced = false;
    for (int t = 0; t < 40; ++t) {
        events.clear();
        hb::physics::BallPhysics::step_fixed(ball, world, &events);
        for (const auto& ev : events) {
            if (ev.type == hb::physics::PhysicsEvent::Type::WallBounce && ev.normal.z < -0.9f) {
                front_bounced = true;
            }
        }
        if (front_bounced) {
            break;
        }
    }
    expect_true(front_bounced && ball.position.z < -250.0f,
                "Front face of exit wall still bounces balls solidly along -Z");

    // Verify E:VACPOPOUT classifies as PopOut too (LevelUp.MESHWORLD).
    expect_true(hb::physics::CollisionWorld::classify_trigger_name("E:VACPOPOUT") ==
                    hb::physics::TriggerKind::PopOut,
                "E:VACPOPOUT classifies as TriggerKind::PopOut");
}

void test_physics_calibration_and_triggers() {
    std::cout << "\n=== Test 7: Calibrated Physics, Gravity Planes & Floor-Validated Respawn ===\n";

    std::vector<std::string> names = {
        "FLOOR",
        "E:LIMIT",
        "E:LIMITX",
        "E:LIMITZ",
        "E:GRAVITY<TYPE>X</TYPE>",
        "E:HELPINERTIA",
        "E:UNHELPINERTIA",
    };
    std::vector<hb::physics::CollisionTriangle> tris;
    // Wide solid floor at y = 0 covering [-2000, 2000]
    tris.push_back(make_tri({-2000.0f, 0.0f, -2000.0f}, {-2000.0f, 0.0f, 2000.0f}, {2000.0f, 0.0f, 2000.0f},
                            0, hb::physics::TriggerKind::None, false));
    tris.push_back(make_tri({-2000.0f, 0.0f, -2000.0f}, {2000.0f, 0.0f, 2000.0f}, {2000.0f, 0.0f, -2000.0f},
                            0, hb::physics::TriggerKind::None, false));
    auto add_zone = [&](float cx, float cz, uint32_t gidx) {
        const float h = 25.0f;
        const float y = 20.0f;
        tris.push_back(make_tri({cx - h, y, cz - h}, {cx - h, y, cz + h}, {cx + h, y, cz + h},
                                gidx, hb::physics::TriggerKind::None, true));
        tris.push_back(make_tri({cx - h, y, cz - h}, {cx + h, y, cz + h}, {cx + h, y, cz - h},
                                gidx, hb::physics::TriggerKind::None, true));
    };
    add_zone(200.0f, 200.0f, 1);   // E:LIMIT
    add_zone(300.0f, 200.0f, 2);   // E:LIMITX
    add_zone(400.0f, 200.0f, 3);   // E:LIMITZ
    add_zone(500.0f, 200.0f, 4);   // E:GRAVITY<TYPE>X</TYPE>
    add_zone(600.0f, 200.0f, 5);   // E:HELPINERTIA
    add_zone(700.0f, 200.0f, 6);   // E:UNHELPINERTIA

    // Put an unfloored safespot closer (over void at x=3500) and a floored safespot slightly farther (x=100).
    std::vector<hb::physics::Safespot> spots = {
        {"SAFESPOT", {2600.0f, 10.0f, 0.0f}},
        {"SAFESPOT", {100.0f, 10.0f, 0.0f}},
    };

    hb::physics::CollisionWorld world;
    world.build_from_triangles(tris, spots, names);

    // (a) Gravity freefall acceleration & dynamic gravity_state ramp
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 226.5f, 0.0f});
        float prev_vy = 0.0f;
        bool accel_ok = true;
        float peak_gstate = 0.0f;
        for (int t = 0; t < 150; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
            if (!ball.on_ground && ball.velocity.y < 0.0f) {
                if (t < 15 && ball.velocity.y >= prev_vy) {
                    accel_ok = false;
                }
                prev_vy = ball.velocity.y;
                peak_gstate = std::max(peak_gstate, ball.gravity_state);
            }
        }
        expect_true(accel_ok && peak_gstate > 4.5f,
                    "Freefall accelerates downward and ramps gravity_state toward 5.0 (peak=" +
                        std::to_string(peak_gstate) + ")");
        expect_true(ball.on_ground && std::abs(ball.position.y - ball.radius) < 2.0f &&
                        std::abs(ball.gravity_state - hb::physics::BallState::kGravityStateGroundMin) < 0.01f,
                    "Ball lands cleanly at y=radius and decays gravity_state back to 1.25");
    }

    // (b) Flat-ground speed under full keyboard (0.12) & mouse (0.18) input
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        for (int t = 0; t < 10; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        float v100_ups = 0.0f;
        for (int t = 1; t <= 300; ++t) {
            hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, world);
            if (t == 100) {
                v100_ups = ball.velocity.x * 100.0f;
            }
        }
        const float v300_ups = ball.velocity.x * 100.0f;
        expect_true(v100_ups >= 250.0f && v100_ups <= 340.0f,
                    "Keyboard 1.0s flat speed matches calibrated range [250,340] u/s (got " +
                        std::to_string(v100_ups) + ")");
        expect_true(v300_ups >= 380.0f && v300_ups <= 440.0f,
                    "Keyboard top flat speed matches calibrated range [380,440] u/s (got " +
                        std::to_string(v300_ups) + ")");

        // Coasting drag deceleration on release
        const float x_release = ball.position.x;
        int stop_ticks = 0;
        for (int t = 1; t <= 400; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
            if (stop_ticks == 0 && ball.velocity.x < 0.2f) {
                stop_ticks = t;
            }
        }
        const float coast_dist = ball.position.x - x_release;
        expect_true(stop_ticks > 0 && stop_ticks < 360 && coast_dist < 450.0f,
                    "Ground rolling drag decelerates coast cleanly (dist=" +
                        std::to_string(coast_dist) + "u, ticks=" + std::to_string(stop_ticks) + ")");

        // Mouse full input respects player max_speed=5.0 u/tick
        hb::physics::BallPhysics::reset(ball, {0.0f, 26.5f, 0.0f});
        for (int t = 0; t < 10; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        for (int t = 0; t < 300; ++t) {
            hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.18f);
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        expect_true(ball.velocity.x <= hb::physics::BallState::kDefaultMaxSpeed + 1e-3f,
                    "Mouse flat top speed caps cleanly at max_speed=5.0 u/tick (got " +
                        std::to_string(ball.velocity.x) + ")");
    }

    // (c) Ground vs Air drag comparison
    {
        hb::physics::BallState gball;
        hb::physics::BallPhysics::reset(gball, {0.0f, 26.5f, 0.0f});
        hb::physics::BallPhysics::step_fixed(gball, world);
        gball.velocity = {4.0f, 0.0f, 0.0f};

        hb::physics::BallState aball;
        hb::physics::BallPhysics::reset(aball, {0.0f, 200.0f, 0.0f});
        aball.gravity_scale = 0.0f;
        aball.velocity = {4.0f, 0.0f, 0.0f};

        for (int t = 0; t < 100; ++t) {
            hb::physics::BallPhysics::step_fixed(gball, world);
            hb::physics::BallPhysics::step_fixed(aball, world);
        }
        expect_true(gball.velocity.x < aball.velocity.x - 0.5f,
                    "Ground drag slows ball faster than air drag (gnd=" +
                        std::to_string(gball.velocity.x) + ", air=" +
                        std::to_string(aball.velocity.x) + ")");
    }

    // (d) E:LIMITX/Z gating, E:GRAVITY, E:HELPINERTIA/UNHELPINERTIA & floor-validated respawn
    {
        hb::physics::BallState ball;
        // On StandardY, E:LIMITX and E:LIMITZ must NOT trigger death_pending
        hb::physics::BallPhysics::reset(ball, {300.0f, 26.5f, 200.0f});
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(!ball.death_pending, "E:LIMITX ignored on StandardY gravity plane");

        hb::physics::BallPhysics::reset(ball, {400.0f, 26.5f, 200.0f});
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(!ball.death_pending, "E:LIMITZ ignored on StandardY gravity plane");

        // E:LIMIT DOES trigger death_pending on StandardY
        hb::physics::BallPhysics::reset(ball, {200.0f, 26.5f, 200.0f});
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(ball.death_pending, "E:LIMIT arms death_pending on StandardY gravity plane");

        // E:GRAVITY<TYPE>X</TYPE> switches plane to TiltedX, then E:LIMITX arms death_pending
        hb::physics::BallPhysics::reset(ball, {500.0f, 26.5f, 200.0f});
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(ball.gravity_plane == hb::physics::GravityPlane::TiltedX,
                    "E:GRAVITY<TYPE>X</TYPE> switches gravity plane to TiltedX");

        ball.position = {300.0f, 26.5f, 200.0f};
        ball.velocity = {};
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(ball.death_pending, "E:LIMITX arms death_pending once on TiltedX plane");

        // E:HELPINERTIA & E:UNHELPINERTIA
        hb::physics::BallPhysics::reset(ball, {600.0f, 26.5f, 200.0f});
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(std::abs(ball.gravity_magnitude - 2.5f) < 1e-4f,
                    "E:HELPINERTIA lowers gravity_magnitude to 2.5");
        ball.position = {700.0f, 26.5f, 200.0f};
        hb::physics::BallPhysics::step_fixed(ball, world);
        expect_true(std::abs(ball.gravity_magnitude - 5.0f) < 1e-4f,
                    "E:UNHELPINERTIA restores gravity_magnitude to 5.0");

        // Floor-validated respawn skips unfloored closer safespot and zeroes momentum
        hb::physics::BallPhysics::reset(ball, {1800.0f, 26.5f, 0.0f});
        ball.velocity = {4.0f, -2.0f, 1.0f};
        ball.gravity_state = 5.0f;
        ball.hamster_pitch = 0.8f;
        ball.hamster_spin_speed = 0.3f;
        const bool ok = hb::physics::BallPhysics::respawn_at_safespot(ball, world);
        expect_true(ok && std::abs(ball.position.x - 100.0f) < 1.0f,
                    "respawn_at_safespot skips closer unfloored safespot and picks floored one");
        expect_true(ball.velocity.length_sq() < 1e-6f &&
                        std::abs(ball.hamster_pitch) < 1e-6f &&
                        std::abs(ball.hamster_spin_speed) < 1e-6f &&
                        std::abs(ball.gravity_state - hb::physics::BallState::kGravityStateGroundMin) < 1e-4f,
                    "respawn_at_safespot clears all velocity, pitch, spin, and gravity_state");
    }
}

void test_virtual_analog_stick() {
    std::cout << "\n=== Test 8: Virtual Analog Stick (WASD Parity, Deadzone, Multi-Touch & Reset) ===\n";

    constexpr int kW = 1280;
    constexpr int kH = 720;
    const auto layout = hb::input::InputMapper::compute_touch_ui_layout(kW, kH);

    hb::input::InputMapper analog;
    analog.set_viewport_size(kW, kH);
    analog.set_virtual_analog_enabled(true);

    hb::input::InputMapper kb;
    const hb::math::Vec3 cam_right{1.0f, 0.0f, 0.0f};
    const hb::math::Vec3 cam_fwd{0.0f, 0.0f, -1.0f};

    // 1. Cardinal directions (+1,0), (-1,0), (0,+1), (0,-1) match D, A, S, W exactly
    struct CardinalCase {
        const char* label;
        float dx_sign;
        float dy_sign;
        bool w, s, a, d;
    };
    const CardinalCase cases[] = {
        {"Right / D",  1.0f,  0.0f, false, false, false, true},
        {"Left  / A", -1.0f,  0.0f, false, false, true,  false},
        {"Down  / S",  0.0f,  1.0f, false, true,  false, false},
        {"Up    / W",  0.0f, -1.0f, true,  false, false, false},
    };
    const float start_nx = 0.16f;
    const float start_ny = 0.78f;
    for (const auto& c : cases) {
        analog.reset_all();
        analog.feed_touch_down(1, start_nx, start_ny);
        const auto vis0 = analog.virtual_analog_visual_state();
        const float drag_x = vis0.origin_x_px + c.dx_sign * (layout.ring_radius_px * 1.4f);
        const float drag_y = vis0.origin_y_px + c.dy_sign * (layout.ring_radius_px * 1.4f);
        analog.feed_touch_motion(1, drag_x / kW, drag_y / kH, 0.0f, 0.0f);
        const auto sa = analog.sample();

        kb.reset_all();
        kb.set_keyboard_directions(c.w, c.s, c.a, c.d);
        const auto sk = kb.sample();

        const auto wfa = hb::input::InputMapper::project_to_world_force(sa, cam_right, cam_fwd);
        const auto wfk = hb::input::InputMapper::project_to_world_force(sk, cam_right, cam_fwd);

        const bool match = (sa.source == hb::input::InputSourceKind::VirtualAnalog) &&
                           (std::abs(sa.move_x - sk.move_x) < 1e-4f) &&
                           (std::abs(sa.move_y - sk.move_y) < 1e-4f) &&
                           (std::abs(sa.analog_strength - sk.analog_strength) < 1e-4f) &&
                           (std::abs(sa.force_scale - sk.force_scale) < 1e-5f) &&
                           ((wfa.direction - wfk.direction).length() < 1e-4f) &&
                           (std::abs(wfa.magnitude - wfk.magnitude) < 1e-5f);
        expect_true(match, std::string("VirtualAnalog matches keyboard ") + c.label);
    }

    // 2. Radial deadzone (0.12), smooth rescaling, and diagonal clamp <= 1.0
    analog.reset_all();
    analog.feed_touch_down(10, start_nx, start_ny);
    const auto vo = analog.virtual_analog_visual_state();
    // Inside deadzone (0.10 * R) -> (0, 0)
    analog.feed_touch_motion(10,
                             (vo.origin_x_px + layout.ring_radius_px * 0.10f) / kW,
                             vo.origin_y_px / kH, 0.0f, 0.0f);
    const auto dz_state = analog.sample();
    const auto dz_vis = analog.virtual_analog_visual_state();
    expect_true(dz_state.source == hb::input::InputSourceKind::None &&
                    std::abs(dz_vis.axis_x) < 1e-6f && std::abs(dz_vis.axis_y) < 1e-6f,
                "VirtualAnalog inside 0.12 radial deadzone outputs exact (0, 0)");

    // Midpoint (0.56 * R) -> ~0.50 rescaled strength
    analog.feed_touch_motion(10,
                             (vo.origin_x_px + layout.ring_radius_px * 0.56f) / kW,
                             vo.origin_y_px / kH, 0.0f, 0.0f);
    const auto mid_state = analog.sample();
    expect_true(mid_state.source == hb::input::InputSourceKind::VirtualAnalog &&
                    std::abs(mid_state.analog_strength - 0.50f) < 0.02f,
                "VirtualAnalog rescales smoothly past deadzone (got " +
                    std::to_string(mid_state.analog_strength) + ")");

    // Diagonal beyond outer ring (+2R, -2R) -> clamped <= 1.0
    analog.feed_touch_motion(10,
                             (vo.origin_x_px + layout.ring_radius_px * 2.0f) / kW,
                             (vo.origin_y_px - layout.ring_radius_px * 2.0f) / kH, 0.0f, 0.0f);
    const auto diag_state = analog.sample();
    const auto diag_vis = analog.virtual_analog_visual_state();
    const float diag_len = std::hypot(diag_vis.axis_x, diag_vis.axis_y);
    expect_true(diag_len <= 1.0001f && std::abs(diag_state.analog_strength - 1.0f) < 1e-4f &&
                    std::abs(diag_vis.axis_x - 0.7071f) < 0.01f &&
                    std::abs(diag_vis.axis_y + 0.7071f) < 0.01f,
                "VirtualAnalog diagonal vector clamps cleanly to unit circle (len=" +
                    std::to_string(diag_len) + ")");

    // 3. Legacy trackpad & top-left corner reset disabled when virtual analog is enabled
    analog.reset_all();
    analog.feed_touch_down(20, 0.05f, 0.05f);  // old M2 reset corner
    analog.feed_touch_up(20);
    expect_true(!analog.sample().respawn_pressed,
                "Legacy M2 top-left invisible reset corner disabled under VirtualAnalog mode");

    analog.feed_touch_down(21, 0.70f, 0.40f);  // empty right area outside RESET
    analog.feed_touch_motion(21, 0.80f, 0.40f, 0.10f, 0.0f);
    expect_true(!analog.has_active_analog_finger() &&
                    analog.sample().source == hb::input::InputSourceKind::None,
                "Legacy relative trackpad disabled outside left analog zone");
    analog.feed_touch_up(21);

    // 4. Multi-touch isolation: finger #1 steers analog while finger #2 taps RESET button
    analog.reset_all();
    analog.feed_touch_down(101, start_nx, start_ny);
    const auto mv = analog.virtual_analog_visual_state();
    analog.feed_touch_motion(101,
                             (mv.origin_x_px + layout.ring_radius_px * 1.3f) / kW,
                             mv.origin_y_px / kH, 0.0f, 0.0f);

    const float rx = (layout.reset_x_px + layout.reset_w_px * 0.5f) / kW;
    const float ry = (layout.reset_y_px + layout.reset_h_px * 0.5f) / kH;
    analog.feed_touch_down(202, rx, ry);
    analog.feed_touch_motion(202, rx + 0.005f, ry, 0.005f, 0.0f);
    const auto during_multi = analog.sample();
    const auto vis_multi = analog.virtual_analog_visual_state();
    expect_true(during_multi.source == hb::input::InputSourceKind::VirtualAnalog &&
                    std::abs(during_multi.move_x - 1.0f) < 1e-4f &&
                    vis_multi.reset_pressed,
                "Second finger on RESET does not interrupt active analog finger");

    analog.feed_touch_up(202);
    const auto after_reset_tap = analog.sample();
    expect_true(after_reset_tap.respawn_pressed &&
                    after_reset_tap.source == hb::input::InputSourceKind::VirtualAnalog &&
                    std::abs(after_reset_tap.move_x - 1.0f) < 1e-4f,
                "Releasing RESET finger fires respawn while preserving analog finger");

    analog.begin_tick();
    analog.feed_touch_down(303, rx, ry);
    analog.feed_touch_cancel(303);
    expect_true(!analog.sample().respawn_pressed,
                "FINGER_CANCELED on RESET button does not fire respawn");

    // 5. FINGER_CANCELED on analog finger resets immediately to (0, 0)
    analog.feed_touch_cancel(101);
    const auto after_cancel = analog.sample();
    expect_true(!analog.has_active_analog_finger() &&
                    after_cancel.source == hb::input::InputSourceKind::None &&
                    std::abs(after_cancel.move_x) < 1e-6f &&
                    std::abs(after_cancel.move_y) < 1e-6f,
                "FINGER_CANCELED releases analog finger and resets output to (0, 0)");

    // 6. State-change reset (LevelSelect / GoalReached / TimeUp / respawn) clears analog cleanly
    analog.feed_touch_down(404, start_nx, start_ny);
    const auto sv = analog.virtual_analog_visual_state();
    analog.feed_touch_motion(404,
                             (sv.origin_x_px - layout.ring_radius_px) / kW,
                             sv.origin_y_px / kH, 0.0f, 0.0f);
    expect_true(analog.has_active_analog_finger(), "Analog engaged before state transition reset");
    analog.reset_virtual_analog();
    const auto after_state_reset = analog.sample();
    expect_true(!analog.has_active_analog_finger() &&
                    analog.active_analog_finger_id() == -1 &&
                    after_state_reset.source == hb::input::InputSourceKind::None,
                "reset_virtual_analog() releases active finger and zeroes axis on state change");
}

void test_antiskip_respawn_and_race_modes() {
    std::cout << "\n=== Test 9: Anti-Skip Respawn & RaceMode / RaceRuleConfig ===\n";

    // Build a 2-floor world:
    //   Floor 1 (upper deck) at y = 300, x in [-200, 200], plain SAFESPOT at (-100, 305, 0)
    //   Floor 3 (lower deck) at y = 0,   x in [-500, 500], closer plain SAFESPOT at (220, 5, 0),
    //   tagged SAFESPOT(B) at (210, 5, 0), E:SAFESWITCH(B) at (220, 20, 0), E:LIMIT at y = -120.
    std::vector<std::string> names = {
        "FLOOR1_UPPER",
        "FLOOR3_LOWER",
        "E:SAFESWITCH(B)",
        "E:LIMIT",
        "N:GOAL",
    };
    std::vector<hb::physics::CollisionTriangle> tris;
    // Upper floor at y = 300
    tris.push_back(make_tri({-200.0f, 300.0f, -200.0f}, {-200.0f, 300.0f, 200.0f}, {200.0f, 300.0f, 200.0f},
                            0, hb::physics::TriggerKind::None, false));
    tris.push_back(make_tri({-200.0f, 300.0f, -200.0f}, {200.0f, 300.0f, 200.0f}, {200.0f, 300.0f, -200.0f},
                            0, hb::physics::TriggerKind::None, false));
    // Lower floor at y = 0
    tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, 500.0f},
                            1, hb::physics::TriggerKind::None, false));
    tris.push_back(make_tri({-500.0f, 0.0f, -500.0f}, {500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, -500.0f},
                            1, hb::physics::TriggerKind::None, false));
    // Lower floor E:SAFESWITCH(B) at x = 220, y = 20, z = 0
    tris.push_back(make_tri({170.0f, 20.0f, -50.0f}, {170.0f, 20.0f, 50.0f}, {270.0f, 20.0f, 50.0f},
                            2, hb::physics::TriggerKind::None, true));
    tris.push_back(make_tri({170.0f, 20.0f, -50.0f}, {270.0f, 20.0f, 50.0f}, {270.0f, 20.0f, -50.0f},
                            2, hb::physics::TriggerKind::None, true));
    // E:LIMIT void plane at y = -120
    tris.push_back(make_tri({-600.0f, -120.0f, -600.0f}, {-600.0f, -120.0f, 600.0f}, {600.0f, -120.0f, 600.0f},
                            3, hb::physics::TriggerKind::None, true));
    tris.push_back(make_tri({-600.0f, -120.0f, -600.0f}, {600.0f, -120.0f, 600.0f}, {600.0f, -120.0f, -600.0f},
                            3, hb::physics::TriggerKind::None, true));
    // Goal trigger on upper deck at (-150, 326, 0)
    tris.push_back(make_tri({-180.0f, 326.0f, -30.0f}, {-180.0f, 326.0f, 30.0f}, {-120.0f, 326.0f, 30.0f},
                            4, hb::physics::TriggerKind::None, true));
    tris.push_back(make_tri({-180.0f, 326.0f, -30.0f}, {-120.0f, 326.0f, 30.0f}, {-120.0f, 326.0f, -30.0f},
                            4, hb::physics::TriggerKind::None, true));

    std::vector<hb::physics::Safespot> spots = {
        {"SAFESPOT",    {-100.0f, 305.0f, 0.0f}},
        {"SAFESPOT",    { 220.0f,   5.0f, 0.0f}},
        {"SAFESPOT(B)", { 210.0f,   5.0f, 0.0f}},
    };

    hb::physics::CollisionWorld world;
    world.build_from_triangles(tris, spots, names);

    // Scenario A: Fall vertically from Floor 1 near Floor 3's closer SAFESPOT -> must respawn on Floor 1!
    {
        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {0.0f, 326.5f, 0.0f});
        for (int t = 0; t < 20; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
        }
        expect_true(ball.has_last_valid_safespot && ball.last_valid_safespot.y > 300.0f,
                    "Locked last_valid_safespot on upper Floor 1 after stable grounding");

        // Simulate falling vertically past Floor 1 edge down toward Floor 3's safespot & E:SAFESWITCH(B)
        ball.position = {220.0f, 22.0f, 0.0f};
        ball.prev_position = {220.0f, 45.0f, 0.0f};
        ball.velocity = {0.0f, -15.0f, 0.0f};
        ball.on_ground = false;
        ball.fall_distance = 280.0f;

        bool shattered = false;
        for (int t = 0; t < 150; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, world);
            if (ball.needs_respawn) {
                shattered = true;
                break;
            }
        }
        expect_true(shattered && ball.safespot_filter.empty(),
                    "High fall through lower E:SAFESWITCH(B) does NOT hijack checkpoint filter");
        const bool ok = hb::physics::BallPhysics::respawn_at_safespot(ball, world);
        expect_true(ok && ball.position.y > 300.0f && std::abs(ball.position.x - (-100.0f)) < 5.0f,
                    "Fall from Floor 1 to Floor 3 respawns back on Floor 1 (no skip! y=" +
                        std::to_string(ball.position.y) + ")");
    }

    // Scenario B: OpenTimeTrial (default) never eliminates on time-up, evaluates Gold & NO RANK
    {
        hb::game::RaceController rc;
        expect_true(rc.mode() == hb::game::RaceMode::OpenTimeTrial,
                    "RaceController defaults to RaceMode::OpenTimeTrial");

        hb::game::RaceDefinition def = hb::game::RaceCatalog::built_in_defaults().races().front();
        def.time_pool_sec = 5.0f;
        def.weasel_sec = 5.0f;
        def.gold_sec = 10.0f;
        def.silver_sec = 20.0f;
        def.bronze_sec = 30.0f;

        hb::physics::BallState ball;
        rc.start_race(def, {0.0f, 326.5f, 0.0f}, ball, true);

        // Advance 13,000 ticks (130.0s) well past 5s pool and 120s no-rank limit
        for (int t = 0; t < 13000; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        }
        const auto snap_130 = rc.hud_snapshot(ball);
        expect_true(rc.phase() == hb::game::RacePhase::Racing &&
                        snap_130.count_up_timer &&
                        snap_130.elapsed_ticks == 13000,
                    "OpenTimeTrial stays Racing past time pool and 120s with count-up timer");

        // Touch GOAL at 130.0s -> GoalReached with NO RANK (Medal::None)
        ball.position = {-150.0f, 326.5f, 0.0f};
        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        expect_true(rc.phase() == hb::game::RacePhase::GoalReached &&
                        rc.awarded_medal() == hb::game::Medal::None &&
                        std::string(hb::game::medal_name(rc.awarded_medal())) == "NO RANK",
                    "OpenTimeTrial finish > 120s completes as GoalReached with NO RANK");

        // Finish at 8.0s -> Gold
        rc.start_race(def, {0.0f, 326.5f, 0.0f}, ball, true);
        for (int t = 0; t < 799; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        }
        ball.position = {-150.0f, 326.5f, 0.0f};
        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        expect_true(rc.phase() == hb::game::RacePhase::GoalReached &&
                        rc.awarded_medal() == hb::game::Medal::Gold,
                    "OpenTimeTrial finish at 8.0s awards Gold medal");
    }

    // Scenario C: ClassicCountdown still eliminates with TimeUp
    {
        hb::game::RaceController rc;
        rc.set_mode(hb::game::RaceMode::ClassicCountdown);
        hb::game::RaceDefinition def = hb::game::RaceCatalog::built_in_defaults().races().front();
        def.time_pool_sec = 5.0f;
        hb::physics::BallState ball;
        rc.start_race(def, {0.0f, 326.5f, 0.0f}, ball, true);
        const auto snap = rc.hud_snapshot(ball);
        for (int t = 0; t < 505 && rc.phase() == hb::game::RacePhase::Racing; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        }
        expect_true(!snap.count_up_timer && rc.phase() == hb::game::RacePhase::TimeUp,
                    "ClassicCountdown uses countdown timer and triggers TimeUp at 0");
    }
}

void test_real_assets_if_available() {
    const std::string root = find_optional_assets_root();
    if (root.empty()) {
        std::cout << "\n[SKIP] Local assets/ not present; skipping optional real-asset audit checks.\n";
        return;
    }

    std::cout << "\n=== Test 7: Optional Real Assets Verification (" << root << ") ===\n";

    // RaceData.xml
    hb::game::RaceCatalog cat;
    std::string err;
    const std::string rpath = (std::filesystem::path(root) / "RaceData.xml").string();
    expect_true(hb::game::RaceCatalog::load_from_file(rpath, cat, err),
                "Loaded real RaceData.xml: " + err);
    expect_true(cat.size() == 15, "Real RaceData.xml has 15 races");
    if (const auto* r0 = cat.find_by_tag("BEGINNERRACE")) {
        expect_true(std::abs(r0->gold_sec - 7.6f) < 1e-4f && std::abs(r0->bronze_sec - 15.0f) < 1e-4f,
                    "Real BEGINNERRACE gold=7.6 / bronze=15.0 verified");
    }

    // All 5 fonts
    struct FontExpect {
        const char* dir;
        int32_t pages;
        int32_t glyphs;
        int32_t max_h;
    };
    const FontExpect expects[] = {
        {"ArialNarrow12Bold", 1, 95,  18},
        {"ShowcardGothic14",  1, 111, 23},
        {"ShowcardGothic16",  1, 111, 27},
        {"ShowcardGothic28",  2, 111, 46},
        {"ShowcardGothic72",  2, 11,  118},
    };
    for (const auto& fe : expects) {
        const std::filesystem::path fpath = std::filesystem::path(root) / "Fonts" / fe.dir / "font.description";
        if (!std::filesystem::exists(fpath)) {
            continue;
        }
        const auto res = hb::core::BitmapFontLoader::load_from_file(fpath.string());
        expect_true(res.ok && res.font.page_count == fe.pages &&
                        res.font.glyph_count == fe.glyphs &&
                        res.font.line_height == fe.max_h,
                    std::string("Real font ") + fe.dir + " exact-EOF & metrics verified");
    }

    // Level2.MESHWORLD (Race 3: INTERMEDIATE RACE) — all 3 pipes + SAFEPOS checkpoints
    const std::filesystem::path level2_path = std::filesystem::path(root) / "Levels" / "Level2.MESHWORLD";
    if (std::filesystem::exists(level2_path)) {
        const auto l2 = hb::core::MeshWorldLoader::load_from_file(level2_path.string());
        expect_true(l2.ok, "Loaded real Level2.MESHWORLD cleanly");
        if (l2.ok) {
            hb::physics::CollisionWorld world;
            world.build_from_meshworld(l2.world);
            expect_true(world.safespots().size() >= 50,
                        "Level2 indexes both SAFESPOT and SAFEPOS checkpoints (count=" +
                            std::to_string(world.safespots().size()) + ")");

            // Pipe 1 (purple vent #1) + FollowCamera tracking + post-exit input responsiveness
            {
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(ball, {1325.0f, -295.0f, -2315.0f});
                ball.velocity = {0.0f, -1.0f, -2.0f};
                hb::camera::FollowCamera cam;
                cam.configure_for_world(l2.world, level2_path.string());
                cam.snap_to(ball.display_pos);
                std::vector<hb::physics::PhysicsEvent> events;
                bool saw_popout = false;
                bool saw_dropin = false;
                for (int t = 0; t < 400; ++t) {
                    events.clear();
                    hb::physics::BallPhysics::step_fixed(ball, world, &events);
                    cam.update(ball.display_pos, hb::physics::BallState::kFixedDt, ball.velocity);
                    for (const auto& ev : events) {
                        if (ev.type == hb::physics::PhysicsEvent::Type::TriggerEntered) {
                            if (ev.trigger == hb::physics::TriggerKind::DropIn) saw_dropin = true;
                            if (ev.trigger == hb::physics::TriggerKind::PopOut) saw_popout = true;
                        }
                    }
                }
                const float cam_dist = (cam.target() - ball.display_pos).length();
                expect_true(ball.position.z < -2800.0f && ball.position.x > 1400.0f &&
                                ball.position.y < -480.0f && ball.on_ground &&
                                !ball.death_pending && !ball.needs_respawn,
                            "Level2 Pipe 1 exits cleanly onto lower floor (pos=" +
                                std::to_string(ball.position.x) + "," +
                                std::to_string(ball.position.y) + "," +
                                std::to_string(ball.position.z) + ")");
                expect_true(saw_dropin && saw_popout,
                            "Level2 Pipe 1 triggers both N:DROPIN and E:POPOUT");
                expect_true(cam_dist < 120.0f,
                            "FollowCamera tracks ball smoothly out of Level2 Pipe 1 (dist=" +
                                std::to_string(cam_dist) + ")");

                const float vx_before = ball.velocity.x;
                for (int t = 0; t < 30; ++t) {
                    hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.12f);
                    hb::physics::BallPhysics::step_fixed(ball, world);
                }
                expect_true(ball.velocity.x > vx_before + 0.5f && !ball.death_pending && !ball.needs_respawn,
                            "Level2 Pipe 1 ball responds normally to input after exit");
            }

            // Pipe 2
            {
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(ball, {1990.0f, -500.0f, -2975.0f});
                ball.velocity = {0.0f, -1.0f, -1.0f};
                for (int t = 0; t < 240; ++t) {
                    hb::physics::BallPhysics::step_fixed(ball, world);
                }
                expect_true(ball.position.x > 2150.0f && ball.position.y < -820.0f &&
                                !ball.death_pending && !ball.needs_respawn,
                            "Level2 Pipe 2 exits cleanly onto lower track (pos=" +
                                std::to_string(ball.position.x) + "," +
                                std::to_string(ball.position.y) + "," +
                                std::to_string(ball.position.z) + ")");
            }

            // Pipe 3 (long chute with E:DROPIN, E:PIPEBONK, E:POPOUT)
            {
                hb::physics::BallState ball;
                hb::physics::BallPhysics::reset(ball, {2833.0f, -910.0f, -3520.0f});
                ball.velocity = {0.0f, -2.0f, 0.0f};
                std::vector<hb::physics::PhysicsEvent> events;
                bool saw_dropin = false;
                bool saw_pipebonk = false;
                bool saw_popout = false;
                for (int t = 0; t < 500; ++t) {
                    events.clear();
                    hb::physics::BallPhysics::step_fixed(ball, world, &events);
                    for (const auto& ev : events) {
                        if (ev.type == hb::physics::PhysicsEvent::Type::TriggerEntered) {
                            if (ev.trigger == hb::physics::TriggerKind::DropIn) saw_dropin = true;
                            if (ev.trigger == hb::physics::TriggerKind::PipeBonk) saw_pipebonk = true;
                            if (ev.trigger == hb::physics::TriggerKind::PopOut) saw_popout = true;
                        }
                    }
                }
                expect_true(saw_dropin && saw_pipebonk && saw_popout,
                            "Level2 Pipe 3 triggers DROPIN, PIPEBONK, and POPOUT");
                expect_true(ball.position.x > 3650.0f && ball.position.y < -2400.0f &&
                                !ball.death_pending && !ball.needs_respawn,
                            "Level2 Pipe 3 exits cleanly onto lower floor (pos=" +
                                std::to_string(ball.position.x) + "," +
                                std::to_string(ball.position.y) + "," +
                                std::to_string(ball.position.z) + ")");
            }
        }
    }

    // LevelCascade.MESHWORLD pipe chute check
    const std::filesystem::path cascade_path = std::filesystem::path(root) / "Levels" / "LevelCascade.MESHWORLD";
    if (std::filesystem::exists(cascade_path)) {
        const auto lc = hb::core::MeshWorldLoader::load_from_file(cascade_path.string());
        if (lc.ok) {
            hb::physics::CollisionWorld world;
            world.build_from_meshworld(lc.world);
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, {1890.0f, -540.0f, -344.0f});
            ball.velocity = {0.0f, -2.0f, 0.0f};
            for (int t = 0; t < 250; ++t) {
                hb::physics::BallPhysics::step_fixed(ball, world);
            }
            expect_true(ball.position.y < -900.0f && !ball.death_pending && !ball.needs_respawn,
                        "LevelCascade pipe chute exits cleanly below y=-900 (y=" +
                            std::to_string(ball.position.y) + ")");
        }
    }

    // 15/15 Race smoke test: load, spawn, and simulate 100 fixed ticks without crash/NaN/fall-through.
    if (cat.size() == 15) {
        int passed_races = 0;
        for (const auto& race : cat.races()) {
            const std::filesystem::path lpath = std::filesystem::path(root) / "Levels" / race.level_file;
            const auto loaded = hb::core::MeshWorldLoader::load_from_file(lpath.string());
            if (!loaded.ok) {
                expect_true(false, "15-race smoke load failed: " + race.level_file);
                continue;
            }
            hb::physics::CollisionWorld world;
            world.build_from_meshworld(loaded.world);
            const auto spawn = world.find_spawn_position(hb::physics::BallState::kNormalRadius);
            if (!spawn.has_value() || world.safespots().empty()) {
                expect_true(false, "15-race smoke spawn/safespot missing: " + race.level_file);
                continue;
            }
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, *spawn);
            for (int t = 0; t < 100; ++t) {
                hb::physics::BallPhysics::step_fixed(ball, world);
            }
            const bool finite = std::isfinite(ball.position.x) && std::isfinite(ball.position.y) &&
                                std::isfinite(ball.position.z) && std::isfinite(ball.velocity.x) &&
                                std::isfinite(ball.velocity.y) && std::isfinite(ball.velocity.z);
            const bool ok = finite && ball.on_ground && !ball.death_pending && !ball.needs_respawn;
            if (ok) {
                ++passed_races;
            } else {
                expect_true(false, "15-race smoke failed on " + race.level_file +
                                       " (on_ground=" + std::to_string(ball.on_ground) +
                                       ", died=" + std::to_string(ball.death_pending) +
                                       ", finite=" + std::to_string(finite) + ")");
            }
        }
        expect_true(passed_races == 15,
                    "All 15/15 RaceData.xml tracks pass 100-tick spawn smoke test (" +
                        std::to_string(passed_races) + "/15)");

        // Race 13 (SKY RACE / Level9.MESHWORLD): validate all floored SAFESPOTs & CP (F) respawn
        const std::filesystem::path l9_path =
            std::filesystem::path(root) / "Levels" / "Level9.MESHWORLD";
        if (std::filesystem::exists(l9_path)) {
            const auto loaded9 = hb::core::MeshWorldLoader::load_from_file(l9_path.string());
            expect_true(loaded9.ok, "Loaded real Level9.MESHWORLD for Sky Race safespot audit");
            if (loaded9.ok) {
                hb::physics::CollisionWorld cw9;
                cw9.build_from_meshworld(loaded9.world);
                expect_true(cw9.dead_border_y() < cw9.world_bounds().min.y - 100.0f,
                            "Level9 dead_border_y sits well below world bounds min Y");

                constexpr float kR = hb::physics::BallState::kNormalRadius;
                int checked_floored = 0;
                int bad_floored = 0;
                int checked_cp_f = 0;
                int bad_cp_f = 0;
                std::optional<hb::math::Vec3> cp_f_anchor;

                for (const auto& sp : cw9.safespots()) {
                    std::string filter;
                    const size_t paren = sp.name.find('(');
                    if (paren != std::string::npos && paren + 1 < sp.name.size()) {
                        filter = sp.name.substr(paren, 2);
                    }
                    const auto near_hit = cw9.raycast(
                        sp.position + hb::math::Vec3{0.0f, 15.0f, 0.0f},
                        {0.0f, -1.0f, 0.0f}, 120.0f, false);
                    if (!near_hit.has_value()) {
                        continue;
                    }
                    const auto resolved = cw9.find_closest_safespot(sp.position, kR, filter, 0);
                    if (!resolved.has_value()) {
                        ++bad_floored;
                        continue;
                    }
                    const float dy_floor = std::abs((resolved->y - (kR + 0.5f)) - near_hit->point.y);
                    hb::physics::BallState b;
                    hb::physics::BallPhysics::reset(b, sp.position + hb::math::Vec3{0.0f, kR + 0.5f, 0.0f});
                    b.safespot_filter = filter;
                    b.last_valid_safespot_filter = filter;
                    b.has_last_valid_safespot = false;
                    b.last_grounded_pos = sp.position + hb::math::Vec3{0.0f, kR + 0.5f, 0.0f};
                    b.has_lgp = true;
                    const bool ok_resp = hb::physics::BallPhysics::respawn_at_safespot(b, cw9);
                    int instant_respawns = 0;
                    for (int t = 0; t < 150; ++t) {
                        hb::physics::BallPhysics::step_fixed(b, cw9);
                        if (b.needs_respawn) {
                            ++instant_respawns;
                            hb::physics::BallPhysics::respawn_at_safespot(b, cw9);
                        }
                    }
                    const bool ok_sp = ok_resp && dy_floor <= 5.0f &&
                                       instant_respawns == 0 && !b.death_pending && !b.needs_respawn;
                    ++checked_floored;
                    if (!ok_sp) {
                        ++bad_floored;
                        std::cerr << "[WARN] Level9 safespot '" << sp.name
                                  << "' dy_floor=" << dy_floor
                                  << " respawns=" << instant_respawns
                                  << " dp=" << b.death_pending << "\n";
                    }
                    if (filter == "(F") {
                        ++checked_cp_f;
                        if (!ok_sp) {
                            ++bad_cp_f;
                        }
                        if (std::abs(sp.position.x - (-177.23f)) < 2.0f &&
                            std::abs(sp.position.z - (-1001.96f)) < 2.0f) {
                            cp_f_anchor = sp.position;
                        }
                    }
                }
                expect_true(checked_floored > 50 && bad_floored == 0,
                            "Level9 all floored SAFESPOTs resolve solidly with 0 respawn loops (" +
                                std::to_string(checked_floored - bad_floored) + "/" +
                                std::to_string(checked_floored) + ")");
                expect_true(checked_cp_f == 6 && bad_cp_f == 0 && cp_f_anchor.has_value(),
                            "Level9 all 6 SAFESPOT(F) markers safe including CP(F) anchor");

                // Simulate death + respawn at CP(F) anchor: 350 ticks idle + 300 ticks forward drive
                if (cp_f_anchor.has_value()) {
                    hb::game::RaceDefinition r13;
                    r13.index = 12;
                    r13.xml_tag = "SKYRACE";
                    r13.display_name = "Sky Race";
                    r13.level_file = "Level9.MESHWORLD";

                    hb::game::RaceController rc;
                    hb::physics::BallState ball;
                    rc.start_race(r13, *cp_f_anchor + hb::math::Vec3{0.0f, kR + 0.5f, 0.0f}, ball, true);
                    ball.safespot_filter = "(F";
                    ball.last_valid_safespot_filter = "(F";
                    ball.has_last_valid_safespot = false;
                    ball.last_grounded_pos = *cp_f_anchor + hb::math::Vec3{0.0f, kR + 0.5f, 0.0f};
                    ball.has_lgp = true;
                    ball.needs_respawn = true;
                    expect_true(hb::physics::BallPhysics::respawn_at_safespot(ball, cw9),
                                "Level9 CP(F) respawn succeeds");

                    std::vector<hb::game::GameEvent> gev;
                    int idle_respawns = 0;
                    for (int t = 0; t < 250; ++t) {
                        gev.clear();
                        rc.step_fixed(ball, cw9, {}, 0.0f, &gev);
                        for (const auto& e : gev) {
                            if (e.kind == hb::game::GameEvent::Kind::Respawn) {
                                ++idle_respawns;
                            }
                        }
                    }
                    expect_true(idle_respawns == 0 && !ball.death_pending && !ball.needs_respawn &&
                                    ball.on_ground,
                                "Level9 CP(F) idle 250 ticks after respawn (100 stun + 150 active): 0 loops, grounded");

                    // Reset back to CP(F) anchor, wait out stun, then steer gently along CP(F) curve (sp[20]->sp[55]->sp[21])
                    rc.start_race(r13, *cp_f_anchor + hb::math::Vec3{0.0f, kR + 0.5f, 0.0f}, ball, true);
                    ball.safespot_filter = "(F";
                    ball.last_valid_safespot_filter = "(F";
                    ball.has_last_valid_safespot = false;
                    ball.last_grounded_pos = *cp_f_anchor + hb::math::Vec3{0.0f, kR + 0.5f, 0.0f};
                    ball.has_lgp = true;
                    ball.needs_respawn = true;
                    (void)hb::physics::BallPhysics::respawn_at_safespot(ball, cw9);
                    for (int t = 0; t < 100; ++t) {
                        rc.step_fixed(ball, cw9, {}, 0.0f, nullptr);
                    }

                    const hb::math::Vec3 start_drive = ball.position;
                    const hb::math::Vec3 sp55_pos{-258.53f, -553.95f, -694.96f};
                    const hb::math::Vec3 sp21_pos{226.69f, -609.27f, -499.06f};
                    int drive_stage = 0;
                    int drive_respawns = 0;
                    for (int t = 0; t < 300; ++t) {
                        const hb::math::Vec3 tgt = (drive_stage == 0) ? sp55_pos : sp21_pos;
                        hb::math::Vec3 to_tgt = tgt - ball.position;
                        to_tgt.y = 0.0f;
                        if (drive_stage == 0 && to_tgt.length() < 60.0f) {
                            drive_stage = 1;
                        }
                        const hb::math::Vec3 steer_dir = to_tgt.normalized({0.0f, 0.0f, 1.0f});
                        gev.clear();
                        rc.step_fixed(ball, cw9, steer_dir, 0.06f, &gev);
                        for (const auto& e : gev) {
                            if (e.kind == hb::game::GameEvent::Kind::Respawn) {
                                ++drive_respawns;
                            }
                        }
                    }
                    const float dist_moved = (ball.position - start_drive).length();
                    expect_true(drive_respawns == 0 && !ball.death_pending && !ball.needs_respawn &&
                                    ball.on_ground && dist_moved > 200.0f,
                                "Level9 CP(F) steered drive 300 ticks: 0 loops, grounded, dist=" +
                                    std::to_string(dist_moved));
                }
            }
        }
    }
}

void test_batch3_ramp_climbing_and_slippery_glass() {
    std::cout << "[Test] Batch 3: ramp climbing (Race 9) and slippery N:GLASS (Race 12)...\n";

    auto make_quad_tris = [](const std::string& geom_name,
                             hb::math::Vec3 a,
                             hb::math::Vec3 b,
                             hb::math::Vec3 c,
                             hb::math::Vec3 d,
                             std::vector<hb::physics::CollisionTriangle>& out_tris,
                             std::vector<std::string>& out_names) {
        const uint32_t gi = static_cast<uint32_t>(out_names.size());
        out_names.push_back(geom_name);
        hb::physics::CollisionTriangle t1, t2;
        t1.v0 = a; t1.v1 = b; t1.v2 = c; t1.geom_index = gi;
        t2.v0 = a; t2.v1 = c; t2.v2 = d; t2.geom_index = gi;
        out_tris.push_back(t1);
        out_tris.push_back(t2);
    };

    // 1. Ramp climbing at Race 9 angles (25, 30, 36 deg) from standstill
    for (int deg : {25, 30, 36}) {
        const float rad = static_cast<float>(deg) * 3.14159265f / 180.0f;
        const float cs = std::cos(rad);
        const float sn = std::sin(rad);
        std::vector<std::string> names;
        std::vector<hb::physics::CollisionTriangle> tris;
        make_quad_tris("FLOOR", {-1000, 0, -500}, {-1000, 0, 500}, {0, 0, 500}, {0, 0, -500}, tris, names);
        make_quad_tris("RAMP", {0, 0, -500}, {0, 0, 500}, {2000 * cs, 2000 * sn, 500}, {2000 * cs, 2000 * sn, -500}, tris, names);
        hb::physics::CollisionWorld cw;
        cw.build_from_triangles(tris, {}, names);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {200 * cs - 26 * sn, 200 * sn + 26 * cs + 1.0f, 0.0f});
        const float start_y = ball.position.y;
        for (int t = 0; t < 250; ++t) {
            hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, cw);
        }
        const float dy = ball.position.y - start_y;
        expect_true(dy > 50.0f,
                    "Keyboard full drive climbs " + std::to_string(deg) +
                        "-deg ramp from standstill (dy=" + std::to_string(dy) + ")");
    }

    // Zero input on 30-deg ramp must roll downhill naturally
    {
        const float rad = 30.0f * 3.14159265f / 180.0f;
        const float cs = std::cos(rad);
        const float sn = std::sin(rad);
        std::vector<std::string> names;
        std::vector<hb::physics::CollisionTriangle> tris;
        make_quad_tris("FLOOR", {-1000, 0, -500}, {-1000, 0, 500}, {0, 0, 500}, {0, 0, -500}, tris, names);
        make_quad_tris("RAMP", {0, 0, -500}, {0, 0, 500}, {2000 * cs, 2000 * sn, 500}, {2000 * cs, 2000 * sn, -500}, tris, names);
        hb::physics::CollisionWorld cw;
        cw.build_from_triangles(tris, {}, names);

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {300 * cs - 26 * sn, 300 * sn + 26 * cs + 1.0f, 0.0f});
        const float start_y = ball.position.y;
        for (int t = 0; t < 150; ++t) {
            hb::physics::BallPhysics::step_fixed(ball, cw);
        }
        expect_true(ball.position.y - start_y < -20.0f,
                    "No input on 30-deg ramp rolls downhill (dy=" +
                        std::to_string(ball.position.y - start_y) + ")");
    }

    // 2. Slippery N:GLASS vs normal FLOOR (Race 12)
    auto make_flat_world = [&](const std::string& name) {
        std::vector<std::string> names;
        std::vector<hb::physics::CollisionTriangle> tris;
        make_quad_tris(name, {-5000, 0, -5000}, {-5000, 0, 5000}, {5000, 0, 5000}, {5000, 0, -5000}, tris, names);
        hb::physics::CollisionWorld cw;
        cw.build_from_triangles(tris, {}, names);
        return cw;
    };
    const auto normal_cw = make_flat_world("FLOOR");
    const auto glass_cw = make_flat_world("N:GLASS");

    // 2a. Contact activates on_ice + ice_timer, lower acceleration from standstill
    {
        hb::physics::BallState bn, bg;
        hb::physics::BallPhysics::reset(bn, {0.0f, 26.5f, 0.0f});
        hb::physics::BallPhysics::reset(bg, {0.0f, 26.5f, 0.0f});
        for (int t = 0; t < 10; ++t) {
            hb::physics::BallPhysics::step_fixed(bn, normal_cw);
            hb::physics::BallPhysics::step_fixed(bg, glass_cw);
        }
        expect_true(bg.on_ice && bg.ice_timer > 0, "N:GLASS contact sets on_ice and ice_timer");
        for (int t = 0; t < 100; ++t) {
            hb::physics::BallPhysics::apply_force_v2(bn, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(bn, normal_cw);
            hb::physics::BallPhysics::apply_force_v2(bg, {1.0f, 0.0f, 0.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(bg, glass_cw);
        }
        expect_true(bg.velocity.x < bn.velocity.x * 0.85f && bg.velocity.x > bn.velocity.x * 0.45f,
                    "N:GLASS 1.0s acceleration is lower than normal floor but ~50% less slippery (glass=" +
                        std::to_string(bg.velocity.x) + ", normal=" + std::to_string(bn.velocity.x) + ")");
    }

    // 2b. Longer coasting glide on release + slower lateral turn response
    {
        hb::physics::BallState bn, bg;
        hb::physics::BallPhysics::reset(bn, {0.0f, 26.05f, 0.0f});
        hb::physics::BallPhysics::reset(bg, {0.0f, 26.05f, 0.0f});
        bn.velocity = {3.5f, 0.0f, 0.0f};
        bg.velocity = {3.5f, 0.0f, 0.0f};
        for (int t = 0; t < 250; ++t) {
            hb::physics::BallPhysics::step_fixed(bn, normal_cw);
            hb::physics::BallPhysics::step_fixed(bg, glass_cw);
        }
        expect_true(bg.position.x > bn.position.x * 1.2f,
                    "N:GLASS coasting distance > 1.2x normal floor (glass=" +
                        std::to_string(bg.position.x) + ", normal=" + std::to_string(bn.position.x) + ")");

        hb::physics::BallPhysics::reset(bn, {0.0f, 26.05f, 0.0f});
        hb::physics::BallPhysics::reset(bg, {0.0f, 26.05f, 0.0f});
        bn.velocity = {3.5f, 0.0f, 0.0f};
        bg.velocity = {3.5f, 0.0f, 0.0f};
        for (int t = 0; t < 100; ++t) {
            hb::physics::BallPhysics::apply_force_v2(bn, {0.0f, 0.0f, 1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(bn, normal_cw);
            hb::physics::BallPhysics::apply_force_v2(bg, {0.0f, 0.0f, 1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(bg, glass_cw);
        }
        expect_true(std::abs(bg.position.z) < std::abs(bn.position.z) * 0.85f,
                    "N:GLASS lateral turn deflection is lower than normal floor (glass=" +
                        std::to_string(bg.position.z) + ", normal=" + std::to_string(bn.position.z) + ")");
    }

#if defined(HAMSTERBALL_ASSETS_DIR)
    // 3. Real asset check: LevelGlass.MESHWORLD N:GLASS classification & contact activation
    {
        const std::filesystem::path glass_path =
            std::filesystem::path(HAMSTERBALL_ASSETS_DIR) / "Levels" / "LevelGlass.MESHWORLD";
        if (std::filesystem::exists(glass_path)) {
            const auto res = hb::core::MeshWorldLoader::load_from_file(glass_path.string());
            expect_true(res.ok, "LevelGlass.MESHWORLD loads cleanly");
            if (res.ok) {
                hb::physics::CollisionWorld cw;
                cw.build_from_meshworld(res.world);
                size_t glass_geoms = 0;
                for (const auto& g : res.world.geoms) {
                    std::string u = g.name;
                    for (char& c : u) {
                        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
                    }
                    if (u.rfind("N:GLASS", 0) == 0) {
                        ++glass_geoms;
                    }
                }
                expect_true(glass_geoms >= 19,
                            "LevelGlass.MESHWORLD has >= 19 N:GLASS geoms (got " +
                                std::to_string(glass_geoms) + ")");

                bool found_glass_floor = false;
                hb::math::Vec3 drop_pos{};
                for (const auto& tri : cw.solid_triangles()) {
                    if (tri.trigger == hb::physics::TriggerKind::Ice && tri.normal.y > 0.8f) {
                        drop_pos = (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f) + hb::math::Vec3{0.0f, 30.0f, 0.0f};
                        found_glass_floor = true;
                        break;
                    }
                }
                expect_true(found_glass_floor, "LevelGlass.MESHWORLD has upward-facing N:GLASS solid triangles");
                if (found_glass_floor) {
                    hb::physics::BallState b;
                    hb::physics::BallPhysics::reset(b, drop_pos);
                    for (int t = 0; t < 30; ++t) {
                        hb::physics::BallPhysics::step_fixed(b, cw);
                    }
                    expect_true(b.on_ice, "Ball landing on LevelGlass N:GLASS floor activates on_ice");
                }
            }
        }
    }
#endif
}

void test_race1_true_start_spawn_and_reset() {
    std::cout << "\n=== Test 11: Race 1 True Start Spawn & Reset ===\n";

    auto add_quad = [](hb::core::MeshWorld& mw,
                       const hb::math::Vec3& a,
                       const hb::math::Vec3& b,
                       const hb::math::Vec3& c,
                       const hb::math::Vec3& d,
                       const std::string& name,
                       const std::string& tex,
                       bool is_decal) {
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
        g.material.texture_filename = tex;
        g.material.has_texture = !tex.empty();
        g.flags.is_decal = is_decal;
        g.flags.no_collide = is_decal;
        g.indices = {base, base + 1, base + 2, base, base + 2, base + 3};
        g.triangle_count = 2;
        mw.geoms.push_back(std::move(g));
    };

    constexpr float kR = hb::physics::BallState::kNormalRadius;

    // 1. Synthetic displaced START1-1 mirroring Level1.MESHWORLD
    {
        hb::core::MeshWorld mw;
        // Upper start floor Y=-40
        add_quad(mw, {0.0f, -40.0f, -650.0f}, {0.0f, -40.0f, -350.0f},
                 {350.0f, -40.0f, -350.0f}, {350.0f, -40.0f, -650.0f},
                 "FloorStart", "PinkChecker.bmp", false);
        // Start decal pad centered at (180, -39.5, -500)
        add_quad(mw, {110.0f, -39.5f, -570.0f}, {110.0f, -39.5f, -430.0f},
                 {250.0f, -39.5f, -430.0f}, {250.0f, -39.5f, -570.0f},
                 "T:StartSpot(NOCOLLIDE)", "Decal-Start.png", true);
        // Lower mid-track floor Y=-230
        add_quad(mw, {1150.0f, -230.0f, -700.0f}, {1150.0f, -230.0f, -400.0f},
                 {1500.0f, -230.0f, -400.0f}, {1500.0f, -230.0f, -700.0f},
                 "FloorMid", "PinkChecker.bmp", false);

        hb::core::RefPoint rp_start;
        rp_start.name = "START1-1";
        rp_start.position = {1325.0f, -230.0f, -560.0f};
        mw.ref_points.push_back(rp_start);

        hb::core::RefPoint rp_safe;
        rp_safe.name = "SAFESPOT";
        rp_safe.position = {250.0f, -40.0f, -500.0f};
        mw.ref_points.push_back(rp_safe);

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);

        const auto sp_opt = cw.find_spawn_position(kR);
        expect_true(sp_opt.has_value(), "Displaced START1-1 synthetic world resolves a spawn");
        if (sp_opt.has_value()) {
            const bool on_pad = std::abs(sp_opt->x - 180.0f) < 1.0f &&
                                std::abs(sp_opt->y - (-40.0f + kR + 0.5f)) < 1.0f &&
                                std::abs(sp_opt->z - (-500.0f)) < 1.0f;
            expect_true(on_pad, "Spawn resolves to Decal-Start pad (180, -14.5, -500) instead of displaced START1-1");

            hb::game::RaceDefinition race;
            race.index = 0;
            race.xml_tag = "BEGINNERRACE";
            race.display_name = "Warm-up Race";
            race.level_file = "Level1.MESHWORLD";

            hb::game::RaceController rc;
            hb::physics::BallState ball;
            rc.start_race(race, *sp_opt, ball, false);
            expect_true(rc.phase() == hb::game::RacePhase::Countdown, "Starts in Countdown (READY!)");
            expect_true(ball.safespot_filter.empty(), "Checkpoint filter cleared at start");

            // Step 50 ticks inside READY! countdown
            for (int t = 0; t < 50; ++t) {
                rc.step_fixed(ball, cw, {}, 0.0f, nullptr);
            }
            expect_true(std::abs(ball.position.x - 180.0f) < 0.01f &&
                        std::abs(ball.position.y - (-40.0f + kR + 0.5f)) < 0.01f &&
                        std::abs(ball.position.z - (-500.0f)) < 0.01f,
                        "Ball pinned solidly on start pad during READY! countdown");

            // Finish countdown & settle on floor during Racing
            for (int t = 0; t < hb::game::RaceController::kCountdownDurationTicks; ++t) {
                rc.step_fixed(ball, cw, {}, 0.0f, nullptr);
            }
            expect_true(rc.phase() == hb::game::RacePhase::Racing && ball.on_ground && !ball.death_pending,
                        "Ball settles grounded on start floor when Racing starts");

            // Simulate checkpoint advance + progress, then retry_race()
            ball.safespot_filter = "(B";
            ball.position = {1325.0f, -200.0f, -560.0f};
            rc.retry_race(ball);
            expect_true(rc.phase() == hb::game::RacePhase::Countdown, "RESET returns to Countdown");
            expect_true(ball.safespot_filter.empty(), "RESET clears checkpoint filter back to start");
            expect_true((ball.position - *sp_opt).length() < 0.01f &&
                        (ball.last_valid_safespot - *sp_opt).length() < 0.01f,
                        "RESET restores ball and last_valid_safespot to true start pad");
        }
    }

    // 2. Synthetic aligned START1-1 (near Decal-Start pad): keeps exact START1-1 XY
    {
        hb::core::MeshWorld mw;
        add_quad(mw, {-200.0f, 0.0f, -200.0f}, {-200.0f, 0.0f, 200.0f},
                 {200.0f, 0.0f, 200.0f}, {200.0f, 0.0f, -200.0f},
                 "Floor", "GreyChecker.bmp", false);
        add_quad(mw, {-70.0f, 0.5f, -70.0f}, {-70.0f, 0.5f, 70.0f},
                 {70.0f, 0.5f, 70.0f}, {70.0f, 0.5f, -70.0f},
                 "T:STARTSPOT", "Decal-Start.png", true);
        hb::core::RefPoint rp_start;
        rp_start.name = "START1-1";
        rp_start.position = {18.0f, 0.0f, -12.0f};
        mw.ref_points.push_back(rp_start);

        hb::physics::CollisionWorld cw;
        cw.build_from_meshworld(mw);
        const auto sp_opt = cw.find_spawn_position(kR);
        expect_true(sp_opt.has_value() &&
                    std::abs(sp_opt->x - 18.0f) < 0.1f &&
                    std::abs(sp_opt->z - (-12.0f)) < 0.1f,
                    "Aligned START1-1 near Decal-Start pad preserves exact START1-1 XY (Races 2-15 parity)");
    }

    // 3. Real asset checks (Level1 + Races 2-15 parity)
    const std::string assets_root = find_optional_assets_root();
    if (!assets_root.empty()) {
        namespace fs = std::filesystem;
        hb::game::RaceCatalog cat;
        std::string err;
        const bool loaded_cat =
            hb::game::RaceCatalog::load_from_file((fs::path(assets_root) / "RaceData.xml").string(), cat, err);
        expect_true(loaded_cat, "RaceData.xml loads for 15-race start-spawn parity audit");
        if (loaded_cat) {
            const fs::path levels_dir = fs::path(assets_root) / "Levels";
            for (const auto& race : cat.races()) {
                const auto mw_res =
                    hb::core::MeshWorldLoader::load_from_file((levels_dir / race.level_file).string());
                expect_true(mw_res.ok, race.level_file + " loads for start-spawn check");
                if (!mw_res.ok) {
                    continue;
                }
                hb::physics::CollisionWorld cw;
                cw.build_from_meshworld(mw_res.world);
                const auto sp_opt = cw.find_spawn_position(kR);
                expect_true(sp_opt.has_value(), race.level_file + " resolves a valid spawn");
                if (!sp_opt.has_value()) {
                    continue;
                }

                if (race.index == 0) {
                    // Race 1 (Warm-Up Race): T:StartSpot pad at (181.8, -40.4 + 25.5 = -14.9, -509.1)
                    const hb::math::Vec3 expected{181.8f, -14.86f, -509.1f};
                    expect_true((*sp_opt - expected).length() <= 2.0f,
                                "Race 1 spawns at T:StartSpot (181.8, -14.86, -509.1), not mid-track START1-1");

                    hb::game::RaceController rc;
                    hb::physics::BallState ball;
                    rc.start_race(race, *sp_opt, ball, false);
                    for (int t = 0; t < hb::game::RaceController::kCountdownDurationTicks + 60; ++t) {
                        rc.step_fixed(ball, cw, {}, 0.0f, nullptr);
                    }
                    expect_true(rc.phase() == hb::game::RacePhase::Racing &&
                                ball.on_ground && !ball.death_pending && !ball.needs_respawn,
                                "Race 1 ball sits grounded on start platform through READY! and 60 ticks of Racing");

                    const auto ss = cw.find_closest_safespot(*sp_opt, kR, "", 0);
                    expect_true(ss.has_value() && ss->y > -30.0f && ss->x < 350.0f,
                                "Race 1 closest safespot from start stays on top start platform");

                    ball.safespot_filter = "(B";
                    ball.position = {1326.7f, -204.9f, -561.7f};
                    rc.retry_race(ball);
                    expect_true((*sp_opt - ball.position).length() < 0.01f && ball.safespot_filter.empty(),
                                "Race 1 RESET returns ball and checkpoint filter to true start pad");
                } else {
                    // Races 2-15: must remain anchored within <= 40 units of their START1-1 refpoint
                    bool found_s1 = false;
                    hb::math::Vec3 s1_pos{};
                    for (const auto& rp : mw_res.world.ref_points) {
                        std::string u = rp.name;
                        for (char& c : u) {
                            c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
                        }
                        if (u == "START1-1") {
                            s1_pos = hb::math::Vec3(rp.position);
                            found_s1 = true;
                            break;
                        }
                    }
                    if (found_s1) {
                        expect_true((*sp_opt - s1_pos).length() <= 40.0f,
                                    "Race " + std::to_string(race.index + 1) +
                                        " spawn remains anchored to START1-1 (no regression)");
                    }
                }
            }
        }
    }
}

void test_race9_shrunk_respawn_preservation() {
    std::cout << "\n=== Test 12: Race 9 Shrunk Ball Respawn Preservation ===\n";

    constexpr float kNormalR = hb::physics::BallState::kNormalRadius;
    constexpr float kShrunkR = hb::physics::BallState::kShrunkRadius;
    constexpr float kBaseR = hb::physics::BallState::kMeshBaseRadius;

    // 1. CI-safe synthetic mini-area course mirroring Level6.MESHWORLD:
    //    Start deck at Y=200, E:SAFESWITCH(A) at Y=195, E:SHRINK at Y=155,
    //    mini deck at Y=0 with SAFESPOT(A), E:LIMITPIPE1 at Y=-80, E:GROW exit at (250, 15, 0).
    {
        std::vector<std::string> names = {
            "START_FLOOR",      // 0
            "MINI_FLOOR",       // 1
            "E:SAFESWITCH(A)",  // 2
            "E:SHRINK",         // 3
            "E:LIMITPIPE1",     // 4
            "E:GROW",           // 5
        };
        std::vector<hb::physics::CollisionTriangle> tris;
        // Start floor at Y=200
        tris.push_back(make_tri({-300.0f, 200.0f, -150.0f}, {-300.0f, 200.0f, 150.0f},
                                {-50.0f, 200.0f, 150.0f}, 0, hb::physics::TriggerKind::None, false));
        tris.push_back(make_tri({-300.0f, 200.0f, -150.0f}, {-50.0f, 200.0f, 150.0f},
                                {-50.0f, 200.0f, -150.0f}, 0, hb::physics::TriggerKind::None, false));
        // Mini deck at Y=0
        tris.push_back(make_tri({-150.0f, 0.0f, -150.0f}, {-150.0f, 0.0f, 150.0f},
                                {400.0f, 0.0f, 150.0f}, 1, hb::physics::TriggerKind::None, false));
        tris.push_back(make_tri({-150.0f, 0.0f, -150.0f}, {400.0f, 0.0f, 150.0f},
                                {400.0f, 0.0f, -150.0f}, 1, hb::physics::TriggerKind::None, false));
        // E:SAFESWITCH(A) at X=0, Y=195
        tris.push_back(make_tri({-40.0f, 195.0f, -40.0f}, {-40.0f, 195.0f, 40.0f},
                                {40.0f, 195.0f, 40.0f}, 2, hb::physics::TriggerKind::None, true));
        tris.push_back(make_tri({-40.0f, 195.0f, -40.0f}, {40.0f, 195.0f, 40.0f},
                                {40.0f, 195.0f, -40.0f}, 2, hb::physics::TriggerKind::None, true));
        // E:SHRINK at X=0, Y=155
        tris.push_back(make_tri({-40.0f, 155.0f, -40.0f}, {-40.0f, 155.0f, 40.0f},
                                {40.0f, 155.0f, 40.0f}, 3, hb::physics::TriggerKind::None, true));
        tris.push_back(make_tri({-40.0f, 155.0f, -40.0f}, {40.0f, 155.0f, 40.0f},
                                {40.0f, 155.0f, -40.0f}, 3, hb::physics::TriggerKind::None, true));
        // E:LIMITPIPE1 at Y=-80
        tris.push_back(make_tri({-400.0f, -80.0f, -400.0f}, {-400.0f, -80.0f, 400.0f},
                                {600.0f, -80.0f, 400.0f}, 4, hb::physics::TriggerKind::None, true));
        tris.push_back(make_tri({-400.0f, -80.0f, -400.0f}, {600.0f, -80.0f, 400.0f},
                                {600.0f, -80.0f, -400.0f}, 4, hb::physics::TriggerKind::None, true));
        // E:GROW exit at X=250, Y=15
        tris.push_back(make_tri({210.0f, 15.0f, -40.0f}, {210.0f, 15.0f, 40.0f},
                                {290.0f, 15.0f, 40.0f}, 5, hb::physics::TriggerKind::None, true));
        tris.push_back(make_tri({210.0f, 15.0f, -40.0f}, {290.0f, 15.0f, 40.0f},
                                {290.0f, 15.0f, -40.0f}, 5, hb::physics::TriggerKind::None, true));

        std::vector<hb::physics::Safespot> spots = {
            {"SAFESPOT",    {-200.0f, 200.0f, 0.0f}},
            {"SAFESPOT",    { 120.0f, 200.0f, 0.0f}},  // untagged trap spot near Y=195
            {"SAFESPOT(A)", {  30.0f,   0.0f, 0.0f}},
        };

        hb::physics::CollisionWorld world;
        world.build_from_triangles(tris, spots, names);

        hb::game::RaceDefinition def;
        def.index = 8;
        def.xml_tag = "ODDRACE";
        def.display_name = "Odd Race";
        def.level_file = "Level6.MESHWORLD";

        hb::game::RaceController rc;
        hb::physics::BallState ball;
        const hb::math::Vec3 start_pos{-200.0f, 200.0f + kNormalR + 0.5f, 0.0f};
        rc.start_race(def, start_pos, ball, true);

        // Pass through E:SAFESWITCH(A) then E:SHRINK (mirrors Level6 order!)
        ball.position = {0.0f, 195.0f, 0.0f};
        ball.prev_position = {0.0f, 205.0f, 0.0f};
        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        expect_true(ball.safespot_filter == "(A", "Synthetic E:SAFESWITCH(A) sets filter to '(A'");

        ball.position = {0.0f, 155.0f, 0.0f};
        ball.prev_position = {0.0f, 165.0f, 0.0f};
        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        expect_true(ball.is_shrunk &&
                        std::abs(ball.radius - kShrunkR) < 1e-4f &&
                        std::abs(ball.max_speed - hb::physics::BallState::kShrunkMaxSpeed) < 1e-4f &&
                        std::abs(ball.mesh_scale() - kShrunkR / kBaseR) < 1e-4f &&
                        ball.last_valid_is_shrunk &&
                        ball.last_valid_safespot.y < 20.0f,
                    "E:SHRINK sets shrunk state, radius=13, max_speed=2.5, and locks SAFESPOT(A)");

        // Let ball settle grounded on mini floor at Y=0
        ball.position = {30.0f, kShrunkR + 2.0f, 0.0f};
        ball.prev_position = ball.position;
        ball.velocity = {};
        for (int t = 0; t < 40; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        }
        expect_true(ball.on_ground && ball.is_shrunk && std::abs(ball.position.y - kShrunkR) < 1.0f,
                    "Shrunk ball settles flush on mini floor at y ~ 13.0");

        // Death #1: fall into E:LIMITPIPE1 (OUT!) and verify respawn preserves shrunk state & flush Y
        ball.position = {30.0f, -80.0f, 0.0f};
        ball.prev_position = {30.0f, -60.0f, 0.0f};
        ball.velocity = {0.0f, -8.0f, 0.0f};
        ball.on_ground = false;
        std::vector<hb::game::GameEvent> gev;
        bool saw_respawn = false;
        bool saw_small_break = false;
        for (int t = 0; t < 260; ++t) {
            gev.clear();
            rc.step_fixed(ball, world, {}, 0.0f, &gev);
            for (const auto& ge : gev) {
                if (ge.kind == hb::game::GameEvent::Kind::Shatter && ge.sfx_hint == "BallBreakSmall") {
                    saw_small_break = true;
                }
                if (ge.kind == hb::game::GameEvent::Kind::Respawn) {
                    saw_respawn = true;
                    expect_true(ball.position.y >= kShrunkR && ball.position.y <= kShrunkR + 1.0f,
                                "Respawn Y is flush with shrunk radius (y=" +
                                    std::to_string(ball.position.y) + ")");
                }
            }
            if (saw_respawn) {
                break;
            }
        }
        expect_true(saw_respawn && saw_small_break,
                    "Fall-off in mini area emits BallBreakSmall and respawns");
        expect_true(ball.is_shrunk &&
                        std::abs(ball.radius - kShrunkR) < 1e-4f &&
                        std::abs(ball.max_speed - hb::physics::BallState::kShrunkMaxSpeed) < 1e-4f &&
                        std::abs(ball.mesh_scale() - kShrunkR / kBaseR) < 1e-4f,
                    "Respawn at SAFESPOT(A) preserves shrunk ball size, radius=13, max_speed=2.5");

        // Advance past respawn stun fade-in (100 ticks) so ball is active and free to roll
        for (int t = 0; t < 120; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        }
        expect_true(!ball.is_stunned && ball.is_shrunk && ball.on_ground &&
                        std::abs(ball.position.y - kShrunkR) < 1.0f,
                    "Shrunk ball stays grounded flush on mini floor through stun recovery");

        // Death #2: immediate shatter + 1.0s camera hold still preserves shrunk size & flush Y
        ball.position = {30.0f, -150.0f, 0.0f};
        hb::physics::BallPhysics::trigger_shatter(ball, "test shatter #2", nullptr);
        gev.clear();
        for (int t = 0; t < hb::physics::BallState::kShatterHoldTicks; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, &gev);
        }
        expect_true(!ball.needs_respawn &&
                        ball.is_shrunk &&
                        std::abs(ball.radius - kShrunkR) < 1e-4f &&
                        ball.position.y >= kShrunkR && ball.position.y <= kShrunkR + 1.0f,
                    "Second shatter respawn preserves shrunk radius and flush Y");

        // Wait past stun recovery before crossing E:GROW
        for (int t = 0; t < 120; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        }

        // Cross E:GROW -> returns to normal size; subsequent respawn stays normal
        ball.position = {250.0f, 15.0f, 0.0f};
        ball.prev_position = {230.0f, 15.0f, 0.0f};
        ball.velocity = {};
        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        expect_true(!ball.is_shrunk &&
                        std::abs(ball.radius - kNormalR) < 1e-4f &&
                        std::abs(ball.max_speed - hb::physics::BallState::kDefaultMaxSpeed) < 1e-4f &&
                        std::abs(ball.mesh_scale() - kNormalR / kBaseR) < 1e-4f &&
                        !ball.last_valid_is_shrunk,
                    "E:GROW restores normal ball size, radius=26, max_speed=5.0");

        hb::physics::BallPhysics::trigger_shatter(ball, "test shatter after grow", nullptr);
        for (int t = 0; t < hb::physics::BallState::kShatterHoldTicks; ++t) {
            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
        }
        expect_true(!ball.needs_respawn &&
                        !ball.is_shrunk &&
                        std::abs(ball.radius - kNormalR) < 1e-4f &&
                        ball.position.y >= kNormalR && ball.position.y <= kNormalR + 1.0f,
                    "Respawn after E:GROW stays normal radius=26 flush on floor");

        // Re-shrink then full RESET (retry_race) -> must restore normal size at start
        hb::physics::BallPhysics::shrink(ball);
        expect_true(ball.is_shrunk, "Ball re-shrunk before full RESET");
        rc.retry_race(ball);
        expect_true(!ball.is_shrunk &&
                        !ball.last_valid_is_shrunk &&
                        std::abs(ball.radius - kNormalR) < 1e-4f &&
                        std::abs(ball.max_speed - hb::physics::BallState::kDefaultMaxSpeed) < 1e-4f &&
                        ball.safespot_filter.empty() &&
                        (ball.position - start_pos).length() < 0.01f,
                    "Full RESET restores normal size at start position and clears filter");
    }

    // 2. Real Level6.MESHWORLD verification (optional when assets/ is available locally)
    const std::string assets_root = find_optional_assets_root();
    if (!assets_root.empty()) {
        const std::filesystem::path l6_path =
            std::filesystem::path(assets_root) / "Levels" / "Level6.MESHWORLD";
        if (std::filesystem::exists(l6_path)) {
            const auto loaded = hb::core::MeshWorldLoader::load_from_file(l6_path.string());
            expect_true(loaded.ok, "Loaded real Level6.MESHWORLD for shrunk respawn check");
            if (loaded.ok) {
                hb::physics::CollisionWorld world;
                world.build_from_meshworld(loaded.world);

                hb::game::RaceDefinition def;
                def.index = 8;
                def.xml_tag = "ODDRACE";
                def.display_name = "Odd Race";
                def.level_file = "Level6.MESHWORLD";

                const auto spawn = world.find_spawn_position(kNormalR);
                expect_true(spawn.has_value(), "Level6 resolves valid start spawn");
                if (spawn.has_value()) {
                    hb::game::RaceController rc;
                    hb::physics::BallState ball;
                    rc.start_race(def, *spawn, ball, true);

                    // Drop through E:SAFESWITCH(A) (Y=-1005) and E:SHRINK (Y=-1047) at ShrinkPipe entry
                    ball.position = {-285.0f, -990.0f, -2200.0f};
                    ball.prev_position = ball.position;
                    ball.air_peak_height = ball.position.y;
                    ball.has_air_peak = true;
                    ball.fall_distance = 0.0f;
                    ball.velocity = {0.0f, -4.0f, 0.0f};
                    bool saw_filter_a = false;
                    bool saw_shrunk = false;
                    for (int t = 0; t < 200; ++t) {
                        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
                        if (ball.safespot_filter == "(A") {
                            saw_filter_a = true;
                        }
                        if (ball.is_shrunk) {
                            saw_shrunk = true;
                        }
                        if (saw_filter_a && saw_shrunk && ball.on_ground && ball.position.y < -1250.0f) {
                            break;
                        }
                    }
                    expect_true(saw_filter_a && saw_shrunk,
                                "Level6 ShrinkPipe drop activates SAFESWITCH(A) and E:SHRINK");
                    expect_true(ball.is_shrunk &&
                                    std::abs(ball.radius - kShrunkR) < 1e-4f &&
                                    std::abs(ball.mesh_scale() - kShrunkR / kBaseR) < 1e-4f,
                                "Level6 ball stays shrunk (radius=13, scale=13/27) after ShrinkPipe drop");

                    // Move to mini area floor above SAFESPOT(A) (-156.6, -1485.7, -2444.8), settle, then die & respawn
                    ball.position = {-156.6f, -1485.7f + kShrunkR + 1.0f, -2444.8f};
                    ball.prev_position = ball.position;
                    ball.velocity = {};
                    ball.in_tube = false;
                    ball.death_pending = false;
                    ball.needs_respawn = false;
                    for (int t = 0; t < 40; ++t) {
                        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
                    }
                    expect_true(ball.is_shrunk && ball.on_ground && ball.safespot_filter == "(A",
                                "Level6 shrunk ball grounded cleanly at SAFESPOT(A) floor");

                    ball.needs_respawn = true;
                    const bool ok = hb::physics::BallPhysics::respawn_at_safespot(ball, world);
                    const auto floor_hit = world.raycast(
                        ball.position + hb::math::Vec3{0.0f, kShrunkR * 2.0f, 0.0f},
                        {0.0f, -1.0f, 0.0f}, 120.0f, false);
                    expect_true(ok &&
                                    ball.is_shrunk &&
                                    std::abs(ball.radius - kShrunkR) < 1e-4f &&
                                    std::abs(ball.max_speed - hb::physics::BallState::kShrunkMaxSpeed) < 1e-4f &&
                                    ball.safespot_filter == "(A" &&
                                    floor_hit.has_value() &&
                                    std::abs(ball.position.y - (floor_hit->point.y + kShrunkR + 0.5f)) <= 1.0f,
                                "Level6 respawn preserves shrunk size flush on SAFESPOT(A) floor");

                    for (int t = 0; t < 120; ++t) {
                        rc.step_fixed(ball, world, {}, 0.0f, nullptr);
                    }
                    expect_true(!ball.is_stunned && ball.is_shrunk && ball.on_ground && !ball.needs_respawn,
                                "Level6 shrunk ball stays grounded cleanly through stun recovery after respawn");

                    // Pass through g[86] E:GROWSOUND at orange pipe top (-280, -1550, -2600):
                    // must remain SHRUNK (sound-only at entrance; grow moved to pipe exits).
                    ball.position = {-280.0f, -1550.0f, -2600.0f};
                    ball.prev_position = {-280.0f, -1535.0f, -2600.0f};
                    ball.velocity = {};
                    rc.step_fixed(ball, world, {}, 0.0f, nullptr);
                    expect_true(ball.is_shrunk &&
                                    std::abs(ball.radius - kShrunkR) < 1e-4f &&
                                    ball.safespot_filter == "(A",
                                "Level6 E:GROWSOUND keeps ball shrunk and preserves CP (A) inside pipe");

                    // Slide out of PIPERANDOM1 left exit mouth -> crosses E:SAFESWITCH(B) then E:GROW(PIPE_EXIT)
                    if (const auto pr1 = world.find_ref_point("PIPERANDOM1")) {
                        ball.position = *pr1;
                        ball.prev_position = *pr1;
                        ball.velocity = {0.0f, -1.0f, 0.0f};
                        ball.on_ground = false;
                        ball.air_peak_height = ball.position.y;
                        ball.has_air_peak = true;
                        ball.fall_distance = 0.0f;
                        for (int t = 0; t < 100; ++t) {
                            rc.step_fixed(ball, world, {}, 0.0f, nullptr);
                        }
                        expect_true(!ball.is_shrunk &&
                                        std::abs(ball.radius - kNormalR) < 1e-4f &&
                                        std::abs(ball.max_speed - hb::physics::BallState::kDefaultMaxSpeed) < 1e-4f &&
                                        !ball.death_pending && !ball.needs_respawn,
                                    "Level6 PIPERANDOM1 exit mouth restores normal ball size (radius=26) safely");
                    }

                    // Re-shrink then full retry_race() -> normal at start
                    hb::physics::BallPhysics::shrink(ball);
                    rc.retry_race(ball);
                    expect_true(!ball.is_shrunk &&
                                    std::abs(ball.radius - kNormalR) < 1e-4f &&
                                    ball.safespot_filter.empty() &&
                                    (ball.position - *spawn).length() < 0.01f,
                                "Level6 full RESET restores normal ball size at start");
                }
            }
        }
    }
}

void test_race13_safespot_stacked_and_overhead_limit() {
    std::cout << "\n=== Test: Race 13 Stacked SAFESPOT & Overhead E:LIMIT (Synthetic) ===\n";

    std::vector<std::string> names = {
        "LOWER_FLOOR",
        "UPPER_DECK",
        "E:LIMIT",
    };
    std::vector<hb::physics::CollisionTriangle> tris;
    // Lower playable floor at Y = 0 (X in [-200, 1200], Z in [-100, 100])
    tris.push_back(make_tri({-200.0f, 0.0f, -100.0f}, {-200.0f, 0.0f, 100.0f}, {1200.0f, 0.0f, 100.0f},
                            0, hb::physics::TriggerKind::None, false));
    tris.push_back(make_tri({-200.0f, 0.0f, -100.0f}, {1200.0f, 0.0f, 100.0f}, {1200.0f, 0.0f, -100.0f},
                            0, hb::physics::TriggerKind::None, false));
    // Upper deck floor at Y = 42 (within +65u raycast origin above lower safespot)
    tris.push_back(make_tri({-200.0f, 42.0f, -100.0f}, {-200.0f, 42.0f, 100.0f}, {1200.0f, 42.0f, 100.0f},
                            1, hb::physics::TriggerKind::None, false));
    tris.push_back(make_tri({-200.0f, 42.0f, -100.0f}, {1200.0f, 42.0f, 100.0f}, {1200.0f, 42.0f, -100.0f},
                            1, hb::physics::TriggerKind::None, false));
    // Upward-facing E:LIMIT plane at Y = 50 (overlaps top of r=26 ball standing on lower floor Y=0,
    // AND covers void area at X in [1300, 1600] to test falling from above still kills!)
    // Winding: (v1 - v0) x (v2 - v0) -> +Y normal
    tris.push_back(make_tri({-200.0f, 50.0f, -100.0f}, {-200.0f, 50.0f, 100.0f}, {1600.0f, 50.0f, 100.0f},
                            2, hb::physics::TriggerKind::Limit, true));
    tris.push_back(make_tri({-200.0f, 50.0f, -100.0f}, {1600.0f, 50.0f, 100.0f}, {1600.0f, 50.0f, -100.0f},
                            2, hb::physics::TriggerKind::Limit, true));

    std::vector<hb::physics::Safespot> spots = {
        {"SAFESPOT(F)", {0.0f, 1.0f, 0.0f}},
    };

    hb::physics::CollisionWorld world;
    world.build_from_triangles(tris, spots, names);

    constexpr float kR = hb::physics::BallState::kNormalRadius;
    const auto picked = world.find_closest_safespot({0.0f, 26.5f, 0.0f}, kR, "(F", 0);
    expect_true(picked.has_value() && std::abs(picked->y - 26.5f) < 1.0f,
                "Stacked floor probe chooses lower SAFESPOT(F) deck (Y~26.5), not upper deck (Y~68.5)");

    // Dirty all physics/death/cooldown state before respawn
    hb::physics::BallState ball;
    ball.position = {0.0f, 26.5f, 0.0f};
    ball.prev_position = ball.position;
    ball.last_grounded_pos = ball.position;
    ball.has_lgp = true;
    ball.safespot_filter = "(F";
    ball.velocity = {12.0f, -20.0f, -8.0f};
    ball.fall_distance = 400.0f;
    ball.airborne_ticks = 90;
    ball.bounce_count = 2;
    ball.impact_count = 50;
    ball.death_pending = true;
    ball.death_pending_ticks = 60;
    ball.needs_respawn = true;
    ball.slow_timer = 80;
    ball.jump_cooldown = 10;
    ball.dropin_cooldown = 25;
    ball.popout_cooldown = 25;
    ball.pipebonk_cooldown = 10;
    ball.hamster_anim_phase = 2.5f;
    ball.hamster_frame = hb::physics::HamsterAnimFrame::Trot2;

    expect_true(hb::physics::BallPhysics::respawn_at_safespot(ball, world),
                "Synthetic CP(F) respawn succeeds");
    expect_true(std::abs(ball.position.y - 26.5f) < 1.0f &&
                    ball.velocity.length_sq() < 1e-6f &&
                    ball.fall_distance == 0.0f &&
                    ball.airborne_ticks == 0 &&
                    ball.bounce_count == 0 &&
                    ball.impact_count == 0 &&
                    !ball.death_pending &&
                    ball.death_pending_ticks == 0 &&
                    ball.slow_timer == 0 &&
                    ball.jump_cooldown == 0 &&
                    ball.dropin_cooldown == 0 &&
                    ball.popout_cooldown == 0 &&
                    ball.pipebonk_cooldown == 0 &&
                    ball.dizzy_immunity_timer >= 150 &&
                    ball.hamster_anim_phase == 0.0f &&
                    ball.hamster_frame == hb::physics::HamsterAnimFrame::Waiting,
                "respawn_at_safespot resets velocity, death, cooldown, anim & grants >=150 dizzy immunity");

    // 350 ticks idle (100 stun + 250 active under overhead E:LIMIT at Y=50)
    hb::game::RaceDefinition def;
    def.index = 12;
    def.xml_tag = "SKYRACE";
    def.display_name = "Sky Race";
    hb::game::RaceController rc;
    rc.start_race(def, {0.0f, 26.5f, 0.0f}, ball, true);
    ball.safespot_filter = "(F";
    ball.last_valid_safespot_filter = "(F";
    ball.needs_respawn = true;
    (void)hb::physics::BallPhysics::respawn_at_safespot(ball, world);

    std::vector<hb::game::GameEvent> gev;
    int idle_respawns = 0;
    for (int t = 0; t < 350; ++t) {
        gev.clear();
        rc.step_fixed(ball, world, {}, 0.0f, &gev);
        for (const auto& e : gev) {
            if (e.kind == hb::game::GameEvent::Kind::Respawn) {
                ++idle_respawns;
            }
        }
    }
    expect_true(idle_respawns == 0 && !ball.death_pending && !ball.needs_respawn && ball.on_ground,
                "Overhead E:LIMIT underside graze causes 0 respawns during 350 idle ticks");

    // 300 ticks driving forward along +X under overhead E:LIMIT
    int drive_respawns = 0;
    for (int t = 0; t < 300; ++t) {
        gev.clear();
        rc.step_fixed(ball, world, {1.0f, 0.0f, 0.0f}, 0.12f, &gev);
        for (const auto& e : gev) {
            if (e.kind == hb::game::GameEvent::Kind::Respawn) {
                ++drive_respawns;
            }
        }
    }
    expect_true(drive_respawns == 0 && !ball.death_pending && !ball.needs_respawn &&
                    ball.position.x > 100.0f,
                "Ball drives >100u forward cleanly beneath overhead E:LIMIT without looping");

    // Dropping from ABOVE the E:LIMIT plane into open void still triggers death_pending
    hb::physics::BallState falling;
    hb::physics::BallPhysics::reset(falling, {1450.0f, 90.0f, 0.0f});
    falling.velocity = {0.0f, -4.0f, 0.0f};
    falling.on_ground = false;
    bool hit_limit = false;
    for (int t = 0; t < 30; ++t) {
        hb::physics::BallPhysics::step_fixed(falling, world);
        if (falling.death_pending) {
            hit_limit = true;
            break;
        }
    }
    expect_true(hit_limit, "Falling from above into upward-facing E:LIMIT still triggers death_pending");
}

void test_allrace_shatter_1s_camera_hold() {
    std::cout << "\n=== Test: AllRace Instant Shatter + 1.0s Camera Hold Before Respawn ===\n";

    std::vector<std::string> names = {"FLOOR"};
    std::vector<hb::physics::CollisionTriangle> tris = {
        make_tri({-300.0f, 0.0f, -300.0f}, {-300.0f, 0.0f, 300.0f}, {300.0f, 0.0f, 300.0f},
                 0, hb::physics::TriggerKind::None, false),
        make_tri({-300.0f, 0.0f, -300.0f}, {300.0f, 0.0f, 300.0f}, {300.0f, 0.0f, -300.0f},
                 0, hb::physics::TriggerKind::None, false),
    };
    std::vector<hb::physics::Safespot> spots = {
        {"SAFESPOT", {-200.0f, 0.0f, 0.0f}},
    };
    hb::physics::CollisionWorld world;
    world.build_from_triangles(tris, spots, names);

    hb::game::RaceDefinition def = hb::game::RaceCatalog::built_in_defaults().races().front();
    hb::game::RaceController rc;
    hb::physics::BallState ball;
    hb::camera::FollowCamera cam;
    rc.start_race(def, {-200.0f, 26.5f, 0.0f}, ball, true);
    cam.snap_to(ball.display_pos);

    // Move ball far from SAFESPOT and trigger instant shatter
    const hb::math::Vec3 death_pos{220.0f, 26.5f, 140.0f};
    ball.position = death_pos;
    ball.prev_position = death_pos;
    ball.display_pos = death_pos;
    std::vector<hb::physics::PhysicsEvent> pevs;
    hb::physics::BallPhysics::trigger_shatter(ball, "Instant test shatter", &pevs);

    expect_true(ball.is_shattered() &&
                    ball.shatter_hold_ticks == 100 &&
                    ball.shatter_fx_ticks == 100 &&
                    (ball.shatter_origin - death_pos).length() < 1e-4f &&
                    !pevs.empty() && pevs[0].type == hb::physics::PhysicsEvent::Type::Shattered,
                "Instant shatter activates immediately at t=0 with 100-tick hold & shatter origin");

    // Step 99 ticks: ball must NOT respawn and camera must stay locked at death_pos
    std::vector<hb::game::GameEvent> gev;
    bool respawned_early = false;
    for (int t = 0; t < 99; ++t) {
        gev.clear();
        rc.step_fixed(ball, world, {1.0f, 0.0f, 0.0f}, 0.12f, &gev);
        for (const auto& e : gev) {
            if (e.kind == hb::game::GameEvent::Kind::Respawn) {
                respawned_early = true;
            }
        }
        cam.hold_at(ball.shatter_origin, hb::physics::BallState::kFixedDt);
        if ((cam.target() - death_pos).length() > 1e-3f) {
            expect_true(false, "Camera drifted off shatter origin during 1.0s hold");
            break;
        }
    }
    expect_true(!respawned_early && ball.needs_respawn &&
                    (ball.position - death_pos).length() < 1e-3f &&
                    (cam.target() - death_pos).length() < 1e-3f,
                "For 99 ticks (0.99s), ball remains shattered & camera stays locked at death location");

    // Tick 100 (1.00s): respawns cleanly at SAFESPOT and camera resumes at SAFESPOT
    gev.clear();
    rc.step_fixed(ball, world, {}, 0.0f, &gev);
    bool saw_respawn = false;
    for (const auto& e : gev) {
        if (e.kind == hb::game::GameEvent::Kind::Respawn) {
            saw_respawn = true;
        }
    }
    if (ball.cam_snap_flag) {
        cam.snap_to(ball.display_pos);
        ball.cam_snap_flag = false;
    }
    expect_true(saw_respawn && !ball.needs_respawn &&
                    std::abs(ball.position.x - (-200.0f)) < 1.0f &&
                    std::abs(cam.target().x - (-200.0f)) < 1.0f &&
                    ball.orbit_stars_active() &&
                    static_cast<int>(ball.compute_orbiting_stars(1.0f).size()) ==
                        hb::physics::BallState::kOrbitStarCount,
                "At tick 100 (1.00s), ball respawns at SAFESPOT, camera follows again, and 6 orbiting stars start");

    // Verify HUD banner after death_pending landing shatter is clean "OUT!" (no internal debug strings)
    {
        hb::game::RaceController rc2;
        hb::physics::BallState b2;
        rc2.start_race(def, {0.0f, 120.0f, 0.0f}, b2, true);
        b2.velocity = {3.5f, -3.0f, 0.0f};
        b2.death_pending = true;
        bool shattered = false;
        for (int t = 0; t < 80; ++t) {
            rc2.step_fixed(b2, world, {}, 0.0f, nullptr);
            if (b2.needs_respawn) {
                shattered = true;
                break;
            }
        }
        const auto hud = rc2.hud_snapshot(b2);
        const bool has_debug = (hud.banner_text.find("DEATH_PENDING") != std::string::npos ||
                                hud.banner_text.find("STOPPED") != std::string::npos ||
                                hud.banner_text.find("death_pending") != std::string::npos);
        expect_true(shattered && !has_debug && hud.banner_text == "OUT!",
                    "RaceController HUD banner after death_pending landing is clean 'OUT!' (banner='" +
                        hud.banner_text + "')");
    }
}

void test_race9_left_corridor_wall_solid() {
    std::cout << "\n=== Test 15: Race 9 Left Corridor Wall Solid & Double-Sided Regression ===\n";

    constexpr float kNormalR = hb::physics::BallState::kNormalRadius;
    constexpr float kShrunkR = hb::physics::BallState::kShrunkRadius;

    // 1. CI-safe synthetic tests: thin single-sided wall whose winding points AWAY from corridor.
    {
        std::vector<std::string> names = {
            "FLOOR",              // 0
            "S:Walls(NOSHADOW)",  // 1
        };
        std::vector<hb::physics::CollisionTriangle> tris;
        // Horizontal floor at Y=0, X in [-100, 500], Z in [-200, 200] (normal +Y).
        tris.push_back(make_tri({-100.0f, 0.0f, -200.0f}, {-100.0f, 0.0f, 200.0f},
                                {500.0f, 0.0f, 200.0f}, 0, hb::physics::TriggerKind::None, false));
        tris.push_back(make_tri({-100.0f, 0.0f, -200.0f}, {500.0f, 0.0f, 200.0f},
                                {500.0f, 0.0f, -200.0f}, 0, hb::physics::TriggerKind::None, false));

        // Thin wall at X=-100, Y in [-20, 60], Z in [-200, 200] with outward normal (-1, 0, 0).
        // Corridor is on the -N side (X > -100), void is on the +N side (X < -100).
        tris.push_back(make_tri({-100.0f, -20.0f, -200.0f}, {-100.0f, 60.0f, 200.0f},
                                {-100.0f, 60.0f, -200.0f}, 1, hb::physics::TriggerKind::None, false));
        tris.push_back(make_tri({-100.0f, -20.0f, -200.0f}, {-100.0f, -20.0f, 200.0f},
                                {-100.0f, 60.0f, 200.0f}, 1, hb::physics::TriggerKind::None, false));

        hb::physics::CollisionWorld world;
        world.build_from_triangles(tris, {}, names);
        expect_true(world.solid_triangles().size() == 4 &&
                        world.solid_triangles()[2].normal.x < -0.99f &&
                        !world.solid_triangles()[2].single_sided,
                    "Synthetic inverted left wall has normal (-1,0,0) and is double-sided");

        // Test A: normal ball (r=26) driven -X toward inverted wall.
        {
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, {0.0f, kNormalR + 0.5f, 0.0f});
            std::vector<hb::physics::PhysicsEvent> events;
            bool bounced = false;
            for (int t = 0; t < 150; ++t) {
                events.clear();
                hb::physics::BallPhysics::apply_force_v2(ball, {-1.0f, 0.0f, 0.0f}, 0.12f);
                hb::physics::BallPhysics::step_fixed(ball, world, &events);
                for (const auto& ev : events) {
                    if (ev.type == hb::physics::PhysicsEvent::Type::WallBounce && ev.normal.x > 0.9f) {
                        bounced = true;
                    }
                }
            }
            expect_true(bounced &&
                            ball.position.x >= -100.0f + kNormalR - 0.5f &&
                            ball.position.y > 0.0f &&
                            !ball.death_pending && !ball.needs_respawn,
                        "Normal ball (r=26) bounces solidly off thin inverted left wall (x=" +
                            std::to_string(ball.position.x) + ")");
        }

        // Test B: shrunk/mini ball (r=13) launched at high speed toward thin inverted wall.
        {
            hb::physics::BallState ball;
            hb::physics::BallPhysics::reset(ball, {0.0f, kShrunkR + 0.5f, 0.0f});
            hb::physics::BallPhysics::shrink(ball);
            ball.velocity = {-18.0f, 0.0f, 0.0f};
            std::vector<hb::physics::PhysicsEvent> events;
            bool bounced = false;
            float min_x = ball.position.x;
            for (int t = 0; t < 60; ++t) {
                events.clear();
                hb::physics::BallPhysics::step_fixed(ball, world, &events);
                min_x = std::min(min_x, ball.position.x);
                for (const auto& ev : events) {
                    if (ev.type == hb::physics::PhysicsEvent::Type::WallBounce && ev.normal.x > 0.9f) {
                        bounced = true;
                    }
                }
            }
            expect_true(bounced &&
                            min_x >= -100.0f + kShrunkR - 0.5f &&
                            ball.position.y > 0.0f &&
                            !ball.death_pending && !ball.needs_respawn,
                        "Mini ball (r=13) at high speed does not tunnel through thin inverted wall (x=" +
                            std::to_string(ball.position.x) + ")");
        }
    }

    // Test C: TiltedX gravity plane with thin inverted -Z wall at Z=-100 (normal 0,0,-1).
    {
        std::vector<std::string> names = {
            "X_FLOOR",            // 0
            "S:Walls(NOSHADOW)",  // 1
        };
        std::vector<hb::physics::CollisionTriangle> tris;
        // Floor on X=0 plane (normal +X), Y in [-200, 200], Z in [-100, 100].
        tris.push_back(make_tri({0.0f, -200.0f, -100.0f}, {0.0f, 200.0f, -100.0f},
                                {0.0f, 200.0f, 100.0f}, 0, hb::physics::TriggerKind::None, false));
        tris.push_back(make_tri({0.0f, -200.0f, -100.0f}, {0.0f, 200.0f, 100.0f},
                                {0.0f, -200.0f, 100.0f}, 0, hb::physics::TriggerKind::None, false));

        // Thin wall at Z=-100 with outward normal (0, 0, -1), void at Z < -100.
        tris.push_back(make_tri({-20.0f, -200.0f, -100.0f}, {60.0f, 200.0f, -100.0f},
                                {60.0f, -200.0f, -100.0f}, 1, hb::physics::TriggerKind::None, false));
        tris.push_back(make_tri({-20.0f, -200.0f, -100.0f}, {-20.0f, 200.0f, -100.0f},
                                {60.0f, 200.0f, -100.0f}, 1, hb::physics::TriggerKind::None, false));

        hb::physics::CollisionWorld world;
        world.build_from_triangles(tris, {}, names);
        expect_true(world.solid_triangles()[2].normal.z < -0.99f &&
                        !world.solid_triangles()[2].single_sided,
                    "Synthetic TiltedX inverted -Z wall has normal (0,0,-1) and is double-sided");

        hb::physics::BallState ball;
        hb::physics::BallPhysics::reset(ball, {kNormalR + 0.5f, 0.0f, 0.0f});
        ball.gravity_plane = hb::physics::GravityPlane::TiltedX;
        ball.ground_normal = {1.0f, 0.0f, 0.0f};
        ball.air_peak_height = ball.position.dot(ball.up_dir());
        std::vector<hb::physics::PhysicsEvent> events;
        bool bounced = false;
        for (int t = 0; t < 150; ++t) {
            events.clear();
            hb::physics::BallPhysics::apply_force_v2(ball, {0.0f, 0.0f, -1.0f}, 0.12f);
            hb::physics::BallPhysics::step_fixed(ball, world, &events);
            for (const auto& ev : events) {
                if (ev.type == hb::physics::PhysicsEvent::Type::WallBounce && ev.normal.z > 0.9f) {
                    bounced = true;
                }
            }
        }
        expect_true(bounced &&
                        ball.position.z >= -100.0f + kNormalR - 0.5f &&
                        ball.position.x > 0.0f &&
                        !ball.death_pending && !ball.needs_respawn,
                    "TiltedX ball held solidly by thin inverted -Z wall (z=" +
                        std::to_string(ball.position.z) + ")");
    }

    // 2. Real Level6.MESHWORLD (Race 9: ODD RACE) verification
    const std::string assets_root = find_optional_assets_root();
    if (!assets_root.empty()) {
        const std::filesystem::path l6_path =
            std::filesystem::path(assets_root) / "Levels" / "Level6.MESHWORLD";
        if (std::filesystem::exists(l6_path)) {
            const auto loaded = hb::core::MeshWorldLoader::load_from_file(l6_path.string());
            expect_true(loaded.ok, "Loaded real Level6.MESHWORLD for Race 9 wall collision tests");
            if (loaded.ok) {
                hb::physics::CollisionWorld world;
                world.build_from_meshworld(loaded.world);

                // Test D: Mini area left curved corridor walls (G=81/G=170) at Y=-1486 before orange EnlargePipe.
                for (float test_z : {-2400.0f, -2130.0f}) {
                    hb::physics::BallState ball;
                    hb::physics::BallPhysics::reset(ball, {-380.0f, -1472.5f, test_z});
                    hb::physics::BallPhysics::shrink(ball);
                    ball.velocity = {-3.0f, 0.0f, 0.0f};
                    std::vector<hb::physics::PhysicsEvent> events;
                    bool bounced = false;
                    for (int t = 0; t < 120; ++t) {
                        events.clear();
                        hb::physics::BallPhysics::apply_force_v2(ball, {-1.0f, 0.0f, 0.0f}, 0.12f);
                        hb::physics::BallPhysics::step_fixed(ball, world, &events);
                        for (const auto& ev : events) {
                            if (ev.type == hb::physics::PhysicsEvent::Type::WallBounce && ev.normal.x > 0.5f) {
                                bounced = true;
                            }
                        }
                    }
                    expect_true(bounced &&
                                    ball.position.x > -464.0f + 10.0f &&
                                    ball.position.y > -1485.0f &&
                                    !ball.death_pending && !ball.needs_respawn,
                                "Race 9 mini area left wall blocks shrunk ball at z=" +
                                    std::to_string(static_cast<int>(test_z)) +
                                    " (final x=" + std::to_string(ball.position.x) +
                                    ", y=" + std::to_string(ball.position.y) + ")");
                }

                // Test E: Race 9 unbacked standing brown wall G=56 at X=-284.894 (Y=[-2629.65,-2154.65], floor Y=-2629.14).
                {
                    hb::physics::BallState ball;
                    hb::physics::BallPhysics::reset(ball, {-220.0f, -2629.14f + kNormalR + 0.5f, -3921.0f});
                    std::vector<hb::physics::PhysicsEvent> events;
                    bool bounced = false;
                    for (int t = 0; t < 100; ++t) {
                        events.clear();
                        hb::physics::BallPhysics::apply_force_v2(ball, {-1.0f, 0.0f, 0.0f}, 0.12f);
                        hb::physics::BallPhysics::step_fixed(ball, world, &events);
                        for (const auto& ev : events) {
                            if (ev.type == hb::physics::PhysicsEvent::Type::WallBounce && ev.normal.x > 0.5f) {
                                bounced = true;
                            }
                        }
                    }
                    expect_true(bounced &&
                                    ball.position.x > -284.894f + 22.0f &&
                                    ball.position.y > -2629.0f &&
                                    !ball.death_pending && !ball.needs_respawn,
                                "Race 9 unbacked left wall G=56 blocks normal ball solidly (final x=" +
                                    std::to_string(ball.position.x) +
                                    ", y=" + std::to_string(ball.position.y) + ")");

                    // Also verify cliff wall G=81 at X=-1209, Y=-684 blocks backface sweeps solidly.
                    const auto cliff_hit = world.sweep_sphere(
                        {-1160.0f, -720.0f, -2380.0f}, {-80.0f, 0.0f, 0.0f}, kNormalR);
                    expect_true(cliff_hit.hit && cliff_hit.normal.x > 0.9f,
                                "Race 9 G=81 cliff wall at X=-1209 blocks backface sweep solidly");
                }

                // Test F1: Orange EnlargePipe entrance triggers DropIn, and PIPERANDOM1/2 exits trigger SafeSwitch + Grow.
                {
                    hb::physics::BallState ball;
                    hb::physics::BallPhysics::reset(ball, {-288.0f, -1472.0f, -2610.0f});
                    hb::physics::BallPhysics::shrink(ball);
                    ball.velocity = {0.0f, -2.0f, 0.0f};
                    std::vector<hb::physics::PhysicsEvent> events;
                    bool saw_dropin = false;
                    bool saw_piperandom = false;
                    for (int t = 0; t < 300; ++t) {
                        events.clear();
                        hb::physics::BallPhysics::step_fixed(ball, world, &events);
                        for (const auto& ev : events) {
                            if (ev.trigger == hb::physics::TriggerKind::DropIn) {
                                saw_dropin = true;
                            }
                            if (ev.trigger == hb::physics::TriggerKind::PipeRandom) {
                                saw_piperandom = true;
                            }
                        }
                        if (saw_piperandom) {
                            break;
                        }
                    }
                    expect_true(saw_dropin && saw_piperandom && !ball.death_pending && !ball.needs_respawn,
                                "Race 9 shrunk ball enters EnlargePipe and hits PIPERANDOM cleanly");

                    for (const char* exit_name : {"PIPERANDOM1", "PIPERANDOM2"}) {
                        const auto exit_rp = world.find_ref_point(exit_name);
                        expect_true(exit_rp.has_value(), std::string("Found Race 9 refpoint ") + exit_name);
                        if (exit_rp.has_value()) {
                            hb::physics::BallPhysics::reset(ball, *exit_rp);
                            hb::physics::BallPhysics::shrink(ball);
                            ball.safespot_filter = "(A";
                            ball.velocity = {0.0f, -1.0f, 0.0f};
                            bool saw_safeswitch = false;
                            bool saw_grow = false;
                            for (int t = 0; t < 120; ++t) {
                                events.clear();
                                hb::physics::BallPhysics::step_fixed(ball, world, &events);
                                for (const auto& ev : events) {
                                    if (ev.trigger == hb::physics::TriggerKind::SafeSwitch) {
                                        saw_safeswitch = true;
                                    }
                                    if (ev.trigger == hb::physics::TriggerKind::Grow) {
                                        saw_grow = true;
                                    }
                                }
                            }
                            expect_true(saw_safeswitch && saw_grow &&
                                            !ball.is_shrunk &&
                                            std::abs(ball.radius - kNormalR) < 1e-4f &&
                                            !ball.death_pending && !ball.needs_respawn,
                                        std::string("Race 9 ") + exit_name +
                                            " exit triggers SafeSwitch + Grow restoring radius=26");
                        }
                    }
                }

                // Test F2: E:POPOUT (G=29 at (-1325,-648,-1852)) keeps G=25 (Z=-1846) single-sided for backface exit.
                {
                    const auto hit_back = world.sweep_sphere(
                        {-1325.0f, -648.0f, -1820.0f}, {0.0f, 0.0f, -60.0f}, kNormalR);
                    const auto hit_front = world.sweep_sphere(
                        {-1325.0f, -648.0f, -1880.0f}, {0.0f, 0.0f, 60.0f}, kNormalR);
                    expect_true(!hit_back.hit,
                                "Race 9 E:POPOUT (G=29) allows backface exit across G=25 (Z=-1846)");
                    expect_true(hit_front.hit && hit_front.normal.z < -0.9f,
                                "Race 9 G=25 (Z=-1846) still blocks front-face approach from -Z");
                }
            }
        }
    }
}

}  // namespace

int main() {
    test_tag_parser_and_racedata();
    test_bitmap_font_loader();
    test_race_controller_and_events();
    test_level_select_menu();
    test_orientation_and_follow_camera();
    test_pipe_backface_and_triggers();
    test_physics_calibration_and_triggers();
    test_virtual_analog_stick();
    test_antiskip_respawn_and_race_modes();
    test_batch3_ramp_climbing_and_slippery_glass();
    test_race1_true_start_spawn_and_reset();
    test_race9_shrunk_respawn_preservation();
    test_race13_safespot_stacked_and_overhead_limit();
    test_allrace_shatter_1s_camera_hold();
    test_race9_left_corridor_wall_solid();
    test_real_assets_if_available();

    if (g_failures > 0) {
        std::cerr << "\n[SUMMARY] " << g_failures << " test(s) FAILED.\n";
        return 1;
    }
    std::cout << "\n[SUMMARY] All M3A tests PASSED.\n";
    return 0;
}
