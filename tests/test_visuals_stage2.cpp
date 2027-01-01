#include "camera/FollowCamera.hpp"
#include "core/MeshWorldLoader.hpp"
#include "game/DynamicWorld.hpp"
#include "game/RaceData.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"
#include "render/ShaderSources.hpp"
#include "render/VisualProfile.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

namespace {

int g_failures = 0;

void expect_true(bool cond, const std::string& msg) {
    if (!cond) {
        std::cerr << "[FAIL] " << msg << "\n";
        ++g_failures;
    }
}

void expect_near(float a, float b, float eps, const std::string& msg) {
    if (std::fabs(a - b) > eps) {
        std::cerr << "[FAIL] " << msg << " (got=" << a << ", expected=" << b << ")\n";
        ++g_failures;
    }
}

hb::physics::CollisionTriangle make_tri(hb::math::Vec3 a, hb::math::Vec3 b, hb::math::Vec3 c) {
    hb::physics::CollisionTriangle t;
    t.v0 = a;
    t.v1 = b;
    t.v2 = c;
    return t;
}

void test_gles3_shader_validation() {
    const std::pair<const char*, const char*> shaders[6] = {
        {"kWorldVertexShaderSrc",   hb::render::shaders::kWorldVertexShaderSrc},
        {"kWorldFragmentShaderSrc", hb::render::shaders::kWorldFragmentShaderSrc},
        {"kSkyVertexShaderSrc",     hb::render::shaders::kSkyVertexShaderSrc},
        {"kSkyFragmentShaderSrc",   hb::render::shaders::kSkyFragmentShaderSrc},
        {"kHudVertexShaderSrc",     hb::render::shaders::kHudVertexShaderSrc},
        {"kHudFragmentShaderSrc",   hb::render::shaders::kHudFragmentShaderSrc},
    };
    const char* forbidden_legacy[4] = {
        "gl_FragColor",
        "attribute ",
        "varying ",
        "texture2D(",
    };
    for (const auto& [name, src] : shaders) {
        const std::string_view sv(src);
        expect_true(sv.rfind("#version 300 es", 0) == 0, std::string(name) + " starts with #version 300 es");
        expect_true(sv.find("precision highp float;") != std::string_view::npos,
                    std::string(name) + " declares precision highp float;");
        for (const char* bad : forbidden_legacy) {
            expect_true(sv.find(bad) == std::string_view::npos,
                        std::string(name) + " avoids legacy GLSL token: " + bad);
        }
    }

    const std::string_view wv(hb::render::shaders::kWorldVertexShaderSrc);
    expect_true(wv.find("aVertexAO") != std::string_view::npos &&
                    wv.find("uUseVertexAO") != std::string_view::npos,
                "World vertex shader defines aVertexAO attribute and uUseVertexAO guard");

    const std::string_view wf(hb::render::shaders::kWorldFragmentShaderSrc);
    const char* required_uniforms[] = {
        "uSkyBounceColor",
        "uGroundBounceColor",
        "uLightProfile",
        "uSpecScale",
        "uSurfaceParams",
        "uPointLightPosRadius",
        "uPointLightColor",
        "uShadowSoftness",
        "uFogColor",
        "uFogStrength",
    };
    for (const char* u : required_uniforms) {
        expect_true(wf.find(u) != std::string_view::npos,
                    std::string("World fragment shader defines uniform ") + u);
    }
    expect_true(wf.find("dFdx") != std::string_view::npos && wf.find("dFdy") != std::string_view::npos,
                "World fragment shader uses dFdx/dFdy micro-bevel softening");
    expect_true(wf.find("srgbToLinear") != std::string_view::npos &&
                    wf.find("linearToSrgb") != std::string_view::npos &&
                    wf.find("softToneMap") != std::string_view::npos,
                "World fragment shader includes linear lighting & soft neutral tone mapping");
    expect_true(wf.find("uAlphaTest >= 2") != std::string_view::npos &&
                    wf.find("discard;") != std::string_view::npos,
                "World fragment shader supports soft & hard alpha cutout discard modes");

    const std::string_view hf(hb::render::shaders::kHudFragmentShaderSrc);
    const char* required_hud_tokens[] = {
        "sdRoundedBox",
        "uBoxParams",
        "uBorderColor",
        "uShadowParams",
        "uMode == 2",
    };
    for (const char* tok : required_hud_tokens) {
        expect_true(hf.find(tok) != std::string_view::npos,
                    std::string("HUD fragment shader defines ") + tok);
    }
}

void test_duplicate_static_geom_and_neon_clearance() {
    // 1. Synthetic duplicate coplanar static geom pair
    hb::core::MeshWorld mw;
    mw.vertices = {
        {0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f},
        {10.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 10.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f},
    };
    hb::core::MeshGeom g0;
    g0.name = "T:NEONRING";
    g0.flags.is_decal = true;
    g0.material.diffuse = {1.0f, 0.96f, 0.0f, 1.0f};
    g0.indices = {0, 1, 2};
    hb::core::MeshGeom g1 = g0;
    g1.name = "T:NEONRING01";
    mw.geoms.push_back(g0);
    mw.geoms.push_back(g1);

    const auto dups = hb::render::find_duplicate_static_geom_indices(mw);
    expect_true(dups.size() == 2, "Duplicate flag vector matches geom count");
    expect_true(!dups[0], "First geom kept");
    expect_true(dups[1], "Exact coplanar duplicate geom skipped");

    // 2. NeonPlatform radial clearance & bottom Z-bias constants
    expect_true(hb::game::DynamicWorld::kNeonPlatformRenderRadiusScale * 42.8f < 34.0f,
                "NeonPlatform scaled radius clears 34.0 inner NeonToob ring");
    expect_true(hb::game::DynamicWorld::kNeonPlatformRenderRadiusScale * 42.8f > 26.0f,
                "NeonPlatform scaled radius remains larger than player ball radius");
    expect_true(hb::game::DynamicWorld::kNeonPlatformRenderBottomBias >= 0.25f,
                "NeonPlatform applies bottom Z-bias above static lower floor");

    // 3. Synthetic NeonPlatform render transform check (scale & bottom Y bias)
    hb::core::MeshWorld neon_mw;
    neon_mw.ref_points.push_back({"NEONPLATFORM", {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, false, {}});
    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(neon_mw, "LevelDark");
    std::vector<hb::game::DynamicRenderItem> items;
    dw.collect_render_items(1.0f, items);
    expect_true(items.size() == 1, "Synthetic NeonPlatform emits 1 render item");
    if (items.size() == 1) {
        const auto& m = items[0].model_matrix;
        const float sx = std::sqrt(m.at(0, 0) * m.at(0, 0) + m.at(0, 1) * m.at(0, 1) + m.at(0, 2) * m.at(0, 2));
        const float sz = std::sqrt(m.at(2, 0) * m.at(2, 0) + m.at(2, 1) * m.at(2, 1) + m.at(2, 2) * m.at(2, 2));
        expect_near(sx, hb::game::DynamicWorld::kNeonPlatformRenderRadiusScale, 1e-4f, "NeonPlatform X scale");
        expect_near(sz, hb::game::DynamicWorld::kNeonPlatformRenderRadiusScale, 1e-4f, "NeonPlatform Z scale");
        expect_near(m.at(3, 1), 0.0f, 1e-4f, "NeonPlatform top idle Y un-biased");
    }

    // 4. Real LevelDark.MESHWORLD duplicate guard check when local assets are present
#if defined(HAMSTERBALL_ASSETS_DIR)
    const std::filesystem::path assets_dir(HAMSTERBALL_ASSETS_DIR);
#else
    const std::filesystem::path assets_dir("assets");
#endif
    const auto dark_path = assets_dir / "Levels" / "LevelDark.MESHWORLD";
    if (std::filesystem::exists(dark_path)) {
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(dark_path.string());
        expect_true(loaded.ok, "Loaded real LevelDark.MESHWORLD");
        if (loaded.ok) {
            const auto real_dups = hb::render::find_duplicate_static_geom_indices(loaded.world);
            size_t dup_count = 0;
            bool caught_neonring_dup = false;
            for (size_t i = 0; i < real_dups.size(); ++i) {
                if (real_dups[i]) {
                    ++dup_count;
                    if (loaded.world.geoms[i].name == "T:NEONRING01") {
                        caught_neonring_dup = true;
                    }
                }
            }
            expect_true(dup_count >= 2, "LevelDark duplicate guard catches >=2 exact coplanar geoms");
            expect_true(caught_neonring_dup, "LevelDark duplicate guard skips T:NEONRING01");
        }
    }
}

void test_ball_shadow_math() {
    std::vector<hb::physics::DynamicColliderInstance> no_dyn;

    // Flat floor at y = 0
    hb::physics::CollisionWorld flat_cw;
    flat_cw.build_from_triangles({
        make_tri({-500.0f, 0.0f, -500.0f}, {-500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, 500.0f}),
        make_tri({-500.0f, 0.0f, -500.0f}, {500.0f, 0.0f, 500.0f}, {500.0f, 0.0f, -500.0f}),
    });

    const auto sh_ground = hb::render::compute_ball_shadow(
        {0.0f, 26.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 26.0f, 1.0f, false, flat_cw, no_dyn);
    expect_true(sh_ground.valid, "Grounded ball shadow is valid");
    expect_near(sh_ground.position.y, 0.0f, 0.05f, "Grounded shadow hits y=0");
    expect_near(sh_ground.normal.y, 1.0f, 0.05f, "Grounded shadow normal points +Y");
    expect_true(sh_ground.opacity > 0.70f, "Grounded shadow is dense/dark");
    expect_true(sh_ground.softness < 0.05f, "Grounded shadow is tight/crisp");

    // Airborne at air_height = 100
    const auto sh_air = hb::render::compute_ball_shadow(
        {0.0f, 126.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 26.0f, 1.0f, false, flat_cw, no_dyn);
    expect_true(sh_air.valid, "Airborne ball shadow is valid");
    expect_true(sh_air.opacity < sh_ground.opacity, "Airborne shadow fades compared to grounded");
    expect_true(sh_air.radius > sh_ground.radius, "Airborne shadow widens compared to grounded");
    expect_true(sh_air.softness > 0.30f, "Airborne shadow softens with height");

    // Shrunk mini ball (Race 9 radius = 13.0)
    const auto sh_mini = hb::render::compute_ball_shadow(
        {0.0f, 13.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 13.0f, 1.0f, false, flat_cw, no_dyn);
    expect_true(sh_mini.valid, "Mini ball shadow is valid");
    expect_near(sh_mini.radius, sh_ground.radius * 0.5f, 0.25f, "Mini ball shadow scales proportionally");

    // Void (outside floor bounds)
    const auto sh_void = hb::render::compute_ball_shadow(
        {2000.0f, 50.0f, 2000.0f}, {0.0f, -1.0f, 0.0f}, 26.0f, 1.0f, false, flat_cw, no_dyn);
    expect_true(!sh_void.valid, "Shadow disappears over empty void");

    // Shattered ball
    const auto sh_dead = hb::render::compute_ball_shadow(
        {0.0f, 26.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 26.0f, 1.0f, true, flat_cw, no_dyn);
    expect_true(!sh_dead.valid, "Shadow disappears while ball is shattered");

    // Tilted ramp
    hb::physics::CollisionWorld ramp_cw;
    ramp_cw.build_from_triangles({
        make_tri({-200.0f, -100.0f, -200.0f}, {-200.0f, 100.0f, 200.0f}, {200.0f, 100.0f, 200.0f}),
        make_tri({-200.0f, -100.0f, -200.0f}, {200.0f, 100.0f, 200.0f}, {200.0f, -100.0f, -200.0f}),
    });
    const auto sh_ramp = hb::render::compute_ball_shadow(
        {0.0f, 40.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 26.0f, 1.0f, false, ramp_cw, no_dyn);
    expect_true(sh_ramp.valid, "Ramp shadow is valid");
    expect_near(sh_ramp.position.y, 0.0f, 0.2f, "Ramp shadow hits center plane y=0");
    expect_true(std::fabs(sh_ramp.normal.z) > 0.35f, "Ramp shadow aligns to tilted normal");

    // Shifted gravity (+X wall at x=100, Race 9 Odd Race style)
    hb::physics::CollisionWorld wall_cw;
    wall_cw.build_from_triangles({
        make_tri({100.0f, -200.0f, -200.0f}, {100.0f, 200.0f, -200.0f}, {100.0f, 200.0f, 200.0f}),
        make_tri({100.0f, -200.0f, -200.0f}, {100.0f, 200.0f, 200.0f}, {100.0f, -200.0f, 200.0f}),
    });
    const auto sh_grav = hb::render::compute_ball_shadow(
        {74.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 26.0f, 1.0f, false, wall_cw, no_dyn);
    expect_true(sh_grav.valid, "Shifted-gravity shadow hits +X wall");
    expect_near(sh_grav.position.x, 100.0f, 0.1f, "Shifted-gravity shadow x=100");
    expect_near(sh_grav.normal.x, -1.0f, 0.05f, "Shifted-gravity shadow normal points -X");

    // AI 8-ball (r = 35.0) dynamic floor shadow
    const auto sh_8ball = hb::render::compute_ball_shadow(
        {0.0f, 35.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, 35.0f, 1.0f, false, flat_cw, no_dyn);
    expect_true(sh_8ball.valid, "8-ball grounded shadow is valid");
    expect_true(sh_8ball.radius > sh_ground.radius, "8-ball shadow scales larger than player ball shadow");
    expect_near(sh_8ball.position.y, 0.0f, 0.05f, "8-ball shadow hits y=0");
    const auto sh_8ball_void = hb::render::compute_ball_shadow(
        {2000.0f, 35.0f, 2000.0f}, {0.0f, -1.0f, 0.0f}, 35.0f, 1.0f, false, flat_cw, no_dyn);
    expect_true(!sh_8ball_void.valid, "8-ball shadow disappears over empty void");
}

void test_lighting_and_material_classification() {
    const auto neon_bd = hb::render::resolve_race_backdrop("LevelDark", {0.0f, 0.0f, 0.0f});
    const auto neon_lt = hb::render::resolve_race_lighting("LevelDark", neon_bd, {0.0f, 0.0f, 0.0f});
    expect_true(neon_lt.enable_ball_spotlight, "Neon Race enables dynamic ball spotlight");
    expect_true(neon_lt.spotlight_radius >= 250.0f && neon_lt.spotlight_radius <= 420.0f,
                "Neon spotlight radius focused in [250, 420]");
    expect_true(neon_lt.spotlight_intensity > 0.75f, "Neon spotlight intensity > 0.75");
    expect_true(neon_lt.neon_emissive_boost >= 1.2f, "Neon emissive boost >= 1.2");
    expect_true(neon_lt.sky_ambient.r <= 0.06f && neon_lt.ground_ambient.r <= 0.03f,
                "Neon Race keeps truly dark ambient atmosphere");
    expect_true(neon_lt.directional_scale <= 0.25f,
                "Neon Race dims directional light for dramatic darkness");

    const auto w1_bd = hb::render::resolve_race_backdrop("Level1", {0.80f, 0.54f, 0.86f});
    const auto w1_lt = hb::render::resolve_race_lighting("Level1", w1_bd, {0.71f, 0.71f, 0.71f});
    expect_true(!w1_lt.enable_ball_spotlight, "Warm-up Race disables Neon spotlight");
    expect_true(w1_lt.profile.kind == hb::render::LightingProfileKind::BrightPastel,
                "Warm-up Race uses BrightPastel profile");

    const auto m14_bd = hb::render::resolve_race_backdrop("Level10", {0.0f, 0.0f, 0.0f});
    const auto m14_lt = hb::render::resolve_race_lighting("Level10", m14_bd, {0.39f, 0.39f, 0.39f});
    expect_true(!m14_lt.enable_ball_spotlight, "Master Race disables Neon spotlight");
    expect_true(m14_lt.profile.kind == hb::render::LightingProfileKind::RichDark,
                "Master Race uses RichDark profile");
    expect_true(m14_lt.sky_bounce_color.r > 0.45f,
                "Master Race retains non-zero neutral sky bounce despite black void backdrop");

    const auto sky_bd = hb::render::resolve_race_backdrop("Level9", {0.93f, 0.98f, 1.0f});
    const auto sky_lt = hb::render::resolve_race_lighting("Level9", sky_bd, {0.64f, 0.64f, 0.64f});
    expect_true(!sky_lt.enable_ball_spotlight, "Sky Race disables Neon spotlight");
    expect_true(sky_lt.sky_bounce_color.b >= sky_lt.ground_bounce_color.b,
                "Sky bounce brighter than ground bounce");

    // Verify top vs lit-side vs shadowed-side face contrast separation on non-Neon races vs dark Neon Race
    const hb::math::Vec3 key_l = hb::math::Vec3{0.45f, 0.78f, -0.43f}.normalized();
    const hb::math::Vec3 n_top{0.0f, 1.0f, 0.0f};
    const hb::math::Vec3 n_lit_side = hb::math::Vec3{key_l.x, 0.0f, key_l.z}.normalized();
    const hb::math::Vec3 n_shadow_side = -n_lit_side;

    const auto d3_bd = hb::render::resolve_race_backdrop("Level3", {0.3f, 0.7f, 0.4f});
    const auto d3_lt = hb::render::resolve_race_lighting("Level3", d3_bd, {0.55f, 0.55f, 0.55f});
    const float d3_top = hb::render::evaluate_face_lighting_luma(d3_lt, n_top, key_l);
    const float d3_lit = hb::render::evaluate_face_lighting_luma(d3_lt, n_lit_side, key_l);
    const float d3_shd = hb::render::evaluate_face_lighting_luma(d3_lt, n_shadow_side, key_l);
    expect_true(d3_top > d3_lit && d3_lit > d3_shd,
                "Dizzy Race preserves top > lit-side > shadowed-side ordering");
    expect_true((d3_top - d3_shd) >= 0.28f && (d3_lit - d3_shd) >= 0.14f,
                "Dizzy Race has strong architectural face contrast separation");

    const float w1_top = hb::render::evaluate_face_lighting_luma(w1_lt, n_top, key_l);
    const float w1_lit = hb::render::evaluate_face_lighting_luma(w1_lt, n_lit_side, key_l);
    const float w1_shd = hb::render::evaluate_face_lighting_luma(w1_lt, n_shadow_side, key_l);
    expect_true(w1_top > w1_lit && w1_lit > w1_shd && (w1_top - w1_shd) >= 0.28f,
                "Warm-up Race maintains strong top-vs-side lighting contrast");

    const float neon_top = hb::render::evaluate_face_lighting_luma(neon_lt, n_top, key_l);
    const float neon_lit = hb::render::evaluate_face_lighting_luma(neon_lt, n_lit_side, key_l);
    const float neon_shd = hb::render::evaluate_face_lighting_luma(neon_lt, n_shadow_side, key_l);
    expect_true(neon_top <= 0.25f && neon_lit <= 0.25f && neon_shd <= 0.10f,
                "Neon Race remains genuinely dark in ambient/shadowed regions");

    hb::core::MeshGeom glass_g;
    glass_g.name = "N:GLASS";
    glass_g.flags.is_alpha_test = true;
    glass_g.material.has_reflection = true;
    glass_g.material.diffuse = {0.4f, 0.75f, 1.0f, 0.5f};
    const auto glass_p = hb::render::classify_surface_material(glass_g, false);
    expect_true(glass_p.fresnel_strength > 0.4f, "Race 12 glass uses strong Fresnel");

    hb::core::MeshGeom tube_g;
    tube_g.name = "O:Tube01";
    tube_g.flags.is_translucent = true;
    tube_g.material.diffuse = {0.95f, 0.78f, 0.0f, 0.6f};
    const auto tube_p = hb::render::classify_surface_material(tube_g, false);
    expect_true(tube_p.fresnel_strength > 0.4f, "Race 10 yellow tube uses Fresnel sheen");

    hb::core::MeshGeom chk_g;
    chk_g.material.has_texture = true;
    chk_g.material.texture_filename = "PinkChecker.bmp";
    chk_g.material.diffuse = {1.0f, 1.0f, 1.0f, 1.0f};
    const auto chk_p = hb::render::classify_surface_material(chk_g, false);
    expect_near(chk_p.spec_intensity, 0.0f, 1e-4f,
                "Checker floor skips forced white specular washout");

    hb::core::MeshGeom tar_g;
    tar_g.material.has_texture = true;
    tar_g.material.texture_filename = "Tar.png";
    tar_g.material.diffuse = {1.0f, 1.0f, 1.0f, 1.0f};
    const auto tar_p = hb::render::classify_surface_material(tar_g, false);
    expect_true(tar_p.spec_intensity >= 0.40f, "Tar surface uses glossy specular highlight");

    hb::core::MeshGeom neon_g;
    neon_g.name = "T:NEONSTRIP";
    neon_g.material.emissive = {1.0f, 0.92f, 0.0f, 1.0f};
    const auto neon_p = hb::render::classify_surface_material(neon_g, true);
    expect_true(neon_p.emissive_boost >= 1.2f, "Neon emissive geom receives glow boost");
}

void test_hamster_and_ball_rolling_animation() {
    hb::physics::CollisionWorld cw;
    cw.build_from_triangles({
        make_tri({-1000.0f, 0.0f, -1000.0f}, {-1000.0f, 0.0f, 1000.0f}, {1000.0f, 0.0f, 1000.0f}),
        make_tri({-1000.0f, 0.0f, -1000.0f}, {1000.0f, 0.0f, 1000.0f}, {1000.0f, 0.0f, -1000.0f}),
    });

    // 1. Quaternion rolling stays unit-length, rotates proportionally, and interpolates cleanly.
    hb::physics::BallState ball;
    hb::physics::BallPhysics::reset(ball, {0.0f, 26.0f, 0.0f});
    const auto q0 = ball.sphere_rotation;
    for (int t = 0; t < 25; ++t) {
        hb::physics::BallPhysics::apply_force_v2(ball, {1.0f, 0.0f, 0.0f}, 0.25f);
        hb::physics::BallPhysics::step_fixed(ball, cw);
    }
    const auto& q1 = ball.sphere_rotation;
    const float q_norm = std::sqrt(q1.w * q1.w + q1.x * q1.x + q1.y * q1.y + q1.z * q1.z);
    expect_true(std::isfinite(q_norm), "Sphere quaternion norm is finite");
    expect_near(q_norm, 1.0f, 1e-3f, "Sphere quaternion remains normalized (|q| ~ 1.0)");
    expect_true(std::fabs(q1.w - q0.w) > 0.02f || std::fabs(q1.z - q0.z) > 0.02f,
                "Sphere quaternion rotates physically during roll");
    const auto m_mid = ball.sphere_model_matrix(0.5f);
    expect_true(std::isfinite(m_mid.at(0, 0)) && std::isfinite(m_mid.at(3, 0)),
                "Interpolated sphere_model_matrix(0.5) is finite");

    // 2. Speed-scaled hamster run cycle: faster velocity advances phase strictly faster.
    hb::physics::BallState slow_b;
    hb::physics::BallState fast_b;
    hb::physics::BallPhysics::reset(slow_b, {0.0f, 26.0f, 0.0f});
    hb::physics::BallPhysics::reset(fast_b, {0.0f, 26.0f, 0.0f});
    float slow_total = 0.0f;
    float fast_total = 0.0f;
    for (int t = 0; t < 20; ++t) {
        const float sp = slow_b.hamster_anim_phase;
        const float fp = fast_b.hamster_anim_phase;
        hb::physics::BallPhysics::apply_force_v2(slow_b, {0.0f, 0.0f, 1.0f}, 0.06f);
        hb::physics::BallPhysics::step_fixed(slow_b, cw);
        hb::physics::BallPhysics::apply_force_v2(fast_b, {0.0f, 0.0f, 1.0f}, 0.35f);
        hb::physics::BallPhysics::step_fixed(fast_b, cw);
        float ds = slow_b.hamster_anim_phase - sp;
        if (ds < 0.0f) ds += 4.0f;
        float df = fast_b.hamster_anim_phase - fp;
        if (df < 0.0f) df += 4.0f;
        slow_total += ds;
        fast_total += df;
    }
    expect_true(fast_total > slow_total * 1.5f,
                "Faster ball speed advances hamster run cycle strictly faster");

    // 3. Smooth yaw steering & banking lean into sharp turns
    hb::physics::BallState turn_b;
    hb::physics::BallPhysics::reset(turn_b, {0.0f, 26.0f, 0.0f});
    for (int t = 0; t < 25; ++t) {
        hb::physics::BallPhysics::apply_force_v2(turn_b, {0.0f, 0.0f, 1.0f}, 0.25f);
        hb::physics::BallPhysics::step_fixed(turn_b, cw);
    }
    const float yaw_before = turn_b.hamster_yaw;
    bool saw_bank = false;
    for (int t = 0; t < 15; ++t) {
        hb::physics::BallPhysics::apply_force_v2(turn_b, {1.0f, 0.0f, 0.0f}, 0.25f);
        hb::physics::BallPhysics::step_fixed(turn_b, cw);
        if (std::fabs(turn_b.hamster_bank) > 0.01f) {
            saw_bank = true;
        }
    }
    expect_true(std::fabs(turn_b.hamster_yaw - yaw_before) > 0.2f,
                "Hamster yaw steers smoothly toward new input direction");
    expect_true(saw_bank, "Hamster banks/leans during sharp turns");

    // 4. Medium-fall slow debuff induces dizzy wobble, idle breathes, reset() stabilizes cleanly.
    hb::physics::BallPhysics::apply_temporary_slow(turn_b, 50, 0.6f, 0);
    bool saw_wobble = false;
    for (int t = 0; t < 25; ++t) {
        hb::physics::BallPhysics::step_fixed(turn_b, cw);
        if (std::fabs(turn_b.hamster_bank) > 0.02f) {
            saw_wobble = true;
        }
    }
    expect_true(saw_wobble, "Slow debuff triggers subtle dizzy body wobble");

    hb::physics::BallPhysics::reset(turn_b, {0.0f, 26.0f, 0.0f});
    expect_true(turn_b.hamster_frame == hb::physics::HamsterAnimFrame::Waiting,
                "reset() returns hamster to Waiting frame");
    expect_near(turn_b.hamster_bank, 0.0f, 1e-5f, "reset() zeros hamster_bank");
    expect_near(turn_b.landing_squash, 0.0f, 1e-5f, "reset() zeros landing_squash");

    // Idle breathing gently moves hamster_bob
    bool saw_breath = false;
    for (int t = 0; t < 60; ++t) {
        hb::physics::BallPhysics::step_fixed(turn_b, cw);
        if (std::fabs(turn_b.hamster_bob) > 0.05f) {
            saw_breath = true;
        }
    }
    expect_true(saw_breath, "Idle hamster shows subtle breathing bob");
    expect_true(turn_b.hamster_frame == hb::physics::HamsterAnimFrame::Waiting,
                "Idle hamster stays in Waiting frame");

    // 5. Shifted gravity (Race 9 Odd Race) still updates normalized quaternion rolling.
    hb::physics::BallState grav_b;
    hb::physics::BallPhysics::reset(grav_b, {-26.0f, 0.0f, 0.0f});
    grav_b.gravity_plane = hb::physics::GravityPlane::TiltedX;
    grav_b.on_ground = true;
    grav_b.ground_normal = {1.0f, 0.0f, 0.0f};
    hb::physics::CollisionWorld wall_cw;
    wall_cw.build_from_triangles({
        make_tri({0.0f, -500.0f, -500.0f}, {0.0f, -500.0f, 500.0f}, {0.0f, 500.0f, 500.0f}),
        make_tri({0.0f, -500.0f, -500.0f}, {0.0f, 500.0f, 500.0f}, {0.0f, 500.0f, -500.0f}),
    });
    for (int t = 0; t < 15; ++t) {
        hb::physics::BallPhysics::apply_force_v2(grav_b, {0.0f, 0.0f, 1.0f}, 0.25f);
        hb::physics::BallPhysics::step_fixed(grav_b, wall_cw);
    }
    const auto& qg = grav_b.sphere_rotation;
    const float qg_norm = std::sqrt(qg.w * qg.w + qg.x * qg.x + qg.y * qg.y + qg.z * qg.z);
    expect_near(qg_norm, 1.0f, 1e-3f, "Shifted-gravity sphere quaternion stays normalized");
    expect_true(std::fabs(qg.w - 1.0f) > 0.005f, "Shifted-gravity ball rolls visibly");
}

void test_all15_lighting_profiles_and_vertex_ao() {
    const auto catalog = hb::game::RaceCatalog::built_in_defaults();
    expect_true(catalog.size() == 15, "Catalog contains 15 races");

    int count_bright = 0;
    int count_standard = 0;
    int count_rich = 0;
    int count_neon = 0;
    float neon_amb = 1.0f;
    float min_non_neon_amb = 10.0f;
    float max_bright_exp = 0.0f;
    float std_exp = 0.0f;
    float rich_amb = 0.0f;
    float std_amb = 0.0f;

    for (const auto& race : catalog.races()) {
        const std::string stem = std::filesystem::path(race.level_file).stem().string();
        const auto prof = hb::render::resolve_lighting_profile(stem);
        expect_true(std::isfinite(prof.exposure) && prof.exposure >= 0.8f && prof.exposure <= 1.2f,
                    stem + " exposure in [0.8, 1.2]");
        expect_true(std::isfinite(prof.key_intensity) && prof.key_intensity >= 0.03f && prof.key_intensity <= 1.2f,
                    stem + " key_intensity in [0.03, 1.2]");
        expect_true(std::isfinite(prof.ambient_intensity) && prof.ambient_intensity >= 0.02f && prof.ambient_intensity <= 1.1f,
                    stem + " ambient_intensity in [0.02, 1.1]");

        switch (prof.kind) {
            case hb::render::LightingProfileKind::BrightPastel:
                ++count_bright;
                min_non_neon_amb = std::min(min_non_neon_amb, prof.ambient_intensity);
                max_bright_exp = std::max(max_bright_exp, prof.exposure);
                break;
            case hb::render::LightingProfileKind::StandardArcade:
                ++count_standard;
                min_non_neon_amb = std::min(min_non_neon_amb, prof.ambient_intensity);
                std_exp = prof.exposure;
                std_amb = prof.ambient_intensity;
                break;
            case hb::render::LightingProfileKind::RichDark:
                ++count_rich;
                min_non_neon_amb = std::min(min_non_neon_amb, prof.ambient_intensity);
                rich_amb = prof.ambient_intensity;
                break;
            case hb::render::LightingProfileKind::NeonDark:
                ++count_neon;
                neon_amb = prof.ambient_intensity;
                break;
        }
    }

    expect_true(count_bright == 4 && count_standard == 7 && count_rich == 3 && count_neon == 1,
                "All 15 races assigned to exact 4 lighting profiles (4/7/3/1)");
    expect_true(neon_amb < min_non_neon_amb * 0.15f,
                "Neon Race ambient_intensity is strictly lowest across all 15 races");
    expect_true(max_bright_exp < std_exp, "BrightPastel exposure restrained below StandardArcade");
    expect_true(rich_amb > std_amb, "RichDark ambient bounce lifted above StandardArcade");

    // Synthetic concave floor+wall corner Vertex AO test
    hb::core::MeshWorld mw;
    mw.vertices = {
        {0.0f,   0.0f, 0.0f,   0.0f, 1.0f,  0.0f, 0.0f, 0.0f},  // 0: corner floor vertex
        {200.0f, 0.0f, 200.0f, 0.0f, 1.0f,  0.0f, 1.0f, 1.0f},  // 1: open flat floor vertex
        {200.0f, 0.0f, 0.0f,   0.0f, 1.0f,  0.0f, 1.0f, 0.0f},  // 2: edge floor vertex
        {0.0f,  20.0f, 0.0f,   0.0f, 0.0f,  1.0f, 0.0f, 1.0f},  // 3: wall occluder above corner
        {20.0f, 20.0f, 0.0f,   0.0f, 0.0f,  1.0f, 1.0f, 1.0f},  // 4: wall occluder
        {0.0f,   0.0f, 2.0f,   0.0f, 0.0f,  1.0f, 0.0f, 0.0f},  // 5: wall base
    };
    hb::core::MeshGeom g;
    g.name = "SOLID_CORNER";
    g.material.diffuse = {1.0f, 1.0f, 1.0f, 1.0f};
    g.indices = {0, 1, 2, 5, 3, 4};
    mw.geoms.push_back(g);

    const auto ao = hb::render::compute_world_vertex_ao(mw);
    expect_true(ao.size() == mw.vertices.size(), "Vertex AO output matches vertex count");
    for (float v : ao) {
        expect_true(std::isfinite(v) && v >= 0.75f && v <= 1.0f,
                    "Synthetic Vertex AO value finite and in [0.75, 1.0]");
    }
    expect_true(ao[0] < 0.96f && ao[1] >= 0.98f,
                "Concave corner vertex AO is darker than open flat floor vertex");

    // Real assets AO timing & bounds check (when local assets/ is present)
#if defined(HAMSTERBALL_ASSETS_DIR)
    const std::filesystem::path assets_dir(HAMSTERBALL_ASSETS_DIR);
#else
    const std::filesystem::path assets_dir("assets");
#endif
    const char* sample_levels[3] = {"Level1.MESHWORLD", "Level3.MESHWORLD", "LevelDark.MESHWORLD"};
    for (const char* lvl : sample_levels) {
        const auto path = assets_dir / "Levels" / lvl;
        if (!std::filesystem::exists(path)) {
            continue;
        }
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(path.string());
        expect_true(loaded.ok, std::string("Loaded ") + lvl + " for Vertex AO test");
        if (!loaded.ok) {
            continue;
        }
        const auto t0 = std::chrono::steady_clock::now();
        const auto level_ao = hb::render::compute_world_vertex_ao(loaded.world);
        const auto t1 = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        bool all_ok = (level_ao.size() == loaded.world.vertices.size());
        for (float v : level_ao) {
            if (!std::isfinite(v) || v < 0.75f || v > 1.0f) {
                all_ok = false;
                break;
            }
        }
        expect_true(all_ok, std::string(lvl) + " Vertex AO values finite and in [0.75, 1.0]");
#if defined(NDEBUG)
        expect_true(ms < 50.0, std::string(lvl) + " Vertex AO computed in < 50 ms (Release)");
#else
        expect_true(ms < 250.0, std::string(lvl) + " Vertex AO computed in < 250 ms (Debug)");
#endif
    }
}

void test_race10_extruded_3d_sawblade() {
    // 1. Standalone procedural extruded 3D metallic sawblade (CI-safe, no assets required)
    const auto blade = hb::render::build_race10_extruded_sawblade_model(nullptr);
    expect_true(blade.objects.size() == 3,
                "Extruded Race 10 sawblade has 3 metallic sub-objects (body, teeth, spine)");
    expect_true(blade.total_triangle_count == 172,
                "Extruded Race 10 sawblade has expected 172 solid triangles");
    expect_true(blade.total_vertex_count == 516,
                "Extruded Race 10 sawblade has expected 516 flat-shaded vertices");
    expect_true(blade.unique_textures().empty(),
                "Extruded Race 10 sawblade uses zero textures (no unmasked saw.png black-box quad)");

    const float dx = blade.computed_bounds.max.x - blade.computed_bounds.min.x;
    const float dy = blade.computed_bounds.max.y - blade.computed_bounds.min.y;
    const float dz = blade.computed_bounds.max.z - blade.computed_bounds.min.z;
    expect_true(dx >= 4.0f, "Extruded Race 10 sawblade has real 3D X thickness (>= 4.0u, not flat 2D)");
    expect_true(dy >= 190.0f, "Extruded Race 10 sawblade spans full vertical height (>= 190.0u)");
    expect_true(dz >= 55.0f, "Extruded Race 10 sawblade spans full Z width incl. teeth (>= 55.0u)");

    // Exact alignment with Race 10 Handsaw hitbox in DynamicWorld.cpp:
    //   bmin = {-4.5, -132.0, -34.0}, bmax = {7.5, 66.0, 32.0}
    expect_true(blade.computed_bounds.min.x >= -4.5f && blade.computed_bounds.max.x <= 7.5f,
                "Extruded sawblade X fits inside Handsaw hitbox [-4.5, 7.5]");
    expect_true(blade.computed_bounds.min.y >= -132.0f && blade.computed_bounds.max.y <= 66.0f,
                "Extruded sawblade Y fits inside Handsaw hitbox [-132.0, 66.0]");
    expect_true(blade.computed_bounds.min.z >= -34.0f && blade.computed_bounds.max.z <= 32.0f,
                "Extruded sawblade Z fits inside Handsaw hitbox [-34.0, 32.0]");

    double signed_vol_x6 = 0.0;
    size_t tooth_tip_verts = 0;
    bool all_normals_valid = true;
    bool all_winding_outward = true;
    bool all_metallic_untextured = true;

    for (const auto& obj : blade.objects) {
        if (obj.material.has_texture || obj.material.specular.r < 0.80f || obj.material.power < 40.0f) {
            all_metallic_untextured = false;
        }
        for (const auto& v : obj.vertices) {
            const float nlen = std::sqrt(v.nx * v.nx + v.ny * v.ny + v.nz * v.nz);
            if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
                !std::isfinite(v.nx) || !std::isfinite(v.ny) || !std::isfinite(v.nz) ||
                std::fabs(nlen - 1.0f) > 1e-3f) {
                all_normals_valid = false;
            }
            if (v.z <= -31.5f) {
                ++tooth_tip_verts;
            }
        }
        for (size_t i = 0; i + 2 < obj.indices.size(); i += 3) {
            const auto& va = obj.vertices[obj.indices[i]];
            const auto& vb = obj.vertices[obj.indices[i + 1]];
            const auto& vc = obj.vertices[obj.indices[i + 2]];
            const hb::math::Vec3 a{va.x, va.y, va.z};
            const hb::math::Vec3 b{vb.x, vb.y, vb.z};
            const hb::math::Vec3 c{vc.x, vc.y, vc.z};
            const hb::math::Vec3 cross = (b - a).cross(c - a);
            const hb::math::Vec3 stored_n{va.nx, va.ny, va.nz};
            if (cross.dot(stored_n) <= 0.0f) {
                all_winding_outward = false;
            }
            signed_vol_x6 += static_cast<double>(a.dot(cross));
        }
    }

    const double signed_volume = signed_vol_x6 / 6.0;
    expect_true(all_metallic_untextured,
                "All sawblade sub-objects use untextured brushed metallic steel material");
    expect_true(all_normals_valid,
                "All sawblade vertex positions & unit normals are finite (no NaN)");
    expect_true(all_winding_outward,
                "Every sawblade triangle matches LH GL_CW outward normal winding");
    expect_true(signed_volume > 30000.0,
                "Closed extruded 3D sawblade has strictly positive watertight volume");
    expect_true(tooth_tip_verts >= 14,
                "Sawblade contains geometric 3D serrated tooth tips along -Z cutting edge");

    // 2. Real Level8-Saw.MESHWORLD integration: replaces flat O:SAW & preserves 3D O:HANDLE
#if defined(HAMSTERBALL_ASSETS_DIR)
    const std::filesystem::path assets_dir(HAMSTERBALL_ASSETS_DIR);
#else
    const std::filesystem::path assets_dir("assets");
#endif
    const auto saw_path = assets_dir / "Levels" / "Level8-Saw.MESHWORLD";
    if (std::filesystem::exists(saw_path)) {
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(saw_path.string());
        expect_true(loaded.ok, "Loaded real Level8-Saw.MESHWORLD");
        if (loaded.ok) {
            const auto full_saw = hb::render::build_race10_extruded_sawblade_model(&loaded.world);
            expect_true(full_saw.objects.size() > 3,
                        "Level8-Saw extruded model preserves 3D O:HANDLE sub-objects");
            expect_true(full_saw.total_triangle_count >= 300,
                        "Level8-Saw extruded model combines 3D blade + 3D wooden handle (>= 300 tris)");
            expect_true(full_saw.unique_textures().empty(),
                        "Level8-Saw extruded model strips flat saw.png card completely");
            const float fdx = full_saw.computed_bounds.max.x - full_saw.computed_bounds.min.x;
            const float fdy = full_saw.computed_bounds.max.y - full_saw.computed_bounds.min.y;
            const float fdz = full_saw.computed_bounds.max.z - full_saw.computed_bounds.min.z;
            expect_true(fdx > 8.0f && fdy > 230.0f && fdz > 70.0f,
                        "Full Level8-Saw 3D model has real volume across all 3 axes");
            bool full_normals_ok = true;
            for (const auto& obj : full_saw.objects) {
                for (const auto& v : obj.vertices) {
                    if (!std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
                        !std::isfinite(v.nx) || !std::isfinite(v.ny) || !std::isfinite(v.nz)) {
                        full_normals_ok = false;
                        break;
                    }
                }
            }
            expect_true(full_normals_ok, "Full Level8-Saw 3D model has zero NaN vertices/normals");
        }
    }
}

void test_character_interpolation_kinematics_and_camera() {
    hb::physics::CollisionWorld flat_cw;
    flat_cw.build_from_triangles({
        make_tri({-2000.0f, 0.0f, -2000.0f}, {-2000.0f, 0.0f, 2000.0f}, {2000.0f, 0.0f, 2000.0f}),
        make_tri({-2000.0f, 0.0f, -2000.0f}, {2000.0f, 0.0f, 2000.0f}, {2000.0f, 0.0f, -2000.0f}),
    });

    // 1. Sub-frame interpolation (alpha = 0.0, 0.5, 1.0): pos, shortest-path quat slerp, scale, gravity up, reset/teleport sync
    {
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {0.0f, 26.0f, 0.0f});
        // After reset(), prev == curr -> alpha=0 and alpha=1 must match identically (zero smear)
        expect_near((b.interpolated_position(0.0f) - b.interpolated_position(1.0f)).length(),
                    0.0f, 1e-5f, "reset() syncs prev_position == position");
        expect_near(b.interpolated_scale(0.0f), b.interpolated_scale(1.0f), 1e-5f,
                    "reset() syncs prev_visual_scale == visual_scale");
        expect_near((b.interpolated_up_dir(0.0f) - b.interpolated_up_dir(1.0f)).length(),
                    0.0f, 1e-5f, "reset() syncs prev_visual_up == visual_up");

        // Synthetic opposing-hemisphere quaternions (dot < 0) must still shortest-path slerp without 180 deg flip
        b.prev_position = {10.0f, 26.0f, 0.0f};
        b.position = {20.0f, 26.0f, 4.0f};
        const hb::math::Quat qa = hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, 0.20f);
        const hb::math::Quat qb_pos = hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, 0.60f);
        b.prev_sphere_rotation = qa;
        b.sphere_rotation = {-qb_pos.w, -qb_pos.x, -qb_pos.y, -qb_pos.z};  // negated hemisphere

        const hb::math::Vec3 p0 = b.interpolated_position(0.0f);
        const hb::math::Vec3 pm = b.interpolated_position(0.5f);
        const hb::math::Vec3 p1 = b.interpolated_position(1.0f);
        expect_near((p0 - b.prev_position).length(), 0.0f, 1e-5f, "alpha=0.0 matches prev_position");
        expect_near((p1 - b.position).length(), 0.0f, 1e-5f, "alpha=1.0 matches curr position");
        expect_near((pm - (p0 + p1) * 0.5f).length(), 0.0f, 1e-5f, "alpha=0.5 matches exact midpoint");

        const hb::math::Quat qm = b.interpolated_sphere_rotation(0.5f);
        const hb::math::Quat q_expected = hb::math::Quat::from_axis_angle({0.0f, 0.0f, 1.0f}, 0.40f);
        const float qm_norm = std::sqrt(qm.w * qm.w + qm.x * qm.x + qm.y * qm.y + qm.z * qm.z);
        expect_near(qm_norm, 1.0f, 1e-4f, "Interpolated sphere quaternion stays unit-normalized");
        expect_true(std::fabs(qm.dot(q_expected)) > 0.9999f,
                    "Shortest-path slerp takes 0.40 rad midpoint even with negated quaternion hemisphere");

        // Scale & gravity up-vector sub-frame interpolation (Race 9 shrink & gravity transition)
        b.prev_visual_scale = 1.0f;
        b.visual_scale = 0.5f;
        expect_near(b.interpolated_scale(0.0f), 1.0f, 1e-5f, "Scale alpha=0.0");
        expect_near(b.interpolated_scale(0.5f), 0.75f, 1e-5f, "Scale alpha=0.5 midpoint");
        expect_near(b.interpolated_scale(1.0f), 0.5f, 1e-5f, "Scale alpha=1.0");

        b.prev_visual_up = {0.0f, 1.0f, 0.0f};
        b.visual_up = {1.0f, 0.0f, 0.0f};
        const hb::math::Vec3 up_mid = b.interpolated_up_dir(0.5f);
        expect_near(up_mid.length(), 1.0f, 1e-4f, "Interpolated gravity up-vector stays unit-length");
        expect_near(up_mid.x, 0.70710678f, 1e-3f, "Gravity up slerp midpoint X == cos(45 deg)");
        expect_near(up_mid.y, 0.70710678f, 1e-3f, "Gravity up slerp midpoint Y == sin(45 deg)");

        // sync_render_prev_to_curr eliminates teleport streaking cleanly
        b.sync_render_prev_to_curr(true);
        expect_near((b.interpolated_position(0.0f) - b.interpolated_position(1.0f)).length(),
                    0.0f, 1e-5f, "sync_render_prev_to_curr aligns prev_position == position");
        expect_near(b.interpolated_scale(0.0f), b.interpolated_scale(1.0f), 1e-5f,
                    "sync_render_prev_to_curr aligns scale");
    }

    // 2. Hamster heading anti-snap (180 deg reversal), low-speed anti-jitter deadzone, & monotonic stride phase
    {
        hb::physics::BallState b;
        hb::physics::BallPhysics::reset(b, {0.0f, 26.0f, 0.0f});
        for (int t = 0; t < 25; ++t) {
            hb::physics::BallPhysics::apply_force_v2(b, {0.0f, 0.0f, -1.0f}, 0.25f);
            hb::physics::BallPhysics::step_fixed(b, flat_cw);
        }
        const float yaw_north = b.hamster_yaw;
        // Sudden 180-degree reversal (+Z input)
        hb::physics::BallPhysics::apply_force_v2(b, {0.0f, 0.0f, 1.0f}, 0.25f);
        hb::physics::BallPhysics::step_fixed(b, flat_cw);
        const float first_step_delta = std::fabs(std::atan2(
            std::sin(b.hamster_yaw - yaw_north), std::cos(b.hamster_yaw - yaw_north)));
        expect_true(std::isfinite(b.hamster_yaw), "Hamster yaw stays finite on 180 deg reversal");
        expect_true(first_step_delta > 0.05f && first_step_delta < 0.35f,
                    "180 deg reversal turns smoothly without instant snap");

        float prev_yaw = b.hamster_yaw;
        float max_step = first_step_delta;
        for (int t = 0; t < 40; ++t) {
            hb::physics::BallPhysics::apply_force_v2(b, {0.0f, 0.0f, 1.0f}, 0.25f);
            hb::physics::BallPhysics::step_fixed(b, flat_cw);
            const float step = std::fabs(std::atan2(
                std::sin(b.hamster_yaw - prev_yaw), std::cos(b.hamster_yaw - prev_yaw)));
            max_step = std::max(max_step, step);
            prev_yaw = b.hamster_yaw;
        }
        expect_true(max_step < 0.35f, "Every tick during 180 deg turn stays smoothly bounded");
        const hb::math::Vec3 fwd_after = b.hamster_forward_world(1.0f);
        expect_true(fwd_after.z > 0.90f, "Hamster converges cleanly to reversed +Z heading");

        // Low-speed deadzone: tiny micro-velocity oscillations must NOT jitter heading
        hb::physics::BallPhysics::reset(b, {0.0f, 26.0f, 0.0f});
        b.hamster_yaw = 0.75f;
        b.prev_hamster_yaw = 0.75f;
        b.hamster_target_yaw = 0.75f;
        for (int t = 0; t < 20; ++t) {
            b.velocity = {(t % 2 == 0) ? 0.02f : -0.02f, 0.0f, (t % 2 == 0) ? -0.02f : 0.02f};
            hb::physics::BallPhysics::step_fixed(b, flat_cw);
        }
        expect_near(b.hamster_yaw, 0.75f, 1e-4f,
                    "Low-speed deadzone prevents heading jitter when ball is nearly stationary");

        // Continuous monotonic stride phase across drastic speed changes (fast -> slow -> fast)
        hb::physics::BallPhysics::reset(b, {0.0f, 26.0f, 0.0f});
        float prev_stride = b.hamster_stride_phase;
        bool monotonic = true;
        bool blends_valid = true;
        for (int t = 0; t < 90; ++t) {
            const float mag = (t < 30) ? 0.35f : (t < 60 ? 0.05f : 0.35f);
            hb::physics::BallPhysics::apply_force_v2(b, {1.0f, 0.0f, 0.0f}, mag);
            hb::physics::BallPhysics::step_fixed(b, flat_cw);
            if (!std::isfinite(b.hamster_stride_phase) || b.hamster_stride_phase + 1e-6f < prev_stride) {
                monotonic = false;
            }
            if (b.hamster_run_blend < -1e-4f || b.hamster_run_blend > 1.0001f ||
                b.hamster_air_blend < -1e-4f || b.hamster_air_blend > 1.0001f ||
                b.hamster_dizzy_blend < -1e-4f || b.hamster_dizzy_blend > 1.0001f) {
                blends_valid = false;
            }
            prev_stride = b.hamster_stride_phase;
        }
        expect_true(monotonic && b.hamster_stride_phase > 5.0f,
                    "Continuous stride phase advances monotonically even across speed drops/spikes");
        expect_true(blends_valid && b.hamster_run_blend > 0.7f,
                    "Hamster state blend weights stay normalized in [0, 1]");
    }

    // 3. FollowCamera framerate-independent smoothing stability (60 Hz vs 120 Hz convergence)
    {
        hb::camera::FollowCamera cam60;
        hb::camera::FollowCamera cam120;
        cam60.set_orbit(hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad);
        cam120.set_orbit(hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad);
        cam60.snap_to({0.0f, 0.0f, 0.0f});
        cam120.snap_to({0.0f, 0.0f, 0.0f});

        const hb::math::Vec3 goal_pos{180.0f, 40.0f, -120.0f};
        float prev_dist60 = (cam60.target() - goal_pos).length();
        bool mono60 = true;
        for (int f = 0; f < 60; ++f) {
            cam60.update(goal_pos, 1.0f / 60.0f);
            const float d = (cam60.target() - goal_pos).length();
            if (!std::isfinite(d) || d > prev_dist60 + 1e-4f) {
                mono60 = false;
            }
            prev_dist60 = d;
        }
        float prev_dist120 = (cam120.target() - goal_pos).length();
        bool mono120 = true;
        for (int f = 0; f < 120; ++f) {
            cam120.update(goal_pos, 1.0f / 120.0f);
            const float d = (cam120.target() - goal_pos).length();
            if (!std::isfinite(d) || d > prev_dist120 + 1e-4f) {
                mono120 = false;
            }
            prev_dist120 = d;
        }
        expect_true(mono60 && mono120,
                    "FollowCamera converges monotonically without oscillation at both 60 Hz and 120 Hz");
        expect_true(prev_dist60 < 0.1f && prev_dist120 < 0.1f,
                    "FollowCamera reaches stationary target cleanly within 1.0s at 60 Hz & 120 Hz");
        expect_true((cam60.eye() - cam120.eye()).length() < 0.25f,
                    "FollowCamera eye trajectory is framerate-independent between 60 Hz and 120 Hz");

        // Snap immediately aligns both target and eye with zero lag
        const hb::math::Vec3 snap_pt{900.0f, -200.0f, 450.0f};
        cam60.snap_to(snap_pt);
        expect_near((cam60.target() - snap_pt).length(), 0.0f, 1e-4f,
                    "FollowCamera::snap_to() instantly aligns target");
        expect_true(std::isfinite(cam60.eye().x) && std::isfinite(cam60.eye().y) && std::isfinite(cam60.eye().z),
                    "FollowCamera::snap_to() keeps eye finite");
    }
}

void test_race9_chrome_ball_mesh() {
    const auto model = hb::render::build_race9_chrome_ball_model();
    expect_true(model.objects.size() == 2,
                "Race 9 chrome ball mesh has 2 sub-objects (gold shell + silver band)");
    expect_true(model.total_triangle_count > 300,
                "Race 9 chrome ball mesh is smoothly tessellated");

    for (const auto& obj : model.objects) {
        expect_true(obj.material.power >= 64.0f,
                    "Race 9 chrome ball sub-object has glossy specular exponent");
        for (const auto& v : obj.vertices) {
            const float r = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
            const float nl = std::sqrt(v.nx * v.nx + v.ny * v.ny + v.nz * v.nz);
            expect_near(r, 25.0f, 0.05f, "Chrome ball vertex lies on radius=25 sphere");
            expect_near(nl, 1.0f, 1e-3f, "Chrome ball vertex normal is unit-length");
        }
        for (size_t i = 0; i + 2 < obj.indices.size(); i += 3) {
            const auto& a = obj.vertices[obj.indices[i]];
            const auto& b = obj.vertices[obj.indices[i + 1]];
            const auto& c = obj.vertices[obj.indices[i + 2]];
            const hb::math::Vec3 va{a.x, a.y, a.z};
            const hb::math::Vec3 vb{b.x, b.y, b.z};
            const hb::math::Vec3 vc{c.x, c.y, c.z};
            const hb::math::Vec3 centroid = (va + vb + vc) * (1.0f / 3.0f);
            const hb::math::Vec3 face_n = (vb - va).cross(vc - va);
            expect_true(face_n.dot(centroid) > 0.0f,
                        "Chrome ball triangle winding faces outward (LH GL_CW)");
        }
    }
}

}  // namespace

int main() {
    test_gles3_shader_validation();
    test_duplicate_static_geom_and_neon_clearance();
    test_ball_shadow_math();
    test_lighting_and_material_classification();
    test_all15_lighting_profiles_and_vertex_ao();
    test_hamster_and_ball_rolling_animation();
    test_race10_extruded_3d_sawblade();
    test_character_interpolation_kinematics_and_camera();
    test_race9_chrome_ball_mesh();

    if (g_failures > 0) {
        std::cerr << "[FAIL] " << g_failures << " visual Stage 2 test(s) failed.\n";
        return 1;
    }
    std::cout << "[PASS] All Stage 2 visual unit tests passed.\n";
    return 0;
}
