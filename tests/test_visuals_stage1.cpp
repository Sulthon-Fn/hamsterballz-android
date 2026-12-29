#include "core/MeshWorldLoader.hpp"
#include "game/DynamicWorld.hpp"
#include "game/RaceData.hpp"
#include "render/VisualProfile.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <unordered_map>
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

void expect_str_eq(const std::string& a, const std::string& b, const std::string& msg) {
    if (a != b) {
        std::cerr << "[FAIL] " << msg << " (got='" << a << "', expected='" << b << "')\n";
        ++g_failures;
    }
}

bool color_is_valid(const hb::core::ColorRGB& c) {
    return std::isfinite(c.r) && std::isfinite(c.g) && std::isfinite(c.b) &&
           c.r >= 0.0f && c.r <= 1.0f &&
           c.g >= 0.0f && c.g <= 1.0f &&
           c.b >= 0.0f && c.b <= 1.0f;
}

bool rgba_eq(const uint8_t* p, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    return p[0] == r && p[1] == g && p[2] == b && p[3] == a;
}

void test_pattern_expansion_checker_2x2() {
    // Classic 2x2 white/pink checkerboard -> must expand to crisp 256x256 with ZERO blended pixels.
    const uint8_t src[16] = {
        255, 255, 255, 255,  255, 192, 192, 255,
        255, 192, 192, 255,  255, 255, 255, 255,
    };
    int ow = 0;
    int oh = 0;
    const auto dst = hb::render::expand_pattern_nearest_rgba(src, 2, 2, 256, ow, oh);
    expect_true(ow == 256 && oh == 256, "2x2 checker expands to 256x256");
    expect_true(dst.size() == 256u * 256u * 4u, "2x2 checker output byte size matches");

    auto px = [&](int x, int y) -> const uint8_t* {
        return dst.data() + (static_cast<size_t>(y) * 256u + static_cast<size_t>(x)) * 4u;
    };
    expect_true(rgba_eq(px(0, 0), 255, 255, 255, 255), "Top-left quadrant corner white");
    expect_true(rgba_eq(px(127, 127), 255, 255, 255, 255), "Top-left inner edge sharp white");
    expect_true(rgba_eq(px(128, 0), 255, 192, 192, 255), "Top-right inner edge sharp pink");
    expect_true(rgba_eq(px(0, 128), 255, 192, 192, 255), "Bottom-left inner edge sharp pink");
    expect_true(rgba_eq(px(128, 128), 255, 255, 255, 255), "Bottom-right quadrant white");

    // Verify zero intermediate blurred colors exist across entire 256x256 image.
    bool all_exact = true;
    for (size_t i = 0; i < dst.size(); i += 4u) {
        if (!rgba_eq(dst.data() + i, 255, 255, 255, 255) &&
            !rgba_eq(dst.data() + i, 255, 192, 192, 255)) {
            all_exact = false;
            break;
        }
    }
    expect_true(all_exact, "Expanded 2x2 checker contains zero intermediate blurred colors");
}

void test_pattern_expansion_brick_4x4() {
    // 4x4 vertical-stripe wall texture (e.g. redbrick.png) -> crisp 256x256 vertical stripes.
    uint8_t src[4 * 4 * 4]{};
    for (int y = 0; y < 4; ++y) {
        for (int x = 0; x < 4; ++x) {
            const size_t off = (static_cast<size_t>(y) * 4u + static_cast<size_t>(x)) * 4u;
            const bool light = ((x % 2) == 0);
            src[off + 0] = light ? 255 : 128;
            src[off + 1] = 0;
            src[off + 2] = 0;
            src[off + 3] = 255;
        }
    }
    int ow = 0;
    int oh = 0;
    const auto dst = hb::render::expand_pattern_nearest_rgba(src, 4, 4, 256, ow, oh);
    expect_true(ow == 256 && oh == 256, "4x4 brick expands to 256x256");
    auto px = [&](int x, int y) -> const uint8_t* {
        return dst.data() + (static_cast<size_t>(y) * 256u + static_cast<size_t>(x)) * 4u;
    };
    expect_true(rgba_eq(px(0, 0), 255, 0, 0, 255), "Stripe 0 start light");
    expect_true(rgba_eq(px(63, 255), 255, 0, 0, 255), "Stripe 0 end light vertically");
    expect_true(rgba_eq(px(64, 0), 128, 0, 0, 255), "Stripe 1 start dark");
    expect_true(rgba_eq(px(127, 255), 128, 0, 0, 255), "Stripe 1 end dark vertically");
    expect_true(rgba_eq(px(128, 128), 255, 0, 0, 255), "Stripe 2 light");
    expect_true(rgba_eq(px(192, 128), 128, 0, 0, 255), "Stripe 3 dark");
}

void test_should_nearest_expand_rules() {
    expect_true(hb::render::should_nearest_expand_pattern("PinkChecker.bmp", 2, 2, false),
                "2x2 PinkChecker.bmp expands");
    expect_true(hb::render::should_nearest_expand_pattern("redbrick.png", 4, 4, false),
                "4x4 redbrick.png expands");
    expect_true(hb::render::should_nearest_expand_pattern("BlackChecker.png", 64, 64, false),
                "64x64 BlackChecker.png expands");
    expect_true(hb::render::should_nearest_expand_pattern("VeryBlueChecker.bmp", 64, 64, false),
                "64x64 VeryBlueChecker.bmp expands");
    expect_true(!hb::render::should_nearest_expand_pattern("PinkChecker.bmp", 2, 2, true),
                "HD override skips nearest expansion");
    expect_true(!hb::render::should_nearest_expand_pattern("Arrow1.png", 256, 256, false),
                "256x256 Arrow1.png skips expansion");
    expect_true(!hb::render::should_nearest_expand_pattern("BlueCheckerFlag.png", 64, 64, false),
                "64x64 BlueCheckerFlag.png skips expansion");
    expect_true(!hb::render::should_nearest_expand_pattern("Clouds.png", 256, 256, false),
                "256x256 Clouds.png skips expansion");
}

void test_decal_wrap_classification() {
    hb::core::MeshWorld world;
    world.vertices = {
        {0, 0, 0, 0, 1, 0, 0.0f, 0.0f},
        {1, 0, 0, 0, 1, 0, 1.0f, 0.0f},
        {1, 0, 1, 0, 1, 0, 1.0f, 1.0f},
        {0, 0, 0, 0, 1, 0, -1.0f, 1.0f},
        {1, 0, 0, 0, 1, 0,  0.0f, 1.0f},
        {1, 0, 1, 0, 1, 0,  0.0f, 2.0f},
    };
    hb::core::MeshGeom unit_decal;
    unit_decal.flags.is_decal = true;
    unit_decal.indices = {0, 1, 2};
    expect_true(hb::render::classify_decal_wrap_clamp(world, unit_decal),
                "Unit [0..1] decal uses CLAMP_TO_EDGE");

    hb::core::MeshGeom shifted_decal;
    shifted_decal.flags.is_decal = true;
    shifted_decal.indices = {3, 4, 5};
    expect_true(!hb::render::classify_decal_wrap_clamp(world, shifted_decal),
                "Shifted [-1..0, 1..2] decal uses REPEAT");
}

void test_backdrops_all_15_races() {
    const auto catalog = hb::game::RaceCatalog::built_in_defaults();
    expect_true(catalog.size() == 15, "Built-in catalog has 15 races");

    for (const auto& race : catalog.races()) {
        std::string stem = race.level_file;
        const size_t dot = stem.find_last_of('.');
        if (dot != std::string::npos) {
            stem = stem.substr(0, dot);
        }
        const hb::core::ColorRGB sample_bg{0.5f, 0.6f, 0.8f};
        const auto bd = hb::render::resolve_race_backdrop(stem, sample_bg);
        expect_true(color_is_valid(bd.zenith_color), stem + " zenith_color valid");
        expect_true(color_is_valid(bd.horizon_color), stem + " horizon_color valid");
        expect_true(color_is_valid(bd.nadir_color), stem + " nadir_color valid");
        expect_true(color_is_valid(bd.fog_color), stem + " fog_color valid");
        expect_true(std::isfinite(bd.fog_strength) && bd.fog_strength >= 0.0f && bd.fog_strength <= 1.0f,
                    stem + " fog_strength valid");
    }

    const auto neon = hb::render::resolve_race_backdrop("LevelDark", {0.0f, 0.0f, 0.0f});
    expect_true(neon.style == hb::render::BackdropStyle::SolidVoid, "Neon is SolidVoid");
    expect_near(neon.horizon_color.r + neon.horizon_color.g + neon.horizon_color.b, 0.0f, 1e-5f,
                "Neon horizon pure black");

    const auto master = hb::render::resolve_race_backdrop("Level10", {0.0f, 0.0f, 0.0f});
    expect_true(master.style == hb::render::BackdropStyle::SolidVoid, "Master is SolidVoid");
    expect_near(master.zenith_color.r + master.zenith_color.g + master.zenith_color.b, 0.0f, 1e-5f,
                "Master zenith pure black");

    const auto sky = hb::render::resolve_race_backdrop("Level9", {0.93f, 0.98f, 1.0f});
    expect_true(sky.style == hb::render::BackdropStyle::CloudSky, "Sky is CloudSky");
    expect_str_eq(sky.sky_texture, "Clouds.png", "Sky uses Clouds.png");

    const auto imp = hb::render::resolve_race_backdrop("LevelImpossible", {0.33f, 0.0f, 0.0f});
    expect_true(imp.style == hb::render::BackdropStyle::CrimsonAbyss, "Impossible is CrimsonAbyss");
    expect_true(imp.horizon_color.r > imp.horizon_color.g && imp.horizon_color.r > imp.horizon_color.b,
                "Impossible horizon is deep red");
}

void test_synthetic_race14_vs_race4_isolation() {
    auto make_world = [](const std::string& floor_tex, const std::string& wall_tex,
                         hb::core::ColorRGBA wall_color) {
        hb::core::MeshWorld w;
        w.vertices = {
            {0, 0, 0, 0, 1, 0, 0, 0},
            {1, 0, 0, 0, 1, 0, 1, 0},
            {0, 0, 1, 0, 1, 0, 0, 1},
        };
        hb::core::MeshGeom floor_g;
        floor_g.name = "Floor";
        floor_g.material.has_texture = true;
        floor_g.material.texture_filename = floor_tex;
        floor_g.material.diffuse = {1.0f, 1.0f, 1.0f, 1.0f};
        floor_g.indices = {0, 1, 2};
        w.geoms.push_back(floor_g);

        hb::core::MeshGeom wall_g;
        wall_g.name = "S:WALLS(NOSHADOW)";
        wall_g.material.has_texture = true;
        wall_g.material.texture_filename = wall_tex;
        wall_g.material.diffuse = wall_color;
        wall_g.indices = {0, 1, 2};
        w.geoms.push_back(wall_g);
        return w;
    };

    const auto w4 = make_world("GreenChecker.bmp", "greenbrick.png", {0.45f, 0.78f, 0.50f, 1.0f});
    const auto m4 = hb::render::resolve_race_textures(w4, "Level3");
    expect_str_eq(m4.floor_checker_texture, "GreenChecker.bmp", "Synthetic Race 4 floor");
    expect_str_eq(m4.wall_stripe_texture, "greenbrick.png", "Synthetic Race 4 wall");

    const auto w14 = make_world("GreyOutlineChecker.png", "brownbrick.png", {0.84f, 0.70f, 0.31f, 1.0f});
    const auto m14 = hb::render::resolve_race_textures(w14, "Level10");
    expect_str_eq(m14.floor_checker_texture, "GreyOutlineChecker.png", "Synthetic Race 14 floor");
    expect_str_eq(m14.wall_stripe_texture, "brownbrick.png", "Synthetic Race 14 wall");

    hb::game::DynamicWorld dw;
    dw.build_from_meshworld(w4, "Level3");
    const auto c4 = dw.race_theme_color();
    dw.build_from_meshworld(w14, "Level10");
    const auto c14 = dw.race_theme_color();
    expect_true(c4.y > c4.x, "Race 4 theme color stays greenish");
    expect_true(c14.x > 0.85f && c14.y > 0.70f && c14.z < 0.45f, "Race 14 theme color stays gold (no Race 4 leak)");
}

void test_real_assets_if_available() {
#if defined(HAMSTERBALL_ASSETS_DIR)
    const std::filesystem::path assets_dir(HAMSTERBALL_ASSETS_DIR);
#else
    const std::filesystem::path assets_dir("assets");
#endif
    const std::filesystem::path levels_dir = assets_dir / "Levels";
    const std::filesystem::path tex_dir = assets_dir / "Textures";
    if (!std::filesystem::exists(levels_dir) || !std::filesystem::exists(tex_dir)) {
        std::cout << "[SKIP] Local assets/ not present; skipping real-asset visual checks.\n";
        return;
    }

    // Build case-insensitive file lookup in assets/Textures.
    std::unordered_map<std::string, std::string> tex_index;
    for (const auto& entry : std::filesystem::directory_iterator(tex_dir)) {
        if (!entry.is_regular_file()) {
            continue;
        }
        std::string name = entry.path().filename().string();
        std::string low = name;
        for (char& c : low) {
            if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
        }
        tex_index[low] = name;
    }
    auto tex_exists = [&](const std::string& name) -> bool {
        std::string low = name;
        for (char& c : low) {
            if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
        }
        return tex_index.find(low) != tex_index.end();
    };

    struct ExpectedRaceTex {
        const char* stem;
        const char* checker;
        const char* brick;
    };
    const ExpectedRaceTex expected[15] = {
        {"Level1",          "PinkChecker.bmp",        ""},
        {"LevelCascade",    "OrangeChecker.bmp",      "orangebrick.png"},
        {"Level2",          "BlueChecker.bmp",        "bluebrick.png"},
        {"Level3",          "GreenChecker.bmp",       "greenbrick.png"},
        {"Level4",          "YelllowChecker.png",     ""},
        {"LevelUp",         "PurpleChecker.bmp",      "purplebrick.png"},
        {"LevelDark",       "BlackChecker.png",       ""},
        {"Level5",          "RedChecker.bmp",         "redbrick.png"},
        {"Level6",          "OrangeChecker.bmp",      "orangebrick.png"},
        {"Level8",          "ToobChecker.png",        "toobbrick.png"},
        {"Level7",          "BrightGreenChecker.bmp", "brightgreenbrick.png"},
        {"LevelGlass",      "PinkChecker.bmp",        ""},
        {"Level9",          "SkyChecker.png",         ""},
        {"Level10",         "GreyOutlineChecker.png", "brownbrick.png"},
        {"LevelImpossible", "RedChecker.bmp",         ""},
    };

    for (const auto& exp : expected) {
        const auto level_path = levels_dir / (std::string(exp.stem) + ".MESHWORLD");
        const auto loaded = hb::core::MeshWorldLoader::load_from_file(level_path.string());
        expect_true(loaded.ok, std::string("Loaded ") + level_path.string());
        if (!loaded.ok) {
            continue;
        }
        const auto map = hb::render::resolve_race_textures(loaded.world, exp.stem);
        expect_str_eq(map.floor_checker_texture, exp.checker,
                      std::string(exp.stem) + " floor checker texture");
        expect_str_eq(map.wall_stripe_texture, exp.brick,
                      std::string(exp.stem) + " wall stripe texture");

        for (const auto& tex : map.unique_world_textures) {
            expect_true(tex_exists(tex),
                        std::string(exp.stem) + " texture exists: " + tex);
        }

        const auto bd = hb::render::resolve_race_backdrop(exp.stem, loaded.world.background_color);
        if (!bd.sky_texture.empty()) {
            expect_true(tex_exists(bd.sky_texture),
                        std::string(exp.stem) + " sky texture exists: " + bd.sky_texture);
        }
    }

    // Real Race 14 vs Race 4 DynamicWorld isolation check
    const auto r4 = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level3.MESHWORLD").string());
    const auto r14 = hb::core::MeshWorldLoader::load_from_file((levels_dir / "Level10.MESHWORLD").string());
    if (r4.ok && r14.ok) {
        hb::game::DynamicWorld dw;
        dw.build_from_meshworld(r4.world, "Level3");
        dw.build_from_meshworld(r14.world, "Level10");
        const auto c14 = dw.race_theme_color();
        expect_str_eq(dw.race_checker_texture(), "GreyOutlineChecker.png",
                      "Real Race 14 DynamicWorld checker stays GreyOutlineChecker.png");
        expect_true(c14.x > 0.85f && c14.y > 0.70f && c14.z < 0.45f,
                    "Real Race 14 DynamicWorld theme color stays gold after Race 4");
    }
    std::cout << "[INFO] Verified authentic floor/wall/backdrop textures across all 15 real races.\n";
}

}  // namespace

int main() {
    test_pattern_expansion_checker_2x2();
    test_pattern_expansion_brick_4x4();
    test_should_nearest_expand_rules();
    test_decal_wrap_classification();
    test_backdrops_all_15_races();
    test_synthetic_race14_vs_race4_isolation();
    test_real_assets_if_available();

    if (g_failures > 0) {
        std::cerr << "[FAIL] " << g_failures << " visual Stage 1 test(s) failed.\n";
        return 1;
    }
    std::cout << "[PASS] All Stage 1 visual unit tests passed.\n";
    return 0;
}
