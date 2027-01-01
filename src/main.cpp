#include "audio/AudioEngine.hpp"
#include "camera/FollowCamera.hpp"
#include "camera/FreeCamera.hpp"
#include "core/MeshLoader.hpp"
#include "core/MeshWorldLoader.hpp"
#include "game/DynamicWorld.hpp"
#include "game/LevelSelectMenu.hpp"
#include "game/RaceController.hpp"
#include "game/RaceData.hpp"
#include "input/InputMapper.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"
#include "render/HudRenderer.hpp"
#include "render/SceneRenderer.hpp"

#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

struct AppOptions {
    std::string assets_root;
    std::string levels_dir;
    std::string level_path;
    std::string textures_dir;
    std::string textures_hd_dir;
    std::string meshes_dir;
    std::string fonts_dir;
    std::string sounds_dir;
    std::string music_dir;
    std::string racedata_path;
    std::string jukebox_path;
    std::string race_arg;
    std::string screenshot_path;
    bool mute_audio = false;
    bool audio_debug = false;
    float sfx_volume = 0.85f;
    float music_volume = 0.65f;
    int width = 1280;
    int height = 720;
    bool use_free_camera = false;
    bool override_orbit_angle = false;
    float orbit_angle = hb::camera::FollowCamera::kDefaultRaceOrbitAngleRad;
    bool override_orbit_dist = false;
    float orbit_dist = 420.0f;
    int sim_ticks = 60;
    float sim_input_x = 0.0f;
    float sim_input_y = 0.0f;
    bool show_triggers = false;
    bool wireframe = false;
    bool skip_countdown = false;
    bool start_in_menu = false;
    hb::game::RaceMode race_mode = hb::game::RaceMode::OpenTimeTrial;
#if defined(HAMSTERBALL_PLATFORM_ANDROID)
    bool touch_ui = true;
#else
    bool touch_ui = false;
#endif
};

std::string to_lower_str(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string resolve_file_ci(const std::string& dir, const std::string& filename) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path direct = fs::path(dir) / filename;
    if (fs::exists(direct, ec) && fs::is_regular_file(direct, ec)) {
        return direct.string();
    }
    const std::string target = to_lower_str(filename);
    if (fs::exists(dir, ec) && fs::is_directory(dir, ec)) {
        for (const auto& entry : fs::directory_iterator(dir, ec)) {
            if (entry.is_regular_file(ec) &&
                to_lower_str(entry.path().filename().string()) == target) {
                return entry.path().string();
            }
        }
    }
    return direct.string();
}

std::string resolve_dir_ci(const std::string& base_dir, const std::string& subdir_name) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path direct = fs::path(base_dir) / subdir_name;
    if (fs::exists(direct, ec) && fs::is_directory(direct, ec)) {
        return direct.string();
    }
    const std::string target = to_lower_str(subdir_name);
    if (fs::exists(base_dir, ec) && fs::is_directory(base_dir, ec)) {
        for (const auto& entry : fs::directory_iterator(base_dir, ec)) {
            if (entry.is_directory(ec) &&
                to_lower_str(entry.path().filename().string()) == target) {
                return entry.path().string();
            }
        }
    }
    return direct.string();
}

bool auto_discover_assets(AppOptions& opts, std::string& expected_path_out) {
    namespace fs = std::filesystem;
    std::vector<fs::path> candidate_roots;

#if defined(HAMSTERBALL_PLATFORM_ANDROID)
    char* pref_raw = SDL_GetPrefPath("SulthonFn", "HamsterballPort");
    if (pref_raw != nullptr) {
        const fs::path pref_path(pref_raw);
        SDL_free(pref_raw);
        candidate_roots.push_back(pref_path / "assets");
        candidate_roots.push_back(pref_path);
        expected_path_out = (pref_path / "assets" / "Levels" / "LevelCascade.MESHWORLD").string();
    } else {
        expected_path_out = "assets/Levels/LevelCascade.MESHWORLD";
    }
#else
    expected_path_out = "assets/Levels/LevelCascade.MESHWORLD";

    // (a) Current working directory
    candidate_roots.emplace_back("assets");

    // (b) Executable-relative paths (SDL3 owns SDL_GetBasePath() memory; do not SDL_free)
    const char* base_raw = SDL_GetBasePath();
    if (base_raw != nullptr) {
        const fs::path base_path(base_raw);
        candidate_roots.push_back((base_path / "assets").lexically_normal());
        candidate_roots.push_back((base_path / ".." / ".." / "assets").lexically_normal());
        candidate_roots.push_back((base_path / ".." / "assets").lexically_normal());
        candidate_roots.push_back((base_path / ".." / ".." / ".." / "assets").lexically_normal());
    }

    // (c) CWD parent fallbacks
    candidate_roots.emplace_back("../assets");
    candidate_roots.emplace_back("../../assets");

    // (d) User pref path fallback
    char* pref_raw = SDL_GetPrefPath("SulthonFn", "HamsterballPort");
    if (pref_raw != nullptr) {
        const fs::path pref_path(pref_raw);
        SDL_free(pref_raw);
        candidate_roots.push_back(pref_path / "assets");
        candidate_roots.push_back(pref_path);
    }

    // (e) Legacy RE extracted path fallbacks
    candidate_roots.emplace_back("../hamsterball-re/originals/installed/extracted");
    candidate_roots.emplace_back("../../hamsterball-re/originals/installed/extracted");
    candidate_roots.emplace_back("originals/installed/extracted");
#endif

    std::error_code ec;
    for (const fs::path& root : candidate_roots) {
        if (!fs::exists(root, ec) || !fs::is_directory(root, ec)) {
            continue;
        }
        const std::string levels_dir = resolve_dir_ci(root.string(), "Levels");
        if (!fs::exists(levels_dir, ec) || !fs::is_directory(levels_dir, ec)) {
            continue;
        }
        const std::string level_file = resolve_file_ci(levels_dir, "LevelCascade.MESHWORLD");
        if (!fs::exists(level_file, ec) || !fs::is_regular_file(level_file, ec)) {
            continue;
        }

        opts.assets_root = root.lexically_normal().string();
        opts.levels_dir = levels_dir;
        if (opts.level_path.empty()) {
            opts.level_path = level_file;
        }
        if (opts.textures_dir.empty()) {
            opts.textures_dir = resolve_dir_ci(root.string(), "Textures");
        }
        if (opts.textures_hd_dir.empty()) {
            const std::string hd_candidate = resolve_dir_ci(root.string(), "TexturesHD");
            if (fs::exists(hd_candidate, ec) && fs::is_directory(hd_candidate, ec)) {
                opts.textures_hd_dir = hd_candidate;
            }
        }
        if (opts.meshes_dir.empty()) {
            opts.meshes_dir = resolve_dir_ci(root.string(), "Meshes");
        }
        if (opts.fonts_dir.empty()) {
            opts.fonts_dir = resolve_dir_ci(root.string(), "Fonts");
        }
        if (opts.sounds_dir.empty()) {
            opts.sounds_dir = resolve_dir_ci(root.string(), "Sounds");
        }
        if (opts.music_dir.empty()) {
            opts.music_dir = resolve_dir_ci(root.string(), "Music");
        }
        if (opts.racedata_path.empty()) {
            opts.racedata_path = resolve_file_ci(root.string(), "RaceData.xml");
        }
        if (opts.jukebox_path.empty()) {
            opts.jukebox_path = resolve_file_ci(root.string(), "Jukebox.xml");
        }
        return true;
    }

    return false;
}

void log_error(const std::string& msg) {
    SDL_LogError(SDL_LOG_CATEGORY_APPLICATION, "%s", msg.c_str());
    std::cerr << "[Error] " << msg << "\n";
}

void log_warn(const std::string& msg) {
    SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION, "%s", msg.c_str());
    std::cerr << "[Warn] " << msg << "\n";
}

void print_usage(const char* argv0) {
    std::cout << "Usage: " << argv0 << " [options]\n"
              << "  --level <path.MESHWORLD>   Level file to load (auto-discovered if omitted)\n"
              << "  --race <1..15|tag>         Start a specific race from RaceData.xml\n"
              << "  --menu                     Start in the 15-race Level Select menu\n"
              << "  --mode <open|classic>      Race timer mode (default: open, no elimination)\n"
              << "  --touch-ui                 Enable Virtual Analog Stick & RESET button overlay\n"
              << "  --skip-countdown           Skip 3-2-1 countdown when launching a race\n"
              << "  --textures <dir>           Textures directory (.jpg/.png/.bmp)\n"
              << "  --textures-hd <dir>        Optional TexturesHD override directory\n"
              << "  --meshes <dir>             Meshes directory (Sphere.MESH, Hamster-*.MESH)\n"
              << "  --fonts <dir>              Fonts directory (ShowcardGothic*, ArialNarrow*)\n"
              << "  --sounds <dir>             Sounds directory (63 .ogg SFX files)\n"
              << "  --music <dir>              Music directory (Music.mo3)\n"
              << "  --jukebox <path.xml>       Jukebox.xml track order mapping\n"
              << "  --sfx-volume <0..1>        SFX volume scale (default: 0.85)\n"
              << "  --music-volume <0..1>      Music volume scale (default: 0.65)\n"
              << "  --mute, --mute-audio       Start with audio muted\n"
              << "  --audio-debug              Log triggered SFX cues to console\n"
              << "  --camera <follow|free>     Initial camera mode (default: follow)\n"
              << "  --orbit-angle <rad>        Override FollowCamera orbit angle\n"
              << "  --orbit-dist <units>       Override FollowCamera orbit distance\n"
              << "  --sim-ticks <N>            Run N fixed 100Hz ticks before screenshot (default: 60)\n"
              << "  --sim-input-x <float>      Synthetic input X [-1..1] during --sim-ticks\n"
              << "  --sim-input-y <float>      Synthetic input Y [-1..1] during --sim-ticks\n"
              << "  --width <px>               Viewport width (default: 1280)\n"
              << "  --height <px>              Viewport height (default: 720)\n"
              << "  --show-triggers            Overlay E: trigger volume wireframes\n"
              << "  --wireframe                Overlay triangle wireframes\n"
              << "  --screenshot <out.png>     Render offscreen screenshot and exit\n";
}

bool parse_args(int argc, char** argv, AppOptions& opts) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next_val = [&](std::string& dst) -> bool {
            if (i + 1 >= argc) {
                std::cerr << "Missing value after " << arg << "\n";
                return false;
            }
            dst = argv[++i];
            return true;
        };

        std::string val;
        if (arg == "--level") {
            if (!next_val(opts.level_path)) return false;
        } else if (arg == "--race") {
            if (!next_val(opts.race_arg)) return false;
        } else if (arg == "--textures") {
            if (!next_val(opts.textures_dir)) return false;
        } else if (arg == "--textures-hd") {
            if (!next_val(opts.textures_hd_dir)) return false;
        } else if (arg == "--meshes") {
            if (!next_val(opts.meshes_dir)) return false;
        } else if (arg == "--fonts") {
            if (!next_val(opts.fonts_dir)) return false;
        } else if (arg == "--sounds") {
            if (!next_val(opts.sounds_dir)) return false;
        } else if (arg == "--music") {
            if (!next_val(opts.music_dir)) return false;
        } else if (arg == "--jukebox") {
            if (!next_val(opts.jukebox_path)) return false;
        } else if (arg == "--sfx-volume") {
            if (!next_val(val)) return false;
            opts.sfx_volume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
        } else if (arg == "--music-volume") {
            if (!next_val(val)) return false;
            opts.music_volume = std::clamp(std::strtof(val.c_str(), nullptr), 0.0f, 1.0f);
        } else if (arg == "--mute" || arg == "--mute-audio") {
            opts.mute_audio = true;
        } else if (arg == "--audio-debug") {
            opts.audio_debug = true;
        } else if (arg == "--screenshot") {
            if (!next_val(opts.screenshot_path)) return false;
        } else if (arg == "--camera") {
            if (!next_val(val)) return false;
            opts.use_free_camera = (to_lower_str(val) == "free");
        } else if (arg == "--orbit-angle") {
            if (!next_val(val)) return false;
            opts.orbit_angle = std::strtof(val.c_str(), nullptr);
            opts.override_orbit_angle = true;
        } else if (arg == "--orbit-dist") {
            if (!next_val(val)) return false;
            opts.orbit_dist = std::strtof(val.c_str(), nullptr);
            opts.override_orbit_dist = true;
        } else if (arg == "--sim-ticks") {
            if (!next_val(val)) return false;
            opts.sim_ticks = std::max(0, std::atoi(val.c_str()));
        } else if (arg == "--sim-input-x") {
            if (!next_val(val)) return false;
            opts.sim_input_x = std::strtof(val.c_str(), nullptr);
        } else if (arg == "--sim-input-y") {
            if (!next_val(val)) return false;
            opts.sim_input_y = std::strtof(val.c_str(), nullptr);
        } else if (arg == "--width") {
            if (!next_val(val)) return false;
            opts.width = std::max(64, std::atoi(val.c_str()));
        } else if (arg == "--height") {
            if (!next_val(val)) return false;
            opts.height = std::max(64, std::atoi(val.c_str()));
        } else if (arg == "--show-triggers") {
            opts.show_triggers = true;
        } else if (arg == "--wireframe") {
            opts.wireframe = true;
        } else if (arg == "--skip-countdown") {
            opts.skip_countdown = true;
        } else if (arg == "--menu") {
            opts.start_in_menu = true;
        } else if (arg == "--mode") {
            if (!next_val(val)) return false;
            const std::string m = to_lower_str(val);
            if (m == "classic" || m == "countdown") {
                opts.race_mode = hb::game::RaceMode::ClassicCountdown;
            } else {
                opts.race_mode = hb::game::RaceMode::OpenTimeTrial;
            }
        } else if (arg == "--touch-ui") {
            opts.touch_ui = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            std::exit(0);
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    AppOptions opts;
    if (!parse_args(argc, argv, opts)) {
        print_usage(argv[0]);
        return 1;
    }

#if defined(HAMSTERBALL_PLATFORM_ANDROID)
    SDL_SetHint(SDL_HINT_ORIENTATIONS, "LandscapeLeft LandscapeRight");
    SDL_SetHint(SDL_HINT_TOUCH_MOUSE_EVENTS, "0");
    SDL_SetHint(SDL_HINT_MOUSE_TOUCH_EVENTS, "0");
#endif

    // 1. Initialize SDL3 early so SDL_GetPrefPath() is available for asset auto-discovery
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMEPAD)) {
        log_error(std::string("SDL_Init failed: ") + SDL_GetError());
        return 1;
    }

    const bool explicit_level_given = !opts.level_path.empty();
    const bool explicit_race_given = !opts.race_arg.empty();
    const bool offscreen_mode = !opts.screenshot_path.empty();

    if (opts.level_path.empty() || opts.textures_dir.empty() ||
        opts.fonts_dir.empty() || opts.sounds_dir.empty()) {
        std::string expected_path;
        if (!auto_discover_assets(opts, expected_path) && opts.level_path.empty()) {
            log_error("Could not auto-discover assets. Expected level at '" + expected_path + "'.");
            SDL_Quit();
            return 1;
        }
        SDL_Log("[Assets] root='%s' levels='%s' textures='%s' meshes='%s' fonts='%s' racedata='%s'",
                opts.assets_root.c_str(), opts.levels_dir.c_str(), opts.textures_dir.c_str(),
                opts.meshes_dir.c_str(), opts.fonts_dir.c_str(), opts.racedata_path.c_str());
    }

    // 2. Load RaceData.xml catalog (with graceful fallback to built-in 15-race defaults)
    hb::game::RaceCatalog race_catalog = hb::game::RaceCatalog::built_in_defaults();
    if (!opts.racedata_path.empty() && std::filesystem::exists(opts.racedata_path)) {
        std::string rerr;
        if (!hb::game::RaceCatalog::load_from_file(opts.racedata_path, race_catalog, rerr)) {
            log_warn("Could not parse RaceData.xml (" + rerr + "); using built-in defaults.");
        } else {
            SDL_Log("[RaceData] Loaded %llu races from '%s'",
                    static_cast<unsigned long long>(race_catalog.size()),
                    opts.racedata_path.c_str());
        }
    }

    // 3. Create OpenGL ES 3.0 window & context (try 4x MSAA with graceful fallback)
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);

#if defined(HAMSTERBALL_PLATFORM_ANDROID)
    const SDL_WindowFlags win_flags = SDL_WINDOW_OPENGL | SDL_WINDOW_FULLSCREEN;
    auto create_win = [&]() { return SDL_CreateWindow("Hamsterball Port", 0, 0, win_flags); };
#else
    const SDL_WindowFlags win_flags =
        SDL_WINDOW_OPENGL | (offscreen_mode ? SDL_WINDOW_HIDDEN : SDL_WINDOW_RESIZABLE);
    auto create_win = [&]() {
        return SDL_CreateWindow("Hamsterball Native Port", opts.width, opts.height, win_flags);
    };
#endif

    SDL_Window* window = nullptr;
    SDL_GLContext gl_ctx = nullptr;
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
    SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 4);
    window = create_win();
    if (window != nullptr) {
#if defined(HAMSTERBALL_PLATFORM_ANDROID)
        SDL_SetWindowFullscreen(window, true);
#endif
        gl_ctx = SDL_GL_CreateContext(window);
    }
    if (window == nullptr || gl_ctx == nullptr) {
        if (window != nullptr) {
            SDL_DestroyWindow(window);
            window = nullptr;
        }
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 0);
        SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 0);
        window = create_win();
        if (window == nullptr) {
            log_error(std::string("SDL_CreateWindow failed: ") + SDL_GetError());
            SDL_Quit();
            return 1;
        }
#if defined(HAMSTERBALL_PLATFORM_ANDROID)
        SDL_SetWindowFullscreen(window, true);
#endif
        gl_ctx = SDL_GL_CreateContext(window);
        if (gl_ctx == nullptr) {
            log_error(std::string("SDL_GL_CreateContext (GLES 3.0) failed: ") + SDL_GetError());
            SDL_DestroyWindow(window);
            SDL_Quit();
            return 1;
        }
    }
    {
        int msaa_samples = 0;
        SDL_GL_GetAttribute(SDL_GL_MULTISAMPLESAMPLES, &msaa_samples);
        SDL_Log("[Video] MSAA=%dx", msaa_samples);
    }
    SDL_GL_MakeCurrent(window, gl_ctx);
    SDL_GL_SetSwapInterval(offscreen_mode ? 0 : 1);

    // 4. Initialize SceneRenderer & HudRenderer
    hb::render::SceneRenderer renderer;
    std::string err;
    if (!renderer.init(opts.textures_dir, err, opts.textures_hd_dir)) {
        log_error("SceneRenderer::init failed: " + err);
        SDL_GL_DestroyContext(gl_ctx);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    hb::render::HudRenderer hud_renderer;
    if (!hud_renderer.init(renderer.gl_api(), renderer.textures_mut(), opts.fonts_dir, err)) {
        log_warn("HudRenderer::init warning: " + err);
    }

    // 5. Load dynamic ball/hamster .MESH models & FX overlays
    hb::render::GpuMeshModel gpu_sphere;
    hb::render::GpuMeshModel gpu_sphere_tar;
    hb::render::GpuMeshModel gpu_sphere_break1;
    hb::render::GpuMeshModel gpu_sphere_break2;
    hb::render::GpuMeshModel gpu_rb_glare;
    hb::render::GpuMeshModel gpu_hamster_waiting;
    hb::render::GpuMeshModel gpu_hamster_neutral;
    hb::render::GpuMeshModel gpu_hamster_trot[3];
    hb::render::GpuMeshModel gpu_dizzy_halo;
    hb::render::GpuMeshModel gpu_respawn_star;

    auto load_gpu_mesh = [&](const std::string& name, hb::render::GpuMeshModel& dst) {
        if (opts.meshes_dir.empty()) {
            return;
        }
        const std::string path = resolve_file_ci(opts.meshes_dir, name);
        const auto mres = hb::core::MeshLoader::load_from_file(path);
        if (!mres.ok) {
            log_warn("Could not load mesh '" + path + "': " + mres.error);
            return;
        }
        std::string uerr;
        if (!renderer.upload_mesh_model(mres.model, dst, uerr)) {
            log_warn("Could not upload mesh '" + path + "': " + uerr);
        }
    };

    load_gpu_mesh("Sphere.MESH", gpu_sphere);
    load_gpu_mesh("Sphere+Tar.MESH", gpu_sphere_tar);
    load_gpu_mesh("SphereBreak1.MESH", gpu_sphere_break1);
    load_gpu_mesh("SphereBreak2.MESH", gpu_sphere_break2);
    load_gpu_mesh("RBGlare.MESH", gpu_rb_glare);
    load_gpu_mesh("Hamster-Waiting.MESH", gpu_hamster_waiting);
    load_gpu_mesh("Hamster.MESH", gpu_hamster_neutral);
    load_gpu_mesh("Hamster-Trot1.MESH", gpu_hamster_trot[0]);
    load_gpu_mesh("Hamster-Trot2.MESH", gpu_hamster_trot[1]);
    load_gpu_mesh("Hamster-Trot3.MESH", gpu_hamster_trot[2]);
    load_gpu_mesh("Dizzy.MESH", gpu_dizzy_halo);
    {
        std::string star_err;
        if (!renderer.create_star_mesh_model(gpu_respawn_star, star_err)) {
            log_warn("Could not create respawn star mesh: " + star_err);
        }
    }

    // On-demand GPU cache for dynamic entity .MESH and prefab .MESHWORLD assets
    std::unordered_map<std::string, hb::render::GpuMeshModel> dynamic_model_cache;
    auto get_or_load_dynamic_model = [&](const std::string& rel_path) -> const hb::render::GpuMeshModel* {
        if (rel_path.empty()) {
            return nullptr;
        }
        auto it = dynamic_model_cache.find(rel_path);
        if (it != dynamic_model_cache.end()) {
            return it->second.valid() ? &it->second : nullptr;
        }

        hb::render::GpuMeshModel model;
        std::string asset_path = rel_path;
        std::string sub_tag;
        const size_t hash_pos = rel_path.find('#');
        if (hash_pos != std::string::npos) {
            asset_path = rel_path.substr(0, hash_pos);
            sub_tag = to_lower_str(rel_path.substr(hash_pos + 1));
        }

        const std::filesystem::path rp(asset_path);
        const std::string dir_key = to_lower_str(rp.parent_path().string());
        const std::string file_name = rp.filename().string();
        std::string full_path;
        if (to_lower_str(rel_path) == "procedural/chromeball") {
            std::string uerr;
            const hb::core::MeshModel chrome_model = hb::render::build_race9_chrome_ball_model();
            if (!renderer.upload_mesh_model(chrome_model, model, uerr)) {
                log_warn("Could not upload procedural chrome ball: " + uerr);
            }
            auto [ins_it, ok] = dynamic_model_cache.emplace(rel_path, std::move(model));
            (void)ok;
            return ins_it->second.valid() ? &ins_it->second : nullptr;
        }
        if (dir_key == "meshes" && !opts.meshes_dir.empty()) {
            full_path = resolve_file_ci(opts.meshes_dir, file_name);
        } else if (dir_key == "levels" && !opts.levels_dir.empty()) {
            full_path = resolve_file_ci(opts.levels_dir, file_name);
        } else if (!opts.assets_root.empty()) {
            const std::string sub_dir = resolve_dir_ci(opts.assets_root, rp.parent_path().string());
            full_path = resolve_file_ci(sub_dir, file_name);
        }

        const std::string ext = to_lower_str(rp.extension().string());
        std::string uerr;
        if (!full_path.empty() && ext == ".mesh") {
            const auto mres = hb::core::MeshLoader::load_from_file(full_path);
            if (mres.ok) {
                if (!renderer.upload_mesh_model(mres.model, model, uerr)) {
                    log_warn("Could not upload dynamic .MESH '" + rel_path + "': " + uerr);
                }
            } else {
                log_warn("Dynamic .MESH missing '" + rel_path + "': " + mres.error);
            }
        } else if (!full_path.empty() && ext == ".meshworld") {
            auto wres = hb::core::MeshWorldLoader::load_from_file(full_path);
            if (wres.ok) {
                if (to_lower_str(file_name) == "level8-saw.meshworld") {
                    const hb::core::MeshModel saw_model =
                        hb::render::build_race10_extruded_sawblade_model(&wres.world);
                    if (!renderer.upload_mesh_model(saw_model, model, uerr)) {
                        log_warn("Could not upload extruded 3D sawblade '" + rel_path + "': " + uerr);
                    }
                } else {
                    if (!sub_tag.empty() && to_lower_str(file_name) == "mousetrap.meshworld") {
                        std::vector<hb::core::MeshGeom> filtered;
                        filtered.reserve(wres.world.geoms.size());
                        for (auto& g : wres.world.geoms) {
                            float min_x = 1e9f;
                            float max_x = -1e9f;
                            for (uint32_t idx : g.indices) {
                                if (idx < wres.world.vertices.size()) {
                                    const float vx = wres.world.vertices[idx].x;
                                    min_x = std::min(min_x, vx);
                                    max_x = std::max(max_x, vx);
                                }
                            }
                            const bool is_wire_bar =
                                g.flags.no_collide && ((max_x - min_x) > 30.0f || min_x < -30.0f || max_x > 30.0f);
                            if ((sub_tag == "bar" && is_wire_bar) ||
                                (sub_tag == "base" && !is_wire_bar)) {
                                filtered.push_back(std::move(g));
                            }
                        }
                        wres.world.geoms = std::move(filtered);
                    }
                    if (!renderer.upload_meshworld_as_model(wres.world, model, uerr)) {
                        log_warn("Could not upload prefab .MESHWORLD '" + rel_path + "': " + uerr);
                    }
                }
            } else {
                log_warn("Dynamic prefab .MESHWORLD missing '" + rel_path + "': " + wres.error);
            }
        }

        auto [ins_it, ok] = dynamic_model_cache.emplace(rel_path, std::move(model));
        (void)ok;
        return ins_it->second.valid() ? &ins_it->second : nullptr;
    };

    auto destroy_all_models = [&]() {
        for (auto& kv : dynamic_model_cache) {
            renderer.destroy_mesh_model(kv.second);
        }
        dynamic_model_cache.clear();
        renderer.destroy_mesh_model(gpu_sphere);
        renderer.destroy_mesh_model(gpu_sphere_tar);
        renderer.destroy_mesh_model(gpu_sphere_break1);
        renderer.destroy_mesh_model(gpu_sphere_break2);
        renderer.destroy_mesh_model(gpu_rb_glare);
        renderer.destroy_mesh_model(gpu_hamster_waiting);
        renderer.destroy_mesh_model(gpu_hamster_neutral);
        for (auto& t : gpu_hamster_trot) {
            renderer.destroy_mesh_model(t);
        }
        renderer.destroy_mesh_model(gpu_dizzy_halo);
        renderer.destroy_mesh_model(gpu_respawn_star);
    };

    // 6. Core gameplay state + level loading helper
    hb::physics::CollisionWorld collision_world;
    hb::game::DynamicWorld dynamic_world;
    hb::physics::BallState ball;
    hb::camera::FollowCamera follow_cam;
    hb::camera::FreeCamera free_cam;
    hb::game::RaceController race_controller;
    race_controller.set_mode(opts.race_mode);
    hb::game::LevelSelectMenu level_menu;
    level_menu.set_races(race_catalog.races());

    hb::render::RenderSettings render_settings;
    render_settings.mode = opts.wireframe ? hb::render::RenderMode::TexturedWireframe
                                          : hb::render::RenderMode::TexturedLit;
    render_settings.show_triggers = opts.show_triggers;

    auto resolve_level_path = [&](const hb::game::RaceDefinition& r) -> std::string {
        if (!opts.levels_dir.empty()) {
            return resolve_file_ci(opts.levels_dir, r.level_file);
        }
        const auto parent = std::filesystem::path(opts.level_path).parent_path();
        return resolve_file_ci(parent.string(), r.level_file);
    };

    auto load_level_and_start = [&](const hb::game::RaceDefinition& race,
                                    const std::string& explicit_path,
                                    bool enter_menu,
                                    bool skip_cd) -> bool {
        const std::string target_path = explicit_path.empty() ? resolve_level_path(race) : explicit_path;
        const auto world_res = hb::core::MeshWorldLoader::load_from_file(target_path);
        if (!world_res.ok) {
            log_error("Failed to load level '" + target_path + "': " + world_res.error);
            return false;
        }
        const std::string level_stem = std::filesystem::path(target_path).stem().string();
        std::string uerr;
        if (!renderer.upload_world(world_res.world, uerr, level_stem)) {
            log_error("SceneRenderer::upload_world failed: " + uerr);
            return false;
        }

        collision_world.build_from_meshworld(world_res.world);
        dynamic_world.build_from_meshworld(world_res.world, level_stem);
        const std::string coll_levels_dir = opts.levels_dir.empty()
            ? std::filesystem::path(target_path).parent_path().string()
            : opts.levels_dir;
        dynamic_world.load_prefab_colliders(coll_levels_dir);
        for (const auto& asset_rel : dynamic_world.unique_asset_paths()) {
            (void)get_or_load_dynamic_model(asset_rel);
        }
        SDL_Log("[DynamicWorld] level='%s' entities=%llu unique_assets=%llu colliders=%llu",
                level_stem.c_str(),
                static_cast<unsigned long long>(dynamic_world.size()),
                static_cast<unsigned long long>(dynamic_world.unique_asset_paths().size()),
                static_cast<unsigned long long>(dynamic_world.loaded_collider_count()));

        const auto spawn_opt = collision_world.find_spawn_position(hb::physics::BallState::kNormalRadius);
        const hb::math::Vec3 spawn_pos = spawn_opt.value_or(hb::math::Vec3{0.0f, 50.0f, 0.0f});

        race_controller.start_race(race, spawn_pos, ball, skip_cd);
        if (enter_menu) {
            race_controller.open_level_select();
        }
        level_menu.set_selected_index(race.index);

        follow_cam.configure_for_world(world_res.world, target_path);
        if (opts.override_orbit_angle || opts.override_orbit_dist) {
            const float ang = opts.override_orbit_angle ? opts.orbit_angle : follow_cam.orbit_angle();
            const float dist = opts.override_orbit_dist ? opts.orbit_dist : follow_cam.orbit_distance();
            follow_cam.set_orbit(ang, dist);
        }
        follow_cam.snap_to(ball.display_pos);
        ball.cam_snap_flag = false;
        free_cam.look_at(follow_cam.eye(), follow_cam.target());
        return true;
    };

    // Determine initial race & phase
    const hb::game::RaceDefinition* initial_race = race_catalog.at(0);
    std::string initial_path;
    bool open_menu_on_start = false;
    bool skip_cd_on_start = opts.skip_countdown;

    if (explicit_race_given) {
        if (const auto* found = race_catalog.find_by_index_or_tag(opts.race_arg)) {
            initial_race = found;
        } else {
            log_warn("Unknown --race '" + opts.race_arg + "'; defaulting to race #1.");
        }
    } else if (explicit_level_given) {
        initial_path = opts.level_path;
        if (const auto* found = race_catalog.find_by_level_file(opts.level_path)) {
            initial_race = found;
        }
    } else if (!offscreen_mode) {
        // Default interactive launch: show playable 15-race Level Select menu over Race #1 preview.
        open_menu_on_start = true;
    }

    if (opts.start_in_menu) {
        open_menu_on_start = true;
    }
    if (offscreen_mode) {
        skip_cd_on_start = true;
    }

    if (initial_race == nullptr ||
        !load_level_and_start(*initial_race, initial_path, open_menu_on_start, skip_cd_on_start)) {
        // Fallback if Race #1 file missing on a minimal setup: try LevelCascade directly.
        const auto* cascade = race_catalog.find_by_tag("CASCADERACE");
        if (cascade == nullptr ||
            !load_level_and_start(*cascade, opts.level_path, open_menu_on_start, skip_cd_on_start)) {
            hud_renderer.shutdown();
            renderer.shutdown();
            SDL_GL_DestroyContext(gl_ctx);
            SDL_DestroyWindow(window);
            SDL_Quit();
            return 1;
        }
    }

    std::vector<hb::game::DynamicRenderItem> scratch_dynamic_items;
    auto build_ball_instances = [&](float interp_alpha, const hb::math::Vec3& camera_pos) {
        std::vector<hb::render::MeshInstance> instances;

        // Dynamic world entities (AI 8-balls, fans, traps, bonuses, gears, etc.)
        scratch_dynamic_items.clear();
        dynamic_world.collect_render_items(interp_alpha, scratch_dynamic_items);
        instances.reserve(scratch_dynamic_items.size() + 6);
        for (const auto& item : scratch_dynamic_items) {
            if (const auto* gpu = get_or_load_dynamic_model(item.asset_path)) {
                const GLuint override_tex =
                    item.override_texture.empty()
                        ? 0U
                        : renderer.get_or_load_texture(item.override_texture);
                instances.push_back(hb::render::MeshInstance{
                    gpu,
                    item.model_matrix,
                    item.alpha,
                    item.translucent,
                    false,
                    item.theme_color,
                    item.use_theme_recolor,
                    override_tex,
                    item.wave_params,
                    item.spec_intensity,
                    item.spec_power,
                });
            }
        }

        // Player hamster animation mesh
        const hb::render::GpuMeshModel* hamster_gpu = &gpu_hamster_waiting;
        switch (ball.hamster_frame) {
            case hb::physics::HamsterAnimFrame::Trot1:
                if (gpu_hamster_trot[0].valid()) hamster_gpu = &gpu_hamster_trot[0];
                break;
            case hb::physics::HamsterAnimFrame::Trot2:
                if (gpu_hamster_trot[1].valid()) hamster_gpu = &gpu_hamster_trot[1];
                break;
            case hb::physics::HamsterAnimFrame::Trot3:
                if (gpu_hamster_trot[2].valid()) hamster_gpu = &gpu_hamster_trot[2];
                break;
            case hb::physics::HamsterAnimFrame::StrideNeutral:
            case hb::physics::HamsterAnimFrame::Victory:
                if (gpu_hamster_neutral.valid()) {
                    hamster_gpu = &gpu_hamster_neutral;
                } else if (gpu_hamster_trot[1].valid()) {
                    hamster_gpu = &gpu_hamster_trot[1];
                }
                break;
            case hb::physics::HamsterAnimFrame::Dizzy:
            case hb::physics::HamsterAnimFrame::Waiting:
            default:
                break;
        }

        const float ball_alpha = ball.interpolated_alpha(interp_alpha);
        if (!ball.needs_respawn && hamster_gpu->valid()) {
            instances.push_back(hb::render::MeshInstance{
                hamster_gpu,
                ball.hamster_model_matrix(interp_alpha),
                ball_alpha,
                false,
                true,
            });
        }
        if (!ball.needs_respawn && ball.impact_count > 0 && gpu_dizzy_halo.valid()) {
            instances.push_back(hb::render::MeshInstance{
                &gpu_dizzy_halo,
                ball.dizzy_halo_model_matrix(interp_alpha),
                0.92f * std::max(ball_alpha, 0.35f),
                true,
                false,
            });
        }
        if (ball.orbit_stars_active() && gpu_respawn_star.valid()) {
            const auto stars = ball.compute_orbiting_stars(interp_alpha);
            const hb::math::Vec3 up_world = ball.interpolated_up_dir(interp_alpha);
            for (const auto& star : stars) {
                if (star.scale <= 1e-4f || star.alpha <= 1e-3f) {
                    continue;
                }
                const hb::math::Vec3 b_fwd = (star.world_pos - camera_pos).normalized({0.0f, 0.0f, 1.0f});
                const hb::math::Vec3 up_ref = (std::abs(b_fwd.dot(up_world)) > 0.97f)
                    ? hb::math::Vec3{0.0f, 0.0f, 1.0f}
                    : up_world;
                const hb::math::Vec3 b_right = up_ref.cross(b_fwd).normalized({1.0f, 0.0f, 0.0f});
                const hb::math::Vec3 b_up = b_fwd.cross(b_right).normalized({0.0f, 1.0f, 0.0f});
                const float cs = std::cos(star.self_spin_rad);
                const float sn = std::sin(star.self_spin_rad);
                const hb::math::Vec3 x_axis = (b_right * cs + b_up * sn) * star.scale;
                const hb::math::Vec3 y_axis = (b_up * cs - b_right * sn) * star.scale;
                const hb::math::Vec3 z_axis = b_fwd * star.scale;

                hb::math::Mat4 star_mat = hb::math::Mat4::identity();
                star_mat.at(0, 0) = x_axis.x;
                star_mat.at(0, 1) = x_axis.y;
                star_mat.at(0, 2) = x_axis.z;
                star_mat.at(1, 0) = y_axis.x;
                star_mat.at(1, 1) = y_axis.y;
                star_mat.at(1, 2) = y_axis.z;
                star_mat.at(2, 0) = z_axis.x;
                star_mat.at(2, 1) = z_axis.y;
                star_mat.at(2, 2) = z_axis.z;
                star_mat.at(3, 0) = star.world_pos.x;
                star_mat.at(3, 1) = star.world_pos.y;
                star_mat.at(3, 2) = star.world_pos.z;

                instances.push_back(hb::render::MeshInstance{
                    &gpu_respawn_star,
                    star_mat,
                    star.alpha,
                    false,
                    true,
                });
            }
        }
        if (ball.shatter_fx_ticks > 0) {
            const float sh_alpha = 0.72f * ball.shatter_fx_alpha(interp_alpha);
            if (gpu_sphere_break1.valid()) {
                instances.push_back(hb::render::MeshInstance{
                    &gpu_sphere_break1,
                    ball.shatter_half_model_matrix(0, interp_alpha),
                    sh_alpha,
                    true,
                    false,
                });
            }
            if (gpu_sphere_break2.valid()) {
                instances.push_back(hb::render::MeshInstance{
                    &gpu_sphere_break2,
                    ball.shatter_half_model_matrix(1, interp_alpha),
                    sh_alpha,
                    true,
                    false,
                });
            }
        }
        if (!ball.needs_respawn && gpu_sphere.valid()) {
            instances.push_back(hb::render::MeshInstance{
                &gpu_sphere,
                ball.sphere_model_matrix(interp_alpha),
                0.48f * ball_alpha,
                true,
                false,
            });
        }
        if (!ball.needs_respawn && ball.in_tarpit && gpu_sphere_tar.valid()) {
            instances.push_back(hb::render::MeshInstance{
                &gpu_sphere_tar,
                ball.sphere_model_matrix(interp_alpha),
                0.85f * ball_alpha,
                true,
                false,
            });
        }
        if (!ball.needs_respawn && gpu_rb_glare.valid()) {
            instances.push_back(hb::render::MeshInstance{
                &gpu_rb_glare,
                ball.glare_model_matrix(interp_alpha),
                0.22f * ball_alpha,
                true,
                false,
            });
        }
        return instances;
    };

    std::vector<hb::physics::DynamicColliderInstance> scratch_shadow_colliders;
    std::vector<hb::game::AiBallShadowSample> scratch_ai_poses;
    std::vector<hb::render::BlobShadow> scratch_ai_shadows;
    auto compute_ball_blob_shadow = [&](float interp_alpha) -> hb::render::BlobShadow {
        hb::render::BlobShadow sh;
        scratch_shadow_colliders.clear();
        dynamic_world.collect_colliders(scratch_shadow_colliders);
        const auto params = hb::render::compute_ball_shadow(
            ball.interpolated_position(interp_alpha),
            -ball.interpolated_up_dir(interp_alpha),
            ball.interpolated_radius(interp_alpha),
            ball.interpolated_alpha(interp_alpha),
            ball.needs_respawn,
            collision_world,
            scratch_shadow_colliders);
        sh.valid = params.valid;
        sh.position = params.position;
        sh.normal = params.normal;
        sh.radius = params.radius;
        sh.opacity = params.opacity;
        sh.softness = params.softness;
        return sh;
    };
    auto compute_ai_ball_blob_shadows = [&](float interp_alpha) {
        scratch_ai_poses.clear();
        scratch_ai_shadows.clear();
        dynamic_world.collect_ai_ball_poses(interp_alpha, scratch_ai_poses);
        scratch_ai_shadows.reserve(scratch_ai_poses.size());
        for (const auto& pose : scratch_ai_poses) {
            const auto params = hb::render::compute_ball_shadow(
                pose.position,
                {0.0f, -1.0f, 0.0f},
                pose.radius,
                pose.alpha,
                false,
                collision_world,
                scratch_shadow_colliders);
            if (params.valid) {
                scratch_ai_shadows.push_back(hb::render::BlobShadow{
                    true,
                    params.position,
                    params.normal,
                    params.radius,
                    params.opacity,
                    params.softness,
                });
            }
        }
    };

    // 7. Offscreen verification screenshot path
    if (offscreen_mode) {
        hb::input::InputMapper mapper;
        for (int t = 0; t < opts.sim_ticks; ++t) {
            hb::input::WorldForceInput wf;
            if (std::abs(opts.sim_input_x) > 1e-4f || std::abs(opts.sim_input_y) > 1e-4f) {
                hb::input::InputState2D s;
                const float len = std::hypot(opts.sim_input_x, opts.sim_input_y);
                s.move_x = opts.sim_input_x / len;
                s.move_y = opts.sim_input_y / len;
                s.analog_strength = std::clamp(len, 0.0f, 1.0f);
                s.force_scale = mapper.config().keyboard_force_scale;
                s.source = hb::input::InputSourceKind::Keyboard;
                wf = hb::input::InputMapper::project_to_world_force(
                    s, follow_cam.right_vector(), follow_cam.forward_vector(), ball.up_dir());
            }
            race_controller.step_fixed(ball, collision_world, wf.direction, wf.magnitude, nullptr, &dynamic_world);
            if (ball.needs_respawn) {
                follow_cam.hold_at(ball.shatter_origin, hb::physics::BallState::kFixedDt);
            } else {
                if (ball.cam_snap_flag) {
                    follow_cam.snap_to(ball.display_pos);
                    ball.cam_snap_flag = false;
                }
                follow_cam.update(ball.display_pos, hb::physics::BallState::kFixedDt, ball.velocity, ball.up_dir());
            }
        }

        const float aspect = static_cast<float>(opts.width) / static_cast<float>(opts.height);
        hb::render::CameraView cam_view;
        if (opts.use_free_camera) {
            cam_view.view_proj = free_cam.view_proj_matrix(aspect);
            cam_view.camera_pos = free_cam.position();
            const auto fwd = free_cam.forward_vector();
            cam_view.sky_yaw_rad = std::atan2(fwd.x, fwd.z);
        } else {
            cam_view.view_proj = follow_cam.view_proj_matrix(aspect);
            cam_view.camera_pos = follow_cam.eye();
            cam_view.sky_yaw_rad = follow_cam.orbit_angle();
        }
        cam_view.focus_pos = ball.interpolated_position(1.0f);
        cam_view.focus_up = ball.interpolated_up_dir(1.0f);

        const hb::render::BlobShadow blob_shadow = compute_ball_blob_shadow(1.0f);
        compute_ai_ball_blob_shadows(1.0f);
        render_settings.hidden_visual_group_mask = dynamic_world.hidden_visual_group_mask();
        renderer.render(cam_view, opts.width, opts.height, build_ball_instances(1.0f, cam_view.camera_pos), render_settings, &blob_shadow, scratch_ai_shadows);
        if (race_controller.phase() == hb::game::RacePhase::LevelSelect) {
            hud_renderer.render_level_select(level_menu, race_controller, opts.width, opts.height);
        } else {
            hb::input::VirtualAnalogVisualState touch_vis;
            const hb::input::VirtualAnalogVisualState* touch_ptr = nullptr;
            if (opts.touch_ui &&
                (race_controller.phase() == hb::game::RacePhase::Countdown ||
                 race_controller.phase() == hb::game::RacePhase::Racing)) {
                const auto layout = hb::input::InputMapper::compute_touch_ui_layout(
                    opts.width, opts.height, mapper.config().virtual_analog_radius_norm_h);
                touch_vis.visible = true;
                touch_vis.origin_x_px = layout.base_cx_px;
                touch_vis.origin_y_px = layout.base_cy_px;
                touch_vis.knob_x_px = layout.base_cx_px;
                touch_vis.knob_y_px = layout.base_cy_px;
                touch_vis.ring_radius_px = layout.ring_radius_px;
                touch_vis.knob_radius_px = layout.knob_radius_px;
                touch_vis.reset_x_px = layout.reset_x_px;
                touch_vis.reset_y_px = layout.reset_y_px;
                touch_vis.reset_w_px = layout.reset_w_px;
                touch_vis.reset_h_px = layout.reset_h_px;
                const float sim_len = std::hypot(opts.sim_input_x, opts.sim_input_y);
                if (sim_len > 1e-4f) {
                    const float clamped = std::min(sim_len, 1.0f);
                    const float nx = opts.sim_input_x / sim_len;
                    const float ny = opts.sim_input_y / sim_len;
                    touch_vis.active = true;
                    touch_vis.axis_x = nx * clamped;
                    touch_vis.axis_y = ny * clamped;
                    touch_vis.knob_x_px = layout.base_cx_px + touch_vis.axis_x * layout.ring_radius_px;
                    touch_vis.knob_y_px = layout.base_cy_px + touch_vis.axis_y * layout.ring_radius_px;
                }
                touch_ptr = &touch_vis;
            }
            hud_renderer.render_race_hud(race_controller.hud_snapshot(ball), opts.width, opts.height, touch_ptr);
        }

        const std::string ext = to_lower_str(std::filesystem::path(opts.screenshot_path).extension().string());
        const bool ok = (ext == ".bmp")
                            ? renderer.save_framebuffer_bmp(opts.width, opts.height, opts.screenshot_path, err)
                            : renderer.save_framebuffer_png(opts.width, opts.height, opts.screenshot_path, err);
        if (!ok) {
            log_error("Screenshot failed: " + err);
        } else {
            std::cout << "[Screenshot] Saved '" << opts.screenshot_path << "' ("
                      << opts.width << "x" << opts.height << ")\n"
                      << "  Race       : " << race_controller.current_race().display_name << "\n"
                      << "  Ball pos   : (" << ball.position.x << ", " << ball.position.y << ", " << ball.position.z << ")\n"
                      << "  Fonts      : " << (hud_renderer.has_fonts() ? "loaded" : "fallback/missing") << "\n"
                      << "  Textures   : loaded=" << renderer.textures().loaded_count()
                      << " missing=" << renderer.textures().missing_count()
                      << " hd=" << renderer.textures().hd_override_count()
                      << " aniso=" << renderer.textures().max_anisotropy() << "x\n";
        }

        hud_renderer.shutdown();
        destroy_all_models();
        renderer.shutdown();
        SDL_GL_DestroyContext(gl_ctx);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return ok ? 0 : 1;
    }

    // 8. Interactive gameplay / menu loop
    if (!offscreen_mode) {
        if (!SDL_InitSubSystem(SDL_INIT_AUDIO)) {
            log_warn(std::string("SDL_INIT_AUDIO failed (running silent): ") + SDL_GetError());
        }
    }
    hb::audio::AudioEngine audio_engine;
    {
        hb::audio::AudioConfig acfg;
        acfg.sounds_dir = opts.sounds_dir;
        acfg.music_dir = opts.music_dir;
        acfg.jukebox_path = opts.jukebox_path;
        acfg.open_device = !offscreen_mode;
        acfg.start_muted = opts.mute_audio;
        acfg.debug_log = opts.audio_debug;
        acfg.sfx_volume = opts.sfx_volume;
        acfg.music_volume = opts.music_volume;
        std::string awarn;
        audio_engine.init(acfg, awarn);
        if (!awarn.empty()) {
            log_warn(awarn);
        }
        audio_engine.preload_core_sfx();
        SDL_Log("[Audio] device_open=%d openmpt=%d music_loaded=%d sfx_cached=%llu",
                audio_engine.is_device_open() ? 1 : 0,
                audio_engine.has_openmpt() ? 1 : 0,
                audio_engine.is_music_loaded() ? 1 : 0,
                static_cast<unsigned long long>(audio_engine.loaded_sfx_count()));
    }

    hb::input::InputMapper input_mapper;
    input_mapper.set_virtual_analog_enabled(opts.touch_ui);
    SDL_Gamepad* active_gamepad = nullptr;
    int gp_count = 0;
    if (SDL_JoystickID* ids = SDL_GetGamepads(&gp_count)) {
        if (gp_count > 0) {
            active_gamepad = SDL_OpenGamepad(ids[0]);
        }
        SDL_free(ids);
    }

    bool running = true;
    bool app_paused = false;
    bool use_free_cam = opts.use_free_camera;
    bool right_drag = false;
    float physics_accum = 0.0f;
    uint64_t last_ticks = SDL_GetPerformanceCounter();
    const double perf_freq = static_cast<double>(SDL_GetPerformanceFrequency());

    bool menu_touch_active = false;
    int64_t menu_touch_finger = -1;
    float menu_touch_start_vy = 0.0f;
    float menu_touch_last_vy = 0.0f;
    bool menu_touch_dragged = false;
    bool mouse_touch_dragging = false;
    constexpr int64_t kMouseTouchFingerId = -9001;
    hb::game::RacePhase prev_phase = race_controller.phase();
    bool prev_ball_stunned = ball.is_stunned;
    bool prev_ball_shattered = ball.needs_respawn;

    auto handle_menu_action = [&](hb::game::MenuAction act) {
        if (act != hb::game::MenuAction::None) {
            audio_engine.play_ui_click();
        }
        switch (act) {
            case hb::game::MenuAction::SelectionChanged:
                audio_engine.play_ui_move();
                break;
            case hb::game::MenuAction::StartSelectedRace:
                if (const auto* sel = level_menu.selected_race()) {
                    load_level_and_start(*sel, "", false, opts.skip_countdown);
                    use_free_cam = false;
                    physics_accum = 0.0f;
                    input_mapper.reset_all();
                    mouse_touch_dragging = false;
                }
                break;
            case hb::game::MenuAction::RetryRace:
                dynamic_world.reset();
                race_controller.retry_race(ball);
                follow_cam.snap_to(ball.display_pos);
                ball.cam_snap_flag = false;
                physics_accum = 0.0f;
                input_mapper.reset_all();
                mouse_touch_dragging = false;
                break;
            case hb::game::MenuAction::NextRace: {
                const size_t next_idx =
                    (static_cast<size_t>(race_controller.current_race().index) + 1) % race_catalog.size();
                if (const auto* nxt = race_catalog.at(next_idx)) {
                    load_level_and_start(*nxt, "", false, opts.skip_countdown);
                    use_free_cam = false;
                    physics_accum = 0.0f;
                    input_mapper.reset_all();
                    mouse_touch_dragging = false;
                }
                break;
            }
            case hb::game::MenuAction::OpenLevelSelect:
                race_controller.open_level_select();
                input_mapper.reset_all();
                mouse_touch_dragging = false;
                break;
            case hb::game::MenuAction::None:
                break;
        }
    };

    while (running) {
        const uint64_t now = SDL_GetPerformanceCounter();
        const float frame_dt = std::clamp(
            static_cast<float>(static_cast<double>(now - last_ticks) / perf_freq), 0.0f, 0.1f);
        last_ticks = now;

        int win_w = opts.width;
        int win_h = opts.height;
        SDL_GetWindowSizeInPixels(window, &win_w, &win_h);
        int logic_w = opts.width;
        int logic_h = opts.height;
        SDL_GetWindowSize(window, &logic_w, &logic_h);
        input_mapper.set_viewport_size(win_w, win_h);

        auto to_pixel_mouse = [&](float mx, float my, float& sx, float& sy) {
            sx = mx * (static_cast<float>(win_w) / static_cast<float>(std::max(logic_w, 1)));
            sy = my * (static_cast<float>(win_h) / static_cast<float>(std::max(logic_h, 1)));
        };

        auto to_virtual_mouse = [&](float mx, float my, float& vx, float& vy) {
            float sx = 0.0f;
            float sy = 0.0f;
            to_pixel_mouse(mx, my, sx, sy);
            hb::render::HudRenderer::screen_to_virtual(sx, sy, win_w, win_h, vx, vy);
        };

        input_mapper.begin_tick();

        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_EVENT_QUIT || ev.type == SDL_EVENT_TERMINATING) {
                running = false;
                break;
            }
            if (ev.type == SDL_EVENT_WILL_ENTER_BACKGROUND ||
                ev.type == SDL_EVENT_DID_ENTER_BACKGROUND) {
                app_paused = true;
                input_mapper.reset_all();
                mouse_touch_dragging = false;
                audio_engine.set_paused(true);
                continue;
            }
            if (ev.type == SDL_EVENT_WILL_ENTER_FOREGROUND ||
                ev.type == SDL_EVENT_DID_ENTER_FOREGROUND) {
                app_paused = false;
                audio_engine.set_paused(false);
                last_ticks = SDL_GetPerformanceCounter();
                physics_accum = 0.0f;
                continue;
            }
            if (ev.type == SDL_EVENT_GAMEPAD_ADDED) {
                if (active_gamepad == nullptr) {
                    active_gamepad = SDL_OpenGamepad(ev.gdevice.which);
                }
                continue;
            }
            if (ev.type == SDL_EVENT_GAMEPAD_REMOVED) {
                if (active_gamepad != nullptr &&
                    SDL_GetGamepadID(active_gamepad) == ev.gdevice.which) {
                    SDL_CloseGamepad(active_gamepad);
                    active_gamepad = nullptr;
                }
                continue;
            }

            const hb::game::RacePhase cur_phase = race_controller.phase();
            const bool in_menu = (cur_phase == hb::game::RacePhase::LevelSelect);
            const bool in_result = (cur_phase == hb::game::RacePhase::GoalReached ||
                                    cur_phase == hb::game::RacePhase::TimeUp);

            // --- Keyboard navigation for LevelSelect / Result / Pause ---
            if (ev.type == SDL_EVENT_KEY_DOWN && !ev.key.repeat) {
                if (in_menu) {
                    if (ev.key.scancode == SDL_SCANCODE_UP || ev.key.scancode == SDL_SCANCODE_W) {
                        level_menu.move_selection(-1);
                        audio_engine.play_ui_move();
                        continue;
                    }
                    if (ev.key.scancode == SDL_SCANCODE_DOWN || ev.key.scancode == SDL_SCANCODE_S) {
                        level_menu.move_selection(1);
                        audio_engine.play_ui_move();
                        continue;
                    }
                    if (ev.key.scancode == SDL_SCANCODE_RETURN || ev.key.scancode == SDL_SCANCODE_SPACE) {
                        handle_menu_action(hb::game::MenuAction::StartSelectedRace);
                        continue;
                    }
                    if (ev.key.scancode == SDL_SCANCODE_ESCAPE || ev.key.scancode == SDL_SCANCODE_AC_BACK) {
                        running = false;
                        break;
                    }
                    continue;
                }
                if (in_result) {
                    if (ev.key.scancode == SDL_SCANCODE_RETURN || ev.key.scancode == SDL_SCANCODE_SPACE) {
                        handle_menu_action(cur_phase == hb::game::RacePhase::GoalReached
                                               ? hb::game::MenuAction::NextRace
                                               : hb::game::MenuAction::RetryRace);
                        continue;
                    }
                    if (ev.key.scancode == SDL_SCANCODE_R) {
                        handle_menu_action(hb::game::MenuAction::RetryRace);
                        continue;
                    }
                    if (ev.key.scancode == SDL_SCANCODE_ESCAPE || ev.key.scancode == SDL_SCANCODE_AC_BACK) {
                        handle_menu_action(hb::game::MenuAction::OpenLevelSelect);
                        continue;
                    }
                    continue;
                }

                if (ev.key.scancode == SDL_SCANCODE_ESCAPE || ev.key.scancode == SDL_SCANCODE_AC_BACK) {
                    handle_menu_action(hb::game::MenuAction::OpenLevelSelect);
                    continue;
                }
                if (ev.key.scancode == SDL_SCANCODE_F1 || ev.key.scancode == SDL_SCANCODE_C) {
                    input_mapper.trigger_camera_toggle();
                    continue;
                }
                if (ev.key.scancode == SDL_SCANCODE_T) {
                    render_settings.show_triggers = !render_settings.show_triggers;
                    continue;
                }
                if (ev.key.scancode == SDL_SCANCODE_M) {
                    audio_engine.set_muted(!audio_engine.is_muted());
                    continue;
                }
            }

            // --- Gamepad buttons for menus ---
            if (ev.type == SDL_EVENT_GAMEPAD_BUTTON_DOWN) {
                if (in_menu) {
                    if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_DPAD_UP) {
                        level_menu.move_selection(-1);
                        audio_engine.play_ui_move();
                        continue;
                    }
                    if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_DPAD_DOWN) {
                        level_menu.move_selection(1);
                        audio_engine.play_ui_move();
                        continue;
                    }
                    if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_SOUTH) {
                        handle_menu_action(hb::game::MenuAction::StartSelectedRace);
                        continue;
                    }
                } else if (in_result) {
                    if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_SOUTH) {
                        handle_menu_action(cur_phase == hb::game::RacePhase::GoalReached
                                               ? hb::game::MenuAction::NextRace
                                               : hb::game::MenuAction::RetryRace);
                        continue;
                    }
                    if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_EAST) {
                        handle_menu_action(hb::game::MenuAction::OpenLevelSelect);
                        continue;
                    }
                } else if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_START) {
                    handle_menu_action(hb::game::MenuAction::OpenLevelSelect);
                    continue;
                }
            }

            // --- Mouse wheel & click for menus / HUD ---
            if (ev.type == SDL_EVENT_MOUSE_WHEEL && in_menu) {
                if (ev.wheel.y > 0.0f) {
                    level_menu.scroll_by(-1);
                    audio_engine.play_ui_move();
                } else if (ev.wheel.y < 0.0f) {
                    level_menu.scroll_by(1);
                    audio_engine.play_ui_move();
                }
                continue;
            }

            if (ev.type == SDL_EVENT_MOUSE_BUTTON_DOWN || ev.type == SDL_EVENT_MOUSE_BUTTON_UP) {
                if (ev.button.which == SDL_TOUCH_MOUSEID) {
                    continue;
                }
                if (ev.type == SDL_EVENT_MOUSE_BUTTON_DOWN && ev.button.button == SDL_BUTTON_LEFT) {
                    float vx = 0.0f;
                    float vy = 0.0f;
                    to_virtual_mouse(ev.button.x, ev.button.y, vx, vy);
                    if (in_menu) {
                        handle_menu_action(level_menu.handle_pointer_tap(vx, vy));
                        continue;
                    }
                    if (in_result) {
                        handle_menu_action(level_menu.hit_test_result_overlay(
                            vx, vy, cur_phase == hb::game::RacePhase::GoalReached));
                        continue;
                    }
                    if (level_menu.hit_test_in_race_menu_button(vx, vy)) {
                        handle_menu_action(hb::game::MenuAction::OpenLevelSelect);
                        continue;
                    }
                    if (opts.touch_ui && !use_free_cam) {
                        float sx = 0.0f;
                        float sy = 0.0f;
                        to_pixel_mouse(ev.button.x, ev.button.y, sx, sy);
                        const auto layout = hb::input::InputMapper::compute_touch_ui_layout(
                            win_w, win_h, input_mapper.config().virtual_analog_radius_norm_h);
                        if (layout.analog_zone_contains(sx, sy) || layout.reset_button_contains(sx, sy)) {
                            mouse_touch_dragging = true;
                            input_mapper.feed_touch_down(
                                kMouseTouchFingerId,
                                sx / static_cast<float>(std::max(win_w, 1)),
                                sy / static_cast<float>(std::max(win_h, 1)));
                            continue;
                        }
                    }
                }
                if (ev.type == SDL_EVENT_MOUSE_BUTTON_UP && ev.button.button == SDL_BUTTON_LEFT &&
                    mouse_touch_dragging) {
                    mouse_touch_dragging = false;
                    input_mapper.feed_touch_up(kMouseTouchFingerId);
                    continue;
                }
                if (ev.button.button == SDL_BUTTON_RIGHT) {
                    right_drag = (ev.type == SDL_EVENT_MOUSE_BUTTON_DOWN);
                }
            } else if (ev.type == SDL_EVENT_MOUSE_MOTION) {
                if (ev.motion.which == SDL_TOUCH_MOUSEID) {
                    continue;
                }
                if (mouse_touch_dragging) {
                    float sx = 0.0f;
                    float sy = 0.0f;
                    to_pixel_mouse(ev.motion.x, ev.motion.y, sx, sy);
                    input_mapper.feed_touch_motion(
                        kMouseTouchFingerId,
                        sx / static_cast<float>(std::max(win_w, 1)),
                        sy / static_cast<float>(std::max(win_h, 1)),
                        0.0f, 0.0f);
                    continue;
                }
                if (in_menu) {
                    float vx = 0.0f;
                    float vy = 0.0f;
                    to_virtual_mouse(ev.motion.x, ev.motion.y, vx, vy);
                    level_menu.handle_pointer_hover(vx, vy);
                    continue;
                }
                if (use_free_cam && right_drag) {
                    free_cam.rotate(ev.motion.xrel, ev.motion.yrel);
                    continue;
                }
            }

            // --- Touch events (Android & touchscreens) ---
            const bool is_touch_event = (ev.type == SDL_EVENT_FINGER_DOWN ||
                                         ev.type == SDL_EVENT_FINGER_MOTION ||
                                         ev.type == SDL_EVENT_FINGER_UP ||
                                         ev.type == SDL_EVENT_FINGER_CANCELED);
            if (is_touch_event) {
                float vx = 0.0f;
                float vy = 0.0f;
                hb::render::HudRenderer::screen_to_virtual(
                    ev.tfinger.x * static_cast<float>(win_w),
                    ev.tfinger.y * static_cast<float>(win_h),
                    win_w, win_h, vx, vy);

                if (in_menu) {
                    const int64_t fid = static_cast<int64_t>(ev.tfinger.fingerID);
                    if (ev.type == SDL_EVENT_FINGER_DOWN && !menu_touch_active) {
                        menu_touch_active = true;
                        menu_touch_finger = fid;
                        menu_touch_start_vy = vy;
                        menu_touch_last_vy = vy;
                        menu_touch_dragged = false;
                    } else if (ev.type == SDL_EVENT_FINGER_MOTION && menu_touch_active && fid == menu_touch_finger) {
                        const float dy = vy - menu_touch_last_vy;
                        menu_touch_last_vy = vy;
                        if (std::abs(vy - menu_touch_start_vy) > 14.0f) {
                            menu_touch_dragged = true;
                        }
                        if (menu_touch_dragged) {
                            level_menu.handle_touch_drag(dy);
                        }
                    } else if ((ev.type == SDL_EVENT_FINGER_UP || ev.type == SDL_EVENT_FINGER_CANCELED) &&
                               menu_touch_active && fid == menu_touch_finger) {
                        if (!menu_touch_dragged && ev.type == SDL_EVENT_FINGER_UP) {
                            handle_menu_action(level_menu.handle_pointer_tap(vx, vy));
                        }
                        menu_touch_active = false;
                        menu_touch_finger = -1;
                    }
                    continue;
                }

                if (in_result) {
                    if (ev.type == SDL_EVENT_FINGER_UP) {
                        handle_menu_action(level_menu.hit_test_result_overlay(
                            vx, vy, cur_phase == hb::game::RacePhase::GoalReached));
                    }
                    continue;
                }

                if (ev.type == SDL_EVENT_FINGER_DOWN &&
                    level_menu.hit_test_in_race_menu_button(vx, vy)) {
                    handle_menu_action(hb::game::MenuAction::OpenLevelSelect);
                    continue;
                }

                const bool is_ctrl =
                    input_mapper.is_touch_control_finger(static_cast<int64_t>(ev.tfinger.fingerID));
                input_mapper.process_sdl_event(ev, right_drag);
                if (use_free_cam && ev.type == SDL_EVENT_FINGER_MOTION && !is_ctrl) {
                    free_cam.rotate(ev.tfinger.dx * 650.0f, ev.tfinger.dy * 650.0f);
                }
                continue;
            }

            if (!use_free_cam && !in_menu && !in_result) {
                input_mapper.process_sdl_event(ev, right_drag);
            }
        }

        if (!running) {
            break;
        }
        if (app_paused) {
            SDL_Delay(16);
            continue;
        }

        const hb::game::RacePhase phase = race_controller.phase();
        if (phase != hb::game::RacePhase::LevelSelect) {
            input_mapper.poll_sdl_gamepad(active_gamepad);
            const auto in_2d = input_mapper.sample();
            if (in_2d.camera_toggle_pressed) {
                use_free_cam = !use_free_cam;
                if (use_free_cam) {
                    free_cam.look_at(follow_cam.eye(), follow_cam.target());
                }
            }
            if (in_2d.respawn_pressed) {
                handle_menu_action(hb::game::MenuAction::RetryRace);
            }

            if (use_free_cam) {
                const bool* keys = SDL_GetKeyboardState(nullptr);
                const float fwd = (keys[SDL_SCANCODE_W] ? 1.0f : 0.0f) - (keys[SDL_SCANCODE_S] ? 1.0f : 0.0f);
                const float right = (keys[SDL_SCANCODE_D] ? 1.0f : 0.0f) - (keys[SDL_SCANCODE_A] ? 1.0f : 0.0f);
                const float up = (keys[SDL_SCANCODE_E] ? 1.0f : 0.0f) - (keys[SDL_SCANCODE_Q] ? 1.0f : 0.0f);
                free_cam.move(fwd, right, up, frame_dt, keys[SDL_SCANCODE_LSHIFT]);
            } else {
                const float clamped_dt = std::clamp(frame_dt, 0.0f, 0.25f);
                physics_accum += clamped_dt;
                int steps = 0;
                std::vector<hb::game::GameEvent> step_events;
                while (physics_accum >= hb::physics::BallState::kFixedDt &&
                       steps < hb::physics::BallState::kMaxSubstepsPerFrame) {
                    const auto wf = hb::input::InputMapper::project_to_world_force(
                        in_2d, follow_cam.right_vector(), follow_cam.forward_vector(), ball.up_dir());
                    step_events.clear();
                    race_controller.step_fixed(ball, collision_world, wf.direction, wf.magnitude, &step_events, &dynamic_world);
                    audio_engine.process_game_events(step_events);
                    physics_accum -= hb::physics::BallState::kFixedDt;
                    ++steps;
                }

                // Update FollowCamera once per render frame against the sub-frame interpolated ball pose
                // to completely eliminate 60Hz/100Hz beat-frequency micro-stutter.
                const float cam_interp = std::clamp(physics_accum / hb::physics::BallState::kFixedDt, 0.0f, 1.0f);
                if (ball.needs_respawn) {
                    follow_cam.hold_at(ball.shatter_origin, clamped_dt);
                } else {
                    const hb::math::Vec3 interp_disp = ball.interpolated_display_pos(cam_interp);
                    const hb::math::Vec3 interp_up = ball.interpolated_up_dir(cam_interp);
                    if (ball.cam_snap_flag) {
                        follow_cam.snap_to(interp_disp);
                        ball.cam_snap_flag = false;
                    } else {
                        follow_cam.update(interp_disp, clamped_dt, ball.velocity, interp_up);
                    }
                }

                if (race_controller.phase() != prev_phase ||
                    (ball.is_stunned && !prev_ball_stunned) ||
                    (ball.needs_respawn && !prev_ball_shattered)) {
                    input_mapper.reset_virtual_analog();
                    mouse_touch_dragging = false;
                }
            }
        } else {
            // Subtle slow orbit preview behind Level Select menu (fixed 100 Hz step for smooth sub-frame interp)
            const float clamped_dt = std::clamp(frame_dt, 0.0f, 0.25f);
            physics_accum += clamped_dt;
            int steps = 0;
            while (physics_accum >= hb::physics::BallState::kFixedDt &&
                   steps < hb::physics::BallState::kMaxSubstepsPerFrame) {
                dynamic_world.step_idle();
                physics_accum -= hb::physics::BallState::kFixedDt;
                ++steps;
            }
            follow_cam.set_orbit(follow_cam.orbit_angle() + frame_dt * 0.12f, follow_cam.orbit_distance());
            follow_cam.update(ball.display_pos, frame_dt);
        }
        prev_phase = race_controller.phase();
        prev_ball_stunned = ball.is_stunned;
        prev_ball_shattered = ball.needs_respawn;

        audio_engine.set_listener(ball.position, follow_cam.right_vector());
        const bool roll_active = (phase == hb::game::RacePhase::Racing &&
                                  !ball.needs_respawn && !ball.is_stunned && !ball.in_tarpit && !use_free_cam);
        audio_engine.update_ball_rolling(ball.velocity.length(), ball.on_ground, roll_active);
        const float fan_prox = (phase == hb::game::RacePhase::Racing && !use_free_cam)
            ? dynamic_world.nearest_fan_proximity(ball.position)
            : 0.0f;
        audio_engine.update_mechanical_ambient("fan-blow", fan_prox,
                                               phase == hb::game::RacePhase::Racing && !use_free_cam);
        audio_engine.sync_race_phase(phase, race_controller.current_race());

        const float aspect = static_cast<float>(std::max(win_w, 1)) /
                             static_cast<float>(std::max(win_h, 1));
        const float interp = std::clamp(physics_accum / hb::physics::BallState::kFixedDt, 0.0f, 1.0f);

        hb::render::CameraView cam_view;
        if (use_free_cam) {
            cam_view.view_proj = free_cam.view_proj_matrix(aspect);
            cam_view.camera_pos = free_cam.position();
            const auto fwd = free_cam.forward_vector();
            cam_view.sky_yaw_rad = std::atan2(fwd.x, fwd.z);
        } else {
            cam_view.view_proj = follow_cam.view_proj_matrix(aspect);
            cam_view.camera_pos = follow_cam.eye();
            cam_view.sky_yaw_rad = follow_cam.orbit_angle();
        }
        cam_view.focus_pos = ball.interpolated_position(interp);
        cam_view.focus_up = ball.interpolated_up_dir(interp);

        const hb::render::BlobShadow blob_shadow = compute_ball_blob_shadow(interp);
        compute_ai_ball_blob_shadows(interp);
        render_settings.hidden_visual_group_mask = dynamic_world.hidden_visual_group_mask();
        renderer.render(cam_view, win_w, win_h, build_ball_instances(interp, cam_view.camera_pos), render_settings, &blob_shadow, scratch_ai_shadows);
        if (race_controller.phase() == hb::game::RacePhase::LevelSelect) {
            hud_renderer.render_level_select(level_menu, race_controller, win_w, win_h);
        } else {
            const auto touch_vis = input_mapper.virtual_analog_visual_state();
            hud_renderer.render_race_hud(race_controller.hud_snapshot(ball), win_w, win_h,
                                         opts.touch_ui ? &touch_vis : nullptr);
        }
        SDL_GL_SwapWindow(window);
    }

    audio_engine.shutdown();
    if (active_gamepad != nullptr) {
        SDL_CloseGamepad(active_gamepad);
    }
    hud_renderer.shutdown();
    destroy_all_models();
    renderer.shutdown();
    SDL_GL_DestroyContext(gl_ctx);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
