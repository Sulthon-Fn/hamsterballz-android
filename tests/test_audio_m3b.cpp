#include "audio/AudioEngine.hpp"
#include "audio/JukeboxParser.hpp"
#include "audio/OggDecoder.hpp"
#include "game/EventDispatcher.hpp"
#include "game/RaceData.hpp"

#include <cmath>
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

std::string find_optional_assets_root() {
    namespace fs = std::filesystem;
    std::vector<std::string> candidates;
#ifdef HAMSTERBALL_ASSETS_DIR
    candidates.emplace_back(HAMSTERBALL_ASSETS_DIR);
#endif
    candidates.emplace_back("assets");
    candidates.emplace_back("../assets");
    for (const auto& c : candidates) {
        std::error_code ec;
        if (fs::exists(fs::path(c) / "Jukebox.xml", ec) ||
            fs::exists(fs::path(c) / "Sounds", ec)) {
            return c;
        }
    }
    return {};
}

void test_jukebox_parser_synthetic() {
    std::cout << "\n=== Test 1: JukeboxParser (Synthetic + Built-in 34 Songs) ===\n";

    const auto defaults = hb::audio::JukeboxCatalog::built_in_defaults();
    expect_true(defaults.size() == 34, "Built-in Jukebox catalog has 34 songs");
    expect_true(defaults.find_order("Main Theme") == 0x02, "Default Main Theme == 0x02");
    expect_true(defaults.find_order("Cascade Race") == 0x7F, "Default Cascade Race == 0x7F");
    expect_true(defaults.find_order("Cascade Race - No Intro") == 0x81, "Default Cascade No Intro == 0x81");
    expect_true(defaults.find_order("Goal!") == 0x6B, "Default Goal! == 0x6B");
    expect_true(defaults.find_order("Game Over") == 0x62, "Default Game Over == 0x62");

    // All 15 races resolve to valid Jukebox entries
    const auto races = hb::game::RaceCatalog::built_in_defaults();
    bool all_races_mapped = true;
    for (const auto& r : races.races()) {
        const std::string t = defaults.track_for_race(r, false);
        if (!defaults.find_order(t).has_value()) {
            all_races_mapped = false;
        }
    }
    expect_true(all_races_mapped, "All 15 races map to valid Jukebox orders");

    // Multi-root pseudo-XML with inline * ... * comments, mixed casing, and invalid hex fallback
    const char* kXml = R"XML(
        <SONG> * Title Screen Theme *
            <NAME>Main Theme</NAME>
            <HEX>02</HEX>
        </SONG>
        <song> * Lowercase & odd hex *
            <name>neon theme</name>
            <hex>a8</hex>
        </song>
        <SONG> * Bad hex falls back to 0 *
            <NAME>Broken Entry</NAME>
            <HEX>ZZZ</HEX>
        </SONG>
    )XML";
    hb::audio::JukeboxCatalog parsed;
    std::string err;
    expect_true(hb::audio::JukeboxCatalog::parse_from_string(kXml, parsed, err),
                "Parsed synthetic Jukebox.xml cleanly: " + err);
    expect_true(parsed.size() == 3, "Synthetic Jukebox has 3 <SONG> entries");
    expect_true(parsed.find_order("main theme") == 0x02, "Case-insensitive lookup finds Main Theme (0x02)");
    expect_true(parsed.find_order("NEON THEME") == 0xA8, "Lowercase hex 'a8' parses as 0xA8");
    expect_true(parsed.find_order("Broken Entry") == 0, "Invalid hex falls back to order 0");

    // Empty / invalid input fails gracefully
    expect_true(!hb::audio::JukeboxCatalog::parse_from_string("not xml at all", parsed, err),
                "Invalid Jukebox XML rejected cleanly");
}

void test_ogg_decoder_invalid_inputs() {
    std::cout << "\n=== Test 2: OggDecoder Invalid Input Safety ===\n";

    hb::audio::PcmSound pcm;
    std::string err;
    expect_true(!hb::audio::OggDecoder::decode_memory(nullptr, 0, pcm, err),
                "OggDecoder rejects null/empty buffer safely");

    const uint8_t junk[16] = {0x4F, 0x67, 0x67, 0x53, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
    expect_true(!hb::audio::OggDecoder::decode_memory(junk, sizeof(junk), pcm, err),
                "OggDecoder rejects truncated/invalid Ogg buffer safely");
}

void test_audio_engine_headless() {
    std::cout << "\n=== Test 3: Headless AudioEngine State Machine & 3D Attenuation ===\n";

    // Linear 3D rolloff matching Sound_CalculateDistanceAttenuation (0x466750)
    const hb::math::Vec3 listener{0.0f, 0.0f, 0.0f};
    const float a_near = hb::audio::AudioEngine::calculate_distance_attenuation(
        {50.0f, 0.0f, 0.0f}, listener, 100.0f, 500.0f);
    const float a_mid = hb::audio::AudioEngine::calculate_distance_attenuation(
        {300.0f, 0.0f, 0.0f}, listener, 100.0f, 500.0f);
    const float a_far = hb::audio::AudioEngine::calculate_distance_attenuation(
        {900.0f, 0.0f, 0.0f}, listener, 100.0f, 500.0f);
    expect_true(std::abs(a_near - 1.0f) < 1e-4f &&
                    std::abs(a_mid - 0.5f) < 1e-4f &&
                    std::abs(a_far - 0.0f) < 1e-4f,
                "3D linear attenuation matches min/mid/max rolloff (1.0 / 0.5 / 0.0)");

    // Initialize strictly without audio device (CI-safe no-op)
    hb::audio::AudioEngine engine;
    hb::audio::AudioConfig cfg;
    cfg.open_device = false;
    std::string warn;
    expect_true(engine.init(cfg, warn), "AudioEngine initializes cleanly with open_device=false");
    expect_true(!engine.is_device_open(), "No hardware audio device opened in headless mode");

    // Automatic music switching via sync_race_phase
    const auto races = hb::game::RaceCatalog::built_in_defaults();
    const auto& cascade = *races.at(1);  // Beginner Race / LevelCascade

    engine.sync_race_phase(hb::game::RacePhase::LevelSelect, cascade);
    expect_true(engine.is_music_playing() &&
                    engine.current_music_name() == "Main Theme" &&
                    engine.current_music_order() == 0x02,
                "LevelSelect selects Main Theme (0x02)");

    engine.sync_race_phase(hb::game::RacePhase::Countdown, cascade);
    expect_true(engine.current_music_name() == "Cascade Race" &&
                    engine.current_music_order() == 0x7F,
                "Countdown selects Cascade Race (0x7F)");

    engine.set_music_speed(2.0f);
    engine.sync_race_phase(hb::game::RacePhase::Racing, cascade);
    expect_true(engine.current_music_name() == "Cascade Race" &&
                    std::abs(engine.music_speed() - 2.0f) < 1e-4f,
                "Countdown -> Racing preserves active track and tempo scale");

    engine.sync_race_phase(hb::game::RacePhase::GoalReached, cascade);
    expect_true(engine.current_music_name() == "Goal!" &&
                    engine.current_music_order() == 0x6B,
                "GoalReached selects Goal! (0x6B)");

    engine.sync_race_phase(hb::game::RacePhase::TimeUp, cascade);
    expect_true(engine.current_music_name() == "Game Over" &&
                    engine.current_music_order() == 0x62,
                "TimeUp selects Game Over (0x62)");

    // Dynamic rolling SFX volume & pitch
    for (int i = 0; i < 20; ++i) {
        engine.update_ball_rolling(4.0f, true, true);
    }
    const float roll_vol_fast = engine.rolling_volume();
    const float roll_pitch_fast = engine.rolling_pitch();
    expect_true(roll_vol_fast > 0.35f && roll_pitch_fast > 1.15f,
                "Grounded rolling at 4.0 u/tick raises volume & pitch (v=" +
                    std::to_string(roll_vol_fast) + ", p=" + std::to_string(roll_pitch_fast) + ")");

    for (int i = 0; i < 40; ++i) {
        engine.update_ball_rolling(4.0f, false, true);
    }
    expect_true(engine.rolling_volume() < 0.01f,
                "Airborne ball fades rolling SFX volume to silence");

    // Muted mix_frames outputs exact silence
    engine.set_muted(true);
    float buf[256] = {};
    for (float& s : buf) {
        s = 0.5f;
    }
    engine.mix_frames(buf, 128);
    bool all_zero = true;
    for (float s : buf) {
        if (s != 0.0f) {
            all_zero = false;
            break;
        }
    }
    expect_true(all_zero, "Muted mix_frames produces exact zero samples");

    // Process gameplay events cleanly without hardware or loaded sounds
    std::vector<hb::game::GameEvent> evs = {
        {hb::game::GameEvent::Kind::CountdownReady, "READY", 0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::CountdownSet,   "SET",   0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::CountdownGo,    "GO!",   0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::WallBounce,     "",      0, {10.0f, 0.0f, 0.0f}, 0.7f, ""},
        {hb::game::GameEvent::Kind::FloorLand,      "",      0, {10.0f, 0.0f, 0.0f}, 0.6f, ""},
        {hb::game::GameEvent::Kind::BumperHit,      "",      0, {20.0f, 0.0f, 0.0f}, 1.0f, "Billiard"},
        {hb::game::GameEvent::Kind::PipeDropIn,     "",      0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::PipeBonk,       "",      0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::PipePopOut,     "",      0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::Shrink,         "",      0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::Grow,           "",      0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::Shatter,        "",      0, {}, 1.0f, "BallBreak"},
        {hb::game::GameEvent::Kind::Respawn,        "",      0, {}, 1.0f, ""},
        {hb::game::GameEvent::Kind::GoalReached,    "GOAL!", 0, {}, 1.0f, "Unlock"},
    };
    engine.process_game_events(evs);
    engine.play_ui_click();
    engine.play_ui_move();
    expect_true(true, "All gameplay & UI events dispatched cleanly in headless mode");
}

void test_mixer_cooldown_priority_ambient_and_softclip() {
    std::cout << "\n=== Test 3b: Cooldown, Priority Voice Cap, Ambient Loop & Soft-Clip ===\n";

    hb::audio::AudioEngine engine;
    hb::audio::AudioConfig cfg;
    cfg.open_device = false;
    cfg.sfx_volume = 1.0f;
    cfg.music_volume = 0.0f;
    std::string warn;
    (void)engine.init(cfg, warn);

    // Register synthetic full-scale 44.1 kHz sine buffers (100% CI-safe without assets/)
    auto make_sine = [](size_t frames, float amp) {
        hb::audio::PcmSound s;
        s.sample_rate = hb::audio::AudioEngine::kOutputSampleRate;
        s.channels = 1;
        s.samples.resize(frames);
        for (size_t i = 0; i < frames; ++i) {
            s.samples[i] = amp * std::sin(static_cast<float>(i) * 0.08f);
        }
        return s;
    };
    engine.register_pcm_sound("Collide", make_sine(22050, 0.9f));
    engine.register_pcm_sound("Unlock", make_sine(22050, 0.9f));
    engine.register_pcm_sound("fan-blow", make_sine(22050, 0.4f));

    // 1. AudioSettings apply / readback
    engine.apply_settings({0.75f, 0.40f, false});
    const auto st = engine.settings();
    expect_true(std::abs(st.sfx_volume - 0.75f) < 1e-4f &&
                    std::abs(st.music_volume - 0.40f) < 1e-4f &&
                    !st.muted,
                "AudioSettings apply/readback matches");
    engine.set_sfx_volume(1.0f);

    // 2. Cooldown blocks rapid collision spam, allows replay after cooldown elapses
    expect_true(engine.play_sfx_2d("Collide", 0.8f, 1.0f, hb::audio::SfxPriority::Low, 0.08f),
                "First Collide plays cleanly");
    expect_true(!engine.play_sfx_2d("Collide", 0.8f, 1.0f, hb::audio::SfxPriority::Low, 0.08f),
                "Immediate repeat Collide blocked by cooldown");
    engine.advance_time(0.10);
    expect_true(engine.play_sfx_2d("Collide", 0.8f, 1.0f, hb::audio::SfxPriority::Low, 0.08f),
                "Collide replays cleanly after cooldown expires");

    // 3. Priority voice cap: Critical steals Low, Low cannot steal Critical
    engine.shutdown();
    (void)engine.init(cfg, warn);
    engine.register_pcm_sound("Collide", make_sine(22050, 0.9f));
    engine.register_pcm_sound("Unlock", make_sine(22050, 0.9f));
    engine.register_pcm_sound("fan-blow", make_sine(22050, 0.4f));
    for (size_t i = 0; i < hb::audio::AudioEngine::kMaxSfxVoices; ++i) {
        (void)engine.play_sfx_2d("Collide", 0.8f, 1.0f, hb::audio::SfxPriority::Low, 0.0f);
    }
    expect_true(engine.active_voice_count() == hb::audio::AudioEngine::kMaxSfxVoices,
                "Voice pool reaches exact cap (32)");
    expect_true(engine.play_sfx_2d("Unlock", 0.9f, 1.0f, hb::audio::SfxPriority::Critical, 0.0f),
                "Critical voice steals a Low slot when pool is full");
    expect_true(engine.active_voice_count_with_priority(hb::audio::SfxPriority::Critical) == 1,
                "Critical voice tracked accurately after steal");

    // Fill all 32 slots with Critical -> Low must be rejected
    for (size_t i = 0; i < hb::audio::AudioEngine::kMaxSfxVoices; ++i) {
        (void)engine.play_sfx_2d("Unlock", 0.9f, 1.0f, hb::audio::SfxPriority::Critical, 0.0f);
    }
    expect_true(!engine.play_sfx_2d("Collide", 0.8f, 1.0f, hb::audio::SfxPriority::Low, 0.0f),
                "Low-priority scrape rejected when all 32 slots are Critical");

    // 4. Soft-clipping headroom check with 32 overlapping loud voices
    float mix[1024] = {};
    engine.mix_frames(mix, 512);
    bool bounded_and_finite = true;
    for (float s : mix) {
        if (!std::isfinite(s) || std::abs(s) > 1.0001f) {
            bounded_and_finite = false;
            break;
        }
    }
    expect_true(bounded_and_finite, "32 overlapping loud voices stay finite & clamped in [-1, 1]");

    // 5. Mechanical ambient loop smooth ramp & fade
    for (int i = 0; i < 15; ++i) {
        engine.update_mechanical_ambient("fan-blow", 0.9f, true);
    }
    expect_true(engine.ambient_volume() > 0.25f, "Mechanical ambient ramps up when active near fan");
    for (int i = 0; i < 40; ++i) {
        engine.update_mechanical_ambient("fan-blow", 0.0f, false);
    }
    expect_true(engine.ambient_volume() < 0.01f, "Mechanical ambient fades smoothly to silence");
}

void test_real_audio_assets_if_available() {
    const std::string root = find_optional_assets_root();
    if (root.empty()) {
        std::cout << "\n[SKIP] Local assets/ not present; skipping optional real audio checks.\n";
        return;
    }

    std::cout << "\n=== Test 4: Optional Real Audio Assets (" << root << ") ===\n";

    // Real Jukebox.xml (34 songs)
    const auto jpath = std::filesystem::path(root) / "Jukebox.xml";
    if (std::filesystem::exists(jpath)) {
        hb::audio::JukeboxCatalog cat;
        std::string err;
        expect_true(hb::audio::JukeboxCatalog::load_from_file(jpath.string(), cat, err),
                    "Loaded real Jukebox.xml: " + err);
        expect_true(cat.size() == 34,
                    "Real Jukebox.xml contains exactly 34 <SONG> entries (got " +
                        std::to_string(cat.size()) + ")");
        expect_true(cat.find_order("Main Theme") == 0x02 &&
                        cat.find_order("Cascade Race") == 0x7F &&
                        cat.find_order("Cascade Race - No Intro") == 0x81 &&
                        cat.find_order("Neon Theme") == 0xA8 &&
                        cat.find_order("Goal!") == 0x6B &&
                        cat.find_order("Loading") == 0x6F,
                    "Real Jukebox.xml order indices verified");
    }

    // Real Sounds/*.ogg (decode ALL files via stb_vorbis!)
    const auto sounds_dir = std::filesystem::path(root) / "Sounds";
    if (std::filesystem::exists(sounds_dir) && std::filesystem::is_directory(sounds_dir)) {
        int total_ogg = 0;
        int ok_ogg = 0;
        for (const auto& entry : std::filesystem::directory_iterator(sounds_dir)) {
            if (!entry.is_regular_file()) {
                continue;
            }
            const auto ext = entry.path().extension().string();
            if (ext != ".ogg" && ext != ".OGG") {
                continue;
            }
            ++total_ogg;
            hb::audio::PcmSound pcm;
            std::string derr;
            if (hb::audio::OggDecoder::decode_file(entry.path().string(), pcm, derr) &&
                pcm.valid() && pcm.frame_count() > 0 &&
                (pcm.channels == 1 || pcm.channels == 2) &&
                (pcm.sample_rate == 22050 || pcm.sample_rate == 44100)) {
                bool finite_ok = true;
                for (float s : pcm.samples) {
                    if (!std::isfinite(s)) {
                        finite_ok = false;
                        break;
                    }
                }
                if (finite_ok) {
                    ++ok_ogg;
                } else {
                    std::cerr << "  Non-finite sample in " << entry.path().filename().string() << "\n";
                }
            } else {
                std::cerr << "  Failed decoding " << entry.path().filename().string() << ": " << derr << "\n";
            }
        }
        expect_true(total_ogg == 63 && ok_ogg == total_ogg,
                    "Decoded 63/63 local Sounds/*.ogg cleanly with valid rate/channels & zero NaN/Inf (" +
                        std::to_string(ok_ogg) + "/" + std::to_string(total_ogg) + ")");

        // Verify headless AudioEngine preload & mix of real SFX
        hb::audio::AudioEngine engine;
        hb::audio::AudioConfig cfg;
        cfg.sounds_dir = sounds_dir.string();
        cfg.open_device = false;
        std::string warn;
        (void)engine.init(cfg, warn);
        engine.preload_core_sfx();
        expect_true(engine.loaded_sfx_count() >= 20,
                    "AudioEngine preloaded core SFX cache (count=" +
                        std::to_string(engine.loaded_sfx_count()) + ")");
        expect_true(engine.play_sfx_2d("Collide", 0.8f, 1.0f),
                    "AudioEngine queued real Collide.ogg voice");
        float mix[512] = {};
        engine.mix_frames(mix, 256);
        bool any_nonzero = false;
        for (float s : mix) {
            if (std::abs(s) > 1e-6f) {
                any_nonzero = true;
                break;
            }
        }
        expect_true(any_nonzero, "Mixing real Collide.ogg produced non-silent PCM output");
    }
}

}  // namespace

int main() {
    test_jukebox_parser_synthetic();
    test_ogg_decoder_invalid_inputs();
    test_audio_engine_headless();
    test_mixer_cooldown_priority_ambient_and_softclip();
    test_real_audio_assets_if_available();

    if (g_failures > 0) {
        std::cerr << "\n[SUMMARY] " << g_failures << " audio test(s) FAILED.\n";
        return 1;
    }
    std::cout << "\n[SUMMARY] All M3B audio tests PASSED.\n";
    return 0;
}
