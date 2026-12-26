#pragma once

#include "audio/JukeboxParser.hpp"
#include "audio/OggDecoder.hpp"
#include "game/EventDispatcher.hpp"
#include "game/RaceController.hpp"
#include "game/RaceData.hpp"
#include "math/MathTypes.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#if defined(HAMSTERBALL_HAS_SDL3)
#include <SDL3/SDL_audio.h>
#endif

#if defined(HAMSTERBALL_HAS_OPENMPT)
namespace openmpt {
class module;
}  // namespace openmpt
#endif

namespace hb::audio {

enum class SfxPriority : uint8_t {
    Low = 0,       // Frequent wall scrapes / soft floor landings
    Normal = 1,    // Bumpers, water splashes, ambient triggers
    High = 2,      // Pipes, jump/speed pads, bonuses, dizzy, respawn
    Critical = 3,  // Countdown, GOAL, SHATTER, TimeUp
};

/** Serializable volume/mute settings struct ready for future Android Settings UI. */
struct AudioSettings {
    float sfx_volume = 0.85f;
    float music_volume = 0.65f;
    bool muted = false;
};

struct AudioConfig {
    std::string sounds_dir;
    std::string music_dir;
    std::string jukebox_path;
    bool open_device = true;  // False for headless/CI unit tests (graceful no-device mode)
    bool start_muted = false;
    bool debug_log = false;
    float sfx_volume = 0.85f;
    float music_volume = 0.65f;
    float min_rolloff = 120.0f;
    float max_rolloff = 1400.0f;
};

/**
 * Cross-platform AudioEngine replacing bass.dll + DirectSound8:
 *   - SDL3 Audio Streams (stereo float32 44.1 kHz, AAudio on Android, WASAPI/PipeWire on Desktop)
 *   - stb_vorbis SFX PCM cache (63 Sounds Ogg files, priority voice cap, cooldowns,
 *     linear 3D rolloff + stereo pan, per-sample smoothed Roll & mechanical ambient loops,
 *     headroom soft-clipping limiter)
 *   - libopenmpt Music/Music.mo3 tracker decoder with Jukebox.xml <HEX> order jumps & tempo scale
 */
class AudioEngine {
public:
    static constexpr int32_t kOutputSampleRate = 44100;
    static constexpr int32_t kOutputChannels = 2;
    static constexpr size_t kMaxSfxVoices = 32;

    AudioEngine();
    ~AudioEngine();

    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    /** Initializes Jukebox, optional Music.mo3, and SDL3 audio stream. Never fatal if no hardware. */
    bool init(const AudioConfig& cfg, std::string& warning_out);
    void shutdown();

    void apply_settings(const AudioSettings& s);
    [[nodiscard]] AudioSettings settings() const;

    void set_muted(bool muted);
    [[nodiscard]] bool is_muted() const noexcept { return muted_; }

    void set_paused(bool paused);
    [[nodiscard]] bool is_paused() const noexcept { return paused_; }

    void set_sfx_volume(float vol);
    [[nodiscard]] float sfx_volume() const noexcept { return sfx_volume_; }

    void set_music_volume(float vol);
    [[nodiscard]] float music_volume() const noexcept { return music_volume_; }

    void set_debug_log(bool enabled);
    [[nodiscard]] bool is_debug_log_enabled() const noexcept { return debug_log_; }

    void set_listener(const hb::math::Vec3& pos, const hb::math::Vec3& right_axis);

    /** Exact linear 3D distance rolloff matching Sound_CalculateDistanceAttenuation (0x466750). */
    [[nodiscard]] static float calculate_distance_attenuation(const hb::math::Vec3& sound_pos,
                                                              const hb::math::Vec3& listener_pos,
                                                              float min_rolloff,
                                                              float max_rolloff) noexcept;

    /** Loads & caches Sounds/<key>.ogg (case-insensitive), resampled to 44.1 kHz float32. */
    bool preload_sfx(const std::string& key);
    /** Registers a pre-decoded/synthetic PCM buffer directly into the cache (for CI-safe tests). */
    void register_pcm_sound(const std::string& key, PcmSound sound);
    void preload_core_sfx();

    bool play_sfx_2d(const std::string& key,
                     float gain = 1.0f,
                     float pitch = 1.0f,
                     SfxPriority priority = SfxPriority::Normal,
                     float cooldown_sec = 0.0f);
    bool play_sfx_3d(const std::string& key,
                     const hb::math::Vec3& pos,
                     float gain = 1.0f,
                     float pitch = 1.0f,
                     SfxPriority priority = SfxPriority::Normal,
                     float cooldown_sec = 0.0f);
    void play_ui_click();
    void play_ui_move();

    /** Updates continuous looping ball rolling SFX volume & pitch from speed and grounded state. */
    void update_ball_rolling(float speed_units_per_tick, bool on_ground, bool active);

    /** Updates continuous looping mechanical ambient SFX (e.g. "fan-blow") with smooth fading. */
    void update_mechanical_ambient(const std::string& key, float proximity_gain, bool active);

    /** Advances internal cooldown clock deterministically (useful in headless unit tests). */
    void advance_time(double dt_seconds);

    /** Plays Music.mo3 sub-song by Jukebox.xml name (hex order jump + tempo factor). */
    bool play_music(std::string_view track_name, float speed_scale = 1.0f);
    void set_music_speed(float speed_scale);
    void stop_music();

    /** Automatically selects menu, race, goal, or game-over music when race phase/level changes. */
    void sync_race_phase(hb::game::RacePhase phase, const hb::game::RaceDefinition& race);

    /** Dispatches gameplay events from RaceController/EventDispatcher to SFX voices. */
    void process_game_events(const std::vector<hb::game::GameEvent>& events);

    /** Renders mixed stereo float32 frames (used by SDL3 callback and headless unit tests). */
    void mix_frames(float* out_stereo, size_t frames);

    // --- Inspection getters ---
    [[nodiscard]] bool is_device_open() const noexcept { return device_open_; }
    [[nodiscard]] bool has_openmpt() const noexcept;
    [[nodiscard]] bool is_music_loaded() const noexcept { return music_loaded_; }
    [[nodiscard]] bool is_music_playing() const noexcept { return music_playing_; }
    [[nodiscard]] const std::string& current_music_name() const noexcept { return current_music_name_; }
    [[nodiscard]] int32_t current_music_order() const noexcept { return current_music_order_; }
    [[nodiscard]] float music_speed() const noexcept { return music_speed_; }
    [[nodiscard]] float rolling_volume() const noexcept { return rolling_volume_; }
    [[nodiscard]] float rolling_pitch() const noexcept { return rolling_pitch_; }
    [[nodiscard]] float ambient_volume() const noexcept { return ambient_volume_; }
    [[nodiscard]] size_t loaded_sfx_count() const;
    [[nodiscard]] size_t active_voice_count() const;
    [[nodiscard]] size_t active_voice_count_with_priority(SfxPriority min_priority) const;
    [[nodiscard]] const JukeboxCatalog& jukebox() const noexcept { return jukebox_; }

private:
    struct Voice {
        bool active = false;
        const PcmSound* sound = nullptr;
        double cursor = 0.0;
        float pitch = 1.0f;
        float gain_l = 1.0f;
        float gain_r = 1.0f;
        SfxPriority priority = SfxPriority::Normal;
        uint64_t age_seq = 0;
    };

    bool load_music_module(const std::string& music_dir, std::string& warning_out);
    bool check_cooldown_and_stamp_locked(const std::string& upper_key, float cooldown_sec);
    bool enqueue_voice_locked(const std::string& upper_key,
                              const PcmSound* sound,
                              float gain_l,
                              float gain_r,
                              float pitch,
                              SfxPriority priority);
    static void sample_sound_linear(const PcmSound& sound, double frame_pos, float& out_l, float& out_r) noexcept;
    static float soft_clip(float x) noexcept;

#if defined(HAMSTERBALL_HAS_SDL3)
    static void SDLCALL sdl_audio_callback(void* userdata,
                                           SDL_AudioStream* stream,
                                           int additional_amount,
                                           int total_amount);
    SDL_AudioStream* stream_ = nullptr;
#endif

    AudioConfig config_{};
    JukeboxCatalog jukebox_ = JukeboxCatalog::built_in_defaults();
    std::unordered_map<std::string, PcmSound> sfx_cache_;
    std::unordered_map<std::string, double> cooldown_until_;
    std::array<Voice, kMaxSfxVoices> voices_{};
    uint64_t voice_seq_counter_ = 0;
    double mixer_time_sec_ = 0.0;

    // Continuous looping Roll voice (per-sample smoothed)
    const PcmSound* roll_sound_ = nullptr;
    double roll_cursor_ = 0.0;
    float rolling_volume_ = 0.0f;
    float target_rolling_volume_ = 0.0f;
    float rolling_pitch_ = 1.0f;
    float target_rolling_pitch_ = 1.0f;

    // Continuous looping mechanical ambient voice (e.g. fan-blow.ogg)
    const PcmSound* ambient_sound_ = nullptr;
    std::string ambient_key_;
    double ambient_cursor_ = 0.0;
    float ambient_volume_ = 0.0f;
    float target_ambient_volume_ = 0.0f;

    // Listener state for 3D attenuation & light stereo pan
    hb::math::Vec3 listener_pos_{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 listener_right_{1.0f, 0.0f, 0.0f};

    // Music state
#if defined(HAMSTERBALL_HAS_OPENMPT)
    std::unique_ptr<openmpt::module> music_module_;
    std::vector<float> music_scratch_left_;
    std::vector<float> music_scratch_right_;
#endif
    bool music_loaded_ = false;
    bool music_playing_ = false;
    std::string current_music_name_;
    int32_t current_music_order_ = -1;
    float music_speed_ = 1.0f;

    hb::game::RacePhase last_synced_phase_ = hb::game::RacePhase::LevelSelect;
    int32_t last_synced_race_index_ = -1;
    bool has_synced_phase_ = false;

    uint32_t pipe_bonk_counter_ = 0;
    uint32_t water_splash_counter_ = 0;
    bool device_open_ = false;
    bool muted_ = false;
    bool paused_ = false;
    bool debug_log_ = false;
    float sfx_volume_ = 0.85f;
    float music_volume_ = 0.65f;
    mutable std::mutex mix_mutex_;
};

}  // namespace hb::audio
