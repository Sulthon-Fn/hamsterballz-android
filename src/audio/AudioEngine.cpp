#include "audio/AudioEngine.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <vector>

#if defined(HAMSTERBALL_HAS_SDL3)
#include <SDL3/SDL_iostream.h>
#endif

#if defined(HAMSTERBALL_HAS_OPENMPT)
#include <libopenmpt/libopenmpt.hpp>
#endif

namespace hb::audio {

namespace {

std::string to_upper(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string to_lower(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string resolve_file_ci(const std::string& dir, const std::string& filename) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path direct = fs::path(dir) / filename;
    if (fs::exists(direct, ec) && fs::is_regular_file(direct, ec)) {
        return direct.string();
    }
    const std::string needle = to_lower(filename);
    if (!dir.empty() && fs::exists(dir, ec) && fs::is_directory(dir, ec)) {
        for (const auto& entry : fs::directory_iterator(dir, ec)) {
            if (entry.is_regular_file(ec) &&
                to_lower(entry.path().filename().string()) == needle) {
                return entry.path().string();
            }
        }
    }
    return direct.string();
}

void resample_to_target_rate(PcmSound& sound, int32_t target_rate) {
    if (!sound.valid() || sound.sample_rate == target_rate) {
        return;
    }

#if defined(HAMSTERBALL_HAS_SDL3)
    const SDL_AudioSpec src_spec{SDL_AUDIO_F32, sound.channels, sound.sample_rate};
    const SDL_AudioSpec dst_spec{SDL_AUDIO_F32, sound.channels, target_rate};
    SDL_AudioStream* conv = SDL_CreateAudioStream(&src_spec, &dst_spec);
    if (conv != nullptr) {
        const int src_bytes = static_cast<int>(sound.samples.size() * sizeof(float));
        if (SDL_PutAudioStreamData(conv, sound.samples.data(), src_bytes) &&
            SDL_FlushAudioStream(conv)) {
            const int avail = SDL_GetAudioStreamAvailable(conv);
            if (avail > 0) {
                const size_t out_floats = static_cast<size_t>(avail) / sizeof(float);
                std::vector<float> resampled(out_floats);
                const int got = SDL_GetAudioStreamData(conv, resampled.data(), avail);
                if (got > 0) {
                    resampled.resize(static_cast<size_t>(got) / sizeof(float));
                    sound.samples = std::move(resampled);
                    sound.sample_rate = target_rate;
                    SDL_DestroyAudioStream(conv);
                    return;
                }
            }
        }
        SDL_DestroyAudioStream(conv);
    }
#endif

    // Portable linear resampling fallback (headless/no-SDL3 builds).
    const size_t in_frames = sound.frame_count();
    if (in_frames < 2) {
        sound.sample_rate = target_rate;
        return;
    }
    const double ratio = static_cast<double>(target_rate) / static_cast<double>(sound.sample_rate);
    const size_t out_frames = std::max<size_t>(1, static_cast<size_t>(std::llround(static_cast<double>(in_frames) * ratio)));
    const int32_t ch = sound.channels;
    std::vector<float> out(out_frames * static_cast<size_t>(ch));
    for (size_t i = 0; i < out_frames; ++i) {
        const double src_pos = static_cast<double>(i) / ratio;
        const size_t i0 = std::min(static_cast<size_t>(src_pos), in_frames - 1);
        const size_t i1 = std::min(i0 + 1, in_frames - 1);
        const float frac = static_cast<float>(src_pos - static_cast<double>(i0));
        for (int32_t c = 0; c < ch; ++c) {
            const float s0 = sound.samples[i0 * static_cast<size_t>(ch) + static_cast<size_t>(c)];
            const float s1 = sound.samples[i1 * static_cast<size_t>(ch) + static_cast<size_t>(c)];
            out[i * static_cast<size_t>(ch) + static_cast<size_t>(c)] = s0 + (s1 - s0) * frac;
        }
    }
    sound.samples = std::move(out);
    sound.sample_rate = target_rate;
}

#if defined(HAMSTERBALL_HAS_OPENMPT)
std::vector<uint8_t> read_binary_file_portable(const std::string& path) {
    std::vector<uint8_t> bytes;
#if defined(HAMSTERBALL_HAS_SDL3)
    size_t sz = 0;
    void* raw = SDL_LoadFile(path.c_str(), &sz);
    if (raw != nullptr) {
        bytes.assign(static_cast<const uint8_t*>(raw), static_cast<const uint8_t*>(raw) + sz);
        SDL_free(raw);
        return bytes;
    }
#endif
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        return bytes;
    }
    const std::streampos end_pos = file.tellg();
    if (end_pos <= 0) {
        return bytes;
    }
    bytes.resize(static_cast<size_t>(end_pos));
    file.seekg(0, std::ios::beg);
    if (!file.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()))) {
        bytes.clear();
    }
    return bytes;
}
#endif

}  // namespace

AudioEngine::AudioEngine() = default;

AudioEngine::~AudioEngine() {
    shutdown();
}

bool AudioEngine::has_openmpt() const noexcept {
#if defined(HAMSTERBALL_HAS_OPENMPT)
    return true;
#else
    return false;
#endif
}

bool AudioEngine::init(const AudioConfig& cfg, std::string& warning_out) {
    shutdown();
    config_ = cfg;
    muted_ = cfg.start_muted;
    paused_ = false;
    sfx_volume_ = std::clamp(cfg.sfx_volume, 0.0f, 1.0f);
    music_volume_ = std::clamp(cfg.music_volume, 0.0f, 1.0f);

    // 1. Load Jukebox.xml (gracefully falls back to built-in 34-song defaults).
    jukebox_ = JukeboxCatalog::built_in_defaults();
    if (!cfg.jukebox_path.empty()) {
        std::string jerr;
        if (!JukeboxCatalog::load_from_file(cfg.jukebox_path, jukebox_, jerr)) {
            warning_out += "[Jukebox] " + jerr + " (using built-in defaults). ";
        }
    }

    // 2. Load Music/Music.mo3 via libopenmpt when enabled & available.
    if (!cfg.music_dir.empty()) {
        load_music_module(cfg.music_dir, warning_out);
    }

    // 3. Optionally open SDL3 stereo float32 playback stream (disabled in headless/CI tests).
#if defined(HAMSTERBALL_HAS_SDL3)
    if (cfg.open_device) {
        const SDL_AudioSpec spec{SDL_AUDIO_F32, kOutputChannels, kOutputSampleRate};
        stream_ = SDL_OpenAudioDeviceStream(
            SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, &AudioEngine::sdl_audio_callback, this);
        if (stream_ == nullptr) {
            warning_out += std::string("[AudioDevice] ") + SDL_GetError() + " (running muted/no-op). ";
            device_open_ = false;
        } else {
            device_open_ = true;
            SDL_ResumeAudioStreamDevice(stream_);
        }
    }
#else
    (void)cfg.open_device;
#endif

    return true;
}

bool AudioEngine::load_music_module(const std::string& music_dir, std::string& warning_out) {
#if defined(HAMSTERBALL_HAS_OPENMPT)
    const std::string mo3_path = resolve_file_ci(music_dir, "Music.mo3");
    const std::vector<uint8_t> bytes = read_binary_file_portable(mo3_path);
    if (bytes.empty()) {
        warning_out += "[Music] Music.mo3 not found at '" + mo3_path + "'. ";
        return false;
    }
    try {
        auto mod = std::make_unique<openmpt::module>(bytes);
        mod->set_repeat_count(-1);  // Loop continuously
        std::lock_guard<std::mutex> lock(mix_mutex_);
        music_module_ = std::move(mod);
        music_loaded_ = true;
        return true;
    } catch (const std::exception& ex) {
        warning_out += std::string("[Music] libopenmpt load failed: ") + ex.what() + ". ";
        return false;
    }
#else
    (void)music_dir;
    warning_out += "[Music] Built without libopenmpt; Music.mo3 disabled. ";
    return false;
#endif
}

void AudioEngine::shutdown() {
#if defined(HAMSTERBALL_HAS_SDL3)
    if (stream_ != nullptr) {
        SDL_DestroyAudioStream(stream_);
        stream_ = nullptr;
    }
#endif
    std::lock_guard<std::mutex> lock(mix_mutex_);
#if defined(HAMSTERBALL_HAS_OPENMPT)
    music_module_.reset();
    music_scratch_left_.clear();
    music_scratch_right_.clear();
#endif
    voices_.fill(Voice{});
    sfx_cache_.clear();
    roll_sound_ = nullptr;
    roll_cursor_ = 0.0;
    rolling_volume_ = 0.0f;
    rolling_pitch_ = 1.0f;
    device_open_ = false;
    music_loaded_ = false;
    music_playing_ = false;
    current_music_name_.clear();
    current_music_order_ = -1;
    has_synced_phase_ = false;
    last_synced_race_index_ = -1;
}

void AudioEngine::set_muted(bool muted) {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    muted_ = muted;
}

void AudioEngine::set_paused(bool paused) {
    {
        std::lock_guard<std::mutex> lock(mix_mutex_);
        paused_ = paused;
    }
#if defined(HAMSTERBALL_HAS_SDL3)
    if (stream_ != nullptr) {
        if (paused) {
            SDL_PauseAudioStreamDevice(stream_);
        } else {
            SDL_ResumeAudioStreamDevice(stream_);
        }
    }
#endif
}

void AudioEngine::set_sfx_volume(float vol) {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    sfx_volume_ = std::clamp(vol, 0.0f, 1.0f);
}

void AudioEngine::set_music_volume(float vol) {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    music_volume_ = std::clamp(vol, 0.0f, 1.0f);
}

void AudioEngine::set_listener(const hb::math::Vec3& pos, const hb::math::Vec3& right_axis) {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    listener_pos_ = pos;
    listener_right_ = right_axis.normalized({1.0f, 0.0f, 0.0f});
}

float AudioEngine::calculate_distance_attenuation(const hb::math::Vec3& sound_pos,
                                                  const hb::math::Vec3& listener_pos,
                                                  float min_rolloff,
                                                  float max_rolloff) noexcept {
    const float dist = (sound_pos - listener_pos).length();
    if (dist <= min_rolloff) {
        return 1.0f;
    }
    if (dist >= max_rolloff) {
        return 0.0f;
    }
    const float range = (max_rolloff > min_rolloff) ? (max_rolloff - min_rolloff) : 1.0f;
    return std::clamp(1.0f - (dist - min_rolloff) / range, 0.0f, 1.0f);
}

bool AudioEngine::preload_sfx(const std::string& key) {
    if (config_.sounds_dir.empty() || key.empty()) {
        return false;
    }
    const std::string upper_key = to_upper(key);
    {
        std::lock_guard<std::mutex> lock(mix_mutex_);
        if (sfx_cache_.find(upper_key) != sfx_cache_.end()) {
            return true;
        }
    }

    const std::string filename = (key.size() >= 4 && to_lower(key.substr(key.size() - 4)) == ".ogg")
                                     ? key
                                     : (key + ".ogg");
    const std::string path = resolve_file_ci(config_.sounds_dir, filename);

    PcmSound pcm;
    std::string derr;
    if (!OggDecoder::decode_file(path, pcm, derr)) {
        return false;
    }
    resample_to_target_rate(pcm, kOutputSampleRate);

    std::lock_guard<std::mutex> lock(mix_mutex_);
    auto [it, inserted] = sfx_cache_.emplace(upper_key, std::move(pcm));
    (void)inserted;
    if (upper_key == "ROLL") {
        roll_sound_ = &it->second;
    }
    return true;
}

void AudioEngine::preload_core_sfx() {
    const char* kCoreSfx[] = {
        "Collide", "Roll", "BallBreak", "Bumper",
        "DropIn", "Popout", "PipeBump1", "PipeBump2", "PipeBump3",
        "GlueStuck", "Whistle", "Fwing", "Bing", "ting",
        "BonusPop", "Unlock", "Shrink", "Grow", "Whoosh",
        "bubble1", "popup", "Clink", "tweet", "Zoopdown",
    };
    for (const char* name : kCoreSfx) {
        preload_sfx(name);
    }
}

void AudioEngine::enqueue_voice_locked(const PcmSound* sound, float gain_l, float gain_r, float pitch) {
    if (sound == nullptr || !sound->valid()) {
        return;
    }
    const float clamped_pitch = std::clamp(pitch, 0.25f, 3.0f);
    for (auto& v : voices_) {
        if (!v.active) {
            v = Voice{true, sound, 0.0, clamped_pitch, gain_l, gain_r};
            return;
        }
    }
    // Circular overwrite when pool is full (matches Sound_GetNextChannel).
    voices_[next_voice_slot_] = Voice{true, sound, 0.0, clamped_pitch, gain_l, gain_r};
    next_voice_slot_ = (next_voice_slot_ + 1) % kMaxSfxVoices;
}

bool AudioEngine::play_sfx_2d(const std::string& key, float gain, float pitch) {
    if (key.empty() || gain <= 0.001f) {
        return false;
    }
    const std::string upper_key = to_upper(key);
    {
        std::lock_guard<std::mutex> lock(mix_mutex_);
        auto it = sfx_cache_.find(upper_key);
        if (it != sfx_cache_.end()) {
            const float g = std::clamp(gain, 0.0f, 2.0f);
            enqueue_voice_locked(&it->second, g, g, pitch);
            return true;
        }
    }
    if (!preload_sfx(key)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mix_mutex_);
    auto it = sfx_cache_.find(upper_key);
    if (it == sfx_cache_.end()) {
        return false;
    }
    const float g = std::clamp(gain, 0.0f, 2.0f);
    enqueue_voice_locked(&it->second, g, g, pitch);
    return true;
}

bool AudioEngine::play_sfx_3d(const std::string& key,
                              const hb::math::Vec3& pos,
                              float gain,
                              float pitch) {
    hb::math::Vec3 lpos;
    hb::math::Vec3 lright;
    {
        std::lock_guard<std::mutex> lock(mix_mutex_);
        lpos = listener_pos_;
        lright = listener_right_;
    }
    const float atten = calculate_distance_attenuation(pos, lpos, config_.min_rolloff, config_.max_rolloff);
    if (atten <= 0.001f) {
        return false;
    }
    const hb::math::Vec3 delta = pos - lpos;
    const float dist = delta.length();
    float pan = 0.0f;
    if (dist > 1.0f) {
        pan = std::clamp(delta.dot(lright) / std::max(dist, 120.0f), -0.8f, 0.8f);
    }
    const float gain_l = std::clamp(gain * atten * (1.0f - std::max(0.0f, pan)), 0.0f, 2.0f);
    const float gain_r = std::clamp(gain * atten * (1.0f + std::min(0.0f, pan)), 0.0f, 2.0f);

    const std::string upper_key = to_upper(key);
    {
        std::lock_guard<std::mutex> lock(mix_mutex_);
        auto it = sfx_cache_.find(upper_key);
        if (it != sfx_cache_.end()) {
            enqueue_voice_locked(&it->second, gain_l, gain_r, pitch);
            return true;
        }
    }
    if (!preload_sfx(key)) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mix_mutex_);
    auto it = sfx_cache_.find(upper_key);
    if (it == sfx_cache_.end()) {
        return false;
    }
    enqueue_voice_locked(&it->second, gain_l, gain_r, pitch);
    return true;
}

void AudioEngine::play_ui_click() {
    play_sfx_2d("Clink", 0.55f, 1.0f);
}

void AudioEngine::update_ball_rolling(float speed_units_per_tick, bool on_ground, bool active) {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    if (!active || !on_ground || speed_units_per_tick < 0.15f) {
        rolling_volume_ *= 0.72f;
        if (rolling_volume_ < 0.004f) {
            rolling_volume_ = 0.0f;
        }
        return;
    }
    const float norm = std::clamp(speed_units_per_tick / 5.0f, 0.0f, 1.0f);
    const float target_vol = norm * 0.58f;
    const float target_pitch = 0.68f + norm * 0.82f;
    rolling_volume_ += (target_vol - rolling_volume_) * 0.35f;
    rolling_pitch_ += (target_pitch - rolling_pitch_) * 0.35f;
}

bool AudioEngine::play_music(std::string_view track_name, float speed_scale) {
    const auto order_opt = jukebox_.find_order(track_name);
    const int32_t order = order_opt.value_or(0);

    std::lock_guard<std::mutex> lock(mix_mutex_);
    current_music_name_ = std::string(track_name);
    current_music_order_ = order;
    music_speed_ = std::clamp(speed_scale, 0.25f, 4.0f);
    music_playing_ = true;

#if defined(HAMSTERBALL_HAS_OPENMPT)
    if (music_module_ != nullptr) {
        try {
            const int32_t num_orders = music_module_->get_num_orders();
            const int32_t safe_order = (num_orders > 0) ? std::clamp(order, 0, num_orders - 1) : 0;
            music_module_->set_position_order_row(safe_order, 0);
            music_module_->ctl_set_floatingpoint("play.tempo_factor", static_cast<double>(music_speed_));
        } catch (const std::exception&) {
            // Keep logical state valid even if an exotic order fails to seek.
        }
        return true;
    }
#endif
    return order_opt.has_value();
}

void AudioEngine::set_music_speed(float speed_scale) {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    music_speed_ = std::clamp(speed_scale, 0.25f, 4.0f);
#if defined(HAMSTERBALL_HAS_OPENMPT)
    if (music_module_ != nullptr) {
        try {
            music_module_->ctl_set_floatingpoint("play.tempo_factor", static_cast<double>(music_speed_));
        } catch (const std::exception&) {
        }
    }
#endif
}

void AudioEngine::stop_music() {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    music_playing_ = false;
    current_music_name_.clear();
    current_music_order_ = -1;
}

void AudioEngine::sync_race_phase(hb::game::RacePhase phase, const hb::game::RaceDefinition& race) {
    const bool phase_changed = (!has_synced_phase_ || phase != last_synced_phase_);
    const bool race_changed = (race.index != last_synced_race_index_);

    if (!phase_changed && !race_changed) {
        return;
    }

    const auto prev_phase = last_synced_phase_;
    has_synced_phase_ = true;
    last_synced_phase_ = phase;
    last_synced_race_index_ = race.index;

    switch (phase) {
        case hb::game::RacePhase::LevelSelect:
            play_music(JukeboxCatalog::menu_track_name(), 1.0f);
            break;

        case hb::game::RacePhase::Countdown:
        case hb::game::RacePhase::Racing:
            // Avoid restarting the race track on Countdown -> Racing transition.
            if (race_changed || (prev_phase != hb::game::RacePhase::Countdown &&
                                 prev_phase != hb::game::RacePhase::Racing)) {
                play_music(jukebox_.track_for_race(race, false), 1.0f);
            }
            break;

        case hb::game::RacePhase::GoalReached:
            play_music(JukeboxCatalog::goal_track_name(), 1.0f);
            break;

        case hb::game::RacePhase::TimeUp:
            play_music(JukeboxCatalog::game_over_track_name(), 1.0f);
            break;
    }
}

void AudioEngine::process_game_events(const std::vector<hb::game::GameEvent>& events) {
    for (const auto& ev : events) {
        switch (ev.kind) {
            case hb::game::GameEvent::Kind::CountdownReady:
                play_sfx_2d("ting", 0.70f, 0.90f);
                break;
            case hb::game::GameEvent::Kind::CountdownSet:
                play_sfx_2d("ting", 0.75f, 1.05f);
                break;
            case hb::game::GameEvent::Kind::CountdownGo:
                play_sfx_2d("Whistle", 0.85f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::GoalReached:
                play_sfx_2d("Unlock", 0.90f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::TimeUp:
                play_sfx_2d("Zoopdown", 0.85f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::LimitFall:
                play_sfx_2d("Whoosh", 0.80f, 0.95f);
                break;
            case hb::game::GameEvent::Kind::CheckpointSet:
                play_sfx_2d("Bing", 0.75f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::JumpPad:
                play_sfx_3d("Fwing", ev.position, 0.90f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::SpeedPad:
                play_sfx_3d("Whoosh", ev.position, 0.85f, 1.25f);
                break;
            case hb::game::GameEvent::Kind::BumperHit:
                play_sfx_3d("Bumper", ev.position, 0.95f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::NoDizzyGranted:
                play_sfx_2d("popup", 0.55f, 1.15f);
                break;
            case hb::game::GameEvent::Kind::TarpitTrapped:
                play_sfx_3d("GlueStuck", ev.position, 0.85f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::WaterSplash:
                play_sfx_3d("bubble1", ev.position, 0.75f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::Dizzy:
                play_sfx_2d("tweet", 0.85f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::Shatter:
                play_sfx_3d("BallBreak", ev.position, 0.95f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::Respawn:
                play_sfx_2d("popup", 0.65f, 0.90f);
                break;
            case hb::game::GameEvent::Kind::ScoreAwarded:
                play_sfx_2d("BonusPop", 0.80f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::WallBounce:
                play_sfx_3d("Collide", ev.position, 0.75f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::PipeDropIn:
                play_sfx_3d("DropIn", ev.position, 0.90f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::PipePopOut:
                play_sfx_3d("Popout", ev.position, 0.90f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::PipeBonk: {
                static constexpr const char* kPipeBumps[3] = {"PipeBump1", "PipeBump2", "PipeBump3"};
                const char* chosen = kPipeBumps[pipe_bonk_counter_ % 3U];
                ++pipe_bonk_counter_;
                play_sfx_3d(chosen, ev.position, 0.85f, 1.0f);
                break;
            }
            case hb::game::GameEvent::Kind::Shrink:
                play_sfx_2d("Shrink", 0.85f, 1.0f);
                break;
            case hb::game::GameEvent::Kind::Grow:
                play_sfx_2d("Grow", 0.85f, 1.0f);
                break;
        }
    }
}

void AudioEngine::sample_sound_linear(const PcmSound& sound,
                                      double frame_pos,
                                      float& out_l,
                                      float& out_r) noexcept {
    const size_t frames = sound.frame_count();
    if (frames == 0) {
        out_l = 0.0f;
        out_r = 0.0f;
        return;
    }
    const size_t i0 = std::min(static_cast<size_t>(frame_pos), frames - 1);
    const size_t i1 = std::min(i0 + 1, frames - 1);
    const float frac = static_cast<float>(frame_pos - static_cast<double>(i0));

    if (sound.channels == 1) {
        const float s = sound.samples[i0] + (sound.samples[i1] - sound.samples[i0]) * frac;
        out_l = s;
        out_r = s;
    } else {
        const size_t ch = static_cast<size_t>(sound.channels);
        const float l0 = sound.samples[i0 * ch];
        const float r0 = sound.samples[i0 * ch + 1];
        const float l1 = sound.samples[i1 * ch];
        const float r1 = sound.samples[i1 * ch + 1];
        out_l = l0 + (l1 - l0) * frac;
        out_r = r0 + (r1 - r0) * frac;
    }
}

void AudioEngine::mix_frames(float* out_stereo, size_t frames) {
    if (out_stereo == nullptr || frames == 0) {
        return;
    }
    std::fill_n(out_stereo, frames * 2U, 0.0f);

    std::lock_guard<std::mutex> lock(mix_mutex_);
    if (muted_ || paused_) {
        return;
    }

    // 1. Background tracker music (Music.mo3 via libopenmpt)
#if defined(HAMSTERBALL_HAS_OPENMPT)
    if (music_playing_ && music_module_ != nullptr && music_volume_ > 0.001f) {
        if (music_scratch_left_.size() < frames) {
            music_scratch_left_.resize(frames);
            music_scratch_right_.resize(frames);
        }
        const size_t rendered = music_module_->read(
            kOutputSampleRate, frames, music_scratch_left_.data(), music_scratch_right_.data());
        for (size_t i = 0; i < rendered; ++i) {
            out_stereo[i * 2U] += music_scratch_left_[i] * music_volume_;
            out_stereo[i * 2U + 1U] += music_scratch_right_[i] * music_volume_;
        }
    }
#endif

    // 2. Continuous looping Roll SFX
    if (roll_sound_ != nullptr && roll_sound_->valid() &&
        rolling_volume_ > 0.004f && sfx_volume_ > 0.001f) {
        const size_t rframes = roll_sound_->frame_count();
        const float gain = rolling_volume_ * sfx_volume_;
        for (size_t i = 0; i < frames; ++i) {
            float l = 0.0f;
            float r = 0.0f;
            sample_sound_linear(*roll_sound_, roll_cursor_, l, r);
            out_stereo[i * 2U] += l * gain;
            out_stereo[i * 2U + 1U] += r * gain;
            roll_cursor_ += static_cast<double>(rolling_pitch_);
            while (roll_cursor_ >= static_cast<double>(rframes)) {
                roll_cursor_ -= static_cast<double>(rframes);
            }
        }
    }

    // 3. One-shot SFX voices
    if (sfx_volume_ > 0.001f) {
        for (auto& v : voices_) {
            if (!v.active || v.sound == nullptr || !v.sound->valid()) {
                continue;
            }
            const size_t vframes = v.sound->frame_count();
            for (size_t i = 0; i < frames; ++i) {
                if (v.cursor >= static_cast<double>(vframes)) {
                    v.active = false;
                    break;
                }
                float l = 0.0f;
                float r = 0.0f;
                sample_sound_linear(*v.sound, v.cursor, l, r);
                out_stereo[i * 2U] += l * v.gain_l * sfx_volume_;
                out_stereo[i * 2U + 1U] += r * v.gain_r * sfx_volume_;
                v.cursor += static_cast<double>(v.pitch);
            }
            if (v.cursor >= static_cast<double>(vframes)) {
                v.active = false;
            }
        }
    }

    // 4. Gentle limiter / clamp to [-1, 1]
    const size_t total = frames * 2U;
    for (size_t i = 0; i < total; ++i) {
        out_stereo[i] = std::clamp(out_stereo[i], -1.0f, 1.0f);
    }
}

#if defined(HAMSTERBALL_HAS_SDL3)
void SDLCALL AudioEngine::sdl_audio_callback(void* userdata,
                                             SDL_AudioStream* stream,
                                             int additional_amount,
                                             int /*total_amount*/) {
    if (userdata == nullptr || stream == nullptr || additional_amount <= 0) {
        return;
    }
    auto* engine = static_cast<AudioEngine*>(userdata);
    constexpr size_t kFrameBytes = static_cast<size_t>(kOutputChannels) * sizeof(float);
    size_t remaining_frames = static_cast<size_t>(additional_amount) / kFrameBytes;
    if (remaining_frames == 0) {
        return;
    }

    constexpr size_t kChunkFrames = 512;
    float chunk[kChunkFrames * kOutputChannels];
    while (remaining_frames > 0) {
        const size_t count = std::min(remaining_frames, kChunkFrames);
        engine->mix_frames(chunk, count);
        SDL_PutAudioStreamData(stream, chunk, static_cast<int>(count * kFrameBytes));
        remaining_frames -= count;
    }
}
#endif

size_t AudioEngine::loaded_sfx_count() const {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    return sfx_cache_.size();
}

size_t AudioEngine::active_voice_count() const {
    std::lock_guard<std::mutex> lock(mix_mutex_);
    size_t n = 0;
    for (const auto& v : voices_) {
        if (v.active) {
            ++n;
        }
    }
    return n;
}

}  // namespace hb::audio
