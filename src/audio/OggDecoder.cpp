#include "audio/OggDecoder.hpp"

#define STB_VORBIS_HEADER_ONLY
#define STB_VORBIS_NO_STDIO
#include "third_party/stb_vorbis.c"

#if defined(HAMSTERBALL_HAS_SDL3)
#include <SDL3/SDL_iostream.h>
#endif

#include <cstdlib>
#include <fstream>
#include <limits>
#include <vector>

namespace hb::audio {

bool OggDecoder::decode_memory(const uint8_t* data,
                               size_t size,
                               PcmSound& out_sound,
                               std::string& error_out) {
    out_sound = PcmSound{};
    if (data == nullptr || size == 0) {
        error_out = "Empty Ogg Vorbis buffer";
        return false;
    }
    if (size > static_cast<size_t>(std::numeric_limits<int>::max())) {
        error_out = "Ogg Vorbis buffer exceeds stb_vorbis int limit";
        return false;
    }

    int channels = 0;
    int sample_rate = 0;
    short* pcm16 = nullptr;
    const int frames = stb_vorbis_decode_memory(
        data, static_cast<int>(size), &channels, &sample_rate, &pcm16);

    if (frames <= 0 || channels <= 0 || sample_rate <= 0 || pcm16 == nullptr) {
        if (pcm16 != nullptr) {
            std::free(pcm16);
        }
        error_out = "stb_vorbis_decode_memory failed";
        return false;
    }

    const size_t total_samples = static_cast<size_t>(frames) * static_cast<size_t>(channels);
    out_sound.sample_rate = static_cast<int32_t>(sample_rate);
    out_sound.channels = static_cast<int32_t>(channels);
    out_sound.samples.resize(total_samples);

    constexpr float kScale = 1.0f / 32768.0f;
    for (size_t i = 0; i < total_samples; ++i) {
        out_sound.samples[i] = static_cast<float>(pcm16[i]) * kScale;
    }
    std::free(pcm16);
    return true;
}

bool OggDecoder::decode_file(const std::string& path,
                             PcmSound& out_sound,
                             std::string& error_out) {
    if (path.empty()) {
        error_out = "Empty Ogg Vorbis path";
        return false;
    }

#if defined(HAMSTERBALL_HAS_SDL3)
    size_t data_size = 0;
    void* raw = SDL_LoadFile(path.c_str(), &data_size);
    if (raw != nullptr) {
        const bool ok = decode_memory(static_cast<const uint8_t*>(raw), data_size, out_sound, error_out);
        SDL_free(raw);
        return ok;
    }
#endif

    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        error_out = "Could not open Ogg file: " + path;
        return false;
    }
    const std::streampos end_pos = file.tellg();
    if (end_pos <= 0) {
        error_out = "Ogg file is empty: " + path;
        return false;
    }
    std::vector<uint8_t> bytes(static_cast<size_t>(end_pos));
    file.seekg(0, std::ios::beg);
    if (!file.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()))) {
        error_out = "Failed reading Ogg file: " + path;
        return false;
    }
    return decode_memory(bytes.data(), bytes.size(), out_sound, error_out);
}

}  // namespace hb::audio
