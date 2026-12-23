#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace hb::audio {

/** Decoded interleaved float32 PCM buffer in range [-1.0, +1.0]. */
struct PcmSound {
    int32_t sample_rate = 0;
    int32_t channels = 0;
    std::vector<float> samples;

    [[nodiscard]] bool valid() const noexcept {
        return sample_rate > 0 && channels > 0 && !samples.empty();
    }
    [[nodiscard]] size_t frame_count() const noexcept {
        return (channels > 0) ? (samples.size() / static_cast<size_t>(channels)) : 0;
    }
};

/**
 * Pure C++20 Ogg Vorbis decoder backed by single-file stb_vorbis.c.
 * Works identically on Desktop, headless CI, and Android ARM64 APK storage.
 */
class OggDecoder {
public:
    [[nodiscard]] static bool decode_memory(const uint8_t* data,
                                            size_t size,
                                            PcmSound& out_sound,
                                            std::string& error_out);

    [[nodiscard]] static bool decode_file(const std::string& path,
                                          PcmSound& out_sound,
                                          std::string& error_out);
};

}  // namespace hb::audio
