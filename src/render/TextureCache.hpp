#pragma once

#include "render/GlApi.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>

namespace hb::render {

enum class TextureUsage : uint8_t {
    WorldRepeat = 0,
    WorldClamp = 1,
    UiSprite = 2,
    BackdropSky = 3,
};

struct TextureEntry {
    GLuint id = 0;
    int width = 0;
    int height = 0;
    bool has_alpha = false;
    bool has_transparent_pixels = false;
};

/**
 * Cross-platform OpenGL ES 3.0 texture cache supporting .jpg, .png, and .bmp
 * via SDL_LoadFile + stb_image (case-insensitive filename resolution for Linux/Android).
 */
class TextureCache {
public:
    bool init(const GlApi& gl,
              const std::string& textures_dir,
              const std::string& hd_override_dir = "");
    void shutdown();

    [[nodiscard]] GLuint get_or_load(const std::string& bare_filename,
                                     TextureUsage usage = TextureUsage::WorldRepeat);
    [[nodiscard]] TextureEntry get_entry(const std::string& bare_filename,
                                         TextureUsage usage = TextureUsage::WorldRepeat);
    [[nodiscard]] TextureEntry load_absolute_path(const std::string& full_path,
                                                  bool clamp_to_edge = true);
    [[nodiscard]] GLuint white_texture() const { return white_tex_; }
    [[nodiscard]] size_t loaded_count() const { return cache_.size(); }
    [[nodiscard]] size_t missing_count() const { return missing_count_; }
    [[nodiscard]] size_t hd_override_count() const { return hd_override_count_; }
    [[nodiscard]] float max_anisotropy() const { return max_anisotropy_; }
    [[nodiscard]] const std::string& hd_dir() const { return hd_override_dir_; }

private:
    void build_directory_index();
    void detect_anisotropy();
    [[nodiscard]] std::string resolve_texture_path(const std::string& base,
                                                   const std::string& key,
                                                   bool& out_is_hd) const;
    [[nodiscard]] GLuint create_rgba_texture(int width,
                                             int height,
                                             const unsigned char* rgba,
                                             GLint wrap_s,
                                             GLint wrap_t,
                                             bool generate_mips,
                                             bool enable_aniso);

    const GlApi* gl_ = nullptr;
    std::string textures_dir_;
    std::string hd_override_dir_;
    GLuint white_tex_ = 0;
    float max_anisotropy_ = 1.0f;
    size_t missing_count_ = 0;
    size_t hd_override_count_ = 0;
    std::unordered_map<std::string, std::string> dir_index_;
    std::unordered_map<std::string, std::string> hd_dir_index_;
    std::unordered_map<std::string, std::string> hd_stem_index_;
    std::unordered_map<std::string, TextureEntry> cache_;
};

}  // namespace hb::render
