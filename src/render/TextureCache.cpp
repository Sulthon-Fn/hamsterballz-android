#include "render/TextureCache.hpp"
#include "render/VisualProfile.hpp"

#include <SDL3/SDL_error.h>
#include <SDL3/SDL_iostream.h>
#include <SDL3/SDL_log.h>
#include <SDL3/SDL_stdinc.h>

#include <algorithm>
#include <cctype>
#include <cstring>
#include <filesystem>

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#endif
#define STB_IMAGE_IMPLEMENTATION
#define STBI_NO_STDIO
#include "third_party/stb_image.h"
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

namespace hb::render {

namespace {

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string extract_basename(const std::string& path) {
    const size_t pos = path.find_last_of("/\\");
    return (pos == std::string::npos) ? path : path.substr(pos + 1);
}

std::string extract_stem(const std::string& filename) {
    const size_t dot = filename.find_last_of('.');
    return (dot == std::string::npos) ? filename : filename.substr(0, dot);
}

int hd_ext_priority(const std::string& lower_filename) {
    if (lower_filename.size() >= 4 && lower_filename.compare(lower_filename.size() - 4, 4, ".png") == 0) {
        return 3;
    }
    if (lower_filename.size() >= 4 && lower_filename.compare(lower_filename.size() - 4, 4, ".jpg") == 0) {
        return 2;
    }
    if (lower_filename.size() >= 5 && lower_filename.compare(lower_filename.size() - 5, 5, ".jpeg") == 0) {
        return 2;
    }
    if (lower_filename.size() >= 4 && lower_filename.compare(lower_filename.size() - 4, 4, ".bmp") == 0) {
        return 1;
    }
    return 0;
}

std::string find_sibling_dir_ci(const std::string& dir, const std::string& sibling_name) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path parent = fs::path(dir).parent_path();
    if (parent.empty() || !fs::exists(parent, ec) || !fs::is_directory(parent, ec)) {
        return {};
    }
    const fs::path direct = parent / sibling_name;
    if (fs::exists(direct, ec) && fs::is_directory(direct, ec)) {
        return direct.string();
    }
    const std::string needle = to_lower(sibling_name);
    for (const auto& entry : fs::directory_iterator(parent, ec)) {
        if (entry.is_directory(ec) && to_lower(entry.path().filename().string()) == needle) {
            return entry.path().string();
        }
    }
    return {};
}

constexpr GLenum kGlTextureMaxAnisotropyExt = 0x84FE;
constexpr GLenum kGlMaxTextureMaxAnisotropyExt = 0x84FF;
constexpr GLenum kGlNumExtensions = 0x821D;
constexpr GLint kGlMirroredRepeat = 0x8370;

const char* usage_cache_prefix(TextureUsage usage) noexcept {
    switch (usage) {
        case TextureUsage::WorldRepeat: return "rep:";
        case TextureUsage::WorldClamp:  return "clp:";
        case TextureUsage::UiSprite:    return "ui:";
        case TextureUsage::BackdropSky: return "sky:";
    }
    return "rep:";
}

}  // namespace

bool TextureCache::init(const GlApi& gl,
                        const std::string& textures_dir,
                        const std::string& hd_override_dir) {
    gl_ = &gl;
    textures_dir_ = textures_dir;
    hd_override_dir_ = hd_override_dir;
    if (hd_override_dir_.empty() && !textures_dir_.empty()) {
        hd_override_dir_ = find_sibling_dir_ci(textures_dir_, "TexturesHD");
    }
    missing_count_ = 0;
    hd_override_count_ = 0;
    max_anisotropy_ = 1.0f;

    // Match Direct3D 8 top-left UV origin (row 0 = top, SPEC_M1.md §2.3).
    stbi_set_flip_vertically_on_load(0);

    detect_anisotropy();
    build_directory_index();

    const unsigned char white_pixel[4] = {255, 255, 255, 255};
    white_tex_ = create_rgba_texture(1, 1, white_pixel, GL_REPEAT, GL_REPEAT, false, false);
    return white_tex_ != 0;
}

void TextureCache::detect_anisotropy() {
    max_anisotropy_ = 1.0f;
    if (gl_ == nullptr || gl_->GetString == nullptr || gl_->GetFloatv == nullptr) {
        return;
    }

    bool has_ext = false;
    while (gl_->GetError() != GL_NO_ERROR) {}

    const auto* ext_raw = reinterpret_cast<const char*>(gl_->GetString(GL_EXTENSIONS));
    if (ext_raw != nullptr) {
        if (std::strstr(ext_raw, "GL_EXT_texture_filter_anisotropic") != nullptr ||
            std::strstr(ext_raw, "GL_ARB_texture_filter_anisotropic") != nullptr) {
            has_ext = true;
        }
    }
    while (gl_->GetError() != GL_NO_ERROR) {}

    // Core OpenGL / GLES 3.0 fallback via glGetStringi(GL_EXTENSIONS, i).
    if (!has_ext && gl_->GetIntegerv != nullptr && gl_->GetStringi != nullptr) {
        GLint num_ext = 0;
        gl_->GetIntegerv(kGlNumExtensions, &num_ext);
        if (gl_->GetError() == GL_NO_ERROR && num_ext > 0) {
            for (GLint i = 0; i < num_ext; ++i) {
                const auto* e = reinterpret_cast<const char*>(
                    gl_->GetStringi(GL_EXTENSIONS, static_cast<GLuint>(i)));
                if (e != nullptr &&
                    (std::strcmp(e, "GL_EXT_texture_filter_anisotropic") == 0 ||
                     std::strcmp(e, "GL_ARB_texture_filter_anisotropic") == 0)) {
                    has_ext = true;
                    break;
                }
            }
        }
        while (gl_->GetError() != GL_NO_ERROR) {}
    }

    if (!has_ext) {
        SDL_Log("[TextureCache] Anisotropic filtering extension unavailable (using trilinear mipmaps)");
        return;
    }
    GLfloat max_val = 1.0f;
    gl_->GetFloatv(kGlMaxTextureMaxAnisotropyExt, &max_val);
    if (gl_->GetError() != GL_NO_ERROR) {
        max_anisotropy_ = 1.0f;
        return;
    }
    max_anisotropy_ = std::clamp(static_cast<float>(max_val), 1.0f, 8.0f);
    SDL_Log("[TextureCache] Anisotropic filtering enabled: %.1fx (HW max %.1fx)",
            static_cast<double>(max_anisotropy_), static_cast<double>(max_val));
}

void TextureCache::shutdown() {
    if (gl_ != nullptr) {
        for (const auto& [key, entry] : cache_) {
            if (entry.id != 0 && entry.id != white_tex_) {
                gl_->DeleteTextures(1, &entry.id);
            }
        }
        if (white_tex_ != 0) {
            gl_->DeleteTextures(1, &white_tex_);
            white_tex_ = 0;
        }
    }
    cache_.clear();
    dir_index_.clear();
    hd_dir_index_.clear();
    hd_stem_index_.clear();
    gl_ = nullptr;
}

void TextureCache::build_directory_index() {
    dir_index_.clear();
    hd_dir_index_.clear();
    hd_stem_index_.clear();
    namespace fs = std::filesystem;
    std::error_code ec;

    const fs::path root(textures_dir_);
    if (!textures_dir_.empty() && fs::exists(root, ec) && fs::is_directory(root, ec)) {
        for (const auto& entry : fs::directory_iterator(root, ec)) {
            if (entry.is_regular_file(ec)) {
                const std::string fname = entry.path().filename().string();
                dir_index_[to_lower(fname)] = entry.path().string();
            }
        }
    }

    const fs::path hd_root(hd_override_dir_);
    if (!hd_override_dir_.empty() && fs::exists(hd_root, ec) && fs::is_directory(hd_root, ec)) {
        std::unordered_map<std::string, int> stem_prio;
        for (const auto& entry : fs::directory_iterator(hd_root, ec)) {
            if (!entry.is_regular_file(ec)) {
                continue;
            }
            const std::string fname = entry.path().filename().string();
            const std::string low = to_lower(fname);
            hd_dir_index_[low] = entry.path().string();

            const std::string stem = to_lower(extract_stem(fname));
            const int prio = hd_ext_priority(low);
            const auto prev_it = stem_prio.find(stem);
            if (prev_it == stem_prio.end() || prio > prev_it->second) {
                stem_prio[stem] = prio;
                hd_stem_index_[stem] = entry.path().string();
            }
        }
        SDL_Log("[TextureCache] TexturesHD override active: '%s' (%llu files indexed)",
                hd_override_dir_.c_str(),
                static_cast<unsigned long long>(hd_dir_index_.size()));
    }
}

std::string TextureCache::resolve_texture_path(const std::string& base,
                                               const std::string& key,
                                               bool& out_is_hd) const {
    out_is_hd = false;
    if (!hd_dir_index_.empty()) {
        if (const auto it = hd_dir_index_.find(key); it != hd_dir_index_.end()) {
            out_is_hd = true;
            return it->second;
        }
        const std::string stem_key = to_lower(extract_stem(base));
        if (const auto it = hd_stem_index_.find(stem_key); it != hd_stem_index_.end()) {
            out_is_hd = true;
            return it->second;
        }
    }
    if (const auto idx_it = dir_index_.find(key); idx_it != dir_index_.end()) {
        return idx_it->second;
    }
    if (!textures_dir_.empty()) {
        return textures_dir_ + "/" + base;
    }
    return base;
}

GLuint TextureCache::create_rgba_texture(int width,
                                         int height,
                                         const unsigned char* rgba,
                                         GLint wrap_s,
                                         GLint wrap_t,
                                         bool generate_mips,
                                         bool enable_aniso) {
    if (gl_ == nullptr || width <= 0 || height <= 0 || rgba == nullptr) {
        return 0;
    }

    GLuint tex_id = 0;
    gl_->GenTextures(1, &tex_id);
    if (tex_id == 0) {
        return 0;
    }

    gl_->BindTexture(GL_TEXTURE_2D, tex_id);
    gl_->PixelStorei(GL_UNPACK_ALIGNMENT, 1);
    gl_->TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0,
                    GL_RGBA, GL_UNSIGNED_BYTE, rgba);

    gl_->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap_s);
    gl_->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap_t);
    gl_->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    if (generate_mips && (width > 1 || height > 1)) {
        gl_->GenerateMipmap(GL_TEXTURE_2D);
        gl_->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        if (enable_aniso && max_anisotropy_ > 1.0f && gl_->TexParameterf != nullptr) {
            gl_->TexParameterf(GL_TEXTURE_2D, kGlTextureMaxAnisotropyExt, max_anisotropy_);
        }
    } else {
        gl_->TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    }

    gl_->BindTexture(GL_TEXTURE_2D, 0);
    return tex_id;
}

GLuint TextureCache::get_or_load(const std::string& bare_filename, TextureUsage usage) {
    return get_entry(bare_filename, usage).id;
}

TextureEntry TextureCache::get_entry(const std::string& bare_filename, TextureUsage usage) {
    if (gl_ == nullptr || bare_filename.empty()) {
        return TextureEntry{white_tex_, 1, 1, false};
    }

    const std::string base = extract_basename(bare_filename);
    const std::string file_key = to_lower(base);
    const std::string cache_key = std::string(usage_cache_prefix(usage)) + file_key;

    if (const auto it = cache_.find(cache_key); it != cache_.end()) {
        return it->second;
    }

    bool is_hd = false;
    const std::string resolved_path = resolve_texture_path(base, file_key, is_hd);

    size_t file_size = 0;
    void* raw = SDL_LoadFile(resolved_path.c_str(), &file_size);
    if (raw == nullptr || file_size == 0) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "[TextureCache] Failed to load '%s' (resolved '%s'): %s",
                    bare_filename.c_str(), resolved_path.c_str(), SDL_GetError());
        if (raw != nullptr) {
            SDL_free(raw);
        }
        ++missing_count_;
        const TextureEntry fallback{white_tex_, 1, 1, false};
        cache_[cache_key] = fallback;
        return fallback;
    }

    // stb_image natively supports JPEG (.jpg), PNG (.png), and BMP (.bmp).
    int w = 0;
    int h = 0;
    int channels = 0;
    unsigned char* pixels = stbi_load_from_memory(
        static_cast<const stbi_uc*>(raw), static_cast<int>(file_size), &w, &h, &channels, 4);
    SDL_free(raw);

    if (pixels == nullptr) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "[TextureCache] stb_image decode failed for '%s': %s",
                    resolved_path.c_str(), stbi_failure_reason());
        ++missing_count_;
        const TextureEntry fallback{white_tex_, 1, 1, false};
        cache_[cache_key] = fallback;
        return fallback;
    }

    GLint wrap_s = GL_REPEAT;
    GLint wrap_t = GL_REPEAT;
    bool generate_mips = true;
    bool enable_aniso = true;
    switch (usage) {
        case TextureUsage::WorldRepeat:
            wrap_s = GL_REPEAT;
            wrap_t = GL_REPEAT;
            generate_mips = true;
            enable_aniso = true;
            break;
        case TextureUsage::WorldClamp:
            wrap_s = GL_CLAMP_TO_EDGE;
            wrap_t = GL_CLAMP_TO_EDGE;
            generate_mips = true;
            enable_aniso = true;
            break;
        case TextureUsage::UiSprite:
            wrap_s = GL_CLAMP_TO_EDGE;
            wrap_t = GL_CLAMP_TO_EDGE;
            generate_mips = false;
            enable_aniso = false;
            break;
        case TextureUsage::BackdropSky:
            wrap_s = kGlMirroredRepeat;
            wrap_t = GL_CLAMP_TO_EDGE;
            generate_mips = true;
            enable_aniso = false;
            break;
    }

    const bool has_alpha_channel = (channels == 4);
    bool has_transparent_pixels = false;
    if (has_alpha_channel && w > 0 && h > 0) {
        const size_t pixel_count = static_cast<size_t>(w) * static_cast<size_t>(h);
        for (size_t i = 0; i < pixel_count; ++i) {
            if (pixels[i * 4U + 3U] < 245U) {
                has_transparent_pixels = true;
                break;
            }
        }
    }

    GLuint tex_id = 0;
    if (usage == TextureUsage::WorldRepeat &&
        should_nearest_expand_pattern(base, w, h, is_hd)) {
        int exp_w = 0;
        int exp_h = 0;
        const std::vector<uint8_t> expanded =
            expand_pattern_nearest_rgba(pixels, w, h, 256, exp_w, exp_h);
        if (!expanded.empty()) {
            tex_id = create_rgba_texture(exp_w, exp_h, expanded.data(),
                                         wrap_s, wrap_t, generate_mips, enable_aniso);
        }
    }
    if (tex_id == 0) {
        tex_id = create_rgba_texture(w, h, pixels, wrap_s, wrap_t, generate_mips, enable_aniso);
    }
    stbi_image_free(pixels);

    if (tex_id == 0) {
        ++missing_count_;
        const TextureEntry fallback{white_tex_, 1, 1, false, false};
        cache_[cache_key] = fallback;
        return fallback;
    }

    if (is_hd) {
        ++hd_override_count_;
    }
    const TextureEntry entry{tex_id, w, h, has_alpha_channel, has_transparent_pixels};
    cache_[cache_key] = entry;
    return entry;
}

TextureEntry TextureCache::load_absolute_path(const std::string& full_path, bool clamp_to_edge) {
    if (gl_ == nullptr || full_path.empty()) {
        return TextureEntry{white_tex_, 1, 1, false};
    }

    const std::string key = std::string("abs:") + to_lower(full_path);
    if (const auto it = cache_.find(key); it != cache_.end()) {
        return it->second;
    }

    size_t file_size = 0;
    void* raw = SDL_LoadFile(full_path.c_str(), &file_size);
    if (raw == nullptr || file_size == 0) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "[TextureCache] Failed to load absolute texture '%s': %s",
                    full_path.c_str(), SDL_GetError());
        if (raw != nullptr) {
            SDL_free(raw);
        }
        ++missing_count_;
        const TextureEntry fallback{white_tex_, 1, 1, false};
        cache_[key] = fallback;
        return fallback;
    }

    int w = 0;
    int h = 0;
    int channels = 0;
    unsigned char* pixels = stbi_load_from_memory(
        static_cast<const stbi_uc*>(raw), static_cast<int>(file_size), &w, &h, &channels, 4);
    SDL_free(raw);

    if (pixels == nullptr) {
        SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                    "[TextureCache] stb_image decode failed for '%s': %s",
                    full_path.c_str(), stbi_failure_reason());
        ++missing_count_;
        const TextureEntry fallback{white_tex_, 1, 1, false};
        cache_[key] = fallback;
        return fallback;
    }

    const bool has_alpha_channel = (channels == 4);
    bool has_transparent_pixels = false;
    if (has_alpha_channel && w > 0 && h > 0) {
        const size_t pixel_count = static_cast<size_t>(w) * static_cast<size_t>(h);
        for (size_t i = 0; i < pixel_count; ++i) {
            if (pixels[i * 4U + 3U] < 245U) {
                has_transparent_pixels = true;
                break;
            }
        }
    }

    // No mipmaps on 2D bitmap fonts/UI sprites to keep glyphs razor-sharp with zero bleed.
    const GLint wrap_mode = clamp_to_edge ? GL_CLAMP_TO_EDGE : GL_REPEAT;
    const GLuint tex_id = create_rgba_texture(w, h, pixels, wrap_mode, wrap_mode, false, false);
    stbi_image_free(pixels);

    if (tex_id == 0) {
        ++missing_count_;
        const TextureEntry fallback{white_tex_, 1, 1, false, false};
        cache_[key] = fallback;
        return fallback;
    }

    const TextureEntry entry{tex_id, w, h, has_alpha_channel, has_transparent_pixels};
    cache_[key] = entry;
    return entry;
}

}  // namespace hb::render
