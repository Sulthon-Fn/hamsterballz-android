#include "render/BitmapFont.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>

namespace hb::render {

namespace {

std::string to_lower_ascii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string find_dir_ci(const std::string& base, const std::string& name) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path direct = fs::path(base) / name;
    if (fs::exists(direct, ec) && fs::is_directory(direct, ec)) {
        return direct.string();
    }
    const std::string needle = to_lower_ascii(name);
    if (fs::exists(base, ec) && fs::is_directory(base, ec)) {
        for (const auto& entry : fs::directory_iterator(base, ec)) {
            if (entry.is_directory(ec) &&
                to_lower_ascii(entry.path().filename().string()) == needle) {
                return entry.path().string();
            }
        }
    }
    return {};
}

std::string find_file_ci(const std::string& dir, const std::string& name) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path direct = fs::path(dir) / name;
    if (fs::exists(direct, ec) && fs::is_regular_file(direct, ec)) {
        return direct.string();
    }
    const std::string needle = to_lower_ascii(name);
    if (fs::exists(dir, ec) && fs::is_directory(dir, ec)) {
        for (const auto& entry : fs::directory_iterator(dir, ec)) {
            if (entry.is_regular_file(ec) &&
                to_lower_ascii(entry.path().filename().string()) == needle) {
                return entry.path().string();
            }
        }
    }
    return {};
}

float round_up_pow2(float value, float min_val) {
    float p = min_val;
    while (p < value && p < 4096.0f) {
        p *= 2.0f;
    }
    return p;
}

}  // namespace

bool BitmapFont::load(const std::string& fonts_dir,
                      const std::string& font_folder_name,
                      TextureCache& tex_cache,
                      std::string& error_out) {
    valid_ = false;
    pages_.clear();
    data_ = {};
    base_atlas_width_ = 256.0f;
    base_atlas_height_ = 256.0f;

    if (fonts_dir.empty()) {
        error_out = "fonts_dir is empty";
        return false;
    }

    const std::string font_dir = find_dir_ci(fonts_dir, font_folder_name);
    if (font_dir.empty()) {
        error_out = "Font folder not found: " + font_folder_name;
        return false;
    }

    const std::string desc_path = find_file_ci(font_dir, "font.description");
    if (desc_path.empty()) {
        error_out = "font.description missing in " + font_dir;
        return false;
    }

    const auto parsed = hb::core::BitmapFontLoader::load_from_file(desc_path);
    if (!parsed.ok) {
        error_out = parsed.error;
        return false;
    }

    // Derive original atlas resolution from glyph metrics (Hamsterball ships 256x256 atlases).
    float max_x = 0.0f;
    float max_y = 0.0f;
    for (const auto& g : parsed.font.glyphs) {
        if (!g.valid) {
            continue;
        }
        max_x = std::max(max_x, g.atlas_x + g.atlas_w + 1.0f);
        max_y = std::max(max_y, g.atlas_y + g.atlas_h + 1.0f);
    }
    base_atlas_width_ = round_up_pow2(max_x, 256.0f);
    base_atlas_height_ = round_up_pow2(max_y, 256.0f);

    // Optional HD font atlas override directory: TexturesHD/Fonts/<FontFolder>/Data<p>.png
    std::string hd_font_dir;
    if (!tex_cache.hd_dir().empty()) {
        const std::string hd_fonts_root = find_dir_ci(tex_cache.hd_dir(), "Fonts");
        if (!hd_fonts_root.empty()) {
            hd_font_dir = find_dir_ci(hd_fonts_root, font_folder_name);
        }
    }

    std::vector<TextureEntry> loaded_pages;
    loaded_pages.reserve(static_cast<size_t>(parsed.font.page_count));
    for (int32_t p = 0; p < parsed.font.page_count; ++p) {
        const std::string atlas_name = "Data" + std::to_string(p) + ".png";
        std::string atlas_path;
        if (!hd_font_dir.empty()) {
            atlas_path = find_file_ci(hd_font_dir, atlas_name);
        }
        if (atlas_path.empty()) {
            atlas_path = find_file_ci(font_dir, atlas_name);
        }
        if (atlas_path.empty()) {
            error_out = "Font atlas missing: " + font_dir + "/" + atlas_name;
            return false;
        }
        const TextureEntry entry = tex_cache.load_absolute_path(atlas_path, true);
        if (entry.id == 0 || entry.id == tex_cache.white_texture()) {
            error_out = "Failed loading font atlas texture: " + atlas_path;
            return false;
        }
        loaded_pages.push_back(entry);
    }

    data_ = parsed.font;
    pages_ = std::move(loaded_pages);
    valid_ = true;
    return true;
}

const TextureEntry* BitmapFont::page_texture(int32_t page_index) const noexcept {
    if (page_index < 0 || static_cast<size_t>(page_index) >= pages_.size()) {
        return nullptr;
    }
    return &pages_[static_cast<size_t>(page_index)];
}

bool BitmapFont::compute_glyph_uv(const hb::core::BitmapGlyph& g,
                                  float& u0,
                                  float& v0,
                                  float& u1,
                                  float& v1) const noexcept {
    const TextureEntry* page = page_texture(g.page_index);
    if (page == nullptr || g.atlas_w <= 0.0f || g.atlas_h <= 0.0f) {
        return false;
    }
    const float tw = static_cast<float>(std::max(page->width, 1));
    const float th = static_cast<float>(std::max(page->height, 1));
    const float scale_x = tw / std::max(base_atlas_width_, 1.0f);
    const float scale_y = th / std::max(base_atlas_height_, 1.0f);
    const float gw = g.atlas_w + 1.0f;
    const float gh = g.atlas_h + 1.0f;
    u0 = (g.atlas_x * scale_x) / tw;
    v0 = (g.atlas_y * scale_y) / th;
    u1 = ((g.atlas_x + gw) * scale_x) / tw;
    v1 = ((g.atlas_y + gh) * scale_y) / th;
    return true;
}

}  // namespace hb::render
