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

}  // namespace

bool BitmapFont::load(const std::string& fonts_dir,
                      const std::string& font_folder_name,
                      TextureCache& tex_cache,
                      std::string& error_out) {
    valid_ = false;
    pages_.clear();
    data_ = {};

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

    std::vector<TextureEntry> loaded_pages;
    loaded_pages.reserve(static_cast<size_t>(parsed.font.page_count));
    for (int32_t p = 0; p < parsed.font.page_count; ++p) {
        const std::string atlas_name = "Data" + std::to_string(p) + ".png";
        const std::string atlas_path = find_file_ci(font_dir, atlas_name);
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

}  // namespace hb::render
