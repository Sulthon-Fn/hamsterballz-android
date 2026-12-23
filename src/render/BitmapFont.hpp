#pragma once

#include "core/BitmapFontData.hpp"
#include "render/TextureCache.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace hb::render {

/**
 * GPU-backed Hamsterball bitmap font (font.description + Data0..DataN.png atlases).
 */
class BitmapFont {
public:
    /**
     * Resolves font_folder_name case-insensitively inside fonts_dir, parses
     * font.description via BinaryReader, and loads Data0.png..Data{N-1}.png.
     */
    [[nodiscard]] bool load(const std::string& fonts_dir,
                            const std::string& font_folder_name,
                            TextureCache& tex_cache,
                            std::string& error_out);

    [[nodiscard]] bool valid() const noexcept { return valid_; }
    [[nodiscard]] const hb::core::BitmapFontData& data() const noexcept { return data_; }
    [[nodiscard]] const TextureEntry* page_texture(int32_t page_index) const noexcept;
    [[nodiscard]] float base_atlas_width() const noexcept { return base_atlas_width_; }
    [[nodiscard]] float base_atlas_height() const noexcept { return base_atlas_height_; }

    /**
     * Computes normalized UV coordinates for a glyph using the actual loaded page texture
     * dimensions so upscaled HD font atlases (e.g. 512x512 / 1024x1024 in TexturesHD/)
     * stay aligned with the original font.description coordinates.
     */
    [[nodiscard]] bool compute_glyph_uv(const hb::core::BitmapGlyph& g,
                                        float& u0,
                                        float& v0,
                                        float& u1,
                                        float& v1) const noexcept;

private:
    bool valid_ = false;
    hb::core::BitmapFontData data_{};
    float base_atlas_width_ = 256.0f;
    float base_atlas_height_ = 256.0f;
    std::vector<TextureEntry> pages_;
};

}  // namespace hb::render
