#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace hb::core {

struct BitmapGlyph {
    bool valid = false;
    uint8_t char_code = 0;
    int32_t page_index = 0;
    float atlas_x = 0.0f;
    float atlas_y = 0.0f;
    float atlas_w = 0.0f;
    float atlas_h = 0.0f;
    int32_t raw_x_advance = 0;
    /** Effective advance (applies '&' fallback when raw_x_advance <= 0 && atlas_w > 0). */
    int32_t x_advance = 0;
    int32_t x_offset = 0;
    int32_t y_offset = 0;
};

/**
 * Parsed Hamsterball font.description metadata (LoadFont 0x457130, SPEC_M3.md §1.3).
 *
 * Verified exact binary layout (little-endian, 8 + glyph_count * 33 bytes):
 *   Header (8 B): int32 page_count, int32 glyph_count
 *   Glyph (33 B): uint8 char_code, int32 page_index,
 *                 float atlas_x, float atlas_y, float atlas_w, float atlas_h,
 *                 int32 x_advance, int32 x_offset, int32 y_offset
 */
struct BitmapFontData {
    int32_t page_count = 0;
    int32_t glyph_count = 0;
    int32_t line_height = 0;
    int32_t space_advance = 0;
    std::array<BitmapGlyph, 256> glyphs{};

    [[nodiscard]] const BitmapGlyph* find_glyph(uint8_t ch) const noexcept;
    [[nodiscard]] float measure_text(std::string_view text, float scale = 1.0f) const noexcept;
};

struct BitmapFontLoadResult {
    bool ok = false;
    BitmapFontData font;
    std::string error;
};

class BitmapFontLoader {
public:
    [[nodiscard]] static BitmapFontLoadResult load_from_memory(std::span<const uint8_t> data);
    [[nodiscard]] static BitmapFontLoadResult load_from_file(const std::string& path);
};

}  // namespace hb::core
