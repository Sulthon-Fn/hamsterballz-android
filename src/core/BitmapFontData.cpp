#include "core/BitmapFontData.hpp"

#include "core/BinaryReader.hpp"

#if defined(HAMSTERBALL_HAS_SDL3)
#include <SDL3/SDL_error.h>
#include <SDL3/SDL_iostream.h>
#include <SDL3/SDL_stdinc.h>
#endif

#include <algorithm>
#include <cmath>
#include <fstream>
#include <vector>

namespace hb::core {

namespace {

constexpr int32_t kMaxPageCount = 64;
constexpr int32_t kMaxGlyphCount = 256;
constexpr size_t kHeaderBytes = 8;
constexpr size_t kGlyphRecordBytes = 33;

}  // namespace

const BitmapGlyph* BitmapFontData::find_glyph(uint8_t ch) const noexcept {
    const BitmapGlyph& g = glyphs[ch];
    return g.valid ? &g : nullptr;
}

float BitmapFontData::measure_text(std::string_view text, float scale) const noexcept {
    float max_width = 0.0f;
    float cur_width = 0.0f;

    for (char raw_ch : text) {
        if (raw_ch == '\n') {
            max_width = std::max(max_width, cur_width);
            cur_width = 0.0f;
            continue;
        }
        const uint8_t ch = static_cast<uint8_t>(raw_ch);
        if (ch == 0x20) {
            cur_width += static_cast<float>(space_advance) * scale;
            continue;
        }
        if (const BitmapGlyph* g = find_glyph(ch)) {
            cur_width += static_cast<float>(g->x_advance) * scale;
        }
    }
    return std::max(max_width, cur_width);
}

BitmapFontLoadResult BitmapFontLoader::load_from_memory(std::span<const uint8_t> data) {
    BitmapFontLoadResult res;

    if (data.size() < kHeaderBytes) {
        res.error = "font.description too small (minimum 8-byte header)";
        return res;
    }

    BinaryReader reader(data);
    int32_t page_count = 0;
    int32_t glyph_count = 0;
    if (!reader.read_i32(page_count) || !reader.read_i32(glyph_count)) {
        res.error = "Failed reading font.description header: " + reader.last_error();
        return res;
    }

    if (page_count <= 0 || page_count > kMaxPageCount) {
        res.error = "Invalid font.description page_count: " + std::to_string(page_count);
        return res;
    }
    if (glyph_count < 0 || glyph_count > kMaxGlyphCount) {
        res.error = "Invalid font.description glyph_count: " + std::to_string(glyph_count);
        return res;
    }

    const size_t expected_size = kHeaderBytes + static_cast<size_t>(glyph_count) * kGlyphRecordBytes;
    if (data.size() != expected_size) {
        res.error = "font.description size mismatch: expected " + std::to_string(expected_size) +
                    " bytes, got " + std::to_string(data.size());
        return res;
    }

    BitmapFontData font;
    font.page_count = page_count;
    font.glyph_count = glyph_count;

    bool has_explicit_space = false;
    int32_t explicit_space_advance = 0;

    for (int32_t i = 0; i < glyph_count; ++i) {
        BitmapGlyph g;
        if (!reader.read_u8(g.char_code) ||
            !reader.read_i32(g.page_index) ||
            !reader.read_f32(g.atlas_x) ||
            !reader.read_f32(g.atlas_y) ||
            !reader.read_f32(g.atlas_w) ||
            !reader.read_f32(g.atlas_h) ||
            !reader.read_i32(g.raw_x_advance) ||
            !reader.read_i32(g.x_offset) ||
            !reader.read_i32(g.y_offset)) {
            res.error = "Failed reading glyph #" + std::to_string(i) + ": " + reader.last_error();
            return res;
        }

        if (!std::isfinite(g.atlas_x) || !std::isfinite(g.atlas_y) ||
            !std::isfinite(g.atlas_w) || !std::isfinite(g.atlas_h) ||
            g.atlas_w < 0.0f || g.atlas_h < 0.0f) {
            res.error = "Invalid glyph bounds at index " + std::to_string(i);
            return res;
        }

        if (g.char_code != 0x20 && (g.page_index < 0 || g.page_index >= page_count)) {
            res.error = "Glyph page_index out of range at index " + std::to_string(i);
            return res;
        }

        const int32_t gh = static_cast<int32_t>(g.atlas_h);
        if (gh > font.line_height) {
            font.line_height = gh;
        }

        if (g.char_code == 0x20) {
            // Gadget_AddSpriteSlot (0x456F70): space ignores x_offset (ArialNarrow12Bold has 256).
            has_explicit_space = true;
            explicit_space_advance = g.raw_x_advance;
            g.x_offset = 0;
            g.x_advance = (g.raw_x_advance > 0) ? g.raw_x_advance : 0;
            g.valid = true;
            font.glyphs[0x20] = g;
            continue;
        }

        // Verified '&' (0x26) GDI mnemonic pitfall: raw_x_advance == 0 -> fallback to ceil(w) + 1.
        if (g.raw_x_advance <= 0 && g.atlas_w > 0.0f) {
            g.x_advance = static_cast<int32_t>(std::ceil(g.atlas_w)) + 1;
        } else {
            g.x_advance = g.raw_x_advance;
        }
        g.valid = true;
        font.glyphs[g.char_code] = g;
    }

    if (!reader.eof()) {
        res.error = "font.description trailing bytes after exact glyph table";
        return res;
    }

    if (has_explicit_space && explicit_space_advance > 0) {
        font.space_advance = explicit_space_advance;
    } else {
        font.space_advance = std::max<int32_t>(4, font.line_height / 3);
    }

    res.ok = true;
    res.font = font;
    return res;
}

BitmapFontLoadResult BitmapFontLoader::load_from_file(const std::string& path) {
    BitmapFontLoadResult res;
#if defined(HAMSTERBALL_HAS_SDL3)
    size_t byte_size = 0;
    void* raw = SDL_LoadFile(path.c_str(), &byte_size);
    if (raw == nullptr) {
        res.error = std::string("SDL_LoadFile failed for '") + path + "': " + SDL_GetError();
        return res;
    }
    const auto* bytes = static_cast<const uint8_t*>(raw);
    res = load_from_memory(std::span<const uint8_t>(bytes, byte_size));
    SDL_free(raw);
    return res;
#else
    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        res.error = "Could not open font.description: " + path;
        return res;
    }
    const std::streampos end = ifs.tellg();
    if (end <= 0) {
        res.error = "font.description is empty: " + path;
        return res;
    }
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> buf(static_cast<size_t>(end));
    if (!ifs.read(reinterpret_cast<char*>(buf.data()), end)) {
        res.error = "Failed reading font.description: " + path;
        return res;
    }
    return load_from_memory(buf);
#endif
}

}  // namespace hb::core
