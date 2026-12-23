#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace hb::game {

struct TagNode {
    /** Trimmed uppercase tag name (e.g. "BEGINNERRACE", "WEASEL", "SONG"). */
    std::string name;
    /** Trimmed inner body between <TAG> and </TAG>. */
    std::string body;
};

/**
 * Lightweight parser for Hamsterball's non-standard multi-root pseudo-XML files
 * (RaceData.xml, Jukebox.xml), matching MWParser_ReadTag semantics:
 *   - No single root element required.
 *   - Case-insensitive tag matching.
 *   - Tolerates inline "* comment *" text between/after tags.
 */
class TagParser {
public:
    /** Parses sequential top-level <TAG>...</TAG> blocks from raw text. */
    [[nodiscard]] static std::vector<TagNode> parse_tags(std::string_view input);

    /** Finds first child tag matching tag_name_upper (case-insensitive) and returns its body. */
    [[nodiscard]] static std::optional<std::string> find_child_value(
        const std::vector<TagNode>& children,
        std::string_view tag_name_upper);

    /** Strips inline "* ... *" comment spans used in Jukebox.xml and similar configs. */
    [[nodiscard]] static std::string strip_star_comments(std::string_view text);

    /** Loads a text file using SDL_LoadFile when SDL3 is enabled, otherwise std::ifstream. */
    [[nodiscard]] static bool load_text_file(const std::string& path,
                                             std::string& out_text,
                                             std::string& error_out);
};

}  // namespace hb::game
