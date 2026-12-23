#include "audio/JukeboxParser.hpp"

#include "game/TagParser.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>

namespace hb::audio {

namespace {

std::string trim_upper(std::string_view raw) {
    size_t start = 0;
    while (start < raw.size() && std::isspace(static_cast<unsigned char>(raw[start])) != 0) {
        ++start;
    }
    size_t end = raw.size();
    while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1])) != 0) {
        --end;
    }
    std::string out;
    out.reserve(end - start);
    for (size_t i = start; i < end; ++i) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(raw[i]))));
    }
    return out;
}

std::string trim_str(std::string_view raw) {
    size_t start = 0;
    while (start < raw.size() && std::isspace(static_cast<unsigned char>(raw[start])) != 0) {
        ++start;
    }
    size_t end = raw.size();
    while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1])) != 0) {
        --end;
    }
    return std::string(raw.substr(start, end - start));
}

int32_t parse_hex_order(const std::string& raw) {
    const std::string cleaned = trim_str(raw);
    if (cleaned.empty()) {
        return 0;
    }
    char* end_ptr = nullptr;
    const long val = std::strtol(cleaned.c_str(), &end_ptr, 16);
    if (end_ptr == cleaned.c_str() || val < 0) {
        return 0;
    }
    return static_cast<int32_t>(val);
}

}  // namespace

JukeboxCatalog JukeboxCatalog::built_in_defaults() {
    JukeboxCatalog cat;
    cat.songs_ = {
        {"Main Theme",                 0x02},
        {"Main Theme - No Intro",      0x03},
        {"Hamster Nation",             0x50},
        {"Hamster Nation - No Intro",  0x50},
        {"Cascade Race",               0x7F},
        {"Cascade Race - No Intro",    0x81},
        {"Gerbil Groove",              0x26},
        {"Gerbil Groove - No Intro",   0x28},
        {"Dizzy!",                     0x47},
        {"Dizzy! - No Intro",          0x47},
        {"Happy Rush",                 0x2F},
        {"Happy Rush - No Intro",      0x2F},
        {"Up Race",                    0x8B},
        {"Up Race - No Intro",         0x8B},
        {"Neon Theme",                 0xA8},
        {"Fight!",                     0x08},
        {"Fight! - No Intro",          0x09},
        {"Ninja Hamster",              0x38},
        {"Ninja Hamster - No Intro",   0x3A},
        {"Rodenthood",                 0x55},
        {"Rodenthood - No Intro",      0x56},
        {"Hamster Chase",              0x19},
        {"Hamster Chase - No Intro",   0x1B},
        {"Bucky Break",                0x5C},
        {"Glass Theme",                0x9F},
        {"Bucky Break - No Intro",     0x5C},
        {"Master Theme",               0x71},
        {"Master Theme - No Intro",    0x71},
        {"Impossible Theme",           0x94},
        {"Game Over",                  0x62},
        {"Tournament",                 0x63},
        {"Goal!",                      0x6B},
        {"High Scores",                0x13},
        {"Loading",                    0x6F},
    };
    return cat;
}

bool JukeboxCatalog::parse_from_string(std::string_view xml_text,
                                       JukeboxCatalog& out_catalog,
                                       std::string& error_out) {
    const std::string cleaned = hb::game::TagParser::strip_star_comments(xml_text);
    const auto top_tags = hb::game::TagParser::parse_tags(cleaned);

    JukeboxCatalog cat;
    for (const auto& node : top_tags) {
        if (node.name != "SONG") {
            continue;
        }
        const auto children = hb::game::TagParser::parse_tags(node.body);
        std::string song_name;
        int32_t hex_order = 0;

        if (const auto name_opt = hb::game::TagParser::find_child_value(children, "NAME")) {
            song_name = trim_str(*name_opt);
        }
        if (const auto hex_opt = hb::game::TagParser::find_child_value(children, "HEX")) {
            hex_order = parse_hex_order(*hex_opt);
        }
        if (!song_name.empty()) {
            cat.songs_.push_back(JukeboxSong{std::move(song_name), hex_order});
        }
    }

    if (cat.songs_.empty()) {
        error_out = "No <SONG> entries found in Jukebox.xml";
        return false;
    }

    out_catalog = std::move(cat);
    return true;
}

bool JukeboxCatalog::load_from_file(const std::string& path,
                                    JukeboxCatalog& out_catalog,
                                    std::string& error_out) {
    std::string text;
    if (!hb::game::TagParser::load_text_file(path, text, error_out)) {
        return false;
    }
    return parse_from_string(text, out_catalog, error_out);
}

const JukeboxSong* JukeboxCatalog::find_by_name(std::string_view name) const noexcept {
    const std::string target = trim_upper(name);
    if (target.empty()) {
        return nullptr;
    }
    for (const auto& s : songs_) {
        if (trim_upper(s.name) == target) {
            return &s;
        }
    }
    return nullptr;
}

std::optional<int32_t> JukeboxCatalog::find_order(std::string_view name) const noexcept {
    if (const auto* s = find_by_name(name)) {
        return s->hex_order;
    }
    return std::nullopt;
}

std::string JukeboxCatalog::track_for_race(const hb::game::RaceDefinition& race,
                                           bool no_intro) const {
    if (!race.jukebox_track.empty()) {
        if (no_intro) {
            const std::string variant = race.jukebox_track + " - No Intro";
            if (const auto* s = find_by_name(variant)) {
                return s->name;
            }
        }
        if (const auto* s = find_by_name(race.jukebox_track)) {
            return s->name;
        }
    }
    return menu_track_name();
}

}  // namespace hb::audio
