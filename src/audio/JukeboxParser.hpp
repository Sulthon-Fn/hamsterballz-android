#pragma once

#include "game/RaceData.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace hb::audio {

struct JukeboxSong {
    std::string name;
    int32_t hex_order = 0;  // Order/pattern index inside Music/Music.mo3
};

/**
 * Parser & lookup catalog for Hamsterball's Jukebox.xml (LoadJukebox 0x0046A4D0).
 * Uses TagParser to handle multi-root pseudo-XML and inline '* ... *' comments.
 */
class JukeboxCatalog {
public:
    /** Returns the 34 authentic songs matching original Jukebox.xml. */
    [[nodiscard]] static JukeboxCatalog built_in_defaults();

    /** Parses <SONG> blocks (<NAME>, <HEX>) case-insensitively, stripping '* ... *' comments. */
    [[nodiscard]] static bool parse_from_string(std::string_view xml_text,
                                                JukeboxCatalog& out_catalog,
                                                std::string& error_out);

    /** Loads and parses Jukebox.xml from disk or Android AssetManager via TagParser. */
    [[nodiscard]] static bool load_from_file(const std::string& path,
                                             JukeboxCatalog& out_catalog,
                                             std::string& error_out);

    [[nodiscard]] const std::vector<JukeboxSong>& songs() const noexcept { return songs_; }
    [[nodiscard]] size_t size() const noexcept { return songs_.size(); }

    [[nodiscard]] const JukeboxSong* find_by_name(std::string_view name) const noexcept;
    [[nodiscard]] std::optional<int32_t> find_order(std::string_view name) const noexcept;

    /** Resolves Jukebox track name for a given race (with optional " - No Intro" variant). */
    [[nodiscard]] std::string track_for_race(const hb::game::RaceDefinition& race,
                                             bool no_intro = false) const;

    [[nodiscard]] static constexpr const char* menu_track_name() noexcept { return "Main Theme"; }
    [[nodiscard]] static constexpr const char* goal_track_name() noexcept { return "Goal!"; }
    [[nodiscard]] static constexpr const char* game_over_track_name() noexcept { return "Game Over"; }
    [[nodiscard]] static constexpr const char* tournament_track_name() noexcept { return "Tournament"; }

private:
    std::vector<JukeboxSong> songs_;
};

}  // namespace hb::audio
