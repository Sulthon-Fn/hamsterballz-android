#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace hb::game {

enum class Medal : uint8_t {
    None = 0,
    Bronze = 1,
    Silver = 2,
    Gold = 3,
    GoldenWeasel = 4,
};

enum class RaceMode : uint8_t {
    OpenTimeTrial = 0,     // Default: count-up elapsed timer, never eliminates (no TimeUp)
    ClassicCountdown = 1,  // Original RaceData.xml <TIME> countdown + TimeUp elimination
};

[[nodiscard]] const char* race_mode_name(RaceMode mode) noexcept;

[[nodiscard]] const char* medal_name(Medal medal) noexcept;

struct RaceDefinition {
    int32_t index = 0;  // 0..14 (tournament order)
    std::string xml_tag;
    std::string display_name;
    std::string level_file;
    std::string jukebox_track;
    std::string thumbnail_texture;

    float time_pool_sec = 60.0f;
    float par_sec = 30.0f;
    float weasel_sec = 10.0f;
    float gold_sec = 15.0f;
    float silver_sec = 25.0f;
    float bronze_sec = 40.0f;
    /**
     * Raw <CAM> float parsed from RaceData.xml. In Hamsterball.exe (LoadRaceData 0x0040A120 /
     * Level_InitScene 0x0040B090) this is stored at board+0x299C ("CamStart") as the initial
     * CameraLocus spline parameter t, NOT the orbital camera yaw angle (which is fixed at
     * 135 deg in Board_ctor +0x29BC — see FollowCamera::kDefaultRaceOrbitAngleRad).
     */
    float cam_angle_rad = 0.0f;

    /** Time pool converted to fixed 100 Hz ticks (100 ticks = 1.0 s). */
    [[nodiscard]] int32_t time_pool_ticks() const noexcept;

    /** Evaluates medal earned for elapsed_seconds (lower is better). */
    [[nodiscard]] Medal evaluate_medal(float elapsed_seconds) const noexcept;
};

/**
 * Per-mode race rule configuration separating timer & rank policy from RaceController.
 * Makes adding future modes (Elimination, Arcade, Cup, etc.) clean and data-driven.
 */
struct RaceRuleConfig {
    RaceMode mode = RaceMode::OpenTimeTrial;
    bool eliminate_on_time_up = false;
    bool count_up_timer = true;
    float weasel_sec = 10.0f;
    float gold_sec = 15.0f;
    float silver_sec = 25.0f;
    float bronze_sec = 40.0f;
    float no_rank_after_sec = 120.0f;  // Times above bronze_sec or > no_rank_after_sec => NO RANK

    [[nodiscard]] static RaceRuleConfig for_race(
        const RaceDefinition& race,
        RaceMode mode = RaceMode::OpenTimeTrial) noexcept;
    [[nodiscard]] Medal evaluate_medal(float elapsed_seconds) const noexcept;
};

/**
 * Authoritative catalog of all 15 Hamsterball races, parsed from RaceData.xml
 * with built-in tournament mapping (SPEC_M3.md §1.1).
 */
class RaceCatalog {
public:
    /** Returns default 15-race catalog matching original RaceData.xml values. */
    [[nodiscard]] static RaceCatalog built_in_defaults();

    /**
     * Parses RaceData.xml pseudo-XML text into out_catalog.
     * Matches child tags (<TIME>, <PAR>, <WEASEL>, <GOLD>, <SILVER>, <BRONZE>, <CAM>)
     * strictly by name (case-insensitive) to handle <BEGINNERRACE>'s tag order.
     */
    [[nodiscard]] static bool parse_from_string(std::string_view xml_text,
                                                RaceCatalog& out_catalog,
                                                std::string& error_out);

    /** Loads and parses RaceData.xml from disk or Android AssetManager via TagParser. */
    [[nodiscard]] static bool load_from_file(const std::string& path,
                                             RaceCatalog& out_catalog,
                                             std::string& error_out);

    [[nodiscard]] const std::vector<RaceDefinition>& races() const noexcept { return races_; }
    [[nodiscard]] size_t size() const noexcept { return races_.size(); }
    [[nodiscard]] const RaceDefinition* at(size_t index) const noexcept;
    [[nodiscard]] const RaceDefinition* find_by_tag(std::string_view tag) const;
    [[nodiscard]] const RaceDefinition* find_by_level_file(std::string_view level_filename) const;
    /** Accepts 1-based index ("1".."15"), XML tag, or display-name substring (case-insensitive). */
    [[nodiscard]] const RaceDefinition* find_by_index_or_tag(std::string_view query) const;

private:
    std::vector<RaceDefinition> races_;
};

}  // namespace hb::game
