#include "game/RaceData.hpp"

#include "game/TagParser.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>

namespace hb::game {

namespace {

std::string to_upper(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(c))));
    }
    return out;
}

std::string extract_basename_no_ext(std::string_view path) {
    const size_t slash = path.find_last_of("/\\");
    const std::string_view base = (slash == std::string_view::npos) ? path : path.substr(slash + 1);
    const size_t dot = base.find_last_of('.');
    const std::string_view stem = (dot == std::string_view::npos) ? base : base.substr(0, dot);
    return to_upper(stem);
}

bool parse_float_str(const std::string& raw, float& out_val) {
    char* end_ptr = nullptr;
    const float v = std::strtof(raw.c_str(), &end_ptr);
    if (end_ptr == raw.c_str() || !std::isfinite(v)) {
        return false;
    }
    out_val = v;
    return true;
}

}  // namespace

const char* race_mode_name(RaceMode mode) noexcept {
    switch (mode) {
        case RaceMode::OpenTimeTrial:
            return "OPEN TIME TRIAL";
        case RaceMode::ClassicCountdown:
            return "CLASSIC COUNTDOWN";
    }
    return "OPEN TIME TRIAL";
}

const char* medal_name(Medal medal) noexcept {
    switch (medal) {
        case Medal::Bronze:
            return "BRONZE";
        case Medal::Silver:
            return "SILVER";
        case Medal::Gold:
            return "GOLD";
        case Medal::GoldenWeasel:
            return "GOLDEN WEASEL";
        case Medal::None:
        default:
            return "NO RANK";
    }
}

int32_t RaceDefinition::time_pool_ticks() const noexcept {
    return std::max<int32_t>(100, static_cast<int32_t>(std::lround(time_pool_sec * 100.0f)));
}

Medal RaceDefinition::evaluate_medal(float elapsed_seconds) const noexcept {
    constexpr float kEps = 1e-4f;
    if (elapsed_seconds <= weasel_sec + kEps) {
        return Medal::GoldenWeasel;
    }
    if (elapsed_seconds <= gold_sec + kEps) {
        return Medal::Gold;
    }
    if (elapsed_seconds <= silver_sec + kEps) {
        return Medal::Silver;
    }
    if (elapsed_seconds <= bronze_sec + kEps) {
        return Medal::Bronze;
    }
    return Medal::None;
}

RaceRuleConfig RaceRuleConfig::for_race(const RaceDefinition& race, RaceMode mode) noexcept {
    RaceRuleConfig cfg;
    cfg.mode = mode;
    cfg.weasel_sec = race.weasel_sec;
    cfg.gold_sec = race.gold_sec;
    cfg.silver_sec = race.silver_sec;
    cfg.bronze_sec = race.bronze_sec;
    cfg.no_rank_after_sec = 120.0f;
    if (mode == RaceMode::ClassicCountdown) {
        cfg.eliminate_on_time_up = true;
        cfg.count_up_timer = false;
    } else {
        cfg.eliminate_on_time_up = false;
        cfg.count_up_timer = true;
    }
    return cfg;
}

Medal RaceRuleConfig::evaluate_medal(float elapsed_seconds) const noexcept {
    constexpr float kEps = 1e-4f;
    if (no_rank_after_sec > 0.0f && elapsed_seconds > no_rank_after_sec + kEps) {
        return Medal::None;
    }
    if (elapsed_seconds <= weasel_sec + kEps) {
        return Medal::GoldenWeasel;
    }
    if (elapsed_seconds <= gold_sec + kEps) {
        return Medal::Gold;
    }
    if (elapsed_seconds <= silver_sec + kEps) {
        return Medal::Silver;
    }
    if (elapsed_seconds <= bronze_sec + kEps) {
        return Medal::Bronze;
    }
    return Medal::None;
}

RaceCatalog RaceCatalog::built_in_defaults() {
    RaceCatalog cat;
    cat.races_ = {
        {0,  "BEGINNERRACE",     "Warm-up Race",      "Level1.MESHWORLD",          "Hamster Nation",   "Tourney-Beginner.png",     60.0f, 47.0f,  6.6f,  7.6f, 10.3f,  15.0f, 2.57f},
        {1,  "CASCADERACE",      "Beginner Race",     "LevelCascade.MESHWORLD",    "Cascade Race",     "Tourney-Cascade.png",      50.0f, 25.0f, 15.9f, 17.5f, 24.5f,  30.3f, 0.64f},
        {2,  "INTERMEDIATERACE", "Intermediate Race", "Level2.MESHWORLD",          "Gerbil Groove",    "Tourney-Intermediate.png", 45.0f, 35.0f, 23.0f, 26.5f, 35.2f,  46.7f, 0.00f},
        {3,  "DIZZYRACE",        "Dizzy Race",        "Level3.MESHWORLD",          "Dizzy!",           "Tourney-Dizzy.png",        40.0f, 35.0f, 37.2f, 41.4f, 48.0f,  58.8f, 0.88f},
        {4,  "TOWERRACE",        "Tower Race",        "Level4.MESHWORLD",          "Happy Rush",       "Tourney-Tower.png",        35.0f, 35.0f, 36.5f, 40.0f, 47.8f,  59.2f, 0.03f},
        {5,  "UPRACE",           "Up Race",           "LevelUp.MESHWORLD",         "Up Race",          "Tourney-Up.png",           30.0f, 25.0f, 29.7f, 32.0f, 35.1f,  40.8f, 0.33f},
        {6,  "NEONRACE",         "Neon Race",         "LevelDark.MESHWORLD",       "Neon Theme",       "Tourney-Neon.png",         30.0f, 25.0f, 37.7f, 46.0f, 55.3f,  65.8f, 0.00f},
        {7,  "EXPERTRACE",       "Expert Race",       "Level5.MESHWORLD",          "Fight!",           "Tourney-Expert.png",       30.0f, 20.0f, 34.0f, 39.5f, 48.0f,  61.2f, 0.00f},
        {8,  "ODDRACE",          "Odd Race",          "Level6.MESHWORLD",          "Ninja Hamster",    "Tourney-Odd.png",          30.0f, 20.0f, 44.6f, 48.0f, 61.8f,  80.7f, 1.28f},
        {9,  "TOOBRACE",         "Toob Race",         "Level8.MESHWORLD",          "Rodenthood",       "Tourney-Toob.png",         25.0f, 20.0f, 42.3f, 45.2f, 53.5f,  60.6f, 0.13f},
        {10, "WOBBLYRACE",       "Wobbly Race",       "Level7.MESHWORLD",          "Hamster Chase",    "Tourney-Wobbly.png",       25.0f, 20.0f, 37.0f, 44.0f, 52.1f,  63.8f, 0.00f},
        {11, "GLASSRACE",        "Glass Race",        "LevelGlass.MESHWORLD",      "Glass Theme",      "Tourney-Glass.png",        25.0f, 10.0f, 36.0f, 43.5f, 52.1f,  65.0f, 0.71f},
        {12, "SKYRACE",          "Sky Race",          "Level9.MESHWORLD",          "Bucky Break",      "Tourney-Sky.png",          25.0f,  5.0f, 40.0f, 46.0f, 53.5f,  60.0f, 0.44f},
        {13, "MASTERRACE",       "Master Race",       "Level10.MESHWORLD",         "Master Theme",     "Tourney-Master.png",       55.0f,  2.0f, 65.0f, 73.4f, 88.8f, 112.4f, 0.00f},
        {14, "IMPOSSIBLERACE",   "Impossible Race",   "LevelImpossible.MESHWORLD", "Impossible Theme", "Tourney-Impossible.png",   50.0f,  2.0f, 44.0f, 60.0f, 80.3f, 100.4f, 0.50f},
    };
    return cat;
}

bool RaceCatalog::parse_from_string(std::string_view xml_text,
                                    RaceCatalog& out_catalog,
                                    std::string& error_out) {
    RaceCatalog cat = built_in_defaults();
    const std::string cleaned = TagParser::strip_star_comments(xml_text);
    const std::vector<TagNode> top_tags = TagParser::parse_tags(cleaned);

    int matched_races = 0;
    for (const auto& node : top_tags) {
        auto it = std::find_if(cat.races_.begin(), cat.races_.end(),
                               [&](const RaceDefinition& r) { return r.xml_tag == node.name; });
        if (it == cat.races_.end()) {
            continue;
        }

        const std::vector<TagNode> children = TagParser::parse_tags(node.body);
        auto read_field = [&](std::string_view key, float& dst) {
            if (const auto val = TagParser::find_child_value(children, key)) {
                float parsed = 0.0f;
                if (parse_float_str(*val, parsed)) {
                    dst = parsed;
                }
            }
        };

        read_field("TIME", it->time_pool_sec);
        read_field("PAR", it->par_sec);
        read_field("WEASEL", it->weasel_sec);
        read_field("GOLD", it->gold_sec);
        read_field("SILVER", it->silver_sec);
        read_field("BRONZE", it->bronze_sec);
        read_field("CAM", it->cam_angle_rad);
        ++matched_races;
    }

    if (matched_races == 0) {
        error_out = "No recognized race blocks found in RaceData.xml";
        return false;
    }

    out_catalog = std::move(cat);
    return true;
}

bool RaceCatalog::load_from_file(const std::string& path,
                                 RaceCatalog& out_catalog,
                                 std::string& error_out) {
    std::string text;
    if (!TagParser::load_text_file(path, text, error_out)) {
        return false;
    }
    return parse_from_string(text, out_catalog, error_out);
}

const RaceDefinition* RaceCatalog::at(size_t index) const noexcept {
    if (index >= races_.size()) {
        return nullptr;
    }
    return &races_[index];
}

const RaceDefinition* RaceCatalog::find_by_tag(std::string_view tag) const {
    const std::string upper = to_upper(tag);
    for (const auto& r : races_) {
        if (r.xml_tag == upper) {
            return &r;
        }
    }
    return nullptr;
}

const RaceDefinition* RaceCatalog::find_by_level_file(std::string_view level_filename) const {
    const std::string needle = extract_basename_no_ext(level_filename);
    for (const auto& r : races_) {
        if (extract_basename_no_ext(r.level_file) == needle) {
            return &r;
        }
    }
    return nullptr;
}

const RaceDefinition* RaceCatalog::find_by_index_or_tag(std::string_view query) const {
    if (query.empty()) {
        return nullptr;
    }

    // 1-based numeric index ("1".."15")
    const bool all_digits = std::all_of(query.begin(), query.end(), [](char c) {
        return std::isdigit(static_cast<unsigned char>(c)) != 0;
    });
    if (all_digits) {
        const std::string qstr(query);
        const int idx1 = std::atoi(qstr.c_str());
        if (idx1 >= 1 && static_cast<size_t>(idx1) <= races_.size()) {
            return &races_[static_cast<size_t>(idx1 - 1)];
        }
    }

    if (const auto* by_tag = find_by_tag(query)) {
        return by_tag;
    }
    if (const auto* by_file = find_by_level_file(query)) {
        return by_file;
    }

    const std::string upper = to_upper(query);
    for (const auto& r : races_) {
        if (to_upper(r.display_name).find(upper) != std::string::npos ||
            r.xml_tag.find(upper) != std::string::npos) {
            return &r;
        }
    }
    return nullptr;
}

}  // namespace hb::game
