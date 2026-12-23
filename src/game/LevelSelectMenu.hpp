#pragma once

#include "game/RaceData.hpp"

#include <cstdint>
#include <vector>

namespace hb::game {

struct UiRect {
    float x = 0.0f;
    float y = 0.0f;
    float w = 0.0f;
    float h = 0.0f;

    [[nodiscard]] bool contains(float px, float py) const noexcept {
        return px >= x && px <= x + w && py >= y && py <= y + h;
    }
};

/**
 * Shared 800x600 virtual coordinate metrics used by both hit-testing
 * (LevelSelectMenu) and rendering (HudRenderer) so clicks/taps match visuals 1:1.
 */
struct MenuLayoutMetrics {
    static constexpr float kVirtualWidth = 800.0f;
    static constexpr float kVirtualHeight = 600.0f;

    static constexpr int kVisibleRows = 8;
    static constexpr UiRect kListPanel{36.0f, 108.0f, 386.0f, 444.0f};
    static constexpr float kRowStartY = 122.0f;
    static constexpr float kRowHeight = 46.0f;
    static constexpr float kRowGap = 4.0f;
    static constexpr float kRowX = 50.0f;
    static constexpr float kRowW = 358.0f;

    static constexpr UiRect kScrollUpBtn{360.0f, 110.0f, 46.0f, 18.0f};
    static constexpr UiRect kScrollDownBtn{360.0f, 524.0f, 46.0f, 22.0f};

    static constexpr UiRect kDetailPanel{442.0f, 108.0f, 322.0f, 444.0f};
    static constexpr UiRect kThumbRect{468.0f, 148.0f, 270.0f, 180.0f};
    static constexpr UiRect kPlayButton{476.0f, 474.0f, 254.0f, 58.0f};

    // In-race HUD top-left MENU button (thumb-friendly size, clear of bottom-left analog)
    static constexpr UiRect kInRaceMenuButton{18.0f, 12.0f, 108.0f, 40.0f};

    // Result overlay buttons (GoalReached / TimeUp)
    static constexpr UiRect kResultNextButton{205.0f, 416.0f, 126.0f, 48.0f};
    static constexpr UiRect kResultRetryButton{337.0f, 416.0f, 126.0f, 48.0f};
    static constexpr UiRect kResultMenuButton{469.0f, 416.0f, 126.0f, 48.0f};

    static constexpr UiRect kTimeUpRetryButton{262.0f, 416.0f, 132.0f, 48.0f};
    static constexpr UiRect kTimeUpMenuButton{406.0f, 416.0f, 132.0f, 48.0f};

    [[nodiscard]] static UiRect row_rect(int visible_slot) noexcept {
        return UiRect{
            kRowX,
            kRowStartY + static_cast<float>(visible_slot) * (kRowHeight + kRowGap),
            kRowW,
            kRowHeight,
        };
    }
};

enum class MenuAction : uint8_t {
    None = 0,
    SelectionChanged,
    StartSelectedRace,
    RetryRace,
    NextRace,
    OpenLevelSelect,
};

/**
 * Cross-platform Level Select menu model & hit-tester (Keyboard, Mouse, Gamepad, Android Touch).
 * Touch UX: tap an unselected row to highlight it; tap the already-selected row or PLAY! to start.
 */
class LevelSelectMenu {
public:
    void set_races(const std::vector<RaceDefinition>& races);
    void set_selected_index(int32_t index);
    void move_selection(int32_t delta);
    void scroll_by(int32_t delta_rows);

    [[nodiscard]] MenuAction handle_pointer_tap(float vx, float vy);
    void handle_pointer_hover(float vx, float vy);
    void handle_touch_drag(float delta_vy);

    [[nodiscard]] MenuAction hit_test_result_overlay(float vx, float vy, bool show_next) const;
    [[nodiscard]] bool hit_test_in_race_menu_button(float vx, float vy) const;

    [[nodiscard]] const std::vector<RaceDefinition>& races() const noexcept { return races_; }
    [[nodiscard]] int32_t selected_index() const noexcept { return selected_index_; }
    [[nodiscard]] int32_t hovered_index() const noexcept { return hovered_index_; }
    [[nodiscard]] int32_t scroll_offset() const noexcept { return scroll_offset_; }
    [[nodiscard]] int32_t max_scroll_offset() const noexcept;
    [[nodiscard]] const RaceDefinition* selected_race() const noexcept;

private:
    void ensure_selection_visible();

    std::vector<RaceDefinition> races_;
    int32_t selected_index_ = 0;
    int32_t hovered_index_ = -1;
    int32_t scroll_offset_ = 0;
    float drag_accum_vy_ = 0.0f;
};

}  // namespace hb::game
