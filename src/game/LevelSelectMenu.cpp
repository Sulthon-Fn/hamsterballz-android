#include "game/LevelSelectMenu.hpp"

#include <algorithm>
#include <cmath>

namespace hb::game {

void LevelSelectMenu::set_races(const std::vector<RaceDefinition>& races) {
    races_ = races;
    selected_index_ = races_.empty() ? 0 : std::clamp(selected_index_, 0, static_cast<int32_t>(races_.size()) - 1);
    scroll_offset_ = std::clamp(scroll_offset_, 0, max_scroll_offset());
    ensure_selection_visible();
}

void LevelSelectMenu::set_selected_index(int32_t index) {
    if (races_.empty()) {
        selected_index_ = 0;
        return;
    }
    selected_index_ = std::clamp(index, 0, static_cast<int32_t>(races_.size()) - 1);
    ensure_selection_visible();
}

void LevelSelectMenu::move_selection(int32_t delta) {
    if (races_.empty()) {
        return;
    }
    const int32_t count = static_cast<int32_t>(races_.size());
    int32_t next = (selected_index_ + delta) % count;
    if (next < 0) {
        next += count;
    }
    selected_index_ = next;
    ensure_selection_visible();
}

void LevelSelectMenu::scroll_by(int32_t delta_rows) {
    scroll_offset_ = std::clamp(scroll_offset_ + delta_rows, 0, max_scroll_offset());
}

int32_t LevelSelectMenu::max_scroll_offset() const noexcept {
    const int32_t count = static_cast<int32_t>(races_.size());
    return std::max<int32_t>(0, count - MenuLayoutMetrics::kVisibleRows);
}

void LevelSelectMenu::ensure_selection_visible() {
    if (selected_index_ < scroll_offset_) {
        scroll_offset_ = selected_index_;
    } else if (selected_index_ >= scroll_offset_ + MenuLayoutMetrics::kVisibleRows) {
        scroll_offset_ = selected_index_ - MenuLayoutMetrics::kVisibleRows + 1;
    }
    scroll_offset_ = std::clamp(scroll_offset_, 0, max_scroll_offset());
}

MenuAction LevelSelectMenu::handle_pointer_tap(float vx, float vy) {
    if (races_.empty()) {
        return MenuAction::None;
    }

    if (MenuLayoutMetrics::kPlayButton.contains(vx, vy)) {
        return MenuAction::StartSelectedRace;
    }

    if (scroll_offset_ > 0 && MenuLayoutMetrics::kScrollUpBtn.contains(vx, vy)) {
        scroll_by(-2);
        return MenuAction::None;
    }
    if (scroll_offset_ < max_scroll_offset() && MenuLayoutMetrics::kScrollDownBtn.contains(vx, vy)) {
        scroll_by(2);
        return MenuAction::None;
    }

    const int32_t count = static_cast<int32_t>(races_.size());
    for (int slot = 0; slot < MenuLayoutMetrics::kVisibleRows; ++slot) {
        const int32_t idx = scroll_offset_ + slot;
        if (idx >= count) {
            break;
        }
        if (MenuLayoutMetrics::row_rect(slot).contains(vx, vy)) {
            if (idx == selected_index_) {
                return MenuAction::StartSelectedRace;
            }
            selected_index_ = idx;
            return MenuAction::SelectionChanged;
        }
    }

    return MenuAction::None;
}

void LevelSelectMenu::handle_pointer_hover(float vx, float vy) {
    hovered_index_ = -1;
    const int32_t count = static_cast<int32_t>(races_.size());
    for (int slot = 0; slot < MenuLayoutMetrics::kVisibleRows; ++slot) {
        const int32_t idx = scroll_offset_ + slot;
        if (idx >= count) {
            break;
        }
        if (MenuLayoutMetrics::row_rect(slot).contains(vx, vy)) {
            hovered_index_ = idx;
            return;
        }
    }
}

void LevelSelectMenu::handle_touch_drag(float delta_vy) {
    drag_accum_vy_ += delta_vy;
    constexpr float kStepPx = MenuLayoutMetrics::kRowHeight;
    while (drag_accum_vy_ <= -kStepPx) {
        scroll_by(1);
        drag_accum_vy_ += kStepPx;
    }
    while (drag_accum_vy_ >= kStepPx) {
        scroll_by(-1);
        drag_accum_vy_ -= kStepPx;
    }
}

MenuAction LevelSelectMenu::hit_test_result_overlay(float vx, float vy, bool show_next) const {
    if (show_next) {
        if (MenuLayoutMetrics::kResultNextButton.contains(vx, vy)) {
            return MenuAction::NextRace;
        }
        if (MenuLayoutMetrics::kResultRetryButton.contains(vx, vy)) {
            return MenuAction::RetryRace;
        }
        if (MenuLayoutMetrics::kResultMenuButton.contains(vx, vy)) {
            return MenuAction::OpenLevelSelect;
        }
    } else {
        if (MenuLayoutMetrics::kTimeUpRetryButton.contains(vx, vy)) {
            return MenuAction::RetryRace;
        }
        if (MenuLayoutMetrics::kTimeUpMenuButton.contains(vx, vy)) {
            return MenuAction::OpenLevelSelect;
        }
    }
    return MenuAction::None;
}

bool LevelSelectMenu::hit_test_in_race_menu_button(float vx, float vy) const {
    return MenuLayoutMetrics::kInRaceMenuButton.contains(vx, vy);
}

const RaceDefinition* LevelSelectMenu::selected_race() const noexcept {
    if (selected_index_ < 0 || static_cast<size_t>(selected_index_) >= races_.size()) {
        return nullptr;
    }
    return &races_[static_cast<size_t>(selected_index_)];
}

}  // namespace hb::game
