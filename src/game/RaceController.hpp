#pragma once

#include "game/EventDispatcher.hpp"
#include "game/RaceData.hpp"
#include "math/MathTypes.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace hb::game {

class DynamicWorld;

enum class RacePhase : uint8_t {
    LevelSelect = 0,
    Countdown,
    Racing,
    GoalReached,
    TimeUp,
};

/** Immutable snapshot passed to HudRenderer each frame. */
struct RaceHudSnapshot {
    RacePhase phase = RacePhase::LevelSelect;
    RaceMode mode = RaceMode::OpenTimeTrial;
    bool count_up_timer = true;
    float gold_sec = 0.0f;
    float silver_sec = 0.0f;
    float bronze_sec = 0.0f;
    float no_rank_after_sec = 120.0f;
    int32_t race_index = 0;
    std::string race_name;
    int32_t countdown_ticks = 0;   // 300..1 (Ready: 300..201, Set: 200..101, Go: 100..1)
    int32_t go_banner_ticks = 0;   // brief "GO!" fade after Racing starts
    int32_t remaining_ticks = 0;   // counts down from time_pool_ticks()
    int32_t elapsed_ticks = 0;     // counts up during Racing
    int32_t score = 0;
    Medal awarded_medal = Medal::None;
    int32_t best_time_ticks = 0;   // 0 if race not finished yet this session
    bool is_dizzy = false;
    bool is_stunned = false;
    bool is_in_tarpit = false;
    bool is_sweating = false;
    std::string active_checkpoint;
    std::string banner_text;
    int32_t banner_ticks = 0;
};

/**
 * Deterministic 100 Hz race state machine (SPEC_M3.md §2.2):
 *   LevelSelect -> Countdown -> Racing -> (Dizzy/Shatter/Respawn) -> GoalReached | TimeUp
 */
class RaceController {
public:
    static constexpr int32_t kCountdownDurationTicks = 300;  // 3.0 s @ 100 Hz
    static constexpr int32_t kGoBannerTicks = 60;            // 0.6 s
    static constexpr int32_t kStatusBannerTicks = 90;        // 0.9 s
    static constexpr size_t kMaxTrackedRaces = 32;

    void open_level_select();
    void set_mode(RaceMode mode);
    void set_rule_config(const RaceRuleConfig& cfg);

    void start_race(const RaceDefinition& race,
                    const hb::math::Vec3& spawn_pos,
                    hb::physics::BallState& ball,
                    bool skip_countdown = false);

    void retry_race(hb::physics::BallState& ball);

    /**
     * Executes a single fixed 100 Hz race tick (dt = 0.01s).
     * Emits high-level GameEvents into out_events if non-null.
     */
    void step_fixed(hb::physics::BallState& ball,
                    const hb::physics::CollisionWorld& world,
                    const hb::math::Vec3& input_dir,
                    float input_mag,
                    std::vector<GameEvent>* out_events = nullptr,
                    DynamicWorld* dynamic_world = nullptr);

    [[nodiscard]] RaceHudSnapshot hud_snapshot(const hb::physics::BallState& ball) const;

    [[nodiscard]] RacePhase phase() const noexcept { return phase_; }
    [[nodiscard]] RaceMode mode() const noexcept { return mode_; }
    [[nodiscard]] const RaceRuleConfig& rules() const noexcept { return rules_; }
    [[nodiscard]] const RaceDefinition& current_race() const noexcept { return current_race_; }
    [[nodiscard]] const hb::math::Vec3& spawn_pos() const noexcept { return spawn_pos_; }
    [[nodiscard]] int32_t remaining_ticks() const noexcept { return remaining_ticks_; }
    [[nodiscard]] int32_t elapsed_ticks() const noexcept { return elapsed_ticks_; }
    [[nodiscard]] int32_t countdown_ticks() const noexcept { return countdown_ticks_; }
    [[nodiscard]] Medal awarded_medal() const noexcept { return awarded_medal_; }
    [[nodiscard]] int32_t best_time_ticks(int32_t race_index) const noexcept;
    [[nodiscard]] Medal best_medal(int32_t race_index) const noexcept;

private:
    void set_banner(std::string text, int32_t ticks = kStatusBannerTicks);
    void record_finish(int32_t race_index, int32_t elapsed, Medal medal);

    RacePhase phase_ = RacePhase::LevelSelect;
    RaceMode mode_ = RaceMode::OpenTimeTrial;
    RaceRuleConfig rules_{};
    bool has_custom_rules_ = false;
    RaceDefinition current_race_{};
    hb::math::Vec3 spawn_pos_{0.0f, 50.0f, 0.0f};

    int32_t countdown_ticks_ = 0;
    int32_t go_banner_ticks_ = 0;
    int32_t remaining_ticks_ = 6000;
    int32_t elapsed_ticks_ = 0;
    Medal awarded_medal_ = Medal::None;

    std::string banner_text_;
    int32_t banner_ticks_ = 0;

    std::array<int32_t, kMaxTrackedRaces> best_times_{};
    std::array<Medal, kMaxTrackedRaces> best_medals_{};
    std::vector<hb::physics::PhysicsEvent> scratch_phys_events_;
    std::vector<hb::physics::DynamicColliderInstance> scratch_dynamic_colliders_;
    std::vector<GameEvent> scratch_game_events_;
};

}  // namespace hb::game
