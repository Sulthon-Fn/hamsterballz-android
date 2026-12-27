#include "game/RaceController.hpp"
#include "game/DynamicWorld.hpp"

#include <algorithm>

namespace hb::game {

void RaceController::open_level_select() {
    phase_ = RacePhase::LevelSelect;
    countdown_ticks_ = 0;
    go_banner_ticks_ = 0;
    banner_ticks_ = 0;
    banner_text_.clear();
}

void RaceController::set_mode(RaceMode mode) {
    mode_ = mode;
    has_custom_rules_ = false;
    rules_ = RaceRuleConfig::for_race(current_race_, mode_);
}

void RaceController::set_rule_config(const RaceRuleConfig& cfg) {
    mode_ = cfg.mode;
    rules_ = cfg;
    has_custom_rules_ = true;
}

void RaceController::start_race(const RaceDefinition& race,
                                const hb::math::Vec3& spawn_pos,
                                hb::physics::BallState& ball,
                                bool skip_countdown) {
    current_race_ = race;
    if (!has_custom_rules_) {
        rules_ = RaceRuleConfig::for_race(race, mode_);
    }
    spawn_pos_ = spawn_pos;
    remaining_ticks_ = race.time_pool_ticks();
    elapsed_ticks_ = 0;
    awarded_medal_ = Medal::None;
    banner_ticks_ = 0;
    banner_text_.clear();

    hb::physics::BallPhysics::reset(ball, spawn_pos);

    if (skip_countdown) {
        phase_ = RacePhase::Racing;
        countdown_ticks_ = 0;
        go_banner_ticks_ = 0;
    } else {
        phase_ = RacePhase::Countdown;
        countdown_ticks_ = kCountdownDurationTicks;
        go_banner_ticks_ = 0;
    }
}

void RaceController::retry_race(hb::physics::BallState& ball) {
    start_race(current_race_, spawn_pos_, ball, false);
}

void RaceController::set_banner(std::string text, int32_t ticks) {
    if (!text.empty()) {
        banner_text_ = std::move(text);
        banner_ticks_ = ticks;
    }
}

void RaceController::record_finish(int32_t race_index, int32_t elapsed, Medal medal) {
    if (race_index < 0 || static_cast<size_t>(race_index) >= kMaxTrackedRaces) {
        return;
    }
    const size_t idx = static_cast<size_t>(race_index);
    if (best_times_[idx] == 0 || elapsed < best_times_[idx]) {
        best_times_[idx] = elapsed;
    }
    if (static_cast<uint8_t>(medal) > static_cast<uint8_t>(best_medals_[idx])) {
        best_medals_[idx] = medal;
    }
}

void RaceController::step_fixed(hb::physics::BallState& ball,
                                const hb::physics::CollisionWorld& world,
                                const hb::math::Vec3& input_dir,
                                float input_mag,
                                std::vector<GameEvent>* out_events,
                                DynamicWorld* dynamic_world) {
    if (banner_ticks_ > 0) {
        --banner_ticks_;
        if (banner_ticks_ == 0) {
            banner_text_.clear();
        }
    }
    if (go_banner_ticks_ > 0) {
        --go_banner_ticks_;
    }

    if (phase_ == RacePhase::Countdown) {
        if (countdown_ticks_ == kCountdownDurationTicks && out_events != nullptr) {
            out_events->push_back(GameEvent{GameEvent::Kind::CountdownReady, "READY", 0, ball.position, 1.0f, ""});
        } else if (countdown_ticks_ == 200 && out_events != nullptr) {
            out_events->push_back(GameEvent{GameEvent::Kind::CountdownSet, "SET", 0, ball.position, 1.0f, ""});
        } else if (countdown_ticks_ == 100 && out_events != nullptr) {
            out_events->push_back(GameEvent{GameEvent::Kind::CountdownGo, "GO!", 0, ball.position, 1.0f, ""});
        }

        // Keep ball gently pinned at spawn with zero input during countdown.
        ball.velocity = {};
        ball.force_accum = {};
        ball.position = spawn_pos_;
        ball.prev_position = spawn_pos_;
        ball.display_pos = spawn_pos_;

        if (dynamic_world != nullptr) {
            dynamic_world->step_idle();
        }

        --countdown_ticks_;
        if (countdown_ticks_ <= 0) {
            countdown_ticks_ = 0;
            phase_ = RacePhase::Racing;
            go_banner_ticks_ = kGoBannerTicks;
        }
        return;
    }

    if (phase_ == RacePhase::GoalReached) {
        ball.hamster_frame = hb::physics::HamsterAnimFrame::Victory;
        ball.victory_anim_time += hb::physics::BallState::kFixedDt;
        if (dynamic_world != nullptr) {
            dynamic_world->step_idle();
        }
        return;
    }

    if (phase_ != RacePhase::Racing) {
        return;
    }

    if (input_mag > 0.0f && input_dir.length_sq() > 1e-8f) {
        hb::physics::BallPhysics::apply_force_v2(ball, input_dir.normalized(), input_mag);
    }

    const bool was_shattered = ball.needs_respawn;

    scratch_dynamic_colliders_.clear();
    if (dynamic_world != nullptr) {
        dynamic_world->step_kinematics_pre_physics();
        dynamic_world->collect_colliders(scratch_dynamic_colliders_);
    }

    scratch_phys_events_.clear();
    hb::physics::BallPhysics::step_fixed(
        ball, world, &scratch_phys_events_, scratch_dynamic_colliders_);

    if (was_shattered && ball.needs_respawn) {
        if (ball.shatter_hold_ticks > 0) {
            --ball.shatter_hold_ticks;
        }
        if (ball.shatter_hold_ticks <= 0) {
            hb::physics::BallPhysics::respawn_at_safespot(ball, world, &scratch_phys_events_);
            if (dynamic_world != nullptr) {
                dynamic_world->reset_ball_interactions();
            }
        }
    }

    scratch_game_events_.clear();
    EventDispatcher::translate(scratch_phys_events_, ball, scratch_game_events_);

    int32_t bonus_ticks = 0;
    if (dynamic_world != nullptr) {
        dynamic_world->step_interactions_post_physics(ball, world, bonus_ticks, &scratch_game_events_);
    }

    for (const auto& ge : scratch_game_events_) {
        if (!ge.message.empty() && ge.kind != GameEvent::Kind::WallBounce &&
            ge.kind != GameEvent::Kind::FloorLand) {
            set_banner(ge.message);
        }
        if (out_events != nullptr) {
            out_events->push_back(ge);
        }
    }

    ++elapsed_ticks_;
    remaining_ticks_ = std::max<int32_t>(0, remaining_ticks_ - 1) + bonus_ticks;

    if (ball.goal_reached) {
        phase_ = RacePhase::GoalReached;
        const float elapsed_sec = static_cast<float>(elapsed_ticks_) / 100.0f;
        awarded_medal_ = rules_.evaluate_medal(elapsed_sec);
        record_finish(current_race_.index, elapsed_ticks_, awarded_medal_);
        set_banner(awarded_medal_ == Medal::None ? "FINISHED - NO RANK" : "GOAL REACHED!", 240);
        if (out_events != nullptr) {
            if (awarded_medal_ == Medal::None) {
                out_events->push_back(GameEvent{
                    GameEvent::Kind::GoalReached, "FINISHED - NO RANK", 0, ball.position, 1.0f, "popup"});
            } else if (awarded_medal_ == Medal::GoldenWeasel || awarded_medal_ == Medal::Gold) {
                out_events->push_back(GameEvent{
                    GameEvent::Kind::ScoreAwarded, "MEDAL!", 0, ball.position, 1.0f, "Bing"});
            }
        }
    } else if (rules_.eliminate_on_time_up && remaining_ticks_ <= 0) {
        phase_ = RacePhase::TimeUp;
        awarded_medal_ = Medal::None;
        set_banner("TIME UP!", 240);
        if (out_events != nullptr) {
            out_events->push_back(GameEvent{GameEvent::Kind::TimeUp, "TIME UP!", 0, ball.position, 1.0f, ""});
        }
    }
}

RaceHudSnapshot RaceController::hud_snapshot(const hb::physics::BallState& ball) const {
    RaceHudSnapshot snap;
    snap.phase = phase_;
    snap.mode = mode_;
    snap.count_up_timer = rules_.count_up_timer;
    snap.gold_sec = rules_.gold_sec;
    snap.silver_sec = rules_.silver_sec;
    snap.bronze_sec = rules_.bronze_sec;
    snap.no_rank_after_sec = rules_.no_rank_after_sec;
    snap.race_index = current_race_.index;
    snap.race_name = current_race_.display_name;
    snap.countdown_ticks = countdown_ticks_;
    snap.go_banner_ticks = go_banner_ticks_;
    snap.remaining_ticks = remaining_ticks_;
    snap.elapsed_ticks = elapsed_ticks_;
    snap.score = ball.score;
    snap.awarded_medal = awarded_medal_;
    snap.best_time_ticks = best_time_ticks(current_race_.index);
    snap.is_dizzy = (ball.impact_count > 0);
    snap.is_stunned = ball.is_stunned;
    snap.is_in_tarpit = ball.in_tarpit;
    snap.is_sweating = ball.sweat_flag;
    snap.active_checkpoint = ball.safespot_filter;
    snap.banner_text = banner_text_;
    snap.banner_ticks = banner_ticks_;
    return snap;
}

int32_t RaceController::best_time_ticks(int32_t race_index) const noexcept {
    if (race_index < 0 || static_cast<size_t>(race_index) >= kMaxTrackedRaces) {
        return 0;
    }
    return best_times_[static_cast<size_t>(race_index)];
}

Medal RaceController::best_medal(int32_t race_index) const noexcept {
    if (race_index < 0 || static_cast<size_t>(race_index) >= kMaxTrackedRaces) {
        return Medal::None;
    }
    return best_medals_[static_cast<size_t>(race_index)];
}

}  // namespace hb::game
