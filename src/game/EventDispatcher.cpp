#include "game/EventDispatcher.hpp"

#include <algorithm>

namespace hb::game {

void EventDispatcher::translate(const std::vector<hb::physics::PhysicsEvent>& phys_events,
                                const hb::physics::BallState& ball,
                                std::vector<GameEvent>& out_events) {
    for (const auto& pe : phys_events) {
        switch (pe.type) {
            case hb::physics::PhysicsEvent::Type::GoalReached:
                out_events.push_back(GameEvent{GameEvent::Kind::GoalReached, "GOAL!", 0, pe.position, 1.0f, ""});
                break;

            case hb::physics::PhysicsEvent::Type::DizzyTriggered:
                out_events.push_back(GameEvent{
                    GameEvent::Kind::Dizzy,
                    pe.detail == "Medium fall slow" ? "SLOWED!" : "DIZZY!",
                    0,
                    pe.position,
                    1.0f,
                    "tweet",
                });
                break;

            case hb::physics::PhysicsEvent::Type::Shattered: {
                const bool keep_custom =
                    (pe.detail == "SNAPPED!" || pe.detail == "SMASHED!" || pe.detail == "OUT!");
                const std::string hud_msg = keep_custom ? pe.detail : "OUT!";
                out_events.push_back(GameEvent{
                    GameEvent::Kind::Shatter,
                    hud_msg,
                    0,
                    pe.position,
                    1.0f,
                    ball.is_shrunk ? "BallBreakSmall" : "BallBreak",
                });
                break;
            }

            case hb::physics::PhysicsEvent::Type::Respawned:
                out_events.push_back(GameEvent{GameEvent::Kind::Respawn, "RESPAWN", 0, pe.position, 1.0f, ""});
                break;

            case hb::physics::PhysicsEvent::Type::WallBounce:
                if (pe.impact_speed >= 0.8f) {
                    const float inten = std::clamp(pe.impact_speed / 8.0f, 0.15f, 1.0f);
                    out_events.push_back(GameEvent{
                        GameEvent::Kind::WallBounce,
                        "",
                        0,
                        pe.position,
                        inten,
                        pe.impact_speed >= 6.5f ? "Thwomp" : "",
                    });
                }
                break;

            case hb::physics::PhysicsEvent::Type::TriggerEntered:
                switch (pe.trigger) {
                    case hb::physics::TriggerKind::Limit:
                        out_events.push_back(GameEvent{GameEvent::Kind::LimitFall, "OUT!", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::SafeSwitch:
                        out_events.push_back(GameEvent{
                            GameEvent::Kind::CheckpointSet,
                            ball.safespot_filter.empty() ? "CHECKPOINT" : ("CHECKPOINT " + ball.safespot_filter + ")"),
                            0,
                            pe.position,
                            1.0f,
                            "",
                        });
                        break;
                    case hb::physics::TriggerKind::Jump:
                        out_events.push_back(GameEvent{GameEvent::Kind::JumpPad, "JUMP!", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::JumpFirst:
                    case hb::physics::TriggerKind::JumpSecond:
                        out_events.push_back(GameEvent{GameEvent::Kind::JumpPad, "PIPE JUMP!", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::Gravity:
                        out_events.push_back(GameEvent{GameEvent::Kind::SpeedPad, "GRAVITY SHIFT!", 0, pe.position, 1.0f, "Whoosh"});
                        break;
                    case hb::physics::TriggerKind::Trajectory:
                        out_events.push_back(GameEvent{
                            GameEvent::Kind::SpeedPad, "BOOST!", 0, pe.position, 1.0f, "Zip"});
                        break;
                    case hb::physics::TriggerKind::Bumper:
                        out_events.push_back(GameEvent{GameEvent::Kind::BumperHit, "", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::NoDizzy:
                        out_events.push_back(GameEvent{GameEvent::Kind::NoDizzyGranted, "NO DIZZY!", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::Tarpit:
                        out_events.push_back(GameEvent{GameEvent::Kind::TarpitTrapped, "TARPIT!", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::Water:
                        out_events.push_back(GameEvent{GameEvent::Kind::WaterSplash, "", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::DropIn:
                        out_events.push_back(GameEvent{GameEvent::Kind::PipeDropIn, "", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::PopOut:
                        out_events.push_back(GameEvent{GameEvent::Kind::PipePopOut, "", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::Branch:
                        out_events.push_back(GameEvent{GameEvent::Kind::PipePopOut, "", 0, pe.position, 1.0f, "Popout"});
                        break;
                    case hb::physics::TriggerKind::PipeBonk:
                        out_events.push_back(GameEvent{GameEvent::Kind::PipeBonk, "", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::Launch:
                        out_events.push_back(GameEvent{GameEvent::Kind::JumpPad, "LAUNCH!", 0, pe.position, 1.0f, "explode"});
                        break;
                    case hb::physics::TriggerKind::Zoop:
                        out_events.push_back(GameEvent{GameEvent::Kind::SpeedPad, "", 0, pe.position, 0.85f, "Zip"});
                        break;
                    case hb::physics::TriggerKind::Shrink:
                        out_events.push_back(GameEvent{GameEvent::Kind::Shrink, "", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::Grow:
                        out_events.push_back(GameEvent{GameEvent::Kind::Grow, "", 0, pe.position, 1.0f, ""});
                        break;
                    case hb::physics::TriggerKind::Action:
                        out_events.push_back(GameEvent{GameEvent::Kind::ScoreAwarded, "BONUS!", 0, pe.position, 1.0f, ""});
                        break;
                    default:
                        break;
                }
                break;

            case hb::physics::PhysicsEvent::Type::FloorContact:
                if (pe.impact_speed >= 1.4f) {
                    const float inten = std::clamp(pe.impact_speed / 8.0f, 0.15f, 1.0f);
                    out_events.push_back(GameEvent{
                        GameEvent::Kind::FloorLand,
                        "",
                        0,
                        pe.position,
                        inten,
                        pe.impact_speed >= 6.5f ? "Thwomp" : "",
                    });
                }
                break;
        }
    }
}

}  // namespace hb::game
