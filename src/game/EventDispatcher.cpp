#include "game/EventDispatcher.hpp"

namespace hb::game {

void EventDispatcher::translate(const std::vector<hb::physics::PhysicsEvent>& phys_events,
                                const hb::physics::BallState& ball,
                                std::vector<GameEvent>& out_events) {
    for (const auto& pe : phys_events) {
        switch (pe.type) {
            case hb::physics::PhysicsEvent::Type::GoalReached:
                out_events.push_back(GameEvent{GameEvent::Kind::GoalReached, "GOAL!", 0, pe.position});
                break;

            case hb::physics::PhysicsEvent::Type::DizzyTriggered:
                out_events.push_back(GameEvent{GameEvent::Kind::Dizzy, "DIZZY!", 0, pe.position});
                break;

            case hb::physics::PhysicsEvent::Type::Shattered:
                out_events.push_back(GameEvent{GameEvent::Kind::Shatter, pe.detail, 0, pe.position});
                break;

            case hb::physics::PhysicsEvent::Type::Respawned:
                out_events.push_back(GameEvent{GameEvent::Kind::Respawn, "RESPAWN", 0, pe.position});
                break;

            case hb::physics::PhysicsEvent::Type::WallBounce:
                if (pe.impact_speed >= 1.5f) {
                    out_events.push_back(GameEvent{GameEvent::Kind::WallBounce, "", 0, pe.position});
                }
                break;

            case hb::physics::PhysicsEvent::Type::TriggerEntered:
                switch (pe.trigger) {
                    case hb::physics::TriggerKind::Limit:
                        out_events.push_back(GameEvent{GameEvent::Kind::LimitFall, "OUT!", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::SafeSwitch:
                        out_events.push_back(GameEvent{
                            GameEvent::Kind::CheckpointSet,
                            ball.safespot_filter.empty() ? "CHECKPOINT" : ("CHECKPOINT " + ball.safespot_filter + ")"),
                            0,
                            pe.position,
                        });
                        break;
                    case hb::physics::TriggerKind::Jump:
                        out_events.push_back(GameEvent{GameEvent::Kind::JumpPad, "JUMP!", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::JumpFirst:
                    case hb::physics::TriggerKind::JumpSecond:
                        out_events.push_back(GameEvent{GameEvent::Kind::JumpPad, "PIPE JUMP!", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::Gravity:
                        out_events.push_back(GameEvent{GameEvent::Kind::SpeedPad, "GRAVITY SHIFT!", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::Trajectory:
                        out_events.push_back(GameEvent{GameEvent::Kind::SpeedPad, "BOOST!", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::Bumper:
                        out_events.push_back(GameEvent{GameEvent::Kind::BumperHit, "", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::NoDizzy:
                        out_events.push_back(GameEvent{GameEvent::Kind::NoDizzyGranted, "NO DIZZY!", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::Tarpit:
                        out_events.push_back(GameEvent{GameEvent::Kind::TarpitTrapped, "TARPIT!", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::Water:
                        out_events.push_back(GameEvent{GameEvent::Kind::WaterSplash, "", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::DropIn:
                    case hb::physics::TriggerKind::PopOut:
                    case hb::physics::TriggerKind::PipeBonk:
                        // Original engine plays 3D pipe SFX + grants silent dizzy immunity (no score popup).
                        out_events.push_back(GameEvent{GameEvent::Kind::NoDizzyGranted, "", 0, pe.position});
                        break;
                    case hb::physics::TriggerKind::Action:
                        out_events.push_back(GameEvent{GameEvent::Kind::ScoreAwarded, "BONUS!", 0, pe.position});
                        break;
                    default:
                        break;
                }
                break;

            case hb::physics::PhysicsEvent::Type::FloorContact:
                break;
        }
    }
}

}  // namespace hb::game
