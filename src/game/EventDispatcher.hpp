#pragma once

#include "math/MathTypes.hpp"
#include "physics/BallPhysics.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace hb::game {

/**
 * High-level gameplay event translated from low-level physics/trigger events.
 * Drives HUD status banners in M3A and 3D SFX cues in M3B (AudioEngine).
 */
struct GameEvent {
    enum class Kind : uint8_t {
        CountdownReady = 0,
        CountdownSet,
        CountdownGo,
        GoalReached,
        TimeUp,
        LimitFall,
        CheckpointSet,
        JumpPad,
        SpeedPad,
        BumperHit,
        NoDizzyGranted,
        TarpitTrapped,
        WaterSplash,
        Dizzy,
        Shatter,
        Respawn,
        ScoreAwarded,
        WallBounce,
        FloorLand,
        PipeDropIn,
        PipePopOut,
        PipeBonk,
        Shrink,
        Grow,
    };

    Kind kind = Kind::WallBounce;
    std::string message;
    int32_t score_delta = 0;
    hb::math::Vec3 position{};
    float intensity = 1.0f;
    std::string sfx_hint;
};

class EventDispatcher {
public:
    /** Translates BallPhysics events from the current tick into GameEvents. */
    static void translate(const std::vector<hb::physics::PhysicsEvent>& phys_events,
                          const hb::physics::BallState& ball,
                          std::vector<GameEvent>& out_events);
};

}  // namespace hb::game
