#pragma once

#include "core/MeshWorldLoader.hpp"
#include "game/EventDispatcher.hpp"
#include "math/MathTypes.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace hb::game {

enum class DynamicEntityKind : uint8_t {
    BadBall = 0,
    FollowBall,
    MouseTrap,
    Bridge,
    Tipper,
    WaterWheel,
    Swirl,
    Gluebie,
    TarBubble,
    Catapult,
    Mace,
    Windmill,
    Trapdoor,
    Chomper,
    Lifter,
    SpeedCylinder,
    TimeButton,
    Fan,
    Sawblade,
    Handsaw,
    Bonk,
    Bell,
    Judge,
    GlassBonus,
    Secret,
    SecretUnlock,
    Spinny,
    BlockDawg,
    Wobbly,
    Wavy,
    DFloor,
    NeonPlatform,
    Fallout,
    Trode,
    PopCylinder,
    SkyPillar,
    Gear,
    BigGear,
    Rotator,
    Pendulum,
    Looper,
    VacuumTube,
    PipeBall,
};

/** Visual-only vanishing state machine for Race 7 yellow-bordered checkerboard segments. */
enum class VanishSegmentState : uint8_t {
    Visible = 0,
    Delay = 1,
    Blinking = 2,
    Hidden = 3,
};

/** Trigger zone & state for a visual-only vanishing floor segment (collision stays solid). */
struct VanishingFloorSegment {
    uint8_t group_id = 0;
    hb::math::Vec3 trigger_min{};
    hb::math::Vec3 trigger_max{};
    int32_t delay_ticks = 0;
    int32_t blink_ticks = 50;
    VanishSegmentState state = VanishSegmentState::Visible;
    int32_t state_ticks = 0;
    bool triggered = false;
};

/** Single renderable instance emitted by DynamicWorld for SceneRenderer. */
struct DynamicRenderItem {
    std::string asset_path;  // Relative to assets root: "Meshes/..." or "Levels/..."
    hb::math::Mat4 model_matrix = hb::math::Mat4::identity();
    float alpha = 1.0f;
    bool translucent = false;
    hb::math::Vec3 theme_color{1.0f, 1.0f, 1.0f};
    bool use_theme_recolor = false;
    std::string override_texture;
    std::array<float, 4> wave_params{0.0f, 0.0f, 0.0f, 0.0f};
    float spec_intensity = 0.0f;
    float spec_power = 24.0f;
};

/** Interpolated pose/radius/alpha sample for rendering AI 8-ball dynamic blob shadows. */
struct AiBallShadowSample {
    hb::math::Vec3 position{0.0f, 0.0f, 0.0f};
    float radius = 35.0f;
    float alpha = 1.0f;
};

/** Runtime state of a dynamic obstacle, AI ball, hazard, platform, or collectible. */
struct DynamicEntity {
    DynamicEntityKind kind = DynamicEntityKind::BadBall;
    std::string name;
    std::string primary_asset;
    std::string secondary_asset;

    hb::math::Vec3 home_pos{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 position{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 prev_position{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 velocity{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 base_rot_rad{0.0f, 0.0f, 0.0f};
    hb::math::Quat roll_quat = hb::math::Quat::identity();
    hb::math::Quat prev_world_rot = hb::math::Quat::identity();
    hb::math::Quat world_rot = hb::math::Quat::identity();

    float radius = 35.0f;
    float scale = 1.0f;
    float prev_scale = 1.0f;
    int32_t visual_recoil_ticks = 0;
    float prev_visual_scale_mult = 1.0f;
    float visual_scale_mult = 1.0f;
    float phase = 0.0f;
    float prev_phase = 0.0f;
    float initial_phase = 0.0f;
    float anim_angle = 0.0f;
    float prev_anim_angle = 0.0f;
    float initial_anim_angle = 0.0f;
    float anim_angle_secondary = 0.0f;
    float prev_anim_angle_secondary = 0.0f;
    float ang_vel_primary = 0.0f;
    float ang_vel_secondary = 0.0f;
    float direction_sign = 1.0f;
    float hinge_open_sign = -1.0f;
    float wobbly_min_tilt_x = -0.14f;
    float wobbly_max_tilt_x = 0.14f;
    float wobbly_min_tilt_z = -0.14f;
    float wobbly_max_tilt_z = 0.14f;
    float wobbly_torque_gain = 0.0f;  // 0 = use kWobblyTorqueGain default

    hb::math::Vec3 local_floor_center{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 local_bounds_min{-150.0f, -20.0f, -150.0f};
    hb::math::Vec3 local_bounds_max{150.0f, 20.0f, 150.0f};
    bool has_local_bounds = false;

    float param_chase = 250.0f;
    float param_home = 375.0f;
    float param_speed = 1.0f;

    hb::math::Vec3 ai_steer_dir{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 ground_normal{0.0f, 1.0f, 0.0f};
    float ai_fall_vel_y = 0.0f;
    int32_t ai_respawn_ticks = 0;
    float ai_alpha = 1.0f;
    float prev_ai_alpha = 1.0f;

    bool flag_up = false;
    bool flag_super = false;
    bool flag_slow = false;
    bool lifter_fast_drop = false;
    bool lifter_player_triggered = false;
    bool trapdoor_pop_spawner = false;
    bool is_walkable_collider = false;
    bool is_spinner_bridge = false;
    bool is_one_shot_drawbridge = false;
    bool is_break_bridge = false;
    bool is_border_only = false;
    uint8_t bridge_pair_id = 0;  // Race 8 split-drop bridge pair (1 = BRIDGE1*, 2 = BRIDGE2*)
    float drop_vel_y = 0.0f;     // downward gravity speed for dropping bridge half
    bool bonk_requires_trigger = false;
    bool bonk_trigger_on_call_hammer = false;
    bool bonk_revealed = true;
    bool bonk_needs_retarget = false;
    hb::math::Vec3 bonk_move_start{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 bonk_move_target{0.0f, 0.0f, 0.0f};
    bool has_bonk_trigger_box = false;
    hb::math::Vec3 bonk_trigger_min{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 bonk_trigger_max{0.0f, 0.0f, 0.0f};

    bool active = true;
    bool consumed = false;
    int32_t cooldown_ticks = 0;
    int32_t action_ticks = 0;
    uint8_t sub_state = 0;
    int32_t state_ticks = 0;
    hb::math::Vec3 aux_pos{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 aux_dir{0.0f, 0.0f, 1.0f};
    hb::math::Vec3 aux_start{0.0f, 0.0f, 0.0f};

    float pop_retracted_y = 0.0f;
    float pop_extended_y = 0.0f;
    float pop_start_y = 0.0f;
    float pop_target_y = 0.0f;
    int32_t pop_anim_ticks = 0;
    bool pop_selected = false;
    bool pop_floor_resolved = false;

    std::vector<hb::math::Vec3> path_points;
    size_t path_index = 0;
    float path_t = 0.0f;
    float initial_path_t = 0.0f;
    float path_dir = 1.0f;
};

/**
 * Pure C++20 dynamic entity simulation (M3B-2).
 * Spawns entities from .MESHWORLD Section 1 RefPoints (plus <ENTITY> tags and
 * spline paths), steps them at the fixed 100 Hz tick, resolves player ball
 * interactions (bounces, fans, speed boosters, bonuses, traps, lifts, hazards),
 * and emits render items for SceneRenderer.
 */
class DynamicWorld {
public:
    static constexpr float kBadBallMeshBaseRadius = 25.0f;   // exact vertex radius of Meshes/8Ball.MESH
    static constexpr float kHingedBridgeClosedHoldSec = 2.00f;  // flat closed hold before opening
    static constexpr float kHingedBridgeOpenDurSec = 0.80f;     // closed -> open upward transition
    static constexpr float kHingedBridgeOpenHoldSec = 1.80f;    // fully open upward hold
    static constexpr float kHingedBridgeCloseDurSec = 0.25f;    // fast 250 ms open -> closed transition
    static constexpr float kHingedBridgeCycleSec =
        kHingedBridgeClosedHoldSec + kHingedBridgeOpenDurSec +
        kHingedBridgeOpenHoldSec + kHingedBridgeCloseDurSec;    // 4.85 s total cycle
    static constexpr float kHingedBridgeMaxOpenRad = 1.30f;  // ~74.5 deg upward barrier
    static constexpr float kTrapdoorCycleSec = 5.4f;                   // closed -> open 90 deg -> hold -> close
    static constexpr float kTrapdoorMaxOpenRad = hb::math::kPi * 0.5f; // exact 90 deg downward floor opening
    static constexpr float kTowerTrapdoorHalfSpan = 47.5f;             // Level4-Trapdoor1/2 half-width along Z
    static constexpr float kTowerTrapdoorFloorOffsetY = 9.5f;          // RefPoint midpoint -> flush floor surface
    static constexpr float kDrawbridgeClosedRad = 1.35f;               // upright closed gate angle (~77 deg)
    static constexpr int32_t kDrawbridgeOpenTicks = 65;                // 0.65 s one-shot lowering to flat
    static constexpr float kMaceRaisedAngleRad = 1.25f;                // ~71.6 deg raised high above corridor
    static constexpr float kMaceRaiseDurSec = 1.50f;                   // 1.50 s slow wind-up raise
    static constexpr float kMaceTopHoldSec = 0.20f;                    // 0.20 s brief pause at peak
    static constexpr float kMaceSlamDurSec = 0.22f;                    // 0.22 s fast accelerating heavy slam down
    static constexpr float kMaceBottomHoldSec = 0.48f;                 // 0.48 s rest on floor before re-raising
    static constexpr float kMaceCycleSec =
        kMaceRaiseDurSec + kMaceTopHoldSec + kMaceSlamDurSec + kMaceBottomHoldSec;  // 2.40 s total
    static constexpr float kWindmillDefaultAngularSpeed = 0.012f;      // rad/tick @ 100 Hz (1.20 rad/s, ~5.24 s/rev)
    static constexpr float kRace5WindmillAngularSpeed =
        kWindmillDefaultAngularSpeed * 0.75f;                          // 0.009 rad/tick (0.90 rad/s, ~6.98 s/rev for Tower Race)
    static constexpr hb::math::Vec3 kCatapultLaunchLocalVel{0.0f, 14.0f, -8.0f};
    static constexpr float kLifterBottomHoldSec = 1.50f;
    static constexpr float kLifterRiseDurSec = 2.00f;
    static constexpr float kLifterTopHoldSec = 1.50f;
    static constexpr float kLifterDefaultDropDurSec = 2.00f;
    static constexpr float kLevelUpLifterDropDurSec = 0.05f;   // 50 ms near-instant drop (5 ticks @ 100 Hz) for Race 6
    static constexpr float kLifterCycleSec =
        kLifterBottomHoldSec + kLifterRiseDurSec + kLifterTopHoldSec + kLifterDefaultDropDurSec;  // 7.0 s default
    static constexpr float kLevelUpLifterCycleSec =
        kLifterBottomHoldSec + kLifterRiseDurSec + kLifterTopHoldSec + kLevelUpLifterDropDurSec;  // 5.05 s Race 6
    static constexpr float kLifterDefaultTravel = 150.0f;    // Rotator_ctor_sound (0x436920): default 0x96 = 150
    static constexpr float kLevel6LifterTravel = 104.0f;     // Level6-Lifter lower floor (-1421.7) -> upper ledge (-1317.0)
    static constexpr int32_t kLevel6LifterDescendTicks = 90;      // 0.90 s smooth descent on player landing
    static constexpr int32_t kLevel6LifterBottomHoldTicks = 300;  // 3.00 s hold at bottom before returning up
    static constexpr int32_t kLevel6LifterAscendTicks = 100;      // 1.00 s smooth ascent back to IDLE_TOP
    static constexpr float kSpeedCylinderLaunchSpeed = 26.5f;  // clears both LevelUp curved ramps cleanly
    static constexpr int32_t kSpeedCylinderChargeTicks = 300;  // 3.00 s pre-launch charging delay @ 100 Hz
    static constexpr int32_t kSpeedCylinderPostLaunchLockoutTicks = 50;  // 0.50 s anti-retrigger lockout after launch
    static constexpr float kNeonPlatformTopOffsetY = 9.5f;     // LevelDark-NeonPlatform.MESHWORLD top surface Y
    static constexpr float kNeonPlatformDefaultDrop = 380.0f;  // fallback drop when no static lower floor exists
    static constexpr float kNeonPlatformDescentSpeed = 3.6f;   // units/tick downward ride speed
    static constexpr float kNeonPlatformRenderRadiusScale = 0.76f;  // 42.8*0.76=32.5 < 34.0 inner NeonToob ring radius
    static constexpr float kNeonPlatformRenderBottomBias = 0.35f;   // prevents coplanar z-fighting on lower checker floor
    static constexpr float kBonkChaseSpeed = 2.6f;             // units/tick tracking speed along HAMMERAREA corridor
    static constexpr float kBonkReturnSpeed = 2.0f;            // units/tick return speed when player leaves corridor
    static constexpr float kBonkSlamChaseSpeed = 0.6f;         // slowed tracking during active slam telegraph/impact
    // Race 8 (Level5): hammer ambush phases & random split-drop bridges (BRIDGE1 & BRIDGE2)
    static constexpr int32_t kBonkRaiseTicks = 55;             // 0.55 s raise & XZ relocation phase
    static constexpr int32_t kBonkPeakHoldTicks = 25;          // 0.25 s peak telegraph (XZ locked)
    static constexpr int32_t kBonkSlamTicks = 14;              // 0.14 s fast slam (XZ locked)
    static constexpr int32_t kBonkImpactHoldTicks = 45;        // 0.45 s floor impact hold (XZ locked)
    // Race 8 (Level5 / Expert): circular sweeping sawblades (SAWBLADE1 at CP C, SAWBLADE2 at CP D)
    static constexpr float kSawbladeDiscRadius = 104.0f;           // Sawblade.MESH outer tooth radius (~105u)
    static constexpr float kSawbladeDiscHalfThickness = 5.0f;      // thin disc collision half-thickness
    static constexpr float kSawbladeIdleSpinSpeed = 0.22f;         // rad/tick @ 100 Hz continuous blade spin
    static constexpr float kSawbladeChargeSpinSpeed = 0.36f;       // rad/tick @ 100 Hz high-speed bridge slice spin
    static constexpr float kSawbladeDefaultPatrolDist = 320.0f;    // default patrol sweep distance across platform
    static constexpr float kSawbladePatrolRate = 0.0062f;          // path_t/tick (~1.6s per smoothed sweep pass)
    static constexpr float kSawbladeChargeRate = 0.0115f;          // path_t/tick (~0.87s surge across bridge)
    static constexpr int32_t kSawbladeEndDwellTicks = 25;          // 0.25s smooth ease pause at turning points
    static constexpr int32_t kSplitBridgeDelayTicks = 100;         // 1.00 s delay @ 100 Hz before splitting/dropping
    static constexpr float kSplitBridgeDropGravity = 0.18f;    // units/tick^2 downward fall acceleration
    static constexpr float kSplitBridgeMaxDropDepth = 2500.0f; // hide fallen half after dropping far below track
    // Race 14 (Level10 / Master): CP (A) one-shot breakable bridge (BBRIDGE1 & BBRIDGE2)
    static constexpr int32_t kBreakBridgeDurTicks = 50;        // 500 ms one-shot collapse @ 100 Hz
    static constexpr float kBreakBridgeDropDepth = 420.0f;     // full downward drop distance over 500 ms
    static constexpr int32_t kBlockDawgEndDwellTicks = 20;     // 0.20s smooth pause at path ends
    static constexpr int32_t kVisualRecoilDurTicks = 16;       // 0.16s elastic bumper recoil FX
    // AllRace lethal snapping MouseTrap (Race 3 Intermediate x3, Race 14 Master x2)
    static constexpr int32_t kMouseTrapSnapTicks = 6;          // 60 ms ultra-fast wire bar snap @ 100 Hz
    static constexpr int32_t kMouseTrapHoldTicks = 200;        // 2.00 s hold closed before re-arming
    static constexpr int32_t kMouseTrapRearmTicks = 40;        // 0.40 s smooth re-arm back to open
    static constexpr float kToobSpinnyAngularSpeed = 0.0055f;  // rad/tick @ 100 Hz (0.55 rad/s, 31.5 deg/s)
    // Race 10 (Level8 / Toob): reciprocating handsaws (SAW on SawPath, SAW2 on SmallSawPath)
    static constexpr float kHandsawStrokeAmp = 24.0f;            // +/-24u vertical reciprocating cut stroke along local Y
    static constexpr float kHandsawStrokeCenterOffsetY = -4.0f; // keeps handle tucked under floor while blade cuts across track
    static constexpr float kHandsawStrokeFreq = 22.0f;           // rad/s (~3.5 Hz crisp wood-sawing strokes)
    static constexpr float kHandsawPathSpeed = 1.10f;            // units/tick along SawPath (open arc ping-pong)
    static constexpr float kHandsawSmallPathSpeed = 1.00f;       // units/tick along SmallSawPath (closed circle loop)
    static constexpr float kHandsawMildBounceSpeed = 1.85f;      // gentle horizontal rebound away from blade normal (no dizzy/shatter)
    static constexpr int32_t kHandsawHitCooldownTicks = 35;      // 0.35 s hit & SFX cooldown @ 100 Hz
    // Race 10 (Level8 / Toob): permanent circular floor cutout (FALLOUT1) opens 4.0 s after player enters saw area
    static constexpr int32_t kFalloutDelayTicks = 400;           // 4.00 s one-shot countdown @ 100 Hz
    static constexpr float kFalloutTriggerRadius = 260.0f;       // fallback proximity radius around FALLOUT1
    static constexpr float kFalloutDropGravity = 0.24f;          // units/tick^2 downward plug drop acceleration
    static constexpr float kFalloutMaxDropDepth = 1800.0f;       // hide dropped plug below track
    static constexpr float kImpossibleLooperAngularSpeed = 0.0085f;  // rad/tick @ 100 Hz (0.85 rad/s, ~48.7 deg/s, ~7.39 s/rev; 1.31x of prior 0.0065)
    static constexpr float kImpossibleRotatorAngularSpeed = 0.018f;  // rad/tick @ 100 Hz (1.80 rad/s, ~103.1 deg/s, ~3.49 s/rev; 0.75x of prior 0.024)
    static constexpr float kWobblySpringK = 0.00055f;          // restoring spring toward level
    static constexpr float kWobblyAngDamp = 0.960f;            // angular damping per tick
    static constexpr float kWobblyTorqueGain = 0.00034f;       // torque gain from player lever arm
    static constexpr float kWobbly3TorqueGain = 0.00062f;      // stronger lever torque so WOBBLY3 reaches -25 deg from exit lane center
    static constexpr float kWobblyMaxTiltRad = 0.14f;          // default safe cap (~8.0 deg) for connecting '!' wobblies
    static constexpr float kWobblySlopeAccel = 0.065f;         // responsive downhill tilt acceleration on wobblies
    static constexpr float kWavyAmplitude = 26.0f;             // cloth wave crest amplitude (world units)
    static constexpr float kWavySpatialFreq = 4.0f * hb::math::kPi;  // 2 full travelling ripples along bridge
    static constexpr float kWavyTemporalFreq = 3.2f;           // wave propagation speed (rad/s)
    static constexpr float kPopCylinderMeshHeight = 47.0f;     // Level9-PopCylinder1 local max Y
    static constexpr float kPopCylinderMeshRadius = 23.0f;     // Level9-PopCylinder1 local XZ radius
    static constexpr float kPopCylinderFlushBias = 0.08f;      // tiny anti-Z-fighting offset above floor
    static constexpr float kPopCylinderStrokeHeight = 43.0f;   // full vertical travel (~43 units above floor)
    static constexpr int32_t kPopCylinderCycleTicks = 100;     // 1.00 s wave cadence @ 100 Hz
    static constexpr int32_t kPopCylinderTransitionTicks = 25; // 250 ms snappy raise/lower @ 100 Hz
    static constexpr size_t kPopCylinderMinActive = 4;         // minimum active tubes per wave (for 16-tube grid)
    static constexpr size_t kPopCylinderMaxActive = 12;        // maximum active tubes per wave (for 16-tube grid)
    // Race 7 (LevelDark): disappearing yellow bridges (DFLOOR1..3; DFLOOR4 is permanent border-only outline)
    static constexpr int32_t kDFloorVisibleTicks = 200;        // 0.0s - 2.0s: solid & fully visible
    static constexpr int32_t kDFloorBlinkTicks = 100;          // 2.0s - 3.0s: solid & fast blinking warning
    static constexpr int32_t kDFloorHiddenTicks = 300;         // 3.0s - 6.0s: hidden & non-solid
    static constexpr int32_t kDFloorCycleTicks =
        kDFloorVisibleTicks + kDFloorBlinkTicks + kDFloorHiddenTicks;  // 6.0s total cycle @ 100 Hz
    static constexpr int32_t kDFloorBlinkHalfPeriodTicks = 6;  // ~8.3 Hz fast blink warning
    // Race 7 (LevelDark): yellow-dot checkerboard zone (TRODE) mild slow & light float
    static constexpr float kTrodeFieldRadius = 72.0f;
    static constexpr float kTrodeFullEffectRadius = 54.0f;
    static constexpr float kTrodeHorizontalDamping = 0.984f;   // gentle horizontal slow
    static constexpr float kTrodeTargetHoverHeight = 14.0f;    // gentle float height above disc surface
    static constexpr float kTrodeGravityCounter = 0.132f;      // offsets gravity for light float feel
    static constexpr float kTrodeHoverSpringK = 0.0045f;       // soft cushion spring toward hover height
    static constexpr float kTrodeVerticalDamp = 0.075f;        // prevents vertical oscillation
    // Race 7 (LevelDark): visual-only vanishing bordered checkerboard segments (collision stays solid)
    static constexpr int32_t kVanishBlinkHalfPeriodTicks = 5;  // 10 Hz crisp blink (5 pulses in 500 ms)
    static constexpr int32_t kSeg1DelayTicks = 0;              // Seg 1 blinks immediately on entry
    static constexpr int32_t kSeg1BlinkTicks = 50;             // 500 ms blink before hiding visually
    static constexpr int32_t kSeg2DelayTicks = 50;             // Seg 2 (CP A) waits 500 ms before blinking
    static constexpr int32_t kSeg2BlinkTicks = 50;             // 500 ms blink before hiding visually
    // Race 13 (Level9 / Sky): E:TRAPPOP hatch (120 deg upward pop) + FollowBallSpot chaser along BALLPATH
    static constexpr float kSkyTrapdoorPopMaxDeg = 120.0f;       // BounceBall_Update (0x440840): 0x42F00000 = 120 deg
    static constexpr float kSkyTrapdoorPopGrowth = 1.5f;         // exponential snap open multiplier per tick
    static constexpr float kSkyTrapdoorCloseDecay = 0.95f;       // smooth close decay multiplier per tick
    static constexpr float kFollowBallRadius = 30.0f;            // 60u diameter fits cleanly inside 100x100 hatch
    static constexpr float kFollowBallLaunchHorizSpeed = 2.4f;   // clears square hatch rim onto BALLPATH[1]
    static constexpr float kFollowBallLaunchUpSpeed = 4.2f;      // upward pop velocity out of FollowBallSpot
    static constexpr float kFollowBallGravity = 0.14f;           // real gravity so chaser falls off edges/holes
    static constexpr float kFollowBallAccel = 0.22f;             // pursuit acceleration per 100 Hz tick
    static constexpr float kFollowBallDrag = 0.960f;             // horizontal rolling drag per tick
    static constexpr float kFollowBallMaxSpeed = 4.6f;           // competitive chase speed (~92% player top speed)
    static constexpr float kFollowBallDirectChaseDist = 240.0f;  // switch from BALLPATH lookahead to direct player pursuit
    static constexpr float kFollowBallMinKnockback = 3.2f;       // strong elastic billiard knockback on player hit
    static constexpr float kFollowBallFallDespawnDepth = 600.0f; // mark fallen once deep below spawn Y
    // Upgraded AI 8-ball kinematics, edge/rail containment, respawn grace & glossy billiard shading
    static constexpr float kBadBallMaxSpeed = 3.55f;
    static constexpr float kBadBallChaseAccel = 0.145f;
    static constexpr float kBadBallReturnAccel = 0.110f;
    static constexpr float kBadBallRetreatAccel = 0.170f;
    static constexpr float kBadBallRollingDrag = 0.955f;
    static constexpr float kBadBallTurnDampRate = 9.0f;
    static constexpr float kBadBallGravity = 0.14f;
    static constexpr float kBadBallFallDespawnDepth = 360.0f;
    static constexpr int32_t kBadBallRespawnDelayTicks = 120;
    static constexpr int32_t kBadBallRespawnFadeTicks = 50;
    static constexpr float kFollowBallTurnDampRate = 18.0f;
    static constexpr float kAiRespawnSafeStandoffMin = 125.0f;
    static constexpr float kAiRespawnSafeStandoffMult = 2.85f;
    static constexpr float kEightBallSpecIntensity = 0.92f;
    static constexpr float kEightBallSpecPower = 72.0f;
    // Race 9 (Level6 / Odd Race): 3 vertical-pipe launching chrome balls (LAUNCH01..03)
    static constexpr float kPipeBallRadius = 24.0f;
    static constexpr float kPipeBallLipClearanceY = 92.0f;
    static constexpr float kPipeBallRiseSpeed = 4.2f;
    static constexpr float kPipeBallLaunchHorizSpeed = 2.65f;
    static constexpr float kPipeBallLaunchUpSpeed = 2.35f;
    static constexpr float kPipeBallGravity = 0.14f;
    static constexpr float kPipeBallMaxSpeed = 3.45f;
    static constexpr float kPipeBallAccel = 0.135f;
    static constexpr float kPipeBallRetreatAccel = 0.165f;
    static constexpr float kPipeBallRollingDrag = 0.962f;
    static constexpr float kPipeBallTurnDampRate = 8.5f;
    static constexpr float kPipeBallFallDespawnDepth = 380.0f;
    static constexpr int32_t kPipeBallInitialStaggerTicks = 90;
    static constexpr int32_t kPipeBallRespawnDelayTicks = 110;
    static constexpr float kChromeBallSpecIntensity = 0.96f;
    static constexpr float kChromeBallSpecPower = 80.0f;
    // Race 15 (LevelImpossible): Gear_ctor/CreateMechanicalObjects spin rates (deg/tick @ 100 Hz)
    static constexpr float kGearAngularSpeed = 1.0f * hb::math::kDegToRad;     // GEAR: 1.0 deg/tick
    static constexpr float kBigGearAngularSpeed = 0.5f * hb::math::kDegToRad;  // BIGGEAR (+0x10F4 = 0.5): 0.5 deg/tick

    void clear();

    /** Sets the deterministic PRNG seed for Pokey Pipes (PopCylinder) wave selection. */
    void set_pokey_seed(uint32_t seed) noexcept;

    /** Sets the deterministic PRNG seed for Race 8 split-drop bridge side selection. */
    void set_bridge_seed(uint32_t seed) noexcept;

    /** Configures an explicit ambush trigger AABB on all Bonk hammers (hides until crossed). */
    void set_bonk_ambush_trigger(const hb::math::Vec3& trig_min, const hb::math::Vec3& trig_max);

    /** Populates dynamic entities from a loaded .MESHWORLD and its stem (e.g. "Level2"). */
    void build_from_meshworld(const hb::core::MeshWorld& world, std::string_view level_stem);

    /** Restores all entities to their initial spawn state (e.g. on RetryRace). */
    void reset();

    /** Resets active launcher/vacuum/elevator interactions on SAFESPOT respawn without resetting pickups. */
    void reset_ball_interactions();

    /** Loads shared local-space CollisionWorlds for all walkable prefab .MESHWORLD assets. */
    void load_prefab_colliders(const std::string& levels_dir);

    /** Registers a custom/synthetic prefab CollisionWorld keyed by relative asset path. */
    void register_prefab_collider(const std::string& asset_path,
                                  std::shared_ptr<hb::physics::CollisionWorld> collider);

    /** Advances decorative/kinematic animations without affecting player physics. */
    void step_idle();

    /** Pre-physics step: advances kinematic transforms so BallPhysics sweeps against fresh poses. */
    void step_kinematics_pre_physics();

    /** Post-physics step: resolves AI 8-ball, fans, speed pads, bonuses, traps, and hazards. */
    void step_interactions_post_physics(hb::physics::BallState& ball,
                                        const hb::physics::CollisionWorld& world,
                                        int32_t& out_bonus_ticks,
                                        std::vector<GameEvent>* out_events = nullptr);

    /** Collects transformed local-space dynamic colliders for BallPhysics / raycasts. */
    void collect_colliders(std::vector<hb::physics::DynamicColliderInstance>& out_colliders) const;

    /** Advances entities by one fixed 100 Hz tick and resolves interactions with the player ball. */
    void step_fixed(hb::physics::BallState& ball,
                    const hb::physics::CollisionWorld& world,
                    int32_t& out_bonus_ticks,
                    std::vector<GameEvent>* out_events = nullptr);

    /** Collects interpolated render items for all visible dynamic entities. */
    void collect_render_items(float interp_alpha, std::vector<DynamicRenderItem>& out_items) const;

    /** Collects interpolated AI 8-ball/chaser poses for dynamic floor blob shadows. */
    void collect_ai_ball_poses(float interp_alpha, std::vector<AiBallShadowSample>& out_poses) const;

    /** Collects unique relative asset paths referenced by active entities (for preloading). */
    [[nodiscard]] std::vector<std::string> unique_asset_paths() const;

    [[nodiscard]] const std::vector<DynamicEntity>& entities() const noexcept { return entities_; }
    [[nodiscard]] std::vector<DynamicEntity>& entities_mut() noexcept { return entities_; }
    [[nodiscard]] size_t size() const noexcept { return entities_.size(); }
    [[nodiscard]] size_t loaded_collider_count() const noexcept { return prefab_colliders_.size(); }
    [[nodiscard]] bool empty() const noexcept { return entities_.empty(); }

    [[nodiscard]] const hb::math::Vec3& race_theme_color() const noexcept { return race_theme_color_; }
    [[nodiscard]] const std::string& race_checker_texture() const noexcept { return race_checker_texture_; }
    [[nodiscard]] const std::vector<VanishingFloorSegment>& vanishing_segments() const noexcept {
        return vanishing_segments_;
    }

    /** Registers a custom/synthetic visual-only vanishing floor segment. */
    void add_vanishing_floor_segment(const VanishingFloorSegment& seg);

    /** Bitmask of visual group IDs (bit = 1 << group_id) currently hidden/blink-off. */
    [[nodiscard]] uint32_t hidden_visual_group_mask() const noexcept;

    /** Returns true if a vanishing visual segment is currently drawn (false during blink-off/hidden). */
    [[nodiscard]] bool is_vanishing_segment_visible(uint8_t group_id) const noexcept;

    /** Race 7 disappearing bridge state helpers (DFLOOR1..3 cycle; DFLOOR4 border-only is always visible, non-solid). */
    [[nodiscard]] static bool is_dfloor_solid(const DynamicEntity& e) noexcept;
    [[nodiscard]] static bool is_dfloor_visible(const DynamicEntity& e) noexcept;
    [[nodiscard]] static bool is_dfloor_blinking(const DynamicEntity& e) noexcept;

    /** Classifies a static .MESHWORLD triangle into a Race 7 visual-only vanishing group (0 = always visible). */
    [[nodiscard]] static uint8_t classify_vanishing_floor_group(std::string_view level_stem,
                                                                const hb::core::MeshGeom& geom,
                                                                const hb::math::Vec3& v0,
                                                                const hb::math::Vec3& v1,
                                                                const hb::math::Vec3& v2) noexcept;

    /** Counts entities matching a given kind. */
    [[nodiscard]] size_t count_kind(DynamicEntityKind kind) const noexcept;

    /** Linear proximity gain [0..1] to the nearest active Fan (for looping fan-blow ambient). */
    [[nodiscard]] float nearest_fan_proximity(const hb::math::Vec3& listener_pos,
                                              float min_rolloff = 120.0f,
                                              float max_rolloff = 1400.0f) const noexcept;

    /** Shared orientation helpers (single source of truth for rendering, physics, and tests). */
    [[nodiscard]] static hb::math::Quat fan_facing_quat(const DynamicEntity& e);
    [[nodiscard]] static hb::math::Vec3 fan_forward_dir(const DynamicEntity& e);
    /** World-space gear axle (local +X after base rotation Rz*Ry*Rx) for Gear / BigGear entities. */
    [[nodiscard]] static hb::math::Vec3 gear_axle_world_dir(const DynamicEntity& e);
    [[nodiscard]] static hb::math::Vec3 bonk_head_world_pos(const DynamicEntity& e);
    [[nodiscard]] static hb::math::Vec3 speed_cylinder_boost_dir(const DynamicEntity& e);
    [[nodiscard]] static float eval_mace_angle(float phase) noexcept;
    [[nodiscard]] static hb::math::Vec3 mace_head_world_pos(const DynamicEntity& e);
    [[nodiscard]] static float eval_wavy_offset_y(float local_z,
                                                  float phase,
                                                  float min_z = -700.0f,
                                                  float max_z = 0.0f) noexcept;
    /** Real-time oriented disc vs sphere contact test matching Sawblade.MESH render pose. */
    [[nodiscard]] static bool sawblade_disc_hits_sphere(const DynamicEntity& e,
                                                        const hb::math::Vec3& center,
                                                        float sphere_radius);

private:
    void step_kinematic_only(DynamicEntity& e);
    void refresh_entity_local_bounds();
    void rebuild_wavy_collider(size_t entity_idx);
    void rebuild_all_wavy_colliders();
    uint32_t next_pokey_rand() noexcept;
    void reset_pokey_scheduler() noexcept;
    uint32_t next_bridge_rand() noexcept;
    void reset_bridge_scheduler() noexcept;
    void advance_pop_cylinder_wave();
    static void clamp_vec_finite(hb::math::Vec3& v, float max_len);

    std::vector<DynamicEntity> initial_entities_;
    std::vector<DynamicEntity> entities_;
    std::vector<VanishingFloorSegment> initial_vanishing_segments_;
    std::vector<VanishingFloorSegment> vanishing_segments_;
    int32_t trode_sfx_cooldown_ticks_ = 0;
    std::unordered_map<std::string, std::shared_ptr<hb::physics::CollisionWorld>> prefab_colliders_;
    std::unordered_map<size_t, std::shared_ptr<hb::physics::CollisionWorld>> wavy_colliders_;
    hb::math::Vec3 race_theme_color_{0.42f, 0.62f, 0.91f};
    std::string race_checker_texture_;
    std::string level_stem_upper_;
    uint32_t pokey_rng_seed_ = 0x51A79EEDu;
    uint32_t pokey_rng_state_ = 0x51A79EEDu;
    int32_t pokey_cycle_ticks_ = 0;
    uint32_t pokey_wave_count_ = 0;
    bool pokey_wave_sfx_pending_ = false;
    uint32_t bridge_rng_seed_ = 0xB81D9E51u;
    uint32_t bridge_rng_state_ = 0xB81D9E51u;
};

}  // namespace hb::game
