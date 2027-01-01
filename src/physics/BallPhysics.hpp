#pragma once

#include "math/MathTypes.hpp"
#include "physics/CollisionWorld.hpp"

#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace hb::physics {

/** Active gravity plane (Ball+0x748, SPEC_M2.md §1.3). */
enum class GravityPlane : int32_t {
    StandardY = 0,  // (0, -1, 0) — all normal races
    TiltedX = 1,    // (-1, 0, 0) — Up Race (E:GRAVITY(X))
    PlaneZ = 2,     // (0, 0, +1) — Odd Race (E:GRAVITY(Z))
};

/** Selected hamster inner mesh frame (SPEC_M2.md §5.3 + M3B-2 full animation states). */
enum class HamsterAnimFrame : uint8_t {
    Waiting = 0,        // Hamster-Waiting.MESH
    Trot1 = 1,          // Hamster-Trot1.MESH
    Trot2 = 2,          // Hamster-Trot2.MESH
    Trot3 = 3,          // Hamster-Trot3.MESH
    StrideNeutral = 4,  // Hamster.MESH (4th frame in running stride)
    Dizzy = 5,          // Hamster wobbling while Dizzy.MESH spins overhead
    Victory = 6,        // Hamster.MESH hopping/spinning on GoalReached
};

/** Recorded gameplay event emitted during a physics tick (for tests, HUD, audio). */
struct PhysicsEvent {
    enum class Type : uint8_t {
        WallBounce,
        FloorContact,
        TriggerEntered,
        DizzyTriggered,
        Shattered,
        Respawned,
        GoalReached,
    };

    Type type = Type::FloorContact;
    TriggerKind trigger = TriggerKind::None;
    std::string detail;
    hb::math::Vec3 position{};
    hb::math::Vec3 normal{};
    float impact_speed = 0.0f;
};

/** Per-star world pose for the orbiting golden halo (respawn & brief medium-fall dizzy). */
struct OrbitingStarPose {
    hb::math::Vec3 world_pos{0.0f, 0.0f, 0.0f};
    float self_spin_rad = 0.0f;
    float scale = 0.0f;
    float alpha = 0.0f;
};

/**
 * Complete runtime state of a Hamsterball player/AI ball.
 * Follows verified SPEC_M2.md constants (100 Hz fixed tick, units-per-tick velocity).
 */
struct BallState {
    // Verified Athena Engine constants (SPEC_M2.md §1.1-1.5)
    static constexpr float kFixedDt = 0.01f;             // 100 Hz (App+0x16C = 100)
    static constexpr int kMaxSubstepsPerFrame = 10;      // App_Run catch-up cap
    static constexpr float kNormalRadius = 26.0f;        // Ball+0x284 (player default)
    static constexpr float kShrunkRadius = 13.0f;        // Ball_Shrink (Odd Race)
    static constexpr float kEightBallRadius = 35.0f;     // Ball_InitPhysicsDefaults (8-ball)
    static constexpr float kDefaultMaxSpeed = 5.0f;      // Ball+0x188 player default (500 units/s at 100 Hz)
    static constexpr float kShrunkMaxSpeed = 2.5f;       // Ball_Shrink
    static constexpr float kHardSpeedLimit = 1000.0f;    // CollisionMesh+0xC70
    static constexpr float kFrictionDamping = 0.555f;    // CollisionMesh+0xC68
    static constexpr float kAirDamping = 0.99445f;       // (1 - dt) + (1 - 0.555) * dt (verified RE)
    static constexpr float kGroundRollingDamping = 0.989f;  // calibrated tangential ground drag (unconfirmed in RE)
    static constexpr float kIceRollingDamping = 0.9934f;    // glass/ice rolling drag: 50% closer to kGroundRollingDamping (was 0.9978)
    static constexpr float kIceInputTraction = 0.60f;       // glass/ice input traction: 50% closer to 1.0 (was 0.20)
    static constexpr float kSawSlowSpeedMult = 0.55f;       // 45% speed reduction while slowed by handsaw
    static constexpr int32_t kSawSlowDurationTicks = 120;   // 1.20 s temporary slow @ 100 Hz (0.90s full + 0.30s smooth recovery)
    static constexpr int32_t kSawSlowRecoveryTicks = 30;    // 0.30 s smooth blend back to 1.0x
    static constexpr int32_t kShatterHoldTicks = 100;       // 1.00 s shatter camera hold before respawn @ 100 Hz
    static constexpr int kOrbitStarCount = 6;               // golden 5-pointed stars orbiting hamster
    static constexpr int32_t kRespawnStarsTotalTicks = 150; // 1.50 s respawn star halo @ 100 Hz
    static constexpr int32_t kMediumFallStarsTicks = 50;    // 0.50 s brief stars on medium fall slow
    static constexpr int32_t kStarScaleInTicks = 15;        // 0.15 s scale-in ramp
    static constexpr int32_t kStarScaleOutTicks = 22;       // 0.22 s scale-out/fade-out ramp
    static constexpr int32_t kRespawnGraceTicks = 280;      // 2.80 s AI respawn protection (1.0s stun + 1.8s post-stun)
    static constexpr int32_t kAiBumpLgpLockTicks = 60;      // 0.60 s freeze on LGP recording after an 8-ball bump
    static constexpr float kFatalFallHeight = 270.0f;       // fatal fall shatter threshold (0.75x of old 360.0)
    static constexpr float kMediumFallHeight = kFatalFallHeight * 0.5f;  // 135.0f: 40% slow debuff threshold
    static constexpr float kFatalImpactNormalSpeed = 10.4f;       // sqrt(0.75) * old 12.0 impact-speed shatter threshold
    static constexpr float kFatalImpactSpeedMinFallRadii = 6.0f;  // 0.75 * old 8.0 radii min fall for impact-speed shatter
    static constexpr float kMediumFallSlowFactor = 0.60f;   // 40% slow (60% effective speed) on medium-height landing
    static constexpr int32_t kMediumFallSlowTicks = 50;     // 0.50 s medium-fall slow duration @ 100 Hz
    static constexpr float kInputDriveGain = 0.40f;      // calibrated drive gain on 0.12/0.18 input (unconfirmed in RE)
    static constexpr float kGravityPerTick = 0.120f;     // calibrated grounded baseline gravity (state = 1.25)
    static constexpr float kAirGravityPerTick = 0.170f;  // calibrated freefall gravity (state = 5.0)
    static constexpr float kGravityStateGroundMin = 1.25f;      // Ball_Update _DAT_004CF434 (verified RE)
    static constexpr float kGravityStateSweatMin = 0.25f;       // Ball_Update _DAT_004CF380 (verified RE)
    static constexpr float kGravityStateAirMax = 5.0f;          // Ball+0x2A4 default (verified RE)
    static constexpr float kGravityStateHelpInertiaMax = 2.5f;  // E:HELPINERTIA (verified RE)
    static constexpr float kWallRestitution = 0.38f;     // calibrated wall bounce elasticity (unconfirmed in RE)
    static constexpr float kFloorRestitution = 0.20f;    // calibrated floor bounce elasticity (unconfirmed in RE)
    // Race 15 CP(A) curved ribbon traction & adhesion tuning (isolated via CollisionTriangle::is_curved_adhesion)
    static constexpr float kCurvedMinFloorNormalY = 0.22f;
    static constexpr float kCurvedSnapMaxGap = 7.5f;
    static constexpr float kCurvedAdhesionBase = 0.07f;
    static constexpr float kCurvedAdhesionSpeedGain = 0.018f;
    static constexpr float kCurvedSlopeSlipCompSteer = 0.75f;
    static constexpr float kCurvedSlopeSlipCompCoast = 0.58f;
    static constexpr float kCurvedLateralGripRate = 0.10f;
    static constexpr float kCurvedCoastDownhillDamp = 0.045f;
    static constexpr float kMeshBaseRadius = 27.0f;      // Sphere.MESH scale denominator (0x4CF39C)
    static constexpr float kHeadingDeadzoneSpeed = 0.06f; // low-speed heading deadzone (units/tick) to prevent jitter
    static constexpr float kYawDampRateInput = 24.0f;     // exponential heading turn rate while steering (1/s)
    static constexpr float kYawDampRateCoast = 12.0f;     // exponential heading turn rate while coasting (1/s)
    static constexpr hb::math::Vec3 kHamsterLocalForward{0.0f, 0.0f, -1.0f};  // Hamster-*.MESH nose faces -Z
    static constexpr int kMaxSlideIterations = 3;        // CollisionMesh+0xC60

    // Core kinematics (world units; velocity is in world units per 100 Hz tick)
    hb::math::Vec3 position{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 prev_position{0.0f, 0.0f, 0.0f};
    /** Persistent physics velocity (CollisionMesh+0xCA4..0xCAC), units/tick. */
    hb::math::Vec3 velocity{0.0f, 0.0f, 0.0f};
    /** Ephemeral force accumulator (Ball+0x170..0x178), cleared every tick. */
    hb::math::Vec3 force_accum{0.0f, 0.0f, 0.0f};

    float radius = kNormalRadius;
    float max_speed = kDefaultMaxSpeed;
    float speed_scale = 1.0f;
    float gravity_scale = 1.0f;
    float gravity_state = kGravityStateGroundMin;
    float gravity_magnitude = kGravityStateAirMax;
    float friction_damping = kFrictionDamping;
    GravityPlane gravity_plane = GravityPlane::StandardY;

    // Ground, LGP, and surface flags
    bool on_ground = false;
    bool on_curved_adhesion = false;
    hb::math::Vec3 ground_normal{0.0f, 1.0f, 0.0f};
    /** Last Grounded Position (Ball+0x2DC..0x2E4), updated only during stable grounded contact. */
    hb::math::Vec3 last_grounded_pos{0.0f, 0.0f, 0.0f};
    bool has_lgp = false;
    /** Locked anti-skip respawn point captured during stable grounded rolling in current zone. */
    hb::math::Vec3 last_valid_safespot{0.0f, 0.0f, 0.0f};
    bool has_last_valid_safespot = false;
    std::string last_valid_safespot_filter;
    GravityPlane last_valid_gravity_plane = GravityPlane::StandardY;
    bool last_valid_is_shrunk = false;
    float last_valid_safespot_radius = kNormalRadius;

    bool sweat_flag = false;            // Ball+0x260 (grip-climbing on steep slopes)
    bool sweat_flash_active = false;    // ToggleTimer.active (+0x268)
    int32_t sweat_flash_counter = 0;    // ToggleTimer.counter (+0x270, period = 20)

    bool is_shrunk = false;             // Ball+0xC4C (Odd Race E:SHRINK/E:GROW)
    bool in_tube = false;               // Ball+0x324 (0.0x input force)
    bool on_ice = false;                // Ball+0xC5C (0.20x input force)
    int32_t ice_timer = 0;              // Ball+0xC5C / Ball+0x317 (15-tick grace timer on N:GLASS / N:ICE)
    bool in_water = false;              // Ball+0x2D5
    int32_t water_timer = 0;            // Ball+0x2D8 (10 ticks)
    bool in_tarpit = false;             // Ball+0x2CC (permanent force_disable until respawn)
    bool goal_reached = false;          // N:GOAL

    // Dizzy, shatter, fall-off & respawn state machine (SPEC_M2.md §1.7)
    bool death_pending = false;         // Ball+0x2E9 (sticky until respawn)
    bool needs_respawn = false;         // Ball+0x2E8
    int32_t bounce_count = 0;           // Ball+0x2EC
    int32_t impact_count = 0;           // Ball+0x2F0 (100 -> 0; >=81 blocks input, 1..80 = 0.25x)
    int32_t dizzy_immunity_timer = 0;   // Ball+0x2F4 (E:NODIZZY<TIME>)
    int32_t no_control_timer = 0;       // Ball+0x808 (N:NOCONTROL, E:JUMP)
    int32_t jump_cooldown = 0;          // E:JUMP 10-tick cooldown
    int32_t low_gravity_ticks = 0;      // E:JUMP low-gravity window (0.002x until landing)
    int32_t dropin_cooldown = 0;        // E:DROPIN 50-tick cooldown
    int32_t popout_cooldown = 0;        // E:POPOUT 50-tick cooldown
    int32_t pipebonk_cooldown = 0;      // E:PIPEBONK 10-tick cooldown
    int32_t launch_cooldown = 0;        // E:LAUNCH cannon cooldown (Master Race)
    int32_t zoop_cooldown = 0;          // E:ZOOP cooldown (Neon Race)
    int32_t gravity_shift_cooldown = 0; // E:GRAVITY transition debounce
    int32_t branch_cooldown = 0;        // E:BRANCH pipe teleport cooldown (Toob Race)
    int32_t tarpit_timer = 0;           // ticks trapped in N:TARPIT before shatter
    int32_t death_pending_ticks = 0;    // safety counter for E:LIMIT / E:SAFESWITCH fall
    int32_t slow_timer = 0;             // temporary slow effect duration (ticks)
    float slow_factor = 1.0f;           // active speed scale while slow_timer > 0
    int32_t slow_recovery_ticks = kSawSlowRecoveryTicks;  // 0 = hard duration (medium fall), >0 = smooth blend
    int32_t airborne_ticks = 0;
    float fall_distance = 0.0f;
    float air_peak_height = 0.0f;
    bool has_air_peak = false;

    /** E:SAFESWITCH(X) 2-char filter (e.g. "(B"), persisted across respawns (Ball+0xC2C). */
    std::string safespot_filter;
    /** Accumulated race score (E:JUMP, E:DROPIN, E:PIPEBONK, E:POPOUT, E:ACTION). */
    int32_t score = 0;
    /** Geom indices of E:ACTION<ONCE>TRUE</ONCE> triggers already consumed this race. */
    std::vector<uint32_t> once_triggered_geoms;

    bool is_stunned = false;            // Ball+0x2F9 (respawn stun)
    bool show_stars = false;            // Ball+0x2F8 (8 converging stars)
    float alpha = 1.0f;                 // Ball+0x2FC (0.0 -> 1.0 fade-in)
    float prev_alpha = 1.0f;
    int32_t stun_timer = 0;             // Ball+0x300 (150 -> 0)
    int32_t respawn_grace_ticks = 0;    // Anti-spawn-camp protection window vs AI 8-balls
    int32_t ai_bump_lgp_lock_ticks = 0; // Prevents recording cliff-lip LGP immediately after an 8-ball bump

    int32_t dizzy_total_count = 0;
    int32_t broken_total_count = 0;

    // Camera smooth display target (Ball+0x758..0x769)
    hb::math::Vec3 display_pos{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 prev_display_pos{0.0f, 0.0f, 0.0f};
    float cam_follow_factor = 1.0f;     // Ball+0x764
    bool cam_snap_flag = false;         // Ball+0x769

    // Visual transforms for Sphere.MESH & Hamster-*.MESH (SPEC_M2.md §5)
    hb::math::Quat sphere_rotation = hb::math::Quat::identity();
    hb::math::Quat prev_sphere_rotation = hb::math::Quat::identity();
    float visual_scale = kNormalRadius / kMeshBaseRadius;
    float prev_visual_scale = kNormalRadius / kMeshBaseRadius;
    hb::math::Vec3 visual_up{0.0f, 1.0f, 0.0f};
    hb::math::Vec3 prev_visual_up{0.0f, 1.0f, 0.0f};
    float hamster_yaw = 0.0f;           // smoothed facing angle (radians)
    float prev_hamster_yaw = 0.0f;
    float hamster_target_yaw = 0.0f;    // Ball+0x198
    bool hamster_yaw_forced = false;    // Ball+0x19C (faster turn when input active)
    float hamster_anim_phase = 0.0f;    // Ball+0x150 ([0, 4) cycle)
    float hamster_stride_phase = 0.0f;  // continuous monotonic cumulative stride phase
    HamsterAnimFrame hamster_frame = HamsterAnimFrame::Waiting;
    float hamster_pitch = 0.0f;         // run lean / accel pitch / airborne pitch (radians)
    float prev_hamster_pitch = 0.0f;
    float hamster_bank = 0.0f;          // turn banking & dizzy sway roll (radians)
    float prev_hamster_bank = 0.0f;
    float hamster_bob = 0.0f;           // subtle idle breathing & run stride vertical bob
    float prev_hamster_bob = 0.0f;
    float hamster_idle_time = 0.0f;     // continuous clock for idle breathing & dizzy wobble
    float hamster_spin_speed = 0.0f;
    float hamster_run_blend = 0.0f;     // [0..1] smooth crossfade: idle -> running
    float hamster_air_blend = 0.0f;     // [0..1] smooth crossfade: grounded -> airborne
    float hamster_dizzy_blend = 0.0f;   // [0..1] smooth crossfade: normal -> dizzy/slow
    float prev_horiz_speed = 0.0f;      // previous horizontal speed for smooth accel lean
    float landing_squash = 0.0f;        // subtle visual landing/bounce recoil spring (0 = neutral)
    float prev_landing_squash = 0.0f;
    float landing_squash_vel = 0.0f;

    // M3B-2 visual FX states (dizzy halo, orbiting stars, shatter break halves, victory hop)
    int32_t shatter_hold_ticks = 0;     // 100 ticks = 1.0s camera hold before respawn
    int32_t shatter_fx_ticks = 0;       // 100 ticks = 1.0s shatter halves FX
    hb::math::Vec3 shatter_origin{0.0f, 0.0f, 0.0f};
    float dizzy_halo_angle = 0.0f;
    float prev_dizzy_halo_angle = 0.0f;
    float victory_anim_time = 0.0f;
    float prev_victory_anim_time = 0.0f;
    int32_t star_orbit_ticks = 0;       // active countdown for orbiting star halo
    int32_t star_orbit_duration = 0;    // total duration of current star cycle (for scale-in ramp)
    float star_orbit_angle = 0.0f;      // continuous orbit angle around up_dir()
    float prev_star_orbit_angle = 0.0f;
    float star_orbit_time = 0.0f;       // continuous clock for vertical bob & self-spin
    float prev_star_orbit_time = 0.0f;

    uint64_t tick_count = 0;

    [[nodiscard]] bool is_shattered() const noexcept { return needs_respawn; }
    [[nodiscard]] bool has_ai_respawn_protection() const noexcept {
        return is_stunned || respawn_grace_ticks > 0;
    }
    [[nodiscard]] bool orbit_stars_active() const noexcept {
        return !needs_respawn && (show_stars || star_orbit_ticks > 0 || impact_count > 0);
    }

    /** Computes world-space poses for the golden orbiting star halo (empty when inactive). */
    [[nodiscard]] std::vector<OrbitingStarPose> compute_orbiting_stars(float interp_alpha = 1.0f) const;

    [[nodiscard]] hb::math::Vec3 gravity_dir() const;
    [[nodiscard]] hb::math::Vec3 up_dir() const { return -gravity_dir(); }
    [[nodiscard]] float mesh_scale() const { return radius / kMeshBaseRadius; }

    /** Computes world transform matrix for Sphere.MESH (and Sphere+Tar.MESH). */
    [[nodiscard]] hb::math::Mat4 sphere_model_matrix(float interp_alpha = 1.0f) const;

    /** Computes non-rolling up-aligned glare shell matrix for RBGlare.MESH. */
    [[nodiscard]] hb::math::Mat4 glare_model_matrix(float interp_alpha = 1.0f) const;

    /** Computes world transform matrix for Hamster-Waiting / Hamster-Trot1..3 / Hamster (counter-rotated). */
    [[nodiscard]] hb::math::Mat4 hamster_model_matrix(float interp_alpha = 1.0f) const;

    /** Computes world transform matrix for spinning Dizzy.MESH halo above the ball. */
    [[nodiscard]] hb::math::Mat4 dizzy_halo_model_matrix(float interp_alpha = 1.0f) const;

    /** Computes world transform matrix for SphereBreak1.MESH (half=0) or SphereBreak2.MESH (half=1). */
    [[nodiscard]] hb::math::Mat4 shatter_half_model_matrix(int half_index, float interp_alpha = 1.0f) const;

    /** Normalized fade-out alpha [0..1] for shatter halves FX. */
    [[nodiscard]] float shatter_fx_alpha(float interp_alpha = 1.0f) const noexcept;

    /** Computes world-space horizontal forward heading of the hamster mesh (excludes tumble pitch). */
    [[nodiscard]] hb::math::Vec3 hamster_forward_world(float interp_alpha = 1.0f) const;

    /** Computes interpolated center position between prev_position and position. */
    [[nodiscard]] hb::math::Vec3 interpolated_position(float interp_alpha) const {
        const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
        return hb::math::Vec3::lerp(prev_position, position, t);
    }

    /** Computes interpolated camera display target between prev_display_pos and display_pos. */
    [[nodiscard]] hb::math::Vec3 interpolated_display_pos(float interp_alpha) const {
        const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
        return hb::math::Vec3::lerp(prev_display_pos, display_pos, t);
    }

    /** Computes shortest-path slerp of 3D ball rolling quaternion. */
    [[nodiscard]] hb::math::Quat interpolated_sphere_rotation(float interp_alpha) const {
        return hb::math::Quat::slerp(prev_sphere_rotation, sphere_rotation, interp_alpha);
    }

    /** Computes interpolated visual mesh scale (smooth shrink/grow in Race 9 pipes). */
    [[nodiscard]] float interpolated_scale(float interp_alpha) const {
        if (tick_count == 0 && std::abs(visual_scale - prev_visual_scale) < 1e-6f) {
            return mesh_scale();
        }
        const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
        return prev_visual_scale + (visual_scale - prev_visual_scale) * t;
    }

    /** Computes interpolated visual ball radius matching interpolated_scale(). */
    [[nodiscard]] float interpolated_radius(float interp_alpha) const {
        return interpolated_scale(interp_alpha) * kMeshBaseRadius;
    }

    /** Computes interpolated respawn fade-in alpha in [0..1]. */
    [[nodiscard]] float interpolated_alpha(float interp_alpha) const {
        const float t = std::clamp(interp_alpha, 0.0f, 1.0f);
        return std::clamp(prev_alpha + (alpha - prev_alpha) * t, 0.0f, 1.0f);
    }

    /** Computes shortest-path slerp of active gravity up-vector (smooth Race 9 gravity transitions). */
    [[nodiscard]] hb::math::Vec3 interpolated_up_dir(float interp_alpha) const;

    /** Synchronizes all prev_* render states to current states (eliminates teleport/respawn smearing). */
    void sync_render_prev_to_curr(bool snap_visual_smoothers = false) noexcept;
};

/**
 * Pure C++20 fixed-timestep ball physics simulator (SPEC_M2.md §1, §2, §5).
 * No third-party physics library dependencies.
 */
class BallPhysics {
public:
    /** Resets ball at the given world position with snapped camera and neutral state. */
    static void reset(BallState& ball, const hb::math::Vec3& spawn_pos);

    /**
     * Applies a directional force matching Ball_ApplyForceV2 (0x004016F0), including
     * all guard checks, state multipliers, and gravity-plane facing angle update.
     */
    static void apply_force_v2(BallState& ball,
                               const hb::math::Vec3& dir,
                               float magnitude);

    /** Grants dizzy immunity matching Ball_DizzyImmunity (0x00402400). */
    static void grant_dizzy_immunity(BallState& ball, int32_t frames);

    /** Applies a temporary movement slow effect (reduces drive & max speed, recovers smoothly when recovery_ticks > 0). */
    static void apply_temporary_slow(BallState& ball,
                                     int32_t duration_ticks = BallState::kSawSlowDurationTicks,
                                     float factor = BallState::kSawSlowSpeedMult,
                                     int32_t recovery_ticks = BallState::kSawSlowRecoveryTicks);

    /** Applies Odd Race E:SHRINK / E:GROW (0x00402200 / 0x00402270). */
    static void shrink(BallState& ball);
    static void grow(BallState& ball);

    /**
     * Advances a single fixed 100 Hz simulation tick (dt = 0.01f).
     * Emits gameplay/collision events into out_events (if non-null).
     */
    static void step_fixed(BallState& ball,
                           const CollisionWorld& world,
                           std::vector<PhysicsEvent>* out_events = nullptr,
                           std::span<const DynamicColliderInstance> dynamic_colliders = {});

    /**
     * Fixed-timestep accumulator helper for variable-framerate loops (60/90/120/144 Hz).
     * Returns the number of fixed 100 Hz steps executed this frame.
     */
    static int advance_frame(BallState& ball,
                             const CollisionWorld& world,
                             float frame_dt_seconds,
                             float& accumulator_seconds,
                             const hb::math::Vec3& input_dir_3d,
                             float input_magnitude,
                             std::vector<PhysicsEvent>* out_events = nullptr);

    /** Immediately triggers instant shatter, locking position & arming the 1.0s camera hold. */
    static void trigger_shatter(BallState& ball,
                                const char* reason,
                                std::vector<PhysicsEvent>* out_events = nullptr);

    /** Respawns the ball at the nearest qualifying SAFESPOT via LGP (Ball_FindClosestRespawnPoint). */
    static bool respawn_at_safespot(BallState& ball,
                                    const CollisionWorld& world,
                                    std::vector<PhysicsEvent>* out_events = nullptr);

private:
    static void apply_dizzy_trajectory(BallState& ball,
                                       std::vector<PhysicsEvent>* out_events);
    static void process_triggers(BallState& ball,
                                 const CollisionWorld& world,
                                 std::vector<PhysicsEvent>* out_events,
                                 std::span<const DynamicColliderInstance> dynamic_colliders = {});
    static void update_visual_transforms(BallState& ball, const hb::math::Vec3& displacement);
};

}  // namespace hb::physics
