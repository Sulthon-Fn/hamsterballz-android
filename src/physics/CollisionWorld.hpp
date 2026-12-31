#pragma once

#include "core/MeshWorldLoader.hpp"
#include "math/MathTypes.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace hb::physics {

/** Classified event / surface tag parsed from geom name prefixes (N:, E:). */
enum class TriggerKind : uint8_t {
    None = 0,
    Goal,          // N:GOAL
    Water,         // N:WATER
    Tarpit,        // N:TARPIT
    NoControl,     // N:NOCONTROL
    Bumper,        // N:BUMPER*
    Ice,           // N:ICE*
    Limit,         // E:LIMIT / E:LIMITX / E:LIMITZ / E:LIMITPIPE*
    NoDizzy,       // E:NODIZZY<TIME>N</TIME>
    Jump,          // E:JUMP
    DropIn,        // E:DROPIN
    PopOut,        // E:POPOUT
    PipeBonk,      // E:PIPEBONK
    Shrink,        // E:SHRINK
    Grow,          // E:GROW
    Swallow,       // E:SWALLOW
    Trajectory,    // E:TRAJECTORY<X>..<Y>..<Z>
    Break,         // E:BREAK
    SafeSwitch,    // E:SAFESWITCH
    Action,        // E:ACTION
    Gravity,       // E:GRAVITY<TYPE>NORMAL|X|Z</TYPE>
    HelpInertia,   // E:HELPINERTIA
    UnhelpInertia, // E:UNHELPINERTIA
    JumpFirst,     // N:JUMPFIRST (Odd Race JUMPPIPE1)
    JumpSecond,    // N:JUMPSECOND (Odd Race JUMPPIPE2)
    PipeRandom,    // E:PIPERANDOM (Odd Race PIPERANDOM1/2)
    Launch,        // E:LAUNCH (Master Race LAUNCHPOINT cannon)
    Zoop,          // E:ZOOP (Neon Race tube boost SFX/cue)
    LightsOff,     // E:LIGHTSOFF (Neon Race CP A lights off trigger)
    LightsOn,      // E:LIGHTSON (Neon Race CP A lights on trigger)
    CallHammer,    // E:CALLHAMMER (Expert/Master Race hammer spawn/alert trigger)
    HammerChase,   // E:HAMMERCHASE (Expert/Master Race hammer ambush reveal trigger)
    ActivateSaw1,  // E:ACTIVATESAW1 (Expert Race CP C split-drop bridge 1 trigger)
    ActivateSaw2,  // E:ACTIVATESAW2 (Expert Race CP D split-drop bridge 2 trigger)
    AlertSaw1,     // E:ALERTSAW1 (Expert Race CP C sawblade alert trigger)
    AlertSaw2,     // E:ALERTSAW2 (Toob Race Fallout circular cutout 4s opening trigger)
    TrapPop,       // E:TRAPPOP (Sky Race CP H trapdoor pop + FollowBall chaser spawn)
    Branch,        // E:BRANCH(X) (Toob Race pipe branch teleport)
    GenericEvent,  // Any other E:* trigger
};

/** Single collision or trigger triangle extracted from a .MESHWORLD geom. */
struct CollisionTriangle {
    hb::math::Vec3 v0;
    hb::math::Vec3 v1;
    hb::math::Vec3 v2;
    /** Unit geometric normal: normalize((v1 - v0) x (v2 - v0)). */
    hb::math::Vec3 normal;
    hb::math::AABB bounds;
    uint32_t geom_index = 0;
    TriggerKind trigger = TriggerKind::None;
    /** True for E: invisible event volumes (pass-through triggers, not solid blockers). */
    bool is_trigger_only = false;
    /** True for single-sided front-face-only surfaces (floors/decks, pipe triggers, PopOut portal walls, dynamic prefabs). */
    bool single_sided = false;
    /** True for steep curved ribbon triangles inside a long E:HELPINERTIA..E:UNHELPINERTIA span (Race 15 CP(A)). */
    bool is_curved_adhesion = false;
    /** Parsed <TIME> parameter (e.g. E:NODIZZY<TIME>100</TIME>). */
    int32_t param_time = 0;
    /** Parsed <X><Y><Z> vector (e.g. E:TRAJECTORY). */
    hb::math::Vec3 param_vec{};
    /** Parsed 2-char filter tag (e.g. "(B" for E:SAFESWITCH(B)). */
    std::string param_tag;
    /** Parsed <SCORE> value (e.g. E:ACTION<SCORE>500</SCORE>). */
    int32_t param_score = 0;
    /** Parsed <ONCE>TRUE</ONCE> flag (e.g. E:ACTION). */
    bool param_once = false;
};

struct SweepHit {
    bool hit = false;
    /** Normalized time of impact in [0, 1]. */
    float toi = 1.0f;
    /** Effective outward normal facing the sphere center (double-sided, no backface culling). */
    hb::math::Vec3 normal{0.0f, 1.0f, 0.0f};
    /** Closest contact point on the triangle surface. */
    hb::math::Vec3 contact_point{};
    /** Positive penetration depth if the sphere started already overlapping the triangle. */
    float penetration = 0.0f;
    uint32_t triangle_index = 0;
    uint32_t geom_index = 0;
    TriggerKind trigger = TriggerKind::None;
    int32_t param_time = 0;
    hb::math::Vec3 param_vec{};
    std::string param_tag;
    int32_t param_score = 0;
    bool param_once = false;
    hb::math::Vec3 surface_velocity{0.0f, 0.0f, 0.0f};
    bool is_dynamic = false;
    bool apply_tangential_carry = true;
    bool is_curved_adhesion = false;
};

/** Instance of a movable/rotating prefab CollisionWorld transformed into world space. */
struct DynamicColliderInstance {
    const class CollisionWorld* local_world = nullptr;
    hb::math::Vec3 prev_position{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 curr_position{0.0f, 0.0f, 0.0f};
    hb::math::Quat prev_rotation = hb::math::Quat::identity();
    hb::math::Quat curr_rotation = hb::math::Quat::identity();
    float scale = 1.0f;
    float bound_radius = 0.0f;
    bool solid = true;
    bool apply_tangential_carry = true;
};

struct RaycastHit {
    float distance = 0.0f;
    hb::math::Vec3 point{};
    hb::math::Vec3 normal{0.0f, 1.0f, 0.0f};
    uint32_t triangle_index = 0;
    uint32_t geom_index = 0;
    TriggerKind trigger = TriggerKind::None;
    bool is_curved_adhesion = false;
};

struct TriggerOverlap {
    TriggerKind kind = TriggerKind::None;
    uint32_t geom_index = 0;
    std::string geom_name;
    hb::math::Vec3 contact_point{};
    hb::math::Vec3 normal{0.0f, 1.0f, 0.0f};
    hb::math::Vec3 plane_normal{0.0f, 1.0f, 0.0f};
    int32_t param_time = 0;
    hb::math::Vec3 param_vec{};
    std::string param_tag;
    int32_t param_score = 0;
    bool param_once = false;
};

struct Safespot {
    std::string name;
    hb::math::Vec3 position{};
};

/**
 * Pure C++20 octree-accelerated collision and raycasting world built from
 * hb::core::MeshWorld (SPEC_M2.md §2).
 *
 * Implements SpatialTree broad-phase (max_depth = 6, leaf_size = 0.1f, scale = 0.9f)
 * and SpatialTree_TestFace swept-sphere narrow-phase with NO backface culling.
 */
class CollisionWorld {
public:
    static constexpr int kMaxOctreeDepth = 6;
    static constexpr float kMinLeafSize = 0.1f;
    static constexpr size_t kMaxLeafTriangles = 16;

    /** Builds octree broad-phase, trigger index, START points, and SAFESPOTs from MeshWorld. */
    void build_from_meshworld(const hb::core::MeshWorld& world, bool single_sided_all = false);

    /** Builds a simple collision world directly from custom triangles (for synthetic tests). */
    void build_from_triangles(std::vector<CollisionTriangle> triangles,
                              std::vector<Safespot> safespots = {},
                              std::vector<std::string> geom_names = {},
                              bool single_sided_all = false);

    void clear();

    /**
     * Swept-sphere vs solid level triangles (SpatialTree_TestFace semantics).
     * Tests interior, edges, and vertices in normalized radius-1 space with NO backface culling
     * and velocity gate dot(disp, normal_eff) <= 0.
     */
    [[nodiscard]] SweepHit sweep_sphere(const hb::math::Vec3& origin,
                                        const hb::math::Vec3& displacement,
                                        float radius) const;

    /** Swept-sphere against static world plus transformed dynamic prefab colliders. */
    [[nodiscard]] SweepHit sweep_sphere_with_dynamics(
        const hb::math::Vec3& origin,
        const hb::math::Vec3& displacement,
        float radius,
        std::span<const DynamicColliderInstance> dynamics,
        float time_start = 0.0f) const;

    /**
     * Double-sided raycast against solid triangles (and optionally E: triggers).
     * Returns std::nullopt on miss (clean C++20 alternative to Mesh_FindClosestCollision's 994-unit miss).
     */
    [[nodiscard]] std::optional<RaycastHit> raycast(const hb::math::Vec3& origin,
                                                    const hb::math::Vec3& direction,
                                                    float max_distance,
                                                    bool include_triggers = false) const;

    /** Raycast against static world plus transformed dynamic prefab colliders. */
    [[nodiscard]] std::optional<RaycastHit> raycast_with_dynamics(
        const hb::math::Vec3& origin,
        const hb::math::Vec3& direction,
        float max_distance,
        std::span<const DynamicColliderInstance> dynamics,
        bool include_triggers = false) const;

    /** Finds all E: and N: trigger/interactive triangles overlapping the sphere at (center, radius). */
    [[nodiscard]] std::vector<TriggerOverlap> query_triggers(const hb::math::Vec3& center,
                                                             float radius) const;

    /** Trigger query across static world plus transformed dynamic prefab colliders. */
    [[nodiscard]] std::vector<TriggerOverlap> query_triggers_with_dynamics(
        const hb::math::Vec3& center,
        float radius,
        std::span<const DynamicColliderInstance> dynamics) const;

    /**
     * Locates a START refpoint (e.g. "START1-1") and probes downward along gravity_dir
     * so the ball spawns cleanly on the track surface (SPEC_M2.md §2.4).
     */
    [[nodiscard]] std::optional<hb::math::Vec3> find_spawn_position(
        float ball_radius,
        const hb::math::Vec3& gravity_dir = {0.0f, -1.0f, 0.0f},
        const std::string& preferred_start = "START1-1") const;

    /**
     * Mirrors Ball_FindClosestRespawnPoint (0x00405190): finds the nearest SAFESPOT to the
     * ball's Last Grounded Position (LGP) satisfying height gate:
     *   lgp.y - (ball_radius + 2.0f) < safespot.y
     * Supports E:SAFESWITCH(X) 2-char filter (e.g. "(B") and [X]/[Z] gravity-plane tags.
     */
    [[nodiscard]] std::optional<hb::math::Vec3> find_closest_safespot(
        const hb::math::Vec3& lgp,
        float ball_radius,
        const std::string& safespot_filter = "",
        int32_t gravity_plane = 0) const;

    /** Locates any named Section 1 refpoint (case-insensitive trimmed exact match). */
    [[nodiscard]] std::optional<hb::math::Vec3> find_ref_point(const std::string& name) const;

    /** Classifies a geom name ("N:GOAL", "E:NODIZZY<TIME>100</TIME>", etc.) into TriggerKind. */
    [[nodiscard]] static TriggerKind classify_trigger_name(const std::string& name,
                                                           int32_t* out_time = nullptr,
                                                           hb::math::Vec3* out_vec = nullptr,
                                                           std::string* out_tag = nullptr,
                                                           int32_t* out_score = nullptr,
                                                           bool* out_once = nullptr);

    [[nodiscard]] const std::vector<CollisionTriangle>& solid_triangles() const {
        return solid_triangles_;
    }
    [[nodiscard]] const std::vector<CollisionTriangle>& trigger_triangles() const {
        return trigger_triangles_;
    }
    [[nodiscard]] const std::vector<Safespot>& safespots() const { return safespots_; }
    [[nodiscard]] const hb::math::AABB& world_bounds() const { return world_bounds_; }
    [[nodiscard]] float min_valid_floor_y() const noexcept { return min_valid_floor_y_; }
    [[nodiscard]] float dead_border_y() const noexcept { return dead_border_y_; }
    [[nodiscard]] float bounding_radius() const noexcept { return bounding_radius_; }
    [[nodiscard]] size_t octree_node_count() const { return nodes_.size(); }
    [[nodiscard]] const std::string& geom_name(uint32_t geom_index) const;

private:
    struct SpatialNode {
        hb::math::AABB bounds;
        int32_t children[8] = {-1, -1, -1, -1, -1, -1, -1, -1};
        std::vector<uint32_t> tri_indices;
        bool is_leaf = true;
    };

    void classify_single_sided_triangles(bool single_sided_all);
    void classify_curved_adhesion_triangles();
    void rebuild_octree();
    int32_t build_node_recursive(const hb::math::AABB& bounds,
                                 const std::vector<uint32_t>& indices,
                                 int depth);
    void query_octree_aabb(int32_t node_idx,
                           const hb::math::AABB& query,
                           std::vector<uint32_t>& out_indices) const;
    void query_octree_ray(int32_t node_idx,
                          const hb::math::Vec3& origin,
                          const hb::math::Vec3& inv_dir,
                          float max_dist,
                          std::vector<uint32_t>& out_indices) const;

    std::vector<CollisionTriangle> solid_triangles_;
    std::vector<CollisionTriangle> trigger_triangles_;
    std::vector<SpatialNode> nodes_;
    std::vector<std::string> geom_names_;
    std::vector<Safespot> start_points_;
    std::vector<hb::math::Vec3> start_decal_positions_;
    std::vector<Safespot> safespots_;
    std::vector<Safespot> named_ref_points_;
    hb::math::AABB world_bounds_{};
    float min_valid_floor_y_ = 0.0f;
    float dead_border_y_ = -1e6f;
    float bounding_radius_ = 0.0f;
    mutable std::vector<uint32_t> scratch_candidates_;
    mutable std::vector<uint32_t> visited_stamp_;
    mutable uint32_t current_stamp_ = 0;
};

}  // namespace hb::physics
