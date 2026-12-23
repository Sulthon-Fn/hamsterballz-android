#pragma once

#include "core/MeshWorldLoader.hpp"
#include "game/EventDispatcher.hpp"
#include "math/MathTypes.hpp"
#include "physics/BallPhysics.hpp"
#include "physics/CollisionWorld.hpp"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace hb::game {

enum class DynamicEntityKind : uint8_t {
    BadBall = 0,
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
    Trode,
    PopCylinder,
    SkyPillar,
    Gear,
    BigGear,
    Rotator,
    Pendulum,
    Looper,
};

/** Single renderable instance emitted by DynamicWorld for SceneRenderer. */
struct DynamicRenderItem {
    std::string asset_path;  // Relative to assets root: "Meshes/..." or "Levels/..."
    hb::math::Mat4 model_matrix = hb::math::Mat4::identity();
    float alpha = 1.0f;
    bool translucent = false;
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

    float radius = 35.0f;
    float scale = 1.0f;
    float phase = 0.0f;
    float anim_angle = 0.0f;
    float prev_anim_angle = 0.0f;
    float direction_sign = 1.0f;

    float param_chase = 250.0f;
    float param_home = 375.0f;
    float param_speed = 1.0f;

    bool flag_up = false;
    bool flag_super = false;
    bool flag_slow = false;

    bool active = true;
    bool consumed = false;
    int32_t cooldown_ticks = 0;
    int32_t action_ticks = 0;

    std::vector<hb::math::Vec3> path_points;
    size_t path_index = 0;
    float path_t = 0.0f;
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
    void clear();

    /** Populates dynamic entities from a loaded .MESHWORLD and its stem (e.g. "Level2"). */
    void build_from_meshworld(const hb::core::MeshWorld& world, std::string_view level_stem);

    /** Restores all entities to their initial spawn state (e.g. on RetryRace). */
    void reset();

    /** Advances decorative/kinematic animations without affecting player physics. */
    void step_idle();

    /** Advances entities by one fixed 100 Hz tick and resolves interactions with the player ball. */
    void step_fixed(hb::physics::BallState& ball,
                    const hb::physics::CollisionWorld& world,
                    int32_t& out_bonus_ticks,
                    std::vector<GameEvent>* out_events = nullptr);

    /** Collects interpolated render items for all visible dynamic entities. */
    void collect_render_items(float interp_alpha, std::vector<DynamicRenderItem>& out_items) const;

    /** Collects unique relative asset paths referenced by active entities (for preloading). */
    [[nodiscard]] std::vector<std::string> unique_asset_paths() const;

    [[nodiscard]] const std::vector<DynamicEntity>& entities() const noexcept { return entities_; }
    [[nodiscard]] std::vector<DynamicEntity>& entities_mut() noexcept { return entities_; }
    [[nodiscard]] size_t size() const noexcept { return entities_.size(); }
    [[nodiscard]] bool empty() const noexcept { return entities_.empty(); }

    /** Counts entities matching a given kind. */
    [[nodiscard]] size_t count_kind(DynamicEntityKind kind) const noexcept;

private:
    void step_kinematic_only(DynamicEntity& e);
    static void clamp_vec_finite(hb::math::Vec3& v, float max_len);

    std::vector<DynamicEntity> initial_entities_;
    std::vector<DynamicEntity> entities_;
};

}  // namespace hb::game
