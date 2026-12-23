#pragma once

#include "math/MathTypes.hpp"

#include <cstddef>
#include <cstdint>

#if defined(HAMSTERBALL_HAS_SDL3)
#include <SDL3/SDL_events.h>
#include <SDL3/SDL_gamepad.h>
#endif

namespace hb::input {

enum class InputSourceKind : uint8_t {
    None = 0,
    Keyboard,
    Mouse,
    Gamepad,
    TouchTrackpad,
    VirtualAnalog,
};

/** Unified 2D control vector independent of physical input hardware (SPEC_M2.md §3.2). */
struct InputState2D {
    /** [-1, +1]: -1 = left on screen, +1 = right on screen. */
    float move_x = 0.0f;
    /** [-1, +1]: -1 = up/forward on screen, +1 = down/backward on screen. */
    float move_y = 0.0f;
    /** [0, 1]: analog throttle magnitude (1.0 for keyboard digital keys). */
    float analog_strength = 0.0f;
    /** Effective force scale matching Board_GetInputForce3D (0x41A9A0). */
    float force_scale = 0.0f;
    InputSourceKind source = InputSourceKind::None;
    bool pause_pressed = false;
    bool respawn_pressed = false;
    bool camera_toggle_pressed = false;
};

struct InputConfig {
    float keyboard_force_scale = 0.12f;    // 0x004D03B8 (SPEC_M2.md §3.1)
    float mouse_sensitivity = 0.5f;        // [0, 1] -> force = sens * 0.16 + 0.10 (default 0.18)
    float mouse_deadzone_px = 1.5f;        // Suppress micro-jitter in relative mouse mode
    float mouse_full_scale_px = 24.0f;     // Delta px for full analog strength
    float gamepad_deadzone = 0.15f;        // Scaled radial deadzone for analog sticks
    float touch_full_scale_norm = 0.08f;   // 8% of viewport min dimension = 100% thrust
    bool touch_relative_trackpad = true;   // True: trackpad delta anywhere; False: fixed-anchor stick
    bool virtual_analog_enabled = false;         // True on Android & Desktop --touch-ui (disables legacy trackpad)
    float virtual_analog_deadzone = 0.12f;       // Radial deadzone with smooth rescaling to [0, 1]
    float virtual_analog_radius_norm_h = 0.145f; // Outer ring radius relative to min(viewport_w, viewport_h)
};

/** Screen-pixel geometry for the hybrid-anchor Virtual Analog Stick and bottom-right RESET button. */
struct TouchUiLayout {
    float viewport_w = 1280.0f;
    float viewport_h = 720.0f;
    float ring_radius_px = 104.0f;
    float knob_radius_px = 44.0f;
    float base_cx_px = 151.0f;
    float base_cy_px = 569.0f;
    float origin_min_x_px = 126.0f;
    float origin_max_x_px = 563.0f;
    float origin_min_y_px = 320.0f;
    float origin_max_y_px = 594.0f;
    float zone_max_x_px = 614.0f;
    float zone_min_y_px = 180.0f;
    float reset_x_px = 1082.0f;
    float reset_y_px = 598.0f;
    float reset_w_px = 158.0f;
    float reset_h_px = 68.0f;

    [[nodiscard]] bool analog_zone_contains(float px, float py) const noexcept {
        return px >= 0.0f && px <= zone_max_x_px && py >= zone_min_y_px && py <= viewport_h;
    }
    [[nodiscard]] bool reset_button_contains(float px, float py) const noexcept {
        return px >= reset_x_px && px <= reset_x_px + reset_w_px &&
               py >= reset_y_px && py <= reset_y_px + reset_h_px;
    }
};

/** Snapshot fed directly to HudRenderer to draw the frosted-glass Virtual Analog Stick and RESET button. */
struct VirtualAnalogVisualState {
    bool visible = false;
    bool active = false;
    bool reset_pressed = false;
    float origin_x_px = 0.0f;
    float origin_y_px = 0.0f;
    float knob_x_px = 0.0f;
    float knob_y_px = 0.0f;
    float ring_radius_px = 0.0f;
    float knob_radius_px = 0.0f;
    float axis_x = 0.0f;  // [-1, 1], matches WASD (-1=A, +1=D)
    float axis_y = 0.0f;  // [-1, 1], matches WASD (-1=W, +1=S)
    float reset_x_px = 0.0f;
    float reset_y_px = 0.0f;
    float reset_w_px = 0.0f;
    float reset_h_px = 0.0f;
};

struct WorldForceInput {
    hb::math::Vec3 direction{0.0f, 0.0f, 0.0f};
    float magnitude = 0.0f;
    InputSourceKind source = InputSourceKind::None;
};

/**
 * Cross-platform InputMapper abstracting Desktop Keyboard (WASD + Arrows),
 * Relative Mouse Delta, Android Virtual Touch Trackpad / Stick, and SDL3 Gamepad
 * into a unified 2D control state and camera-relative 3D physics force vector.
 */
class InputMapper {
public:
    explicit InputMapper(const InputConfig& cfg = {});

    void set_config(const InputConfig& cfg) { config_ = cfg; }
    [[nodiscard]] const InputConfig& config() const { return config_; }

    /** Updates active pixel viewport size for Virtual Analog hit-testing and layout scaling. */
    void set_viewport_size(int width, int height);
    /** Enables/disables the hybrid-anchor Virtual Analog Stick (disables legacy relative trackpad when on). */
    void set_virtual_analog_enabled(bool enabled);
    /** Immediately releases active analog/RESET fingers and resets output axis to (0, 0). */
    void reset_virtual_analog();

    [[nodiscard]] static TouchUiLayout compute_touch_ui_layout(
        int viewport_w,
        int viewport_h,
        float radius_norm_h = 0.145f) noexcept;
    [[nodiscard]] VirtualAnalogVisualState virtual_analog_visual_state() const noexcept;
    [[nodiscard]] bool has_active_analog_finger() const noexcept { return analog_active_; }
    [[nodiscard]] int64_t active_analog_finger_id() const noexcept { return analog_finger_id_; }

    /** Clears transient per-tick deltas (mouse motion, touch relative delta, edge buttons). */
    void begin_tick();
    void reset_all();

    // --- Hardware-agnostic feed methods (usable directly in headless unit tests) ---
    void set_keyboard_directions(bool up, bool down, bool left, bool right);
    void feed_mouse_delta(float dx_px, float dy_px);
    void feed_gamepad_axes(float raw_x_norm, float raw_y_norm);
    void feed_touch_down(int64_t finger_id, float norm_x, float norm_y);
    void feed_touch_motion(int64_t finger_id, float norm_x, float norm_y, float dx_norm, float dy_norm);
    void feed_touch_up(int64_t finger_id);
    void feed_touch_cancel(int64_t finger_id);
    void trigger_pause() { pause_edge_ = true; }
    void trigger_respawn() { respawn_edge_ = true; }
    void trigger_camera_toggle() { camera_toggle_edge_ = true; }

    /** Returns true if finger_id started inside a top-corner HUD control zone (RESET/CAM). */
    [[nodiscard]] bool is_touch_control_finger(int64_t finger_id) const;

#if defined(HAMSTERBALL_HAS_SDL3)
    /** Consumes an SDL3 keyboard/mouse/touch/gamepad event. Returns true if handled. */
    bool process_sdl_event(const SDL_Event& ev, bool mouse_captured = true);
    /** Polls connected SDL3 gamepad axes (call once per frame before sample()). */
    void poll_sdl_gamepad(SDL_Gamepad* gamepad);
#endif

    /** Arbitrates all active sources (strongest input wins, mirroring Board_GetInputForce3D). */
    [[nodiscard]] InputState2D sample() const;

    /**
     * Projects a 2D screen-space control vector into a 3D world-space force vector
     * aligned with the active camera basis and perpendicular to gravity_up.
     */
    [[nodiscard]] static WorldForceInput project_to_world_force(
        const InputState2D& state,
        const hb::math::Vec3& cam_right,
        const hb::math::Vec3& cam_forward,
        const hb::math::Vec3& gravity_up = {0.0f, 1.0f, 0.0f});

    /** Computes exact Board_GetInputForce3D mouse/touch force scale: sens * 0.16 + 0.10. */
    [[nodiscard]] float mouse_force_scale() const;

private:
    enum class TouchZone : uint8_t { Trackpad = 0, ResetCorner, CameraCorner };

    struct TrackedFinger {
        bool active = false;
        int64_t id = -1;
        float start_x = 0.0f;
        float start_y = 0.0f;
        float max_travel = 0.0f;
        TouchZone zone = TouchZone::Trackpad;
    };

    static constexpr size_t kMaxTrackedFingers = 8;

    InputConfig config_{};

    // Keyboard directional latches
    bool key_up_ = false;
    bool key_down_ = false;
    bool key_left_ = false;
    bool key_right_ = false;

    // Accumulated relative mouse motion for current tick
    float mouse_dx_ = 0.0f;
    float mouse_dy_ = 0.0f;

    // Gamepad stick ([-1, 1] pre-deadzone)
    float pad_x_ = 0.0f;
    float pad_y_ = 0.0f;

    // Active touch finger state (Android trackpad / virtual stick)
    bool touch_active_ = false;
    int64_t active_finger_ = -1;
    float touch_anchor_x_ = 0.0f;
    float touch_anchor_y_ = 0.0f;
    float touch_cur_x_ = 0.0f;
    float touch_cur_y_ = 0.0f;
    float touch_dx_ = 0.0f;
    float touch_dy_ = 0.0f;

    TrackedFinger fingers_[kMaxTrackedFingers]{};
    int gesture_max_fingers_ = 0;
    bool gesture_any_drag_ = false;

    bool pause_edge_ = false;
    bool respawn_edge_ = false;
    bool camera_toggle_edge_ = false;

    void update_virtual_analog_from_px(float px, float py);

    // Hybrid-anchor Virtual Analog Stick & bottom-right RESET button state (Android / --touch-ui)
    int viewport_w_ = 1280;
    int viewport_h_ = 720;
    bool analog_active_ = false;
    int64_t analog_finger_id_ = -1;
    float analog_origin_x_ = 0.0f;
    float analog_origin_y_ = 0.0f;
    float analog_knob_x_ = 0.0f;
    float analog_knob_y_ = 0.0f;
    float analog_axis_x_ = 0.0f;
    float analog_axis_y_ = 0.0f;
    bool reset_btn_active_ = false;
    int64_t reset_btn_finger_id_ = -1;
    bool reset_btn_inside_ = false;
};

}  // namespace hb::input
