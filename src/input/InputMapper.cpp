#include "input/InputMapper.hpp"

#include <algorithm>
#include <cmath>

#if defined(HAMSTERBALL_HAS_SDL3)
#include <SDL3/SDL_mouse.h>
#endif

namespace hb::input {

InputMapper::InputMapper(const InputConfig& cfg) : config_(cfg) {
    reset_virtual_analog();
}

TouchUiLayout InputMapper::compute_touch_ui_layout(int viewport_w,
                                                   int viewport_h,
                                                   float radius_norm_h) noexcept {
    TouchUiLayout out;
    const float W = static_cast<float>(std::max(viewport_w, 1));
    const float H = static_cast<float>(std::max(viewport_h, 1));
    const float S = std::min(W, H);

    out.viewport_w = W;
    out.viewport_h = H;
    out.ring_radius_px = std::clamp(radius_norm_h, 0.08f, 0.24f) * S;
    out.knob_radius_px = out.ring_radius_px * 0.42f;

    const float margin = 0.065f * S;
    out.base_cx_px = margin + out.ring_radius_px;
    out.base_cy_px = H - (margin + out.ring_radius_px);

    const float pad = 0.03f * S;
    out.origin_min_x_px = out.ring_radius_px + pad;
    out.origin_max_x_px = std::max(out.origin_min_x_px, W * 0.44f);
    out.origin_min_y_px = std::min(out.base_cy_px, H * 0.30f + out.ring_radius_px);
    out.origin_max_y_px = std::max(out.origin_min_y_px, H - out.ring_radius_px - pad);
    out.zone_max_x_px = W * 0.48f;
    out.zone_min_y_px = H * 0.25f;

    out.reset_w_px = 0.22f * S;
    out.reset_h_px = 0.095f * S;
    out.reset_x_px = W - 0.055f * S - out.reset_w_px;
    out.reset_y_px = H - 0.075f * S - out.reset_h_px;
    return out;
}

void InputMapper::set_viewport_size(int width, int height) {
    const int w = std::max(width, 1);
    const int h = std::max(height, 1);
    const bool changed = (w != viewport_w_ || h != viewport_h_);
    viewport_w_ = w;
    viewport_h_ = h;
    if (changed && !analog_active_) {
        const auto layout = compute_touch_ui_layout(
            viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
        analog_origin_x_ = layout.base_cx_px;
        analog_origin_y_ = layout.base_cy_px;
        analog_knob_x_ = layout.base_cx_px;
        analog_knob_y_ = layout.base_cy_px;
    }
}

void InputMapper::set_virtual_analog_enabled(bool enabled) {
    if (config_.virtual_analog_enabled != enabled) {
        config_.virtual_analog_enabled = enabled;
        reset_virtual_analog();
        touch_active_ = false;
        active_finger_ = -1;
        touch_dx_ = 0.0f;
        touch_dy_ = 0.0f;
        for (auto& f : fingers_) {
            f = TrackedFinger{};
        }
        gesture_max_fingers_ = 0;
        gesture_any_drag_ = false;
    }
}

void InputMapper::reset_virtual_analog() {
    const auto layout = compute_touch_ui_layout(
        viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
    analog_active_ = false;
    analog_finger_id_ = -1;
    analog_origin_x_ = layout.base_cx_px;
    analog_origin_y_ = layout.base_cy_px;
    analog_knob_x_ = layout.base_cx_px;
    analog_knob_y_ = layout.base_cy_px;
    analog_axis_x_ = 0.0f;
    analog_axis_y_ = 0.0f;
    reset_btn_active_ = false;
    reset_btn_finger_id_ = -1;
    reset_btn_inside_ = false;
}

VirtualAnalogVisualState InputMapper::virtual_analog_visual_state() const noexcept {
    const auto layout = compute_touch_ui_layout(
        viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
    VirtualAnalogVisualState s;
    s.visible = config_.virtual_analog_enabled;
    s.active = analog_active_;
    s.reset_pressed = reset_btn_active_ && reset_btn_inside_;
    s.origin_x_px = analog_active_ ? analog_origin_x_ : layout.base_cx_px;
    s.origin_y_px = analog_active_ ? analog_origin_y_ : layout.base_cy_px;
    s.knob_x_px = analog_active_ ? analog_knob_x_ : layout.base_cx_px;
    s.knob_y_px = analog_active_ ? analog_knob_y_ : layout.base_cy_px;
    s.ring_radius_px = layout.ring_radius_px;
    s.knob_radius_px = layout.knob_radius_px;
    s.axis_x = analog_axis_x_;
    s.axis_y = analog_axis_y_;
    s.reset_x_px = layout.reset_x_px;
    s.reset_y_px = layout.reset_y_px;
    s.reset_w_px = layout.reset_w_px;
    s.reset_h_px = layout.reset_h_px;
    return s;
}

void InputMapper::update_virtual_analog_from_px(float px, float py) {
    const auto layout = compute_touch_ui_layout(
        viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
    const float r = std::max(layout.ring_radius_px, 1e-4f);
    const float dx = px - analog_origin_x_;
    const float dy = py - analog_origin_y_;
    const float dist = std::hypot(dx, dy);

    if (dist <= r) {
        analog_knob_x_ = px;
        analog_knob_y_ = py;
    } else {
        const float inv = r / dist;
        analog_knob_x_ = analog_origin_x_ + dx * inv;
        analog_knob_y_ = analog_origin_y_ + dy * inv;
    }

    const float clamped = std::min(dist / r, 1.0f);
    const float dz = std::clamp(config_.virtual_analog_deadzone, 0.0f, 0.9f);
    if (clamped <= dz || dist <= 1e-5f) {
        analog_axis_x_ = 0.0f;
        analog_axis_y_ = 0.0f;
        return;
    }

    const float strength = std::clamp((clamped - dz) / (1.0f - dz), 0.0f, 1.0f);
    analog_axis_x_ = (dx / dist) * strength;
    analog_axis_y_ = (dy / dist) * strength;
}

void InputMapper::begin_tick() {
    mouse_dx_ = 0.0f;
    mouse_dy_ = 0.0f;
    touch_dx_ = 0.0f;
    touch_dy_ = 0.0f;
    pause_edge_ = false;
    respawn_edge_ = false;
    camera_toggle_edge_ = false;
}

void InputMapper::reset_all() {
    begin_tick();
    key_up_ = false;
    key_down_ = false;
    key_left_ = false;
    key_right_ = false;
    pad_x_ = 0.0f;
    pad_y_ = 0.0f;
    touch_active_ = false;
    active_finger_ = -1;
    for (auto& f : fingers_) {
        f = TrackedFinger{};
    }
    gesture_max_fingers_ = 0;
    gesture_any_drag_ = false;
    reset_virtual_analog();
}

void InputMapper::set_keyboard_directions(bool up, bool down, bool left, bool right) {
    key_up_ = up;
    key_down_ = down;
    key_left_ = left;
    key_right_ = right;
}

void InputMapper::feed_mouse_delta(float dx_px, float dy_px) {
    mouse_dx_ += dx_px;
    mouse_dy_ += dy_px;
}

void InputMapper::feed_gamepad_axes(float raw_x_norm, float raw_y_norm) {
    pad_x_ = std::clamp(raw_x_norm, -1.0f, 1.0f);
    pad_y_ = std::clamp(raw_y_norm, -1.0f, 1.0f);
}

bool InputMapper::is_touch_control_finger(int64_t finger_id) const {
    if (config_.virtual_analog_enabled) {
        return (analog_active_ && finger_id == analog_finger_id_) ||
               (reset_btn_active_ && finger_id == reset_btn_finger_id_);
    }
    for (const auto& f : fingers_) {
        if (f.active && f.id == finger_id) {
            return f.zone != TouchZone::Trackpad;
        }
    }
    return false;
}

void InputMapper::feed_touch_down(int64_t finger_id, float norm_x, float norm_y) {
    if (config_.virtual_analog_enabled) {
        const auto layout = compute_touch_ui_layout(
            viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
        const float px = norm_x * layout.viewport_w;
        const float py = norm_y * layout.viewport_h;

        if (!reset_btn_active_ && layout.reset_button_contains(px, py)) {
            reset_btn_active_ = true;
            reset_btn_finger_id_ = finger_id;
            reset_btn_inside_ = true;
            return;
        }
        if (!analog_active_ && layout.analog_zone_contains(px, py)) {
            analog_active_ = true;
            analog_finger_id_ = finger_id;
            analog_origin_x_ = std::clamp(px, layout.origin_min_x_px, layout.origin_max_x_px);
            analog_origin_y_ = std::clamp(py, layout.origin_min_y_px, layout.origin_max_y_px);
            update_virtual_analog_from_px(px, py);
            return;
        }
        return;
    }
    TouchZone zone = TouchZone::Trackpad;
    if (norm_x <= 0.16f && norm_y <= 0.16f) {
        zone = TouchZone::ResetCorner;
    } else if (norm_x >= 0.84f && norm_y <= 0.16f) {
        zone = TouchZone::CameraCorner;
    }

    TrackedFinger* slot = nullptr;
    for (auto& f : fingers_) {
        if (f.active && f.id == finger_id) {
            slot = &f;
            break;
        }
    }
    if (slot == nullptr) {
        for (auto& f : fingers_) {
            if (!f.active) {
                slot = &f;
                break;
            }
        }
    }
    if (slot != nullptr) {
        slot->active = true;
        slot->id = finger_id;
        slot->start_x = norm_x;
        slot->start_y = norm_y;
        slot->max_travel = 0.0f;
        slot->zone = zone;
    }

    int active_count = 0;
    for (const auto& f : fingers_) {
        if (f.active) {
            ++active_count;
        }
    }
    gesture_max_fingers_ = std::max(gesture_max_fingers_, active_count);

    if (zone == TouchZone::Trackpad && !touch_active_) {
        touch_active_ = true;
        active_finger_ = finger_id;
        touch_anchor_x_ = norm_x;
        touch_anchor_y_ = norm_y;
        touch_cur_x_ = norm_x;
        touch_cur_y_ = norm_y;
    }
}

void InputMapper::feed_touch_motion(int64_t finger_id,
                                    float norm_x,
                                    float norm_y,
                                    float dx_norm,
                                    float dy_norm) {
    if (config_.virtual_analog_enabled) {
        const auto layout = compute_touch_ui_layout(
            viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
        const float px = norm_x * layout.viewport_w;
        const float py = norm_y * layout.viewport_h;
        if (analog_active_ && finger_id == analog_finger_id_) {
            update_virtual_analog_from_px(px, py);
        } else if (reset_btn_active_ && finger_id == reset_btn_finger_id_) {
            constexpr float kHysteresis = 18.0f;
            reset_btn_inside_ = (px >= layout.reset_x_px - kHysteresis &&
                                 px <= layout.reset_x_px + layout.reset_w_px + kHysteresis &&
                                 py >= layout.reset_y_px - kHysteresis &&
                                 py <= layout.reset_y_px + layout.reset_h_px + kHysteresis);
        }
        return;
    }
    TrackedFinger* slot = nullptr;
    for (auto& f : fingers_) {
        if (f.active && f.id == finger_id) {
            slot = &f;
            break;
        }
    }

    if (slot == nullptr) {
        feed_touch_down(finger_id, norm_x, norm_y);
        for (auto& f : fingers_) {
            if (f.active && f.id == finger_id) {
                slot = &f;
                break;
            }
        }
    }

    if (slot != nullptr) {
        const float travel = std::hypot(norm_x - slot->start_x, norm_y - slot->start_y);
        slot->max_travel = std::max(slot->max_travel, travel);
        if (slot->max_travel > 0.035f) {
            gesture_any_drag_ = true;
        }
        if (slot->zone != TouchZone::Trackpad) {
            return;
        }
    }

    if (!touch_active_) {
        touch_active_ = true;
        active_finger_ = finger_id;
        touch_anchor_x_ = norm_x;
        touch_anchor_y_ = norm_y;
        touch_cur_x_ = norm_x;
        touch_cur_y_ = norm_y;
    }
    if (finger_id != active_finger_) {
        return;
    }
    touch_cur_x_ = norm_x;
    touch_cur_y_ = norm_y;
    touch_dx_ += dx_norm;
    touch_dy_ += dy_norm;
}

void InputMapper::feed_touch_up(int64_t finger_id) {
    if (config_.virtual_analog_enabled) {
        if (reset_btn_active_ && finger_id == reset_btn_finger_id_) {
            if (reset_btn_inside_) {
                respawn_edge_ = true;
            }
            reset_btn_active_ = false;
            reset_btn_finger_id_ = -1;
            reset_btn_inside_ = false;
        }
        if (analog_active_ && finger_id == analog_finger_id_) {
            const auto layout = compute_touch_ui_layout(
                viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
            analog_active_ = false;
            analog_finger_id_ = -1;
            analog_origin_x_ = layout.base_cx_px;
            analog_origin_y_ = layout.base_cy_px;
            analog_knob_x_ = layout.base_cx_px;
            analog_knob_y_ = layout.base_cy_px;
            analog_axis_x_ = 0.0f;
            analog_axis_y_ = 0.0f;
        }
        return;
    }
    for (auto& f : fingers_) {
        if (f.active && f.id == finger_id) {
            if (f.zone == TouchZone::ResetCorner && f.max_travel < 0.05f) {
                respawn_edge_ = true;
            } else if (f.zone == TouchZone::CameraCorner && f.max_travel < 0.05f) {
                camera_toggle_edge_ = true;
            }
            f = TrackedFinger{};
            break;
        }
    }

    if (touch_active_ && finger_id == active_finger_) {
        touch_active_ = false;
        active_finger_ = -1;
        touch_dx_ = 0.0f;
        touch_dy_ = 0.0f;
    }

    int remaining = 0;
    for (const auto& f : fingers_) {
        if (f.active) {
            ++remaining;
        }
    }
    if (remaining == 0) {
        if (gesture_max_fingers_ == 2 && !gesture_any_drag_) {
            respawn_edge_ = true;
        }
        gesture_max_fingers_ = 0;
        gesture_any_drag_ = false;
    }
}

void InputMapper::feed_touch_cancel(int64_t finger_id) {
    if (config_.virtual_analog_enabled) {
        if (reset_btn_active_ && finger_id == reset_btn_finger_id_) {
            reset_btn_active_ = false;
            reset_btn_finger_id_ = -1;
            reset_btn_inside_ = false;
        }
        if (analog_active_ && finger_id == analog_finger_id_) {
            const auto layout = compute_touch_ui_layout(
                viewport_w_, viewport_h_, config_.virtual_analog_radius_norm_h);
            analog_active_ = false;
            analog_finger_id_ = -1;
            analog_origin_x_ = layout.base_cx_px;
            analog_origin_y_ = layout.base_cy_px;
            analog_knob_x_ = layout.base_cx_px;
            analog_knob_y_ = layout.base_cy_px;
            analog_axis_x_ = 0.0f;
            analog_axis_y_ = 0.0f;
        }
        return;
    }
    for (auto& f : fingers_) {
        if (f.active && f.id == finger_id) {
            f = TrackedFinger{};
            break;
        }
    }

    if (touch_active_ && finger_id == active_finger_) {
        touch_active_ = false;
        active_finger_ = -1;
        touch_dx_ = 0.0f;
        touch_dy_ = 0.0f;
    }

    int remaining = 0;
    for (const auto& f : fingers_) {
        if (f.active) {
            ++remaining;
        }
    }
    if (remaining == 0) {
        gesture_max_fingers_ = 0;
        gesture_any_drag_ = false;
    }
}

#if defined(HAMSTERBALL_HAS_SDL3)
bool InputMapper::process_sdl_event(const SDL_Event& ev, bool mouse_captured) {
    switch (ev.type) {
        case SDL_EVENT_KEY_DOWN:
        case SDL_EVENT_KEY_UP: {
            const bool down = (ev.type == SDL_EVENT_KEY_DOWN);
            switch (ev.key.scancode) {
                case SDL_SCANCODE_UP:
                case SDL_SCANCODE_W:
                    key_up_ = down;
                    return true;
                case SDL_SCANCODE_DOWN:
                case SDL_SCANCODE_S:
                    key_down_ = down;
                    return true;
                case SDL_SCANCODE_LEFT:
                case SDL_SCANCODE_A:
                    key_left_ = down;
                    return true;
                case SDL_SCANCODE_RIGHT:
                case SDL_SCANCODE_D:
                    key_right_ = down;
                    return true;
                case SDL_SCANCODE_P:
                case SDL_SCANCODE_ESCAPE:
                    if (down && !ev.key.repeat) {
                        pause_edge_ = true;
                    }
                    return true;
                case SDL_SCANCODE_R:
                    if (down && !ev.key.repeat) {
                        respawn_edge_ = true;
                    }
                    return true;
                default:
                    return false;
            }
        }

        case SDL_EVENT_MOUSE_MOTION:
            if (ev.motion.which == SDL_TOUCH_MOUSEID) {
                return false;
            }
            if (mouse_captured) {
                feed_mouse_delta(ev.motion.xrel, ev.motion.yrel);
                return true;
            }
            return false;

        case SDL_EVENT_FINGER_DOWN:
            feed_touch_down(static_cast<int64_t>(ev.tfinger.fingerID), ev.tfinger.x, ev.tfinger.y);
            return true;

        case SDL_EVENT_FINGER_MOTION:
            feed_touch_motion(static_cast<int64_t>(ev.tfinger.fingerID),
                              ev.tfinger.x, ev.tfinger.y, ev.tfinger.dx, ev.tfinger.dy);
            return true;

        case SDL_EVENT_FINGER_UP:
            feed_touch_up(static_cast<int64_t>(ev.tfinger.fingerID));
            return true;

        case SDL_EVENT_FINGER_CANCELED:
            feed_touch_cancel(static_cast<int64_t>(ev.tfinger.fingerID));
            return true;

        case SDL_EVENT_GAMEPAD_BUTTON_DOWN:
            if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_START) {
                pause_edge_ = true;
                return true;
            }
            if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_BACK) {
                respawn_edge_ = true;
                return true;
            }
            if (ev.gbutton.button == SDL_GAMEPAD_BUTTON_NORTH) {
                camera_toggle_edge_ = true;
                return true;
            }
            return false;

        default:
            return false;
    }
}

void InputMapper::poll_sdl_gamepad(SDL_Gamepad* gamepad) {
    if (gamepad == nullptr) {
        pad_x_ = 0.0f;
        pad_y_ = 0.0f;
        return;
    }
    const float lx = static_cast<float>(SDL_GetGamepadAxis(gamepad, SDL_GAMEPAD_AXIS_LEFTX)) / 32767.0f;
    const float ly = static_cast<float>(SDL_GetGamepadAxis(gamepad, SDL_GAMEPAD_AXIS_LEFTY)) / 32767.0f;

    float dx = lx;
    float dy = ly;
    if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_LEFT)) {
        dx = -1.0f;
    } else if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_RIGHT)) {
        dx = 1.0f;
    }
    if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_UP)) {
        dy = -1.0f;
    } else if (SDL_GetGamepadButton(gamepad, SDL_GAMEPAD_BUTTON_DPAD_DOWN)) {
        dy = 1.0f;
    }
    feed_gamepad_axes(dx, dy);
}
#endif

float InputMapper::mouse_force_scale() const {
    const float sens = std::clamp(config_.mouse_sensitivity, 0.0f, 1.0f);
    // Verified double formula from Board_GetInputForce3D (0x0041A9A0): sens * 0.16 + 0.10
    return static_cast<float>(static_cast<double>(sens) * 0.16 + 0.10);
}

InputState2D InputMapper::sample() const {
    InputState2D best;
    best.pause_pressed = pause_edge_;
    best.respawn_pressed = respawn_edge_;
    best.camera_toggle_pressed = camera_toggle_edge_;

    auto consider = [&](float mx, float my, float strength, float scale, InputSourceKind src) {
        if (strength <= 0.0f) {
            return;
        }
        const float cand_power = strength * scale;
        const float best_power = best.analog_strength * best.force_scale;
        if (cand_power > best_power) {
            best.move_x = mx;
            best.move_y = my;
            best.analog_strength = strength;
            best.force_scale = scale;
            best.source = src;
        }
    };

    // 1. Keyboard (4 directional inputs, normalized unit circle for diagonals)
    {
        float kx = 0.0f;
        float ky = 0.0f;
        if (key_left_) {
            kx -= 1.0f;
        }
        if (key_right_) {
            kx += 1.0f;
        }
        if (key_up_) {
            ky -= 1.0f;  // screen up = -Y (Ball_GetInputForce 0x46EC30)
        }
        if (key_down_) {
            ky += 1.0f;
        }
        const float len = std::hypot(kx, ky);
        if (len > 0.0f) {
            consider(kx / len, ky / len, 1.0f, config_.keyboard_force_scale,
                     InputSourceKind::Keyboard);
        }
    }

    // 2. Relative Mouse Delta (Desktop)
    {
        const float mag = std::hypot(mouse_dx_, mouse_dy_);
        if (mag > config_.mouse_deadzone_px) {
            const float full = std::max(config_.mouse_full_scale_px, 1.0f);
            const float strength = std::clamp((mag - config_.mouse_deadzone_px) / full, 0.0f, 1.0f);
            consider(mouse_dx_ / mag, mouse_dy_ / mag, strength, mouse_force_scale(),
                     InputSourceKind::Mouse);
        }
    }

    // 3. Gamepad Analog Stick (Scaled Radial Deadzone)
    {
        const float mag = std::hypot(pad_x_, pad_y_);
        const float dz = std::clamp(config_.gamepad_deadzone, 0.0f, 0.9f);
        if (mag > dz) {
            const float strength = std::clamp((mag - dz) / (1.0f - dz), 0.0f, 1.0f);
            consider(pad_x_ / mag, pad_y_ / mag, strength, config_.keyboard_force_scale,
                     InputSourceKind::Gamepad);
        }
    }

    // 4. Android Virtual Analog Stick (when enabled, replaces legacy relative trackpad)
    if (config_.virtual_analog_enabled) {
        if (analog_active_) {
            const float mag = std::hypot(analog_axis_x_, analog_axis_y_);
            if (mag > 1e-5f) {
                const float strength = std::clamp(mag, 0.0f, 1.0f);
                consider(analog_axis_x_ / mag, analog_axis_y_ / mag, strength,
                         config_.keyboard_force_scale, InputSourceKind::VirtualAnalog);
            }
        }
    } else if (touch_active_) {
        const float full = std::max(config_.touch_full_scale_norm, 1e-3f);
        if (config_.touch_relative_trackpad) {
            const float mag = std::hypot(touch_dx_, touch_dy_);
            if (mag > 0.001f) {
                const float strength = std::clamp(mag / (full * 0.35f), 0.0f, 1.0f);
                consider(touch_dx_ / mag, touch_dy_ / mag, strength, mouse_force_scale(),
                         InputSourceKind::TouchTrackpad);
            }
        } else {
            const float ox = touch_cur_x_ - touch_anchor_x_;
            const float oy = touch_cur_y_ - touch_anchor_y_;
            const float mag = std::hypot(ox, oy);
            if (mag > 0.005f) {
                const float strength = std::clamp(mag / full, 0.0f, 1.0f);
                consider(ox / mag, oy / mag, strength, mouse_force_scale(),
                         InputSourceKind::TouchTrackpad);
            }
        }
    }

    return best;
}

WorldForceInput InputMapper::project_to_world_force(const InputState2D& state,
                                                    const hb::math::Vec3& cam_right,
                                                    const hb::math::Vec3& cam_forward,
                                                    const hb::math::Vec3& gravity_up) {
    WorldForceInput out;
    out.source = state.source;
    if (state.source == InputSourceKind::None || state.analog_strength <= 0.0f) {
        return out;
    }

    const hb::math::Vec3 up = gravity_up.normalized({0.0f, 1.0f, 0.0f});
    // Left-handed screen-up axis so vertical gravity walls (TiltedX / PlaneZ) keep W pointing UP.
    const hb::math::Vec3 cam_up = cam_forward.cross(cam_right);

    // Project camera right onto the movement plane perpendicular to gravity_up and construct
    // an orthonormal screen-aligned basis (right_plane, fwd_plane).
    hb::math::Vec3 right_plane = cam_right - up * cam_right.dot(up);
    hb::math::Vec3 fwd_plane{};
    if (right_plane.length_sq() > 1e-6f) {
        right_plane = right_plane.normalized({1.0f, 0.0f, 0.0f});
        fwd_plane = right_plane.cross(up).normalized({0.0f, 0.0f, 1.0f});
        if (cam_up.length_sq() > 1e-6f && fwd_plane.dot(cam_up) < -1e-4f) {
            fwd_plane = -fwd_plane;
        }
    } else {
        fwd_plane = cam_up - up * cam_up.dot(up);
        if (fwd_plane.length_sq() <= 1e-6f) {
            fwd_plane = cam_forward - up * cam_forward.dot(up);
        }
        fwd_plane = fwd_plane.normalized({0.0f, 0.0f, 1.0f});
        right_plane = up.cross(fwd_plane).normalized({1.0f, 0.0f, 0.0f});
    }

    // Screen-up is move_y = -1 -> move along +fwd_plane; screen-right is move_x = +1 -> +right_plane.
    const hb::math::Vec3 raw_dir = right_plane * state.move_x - fwd_plane * state.move_y;
    const float len = raw_dir.length();
    if (len <= 1e-6f) {
        return out;
    }

    out.direction = raw_dir * (1.0f / len);
    out.magnitude = state.analog_strength * state.force_scale;
    return out;
}

}  // namespace hb::input
