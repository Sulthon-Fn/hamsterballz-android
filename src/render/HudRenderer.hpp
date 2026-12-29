#pragma once

#include "game/LevelSelectMenu.hpp"
#include "game/RaceController.hpp"
#include "input/InputMapper.hpp"
#include "render/BitmapFont.hpp"
#include "render/GlApi.hpp"
#include "render/TextureCache.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace hb::render {

struct ColorRGBA4 {
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
};

/**
 * OpenGL ES 3.0 2D orthographic HUD & Menu renderer (virtual 800x600 coordinate space).
 * Uses Hamsterball's authentic bitmap fonts (ShowcardGothic72/28/16/14, ArialNarrow12Bold)
 * and original HUD sprites (TimerBlot, ReadyText, SetText, GoText, Winner, Lost, medals).
 */
class HudRenderer {
public:
    bool init(const GlApi& gl,
              TextureCache& textures,
              const std::string& fonts_dir,
              std::string& error_out);
    void shutdown();

    /** Maps screen pixel coordinates to virtual 800x600 coordinates (matches aspect-fit scaling). */
    static void screen_to_virtual(float sx,
                                  float sy,
                                  int viewport_w,
                                  int viewport_h,
                                  float& out_vx,
                                  float& out_vy) noexcept;

    void render_race_hud(const hb::game::RaceHudSnapshot& hud,
                         int viewport_w,
                         int viewport_h,
                         const hb::input::VirtualAnalogVisualState* touch_ui = nullptr);

    void render_level_select(const hb::game::LevelSelectMenu& menu,
                             const hb::game::RaceController& controller,
                             int viewport_w,
                             int viewport_h);

    [[nodiscard]] bool has_fonts() const noexcept { return font_28_.valid() || font_16_.valid() || font_72_.valid(); }

private:
    struct Vertex2D {
        float x;
        float y;
        float u;
        float v;
        float r;
        float g;
        float b;
        float a;
    };

    bool compile_program(std::string& error_out);
    void begin_frame(int viewport_w, int viewport_h);
    void flush_batch(GLuint tex_id);

    void draw_solid_rect(float x, float y, float w, float h, const ColorRGBA4& color);
    void draw_bordered_panel(float x,
                             float y,
                             float w,
                             float h,
                             const ColorRGBA4& fill,
                             const ColorRGBA4& border,
                             float border_px = 2.0f,
                             float corner_radius = -1.0f,
                             float shadow_alpha = 0.28f);
    void draw_rounded_panel(float x,
                            float y,
                            float w,
                            float h,
                            const ColorRGBA4& fill,
                            const ColorRGBA4& border,
                            float border_px,
                            float corner_radius,
                            float shadow_blur,
                            float shadow_off_x,
                            float shadow_off_y,
                            float shadow_alpha);
    void draw_textured_rect(GLuint tex_id,
                            float x,
                            float y,
                            float w,
                            float h,
                            float u0 = 0.0f,
                            float v0 = 0.0f,
                            float u1 = 1.0f,
                            float v1 = 1.0f,
                            const ColorRGBA4& tint = {1.0f, 1.0f, 1.0f, 1.0f});
    void draw_sprite_centered(const TextureEntry& tex,
                              float cx,
                              float cy,
                              float target_h,
                              float alpha = 1.0f);

    const BitmapFont* pick_font(const BitmapFont& preferred) const noexcept;
    void draw_text(const BitmapFont& font,
                   const std::string& text,
                   float x,
                   float y,
                   float scale,
                   const ColorRGBA4& color,
                   bool shadow = true);
    void draw_text_centered(const BitmapFont& font,
                            const std::string& text,
                            float cx,
                            float y,
                            float scale,
                            const ColorRGBA4& color,
                            bool shadow = true);
    void draw_authentic_timer(int32_t ticks,
                              float cx,
                              float top_y,
                              float scale,
                              const ColorRGBA4& color);
    void draw_button(const hb::game::UiRect& rect,
                     const std::string& label,
                     const ColorRGBA4& fill,
                     const ColorRGBA4& border,
                     const ColorRGBA4& text_color,
                     float text_scale = 0.62f);
    void set_pixel_transform();
    void draw_sdf_circle(float cx,
                         float cy,
                         float radius,
                         const ColorRGBA4& color,
                         float inner_r,
                         float fill_alpha,
                         float border_alpha,
                         float highlight_alpha);
    void draw_touch_controls(const hb::input::VirtualAnalogVisualState& ui);

    const GlApi* gl_ = nullptr;
    TextureCache* textures_ = nullptr;
    GLuint program_ = 0;
    GLint u_screen_to_ndc_ = -1;
    GLint u_tex_ = -1;
    GLint u_mode_ = -1;
    GLint u_circle_params_ = -1;
    GLint u_box_params_ = -1;
    GLint u_border_color_ = -1;
    GLint u_shadow_params_ = -1;
    GLuint vao_ = 0;
    GLuint vbo_ = 0;
    GLuint ebo_ = 0;
    GLuint current_tex_ = 0;

    std::vector<Vertex2D> vertices_;
    std::vector<uint32_t> indices_;

    float vp_scale_ = 1.0f;
    float vp_offset_x_ = 0.0f;
    float vp_offset_y_ = 0.0f;
    int vp_w_ = 800;
    int vp_h_ = 600;

    // 5 authentic Hamsterball bitmap fonts
    BitmapFont font_72_;
    BitmapFont font_28_;
    BitmapFont font_16_;
    BitmapFont font_14_;
    BitmapFont font_12_;

    // Preloaded HUD textures
    bool hud_textures_loaded_ = false;
    TextureEntry tex_timer_blot_{};
    TextureEntry tex_ready_{};
    TextureEntry tex_set_{};
    TextureEntry tex_go_{};
    TextureEntry tex_winner_{};
    TextureEntry tex_lost_{};
    TextureEntry tex_medal_weasel_{};
    TextureEntry tex_medal_gold_{};
    TextureEntry tex_medal_silver_{};
    TextureEntry tex_medal_bronze_{};

    void ensure_hud_textures();
    const TextureEntry* medal_texture(hb::game::Medal medal) const noexcept;
};

}  // namespace hb::render
