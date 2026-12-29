#include "render/HudRenderer.hpp"
#include "render/ShaderSources.hpp"

#include <SDL3/SDL_log.h>

#include <algorithm>
#include <cstdio>
#include <string>

namespace hb::render {

namespace {

GLuint compile_hud_shader(const GlApi& gl, GLenum type, const char* src, std::string& err) {
    const GLuint sh = gl.CreateShader(type);
    if (sh == 0) {
        err = "glCreateShader failed for HUD shader";
        return 0;
    }
    gl.ShaderSource(sh, 1, &src, nullptr);
    gl.CompileShader(sh);
    GLint ok = 0;
    gl.GetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024] = {};
        gl.GetShaderInfoLog(sh, static_cast<GLsizei>(sizeof(log)), nullptr, log);
        err = std::string("HUD shader compile failed: ") + log;
        gl.DeleteShader(sh);
        return 0;
    }
    return sh;
}

std::string format_time_tenths(int32_t ticks) {
    const int32_t clamped = std::max<int32_t>(0, ticks);
    const int32_t secs = clamped / 100;
    const int32_t tenths = (clamped / 10) % 10;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%d.%d", secs, tenths);
    return buf;
}

void compute_fit_transform(int vw, int vh, float& scale, float& ox, float& oy) noexcept {
    const float fw = static_cast<float>(std::max(vw, 1));
    const float fh = static_cast<float>(std::max(vh, 1));
    const float sx = fw / hb::game::MenuLayoutMetrics::kVirtualWidth;
    const float sy = fh / hb::game::MenuLayoutMetrics::kVirtualHeight;
    scale = std::min(sx, sy);
    ox = (fw - hb::game::MenuLayoutMetrics::kVirtualWidth * scale) * 0.5f;
    oy = (fh - hb::game::MenuLayoutMetrics::kVirtualHeight * scale) * 0.5f;
}

}  // namespace

void HudRenderer::screen_to_virtual(float sx,
                                    float sy,
                                    int viewport_w,
                                    int viewport_h,
                                    float& out_vx,
                                    float& out_vy) noexcept {
    float scale = 1.0f;
    float ox = 0.0f;
    float oy = 0.0f;
    compute_fit_transform(viewport_w, viewport_h, scale, ox, oy);
    const float inv = (scale > 1e-6f) ? (1.0f / scale) : 1.0f;
    out_vx = (sx - ox) * inv;
    out_vy = (sy - oy) * inv;
}

bool HudRenderer::compile_program(std::string& error_out) {
    const GLuint vs = compile_hud_shader(*gl_, GL_VERTEX_SHADER, shaders::kHudVertexShaderSrc, error_out);
    if (vs == 0) {
        return false;
    }
    const GLuint fs = compile_hud_shader(*gl_, GL_FRAGMENT_SHADER, shaders::kHudFragmentShaderSrc, error_out);
    if (fs == 0) {
        gl_->DeleteShader(vs);
        return false;
    }

    program_ = gl_->CreateProgram();
    gl_->AttachShader(program_, vs);
    gl_->AttachShader(program_, fs);
    gl_->LinkProgram(program_);
    gl_->DeleteShader(vs);
    gl_->DeleteShader(fs);

    GLint ok = 0;
    gl_->GetProgramiv(program_, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024] = {};
        gl_->GetProgramInfoLog(program_, static_cast<GLsizei>(sizeof(log)), nullptr, log);
        error_out = std::string("HUD program link failed: ") + log;
        gl_->DeleteProgram(program_);
        program_ = 0;
        return false;
    }

    u_screen_to_ndc_ = gl_->GetUniformLocation(program_, "uTransform");
    u_tex_ = gl_->GetUniformLocation(program_, "uTex");
    u_mode_ = gl_->GetUniformLocation(program_, "uMode");
    u_circle_params_ = gl_->GetUniformLocation(program_, "uCircleParams");
    u_box_params_ = gl_->GetUniformLocation(program_, "uBoxParams");
    u_border_color_ = gl_->GetUniformLocation(program_, "uBorderColor");
    u_shadow_params_ = gl_->GetUniformLocation(program_, "uShadowParams");
    return true;
}

bool HudRenderer::init(const GlApi& gl,
                       TextureCache& textures,
                       const std::string& fonts_dir,
                       std::string& error_out) {
    gl_ = &gl;
    textures_ = &textures;
    hud_textures_loaded_ = false;

    if (!compile_program(error_out)) {
        return false;
    }

    gl_->GenVertexArrays(1, &vao_);
    gl_->GenBuffers(1, &vbo_);
    gl_->GenBuffers(1, &ebo_);

    gl_->BindVertexArray(vao_);
    gl_->BindBuffer(GL_ARRAY_BUFFER, vbo_);
    gl_->BindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);

    constexpr GLsizei stride = static_cast<GLsizei>(sizeof(Vertex2D));
    gl_->EnableVertexAttribArray(0);
    gl_->VertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, stride,
                             reinterpret_cast<const void*>(offsetof(Vertex2D, x)));
    gl_->EnableVertexAttribArray(1);
    gl_->VertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, stride,
                             reinterpret_cast<const void*>(offsetof(Vertex2D, u)));
    gl_->EnableVertexAttribArray(2);
    gl_->VertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, stride,
                             reinterpret_cast<const void*>(offsetof(Vertex2D, r)));
    gl_->BindVertexArray(0);

    // Load all 5 authentic bitmap fonts (non-fatal if absent in minimal asset setups).
    if (!fonts_dir.empty()) {
        std::string ferr;
        auto try_font = [&](const char* name, BitmapFont& dst) {
            ferr.clear();
            if (!dst.load(fonts_dir, name, textures, ferr)) {
                SDL_LogWarn(SDL_LOG_CATEGORY_APPLICATION,
                            "[HudRenderer] Font '%s' not loaded: %s", name, ferr.c_str());
            }
        };
        try_font("ShowcardGothic72", font_72_);
        try_font("ShowcardGothic28", font_28_);
        try_font("ShowcardGothic16", font_16_);
        try_font("ShowcardGothic14", font_14_);
        try_font("ArialNarrow12Bold", font_12_);
    }

    return true;
}

void HudRenderer::shutdown() {
    if (gl_ != nullptr) {
        if (ebo_ != 0) {
            gl_->DeleteBuffers(1, &ebo_);
            ebo_ = 0;
        }
        if (vbo_ != 0) {
            gl_->DeleteBuffers(1, &vbo_);
            vbo_ = 0;
        }
        if (vao_ != 0) {
            gl_->DeleteVertexArrays(1, &vao_);
            vao_ = 0;
        }
        if (program_ != 0) {
            gl_->DeleteProgram(program_);
            program_ = 0;
        }
    }
    vertices_.clear();
    indices_.clear();
    hud_textures_loaded_ = false;
    gl_ = nullptr;
    textures_ = nullptr;
}

void HudRenderer::ensure_hud_textures() {
    if (hud_textures_loaded_ || textures_ == nullptr) {
        return;
    }
    hud_textures_loaded_ = true;
    tex_timer_blot_ = textures_->get_entry("TimerBlot.png", TextureUsage::UiSprite);
    tex_ready_ = textures_->get_entry("ReadyText.png", TextureUsage::UiSprite);
    tex_set_ = textures_->get_entry("SetText.png", TextureUsage::UiSprite);
    tex_go_ = textures_->get_entry("GoText.png", TextureUsage::UiSprite);
    tex_winner_ = textures_->get_entry("Winner.png", TextureUsage::UiSprite);
    tex_lost_ = textures_->get_entry("Lost.png", TextureUsage::UiSprite);
    tex_medal_weasel_ = textures_->get_entry("GoldenWeasel.png", TextureUsage::UiSprite);
    tex_medal_gold_ = textures_->get_entry("Gold-Small.png", TextureUsage::UiSprite);
    tex_medal_silver_ = textures_->get_entry("Silver-Small.png", TextureUsage::UiSprite);
    tex_medal_bronze_ = textures_->get_entry("Bronze-Small.png", TextureUsage::UiSprite);
}

const TextureEntry* HudRenderer::medal_texture(hb::game::Medal medal) const noexcept {
    switch (medal) {
        case hb::game::Medal::GoldenWeasel:
            return &tex_medal_weasel_;
        case hb::game::Medal::Gold:
            return &tex_medal_gold_;
        case hb::game::Medal::Silver:
            return &tex_medal_silver_;
        case hb::game::Medal::Bronze:
            return &tex_medal_bronze_;
        case hb::game::Medal::None:
        default:
            return nullptr;
    }
}

void HudRenderer::begin_frame(int viewport_w, int viewport_h) {
    ensure_hud_textures();
    vp_w_ = std::max(viewport_w, 1);
    vp_h_ = std::max(viewport_h, 1);
    compute_fit_transform(vp_w_, vp_h_, vp_scale_, vp_offset_x_, vp_offset_y_);

    vertices_.clear();
    indices_.clear();
    current_tex_ = textures_->white_texture();

    gl_->Viewport(0, 0, vp_w_, vp_h_);
    gl_->Disable(GL_DEPTH_TEST);
    gl_->Disable(GL_CULL_FACE);
    gl_->DepthMask(GL_FALSE);
    gl_->Enable(GL_BLEND);
    gl_->BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    gl_->UseProgram(program_);
    gl_->BindVertexArray(vao_);

    // Virtual (0..800, 0..600) top-left -> NDC (-1..+1, +1..-1)
    const float fw = static_cast<float>(vp_w_);
    const float fh = static_cast<float>(vp_h_);
    const float sx = (2.0f * vp_scale_) / fw;
    const float sy = (-2.0f * vp_scale_) / fh;
    const float ox = (2.0f * vp_offset_x_) / fw - 1.0f;
    const float oy = 1.0f - (2.0f * vp_offset_y_) / fh;
    gl_->Uniform4f(u_screen_to_ndc_, sx, sy, ox, oy);
    gl_->Uniform1i(u_tex_, 0);
    gl_->Uniform1i(u_mode_, 0);
    gl_->ActiveTexture(GL_TEXTURE0);
}

void HudRenderer::flush_batch(GLuint tex_id) {
    if (vertices_.empty() || indices_.empty()) {
        current_tex_ = tex_id;
        return;
    }
    gl_->BindTexture(GL_TEXTURE_2D, current_tex_);
    gl_->BindBuffer(GL_ARRAY_BUFFER, vbo_);
    gl_->BufferData(GL_ARRAY_BUFFER,
                    static_cast<GLsizeiptr>(vertices_.size() * sizeof(Vertex2D)),
                    vertices_.data(),
                    GL_DYNAMIC_DRAW);
    gl_->BindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
    gl_->BufferData(GL_ELEMENT_ARRAY_BUFFER,
                    static_cast<GLsizeiptr>(indices_.size() * sizeof(uint32_t)),
                    indices_.data(),
                    GL_DYNAMIC_DRAW);
    gl_->DrawElements(GL_TRIANGLES,
                      static_cast<GLsizei>(indices_.size()),
                      GL_UNSIGNED_INT,
                      nullptr);
    vertices_.clear();
    indices_.clear();
    current_tex_ = tex_id;
}

void HudRenderer::draw_textured_rect(GLuint tex_id,
                                     float x,
                                     float y,
                                     float w,
                                     float h,
                                     float u0,
                                     float v0,
                                     float u1,
                                     float v1,
                                     const ColorRGBA4& tint) {
    if (tex_id == 0) {
        tex_id = textures_->white_texture();
    }
    if (tex_id != current_tex_) {
        flush_batch(tex_id);
    }

    const uint32_t base = static_cast<uint32_t>(vertices_.size());
    vertices_.push_back(Vertex2D{x,     y,     u0, v0, tint.r, tint.g, tint.b, tint.a});
    vertices_.push_back(Vertex2D{x + w, y,     u1, v0, tint.r, tint.g, tint.b, tint.a});
    vertices_.push_back(Vertex2D{x + w, y + h, u1, v1, tint.r, tint.g, tint.b, tint.a});
    vertices_.push_back(Vertex2D{x,     y + h, u0, v1, tint.r, tint.g, tint.b, tint.a});

    indices_.push_back(base + 0);
    indices_.push_back(base + 1);
    indices_.push_back(base + 2);
    indices_.push_back(base + 0);
    indices_.push_back(base + 2);
    indices_.push_back(base + 3);
}

void HudRenderer::draw_solid_rect(float x, float y, float w, float h, const ColorRGBA4& color) {
    draw_textured_rect(textures_->white_texture(), x, y, w, h, 0.0f, 0.0f, 1.0f, 1.0f, color);
}

void HudRenderer::draw_rounded_panel(float x,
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
                                     float shadow_alpha) {
    const float max_r = std::max(0.0f, std::min(w, h) * 0.5f);
    const float r = std::clamp(corner_radius, 0.0f, max_r);
    const float pad = std::max(shadow_blur, 2.0f) + std::max(std::abs(shadow_off_x), std::abs(shadow_off_y)) + 2.0f;
    const float qx = x - pad;
    const float qy = y - pad;
    const float qw = w + pad * 2.0f;
    const float qh = h + pad * 2.0f;
    const float half_qw = qw * 0.5f;
    const float half_qh = qh * 0.5f;

    flush_batch(textures_->white_texture());
    gl_->Uniform1i(u_mode_, 2);
    gl_->Uniform4f(u_box_params_, w, h, r, std::max(border_px, 0.0f));
    gl_->Uniform4f(u_border_color_, border.r, border.g, border.b, border.a);
    gl_->Uniform4f(u_shadow_params_, std::max(shadow_blur, 1.0f), shadow_off_x, shadow_off_y,
                   std::clamp(shadow_alpha, 0.0f, 1.0f));
    draw_textured_rect(textures_->white_texture(),
                       qx, qy, qw, qh,
                       -half_qw, -half_qh, half_qw, half_qh,
                       fill);
    flush_batch(textures_->white_texture());
    gl_->Uniform1i(u_mode_, 0);
}

void HudRenderer::draw_bordered_panel(float x,
                                      float y,
                                      float w,
                                      float h,
                                      const ColorRGBA4& fill,
                                      const ColorRGBA4& border,
                                      float border_px,
                                      float corner_radius,
                                      float shadow_alpha) {
    const float auto_r = (h <= 60.0f)
        ? std::min(h * 0.34f, 11.0f)
        : std::clamp(std::min(w, h) * 0.055f, 10.0f, 16.0f);
    const float r = (corner_radius >= 0.0f) ? corner_radius : auto_r;
    const float thin_border = std::clamp(border_px * 0.72f, 1.0f, 2.0f);
    const ColorRGBA4 soft_border{border.r, border.g, border.b, border.a * 0.78f};
    const float s_blur = (h <= 60.0f) ? 6.0f : 12.0f;
    const float s_off_y = (h <= 60.0f) ? 2.0f : 4.0f;
    draw_rounded_panel(x, y, w, h, fill, soft_border, thin_border, r,
                       s_blur, 0.0f, s_off_y, shadow_alpha);
}

void HudRenderer::draw_sprite_centered(const TextureEntry& tex,
                                       float cx,
                                       float cy,
                                       float target_h,
                                       float alpha) {
    if (tex.id == 0 || tex.id == textures_->white_texture() || tex.height <= 0) {
        return;
    }
    const float aspect = static_cast<float>(tex.width) / static_cast<float>(tex.height);
    const float w = target_h * aspect;
    draw_textured_rect(tex.id, cx - w * 0.5f, cy - target_h * 0.5f, w, target_h,
                       0.0f, 0.0f, 1.0f, 1.0f, ColorRGBA4{1.0f, 1.0f, 1.0f, alpha});
}

const BitmapFont* HudRenderer::pick_font(const BitmapFont& preferred) const noexcept {
    if (preferred.valid()) {
        return &preferred;
    }
    if (font_28_.valid()) return &font_28_;
    if (font_16_.valid()) return &font_16_;
    if (font_14_.valid()) return &font_14_;
    if (font_12_.valid()) return &font_12_;
    if (font_72_.valid()) return &font_72_;
    return nullptr;
}

void HudRenderer::draw_text(const BitmapFont& font,
                            const std::string& text,
                            float x,
                            float y,
                            float scale,
                            const ColorRGBA4& color,
                            bool shadow) {
    const BitmapFont* active = pick_font(font);
    if (active == nullptr || text.empty()) {
        return;
    }

    auto emit_pass = [&](float ox, float oy, const ColorRGBA4& col) {
        float pen_x = x + ox;
        float pen_y = y + oy;
        const auto& fd = active->data();
        for (char raw_ch : text) {
            if (raw_ch == '\n') {
                pen_x = x + ox;
                pen_y += static_cast<float>(fd.line_height) * scale;
                continue;
            }
            const uint8_t ch = static_cast<uint8_t>(raw_ch);
            if (ch == 0x20) {
                pen_x += static_cast<float>(fd.space_advance) * scale;
                continue;
            }
            const auto* g = fd.find_glyph(ch);
            if (g == nullptr) {
                continue;
            }
            const TextureEntry* page = active->page_texture(g->page_index);
            float u0 = 0.0f, v0 = 0.0f, u1 = 0.0f, v1 = 0.0f;
            if (page != nullptr && active->compute_glyph_uv(*g, u0, v0, u1, v1)) {
                const float gw = g->atlas_w + 1.0f;
                const float gh = g->atlas_h + 1.0f;
                const float dx = pen_x + static_cast<float>(g->x_offset) * scale;
                const float dy = pen_y + static_cast<float>(g->y_offset) * scale;
                draw_textured_rect(page->id, dx, dy, gw * scale, gh * scale, u0, v0, u1, v1, col);
            }
            pen_x += static_cast<float>(g->x_advance) * scale;
        }
    };

    if (shadow) {
        const float off = std::max(1.5f, 2.5f * scale);
        emit_pass(off, off, ColorRGBA4{0.0f, 0.0f, 0.0f, color.a * 0.65f});
    }
    emit_pass(0.0f, 0.0f, color);
}

void HudRenderer::draw_text_centered(const BitmapFont& font,
                                     const std::string& text,
                                     float cx,
                                     float y,
                                     float scale,
                                     const ColorRGBA4& color,
                                     bool shadow) {
    const BitmapFont* active = pick_font(font);
    if (active == nullptr) {
        return;
    }
    const float w = active->data().measure_text(text, scale);
    draw_text(*active, text, cx - w * 0.5f, y, scale, color, shadow);
}

void HudRenderer::draw_authentic_timer(int32_t ticks,
                                       float cx,
                                       float top_y,
                                       float scale,
                                       const ColorRGBA4& color) {
    const int32_t clamped = std::max<int32_t>(0, ticks);
    const std::string sec_str = std::to_string(clamped / 100);
    const std::string dec_str = "." + std::to_string((clamped / 10) % 10);

    // ShowcardGothic72 lacks '.' glyph, so draw integer seconds in 72pt and ".d" in 28pt (SPEC_M3.md §1.3).
    if (font_72_.valid() && font_28_.valid()) {
        const float s72 = scale * 0.55f;
        const float s28 = scale * 0.72f;
        const float w_int = font_72_.data().measure_text(sec_str, s72);
        const float w_dec = font_28_.data().measure_text(dec_str, s28);
        const float total_w = w_int + w_dec;
        const float x0 = cx - total_w * 0.5f;
        draw_text(font_72_, sec_str, x0, top_y, s72, color, true);
        const float dec_y = top_y + static_cast<float>(font_72_.data().line_height) * s72 * 0.42f;
        draw_text(font_28_, dec_str, x0 + w_int + 1.0f, dec_y, s28, color, true);
    } else {
        draw_text_centered(font_28_, format_time_tenths(clamped), cx, top_y + 8.0f, scale * 1.15f, color, true);
    }
}

void HudRenderer::draw_button(const hb::game::UiRect& rect,
                              const std::string& label,
                              const ColorRGBA4& fill,
                              const ColorRGBA4& border,
                              const ColorRGBA4& text_color,
                              float text_scale) {
    draw_bordered_panel(rect.x, rect.y, rect.w, rect.h, fill, border, 2.0f);
    const BitmapFont* f = pick_font(font_28_);
    const float line_h = f ? static_cast<float>(f->data().line_height) * text_scale : 18.0f;
    draw_text_centered(font_28_, label, rect.x + rect.w * 0.5f,
                       rect.y + (rect.h - line_h) * 0.5f - 1.0f, text_scale, text_color, true);
}

void HudRenderer::set_pixel_transform() {
    const float fw = static_cast<float>(vp_w_);
    const float fh = static_cast<float>(vp_h_);
    gl_->Uniform4f(u_screen_to_ndc_, 2.0f / fw, -2.0f / fh, -1.0f, 1.0f);
}

void HudRenderer::draw_sdf_circle(float cx,
                                  float cy,
                                  float radius,
                                  const ColorRGBA4& color,
                                  float inner_r,
                                  float fill_alpha,
                                  float border_alpha,
                                  float highlight_alpha) {
    flush_batch(textures_->white_texture());
    gl_->Uniform1i(u_mode_, 1);
    gl_->Uniform4f(u_circle_params_, inner_r, fill_alpha, border_alpha, highlight_alpha);
    draw_textured_rect(textures_->white_texture(),
                       cx - radius, cy - radius, radius * 2.0f, radius * 2.0f,
                       0.0f, 0.0f, 1.0f, 1.0f, color);
    flush_batch(textures_->white_texture());
    gl_->Uniform1i(u_mode_, 0);
}

void HudRenderer::draw_touch_controls(const hb::input::VirtualAnalogVisualState& ui) {
    flush_batch(textures_->white_texture());
    set_pixel_transform();

    const ColorRGBA4 ring_tint{0.86f, 0.91f, 0.98f, 1.0f};
    const ColorRGBA4 knob_tint{0.94f, 0.97f, 1.0f, 1.0f};

    // Outer frosted glass ring
    draw_sdf_circle(ui.origin_x_px, ui.origin_y_px, ui.ring_radius_px, ring_tint,
                    0.94f,
                    ui.active ? 0.18f : 0.11f,
                    ui.active ? 0.72f : 0.42f,
                    0.06f);

    // 4 subtle directional pips (N, S, E, W)
    const float pip_dist = ui.ring_radius_px * 0.78f;
    const float pip_r = std::max(ui.ring_radius_px * 0.045f, 3.0f);
    const float pip_alpha = ui.active ? 0.50f : 0.30f;
    const float dirs[4][2] = {{0.0f, -1.0f}, {0.0f, 1.0f}, {-1.0f, 0.0f}, {1.0f, 0.0f}};
    for (const auto& d : dirs) {
        draw_sdf_circle(ui.origin_x_px + d[0] * pip_dist,
                        ui.origin_y_px + d[1] * pip_dist,
                        pip_r, ring_tint, 0.0f, pip_alpha, 0.0f, 0.0f);
    }

    // Inner thumbstick knob + center dot
    draw_sdf_circle(ui.knob_x_px, ui.knob_y_px, ui.knob_radius_px, knob_tint,
                    0.86f,
                    ui.active ? 0.56f : 0.34f,
                    ui.active ? 0.90f : 0.62f,
                    0.16f);
    draw_sdf_circle(ui.knob_x_px, ui.knob_y_px, ui.knob_radius_px * 0.22f, knob_tint,
                    0.0f, ui.active ? 0.55f : 0.35f, 0.0f, 0.0f);

    // Bottom-right minimalist rounded RESET button (consistent translucent style with MENU)
    const float border_px = std::clamp(1.35f * vp_scale_, 1.0f, 2.5f);
    const float reset_radius = std::clamp(ui.reset_h_px * 0.30f, 8.0f, 18.0f);
    const float shadow_blur = std::clamp(6.0f * vp_scale_, 4.0f, 14.0f);
    const float shadow_off_y = std::clamp(2.0f * vp_scale_, 1.5f, 5.0f);
    draw_rounded_panel(ui.reset_x_px, ui.reset_y_px, ui.reset_w_px, ui.reset_h_px,
                       ColorRGBA4{0.08f, 0.12f, 0.22f, ui.reset_pressed ? 0.82f : 0.52f},
                       ColorRGBA4{0.76f, 0.86f, 0.98f, ui.reset_pressed ? 0.80f : 0.48f},
                       border_px, reset_radius, shadow_blur, 0.0f, shadow_off_y, 0.28f);
    const BitmapFont* f = pick_font(font_28_);
    const float line_h = f ? static_cast<float>(f->data().line_height) : 46.0f;
    const float text_scale = (ui.reset_h_px * 0.44f) / std::max(line_h, 1.0f);
    draw_text_centered(font_28_, "RESET",
                       ui.reset_x_px + ui.reset_w_px * 0.5f,
                       ui.reset_y_px + (ui.reset_h_px - line_h * text_scale) * 0.5f - 1.0f,
                       text_scale,
                       ColorRGBA4{0.96f, 0.98f, 1.0f, ui.reset_pressed ? 1.0f : 0.92f},
                       true);

    flush_batch(textures_->white_texture());
}

void HudRenderer::render_race_hud(const hb::game::RaceHudSnapshot& hud,
                                  int viewport_w,
                                  int viewport_h,
                                  const hb::input::VirtualAnalogVisualState* touch_ui) {
    begin_frame(viewport_w, viewport_h);

    // Top-center authentic TimerBlot (counts UP in OpenTimeTrial, DOWN in ClassicCountdown)
    if (tex_timer_blot_.id != 0 && tex_timer_blot_.id != textures_->white_texture()) {
        draw_sprite_centered(tex_timer_blot_, 400.0f, 52.0f, 92.0f, 0.96f);
    } else {
        draw_bordered_panel(316.0f, 10.0f, 168.0f, 76.0f,
                            ColorRGBA4{0.05f, 0.12f, 0.24f, 0.78f},
                            ColorRGBA4{0.85f, 0.92f, 1.0f, 0.85f}, 2.0f);
    }

    ColorRGBA4 timer_color{1.0f, 0.95f, 0.55f, 1.0f};
    int32_t blot_ticks = hud.remaining_ticks;
    if (hud.count_up_timer) {
        blot_ticks = hud.elapsed_ticks;
        const float elapsed_sec = static_cast<float>(hud.elapsed_ticks) / 100.0f;
        if (elapsed_sec <= hud.gold_sec) {
            timer_color = ColorRGBA4{1.0f, 0.94f, 0.45f, 1.0f};
        } else if (elapsed_sec <= hud.silver_sec) {
            timer_color = ColorRGBA4{0.92f, 0.96f, 1.0f, 1.0f};
        } else if (elapsed_sec <= hud.bronze_sec) {
            timer_color = ColorRGBA4{0.98f, 0.72f, 0.45f, 1.0f};
        } else {
            timer_color = ColorRGBA4{0.80f, 0.84f, 0.90f, 1.0f};
        }
    } else if (hud.remaining_ticks <= 1000 && hud.phase == hb::game::RacePhase::Racing) {
        timer_color = ColorRGBA4{1.0f, 0.35f, 0.28f, 1.0f};
    }
    draw_authentic_timer(blot_ticks, 400.0f, 15.0f, 0.95f, timer_color);

    // Top-left MENU button (sits cleanly next to Android RESET corner badge)
    draw_button(hb::game::MenuLayoutMetrics::kInRaceMenuButton, "MENU",
                ColorRGBA4{0.06f, 0.10f, 0.19f, 0.78f},
                ColorRGBA4{0.72f, 0.84f, 0.98f, 0.82f},
                ColorRGBA4{0.96f, 0.98f, 1.0f, 1.0f}, 0.42f);

    // Race name & score / elapsed readout (top-right, below CAM badge)
    draw_text_centered(font_16_, hud.race_name, 400.0f, 88.0f, 0.75f,
                       ColorRGBA4{1.0f, 1.0f, 1.0f, 0.95f}, true);

    std::string stats;
    if (hud.count_up_timer) {
        char target_buf[48];
        std::snprintf(target_buf, sizeof(target_buf), "GOLD %.1fs   PTS %d",
                      hud.gold_sec, hud.score);
        stats = target_buf;
    } else {
        stats = "TIME " + format_time_tenths(hud.elapsed_ticks) +
                "   PTS " + std::to_string(hud.score);
    }
    draw_bordered_panel(598.0f, 52.0f, 186.0f, 28.0f,
                        ColorRGBA4{0.05f, 0.09f, 0.17f, 0.65f},
                        ColorRGBA4{0.65f, 0.78f, 0.94f, 0.55f}, 1.5f);
    draw_text_centered(font_14_, stats, 691.0f, 57.0f, 0.75f,
                       ColorRGBA4{0.93f, 0.97f, 1.0f, 1.0f}, true);

    // Status pills (active checkpoint, dizzy, tarpit)
    if (!hud.active_checkpoint.empty()) {
        draw_text(font_14_, "CP " + hud.active_checkpoint + ")", 18.0f, 62.0f, 0.8f,
                  ColorRGBA4{0.55f, 0.96f, 0.70f, 1.0f}, true);
    }
    if (hud.is_in_tarpit) {
        draw_text_centered(font_28_, "STUCK IN TAR!", 400.0f, 140.0f, 0.75f,
                           ColorRGBA4{1.0f, 0.50f, 0.25f, 1.0f}, true);
    } else if (hud.is_dizzy) {
        draw_text_centered(font_28_, "DIZZY!", 400.0f, 140.0f, 0.75f,
                           ColorRGBA4{1.0f, 0.90f, 0.25f, 1.0f}, true);
    }

    // Transient event banner
    if (hud.phase == hb::game::RacePhase::Racing && hud.banner_ticks > 0 && !hud.banner_text.empty()) {
        const float alpha = std::clamp(static_cast<float>(hud.banner_ticks) / 25.0f, 0.0f, 1.0f);
        draw_text_centered(font_28_, hud.banner_text, 400.0f, 180.0f, 0.72f,
                           ColorRGBA4{1.0f, 0.95f, 0.40f, alpha}, true);
    }

    // Countdown sprites (Ready -> Set -> Go)
    if (hud.phase == hb::game::RacePhase::Countdown) {
        if (hud.countdown_ticks > 200) {
            if (tex_ready_.id != textures_->white_texture()) {
                draw_sprite_centered(tex_ready_, 400.0f, 270.0f, 118.0f);
            } else {
                draw_text_centered(font_28_, "READY", 400.0f, 240.0f, 1.4f, ColorRGBA4{1.0f, 0.9f, 0.2f, 1.0f});
            }
        } else if (hud.countdown_ticks > 100) {
            if (tex_set_.id != textures_->white_texture()) {
                draw_sprite_centered(tex_set_, 400.0f, 270.0f, 118.0f);
            } else {
                draw_text_centered(font_28_, "SET", 400.0f, 240.0f, 1.4f, ColorRGBA4{1.0f, 0.7f, 0.2f, 1.0f});
            }
        } else {
            if (tex_go_.id != textures_->white_texture()) {
                draw_sprite_centered(tex_go_, 400.0f, 270.0f, 128.0f);
            } else {
                draw_text_centered(font_28_, "GO!", 400.0f, 240.0f, 1.6f, ColorRGBA4{0.4f, 1.0f, 0.4f, 1.0f});
            }
        }
    } else if (hud.phase == hb::game::RacePhase::Racing && hud.go_banner_ticks > 0) {
        const float alpha = std::clamp(static_cast<float>(hud.go_banner_ticks) / 40.0f, 0.0f, 1.0f);
        draw_sprite_centered(tex_go_, 400.0f, 250.0f, 110.0f, alpha);
    }

    // Goal Reached / Time Up result overlay
    const float full_x = -vp_offset_x_ / vp_scale_;
    const float full_y = -vp_offset_y_ / vp_scale_;
    const float full_w = static_cast<float>(vp_w_) / vp_scale_;
    const float full_h = static_cast<float>(vp_h_) / vp_scale_;

    if (hud.phase == hb::game::RacePhase::GoalReached) {
        draw_solid_rect(full_x, full_y, full_w, full_h, ColorRGBA4{0.02f, 0.05f, 0.12f, 0.52f});
        draw_bordered_panel(170.0f, 130.0f, 460.0f, 360.0f,
                            ColorRGBA4{0.07f, 0.13f, 0.25f, 0.92f},
                            ColorRGBA4{0.98f, 0.82f, 0.28f, 0.95f}, 3.0f);
        if (tex_winner_.id != textures_->white_texture()) {
            draw_sprite_centered(tex_winner_, 400.0f, 198.0f, 84.0f);
        } else {
            draw_text_centered(font_28_, "GOAL REACHED!", 400.0f, 168.0f, 1.05f,
                               ColorRGBA4{1.0f, 0.90f, 0.30f, 1.0f});
        }

        draw_text_centered(font_28_, "TIME  " + format_time_tenths(hud.elapsed_ticks), 400.0f, 252.0f, 0.78f,
                           ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f});
        const std::string rank_label = (hud.awarded_medal == hb::game::Medal::None)
                                           ? ("SCORE " + std::to_string(hud.score) + "   RANK: NO RANK")
                                           : ("SCORE " + std::to_string(hud.score) + "   MEDAL: " +
                                              hb::game::medal_name(hud.awarded_medal));
        draw_text_centered(font_16_, rank_label,
                           400.0f, 294.0f, 0.85f, ColorRGBA4{0.85f, 0.94f, 1.0f, 1.0f});

        if (const auto* mtex = medal_texture(hud.awarded_medal)) {
            draw_sprite_centered(*mtex, 400.0f, 364.0f, 74.0f);
        } else {
            draw_bordered_panel(304.0f, 338.0f, 192.0f, 52.0f,
                                ColorRGBA4{0.14f, 0.19f, 0.30f, 0.85f},
                                ColorRGBA4{0.62f, 0.72f, 0.88f, 0.80f}, 2.0f);
            draw_text_centered(font_28_, "NO RANK", 400.0f, 349.0f, 0.68f,
                               ColorRGBA4{0.86f, 0.91f, 0.98f, 0.95f}, true);
        }

        draw_button(hb::game::MenuLayoutMetrics::kResultNextButton, "NEXT",
                    ColorRGBA4{0.10f, 0.52f, 0.24f, 0.96f},
                    ColorRGBA4{0.62f, 0.98f, 0.70f, 0.95f},
                    ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.56f);
        draw_button(hb::game::MenuLayoutMetrics::kResultRetryButton, "RETRY",
                    ColorRGBA4{0.07f, 0.44f, 0.72f, 0.96f},
                    ColorRGBA4{0.62f, 0.88f, 1.0f, 0.95f},
                    ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.56f);
        draw_button(hb::game::MenuLayoutMetrics::kResultMenuButton, "LEVELS",
                    ColorRGBA4{0.25f, 0.30f, 0.40f, 0.96f},
                    ColorRGBA4{0.78f, 0.84f, 0.92f, 0.92f},
                    ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.52f);
    } else if (hud.phase == hb::game::RacePhase::TimeUp) {
        draw_solid_rect(full_x, full_y, full_w, full_h, ColorRGBA4{0.08f, 0.02f, 0.02f, 0.55f});
        draw_bordered_panel(190.0f, 150.0f, 420.0f, 340.0f,
                            ColorRGBA4{0.18f, 0.07f, 0.09f, 0.92f},
                            ColorRGBA4{0.96f, 0.38f, 0.34f, 0.95f}, 3.0f);
        if (tex_lost_.id != textures_->white_texture()) {
            draw_sprite_centered(tex_lost_, 400.0f, 224.0f, 86.0f);
        } else {
            draw_text_centered(font_28_, "TIME UP!", 400.0f, 198.0f, 1.2f,
                               ColorRGBA4{1.0f, 0.38f, 0.32f, 1.0f});
        }

        draw_text_centered(font_28_, "TIME  " + format_time_tenths(hud.elapsed_ticks), 400.0f, 294.0f, 0.78f,
                           ColorRGBA4{1.0f, 0.94f, 0.94f, 1.0f});
        draw_text_centered(font_16_, "OUT OF TIME - TRY AGAIN!", 400.0f, 346.0f, 0.82f,
                           ColorRGBA4{1.0f, 0.76f, 0.74f, 1.0f});

        draw_button(hb::game::MenuLayoutMetrics::kTimeUpRetryButton, "RETRY",
                    ColorRGBA4{0.07f, 0.48f, 0.76f, 0.96f},
                    ColorRGBA4{0.62f, 0.88f, 1.0f, 0.95f},
                    ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.56f);
        draw_button(hb::game::MenuLayoutMetrics::kTimeUpMenuButton, "LEVELS",
                    ColorRGBA4{0.25f, 0.30f, 0.40f, 0.96f},
                    ColorRGBA4{0.78f, 0.84f, 0.92f, 0.92f},
                    ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.52f);
    }

    flush_batch(textures_->white_texture());
    if (touch_ui != nullptr && touch_ui->visible &&
        (hud.phase == hb::game::RacePhase::Countdown || hud.phase == hb::game::RacePhase::Racing)) {
        draw_touch_controls(*touch_ui);
    }
    gl_->BindVertexArray(0);
    gl_->Disable(GL_BLEND);
    gl_->DepthMask(GL_TRUE);
    gl_->Enable(GL_DEPTH_TEST);
}

void HudRenderer::render_level_select(const hb::game::LevelSelectMenu& menu,
                                      const hb::game::RaceController& controller,
                                      int viewport_w,
                                      int viewport_h) {
    begin_frame(viewport_w, viewport_h);

    // Subtle dark backdrop covering entire widescreen viewport over live 3D level preview
    const float full_x = -vp_offset_x_ / vp_scale_;
    const float full_y = -vp_offset_y_ / vp_scale_;
    const float full_w = static_cast<float>(vp_w_) / vp_scale_;
    const float full_h = static_cast<float>(vp_h_) / vp_scale_;
    draw_solid_rect(full_x, full_y, full_w, full_h, ColorRGBA4{0.04f, 0.07f, 0.14f, 0.62f});

    // Title banner
    draw_text_centered(font_28_, "SELECT RACE", 400.0f, 28.0f, 1.08f,
                       ColorRGBA4{1.0f, 0.90f, 0.28f, 1.0f}, true);
    draw_text_centered(font_14_, "TAP A RACE TO PREVIEW  |  TAP AGAIN OR PRESS PLAY!",
                       400.0f, 76.0f, 0.82f, ColorRGBA4{0.82f, 0.90f, 1.0f, 0.92f}, true);

    // Left panel: scrollable list of 15 races
    const auto& lp = hb::game::MenuLayoutMetrics::kListPanel;
    draw_bordered_panel(lp.x, lp.y, lp.w, lp.h,
                        ColorRGBA4{0.05f, 0.09f, 0.18f, 0.88f},
                        ColorRGBA4{0.42f, 0.64f, 0.92f, 0.85f}, 2.5f);

    const auto& races = menu.races();
    const int32_t count = static_cast<int32_t>(races.size());
    for (int slot = 0; slot < hb::game::MenuLayoutMetrics::kVisibleRows; ++slot) {
        const int32_t idx = menu.scroll_offset() + slot;
        if (idx >= count) {
            break;
        }
        const auto& r = races[static_cast<size_t>(idx)];
        const auto rect = hb::game::MenuLayoutMetrics::row_rect(slot);
        const bool is_sel = (idx == menu.selected_index());
        const bool is_hov = (idx == menu.hovered_index());

        const ColorRGBA4 fill = is_sel ? ColorRGBA4{0.10f, 0.46f, 0.78f, 0.96f}
                                : (is_hov ? ColorRGBA4{0.14f, 0.24f, 0.42f, 0.92f}
                                          : ColorRGBA4{0.08f, 0.14f, 0.25f, 0.82f});
        const ColorRGBA4 border = is_sel ? ColorRGBA4{1.0f, 0.88f, 0.30f, 1.0f}
                                         : ColorRGBA4{0.32f, 0.46f, 0.68f, 0.60f};
        draw_bordered_panel(rect.x, rect.y, rect.w, rect.h, fill, border, is_sel ? 2.0f : 1.0f);

        const std::string label = std::to_string(idx + 1) + ". " + r.display_name;
        draw_text(font_16_, label, rect.x + 12.0f, rect.y + 10.0f, 0.85f,
                  is_sel ? ColorRGBA4{1.0f, 0.98f, 0.82f, 1.0f}
                         : ColorRGBA4{0.92f, 0.96f, 1.0f, 0.95f}, true);

        const auto best_m = controller.best_medal(idx);
        if (best_m != hb::game::Medal::None) {
            if (const auto* mtex = medal_texture(best_m)) {
                draw_sprite_centered(*mtex, rect.x + rect.w - 28.0f, rect.y + rect.h * 0.5f, 30.0f);
            }
        } else {
            char row_meta[32];
            if (controller.mode() == hb::game::RaceMode::OpenTimeTrial) {
                std::snprintf(row_meta, sizeof(row_meta), "G %.1fs", r.gold_sec);
            } else {
                std::snprintf(row_meta, sizeof(row_meta), "%.0f SEC", r.time_pool_sec);
            }
            draw_text(font_12_, row_meta, rect.x + rect.w - 60.0f, rect.y + 15.0f, 0.92f,
                      ColorRGBA4{0.78f, 0.89f, 1.0f, 0.90f}, true);
        }
    }

    // Scroll buttons
    if (menu.scroll_offset() > 0) {
        draw_button(hb::game::MenuLayoutMetrics::kScrollUpBtn, "^",
                    ColorRGBA4{0.10f, 0.22f, 0.38f, 0.95f},
                    ColorRGBA4{0.62f, 0.82f, 1.0f, 0.85f},
                    ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.52f);
    }
    if (menu.scroll_offset() < menu.max_scroll_offset()) {
        draw_button(hb::game::MenuLayoutMetrics::kScrollDownBtn, "v",
                    ColorRGBA4{0.10f, 0.22f, 0.38f, 0.95f},
                    ColorRGBA4{0.62f, 0.82f, 1.0f, 0.85f},
                    ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.52f);
    }

    // Right panel: selected race details + thumbnail + PLAY button
    const auto& dp = hb::game::MenuLayoutMetrics::kDetailPanel;
    draw_bordered_panel(dp.x, dp.y, dp.w, dp.h,
                        ColorRGBA4{0.05f, 0.09f, 0.18f, 0.88f},
                        ColorRGBA4{0.42f, 0.64f, 0.92f, 0.85f}, 2.5f);

    if (const auto* sel = menu.selected_race()) {
        draw_text_centered(font_28_, sel->display_name, dp.x + dp.w * 0.5f, dp.y + 12.0f, 0.56f,
                           ColorRGBA4{1.0f, 0.94f, 0.45f, 1.0f}, true);

        const auto& tr = hb::game::MenuLayoutMetrics::kThumbRect;
        draw_bordered_panel(tr.x, tr.y, tr.w, tr.h,
                            ColorRGBA4{0.02f, 0.04f, 0.08f, 0.90f},
                            ColorRGBA4{0.65f, 0.80f, 1.0f, 0.80f}, 2.0f);
        if (!sel->thumbnail_texture.empty()) {
            const TextureEntry thumb = textures_->get_entry(sel->thumbnail_texture, TextureUsage::UiSprite);
            if (thumb.id != textures_->white_texture() && thumb.width > 0 && thumb.height > 0) {
                // Preserve native aspect ratio inside kThumbRect (e.g. 128x128 Tourney-* stays crisp square).
                const float nat_aspect = static_cast<float>(thumb.width) / static_cast<float>(thumb.height);
                const float box_aspect = tr.w / tr.h;
                float dw = tr.w;
                float dh = tr.h;
                if (nat_aspect > box_aspect) {
                    dh = tr.w / nat_aspect;
                } else {
                    dw = tr.h * nat_aspect;
                }
                const float dx = tr.x + (tr.w - dw) * 0.5f;
                const float dy = tr.y + (tr.h - dh) * 0.5f;
                draw_textured_rect(thumb.id, dx, dy, dw, dh);
            }
        }

        const float info_x = dp.x + 28.0f;
        float info_y = tr.y + tr.h + 14.0f;
        char buf[64];
        if (controller.mode() == hb::game::RaceMode::OpenTimeTrial) {
            std::snprintf(buf, sizeof(buf), "MODE: OPEN TIME TRIAL");
        } else {
            std::snprintf(buf, sizeof(buf), "POOL: %.0f SEC    PAR: %.0f SEC", sel->time_pool_sec, sel->par_sec);
        }
        draw_text(font_12_, buf, info_x, info_y, 0.95f, ColorRGBA4{0.92f, 0.96f, 1.0f, 1.0f}, true);
        info_y += 22.0f;

        std::snprintf(buf, sizeof(buf), "WEASEL: %.1f s    GOLD: %.1f s", sel->weasel_sec, sel->gold_sec);
        draw_text(font_12_, buf, info_x, info_y, 1.0f, ColorRGBA4{1.0f, 0.88f, 0.34f, 1.0f}, true);
        info_y += 22.0f;

        std::snprintf(buf, sizeof(buf), "SILVER: %.1f s    BRONZE: %.1f s", sel->silver_sec, sel->bronze_sec);
        draw_text(font_12_, buf, info_x, info_y, 1.0f, ColorRGBA4{0.82f, 0.88f, 0.96f, 1.0f}, true);
        info_y += 22.0f;

        if (controller.mode() == hb::game::RaceMode::OpenTimeTrial) {
            draw_text(font_12_, "NO LIMIT  |  NO RANK > 120s", info_x, info_y, 0.90f,
                      ColorRGBA4{0.72f, 0.84f, 0.96f, 0.88f}, true);
            info_y += 22.0f;
        }

        const int32_t best_t = controller.best_time_ticks(sel->index);
        if (best_t > 0) {
            draw_text(font_12_, "BEST: " + format_time_tenths(best_t) + " s (" +
                                    hb::game::medal_name(controller.best_medal(sel->index)) + ")",
                      info_x, info_y, 1.0f, ColorRGBA4{0.52f, 0.96f, 0.68f, 1.0f}, true);
        } else {
            draw_text(font_12_, "FILE: " + sel->level_file, info_x, info_y, 0.95f,
                      ColorRGBA4{0.70f, 0.82f, 0.94f, 0.88f}, true);
        }
    }

    draw_button(hb::game::MenuLayoutMetrics::kPlayButton, "PLAY!",
                ColorRGBA4{0.08f, 0.56f, 0.24f, 0.96f},
                ColorRGBA4{0.62f, 0.98f, 0.68f, 1.0f},
                ColorRGBA4{1.0f, 1.0f, 1.0f, 1.0f}, 0.82f);

    flush_batch(textures_->white_texture());
    gl_->BindVertexArray(0);
    gl_->Disable(GL_BLEND);
    gl_->DepthMask(GL_TRUE);
    gl_->Enable(GL_DEPTH_TEST);
}

}  // namespace hb::render
