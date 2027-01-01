#include "render/SceneRenderer.hpp"
#include "render/ShaderSources.hpp"
#include "game/DynamicWorld.hpp"

#include <SDL3/SDL_error.h>
#include <SDL3/SDL_log.h>
#include <SDL3/SDL_surface.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <unordered_map>

#if defined(HAMSTERBALL_HAS_LIBPNG)
#include <png.h>
#endif

namespace hb::render {

namespace {

GLuint compile_shader(const GlApi& gl, GLenum type, const char* src, std::string& error_out) {
    const GLuint shader = gl.CreateShader(type);
    if (shader == 0) {
        error_out = "glCreateShader failed";
        return 0;
    }
    gl.ShaderSource(shader, 1, &src, nullptr);
    gl.CompileShader(shader);

    GLint compiled = GL_FALSE;
    gl.GetShaderiv(shader, GL_COMPILE_STATUS, &compiled);
    if (compiled != GL_TRUE) {
        GLint log_len = 0;
        gl.GetShaderiv(shader, GL_INFO_LOG_LENGTH, &log_len);
        std::string log(static_cast<size_t>(std::max(log_len, 1)), '\0');
        gl.GetShaderInfoLog(shader, log_len, nullptr, log.data());
        gl.DeleteShader(shader);
        error_out = std::string("Shader compile error: ") + log;
        return 0;
    }
    return shader;
}

}  // namespace

bool SceneRenderer::init(const std::string& textures_dir,
                         std::string& error_out,
                         const std::string& textures_hd_dir) {
    if (!gl_.load(error_out)) {
        return false;
    }

    const auto* version_str = reinterpret_cast<const char*>(gl_.GetString(GL_VERSION));
    const auto* renderer_str = reinterpret_cast<const char*>(gl_.GetString(GL_RENDERER));
    SDL_Log("[SceneRenderer] GL_VERSION  : %s", version_str ? version_str : "unknown");
    SDL_Log("[SceneRenderer] GL_RENDERER : %s", renderer_str ? renderer_str : "unknown");

    if (!compile_program(error_out)) {
        return false;
    }
    if (!compile_sky_program(error_out)) {
        return false;
    }
    if (!init_shadow_quad()) {
        error_out = "Failed to initialize blob shadow quad";
        return false;
    }
    if (!textures_.init(gl_, textures_dir, textures_hd_dir)) {
        error_out = "Failed to initialize TextureCache";
        return false;
    }

    initialized_ = true;
    return true;
}

void SceneRenderer::shutdown() {
    if (!initialized_) {
        return;
    }
    clear_world();
    textures_.shutdown();
    if (shadow_ebo_ != 0) {
        gl_.DeleteBuffers(1, &shadow_ebo_);
        shadow_ebo_ = 0;
    }
    if (shadow_vbo_ != 0) {
        gl_.DeleteBuffers(1, &shadow_vbo_);
        shadow_vbo_ = 0;
    }
    if (shadow_vao_ != 0) {
        gl_.DeleteVertexArrays(1, &shadow_vao_);
        shadow_vao_ = 0;
    }
    if (sky_vao_ != 0) {
        gl_.DeleteVertexArrays(1, &sky_vao_);
        sky_vao_ = 0;
    }
    if (sky_program_ != 0) {
        gl_.DeleteProgram(sky_program_);
        sky_program_ = 0;
    }
    if (program_ != 0) {
        gl_.DeleteProgram(program_);
        program_ = 0;
    }
    initialized_ = false;
}

bool SceneRenderer::compile_program(std::string& error_out) {
    const GLuint vs = compile_shader(gl_, GL_VERTEX_SHADER, shaders::kWorldVertexShaderSrc, error_out);
    if (vs == 0) {
        return false;
    }
    const GLuint fs = compile_shader(gl_, GL_FRAGMENT_SHADER, shaders::kWorldFragmentShaderSrc, error_out);
    if (fs == 0) {
        gl_.DeleteShader(vs);
        return false;
    }

    program_ = gl_.CreateProgram();
    gl_.AttachShader(program_, vs);
    gl_.AttachShader(program_, fs);
    gl_.LinkProgram(program_);
    gl_.DeleteShader(vs);
    gl_.DeleteShader(fs);

    GLint linked = GL_FALSE;
    gl_.GetProgramiv(program_, GL_LINK_STATUS, &linked);
    if (linked != GL_TRUE) {
        GLint log_len = 0;
        gl_.GetProgramiv(program_, GL_INFO_LOG_LENGTH, &log_len);
        std::string log(static_cast<size_t>(std::max(log_len, 1)), '\0');
        gl_.GetProgramInfoLog(program_, log_len, nullptr, log.data());
        gl_.DeleteProgram(program_);
        program_ = 0;
        error_out = std::string("Shader link error: ") + log;
        return false;
    }

    uniforms_.uViewProj = gl_.GetUniformLocation(program_, "uViewProj");
    uniforms_.uModel = gl_.GetUniformLocation(program_, "uModel");
    uniforms_.uCameraPos = gl_.GetUniformLocation(program_, "uCameraPos");
    uniforms_.uLightDir = gl_.GetUniformLocation(program_, "uLightDir");
    uniforms_.uLightColor = gl_.GetUniformLocation(program_, "uLightColor");
    uniforms_.uSkyBounceColor = gl_.GetUniformLocation(program_, "uSkyBounceColor");
    uniforms_.uGroundBounceColor = gl_.GetUniformLocation(program_, "uGroundBounceColor");
    uniforms_.uLightProfile = gl_.GetUniformLocation(program_, "uLightProfile");
    uniforms_.uSpecScale = gl_.GetUniformLocation(program_, "uSpecScale");
    uniforms_.uUseVertexAO = gl_.GetUniformLocation(program_, "uUseVertexAO");
    uniforms_.uMatAmbient = gl_.GetUniformLocation(program_, "uMatAmbient");
    uniforms_.uMatDiffuse = gl_.GetUniformLocation(program_, "uMatDiffuse");
    uniforms_.uMatSpecular = gl_.GetUniformLocation(program_, "uMatSpecular");
    uniforms_.uMatEmissive = gl_.GetUniformLocation(program_, "uMatEmissive");
    uniforms_.uMatPower = gl_.GetUniformLocation(program_, "uMatPower");
    uniforms_.uSurfaceParams = gl_.GetUniformLocation(program_, "uSurfaceParams");
    uniforms_.uPointLightPosRadius = gl_.GetUniformLocation(program_, "uPointLightPosRadius");
    uniforms_.uPointLightColor = gl_.GetUniformLocation(program_, "uPointLightColor");
    uniforms_.uHasTexture = gl_.GetUniformLocation(program_, "uHasTexture");
    uniforms_.uAlphaTest = gl_.GetUniformLocation(program_, "uAlphaTest");
    uniforms_.uAlphaMult = gl_.GetUniformLocation(program_, "uAlphaMult");
    uniforms_.uShadowSoftness = gl_.GetUniformLocation(program_, "uShadowSoftness");
    uniforms_.uShaderMode = gl_.GetUniformLocation(program_, "uShaderMode");
    uniforms_.uWireColor = gl_.GetUniformLocation(program_, "uWireColor");
    uniforms_.uFogColor = gl_.GetUniformLocation(program_, "uFogColor");
    uniforms_.uFogStrength = gl_.GetUniformLocation(program_, "uFogStrength");
    uniforms_.uWaveParams = gl_.GetUniformLocation(program_, "uWaveParams");
    uniforms_.uTex = gl_.GetUniformLocation(program_, "uTex");
    return true;
}

bool SceneRenderer::compile_sky_program(std::string& error_out) {
    const GLuint vs = compile_shader(gl_, GL_VERTEX_SHADER, shaders::kSkyVertexShaderSrc, error_out);
    if (vs == 0) {
        return false;
    }
    const GLuint fs = compile_shader(gl_, GL_FRAGMENT_SHADER, shaders::kSkyFragmentShaderSrc, error_out);
    if (fs == 0) {
        gl_.DeleteShader(vs);
        return false;
    }

    sky_program_ = gl_.CreateProgram();
    gl_.AttachShader(sky_program_, vs);
    gl_.AttachShader(sky_program_, fs);
    gl_.LinkProgram(sky_program_);
    gl_.DeleteShader(vs);
    gl_.DeleteShader(fs);

    GLint linked = GL_FALSE;
    gl_.GetProgramiv(sky_program_, GL_LINK_STATUS, &linked);
    if (linked != GL_TRUE) {
        GLint log_len = 0;
        gl_.GetProgramiv(sky_program_, GL_INFO_LOG_LENGTH, &log_len);
        std::string log(static_cast<size_t>(std::max(log_len, 1)), '\0');
        gl_.GetProgramInfoLog(sky_program_, log_len, nullptr, log.data());
        gl_.DeleteProgram(sky_program_);
        sky_program_ = 0;
        error_out = std::string("Sky shader link error: ") + log;
        return false;
    }

    sky_u_zenith_ = gl_.GetUniformLocation(sky_program_, "uSkyZenith");
    sky_u_horizon_ = gl_.GetUniformLocation(sky_program_, "uSkyHorizon");
    sky_u_nadir_ = gl_.GetUniformLocation(sky_program_, "uSkyNadir");
    sky_u_has_tex_ = gl_.GetUniformLocation(sky_program_, "uHasSkyTex");
    sky_u_cloud_opacity_ = gl_.GetUniformLocation(sky_program_, "uCloudOpacity");
    sky_u_params_ = gl_.GetUniformLocation(sky_program_, "uSkyParams");
    sky_u_tex_ = gl_.GetUniformLocation(sky_program_, "uSkyTex");
    gl_.GenVertexArrays(1, &sky_vao_);
    return true;
}

bool SceneRenderer::init_shadow_quad() {
    const hb::core::MeshVertex quad_verts[4] = {
        {-1.0f, 0.0f, -1.0f, 0.0f, 1.0f, 0.0f, -1.0f, -1.0f},
        { 1.0f, 0.0f, -1.0f, 0.0f, 1.0f, 0.0f,  1.0f, -1.0f},
        { 1.0f, 0.0f,  1.0f, 0.0f, 1.0f, 0.0f,  1.0f,  1.0f},
        {-1.0f, 0.0f,  1.0f, 0.0f, 1.0f, 0.0f, -1.0f,  1.0f},
    };
    const uint32_t quad_indices[6] = {0, 1, 2, 0, 2, 3};

    gl_.GenVertexArrays(1, &shadow_vao_);
    gl_.BindVertexArray(shadow_vao_);

    gl_.GenBuffers(1, &shadow_vbo_);
    gl_.BindBuffer(GL_ARRAY_BUFFER, shadow_vbo_);
    gl_.BufferData(GL_ARRAY_BUFFER, sizeof(quad_verts), quad_verts, GL_STATIC_DRAW);

    gl_.GenBuffers(1, &shadow_ebo_);
    gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, shadow_ebo_);
    gl_.BufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(quad_indices), quad_indices, GL_STATIC_DRAW);

    constexpr GLsizei stride = static_cast<GLsizei>(sizeof(hb::core::MeshVertex));
    gl_.EnableVertexAttribArray(0);
    gl_.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, x)));
    gl_.EnableVertexAttribArray(1);
    gl_.VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, nx)));
    gl_.EnableVertexAttribArray(2);
    gl_.VertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, u)));

    gl_.BindVertexArray(0);
    gl_.BindBuffer(GL_ARRAY_BUFFER, 0);
    gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    return shadow_vao_ != 0 && shadow_vbo_ != 0 && shadow_ebo_ != 0;
}

void SceneRenderer::draw_sky_gradient(int viewport_w, int viewport_h, float sky_yaw_rad) const {
    if (sky_program_ == 0 || sky_vao_ == 0) {
        return;
    }
    gl_.Disable(GL_DEPTH_TEST);
    gl_.DepthMask(GL_FALSE);
    gl_.Disable(GL_CULL_FACE);
    gl_.Disable(GL_BLEND);

    gl_.UseProgram(sky_program_);
    gl_.Uniform3f(sky_u_zenith_,
                  backdrop_.zenith_color.r, backdrop_.zenith_color.g, backdrop_.zenith_color.b);
    gl_.Uniform3f(sky_u_horizon_,
                  backdrop_.horizon_color.r, backdrop_.horizon_color.g, backdrop_.horizon_color.b);
    gl_.Uniform3f(sky_u_nadir_,
                  backdrop_.nadir_color.r, backdrop_.nadir_color.g, backdrop_.nadir_color.b);

    const bool use_sky_tex = (sky_texture_id_ != 0 &&
                              sky_texture_id_ != textures_.white_texture() &&
                              backdrop_.cloud_opacity > 0.001f);
    gl_.Uniform1i(sky_u_has_tex_, use_sky_tex ? 1 : 0);
    gl_.Uniform1f(sky_u_cloud_opacity_, backdrop_.cloud_opacity);
    const float aspect = static_cast<float>(std::max(viewport_w, 1)) /
                         static_cast<float>(std::max(viewport_h, 1));
    gl_.Uniform4f(sky_u_params_, aspect, sky_yaw_rad, backdrop_.cloud_tile_scale, 0.0f);
    gl_.Uniform1i(sky_u_tex_, 0);
    if (use_sky_tex) {
        gl_.ActiveTexture(GL_TEXTURE0);
        gl_.BindTexture(GL_TEXTURE_2D, sky_texture_id_);
    }

    gl_.BindVertexArray(sky_vao_);
    gl_.DrawArrays(GL_TRIANGLES, 0, 3);
    gl_.BindVertexArray(0);
}

void SceneRenderer::draw_blob_shadow(const BlobShadow& shadow) const {
    if (shadow_vao_ == 0 || !shadow.valid || shadow.opacity <= 0.01f) {
        return;
    }
    const hb::math::Vec3 up = shadow.normal.normalized({0.0f, 1.0f, 0.0f});
    const hb::math::Vec3 ref = (std::abs(up.y) < 0.9f)
        ? hb::math::Vec3{0.0f, 1.0f, 0.0f}
        : hb::math::Vec3{1.0f, 0.0f, 0.0f};
    const hb::math::Vec3 tangent = ref.cross(up).normalized({1.0f, 0.0f, 0.0f});
    const hb::math::Vec3 bitangent = up.cross(tangent).normalized({0.0f, 0.0f, 1.0f});
    const hb::math::Vec3 anti_light = -light_dir_;
    const hb::math::Vec3 light_proj = (anti_light - up * anti_light.dot(up));
    const hb::math::Vec3 shadow_shift =
        (light_proj.length_sq() > 1e-4f) ? (light_proj.normalized() * 4.5f) : hb::math::Vec3{};
    const hb::math::Vec3 pos = shadow.position + shadow_shift + up * 0.75f;

    hb::math::Mat4 model = hb::math::Mat4::identity();
    model.at(0, 0) = tangent.x * shadow.radius;
    model.at(0, 1) = tangent.y * shadow.radius;
    model.at(0, 2) = tangent.z * shadow.radius;
    model.at(1, 0) = up.x;
    model.at(1, 1) = up.y;
    model.at(1, 2) = up.z;
    model.at(2, 0) = bitangent.x * shadow.radius;
    model.at(2, 1) = bitangent.y * shadow.radius;
    model.at(2, 2) = bitangent.z * shadow.radius;
    model.at(3, 0) = pos.x;
    model.at(3, 1) = pos.y;
    model.at(3, 2) = pos.z;

    gl_.Disable(GL_CULL_FACE);
    gl_.Enable(GL_BLEND);
    gl_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    gl_.DepthMask(GL_FALSE);
    gl_.Enable(GL_POLYGON_OFFSET_FILL);
    gl_.PolygonOffset(-2.5f, -2.5f);

    gl_.UniformMatrix4fv(uniforms_.uModel, 1, GL_FALSE, model.m.data());
    gl_.Uniform4f(uniforms_.uWaveParams, 0.0f, 0.0f, 0.0f, 0.0f);
    gl_.Uniform1i(uniforms_.uShaderMode, 4);
    gl_.Uniform1f(uniforms_.uAlphaMult, shadow.opacity);
    gl_.Uniform1f(uniforms_.uShadowSoftness, shadow.softness);

    gl_.BindVertexArray(shadow_vao_);
    gl_.DrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_INT, nullptr);
    gl_.BindVertexArray(0);
    gl_.Disable(GL_POLYGON_OFFSET_FILL);
    gl_.DepthMask(GL_TRUE);
}

void SceneRenderer::clear_world() {
    if (!initialized_) {
        return;
    }
    for (DrawBatch& b : batches_) {
        if (b.tri_ebo != 0) {
            gl_.DeleteBuffers(1, &b.tri_ebo);
        }
        if (b.line_ebo != 0) {
            gl_.DeleteBuffers(1, &b.line_ebo);
        }
    }
    batches_.clear();
    sky_texture_id_ = 0;
    if (world_ao_vbo_ != 0) {
        gl_.DeleteBuffers(1, &world_ao_vbo_);
        world_ao_vbo_ = 0;
    }
    if (world_vbo_ != 0) {
        gl_.DeleteBuffers(1, &world_vbo_);
        world_vbo_ = 0;
    }
    if (world_vao_ != 0) {
        gl_.DeleteVertexArrays(1, &world_vao_);
        world_vao_ = 0;
    }
}

bool SceneRenderer::upload_world(const hb::core::MeshWorld& world,
                                 std::string& error_out,
                                 std::string_view level_stem) {
    if (!initialized_) {
        error_out = "SceneRenderer not initialized";
        return false;
    }
    clear_world();

    background_color_ = world.background_color;
    ambient_color_ = world.ambient_color;
    backdrop_ = resolve_race_backdrop(level_stem, world.background_color);
    lighting_ = resolve_race_lighting(level_stem, backdrop_, world.ambient_color);
    sky_texture_id_ = (!backdrop_.sky_texture.empty())
                          ? textures_.get_or_load(backdrop_.sky_texture, TextureUsage::BackdropSky)
                          : 0;
    if (!world.lights.empty()) {
        const auto& l = world.lights.front();
        const hb::math::Vec3 pos(l.position);
        const hb::math::Vec3 lookat(l.lookat);
        light_dir_ = (pos - lookat).normalized({0.45f, 0.78f, -0.43f});
        light_color_ = l.color;
    }

    if (world.vertices.empty()) {
        error_out = "MeshWorld has 0 vertices";
        return false;
    }

    gl_.GenVertexArrays(1, &world_vao_);
    gl_.BindVertexArray(world_vao_);

    gl_.GenBuffers(1, &world_vbo_);
    gl_.BindBuffer(GL_ARRAY_BUFFER, world_vbo_);
    gl_.BufferData(GL_ARRAY_BUFFER,
                   static_cast<GLsizeiptr>(world.vertices.size() * sizeof(hb::core::MeshVertex)),
                   world.vertices.data(),
                   GL_STATIC_DRAW);

    constexpr GLsizei stride = static_cast<GLsizei>(sizeof(hb::core::MeshVertex));
    gl_.EnableVertexAttribArray(0);
    gl_.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, x)));
    gl_.EnableVertexAttribArray(1);
    gl_.VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, nx)));
    gl_.EnableVertexAttribArray(2);
    gl_.VertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride,
                            reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, u)));

    const auto ao_t0 = std::chrono::steady_clock::now();
    const std::vector<float> vertex_ao = compute_world_vertex_ao(world);
    const auto ao_t1 = std::chrono::steady_clock::now();
    const double ao_ms = std::chrono::duration<double, std::milli>(ao_t1 - ao_t0).count();
    SDL_Log("[SceneRenderer] Baked load-time vertex AO (%llu verts) in %.2f ms (profile=%d)",
            static_cast<unsigned long long>(vertex_ao.size()),
            ao_ms,
            static_cast<int>(lighting_.profile.kind));

    gl_.GenBuffers(1, &world_ao_vbo_);
    gl_.BindBuffer(GL_ARRAY_BUFFER, world_ao_vbo_);
    gl_.BufferData(GL_ARRAY_BUFFER,
                   static_cast<GLsizeiptr>(vertex_ao.size() * sizeof(float)),
                   vertex_ao.data(),
                   GL_STATIC_DRAW);
    gl_.EnableVertexAttribArray(3);
    gl_.VertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, 0, nullptr);

    const std::vector<bool> dup_flags = find_duplicate_static_geom_indices(world);
    size_t skipped_dups = 0;
    batches_.reserve(world.geoms.size());
    for (size_t geom_idx = 0; geom_idx < world.geoms.size(); ++geom_idx) {
        const auto& geom = world.geoms[geom_idx];
        if (geom.indices.empty()) {
            continue;
        }
        if (geom_idx < dup_flags.size() && dup_flags[geom_idx]) {
            ++skipped_dups;
            continue;
        }
        PassBucket bucket = PassBucket::Opaque;
        if (geom.flags.is_hidden() || geom.material.diffuse.a <= 0.01f) {
            bucket = PassBucket::Trigger;
        } else if (geom.flags.is_decal) {
            bucket = PassBucket::Decal;
        } else if (geom.flags.is_translucent || geom.flags.is_alpha_test ||
                   geom.material.diffuse.a < 0.99f) {
            bucket = PassBucket::Translucent;
        } else {
            bucket = PassBucket::Opaque;
        }

        TextureUsage tex_usage = TextureUsage::WorldRepeat;
        if (bucket == PassBucket::Decal && classify_decal_wrap_clamp(world, geom)) {
            tex_usage = TextureUsage::WorldClamp;
        }
        const GLuint tex_id = (geom.material.has_texture && !geom.material.texture_filename.empty())
                                  ? textures_.get_or_load(geom.material.texture_filename, tex_usage)
                                  : textures_.white_texture();
        const bool is_reflective_glass =
            geom.material.has_reflection &&
            (geom.material.diffuse.a < 0.99f || geom.flags.is_alpha_test);

        std::array<std::vector<uint32_t>, 3> group_tris;
        if (!level_stem.empty()) {
            for (size_t i = 0; i + 2 < geom.indices.size(); i += 3) {
                const uint32_t i0 = geom.indices[i];
                const uint32_t i1 = geom.indices[i + 1];
                const uint32_t i2 = geom.indices[i + 2];
                uint8_t gid = 0;
                if (i0 < world.vertices.size() && i1 < world.vertices.size() && i2 < world.vertices.size()) {
                    const auto& mv0 = world.vertices[i0];
                    const auto& mv1 = world.vertices[i1];
                    const auto& mv2 = world.vertices[i2];
                    gid = hb::game::DynamicWorld::classify_vanishing_floor_group(
                        level_stem, geom,
                        {mv0.x, mv0.y, mv0.z},
                        {mv1.x, mv1.y, mv1.z},
                        {mv2.x, mv2.y, mv2.z});
                    if (gid >= group_tris.size()) {
                        gid = 0;
                    }
                }
                auto& dst = group_tris[gid];
                dst.push_back(i0);
                dst.push_back(i1);
                dst.push_back(i2);
            }
        } else {
            group_tris[0] = geom.indices;
        }

        const SurfaceMaterialParams surf_params =
            classify_surface_material(geom, lighting_.enable_ball_spotlight);

        for (size_t gid = 0; gid < group_tris.size(); ++gid) {
            const auto& tri_indices = group_tris[gid];
            if (tri_indices.empty()) {
                continue;
            }
            DrawBatch batch;
            batch.material = geom.material;
            batch.is_alpha_test = geom.flags.is_alpha_test;
            batch.is_reflective_glass = is_reflective_glass;
            batch.surface_params = surf_params;
            batch.bucket = bucket;
            batch.texture_id = tex_id;
            batch.visual_group_id = static_cast<uint8_t>(gid);

            gl_.GenBuffers(1, &batch.tri_ebo);
            gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, batch.tri_ebo);
            gl_.BufferData(GL_ELEMENT_ARRAY_BUFFER,
                           static_cast<GLsizeiptr>(tri_indices.size() * sizeof(uint32_t)),
                           tri_indices.data(),
                           GL_STATIC_DRAW);
            batch.tri_index_count = static_cast<GLsizei>(tri_indices.size());

            std::vector<uint32_t> line_indices;
            line_indices.reserve(tri_indices.size() * 2);
            for (size_t i = 0; i + 2 < tri_indices.size(); i += 3) {
                const uint32_t i0 = tri_indices[i];
                const uint32_t i1 = tri_indices[i + 1];
                const uint32_t i2 = tri_indices[i + 2];
                line_indices.push_back(i0);
                line_indices.push_back(i1);
                line_indices.push_back(i1);
                line_indices.push_back(i2);
                line_indices.push_back(i2);
                line_indices.push_back(i0);
            }
            gl_.GenBuffers(1, &batch.line_ebo);
            gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, batch.line_ebo);
            gl_.BufferData(GL_ELEMENT_ARRAY_BUFFER,
                           static_cast<GLsizeiptr>(line_indices.size() * sizeof(uint32_t)),
                           line_indices.data(),
                           GL_STATIC_DRAW);
            batch.line_index_count = static_cast<GLsizei>(line_indices.size());

            batches_.push_back(std::move(batch));
        }
    }

    gl_.BindVertexArray(0);
    gl_.BindBuffer(GL_ARRAY_BUFFER, 0);
    gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    if (skipped_dups > 0) {
        SDL_Log("[SceneRenderer] Skipped %llu duplicate coplanar static geom(s) (Z-fighting guard)",
                static_cast<unsigned long long>(skipped_dups));
    }
    return true;
}

bool SceneRenderer::upload_mesh_model(const hb::core::MeshModel& model,
                                      GpuMeshModel& out_gpu,
                                      std::string& error_out) {
    if (!initialized_) {
        error_out = "SceneRenderer not initialized";
        return false;
    }
    destroy_mesh_model(out_gpu);

    constexpr GLsizei stride = static_cast<GLsizei>(sizeof(hb::core::MeshVertex));
    for (const auto& obj : model.objects) {
        if (obj.vertices.empty() || obj.indices.empty()) {
            continue;
        }
        GpuMeshSubObject sub;
        sub.material = obj.material;
        if (obj.material.has_texture && !obj.material.texture_filename.empty()) {
            const TextureEntry tex_entry = textures_.get_entry(obj.material.texture_filename);
            sub.texture_id = tex_entry.id;
            sub.is_alpha_test = tex_entry.has_transparent_pixels;
        } else {
            sub.texture_id = textures_.white_texture();
            sub.is_alpha_test = false;
        }

        gl_.GenVertexArrays(1, &sub.vao);
        gl_.BindVertexArray(sub.vao);

        gl_.GenBuffers(1, &sub.vbo);
        gl_.BindBuffer(GL_ARRAY_BUFFER, sub.vbo);
        gl_.BufferData(GL_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(obj.vertices.size() * sizeof(hb::core::MeshVertex)),
                       obj.vertices.data(),
                       GL_STATIC_DRAW);

        gl_.GenBuffers(1, &sub.ebo);
        gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, sub.ebo);
        gl_.BufferData(GL_ELEMENT_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(obj.indices.size() * sizeof(uint32_t)),
                       obj.indices.data(),
                       GL_STATIC_DRAW);
        sub.index_count = static_cast<GLsizei>(obj.indices.size());

        gl_.EnableVertexAttribArray(0);
        gl_.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride,
                                reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, x)));
        gl_.EnableVertexAttribArray(1);
        gl_.VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                                reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, nx)));
        gl_.EnableVertexAttribArray(2);
        gl_.VertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride,
                                reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, u)));

        gl_.BindVertexArray(0);
        out_gpu.sub_objects.push_back(sub);
    }

    gl_.BindBuffer(GL_ARRAY_BUFFER, 0);
    gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    return !out_gpu.sub_objects.empty();
}

bool SceneRenderer::create_star_mesh_model(GpuMeshModel& out_gpu,
                                           std::string& error_out) {
    auto build_star_layer = [](const char* name,
                               float r_outer,
                               float r_inner,
                               float z_rim,
                               float z_front,
                               float z_back,
                               const hb::core::Material& mat) -> hb::core::MeshSubObject {
        hb::core::MeshSubObject obj;
        obj.name = name;
        obj.material = mat;
        constexpr int kPoints = 10;
        std::array<hb::math::Vec3, kPoints> ring{};
        for (int k = 0; k < kPoints; ++k) {
            const float angle = hb::math::kPi * 0.5f +
                                static_cast<float>(k) * (2.0f * hb::math::kPi / static_cast<float>(kPoints));
            const float r = (k % 2 == 0) ? r_outer : r_inner;
            ring[static_cast<size_t>(k)] = {std::cos(angle) * r, std::sin(angle) * r, z_rim};
        }
        const hb::math::Vec3 apex_front{0.0f, 0.0f, z_front};
        const hb::math::Vec3 apex_back{0.0f, 0.0f, z_back};

        auto push_tri = [&](const hb::math::Vec3& a,
                            const hb::math::Vec3& b,
                            const hb::math::Vec3& c) {
            const hb::math::Vec3 e1 = b - a;
            const hb::math::Vec3 e2 = c - a;
            const hb::math::Vec3 n = e1.cross(e2).normalized({0.0f, 0.0f, -1.0f});
            const uint32_t base = static_cast<uint32_t>(obj.vertices.size());
            const hb::math::Vec3 pts[3] = {a, b, c};
            for (const auto& p : pts) {
                hb::core::MeshVertex v{};
                v.x = p.x;
                v.y = p.y;
                v.z = p.z;
                v.nx = n.x;
                v.ny = n.y;
                v.nz = n.z;
                v.u = 0.5f;
                v.v = 0.5f;
                obj.vertices.push_back(v);
            }
            obj.indices.push_back(base);
            obj.indices.push_back(base + 1U);
            obj.indices.push_back(base + 2U);
            ++obj.triangle_count;
        };

        for (int k = 0; k < kPoints; ++k) {
            const auto& p0 = ring[static_cast<size_t>(k)];
            const auto& p1 = ring[static_cast<size_t>((k + 1) % kPoints)];
            // Front face (facing -Z in LH view space, CW winding from -Z):
            push_tri(apex_front, p0, p1);
            // Back face (facing +Z in LH view space, CW winding from +Z):
            push_tri(apex_back, p1, p0);
        }
        return obj;
    };

    hb::core::MeshModel star_model;

    hb::core::Material gold_mat{};
    gold_mat.has_texture = false;
    gold_mat.ambient = {0.95f, 0.80f, 0.10f, 1.0f};
    gold_mat.diffuse = {1.00f, 0.90f, 0.18f, 1.0f};
    gold_mat.specular = {1.00f, 0.98f, 0.75f, 1.0f};
    gold_mat.emissive = {1.00f, 0.85f, 0.12f, 1.0f};
    gold_mat.power = 32.0f;

    hb::core::Material rim_mat{};
    rim_mat.has_texture = false;
    rim_mat.ambient = {0.50f, 0.25f, 0.02f, 1.0f};
    rim_mat.diffuse = {0.62f, 0.34f, 0.03f, 1.0f};
    rim_mat.specular = {0.65f, 0.40f, 0.08f, 1.0f};
    rim_mat.emissive = {0.45f, 0.22f, 0.02f, 1.0f};
    rim_mat.power = 16.0f;

    star_model.objects.push_back(
        build_star_layer("StarGoldCore", 11.5f, 4.8f, 0.0f, -3.0f, 3.0f, gold_mat));
    star_model.objects.push_back(
        build_star_layer("StarAmberRim", 13.0f, 5.6f, 0.55f, -0.35f, 2.6f, rim_mat));
    return upload_mesh_model(star_model, out_gpu, error_out);
}

bool SceneRenderer::upload_meshworld_as_model(const hb::core::MeshWorld& world,
                                              GpuMeshModel& out_gpu,
                                              std::string& error_out) {
    if (!initialized_) {
        error_out = "SceneRenderer not initialized";
        return false;
    }
    destroy_mesh_model(out_gpu);

    constexpr GLsizei stride = static_cast<GLsizei>(sizeof(hb::core::MeshVertex));
    for (const auto& geom : world.geoms) {
        if (geom.flags.is_hidden() || geom.material.diffuse.a <= 0.01f || geom.indices.empty()) {
            continue;
        }

        std::vector<hb::core::MeshVertex> local_verts;
        std::vector<uint32_t> local_indices;
        local_indices.reserve(geom.indices.size());
        std::unordered_map<uint32_t, uint32_t> remap;
        remap.reserve(geom.indices.size());

        bool valid_geom = true;
        for (uint32_t src_idx : geom.indices) {
            if (src_idx >= world.vertices.size()) {
                valid_geom = false;
                break;
            }
            auto it = remap.find(src_idx);
            if (it == remap.end()) {
                const auto dst_idx = static_cast<uint32_t>(local_verts.size());
                local_verts.push_back(world.vertices[src_idx]);
                remap.emplace(src_idx, dst_idx);
                local_indices.push_back(dst_idx);
            } else {
                local_indices.push_back(it->second);
            }
        }
        if (!valid_geom || local_verts.empty() || local_indices.empty()) {
            continue;
        }

        GpuMeshSubObject sub;
        sub.material = geom.material;
        sub.is_decal = geom.flags.is_decal;
        if (geom.material.has_texture && !geom.material.texture_filename.empty()) {
            const TextureEntry tex_entry = textures_.get_entry(geom.material.texture_filename);
            sub.texture_id = tex_entry.id;
            sub.is_alpha_test = geom.flags.is_alpha_test || tex_entry.has_transparent_pixels;
        } else {
            sub.texture_id = textures_.white_texture();
            sub.is_alpha_test = geom.flags.is_alpha_test;
        }

        gl_.GenVertexArrays(1, &sub.vao);
        gl_.BindVertexArray(sub.vao);

        gl_.GenBuffers(1, &sub.vbo);
        gl_.BindBuffer(GL_ARRAY_BUFFER, sub.vbo);
        gl_.BufferData(GL_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(local_verts.size() * sizeof(hb::core::MeshVertex)),
                       local_verts.data(),
                       GL_STATIC_DRAW);

        gl_.GenBuffers(1, &sub.ebo);
        gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, sub.ebo);
        gl_.BufferData(GL_ELEMENT_ARRAY_BUFFER,
                       static_cast<GLsizeiptr>(local_indices.size() * sizeof(uint32_t)),
                       local_indices.data(),
                       GL_STATIC_DRAW);
        sub.index_count = static_cast<GLsizei>(local_indices.size());

        gl_.EnableVertexAttribArray(0);
        gl_.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride,
                                reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, x)));
        gl_.EnableVertexAttribArray(1);
        gl_.VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                                reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, nx)));
        gl_.EnableVertexAttribArray(2);
        gl_.VertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride,
                                reinterpret_cast<const void*>(offsetof(hb::core::MeshVertex, u)));

        gl_.BindVertexArray(0);
        out_gpu.sub_objects.push_back(sub);
    }

    gl_.BindBuffer(GL_ARRAY_BUFFER, 0);
    gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    if (out_gpu.sub_objects.empty()) {
        error_out = "Prefab MeshWorld had no renderable geometry";
        return false;
    }
    return true;
}

void SceneRenderer::destroy_mesh_model(GpuMeshModel& gpu) {
    if (!initialized_) {
        gpu.sub_objects.clear();
        return;
    }
    for (auto& sub : gpu.sub_objects) {
        if (sub.ebo != 0) {
            gl_.DeleteBuffers(1, &sub.ebo);
        }
        if (sub.vbo != 0) {
            gl_.DeleteBuffers(1, &sub.vbo);
        }
        if (sub.vao != 0) {
            gl_.DeleteVertexArrays(1, &sub.vao);
        }
    }
    gpu.sub_objects.clear();
}

void SceneRenderer::draw_world_batch(const DrawBatch& batch, int shader_mode) const {
    const auto& m = batch.material;
    gl_.Uniform4f(uniforms_.uMatAmbient, m.ambient.r, m.ambient.g, m.ambient.b, m.ambient.a);
    gl_.Uniform4f(uniforms_.uMatDiffuse, m.diffuse.r, m.diffuse.g, m.diffuse.b, m.diffuse.a);
    gl_.Uniform4f(uniforms_.uMatSpecular, m.specular.r, m.specular.g, m.specular.b, m.specular.a);
    gl_.Uniform4f(uniforms_.uMatEmissive, m.emissive.r, m.emissive.g, m.emissive.b, m.emissive.a);
    gl_.Uniform1f(uniforms_.uMatPower, m.power);
    gl_.Uniform1i(uniforms_.uHasTexture, m.has_texture ? 1 : 0);
    gl_.Uniform1i(uniforms_.uAlphaTest, batch.is_alpha_test ? 1 : 0);
    gl_.Uniform1f(uniforms_.uAlphaMult, 1.0f);
    gl_.Uniform4f(uniforms_.uSurfaceParams,
                  batch.surface_params.spec_intensity,
                  batch.surface_params.spec_power,
                  batch.surface_params.fresnel_strength,
                  batch.surface_params.emissive_boost);
    gl_.Uniform1f(uniforms_.uShadowSoftness, 0.0f);
    gl_.Uniform1i(uniforms_.uShaderMode, shader_mode);

    gl_.ActiveTexture(GL_TEXTURE0);
    gl_.BindTexture(GL_TEXTURE_2D, batch.texture_id);

    gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, batch.tri_ebo);
    gl_.DrawElements(GL_TRIANGLES, batch.tri_index_count, GL_UNSIGNED_INT, nullptr);
}

void SceneRenderer::draw_world_wireframe(const DrawBatch& batch,
                                         float r, float g, float b, float a) const {
    gl_.Uniform1i(uniforms_.uShaderMode, 3);
    gl_.Uniform4f(uniforms_.uWireColor, r, g, b, a);
    gl_.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, batch.line_ebo);
    gl_.DrawElements(GL_LINES, batch.line_index_count, GL_UNSIGNED_INT, nullptr);
}

GLuint SceneRenderer::get_or_load_texture(const std::string& filename) {
    if (!initialized_ || filename.empty()) {
        return 0;
    }
    return textures_.get_or_load(filename);
}

void SceneRenderer::draw_mesh_instance(const MeshInstance& inst, int shader_mode) const {
    if (inst.model == nullptr || !inst.model->valid()) {
        return;
    }

    gl_.UniformMatrix4fv(uniforms_.uModel, 1, GL_FALSE, inst.model_matrix.m.data());
    gl_.Uniform4f(uniforms_.uWaveParams,
                  inst.wave_params[0], inst.wave_params[1],
                  inst.wave_params[2], inst.wave_params[3]);
    gl_.Uniform1f(uniforms_.uAlphaMult, inst.alpha_multiplier);
    gl_.Uniform1f(uniforms_.uShadowSoftness, 0.0f);
    gl_.Uniform1i(uniforms_.uShaderMode, shader_mode);

    for (const auto& sub : inst.model->sub_objects) {
        const auto& m = sub.material;
        float dr = m.diffuse.r;
        float dg = m.diffuse.g;
        float db = m.diffuse.b;
        GLuint tex_id = sub.texture_id;
        if (inst.use_theme_recolor && !sub.is_decal) {
            if (m.has_texture && inst.override_texture_id != 0) {
                tex_id = inst.override_texture_id;
            } else if (!m.has_texture) {
                const float mx = std::max({dr, dg, db});
                const float mn = std::min({dr, dg, db});
                if (mx - mn > 0.08f) {
                    dr = std::clamp(inst.theme_color.x * mx, 0.0f, 1.0f);
                    dg = std::clamp(inst.theme_color.y * mx, 0.0f, 1.0f);
                    db = std::clamp(inst.theme_color.z * mx, 0.0f, 1.0f);
                }
            }
        }
        gl_.Uniform4f(uniforms_.uMatAmbient, m.ambient.r, m.ambient.g, m.ambient.b, m.ambient.a);
        gl_.Uniform4f(uniforms_.uMatDiffuse, dr, dg, db, m.diffuse.a);
        gl_.Uniform4f(uniforms_.uMatSpecular, m.specular.r, m.specular.g, m.specular.b, m.specular.a);
        gl_.Uniform4f(uniforms_.uMatEmissive, m.emissive.r, m.emissive.g, m.emissive.b, m.emissive.a);
        gl_.Uniform1f(uniforms_.uMatPower, m.power);
        if (inst.translucent_glass) {
            gl_.Uniform4f(uniforms_.uSurfaceParams, 0.65f, 48.0f, 1.0f, 1.0f);
        } else {
            const float max_emi = std::max({m.emissive.r, m.emissive.g, m.emissive.b});
            const float max_spec = std::max({m.specular.r, m.specular.g, m.specular.b});
            const float emi_boost = (lighting_.enable_ball_spotlight && max_emi > 0.05f)
                                        ? lighting_.neon_emissive_boost
                                        : 1.0f;
            if (inst.spec_intensity > 0.005f) {
                gl_.Uniform4f(uniforms_.uSurfaceParams, inst.spec_intensity, inst.spec_power, 0.0f, emi_boost);
            } else if (!m.has_texture && max_spec >= 0.75f && m.power >= 32.0f) {
                gl_.Uniform4f(uniforms_.uSurfaceParams, 0.55f, m.power, 0.0f, emi_boost);
            } else {
                gl_.Uniform4f(uniforms_.uSurfaceParams, 0.0f, 24.0f, 0.0f, emi_boost);
            }
        }
        gl_.Uniform1i(uniforms_.uHasTexture, m.has_texture ? 1 : 0);
        const bool opaque_pass = !inst.translucent_glass && inst.alpha_multiplier >= 0.99f && !sub.is_decal;
        const int alpha_test_mode = sub.is_alpha_test ? (opaque_pass ? 2 : 1) : 0;
        gl_.Uniform1i(uniforms_.uAlphaTest, alpha_test_mode);

        gl_.ActiveTexture(GL_TEXTURE0);
        gl_.BindTexture(GL_TEXTURE_2D, tex_id);

        gl_.BindVertexArray(sub.vao);
        if (sub.is_decal) {
            gl_.Enable(GL_BLEND);
            gl_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            gl_.DepthMask(GL_FALSE);
            gl_.Enable(GL_POLYGON_OFFSET_FILL);
            gl_.PolygonOffset(-2.0f, -2.0f);
            gl_.DrawElements(GL_TRIANGLES, sub.index_count, GL_UNSIGNED_INT, nullptr);
            gl_.Disable(GL_POLYGON_OFFSET_FILL);
            gl_.DepthMask(GL_TRUE);
            if (!inst.translucent_glass && inst.alpha_multiplier >= 0.99f) {
                gl_.Disable(GL_BLEND);
            }
        } else {
            gl_.DrawElements(GL_TRIANGLES, sub.index_count, GL_UNSIGNED_INT, nullptr);
        }
    }
}

void SceneRenderer::render(const CameraView& camera,
                           int viewport_w,
                           int viewport_h,
                           const std::vector<MeshInstance>& instances,
                           const RenderSettings& settings,
                           const BlobShadow* shadow,
                           std::span<const BlobShadow> extra_shadows) const {
    if (!initialized_ || viewport_w <= 0 || viewport_h <= 0) {
        return;
    }

    gl_.Viewport(0, 0, viewport_w, viewport_h);
    gl_.ClearColor(backdrop_.nadir_color.r, backdrop_.nadir_color.g, backdrop_.nadir_color.b, 1.0f);
    gl_.DepthMask(GL_TRUE);
    gl_.Clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Per-race backdrop / skybox (pure black void for Neon/Master, Clouds.png for Sky, crimson for Impossible).
    if (settings.mode != RenderMode::WireframeOnly) {
        draw_sky_gradient(viewport_w, viewport_h, camera.sky_yaw_rad);
    }

    gl_.Enable(GL_DEPTH_TEST);
    gl_.DepthFunc(GL_LEQUAL);

    const GLenum front_face = settings.mirror_mode ? GL_CCW : GL_CW;
    if (settings.backface_culling) {
        gl_.Enable(GL_CULL_FACE);
        gl_.FrontFace(front_face);
        gl_.CullFace(GL_BACK);
    } else {
        gl_.Disable(GL_CULL_FACE);
    }

    const hb::math::Mat4 identity = hb::math::Mat4::identity();
    gl_.UseProgram(program_);
    gl_.UniformMatrix4fv(uniforms_.uViewProj, 1, GL_FALSE, camera.view_proj.m.data());
    gl_.UniformMatrix4fv(uniforms_.uModel, 1, GL_FALSE, identity.m.data());
    gl_.Uniform4f(uniforms_.uWaveParams, 0.0f, 0.0f, 0.0f, 0.0f);
    gl_.Uniform3f(uniforms_.uCameraPos, camera.camera_pos.x, camera.camera_pos.y, camera.camera_pos.z);
    gl_.Uniform3f(uniforms_.uLightDir, light_dir_.x, light_dir_.y, light_dir_.z);
    gl_.Uniform3f(uniforms_.uLightColor, light_color_.r, light_color_.g, light_color_.b);
    gl_.Uniform3f(uniforms_.uSkyBounceColor,
                  lighting_.sky_bounce_color.r,
                  lighting_.sky_bounce_color.g,
                  lighting_.sky_bounce_color.b);
    gl_.Uniform3f(uniforms_.uGroundBounceColor,
                  lighting_.ground_bounce_color.r,
                  lighting_.ground_bounce_color.g,
                  lighting_.ground_bounce_color.b);
    gl_.Uniform4f(uniforms_.uLightProfile,
                  lighting_.profile.exposure,
                  lighting_.profile.key_intensity,
                  lighting_.profile.ambient_intensity,
                  lighting_.profile.contrast_bias);
    gl_.Uniform1f(uniforms_.uSpecScale, lighting_.profile.specular_scale);
    gl_.Uniform1i(uniforms_.uUseVertexAO, 0);
    if (lighting_.enable_ball_spotlight && lighting_.spotlight_radius > 1.0f) {
        const hb::math::Vec3 spot_pos = camera.focus_pos + camera.focus_up * 42.0f;
        gl_.Uniform4f(uniforms_.uPointLightPosRadius,
                      spot_pos.x, spot_pos.y, spot_pos.z, lighting_.spotlight_radius);
        gl_.Uniform4f(uniforms_.uPointLightColor,
                      lighting_.spotlight_color.r,
                      lighting_.spotlight_color.g,
                      lighting_.spotlight_color.b,
                      lighting_.spotlight_intensity);
    } else {
        gl_.Uniform4f(uniforms_.uPointLightPosRadius, 0.0f, 0.0f, 0.0f, 0.0f);
        gl_.Uniform4f(uniforms_.uPointLightColor, 0.0f, 0.0f, 0.0f, 0.0f);
    }
    gl_.Uniform3f(uniforms_.uFogColor,
                  backdrop_.fog_color.r, backdrop_.fog_color.g, backdrop_.fog_color.b);
    gl_.Uniform1f(uniforms_.uFogStrength, backdrop_.fog_strength);
    gl_.Uniform1i(uniforms_.uTex, 0);

    const bool draw_filled = (settings.mode != RenderMode::WireframeOnly);
    const int fill_shader_mode = (settings.mode == RenderMode::Normals) ? 1
                                 : (settings.mode == RenderMode::UVs)   ? 2
                                                                        : 0;
    const auto is_batch_hidden = [&](const DrawBatch& b) -> bool {
        return b.visual_group_id != 0 &&
               (settings.hidden_visual_group_mask & (1u << b.visual_group_id)) != 0u;
    };

    if (draw_filled && world_vao_ != 0) {
        gl_.BindVertexArray(world_vao_);
        gl_.Uniform1i(uniforms_.uUseVertexAO, 1);

        // Pass 1: Opaque .MESHWORLD geometry
        gl_.Disable(GL_BLEND);
        gl_.DepthMask(GL_TRUE);
        gl_.Disable(GL_POLYGON_OFFSET_FILL);
        for (const DrawBatch& b : batches_) {
            if (b.bucket == PassBucket::Opaque && !is_batch_hidden(b)) {
                draw_world_batch(b, fill_shader_mode);
            }
        }

        // Pass 2: Decals (T: prefix — depth bias prevents z-fighting on floor)
        gl_.Enable(GL_BLEND);
        gl_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gl_.DepthMask(GL_FALSE);
        gl_.Enable(GL_POLYGON_OFFSET_FILL);
        gl_.PolygonOffset(-2.0f, -2.0f);
        for (const DrawBatch& b : batches_) {
            if (b.bucket == PassBucket::Decal && !is_batch_hidden(b)) {
                draw_world_batch(b, fill_shader_mode);
            }
        }
        gl_.Disable(GL_POLYGON_OFFSET_FILL);
        gl_.DepthMask(GL_TRUE);
        gl_.Uniform1i(uniforms_.uUseVertexAO, 0);
    }

    // Pass 3a: Opaque dynamic world entities (platforms, bridges, gears, etc.)
    if (draw_filled) {
        gl_.Disable(GL_BLEND);
        gl_.DepthMask(GL_TRUE);
        if (settings.backface_culling) {
            gl_.Enable(GL_CULL_FACE);
            gl_.FrontFace(front_face);
            gl_.CullFace(GL_BACK);
        }
        for (const auto& inst : instances) {
            if (!inst.translucent_glass && inst.alpha_multiplier >= 0.99f && !inst.is_player_actor) {
                draw_mesh_instance(inst, fill_shader_mode);
            }
        }
    }

    // Pass 3.5: Soft raycasted blob shadow beneath the player ball & AI 8-balls (draws onto static & dynamic floors)
    if (draw_filled && settings.mode == RenderMode::TexturedLit) {
        if (shadow != nullptr && shadow->valid) {
            draw_blob_shadow(*shadow);
        }
        for (const auto& ex : extra_shadows) {
            if (ex.valid) {
                draw_blob_shadow(ex);
            }
        }
    }

    // Pass 3b: Opaque player actor meshes (e.g. Hamster-Waiting.MESH inside the ball)
    if (draw_filled) {
        gl_.Disable(GL_BLEND);
        gl_.DepthMask(GL_TRUE);
        if (settings.backface_culling) {
            gl_.Enable(GL_CULL_FACE);
            gl_.FrontFace(front_face);
            gl_.CullFace(GL_BACK);
        }
        for (const auto& inst : instances) {
            if (!inst.translucent_glass && inst.alpha_multiplier >= 0.99f && inst.is_player_actor) {
                draw_mesh_instance(inst, fill_shader_mode);
            }
        }
    }

    // Pass 4: Translucent .MESHWORLD geoms (O:, N:GLASS)
    if (draw_filled && world_vao_ != 0) {
        gl_.BindVertexArray(world_vao_);
        gl_.Uniform1i(uniforms_.uUseVertexAO, 1);
        gl_.UniformMatrix4fv(uniforms_.uModel, 1, GL_FALSE, identity.m.data());
        gl_.Uniform4f(uniforms_.uWaveParams, 0.0f, 0.0f, 0.0f, 0.0f);
        gl_.Enable(GL_BLEND);
        gl_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gl_.DepthMask(GL_FALSE);
        for (const DrawBatch& b : batches_) {
            if (b.bucket == PassBucket::Translucent && !is_batch_hidden(b)) {
                draw_world_batch(b, fill_shader_mode);
            }
        }
        gl_.Uniform1i(uniforms_.uUseVertexAO, 0);
    }

    // Pass 5: Translucent .MESH actors (Sphere.MESH glass shell — back faces then front faces)
    if (draw_filled) {
        gl_.Enable(GL_BLEND);
        gl_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gl_.DepthMask(GL_FALSE);
        for (const auto& inst : instances) {
            if (inst.translucent_glass || inst.alpha_multiplier < 0.99f) {
                if (settings.backface_culling && inst.translucent_glass) {
                    gl_.Enable(GL_CULL_FACE);
                    gl_.FrontFace(front_face);
                    gl_.CullFace(GL_FRONT);  // Inner back half of transparent sphere
                    draw_mesh_instance(inst, fill_shader_mode);
                    gl_.CullFace(GL_BACK);   // Outer front half of transparent sphere
                    draw_mesh_instance(inst, fill_shader_mode);
                } else {
                    if (settings.backface_culling) {
                        gl_.Enable(GL_CULL_FACE);
                        gl_.FrontFace(front_face);
                        gl_.CullFace(GL_BACK);
                    }
                    draw_mesh_instance(inst, fill_shader_mode);
                }
            }
        }
        gl_.DepthMask(GL_TRUE);
    }

    // Optional wireframe / trigger overlays
    if (world_vao_ != 0 &&
        (settings.mode == RenderMode::WireframeOnly ||
         settings.mode == RenderMode::TexturedWireframe ||
         settings.show_triggers)) {
        gl_.BindVertexArray(world_vao_);
        gl_.UniformMatrix4fv(uniforms_.uModel, 1, GL_FALSE, identity.m.data());
        gl_.Uniform4f(uniforms_.uWaveParams, 0.0f, 0.0f, 0.0f, 0.0f);
        gl_.Enable(GL_BLEND);
        gl_.BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gl_.LineWidth(1.0f);

        if (settings.mode == RenderMode::WireframeOnly ||
            settings.mode == RenderMode::TexturedWireframe) {
            gl_.DepthMask(settings.mode == RenderMode::WireframeOnly ? GL_TRUE : GL_FALSE);
            for (const DrawBatch& b : batches_) {
                if (is_batch_hidden(b)) {
                    continue;
                }
                if (b.bucket == PassBucket::Opaque) {
                    draw_world_wireframe(b, 0.08f, 0.12f, 0.16f, 0.75f);
                } else if (b.bucket == PassBucket::Decal) {
                    draw_world_wireframe(b, 1.00f, 0.85f, 0.10f, 0.85f);
                }
            }
        }

        if (settings.show_triggers) {
            gl_.Disable(GL_CULL_FACE);
            gl_.DepthMask(GL_FALSE);
            for (const DrawBatch& b : batches_) {
                if (b.bucket == PassBucket::Trigger) {
                    draw_world_wireframe(b, 1.0f, 0.25f, 0.10f, 0.75f);
                }
            }
        }
        gl_.DepthMask(GL_TRUE);
    }

    gl_.BindVertexArray(0);
    gl_.UseProgram(0);
}

bool SceneRenderer::save_framebuffer_bmp(int viewport_w,
                                         int viewport_h,
                                         const std::string& out_path,
                                         std::string& error_out) const {
    if (!initialized_ || viewport_w <= 0 || viewport_h <= 0) {
        error_out = "Invalid renderer state or viewport for screenshot";
        return false;
    }

    const size_t stride = static_cast<size_t>(viewport_w) * 4U;
    std::vector<uint8_t> raw(stride * static_cast<size_t>(viewport_h));
    gl_.PixelStorei(GL_PACK_ALIGNMENT, 1);
    gl_.ReadPixels(0, 0, viewport_w, viewport_h, GL_RGBA, GL_UNSIGNED_BYTE, raw.data());

    std::vector<uint8_t> flipped(raw.size());
    for (int y = 0; y < viewport_h; ++y) {
        const size_t src_row = static_cast<size_t>(viewport_h - 1 - y) * stride;
        const size_t dst_row = static_cast<size_t>(y) * stride;
        std::memcpy(flipped.data() + dst_row, raw.data() + src_row, stride);
    }

    SDL_Surface* surface = SDL_CreateSurfaceFrom(
        viewport_w, viewport_h, SDL_PIXELFORMAT_RGBA32,
        flipped.data(), static_cast<int>(stride));
    if (surface == nullptr) {
        error_out = std::string("SDL_CreateSurfaceFrom failed: ") + SDL_GetError();
        return false;
    }

    const bool saved = SDL_SaveBMP(surface, out_path.c_str());
    SDL_DestroySurface(surface);
    if (!saved) {
        error_out = std::string("SDL_SaveBMP failed: ") + SDL_GetError();
        return false;
    }
    return true;
}

bool SceneRenderer::save_framebuffer_png(int viewport_w,
                                         int viewport_h,
                                         const std::string& out_path,
                                         std::string& error_out) const {
#if defined(HAMSTERBALL_HAS_LIBPNG)
    if (!initialized_ || viewport_w <= 0 || viewport_h <= 0) {
        error_out = "Invalid renderer state or viewport for PNG export";
        return false;
    }

    const size_t stride = static_cast<size_t>(viewport_w) * 4U;
    std::vector<uint8_t> raw(stride * static_cast<size_t>(viewport_h));
    gl_.PixelStorei(GL_PACK_ALIGNMENT, 1);
    gl_.ReadPixels(0, 0, viewport_w, viewport_h, GL_RGBA, GL_UNSIGNED_BYTE, raw.data());

    FILE* fp = std::fopen(out_path.c_str(), "wb");
    if (fp == nullptr) {
        error_out = "Failed to open output PNG: " + out_path;
        return false;
    }

    png_structp png = png_create_write_struct(PNG_LIBPNG_VER_STRING, nullptr, nullptr, nullptr);
    if (png == nullptr) {
        std::fclose(fp);
        error_out = "png_create_write_struct failed";
        return false;
    }
    png_infop info = png_create_info_struct(png);
    if (info == nullptr) {
        png_destroy_write_struct(&png, nullptr);
        std::fclose(fp);
        error_out = "png_create_info_struct failed";
        return false;
    }
    if (setjmp(png_jmpbuf(png))) {
        png_destroy_write_struct(&png, &info);
        std::fclose(fp);
        error_out = "libpng write error";
        return false;
    }

    png_init_io(png, fp);
    png_set_IHDR(png, info,
                 static_cast<png_uint_32>(viewport_w),
                 static_cast<png_uint_32>(viewport_h),
                 8, PNG_COLOR_TYPE_RGBA, PNG_INTERLACE_NONE,
                 PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
    png_write_info(png, info);

    std::vector<png_bytep> rows(static_cast<size_t>(viewport_h));
    for (int y = 0; y < viewport_h; ++y) {
        rows[static_cast<size_t>(y)] =
            raw.data() + static_cast<size_t>(viewport_h - 1 - y) * stride;
    }
    png_write_image(png, rows.data());
    png_write_end(png, nullptr);
    png_destroy_write_struct(&png, &info);
    std::fclose(fp);
    return true;
#else
    return save_framebuffer_bmp(viewport_w, viewport_h, out_path, error_out);
#endif
}

}  // namespace hb::render
