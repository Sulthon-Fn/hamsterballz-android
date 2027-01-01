#pragma once

#include "core/MeshLoader.hpp"
#include "core/MeshWorldLoader.hpp"
#include "math/MathTypes.hpp"
#include "render/GlApi.hpp"
#include "render/TextureCache.hpp"
#include "render/VisualProfile.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace hb::render {

enum class RenderMode : uint8_t {
    TexturedLit = 0,
    TexturedWireframe = 1,
    WireframeOnly = 2,
    Normals = 3,
    UVs = 4,
};

struct RenderSettings {
    RenderMode mode = RenderMode::TexturedLit;
    bool backface_culling = true;
    bool show_triggers = false;
    bool mirror_mode = false;
    /** Bitmask of visual-only vanishing floor group IDs (bit = 1 << group_id) currently hidden. */
    uint32_t hidden_visual_group_mask = 0;
};

struct CameraView {
    hb::math::Mat4 view_proj = hb::math::Mat4::identity();
    hb::math::Vec3 camera_pos{0.0f, 0.0f, 0.0f};
    float sky_yaw_rad = 0.0f;
    hb::math::Vec3 focus_pos{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 focus_up{0.0f, 1.0f, 0.0f};
};

struct GpuMeshSubObject {
    GLuint vao = 0;
    GLuint vbo = 0;
    GLuint ebo = 0;
    GLsizei index_count = 0;
    GLuint texture_id = 0;
    hb::core::Material material{};
    bool is_decal = false;
    bool is_alpha_test = false;
};

/** GPU-uploaded dynamic .MESH asset (Sphere.MESH, Hamster-Waiting.MESH, Hamster-Trot1..3, etc.). */
struct GpuMeshModel {
    std::vector<GpuMeshSubObject> sub_objects;
    [[nodiscard]] bool valid() const { return !sub_objects.empty(); }
};

/** Dynamic .MESH draw instance queued for the current frame. */
struct MeshInstance {
    const GpuMeshModel* model = nullptr;
    hb::math::Mat4 model_matrix = hb::math::Mat4::identity();
    /** Multiplies material/texture alpha (e.g. 0.45 for translucent Sphere.MESH, or ball.alpha fade-in). */
    float alpha_multiplier = 1.0f;
    /** Enables translucent glass pass (depth write OFF, back-then-front faces, subtle Fresnel rim). */
    bool translucent_glass = false;
    /** Marks opaque player actor (e.g. hamster) so blob shadow draws on dynamic platforms beneath it. */
    bool is_player_actor = false;
    /** Optional per-race theme recoloring (e.g., hinged '!' bridges matching active race palette). */
    hb::math::Vec3 theme_color{1.0f, 1.0f, 1.0f};
    bool use_theme_recolor = false;
    GLuint override_texture_id = 0;
    std::array<float, 4> wave_params{0.0f, 0.0f, 0.0f, 0.0f};
    float spec_intensity = 0.0f;
    float spec_power = 24.0f;
};

/** Soft contact blob shadow projected onto the surface beneath the player ball. */
struct BlobShadow {
    bool valid = false;
    hb::math::Vec3 position{0.0f, 0.0f, 0.0f};
    hb::math::Vec3 normal{0.0f, 1.0f, 0.0f};
    float radius = 26.0f;
    float opacity = 0.55f;
    float softness = 0.0f;
};

/**
 * OpenGL ES 3.0 renderer for .MESHWORLD levels and dynamic .MESH models
 * (Sphere.MESH translucent shell + Hamster-Waiting/Trot.MESH inside).
 */
class SceneRenderer {
public:
    bool init(const std::string& textures_dir,
              std::string& error_out,
              const std::string& textures_hd_dir = "");
    void shutdown();

    bool upload_world(const hb::core::MeshWorld& world,
                      std::string& error_out,
                      std::string_view level_stem = "");
    void clear_world();

    [[nodiscard]] bool upload_mesh_model(const hb::core::MeshModel& model,
                                         GpuMeshModel& out_gpu,
                                         std::string& error_out);
    [[nodiscard]] bool upload_meshworld_as_model(const hb::core::MeshWorld& world,
                                                 GpuMeshModel& out_gpu,
                                                 std::string& error_out);
    /** Creates a beveled 3D 5-pointed emissive golden star mesh for respawn/dizzy orbiting FX. */
    [[nodiscard]] bool create_star_mesh_model(GpuMeshModel& out_gpu,
                                              std::string& error_out);
    void destroy_mesh_model(GpuMeshModel& gpu);

    void render(const CameraView& camera,
                int viewport_w,
                int viewport_h,
                const std::vector<MeshInstance>& instances,
                const RenderSettings& settings = {},
                const BlobShadow* shadow = nullptr,
                std::span<const BlobShadow> extra_shadows = {}) const;

    /** Saves current GL framebuffer (vertically flipped) to PNG (via libpng) or BMP. */
    [[nodiscard]] bool save_framebuffer_png(int viewport_w,
                                            int viewport_h,
                                            const std::string& out_path,
                                            std::string& error_out) const;

    [[nodiscard]] bool save_framebuffer_bmp(int viewport_w,
                                            int viewport_h,
                                            const std::string& out_path,
                                            std::string& error_out) const;

    [[nodiscard]] GLuint get_or_load_texture(const std::string& filename);
    [[nodiscard]] const GlApi& gl_api() const { return gl_; }
    [[nodiscard]] const TextureCache& textures() const { return textures_; }
    [[nodiscard]] TextureCache& textures_mut() { return textures_; }
    [[nodiscard]] size_t world_batch_count() const { return batches_.size(); }

private:
    enum class PassBucket : uint8_t {
        Opaque,
        Translucent,
        Decal,
        Trigger,
    };

    struct DrawBatch {
        GLuint tri_ebo = 0;
        GLuint line_ebo = 0;
        GLsizei tri_index_count = 0;
        GLsizei line_index_count = 0;
        GLuint texture_id = 0;
        hb::core::Material material{};
        PassBucket bucket = PassBucket::Opaque;
        bool is_alpha_test = false;
        bool is_reflective_glass = false;
        SurfaceMaterialParams surface_params{};
        uint8_t visual_group_id = 0;
    };

    struct UniformLocations {
        GLint uViewProj = -1;
        GLint uModel = -1;
        GLint uCameraPos = -1;
        GLint uLightDir = -1;
        GLint uLightColor = -1;
        GLint uSkyBounceColor = -1;
        GLint uGroundBounceColor = -1;
        GLint uLightProfile = -1;
        GLint uSpecScale = -1;
        GLint uUseVertexAO = -1;
        GLint uMatAmbient = -1;
        GLint uMatDiffuse = -1;
        GLint uMatSpecular = -1;
        GLint uMatEmissive = -1;
        GLint uMatPower = -1;
        GLint uSurfaceParams = -1;
        GLint uPointLightPosRadius = -1;
        GLint uPointLightColor = -1;
        GLint uHasTexture = -1;
        GLint uAlphaTest = -1;
        GLint uAlphaMult = -1;
        GLint uShadowSoftness = -1;
        GLint uShaderMode = -1;
        GLint uWireColor = -1;
        GLint uFogColor = -1;
        GLint uFogStrength = -1;
        GLint uWaveParams = -1;
        GLint uTex = -1;
    };

    bool compile_program(std::string& error_out);
    bool compile_sky_program(std::string& error_out);
    bool init_shadow_quad();
    void draw_sky_gradient(int viewport_w, int viewport_h, float sky_yaw_rad) const;
    void draw_blob_shadow(const BlobShadow& shadow) const;
    void draw_world_batch(const DrawBatch& batch, int shader_mode) const;
    void draw_world_wireframe(const DrawBatch& batch, float r, float g, float b, float a) const;
    void draw_mesh_instance(const MeshInstance& inst, int shader_mode) const;

    GlApi gl_{};
    TextureCache textures_{};
    GLuint program_ = 0;
    UniformLocations uniforms_{};

    GLuint sky_program_ = 0;
    GLuint sky_vao_ = 0;
    GLint sky_u_zenith_ = -1;
    GLint sky_u_horizon_ = -1;
    GLint sky_u_nadir_ = -1;
    GLint sky_u_has_tex_ = -1;
    GLint sky_u_cloud_opacity_ = -1;
    GLint sky_u_params_ = -1;
    GLint sky_u_tex_ = -1;
    GLuint sky_texture_id_ = 0;
    RaceBackdropConfig backdrop_{};
    RaceLightingConfig lighting_{};

    GLuint shadow_vao_ = 0;
    GLuint shadow_vbo_ = 0;
    GLuint shadow_ebo_ = 0;

    GLuint world_vao_ = 0;
    GLuint world_vbo_ = 0;
    GLuint world_ao_vbo_ = 0;
    std::vector<DrawBatch> batches_;

    hb::core::ColorRGB background_color_{0.53f, 0.72f, 0.94f};
    hb::core::ColorRGB ambient_color_{0.45f, 0.45f, 0.45f};
    hb::math::Vec3 light_dir_{0.45f, 0.78f, -0.43f};
    hb::core::ColorRGB light_color_{1.0f, 1.0f, 1.0f};
    bool initialized_ = false;
};

}  // namespace hb::render
