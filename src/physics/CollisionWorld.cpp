#include "physics/CollisionWorld.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace hb::physics {

namespace {

std::string to_upper_trimmed(const std::string& raw) {
    size_t start = 0;
    while (start < raw.size() && std::isspace(static_cast<unsigned char>(raw[start])) != 0) {
        ++start;
    }
    size_t end = raw.size();
    while (end > start && std::isspace(static_cast<unsigned char>(raw[end - 1])) != 0) {
        --end;
    }
    std::string out;
    out.reserve(end - start);
    for (size_t i = start; i < end; ++i) {
        out.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(raw[i]))));
    }
    return out;
}

bool starts_with(const std::string& s, const char* prefix) {
    const size_t n = std::char_traits<char>::length(prefix);
    return s.size() >= n && s.compare(0, n, prefix) == 0;
}

std::optional<std::string> extract_xml_tag(const std::string& upper_text, const char* tag) {
    const std::string open = std::string("<") + tag + ">";
    const std::string close = std::string("</") + tag + ">";
    const size_t p0 = upper_text.find(open);
    if (p0 == std::string::npos) {
        return std::nullopt;
    }
    const size_t v0 = p0 + open.size();
    const size_t p1 = upper_text.find(close, v0);
    if (p1 == std::string::npos) {
        return std::nullopt;
    }
    return upper_text.substr(v0, p1 - v0);
}

/** Closest point on triangle ABC to query point P (Christer Ericson, Real-Time Collision Detection). */
hb::math::Vec3 closest_point_on_triangle(const hb::math::Vec3& p,
                                         const hb::math::Vec3& a,
                                         const hb::math::Vec3& b,
                                         const hb::math::Vec3& c) {
    const hb::math::Vec3 ab = b - a;
    const hb::math::Vec3 ac = c - a;
    const hb::math::Vec3 ap = p - a;

    const float d1 = ab.dot(ap);
    const float d2 = ac.dot(ap);
    if (d1 <= 0.0f && d2 <= 0.0f) {
        return a;
    }

    const hb::math::Vec3 bp = p - b;
    const float d3 = ab.dot(bp);
    const float d4 = ac.dot(bp);
    if (d3 >= 0.0f && d4 <= d3) {
        return b;
    }

    const float vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float v = d1 / (d1 - d3);
        return a + ab * v;
    }

    const hb::math::Vec3 cp = p - c;
    const float d5 = ab.dot(cp);
    const float d6 = ac.dot(cp);
    if (d6 >= 0.0f && d5 <= d6) {
        return c;
    }

    const float vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float w = d2 / (d2 - d6);
        return a + ac * w;
    }

    const float va = d3 * d6 - d5 * d4;
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }

    const float denom = 1.0f / (va + vb + vc);
    const float v = vb * denom;
    const float w = vc * denom;
    return a + ab * v + ac * w;
}

bool point_in_triangle(const hb::math::Vec3& p,
                       const hb::math::Vec3& a,
                       const hb::math::Vec3& b,
                       const hb::math::Vec3& c) {
    const hb::math::Vec3 v0 = c - a;
    const hb::math::Vec3 v1 = b - a;
    const hb::math::Vec3 v2 = p - a;

    const float dot00 = v0.dot(v0);
    const float dot01 = v0.dot(v1);
    const float dot02 = v0.dot(v2);
    const float dot11 = v1.dot(v1);
    const float dot12 = v1.dot(v2);

    const float denom = dot00 * dot11 - dot01 * dot01;
    if (std::abs(denom) <= 1e-10f) {
        return false;
    }
    const float inv = 1.0f / denom;
    const float u = (dot11 * dot02 - dot01 * dot12) * inv;
    const float v = (dot00 * dot12 - dot01 * dot02) * inv;
    constexpr float kEps = -1e-4f;
    return (u >= kEps) && (v >= kEps) && (u + v <= 1.0f - kEps);
}

/** Smallest positive root in [0, max_t] of a*t^2 + b*t + c = 0. */
bool lowest_quadratic_root(float a, float b, float c, float max_t, float& out_t) {
    if (a <= 1e-10f) {
        return false;
    }
    const float disc = b * b - 4.0f * a * c;
    if (disc < 0.0f) {
        return false;
    }
    const float sqrt_d = std::sqrt(disc);
    const float inv_2a = 0.5f / a;
    float r1 = (-b - sqrt_d) * inv_2a;
    float r2 = (-b + sqrt_d) * inv_2a;
    if (r1 > r2) {
        std::swap(r1, r2);
    }
    if (r1 >= 0.0f && r1 <= max_t) {
        out_t = r1;
        return true;
    }
    if (r2 >= 0.0f && r2 <= max_t) {
        out_t = r2;
        return true;
    }
    return false;
}

bool ray_intersects_aabb(const hb::math::Vec3& origin,
                         const hb::math::Vec3& inv_dir,
                         const hb::math::AABB& box,
                         float max_dist) {
    float tmin = 0.0f;
    float tmax = max_dist;

    const float tx1 = (box.min.x - origin.x) * inv_dir.x;
    const float tx2 = (box.max.x - origin.x) * inv_dir.x;
    tmin = std::max(tmin, std::min(tx1, tx2));
    tmax = std::min(tmax, std::max(tx1, tx2));

    const float ty1 = (box.min.y - origin.y) * inv_dir.y;
    const float ty2 = (box.max.y - origin.y) * inv_dir.y;
    tmin = std::max(tmin, std::min(ty1, ty2));
    tmax = std::min(tmax, std::max(ty1, ty2));

    const float tz1 = (box.min.z - origin.z) * inv_dir.z;
    const float tz2 = (box.max.z - origin.z) * inv_dir.z;
    tmin = std::max(tmin, std::min(tz1, tz2));
    tmax = std::min(tmax, std::max(tz1, tz2));

    return tmax >= tmin && tmax >= 0.0f;
}

/** Double-sided Möller–Trumbore ray-triangle intersection. */
bool ray_intersects_triangle(const hb::math::Vec3& origin,
                             const hb::math::Vec3& dir,
                             const CollisionTriangle& tri,
                             float max_dist,
                             float& out_t) {
    const hb::math::Vec3 e1 = tri.v1 - tri.v0;
    const hb::math::Vec3 e2 = tri.v2 - tri.v0;
    const hb::math::Vec3 h = dir.cross(e2);
    const float a = e1.dot(h);
    if (std::abs(a) <= 1e-8f) {
        return false;
    }
    const float f = 1.0f / a;
    const hb::math::Vec3 s = origin - tri.v0;
    const float u = f * s.dot(h);
    if (u < -1e-5f || u > 1.0f + 1e-5f) {
        return false;
    }
    const hb::math::Vec3 q = s.cross(e1);
    const float v = f * dir.dot(q);
    if (v < -1e-5f || u + v > 1.0f + 1e-5f) {
        return false;
    }
    const float t = f * e2.dot(q);
    if (t >= 0.0f && t <= max_dist) {
        out_t = t;
        return true;
    }
    return false;
}

/**
 * Swept unit-sphere vs triangle test (SpatialTree_TestFace 0x00463E20 semantics).
 * All coordinates are already normalized by 1/radius so the sphere has radius 1.0.
 * Defaults to double-sided collision (no backface culling) so single-sided structural
 * walls remain solid from both sides; triangles marked single_sided (walls directly
 * behind a PopOut pipe portal) keep front-face-only culling to allow clean pipe exit.
 */
void test_swept_unit_sphere_triangle(const hb::math::Vec3& p0,
                                     const hb::math::Vec3& vel,
                                     const CollisionTriangle& tri,
                                     uint32_t tri_idx,
                                     float radius,
                                     SweepHit& best) {
    const float inv_r = 1.0f / radius;
    const hb::math::Vec3 a = tri.v0 * inv_r;
    const hb::math::Vec3 b = tri.v1 * inv_r;
    const hb::math::Vec3 c = tri.v2 * inv_r;
    hb::math::Vec3 plane_n = tri.normal;

    float signed_dist = (p0 - a).dot(plane_n);
    if (tri.single_sided) {
        // Single-sided backface cull: ignore pipe-exit portal walls behind the sphere or moving away from front face.
        if (plane_n.dot(vel) > 1e-6f || signed_dist < -0.15f) {
            return;
        }
    } else {
        // Double-sided: orient plane normal toward sphere center (or opposing vel if coplanar).
        if (signed_dist < -1e-6f ||
            (std::abs(signed_dist) <= 1e-6f && plane_n.dot(vel) > 0.0f)) {
            signed_dist = -signed_dist;
            plane_n = -plane_n;
        }
    }
    const float n_dot_v = plane_n.dot(vel);

    // 1. Check initial overlap at t = 0 using exact closest point on triangle.
    const hb::math::Vec3 cp0 = closest_point_on_triangle(p0, a, b, c);
    const hb::math::Vec3 diff0 = p0 - cp0;
    const float dist0_sq = diff0.length_sq();
    if (dist0_sq < 1.0f - 1e-5f) {
        const float dist0 = std::sqrt(dist0_sq);
        const hb::math::Vec3 n_eff = (dist0 > 1e-5f) ? (diff0 * (1.0f / dist0)) : plane_n;
        if (tri.single_sided && n_eff.dot(plane_n) < 0.0f) {
            return;  // Overlapping from backside of single-sided pipe-exit wall
        }
        const float pen = (1.0f - dist0) * radius;
        // Resolve deeper penetration first when multiple faces overlap at t = 0.
        if (!best.hit || best.toi > 0.0f || pen > best.penetration) {
            best.hit = true;
            best.toi = 0.0f;
            best.normal = n_eff;
            best.contact_point = cp0 * radius;
            best.penetration = pen;
            best.triangle_index = tri_idx;
            best.geom_index = tri.geom_index;
            best.trigger = tri.trigger;
            best.param_time = tri.param_time;
            best.param_vec = tri.param_vec;
            best.is_curved_adhesion = tri.is_curved_adhesion;
        }
        return;
    }

    const float vel_len_sq = vel.length_sq();
    if (vel_len_sq <= 1e-12f) {
        return;
    }

    // 2. Plane sweep using oriented plane_n.
    // Velocity gate: if sphere is outside plane (> 1) and moving away/parallel, cannot hit.
    if (signed_dist > 1.0f && n_dot_v >= -1e-7f) {
        return;
    }

    float t0 = 0.0f;
    float t1 = 1.0f;
    bool embedded_in_plane = false;

    if (std::abs(n_dot_v) <= 1e-7f) {
        if (signed_dist > 1.0f) {
            return;
        }
        embedded_in_plane = true;
    } else {
        t0 = (1.0f - signed_dist) / n_dot_v;
        t1 = (-1.0f - signed_dist) / n_dot_v;
        if (t0 > t1) {
            std::swap(t0, t1);
        }
        if (t0 > best.toi || t1 < 0.0f) {
            return;
        }
        t0 = std::clamp(t0, 0.0f, 1.0f);
        t1 = std::clamp(t1, 0.0f, 1.0f);
    }

    bool found = false;
    float best_t = best.toi;
    hb::math::Vec3 hit_pt_norm{};
    hb::math::Vec3 hit_normal = plane_n;

    // 3. Interior face hit.
    if (!embedded_in_plane && n_dot_v < -1e-7f && signed_dist >= 1.0f - 1e-4f && t0 < best_t) {
        const hb::math::Vec3 plane_hit = (p0 - plane_n) + vel * t0;
        if (point_in_triangle(plane_hit, a, b, c)) {
            found = true;
            best_t = t0;
            hit_pt_norm = plane_hit;
            hit_normal = plane_n;
        }
    }

    // 4. Swept sphere vs 3 vertices (if not already hit inside interior at smaller t).
    if (!found) {
        const hb::math::Vec3 verts[3] = {a, b, c};
        for (int i = 0; i < 3; ++i) {
            const hb::math::Vec3 base_to_v = p0 - verts[i];
            const float qa = vel_len_sq;
            const float qb = 2.0f * vel.dot(base_to_v);
            const float qc = base_to_v.length_sq() - 1.0f;
            float root = 0.0f;
            if (lowest_quadratic_root(qa, qb, qc, best_t, root)) {
                const hb::math::Vec3 center_at_t = p0 + vel * root;
                const hb::math::Vec3 n = (center_at_t - verts[i]).normalized(plane_n);
                if (vel.dot(n) <= 0.0f && (!tri.single_sided || n.dot(plane_n) >= -0.25f)) {
                    found = true;
                    best_t = root;
                    hit_pt_norm = verts[i];
                    hit_normal = n;
                }
            }
        }

        // 5. Swept sphere vs 3 edges.
        const hb::math::Vec3 edge_start[3] = {a, b, c};
        const hb::math::Vec3 edge_end[3] = {b, c, a};
        for (int i = 0; i < 3; ++i) {
            const hb::math::Vec3 edge = edge_end[i] - edge_start[i];
            const hb::math::Vec3 base_to_v = edge_start[i] - p0;
            const float edge_len_sq = edge.length_sq();
            if (edge_len_sq <= 1e-10f) {
                continue;
            }
            const float edge_dot_v = edge.dot(vel);
            const float edge_dot_b = edge.dot(base_to_v);

            const float qa = edge_len_sq * (-vel_len_sq) + edge_dot_v * edge_dot_v;
            const float qb = edge_len_sq * (2.0f * vel.dot(base_to_v)) - 2.0f * edge_dot_v * edge_dot_b;
            const float qc = edge_len_sq * (1.0f - base_to_v.length_sq()) + edge_dot_b * edge_dot_b;

            float root = 0.0f;
            // Flip signs so leading coefficient is positive (-qa >= 0).
            if (lowest_quadratic_root(-qa, -qb, -qc, best_t, root)) {
                const float f = (edge_dot_v * root - edge_dot_b) / edge_len_sq;
                if (f >= 0.0f && f <= 1.0f) {
                    const hb::math::Vec3 pt = edge_start[i] + edge * f;
                    const hb::math::Vec3 center_at_t = p0 + vel * root;
                    const hb::math::Vec3 n = (center_at_t - pt).normalized(plane_n);
                    if (vel.dot(n) <= 0.0f && (!tri.single_sided || n.dot(plane_n) >= -0.25f)) {
                        found = true;
                        best_t = root;
                        hit_pt_norm = pt;
                        hit_normal = n;
                    }
                }
            }
        }
    }

    if (found && (!best.hit || best_t < best.toi)) {
        best.hit = true;
        best.toi = best_t;
        best.normal = hit_normal;
        best.contact_point = hit_pt_norm * radius;
        best.penetration = 0.0f;
        best.triangle_index = tri_idx;
        best.geom_index = tri.geom_index;
        best.trigger = tri.trigger;
        best.param_time = tri.param_time;
        best.param_vec = tri.param_vec;
        best.is_curved_adhesion = tri.is_curved_adhesion;
    }
}

}  // namespace

TriggerKind CollisionWorld::classify_trigger_name(const std::string& name,
                                                  int32_t* out_time,
                                                  hb::math::Vec3* out_vec,
                                                  std::string* out_tag,
                                                  int32_t* out_score,
                                                  bool* out_once) {
    if (out_time != nullptr) {
        *out_time = 0;
    }
    if (out_vec != nullptr) {
        *out_vec = {};
    }
    if (out_tag != nullptr) {
        out_tag->clear();
    }
    if (out_score != nullptr) {
        *out_score = 0;
    }
    if (out_once != nullptr) {
        *out_once = false;
    }

    const std::string upper = to_upper_trimmed(name);
    if (upper.size() < 2 || upper[1] != ':') {
        return TriggerKind::None;
    }

    const std::string suffix = upper.substr(2);
    // DispatchCollisionEvents (0x40C5D0 L228-260) matches DROPIN/PIPEBONK/POPOUT after skipping 2-char prefix (E: or N:).
    if (starts_with(upper, "N:") || starts_with(upper, "E:")) {
        if (starts_with(suffix, "DROPIN")) {
            return TriggerKind::DropIn;
        }
        if (starts_with(suffix, "POPOUT") || starts_with(suffix, "VACPOPOUT")) {
            return TriggerKind::PopOut;
        }
        if (starts_with(suffix, "PIPEBONK")) {
            return TriggerKind::PipeBonk;
        }
    }

    if (starts_with(upper, "N:")) {
        if (starts_with(upper, "N:GOAL")) {
            return TriggerKind::Goal;
        }
        if (starts_with(upper, "N:WATER")) {
            return TriggerKind::Water;
        }
        if (starts_with(upper, "N:TARPIT")) {
            return TriggerKind::Tarpit;
        }
        if (starts_with(upper, "N:NOCONTROL")) {
            return TriggerKind::NoControl;
        }
        if (starts_with(upper, "N:BUMPER")) {
            return TriggerKind::Bumper;
        }
        if (starts_with(upper, "N:ICE") || starts_with(upper, "N:GLASS")) {
            return TriggerKind::Ice;
        }
        if (starts_with(upper, "N:JUMPFIRST")) {
            return TriggerKind::JumpFirst;
        }
        if (starts_with(upper, "N:JUMPSECOND")) {
            return TriggerKind::JumpSecond;
        }
        return TriggerKind::None;
    }

    if (starts_with(upper, "E:")) {
        if (starts_with(upper, "E:NODIZZY")) {
            if (out_time != nullptr) {
                if (const auto val = extract_xml_tag(upper, "TIME")) {
                    *out_time = static_cast<int32_t>(std::atoi(val->c_str()));
                }
            }
            return TriggerKind::NoDizzy;
        }
        if (starts_with(upper, "E:LIMIT")) {
            if (out_time != nullptr) {
                if (starts_with(upper, "E:LIMITX")) {
                    *out_time = 1;  // TiltedX
                } else if (starts_with(upper, "E:LIMITZ")) {
                    *out_time = 2;  // PlaneZ
                } else if (starts_with(upper, "E:LIMITPIPE")) {
                    *out_time = -1;  // Odd Race pipe-only limit (active when shrunk)
                } else {
                    *out_time = 0;  // StandardY
                }
            }
            return TriggerKind::Limit;
        }
        if (starts_with(upper, "E:GRAVITY")) {
            if (out_time != nullptr) {
                *out_time = 0;
                if (const auto type = extract_xml_tag(upper, "TYPE")) {
                    if (*type == "X") {
                        *out_time = 1;
                    } else if (*type == "Z") {
                        *out_time = 2;
                    }
                }
            }
            return TriggerKind::Gravity;
        }
        if (starts_with(upper, "E:HELPINERTIA")) {
            return TriggerKind::HelpInertia;
        }
        if (starts_with(upper, "E:UNHELPINERTIA")) {
            return TriggerKind::UnhelpInertia;
        }
        if (starts_with(upper, "E:PIPERANDOM")) {
            return TriggerKind::PipeRandom;
        }
        if (starts_with(upper, "E:LAUNCH")) {
            return TriggerKind::Launch;
        }
        if (starts_with(upper, "E:ZOOP")) {
            return TriggerKind::Zoop;
        }
        if (starts_with(upper, "E:LIGHTSOFF")) {
            return TriggerKind::LightsOff;
        }
        if (starts_with(upper, "E:LIGHTSON")) {
            return TriggerKind::LightsOn;
        }
        if (starts_with(upper, "E:CALLHAMMER")) {
            return TriggerKind::CallHammer;
        }
        if (starts_with(upper, "E:HAMMERCHASE")) {
            return TriggerKind::HammerChase;
        }
        if (starts_with(upper, "E:ACTIVATESAW1")) {
            return TriggerKind::ActivateSaw1;
        }
        if (starts_with(upper, "E:ACTIVATESAW2")) {
            return TriggerKind::ActivateSaw2;
        }
        if (starts_with(upper, "E:ALERTSAW1")) {
            return TriggerKind::AlertSaw1;
        }
        if (starts_with(upper, "E:ALERTSAW2")) {
            return TriggerKind::AlertSaw2;
        }
        if (starts_with(upper, "E:TRAPPOP")) {
            return TriggerKind::TrapPop;
        }
        if (starts_with(upper, "E:BRANCH")) {
            if (out_tag != nullptr) {
                const size_t paren = upper.find('(');
                if (paren != std::string::npos) {
                    const size_t close = upper.find(')', paren + 1);
                    if (close != std::string::npos && close > paren + 1) {
                        *out_tag = upper.substr(paren, close - paren + 1);
                    }
                }
            }
            return TriggerKind::Branch;
        }
        if (starts_with(upper, "E:JUMP")) {
            return TriggerKind::Jump;
        }
        if (starts_with(upper, "E:DROPIN")) {
            return TriggerKind::DropIn;
        }
        if (starts_with(upper, "E:POPOUT")) {
            return TriggerKind::PopOut;
        }
        if (starts_with(upper, "E:PIPEBONK")) {
            return TriggerKind::PipeBonk;
        }
        if (starts_with(upper, "E:SHRINK")) {
            return TriggerKind::Shrink;
        }
        if (starts_with(upper, "E:GROWSOUND")) {
            return TriggerKind::None;
        }
        if (starts_with(upper, "E:GROW")) {
            return TriggerKind::Grow;
        }
        if (starts_with(upper, "E:SWALLOW")) {
            return TriggerKind::Swallow;
        }
        if (starts_with(upper, "E:TRAJECTORY")) {
            if (out_vec != nullptr) {
                if (const auto vx = extract_xml_tag(upper, "X")) {
                    out_vec->x = std::strtof(vx->c_str(), nullptr);
                }
                if (const auto vy = extract_xml_tag(upper, "Y")) {
                    out_vec->y = std::strtof(vy->c_str(), nullptr);
                }
                if (const auto vz = extract_xml_tag(upper, "Z")) {
                    out_vec->z = std::strtof(vz->c_str(), nullptr);
                }
            }
            return TriggerKind::Trajectory;
        }
        if (starts_with(upper, "E:BREAK")) {
            return TriggerKind::Break;
        }
        if (starts_with(upper, "E:SAFESWITCH")) {
            if (out_tag != nullptr) {
                const size_t paren = upper.find('(');
                if (paren != std::string::npos && paren + 1 < upper.size()) {
                    // Ball_FindClosestRespawnPoint compares first 2 chars "(X" case-insensitively.
                    *out_tag = upper.substr(paren, 2);
                }
            }
            return TriggerKind::SafeSwitch;
        }
        if (starts_with(upper, "E:ACTION")) {
            if (out_score != nullptr) {
                if (const auto s = extract_xml_tag(upper, "SCORE")) {
                    *out_score = static_cast<int32_t>(std::atoi(s->c_str()));
                }
            }
            if (out_once != nullptr) {
                if (const auto o = extract_xml_tag(upper, "ONCE")) {
                    *out_once = (*o == "TRUE" || *o == "1");
                }
            }
            return TriggerKind::Action;
        }
        return TriggerKind::GenericEvent;
    }

    return TriggerKind::None;
}

void CollisionWorld::clear() {
    solid_triangles_.clear();
    trigger_triangles_.clear();
    nodes_.clear();
    geom_names_.clear();
    start_points_.clear();
    start_decal_positions_.clear();
    safespots_.clear();
    named_ref_points_.clear();
    world_bounds_ = {};
    min_valid_floor_y_ = 0.0f;
    dead_border_y_ = -1e6f;
    bounding_radius_ = 0.0f;
    visited_stamp_.clear();
    current_stamp_ = 0;
}

void CollisionWorld::build_from_meshworld(const hb::core::MeshWorld& world, bool single_sided_all) {
    clear();

    geom_names_.reserve(world.geoms.size());
    for (const auto& g : world.geoms) {
        geom_names_.push_back(g.name);
    }

    // Collect START*, SAFESPOT*/SAFEPOS*/SAFE SPOT/PSAFESPOT, and all named ref_points.
    for (const auto& rp : world.ref_points) {
        const std::string upper = to_upper_trimmed(rp.name);
        const hb::math::Vec3 pos(rp.position);
        named_ref_points_.push_back({upper, pos});
        if (starts_with(upper, "START")) {
            start_points_.push_back({upper, pos});
        } else if (starts_with(upper, "SAFESPOT") || starts_with(upper, "SAFEPOS") ||
                   starts_with(upper, "SAFE SPOT") || starts_with(upper, "PSAFESPOT")) {
            safespots_.push_back({upper, pos});
        }
    }

    // Extract collision and trigger triangles from all geoms.
    for (uint32_t gi = 0; gi < world.geoms.size(); ++gi) {
        const auto& geom = world.geoms[gi];
        // Record green start-pad decal centers (Decal-Start.png) so find_spawn_position can
        // catch displaced START1-1 markers (e.g. Level1.MESHWORLD Warm-Up Race).
        if (!geom.indices.empty() &&
            to_upper_trimmed(geom.material.texture_filename).find("DECAL-START") != std::string::npos) {
            hb::math::Vec3 mn{1e9f, 1e9f, 1e9f};
            hb::math::Vec3 mx{-1e9f, -1e9f, -1e9f};
            bool any_valid = false;
            for (uint32_t idx : geom.indices) {
                if (idx >= world.vertices.size()) {
                    continue;
                }
                const auto& v = world.vertices[idx];
                mn.x = std::min(mn.x, v.x);
                mn.y = std::min(mn.y, v.y);
                mn.z = std::min(mn.z, v.z);
                mx.x = std::max(mx.x, v.x);
                mx.y = std::max(mx.y, v.y);
                mx.z = std::max(mx.z, v.z);
                any_valid = true;
            }
            if (any_valid) {
                start_decal_positions_.push_back((mn + mx) * 0.5f);
            }
        }
        // Exclude NOCOLLIDE and visual T: decals (e.g. T:TUBETOP* sealing spiral tube entrances).
        if ((geom.flags.no_collide || geom.flags.is_decal) && !geom.flags.no_render) {
            continue;
        }

        int32_t param_time = 0;
        hb::math::Vec3 param_vec{};
        std::string param_tag;
        int32_t param_score = 0;
        bool param_once = false;
        const TriggerKind trig = classify_trigger_name(
            geom.name, &param_time, &param_vec, &param_tag, &param_score, &param_once);
        const bool is_trigger_only = geom.flags.no_render;  // E: prefix

        const size_t tri_count = geom.indices.size() / 3;
        for (size_t t = 0; t < tri_count; ++t) {
            const uint32_t i0 = geom.indices[t * 3 + 0];
            const uint32_t i1 = geom.indices[t * 3 + 1];
            const uint32_t i2 = geom.indices[t * 3 + 2];
            if (i0 >= world.vertices.size() || i1 >= world.vertices.size() ||
                i2 >= world.vertices.size()) {
                continue;
            }

            const auto& mv0 = world.vertices[i0];
            const auto& mv1 = world.vertices[i1];
            const auto& mv2 = world.vertices[i2];
            const hb::math::Vec3 v0{mv0.x, mv0.y, mv0.z};
            const hb::math::Vec3 v1{mv1.x, mv1.y, mv1.z};
            const hb::math::Vec3 v2{mv2.x, mv2.y, mv2.z};

            const hb::math::Vec3 cross_n = (v1 - v0).cross(v2 - v0);
            const float area2 = cross_n.length();
            if (area2 <= 1e-6f) {
                continue;  // Degenerate triangle
            }

            CollisionTriangle tri;
            tri.v0 = v0;
            tri.v1 = v1;
            tri.v2 = v2;
            tri.normal = cross_n * (1.0f / area2);
            tri.bounds = hb::math::AABB::from_triangle(v0, v1, v2);
            tri.geom_index = gi;
            tri.trigger = trig;
            tri.is_trigger_only = is_trigger_only;
            tri.param_time = param_time;
            tri.param_vec = param_vec;
            tri.param_tag = param_tag;
            tri.param_score = param_score;
            tri.param_once = param_once;

            if (is_trigger_only) {
                trigger_triangles_.push_back(tri);
            } else {
                solid_triangles_.push_back(tri);
                if (trig != TriggerKind::None) {
                    // N: interactive geometry is both solid and queryable as a trigger surface.
                    trigger_triangles_.push_back(tri);
                }
            }
        }
    }

    // Race 9 (Level6) orange pipe: place Grow triggers strictly OUTSIDE both exit mouths
    // (derived from E:SAFESWITCH(B) / E:SAFESWITCH(C) pushed outward away from PIPERANDOM1 / PIPERANDOM2)
    // so the ball stays shrunk throughout the pipe and only regrows after exiting.
    const auto pr1 = find_ref_point("PIPERANDOM1");
    const auto pr2 = find_ref_point("PIPERANDOM2");
    if (pr1.has_value() && pr2.has_value()) {
        const auto grow_exit_geom_idx = static_cast<uint32_t>(geom_names_.size());
        geom_names_.push_back("E:GROW(PIPE_EXIT)");
        std::vector<CollisionTriangle> grow_exits;
        for (const auto& tri : trigger_triangles_) {
            if (tri.trigger != TriggerKind::SafeSwitch) {
                continue;
            }
            const hb::math::Vec3* src_rp = nullptr;
            if (tri.param_tag == "(B") {
                src_rp = &(*pr1);
            } else if (tri.param_tag == "(C") {
                src_rp = &(*pr2);
            }
            if (src_rp == nullptr) {
                continue;
            }
            const hb::math::Vec3 centroid = (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
            const hb::math::Vec3 out_xz{centroid.x - src_rp->x, 0.0f, centroid.z - src_rp->z};
            const float out_len = out_xz.length();
            if (out_len < 1e-4f) {
                continue;
            }
            const hb::math::Vec3 shift = out_xz * (28.0f / out_len);
            CollisionTriangle gtri = tri;
            gtri.v0 += shift;
            gtri.v1 += shift;
            gtri.v2 += shift;
            gtri.bounds = hb::math::AABB::from_triangle(gtri.v0, gtri.v1, gtri.v2);
            gtri.geom_index = grow_exit_geom_idx;
            gtri.trigger = TriggerKind::Grow;
            gtri.param_tag.clear();
            grow_exits.push_back(std::move(gtri));
        }
        for (auto& gtri : grow_exits) {
            trigger_triangles_.push_back(std::move(gtri));
        }
    }

    classify_single_sided_triangles(single_sided_all);
    classify_curved_adhesion_triangles();
    rebuild_octree();

    // Filter out SAFESPOTs inside an active E:HAMMERCHASE / HAMMERAREA strike zone (e.g. Race 8 CP (B))
    // whenever the same zone filter has at least one safe outside spot, and gently nudge safe tunnel-mouth
    // spots off slight downhill lips onto flat floor so an idle respawn never drifts into the hammer zone.
    const auto ha1 = find_ref_point("HAMMERAREA1");
    const auto ha2 = find_ref_point("HAMMERAREA2");
    const auto ha3 = find_ref_point("HAMMERAREA3");
    const auto ha4 = find_ref_point("HAMMERAREA4");
    bool has_hammer_chase = false;
    for (const auto& tri : trigger_triangles_) {
        if (tri.trigger == TriggerKind::HammerChase) {
            has_hammer_chase = true;
            break;
        }
    }
    if (ha1.has_value() && ha2.has_value() && ha3.has_value() && ha4.has_value() && has_hammer_chase) {
        const hb::math::Vec3 u_vec{ha2->x - ha1->x, 0.0f, ha2->z - ha1->z};
        const hb::math::Vec3 v_vec{ha3->x - ha1->x, 0.0f, ha3->z - ha1->z};
        const float u_len = std::max(1.0f, u_vec.length());
        const float v_len = std::max(1.0f, v_vec.length());
        const hb::math::Vec3 u_hat = u_vec * (1.0f / u_len);
        const hb::math::Vec3 v_hat = v_vec * (1.0f / v_len);

        auto is_in_hammer_zone = [&](const hb::math::Vec3& pos) -> bool {
            const auto ovs = query_triggers(pos + hb::math::Vec3{0.0f, 26.5f, 0.0f}, 26.0f);
            for (const auto& ov : ovs) {
                if (ov.kind == TriggerKind::HammerChase) {
                    return true;
                }
            }
            const hb::math::Vec3 rel{pos.x - ha1->x, 0.0f, pos.z - ha1->z};
            const float bu = rel.dot(u_hat);
            const float bv = rel.dot(v_hat);
            return (bu >= -40.0f && bu <= u_len + 40.0f &&
                    bv >= -95.0f && bv <= v_len + 40.0f &&
                    std::abs(pos.y - ha1->y) <= 25.0f);
        };

        auto safespot_filter_key = [](const std::string& name) -> std::string {
            const size_t paren = name.find('(');
            if (paren == std::string::npos || paren + 1 >= name.size()) {
                return "";
            }
            return name.substr(paren, 2);
        };

        std::vector<std::string> keys_with_safe_spot;
        for (const auto& sp : safespots_) {
            if (!is_in_hammer_zone(sp.position)) {
                const std::string key = safespot_filter_key(sp.name);
                if (std::find(keys_with_safe_spot.begin(), keys_with_safe_spot.end(), key) ==
                    keys_with_safe_spot.end()) {
                    keys_with_safe_spot.push_back(key);
                }
            }
        }

        std::vector<Safespot> filtered_safespots;
        filtered_safespots.reserve(safespots_.size());
        for (auto sp : safespots_) {
            const std::string key = safespot_filter_key(sp.name);
            const bool has_safe_alt =
                std::find(keys_with_safe_spot.begin(), keys_with_safe_spot.end(), key) !=
                keys_with_safe_spot.end();
            if (is_in_hammer_zone(sp.position) && has_safe_alt) {
                continue;
            }
            const hb::math::Vec3 rel{sp.position.x - ha1->x, 0.0f, sp.position.z - ha1->z};
            const float bu = rel.dot(u_hat);
            const float bv = rel.dot(v_hat);
            if (std::abs(sp.position.y - ha1->y) <= 120.0f &&
                bu >= -60.0f && bu <= u_len + 60.0f &&
                bv >= -350.0f && bv < -95.0f) {
                const auto hit = raycast(sp.position + hb::math::Vec3{0.0f, 30.0f, 0.0f},
                                         {0.0f, -1.0f, 0.0f}, 100.0f, false);
                if (hit.has_value() && std::hypot(hit->normal.x, hit->normal.z) > 0.005f) {
                    const hb::math::Vec3 uphill_raw{-hit->normal.x, 0.0f, -hit->normal.z};
                    const float uphill_len = uphill_raw.length();
                    if (uphill_len > 1e-5f) {
                        const hb::math::Vec3 uphill = uphill_raw * (1.0f / uphill_len);
                        for (float dist = 10.0f; dist <= 60.0f; dist += 10.0f) {
                            const hb::math::Vec3 cand = sp.position + uphill * dist;
                            const auto cand_hit =
                                raycast(cand + hb::math::Vec3{0.0f, 30.0f, 0.0f},
                                        {0.0f, -1.0f, 0.0f}, 100.0f, false);
                            if (cand_hit.has_value() &&
                                std::hypot(cand_hit->normal.x, cand_hit->normal.z) <= 0.005f &&
                                std::abs(cand_hit->point.y - sp.position.y) <= 3.0f &&
                                !is_in_hammer_zone(cand_hit->point)) {
                                hb::math::Vec3 chosen{cand.x, cand_hit->point.y, cand.z};
                                if (dist + 10.0f <= 60.0f) {
                                    const hb::math::Vec3 extra = sp.position + uphill * (dist + 10.0f);
                                    const auto extra_hit =
                                        raycast(extra + hb::math::Vec3{0.0f, 30.0f, 0.0f},
                                                {0.0f, -1.0f, 0.0f}, 100.0f, false);
                                    if (extra_hit.has_value() &&
                                        std::hypot(extra_hit->normal.x, extra_hit->normal.z) <= 0.005f &&
                                        std::abs(extra_hit->point.y - sp.position.y) <= 3.0f &&
                                        !is_in_hammer_zone(extra_hit->point)) {
                                        chosen = {extra.x, extra_hit->point.y, extra.z};
                                    }
                                }
                                sp.position = chosen;
                                break;
                            }
                        }
                    }
                }
            }
            filtered_safespots.push_back(std::move(sp));
        }
        safespots_ = std::move(filtered_safespots);
    }

    // Gently nudge standard-gravity SAFESPOTs sitting directly on cliff lips near BadBalls inward
    // so respawning beside an 8-ball never drops players straight off the edge.
    std::vector<hb::math::Vec3> badball_homes;
    for (const auto& rp : world.ref_points) {
        if (starts_with(to_upper_trimmed(rp.name), "BADBALL")) {
            badball_homes.push_back({rp.position.x, rp.position.y, rp.position.z});
        }
    }
    if (!badball_homes.empty()) {
        constexpr float kProbeDirs[8][2] = {
            {1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f},
            {0.70710678f, 0.70710678f}, {-0.70710678f, 0.70710678f},
            {0.70710678f, -0.70710678f}, {-0.70710678f, -0.70710678f},
        };
        for (auto& sp : safespots_) {
            if (sp.name.find("[X]") != std::string::npos ||
                sp.name.find("[Z]") != std::string::npos) {
                continue;
            }
            bool near_badball = false;
            for (const auto& bh : badball_homes) {
                const float d_xz = std::hypot(sp.position.x - bh.x, sp.position.z - bh.z);
                if (d_xz <= 360.0f && std::abs(sp.position.y - bh.y) < 140.0f) {
                    near_badball = true;
                    break;
                }
            }
            if (!near_badball) {
                continue;
            }
            const auto floor_hit = raycast(
                sp.position + hb::math::Vec3{0.0f, 30.0f, 0.0f},
                {0.0f, -1.0f, 0.0f}, 90.0f, false);
            if (!floor_hit.has_value() || floor_hit->normal.y <= 0.90f) {
                continue;
            }
            const float floor_y = floor_hit->point.y;
            hb::math::Vec3 out_void_vec{0.0f, 0.0f, 0.0f};
            for (const auto& d : kProbeDirs) {
                const hb::math::Vec3 probe{
                    sp.position.x + d[0] * 38.0f,
                    floor_y + 35.0f,
                    sp.position.z + d[1] * 38.0f,
                };
                const auto ph = raycast(probe, {0.0f, -1.0f, 0.0f}, 70.0f, false);
                if (!ph.has_value() || ph->point.y < floor_y - 20.0f) {
                    out_void_vec.x += d[0];
                    out_void_vec.z += d[1];
                }
            }
            if (out_void_vec.length_sq() <= 1e-4f) {
                continue;
            }
            const hb::math::Vec3 in_dir = hb::math::Vec3{-out_void_vec.x, 0.0f, -out_void_vec.z}.normalized();
            const hb::math::Vec3 cand{
                sp.position.x + in_dir.x * 28.0f,
                floor_y,
                sp.position.z + in_dir.z * 28.0f,
            };
            const auto cand_hit = raycast(
                cand + hb::math::Vec3{0.0f, 35.0f, 0.0f},
                {0.0f, -1.0f, 0.0f}, 70.0f, false);
            const auto deep_hit = raycast(
                hb::math::Vec3{cand.x + in_dir.x * 22.0f, floor_y + 35.0f, cand.z + in_dir.z * 22.0f},
                {0.0f, -1.0f, 0.0f}, 70.0f, false);
            if (!cand_hit.has_value() || cand_hit->normal.y <= 0.90f ||
                std::abs(cand_hit->point.y - floor_y) >= 4.0f ||
                !deep_hit.has_value() || deep_hit->normal.y <= 0.90f ||
                std::abs(deep_hit->point.y - floor_y) >= 4.0f) {
                continue;
            }
            const auto wall_sh = sweep_sphere(
                {sp.position.x, floor_y + 27.0f, sp.position.z},
                in_dir * 28.0f, 25.5f);
            if (wall_sh.hit && wall_sh.normal.y <= 0.65f) {
                continue;
            }
            bool safe_from_badballs = true;
            for (const auto& bh : badball_homes) {
                if (std::hypot(cand.x - bh.x, cand.z - bh.z) < 85.0f) {
                    safe_from_badballs = false;
                    break;
                }
            }
            if (safe_from_badballs) {
                sp.position = {cand.x, cand_hit->point.y, cand.z};
            }
        }
    }

    // Compute reliable lower dead border from SAFESPOTs & N:GOAL (not just static world_bounds_.min.y),
    // and push bottom-tier E:LIMIT planes safely below the lowest valid track deck (fixes Race 11 OUT!).
    bool has_ref_floor = false;
    float min_ref_y = std::numeric_limits<float>::max();
    for (const auto& sp : safespots_) {
        has_ref_floor = true;
        min_ref_y = std::min(min_ref_y, sp.position.y);
    }
    for (const auto& tri : trigger_triangles_) {
        if (tri.trigger == TriggerKind::Goal) {
            has_ref_floor = true;
            min_ref_y = std::min(min_ref_y, tri.bounds.min.y);
        }
    }

    if (has_ref_floor) {
        min_valid_floor_y_ = min_ref_y;
        dead_border_y_ = std::min(world_bounds_.min.y, min_valid_floor_y_) - 450.0f;
        const float target_bottom_limit_y = min_valid_floor_y_ - 450.0f;
        for (auto& tri : trigger_triangles_) {
            if (tri.trigger == TriggerKind::Limit && tri.param_time == 0 &&
                tri.bounds.min.y <= min_valid_floor_y_ + 220.0f &&
                tri.bounds.max.y > target_bottom_limit_y) {
                const float delta_y = target_bottom_limit_y - tri.bounds.max.y;
                tri.v0.y += delta_y;
                tri.v1.y += delta_y;
                tri.v2.y += delta_y;
                tri.bounds = hb::math::AABB::from_triangle(tri.v0, tri.v1, tri.v2);
            }
        }
    } else {
        min_valid_floor_y_ = world_bounds_.min.y;
        dead_border_y_ = world_bounds_.min.y - 450.0f;
    }
}

void CollisionWorld::build_from_triangles(std::vector<CollisionTriangle> triangles,
                                          std::vector<Safespot> safespots,
                                          std::vector<std::string> geom_names,
                                          bool single_sided_all) {
    clear();
    safespots_ = std::move(safespots);
    geom_names_ = std::move(geom_names);
    for (auto& sp : safespots_) {
        sp.name = to_upper_trimmed(sp.name);
    }
    for (auto& tri : triangles) {
        const hb::math::Vec3 cross_n = (tri.v1 - tri.v0).cross(tri.v2 - tri.v0);
        const float area2 = cross_n.length();
        if (area2 <= 1e-6f) {
            continue;
        }
        tri.normal = cross_n * (1.0f / area2);
        tri.bounds = hb::math::AABB::from_triangle(tri.v0, tri.v1, tri.v2);
        if (tri.geom_index < geom_names_.size()) {
            int32_t pt = 0;
            hb::math::Vec3 pv{};
            std::string ptag;
            int32_t pscore = 0;
            bool ponce = false;
            const TriggerKind parsed = classify_trigger_name(
                geom_names_[tri.geom_index], &pt, &pv, &ptag, &pscore, &ponce);
            if (tri.trigger == TriggerKind::None) {
                tri.trigger = parsed;
            }
            if (tri.param_time == 0 && pt != 0) {
                tri.param_time = pt;
            }
            if (tri.param_vec.length_sq() <= 1e-8f) {
                tri.param_vec = pv;
            }
            if (tri.param_tag.empty()) {
                tri.param_tag = std::move(ptag);
            }
            if (tri.param_score == 0) {
                tri.param_score = pscore;
            }
            if (!tri.param_once) {
                tri.param_once = ponce;
            }
        }
        if (tri.is_trigger_only) {
            trigger_triangles_.push_back(tri);
        } else {
            solid_triangles_.push_back(tri);
            if (tri.trigger != TriggerKind::None) {
                trigger_triangles_.push_back(tri);
            }
        }
    }
    // Race 9 (Level6) orange pipe: place Grow triggers strictly OUTSIDE both exit mouths
    // (derived from E:SAFESWITCH(B) / E:SAFESWITCH(C) pushed outward away from PIPERANDOM1 / PIPERANDOM2)
    // so the ball stays shrunk throughout the pipe and only regrows after exiting.
    const auto pr1 = find_ref_point("PIPERANDOM1");
    const auto pr2 = find_ref_point("PIPERANDOM2");
    if (pr1.has_value() && pr2.has_value()) {
        const auto grow_exit_geom_idx = static_cast<uint32_t>(geom_names_.size());
        geom_names_.push_back("E:GROW(PIPE_EXIT)");
        std::vector<CollisionTriangle> grow_exits;
        for (const auto& tri : trigger_triangles_) {
            if (tri.trigger != TriggerKind::SafeSwitch) {
                continue;
            }
            const hb::math::Vec3* src_rp = nullptr;
            if (tri.param_tag == "(B") {
                src_rp = &(*pr1);
            } else if (tri.param_tag == "(C") {
                src_rp = &(*pr2);
            }
            if (src_rp == nullptr) {
                continue;
            }
            const hb::math::Vec3 centroid = (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
            const hb::math::Vec3 out_xz{centroid.x - src_rp->x, 0.0f, centroid.z - src_rp->z};
            const float out_len = out_xz.length();
            if (out_len < 1e-4f) {
                continue;
            }
            const hb::math::Vec3 shift = out_xz * (28.0f / out_len);
            CollisionTriangle gtri = tri;
            gtri.v0 += shift;
            gtri.v1 += shift;
            gtri.v2 += shift;
            gtri.bounds = hb::math::AABB::from_triangle(gtri.v0, gtri.v1, gtri.v2);
            gtri.geom_index = grow_exit_geom_idx;
            gtri.trigger = TriggerKind::Grow;
            gtri.param_tag.clear();
            grow_exits.push_back(std::move(gtri));
        }
        for (auto& gtri : grow_exits) {
            trigger_triangles_.push_back(std::move(gtri));
        }
    }

    classify_single_sided_triangles(single_sided_all);
    classify_curved_adhesion_triangles();
    rebuild_octree();
    min_valid_floor_y_ = world_bounds_.min.y;
    dead_border_y_ = world_bounds_.min.y - 450.0f;
}

void CollisionWorld::classify_single_sided_triangles(bool single_sided_all) {
    if (single_sided_all) {
        for (auto& tri : solid_triangles_) {
            tri.single_sided = true;
        }
        return;
    }

    for (auto& tri : solid_triangles_) {
        const bool is_pipe_trigger =
            (tri.trigger == TriggerKind::DropIn ||
             tri.trigger == TriggerKind::PopOut ||
             tri.trigger == TriggerKind::PipeBonk);
        const bool is_vertical_wall = std::abs(tri.normal.y) < 0.5f;
        const bool is_named_wall =
            (tri.geom_index < geom_names_.size()) &&
            (to_upper_trimmed(geom_names_[tri.geom_index]).find("WALL") != std::string::npos);
        tri.single_sided = is_pipe_trigger || (!is_vertical_wall && !is_named_wall);
    }

    struct PopOutAccum {
        uint32_t geom_index = 0;
        hb::math::Vec3 sum{0.0f, 0.0f, 0.0f};
        size_t count = 0;
    };
    std::vector<PopOutAccum> accums;
    for (const auto& tri : trigger_triangles_) {
        if (tri.trigger != TriggerKind::PopOut) {
            continue;
        }
        const hb::math::Vec3 centroid = (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
        auto it = std::find_if(accums.begin(), accums.end(),
                               [&](const PopOutAccum& a) { return a.geom_index == tri.geom_index; });
        if (it == accums.end()) {
            accums.push_back(PopOutAccum{tri.geom_index, centroid, 1U});
        } else {
            it->sum += centroid;
            ++it->count;
        }
    }
    if (accums.empty()) {
        return;
    }

    std::vector<hb::math::Vec3> popout_centers;
    popout_centers.reserve(accums.size());
    for (const auto& a : accums) {
        popout_centers.push_back(a.sum * (1.0f / static_cast<float>(a.count)));
    }

    constexpr float kMaxPortalDist = 150.0f;
    constexpr float kPortalRadiusSq = 30.0f * 30.0f;
    for (auto& tri : solid_triangles_) {
        if (tri.single_sided) {
            continue;
        }
        for (const hb::math::Vec3& pop_center : popout_centers) {
            const float sd = (pop_center - tri.v0).dot(tri.normal);
            if (sd > 1.0f && sd < kMaxPortalDist) {
                const hb::math::Vec3 proj = pop_center - tri.normal * sd;
                const hb::math::Vec3 cp = closest_point_on_triangle(proj, tri.v0, tri.v1, tri.v2);
                if ((cp - proj).length_sq() <= kPortalRadiusSq) {
                    tri.single_sided = true;
                    break;
                }
            }
        }
    }
}

void CollisionWorld::classify_curved_adhesion_triangles() {
    bool has_hi = false;
    bool has_un = false;
    hb::math::AABB hi_box{};
    hb::math::AABB un_box{};

    for (const auto& tri : trigger_triangles_) {
        if (tri.trigger == TriggerKind::HelpInertia) {
            if (!has_hi) {
                hi_box = tri.bounds;
                has_hi = true;
            } else {
                hi_box.min = hb::math::Vec3::min(hi_box.min, tri.bounds.min);
                hi_box.max = hb::math::Vec3::max(hi_box.max, tri.bounds.max);
            }
        } else if (tri.trigger == TriggerKind::UnhelpInertia) {
            if (!has_un) {
                un_box = tri.bounds;
                has_un = true;
            } else {
                un_box.min = hb::math::Vec3::min(un_box.min, tri.bounds.min);
                un_box.max = hb::math::Vec3::max(un_box.max, tri.bounds.max);
            }
        }
    }

    if (!has_hi || !has_un || (hi_box.center() - un_box.center()).length() < 180.0f) {
        return;
    }

    const hb::math::AABB zone{
        hb::math::Vec3::min(hi_box.min, un_box.min) - hb::math::Vec3{120.0f, 60.0f, 120.0f},
        hb::math::Vec3::max(hi_box.max, un_box.max) + hb::math::Vec3{120.0f, 60.0f, 120.0f},
    };

    auto is_wall_geom = [&](uint32_t geom_index) {
        if (geom_index >= geom_names_.size()) {
            return false;
        }
        const std::string& gn = geom_names_[geom_index];
        return gn.size() >= 2 && (gn[0] == 'S' || gn[0] == 's') && gn[1] == ':';
    };

    size_t steep_count = 0;
    for (const auto& tri : solid_triangles_) {
        if (is_wall_geom(tri.geom_index)) {
            continue;
        }
        const hb::math::Vec3 centroid = (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
        if (!zone.contains_point(centroid)) {
            continue;
        }
        if (tri.normal.y >= 0.18f && tri.normal.y <= 0.96f) {
            ++steep_count;
        }
    }

    if (steep_count < 12) {
        return;
    }

    for (auto& tri : solid_triangles_) {
        if (is_wall_geom(tri.geom_index)) {
            continue;
        }
        const hb::math::Vec3 centroid = (tri.v0 + tri.v1 + tri.v2) * (1.0f / 3.0f);
        if (zone.contains_point(centroid) && tri.normal.y >= 0.18f) {
            tri.is_curved_adhesion = true;
        }
    }
}

void CollisionWorld::rebuild_octree() {
    nodes_.clear();
    visited_stamp_.assign(solid_triangles_.size(), 0);
    current_stamp_ = 0;

    if (solid_triangles_.empty()) {
        world_bounds_ = {};
        bounding_radius_ = 0.0f;
        return;
    }

    world_bounds_ = solid_triangles_.front().bounds;
    std::vector<uint32_t> all_indices;
    all_indices.reserve(solid_triangles_.size());
    for (uint32_t i = 0; i < solid_triangles_.size(); ++i) {
        world_bounds_.min = hb::math::Vec3::min(world_bounds_.min, solid_triangles_[i].bounds.min);
        world_bounds_.max = hb::math::Vec3::max(world_bounds_.max, solid_triangles_[i].bounds.max);
        all_indices.push_back(i);
    }

    const float max_x = std::max(std::abs(world_bounds_.min.x), std::abs(world_bounds_.max.x));
    const float max_y = std::max(std::abs(world_bounds_.min.y), std::abs(world_bounds_.max.y));
    const float max_z = std::max(std::abs(world_bounds_.min.z), std::abs(world_bounds_.max.z));
    bounding_radius_ = std::sqrt(max_x * max_x + max_y * max_y + max_z * max_z);

    // Slight padding so boundary triangles sit comfortably inside the root.
    const hb::math::Vec3 pad{1.0f, 1.0f, 1.0f};
    const hb::math::AABB root_bounds{world_bounds_.min - pad, world_bounds_.max + pad};
    (void)build_node_recursive(root_bounds, all_indices, 0);
}

int32_t CollisionWorld::build_node_recursive(const hb::math::AABB& bounds,
                                             const std::vector<uint32_t>& indices,
                                             int depth) {
    const int32_t node_idx = static_cast<int32_t>(nodes_.size());
    nodes_.push_back(SpatialNode{});
    nodes_[static_cast<size_t>(node_idx)].bounds = bounds;

    const hb::math::Vec3 size = bounds.max - bounds.min;
    const float max_axis = std::max({size.x, size.y, size.z});

    if (depth >= kMaxOctreeDepth || indices.size() <= kMaxLeafTriangles || max_axis <= kMinLeafSize) {
        nodes_[static_cast<size_t>(node_idx)].is_leaf = true;
        nodes_[static_cast<size_t>(node_idx)].tri_indices = indices;
        return node_idx;
    }

    const hb::math::Vec3 center = bounds.center();
    std::vector<uint32_t> child_tris[8];
    hb::math::AABB child_bounds[8];
    size_t total_assigned = 0;

    for (int oct = 0; oct < 8; ++oct) {
        hb::math::Vec3 cmin{
            (oct & 1) ? center.x : bounds.min.x,
            (oct & 2) ? center.y : bounds.min.y,
            (oct & 4) ? center.z : bounds.min.z,
        };
        hb::math::Vec3 cmax{
            (oct & 1) ? bounds.max.x : center.x,
            (oct & 2) ? bounds.max.y : center.y,
            (oct & 4) ? bounds.max.z : center.z,
        };
        child_bounds[oct] = {cmin, cmax};
        for (uint32_t idx : indices) {
            if (solid_triangles_[idx].bounds.overlaps(child_bounds[oct])) {
                child_tris[oct].push_back(idx);
            }
        }
        total_assigned += child_tris[oct].size();
    }

    // Stop splitting if triangles span almost every octant (prevents pathological blowup).
    if (total_assigned > indices.size() * 4) {
        nodes_[static_cast<size_t>(node_idx)].is_leaf = true;
        nodes_[static_cast<size_t>(node_idx)].tri_indices = indices;
        return node_idx;
    }

    nodes_[static_cast<size_t>(node_idx)].is_leaf = false;
    for (int oct = 0; oct < 8; ++oct) {
        if (!child_tris[oct].empty()) {
            const int32_t child_idx = build_node_recursive(child_bounds[oct], child_tris[oct], depth + 1);
            nodes_[static_cast<size_t>(node_idx)].children[oct] = child_idx;
        }
    }
    return node_idx;
}

void CollisionWorld::query_octree_aabb(int32_t node_idx,
                                       const hb::math::AABB& query,
                                       std::vector<uint32_t>& out_indices) const {
    if (node_idx < 0 || static_cast<size_t>(node_idx) >= nodes_.size()) {
        return;
    }
    const SpatialNode& node = nodes_[static_cast<size_t>(node_idx)];
    if (!node.bounds.overlaps(query)) {
        return;
    }
    if (node.is_leaf) {
        for (uint32_t tri_idx : node.tri_indices) {
            if (visited_stamp_[tri_idx] != current_stamp_) {
                visited_stamp_[tri_idx] = current_stamp_;
                if (solid_triangles_[tri_idx].bounds.overlaps(query)) {
                    out_indices.push_back(tri_idx);
                }
            }
        }
        return;
    }
    for (int oct = 0; oct < 8; ++oct) {
        if (node.children[oct] >= 0) {
            query_octree_aabb(node.children[oct], query, out_indices);
        }
    }
}

void CollisionWorld::query_octree_ray(int32_t node_idx,
                                      const hb::math::Vec3& origin,
                                      const hb::math::Vec3& inv_dir,
                                      float max_dist,
                                      std::vector<uint32_t>& out_indices) const {
    if (node_idx < 0 || static_cast<size_t>(node_idx) >= nodes_.size()) {
        return;
    }
    const SpatialNode& node = nodes_[static_cast<size_t>(node_idx)];
    if (!ray_intersects_aabb(origin, inv_dir, node.bounds, max_dist)) {
        return;
    }
    if (node.is_leaf) {
        for (uint32_t tri_idx : node.tri_indices) {
            if (visited_stamp_[tri_idx] != current_stamp_) {
                visited_stamp_[tri_idx] = current_stamp_;
                if (ray_intersects_aabb(origin, inv_dir, solid_triangles_[tri_idx].bounds, max_dist)) {
                    out_indices.push_back(tri_idx);
                }
            }
        }
        return;
    }
    for (int oct = 0; oct < 8; ++oct) {
        if (node.children[oct] >= 0) {
            query_octree_ray(node.children[oct], origin, inv_dir, max_dist, out_indices);
        }
    }
}

SweepHit CollisionWorld::sweep_sphere(const hb::math::Vec3& origin,
                                      const hb::math::Vec3& displacement,
                                      float radius) const {
    SweepHit best;
    if (nodes_.empty() || radius <= 1e-4f) {
        return best;
    }

    const hb::math::AABB query = hb::math::AABB::from_swept_sphere(
        origin, origin + displacement, radius, 0.05f);

    if (++current_stamp_ == 0) {
        std::fill(visited_stamp_.begin(), visited_stamp_.end(), 0);
        current_stamp_ = 1;
    }
    scratch_candidates_.clear();
    query_octree_aabb(0, query, scratch_candidates_);

    const float inv_r = 1.0f / radius;
    const hb::math::Vec3 p0_norm = origin * inv_r;
    const hb::math::Vec3 vel_norm = displacement * inv_r;

    for (uint32_t tri_idx : scratch_candidates_) {
        test_swept_unit_sphere_triangle(p0_norm, vel_norm, solid_triangles_[tri_idx],
                                        tri_idx, radius, best);
    }

    return best;
}

SweepHit CollisionWorld::sweep_sphere_with_dynamics(
    const hb::math::Vec3& origin,
    const hb::math::Vec3& displacement,
    float radius,
    std::span<const DynamicColliderInstance> dynamics,
    float time_start) const {
    SweepHit best = sweep_sphere(origin, displacement, radius);
    if (dynamics.empty() || radius <= 1e-4f) {
        return best;
    }

    const float t0 = std::clamp(time_start, 0.0f, 1.0f);
    const hb::math::Vec3 end_world = origin + displacement;
    const hb::math::Vec3 seg_mid = (origin + end_world) * 0.5f;
    const float disp_len = displacement.length();

    for (const auto& d : dynamics) {
        if (!d.solid || d.local_world == nullptr || d.scale <= 1e-4f ||
            d.local_world->solid_triangles().empty()) {
            continue;
        }
        const float max_reach = d.bound_radius + radius + disp_len * 0.5f + 32.0f;
        if ((seg_mid - d.curr_position).length_sq() > max_reach * max_reach) {
            continue;
        }

        const float inv_scale = 1.0f / d.scale;
        const hb::math::Vec3 start_pos =
            d.prev_position + (d.curr_position - d.prev_position) * t0;
        const hb::math::Quat start_rot =
            hb::math::Quat::slerp(d.prev_rotation, d.curr_rotation, t0);
        const hb::math::Quat start_inv_r{start_rot.w, -start_rot.x,
                                         -start_rot.y, -start_rot.z};
        const hb::math::Quat curr_inv_r{d.curr_rotation.w, -d.curr_rotation.x,
                                        -d.curr_rotation.y, -d.curr_rotation.z};

        const hb::math::Vec3 p0_local = start_inv_r.rotate(origin - start_pos) * inv_scale;
        const hb::math::Vec3 p1_local = curr_inv_r.rotate(end_world - d.curr_position) * inv_scale;
        const SweepHit lh = d.local_world->sweep_sphere(p0_local, p1_local - p0_local, radius * inv_scale);
        if (!lh.hit) {
            continue;
        }

        const float pen_world = lh.penetration * d.scale;
        bool take = false;
        if (!best.hit) {
            take = true;
        } else if (pen_world > 0.0f && best.penetration <= 0.0f) {
            take = true;
        } else if (pen_world > best.penetration + 1e-4f) {
            take = true;
        } else if (best.penetration <= 0.0f && pen_world <= 0.0f && lh.toi < best.toi) {
            take = true;
        }

        if (take) {
            const hb::math::Vec3 local_scaled = lh.contact_point * d.scale;
            const hb::math::Vec3 surf_prev = d.prev_position + d.prev_rotation.rotate(local_scaled);
            const hb::math::Vec3 surf_curr = d.curr_position + d.curr_rotation.rotate(local_scaled);
            hb::math::Vec3 surf_vel = surf_curr - surf_prev;
            const float sv_len = surf_vel.length();
            if (sv_len > 25.0f && sv_len > 1e-4f) {
                surf_vel *= (25.0f / sv_len);
            }

            best = lh;
            best.hit = true;
            best.penetration = pen_world;
            best.normal = d.curr_rotation.rotate(lh.normal).normalized({0.0f, 1.0f, 0.0f});
            best.contact_point = surf_curr;
            best.surface_velocity = surf_vel;
            best.is_dynamic = true;
            best.apply_tangential_carry = d.apply_tangential_carry;
        }
    }

    return best;
}

std::optional<RaycastHit> CollisionWorld::raycast(const hb::math::Vec3& origin,
                                                  const hb::math::Vec3& direction,
                                                  float max_distance,
                                                  bool include_triggers) const {
    const hb::math::Vec3 dir = direction.normalized();
    if (dir.length_sq() <= 1e-6f || max_distance <= 0.0f) {
        return std::nullopt;
    }

    const hb::math::Vec3 inv_dir{
        (std::abs(dir.x) > 1e-8f) ? (1.0f / dir.x) : 1e30f,
        (std::abs(dir.y) > 1e-8f) ? (1.0f / dir.y) : 1e30f,
        (std::abs(dir.z) > 1e-8f) ? (1.0f / dir.z) : 1e30f,
    };

    bool found = false;
    RaycastHit best;
    best.distance = max_distance;

    if (!nodes_.empty()) {
        if (++current_stamp_ == 0) {
            std::fill(visited_stamp_.begin(), visited_stamp_.end(), 0);
            current_stamp_ = 1;
        }
        scratch_candidates_.clear();
        query_octree_ray(0, origin, inv_dir, max_distance, scratch_candidates_);

        for (uint32_t tri_idx : scratch_candidates_) {
            const auto& tri = solid_triangles_[tri_idx];
            float t = 0.0f;
            if (ray_intersects_triangle(origin, dir, tri, best.distance, t)) {
                found = true;
                best.distance = t;
                best.point = origin + dir * t;
                best.normal = (tri.normal.dot(dir) <= 0.0f) ? tri.normal : -tri.normal;
                best.triangle_index = tri_idx;
                best.geom_index = tri.geom_index;
                best.trigger = tri.trigger;
                best.is_curved_adhesion = tri.is_curved_adhesion;
            }
        }
    }

    if (include_triggers) {
        for (uint32_t i = 0; i < trigger_triangles_.size(); ++i) {
            const auto& tri = trigger_triangles_[i];
            if (!tri.is_trigger_only) {
                continue;  // Already tested as solid
            }
            if (!ray_intersects_aabb(origin, inv_dir, tri.bounds, best.distance)) {
                continue;
            }
            float t = 0.0f;
            if (ray_intersects_triangle(origin, dir, tri, best.distance, t)) {
                found = true;
                best.distance = t;
                best.point = origin + dir * t;
                best.normal = (tri.normal.dot(dir) <= 0.0f) ? tri.normal : -tri.normal;
                best.triangle_index = i;
                best.geom_index = tri.geom_index;
                best.trigger = tri.trigger;
                best.is_curved_adhesion = false;
            }
        }
    }

    if (!found) {
        return std::nullopt;
    }
    return best;
}

std::optional<RaycastHit> CollisionWorld::raycast_with_dynamics(
    const hb::math::Vec3& origin,
    const hb::math::Vec3& direction,
    float max_distance,
    std::span<const DynamicColliderInstance> dynamics,
    bool include_triggers) const {
    std::optional<RaycastHit> best = raycast(origin, direction, max_distance, include_triggers);
    if (dynamics.empty() || max_distance <= 0.0f) {
        return best;
    }

    const hb::math::Vec3 dir_world = direction.normalized();
    if (dir_world.length_sq() <= 1e-6f) {
        return best;
    }

    for (const auto& d : dynamics) {
        if (!d.solid || d.local_world == nullptr || d.scale <= 1e-4f) {
            continue;
        }
        const float max_d = best.has_value() ? best->distance : max_distance;
        const float inv_scale = 1.0f / d.scale;
        const hb::math::Quat inv_r{d.curr_rotation.w, -d.curr_rotation.x,
                                   -d.curr_rotation.y, -d.curr_rotation.z};
        const hb::math::Vec3 orig_l = inv_r.rotate(origin - d.curr_position) * inv_scale;
        const hb::math::Vec3 dir_l = inv_r.rotate(dir_world).normalized();
        const auto lh = d.local_world->raycast(orig_l, dir_l, max_d * inv_scale, include_triggers);
        if (lh.has_value()) {
            const float dist_w = lh->distance * d.scale;
            if (!best.has_value() || dist_w < best->distance) {
                RaycastHit wh = *lh;
                wh.distance = dist_w;
                wh.point = d.curr_position + d.curr_rotation.rotate(lh->point * d.scale);
                wh.normal = d.curr_rotation.rotate(lh->normal).normalized({0.0f, 1.0f, 0.0f});
                best = wh;
            }
        }
    }

    return best;
}

std::vector<TriggerOverlap> CollisionWorld::query_triggers(const hb::math::Vec3& center,
                                                           float radius) const {
    std::vector<TriggerOverlap> overlaps;
    if (trigger_triangles_.empty() || radius <= 0.0f) {
        return overlaps;
    }

    const hb::math::Vec3 pad{radius + 0.05f, radius + 0.05f, radius + 0.05f};
    const hb::math::AABB query{center - pad, center + pad};
    const float r_sq = (radius + 0.05f) * (radius + 0.05f);

    for (const auto& tri : trigger_triangles_) {
        if (!tri.bounds.overlaps(query)) {
            continue;
        }
        const hb::math::Vec3 cp = closest_point_on_triangle(center, tri.v0, tri.v1, tri.v2);
        const hb::math::Vec3 diff = center - cp;
        if (diff.length_sq() <= r_sq) {
            // Deduplicate per geom_index in the same query.
            auto dup_it = std::find_if(overlaps.begin(), overlaps.end(),
                                       [&](const TriggerOverlap& o) {
                                           return o.geom_index == tri.geom_index;
                                       });
            if (dup_it == overlaps.end()) {
                TriggerOverlap ov;
                ov.kind = tri.trigger;
                ov.geom_index = tri.geom_index;
                ov.geom_name = geom_name(tri.geom_index);
                ov.contact_point = cp;
                ov.normal = diff.normalized(tri.normal);
                ov.plane_normal = tri.normal;
                ov.param_time = tri.param_time;
                ov.param_vec = tri.param_vec;
                ov.param_tag = tri.param_tag;
                ov.param_score = tri.param_score;
                ov.param_once = tri.param_once;
                overlaps.push_back(std::move(ov));
            } else if (tri.trigger == TriggerKind::Limit) {
                const float new_signed_d = (center - cp).dot(tri.normal);
                const float cur_signed_d =
                    (center - dup_it->contact_point).dot(dup_it->plane_normal);
                if (new_signed_d > cur_signed_d) {
                    dup_it->contact_point = cp;
                    dup_it->normal = diff.normalized(tri.normal);
                    dup_it->plane_normal = tri.normal;
                    dup_it->param_time = tri.param_time;
                    dup_it->param_vec = tri.param_vec;
                    dup_it->param_tag = tri.param_tag;
                    dup_it->param_score = tri.param_score;
                    dup_it->param_once = tri.param_once;
                }
            }
        }
    }
    return overlaps;
}

std::vector<TriggerOverlap> CollisionWorld::query_triggers_with_dynamics(
    const hb::math::Vec3& center,
    float radius,
    std::span<const DynamicColliderInstance> dynamics) const {
    std::vector<TriggerOverlap> overlaps = query_triggers(center, radius);
    if (dynamics.empty() || radius <= 0.0f) {
        return overlaps;
    }

    for (const auto& d : dynamics) {
        if (!d.solid || d.local_world == nullptr || d.scale <= 1e-4f ||
            d.local_world->trigger_triangles().empty()) {
            continue;
        }
        const float max_reach = d.bound_radius + radius + 32.0f;
        if ((center - d.curr_position).length_sq() > max_reach * max_reach) {
            continue;
        }
        const float inv_scale = 1.0f / d.scale;
        const hb::math::Quat inv_r{d.curr_rotation.w, -d.curr_rotation.x,
                                   -d.curr_rotation.y, -d.curr_rotation.z};
        const hb::math::Vec3 p_local = inv_r.rotate(center - d.curr_position) * inv_scale;
        auto local_ovs = d.local_world->query_triggers(p_local, radius * inv_scale);
        for (auto& ov : local_ovs) {
            // Prefab-embedded E:LIMIT planes (e.g. Level7-Wobbly2/3/6) sit close beneath upper decks
            // and cut across lower ramps; never fire fatal OUT! from inside a dynamic prefab.
            if (ov.kind == TriggerKind::Limit) {
                continue;
            }
            ov.contact_point = d.curr_position + d.curr_rotation.rotate(ov.contact_point * d.scale);
            ov.normal = d.curr_rotation.rotate(ov.normal).normalized({0.0f, 1.0f, 0.0f});
            ov.plane_normal = d.curr_rotation.rotate(ov.plane_normal).normalized({0.0f, 1.0f, 0.0f});
            overlaps.push_back(std::move(ov));
        }
    }
    return overlaps;
}

std::optional<hb::math::Vec3> CollisionWorld::find_spawn_position(
    float ball_radius,
    const hb::math::Vec3& gravity_dir,
    const std::string& preferred_start) const {
    if (start_points_.empty() && start_decal_positions_.empty()) {
        return std::nullopt;
    }

    const std::string pref_upper = to_upper_trimmed(preferred_start);
    const Safespot* chosen = nullptr;
    for (const auto& sp : start_points_) {
        if (sp.name == pref_upper) {
            chosen = &sp;
            break;
        }
    }
    if (chosen == nullptr && !start_points_.empty()) {
        chosen = &start_points_.front();
    }

    const hb::math::Vec3 gdir = gravity_dir.normalized({0.0f, -1.0f, 0.0f});
    const hb::math::Vec3 up = -gdir;

    hb::math::Vec3 spawn_marker =
        (chosen != nullptr) ? chosen->position : start_decal_positions_.front();

    if (!start_decal_positions_.empty()) {
        constexpr float kStartDecalNearDistSq = 150.0f * 150.0f;
        bool near_any_decal = false;
        if (chosen != nullptr) {
            for (const auto& pad : start_decal_positions_) {
                if ((pad - chosen->position).length_sq() <= kStartDecalNearDistSq) {
                    near_any_decal = true;
                    break;
                }
            }
        }
        if (!near_any_decal) {
            // Displaced START1-1 (e.g. Level1.MESHWORLD sits 1158u mid-track from T:StartSpot):
            // prefer the highest-elevation Decal-Start pad backed by solid floor.
            bool found_floored = false;
            float best_floored_h = -std::numeric_limits<float>::max();
            hb::math::Vec3 best_floored_pad{};
            float best_any_h = -std::numeric_limits<float>::max();
            hb::math::Vec3 best_any_pad = start_decal_positions_.front();

            for (const auto& pad : start_decal_positions_) {
                const float h = pad.dot(up);
                if (h > best_any_h) {
                    best_any_h = h;
                    best_any_pad = pad;
                }
                const hb::math::Vec3 pad_probe = pad + up * (ball_radius * 2.5f);
                if (raycast(pad_probe, gdir, 600.0f, false).has_value()) {
                    if (!found_floored || h > best_floored_h) {
                        found_floored = true;
                        best_floored_h = h;
                        best_floored_pad = pad;
                    }
                }
            }
            spawn_marker = found_floored ? best_floored_pad : best_any_pad;
        }
    }

    // Probe downward from slightly above the chosen marker so we land cleanly on the track
    // even when the marker lies flush with or slightly above the floor (07-REIMPL-LESSONS.md §5).
    const hb::math::Vec3 probe_origin = spawn_marker + up * (ball_radius * 2.5f);
    if (const auto hit = raycast(probe_origin, gdir, 600.0f, false)) {
        return hit->point + up * (ball_radius + 0.5f);
    }

    return spawn_marker + up * (ball_radius + 0.5f);
}

std::optional<hb::math::Vec3> CollisionWorld::find_closest_safespot(
    const hb::math::Vec3& lgp,
    float ball_radius,
    const std::string& safespot_filter,
    int32_t gravity_plane) const {
    if (safespots_.empty()) {
        return std::nullopt;
    }

    const std::string filter_upper = to_upper_trimmed(safespot_filter);
    const std::string filter_key = (filter_upper.size() >= 2) ? filter_upper.substr(0, 2) : "";

    auto matches_filter = [&](const Safespot& sp) -> bool {
        // Square-bracket gravity tags ([X], [Z]) per SAFESWITCH_CHECKPOINT_SYSTEM.md.
        const bool has_x = (sp.name.find("[X]") != std::string::npos);
        const bool has_z = (sp.name.find("[Z]") != std::string::npos);
        if (gravity_plane == 0 && (has_x || has_z)) {
            return false;
        }
        if (gravity_plane == 1 && !has_x) {
            return false;
        }
        if (gravity_plane == 2 && !has_z) {
            return false;
        }

        if (filter_key.empty()) {
            // Without an active E:SAFESWITCH(X), reject parenthesized zone tags so upper/early
            // falls cannot skip into a later checkpoint zone.
            return sp.name.find('(') == std::string::npos;
        }
        const size_t paren = sp.name.find('(');
        if (paren == std::string::npos || paren + 1 >= sp.name.size()) {
            return false;
        }
        return sp.name.compare(paren, 2, filter_key) == 0;
    };

    hb::math::Vec3 gdir{0.0f, -1.0f, 0.0f};
    hb::math::Vec3 up{0.0f, 1.0f, 0.0f};
    if (gravity_plane == 1) {
        gdir = {-1.0f, 0.0f, 0.0f};
        up = {1.0f, 0.0f, 0.0f};
    } else if (gravity_plane == 2) {
        gdir = {0.0f, 0.0f, 1.0f};
        up = {0.0f, 0.0f, -1.0f};
    }

    auto probe_floor = [&](const Safespot& sp) -> std::optional<hb::math::Vec3> {
        const float sp_h = sp.position.dot(up);
        const hb::math::Vec3 near_origin = sp.position + up * std::max(8.0f, ball_radius * 0.5f);
        const hb::math::Vec3 high_origin = sp.position + up * (ball_radius * 2.5f);
        const auto near_hit = raycast(near_origin, gdir, 120.0f, false);
        const auto high_hit = raycast(high_origin, gdir, 185.0f, false);

        std::optional<RaycastHit> chosen;
        auto consider = [&](const std::optional<RaycastHit>& cand) {
            if (!cand.has_value()) {
                return;
            }
            if (!chosen.has_value()) {
                chosen = *cand;
                return;
            }
            const bool cand_floor = (cand->normal.dot(up) > 0.35f);
            const bool chosen_floor = (chosen->normal.dot(up) > 0.35f);
            if (cand_floor != chosen_floor) {
                if (cand_floor) {
                    chosen = *cand;
                }
                return;
            }
            const float cand_dy = std::abs(cand->point.dot(up) - sp_h);
            const float chosen_dy = std::abs(chosen->point.dot(up) - sp_h);
            if (cand_dy < chosen_dy) {
                chosen = *cand;
            }
        };
        consider(near_hit);
        consider(high_hit);
        if (chosen.has_value()) {
            return chosen->point + up * (ball_radius + 0.5f);
        }
        return std::nullopt;
    };

    const float lgp_height = lgp.dot(up);
    const float min_height = lgp_height - (ball_radius + 2.0f);
    const float same_floor_min_height = lgp_height - 100.0f;

    auto pick_best = [&](auto&& predicate) -> std::optional<hb::math::Vec3> {
        float best_floored_d2 = std::numeric_limits<float>::max();
        std::optional<hb::math::Vec3> best_floored_pos;
        float best_any_d2 = std::numeric_limits<float>::max();
        const Safespot* best_any = nullptr;

        for (const auto& sp : safespots_) {
            if (!predicate(sp)) {
                continue;
            }
            const float d2 = (sp.position - lgp).length_sq();
            if (d2 < best_any_d2) {
                best_any_d2 = d2;
                best_any = &sp;
            }
            if (d2 < best_floored_d2) {
                if (auto landed = probe_floor(sp)) {
                    best_floored_d2 = d2;
                    best_floored_pos = landed;
                }
            }
        }
        if (best_floored_pos.has_value()) {
            return best_floored_pos;
        }
        if (best_any != nullptr) {
            return best_any->position + up * (ball_radius + 0.5f);
        }
        return std::nullopt;
    };

    // Pass 1: filter + gravity-plane height gate (Ball_FindClosestRespawnPoint 0x00405190)
    if (auto res = pick_best([&](const Safespot& sp) {
            return matches_filter(sp) && sp.position.dot(up) >= min_height;
        })) {
        return res;
    }

    // Pass 2: same-floor band only (prevents jumping down 200-500 units to a lower floor)
    if (auto res = pick_best([&](const Safespot& sp) {
            return matches_filter(sp) && sp.position.dot(up) >= same_floor_min_height;
        })) {
        return res;
    }

    // Pass 3a: any non-[X]/[Z] safespot within same-floor elevation band (last-resort anti-skip, unfiltered only)
    if (filter_key.empty()) {
        if (auto res = pick_best([&](const Safespot& sp) {
                return sp.position.dot(up) >= same_floor_min_height;
            })) {
            return res;
        }
    }

    // Pass 3b: closest matching safespot anywhere (only when nothing exists near/above LGP)
    if (auto res = pick_best([&](const Safespot& sp) {
            return matches_filter(sp);
        })) {
        return res;
    }

    // Pass 3c: unconditional fallback if filter matched zero safespots
    return pick_best([](const Safespot&) { return true; });
}

std::optional<hb::math::Vec3> CollisionWorld::find_ref_point(const std::string& name) const {
    const std::string key = to_upper_trimmed(name);
    for (const auto& rp : named_ref_points_) {
        if (rp.name == key) {
            return rp.position;
        }
    }
    return std::nullopt;
}

const std::string& CollisionWorld::geom_name(uint32_t geom_index) const {
    static const std::string kEmpty;
    if (geom_index < geom_names_.size()) {
        return geom_names_[geom_index];
    }
    return kEmpty;
}

}  // namespace hb::physics
