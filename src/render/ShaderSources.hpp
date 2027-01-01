#pragma once

namespace hb::render::shaders {

/** OpenGL ES 3.0 / Desktop GLES 3.0 compatible vertex shader for worlds & dynamic meshes. */
inline constexpr const char* kWorldVertexShaderSrc = R"GLSL(#version 300 es
precision highp float;

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUV;
layout(location = 3) in float aVertexAO;

uniform mat4 uViewProj;
uniform mat4 uModel;
uniform vec4 uWaveParams;
uniform int uUseVertexAO;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUV;
out float vVertexAO;

void main() {
    vec3 localPos = aPos;
    vec3 localNormal = aNormal;
    if (uWaveParams.x > 0.0) {
        float u = clamp((uWaveParams.z - localPos.z) * uWaveParams.w, 0.0, 1.0);
        float env = sin(3.14159265 * u);
        float arg = u * 12.56637061 - uWaveParams.y * 3.2;
        localPos.y += uWaveParams.x * env * sin(arg);
        float ddy_du = uWaveParams.x * (3.14159265 * cos(3.14159265 * u) * sin(arg) +
                                        12.56637061 * env * cos(arg));
        float ddy_dz = ddy_du * (-uWaveParams.w);
        if (abs(localNormal.y) > 0.5) {
            float sy = (localNormal.y >= 0.0) ? 1.0 : -1.0;
            localNormal = normalize(vec3(0.0, sy, -sy * ddy_dz));
        }
    }
    vec4 worldPos = uModel * vec4(localPos, 1.0);
    vWorldPos = worldPos.xyz;
    vNormal = mat3(uModel) * localNormal;
    vUV = aUV;
    vVertexAO = (uUseVertexAO != 0) ? clamp(aVertexAO, 0.75, 1.0) : 1.0;
    gl_Position = uViewProj * worldPos;
}
)GLSL";

/**
 * OpenGL ES 3.0 lightweight single-pass Pseudo-GI lighting shader:
 * - sRGB -> Linear albedo lighting + Khronos Neutral soft highlight roll-off -> sRGB
 * - Backdrop-driven sky/ground hemisphere bounce modulated by load-time vertex AO
 * - Per-race calibrated LightingProfile (exposure, key, ambient, contrast, specular)
 * - Soft wrap diffuse + 90-degree dFdx/dFdy micro-bevel softening
 * - Dynamic ball spotlight for Race 7 Neon Dark & Fresnel glass/tube sheen
 */
inline constexpr const char* kWorldFragmentShaderSrc = R"GLSL(#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;
in float vVertexAO;

uniform vec3 uCameraPos;
uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform vec3 uSkyBounceColor;
uniform vec3 uGroundBounceColor;
uniform vec4 uLightProfile;         // x=exposure, y=key_intensity, z=ambient_intensity, w=contrast_bias
uniform float uSpecScale;

uniform vec4 uMatAmbient;
uniform vec4 uMatDiffuse;
uniform vec4 uMatSpecular;
uniform vec4 uMatEmissive;
uniform float uMatPower;
uniform vec4 uSurfaceParams;        // x=specIntensity, y=specPower, z=fresnelStrength, w=emissiveBoost
uniform vec4 uPointLightPosRadius;  // xyz=pos, w=radius (<=0 disabled)
uniform vec4 uPointLightColor;      // rgb=color, a=intensity

uniform int uHasTexture;
uniform int uAlphaTest;
uniform float uAlphaMult;
uniform float uShadowSoftness;      // 0=tight grounded contact shadow, 1=wide soft airborne shadow
uniform int uShaderMode;            // 0=TexturedLit, 1=Normals, 2=UVs, 3=SolidWire, 4=BlobShadow
uniform vec4 uWireColor;
uniform vec3 uFogColor;
uniform float uFogStrength;
uniform sampler2D uTex;

out vec4 FragColor;

vec3 srgbToLinear(vec3 c) {
    return pow(max(c, vec3(0.0)), vec3(2.2));
}

vec3 linearToSrgb(vec3 c) {
    return pow(max(c, vec3(0.0)), vec3(1.0 / 2.2));
}

// Soft Khronos PBR Neutral-style tone mapping (preserves arcade saturation & prevents white blowout).
vec3 softToneMap(vec3 color) {
    vec3 x = max(color, vec3(0.0));
    float startCompression = 0.78;
    float desaturation = 0.08;

    float xMin = min(x.r, min(x.g, x.b));
    float offset = (xMin < 0.08) ? (xMin - 6.25 * xMin * xMin) : 0.04;
    x = max(x - offset, vec3(0.0));

    float peak = max(x.r, max(x.g, x.b));
    if (peak < startCompression) {
        return x;
    }

    float d = 1.0 - startCompression;
    float newPeak = 1.0 - (d * d) / (peak + d - startCompression);
    x *= newPeak / max(peak, 1e-5);

    float g = 1.0 - 1.0 / (desaturation * (peak - newPeak) + 1.0);
    return mix(x, vec3(newPeak), g);
}

void main() {
    if (uShaderMode == 3) {
        FragColor = uWireColor;
        return;
    }

    if (uShaderMode == 4) {
        float r2 = dot(vUV, vUV);
        if (r2 >= 1.0) {
            discard;
        }
        float r = sqrt(r2);
        float soft = clamp(uShadowSoftness, 0.0, 1.0);
        float coreExp = mix(3.4, 1.5, soft);
        float core = exp(-r2 * coreExp) * (1.0 - r2);
        float penumbra = smoothstep(1.0, mix(0.32, 0.08, soft), r);
        float falloff = mix(core, penumbra, mix(0.32, 0.58, soft));
        FragColor = vec4(0.015, 0.02, 0.035, clamp(falloff * uAlphaMult, 0.0, 0.86));
        return;
    }

    float nLen2 = dot(vNormal, vNormal);
    vec3 N = (nLen2 > 1e-8) ? (vNormal * inversesqrt(nLen2)) : vec3(0.0, 1.0, 0.0);
    if (uShaderMode == 1) {
        FragColor = vec4(N * 0.5 + 0.5, 1.0);
        return;
    }

    if (uShaderMode == 2) {
        vec2 uv = fract(vUV);
        vec2 grid = floor(vUV * 4.0);
        float chk = mod(grid.x + grid.y, 2.0);
        vec3 col = mix(vec3(uv.x, uv.y, 0.25), vec3(uv.x, uv.y, 0.75), chk * 0.45);
        FragColor = vec4(col, 1.0);
        return;
    }

    vec4 texColor = (uHasTexture != 0) ? texture(uTex, vUV) : vec4(1.0);
    vec3 baseDiff = (length(uMatDiffuse.rgb) < 0.01) ? vec3(1.0) : uMatDiffuse.rgb;
    float alpha = uMatDiffuse.a * texColor.a * uAlphaMult;
    if (uAlphaTest != 0) {
        float cutoff = (uAlphaTest >= 2) ? 0.50 : 0.05;
        if (alpha < cutoff) {
            discard;
        }
    }

    vec3 albedoLin = srgbToLinear(clamp(texColor.rgb * baseDiff, 0.0, 1.0));
    vec3 lightLin = srgbToLinear(uLightColor);
    vec3 L = normalize(uLightDir);
    vec3 vRaw = uCameraPos - vWorldPos;
    float vLen2 = dot(vRaw, vRaw);
    vec3 V = (vLen2 > 1e-8) ? (vRaw * inversesqrt(vLen2)) : vec3(0.0, 1.0, 0.0);
    vec3 hRaw = L + V;
    float hLen2 = dot(hRaw, hRaw);
    vec3 H = (hLen2 > 1e-8) ? (hRaw * inversesqrt(hLen2)) : N;
    float ndotl = max(dot(N, L), 0.0);

    // Backdrop-driven hemisphere bounce in linear space, modulated ONLY by load-time vertex AO.
    float hemiMix = clamp(N.y * 0.5 + 0.5, 0.0, 1.0);
    float sideMask = 1.0 - abs(N.y);
    float sideBounceScale = mix(1.0, 0.82 + 0.12 * ndotl, sideMask);
    float matAmbLin = srgbToLinear(vec3(max(max(uMatAmbient.r, uMatAmbient.g), max(uMatAmbient.b, 0.40)))).x;
    vec3 hemiBounceLin = mix(srgbToLinear(uGroundBounceColor), srgbToLinear(uSkyBounceColor), hemiMix);
    vec3 ambientLin = hemiBounceLin * (sideBounceScale * uLightProfile.z * (0.45 + 0.55 * matAmbLin) * vVertexAO);

    // Single key directional light with soft wrap-diffuse + gentle opposite fill.
    float wrapNdotL = max((dot(N, L) + 0.16) / 1.16, 0.0);
    float keyDiff = mix(ndotl, wrapNdotL, 0.20);
    vec3 fillDir = normalize(vec3(-L.x, 0.35, -L.z));
    float fillTerm = 0.10 * max(dot(N, fillDir), 0.0);
    vec3 directLin = lightLin * (uLightProfile.y * (keyDiff + fillTerm));

    float specIntensity = uSurfaceParams.x;
    float specPower = max(uSurfaceParams.y, max(uMatPower, 18.0));
    float fresnelStrength = uSurfaceParams.z;
    float emissiveBoost = uSurfaceParams.w;
    vec3 specLin = vec3(0.0);

    // Gentle vertical gradient & satin sheen on plain untextured walls/pillars.
    if (uHasTexture == 0 && fresnelStrength <= 0.0) {
        directLin *= mix(0.93, 1.03, hemiMix);
        if (ndotl > 0.0 && specIntensity <= 0.005) {
            float satin = pow(max(dot(N, H), 0.0), 28.0) * 0.06 * ndotl * uSpecScale;
            specLin += lightLin * (uLightProfile.y * satin);
        }
    }

    // Material-driven specular (Tar glossy sheen or authored .MESH specular).
    if (fresnelStrength <= 0.0 && ndotl > 0.0) {
        float matSpecPeak = max(max(uMatSpecular.r, uMatSpecular.g), uMatSpecular.b);
        if (specIntensity > 0.005) {
            vec3 specTint = (matSpecPeak > 0.05) ? srgbToLinear(uMatSpecular.rgb) : vec3(1.0);
            float spec = pow(max(dot(N, H), 0.0), specPower) * specIntensity * uSpecScale;
            vec3 fillH = normalize(fillDir + V);
            float fillSpec = pow(max(dot(N, fillH), 0.0), max(specPower * 0.55, 16.0)) * (specIntensity * 0.18) * uSpecScale;
            specLin += specTint * lightLin * (uLightProfile.y * (spec + fillSpec));
        } else if (matSpecPeak > 0.02) {
            float spec = pow(max(dot(N, H), 0.0), max(uMatPower, 18.0)) * 0.22 * uSpecScale;
            specLin += srgbToLinear(uMatSpecular.rgb) * lightLin * (uLightProfile.y * spec);
        }
    }

    // Dynamic radial spotlight centered on the hamster ball (Race 7 Neon Dark — unaffected by AO).
    vec3 spotLin = vec3(0.0);
    if (uPointLightPosRadius.w > 1.0 && uPointLightColor.a > 0.001) {
        vec3 pVec = uPointLightPosRadius.xyz - vWorldPos;
        float pDist = length(pVec);
        float att = 1.0 - smoothstep(0.0, uPointLightPosRadius.w, pDist);
        att = att * att;
        if (att > 0.001) {
            vec3 pL = pVec / max(pDist, 1e-4);
            float pNdotL = 0.45 + 0.55 * max(dot(N, pL), 0.0);
            vec3 pLight = srgbToLinear(uPointLightColor.rgb) * (uPointLightColor.a * att);
            spotLin += pLight * pNdotL;
            if (specIntensity > 0.005) {
                vec3 pH = normalize(pL + V);
                specLin += pLight * pow(max(dot(N, pH), 0.0), specPower) * (specIntensity * 0.55 * uSpecScale);
            }
        }
    }

    // Subtle micro-bevel catch along 90-degree face transitions.
    float nGrad = length(dFdx(N)) + length(dFdy(N));
    float bevelEdge = smoothstep(0.18, 0.78, nGrad);
    float edgeCatch = bevelEdge * (0.25 + 0.75 * ndotl) * uLightProfile.y;
    directLin += lightLin * (0.045 * edgeCatch);

    // Emissive contribution is never dimmed by AO and respects texture albedo/alpha.
    vec3 emissiveLin = srgbToLinear(uMatEmissive.rgb) * emissiveBoost;

    vec3 litLin = (albedoLin * (ambientLin + directLin + spotLin + emissiveLin) + specLin) * uLightProfile.x;

    // Fresnel glass & tube sheen in linear space.
    if (fresnelStrength > 0.0) {
        float fresnel = pow(1.0 - max(abs(dot(N, V)), 0.0), 2.5);
        float spec = pow(max(dot(N, H), 0.0), max(specPower, 42.0));
        vec3 rimTint = mix(vec3(0.75, 0.89, 1.0), srgbToLinear(baseDiff) + vec3(0.12), 0.35);
        litLin += rimTint * (fresnel * 0.38 + spec * max(specIntensity, 0.50)) * fresnelStrength * uSpecScale;
        alpha = clamp(alpha + fresnel * 0.32 * fresnelStrength + spec * 0.28 * fresnelStrength, 0.0, 0.94);
    }

    // Soft neutral tone map in linear space + linear atmospheric distance fog.
    vec3 mappedLin = softToneMap(litLin);
    float dist = length(uCameraPos - vWorldPos);
    float fogFactor = smoothstep(2600.0, 9500.0, dist) * uFogStrength;
    mappedLin = mix(mappedLin, srgbToLinear(uFogColor), fogFactor);

    vec3 finalRgb = linearToSrgb(mappedLin);

    // Gentle dark-preserving contrast bias (keeps Race 7 Neon shadows deep).
    float luma = dot(finalRgb, vec3(0.299, 0.587, 0.114));
    float cMask = smoothstep(0.05, 0.22, luma);
    float cBias = uLightProfile.w * cMask;
    finalRgb = mix(finalRgb, finalRgb * finalRgb * (3.0 - 2.0 * finalRgb), cBias);

    FragColor = vec4(clamp(finalRgb, 0.0, 1.0), clamp(alpha, 0.0, 1.0));
}
)GLSL";

/** Fullscreen triangle vertex shader for per-race gradient/cloud sky backdrop. */
inline constexpr const char* kSkyVertexShaderSrc = R"GLSL(#version 300 es
precision highp float;

out vec2 vUV;

void main() {
    vec2 pos;
    if (gl_VertexID == 0) {
        pos = vec2(-1.0, -1.0);
    } else if (gl_VertexID == 1) {
        pos = vec2(3.0, -1.0);
    } else {
        pos = vec2(-1.0, 3.0);
    }
    vUV = pos * 0.5 + 0.5;
    gl_Position = vec4(pos, 0.9999, 1.0);
}
)GLSL";

/** Per-race sky backdrop fragment shader with Clouds.png blending & anti-banding dither. */
inline constexpr const char* kSkyFragmentShaderSrc = R"GLSL(#version 300 es
precision highp float;

in vec2 vUV;
uniform vec3 uSkyZenith;
uniform vec3 uSkyHorizon;
uniform vec3 uSkyNadir;
uniform int uHasSkyTex;
uniform float uCloudOpacity;
uniform vec4 uSkyParams;  // x = aspect, y = yaw_rad, z = cloud_tile_scale, w = unused
uniform sampler2D uSkyTex;
out vec4 FragColor;

void main() {
    float h = clamp(vUV.y, 0.0, 1.0);
    vec3 col;
    if (h >= 0.46) {
        float t = smoothstep(0.46, 1.0, h);
        col = mix(uSkyHorizon, uSkyZenith, pow(t, 0.88));
    } else {
        float t = smoothstep(0.46, 0.0, h);
        col = mix(uSkyHorizon, uSkyNadir, pow(t, 0.92));
    }

    if (uHasSkyTex != 0 && uCloudOpacity > 0.001) {
        float skyV = clamp(1.0 - h, 0.0, 1.0);
        float skyU = vUV.x * max(uSkyParams.x, 0.5) * uSkyParams.z + uSkyParams.y * 0.14;
        vec3 cloudCol = texture(uSkyTex, vec2(skyU, skyV)).rgb;
        float nadirFade = smoothstep(0.08, 0.34, h);
        col = mix(col, cloudCol, uCloudOpacity * nadirFade);
    }

    float maxCol = max(max(col.r, col.g), col.b);
    if (maxCol > 1e-4) {
        // Subtle 1/255 screen-space dither eliminates 8-bit sky gradient banding.
        float dither = (fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453) - 0.5) / 255.0;
        col = clamp(col + dither, 0.0, 1.0);
    }
    FragColor = vec4(col, 1.0);
}
)GLSL";

/** OpenGL ES 3.0 2D orthographic HUD vertex shader (virtual 800x600 or pixel space). */
inline constexpr const char* kHudVertexShaderSrc = R"GLSL(#version 300 es
precision highp float;

layout(location = 0) in vec2 aPos;
layout(location = 1) in vec2 aUV;
layout(location = 2) in vec4 aColor;

uniform vec4 uTransform;  // (scale_x, scale_y, offset_x, offset_y) in NDC

out vec2 vUV;
out vec4 vColor;

void main() {
    vec2 ndc = aPos * uTransform.xy + uTransform.zw;
    gl_Position = vec4(ndc, 0.0, 1.0);
    vUV = aUV;
    vColor = aColor;
}
)GLSL";

/**
 * OpenGL ES 3.0 HUD fragment shader:
 * - uMode == 0: textured bitmap font / sprite / solid quad
 * - uMode == 1: anti-aliased SDF glass circle (Virtual Analog)
 * - uMode == 2: anti-aliased SDF rounded rectangle with thin soft border & drop shadow
 */
inline constexpr const char* kHudFragmentShaderSrc = R"GLSL(#version 300 es
precision highp float;

in vec2 vUV;
in vec4 vColor;

uniform sampler2D uTex;
uniform int uMode;            // 0 = textured/solid quad, 1 = SDF circle, 2 = SDF rounded box
uniform vec4 uCircleParams;   // (inner_r, fill_alpha, border_alpha, highlight_alpha)
uniform vec4 uBoxParams;      // (box_w, box_h, corner_radius, border_w)
uniform vec4 uBorderColor;    // border RGBA for uMode == 2
uniform vec4 uShadowParams;   // (blur, off_x, off_y, alpha)

out vec4 FragColor;

float sdRoundedBox(vec2 p, vec2 b, float r) {
    vec2 q = abs(p) - b + vec2(r);
    return length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
}

void main() {
    if (uMode == 1) {
        vec2 p = vUV * 2.0 - 1.0;
        float d = length(p);
        float aa = max(fwidth(d), 0.018);
        float disc = 1.0 - smoothstep(1.0 - aa, 1.0, d);
        float ring = disc * smoothstep(uCircleParams.x - aa, uCircleParams.x, d);
        float spec = smoothstep(0.65, -0.55, p.y) * uCircleParams.w * disc;
        float alpha = clamp(disc * uCircleParams.y + ring * uCircleParams.z + spec, 0.0, 1.0) * vColor.a;
        vec3 col = mix(vColor.rgb, vec3(1.0), clamp(ring * 0.65 + spec * 1.4, 0.0, 1.0));
        FragColor = vec4(col, alpha);
    } else if (uMode == 2) {
        // vUV carries centered local coordinates in the panel's active coordinate space
        vec2 halfSize = uBoxParams.xy * 0.5;
        float r = clamp(uBoxParams.z, 0.0, min(halfSize.x, halfSize.y));
        float bw = max(uBoxParams.w, 0.0);

        float d = sdRoundedBox(vUV, halfSize, r);
        float aa = max(fwidth(d), 0.65);

        // Soft drop shadow outside the panel silhouette
        float sBlur = max(uShadowParams.x, 1.0);
        float sd = sdRoundedBox(vUV - uShadowParams.yz, halfSize, r);
        float shadowAlpha = (1.0 - smoothstep(-aa, sBlur, sd)) * uShadowParams.w;

        // Soft-feathered outer fill & thin inner/outer border band
        float fillCov = 1.0 - smoothstep(-aa * 0.65, aa * 0.65, d);
        float innerCov = 1.0 - smoothstep(-bw - aa * 0.65, -bw + aa * 0.65, d);
        float borderBand = clamp(fillCov - innerCov, 0.0, 1.0);

        // Subtle vertical top sheen so rounded panels look sleek and polished
        float sheen = clamp((-vUV.y / max(halfSize.y, 1.0)) * 0.5 + 0.5, 0.0, 1.0);
        vec3 fillRgb = clamp(vColor.rgb + vec3(0.035 * sheen), 0.0, 1.0);
        float fillA = vColor.a * fillCov;
        float bordA = uBorderColor.a * borderBand;

        // Premultiplied composition: drop shadow -> panel fill -> soft border
        vec3 outRgb = vec3(0.0);
        float outA = shadowAlpha;

        outRgb = fillRgb * fillA + outRgb * (1.0 - fillA);
        outA = fillA + outA * (1.0 - fillA);

        outRgb = uBorderColor.rgb * bordA + outRgb * (1.0 - bordA);
        outA = bordA + outA * (1.0 - bordA);

        if (outA <= 0.002) {
            discard;
        }
        FragColor = vec4(outRgb / outA, clamp(outA, 0.0, 1.0));
    } else {
        vec4 tex = texture(uTex, vUV);
        FragColor = tex * vColor;
    }
}
)GLSL";

}  // namespace hb::render::shaders
