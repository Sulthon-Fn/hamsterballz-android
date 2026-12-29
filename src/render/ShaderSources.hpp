#pragma once

namespace hb::render::shaders {

/** OpenGL ES 3.0 / Desktop GLES 3.0 compatible vertex shader for worlds & dynamic meshes. */
inline constexpr const char* kWorldVertexShaderSrc = R"GLSL(#version 300 es
precision highp float;

layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUV;

uniform mat4 uViewProj;
uniform mat4 uModel;
uniform vec4 uWaveParams;

out vec3 vWorldPos;
out vec3 vNormal;
out vec2 vUV;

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
    gl_Position = uViewProj * worldPos;
}
)GLSL";

/**
 * OpenGL ES 3.0 arcade lighting fragment shader:
 * - Sky/ground hemisphere ambient + directional key light + subtle rim/fill light
 * - Per-material Blinn-Phong specular & Fresnel glass/tube sheen
 * - Optional dynamic radial spotlight around the hamster ball (Race 7 Neon)
 * - Soft contact/airborne drop shadow mode (uShaderMode == 4)
 * - Smooth atmospheric distance fog & C1 highlight roll-off above 0.90
 */
inline constexpr const char* kWorldFragmentShaderSrc = R"GLSL(#version 300 es
precision highp float;

in vec3 vWorldPos;
in vec3 vNormal;
in vec2 vUV;

uniform vec3 uCameraPos;
uniform vec3 uLightDir;
uniform vec3 uLightColor;
uniform vec3 uSkyAmbient;
uniform vec3 uGroundAmbient;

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
    float alpha = uMatDiffuse.a * texColor.a * uAlphaMult;
    if (uAlphaTest != 0 && alpha < 0.05) {
        discard;
    }

    vec3 L = normalize(uLightDir);
    vec3 vRaw = uCameraPos - vWorldPos;
    float vLen2 = dot(vRaw, vRaw);
    vec3 V = (vLen2 > 1e-8) ? (vRaw * inversesqrt(vLen2)) : vec3(0.0, 1.0, 0.0);
    vec3 hRaw = L + V;
    float hLen2 = dot(hRaw, hRaw);
    vec3 H = (hLen2 > 1e-8) ? (hRaw * inversesqrt(hLen2)) : N;
    float ndotl = max(dot(N, L), 0.0);
    float ndotv = max(dot(N, V), 0.0);

    // Opposite warm/cool rim-fill keeps shadowed block faces legible.
    vec3 fillDir = normalize(vec3(-L.x, 0.35, -L.z));
    float fillTerm = 0.16 * max(dot(N, fillDir), 0.0);

    // Sky/ground hemisphere ambient.
    float hemiMix = clamp(N.y * 0.5 + 0.5, 0.0, 1.0);
    vec3 hemiAmb = mix(uGroundAmbient, uSkyAmbient, hemiMix);
    vec3 baseAmb = max(uMatAmbient.rgb, vec3(0.32));
    vec3 baseDiff = (length(uMatDiffuse.rgb) < 0.01) ? vec3(1.0) : uMatDiffuse.rgb;

    vec3 diffuseAccum = baseDiff * uLightColor * (ndotl + fillTerm);
    vec3 specAccum = vec3(0.0);

    float specIntensity = uSurfaceParams.x;
    float specPower = max(uSurfaceParams.y, max(uMatPower, 12.0));
    float fresnelStrength = uSurfaceParams.z;
    float emissiveBoost = uSurfaceParams.w;

    if (fresnelStrength <= 0.0 && ndotl > 0.0 && specIntensity > 0.005) {
        float matSpecPeak = max(max(uMatSpecular.r, uMatSpecular.g), uMatSpecular.b);
        vec3 specTint = (matSpecPeak > 0.05) ? uMatSpecular.rgb : vec3(1.0);
        float spec = pow(max(dot(N, H), 0.0), specPower) * specIntensity;
        specAccum += specTint * uLightColor * spec;
    }

    // Dynamic radial spotlight centered on the hamster ball (Race 7 Neon).
    if (uPointLightPosRadius.w > 1.0 && uPointLightColor.a > 0.001) {
        vec3 pVec = uPointLightPosRadius.xyz - vWorldPos;
        float pDist = length(pVec);
        float att = 1.0 - smoothstep(0.0, uPointLightPosRadius.w, pDist);
        att = att * att;
        if (att > 0.001) {
            vec3 pL = pVec / max(pDist, 1e-4);
            float pNdotL = 0.45 + 0.55 * max(dot(N, pL), 0.0);
            vec3 pLight = uPointLightColor.rgb * (uPointLightColor.a * att);
            diffuseAccum += baseDiff * pLight * pNdotL;
            if (specIntensity > 0.005) {
                vec3 pH = normalize(pL + V);
                specAccum += pLight * pow(max(dot(N, pH), 0.0), specPower) * (specIntensity * 0.85);
            }
        }
    }

    // Subtle non-glass rim lift so dark silhouettes pop cleanly against black voids.
    float rimLift = (fresnelStrength <= 0.0) ? (pow(1.0 - ndotv, 3.0) * 0.10) : 0.0;
    vec3 emissiveTerm = uMatEmissive.rgb * emissiveBoost;
    vec3 ambientTerm = baseAmb * hemiAmb;
    vec3 lit = ambientTerm + diffuseAccum + emissiveTerm + vec3(rimLift);
    vec3 finalRgb = lit * texColor.rgb + specAccum;

    if (fresnelStrength > 0.0) {
        float fresnel = pow(1.0 - max(abs(dot(N, V)), 0.0), 2.5);
        float spec = pow(max(dot(N, H), 0.0), max(specPower, 48.0));
        vec3 rimTint = mix(vec3(0.88, 0.95, 1.0), baseDiff + vec3(0.25), 0.35);
        finalRgb += rimTint * (fresnel * 0.48 + spec * max(specIntensity, 0.65)) * fresnelStrength;
        alpha = clamp(alpha + fresnel * 0.34 * fresnelStrength + spec * 0.32 * fresnelStrength, 0.0, 0.94);
    }

    // Gentle atmospheric distance fog blending toward race horizon color.
    float dist = length(uCameraPos - vWorldPos);
    float fogFactor = smoothstep(2600.0, 9500.0, dist) * uFogStrength;
    finalRgb = mix(finalRgb, uFogColor, fogFactor);

    // C1-continuous soft highlight roll-off above 0.90 to keep crisp whites without clipping glare.
    vec3 excess = max(finalRgb - vec3(0.90), vec3(0.0));
    finalRgb = min(finalRgb, vec3(0.90)) + vec3(0.10) * (excess / (excess + vec3(0.10)));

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

}  // namespace hb::render::shaders
