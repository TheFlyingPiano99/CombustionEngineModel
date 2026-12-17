// The hangar's light, shared by the toon shaders: a sky through the open ends and the skylights, the hanging
// lamp - a spot under its enamel shade, shadow mapped - and the exhaust flames. Light falls in hard bands.
#ifndef LIGHTING_SET
#define LIGHTING_SET 0
#endif
layout(std140, set = LIGHTING_SET, binding = 0) uniform Lighting {
    mat4 lampViewProjection;
    vec4 lampPosition;      // w: range
    vec4 lampColor;         // w: a shadow map texel
    vec4 lampAxis;          // xyz: down the cable, the shade's axis
    vec4 skyDirection;
    vec4 skyColor;
    vec4 ambient;
    vec4 hallMin;
    vec4 hallMax;           // w: how much of the sky reaches under the roof
    ivec4 counts;           // x: flames
    vec4 flamePosition[8];  // w: range
    vec4 flameColor[8];
} lighting;
layout(set = LIGHTING_SET, binding = 1) uniform sampler2DShadow lampShadow;

float toonStep(float x) {
    return x > 0.55 ? 1.0 : x > 0.22 ? 0.62 : x > 0.05 ? 0.3 : 0.0;
}

// 1 under the roof, 0 outside.
float shelter(vec3 p) {
    return all(greaterThan(p, lighting.hallMin.xyz)) && all(lessThan(p, lighting.hallMax.xyz)) ? 1.0 : 0.0;
}

vec3 skyLight(vec3 p, vec3 n) {
    float d = dot(n, lighting.skyDirection.xyz);
    float band = d > 0.62 ? 1.0 : d > 0.12 ? 0.67 : 0.36;
    return (lighting.ambient.rgb + lighting.skyColor.rgb * band) * mix(1.0, lighting.hallMax.w, shelter(p));
}

// How much of the lamp reaches p: 4 filtered taps of its shadow map, nudged off the surface.
float lampVisibility(vec3 p, vec3 n) {
    float distance = length(lighting.lampPosition.xyz - p);
    vec4 clip = lighting.lampViewProjection * vec4(p + n * (0.02 + 0.006 * distance), 1.0);
    if (clip.w <= 0.0) {
        return 0.0;
    }
    vec3 ndc = clip.xyz / clip.w;
    vec2 uv = vec2(0.5 + 0.5 * ndc.x, 0.5 - 0.5 * ndc.y);
    if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0))) || ndc.z > 1.0) {
        return 0.0;
    }
    float depth = 0.5 + 0.5 * ndc.z;
    float t = lighting.lampColor.w;
    return 0.25 * (texture(lampShadow, vec3(uv + vec2(-0.5, -0.5) * t, depth))
                 + texture(lampShadow, vec3(uv + vec2(0.5, -0.5) * t, depth))
                 + texture(lampShadow, vec3(uv + vec2(-0.5, 0.5) * t, depth))
                 + texture(lampShadow, vec3(uv + vec2(0.5, 0.5) * t, depth)));
}

// The lamp's and the flames' light at p, banded like the sun's.
vec3 localLight(vec3 p, vec3 n, bool shadowed) {
    vec3 toLamp = lighting.lampPosition.xyz - p;
    float d = length(toLamp);
    vec3 l = toLamp / max(d, 1e-4);
    float cone = smoothstep(0.34, 0.57, dot(-l, lighting.lampAxis.xyz));   // the shade's 70 degrees, softened
    float r = d / lighting.lampPosition.w;
    vec3 result = vec3(0.0);
    if (cone > 0.0 && dot(n, l) > 0.0) {
        float visible = shadowed ? lampVisibility(p, n) : 1.0;
        result += lighting.lampColor.rgb * toonStep(dot(n, l) / (1.0 + r * r)) * cone * visible;
    }
    for (int i = 0; i < lighting.counts.x && i < 8; ++i) {
        vec3 toFlame = lighting.flamePosition[i].xyz - p;
        float fd = length(toFlame);
        float fr = fd / lighting.flamePosition[i].w;
        float facing = dot(n, toFlame / max(fd, 1e-4));
        result += lighting.flameColor[i].rgb * toonStep(max(facing, 0.0) / (1.0 + 2.0 * fr * fr));
    }
    return result;
}
