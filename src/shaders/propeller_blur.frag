#version 450
#extension GL_GOOGLE_include_directive : require
// One propeller sub-frame, added into the accumulation image: the toon-shaded colour times this pixel's
// shutter weight for the sub-frame's moment, and the weight itself in alpha. motion_blur.frag lays the sum
// over the static scene. Where the static scene is nearer, the propeller is hidden.
layout(location = 0) in vec3 worldPosition;
layout(location = 1) flat in vec3 worldNormal;
layout(location = 2) flat in vec4 surfaceColor;
layout(location = 3) flat in float time;
layout(push_constant) uniform Shot {
    mat4 viewProjection;
    vec4 eye;
    uint index;
    float centreTop;
    float centreBottom;
    float halfWidth;
    float jitter;
    uint seed;
    uint partCount;
    uint hasGlass;
} shot;
layout(set = 0, binding = 1) uniform sampler2D sceneDepth;
layout(set = 0, binding = 2) uniform sampler2D glassLayer;
layout(set = 0, binding = 3) uniform sampler2D glassDepth;
#define LIGHTING_SET 1
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;
layout(early_fragment_tests) in;

// The rolling shutter's exposure window of this pixel (shared with motion_blur.frag): the window's centre
// slides from the top row to the bottom row, and every pixel shifts and stretches it at random, a new pattern
// every frame, which dissolves the discrete sub-frames into fine grain.
float hash(uvec3 v) {
    v = v * 1664525u + 1013904223u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    v ^= v >> 16u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    return float(v.x & 0x00ffffffu) / 16777216.0;
}

void main() {
    ivec2 p = ivec2(gl_FragCoord.xy);
    if (gl_FragCoord.z >= texelFetch(sceneDepth, p, 0).r) {
        discard;
    }
    float row = gl_FragCoord.y / float(textureSize(sceneDepth, 0).y);   // Vulkan: 0 at the top
    float shift = hash(uvec3(p, shot.seed)) - 0.5;
    float stretch = hash(uvec3(p, shot.seed ^ 0x9e3779b9u));
    float centre = mix(shot.centreTop, shot.centreBottom, row) + shift * shot.jitter;
    float halfWidth = max(shot.halfWidth * mix(0.8, 1.6, stretch), 1e-3);
    float weight = max(0.0, 1.0 - abs(time - centre) / halfWidth);
    if (weight <= 0.0) {
        discard;
    }
    // The same toon shading as engine_scene.frag.
    vec3 n = normalize(worldNormal);
    vec3 view = normalize(shot.eye.xyz - worldPosition);
    float silhouette = dot(n, view) < 0.20 ? 0.42 : 1.0;
    vec3 light = (skyLight(worldPosition, n) + localLight(worldPosition, n, false)) * silhouette;
    vec3 color = surfaceColor.rgb * mix(light, vec3(1.0), surfaceColor.a);
    // Use the nearest visible glass depth for the faint, blended layer. Foreground movers stay untinted.
    if (shot.hasGlass != 0u && gl_FragCoord.z > texelFetch(glassDepth, p, 0).r) {
        vec4 glass = texelFetch(glassLayer, p, 0);
        color = glass.rgb + (1.0 - glass.a) * color;
    }
    pixel = vec4(color * weight, weight);
}
