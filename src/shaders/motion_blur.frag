#version 450
// Motion blur with a rolling shutter. The static scene was drawn once; the moving parts were drawn
// at many jittered moments over the frame's exposure span, each layer accumulated separately and weighted by the pixel's
// shutter window (propeller_blur.frag). Like a CMOS sensor read out line by line, each image row sees only its
// own window of the span: the top row was read out first, so its window lies further back in time, and the
// bottom row's is the most recent. Here the weights of all the moments are summed again; the part of that
// total the moving geometry did not cover shows the static scene behind it.
layout(set = 0, binding = 0) uniform sampler2D scene;
layout(set = 0, binding = 1) uniform sampler2D propeller;
layout(set = 0, binding = 2) uniform sampler2D glassLayer;
layout(set = 0, binding = 3) uniform sampler2D sceneDepth;
layout(set = 0, binding = 4) uniform sampler2D internals;
layout(push_constant) uniform Blend {
    uint count;         // propeller sub-frames this frame; 0 with the propeller drawn in the static scene
    float phase;        // sub-frame k > 0 lies (k - 1 + phase) / (count - 1) of the span before now
    float centreTop;    // centre of the top row's exposure window, back from now, as a fraction of the span
    float centreBottom; // the same for the bottom row (equal to centreTop for a global shutter)
    float halfWidth;    // half the base of each row's tent window
    float jitter;       // range of each pixel's random shift of its window, as a fraction of the span
    uint seed;          // new every frame, so the dither averages out over time instead of standing still
    uint hasGlass;
    uint internalCount;
    float internalHalfWidth;
    uint rotorInFront;
} blend;
layout(location = 0) out vec4 pixel;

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

// Depth is affine across a projected plane. Opposing taps cancel its slope,
// leaving an ink edge on the near side and a short contact shade in recesses.
// Run once, before glass and shutter accumulation, not per moving sub-frame.
vec3 inkAndContact(ivec2 p, vec3 base) {
    float z = texelFetch(sceneDepth, p, 0).r;
    if (z >= 1.0) return base;
    ivec2 last = textureSize(sceneDepth, 0) - 1;
    float scale = 1.0 / max(1.0 - z, 0.0001);
    float edge = 0.0, contact = 0.0;
    for (int i = 0; i < 2; ++i) {
        ivec2 d = i == 0 ? ivec2(1,0) : ivec2(0,1);
        float a = texelFetch(sceneDepth, min(p+d,last), 0).r;
        float b = texelFetch(sceneDepth, max(p-d,ivec2(0)), 0).r;
        edge = max(edge, (a + b - 2.0*z)*scale);
        float c = texelFetch(sceneDepth, min(p+4*d,last), 0).r;
        float e = texelFetch(sceneDepth, max(p-4*d,ivec2(0)), 0).r;
        float recess = (2.0*z - c - e)*scale;
        contact += smoothstep(0.004,0.05,recess) * (1.0-smoothstep(0.10,0.32,recess));
    }
    vec3 shaded = base * (1.0 - vec3(0.15,0.17,0.145)*contact);
    return mix(shaded, shaded * vec3(0.32,0.28,0.31), smoothstep(0.004,0.04,edge));
}

// Each layer needs its own total shutter weight. Using the propeller's total
// for the coarser X-ray grid would make solid engine parts look transparent.
vec3 expose(vec3 background, vec4 moving, uint count, float centre, float width) {
    if (moving.a <= 0.0) return background;
    float halfWidth = max(width, 1e-3);
    float spacing = 1.0 / float(count - 1u);
    float total = max(0.0, 1.0 - abs(centre) / halfWidth);
    for (uint k = 1u; k < count; ++k) {
        float time = (float(k - 1u) + blend.phase) * spacing;
        total += max(0.0, 1.0 - abs(time - centre) / halfWidth);
    }
    return (moving.rgb + max(total - moving.a, 0.0) * background) / max(total, moving.a);
}

void main() {
    ivec2 p = ivec2(gl_FragCoord.xy);
    vec3 background = inkAndContact(p, texelFetch(scene, p, 0).rgb);
    if (blend.hasGlass != 0u) {
        vec4 glass = texelFetch(glassLayer, p, 0);
        background = glass.rgb + (1.0 - glass.a) * background;
    }
    vec4 rotor = blend.count > 0u ? texelFetch(propeller, p, 0) : vec4(0.0);
    vec4 parts = blend.internalCount > 0u ? texelFetch(internals, p, 0) : vec4(0.0);
    if (rotor.a <= 0.0 && parts.a <= 0.0) {
        pixel = vec4(background, 1.0);
        return;
    }
    float row = gl_FragCoord.y / float(textureSize(scene, 0).y);   // Vulkan: 0 at the top
    float shift = hash(uvec3(p, blend.seed)) - 0.5;
    float stretch = hash(uvec3(p, blend.seed ^ 0x9e3779b9u));
    float centre = mix(blend.centreTop, blend.centreBottom, row) + shift * blend.jitter;
    float scale = mix(0.8, 1.6, stretch);
    if (blend.rotorInFront != 0u) {
        background = expose(background, parts, blend.internalCount, centre, blend.internalHalfWidth * scale);
        background = expose(background, rotor, blend.count, centre, blend.halfWidth * scale);
    } else {
        background = expose(background, rotor, blend.count, centre, blend.halfWidth * scale);
        background = expose(background, parts, blend.internalCount, centre, blend.internalHalfWidth * scale);
    }
    pixel = vec4(background, 1.0);
}
