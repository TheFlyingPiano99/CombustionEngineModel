#version 450
// Motion blur with a rolling shutter. The static scene was drawn once; the moving parts were drawn
// at many jittered moments over the frame's exposure span, each added into one image weighted by the pixel's
// shutter window (propeller_blur.frag). Like a CMOS sensor read out line by line, each image row sees only its
// own window of the span: the top row was read out first, so its window lies further back in time, and the
// bottom row's is the most recent. Here the weights of all the moments are summed again; the part of that
// total the moving geometry did not cover shows the static scene behind it.
layout(set = 0, binding = 0) uniform sampler2D scene;
layout(set = 0, binding = 1) uniform sampler2D propeller;
layout(set = 0, binding = 2) uniform sampler2D glassLayer;
layout(push_constant) uniform Blend {
    uint count;         // propeller sub-frames this frame; 0 with the propeller drawn in the static scene
    float phase;        // sub-frame k > 0 lies (k - 1 + phase) / (count - 1) of the span before now
    float centreTop;    // centre of the top row's exposure window, back from now, as a fraction of the span
    float centreBottom; // the same for the bottom row (equal to centreTop for a global shutter)
    float halfWidth;    // half the base of each row's tent window
    float jitter;       // range of each pixel's random shift of its window, as a fraction of the span
    uint seed;          // new every frame, so the dither averages out over time instead of standing still
    uint hasGlass;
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

void main() {
    ivec2 p = ivec2(gl_FragCoord.xy);
    vec3 background = texelFetch(scene, p, 0).rgb;
    if (blend.hasGlass != 0u) {
        vec4 glass = texelFetch(glassLayer, p, 0);
        background = glass.rgb + (1.0 - glass.a) * background;
    }
    if (blend.count < 2u) {
        pixel = vec4(background, 1.0);
        return;
    }
    vec4 moving = texelFetch(propeller, p, 0);
    if (moving.a <= 0.0) {
        pixel = vec4(background, 1.0);
        return;
    }
    float row = gl_FragCoord.y / float(textureSize(scene, 0).y);   // Vulkan: 0 at the top
    float shift = hash(uvec3(p, blend.seed)) - 0.5;
    float stretch = hash(uvec3(p, blend.seed ^ 0x9e3779b9u));
    float centre = mix(blend.centreTop, blend.centreBottom, row) + shift * blend.jitter;
    float halfWidth = max(blend.halfWidth * mix(0.8, 1.6, stretch), 1e-3);
    float spacing = 1.0 / float(blend.count - 1u);
    float total = max(0.0, 1.0 - abs(centre) / halfWidth);
    for (uint k = 1u; k < blend.count; ++k) {
        float time = (float(k - 1u) + blend.phase) * spacing;
        total += max(0.0, 1.0 - abs(time - centre) / halfWidth);
    }
    vec3 color = (moving.rgb + max(total - moving.a, 0.0) * background) / max(total, moving.a);
    pixel = vec4(color, 1.0);
}
