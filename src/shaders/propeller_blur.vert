#version 450
// One motion-blur sub-frame of the propeller: its angle-zero mesh, turned and placed by that moment's transform.
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec4 material;
layout(push_constant) uniform Shot {
    mat4 viewProjection;
    vec4 eye;
    uint index;         // the sub-frame
    float centreTop;
    float centreBottom;
    float halfWidth;
    float jitter;
    uint seed;
} shot;
struct Moment {
    mat4 model;
    vec4 time;          // x: how far back from now, as a fraction of the shutter span
};
layout(std430, set = 0, binding = 0) readonly buffer Moments {
    Moment moments[];
};
// The depth pre-pass and the colour pass must agree exactly for their EQUAL depth test.
invariant gl_Position;
layout(location = 0) out vec3 worldPosition;
layout(location = 1) flat out vec3 worldNormal;
layout(location = 2) flat out vec4 surfaceColor;
layout(location = 3) flat out float time;

void main() {
    mat4 model = moments[shot.index].model;
    vec4 world = model * vec4(position, 1.0);
    vec4 clip = shot.viewProjection * world;
    gl_Position = vec4(clip.x, -clip.y, (clip.z + clip.w) * 0.5, clip.w);
    worldPosition = world.xyz;
    worldNormal = mat3(model) * normal;
    surfaceColor = material;
    time = moments[shot.index].time.x;
}
