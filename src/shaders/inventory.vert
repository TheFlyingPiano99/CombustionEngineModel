#version 450
layout(location = 0) in vec3 position;
layout(location = 1) in vec4 paint;
layout(push_constant) uniform Item {
    mat4 model;
    vec4 placement; // NDC scale, vertical centre, surface (1 dial, -1/-2 chart, -3..-7 book)
    vec4 origin;    // horizontal centre and ring depth
} item;

layout(location = 0) out vec3 toLamp;
layout(location = 1) flat out vec4 material;
layout(location = 2) out vec2 dial;
layout(location = 3) flat out vec2 shadowOffset;

void main() {
    const vec3 lamp = vec3(-1.6, 2.4, 4.0);
    vec3 viewPosition = (item.model * vec4(position, 1)).xyz;
    bool paper = item.placement.w < 0;
    toLamp = lamp - viewPosition * (paper ? 3.125 : 1);
    material = paper ? vec4(0,0,0,item.placement.w) : paint;
    dial = paper ? (paint.rb * 256.0 + paint.ga) / 257.0 : position.xy;
    // Orthographic inspection camera, +Z towards the eye, reversed depth.
    vec2 p = viewPosition.xy * item.placement.xy;
    gl_Position = vec4(p.x + item.origin.x, -p.y - item.placement.z,
                       .35 + item.origin.y + .21 * viewPosition.z, 1);
    // Project the pivot onto the card from the inspection lamp.
    vec3 localLight = transpose(mat3(item.model)) * lamp;
    shadowOffset = item.placement.w > 0
        ? -.085 * localLight.xy / max(.2, localLight.z - .085) : vec2(0);
}
