#version 450
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec2 uv;
layout(push_constant) uniform Material {
    mat4 viewProjection;
    vec4 eye;
    vec4 baseColor;
    vec4 shade;     // rgb: shade colour, a: shading toony
    vec4 emissive;  // rgb: emissive colour, a: shading shift
} material;
layout(location = 0) out vec3 worldPosition;
layout(location = 1) out vec3 worldNormal;
layout(location = 2) out vec2 texcoord;

void main() {
    vec3 local=material.eye.w<0. ? position-material.eye.xyz : position;
    vec4 clip = material.viewProjection * vec4(local, 1.0);
    gl_Position = vec4(clip.x, -clip.y, clip.z, clip.w);
    worldPosition = position;
    worldNormal = normal;
    texcoord = uv;
}
