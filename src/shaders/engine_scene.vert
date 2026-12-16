#version 450
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec4 material;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
layout(location = 0) out vec3 worldPosition;
layout(location = 1) flat out vec3 worldNormal;
layout(location = 2) flat out vec4 surfaceColor;

void main() {
    vec4 clip = camera.viewProjection * vec4(position, 1.0);
    gl_Position = vec4(clip.x, -clip.y, (clip.z + clip.w) * 0.5, clip.w);
    worldPosition = position;
    worldNormal = normal;
    surfaceColor = material;
}
