#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

void main() {
    vec3 n = normalize(worldNormal);
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, surfaceColor, true), 1.0);
}
