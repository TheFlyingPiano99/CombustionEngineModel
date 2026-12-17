#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) flat in vec3 worldNormal;
layout(location = 2) flat in vec4 surfaceColor;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

void main() {
    vec3 n = normalize(worldNormal);
    vec3 view = normalize(camera.eye.xyz - worldPosition);
    float silhouette = dot(n, view) < 0.20 ? 0.42 : 1.0;
    vec3 light = (skyLight(worldPosition, n) + localLight(worldPosition, n, true)) * silhouette;
    pixel = vec4(surfaceColor.rgb * mix(light, vec3(1.0), surfaceColor.a), 1.0);
}
