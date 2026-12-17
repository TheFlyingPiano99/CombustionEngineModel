#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) flat in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

void main() {
    vec3 n = normalize(worldNormal);
    vec3 view = normalize(camera.eye.xyz - worldPosition);
    float emissivity = max(surfaceColor.a, 0.0);
    // Keep only grazing casing faces. Discarded faces write neither colour nor depth.
    if (surfaceColor.a < 0.0 && abs(dot(n, view)) > 0.26) {
        discard;
    }
    float silhouette = dot(n, view) < 0.20 ? 0.42 : 1.0;
    vec3 light = (skyLight(worldPosition, n) + localLight(worldPosition, n, true)) * silhouette;
    pixel = vec4(surfaceColor.rgb * mix(light, vec3(1.0), emissivity), 1.0);
}
