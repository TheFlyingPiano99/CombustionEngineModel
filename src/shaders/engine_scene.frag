#version 450
layout(location = 0) in vec3 worldPosition;
layout(location = 1) flat in vec3 worldNormal;
layout(location = 2) flat in vec4 surfaceColor;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
layout(location = 0) out vec4 pixel;

void main() {
    vec3 n = normalize(worldNormal);
    vec3 view = normalize(camera.eye.xyz - worldPosition);
    float light = dot(n, normalize(vec3(0.35, -0.55, 0.8)));
    float band = light > 0.62 ? 1.0 : light > 0.12 ? 0.67 : 0.36;
    float silhouette = dot(n, view) < 0.20 ? 0.42 : 1.0;
    pixel = vec4(surfaceColor.rgb * mix(band * silhouette, 1.0, surfaceColor.a), 1.0);
}
