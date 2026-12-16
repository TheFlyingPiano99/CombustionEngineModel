#version 450
// Translucent dust specks: softly toon-lit, their opacity in the material's alpha.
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
    float light = dot(n, normalize(vec3(0.35, -0.55, 0.8)));
    float band = light > 0.62 ? 1.0 : light > 0.12 ? 0.67 : 0.36;
    pixel = vec4(surfaceColor.rgb * mix(band, 1.0, 0.55), surfaceColor.a);
}
