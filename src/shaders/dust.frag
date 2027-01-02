#version 450
#extension GL_GOOGLE_include_directive : require
// Translucent dust specks, smoke and flames: softly toon-lit, their opacity in the material's alpha.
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
    if (outsideWindow(worldPosition,camera.eye.xyz)) discard;
    vec3 n = normalize(worldNormal);
    pixel = vec4(translucentPaint(worldPosition, n, surfaceColor.rgb),
                 surfaceColor.a*(1.-windowFade(worldPosition,camera.eye.xyz)));
}
