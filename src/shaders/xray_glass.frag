#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) flat in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(set = 1, binding = 3) uniform sampler2D sceneDepth;
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

void main() {
    if (gl_FragCoord.z >= texelFetch(sceneDepth, ivec2(gl_FragCoord.xy), 0).r) {
        discard;
    }
    vec3 n = normalize(worldNormal);
    vec3 light = skyLight(worldPosition, n) + localLight(worldPosition, n, false);
    pixel = vec4(surfaceColor.rgb * mix(light, vec3(1.0), 0.55), surfaceColor.a);
}
