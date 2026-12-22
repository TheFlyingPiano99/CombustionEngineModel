#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(set = 1, binding = 3) uniform sampler2D sceneDepth;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

void main() {
    if (outsideWindow(worldPosition,camera.eye.xyz)) discard;
    float opaqueDepth = texelFetch(sceneDepth, ivec2(gl_FragCoord.xy), 0).r;
    if (gl_FragCoord.z >= opaqueDepth) discard;
    if (surfaceColor.a < -3.5) {
        vec3 paint = canal(worldPosition, camera.eye.w);
        if (surfaceColor.a < -4.5) {
            float h = surfaceColor.r;
            float flow = length(surfaceColor.gb);
            // Incoming swell colours broad bands; reserve scum and white
            // streaks for faster disturbed water around the bow and screw.
            float froth = smoothstep(.27,.65,flow) * smoothstep(.018,.056,h+.035*flow);
            paint *= 1.0 - .15*smoothstep(.012,.042,-h);
            paint = mix(paint, vec3(.38,.72,.68), .29*smoothstep(.018,.045,h));
            paint = mix(paint, vec3(.85,.94,.83), froth);
        }
        // The camera uses a 0.1-unit near plane. Perspective depth is
        // linear in reciprocal view distance. Reconstruct the path from
        // this fragment to the first opaque surface along the same ray.
        float dz = opaqueDepth - gl_FragCoord.z;
        float path = length(worldPosition-camera.eye.xyz) * dz /
                     max(.000001, .1*gl_FragCoord.w - dz);
        // Suspended silt: a little transmission just at the surface, then
        // rapid extinction. The long grazing path hides deeper objects.
        float transmission = opaqueDepth < 1.0 ? .43*exp(-1.32*path) : 0.0;
        pixel = vec4(paint, 1.0-transmission);
        return;
    }
    vec3 n = normalize(worldNormal);
    vec3 light = skyLight(worldPosition, n) + localLight(worldPosition, n, false);
    pixel = vec4(surfaceColor.rgb * mix(light, vec3(1.0), 0.55), surfaceColor.a);
}
