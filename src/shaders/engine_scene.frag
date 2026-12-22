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
// 4 x 4 tiled atlas, four 8-bit cover codes per word.
layout(std430, set=0, binding=2) readonly buffer MapAtlas { uint cells[]; } atlas;

void main() {
    vec3 n = normalize(worldNormal);
    vec4 paint = surfaceColor;
    if (surfaceColor.a < -7.5) {
        ivec2 c = ivec2(floor(mod(surfaceColor.xy, 4.0)*512.0)) & 2047;
        int i = ((c.y/512)*4+c.x/512)*262144 + (c.y%512)*512 + c.x%512;
        uint cover = (atlas.cells[i/4] >> (8*(i%4))) & 255u;
        if (cover == 3u && max(abs(worldPosition.x),abs(worldPosition.y)) > 1055.0) {
            pixel = vec4(canal(worldPosition,camera.eye.w),1);
            return;
        }
        float tone = surfaceColor.z;
        vec3 base = vec3(.24,.46,.20) + tone*vec3(.25,-.07,.12);
        if (cover==1u) base=vec3(.42,.60,.23);
        if (cover==2u) base=vec3(.13,.34,.17);
        paint = vec4(base,0);
    }
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, paint, true), 1.0);
}
