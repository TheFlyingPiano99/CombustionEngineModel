#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(set = 1, binding = 0) uniform sampler2D sceneColor;
layout(set = 1, binding = 3) uniform sampler2D sceneDepth;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#define MAPPED_WATER
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

void main() {
    if (outsideWindow(worldPosition,camera.eye.xyz)) discard;
    float visibility=1.-windowFade(worldPosition,camera.eye.xyz);
    float opaqueDepth = texelFetch(sceneDepth, ivec2(gl_FragCoord.xy), 0).r;
    if (gl_FragCoord.z >= opaqueDepth) discard;
    if (surfaceColor.a < -3.5) {
        float bank=shore(worldNormal.xy);
        vec2 delta=worldPosition.xy/lighting.skyColor.w-.5*(lighting.wakeBounds.xy+lighting.wakeBounds.zw);
        if (bank<0. || length(delta)>=.5*(lighting.wakeBounds.z-lighting.wakeBounds.x)) discard;
        float depth=localDepth(worldNormal.z,bank);
        vec3 n=waterNormal(worldPosition,depth);
        float foam=rainRings(worldPosition.xy/lighting.skyColor.w);
        if(surfaceColor.a < -4.5) {
            float flow=length(surfaceColor.gb);
            // Reflect off the computed wake, not a velocity proxy. The
            // analytic normal already includes the incident wind waves.
            vec3 p=vec3(worldPosition.xy/lighting.skyColor.w,surfaceColor.r);
            vec3 face=cross(dFdx(p),dFdy(p));
            vec2 slope=face.xy*sign(face.z)/max(abs(face.z),1e-8);
            n=normalize(vec3(n.xy/n.z+clamp(slope,vec2(-1.),vec2(1.)),1.));
            foam+=smoothstep(.27,.65,flow)*smoothstep(.018,.056,surfaceColor.r+.035*flow);
        }
        vec3 incident=normalize(worldPosition-camera.eye.xyz);
        vec4 dir=camera.viewProjection*vec4(reflect(incident,n),0.);
        float z=1./gl_FragCoord.w;
        vec4 hit=traceWater(sceneColor,sceneDepth,z/lighting.skyColor.w,vec3(dir.x,-dir.y,dir.w),
                            camera.eye.w/lighting.skyColor.w);
        vec3 paint=waterLight(incident,n,foam,hit,depthTint(depth));
        paint+=.16*truckLight(worldPosition,n);
        float dz=opaqueDepth-gl_FragCoord.z;
        float path=length(worldPosition-camera.eye.xyz)*dz/max(.000001,camera.eye.w/z-dz);
        // Suspended silt: a little transmission just at the surface, then
        // rapid extinction. The long grazing path hides deeper objects.
        float transmission = opaqueDepth < 1.0 ? .43*exp(-1.32*path) : 0.0;
        pixel = vec4(paint, visibility*(1.0-transmission));
        return;
    }
    vec3 n = normalize(worldNormal);
    vec3 light = skyLight(worldPosition, n) + localLight(worldPosition, n, false);
    pixel = vec4(surfaceColor.rgb * mix(light, vec3(1.0), 0.55), surfaceColor.a*visibility);
}
