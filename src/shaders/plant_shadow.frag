#version 450
#extension GL_GOOGLE_include_directive : require
layout(set=0,binding=3) uniform sampler2DArray plantAtlas;
layout(location=2) in vec4 surfaceColor;
layout(location=3) flat in uint buildingID;
layout(location=5) flat in vec3 cardGrid;
#include "plant_samples.glsl"
void main() {
    gl_FragDepth=gl_FragCoord.z;
    // Near and local lights see the actual bark and perforated leaves.
    if(abs(surfaceColor.a+4.125)<.01) return;
    if(abs(surfaceColor.a+4.25)<.01) {
        leafPaint(int(buildingID),surfaceColor.xy,cardGrid);
        return;
    }
    // A light-facing card carries the model's light-space front depth.
    vec2 uv=surfaceColor.xy;
    float lod=clamp(log2(128.*max(length(dFdx(uv)),length(dFdy(uv)))),0.,7.);
    vec4 depth=plantPlane(2,fullLayers+int(round(surfaceColor.z)),uv,lod);
    if(retainedCoverage(depth.a,depth.g,cardGrid.y,uv)<.32) discard;
    float offset=(2.*depth.r/max(depth.a,.001)-1.)*surfaceColor.w;
    gl_FragDepth=clamp(gl_FragCoord.z-offset+.016*surfaceColor.w,0.,1.);
}
