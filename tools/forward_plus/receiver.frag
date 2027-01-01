#version 450
#extension GL_GOOGLE_include_directive : require
#include "lighting.glsl"

layout(location=0) out vec4 result;

void main() {
    vec2 ndc=2.*gl_FragCoord.xy*lighting.pixelSize-1.;
    vec3 ray=lighting.lightForward.xyz+ndc.x*lighting.lightRight.xyz*lighting.lightRight.w
                                      +ndc.y*lighting.lightDown.xyz*lighting.lightDown.w;
    vec3 p=lighting.lightEye.xyz+100.*ray;
    result=vec4(localLight(p,-lighting.lightForward.xyz,true),1.);
}
