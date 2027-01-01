#version 450
#extension GL_GOOGLE_include_directive : require
#include "lighting.glsl"

layout(location=0) out vec4 result;

void main() {
    vec2 ndc=2.*gl_FragCoord.xy*lighting.pixelSize-1.;
    vec3 ray=lighting.lightForward.xyz+ndc.x*lighting.lightRight.xyz*lighting.lightRight.w
                                      +ndc.y*lighting.lightDown.xyz*lighting.lightDown.w;
    vec3 p=lighting.lightEye.xyz+100.*ray;
#ifdef BRUTE_FORCE
    // Walk every source independently of all slab masks and early-depth bounds.
    vec3 n=-lighting.lightForward.xyz;
    vec3 sum=vec3(0);
    for(uint i=0u;i<lighting.lightGrid.w;++i) {
        uvec4 profile=lightProfile(i);
        if(profile.w==0xffffffffu) sum+=workshopLight(p,n,true);
        else if(profile.w==0xfffffffeu) {
            vec3 delta=lightBounds(i).xyz-p;
            float d=length(delta), r=5.*d/lightBounds(i).w;
            sum+=uintBitsToFloat(profile.xyz)*toonStep(max(0.,dot(n,delta)/max(d,1e-4))/(1.+2.*r*r));
        } else {
            int rig=int(profile.w>>3u);
            if(rigs[rig].lantern!=0) sum+=lanternLight(rig,p,n);
            else sum+=spotLight(rig,int(profile.w&7u),p,n);
        }
    }
    result=vec4(sum,1);
#else
    result=vec4(localLight(p,-lighting.lightForward.xyz,true),1.);
#endif
}
