#version 450
#extension GL_GOOGLE_include_directive : require
#include "lighting.glsl"

layout(location=0) out vec4 result;

#ifdef CHECK_RECEIVERS
layout(push_constant) uniform Fixture { uint receiver; };
const uint profiles=0,opaque=1,glass=2,smoke=3,character=4,propeller=5,water=6,cloud=7;
const uint seams=8,denied=9,sunOnly=10,moonOnly=11;
#endif

void main() {
    vec2 ndc=2.*gl_FragCoord.xy*lighting.pixelSize-1.;
    vec3 ray=lighting.lightForward.xyz+ndc.x*lighting.lightRight.xyz*lighting.lightRight.w
                                      +ndc.y*lighting.lightDown.xyz*lighting.lightDown.w;
    vec3 p=lighting.lightEye.xyz+100.*ray;
    vec3 n=-lighting.lightForward.xyz;
#ifndef CHECK_RECEIVERS
    result=vec4(localLight(p,n,true),1.);
#else
    // Hold pigment, normals and facing fixed. Only local illumination
    // contributes, apart from the constant fill on glass and smoke.
    vec3 paint=receiver==smoke ? vec3(.4,.6,.8) : vec3(.75,.5,.25);
    if(receiver==seams || receiver==denied) {
        // Each pair approaches a cube seam from opposite sides. The test
        // projections land on the outermost edge of the selected atlas tile.
        int face=int(gl_FragCoord.x)%6;
        int axis=face/2;
        vec3 direction=vec3(0.);
        direction[axis]=(face%2==0 ? 1. : -1.);
        direction[(axis+1)%3]=.999;
        direction=normalize(direction);
        vec3 contribution=lanternLight(0,direction,-direction);
        vec3 rejected=lanternLight(0,direction,direction)+lanternLight(0,direction*5.,-direction);
        vec3 cone=spotLight(1,0,vec3(0,0,1),vec3(0,0,-1));
        result=vec4(contribution.r,cone.g,length(rejected),1);
        return;
    }
    if(receiver==sunOnly || receiver==moonOnly) {
        const vec3 up=vec3(0,0,1);
        float lit=shadowVisibility(vec3(-.6,0,0),up,0.);
        float dark=shadowVisibility(vec3(.6,0,0),up,0.);
        result=vec4(lit,dark,cloudTransmission(vec3(0)),1);
        return;
    }
    if(receiver==cloud) {
        // A world-grid sample at the origin has no interpolation error.
#ifdef BRUTE_FORCE
        result=vec4(traceCloudTransmission(vec3(0)),0,0,1);
#else
        vec2 residual=lighting.lightGrid.w==0u ? vec2(localLight(p,n,true).r,vehicleLight(p,n).r) : vec2(0);
        result=vec4(cloudTransmission(vec3(0)),residual,1);
#endif
        return;
    }
#ifdef BRUTE_FORCE
    // Walk every source independently of all slab masks and early-depth bounds.
    vec3 sum=vec3(0);
    for(uint i=0u;i<lighting.lightGrid.w;++i) {
        uvec4 profile=lightProfile(i);
        if(receiver==water && profile.w>=0xfffffffeu) continue;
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
    if(receiver==water) sum*=.16;
    else if(receiver==glass || receiver==smoke) sum=paint*(.45*sum+.55);
    else if(receiver!=profiles) sum*=paint;
#else
    vec3 sum;
    if(receiver==opaque || receiver==propeller)
        sum=paintedSurface(p,n,lighting.lightEye.xyz,vec4(paint,0),receiver==opaque);
    else if(receiver==glass || receiver==smoke) sum=translucentPaint(p,n,paint);
    else if(receiver==character) sum=characterLocalLight(p,n,paint);
    else if(receiver==water) sum=waterVehicleLight(p,n);
    else sum=localLight(p,n,true);
#endif
    result=vec4(sum,1);
#endif
}
