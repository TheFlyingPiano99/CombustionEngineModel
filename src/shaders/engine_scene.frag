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
layout(set=0,binding=3) uniform sampler2D treeCard;
// 4 x 4 atlas. Each MapTile slot has 65536 cover words followed by
// 128x128 transport bins, scale, packed line segments and bin references.
layout(std430, set=0, binding=2) readonly buffer MapAtlas { uint cells[]; } atlas;

vec2 endpoint(uint packedPoint) {
    return (vec2(packedPoint&65535u,packedPoint>>16)-32768.)/16.;
}

// Evaluate the actual centerlines on the elevation mesh. This keeps painted
// lines and track beds flush with slopes without extra geometry or z fighting.
vec3 transportation(uint start, vec2 p, bool water, vec3 base, float footprint) {
    uvec2 bin=uvec2(p*.25);
    uint range=atlas.cells[start+bin.y*128u+bin.x];
    if (range==0u) return base;
    float scale=uintBitsToFloat(atlas.cells[start+16384u]);
    float edge=1e6, lateral=0., along=0., width=0.;
    uint best=0u, bestPriority=0u;
    for (uint j=0u; j<(range&255u); ++j) {
        uint s=start+atlas.cells[start+(range>>8)+j];
        uint flags=atlas.cells[s+2];
        if (water && (flags&512u)==0u) continue;
        vec2 a=endpoint(atlas.cells[s]), d=endpoint(atlas.cells[s+1])-a;
        float t=clamp(dot(p-a,d)/max(dot(d,d),.0001),0.,1.);
        float dist=length(p-a-t*d)*scale;
        float halfWidth=.5*float(flags&255u);
        float margin=dist-halfWidth;
        // Bridges cross above ordinary routes; preserve tracks at crossings.
        if (margin>.95) continue;
        // A solid surface always wins over a neighboring antialias fringe.
        uint priority=(flags&768u)+(margin<=0. ? 1024u : 0u);
        if (priority<bestPriority || (priority==bestPriority && margin>=edge)) continue;
        bestPriority=priority;
        best=flags;
        width=halfWidth;
        lateral=dist;
        edge=margin;
        along=t*length(d)*scale+float(flags>>16)/256.;
    }
    if (best==0u) return base;
    float aa=clamp(footprint*.55,.035,.94);
    float detail=1.-smoothstep(.2,1.4,footprint);
    vec3 paint;
    if ((best&256u)!=0u) {
        paint=vec3(.29,.24,.20);
        float sleeper=1.-smoothstep(.10,.10+aa,abs(mod(along+.375,.75)-.375));
        paint=mix(paint,vec3(.16,.10,.07),detail*sleeper*(1.-smoothstep(1.2,1.4,lateral)));
        float rail=1.-smoothstep(.067,.067+aa,abs(lateral-.72));
        paint=mix(paint,vec3(.77,.74,.66),detail*rail);
    } else {
        paint=width>=3.5 ? vec3(.24,.25,.26) : vec3(.37,.35,.32);
        if (width>=3.5) {
            float stripe=step(3.,mod(along,6.))*(1.-smoothstep(.08,.08+aa,lateral));
            paint=mix(paint,vec3(.94,.83,.56),detail*stripe);
        }
    }
    vec3 rim=(best&512u)!=0u ? vec3(.74,.69,.59) : vec3(.48,.43,.35);
    paint=mix(paint,rim,smoothstep(-.30-aa,-.30+aa,edge));
    return mix(paint,base,smoothstep(-aa,aa,edge));
}

void main() {
    if (outsideWindow(worldPosition,camera.eye.xyz)) discard;
    vec3 n = normalize(worldNormal);
    vec4 paint = surfaceColor;
    if (surfaceColor.a < -6.5 && surfaceColor.a > -7.5) {
        vec4 leaf=texture(treeCard,clamp(surfaceColor.xy,vec2(.004),vec2(.996)));
        if (leaf.a<.36) discard;
        paint=vec4(leaf.rgb*surfaceColor.z,0);
    }
    if (surfaceColor.a < -7.5) {
        ivec2 c = ivec2(floor(mod(surfaceColor.xy, 4.0)*512.0)) & 2047;
        uint slot=uint((c.y/512)*4+c.x/512)*262144u;
        uint i=uint((c.y%512)*512+c.x%512);
        uint cover = (atlas.cells[slot+i/4u] >> (8u*(i%4u))) & 255u;
        float footprint=length(fwidth(worldPosition.xy))/lighting.skyColor.w;
        float tone = surfaceColor.z;
        vec3 base = vec3(.24,.46,.20) + tone*vec3(.25,-.07,.12);
        if (cover==1u) base=vec3(.42,.60,.23);
        if (cover==2u) base=vec3(.13,.34,.17);
        if (lighting.counts.y==0 || max(abs(worldPosition.x),abs(worldPosition.y)) > 300.*lighting.skyColor.w) {
            bool water=cover==3u;
            if (water) base=canal(worldPosition,camera.eye.w);
            base=transportation(slot+65536u,fract(surfaceColor.xy)*512.,water,base,footprint);
            if (water) {
                pixel=vec4(base,1);
                return;
            }
        }
        paint = vec4(base,0);
    }
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, paint, true), 1.0);
}
