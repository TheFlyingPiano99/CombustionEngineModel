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
vec3 transportation(uint start, vec2 p, vec3 base, float footprint) {
    uvec2 bin=uvec2(p*.25);
    uint range=atlas.cells[start+bin.y*128u+bin.x];
    if (range==0u) return base;
    float scale=uintBitsToFloat(atlas.cells[start+16384u]);
    float edge=1e6, lateral=0., along=0., width=0.;
    uint best=0u, bestPriority=0u;
    for (uint j=0u; j<(range&255u); ++j) {
        uint s=start+atlas.cells[start+(range>>8)+j];
        uint flags=atlas.cells[s+2];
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

uint mapCell(ivec2 c) {
    c &= 2047;
    uint slot=uint((c.y/512)*4+c.x/512)*262144u;
    uint i=uint((c.y%512)*512+c.x%512);
    return (atlas.cells[slot+i/4u] >> (8u*(i%4u))) & 255u;
}

float shore(vec2 uv) {
    vec2 p=uv*512.-.5;
    ivec2 c=ivec2(floor(p));
    vec2 f=fract(p);
    vec4 d=vec4(uvec4(mapCell(c),mapCell(c+ivec2(1,0)),mapCell(c+ivec2(0,1)),mapCell(c+1))>>2u);
    return mix(mix(d.x,d.y,f.x),mix(d.z,d.w,f.x),f.y)-31.5;
}

vec4 facade(vec3 data) {
    vec2 bay=abs(fract(data.xy)-.5);
    vec2 aa=clamp(fwidth(data.xy),.005,.35);
    float visibility=1.-smoothstep(.2,.35,max(aa.x,aa.y));
    vec3 wall=mix(vec3(.48,.33,.24),vec3(.86,.80,.66),data.z);
    vec2 halfPane=vec2(.24+.075*data.z,.29);
    vec2 opening=1.-smoothstep(halfPane-aa,halfPane+aa,bay);
    float mask=visibility*opening.x*opening.y*step(0.,data.y);
    float frame=1.-smoothstep(.0,.032+aa.x,min(bay.x,abs(bay.y-.12)));
    float room=fract(sin(dot(floor(data.xy),vec2(17.31,41.71))+data.z*71.)*4375.);
    float lit=step(.73,room)*(1.-smoothstep(-.16,.06,lighting.skyDirection.z));
    vec3 glass=mix(vec3(.08,.16,.21)+room*.09,vec3(1.,.60,.23),lit);
    return vec4(mix(wall,mix(glass,wall*.47,frame),mask),mask*lit*(1.-frame)*.72);
}

void main() {
    if (outsideWindow(worldPosition,camera.eye.xyz)) discard;
    vec3 n = normalize(worldNormal);
    vec4 paint = surfaceColor;
    if(surfaceColor.a < -5.5 && surfaceColor.a > -6.5) paint=facade(surfaceColor.xyz);
    if (surfaceColor.a < -6.5 && surfaceColor.a > -7.5) {
        vec4 leaf=texture(treeCard,clamp(surfaceColor.xy,vec2(.004),vec2(.996)));
        if (leaf.a<.36) discard;
        paint=vec4(leaf.rgb*surfaceColor.z,0);
    }
    if (surfaceColor.a < -7.5) {
        ivec2 c = ivec2(floor(mod(surfaceColor.xy, 4.0)*512.0)) & 2047;
        uint slot=uint((c.y/512)*4+c.x/512)*262144u;
        uint cover=mapCell(c)&3u;
        float distanceToBank=shore(surfaceColor.xy);
        float aa=clamp(.65*fwidth(distanceToBank),.25,12.);
        float footprint=length(fwidth(worldPosition.xy))/lighting.skyColor.w;
        float tone = surfaceColor.z;
        vec3 base = vec3(.24,.46,.20) + tone*vec3(.25,-.07,.12);
        if (cover==1u) base=vec3(.42,.60,.23);
        if (cover==2u) base=vec3(.13,.34,.17);
        vec2 local = worldPosition.xy/lighting.skyColor.w;
        float extent = max(abs(local.x),abs(local.y));
        float apron = float(lighting.counts.z);
        float quay = lighting.hallMax.x/lighting.skyColor.w + 2.;
        // Leave the physical wave patch visible on mapped water only.
        // Reserve a small landing for the launch even on coarse shore pixels.
        bool wake=apron>0. && local.x>=quay && extent<float(lighting.counts.w);
        if (wake && (distanceToBank>=0. || extent<apron)) discard;
        if (lighting.counts.y==0 || extent > (apron>0. ? apron : 300.)) {
            if (!wake && distanceToBank>=aa) {
                pixel=vec4(waterNormal(worldPosition).xy,rainRings(local),-1.);
                return;
            }
            base=transportation(slot+65536u,fract(surfaceColor.xy)*512.,base,footprint);
            if(!wake && distanceToBank > -aa) {
                vec3 bank=paintedSurface(worldPosition,n,camera.eye.xyz,vec4(base,0.),true);
                vec3 wet=waterLight(normalize(worldPosition-camera.eye.xyz),waterNormal(worldPosition),0.,vec4(0));
                pixel=vec4(mix(bank,wet,smoothstep(-aa,aa,distanceToBank)),1.);
                return;
            }
        }
        paint = vec4(base,0);
    }
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, paint, true), 1.0);
}
