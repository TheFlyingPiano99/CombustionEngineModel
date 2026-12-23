#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#define MAPPED_WATER
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;
layout(set=0,binding=3) uniform sampler2D treeCard;
// Each MapTile slot has 65536 cover words followed by
// 128x128 bins, scale, pavement offset, segments, references and optional mask.

vec2 endpoint(uint packedPoint) {
    return (vec2(packedPoint&65535u,packedPoint>>16)-32768.)/16.;
}

// Five-by-seven stencil rows for 0-9, A-Z, packed four then three per pair.
const uvec2 glyphs[36]=uvec2[36](
    uvec2(0xace2eu,0x3a39u), uvec2(0x21184u,0x3884u), uvec2(0x1062eu,0x7d04u),
    uvec2(0x7043eu,0x7821u), uvec2(0x928c2u,0x85fu), uvec2(0xf421fu,0x7821u),
    uvec2(0xf420eu,0x3a31u), uvec2(0x2083fu,0x2108u), uvec2(0x7462eu,0x3a31u),
    uvec2(0x7c62eu,0x3821u), uvec2(0xfc62eu,0x4631u), uvec2(0xf463eu,0x7a31u),
    uvec2(0x8420fu,0x3e10u), uvec2(0x8c63eu,0x7a31u), uvec2(0xf421fu,0x7e10u),
    uvec2(0xf421fu,0x4210u), uvec2(0xbc20fu,0x3e31u), uvec2(0xfc631u,0x4631u),
    uvec2(0x2108eu,0x3884u), uvec2(0x10847u,0x3242u), uvec2(0xc5251u,0x4654u),
    uvec2(0x84210u,0x7e10u), uvec2(0xad771u,0x4631u), uvec2(0x9d731u,0x4631u),
    uvec2(0x8c62eu,0x3a31u), uvec2(0xf463eu,0x4210u), uvec2(0x8c62eu,0x3655u),
    uvec2(0xf463eu,0x4654u), uvec2(0x7420fu,0x7821u), uvec2(0x2109fu,0x1084u),
    uvec2(0x8c631u,0x3a31u), uvec2(0x8c631u,0x1151u), uvec2(0xac631u,0x2ab5u),
    uvec2(0x22a31u,0x462au), uvec2(0x22a31u,0x1084u), uvec2(0x2083fu,0x7e08u));

float stencil(uint code,vec2 uv) {
    if(code==0u || code>36u || any(greaterThanEqual(abs(uv),vec2(.5)))) return 0.;
    ivec2 cell=ivec2((.5-uv)*vec2(5.,7.));
    uvec2 rows=glyphs[code-1u];
    return float((rows[cell.y/4]>>((cell.y%4)*5+cell.x))&1u);
}

// x is right of track, y is distance down the runway from the landing
// threshold. Mirror both coordinates at the reciprocal approach.
vec3 airfield(uint s,uint flags,float x,float y,float len,float w,float aa,float footprint,out float emission) {
    emission=0.;
    uint ref=atlas.cells[s+3u];
    float lateral=abs(x);
    float detail=1.-smoothstep(.20,1.8,footprint);
    if((flags&1024u)!=0u) {
        vec3 asphalt=vec3(.245,.255,.26);
        float centre=1.-smoothstep(.09-aa,.09+aa,lateral);
        float edges=1.-smoothstep(.08-aa,.08+aa,abs(abs(w-lateral-.56)-.19));
        vec3 yellow=vec3(1.,.72,.095);
        vec3 result=mix(asphalt,yellow,detail*max(centre,edges));
        // Recessed location panel beside the centreline on long straight runs.
        if(ref!=0u && len>24. && footprint<.7) {
            int count=(findMSB(ref)/6)+1;
            vec2 q=vec2(x-4.4,y-.5*len);
            vec2 box=abs(q)-vec2(.73*count+.32,1.45);
            if(max(box.x,box.y)<0.) {
                float u=q.x/1.46+.5*count;
                int index=clamp(int(floor(u)),0,count-1);
                float glyph=stencil((ref>>(6*index))&63u,vec2((u-index-.5)*1.25,q.y/2.3));
                float line=step(-.11,max(box.x,box.y));
                result=mix(result,mix(vec3(.055),yellow,max(line,glyph)),1.-smoothstep(.20,.7,footprint));
            }
        }
        return result;
    }
    float start=uintBitsToFloat(atlas.cells[s+5u])+y;
    float end=uintBitsToFloat(atlas.cells[s+6u])-y;
    if(end<start) { x=-x; ref=atlas.cells[s+4u]; }
    float d=min(start,end), lengthM=start+end;
    float white=1.-smoothstep(.36-aa,.36+aa,abs(w-lateral-.95));
    if(d<0.) {
        // Displaced threshold: white arrows in lieu of landing markings.
        float v=mod(-d,60.);
        if((v<9. && abs(lateral-v*.29)<.48) || (v>=7. && v<31. && lateral<.36)) white=1.;
    } else {
        if(d>2. && d<4.) white=1.;
        float spacing=w>=27. ? 3.4 : w>=21. ? 3.3 : w>=14. ? 3.1 : 2.45;
        if(d>6. && d<36. && lateral>1.5 && lateral<w-2. &&
           mod(lateral-1.5,spacing)<spacing*.57) white=1.;
        float size=min(1.,w/11.);
        if(d>38. && d<110. && ref!=0u) {
            float suffix=stencil((ref>>12)&63u,vec2(x/7.,d-52.)/vec2(size,19.));
            float digit=stencil((x<0. ? ref : ref>>6)&63u,
                vec2((lateral/size-5.)*sign(x)/7.,(d-(ref>=4096u ? 80. : 59.))/25.));
            white=max(white,max(suffix,digit)*(1.-smoothstep(1.2,4.,footprint)));
        }
        if(d>104. && mod(start,60.)<30.)
            white=max(white,1.-smoothstep(.44-aa,.44+aa,lateral));
        float aim=lengthM>=2400. ? 400. : lengthM>=1200. ? 300. : 150.;
        if(lengthM>650. && d>=aim && d<aim+45. && abs(lateral-.52*w)<min(3.,.14*w)) white=1.;
        if(lengthM>=1500. && d>145. && d<910. && d<.5*lengthM-130. && mod(d,150.)<22.5 &&
           abs(d-aim)>55. && lateral>.4*w && lateral<.4*w+2.6*(3.-floor(d/301.)) &&
           mod(lateral-.4*w,2.6)<1.5) white=1.;
    }
    vec3 pavement=(flags&4096u)!=0u ? vec3(.34,.42,.23) :
        mix(vec3(.175,.185,.195),vec3(.94,.94,.88),white*(1.-smoothstep(2.,7.,footprint)));
    // Only light strips reported as lighted. Widen subpixel lamps with
    // distance while reducing their radiance to avoid sparkling.
    if((flags&8192u)!=0u && lighting.skyDirection.z<.12) {
        float radius=clamp(.65*footprint,.35,3.);
        float edgeLight=length(vec2(w-lateral-.45,mod(start+30.,60.)-30.));
        float threshold=length(vec2(mod(x+1.5,3.)-1.5,d));
        float glow=1.-smoothstep(.15,radius*1.65,min(edgeLight,threshold));
        emission=glow*(1.-smoothstep(-.05,.12,lighting.skyDirection.z))*min(1.,.72/radius);
        pavement=mix(pavement,threshold<edgeLight ? vec3(.24,1.,.62) : vec3(1.,.95,.81),sqrt(emission));
    }
    return pavement;
}

// Evaluate the actual centerlines on the elevation mesh. This keeps painted
// lines and track beds flush with slopes without extra geometry or z fighting.
vec3 transportation(uint start, vec2 p, vec3 base, float footprint,out float emission) {
    emission=0.;
    uvec2 bin=uvec2(p*.25);
    uint range=atlas.cells[start+bin.y*128u+bin.x];
    uint mask=atlas.cells[start+16385u];
    if(mask!=0u) {
        uint cell=uint(p.y)*512u+uint(p.x);
        uint area=(atlas.cells[start+mask+cell/16u]>>(2u*(cell%16u)))&3u;
        if(area==1u) base=vec3(.46,.45,.42);
        if(area==2u) base=vec3(.245,.255,.26);
        if(area==3u) base=vec3(.175,.185,.195);
    }
    if (range==0u) return base;
    float scale=uintBitsToFloat(atlas.cells[start+16384u]);
    float edge=1e6, lateral=0., along=0., width=0.;
    uint best=0u, bestPriority=0u, record=0u;
    float trackX=0.,trackY=0.,segmentLength=0.;
    for (uint j=0u; j<(range&255u); ++j) {
        uint s=start+atlas.cells[start+(range>>8)+j];
        uint flags=atlas.cells[s+2];
        vec2 a=endpoint(atlas.cells[s]), d=endpoint(atlas.cells[s+1])-a;
        float t=clamp(dot(p-a,d)/max(dot(d,d),.0001),0.,1.);
        float dist=length(p-a-t*d)*scale;
        float halfWidth=.5*float(flags&255u);
        float margin=dist-halfWidth;
        if((flags&2048u)!=0u) {
            // Square runway ends instead of the rounded joins used by roads.
            vec2 axis=d/max(length(d),.0001);
            float y=dot(p-a,axis);
            margin=max(abs(dot(p-a,vec2(-axis.y,axis.x)))*scale-halfWidth,
                       max(-y,y-length(d))*scale);
        }
        // Bridges cross above ordinary routes; preserve tracks at crossings.
        if (margin>.95) continue;
        // A solid surface always wins over a neighboring antialias fringe.
        uint priority=(flags&3840u)+(margin<=0. ? 4096u : 0u);
        if (priority<bestPriority || (priority==bestPriority && margin>=edge)) continue;
        bestPriority=priority;
        best=flags;
        width=halfWidth;
        lateral=dist;
        edge=margin;
        along=t*length(d)*scale+float(flags>>16)/256.;
        if((flags&3072u)!=0u) {
            record=s;
            segmentLength=length(d)*scale;
            vec2 axis=d/max(length(d),.0001);
            trackX=dot(p-a,vec2(-axis.y,axis.x))*scale;
            trackY=dot(p-a,axis)*scale;
        }
    }
    if (best==0u) return base;
    float aa=clamp(footprint*.55,.035,.94);
    if((best&3072u)!=0u) {
        vec3 air=airfield(record,best,trackX,trackY,segmentLength,width,aa,footprint,emission);
        return mix(air,base,smoothstep(-aa,aa,edge));
    }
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
vec4 facade(vec3 data) {
    vec2 bay=abs(fract(data.xy)-.5);
    vec2 aa=clamp(fwidth(data.xy),.005,.35);
    float visibility=1.-smoothstep(.2,.35,max(aa.x,aa.y));
    vec3 wall=mix(vec3(.48,.33,.24),vec3(.86,.80,.66),data.z);
    vec2 halfPane=vec2(.24+.075*data.z,.29);
    vec2 opening=1.-smoothstep(halfPane-aa,halfPane+aa,bay);
    float mask=visibility*opening.x*opening.y*step(0.,data.y);
    float frame=1.-smoothstep(.0,.032+aa.x,min(bay.x,abs(bay.y-.12)));
    // Stable per building, wall and bay, independent of frame and tile reloads.
    vec4 clock=lighting.rooms;
    // Quantize interpolated attributes before hashing so every fragment
    // in the same room makes exactly the same decision.
    uvec2 wallId=uvec2(round((worldNormal.xy+1.)*128.));
    uvec2 bayId=uvec2(max(floor(data.xy),vec2(0)));
    uint key=uint(round(data.z*65535.)) ^ (wallId.x*107u+wallId.y*3109u)
            ^ (bayId.x*73856093u+bayId.y*19349663u);
    uint date=uint(clock.w)*1664525u+uint(clock.z)*1013904223u;
    uvec4 h=(key^date)+uvec4(3u,19u,51u,104u);
    h=(h^(h>>16u))*0x7feb352du;
    h=(h^(h>>15u))*0x846ca68bu;
    vec4 schedule=vec4(h>>8u)/16777216.;
    float room=float((key*2654435761u)>>8u)/16777216.;
    float start=mix(5.+2.5*schedule.x,16.+3.*schedule.x,clock.z);
    float end=mix(7.6+2.35*schedule.y,20.+2.95*schedule.y,clock.z);
    float occupied=step(schedule.z,mix(.45,.69,clock.z))*smoothstep(start,start+.025,clock.x)
                  *(1.-smoothstep(end,end+.025,clock.x));
    float lit=occupied*smoothstep(.72*schedule.w,.72*schedule.w+.26,clock.y);
    vec3 lamp=mix(vec3(1.,.55,.20),vec3(1.,.85,.60),room);
    vec3 glass=mix(vec3(.08,.16,.21)+room*.09,lamp,lit);
    return vec4(mix(wall,mix(glass,wall*.47,frame),mask),mask*lit*(1.-frame)*.72);
}

void main() {
    if (outsideWindow(worldPosition,camera.eye.xyz)) discard;
    // Encode distance before depth quantization. The sign still identifies
    // mapped water; the resolve blends both materials into the same sky.
    float tag=1.+windowFade(worldPosition,camera.eye.xyz);
    vec3 n = normalize(worldNormal);
    vec4 paint = surfaceColor;
    if(surfaceColor.a < -5.5 && surfaceColor.a > -6.5) paint=facade(surfaceColor.xyz);
    if (surfaceColor.a < -6.5 && surfaceColor.a > -7.5) {
        vec4 leaf=texture(treeCard,clamp(surfaceColor.xy,vec2(.004),vec2(.996)));
        if (leaf.a<.36) discard;
        paint=vec4(leaf.rgb*surfaceColor.z,0);
    }
    if (surfaceColor.a < -7.5) {
        ivec2 c = ivec2(floor(surfaceColor.xy*512.));
        uint slot=mapSlot(c);
        uint cover=mapCell(c)&3u;
        float distanceToBank=shore(surfaceColor.xy);
        float aa=clamp(.65*fwidth(distanceToBank),.25,12.);
        float footprint=length(fwidth(worldPosition.xy))/lighting.skyColor.w;
        float tone = surfaceColor.z;
        vec3 base = vec3(.24,.46,.20) + tone*vec3(.25,-.07,.12);
        if (cover==1u) base=vec3(.42,.60,.23);
        if (cover==2u) base=vec3(.13,.34,.17);
        vec2 local = worldPosition.xy/lighting.skyColor.w;
        bool wake=all(greaterThanEqual(local,lighting.wakeBounds.xy)) &&
                  all(lessThan(local,lighting.wakeBounds.zw));
        if (wake && distanceToBank>=0.) discard;
        if (distanceToBank>=aa) {
            pixel=vec4(waterNormal(worldPosition).xy,rainRings(local),-tag);
            return;
        }
        float emission;
        base=transportation(slot+65536u,fract(surfaceColor.xy)*512.,base,footprint,emission);
        if(distanceToBank > -aa) {
            vec3 bank=paintedSurface(worldPosition,n,camera.eye.xyz,vec4(base,emission),true);
            vec3 wet=waterLight(normalize(worldPosition-camera.eye.xyz),waterNormal(worldPosition),0.,vec4(0));
            pixel=vec4(mix(bank,wet,smoothstep(-aa,aa,distanceToBank)),tag);
            return;
        }
        paint = vec4(base,emission);
    }
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, paint, true), tag);
}
