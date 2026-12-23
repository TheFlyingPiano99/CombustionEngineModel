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
vec3 transportation(uint start, vec2 p, vec3 base, float footprint,uint replaced,inout float emission,
                    inout vec2 mudSlope) {
    uvec2 bin=uvec2(p*.25);
    uint range=atlas.cells[start+bin.y*128u+bin.x];
    uint mask=atlas.cells[start+16385u];
    if(mask!=0u) {
        uint cell=uint(p.y)*512u+uint(p.x);
        uint area=(atlas.cells[start+mask+cell/16u]>>(2u*(cell%16u)))&3u;
        if(area!=0u && (replaced&(1u<<(area-1u)))!=0u) area=0u;
        if(area!=0u) mudSlope=vec2(0.);
        if(area==1u) base=vec3(.46,.45,.42);
        if(area==2u) base=vec3(.245,.255,.26);
        if(area==3u) base=vec3(.175,.185,.195);
    }
    if (range==0u) return base;
    float scale=uintBitsToFloat(atlas.cells[start+16384u]);
    float edge=1e6, lateral=0., along=0., width=0.;
    uint best=0u, bestPriority=0u, record=0u;
    float trackX=0.,trackY=0.,segmentLength=0.;
    float taxiDistance=1e6;
    for (uint j=0u; j<(range&255u); ++j) {
        uint s=start+atlas.cells[start+(range>>8)+j];
        uint flags=atlas.cells[s+2];
        if((flags&3072u&(replaced<<7u))!=0u) continue;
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
        if((flags&1024u)!=0u) taxiDistance=min(taxiDistance,dist);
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
    mudSlope*=smoothstep(-aa,aa,edge);
    if((best&3072u)!=0u) {
        // Use the nearest finite segment, not its infinite tangent, at
        // curved exits. Keep narrower branches visible at wide junctions.
        if((best&1024u)!=0u) trackX=trackX<0. ? -taxiDistance : taxiDistance;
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
float windowRect(vec2 p,vec2 extent,vec2 aa) {
    vec2 coverage=1.-smoothstep(extent-aa,extent+aa,abs(p));
    return coverage.x*coverage.y;
}

vec4 facade(vec3 data,bool tower) {
    // Glazing, trim and plaster are masks on one opaque wall. No offset
    // decals or second coplanar surface, even when viewed edge-on.
    uint faceSeed=uint(round(data.z));
    float variation=float(faceSeed&65535u)/65535.;
    vec2 p=fract(data.xy)-.5;
    vec2 footprint=fwidth(data.xy);
    vec2 aa=clamp(.55*footprint,.001,.35);
    float span=max(footprint.x,footprint.y);
    float visibility=(1.-smoothstep(.6,1.15,span))*step(0.,data.y);
    float fine=1.-smoothstep(.035,.18,span);
    vec3 wall=tower ? mix(vec3(.15,.23,.29),vec3(.38,.48,.54),variation)
                    : mix(vec3(.48,.33,.24),vec3(.86,.80,.66),variation);
    vec2 outer=tower ? vec2(.485,.405) : vec2(.27+.075*variation,.315);
    vec2 inner=outer-(tower ? vec2(.021,.017) : vec2(.036,.031));
    float surround=windowRect(p,outer,aa);
    float pane=windowRect(p,inner,aa);
    vec3 trim=tower ? vec3(.08,.13,.17) : mix(vec3(.23,.135,.09),vec3(.92,.85,.68),variation);
    // Highlight the raised top and left edges, darken the inset reveal.
    float bevel=windowRect(p-vec2(.009,-.009),outer,aa);
    trim*=1.+fine*(.42*(surround-bevel)-.32*windowRect(p,inner+.009,aa));
    float post=1.-smoothstep(.013-aa.x,.013+aa.x,abs(p.x));
    float rail=1.-smoothstep(.012-aa.y,.012+aa.y,abs(p.y-.105));
    float bars=fine*max(post,tower ? 0. : rail);
    float glazing=pane*(1.-bars);
    float shadow=windowRect(p-vec2(.012,-.018),outer+.01,aa);
    vec3 casing=mix(wall*(1.-.35*fine*shadow),trim,surround);
    if(!tower) {
        float sill=windowRect(p+vec2(0.,outer.y+.012),vec2(outer.x+.03,.02),aa);
        casing=mix(casing,wall*1.14,fine*sill);
    }

    // Both facade styles share the same local-time occupancy schedule.
    vec4 clock=lighting.rooms;
    uvec2 bayId=uvec2(max(floor(data.xy),vec2(0)));
    uint key=faceSeed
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
    vec3 unlit=tower ? mix(vec3(.065,.16,.24),vec3(.23,.41,.53),variation)
                     : vec3(.08,.16,.21);
    vec3 glass=mix(unlit+room*.09,lamp,lit);
    return vec4(mix(wall,mix(casing,glass,glazing),visibility),visibility*glazing*lit*.72);
}

// Four by four water-only tiles follow the 64 full-detail atlas slots.
// One z11 mask covers four z13 tiles per axis. The mesh supplies
// continuous, unwrapped z13 coordinates across the date line.
float horizonCell(ivec2 cell) {
    cell &= 2047;
    uint slot=uint((cell.y/512)*4+cell.x/512);
    uint i=uint((cell.y%512)*512+cell.x%512);
    uint word=atlas.cells[64u*262144u+slot*65536u+i/4u];
    return float((word>>(8u*(i%4u)))&255u)/255.;
}

float horizonShore(vec2 uv) {
    vec2 p=uv*128.-.5;
    ivec2 c=ivec2(floor(p));
    return shoreDistance(vec4(horizonCell(c),horizonCell(c+ivec2(1,0)),
                              horizonCell(c+ivec2(0,1)),horizonCell(c+1)),fract(p));
}

// Blend class weights, not the numeric cover IDs. Reuse the shoreline
// taps and exclude water so it doesn't paint a green fringe on the bank.
vec3 landColor(vec3 ground,uvec4 cells,vec2 f) {
    uvec4 kind=cells&3u;
    vec2 t=smoothstep(vec2(0.),vec2(1.),f);
    vec4 weights=vec4(1.-t.x,t.x,1.-t.x,t.x)*vec4(1.-t.y,1.-t.y,t.y,t.y);
    float dry=dot(weights,vec4(notEqual(kind,uvec4(3u))));
    float grass=dot(weights,vec4(equal(kind,uvec4(1u))))/max(dry,1.e-6);
    float forest=dot(weights,vec4(equal(kind,uvec4(2u))))/max(dry,1.e-6);
    return ground*(1.-grass-forest)+grass*vec3(.42,.60,.23)+forest*vec3(.13,.34,.17);
}

// Periodic in the same 16-tile window as terrain UVs. Snow patches stay
// attached to the landscape through grid shifts and floating-origin changes.
float ridgeNoise(vec2 uv,float frequency) {
    vec2 p=uv*frequency;
    vec2 f=fract(p);
    f=f*f*(3.-2.*f);
    uvec4 cell=uvec4(mod(floor(p).xyxy+vec4(0,0,1,1),16.*frequency));
    uvec4 h=cell.xzxz*73856093u ^ cell.yyww*19349663u;
    h=(h^(h>>16u))*0x7feb352du;
    h=(h^(h>>15u))*0x846ca68bu;
    vec4 values=vec4(h>>8u)/16777216.;
    vec2 rows=mix(values.xz,values.yw,f.x);
    return mix(rows.x,rows.y,f.y)-.5;
}

// A quadratic B-spline keeps both the surface and its lighting continuous
// across sample boundaries. Return height in metres and the two slopes.
vec3 trackWeights(float t) {
    return vec3(.5*(.5-t)*(.5-t),.75-t*t,.5*(.5+t)*(.5+t));
}
vec3 trackRelief(vec2 metres) {
    vec2 grid=metres*16.;
    vec2 f=fract(grid)-.5;
    vec3 wx=trackWeights(f.x),wy=trackWeights(f.y);
    vec3 dx=vec3(f.x-.5,-2.*f.x,f.x+.5);
    vec3 dy=vec3(f.y-.5,-2.*f.y,f.y+.5);
    ivec2 start=ivec2(floor(grid))-1;
    uint x=uint(start.x)&511u;
    vec3 h,gradient;
    for(int j=0;j<3;++j) {
        uint row=uint(lighting.terrainRange.w)+(uint(start.y+j)&511u)*128u;
        vec4 a=unpackSnorm4x8(atlas.cells[row+x/4u]);
        vec4 b=unpackSnorm4x8(atlas.cells[row+((x/4u+1u)&127u)]);
        uint k=x&3u;
        vec3 s=k==0u ? a.xyz : k==1u ? a.yzw : k==2u ? vec3(a.zw,b.x) : vec3(a.w,b.xy);
        h[j]=dot(s,wx);
        gradient[j]=dot(s,dx);
    }
    // unpackSnorm4x8 divides signed bytes by 127; each step is 3 mm.
    return (127.*.003)*vec3(dot(h,wy),16.*dot(gradient,wy),16.*dot(h,dy));
}

// Match Mud::puddleSite: one five-percent draw per natural hollow.
bool puddleSite(float u,float v) {
    ivec2 band=ivec2(floor(vec2(u+v,u-v)/6.2831853+.25));
    uint h=uint(band.x)*0x9e3779b9u+uint(band.y)*0x85ebca6bu+0x68bc21ebu;
    h=(h^(h>>16))*0x7feb352du;
    h=(h^(h>>15))*0x846ca68bu;
    return (h^(h>>16))%20u==0u;
}

void main() {
    bool terrain=surfaceColor.a < -7.5;
    bool tree=surfaceColor.a < -6.5 && surfaceColor.a > -7.5;
    float range=length(worldPosition.xy-camera.eye.xy);
    if (terrain ? range>=lighting.terrainRange.y : outsideWindow(worldPosition,camera.eye.xyz)) discard;
    // Preserve slant range before perspective depth loses precision at km
    // distances. Magnitudes above one use the outer terrain window, below
    // one the detail window. A negative sign still identifies mapped water.
    float km=length(worldPosition-camera.eye.xyz)*.001/lighting.skyColor.w;
    // Give distant crowns the same atmospheric fade as the ridge behind
    // them. Fading them to sky at the edge of the detail map makes holes.
    float tag=(terrain || tree) ? 1.+km : 1./(1.+km);
    float detailFade=windowFade(worldPosition,camera.eye.xyz);
    vec3 n = normalize(worldNormal);
    if(surfaceColor.a < -115.) {
        // The separate bottom mesh is only drawn on a dive.
        if(surfaceColor.x<=0.) discard;
        vec2 p=worldPosition.xy/lighting.skyColor.w;
        float silt=ridgeNoise(p*.0625,5.);
        float grain=ridgeNoise(p,12.)*(1.-smoothstep(.02,.16,length(fwidth(p))));
        float ripple=sin(dot(p,vec2(4.,16.))+3.*ridgeNoise(p,1.))*(1.-smoothstep(.04,.3,length(fwidth(p))));
        vec3 sand=mix(vec3(.12,.17,.12),vec3(.52,.435,.28),.5+silt);
        sand*=1.+.36*grain+.07*ripple;
        vec3 light=lighting.ambient.rgb+lighting.skyColor.rgb*max(0.,dot(n,lighting.source.xyz));
        pixel=vec4(sand*(light+truckLight(worldPosition,n)+lanternLight(worldPosition,n)),tag);
        return;
    }
    vec4 paint = surfaceColor;
    if(surfaceColor.a < -5.5 && surfaceColor.a > -6.5) paint=facade(surfaceColor.xyz,surfaceColor.a < -6.125);
    if (tree) {
        vec4 leaf=texture(treeCard,clamp(surfaceColor.xy,vec2(.004),vec2(.996)));
        if (leaf.a<.36) discard;
        paint=vec4(leaf.rgb*surfaceColor.z,0);
    }
    if (terrain) {
        ivec2 c = ivec2(floor(surfaceColor.xy*512.));
        uint slot=mapSlot(c);
        // Never wrap the near atlas onto the opposite bank. Fade out
        // land use and roads at their old radius, not into the sky.
        uvec4 cells=uvec4(0u);
        vec2 cellFraction=vec2(0.);
        float distanceToBank=0.;
        if(detailFade<1.) distanceToBank=shore(surfaceColor.xy,cells,cellFraction);
        if(detailFade>0.)
            distanceToBank=mix(distanceToBank,horizonShore(surfaceColor.xy),detailFade);
        if(lighting.immersion.y>0. && distanceToBank>=0.) discard;
        float aa=clamp(.65*fwidth(distanceToBank),.25,12.);
        float footprint=length(fwidth(worldPosition.xy))/lighting.skyColor.w;
        vec2 local = worldPosition.xy/lighting.skyColor.w;
        vec2 delta=local-.5*(lighting.wakeBounds.xy+lighting.wakeBounds.zw);
        bool wake=length(delta)<.5*(lighting.wakeBounds.z-lighting.wakeBounds.x);
        if (wake && distanceToBank>=0.) discard;
        float depth=localDepth(-8.-surfaceColor.a,distanceToBank);
        if (distanceToBank>=aa) {
            // Eleven integer bits are exact even on a half-float target.
            float packed=64.*round(31.*rainRings(local))+round(63.*depthTint(depth));
            pixel=vec4(waterNormal(worldPosition,depth).xy,packed,-tag);
            return;
        }
        vec3 ground=vec3(.24,.46,.20)+surfaceColor.z*vec3(.25,-.07,.12);
        vec3 base=detailFade<1. ? landColor(ground,cells,cellFraction) : ground;
        vec2 mudSlope=vec2(0.);
        // Same workshop-metre hollows and precipitation as the wheel solver.
        // No texture allocation or state on the streaming tiles. Transport
        // draws afterwards, leaving concrete and asphalt free of soil.
        if(range<180.*lighting.skyColor.w && distanceToBank<0.) {
            float u=dot(local,vec2(.23,.18)),v=dot(local,vec2(-.07,.29));
            float hollows=sin(u)*cos(v);
            float moisture=.39+.47*hollows+.10*sin(dot(local,vec2(.77,-.38)))+.28*lighting.ambient.w;
            float nearFade=1.-smoothstep(80.,180.,range/lighting.skyColor.w);
            float grain=ridgeNoise(local,2.)*(1.-smoothstep(.15,.55,footprint));
            vec3 soil=mix(vec3(.35,.235,.145),vec3(.155,.096,.065),clamp(moisture,0.,1.))+.065*grain;
            float pond=puddleSite(u,v) ? smoothstep(.77,.802,moisture+.024*grain) : 0.;
            vec3 reflection=mix(vec3(.20,.15,.11),vec3(.51,.58,.60),
                pow(1.-abs(dot(n,normalize(camera.eye.xyz-worldPosition))),3.));
            if(pond>0.) reflection+=.19*rainRings(local);
            base=mix(base,mix(soil,reflection,pond),nearFade*smoothstep(.33,.69,moisture));
            float radius=length(local-lighting.truck.xy/lighting.skyColor.w);
            if(lighting.terrainRange.w>0. && radius<15. && footprint<.3) {
                vec3 relief=trackRelief(local);
                float fade=(1.-smoothstep(12.,15.,radius))*(1.-smoothstep(.06,.3,footprint));
                float groove=smoothstep(.0005,.016,-relief.x);
                float berm=smoothstep(.0005,.009,relief.x);
                float wet=clamp(moisture-3.*relief.x,0.,1.);
                vec3 packedSoil=mix(vec3(.25,.15,.085),vec3(.105,.058,.032),wet)+.05*grain;
                vec3 bankSoil=vec3(.30,.175,.094)+.065*grain;
                base=mix(base,bankSoil,fade*berm);
                base=mix(base,mix(packedSoil,reflection,.42*pond),fade*groove);
                mudSlope=fade*relief.yz*(1.-.75*pond*groove);
            }
        }
        // Paint both LODs before transport so snow never hides pavement.
        // Steep faces shed snow, revealing cool rock between snowfields.
        float above=worldPosition.z/lighting.skyColor.w-lighting.terrainRange.z;
        if(above > -540.) {
            float ridge=ridgeNoise(surfaceColor.xy,8.);
            float grain=ridgeNoise(surfaceColor.xy,64.)*(1.-smoothstep(8.,65.,footprint));
            float height=above+190.*ridge+65.*grain;
            float alpine=smoothstep(-410.,-90.,height);
            float hold=smoothstep(.35,.83,n.z+.16*grain+.12*ridge);
            float snow=hold*smoothstep(-110.,125.,height-180.*(1.-hold));
            vec3 rock=vec3(.31,.305,.32)+.085*ridge+.055*grain;
            vec3 ice=vec3(.85,.91,.98)+.045*grain;
            vec3 summit=mix(rock,ice,snow);
            base=mix(base,summit,alpine);
            ground=mix(ground,summit,alpine);
        }
        float emission=0.;
        if(detailFade<1.) {
            // After the z13 atlas and horizon masks: 32x32 directory,
            // then up to nine z14 airfield records. Replace only supplied
            // classes so missing data keeps its z13 fallback, not a hole.
            const uint directory=64u*262144u+16u*65536u;
            vec2 fine=surfaceColor.xy*2.;
            ivec2 key=ivec2(floor(fine))&31;
            uint entry=atlas.cells[directory+uint(key.y*32+key.x)];
            base=transportation(slot+65536u,fract(surfaceColor.xy)*512.,base,footprint,entry&31u,emission,mudSlope);
            if(entry!=0u) {
                uint start=directory+1024u+(entry>>5u)*196608u;
                base=transportation(start,fract(fine)*512.,base,footprint,0u,emission,mudSlope);
            }
            base=mix(base,ground,detailFade);
            emission*=1.-detailFade;
        }
        n=normalize(n-vec3(mudSlope*n.z,0.));
        if(distanceToBank > -aa) {
            vec3 bank=paintedSurface(worldPosition,n,camera.eye.xyz,vec4(base,emission),true);
            vec3 wet=waterLight(worldPosition,normalize(worldPosition-camera.eye.xyz),waterNormal(worldPosition,depth),0.,vec4(0),depthTint(depth));
            pixel=vec4(mix(bank,wet,smoothstep(-aa,aa,distanceToBank)),tag);
            return;
        }
        paint = vec4(base,emission);
    }
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, paint, true), tag);
}
