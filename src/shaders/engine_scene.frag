#version 450
#extension GL_GOOGLE_include_directive : require
// ScenePass: 0 ordinary scene/terrain, 1 opaque scenery, 2 tree cards, 3 grass.
layout(constant_id=0) const uint scenePass=0u;
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(location = 3) flat in uint buildingID;
layout(location = 4) flat in int buildingSlot;
layout(location = 5) flat in vec3 cardGrid;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#define MAPPED_WATER
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;
layout(set=0,binding=3) uniform sampler2DArray plantAtlas;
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
    float taxiDistance=1e6,crossingEdge=1e6;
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
        if((flags&16640u)==16384u) crossingEdge=min(crossingEdge,margin);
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
        // Flush timber infill between the running rails, steel flangeways
        // and transverse seams. Conform to the actual road triangles.
        if((best&16384u)!=0u && crossingEdge<.95) {
            float plank=abs(fract(lateral/.27)-.5);
            vec3 wood=vec3(.43,.32,.21)*(.82+.18*smoothstep(.02,.08+aa,plank)*detail);
            wood=mix(wood,vec3(.095,.075,.06),detail*(1.-smoothstep(.10,.10+aa,abs(lateral-.72))));
            paint=mix(paint,wood,1.-smoothstep(.12-aa,.12+aa,crossingEdge));
        }
        float rail=1.-smoothstep(.067,.067+aa,abs(lateral-.72));
        paint=mix(paint,vec3(.77,.74,.66),detail*rail);
    } else if ((best&4096u)!=0u) {
        paint=vec3(.43,.34,.23);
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

// Design::identity in architecture.hpp. Pass this as a flat integer:
// interpolating a packed ID can change the style in the middle of a wall.
const uint nordic=1u,mediterranean=2u,northAmerican=3u,latinAmerican=4u,
           eastAsian=5u,monsoon=6u,arid=7u,subSaharan=8u,pacific=9u,southAsian=10u;
const uint apartments=2u,office=3u,industrial=4u;

vec3 housePaint(uint region,float t) {
    vec3 wall=mix(vec3(.58,.36,.25),vec3(.92,.84,.68),t);
    if(region==nordic) wall=t<.5 ? vec3(.54,.13,.085) : mix(vec3(.84,.59,.22),vec3(.89,.89,.81),2.*t-1.);
    if(region==mediterranean) wall=mix(vec3(.91,.67,.40),vec3(.98,.94,.84),t);
    if(region==northAmerican) wall=t<.3 ? vec3(.54,.25,.16) : mix(vec3(.31,.47,.54),vec3(.90,.85,.73),t);
    if(region==latinAmerican) wall=mix(vec3(.19,.62,.62),vec3(.96,.54,.30),t);
    if(region==eastAsian) wall=mix(vec3(.57,.48,.39),vec3(.94,.91,.80),t);
    if(region==monsoon) wall=mix(vec3(.43,.23,.13),vec3(.84,.67,.39),t);
    if(region==arid) wall=mix(vec3(.66,.42,.26),vec3(.94,.81,.59),t);
    if(region==subSaharan) wall=mix(vec3(.59,.25,.12),vec3(.91,.69,.42),t);
    if(region==pacific) wall=mix(vec3(.47,.61,.53),vec3(.91,.88,.72),t);
    if(region==southAsian) wall=mix(vec3(.86,.43,.32),vec3(.96,.86,.54),t);
    if((buildingID&(1u<<17))!=0u) wall=mix(wall,vec3(.38,.21,.115),.5);
    if((buildingID&(1u<<18))!=0u) wall=mix(wall,vec3(.95,.94,.84),.42);
    return wall*(.92+.16*fract(t*7.));
}

vec3 roofPaint(vec3 data) {
    uint region=(buildingID>>10)&15u,kind=(buildingID>>14)&7u,form=(buildingID>>19)&7u;
    float t=float(buildingID&1023u)/1023.;
    vec3 slate=mix(vec3(.14,.17,.21),vec3(.39,.45,.46),t);
    vec3 clay=mix(vec3(.48,.16,.095),vec3(.74,.35,.175),t);
    vec3 color=t<.5 ? slate : clay;
    if(region==eastAsian || region==northAmerican || form==4u) color=slate;
    if(region==mediterranean || region==latinAmerican) color=clay;
    bool tin=region==subSaharan || region==pacific || region==monsoon || kind==industrial;
    if(tin) color=mix(vec3(.29,.34,.33),vec3(.67,.66,.57),t);
    if((buildingID&(1u<<18))!=0u) color=mix(color,vec3(.56,.71,.72),.27);
    if(form==2u) color=region==arid ? vec3(.74,.60,.44) : vec3(.41,.425,.42);
    if(data.z>.5) {
        if(data.z<1.5) return housePaint(region,t);
        if(data.z>2.5) return slate;
        return form==2u ? color*1.25 : region==nordic ? vec3(.91,.86,.77) : color*.65;
    }
    if(buildingSlot>=2048) return color;
    // Filter seams out before they become thinner than a pixel.
    vec2 uv=data.xy*(tin ? vec2(3.,0.) : vec2(4.,3.));
    vec2 fade=1.-smoothstep(.10,.48,fwidth(uv));
    vec2 seam=(1.-smoothstep(.018,.11,abs(fract(uv)-.5)))*fade;
    return color*(1.-(form==2u ? 0. : .14*seam.x+.22*seam.y));
}

vec4 facade(vec3 data,bool tower,uint face,vec2 footprint) {
    // Glazing, trim and plaster are masks on one opaque wall. No offset
    // decals or second coplanar surface, even when viewed edge-on.
    uint region=(buildingID>>10)&15u,kind=(buildingID>>14)&7u;
    uint faceSeed=(buildingID&1023u)+face*65536u;
    float variation=float(buildingID&1023u)/1023.;
    bool glassFront=tower || kind==office;
    bool shed=!tower && kind==industrial;
    bool alpine=(buildingID&(1u<<17))!=0u;
    bool coast=(buildingID&(1u<<18))!=0u;
    vec2 p=fract(data.xy)-.5;
    vec2 aa=clamp(.55*footprint,.001,.35);
    float span=max(footprint.x,footprint.y);
    float visibility=1.-smoothstep(.6,1.15,span);
    float fine=1.-smoothstep(.035,.18,span);
    vec3 wall=housePaint(region,variation);
    if(glassFront) wall=mix(wall,mix(vec3(.15,.23,.29),vec3(.38,.48,.54),variation),tower ? .83 : .64);
    if(shed) wall=mix(wall,vec3(.48,.51,.51),.6);
    if(data.y<0.) return vec4(wall,0.);
    vec2 outer=glassFront ? vec2(.48,.355+.064*variation) : shed ? vec2(.407,.16)
               : region==arid ? vec2(.22,.255) : vec2(.245+.08*variation,.31);
    vec2 inner=outer-(glassFront ? vec2(.021,.017) : vec2(.036,.031));
    // At subpixel sizes skip all the trim and per-room hashing. Use mean
    // occupancy to avoid sparkling lamps or blacking out distant blocks.
    vec4 clock=lighting.rooms;
    vec3 unlit=glassFront ? mix(vec3(.065,.16,.24),vec3(.23,.41,.53),variation) : vec3(.08,.16,.21);
    float mean=clock.y*mix(.45,.69,clock.z)*smoothstep(mix(5.,16.,clock.z),mix(7.5,19.,clock.z),clock.x)
              *(1.-smoothstep(mix(7.6,20.,clock.z),mix(9.95,22.95,clock.z),clock.x));
    // A small fixed set of night workers/late occupants, independent of
    // the daily schedule so they don't all switch rooms at midnight.
    float night=(glassFront || kind==apartments) ? 1.-smoothstep(-.10,-.02,lighting.skyDirection.z) : 0.;
    mean+=.04*night*(1.-mean);
    float coverage=4.*inner.x*inner.y;
    vec3 filtered=mix(wall,unlit+.045,coverage);
    if(visibility==0.) return vec4(filtered,coverage*mean*.72);
    // Boards, vertical ribs, exposed beams and floor bands use the
    // existing bay coordinates and disappear before they alias.
    bool boards=region==nordic || region==pacific || region==northAmerican || alpine;
    if(!glassFront && (boards || shed)) {
        float board=shed ? p.x : p.y;
        wall*=1.-.16*(1.-smoothstep(.015,.16,abs(fract(board*14.)-.5)))*(1.-smoothstep(.008,.04,span));
    }
    if(!glassFront && !shed && (region==eastAsian || region==monsoon || alpine)) {
        float beam=smoothstep(.454,.48,max(abs(p.x),abs(p.y)));
        wall=mix(wall,vec3(.23,.115,.065),beam*fine);
    } else if(kind==apartments || glassFront) {
        wall*=1.-.24*fine*smoothstep(.436,.47,abs(p.y));
    }
    // Reserve the entire entrance bay before applying any glazing, trim,
    // shutters, lamps or high industrial windows. y=0 is the threshold.
    if(face==2u && (buildingID&(1u<<22))==0u && data.y<1. && data.z>=2. &&
       floor(data.x)==floor(.5*round(data.z))) {
        vec2 halfDoor=shed ? vec2(.40,.40) : vec2(glassFront ? .31 : .18,.35);
        vec2 q=vec2(p.x,data.y-halfDoor.y);
        float frame=windowRect(q,halfDoor+vec2(.035,.025),aa);
        float door=windowRect(q,halfDoor,aa);
        vec3 timber=mix(vec3(.20,.095,.044),vec3(.11,.23,.22),variation);
        vec3 jamb=mix(wall,vec3(.11,.075,.05),frame);
        float panel=windowRect(q,halfDoor-vec2(.04,.06),aa);
        vec3 entrance=mix(jamb,timber*(.8+.2*panel),door);
        float knob=windowRect(q-vec2(halfDoor.x-.028,-.02),vec2(.011,.015),aa);
        entrance=mix(entrance,vec3(.9,.65,.26),knob*fine);
        return vec4(mix(filtered,entrance,visibility),0.);
    }
    if(shed) p.y-=.17;
    float surround=windowRect(p,outer,aa);
    float pane=windowRect(p,inner,aa);
    vec3 trim=glassFront ? vec3(.08,.13,.17) : mix(vec3(.23,.135,.09),vec3(.92,.85,.68),variation);
    if(!glassFront && !shed && (region==nordic || region==northAmerican)) trim=vec3(.96,.93,.84);
    if(!glassFront && !shed && (region==mediterranean || coast || alpine)) {
        vec3 shutter=coast ? vec3(.09,.30,.51) : alpine ? vec3(.32,.13,.07) : vec3(.12,.31,.22);
        float panel=windowRect(vec2(abs(p.x)-outer.x-.073,p.y),vec2(.058,outer.y),aa);
        wall=mix(wall,shutter,panel*fine);
    }
    // Highlight the raised top and left edges, darken the inset reveal.
    float bevel=windowRect(p-vec2(.009,-.009),outer,aa);
    trim*=1.+fine*(.42*(surround-bevel)-.32*windowRect(p,inner+.009,aa));
    float post=1.-smoothstep(.013-aa.x,.013+aa.x,abs(p.x));
    float rail=1.-smoothstep(.012-aa.y,.012+aa.y,abs(p.y-.105));
    float bars=fine*max(post,glassFront ? 0. : rail);
    float glazing=pane*(1.-bars);
    float shadow=windowRect(p-vec2(.012,-.018),outer+.01,aa);
    vec3 casing=mix(wall*(1.-.35*fine*shadow),trim,surround);
    if(!glassFront) {
        float sill=windowRect(p+vec2(0.,outer.y+.012),vec2(outer.x+.03,.02),aa);
        casing=mix(casing,wall*1.14,fine*sill);
    }

    // All uses and all mesh LODs share the same local-time occupancy schedule.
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
    lit=max(lit,night*step(.96,room));
    vec3 glass=unlit+room*.09;
    return vec4(mix(filtered,mix(casing,glass,glazing),visibility),mix(coverage*mean,glazing*lit,visibility)*.72);
}

// Filter emitted radiance separately from wall albedo. Tinting the wall
// first and then multiplying by coverage again loses distant window light.
vec3 shadeFacade(vec3 n,vec4 paint) {
    vec3 wall=paintedSurface(worldPosition,n,camera.eye.xyz,vec4(paint.rgb,0.),true);
    float warmth=float(buildingID&1023u)/1023.;
    return mix(wall,mix(vec3(1.,.55,.20),vec3(1.,.85,.60),warmth),paint.a);
}

// Match EngineScene::PlantAtlas. Eight full layers per plant carry the
// existing light-space depths. The other views share 2x2 array slices.
const int plantAssets=16+4;
const int fullLayers=plantAssets*8;
const int buildingStart=plantAssets*17;
vec4 plantPlane(int plane,int frame,vec2 uv,float lod) {
    vec2 offset=vec2(0.);
    float scale=1.;
    if(frame>=fullLayers) {
        int sub=frame-fullLayers;
        frame=fullLayers+(sub>>2);
        offset=vec2(sub&1,(sub>>1)&1);
        scale=.5;
        lod=clamp(lod-1.,0.,6.);
    }
    // Clamp to the centre of the last texel at the coarser mip so linear
    // filtering can never reach a different angle or material plane.
    float border=.5*exp2(ceil(lod))/(128.*scale);
    vec2 p=scale*(offset+clamp(uv,border,1.-border));
    return textureLod(plantAtlas,vec3((float(plane)+p.x)/3.,p.y,float(frame)),lod);
}

struct Views {
    int low,high,sector;
    float turn,tilt,pole;
};
Views cardViews(int low,int high,float view,float pitch) {
    // pitch is sin(elevation). The middle ring is centred on 45 degrees.
    return Views(low,high,int(floor(view))&7,smoothstep(.26,.74,fract(view)),
                 smoothstep(.16,.62,pitch),smoothstep(.80,.98,pitch));
}
vec4 capturePlane(int plane,int frame,vec3 point,float lod,bool skyline) {
    if(!skyline) return plantPlane(plane,frame,point.xy,lod);
    // Project the same unit-box hit into each capture's own camera, as
    // in rasterPlant. A common screen UV blends unrelated walls and roofs.
    const float d=.70710678;
    const vec2 axes[8]=vec2[](vec2(1,0),vec2(d,d),vec2(0,1),vec2(-d,d),
                              vec2(-1,0),vec2(-d,-d),vec2(0,-1),vec2(d,-d));
    int view=(frame-buildingStart)%17;
    vec2 side=axes[view&7];
    float radius=abs(side.x)+abs(side.y);
    float toward=dot(point.xy,vec2(side.y,-side.x));
    float y=view<8 ? -point.z : (toward-point.z)/(1.+radius);
    return plantPlane(plane,frame,.5+.5*vec2(dot(side,point.xy)/radius,y),lod);
}
vec4 ringPlane(Views v,int plane,int base,vec3 point,float lod,bool skyline) {
    int next=base+((v.sector+1)&7);
    if(v.turn>=1.) return capturePlane(plane,next,point,lod,skyline);
    vec4 a=capturePlane(plane,base+v.sector,point,lod,skyline);
    if(v.turn<=0.) return a;
    return mix(a,capturePlane(plane,next,point,lod,skyline),v.turn);
}
vec4 viewPlane(Views v,int plane,vec3 point,vec2 topUV,float lod,bool skyline) {
    if(v.pole>=1.) return plantPlane(plane,v.high+8,topUV,lod);
    if(v.tilt<=0.) return ringPlane(v,plane,v.low,point,lod,skyline);
    vec4 high=ringPlane(v,plane,v.high,point,lod,skyline);
    if(v.tilt<1.) return mix(ringPlane(v,plane,v.low,point,lod,skyline),high,v.tilt);
    if(v.pole<=0.) return high;
    return mix(high,plantPlane(plane,v.high+8,topUV,lod),v.pole);
}
vec4 viewPlane(Views v,int plane,vec2 uv,vec2 topUV,float lod) {
    return viewPlane(v,plane,vec3(uv,0),topUV,lod,false);
}

// A ray can enter the bounding box above the eaves and still meet
// solid roof. Intersect the two slopes (four on a hip) before looking
// up detail, rather than punching holes wherever a side view sees sky.
const float roofRise=2.*.26/1.2; // skylineGeometry, in unit-box coordinates
float roofEntry(int form,vec3 hit,vec3 dir,float lengthInside) {
    float ridge=form==0 ? 1. : form==3 ? .70 : .52;
    vec4 slopes=vec4(1.,-1.,1.,-1.)*roofRise;
    slopes.xy*=form==0 ? 0. : 1./(1.-ridge);
    vec4 gap=(1.-hit.z)-slopes*hit.xxyy;
    gap.xy+=abs(slopes.xy)*ridge;
    vec4 rate=dir.z+slopes*dir.xxyy;
    vec4 dist=gap*mix(vec4(-1.),vec4(1.),greaterThanEqual(rate,vec4(0)))/max(abs(rate),vec4(.000001));
    vec4 enter=mix(vec4(0),dist,lessThan(rate,vec4(0)));
    vec4 leave=mix(vec4(lengthInside),dist,greaterThanEqual(rate,vec4(0)));
    float t=max(0.,max(max(enter.x,enter.y),max(enter.z,enter.w)));
    if(t>min(lengthInside,min(min(leave.x,leave.y),min(leave.z,leave.w)))) discard;
    return t;
}

// Keep the exact rotated footprint as a conservative clip, then sample
// the shared roof or tower in unit-box coordinates. One quad per building.
vec4 skylineCard(out vec3 normal) {
    bool tower=buildingSlot>=4096;
    float c=cos(surfaceColor.w),s=sin(surfaceColor.w);
    mat2 rotation=mat2(c,s,-s,c);
    vec3 ray=worldPosition-camera.eye.xyz;
    ray.xy=ray.xy*rotation;
    vec3 extent=max(worldNormal,vec3(.00001));
    vec3 origin=surfaceColor.xyz;
    // Use derivatives of the continuous card plane, not of room IDs or
    // the discontinuous choice of wall at a silhouette or corner.
    vec3 dx=dFdx(origin),dy=dFdy(origin);
    vec3 inv=mix(vec3(-1.),vec3(1.),greaterThanEqual(ray,vec3(0)))/max(abs(ray),vec3(.00001));
    vec3 mid=-origin*inv,span=extent*abs(inv);
    vec3 entry=mid-span,exitPoint=mid+span;
    float t=max(max(entry.x,entry.y),entry.z);
    float leave=min(min(exitPoint.x,exitPoint.y),exitPoint.z);
    if(t>leave) discard;
    vec3 hit=(origin+t*ray)/extent;
    bool endWall=entry.x>entry.y;
    bool top=entry.z>=max(entry.x,entry.y) && ray.z<0.;
    vec2 wallNormal=endWall ? vec2(-sign(inv.x),0) : vec2(0,-sign(inv.y));
    normal=vec3(rotation*wallNormal,0);
    int form=tower ? 5 : int((buildingID>>19)&7u);
    float roofWeight=0.;
    // A flat terrace has an exact planar roof. Its parapet and window
    // rows must not leak into each other even at grazing angles.
    if(form==2) {
        if(top) {
            normal=vec3(0,0,1);
            return vec4(roofPaint(vec3(0)),0);
        }
    } else if(tower || hit.z>1.-roofRise) {
        vec3 point;
        if(tower) {
            // Look inside the stepped silhouette, not at an empty corner
            // of the box surrounding the upper storeys.
            point=(origin+.5*(t+leave)*ray)/extent;
        } else {
            float offset=roofEntry(form,hit,ray/extent,leave-t);
            if(form==0 && endWall && !top && offset==0.)
                return vec4(roofPaint(vec3(0,0,1)),0); // solid gable end
            point=hit+offset*(ray/extent);
        }
        // One bearing per instance in the same scaled space as the bake.
        // The 64px packed frames start at logical mip 1, not mip 2.
        vec3 face=normalize((origin-ray)/extent);
        float bearing=length(face.xy)>.00001 ? fract(atan(face.x,-face.y)*.15915494309)*8. : 0.;
        int base=buildingStart+17*form;
        Views views=cardViews(base,base+8,bearing,max(0.,face.z));
        float texels=64.*max(length(dx/extent),length(dy/extent));
        float lod=clamp(log2(max(texels,1.)),1.,5.);
        vec2 topUV=.5+.5*vec2(point.x,-point.y);
        if(!tower) {
            vec4 slope=viewPlane(views,1,point,topUV,lod,true);
            // Neutral lateral components round to byte 128. Remove
            // that bias before scaling by the building aspect ratio.
            vec3 n=(255.*slope.xyz-128.*slope.a)/extent;
            normal=slope.a>.2 && dot(n,ray)<0. ? normalize(vec3(rotation*n.xy,n.z)) : vec3(0,0,1);
            return vec4(roofPaint(vec3(0)),0);
        }
        vec4 mat=viewPlane(views,0,point,topUV,lod,true);
        if(mat.a<.32) discard;
        roofWeight=clamp(mat.r/mat.a,0.,1.);
        normal=normalize(mix(normal,vec3(0,0,1),roofWeight));
    }
    // Recover the visible wall and its room coordinates from the box hit.
    // Use the same face IDs, room keys and pixel filtering as solid walls.
    float skirt=(buildingID&(1u<<22))!=0u ? 0. : tower ? .04 : .20;
    uint id=endWall ? (hit.x>0. ? 0u : 1u) : (hit.y>0. ? 2u : 3u);
    float bays=endWall ? cardGrid.y : cardGrid.x;
    float column=.5+.5*(endWall ? hit.y : hit.x);
    float row=(.5*(1.+hit.z)*(1.+skirt)-skirt)*cardGrid.z;
    // Differentiate the ray/plane intersection for this wall alone.
    int axis=endWall ? 0 : 1;
    vec3 footprint=(abs(dx-ray*(dx[axis]*inv[axis]))+abs(dy-ray*(dy[axis]*inv[axis])))*(.5*(1.+t))/extent;
    vec2 pixels=vec2(footprint[1-axis]*bays,footprint.z*(1.+skirt)*cardGrid.z);
    vec4 wall=facade(vec3(column*bays,row,bays),tower,id,pixels);
    return mix(wall,vec4(.29,.36,.42,0.),roofWeight);
}

// Eight by eight land/water tiles follow the 64 full-detail atlas slots.
// One z11 mask covers four z13 tiles per axis. The mesh supplies
// continuous, unwrapped z13 coordinates across the date line.
uint horizonCell(ivec2 cell) {
    cell &= 4095;
    uint slot=uint((cell.y/512)*8+cell.x/512);
    uint i=uint((cell.y%512)*512+cell.x%512);
    uint word=atlas.cells[64u*262144u+slot*65536u+i/4u];
    return (word>>(8u*(i%4u)))&255u;
}

float horizonShore(vec2 uv,out uvec4 cells,out vec2 f) {
    vec2 p=uv*128.-.5;
    ivec2 c=ivec2(floor(p));
    f=fract(p);
    cells=uvec4(horizonCell(c),horizonCell(c+ivec2(1,0)),horizonCell(c+ivec2(0,1)),horizonCell(c+1));
    return shoreDistance(vec4(cells>>7u),f);
}

// The same elevation ramp shades solid leaves, baked silhouettes,
// grass blades, clumps and the terrain exposed past their draw limits.
vec3 plantColor(int index) {
    float altitude=worldPosition.z/lighting.skyColor.w+lighting.pole.w;
    float high=smoothstep(lighting.plants[0].w,lighting.plants[18].w,altitude);
    return mix(lighting.plants[index].rgb,lighting.plants[18+index].rgb,high);
}
vec3 bladeColor(float t,float seed) {
    vec3 light=mix(vec3(.30,.39,.30),vec3(1.25,1.22,1.04),t);
    return plantColor(16)*(light+vec3(.30,.10,-.09)*(seed-.5));
}

// The canopy comparison uses the original eight full-resolution layers.

// Compare the reconstructed point to the light-facing projection, even
// outside the last shadow cascade. Each model has its own rotated sun.
float canopyVisibility(int asset,vec3 point,vec2 extent,float yaw,float lod) {
    if(lighting.source.z<=0.) return 1.;
    vec2 axis=lighting.source.xy;
    float heading=dot(axis,axis)>.0000001 ? atan(axis.x,-axis.y) : 0.;
    float sector=mod(floor((heading-yaw)*1.273239545+.5),8.);
    float angle=sector*.7853981634;
    vec2 right=vec2(cos(angle),sin(angle));
    float toward=dot(point.xy,vec2(right.y,-right.x));
    vec2 pitch=lighting.wind.zw;
    float vertical=dot(vec2(-toward,point.z),pitch);
    float depth=dot(vec2(point.z,toward),pitch);
    vec2 uv=.5+.5*vec2(dot(point.xy,right)/extent.x,-vertical/dot(extent,pitch));
    float z=.5+.5*depth/dot(extent,pitch.yx);
    vec4 caster=plantPlane(2,asset*8+int(sector),uv,min(3.,lod));
    float gap=caster.r/max(caster.a,.001)-z;
    float bias=.008+.006*exp2(min(3.,lod));
    return 1.-caster.a*smoothstep(bias,3.*bias,gap);
}

// Use the same shadows and ambient/local lighting as painted surfaces,
// without an ink edge or rim on every leaf and blade.
vec3 plantSurface(vec3 p,vec3 n,vec3 pigment,float visibility) {
    return pigment*(skyLight(p,n,directLight(p,n,visibility))+localLight(p,n,true));
}
// All attributes are coverage-premultiplied. Blend before decoding the
// normals, material and depth to keep silhouettes stable between views.
vec4 shadePlant(bool tree,vec3 eye) {
    vec2 uv=surfaceColor.xy;
    float lod=clamp(log2(128.*max(length(dFdx(uv)),length(dFdy(uv)))),0.,7.);
    int asset=int(surfaceColor.z);
    float view=worldNormal.x;
    vec2 extent=max(worldNormal.yz,vec2(.0001));
    float yaw=uintBitsToFloat(buildingID);
    Views views=cardViews(asset*8,fullLayers+asset*9,view,surfaceColor.a);
    // The pole is a single model-aligned image. Undo the rotation of the
    // facing quad so flying past the zenith cannot spin the texture.
    float angle=view*.7853981634;
    vec2 axis=vec2(cos(angle),sin(angle));
    vec2 topUV=.5+mat2(axis.x,-axis.y,axis.y,axis.x)*(uv-.5);
    vec4 mat=viewPlane(views,0,uv,topUV,lod);
    // Upright blades occupy less projected area from directly overhead.
    if(mat.a<(tree ? .30 : mix(.21,.045,views.pole))) discard;
    vec4 detail=viewPlane(views,1,uv,topUV,lod)/mat.a;
    mat.rgb/=mat.a;
    vec3 n=detail.xyz*2.-1.;
    vec2 right=vec2(cos(yaw),sin(yaw));
    n.xy=mat2(right,vec2(-right.y,right.x))*n.xy;
    n=dot(n,n)>.0001 ? normalize(n) : vec3(0,0,1);

    // Invert the tilted orthographic projection used by rasterPlant for
    // the light-space comparison. At the pole depth measures height.
    float pitch=mix(.70710678*views.tilt,1.,views.pole);
    float horizontal=sqrt(max(0.,1.-pitch*pitch));
    float vertical=(1.-2.*uv.y)*dot(extent,vec2(pitch,horizontal));
    float depth=(2.*mat.b-1.)*dot(extent,vec2(horizontal,pitch));
    float toward=horizontal*depth-pitch*vertical;
    vec3 point=vec3(axis*(2.*uv.x-1.)*extent.x+vec2(axis.y,-axis.x)*toward,
                    pitch*depth+horizontal*vertical);
    float visibility=canopyVisibility(asset,point,extent,yaw,lod);
    vec3 pigment;
    if(tree) {
        vec3 wood=asset==1 ? vec3(.67,.60,.47) : vec3(.24,.122,.064);
        pigment=(plantColor(asset)*mat.r*1.5+wood*mat.g)*(.84+.32*fract(surfaceColor.z));
    } else {
        pigment=bladeColor(mat.r,mat.g)*detail.a*1.2*(2.*fract(surfaceColor.z));
    }
    vec3 p=worldPosition+normalize(eye-worldPosition)*depth;
    return vec4(plantSurface(p,n,pigment,visibility),1.);
}

// Quadratic B-spline on the same cell centres as the grass root masks.
// Reuse the four shore samples and read only the five missing neighbours.
// Ignore wet samples (bit 7); class 3 on dry land means concrete.
vec4 classes(uvec4 cells,vec4 w) {
    return vec4(dot(w,vec4(equal(cells,uvec4(0u)))),dot(w,vec4(equal(cells,uvec4(1u)))),
                dot(w,vec4(equal(cells,uvec4(2u)))),dot(w,vec4(equal(cells,uvec4(3u)))));
}
vec4 landWeights(uvec4 cells,vec2 f,ivec2 center) {
    bvec2 first=lessThan(f,vec2(.5));
    ivec2 lo=center-ivec2(not(first)),edge=center+ivec2(1)-2*ivec2(first);
    uvec4 extra=uvec4(mapCell(ivec2(edge.x,lo.y)),mapCell(ivec2(edge.x,lo.y+1)),
                      mapCell(ivec2(lo.x,edge.y)),mapCell(ivec2(lo.x+1,edge.y)))&131u;
    uint corner=mapCell(edge)&131u;
    cells&=131u;
    if(corner<4u && all(equal(cells,uvec4(corner))) && all(equal(extra,uvec4(corner)))) {
        vec4 one=vec4(0.);
        one[corner]=1.;
        return one;
    }
    vec2 t=fract(f+.5);
    vec2 left=.5*(1.-t)*(1.-t),middle=.5+t*(1.-t),right=.5*t*t;
    vec2 a=mix(left,middle,first),b=mix(middle,right,first),e=mix(right,left,first);
    vec4 weights=classes(cells,vec4(a.x,b.x,a.x,b.x)*vec4(a.y,a.y,b.y,b.y))
                +classes(extra,vec4(e.x*a.y,e.x*b.y,e.y*a.x,e.y*b.x));
    if(corner<4u) weights[corner]+=e.x*e.y;
    return weights/max(dot(weights,vec4(1.)),1.e-6);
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

vec4 roofPixel(ivec2 p) {
    p&=ivec2(2047);
    int tile=(p.y>>6)*32+(p.x>>6);
    return unpackUnorm4x8(atlas.cells[int(lighting.flight.y)+4096*tile+(p.y&63)*64+(p.x&63)]);
}

vec4 roofLayer(vec2 uv) {
    vec2 p=uv*64.-.5;
    ivec2 i=ivec2(floor(p));
    vec2 f=fract(p);
    return mix(mix(roofPixel(i),roofPixel(i+ivec2(1,0)),f.x),
               mix(roofPixel(i+ivec2(0,1)),roofPixel(i+ivec2(1)),f.x),f.y);
}

void main() {
    bool terrain=scenePass==0u && surfaceColor.a < -7.5;
    bool tree=scenePass==2u;
    float horizontal=length(worldPosition.xy-camera.eye.xy);
    float range=length(worldPosition-camera.eye.xyz);
    bool building=scenePass==1u && buildingSlot>=0;
    if(lighting.flight.w>=1.) discard;
    if (terrain || building ? horizontal>=lighting.terrainRange.y : outsideWindow(worldPosition,camera.eye.xyz)) discard;
    if(building) {
        // Only newly arrived tiles dissolve in. Keep full coverage all the
        // way to the configured per-instance cutoff, even for one-pixel cards.
        int slot=buildingSlot&2047;
        if(slot>0) {
            int i=slot-1;
            float coverage=lighting.arrivals[i/4][i%4];
            if(coverage<1. && coverage<=fract(52.982*fract(dot(floor(gl_FragCoord.xy),vec2(.06711,.00584))))) discard;
        }
    }
    // Preserve slant range before perspective depth loses precision at km
    // distances. Magnitudes above one use the outer terrain window, below
    // one the detail window. A negative sign still identifies mapped water.
    float km=range*.001/lighting.skyColor.w;
    // Give distant crowns the same atmospheric fade as the ridge behind
    // them. Fading them to sky at the edge of the detail map makes holes.
    bool plant=tree || scenePass==3u || (scenePass==1u && !building &&
               surfaceColor.a < -4.1 && surfaceColor.a > -4.3);
    float tag=plant ? plantRangeBase+km*plantRangeScale :
              (terrain || building) ? min(1.+km,plantRangeBase-1.) : 1./(1.+km);
    if(scenePass==1u && buildingSlot==-5) {
        // Analytic impostor: trim the quad to the inclined prism and light
        // the actual visible face, including when seen almost end-on.
        float grade=uintBitsToFloat(buildingID);
        vec2 x=vec2(cos(surfaceColor.w),sin(surfaceColor.w));
        mat3 basis=mat3(vec3(x,0),vec3(-x.y,x.x,0),vec3(-grade*x,1));
        vec3 ray=normalize(worldPosition-camera.eye.xyz);
        vec3 p=worldNormal*basis,d=ray*basis;
        vec3 inv=mix(vec3(-1.),vec3(1.),greaterThanEqual(d,vec3(0.)))/max(abs(d),vec3(1e-6));
        vec3 mid=-p*inv,extent=surfaceColor.xyz*abs(inv);
        vec3 a=mid-extent,b=mid+extent;
        float hit=max(a.x,max(a.y,a.z));
        if(hit>min(b.x,min(b.y,b.z))) discard;
        int face=hit==a.x ? 0 : hit==a.y ? 1 : 2;
        vec3 normal=normalize(basis[face])*(-sign(inv[face]));
        pixel=vec4(paintedSurface(worldPosition+hit*ray,normal,camera.eye.xyz,vec4(cardGrid,0.),true),tag);
        return;
    }
    if(scenePass==1u && buildingSlot==-2) {
        const int start=buildingStart+6*17;
        Views v=cardViews(start,start+8,surfaceColor.z,surfaceColor.w);
        vec2 uv=surfaceColor.xy,top=.5+.5*vec2(worldNormal.x,-worldNormal.y);
        vec4 mat=viewPlane(v,0,uv,top,2.);
        if(mat.a<.2) discard;
        vec4 detail=viewPlane(v,1,uv,top,2.)/mat.a;
        vec3 local=2.*detail.xyz-1.;
        mat2 rotation=mat2(cardGrid.xy,vec2(-cardGrid.y,cardGrid.x));
        vec3 normal=normalize(vec3(rotation*local.xy,local.z));
        vec3 color=mat.rgb/mat.a;
        float signal=step(.5,fract(lighting.hallMin.w))==step(0.,worldNormal.x) ? cardGrid.z*detail.a : 0.;
        color=mix(color,vec3(1.,.045,.012),signal);
        pixel=vec4(paintedSurface(worldPosition,normal,camera.eye.xyz,vec4(color,signal),true),tag);
        return;
    }
    if(building && buildingSlot>=2048) {
        vec3 n;
        vec4 paint=skylineCard(n);
        pixel=vec4(shadeFacade(n,paint),tag);
        return;
    }
    if(tree || (scenePass==3u && surfaceColor.a>=0.)) {
        pixel=vec4(shadePlant(tree,camera.eye.xyz).rgb,tag);
        return;
    }
    // Keep fine roads and shoreline samples inside the original z13 atlas.
    float detailFade=smoothstep(lighting.ranges.x,lighting.ranges.y,range);
    vec3 n = normalize(worldNormal);
    if(scenePass==0u && surfaceColor.a < -115.) {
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
    if(scenePass==1u && buildingSlot==-3) {
        float stripe=mix(step(.5,fract(6.*paint.x)),.5,smoothstep(.035,.12,fwidth(paint.x)));
        paint=vec4(mix(vec3(.97,.88,.66),vec3(.79,.135,.065),stripe),0.);
    }
    if(scenePass==1u && buildingSlot==-4 && step(.5,fract(lighting.hallMin.w))==cardGrid.x)
        paint=vec4(1.,.045,.012,1.);
    if(scenePass==1u && abs(surfaceColor.a+4.25)<.01)
        paint=vec4(plantColor(clamp(int(surfaceColor.x),0,15))*surfaceColor.y*(.84+.32*fract(surfaceColor.x)),0);
    if(scenePass==3u) paint=vec4(bladeColor(surfaceColor.x,surfaceColor.y)*surfaceColor.z,0);
    if(plant) {
        pixel=vec4(plantSurface(worldPosition,n,paint.rgb,1.),tag);
        return;
    }
    if(scenePass==1u && abs(surfaceColor.a+5.25)<.01) paint=vec4(roofPaint(surfaceColor.xyz),0);
    if(building && surfaceColor.a < -5.5 && surfaceColor.a > -6.5) {
        paint=facade(surfaceColor.xyz,surfaceColor.a < -6.125,buildingID>>23,fwidth(surfaceColor.xy));
        pixel=vec4(shadeFacade(n,paint),tag);
        return;
    }
    if (terrain) {
        ivec2 c = ivec2(floor(surfaceColor.xy*512.));
        uint slot=mapSlot(c);
        // A shorter adaptive range must not replace a resident river with
        // an empty horizon tile. Only fall back inside the z13 footprint.
        if(detailFade>0. && range<.5*lighting.skyDirection.w) {
            ivec2 parent=ivec2(floor(surfaceColor.xy*.25))&7;
            int h=parent.y*8+parent.x,d=int(slot>>18u);
            if((lighting.tileMask[h/32]&(1u<<(h%32)))==0u &&
               (lighting.tileMask[2+d/32]&(1u<<(d%32)))!=0u)
                detailFade=smoothstep(lighting.skyDirection.w/2.4,.5*lighting.skyDirection.w,range);
        }
        // Cross-fade resolutions, not materials. Only transport ends at
        // the near atlas boundary. Keep both sets of taps for dry land.
        uvec4 cells=uvec4(0u),coarseCells=uvec4(0u);
        vec2 cellFraction=vec2(0.),coarseFraction=vec2(0.);
        float distanceToBank=0.;
        if(detailFade<1.) distanceToBank=shore(surfaceColor.xy,cells,cellFraction);
        if(detailFade>0.)
            distanceToBank=mix(distanceToBank,horizonShore(surfaceColor.xy,coarseCells,coarseFraction),detailFade);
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
        vec4 cover=vec4(0.);
        if(detailFade<1.) cover=landWeights(cells,cellFraction,c);
        if(detailFade>0.) {
            vec2 f=smoothstep(vec2(0.),vec2(1.),coarseFraction);
            vec4 coarse=classes(coarseCells,vec4(1.-f.x,f.x,1.-f.x,f.x)*vec4(1.-f.y,1.-f.y,f.y,f.y));
            cover=mix(cover,coarse/max(dot(coarse,vec4(1.)),1.e-6),detailFade);
            // Either resolution can be entirely wet near mismatched banks.
            cover/=max(dot(cover,vec4(1.)),1.e-6);
        }
        float paved=cover.w;
        vec3 base=cover.y*plantColor(16)+cover.z*plantColor(17);
        if(cover.x+paved>0.) {
            float mottling=0.,grain=0.;
            if(footprint<15.) mottling=ridgeNoise(surfaceColor.xy,128.)*(1.-smoothstep(4.,15.,footprint));
            if(footprint<.55) grain=ridgeNoise(surfaceColor.xy,4096.)*(1.-smoothstep(.15,.55,footprint));
            vec3 dirt=mix(vec3(.43,.32,.205),vec3(.36,.31,.26),surfaceColor.z)
                     +.085*mottling+.07*grain;
            vec3 concrete=(vec3(.51,.505,.48)+.043*mottling+.05*grain)*(1.-.19*lighting.ambient.w);
            float beyond=km*1000.-lighting.aerial.w;
            if(paved>0. && lighting.aerial.w>0. && beyond>0.) {
                vec4 roofs=roofLayer(surfaceColor.xy);
                concrete+=smoothstep(0.,250.,beyond)*(roofs.rgb-roofs.a*concrete);
            }
            base+=cover.x*dirt+paved*concrete;
        }
        vec2 mudSlope=vec2(0.);
        // Same workshop-metre hollows and precipitation as the wheel solver.
        // No texture allocation or state on the streaming tiles. Transport
        // draws afterwards, leaving concrete and asphalt free of soil.
        if(range<180.*lighting.skyColor.w && distanceToBank<0. && paved<1.) {
            float u=dot(local,vec2(.23,.18)),v=dot(local,vec2(-.07,.29));
            float hollows=sin(u)*cos(v);
            float moisture=.39+.47*hollows+.10*sin(dot(local,vec2(.77,-.38)))+.28*lighting.ambient.w;
            float nearFade=(1.-paved)*(1.-smoothstep(80.,180.,range/lighting.skyColor.w));
            // Gradient of Mud::roughness in metres. Avoid extra DEM triangles
            // and filter out the shorter wavelengths before they can shimmer.
            const vec2 a=vec2(.85,1.31),b=vec2(1.76,-.63),c=vec2(3.41,2.17);
            float pa=dot(local,a),pb=dot(local,b);
            mudSlope=nearFade*(1.-smoothstep(.2,.7,footprint))*
                (.022*(a*cos(pa)*sin(pb)+b*sin(pa)*cos(pb))+.008*c*cos(dot(local,c)));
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
                float fade=(1.-paved)*(1.-smoothstep(12.,15.,radius))*(1.-smoothstep(.06,.3,footprint));
                float groove=smoothstep(.0005,.016,-relief.x);
                float berm=smoothstep(.0005,.009,relief.x);
                float wet=clamp(moisture-3.*relief.x,0.,1.);
                vec3 packedSoil=mix(vec3(.25,.15,.085),vec3(.105,.058,.032),wet)+.05*grain;
                vec3 bankSoil=vec3(.30,.175,.094)+.065*grain;
                base=mix(base,bankSoil,fade*berm);
                base=mix(base,mix(packedSoil,reflection,.42*pond),fade*groove);
                mudSlope+=fade*relief.yz*(1.-.75*pond*groove);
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
        }
        float emission=0.;
        if(detailFade<1.) {
            vec3 ground=base;
            // After the z13 atlas and horizon masks: 32x32 directory,
            // then up to nine z14 airfield records. Replace only supplied
            // classes so missing data keeps its z13 fallback, not a hole.
            const uint directory=64u*262144u+64u*65536u;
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
