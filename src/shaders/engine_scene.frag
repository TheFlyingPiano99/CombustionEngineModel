#version 450
#extension GL_GOOGLE_include_directive : require
// ScenePass: 0 ordinary scene, 1 opaque scenery, 2 tree cards, 3 grass, 7 terrain.
layout(constant_id=0) const uint scenePass=0u;
layout(location = 0) in vec3 interpolatedPosition;
vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(location = 3) flat in uint buildingID;
layout(location = 4) flat in int buildingSlot;
layout(location = 5) flat in vec3 cardGrid;
layout(location = 6) in float shoreDetail;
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

// The same enamel artwork is evaluated on the solid board and its
// billboard. Codes 40..63 extend the runway stencil with Latin accents.
float roadGlyph(uint code,vec2 p) {
    if(code<=36u) return stencil(code,p);
    if(code==37u) return float(abs(p.x)<.38 && abs(p.y)<.06);
    if(code==38u) return float(abs(p.x)<.09 && abs(p.y-.38)<.13);
    if(code==39u) return float(length(p-vec2(0,-.42))<.10);
    const uint bases[24]=uint[](11,15,19,25,25,25,31,31,31,11,11,15,
                                19,25,31,11,15,19,25,31,13,24,11,11);
    uint k=code-40u;
    if(p.y<.51) return stencil(bases[k],p);
    p.y-=.67;
    if(k==4u || k==7u || k==9u) return float(length(vec2(abs(p.x)-.24,p.y))<.105);
    if(k==5u || k==8u) p.x=abs(p.x)-.23;
    if(k>=10u && k<=14u) p.x=-p.x;
    if(k>=15u && k<=19u) p.x=.18-abs(p.x);
    return float(abs(p.x-p.y)<.11 && abs(p.y)<.115);
}
float boardText(vec2 p,int count,uvec4 words) {
    float x=(p.x*.5+.5)*float(count);
    if(x<0. || x>=float(count) || count==0) return 0.;
    int i=int(x);
    uint code=(words[i/4]>>(6*(i%4)))&63u;
    return roadGlyph(code,vec2(1.25*(fract(x)-.5),p.y));
}
vec3 roadSignPaint() {
    int kind=int(round(surfaceColor.z)),count=int(round(surfaceColor.w));
    vec2 p=surfaceColor.xy,a=abs(p);
    bool town=kind==3 || kind==4;
    float w=town ? .17+.12*float(max(count,4)) : .54;
    float edge=kind==0 ? max(p.y-.71,.8660254*a.x-.5*p.y-.47) :
               kind==1 ? max(max(a.x,a.y),.7071068*(a.x+a.y))-.91 :
               kind==2 ? length(p)-.91 : max((a.x-(town ? .98 : .72))*w/.54,a.y-(town ? .69 : .94));
    const vec3 red=vec3(.82,.065,.044),cream=vec3(.98,.917,.71),ink=vec3(.027,.073,.079);
    const vec3 bronze=vec3(.68,.4,.14),teal=vec3(.065,.24,.21);
    float aa=clamp(fwidth(edge),.01,.22);
    if(edge>0.) {
        if(buildingSlot>-9 || a.x*w>.065 || p.y< -3.72 || p.y>1.08) discard;
        return p.y>.87 ? bronze : p.y< -2.78 ? teal : vec3(.38,.21,.095);
    }
    bool back=buildingSlot==-8 || buildingSlot==-10;
    if(back) return edge>-.045 ? bronze : mix(teal,vec3(.32,.38,.34),.6+.22*p.y);
    vec3 paint=cream;
    if(kind==0 || kind==2) paint=mix(cream,red,smoothstep(-.18-aa,-.18+aa,edge));
    if(kind==1) paint=edge>-.086 && edge<-.02 ? cream : red;
    if(town || kind==5) paint=edge>-.102 && edge<-.045 ? ink : cream;
    if(kind!=0) {
        uvec4 letters=uvec4(uvec3(cardGrid),buildingID);
        float textWidth=town ? .89 : kind==1 ? .81 : count==3 ? .71 : .54;
        float textHeight=town ? .47 : kind==1 ? .42 : .70;
        float label=boardText(vec2(p.x/textWidth,(p.y+(kind==5 ? .31 : 0.))/textHeight),count,letters);
        if(kind==5) {
            // SPEED / LIMIT
            label=max(label,boardText(vec2(p.x/.55,(p.y-.59)/.21),5,
                uvec4(29u|(26u<<6)|(15u<<12)|(15u<<18),14,0,0)));
            label=max(label,boardText(vec2(p.x/.55,(p.y-.31)/.21),5,
                uvec4(22u|(19u<<6)|(23u<<12)|(19u<<18),30,0,0)));
        }
        paint=mix(paint,kind==1 ? cream : ink,label);
    }
    if(kind==4 && abs(p.y-.64*p.x)<.082) paint=red;
    // Raised brass edging, enamel highlight and two rivets.
    if(edge>-.021) paint=bronze;
    if(kind!=0 && length(vec2(p.x*w,a.y-(town ? .52 : .79)))<.017) paint=bronze;
    return paint*(.96+.045*p.y+.035*smoothstep(-.15,.06,p.y-.26*p.x));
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

float soilMoisture(vec2 p,float rain,out float pond,out float grain);

// A partial cut stores the dash phase and layer with the interval list
// at the end of this transport slot. Resolve them for seam queries too.
bool outsideRouteMesh() {
    return lighting.roadPatch.w==0. && lighting.roadPatch.z>0. &&
           distance(worldPosition.xy,lighting.roadPatch.xy)>=lighting.roadPatch.z;
}
// CPU paint intervals may outlive their GPU slice. Only suppress a
// stroke when the fragment has an uploaded owner in this frame.
int uploadedRoute() {
    if(lighting.roadPatch.w!=0. || lighting.roadPatch.z<=0. || outsideRouteMesh()) return 0;
    for(int i=0;i<lighting.routeCoverage.length();++i) {
        vec4 patchArea=lighting.routeCoverage[i];
        if(patchArea.z<=0.) break;
        vec2 d=abs(worldPosition.xy-patchArea.xy);
        if(patchArea.w>0. ? dot(d,d)<=patchArea.z*patchArea.z : max(d.x,d.y)<=patchArea.z)
            return patchArea.w<0. ? -1 : 1;
    }
    return 0;
}
uint routeFlags(uint flags,bool uncovered) {
    // Restore complete strokes beyond the uploaded slice.
    if((flags&35840u)==35840u) return uncovered?flags&~35840u:32768u;
    return flags;
}
bool paintedAt(uint start,float t,inout uint flags,bool uncovered) {
    if((flags&32768u)==0u) return true;
    if(flags==32768u) return false;
    uint at=start+196608u-(flags>>16);
    uint header=atlas.cells[at];
    if(!uncovered) for(uint k=1u;k<=(header&65535u);++k) {
        vec2 bounds=unpackUnorm2x16(atlas.cells[at-k]);
        if(t>=bounds.x && t<=bounds.y) return false;
    }
    flags=(flags&32767u)|(header&0xffff0000u);
    return true;
}

// On an unbuffered seam the two ways need not share an atlas slot.
// Only rail fragments within a road half-width of an edge need this
// lookup. Sample the neighbouring boundary bin, not its infinite lines.
float seamPanel(vec2 p,ivec2 stepTile,vec2 track,uint layer,float scale,bool uncovered) {
    uint start=mapSlot((ivec2(floor(surfaceColor.xy))+stepTile)*512)+65536u;
    vec2 local=p-512.*vec2(stepTile);
    uvec2 bin=uvec2(clamp(local*.25,vec2(0.),vec2(127.)));
    uint range=atlas.cells[start+bin.y*128u+bin.x];
    float edge=1e6;
    for(uint j=0u;j<(range&255u);++j) {
        uint s=start+atlas.cells[start+(range>>8)+j];
        uint flags=routeFlags(atlas.cells[s+2u],uncovered);
        if((flags&3840u)!=0u || flags==32768u) continue;
        vec2 a=endpoint(atlas.cells[s]),d=endpoint(atlas.cells[s+1u])-a;
        if(abs(track.x*d.y-track.y*d.x)<1e-6) continue;
        float t=clamp(dot(local-a,d)/max(dot(d,d),.0001),0.,1.);
        if(!paintedAt(start,t,flags,uncovered) || (flags>>28)!=layer) continue;
        edge=min(edge,length(local-a-t*d)*scale-.5*float(flags&255u));
    }
    return edge;
}

// Evaluate the actual centerlines on the elevation mesh. This keeps painted
// lines and track beds flush with slopes without extra geometry or z fighting.
vec3 transportation(uint start, vec2 p, vec2 rise, float equator, vec3 base, float footprint,uint replaced,inout float emission,
                    inout vec2 mudSlope,vec2 rain,inout vec2 response) {
    uvec2 bin=uvec2(p*.25);
    uint range=atlas.cells[start+bin.y*128u+bin.x];
    uint mask=atlas.cells[start+16385u];
    if(mask!=0u) {
        uint cell=uint(p.y)*512u+uint(p.x);
        uint area=(atlas.cells[start+mask+cell/16u]>>(2u*(cell%16u)))&3u;
        if(area!=0u && (replaced&(1u<<(area-1u)))!=0u) area=0u;
        if(area!=0u) {
            mudSlope=vec2(0.);
            response=rain.x*(area==1u ? concreteRain : asphaltRain);
        }
        if(area==1u) base=vec3(.46,.45,.42);
        if(area==2u) base=vec3(.245,.255,.26);
        if(area==3u) base=vec3(.175,.185,.195);
    }
    if (range==0u) return base;
    float scale=uintBitsToFloat(atlas.cells[start+16384u]);
    // WGS-84 meridional / prime-vertical radius ratio (see routeAt).
    float north=1.-.00669438*(scale/equator)*(scale/equator);
    float edge=1e6, lateral=0., along=0., width=0.;
    uint best=0u, bestPriority=0u, record=0u;
    float trackX=0.,trackY=0.,segmentLength=0.;
    float taxiDistance=1e6,crossingEdge=1e6,roadEdge=1e6;
    // Curve inspection reads the same atlas entries and coverage as paint.
    bool inspectCurves=lighting.roadPatch.w< -1.5;
    float nearestCurve=1e6;
    bool railCurve=false;
    bool meshRoads=distance(worldPosition,lighting.roadPatch.xyz)<lighting.roadPatch.w;
    int owner=uploadedRoute();
    bool cellMesh=owner<0;
    bool uncovered=owner==0 && lighting.roadPatch.w==0.;
    uint crossingRoad=0u;
    vec2 trackDirection=vec2(0.);
    for (uint j=0u; j<(range&255u); ++j) {
        uint s=start+atlas.cells[start+(range>>8)+j];
        uint flags=routeFlags(atlas.cells[s+2],uncovered);
        if(flags==32768u || (flags&3072u&(replaced<<7u))!=0u) continue;
        if((cellMesh || (lighting.roadPatch.w<0. && !inspectCurves)) && (flags&3072u)==0u) continue;
        vec2 a=endpoint(atlas.cells[s]), d=endpoint(atlas.cells[s+1])-a;
        float t=clamp(dot(p-a,d)/max(dot(d,d),.0001),0.,1.);
        float dist=length(p-a-t*d)*scale;
        if(inspectCurves && (flags&3072u)==0u) {
            if(dist<nearestCurve && paintedAt(start,t,flags,uncovered)) {
                nearestCurve=dist;
                railCurve=(flags&256u)!=0u;
            }
            continue;
        }
        float halfWidth=.5*float(flags&255u);
        // flags encode the width along the banked cross-section. Convert
        // horizontal distances to surface metres for edges and markings.
        if((flags&3072u)==0u) {
            vec2 across=vec2(-d.y,d.x/north);
            float run2=max(dot(across,across),.0001);
            float dz=dot(rise,vec2(across.x,across.y/north))/scale;
            dist*=sqrt(max(dot(d,d),.0001)/run2*(1.+min(.01,dz*dz/run2)));
        }
        float margin=dist-halfWidth;
        if((flags&2048u)!=0u) {
            // Square runway ends instead of the rounded joins used by roads.
            vec2 axis=d/max(length(d),.0001);
            float y=dot(p-a,axis);
            margin=max(abs(dot(p-a,vec2(-axis.y,axis.x)))*scale-halfWidth,
                       max(-y,y-length(d))*scale);
        }
        if (margin>.95) continue;
        if(!paintedAt(start,t,flags,uncovered)) continue;
        // The pavement or the track can span several short map segments.
        // Only one of the two needs to contain the centreline intersection.
        if((flags&3840u)==0u && margin<crossingEdge) {
            crossingEdge=margin;
            crossingRoad=flags;
        }
        // Keep the crossing metadata for rails, and the airfield layer.
        // Suppress *only* road paint inside the resident fine mesh.
        if(meshRoads && (flags&3328u)==0u) continue;
        if((flags&1024u)!=0u) taxiDistance=min(taxiDistance,dist);
        // A solid surface always wins over a neighboring antialias fringe.
        // Rank road interiors by carriageway width BEFORE distance.
        // Otherwise the rounded end of a side street wins a wedge of
        // the main road, cutting its divider. Rails and airfields retain
        // their own priority; a bridge tag alone is not a wider road.
        uint priority=flags&3328u;
        if(priority==0u) {
            priority=flags&255u;
            if((flags&4096u)==0u) roadEdge=min(roadEdge,margin);
        }
        if(margin<=0.) priority+=4096u;
        if (priority<bestPriority || (priority==bestPriority && margin>=edge)) continue;
        bestPriority=priority;
        best=flags;
        trackDirection=d;
        width=halfWidth;
        lateral=dist;
        edge=margin;
        along=t*length(d)*scale+float((flags>>16)&4095u)/256.;
        if((flags&3072u)!=0u) {
            record=s;
            segmentLength=length(d)*scale;
            vec2 axis=d/max(length(d),.0001);
            trackX=dot(p-a,vec2(-axis.y,axis.x))*scale;
            trackY=dot(p-a,axis)*scale;
        }
    }
    if(inspectCurves && nearestCurve<1.95) {
        float line=clamp(footprint,.075,1.25);
        vec3 colour=railCurve?vec3(.745,.569,1.):vec3(.184,.878,.949);
        return mix(colour,base,smoothstep(.45*line,1.55*line,nearestCurve));
    }
    if (best==0u) return base;
    if((best&512u)!=0u || ((best|crossingRoad)&16384u)==0u ||
       (best>>28)!=(crossingRoad>>28) ||
       ((best>>28)==8u && (best&crossingRoad&16384u)==0u)) crossingEdge=1e6;
    if((best&3840u)==256u && crossingEdge>=.95 && (best>>28)!=8u) {
        vec2 boundary=min(p,512.-p)*scale;
        ivec2 stepTile=ivec2(sign(p-256.));
        if(boundary.x<8.) crossingEdge=seamPanel(p,ivec2(stepTile.x,0),trackDirection,best>>28,scale,uncovered);
        if(boundary.y<8.) crossingEdge=min(crossingEdge,seamPanel(p,ivec2(0,stepTile.y),trackDirection,best>>28,scale,uncovered));
        if(max(boundary.x,boundary.y)<8.) crossingEdge=min(crossingEdge,seamPanel(p,stepTile,trackDirection,best>>28,scale,uncovered));
    }
    float aa=clamp(footprint*.55,.035,.94);
    // Draw the shoulder only around the union of paved carriageways.
    if((best&7424u)==0u) edge=roadEdge;
    float outside=smoothstep(-aa,aa,edge);
    mudSlope*=outside;
    vec2 coating=(best&4096u)!=0u ? vec2(.43,.23)*rain.y : asphaltRain*rain.x;
    if((best&256u)!=0u) coating=rain.x*mix(vec2(.28,.12),concreteRain,
        1.-smoothstep(.12-aa,.12+aa,crossingEdge));
    response=mix(coating,response,outside);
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
        // Distant counterpart of the precast panels and inner flangeways.
        if(crossingEdge<.95) {
            vec3 slab=mix(vec3(.39,.375,.34),vec3(.26,.26,.25),smoothstep(1.-aa,1.1+aa,lateral));
            slab=mix(slab,vec3(.095,.075,.06),detail*(1.-smoothstep(.06,.06+aa,abs(lateral-.70))));
            paint=mix(paint,slab,1.-smoothstep(.12-aa,.12+aa,crossingEdge));
        }
        float rail=1.-smoothstep(.035,.035+aa,abs(lateral-.7525));
        paint=mix(paint,vec3(.77,.74,.66),detail*rail);
    } else if ((best&4096u)!=0u) {
        paint=vec3(.43,.34,.23);
        // A mapped dirt track can override concrete land cover. Do not
        // inherit the paving's rain response or paint over wet hollows.
        if(rain.y>0. && footprint<.7) {
            float pond,grain;
            float moisture=soilMoisture(worldPosition.xy/lighting.skyColor.w,rain.y,pond,grain);
            float mud=rain.y*smoothstep(.35,.82,moisture)*(1.-smoothstep(.2,.7,footprint));
            paint=mix(paint,vec3(.24,.155,.095)+.025*grain,mud);
            response.y=mix(response.y,1.,pond*mud*(1.-outside));
        }
    } else {
        // Same albedo and center paint as the bridge deck and its cards.
        paint=vec3(.24,.25,.26);
        float stripe=step(3.,mod(along,6.))*(1.-smoothstep(.08,.08+aa,lateral));
        paint=mix(paint,vec3(.94,.83,.56),detail*stripe);
    }
    vec3 rim=vec3(.48,.43,.35);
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

vec2 roomLighting(uint faceSeed,ivec2 cell,float night) {
    // All uses and all mesh LODs share the same local-time occupancy schedule.
    vec4 clock=lighting.rooms;
    uvec2 bayId=uvec2(max(cell,ivec2(0)));
    uint key=faceSeed^(bayId.x*73856093u+bayId.y*19349663u);
    float room=float((key*2654435761u)>>8u)/16777216.;
    // Night workers keep the same rooms when the daily schedule rolls over.
    float late=night*step(.96,room);
    if(clock.y<=0.) return vec2(room,late);
    uint date=uint(clock.w)*1664525u+uint(clock.z)*1013904223u;
    uvec4 h=(key^date)+uvec4(3u,19u,51u,104u);
    h=(h^(h>>16u))*0x7feb352du;
    h=(h^(h>>15u))*0x846ca68bu;
    vec4 schedule=vec4(h>>8u)/16777216.;
    float start=mix(5.+2.5*schedule.x,16.+3.*schedule.x,clock.z);
    float end=mix(7.6+2.35*schedule.y,20.+2.95*schedule.y,clock.z);
    float occupied=step(schedule.z,mix(.45,.69,clock.z))*smoothstep(start,start+.025,clock.x)
                  *(1.-smoothstep(end,end+.025,clock.x));
    float lit=occupied*smoothstep(.72*schedule.w,.72*schedule.w+.26,clock.y);
    return vec2(room,max(lit,late));
}

// Sample one room per group of unresolved bays. Only coarsen the axes
// that need it: a foreshortened wall can still have distinct floors.
float windowGroup(vec2 data,vec2 footprint,vec2 inner,vec2 pitch,uint faceSeed,float night) {
    vec2 uv=data/pitch;
    vec2 width=max(footprint/pitch,vec2(.001));
    vec2 radius=mix(inner,min(inner*.7,vec2(.20,.17)),greaterThan(pitch,vec2(1)));
    // Integrate the rectangle over the pixel, even for subpixel windows.
    vec2 overlap=clamp((radius-abs(fract(uv)-.5))/width+.5,vec2(0),min(vec2(1),2.*radius/width));
    ivec2 cell=ivec2(floor(uv)*pitch+floor(.5*pitch));
    return overlap.x*overlap.y*roomLighting(faceSeed,cell,night).y;
}

// Pixel footprint in bays, shared by the detailed and grouped lights.
const float groupStart=.35,groupEnd=.6;

// Blend fixed grids in bay space, not screen space. Split the transition
// into the current grid, the more compressed axis doubled, and both doubled.
float distantWindows(vec2 data,vec2 footprint,vec2 inner,float span,uint faceSeed,float night) {
    const float maxPitch=16.;
    if(span>=groupEnd*maxPitch) return 0.;
    ivec2 level=ivec2(log2(max(2.*footprint/groupEnd,vec2(1))));
    vec2 pitch=vec2(ivec2(1)<<level);
    vec2 t=smoothstep(groupStart,groupEnd,footprint/pitch);
    float lo=min(t.x,t.y),hi=max(t.x,t.y);
    vec2 mid=pitch*(t.x>t.y ? vec2(2,1) : vec2(1,2));
    float result=0.;
    // The full-resolution term comes from the actual glazing in facade().
    if(any(greaterThan(level,ivec2(0)))) result+=(1.-hi)*windowGroup(data,footprint,inner,pitch,faceSeed,night);
    if(hi>lo) result+=(hi-lo)*windowGroup(data,footprint,inner,mid,faceSeed,night);
    if(lo>0.) result+=lo*windowGroup(data,footprint,inner,2.*pitch,faceSeed,night);
    return result*(1.-smoothstep(groupStart,groupEnd,span/maxPitch));
}

vec4 facade(vec2 data,bool tower,uint face,vec2 footprint,vec3 grid) {
    // Glazing, trim and plaster are masks on one opaque wall. No offset
    // decals or second coplanar surface, even when viewed edge-on.
    uint region=(buildingID>>10)&15u,kind=(buildingID>>14)&7u;
    uint faceSeed=(buildingID&1023u)+face*65536u;
    float variation=float(buildingID&1023u)/1023.;
    bool glassFront=tower || kind==office;
    bool shed=!tower && kind==industrial;
    bool alpine=(buildingID&(1u<<17))!=0u;
    bool coast=(buildingID&(1u<<18))!=0u;
    vec2 p=fract(data)-.5;
    vec2 aa=clamp(.55*footprint,.001,.35);
    float span=max(footprint.x,footprint.y);
    float visibility=1.-smoothstep(.6,1.15,span);
    float fine=1.-smoothstep(.035,.18,span);
    vec3 wall=housePaint(region,variation);
    if(glassFront) wall=mix(wall,mix(vec3(.15,.23,.29),vec3(.38,.48,.54),variation),tower ? .83 : .64);
    if(shed) wall=mix(wall,vec3(.48,.51,.51),.6);
    if(data.y<0.) return vec4(wall,0.);
    // Both representations reserve one whole ground-floor bay on +Y.
    // Never interpolate the count: on a two-bay wall even a one-ulp
    // error could switch between a window and a door within a triangle.
    // For an even count pick one of the two central bays, not their seam.
    int bays=int(grid.x);
    int entry=(bays-1+int(buildingID&1u))/2;
    ivec2 cell=ivec2(floor(data));
    bool entranceBay=face==2u && (buildingID&(1u<<22))==0u && cell.y==0 && cell.x==entry;
    vec2 outer=glassFront ? vec2(.48,.355+.064*variation) : shed ? vec2(.407,.16)
               : region==arid ? vec2(.22,.255) : vec2(.245+.08*variation,.31);
    vec2 inner=outer-(glassFront ? vec2(.021,.017) : vec2(.036,.031));
    vec3 unlit=glassFront ? mix(vec3(.065,.16,.24),vec3(.23,.41,.53),variation) : vec3(.08,.16,.21);
    float night=(glassFront || kind==apartments) ? 1.-smoothstep(-.10,-.02,lighting.skyDirection.z) : 0.;
    float coverage=4.*inner.x*inner.y;
    vec3 filtered=mix(wall,unlit+.045,coverage);
    // Average only the unlit materials. Averaging occupancy into every
    // pixel turns the entire wall into a light, especially on offices.
    float sillOffset=shed ? .17 : 0.;
    float lights=0.;
    if(!entranceBay && span>groupStart && (lighting.rooms.y>0. || night>0.))
        lights=distantWindows(data-vec2(0.,sillOffset),footprint,inner,span,faceSeed,night);
    if(visibility==0.) return entranceBay ? vec4(wall,0.) : vec4(filtered,.72*lights);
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
    if(entranceBay) {
        // Keep the frame inside the opening's bay even on narrow fronts.
        // The sill is at the threshold; nothing in this cell can light
        // up or acquire shutters, including the subpixel room fallback.
        vec2 metres=shed ? vec2(3.6,3.8) : glassFront ? vec2(1.8,2.4) : vec2(1.04,2.12);
        vec2 halfDoor=min(.5*metres/grid.yz,vec2(.405,.445));
        vec2 q=vec2(data.x-float(entry)-.5,data.y-halfDoor.y);
        float frame=windowRect(q,halfDoor+.095/grid.yz,aa);
        float door=windowRect(q,halfDoor,aa);
        vec3 timber=mix(vec3(.20,.095,.044),vec3(.11,.23,.22),variation);
        vec3 jamb=mix(wall,vec3(.11,.075,.05),frame);
        float panel=windowRect(q,halfDoor*vec2(.79,.86),aa);
        vec3 entrance=mix(jamb,timber*(.8+.2*panel),door);
        float knob=windowRect(q-vec2(halfDoor.x-.11/grid.y,-.02),.04/grid.yz,aa);
        entrance=mix(entrance,vec3(.9,.65,.26),knob*fine);
        return vec4(mix(wall,entrance,visibility),0.);
    }
    p.y-=sillOffset;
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

    vec2 room=roomLighting(faceSeed,cell,night);
    vec3 glass=unlit+room.x*.09;
    lights+=glazing*room.y*(1.-smoothstep(groupStart,groupEnd,span));
    return vec4(mix(filtered,mix(casing,glass,glazing),visibility),.72*lights);
}

// The emission mask is already filtered; apply it once, after shading.
vec3 shadeFacade(vec3 n,vec4 paint) {
    vec3 wall=paintedSurface(worldPosition,n,camera.eye.xyz,vec4(paint.rgb,0.),true);
    float warmth=float(buildingID&1023u)/1023.;
    return mix(wall,mix(vec3(1.,.55,.20),vec3(1.,.85,.60),warmth),paint.a);
}

#include "plant_samples.glsl"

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
const float roofRise=2.*.26; // skylineGeometry, in unit-box coordinates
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
    float wallFraction=tower ? 1. : form==2 ? .94 : 1.-.5*roofRise;
    if(form==2 && hit.z>2.*wallFraction-1.) return vec4(roofPaint(vec3(0,0,2)),0.);
    uint id=endWall ? (hit.x>0. ? 0u : 1u) : (hit.y>0. ? 2u : 3u);
    float bays=endWall ? cardGrid.y : cardGrid.x;
    float column=.5+.5*(endWall ? hit.y : hit.x);
    float row=.5*(1.+hit.z)*cardGrid.z/wallFraction;
    // Differentiate the ray/plane intersection for this wall alone.
    int axis=endWall ? 0 : 1;
    vec3 footprint=(abs(dx-ray*(dx[axis]*inv[axis]))+abs(dy-ray*(dy[axis]*inv[axis])))*(.5*(1.+t))/extent;
    vec2 pixels=vec2(footprint[1-axis]*bays,footprint.z*cardGrid.z/wallFraction);
    vec2 baySize=2.*vec2(extent[1-axis],extent.z*wallFraction)/(lighting.skyColor.w*vec2(bays,cardGrid.z));
    vec4 wall=facade(vec2(column*bays,row),tower,id,pixels,vec3(bays,baySize));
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
    return vegetation(index,worldPosition.z).rgb;
}
vec3 bladeColor(float t,float seed) {
    vec3 light=mix(vec3(.30,.39,.30),vec3(1.25,1.22,1.04),t);
    return plantColor(32)*(light+vec3(.30,.10,-.09)*(seed-.5))*(1.-.17*lighting.wetness.y);
}

// Compare against the eight directional canopy depth captures.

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
    vec4 caster=plantPlane(2,sideFrame(asset)+int(sector),uv,min(3.,lod));
    float gap=caster.r/max(caster.a,.001)-z;
    float bias=.008+.006*exp2(min(3.,lod));
    float blocker=asset<64 ? mix(caster.g,caster.a,vegetation(asset%32,worldPosition.z).w) : caster.a;
    return 1.-blocker*smoothstep(bias,3.*bias,gap);
}

// Linear albedos in foliage::Species order. Both live wood and its
// orthographic captures modulate this palette with the same bark tiles.
const vec3 barkColor[32]=vec3[](
    vec3(.217,.128,.077),vec3(.69,.64,.53),  vec3(.235,.161,.112),vec3(.17,.098,.064),  // oak to spruce
    vec3(.218,.168,.132),vec3(.227,.112,.063),vec3(.27,.118,.059),vec3(.29,.145,.087),
    vec3(.167,.112,.08), vec3(.289,.137,.076),vec3(.252,.205,.135),vec3(.37,.242,.127), // cypress to palm
    vec3(.329,.355,.125),vec3(.174,.092,.047),vec3(.295,.223,.171),vec3(.25,.234,.148),
    vec3(.304,.268,.227),vec3(.194,.135,.087),vec3(.365,.175,.087),vec3(.338,.14,.08), // beech to dawn redwood
    vec3(.308,.096,.047),vec3(.524,.427,.309),vec3(.173,.109,.081),vec3(.281,.178,.1),
    vec3(.31,.18,.079),  vec3(.185,.126,.093),vec3(.284,.184,.117),vec3(.211,.125,.082), // date palm to hawthorn
    vec3(.183,.082,.043),vec3(.308,.154,.082),vec3(.214,.112,.066),vec3(.269,.192,.11));

vec3 barkSurface(int species,vec3 chart,inout vec3 n) {
    // Differentiate the unwrapped chart, never fract(uv). The 8px
    // periodic apron remains at least half a texel through mip four.
    vec2 dx=dFdx(chart.xy),dy=dFdy(chart.xy);
    vec3 px=dFdx(worldPosition),py=dFdy(worldPosition);
    float footprint=112.*max(length(dx),length(dy));
    float strength=chart.z*(1.-smoothstep(10.,24.,footprint));
    vec3 base=barkColor[species];
    if(strength<=.001) return base;
    float lod=clamp(log2(max(footprint,1.)),0.,4.);
    vec2 uv=(8.+112.*fract(chart.xy))/128.;
    float tone=plantPlane(3,species,uv,lod).b*1.5;
    if(footprint<3.) {
        // A second, finer layer of longitudinal fibres breaks up tiling
        // close to the camera. Integer turns preserve the angular seam.
        vec2 fine=(8.+112.*fract(chart.xy*vec2(4.,2.71)))/128.;
        float fineLod=clamp(log2(max(4.*footprint,1.)),0.,4.);
        float grain=plantPlane(3,6,fine,fineLod).b*1.5; // cedar fibres
        tone*=1.+.32*(grain-1.)*(1.-smoothstep(1.,3.,footprint));
    }
    // Recover the direction of increasing V on the deformed surface.
    // Avoid a tangent stream and avoid dividing by degenerate cap UVs.
    vec3 along=(dx.x*py-dy.x*px)*sign(dx.x*dy.y-dx.y*dy.x);
    along-=n*dot(along,n);
    float l2=dot(along,along);
    if(l2>1.e-24 && footprint<12.) {
        along*=inversesqrt(l2);
        vec2 slopes=vec2(plantPlane(4,species,uv,lod).b,plantPlane(5,species,uv,lod).b);
        slopes=(slopes-128./255.)*1.6*strength*(1.-smoothstep(5.,12.,footprint));
        n=normalize(n+cross(along,n)*slopes.x+along*slopes.y);
    }
    return base*mix(1.,tone,strength);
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
    Views views=cardViews(sideFrame(asset),plantAssets*8+asset*9,view,surfaceColor.a);
    // The pole is a single model-aligned image. Undo the rotation of the
    // facing quad so flying past the zenith cannot spin the texture.
    float angle=view*.7853981634;
    vec2 axis=vec2(cos(angle),sin(angle));
    vec2 topUV=.5+mat2(axis.x,-axis.y,axis.y,axis.x)*(uv-.5);
    vec4 mat=viewPlane(views,0,uv,topUV,lod);
    // Upright blades occupy less projected area from directly overhead.
    float threshold=tree ? mix(.30,.075,smoothstep(3.,6.,lod)) : mix(.21,.045,views.pole);
    if(mat.a<threshold) discard;
    vec4 detail=viewPlane(views,1,uv,topUV,lod);
    vec4 foliage=tree ? vegetation(asset%32,worldPosition.z) : vec4(1.);
    // Each sightline can cross many leaves. Sample its longest-lived
    // blade, not an unrelated per-pixel coin toss that punches holes
    // straight through deep crowns at partial seasonal density.
    float keep=1.;
    if(tree && cardGrid.y<1.) {
        if(cardGrid.y<=0.) keep=0.;
        else {
            float persistence=viewPlane(views,2,uv,topUV,lod).b/mat.a;
            float band=mix(.035,.22,smoothstep(1.,5.,lod));
            keep=smoothstep(1.-persistence-band,1.-persistence+band,cardGrid.y);
        }
        if(mix(detail.a,mat.a,keep)<threshold) discard;
    }
    detail/=mat.a;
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
        int species=asset%32;
        // R and G carry the coverage-weighted pigments of the leaf and
        // bark respectively. Preserve exposed bark when winter reveals
        // branches that were occluded in the full summer projection.
        vec3 wood=barkColor[species];
        float leaf=smoothstep(0.,.42,mat.r);
        n=normalize(n+vec3(0,0,.38*keep*leaf));
        vec3 summer=1.5*(foliage.rgb*mat.r+wood*mat.g);
        vec3 exposed=wood*mix(1.5*mat.g,1.,leaf);
        pigment=mix(exposed,summer,keep)*(.84+.32*fract(surfaceColor.z));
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

// Project onto both vertical planes. A top-down dirt texture would
// stretch into streaks on a near-vertical cutting. The two projections
// share the height coordinate, so beds run continuously around corners.
vec3 cliffMaterial(vec3 metres,vec3 normal,float pixelSize,float wet) {
    float mass=ridgeNoise(surfaceColor.xy,32.)*(1.-smoothstep(20.,90.,pixelSize));
    vec3 stone=mix(vec3(.245,.253,.267),vec3(.485,.421,.345),.5+mass);
    if(pixelSize<10.) {
        vec2 weights=normal.yx*normal.yx;
        weights/=max(weights.x+weights.y,.0001);
        float blocks=dot(weights,vec2(groundNoise(metres.xz*vec2(.13,.25),107u),
                                      groundNoise(metres.yz*vec2(.13,.25),109u)));
        stone+=.096*blocks*(1.-smoothstep(2.,10.,pixelSize));
        if(pixelSize<1.6) {
            float z=metres.z+2.7*mass+.63*blocks;
            float joint=dot(weights,vec2(groundNoise(vec2(.83*metres.x,.27*z),113u),
                                         groundNoise(vec2(.83*metres.y,.27*z),127u)));
            // Break the bedding planes with finer, oblique weathering
            // and interrupt the joints instead of outlining noise cells.
            float chips=0.;
            if(pixelSize<.55) {
                chips=groundNoise(metres.xy*1.72+metres.z*vec2(-.81,2.1),131u)
                     *(1.-smoothstep(.15,.55,pixelSize));
            }
            float layer=groundNoise(vec2(.8*blocks,1.18*z+.22*joint+.12*chips),139u);
            float bed=fract(.64*z+.65*blocks+.32*layer+.105*chips);
            float seam=1.-smoothstep(.01,.16,abs(bed-.42))*(.67-.42*joint);
            float cracks=1.-smoothstep(.01,.10,abs(joint+.28*layer+.23*chips))*smoothstep(-.4,.33,layer-chips);
            stone+=(.10*layer+.037*joint)*(1.-smoothstep(.32,1.6,pixelSize))+.054*chips;
            stone*=(1.+(.13*(bed-.5)-.28*seam-.3*cracks)
                    *(1.-smoothstep(.025,.25,pixelSize))*(.77+.35*blocks));
            if(pixelSize<.18)
                stone+=.052*groundNoise(metres.xy*6.+metres.z*vec2(3.2,-4.7),137u)
                      *(1.-smoothstep(.035,.18,pixelSize));
        }
    }
    return stone*(1.-.28*wet);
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

vec2 soilCoordinates(vec2 p,vec2 axis) {
    return vec2(dot(p,axis),dot(p,vec2(-axis.y,axis.x)));
}

// Differentiate the interpolant in Mud::roughness directly. No new
// triangles or screen-space differences across the edges of vehicles.
vec2 soilSlope(vec2 p,vec2 axis,uint seed,out float height) {
    vec2 q=soilCoordinates(p,axis);
    vec4 v=groundValues(groundHashes(ivec2(floor(q)),seed));
    vec2 f=fract(q),t=f*f*(3.-2.*f);
    height=groundBlend(v,t);
    vec2 gradient=6.*f*(1.-f)*vec2(mix(v.y-v.x,v.w-v.z,t.y),mix(v.z-v.x,v.w-v.y,t.x));
    return axis*gradient.x+vec2(-axis.y,axis.x)*gradient.y;
}

vec2 offroadSlope(vec2 p,float footprint) {
    if(footprint>=1.1) return vec2(0.);
    float h;
    vec2 broad=soilSlope(p,vec2(.31,.17),11u,h);
    vec2 slope=.018*broad*(1.-smoothstep(.45,1.1,footprint));
    if(footprint>=.56) return slope;
    // Each preceding octave bends the next. Include the chain rule
    // in the normal and stop when an octave becomes subpixel.
    const vec2 a=vec2(.52,-.41),b=vec2(.14,.226);
    vec2 mid=soilSlope(p+a*h,vec2(.832,-.126),23u,h);
    mid+=dot(mid,a)*broad;
    slope+=.010*mid*(1.-smoothstep(.18,.56,footprint));
    if(footprint>=.26) return slope;
    vec2 fine=soilSlope(p+b*h,vec2(1.43,-1.16),37u,h);
    fine+=dot(fine,b)*mid;
    return slope+.004*fine*(1.-smoothstep(.07,.26,footprint));
}

// Match Mud::moisture. The warped hollow's hash supplies an independent
// pool decision, softly weighted all the way through the basin margins.
float soilMoisture(vec2 p,float rain,out float pond,out float grain) {
    float valley=groundNoise(soilCoordinates(p,vec2(.039,.019)),41u);
    float edge=groundNoise(soilCoordinates(p,vec2(.216,.34)),53u);
    vec2 q=soilCoordinates(p+vec2(5.*valley,1.15*edge),vec2(.106,-.063));
    uvec4 h=groundHashes(ivec2(floor(q)),67u);
    vec2 f=smoothstep(vec2(0.),vec2(1.),fract(q));
    float hollow=groundBlend(groundValues(h),f);
    grain=groundNoise(soilCoordinates(p,vec2(-.71,.89)),79u);
    float dry=clamp(.34+.27*valley+.38*hollow+.18*edge+.065*grain,.08,1.);
    float wet=min(1.,dry+.34*rain);
    float pools=groundBlend(vec4(equal((h>>16)%20u,uvec4(0))),f);
    float depth=.5*max(0.,wet-.77)*smoothstep(.19,.69,pools);
    pond=smoothstep(0.,.022,depth);
    return wet;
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

// A single continuous face carries the courses and dressed arch stones.
// Round each stone in its own chart, then perturb the lighting normal
// from the shallow bevel. No coplanar trim or individual floating boxes.
vec3 masonryFinish(inout vec3 n) {
    vec2 p=worldPosition.xy/lighting.skyColor.w;
    vec3 dx=dFdx(interpolatedPosition)/lighting.skyColor.w;
    vec3 dy=dFdy(interpolatedPosition)/lighting.skyColor.w;
    float pixelSize=max(length(dx),length(dy));
    bool parapet=surfaceColor.w < -7.125;
    bool coping=parapet && surfaceColor.y>=.62;
    vec3 body=vec3(.466,.421,.35);
    vec3 trim=vec3(.61,.55,.45);
    if(pixelSize>.32) return coping ? trim : body;

    // Project the bond across sweep boundaries, never restarting at
    // short panels. Use the same stone size on wide and narrow roads.
    float along=abs(n.x)>abs(n.y) ? p.y : p.x;
    vec2 uv=parapet ? surfaceColor.xy : vec2(along,surfaceColor.z);
    vec2 size=vec2(.73,.31);
    // A small, continuous warp softens the coursing without shifting
    // its boundary at the road. Vary lengths within each staggered row.
    uv.y+=.012*groundNoise(uv*vec2(1.8,2.),173u)*smoothstep(0.,.20,abs(uv.y));
    float row=floor(uv.y/size.y);
    uv.x+=.365*mod(row,2.)+.07*sin(2.4*row)+.095*groundNoise(vec2(uv.x,row),179u);
    float band=0.;
    if(coping) {
        // Continue each cap over both rolled edges; its vertical sides
        // are stone faces too, not a mortar joint along the entire rail.
        size=vec2(.81,.60);
        uv=vec2(surfaceColor.x,surfaceColor.z+.32);
        band=1.;
    } else if(!parapet && cardGrid.x>0.) {
        vec2 arc=surfaceColor.xy;
        float r=cardGrid.x,depth=min(.34,.19*r);
        float h=length(arc)-r;
        if(h<depth) {
            // An odd stone count puts the keystone at the crown.
            float count=2.*ceil(3.2*r)+1.;
            float stepAngle=3.14159265/count;
            float sector=atan(arc.x,arc.y)/stepAngle+.5*count;
            size=vec2(stepAngle*(r+.5*depth),depth);
            uv=vec2(sector*size.x,max(.0,h));
            band=abs(sector-.5*count)<.5 ? 1. : .78;
        }
    }

    vec2 cell=uv/size;
    vec2 seed=groundValues(groundHashes(ivec2(floor(cell)),167u)).xy;
    vec2 local=(fract(cell)-.5)*size;
    float radius=min(.33*size.y,.057+.016*seed.y);
    vec2 q=abs(local)-.5*size+radius;
    float inset=radius-length(max(q,0.))-min(max(q.x,q.y),0.);
    float aa=max(.002,.48*pixelSize);
    float face=smoothstep(.008-aa,.008+aa,inset);
    float bevel=smoothstep(.004,.045,inset);
    float relief=.014*bevel;
    vec3 a=cross(dy,n),b=cross(n,dx);
    float det=dot(dx,a);
    vec3 gradient=dFdx(relief)*a+dFdy(relief)*b;
    float detail=1.-smoothstep(.035,.18,pixelSize);
    n=normalize(n-detail*sign(det)*gradient/max(abs(det),1e-10));
    vec3 color=mix(body,trim,band)*(1.+.094*seed.x);
    color+=vec3(.018,.004,-.012)*seed.y+.021*groundNoise(uv*8.,181u);
    color*=.81+.19*bevel;
    return mix(mix(body,trim,band),mix(vec3(.255,.236,.205),color,face),detail);
}

void main() {
    const bool terrain=scenePass==7u;
    bool waterLayer=terrain && buildingSlot==-2;
    bool tree=scenePass==2u && surfaceColor.a>=0.;
    bool relative=camera.eye.w==0.;
    worldPosition=relative ? interpolatedPosition+camera.eye.xyz : interpolatedPosition;
    // A replacement owns the overlap. Keep older pavement and details
    // visible beyond it without drawing coincident surfaces twice.
    if(scenePass==0u && buildingID>0u) {
        if(outsideRouteMesh()) discard;
        vec4 own=lighting.routeCoverage[min(uint(lighting.routeCoverage.length()-1),buildingID-1u)];
        vec2 relativeCell=abs(worldPosition.xy-own.xy);
        if(own.w<0. && max(relativeCell.x,relativeCell.y)>own.z) discard;
        for(uint i=0u;i<min(uint(lighting.routeCoverage.length()),buildingID-1u);++i) {
            vec4 patchArea=lighting.routeCoverage[i];
            vec2 d=abs(worldPosition.xy-patchArea.xy);
            if(patchArea.w>0. ? dot(d,d)<=patchArea.z*patchArea.z : max(d.x,d.y)<=patchArea.z) discard;
        }
    }
    vec3 deltaEye=relative ? interpolatedPosition : worldPosition-camera.eye.xyz;
    float horizontal=length(deltaEye.xy);
    float range=length(deltaEye);
    bool building=scenePass==1u && buildingSlot>=0;
    bool longRange=terrain || building || (scenePass==1u && buildingSlot==-6);
    if(lighting.flight.w>=1.) discard;
    if (longRange ? horizontal>=lighting.terrainRange.y : outsideWindow(worldPosition,camera.eye.xyz)) discard;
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
    bool plant=scenePass==2u || scenePass==3u || scenePass==5u || (scenePass==1u && !building &&
               surfaceColor.a < -4.1 && surfaceColor.a > -4.3);
    float tag=plant ? plantRangeBase+km*plantRangeScale :
              longRange ? min(1.+km,wetBase) : 1./(1.+km);
    if(scenePass==1u && buildingSlot<=-7) {
        vec3 enamel=roadSignPaint();
        pixel=vec4(paintedSurface(worldPosition,normalize(worldNormal),camera.eye.xyz,vec4(enamel,0.),true),tag);
        return;
    }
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
        vec3 tone=cardGrid*(1.-asphaltRain.x*lighting.wetness.x*max(normal.z,0.));
        pixel=vec4(paintedSurface(worldPosition+hit*ray,normal,camera.eye.xyz,vec4(tone,0.),true),tag);
        return;
    }
    if(scenePass==1u && (buildingSlot==-2 || buildingSlot==-6)) {
        bool objectCard=buildingSlot==-6;
        bool traffic=objectCard && cardGrid.z>=3.;
        int start=buildingStart+(objectCard && !traffic ? 7+int(cardGrid.z) : 6)*17;
        Views v=cardViews(start,start+8,surfaceColor.z,surfaceColor.w);
        vec2 uv=surfaceColor.xy,top=.5+.5*vec2(worldNormal.x,-worldNormal.y);
        float lod=objectCard ? clamp(log2(max(.01,128.*length(fwidth(uv)))),1.,3.5) : 2.;
        // Never blend different camera angles on a car. Bilinear and mip
        // filtering stay within a single packed orthographic capture.
        vec4 mat=traffic ? plantPlane(0,int(cardGrid.z),uv,lod) : viewPlane(v,0,uv,top,lod);
        if(mat.a<.2) discard;
        vec4 detail=(traffic ? plantPlane(1,int(cardGrid.z),uv,lod) : viewPlane(v,1,uv,top,lod))/mat.a;
        vec3 local=2.*detail.xyz-1.;
        mat2 rotation=mat2(cardGrid.xy,vec2(-cardGrid.y,cardGrid.x));
        vec3 normal=normalize(vec3(rotation*local.xy,local.z));
        vec3 color=mat.rgb/mat.a;
        // The normal atlas alpha carries only the lamp glass mask. The
        // instance carries live brightness, independent of the captured vehicle.
        float signal;
        if(objectCard) {
            signal=clamp(3.*detail.a*uintBitsToFloat(buildingID),0.,1.);
            vec3 bulb=cardGrid.z==2. ? vec3(1.,.57,.14) :
                      color.r>2.*color.g ? vec3(1.,.035,.01) : vec3(1.,.83,.5);
            color=mix(color,bulb,signal);
        } else {
            signal=step(.5,fract(lighting.hallMin.w))==step(0.,worldNormal.x) ? cardGrid.z*detail.a : 0.;
            color=mix(color,vec3(1.,.045,.012),signal);
        }
        pixel=vec4(paintedSurface(worldPosition,normal,camera.eye.xyz,vec4(color,signal),true),tag);
        return;
    }
    if(building && buildingSlot>=2048) {
        vec3 n;
        vec4 paint=skylineCard(n);
        pixel=vec4(shadeFacade(n,paint),tag);
        return;
    }
    if(tree || (scenePass==3u && buildingSlot!=-12)) {
        pixel=vec4(shadePlant(tree,camera.eye.xyz).rgb,tag);
        return;
    }
    if(scenePass==3u) {
        // Measure both axes: foreshortening can hide the tip even when
        // the width still resolves. Filter the lighting normal as well as
        // the pigment, or wind drives individual ribbons across the sharp
        // sunlight bands and leaves bright moving dots in the distance.
        float footprint=max(fwidth(surfaceColor.a),fwidth(surfaceColor.x));
        float unresolved=smoothstep(.45,1.5,footprint);
        vec3 meadow=normalize(vec3(cardGrid.yz,1.));
        vec3 n=normalize(mix(worldNormal,meadow,unresolved));
        vec3 blade=mix(surfaceColor.xyz,vec3(.42,.5,cardGrid.x),unresolved);
        vec3 pigment=bladeColor(blade.x,blade.y)*blade.z;
        pixel=vec4(plantSurface(worldPosition,n,pigment,1.),tag);
        return;
    }
    // Keep fine roads and shoreline samples inside the original z13 atlas.
    float detailFade=smoothstep(lighting.ranges.x,lighting.ranges.y,range);
    vec3 n = waterLayer ? vec3(0.,0.,1.) : normalize(worldNormal);
    vec4 paint = surfaceColor;
    if(scenePass==1u && paint.a < -6.99 && paint.a > -7.26)
        paint=vec4(masonryFinish(n),0.);
    if(scenePass==1u && buildingSlot==-3) {
        float stripe=mix(step(.5,fract(6.*paint.x)),.5,smoothstep(.035,.12,fwidth(paint.x)));
        paint=vec4(mix(vec3(.97,.88,.66),vec3(.79,.135,.065),stripe),0.);
    }
    if(scenePass==1u && buildingSlot==-4 && step(.5,fract(lighting.hallMin.w))==cardGrid.x)
        paint=vec4(1.,.045,.012,1.);
    if(plant && abs(surfaceColor.a+4.125)<.01)
        paint=vec4(barkSurface(int(buildingID),surfaceColor.xyz,n)*cardGrid.x,0);
    if(plant && abs(surfaceColor.a+4.25)<.01) {
        int species=int(buildingID);
        vec3 ink=leafPaint(species,surfaceColor.xy,cardGrid);
        paint=vec4(plantColor(species)*ink*surfaceColor.z,0);
        if(!gl_FrontFacing) n=-n;
        n=normalize(n+vec3(0,0,.38));
    }
    if(plant) {
        pixel=vec4(plantSurface(worldPosition,n,paint.rgb,1.),tag);
        return;
    }
    if(scenePass==1u && abs(surfaceColor.a+5.25)<.01) paint=vec4(roofPaint(surfaceColor.xyz),0);
    if(building && surfaceColor.a < -5.5 && surfaceColor.a > -6.5) {
        paint=facade(surfaceColor.xy,surfaceColor.a < -6.125,buildingID>>23,fwidth(surfaceColor.xy),cardGrid);
        pixel=vec4(shadeFacade(n,paint),tag);
        return;
    }
    vec2 rain=lighting.wetness.xy*(1.-shelter(worldPosition));
    vec2 response=vec2(0.);
    if(scenePass==0u && paint.a< -3.60 && paint.a> -3.90) {
        // Only legacy patches have a distance cutoff. A published curve
        // window already ends at its exact coverage boundary.
        if(lighting.roadPatch.w>0. && distance(worldPosition,lighting.roadPatch.xyz)>=lighting.roadPatch.w) discard;
        // Signed lateral metres, arc length and half width are interpolated
        // on the sweep, so dashes turn with it rather than with the map.
        bool paved=paint.a> -3.69;
        bool fill=paint.a< -3.81;
        float width=paint.z;
        float aa=clamp(.55*fwidth(paint.x),.025,.65);
        float detail=1.-smoothstep(.2,1.4,max(fwidth(paint.y),aa));
        vec3 rim=vec3(.48,.43,.35);
        vec3 tint=paved ? vec3(.24,.25,.26) : fill ? rim : vec3(.43,.34,.23);
        if(abs(width)>.01) {
            float dash=abs(mod(paint.y+3.,6.)-3.);
            float stripe=(1.-smoothstep(1.5-aa,1.5+aa,dash))*(1.-smoothstep(.08,.08+aa,abs(paint.x)));
            if(paved) tint=mix(tint,vec3(.94,.83,.56),detail*stripe);
            if(width>0.) tint=mix(tint,rim,smoothstep(width-.30-aa,width-.30+aa,abs(paint.x)));
        }
        response=paved ? asphaltRain*rain.x : vec2(.43,.23)*rain.y;
        paint=vec4(tint,0.);
    }
    // Separate meshes use the same coating as their mapped counterparts.
    if((scenePass==0u && paint.a==-3.25) ||
       (scenePass==1u && (paint.a==-3.375 || paint.a==-3.5))) {
        response=rain.x*max(0.,n.z)*(paint.a==-3.25 ? concreteRain :
                 paint.a==-3.375 ? asphaltRain : vec2(.26,.32));
        paint.a=0.;
    }
    if (terrain) {
        // Include actual face grade: smooth normals alone can miss a
        // narrow cliff between two plateaux. Keep a soft material edge.
        // Derive the cliff mask and texture footprint *before* adding
        // the eye back, or a level meadow can acquire speckled cliffs.
        vec3 dx=dFdx(interpolatedPosition),dy=dFdy(interpolatedPosition);
        vec3 face=cross(dx,dy);
        // Height gradient per map pixel. Use unwrapped UVs so the
        // projected width is continuous even at the date line.
        vec2 ux=dFdx(surfaceColor.xy),uy=dFdy(surfaceColor.xy);
        float det=ux.x*uy.y-ux.y*uy.x;
        vec2 rise=abs(det)>1.e-24 ? vec2(dx.z*uy.y-dy.z*ux.y,dy.z*ux.x-dx.z*uy.x)/
                                  (det*512.*lighting.skyColor.w) : vec2(0.);
        float area2=dot(face,face);
        float faceZ=area2>1.e-20 ? abs(face.z)*inversesqrt(area2) : n.z;
        float cliff=1.-smoothstep(.50,.76,mix(n.z,faceZ,.55));
        vec3 pixelSpan=(abs(dx)+abs(dy))/lighting.skyColor.w;
        ivec2 c = ivec2(floor(surfaceColor.xy*512.));
        uint slot=mapSlot(c);
        // Use the available cover at either resolution. During fast flight
        // a single z11 tile can span several still-pending local maps.
        if(range<.5*lighting.skyDirection.w) {
            ivec2 parent=ivec2(floor(surfaceColor.xy*.25))&7;
            int h=parent.y*8+parent.x,d=int(slot>>18u);
            bool coarseReady=(lighting.tileMask[h/32]&(1u<<(h%32)))!=0u;
            bool localReady=(lighting.tileMask[2+d/32]&(1u<<(d%32)))!=0u;
            if(coarseReady && !localReady) detailFade=1.;
            if(!coarseReady && localReady && detailFade>0.)
                detailFade=smoothstep(lighting.skyDirection.w/2.4,.5*lighting.skyDirection.w,range);
        }
        // Cross-fade resolutions, not materials. Only transport ends at
        // the near atlas boundary. Keep both sets of taps for dry land.
        uvec4 cells=uvec4(0u),coarseCells=uvec4(0u);
        vec2 cellFraction=vec2(0.),coarseFraction=vec2(0.);
        // Before the first map upload the entire atlas represents dry soil.
        // Do not fetch cover or transport records from an empty window.
        bool mapped=any(notEqual(lighting.tileMask,uvec4(0u)));
        float distanceToBank=-31.5;
        if(mapped && detailFade<1.) distanceToBank=shore(surfaceColor.xy,cells,cellFraction);
        if(mapped && detailFade>0.)
            distanceToBank=mix(distanceToBank,horizonShore(surfaceColor.xy,coarseCells,coarseFraction),detailFade);
        // Keep the original terrain under inundated land. Projected
        // water ends at the intersection with it, not at the map outline.
        bool chartWet=distanceToBank>=0.;
        // CPU overbank queries require a solved plane at all three corners.
        bool spill=waterLayer && worldNormal.z>=.99999 && worldNormal.x>0. && worldNormal.y>0.;
        if(waterLayer && !chartWet && !spill) discard;
        // Never clip the solid at the chart contour. A receding surface
        // exposes the same gravel and interpolated normals as the bank;
        // it must not reveal a hole or a second, flat-shaded bed material.
        if(spill) distanceToBank=max(distanceToBank,clamp(16.*worldNormal.y/lighting.skyColor.w,0.,31.5));
        if(waterLayer && lighting.immersion.y>0.) discard;
        float aa=clamp(.65*fwidth(distanceToBank),.25,12.);
        float footprint=length(pixelSpan.xy);
        vec2 local = worldPosition.xy/lighting.skyColor.w;
        vec2 delta=local-.5*(lighting.wakeBounds.xy+lighting.wakeBounds.zw);
        bool wake=length(delta)<.5*(lighting.wakeBounds.z-lighting.wakeBounds.x);
        if (waterLayer && wake && chartWet) discard;
        float depth=localDepth(-8.-surfaceColor.a,distanceToBank);
        if(spill && !chartWet) depth=worldNormal.y/lighting.skyColor.w;
        // A coarse DEM facet can stand above the solved river. Back the
        // projected layer with the same mapped water colour there, instead
        // of exposing a moving triangle of gravel or cutting a hole. Only
        // the fine mesh resolves an exposed bed. Keep wakes and dives clear.
        float waterCover=waterLayer ? 1. :
            (distanceToBank>-aa && !wake && lighting.immersion.y<=0. ? 1.-smoothstep(.15,.95,shoreDetail) : 0.);
        if (waterCover==1. && distanceToBank>=aa) {
            // Eleven integer bits are exact even on a half-float target.
            float packed=64.*round(31.*rainRings(local))+round(63.*depthTint(depth));
            pixel=vec4(waterNormal(worldPosition,depth).xy,packed,-tag);
            return;
        }
        vec4 cover=vec4(1.,0.,0.,0.);
        if(mapped && detailFade<1.) cover=landWeights(cells,cellFraction,c);
        if(mapped && detailFade>0.) {
            vec2 f=smoothstep(vec2(0.),vec2(1.),coarseFraction);
            vec4 coarse=classes(coarseCells,vec4(1.-f.x,f.x,1.-f.x,f.x)*vec4(1.-f.y,1.-f.y,f.y,f.y));
            cover=mix(cover,coarse/max(dot(coarse,vec4(1.)),1.e-6),detailFade);
            // Either resolution can be entirely wet near mismatched banks.
            cover/=max(dot(cover,vec4(1.)),1.e-6);
        }
        float paved=cover.w;
        response=paved*rain.x*concreteRain+rain.y*(cover.x*vec2(.30,.14)
                 +(cover.y+cover.z)*vec2(.17,.025));
        vec3 base=cover.y*plantColor(32)+cover.z*plantColor(33);
        if(cover.x+paved>0.) {
            float mottling=0.,grain=0.;
            if(footprint<15.) mottling=ridgeNoise(surfaceColor.xy,128.)*(1.-smoothstep(4.,15.,footprint));
            if(footprint<.55) grain=ridgeNoise(surfaceColor.xy,4096.)*(1.-smoothstep(.15,.55,footprint));
            float tone=min(.75,.45*length(n.xy)/max(.0001,n.z));
            vec3 dirt=mix(vec3(.43,.32,.205),vec3(.36,.31,.26),tone)
                     +.085*mottling+.07*grain;
            vec3 concrete=vec3(.51,.505,.48)+.043*mottling+.05*grain;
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
        float gravel=smoothstep(-18.,-4.,distanceToBank);
        if(range<180.*lighting.skyColor.w && gravel<1. && paved<1. && cliff<1.) {
            float pond,grain;
            float moisture=soilMoisture(local,rain.y,pond,grain);
            float nearFade=(1.-paved)*(1.-smoothstep(80.,180.,range/lighting.skyColor.w));
            mudSlope=offroadSlope(local,footprint)*nearFade*(1.-.85*pond);
            grain*=.5*(1.-smoothstep(.15,.55,footprint));
            vec3 soil=mix(vec3(.35,.235,.145),vec3(.155,.096,.065),clamp(moisture,0.,1.))+.065*grain;
            vec3 pondBed=vec3(.17,.125,.09);
            if(pond>0.) pondBed+=.19*rainRings(local);
            float mud=nearFade*smoothstep(.31,.77,moisture);
            base=mix(base,mix(soil,pondBed,pond),mud);
            response=mix(response,mix(vec2(.18,.28)*rain.y,vec2(0.,1.),pond),mud);
            float radius=length(local-lighting.fleet.xy);
            if(lighting.terrainRange.w>0. && radius<15. && footprint<.3) {
                vec3 relief=trackRelief(local);
                float fade=(1.-paved)*(1.-smoothstep(12.,15.,radius))*(1.-smoothstep(.06,.3,footprint));
                float groove=smoothstep(.0005,.016,-relief.x);
                float berm=smoothstep(.0005,.009,relief.x);
                float wet=clamp(moisture-3.*relief.x,0.,1.);
                vec3 packedSoil=mix(vec3(.25,.15,.085),vec3(.105,.058,.032),wet)+.05*grain;
                vec3 bankSoil=vec3(.30,.175,.094)+.065*grain;
                base=mix(base,bankSoil,fade*berm);
                base=mix(base,mix(packedSoil,pondBed,.42*pond),fade*groove);
                response.y=mix(response.y,max(response.y,.48*rain.y),fade*groove);
                mudSlope+=fade*relief.yz*(1.-.75*pond*groove);
            }
        }
        // Expose bedrock at any altitude. Bank gravel, snow and transport
        // are composited afterwards, so no rock paints over a road or rail.
        if(cliff>0.) {
            vec3 rock=cliffMaterial(worldPosition/lighting.skyColor.w,n,length(pixelSpan),rain.x);
            base=mix(base,rock,cliff);
            response=mix(response,vec2(0.,.09*rain.x),cliff);
            mudSlope*=1.-cliff;
        }
        // Use the signed shoreline, including narrow streams and islands.
        // Transport and snow are applied later, as on other natural ground.
        if(gravel>0.) {
            vec2 slope;
            float damp=1.-smoothstep(0.,1.5,-surfaceColor.z/lighting.skyColor.w);
            float wet=max(rain.x,damp*smoothstep(-8.,0.,distanceToBank));
            vec3 stones=gravelMaterial(local,footprint,wet,slope);
            base=mix(base,stones,gravel);
            response=mix(response,vec2(0.,.12*rain.x),gravel);
            mudSlope=mix(mudSlope,slope,gravel);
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
            vec3 rock=mix(vec3(.31,.305,.32)+.085*ridge+.055*grain,base,cliff);
            vec3 ice=vec3(.85,.91,.98)+.045*grain;
            vec3 summit=mix(rock,ice,snow);
            base=mix(base,summit,alpine);
            response*=1.-alpine;
        }
        float emission=0.;
        if(detailFade<1.) {
            vec3 ground=base;
            vec2 groundResponse=response;
            // After the z13 atlas and horizon masks: 32x32 directory,
            // then up to nine z14 airfield records. Replace only supplied
            // classes so missing data keeps its z13 fallback, not a hole.
            const uint directory=64u*262144u+64u*65536u;
            vec2 fine=surfaceColor.xy*2.;
            ivec2 key=ivec2(floor(fine))&31;
            uint entry=atlas.cells[directory+uint(key.y*32+key.x)];
            if(mapped) base=transportation(slot+65536u,fract(surfaceColor.xy)*512.,rise,9.55462854,base,footprint,entry&31u,emission,mudSlope,rain,response);
            if(entry!=0u) {
                uint start=directory+1024u+(entry>>5u)*196608u;
                base=transportation(start,fract(fine)*512.,.5*rise,4.77731427,base,footprint,0u,emission,mudSlope,rain,response);
            }
            base=mix(base,ground,detailFade);
            response=mix(response,groundResponse,detailFade);
            emission*=1.-detailFade;
        }
        n=normalize(n-vec3(mudSlope*n.z,0.));
        if(waterCover>0.) {
            vec3 bank=paintedSurface(worldPosition,n,camera.eye.xyz,vec4(base*(1.-response.x),emission),true);
            vec3 wet=waterLight(worldPosition,normalize(worldPosition-camera.eye.xyz),waterNormal(worldPosition,depth),
                                0.,vec4(0),depthTint(depth),footprint);
            pixel=vec4(mix(bank,wet,waterCover*smoothstep(-aa,aa,distanceToBank)),tag);
            return;
        }
        paint = vec4(base,emission);
    }
    if(response.x>0. || response.y>0.) {
        paint.rgb*=1.-response.x;
        if(km<.095 && response.y>.03 && lighting.immersion.y<=0.) {
            // Thin, uneven films on pavement; standing water stays smooth.
            float patchiness=groundNoise(worldPosition.xy/lighting.skyColor.w*.72,127u);
            float film=response.y*(1.+.38*patchiness*(1.-response.y));
            float amount=round((wetSteps-1.)*clamp(film,0.,1.)*smoothstep(.66,.97,n.z));
            if(amount>0.) tag=wetBase+amount/wetSteps;
        }
    }
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, paint, true), tag);
}
