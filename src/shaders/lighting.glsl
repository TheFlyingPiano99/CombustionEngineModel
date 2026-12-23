// The hangar's light, shared by the toon shaders: a sky through the open ends and the skylights, the hanging
// lamp - a spot under its enamel shade, shadow mapped - and the exhaust flames. Light falls in narrow, softened bands.
#ifndef LIGHTING_SET
#define LIGHTING_SET 0
#endif
struct SunCascade {
    mat4 viewProjection;
    vec4 tile; // xy: pixel origin, z: side, w: world radius
};
struct Beam {
    mat4 viewProjection;
    vec4 position; // w: reach
    vec4 color;    // w: headlight reflector
    vec4 tile;     // shadow atlas pixels
};
layout(std140, set = LIGHTING_SET, binding = 0) uniform Lighting {
    mat4 lampViewProjection;
    vec4 lampPosition;      // w: range
    vec4 lampColor;         // w: a shadow map texel
    vec4 lampAxis;          // xyz: down the cable, w: workshop atlas fraction
    vec4 skyDirection;      // w: horizontal load radius in scene units (zero for globe)
    vec4 skyColor;          // w: scene units per metre
    vec4 ambient;           // w: liquid rain intensity
    vec4 hallMin;           // w: precipitation time in seconds
    vec4 hallMax;           // w: how much of the sky reaches under the roof
    ivec2 counts;           // flames, workshop resident
    float fadeStart;        // horizontal scene units
    float farMeters;        // current perspective projection
    vec4 flamePosition[8];  // w: range
    vec4 flameColor[8];
    vec4 canalWaves[8];     // xy: wave vector, z: phase, w: amplitude in metres
    vec4 equatorX, equatorY, pole; // pole.w: local elevation datum in metres
    vec4 moon;              // xyz: topocentric direction, w: angular radius
    vec4 lunarNorth;
    vec4 wakeBounds;        // moving solver patch, min.xy and max.xy in metres
    vec4 rooms;             // local hour, darkness, evening flag, local day
    vec4 terrainRange;      // xy: coarse terrain fade, z: snowline, w: mud atlas word offset or zero
    vec4 truck;             // xyz: centre, w: active emitters
    Beam beams[8];
    Beam lantern[6];        // +X, -X, +Y, -Y, +Z, -Z; zero reach when culled
    vec4 sunEye;            // w: caster padding, zero at night or in globe view
    SunCascade sun[3];
} lighting;

#ifdef MAPPED_WATER
// Both opaque terrain and transparent wake sample the same shoreline.
layout(std430, set=0, binding=2) readonly buffer MapAtlas { uint cells[]; } atlas;

const int atlasSide=8;
const int atlasMask=atlasSide*512-1;
uint mapSlot(ivec2 c) {
    c &= atlasMask;
    return uint((c.y/512)*atlasSide+c.x/512)*262144u;
}

uint mapCell(ivec2 c) {
    c &= atlasMask;
    uint slot=mapSlot(c);
    uint i=uint((c.y%512)*512+c.x%512);
    return (atlas.cells[slot+i/4u] >> (8u*(i%4u))) & 255u;
}

// Match world::interpolateWater. Only diagonal wet/dry saddles need a
// channel; leave the measured vector distances at ordinary banks alone.
float shoreDistance(vec4 s,vec2 f) {
    float wet=mix(mix(s.x,s.y,f.x),mix(s.z,s.w,f.x),f.y);
    bvec4 water=greaterThanEqual(s,vec4(.5));
    if(water.x==water.w && water.x!=water.y && water.x!=water.z) {
        vec2 dryWeights=(water.x ? vec2(f.x,1.-f.x) : vec2(1.-f.x,f.x))*vec2(1.-f.y,f.y);
        float paired=2.*dryWeights.x*dryWeights.y/max(dryWeights.x+dryWeights.y,1.e-8);
        wet+=paired*(2.*.625-(water.x ? s.y+s.z : s.x+s.w));
    }
    return 63.*(wet-.5);
}

float shore(vec2 uv,out uvec4 cells,out vec2 f) {
    vec2 p=uv*512.-.5;
    ivec2 c=ivec2(floor(p));
    f=fract(p);
    cells=uvec4(mapCell(c),mapCell(c+ivec2(1,0)),mapCell(c+ivec2(0,1)),mapCell(c+1));
    return shoreDistance(vec4(cells>>2u)/63.,f);
}

float shore(vec2 uv) {
    uvec4 cells;
    vec2 f;
    return shore(uv,cells,f);
}
#endif
layout(set = LIGHTING_SET, binding = 1) uniform sampler2DShadow lampShadow;
layout(set = LIGHTING_SET, binding = 6) uniform sampler2D blockerDepth;

bool outsideWindow(vec3 p, vec3 eye) {
    vec2 delta=p.xy-eye.xy;
    float r=lighting.skyDirection.w;
    return r>0. && dot(delta,delta)>r*r;
}

float windowFade(vec3 p, vec3 eye) {
    if(lighting.skyDirection.w<=0.) return 0.; // globe
    return smoothstep(lighting.fadeStart,lighting.skyDirection.w,length(p.xy-eye.xy));
}

float viewDepth(float depth,float nearM) {
    return nearM/(1.-depth+depth*nearM/lighting.farMeters);
}

float toonStep(float x) {
    return 0.28 * smoothstep(0.02, 0.09, x) + 0.34 * smoothstep(0.18, 0.26, x)
         + 0.38 * smoothstep(0.50, 0.60, x);
}

// 1 under the roof, 0 outside.
float shelter(vec3 p) {
    return lighting.counts.y!=0 && all(greaterThan(p, lighting.hallMin.xyz)) && all(lessThan(p, lighting.hallMax.xyz)) ? 1.0 : 0.0;
}

// Atlas coordinates are in pixels until the final lookup: the local lights
// occupy a square but the shared image also has a strip of solar maps.
float shadowBox(vec2 pixel, float depth) {
    vec2 t=1./vec2(textureSize(lampShadow,0));
    return .25*(textureLod(lampShadow,vec3((pixel+vec2(-.5,-.5))*t,depth),0.)
               +textureLod(lampShadow,vec3((pixel+vec2( .5,-.5))*t,depth),0.)
               +textureLod(lampShadow,vec3((pixel+vec2(-.5, .5))*t,depth),0.)
               +textureLod(lampShadow,vec3((pixel+vec2( .5, .5))*t,depth),0.));
}

float sampleSun(int level,vec3 p,vec3 n) {
    vec4 tile=lighting.sun[level].tile;
    float texel=2.*tile.w/tile.z;
    float slope=1.-clamp(dot(n,lighting.skyDirection.xyz),0.,1.);
    vec3 receiver=p+n*texel*(.12+.65*slope);
    vec3 q=(lighting.sun[level].viewProjection*vec4(receiver,1.)).xyz;
    vec2 pixel=tile.xy+clamp((.5+vec2(.5,-.5)*q.xy)*tile.z,vec2(3.),vec2(tile.z-3.));
    float depth=.5+.5*q.z;
    vec2 t=1./vec2(textureSize(lampShadow,0));
    // Approximate solar penumbra from blocker separation and the angular
    // radius of the sun. Even the minimum filter grows in world units at
    // each LOD. Bound the widest footprint to this tile's guard band.
    vec4 blockers=textureGather(blockerDepth,pixel*t);
    float nearest=min(min(blockers.x,blockers.y),min(blockers.z,blockers.w));
    float gap=max(0.,depth-nearest)*2.*(tile.w+lighting.sunEye.w);
    float radius=clamp(.00465*gap/texel,.5+.28*float(level),2.4);
    if(radius<=.5) return shadowBox(pixel,depth);
    float sum=0.;
    for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
        vec2 uv=(pixel+vec2(x,y)*radius)*t;
        sum+=textureLod(lampShadow,vec3(uv,depth),0.);
    }
    return sum/9.;
}

float sunVisibility(vec3 p,vec3 n) {
    if(lighting.sunEye.w==0.) return 1.;
    vec3 delta=p-lighting.sunEye.xyz;
    float distance2=dot(delta,delta);
    if(distance2>=lighting.sun[2].tile.w*lighting.sun[2].tile.w) return 1.;
    float d=sqrt(distance2);
    int level=d<lighting.sun[0].tile.w ? 0 : (d<lighting.sun[1].tile.w ? 1 : 2);
    float visible=sampleSun(level,p,n);
    float fade=smoothstep(.8,1.,d/lighting.sun[level].tile.w);
    if(fade>0.) {
        float next=level<2 ? sampleSun(level+1,p,n) : 1.;
        visible=mix(visible,next,fade);
    }
    return mix(1.,visible,smoothstep(0.,.05,lighting.skyDirection.z));
}

vec3 skyLight(vec3 p, vec3 n, float visibility) {
    float d = dot(n, lighting.skyDirection.xyz);
    // Cool occluded planes, warm sun and a little reflected light from the plank floor.
    float lit = smoothstep(0.04, 0.18, d);
    float indoors = shelter(p);
    vec3 sky = lighting.ambient.rgb * mix(vec3(0.83,0.92,1.12), vec3(1.0), lit);
    sky += lighting.skyColor.rgb * (0.32 + visibility * (0.34 * lit + 0.34 * smoothstep(0.55,0.68,d)))
         * mix(vec3(0.78,0.88,1.06), vec3(1.10,1.02,0.88), lit);
    return sky * mix(1.0, lighting.hallMax.w, indoors)
         + vec3(0.115,0.071,0.038) * indoors * max(-n.z,0.0);
}

vec3 skyLight(vec3 p,vec3 n) {
    return skyLight(p,n,sunVisibility(p,n));
}

// How much of the lamp reaches p: 4 filtered taps of its shadow map, nudged off the surface.
float lampVisibility(vec3 p, vec3 n) {
    float distance = length(lighting.lampPosition.xyz - p);
    vec4 clip = lighting.lampViewProjection * vec4(p + n * (0.02 + 0.006 * distance), 1.0);
    if (clip.w <= 0.0) {
        return 0.0;
    }
    vec3 ndc = clip.xyz / clip.w;
    vec2 uv = vec2(0.5 + 0.5 * ndc.x, 0.5 - 0.5 * ndc.y);
    if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0))) || ndc.z > 1.0) {
        return 0.0;
    }
    float depth = 0.5 + 0.5 * ndc.z;
    float side=lighting.lampAxis.w/lighting.lampColor.w;
    return shadowBox(clamp(uv*side,vec2(1.),vec2(side-1.)),depth);
}

float beamVisibility(Beam b,vec3 q) {
    // Keep comparison taps inside this face, including along cube edges.
    vec2 uv=b.tile.xy+clamp((.5+vec2(.5,-.5)*q.xy)*b.tile.z,vec2(1.),vec2(b.tile.z-1.));
    float depth=.5+.5*q.z;
    return shadowBox(uv,depth);
}

vec3 lanternLight(vec3 p,vec3 n) {
    vec4 bulb=lighting.lantern[0].position;
    vec3 ray=p-bulb.xyz;
    float d2=dot(ray,ray);
    float facing=-dot(n,ray);
    if(d2>=bulb.w*bulb.w || facing<=0.) return vec3(0.);
    // One point source, not six additive cones. Select the face after
    // applying the normal bias so even corner samples stay in bounds.
    float d=sqrt(d2);
    vec3 receiver=p+n*(.003*lighting.skyColor.w+1.6*d/lighting.lantern[0].tile.z);
    vec3 v=receiver-bulb.xyz;
    vec3 a=abs(v);
    int axis=a.x>=max(a.y,a.z) ? 0 : (a.y>=a.z ? 1 : 2);
    Beam b=lighting.lantern[2*axis+(v[axis]<0. ? 1 : 0)];
    vec4 clip=b.viewProjection*vec4(receiver,1.);
    if(clip.w<=0. || abs(clip.z)>clip.w) return vec3(0.);
    float r2=d2/(bulb.w*bulb.w);
    float attenuation=(1.-smoothstep(.45,1.,r2))/(1.+32.*r2);
    return b.color.rgb*(facing/d)*attenuation*beamVisibility(b,clip.xyz/clip.w);
}

vec3 truckLight(vec3 p, vec3 n) {
    vec3 sum=vec3(0.);
    if(lighting.truck.w==0.) return sum;
    vec3 delta=p-lighting.truck.xyz;
    float reach=53.*lighting.skyColor.w;
    if(dot(delta,delta)>reach*reach) return sum;
    for(int i=0;i<int(lighting.truck.w);++i) {
        Beam b=lighting.beams[i];
        vec3 toBulb=b.position.xyz-p;
        float facing=dot(n,toBulb);
        float d2=dot(toBulb,toBulb);
        float r2=d2/(b.position.w*b.position.w);
        if(facing<=0. || r2>=1.) continue;
        float d=sqrt(d2);
        // Normal bias scales with the footprint of a shadow texel.
        vec4 clip=b.viewProjection*vec4(p+n*(.003*lighting.skyColor.w+1.3*d/b.tile.z),1.);
        if(clip.w<=0. || abs(clip.z)>clip.w) continue;
        vec3 q=clip.xyz/clip.w;
        // Low beams have a broad horizontal fan and a softer upper cutoff.
        // The red and reversing lenses use wider circular reflectors.
        vec2 fan=q.xy;
        if(b.color.w>.5) fan.y*=q.y>0.?3.6:1.55;
        float cone=1.-smoothstep(.10,.94,dot(fan,fan));
        if(cone<=0.) continue;
        float visible=beamVisibility(b,q);
        float attenuation=(1.-smoothstep(.40,1.,r2))/(1.+10.*r2);
        sum+=b.color.rgb*(facing/d)*cone*attenuation*visible;
    }
    return sum;
}

// The lamp's and the flames' light at p, banded like the sun's.
vec3 localLight(vec3 p, vec3 n, bool shadowed) {
    vec3 toLamp = lighting.lampPosition.xyz - p;
    float d = length(toLamp);
    vec3 l = toLamp / max(d, 1e-4);
    float cone = smoothstep(0.34, 0.57, dot(-l, lighting.lampAxis.xyz));   // the shade's 70 degrees, softened
    float r = d / lighting.lampPosition.w;
    vec3 result = truckLight(p,n)+lanternLight(p,n);
    if (cone > 0.0 && dot(n, l) > 0.0) {
        float visible = shadowed ? lampVisibility(p, n) : 1.0;
        result += lighting.lampColor.rgb * toonStep(dot(n, l) / (1.0 + r * r)) * cone * visible;
    }
    for (int i = 0; i < lighting.counts.x && i < 8; ++i) {
        vec3 toFlame = lighting.flamePosition[i].xyz - p;
        float fd = length(toFlame);
        float fr = fd / lighting.flamePosition[i].w;
        float facing = dot(n, toFlame / max(fd, 1e-4));
        result += lighting.flameColor[i].rgb * toonStep(max(facing, 0.0) / (1.0 + 2.0 * fr * fr));
    }
    return result;
}

// Shared by the static and rolling-shutter passes: a narrow ink edge, a
// directional rim and two painted highlight shapes, not a continuous gloss.
vec3 paintedSurface(vec3 p, vec3 n, vec3 eye, vec4 paint, bool shadowed) {
    vec3 view = normalize(eye - p);
    vec3 sun = lighting.skyDirection.xyz;
    float visibility=sunVisibility(p,n);
    vec3 diffuse = skyLight(p,n,visibility) + localLight(p, n, shadowed);
    float facing = clamp(dot(n,view), 0.0, 1.0);
    float edge = smoothstep(0.045,0.16,facing);
    float rim = (1.0 - smoothstep(0.14,0.39,facing)) * smoothstep(-0.15,0.56,dot(n,sun));
    float shine = dot(reflect(-view,n),sun);
    float gloss = 0.065 * smoothstep(0.78,0.85,shine) + 0.18 * smoothstep(0.95,0.98,shine);
    // Negative alpha is an opaque material tag; positive values stay emissive.
    if (paint.a < -1.5) {
        // Long, irregular grain aligned to the boards, faded at grazing distance.
        float grain = p.y * 45.0 + 1.6*sin(p.x*0.52+p.y) + 0.4*sin(2.4*p.x+4.0*p.y);
        float detail = 1.0-smoothstep(8.0,38.0,length(eye-p)/max(0.25,facing));
        float across = -paint.a - 2.0;
        float seam = 1.0 - smoothstep(0.0,0.065,min(across,1.0-across));
        paint.rgb *= 1.0 + detail*(0.043*sin(grain)+0.022*sin(grain*2.7)-0.25*seam);
        paint.a = 0.0;
    }
    float metal = clamp(-paint.a,0.0,1.0);
    vec3 key = vec3(1.0,0.89,0.67) * rim * (0.025 + 0.15*metal)
             + mix(vec3(1.0,0.78,0.55),vec3(0.95,0.98,1.0),metal) * gloss * metal;
    vec3 color = paint.rgb * diffuse + key * visibility * mix(1.0,0.75,shelter(p));
    color = mix(color * vec3(0.33,0.31,0.37), color, edge);
    return mix(color, paint.rgb, max(0.0,paint.a));
}

// Each 80 cm cell can launch a pair of wavefronts. Visit neighbouring
// cells so rings cross their edges and fade them before they alias.
float rainRings(vec2 metres) {
    float rain = lighting.ambient.w;
    float pixelWidth = length(fwidth(metres));
    if (rain <= 0. || pixelWidth >= .13) return 0.;
    vec2 grid = metres * 1.25;
    float sum = 0.;
    for (int j=0;j<2;++j) for (int i=0;i<2;++i) {
        vec2 cell = floor(grid-.5)+vec2(i,j);
        vec3 h = fract(cell.xyx*vec3(.1031,.1030,.0973));
        h += dot(h,h.yzx+33.33);
        h = fract((h.xxy+h.yzz)*h.zyx);
        float clock = lighting.hallMin.w*1.5+h.z;
        if (fract(h.x*21.73+floor(clock)*.618) > .12+.88*rain) continue;
        float age = fract(clock);
        vec2 center = fract(h.xy+floor(clock)*vec2(.397,.269));
        float d = length(grid-cell-center)*.8 - age*.36;
        float width = .014+pixelWidth*.6;
        float front = 1.-smoothstep(.0,width,abs(d));
        float echo = 1.-smoothstep(.0,width,abs(d+.067));
        sum += (front+.42*echo)*(1.-age)*(1.-age);
    }
    return min(.85,sum)*(.48+.48*rain)*(1.-smoothstep(.035,.13,pixelWidth));
}

// A narrow channel can fit between two dry mesh vertices. Use the
// sub-cell bank distance for the shallows even in that case.
float localDepth(float gridDepth,float bank) {
    float channel=mix(1.6,gridDepth,smoothstep(.0,.5,gridDepth));
    return mix(.25,max(.4,channel),smoothstep(.0,28.,bank));
}
float depthTint(float depth) { return 1.-exp(-.19*depth); }

// The resolved swell is shared with the solver. Short wind waves are
// optical detail: render them as packets rather than endless parallel
// crests, using the same field on either side of the wake boundary.
vec3 waterNormal(vec3 p,float depth) {
    vec2 slope=vec2(0);
    float gain=.55+.65*(1.-exp(-.32*depth));
    vec3 swell;
    for (int i=0;i<3;i++) {
        vec4 m=lighting.canalWaves[i];
        float phase=dot(m.xy,p.xy)+m.z;
        swell[i]=phase;
        float shoal=sqrt(tanh(length(m.xy)*lighting.skyColor.w*depth));
        slope+=m.xy*m.w*gain*shoal*cos(phase)*(1.-smoothstep(.65,2.7,fwidth(phase)));
    }
    // Phase differences move slowly with the swell. Integer harmonics
    // stay continuous through phase wraps and world-origin changes.
    float pixelM=max(length(dFdx(p.xy)),length(dFdy(p.xy)))/lighting.skyColor.w;
    if(pixelM<.055) {
        vec3 beat=swell-swell.yzx;
        vec3 packet=sin(beat)+.45*sin(beat.yzx-2.*beat.zxy);
        vec2 bend=.062*lighting.skyColor.w*packet.xy;
        float envelope=.30+.12*packet.z;
        for(int i=3;i<8;i++) {
            vec4 m=lighting.canalWaves[i];
            // Fade before the shortest bent crests can alias. At grazing
            // angles a single pixel can cover several ripple wavelengths.
            float span=length(m.xy)*lighting.skyColor.w*pixelM;
            float resolved=1.-smoothstep(.38,2.,span);
            float phase=dot(m.xy,p.xy+bend)+m.z;
            slope+=m.xy*m.w*gain*envelope*resolved*cos(phase);
        }
    }
    return normalize(vec3(-slope*lighting.skyColor.w,1));
}

// Projected ray in (NDC.x*z, NDC.y*z, view depth), in metres. Only
// sample the opaque pass; reject water, sky and depth discontinuities.
vec4 traceWater(sampler2D colorMap, sampler2D depthMap, float z, vec3 delta, float nearM) {
    if (z>420.) return vec4(0);
    vec2 size=vec2(textureSize(depthMap,0));
    vec3 origin=vec3(2.*gl_FragCoord.xy/size-1.,1.)*z;
    float stepM=max(.12,z*.009);
    float t=stepM, previous=0.;
    for(int i=0;i<24;i++) {
        vec3 q=origin+delta*t;
        if(q.z<=nearM || any(greaterThanEqual(abs(q.xy),vec2(q.z)))) break;
        vec2 uv=.5+.5*q.xy/q.z;
        ivec2 at=min(ivec2(uv*size),ivec2(size)-1);
        float depth=texelFetch(depthMap,at,0).r;
        float gap=q.z-viewDepth(depth,nearM);
        if(gap>0. && depth<1. && texelFetch(colorMap,at,0).a>=0.) {
            float lo=previous,hi=t;
            for(int j=0;j<5;j++) {
                float mid=(lo+hi)*.5;
                q=origin+delta*mid;
                uv=.5+.5*q.xy/q.z;
                at=clamp(ivec2(uv*size),ivec2(0),ivec2(size)-1);
                depth=texelFetch(depthMap,at,0).r;
                if(q.z-viewDepth(depth,nearM)>0.) hi=mid; else lo=mid;
            }
            q=origin+delta*hi;
            uv=.5+.5*q.xy/q.z;
            at=clamp(ivec2(uv*size),ivec2(0),ivec2(size)-1);
            vec4 hit=texelFetch(colorMap,at,0);
            depth=texelFetch(depthMap,at,0).r;
            gap=q.z-viewDepth(depth,nearM);
            if(hit.a>=0. && depth<1. && gap<.35+.016*q.z && hi>.08) {
                vec2 edge=min(uv,1.-uv);
                float fade=smoothstep(.0,.08,min(edge.x,edge.y))*(1.-smoothstep(220.,420.,z));
                return vec4(hit.rgb,fade);
            }
        }
        previous=t;
        stepM*=1.24;
        t+=stepM;
        if(t>350.) break;
    }
    return vec4(0);
}

vec3 waterLight(vec3 p,vec3 incident, vec3 n, float foam, vec4 hit,float tint) {
    vec3 sun=lighting.skyDirection.xyz;
    vec3 r=reflect(incident,n);
    float grazing=1.-clamp(dot(-incident,n),0.,1.);
    float fresnel=.022+.978*pow(grazing,5.);
    float day=smoothstep(-.14,.12,sun.z);
    vec3 irradiance=lighting.skyColor.rgb*(.25+.75*day);
    float visibility=sunVisibility(p,vec3(0,0,1));
    vec3 diffuse=irradiance*mix(.48,1.,visibility);
    vec3 body=mix(vec3(.14,.46,.39),vec3(.012,.112,.225),tint);
    body=mix(body,vec3(.07,.36,.38),grazing*.48)*diffuse;
    vec3 sky=mix(vec3(.68,.81,.89),vec3(.21,.46,.74),smoothstep(0.,.65,r.z))*irradiance;
    float shine=max(dot(r,sun),0.);
    sky+=irradiance*visibility*smoothstep(-.035,.04,sun.z)*(4.*pow(shine,380.)+.28*pow(shine,24.));
    vec3 reflected=mix(sky,hit.rgb,hit.a);
    return mix(mix(body,reflected,.09+.84*fresnel),vec3(.86,.95,.93)*diffuse,clamp(foam,0.,1.));
}
