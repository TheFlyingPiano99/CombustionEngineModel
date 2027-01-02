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
    vec4 tile;     // xy: pixel origin, z: side, w: depth array layer
};
struct CloudField {
    vec4 grid;              // divisions, left, top, confidence
    vec4 cover[16];         // 9 x 7 observations, row-major
};
layout(std140, set = LIGHTING_SET, binding = 0) uniform Lighting {
    uvec4 lightGrid;        // columns, rows, 1024-light blocks, source count
    vec4 lightEye;          // w: tile side in pixels
    vec4 lightRight;        // w: horizontal half-FOV tangent
    vec4 lightDown;         // w: vertical half-FOV tangent (Vulkan Y down)
    vec4 lightForward;      // w: number of logarithmic depth slices
    vec2 pixelSize;         // inverse colour viewport extent
    float unit;
    int workshop;
    mat4 lampViewProjection;
    vec4 lampPosition;      // w: range
    vec4 lampColor;         // w: a shadow map texel
    vec4 lampAxis;          // xyz: down the cable, w: workshop shadow strength
    vec4 skyDirection;      // w: horizontal load radius in scene units (zero for globe)
    vec4 skyColor;          // w: scene units per metre
    vec4 ambient;           // w: liquid rain intensity
    vec4 hallMin;           // w: precipitation time in seconds
    vec4 hallMax;           // w: how much of the sky reaches under the roof
    vec2 wetness;           // x: water film on paving, y: retained soil moisture
    float fadeStart;        // horizontal scene units
    float farMeters;        // current perspective projection
    vec4 canalWaves[8];     // xy: wave vector, z: phase, w: amplitude in metres
    vec4 equatorX, equatorY, pole; // pole.w: local elevation datum in metres
    vec4 moon;              // xyz: topocentric direction, w: angular radius
    vec4 lunarNorth;
    vec4 wakeBounds;        // moving solver patch, min.xy and max.xy in metres
    vec4 rooms;             // local hour, darkness, evening flag, local day
    vec4 terrainRange;      // xy: coarse terrain fade, z: snowline, w: mud atlas word offset or zero
    vec4 fleet;             // xy: mud track centre (m), z: farthest local light depth, w: lit vehicle rigs
    vec4 sunEye;            // w: caster padding, zero when cascades are disabled
    SunCascade sun[3];
    vec4 source;            // xyz: active Sun or Moon direction, w: total cloud cover
    vec4 clouds;            // xyz: layer coverage, w: low cloud base in metres
    vec4 wind;              // xy: cloud displacement in local metres, zw: plant bake sin/cos elevation
    vec4 immersion;         // local water plane: height m, depth m (zero in air), dz/dx, dz/dy
    vec4 plants[100];       // two elevation bands of 34 entries, then 32 bark albedos
    vec4 impacts[4];        // root XY, impulse XY
    vec4 impactAge;
    vec4 ranges;            // xy: detail fade, z: split metres, w: split depth
    vec4 arrivals[256];     // 32 x 32 z13 footprint tiles, four opacities per vector
    vec4 aerial;            // observer latitude/longitude, horizon / local mesh radius, last building card (m)
    vec4 flight;            // globe + roof offsets, local altitude (m), orbital blend
    vec4 lod;               // aerial scale, cloud reach (m), local weather, synoptic drift
    uvec4 tileMask;         // resident z11 and z13 slots
    CloudField globalClouds,regionalClouds;
    vec4 roadPatch;         // published LOD0 road mesh centre and slant radius
    vec4 routeCoverage[256]; // newest first, xy centre, radius, disk flag
} lighting;

#ifndef FORWARD_CULL
vec4 vegetation(int species,float z) {
    float altitude=z/lighting.skyColor.w+lighting.pole.w;
    float high=smoothstep(lighting.plants[32].w,lighting.plants[66].w,altitude);
    return mix(lighting.plants[species],lighting.plants[34+species],high);
}

#endif
#ifndef PLANT_UNIFORMS_ONLY

// Two streams at binding 9. Bounds are contiguous for compute. Color and
// source address are only fetched by surviving fragment candidates.
layout(std430,set=LIGHTING_SET,binding=9) readonly buffer LocalLights { uvec4 lightData[]; };
vec4 lightBounds(uint i) { return uintBitsToFloat(lightData[i]); }
uvec4 lightProfile(uint i) { return lightData[lighting.lightGrid.w+i]; }
// Logarithmic view-space depth, independent of the two reversed-Z
// projections. Both transparent surfaces and the water resolve use this.
uint lightSlice(float z) {
    return uint(min(lighting.lightForward.w-1.,10.*log2(1.+max(0.,z)/lighting.unit)));
}
uint maskOffset(uint slab,uint block) {
    return (slab*lighting.lightGrid.z+block)*33u;
}

#ifndef FORWARD_CULL
layout(std430,set=LIGHTING_SET,binding=10) readonly buffer ClusterMasks { uint masks[]; };

#ifdef MAPPED_WATER
// Both opaque terrain and transparent wake sample the same shoreline.
layout(std430, set=LIGHTING_SET, binding=2) readonly buffer MapAtlas { uint cells[]; } atlas;

// Tensor cubic B-spline. Differentiate the height field, not the
// rasterized triangles: the reflection normal is C1 across cell edges.
void wakeBasis(float t,out vec4 w,out vec4 dw) {
    float u=1.-t;
    w=vec4(u*u*u,4.+t*t*(3.*t-6.),4.+u*u*(3.*u-6.),t*t*t)/6.;
    dw=vec4(-.5*u*u,t*(1.5*t-2.),u*(2.-1.5*u),.5*t*t);
}

vec2 wakeSlope(vec2 delta) {
    const int side=57;
    const float invDx=4.;
    vec2 grid=delta*invDx+vec2(side/2);
    // The outer three rings of coefficients are zero.
    if(any(lessThan(grid,vec2(1.))) || any(greaterThanEqual(grid,vec2(side-2)))) return vec2(0.);
    ivec2 base=ivec2(grid)-1;
    int start=atlas.cells.length()-side*side+base.y*side+base.x;
    vec4 x,y,dx,dy;
    wakeBasis(fract(grid.x),x,dx);
    wakeBasis(fract(grid.y),y,dy);
    vec2 slope=vec2(0.);
    for(int j=0;j<4;++j) {
        int k=start+j*side;
        vec4 h=uintBitsToFloat(uvec4(atlas.cells[k],atlas.cells[k+1],atlas.cells[k+2],atlas.cells[k+3]));
        slope+=vec2(dot(dx,h)*y[j],dot(x,h)*dy[j]);
    }
    return -invDx*slope;
}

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
struct VehicleRig {
    int lantern;
    float shadowStrength;
    vec2 padding;
    Beam faces[8];
};
layout(std430,set=LIGHTING_SET,binding=7) readonly buffer VehicleLights { VehicleRig rigs[]; };
layout(set=LIGHTING_SET,binding=8) uniform sampler2DArrayShadow vehicleShadow;

bool outsideWindow(vec3 p, vec3 eye) {
    vec2 delta=p.xy-eye.xy;
    float r=lighting.skyDirection.w;
    return r>0. && dot(delta,delta)>r*r;
}

float windowFade(vec3 p, vec3 eye) {
    if(lighting.skyDirection.w<=0.) return 0.; // globe
    return smoothstep(lighting.fadeStart,lighting.skyDirection.w,length(p.xy-eye.xy));
}

// Both reversed-Z bands meet at exactly 1/split. Reciprocal metres are
// affine in screen space, even for a triangle crossing the split.
float inverseDepth(float depth,float nearM) {
    float split=lighting.ranges.z, boundary=lighting.ranges.w;
    return depth>=boundary
        ? mix(1./split,1./nearM,(depth-boundary)/(1.-boundary))
        : mix(1./lighting.farMeters,1./split,depth/boundary);
}
float viewDepth(float depth,float nearM) {
    return 1./inverseDepth(depth,nearM);
}

float toonStep(float x) {
    return 0.28 * smoothstep(0.02, 0.09, x) + 0.34 * smoothstep(0.18, 0.26, x)
         + 0.38 * smoothstep(0.50, 0.60, x);
}

// 1 under the roof, 0 outside.
float shelter(vec3 p) {
    return lighting.workshop!=0 && all(greaterThan(p, lighting.hallMin.xyz)) && all(lessThan(p, lighting.hallMax.xyz)) ? 1.0 : 0.0;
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

#endif // !FORWARD_CULL

const float earth=6371.; // km
const vec2 heights=vec2(8.,1.2);
const vec3 molecules=vec3(.0058,.0135,.0331);
const float aerosol=.004;

// Approximate the slant column of each exponential density profile. Past
// the tangent, include both legs of the path down to the closest approach.
vec2 column(float altitude,float cosine,vec2 density) {
    vec2 h=heights/(earth+altitude);
    vec2 above=heights*density*inversesqrt(cosine*cosine+.637*h);
    if (cosine>=0.) return above;
    vec2 tangent=exp(-max(0.,altitude-.5*earth*cosine*cosine)/heights);
    return 2.*heights*tangent*inversesqrt(.637*h)-above;
}

vec3 transmission(vec2 depth) {
    return exp(-molecules*depth.x-1.1*aerosol*depth.y);
}

// Smoothly interpolate eight lattice samples rather than drawing voxel faces.
vec4 lattice(vec4 p) {
    p = fract(p * .1031);
    p *= p + 33.33;
    return fract(p * (p+p));
}
float cloudNoise(vec3 p) {
    vec3 v = floor(p), f = fract(p);
    f = f*f*(3.-2.*f);
    vec4 keys = dot(v,vec3(1.,157.,113.)) + vec4(0.,1.,157.,158.);
    vec4 corners = mix(lattice(keys),lattice(keys+113.),f.z);
    vec2 rows = mix(corners.xz,corners.yw,f.x);
    return mix(rows.x,rows.y,f.y);
}

// Both cloud rendering and shadows trace the same wind-advected density.
// x is transmission, y the integrated fraction of sunlit cloud colour.
vec2 cloudPath(int layer,vec3 origin,vec3 ray,float limit,bool shade,float glow,float shadowRange) {
    float coverage=lighting.clouds[layer];
    if (coverage<=0.) return vec2(1,0);
    // Base and thickness in metres, optical thickness, horizontal scale.
    vec4 deck=layer==0 ? vec4(lighting.clouds.w,780.,5.,1350.) :
              layer==1 ? vec4(3400.,1200.,3.,2300.) : vec4(7200.,900.,1.3,3800.);
    origin.xy-=lighting.wind.xy;
    float dz=abs(ray.z)<.0001 ? (ray.z<0. ? -.0001 : .0001) : ray.z;
    vec2 t=(vec2(deck.x,deck.x+deck.y)-origin.z)/dz;
    float reach=lighting.lod.y/max(.0001,length(ray.xy));
    float start=max(0.,min(t.x,t.y)), end=min(min(min(limit,reach),42000.),max(t.x,t.y));
    if (end<=start) return vec2(1,0);
    // Merge adjacent midpoint pairs continuously (8 -> 4 -> 2). Weight
    // the surviving samples by the length they represent, not their count.
    float radial=.5*(start+end);
    // A distant receiver can still sit directly under a low deck. Merge
    // shadow samples over 625-1375 m and 1875-3250 m from the eye. Keep
    // the middle noise octave so shadows follow the visible cloud shapes.
    float medium=smoothstep(5000.,11000.,max(radial,shadowRange));
    float coarse=smoothstep(15000.,26000.,radial);
    float pairs=smoothstep(15000.,26000.,max(radial,shadowRange));
    int stepCount=pairs>=1. ? 2 : medium>=1. ? 4 : 8;
    float merge=stepCount==8 ? medium : stepCount==4 ? pairs : 0.;
    float stride=(end-start)/float(stepCount);
    float extinction=deck.z*min(stride/deck.y,5.2/float(stepCount))*smoothstep(0.,.08,coverage);
    // Coverage describes the projected footprint. Eight overlapping noise
    // samples would otherwise close most gaps at only half coverage.
    float bias=mix(coverage*(.36+.07*coverage),.66,smoothstep(.7,1.,coverage));
    float optical=0.,sunlit=0.;
    for(int i=0;i<stepCount;i++) {
        float weight=(i&1)==0 ? 1.+merge : 1.-merge;
        float distance=start+(float(i)+.5*weight)*stride;
        vec3 p=origin+ray*distance;
        float h=(p.z-deck.x)/deck.y;
        vec3 q=vec3(p.xy/deck.w,p.z/deck.y*.74);
        float n=.66*cloudNoise(q)+.17;
        if(coarse<1.) n+=.24*(1.-coarse)*(cloudNoise(q*2.7+14.)-.5);
        if(medium<1.) n+=.10*(1.-medium)*(cloudNoise(q*6.9-35.)-.5);
        float profile=smoothstep(0.,.16,h)*(1.-smoothstep(.47,1.,h));
        float density=smoothstep(.64,.86,n+bias-.15*(1.-profile))*profile;
        density*=1.-smoothstep(reach/1.2,reach,distance);
        density*=1.-smoothstep(20000.,42000.,distance);
        float segment=density*extinction*weight;
        if (shade) {
            float lit=clamp(.24+.78*h-.29*density+.19*glow,0.,1.);
            sunlit+=exp(-optical)*(1.-exp(-segment))*lit;
        }
        optical+=segment;
        if (optical>5.) break;
    }
    return vec2(exp(-optical),sunlit);
}

float traceCloudTransmission(vec3 p) {
    // Grazing rays cross more cloud horizontally. Let distance alone
    // reduce them to four samples. Allow two as the light rises.
    float limit=max(11000.,50000.*(lighting.source.z-.08));
    float shadowRange=min(8.*length(p-lighting.lightEye.xyz)/lighting.unit,limit);
    float clear=1.;
    for(int layer=0;layer<3 && clear>.005;layer++)
        clear*=cloudPath(layer,p/lighting.skyColor.w,lighting.source.xyz,36000.,false,0.,shadowRange).x;
    return clear;
}

// Incoming light rays below the cloud base share a path along the
// direction of the light. Store the transmission on a world-fixed grid
// at z=0. Only its origin moves, in whole cells, as the camera travels.
const uint cloudSide=128u;
const float cloudSpacing=8.;
uint cloudOffset() {
    return maskOffset(lighting.lightGrid.x+lighting.lightGrid.y+uint(lighting.lightForward.w),0u);
}
vec2 cloudFootprint(vec3 p) {
    return (p.xy-p.z*lighting.source.xy/lighting.source.z)/(lighting.unit*cloudSpacing);
}
vec2 cloudCorner() {
    return floor(cloudFootprint(lighting.lightEye.xyz))-vec2(cloudSide/2u);
}
#ifndef FORWARD_CULL
float cloudTransmission(vec3 p) {
    if(all(lessThanEqual(lighting.clouds.xyz,vec3(0)))) return 1.;
    // At low solar angles, inside a cloud, and on distant terrain,
    // retain per-fragment ray integration. Blend across the border.
    if(lighting.source.z<=.12 || lighting.lightGrid.z==0u) return traceCloudTransmission(p);
    vec2 cell=cloudFootprint(p)-cloudCorner();
    vec2 margin=min(cell,vec2(cloudSide-1u)-cell);
    float weight=smoothstep(0.,6.,min(margin.x,margin.y)) *
        (1.-smoothstep(80.,160.,abs(p.z/lighting.unit))) * smoothstep(.12,.18,lighting.source.z);
    if(weight<=0.) return traceCloudTransmission(p);
    uvec2 lo=min(uvec2(floor(cell)),uvec2(cloudSide-2u));
    uint i=cloudOffset()+lo.y*cloudSide+lo.x;
    vec2 f=fract(cell);
    float a=mix(uintBitsToFloat(masks[i]),uintBitsToFloat(masks[i+1u]),f.x);
    float b=mix(uintBitsToFloat(masks[i+cloudSide]),uintBitsToFloat(masks[i+cloudSide+1u]),f.x);
    float cached=mix(a,b,f.y);
    if(weight>=1.) return cached;
    return mix(traceCloudTransmission(p),cached,weight);
}

float sampleSun(int level,vec3 p,vec3 n,float softness) {
    vec4 tile=lighting.sun[level].tile;
    float texel=2.*tile.w/tile.z;
    float slope=1.-clamp(dot(n,lighting.source.xyz),0.,1.);
    vec3 receiver=p+n*texel*(.12+.65*slope);
    vec3 q=(lighting.sun[level].viewProjection*vec4(receiver,1.)).xyz;
    vec2 pixel=tile.xy+clamp((.5+vec2(.5,-.5)*q.xy)*tile.z,vec2(5.),vec2(tile.z-5.));
    float depth=.5+.5*q.z;
    vec2 t=1./vec2(textureSize(lampShadow,0));
    // Approximate solar penumbra from blocker separation and the angular
    // radius of the sun. Even the minimum filter grows in world units at
    // each LOD. Bound the widest footprint to this tile's guard band.
    vec4 blockers=textureGather(blockerDepth,pixel*t);
    float nearest=min(min(blockers.x,blockers.y),min(blockers.z,blockers.w));
    float gap=max(0.,depth-nearest)*2.*(tile.w+lighting.sunEye.w);
    float angularRadius=lighting.skyDirection.z>0. ? .00465 : lighting.moon.w;
    float radius=clamp(angularRadius*gap/texel,.5+.28*float(level),2.4);
    // A broad source behind cloud produces a wider penumbra even when
    // the centre tap misses the blocker just outside a silhouette.
    radius=mix(radius,4.2,softness);
    if(radius<=.5) return shadowBox(pixel,depth);
    if(radius>1.5 && softness>0.) {
        // Follow the receiver plane across the wider footprint. Comparing
        // every tap to the centre depth would shadow a tilted plane against
        // itself. The atlas flips Y and stores depth in [0,1].
        float invDepth=1./(tile.w+lighting.sunEye.w);
        vec2 normalXY=(mat3(lighting.sun[level].viewProjection)*n).xy*tile.w;
        vec2 gradient=normalXY*vec2(1,-1)*(.5*texel*invDepth/max(.1,1.-slope));
        // A fixed spiral avoids visible rows of taps on straight edges.
        vec2 tap=vec2(1,0);
        float filtered=0.;
        for(int i=0;i<16;i++) {
            vec2 offset=tap*radius*sqrt((float(i)+.5)/16.);
            filtered+=textureLod(lampShadow,vec3((pixel+offset)*t,depth+dot(gradient,offset)),0.);
            tap=mat2(-.73737,.67549,-.67549,-.73737)*tap;
        }
        return filtered/16.;
    }
    float sum=0.;
    for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
        vec2 uv=(pixel+vec2(x,y)*radius)*t;
        sum+=textureLod(lampShadow,vec3(uv,depth),0.);
    }
    return sum/9.;
}

bool farScenePass() {
#ifdef SCENE_DEPTH_BANDS
    // Reversed Z puts the far frustum below the shared depth boundary.
    return gl_FragCoord.z<=lighting.ranges.w;
#else
    return false;
#endif
}

float shadowVisibility(vec3 p,vec3 n,float softness) {
    if(lighting.sunEye.w==0.) return 1.;
    vec3 delta=p-lighting.sunEye.xyz;
    float distance2=dot(delta,delta);
    if(distance2>=lighting.sun[2].tile.w*lighting.sun[2].tile.w) return 1.;
    float d=sqrt(distance2);
    int level=d<lighting.sun[0].tile.w ? 0 : (d<lighting.sun[1].tile.w ? 1 : 2);
    float visible=sampleSun(level,p,n,softness);
    float fade=smoothstep(.8,1.,d/lighting.sun[level].tile.w);
    if(fade>0.) {
        float next=level<2 ? sampleSun(level+1,p,n,softness) : 1.;
        visible=mix(visible,next,fade);
    }
    // Light scattered around the disc fills in the geometric shadow.
    return mix(visible,1.,.55*softness);
}

vec3 directLight(vec3 p,vec3 n,float selfVisibility) {
    if (lighting.skyDirection.w==0.) return lighting.skyColor.rgb; // globe
    float up=lighting.source.z;
    if (up<=0. || lighting.skyColor.z<=0.) return vec3(0);
    // The zenith reference already includes one vertical sea-level column.
    // The longer slant path near the horizon preferentially removes blue.
    float h=max(0.,.001*(p.z/lighting.skyColor.w+lighting.pole.w));
    vec2 path=column(h,up,exp(-h/heights));
    vec3 beam=lighting.skyColor.rgb*transmission(max(path-heights,vec2(0)));
    float clear=cloudTransmission(p);
    float intensity=smoothstep(0.,.02,up)*clear;
    if(farScenePass()) return beam*intensity;
    float softness=max(1.-clear,.65*lighting.source.w);
    // Impostors also receive shadows beyond the last local cascade. Take
    // the darker visibility rather than applying a crown's shadow twice.
    float visibility=min(shadowVisibility(p,n,softness),mix(selfVisibility,1.,.55*softness));
    return beam*(intensity*visibility);
}
vec3 directLight(vec3 p,vec3 n) {
    return directLight(p,n,1.);
}

vec3 skyLight(vec3 p,vec3 n,vec3 direct) {
    float d=dot(n,lighting.source.xyz);
    float indoors=shelter(p);
    float lit=smoothstep(0.,.12,d);
    vec3 sky=lighting.ambient.rgb*mix(vec3(.68,.70,.74),vec3(1),.5+.5*n.z);
    sky+=direct*(.58*lit+.42*smoothstep(.55,.68,d));
    // Reflected light from the plank floor follows the available daylight.
    return sky*mix(1.,lighting.hallMax.w,indoors)
         + lighting.ambient.rgb*vec3(.27,.15,.07)*indoors*max(-n.z,0.);
}

vec3 skyLight(vec3 p,vec3 n) {
    return skyLight(p,n,directLight(p,n));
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
    float side=1./lighting.lampColor.w;
    return shadowBox(clamp(uv*side,vec2(1.),vec2(side-1.)),depth);
}

float beamVisibility(Beam b,vec3 q) {
    // Keep comparison taps inside this face, including along cube edges.
    vec2 uv=b.tile.xy+clamp((.5+vec2(.5,-.5)*q.xy)*b.tile.z,vec2(1.),vec2(b.tile.z-1.));
    vec2 t=1./vec2(textureSize(vehicleShadow,0).xy);
    vec4 where=vec4(uv*t,b.tile.w,q.z);
    vec4 dx=vec4(.5*t.x,0,0,0),dy=vec4(0,.5*t.y,0,0);
    return .25*(textureGrad(vehicleShadow,where-dx-dy,vec2(0),vec2(0))
               +textureGrad(vehicleShadow,where+dx-dy,vec2(0),vec2(0))
               +textureGrad(vehicleShadow,where-dx+dy,vec2(0),vec2(0))
               +textureGrad(vehicleShadow,where+dx+dy,vec2(0),vec2(0)));
}

vec3 lanternLight(int rig,vec3 p,vec3 n) {
    vec4 bulb=rigs[rig].faces[0].position;
    vec3 ray=p-bulb.xyz;
    float d2=dot(ray,ray);
    float facing=-dot(n,ray);
    if(d2>=bulb.w*bulb.w || facing<=0.) return vec3(0.);
    float d=sqrt(d2),r2=d2/(bulb.w*bulb.w);
    float attenuation=(1.-smoothstep(.45,1.,r2))/(1.+32.*r2);
    vec3 light=rigs[rig].faces[0].color.rgb*(facing/d)*attenuation;
    float strength=rigs[rig].shadowStrength;
    if(strength<=0. || farScenePass()) return light;
    // One point source, not six additive cones. Select the face after
    // applying the normal bias so even corner samples stay in bounds.
    vec3 v=ray+n*(.003*lighting.skyColor.w+1.6*d/rigs[rig].faces[0].tile.z);
    vec3 a=abs(v);
    int axis=a.x>=max(a.y,a.z) ? 0 : (a.y>=a.z ? 1 : 2);
    Beam b=rigs[rig].faces[2*axis+(v[axis]<0. ? 1 : 0)];
    vec4 clip=b.viewProjection*vec4(v,1.);
    float visible=clip.w<=0. || clip.z<0. || clip.z>clip.w ? 0. : beamVisibility(b,clip.xyz/clip.w);
    return light*mix(1.,visible,strength);
}

vec3 spotLight(int rig,int face,vec3 p,vec3 n) {
    vec4 bulb=rigs[rig].faces[face].position;
    vec3 toBulb=bulb.xyz-p;
    float facing=dot(n,toBulb);
    float d2=dot(toBulb,toBulb);
    float r2=d2/(bulb.w*bulb.w);
    if(facing<=0. || r2>=1.) return vec3(0.);
    float d=sqrt(d2);
    Beam b=rigs[rig].faces[face];
    vec4 clip=b.viewProjection*vec4(-toBulb+n*(.004*lighting.skyColor.w+1.6*d/b.tile.z),1.);
    if(clip.w<=0. || clip.z<0. || clip.z>clip.w) return vec3(0.);
    vec3 q=clip.xyz/clip.w;
    // Low beams have a broad horizontal fan and a softer upper cutoff.
    vec2 fan=q.xy;
    if(b.color.w>.5) fan.y*=q.y>0.?3.6:1.55;
    float cone=1.-smoothstep(.10,.94,dot(fan,fan));
    if(cone<=0.) return vec3(0.);
    float strength=rigs[rig].shadowStrength;
    float visible=strength>0. && !farScenePass() ? mix(1.,beamVisibility(b,q),strength) : 1.;
    float attenuation=(1.-smoothstep(.40,1.,r2))/(1.+10.*r2);
    return b.color.rgb*(facing/d)*cone*attenuation*visible;
}

vec3 workshopLight(vec3 p,vec3 n,bool shadowed) {
    vec3 toLamp=lighting.lampPosition.xyz-p;
    float d=length(toLamp);
    vec3 l=toLamp/max(d,1e-4);
    float cone=smoothstep(.34,.57,dot(-l,lighting.lampAxis.xyz));
    if(cone<=0. || dot(n,l)<=0.) return vec3(0.);
    float r=d/lighting.lampPosition.w;
    float gain=toonStep(dot(n,l)/(1.+r*r));
    if(gain<=0.) return vec3(0.);
    float strength=lighting.lampAxis.w;
    float visible=shadowed && strength>0. && !farScenePass() ? mix(1.,lampVisibility(p,n),strength) : 1.;
    return lighting.lampColor.rgb*gain*cone*visible;
}

vec3 clusteredLight(vec3 p,vec3 n,bool shadowed,bool vehiclesOnly) {
    uvec4 grid=lighting.lightGrid;
    if(grid.w==0u) return vec3(0.);
    float depth=dot(p-lighting.lightEye.xyz,lighting.lightForward.xyz);
    if(depth>lighting.fleet.z) return vec3(0.);
    uvec2 tile=min(uvec2(gl_FragCoord.xy/lighting.lightEye.w),grid.xy-1u);
    uint z=lightSlice(depth);
    vec3 sum=vec3(0.);
    // Walk only the populated part of the last block. Use a uniform loop
    // bound across fragments, including helper invocations at triangle edges.
#ifdef FORWARD_PLUS_SUMMARY
    // Opt-in comparison path. A common summary bit only says each slab
    // has some light in this word. The exact intersection is still needed.
    for(uint block=0u;block<grid.z;++block) {
        uint xBase=maskOffset(tile.x,block);
        uint yBase=maskOffset(grid.x+tile.y,block);
        uint zBase=maskOffset(grid.x+grid.y+z,block);
        uint words=masks[xBase]&masks[yBase]&masks[zBase];
        if(words==0u) continue;
        uint end=min(32u,(grid.w-block*1024u+31u)/32u);
        for(uint word=0u;word<end;++word) {
            if((words&(1u<<word))==0u) continue;
            uint first=block*1024u+word*32u;
#else
    for(uint first=0u;first<grid.w;first+=32u) {
        uint block=first/1024u;
        uint word=(first/32u)%32u;
        uint xBase=maskOffset(tile.x,block);
        uint yBase=maskOffset(grid.x+tile.y,block);
        uint zBase=maskOffset(grid.x+grid.y+z,block);
#endif
        uint at=word+1u;
        uint bits=masks[xBase+at]&masks[yBase+at]&masks[zBase+at];
        if(bits==0u) continue;
        for(uint i=first;i<min(first+32u,grid.w);++i) {
            if((bits&(1u<<(i-first)))==0u) continue;
            uvec4 profile=lightProfile(i);
            uint id=profile.w;
            if(id==0xffffffffu) {
                if(!vehiclesOnly) sum+=workshopLight(p,n,shadowed);
            } else if(id==0xfffffffeu) {
                if(vehiclesOnly) continue;
                vec4 s=lightBounds(i);
                vec3 v=s.xyz-p;
                float d=length(v),r=5.*d/s.w;
                float facing=max(0.,dot(n,v)/max(d,1e-4));
                sum+=uintBitsToFloat(profile.xyz)*toonStep(facing/(1.+2.*r*r));
            } else {
                int rig=int(id>>3u);
                if(rig>=int(lighting.fleet.w)) continue;
                if(rigs[rig].lantern!=0) sum+=lanternLight(rig,p,n);
                else sum+=spotLight(rig,int(id&7u),p,n);
            }
        }
    }
#ifdef FORWARD_PLUS_SUMMARY
    }
#endif
    return sum;
}

vec3 vehicleLight(vec3 p,vec3 n) { return clusteredLight(p,n,false,true); }
vec3 localLight(vec3 p,vec3 n,bool shadowed) { return clusteredLight(p,n,shadowed,false); }
// Shared receiver rules, also exercised by the offscreen comparison.
vec3 translucentPaint(vec3 p,vec3 n,vec3 pigment) {
    vec3 light=skyLight(p,n)+localLight(p,n,false);
    return pigment*mix(light,vec3(1.),.55);
}
vec3 characterLocalLight(vec3 p,vec3 n,vec3 pigment) {
    return pigment*localLight(p,n,true);
}
vec3 waterVehicleLight(vec3 p,vec3 n) {
    return .16*vehicleLight(p,n);
}

// Reserve a positive range above terrain for uninked plants. Scaling
// distance as well as the offset keeps ~2 m precision nearby in FP16.
const float plantRangeBase=128.;
const float plantRangeScale=64.;
// Exactly fifteen unused FP16 values between the last range tag and
// the first plant tag. Wet pixels are near enough to recover range from Z.
const float wetBase=plantRangeBase-1.;
const float wetSteps=16.;
const vec2 asphaltRain=vec2(.38,.76);  // diffuse loss, reflected fraction
const vec2 concreteRain=vec2(.27,.46);

// Shared by the static and rolling-shutter passes: a narrow ink edge, a
// directional rim and two painted highlight shapes, not a continuous gloss.
vec3 paintedSurface(vec3 p, vec3 n, vec3 eye, vec4 paint, bool shadowed,float selfVisibility) {
    vec3 view = normalize(eye - p);
    vec3 sun = lighting.source.xyz;
    vec3 direct=directLight(p,n,selfVisibility);
    vec3 diffuse = skyLight(p,n,direct) + localLight(p, n, shadowed);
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
    vec3 color = paint.rgb * diffuse + key * direct * 1.6 * mix(1.0,0.75,shelter(p));
    color = mix(color * vec3(0.33,0.31,0.37), color, edge);
    return mix(color, paint.rgb, max(0.0,paint.a));
}
vec3 paintedSurface(vec3 p,vec3 n,vec3 eye,vec4 paint,bool shadowed) {
    return paintedSurface(p,n,eye,paint,shadowed,1.);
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

// Keep subpixel offsets out of the large world-space part of the phase.
// In particular, just below the surface a pixel can span less than a
// millimetre even when the camera is kilometres from the local origin.
float wavePhase(vec4 mode,vec2 p,vec2 anchor) {
    float phase=mode.z;
    if(any(notEqual(anchor,vec2(0))))
        phase=mod(dot(mode.xy,anchor)+phase,6.28318530718);
    return dot(mode.xy,p)+phase;
}

// The resolved swell is shared with the solver. Short wind waves are
// optical detail: render them as packets rather than endless parallel
// crests, using the same field on either side of the wake boundary.
vec3 waterNormal(vec3 p,float depth,vec2 anchor) {
    vec2 slope=vec2(0);
    float gain=.55+.65*(1.-exp(-.32*depth));
    vec3 swell;
    for (int i=0;i<3;i++) {
        vec4 m=lighting.canalWaves[i];
        float phase=wavePhase(m,p.xy,anchor);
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
            float phase=wavePhase(m,p.xy+bend,anchor);
            slope+=m.xy*m.w*gain*envelope*resolved*cos(phase);
        }
    }
    return normalize(vec3(-slope*lighting.skyColor.w,1));
}

vec3 waterNormal(vec3 p,float depth) {
    return waterNormal(p,depth,vec2(0));
}

// Underwater the colour resolve covers the four neighbouring texels.
// If the nearest one is clear, keep tracing the closest occupied one
// until its bilinear weight vanishes instead of cutting to sky at 50%.
float traceDepth(sampler2D depthMap,vec2 uv,vec2 size,out ivec2 at) {
    at=clamp(ivec2(uv*size),ivec2(0),ivec2(size)-1);
    if(lighting.immersion.y<=0.) return texelFetch(depthMap,at,0).r;
    vec2 p=uv*size-.5;
    ivec2 base=ivec2(floor(p));
    // Gather at the centre of the block. Reorder to 00,10,01,11.
    vec4 depths=textureGather(depthMap,(vec2(base)+1.)/size).wzxy;
    ivec2 corner=at-base;
    int k=corner.x+2*corner.y;
    if(depths[k]>0. || !any(greaterThan(depths,vec4(0.)))) return depths[k];
    vec2 d=abs(fract(p)-.5);
    int first=d.x<d.y ? 1 : 2;
    int other=3-first;
    k^=depths[k^first]>0. ? first : depths[k^other]>0. ? other : 3;
    at=clamp(base+ivec2(k&1,k>>1),ivec2(0),ivec2(size)-1);
    return depths[k];
}

// Projected ray in (NDC.x*z, NDC.y*z, view depth), in metres. Only
// sample the opaque pass; reject water, sky and depth discontinuities.
vec4 traceScreen(sampler2D colorMap, sampler2D depthMap, float z, vec3 delta, float nearM,
                 out float travel,bool film) {
    travel=0.;
    if (z>420.) return vec4(0);
    vec2 size=vec2(textureSize(depthMap,0));
    vec3 origin=vec3(2.*gl_FragCoord.xy/size-1.,1.)*z;
    float stepM=film ? max(.18,z*.014) : max(.12,z*.009);
    float t=stepM, previous=0.;
    for(int i=0;i<(film ? 12 : 24);i++) {
        vec3 q=origin+delta*t;
        if(q.z<=nearM || any(greaterThanEqual(abs(q.xy),vec2(q.z)))) break;
        vec2 uv=.5+.5*q.xy/q.z;
        ivec2 at;
        float depth=traceDepth(depthMap,uv,size,at);
        float gap=q.z-viewDepth(depth,nearM);
        if(gap>0. && depth>0. && texelFetch(colorMap,at,0).a>=0.) {
            float lo=previous,hi=t;
            for(int j=0;j<(film ? 3 : 5);j++) {
                float mid=(lo+hi)*.5;
                q=origin+delta*mid;
                uv=.5+.5*q.xy/q.z;
                depth=traceDepth(depthMap,uv,size,at);
                if(q.z-viewDepth(depth,nearM)>0.) hi=mid; else lo=mid;
            }
            q=origin+delta*hi;
            uv=.5+.5*q.xy/q.z;
            depth=traceDepth(depthMap,uv,size,at);
            vec4 hit=texelFetch(colorMap,at,0);
            gap=q.z-viewDepth(depth,nearM);
            if(hit.a>=0. && depth>0. && gap<.35+.016*q.z && hi>(film ? .16 : .08)) {
                travel=hi;
                // A fixed number of bisections leaves discrete travel
                // bands. Intersect the sampled surface depth inside the
                // final bracket, never extrapolating past a silhouette.
                if(lighting.immersion.y>0. && delta.z>1.e-4)
                    travel=clamp(hi-gap/delta.z,lo,hi);
                vec2 edge=min(uv,1.-uv);
                float fade=smoothstep(.0,.08,min(edge.x,edge.y))*(1.-smoothstep(220.,420.,z));
                return vec4(hit.rgb,fade);
            }
        }
        previous=t;
        stepM*=film ? 1.48 : 1.24;
        t+=stepM;
        if(t>350.) break;
    }
    return vec4(0);
}

vec4 traceWater(sampler2D colorMap, sampler2D depthMap, float z, vec3 delta, float nearM,out float travel) {
    return traceScreen(colorMap,depthMap,z,delta,nearM,travel,false);
}
vec4 traceWater(sampler2D colorMap, sampler2D depthMap, float z, vec3 delta, float nearM) {
    float travel;
    return traceWater(colorMap,depthMap,z,delta,nearM,travel);
}

// Hash four neighbours at once, in (00,10,01,11) order. Must match Mud::hash,
// including the conversion of negative lattice coordinates to unsigned.
uvec4 groundHashes(ivec2 cell,uint seed) {
    uint base=uint(cell.x)*0x9e3779b9u+uint(cell.y)*0x85ebca6bu+seed;
    uvec4 h=base+uvec4(0u,0x9e3779b9u,0x85ebca6bu,0x9e3779b9u+0x85ebca6bu);
    h=(h^(h>>16))*0x7feb352du;
    h=(h^(h>>15))*0x846ca68bu;
    return h^(h>>16);
}
float groundBlend(vec4 samples,vec2 t) {
    vec2 rows=mix(samples.xz,samples.yw,t.x);
    return mix(rows.x,rows.y,t.y);
}
vec4 groundValues(uvec4 h) {
    return vec4(h&65535u)*(2./65535.)-1.;
}
float groundNoise(vec2 p,uint seed) {
    vec4 values=groundValues(groundHashes(ivec2(floor(p)),seed));
    return groundBlend(values,smoothstep(vec2(0.),vec2(1.),fract(p)));
}

// Rounded stones embedded in finer aggregate. A radius below .65 plus
// at most .33 of jitter means only the four adjacent centres can contribute.
void pebbles(vec2 p,vec2 axis,uint seed,float fade,inout vec3 albedo,inout vec2 slope) {
    mat2 basis=mat2(axis,vec2(-axis.y,axis.x));
    vec2 q=p*basis;
    uvec4 h=groundHashes(ivec2(floor(q)),seed);
    vec4 x=fract(q.x)-vec4(0,1,0,1)+.33-.66*vec4(h&255u)/255.;
    vec4 y=fract(q.y)-vec4(0,0,1,1)+.33-.66*vec4((h>>8)&255u)/255.;
    vec4 radius=.25+.36*vec4((h>>16)&255u)/255.;
    vec4 skew=vec4((h>>5)&15u)*.044-.33;
    vec4 aspect=1.+.045*vec4((h>>12)&15u);
    x+=skew*y;
    vec4 d2=(x*x+aspect*y*y)/(radius*radius);
    int i=d2.x<d2.y ? 0 : 1;
    int j=d2.z<d2.w ? 2 : 3;
    if(d2[j]<d2[i]) i=j;
    float tone=float(h[i]>>24)/255.;
    float cover=fade*(1.-smoothstep(.60,1.,d2[i]));
    vec3 stone=mix(vec3(.215,.225,.245),vec3(.69,.626,.52),tone);
    stone*=1.08-.26*min(1.,d2[i]);
    albedo=mix(albedo,stone,cover);
    vec2 radial=basis*vec2(x[i],aspect[i]*y[i]+skew[i]*x[i])/(length(axis)*radius[i]);
    slope=mix(slope,-.42*radial,cover);
}
vec3 gravelMaterial(vec2 p,float footprint,float wet,out vec2 slope) {
    slope=vec2(0.);
    vec3 color=vec3(.415,.395,.36);
    if(footprint<4.) color+=.085*groundNoise(p*.31,83u)*(1.-smoothstep(1.,4.,footprint));
    if(footprint<.12) {
        float detail=1.-smoothstep(.018,.12,footprint);
        color-=detail*.075;
        if(footprint<.046)
            pebbles(p,vec2(-9.8,16.9),97u,1.-smoothstep(.009,.046,footprint),color,slope);
        pebbles(p,vec2(7.5,2.1),101u,detail,color,slope);
        color+=.067*(1.-smoothstep(.008,.04,footprint))*groundNoise(p*32.,89u);
    }
    return color*mix(vec3(1.),vec3(.60,.64,.68),wet);
}

vec3 waterLight(vec3 p,vec3 incident,vec3 n,float foam,vec4 hit,float tint,float footprint) {
    vec3 sun=lighting.source.xyz;
    vec3 r=reflect(incident,n);
    float grazing=1.-clamp(dot(-incident,n),0.,1.);
    float fresnel=.022+.978*pow(grazing,5.);
    vec3 direct=directLight(p,vec3(0,0,1));
    vec3 diffuse=lighting.ambient.rgb+direct*max(.15,sun.z);
    vec3 body=mix(vec3(.14,.46,.39),vec3(.012,.112,.225),tint);
    // Reveal the same bed through the shallows in both the mapped-water
    // composite and the boat wake, without drawing a second mesh from above.
    float transmission=.68*(1.-smoothstep(.04,.31,tint))*(1.-grazing);
    if(transmission>.01) {
        // The composite only stores six bits of depth tint. Use the
        // continuous wave deflection for parallax, not discrete depth
        // steps that would slice the gravel into bands.
        vec3 ray=refract(incident,n,.75);
        vec2 bed=p.xy/lighting.skyColor.w+.25*ray.xy/max(.5,-ray.z);
        bed+=(ray.xy-.75*incident.xy)*max(0.,5.8*tint-.25);
        vec2 slope;
        vec3 gravel=gravelMaterial(bed,max(footprint,.48*tint),1.,slope);
        body=mix(body,gravel*(1.-.4*dot(slope,sun.xy)),transmission);
    }
    body=mix(body,vec3(.07,.36,.38),grazing*.48)*diffuse;
    vec3 sky=mix(vec3(.68,.81,.89),vec3(.21,.46,.74),smoothstep(0.,.65,r.z))*diffuse;
    float shine=max(dot(r,sun),0.);
    sky+=direct*(4.*pow(shine,380.)+.28*pow(shine,24.));
    vec3 reflected=mix(sky,hit.rgb,hit.a);
    return mix(mix(body,reflected,.09+.84*fresnel),vec3(.86,.95,.93)*diffuse,clamp(foam,0.,1.));
}
#endif
#endif
