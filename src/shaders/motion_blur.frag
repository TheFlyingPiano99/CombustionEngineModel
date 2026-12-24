#version 450
#extension GL_GOOGLE_include_directive : require
// Motion blur with a rolling shutter. The static scene was drawn once; the moving parts were drawn
// at many jittered moments over the frame's exposure span, each layer accumulated separately and weighted by the pixel's
// shutter window (propeller_blur.frag). Like a CMOS sensor read out line by line, each image row sees only its
// own window of the span: the top row was read out first, so its window lies further back in time, and the
// bottom row's is the most recent. Here the weights of all the moments are summed again; the part of that
// total the moving geometry did not cover shows the static scene behind it.
layout(set = 0, binding = 0) uniform sampler2D scene;
layout(set = 0, binding = 1) uniform sampler2D propeller;
layout(set = 0, binding = 2) uniform sampler2D glassLayer;
layout(set = 0, binding = 3) uniform sampler2D sceneDepth;
layout(set = 0, binding = 4) uniform sampler2D internals;
#define LIGHTING_SET 1
#define MAPPED_WATER
#include "lighting.glsl"
layout(set=1,binding=4) uniform sampler2D stars;
layout(set=1,binding=5) uniform sampler2D lunarMap;
layout(push_constant) uniform Blend {
    uint count;         // propeller sub-frames this frame; 0 with the propeller drawn in the static scene
    float phase;        // sub-frame k > 0 lies (k - 1 + phase) / (count - 1) of the span before now
    float centreTop;    // centre of the top row's exposure window, back from now, as a fraction of the span
    float centreBottom; // the same for the bottom row (equal to centreTop for a global shutter)
    float halfWidth;    // half the base of each row's tent window
    float jitter;       // range of each pixel's random shift of its window, as a fraction of the span
    uint seed;          // new every frame, so the dither averages out over time instead of standing still
    uint hasGlass;
    uint internalCount;
    float internalHalfWidth;
    uint rotorInFront;
    float forwardX;
    float forwardY;
    float forwardZ;
    float rightX;
    float rightY;
    float rightZ;
    float upX;
    float upY;
    float upZ;
    float tanHalfFov;
    float aspect;
    float eyeX,eyeY,eyeZ,nearMeters;
} blend;
layout(location = 0) out vec4 pixel;

// The rolling shutter's exposure window of this pixel (shared with motion_blur.frag): the window's centre
// slides from the top row to the bottom row, and every pixel shifts and stretches it at random, a new pattern
// every frame, which dissolves the discrete sub-frames into fine grain.
float hash(uvec3 v) {
    v = v * 1664525u + 1013904223u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    v ^= v >> 16u;
    v.x += v.y * v.z; v.y += v.z * v.x; v.z += v.x * v.y;
    return float(v.x & 0x00ffffffu) / 16777216.0;
}

float inkDepth(ivec2 p) {
    return inverseDepth(texelFetch(sceneDepth,p,0).r,blend.nearMeters)*blend.nearMeters;
}

// A swaying blade isn't a crease in the surface behind it. Reject the
// pair, not just the nearer depth, so a sloping plane still cancels out.
// Only read the extra tags where a tap would actually darken the ground.
bool plantPair(ivec2 p,ivec2 d,ivec2 last) {
    return texelFetch(scene,min(p+d,last),0).a>=plantRangeBase ||
           texelFetch(scene,max(p-d,ivec2(0)),0).a>=plantRangeBase;
}

// Reciprocal depth is affine across a projected plane. Opposing taps cancel its slope,
// leaving an ink edge on the near side and a short contact shade in recesses.
// Run once, before glass and shutter accumulation, not per moving sub-frame.
vec3 inkAndContact(ivec2 p, vec4 surface,out vec2 depthSlope) {
    depthSlope=vec2(0.);
    vec3 base=surface.rgb;
    if(surface.a>=plantRangeBase) return base;
    float z = inkDepth(p);
    ivec2 last = textureSize(sceneDepth, 0) - 1;
    float scale = 1.0 / max(z, 0.0001);
    float edge = 0.0, contact = 0.0;
    for (int i = 0; i < 2; ++i) {
        ivec2 d = i == 0 ? ivec2(1,0) : ivec2(0,1);
        float a = inkDepth(min(p+d,last));
        float b = inkDepth(max(p-d,ivec2(0)));
        // Use the one-sided derivative least likely to cross a silhouette.
        // These taps are already needed for contact shading.
        depthSlope[i]=(abs(a-z)<abs(z-b) ? a-z : z-b)*scale;
        float ridge=(2.0*z-a-b)*scale;
        if(ridge>max(.004,edge) && (surface.a<=1. || !plantPair(p,d,last))) edge=ridge;
        float c = inkDepth(min(p+4*d,last));
        float e = inkDepth(max(p-4*d,ivec2(0)));
        float recess = (c+e-2.0*z)*scale;
        if(recess>.004 && recess<.32 && (surface.a<=1. || !plantPair(p,4*d,last)))
            contact += smoothstep(0.004,0.05,recess) * (1.0-smoothstep(0.10,0.32,recess));
    }
    vec3 shaded = base * (1.0 - vec3(0.15,0.17,0.145)*contact);
    return mix(shaded, shaded * vec3(0.32,0.28,0.31), smoothstep(0.004,0.04,edge));
}

// Each layer needs its own total shutter weight. Using the propeller's total
// for the coarser X-ray grid would make solid engine parts look transparent.
vec3 expose(vec3 background, vec4 moving, uint count, float centre, float width) {
    if (moving.a <= 0.0) return background;
    float halfWidth = max(width, 1e-3);
    float spacing = 1.0 / float(count - 1u);
    float total = max(0.0, 1.0 - abs(centre) / halfWidth);
    for (uint k = 1u; k < count; ++k) {
        float time = (float(k - 1u) + blend.phase) * spacing;
        total += max(0.0, 1.0 - abs(time - centre) / halfWidth);
    }
    return (moving.rgb + max(total - moving.a, 0.0) * background) / max(total, moving.a);
}

vec3 viewRay(ivec2 p) {
    vec2 resolution = vec2(textureSize(scene, 0));
    vec2 ndc = ((vec2(p) + 0.5) / resolution) * 2.0 - 1.0;
    vec3 forward = vec3(blend.forwardX, blend.forwardY, blend.forwardZ);
    vec3 right = vec3(blend.rightX, blend.rightY, blend.rightZ);
    vec3 up = vec3(blend.upX, blend.upY, blend.upZ);
    return normalize(forward + right * ndc.x * blend.aspect * blend.tanHalfFov
                         - up * ndc.y * blend.tanHalfFov);
}

const float pi=3.14159265;
const float airTop=140.; // km; many density scale heights past the luminous limb
float eyeAltitude() {
    return clamp(.001*(blend.eyeZ+lighting.pole.w),0.,airTop);
}

// Integrate only the air between the camera and the first visible surface.
// Distances and density scale heights are in km. Sky rays continue to space.
vec3 scatteredLight(vec3 sun,float mu,float altitude,float vertical,float end,
                    bool sky,out vec3 trans) {
    float r=earth+altitude;
    float b=r*vertical;
    if (sky) {
        // Use the full slant column for stars and the lunar and solar discs.
        trans=transmission(column(altitude,vertical,exp(-altitude/heights)));
        if (sun.z<-.4) return vec3(0);
        end=sqrt(max(0.,b*b+(airTop-altitude)*(earth+airTop+r)))-b;
    }
    float rayleigh=3./(16.*pi)*(1.+mu*mu);
    const float g=.76;
    float mie=(1.-g*g)/(4.*pi*pow(1.+g*g-2.*g*mu,1.5));
    vec3 scatter=vec3(0);
    vec2 depth=vec2(0);
    float start=0.;
    // Short landscape rays need only a few midpoints. Concentrate sky
    // samples at the near end to resolve the dense aerosol layer.
    float high=smoothstep(20.,60.,altitude);
    int steps=sky ? 10 : (altitude>40. || end>100.) ? 8 : 3;
    for (int i=1;i<=steps;i++) {
        float u=float(i)/float(steps);
        float stop=end*(sky ? mix(u*u,u,high) : u);
        float t=.5*(start+stop);
        float h=max(0.,sqrt(r*r+t*(2.*b+t))-earth);
        vec2 density=exp(-h/heights);
        vec2 segment=density*(stop-start);
        float cosine=(r*sun.z+t*mu)/(earth+h);
        float lit=smoothstep(-.00465,.00465,cosine+sqrt(2.*h/(earth+h)));
        if (lit>0.) {
            vec2 optical=depth+.5*segment+column(h,cosine,density);
            scatter+=lit*transmission(optical)*(molecules*segment.x*rayleigh+aerosol*segment.y*mie);
        }
        depth+=segment;
        start=stop;
    }
    // Broad twilight from indirect light persists in Earth's shadow.
    float twilight=smoothstep(-.23,-.025,sun.z)*(1.-smoothstep(.0,.18,sun.z));
    vec3 indirect=vec3(.013,.032,.092)+vec3(.82,.19,.038)
        *exp(-7.*abs(vertical))*pow(max(mu,0.),4.);
    // At altitude even the indirect twilight must vanish for a grazing
    // ray of zero length, or the integration boundary draws a solid ring.
    if(!sky) trans=transmission(depth);
    else if(high>0.) trans=mix(trans,transmission(depth),high);
    twilight*=sky ? 1.-high*trans.g : 1.-trans.g;
    return 24.*scatter+indirect*twilight;
}

vec3 celestialLight(vec3 ray,vec3 sun,float pixelAngle,float visibility) {
    vec3 background=vec3(0);
    vec3 moon=lighting.moon.xyz;
    float separation=length(ray-moon);
    if (visibility>.001) {
        // The catalogue is rasterized in J2000 axes. RA increases leftwards.
        vec3 eq=vec3(dot(ray,lighting.equatorX.xyz),dot(ray,lighting.equatorY.xyz),dot(ray,lighting.pole.xyz));
        float radial=length(eq.xy);
        vec2 uv=vec2(.5-atan(eq.y,eq.x)/(2.*pi),.5-atan(eq.z,radial)/pi);
        float lod=log2(pixelAngle*float(textureSize(stars,0).x)/(2.*pi));
        vec3 catalog=textureLod(stars,uv,max(0.,lod)).rgb;
        // Compensate for lost peak intensity in coarse mip levels.
        catalog*=exp2(clamp(lod,0.,2.));
        float moonlight=.5*(1.-dot(moon,sun))*smoothstep(-.02,.16,moon.z);
        float halo=moonlight/(1.+120.*separation*separation);
        background=catalog*visibility*(1.55-.75*moonlight-.65*halo);
        background+=visibility*halo*vec3(.044,.058,.094);
    }
    float aa=.6*pixelAngle;
    background+=vec3(80.,74.,66.)*(1.-smoothstep(.00465-aa,.00465+aa,length(ray-sun)));

    float radius=lighting.moon.w;
    if (separation<radius+aa) {
        vec3 right=normalize(cross(moon,lighting.lunarNorth.xyz));
        vec3 up=cross(right,moon);
        vec2 xy=vec2(dot(ray,right),dot(ray,up))/sin(radius);
        float z=sqrt(max(0.,1.-dot(xy,xy)));
        // Project the near side of the sphere onto the disk. Its terminator
        // follows the Sun in the same frame, including rotation with latitude.
        vec3 normal=xy.x*right+xy.y*up-z*moon;
        float light=max(0.,dot(normal,sun));
        vec2 uv=vec2(.5+atan(xy.x,z)/(2.*pi),.5-asin(clamp(xy.y,-1.,1.))/pi);
        float lod=log2(pixelAngle*float(textureSize(lunarMap,0).x)/(2.*pi*radius));
        vec3 albedo=textureLod(lunarMap,uv,max(0.,lod)).rgb;
        vec3 disk=albedo*(.025*visibility+10.*light/(light+z+.02));
        background=mix(background,disk,1.-smoothstep(radius-aa,radius+aa,separation));
    }
    return background;
}

vec3 atmosphereSky(vec3 ray,float pixelAngle) {
    vec3 sun=normalize(lighting.skyDirection.xyz);
    if (lighting.skyDirection.w==0.) return 1.-exp(-celestialLight(ray,sun,pixelAngle,1.));
    float altitude=eyeAltitude();
    float horizon=-sqrt(altitude*(2.*earth+altitude))/(earth+altitude);
    float vertical=max(ray.z,horizon);
    float mu=clamp(dot(ray,sun),-1.,1.);
    vec3 trans;
    vec3 sky=scatteredLight(sun,mu,altitude,vertical,0.,true,trans);
    if (ray.z>=horizon) {
        float luminance=dot(sky,vec3(.2126,.7152,.0722));
        float visibility=exp(-85.*luminance);
        sky+=trans*celestialLight(ray,sun,pixelAngle,visibility);
    }
    return 1.-exp(-sky-vec3(.001,.002,.006));
}

vec3 atmosphereSky(vec3 ray) {
    return atmosphereSky(ray,2.*blend.tanHalfFov/float(textureSize(scene,0).y));
}

vec3 aerialPerspective(vec3 surface,vec3 ray,float km) {
    vec3 sun=normalize(lighting.skyDirection.xyz);
    vec3 trans;
    vec3 air=scatteredLight(sun,clamp(dot(ray,sun),-1.,1.),eyeAltitude(),ray.z,km,false,trans);
    // The painted surface is already display-referred. Apply extinction,
    // then expose the added light using the same response as the sky.
    return 1.-(1.-surface*trans)*exp(-air);
}

// Fixed-capacity Web Mercator clipmaps. A toroidal slot isn't resident
// until its key matches. Missing regional tiles fall back to the globe.
vec4 globeSample(uint packed) {
    float h=float(packed&65535u)-32768.;
    uint cover=(packed>>16u)&255u;
    float relief=float(packed>>24u)/128.;
    if(cover==255u) return vec4(mix(vec3(.065,.30,.34),vec3(.025,.105,.22),smoothstep(0.,2600.,-h)),max(h,0.));
    vec3 land=cover==3u ? vec3(.51,.505,.48) :
              cover==2u ? vec3(.15,.295,.15) :
              cover==1u ? vec3(.38,.48,.235) : vec3(.42,.405,.25);
    return vec4(land*relief,h);
}

vec4 globeLod(vec2 uv,int z) {
    int scale=1<<z;
    int mask=z==6 ? 3 : 7;
    vec2 grid=uv*float(scale);
    ivec2 tile=ivec2(floor(grid));
    int slot=(z==9 ? 80 : z==6 ? 64 : 0)+(tile.y&mask)*(mask+1)+(tile.x&mask);
    int first=int(lighting.flight.x);
    if(atlas.cells[first+slot]!=uint(1+tile.y*scale+tile.x)) return vec4(0.,0.,0.,-32768.);
    vec2 p=clamp(fract(grid)*128.-.5,vec2(0.),vec2(126.9999));
    int i=first+144+slot*16384+128*int(p.y)+int(p.x);
    vec2 f=fract(p);
    return mix(mix(globeSample(atlas.cells[i]),globeSample(atlas.cells[i+1]),f.x),
               mix(globeSample(atlas.cells[i+128]),globeSample(atlas.cells[i+129]),f.x),f.y);
}

// East, north and zenith in Earth-fixed axes at the eye's geodetic origin.
mat3 earthFrame() {
    float a=sin(lighting.aerial.y),b=cos(lighting.aerial.y);
    float s=sin(lighting.aerial.x),c=cos(lighting.aerial.x);
    return mat3(vec3(-a,b,0),vec3(-s*b,-s*a,c),vec3(c*b,c*a,s));
}

vec4 globeMaterial(vec3 normal,float km) {
    float s=sin(lighting.aerial.x),c=cos(lighting.aerial.x);
    float latitude=asin(clamp(c*normal.y+s*normal.z,-1.,1.));
    float longitude=lighting.aerial.y+atan(normal.x,c*normal.z-s*normal.y);
    vec2 uv=vec2(fract(.5+longitude/(2.*pi)),
        clamp(.5-asinh(tan(clamp(latitude,-1.48442,1.48442)))/(2.*pi),0.,.999999));
    vec4 ground=globeLod(uv,3);
    if(ground.w< -30000.) ground=vec4(.025,.105,.22,0.);
    // At higher latitudes a Mercator tile covers fewer physical metres.
    float r=km/(max(.09,cos(latitude))*lighting.lod.x);
    if(r<900.) {
        vec4 regional=globeLod(uv,6);
        if(regional.w> -30000.) ground=mix(regional,ground,smoothstep(600.,900.,r));
    }
    if(r<180.) {
        vec4 local=globeLod(uv,9);
        if(local.w> -30000.) ground=mix(local,ground,smoothstep(105.,180.,r));
    }
    float snowline=mix(4800.,150.,smoothstep(.25,1.41,abs(latitude)));
    ground.rgb=mix(ground.rgb,vec3(.86,.90,.96),max(smoothstep(snowline,snowline+650.,ground.w),
                   smoothstep(1.43,1.49,abs(latitude))));
    return ground;
}

vec3 globeBackground(vec3 ray,inout float range) {
    float h=.001*max(0.,lighting.flight.z+lighting.pole.w);
    // Bring in the spherical terrain before the local mesh starts fading.
    // From then on the ray/sphere intersection, not a distance fade,
    // defines the outer edge of both elevation and ground cover.
    float coverage=smoothstep(.55,.8,lighting.aerial.z);
    if(coverage<=0. || h<=0.) return atmosphereSky(ray);
    float r=earth+h;
    float impact2=r*r*dot(ray.xy,ray.xy);
    float drop=h*(2.*earth+h);
    float disc=h<earth ? (r*ray.z)*(r*ray.z)-drop : earth*earth-impact2;
    vec3 sun=normalize(lighting.skyDirection.xyz);
    vec3 origin=vec3(0,0,r);
    float space=smoothstep(40.,80.,h);
    if(ray.z>=0. || disc<0.) {
        if(space<=0.) return atmosphereSky(ray);
        float angle=2.*blend.tanHalfFov/float(textureSize(scene,0).y);
        vec3 light=celestialLight(ray,sun,angle,1.);
        // Tangent paths through the atmosphere remain luminous even
        // when the observer has left it. Integrate from the entry point.
        float shell=earth+airTop;
        if(h<airTop || (ray.z<0. && impact2<shell*shell)) {
            float t=h<=airTop ? 0. : -r*ray.z-sqrt(max(0.,shell*shell-impact2));
            vec3 up=normalize(origin+t*ray);
            vec3 trans;
            vec3 localSun=vec3(0,0,dot(up,sun));
            vec3 air=scatteredLight(localSun,clamp(dot(ray,sun),-1.,1.),min(h,airTop),dot(up,ray),0.,true,trans);
            float closest=ray.z<0. ? sqrt(impact2)-earth : h;
            light=mix(light*trans+air,light,smoothstep(85.,airTop,closest));
        }
        vec3 sky=1.-exp(-light);
        return space>=1. ? sky : mix(atmosphereSky(ray),sky,space);
    }
    // Rationalized near root avoids subtracting two Earth radii when low.
    float km=drop/(-r*ray.z+sqrt(disc));
    vec3 normal=normalize(origin+km*ray);
    vec4 ground=globeMaterial(normal,km);
    if(ground.w>0. && km<1600. && h>.001*ground.w) {
        // One parallax correction against the filtered DEM.
        float relief=.001*ground.w;
        km=(h-relief)*(2.*earth+h+relief)/(-r*ray.z+sqrt(disc+relief*(2.*earth+relief)));
        normal=normalize(origin+km*ray);
        ground=globeMaterial(normal,km);
    }
    range=km*1000.;
    float day=dot(normal,sun);
    float facing=max(0.,-dot(ray,normal));
    vec3 colour=ground.rgb*(.034+smoothstep(-.12,.09,day)*(.20+.86*sqrt(max(0.,day))));
    vec3 orbital=colour+vec3(.025,.052,.10)*smoothstep(-.1,.2,day);
    if(space>0. && facing<.45) {
        // Continue the limb integral on Earth-facing rays, stopping at
        // the first surface instead of painting an unrelated blue rim.
        float shell=earth+airTop;
        float t=h<=airTop ? 0. : -r*ray.z-sqrt(max(0.,shell*shell-impact2));
        vec3 up=normalize(origin+t*ray),trans;
        vec3 air=scatteredLight(vec3(0,0,dot(up,sun)),clamp(dot(ray,sun),-1.,1.),
                                min(h,airTop),dot(up,ray),max(0.,km-t),false,trans);
        orbital=mix(1.-(1.-colour*trans)*exp(-air),orbital,smoothstep(.22,.45,facing));
    }
    vec3 air=space>=1. ? orbital : mix(aerialPerspective(colour,ray,km),orbital,space);
    return coverage<1. ? mix(atmosphereSky(ray),air,coverage) : air;
}

float forecastCell(bool global,int index) {
    vec4 values=global ? lighting.globalClouds.cover[index/4] : lighting.regionalClouds.cover[index/4];
    return values[index%4];
}

// The global window is periodic, the smaller Mercator window is not.
// Fade out its outermost cell rather than showing the edge of a forecast.
float cloudForecast(bool global,vec2 uv,float fallback) {
    vec4 grid=global ? lighting.globalClouds.grid : lighting.regionalClouds.grid;
    if(grid.w<=0.) return fallback;
    vec2 p=uv*grid.x-grid.yz;
    p.x=mod(p.x,grid.x);
    float weight=grid.w;
    if(global) p.y=clamp(p.y,0.,6.);
    else {
        float margin=min(min(p.x,8.-p.x),min(p.y,6.-p.y));
        if(margin<=0.) return fallback;
        weight*=smoothstep(0.,1.,margin);
    }
    ivec2 i=min(ivec2(p),ivec2(8,5));
    int a=i.x+i.y*9,b=i.y*9+(i.x+1)%9;
    vec2 f=smoothstep(vec2(0.),vec2(1.),p-vec2(i));
    float reading=mix(mix(forecastCell(global,a),forecastCell(global,b),f.x),
                      mix(forecastCell(global,a+9),forecastCell(global,b+9),f.x),f.y);
    return mix(fallback,reading,weight);
}

float weatherCover(vec3 normal,float horizontal) {
    float latitude=asin(clamp(normal.z,-1.,1.));
    float longitude=.5+atan(normal.y,normal.x)/(2.*pi);
    // When the network is unavailable, keep the remote planet distinct
    // from the single local observation. Never cover a clear local sky.
    float cover=cloudForecast(true,vec2(longitude,(3.-latitude*(180./(25.*pi)))/9.),.55);
    cover=mix(cover,.58,smoothstep(1.31,1.57,abs(latitude)));
    if(lighting.regionalClouds.grid.w>0.) {
        vec2 uv=vec2(longitude,.5-asinh(tan(clamp(latitude,-1.48442,1.48442)))/(2.*pi));
        cover=cloudForecast(false,uv,cover);
    }
    return mix(cover,lighting.source.w,lighting.lod.z*(1.-smoothstep(25.,125.,horizontal)));
}

// Integer lattice keys keep the global octaves uncorrelated even at
// large coordinates. In particular, avoid repeating a 1D hash along
// whole parallels of latitude when viewing a hemisphere at once.
vec4 frontCorners(uvec4 k) {
    k=(k^(k>>16u))*0x7feb352du;
    k=(k^(k>>15u))*0x846ca68bu;
    return vec4(k>>8u)/16777216.;
}
float frontNoise(vec3 p) {
    uvec3 k=uvec3(ivec3(floor(p)));
    vec3 f=smoothstep(vec3(0.),vec3(1.),fract(p));
    uvec4 h=k.x+157u*k.y+7919u*k.z+uvec4(0,1,157,158);
    vec4 corners=mix(frontCorners(h),frontCorners(h+7919u),f.z);
    vec2 rows=mix(corners.xz,corners.yw,f.x);
    return mix(rows.x,rows.y,f.y);
}

// Collapse the three local volumes to one curved optical column at
// distance. Trace only the visible shell interval (km), never through
// the solid Earth, and clip it to both the terrain and the flight cone.
vec3 distantClouds(vec3 background,vec3 ray,float limit) {
    if(limit<=20000. || lighting.lod.y<=20000.) return background;
    float h=.001*max(0.,lighting.flight.z+lighting.pole.w);
    float r=earth+h,along=-r*ray.z,impact2=r*r*dot(ray.xy,ray.xy);
    const float top=earth+8.1,bottom=earth+.8;
    float disc=top*top-impact2;
    if(disc<=0. || (along<=0. && r>=top) || (along>0. && r<bottom)) return background;
    float reach=.001*lighting.lod.y/max(.0001,length(ray.xy));
    float start=max(0.,along-sqrt(disc));
    float end=min(min(reach,.001*limit),along+sqrt(disc));
    if(impact2<bottom*bottom) {
        float halfChord=sqrt(bottom*bottom-impact2);
        if(r<bottom) start=along+halfChord;
        else if(along>0.) end=min(end,along-halfChord);
    }
    if(end<=max(start,20.)) return background;
    float km=.5*(start+end);
    float fade=smoothstep(20.,42.,km)*(1.-smoothstep(reach/1.2,reach,km));
    if(fade<=0.) return background;
    vec3 up=normalize(vec3(0,0,r)+km*ray);
    vec3 normal=earthFrame()*up;
    float cover=weatherCover(normal,km*length(ray.xy));
    if(cover<=0.) return background;

    // Continuous Earth-fixed noise avoids both a date-line seam and a
    // polar pinch. Shear the weather bands, then warp the cloud fronts.
    float a=lighting.lod.w+.09*sin(8.*normal.z);
    float c=cos(a),s=sin(a);
    vec3 flow=vec3(mat2(c,-s,s,c)*normal.xy,normal.z);
    vec3 q=flow;
    vec3 warp=vec3(frontNoise(q*9.),frontNoise(q*9.+19.),frontNoise(q*9.-23.))-.5;
    q+=.10*cross(q,warp);
    float front=frontNoise(q*13.);
    q+=.016*vec3(frontNoise(q*37.),frontNoise(q*37.+12.),frontNoise(q*37.-9.));
    // Keep broad, curved fronts, but don't stretch the small cumulus
    // cells into streaks wherever the two warp fields reinforce.
    float n=.31*front+.255*frontNoise(q*31.+4.)+.1175;
    q=mix(q,flow,.55);
    n+=.20*frontNoise(q*73.-31.);
    // Filter subpixel octaves by slant distance, not just camera height.
    float facing=abs(dot(ray,up));
    float footprint=km*2.*blend.tanHalfFov/(float(textureSize(scene,0).y)*max(.18,facing));
    if(footprint<55.) n+=.14*(1.-smoothstep(18.,55.,footprint))*(frontNoise(q*167.)-.5);
    if(footprint<20.) n+=.065*(1.-smoothstep(6.,20.,footprint))*(frontNoise(q*444.)-.5);
    if(footprint<4.) n+=.03*(1.-smoothstep(1.,4.,footprint))*(frontNoise(q*1900.)-.5);
    // Coverage controls the probability of a cloud, not its thickness.
    // A coarse observation can cover thousands of kilometres; retain
    // broken fronts and fine shading even in an overcast forecast cell.
    float blur=.115+.055*smoothstep(12.,60.,footprint);
    float mass=n+.21*(cover-.5);
    float density=smoothstep(.56-blur,.56+blur,mass)*smoothstep(0.,.16,cover);
    if(density<=0.) return background;
    float sun=dot(up,lighting.skyDirection.xyz);
    float day=smoothstep(-.12,.12,sun);
    float warm=1.-smoothstep(.0,.22,abs(sun));
    float moon=max(0.,dot(up,lighting.moon.xyz))*(.5-.5*dot(lighting.skyDirection.xyz,lighting.moon.xyz));
    vec3 night=vec3(.005,.009,.019)+moon*vec3(.046,.065,.092);
    vec3 lit=mix(vec3(.94,.97,1.),vec3(1.,.51,.24),warm);
    float crest=smoothstep(.34,.76,n);
    vec3 pigment=mix(night*(.36+.84*crest),lit*(.42+.26*sqrt(max(sun,0.))+.42*crest),day);
    // Attenuate grazing rays with the air above the deck. A vanishing
    // chord also has vanishing opacity at the very outside of the limb.
    float optical=density*min(3.,.24*(end-start));
    float alpha=fade*(1.-exp(-optical))*smoothstep(.005,.13,facing);
    return mix(background,pigment,alpha);
}

vec3 cloudLayer(vec3 background,vec3 ray,float limit,int layer) {
    if (lighting.clouds[layer]<=0.) return background;
    vec3 origin=vec3(blend.eyeX,blend.eyeY,blend.eyeZ);
    vec3 sun=normalize(lighting.skyDirection.xyz);
    float glow=pow(max(0.,dot(ray,sun)),12.);
    vec2 path=cloudPath(layer,origin,ray,limit,true,glow);
    if (path.x>=1.) return background;
    float day=smoothstep(-.16,.16,sun.z);
    float sunset=1.-smoothstep(.0,.32,abs(sun.z));
    float base=layer==0 ? lighting.clouds.w : layer==1 ? 3400. : 7200.;
    vec3 night=lighting.ambient.rgb;
    if (sun.z<0.) night+=.45*lighting.skyColor.rgb*max(0.,lighting.moon.z);
    vec3 shade=mix(night*.6,vec3(.40,.49,.62),day);
    vec3 light=mix(night,vec3(1.,.98,.93),day);
    float warm=sunset*smoothstep(-.13,.01,sun.z+sqrt(2.*base/6371000.));
    light=mix(light,vec3(1.,.39,.14),warm)+day*glow*vec3(.7,.57,.45);
    shade=mix(shade,vec3(.24,.108,.14),warm*.6);
    return path.x*background+(1.-path.x)*shade+path.y*(light-shade);
}

// Follow a secondary ray starting at the wave interface through the
// opaque colour/depth pair. The air-side fallback is the procedural sky,
// never a clamped copy of the last pixel on the edge of the screen.
vec3 projectedDirection(vec3 ray) {
    return vec3(dot(ray,vec3(blend.rightX,blend.rightY,blend.rightZ))/(blend.aspect*blend.tanHalfFov),
                 -dot(ray,vec3(blend.upX,blend.upY,blend.upZ))/blend.tanHalfFov,
                  dot(ray,vec3(blend.forwardX,blend.forwardY,blend.forwardZ)));
}
// The scene sampler is nearest because alpha and depth carry data. Filter
// colour explicitly in texel-centre coordinates. Clear pixels contribute
// sky coverage, not black; never blend foreground or water data into a hit.
vec4 interfaceSample(vec2 px,ivec2 size,float hitZ,vec3 center) {
    vec2 p=clamp(px-.5,vec2(0),vec2(size-1));
    ivec2 base=ivec2(p);
    vec2 f=fract(p);
    vec4 sum=vec4(0);
    float tolerance=.025+.012*hitZ;
    for(int i=0;i<4;i++) {
        ivec2 off=ivec2(i&1,i>>1);
        ivec2 at=min(base+off,size-1);
        float depth=texelFetch(sceneDepth,at,0).r;
        vec4 tap=texelFetch(scene,at,0);
        if(depth<=0. || tap.a<0.) continue;
        vec2 w=mix(1.-f,f,vec2(off));
        float gap=abs(viewDepth(depth,blend.nearMeters)-hitZ);
        float edge=smoothstep(tolerance,2.*tolerance,gap);
        sum+=w.x*w.y*vec4(mix(tap.rgb,center,edge),1.);
    }
    return sum;
}

vec4 interfaceHit(vec3 dir,float z,vec3 dx,vec3 dy,out float travel) {
    vec4 hit=traceWater(scene,sceneDepth,z,dir,blend.nearMeters,travel);
    if(hit.a<=0.) return vec4(0);
    ivec2 size=textureSize(scene,0);
    vec3 q=vec3(2.*gl_FragCoord.xy/vec2(size)-1.,1.)*z+travel*dir;
    vec2 ndc=q.xy/q.z;
    vec2 px=(.5+.5*ndc)*vec2(size);

    // Project the refracted pixel footprint at the hit. When a ripple
    // compresses several scene texels into a pixel, integrate four small
    // sub-footprints with the same ray hit, not four more ray marches.
    vec2 scale=.5*vec2(size)*travel/q.z;
    vec2 x=scale*(dx.xy-ndc*dx.z);
    vec2 y=scale*(dy.xy-ndc*dy.z);
    float span=max(length(x),length(y));
    vec4 sampleSum;
    if(span<=1.25) {
        sampleSum=interfaceSample(px,size,q.z,hit.rgb);
    } else {
        // A rotated grid gives four distinct samples even when the
        // distortion is almost entirely along a single screen axis.
        float radius=min(.125,.5/span)*smoothstep(1.25,2.,span);
        vec2 a=radius*(3.*x+y),b=radius*(x-3.*y);
        sampleSum=.25*(interfaceSample(px+a,size,q.z,hit.rgb)+interfaceSample(px-a,size,q.z,hit.rgb)
                      +interfaceSample(px+b,size,q.z,hit.rgb)+interfaceSample(px-b,size,q.z,hit.rgb));
    }
    return vec4(sampleSum.rgb/max(sampleSum.a,1.e-5),sampleSum.a*hit.a);
}

vec3 wetGround(vec3 base,vec3 ray,vec2 slope,float z,float distanceM,float film) {
    // d(P/z) is one pixel along the camera basis. Correct for perspective
    // with the relative reciprocal-depth derivative to follow banked roads.
    vec2 size=vec2(textureSize(scene,0));
    vec2 pitch=2.*blend.tanHalfFov*vec2(blend.aspect,1.)/size;
    vec3 axis=ray*(distanceM/z);
    vec3 dx=vec3(blend.rightX,blend.rightY,blend.rightZ)-axis*slope.x/pitch.x;
    vec3 dy=vec3(blend.upX,blend.upY,blend.upZ)+axis*slope.y/pitch.y;
    vec3 n=cross(dx,dy);
    n*=inversesqrt(max(1.e-12,dot(n,n)));
    if(n.z<0.) n=-n;
    float facing=clamp(-dot(ray,n),0.,1.);
    float fresnel=.055+.52*pow(1.-facing,4.);
    float weight=film*fresnel*smoothstep(.62,.95,n.z)*(1.-smoothstep(50.,95.,distanceM));
    if(weight<.003 || facing<=0.) return base;
    vec3 r=reflect(ray,n);
    // Low-frequency sky fallback follows the weather and night lighting.
    // Do not integrate the clouds a second time for every wet fragment.
    vec3 sky=lighting.ambient.rgb*mix(vec3(1.38,1.42,1.50),vec3(.86,1.05,1.32),max(r.z,0.));
    sky+=lighting.skyColor.rgb*(1.-lighting.source.w)*.48*pow(max(dot(r,lighting.source.xyz),0.),32.);
    vec3 reflected=sky;
    if(weight>.009 && r.z>-.12) {
        vec3 dir=projectedDirection(r);
        float travel;
        vec4 hit=traceScreen(scene,sceneDepth,z,dir,blend.nearMeters,travel,true);
        if(hit.a>0.) {
            // A rough film scatters more than a puddle. Filter only actual
            // hits, never sky clears or encoded water normals.
            vec3 q=vec3(2.*gl_FragCoord.xy/size-1.,1.)*z+travel*dir;
            vec2 uv=.5+.5*q.xy/q.z;
            float radius=clamp((1.-film)*travel*10./q.z,.75,3.);
            vec3 sum=2.*hit.rgb;
            float taps=2.;
            for(int i=0;i<4;i++) {
                vec2 offset=vec2((i&1)==0 ? -1. : 1.,(i&2)==0 ? -1. : 1.)*radius;
                ivec2 at=clamp(ivec2(uv*size+offset),ivec2(0),ivec2(size)-1);
                vec4 sampleColor=texelFetch(scene,at,0);
                if(sampleColor.a>=0. && texelFetch(sceneDepth,at,0).r>0.) {
                    sum+=sampleColor.rgb;
                    taps+=1.;
                }
            }
            reflected=mix(sky,sum/taps,hit.a*(1.-smoothstep(16.,45.,travel)));
        }
    }
    return mix(base,reflected,weight);
}

// Project a submerged point back along the refracted sunlight. Convergence
// of the travelling swell focuses light into moving lines, fading in calm
// conditions. Use the same phases for the bottom and suspended particles.
float focusLight(vec2 p,float depth,vec3 toLight) {
    vec2 q=(p+toLight.xy*(depth/toLight.z))*lighting.skyColor.w;
    vec3 phase;
    float strength=0.;
    for(int i=0;i<3;i++) {
        vec4 m=lighting.canalWaves[i];
        phase[i]=dot(q,m.xy)+m.z;
        strength+=m.w;
    }
    vec3 crest=sin(phase)+.42*sin(phase.yzx*3.-phase.zxy);
    float lines=min(abs(crest.x-crest.y),abs(crest.y-crest.z));
    return min(1.,strength*20.)*(exp(-75.*lines*lines)-.2);
}

vec3 underwater(ivec2 p,vec3 ray,vec4 surface,float depth) {
    const float ior=1.333;
    vec3 eye=vec3(blend.eyeX,blend.eyeY,blend.eyeZ);
    float below=max(.001,lighting.immersion.x-eye.z);
    float ascent=ray.z-dot(ray.xy,lighting.immersion.zw);
    float forward=dot(ray,vec3(blend.forwardX,blend.forwardY,blend.forwardZ));
    float hit=depth>0. ? viewDepth(depth,blend.nearMeters)/forward : 1.e6;
    float exitM=ascent>0. ? below/ascent : 1.e6;
    vec3 offset=ray*min(exitM,90.);
    vec2 anchor=floor(eye.xy/16.)*16.;
    vec3 local=vec3((eye.xy-anchor)+offset.xy,0.);
    vec3 n=waterNormal(local*lighting.skyColor.w,lighting.immersion.y,anchor*lighting.skyColor.w);
    vec2 slope=n.xy/n.z-lighting.immersion.zw;
    vec2 delta=(eye.xy-.5*(lighting.wakeBounds.xy+lighting.wakeBounds.zw))+offset.xy;
    if(length(delta)<.5*(lighting.wakeBounds.z-lighting.wakeBounds.x)) slope+=wakeSlope(delta);
    n=normalize(vec3(slope,1.));

    // Take derivatives before any divergent depth or total-reflection
    // tests. The apparent angular size of a pixel varies across a wave.
    vec3 air=refract(ray,-n,ior);
    vec3 dir=projectedDirection(air);
    vec3 dx=dFdx(dir),dy=dFdy(dir);
    float pixelAngle=2.*blend.tanHalfFov/float(textureSize(scene,0).y);
    float airAngle=clamp(max(length(dFdx(air)),length(dFdy(air))),pixelAngle,8.*pixelAngle);
    float cosI=dot(ray,n);
    float critical=sqrt(1.-1./(ior*ior));
    float windowEdge=smoothstep(0.,max(1.e-5,fwidth(cosI)),cosI-critical);

    // Beer-Lambert extinction in metres. Red is absorbed much sooner
    // than blue/green. Scattering and caustics follow sun/moon and clouds.
    vec3 extinction=vec3(.31,.118,.098);
    vec3 light=normalize(lighting.source.xyz);
    vec3 toLight=-refract(-light,vec3(0,0,1),1./ior);
    vec3 sun=lighting.skyColor.rgb*smoothstep(0.,.16,light.z)*(1.-.8*lighting.source.w);
    vec3 ambient=lighting.ambient.rgb;
    vec3 veil=vec3(.043,.31,.36)*(ambient+.26*sun);
    float path=min(90.,min(hit,exitM));
    vec3 color=vec3(0);
    if(exitM<hit && exitM<90.) {
        // Snell's window and total internal reflection outside the
        // critical cone. Orient the normal against the incident ray.
        float fresnel=1.;
        if(cosI>0. && dot(air,air)>.5 && air.z>0.) {
            float travel;
            vec4 object=interfaceHit(dir,exitM*forward,dx,dy,travel);
            vec3 sky=atmosphereSky(air,airAngle);
            for(int i=2;i>=0;--i) sky=cloudLayer(sky,air,36000.,i);
            color=mix(sky,object.rgb,object.a);
            float cosT=dot(air,n);
            float rs=(ior*cosI-cosT)/(ior*cosI+cosT);
            float rp=(cosI-ior*cosT)/(cosI+ior*cosT);
            fresnel=mix(1.,.5*(rs*rs+rp*rp),windowEdge*smoothstep(0.,airAngle,air.z));
        }
        vec3 reflection=veil;
        if(fresnel>.08) {
            float travel;
            vec4 bounced=interfaceHit(projectedDirection(reflect(ray,n)),exitM*forward,vec3(0),vec3(0),travel);
            reflection=mix(veil,bounced.rgb,bounced.a*exp(-extinction*travel));
        }
        color=mix(color,reflection,fresnel);
    } else if(hit<90.) {
        vec2 ignored;
        color=inkAndContact(p,surface,ignored);
        if(blend.hasGlass!=0u) {
            vec4 glass=texelFetch(glassLayer,p,0);
            color=glass.rgb+(1.-glass.a)*color;
        }
        float d=max(0.,below-ascent*hit);
        vec3 through=exp(-extinction*d*.62);
        float caustic=focusLight(eye.xy+ray.xy*hit,d,toLight);
        color=color*through*(1.+sun*caustic*1.35);
    }

    // Integrate single scattering in six bounded segments. Each segment
    // sees a different part of the wave field along the solar beam.
    vec3 stepT=exp(-extinction*(path/6.));
    float phase=.25+.75*pow(max(0.,dot(ray,toLight)),8.);
    for(int j=5;j>=0;--j) {
        float t=path*(float(j)+.5)/6.;
        float d=max(0.,below-t*ascent);
        float shaft=focusLight(eye.xy+t*ray.xy,d,toLight);
        vec3 source=veil+sun*vec3(.045,.15,.155)*phase*(1.+shaft);
        color=mix(source*exp(-extinction*d*.65),color,stepT);
    }
    return color;
}

void main() {
    ivec2 p = ivec2(gl_FragCoord.xy);
    float depth = texelFetch(sceneDepth, p, 0).r;
    // Perspective depth compresses kilometre-scale terrain into the last
    // fraction of the range. Only the untouched clear value is sky.
    vec3 ray=viewRay(p);
    if(lighting.skyDirection.w==0.) {
        // World-menu trackball: rotate its Earth-fixed rays to the same
        // local sky frame used by the free-flight orbit shortcut.
        ray=transpose(earthFrame())*ray;
        float limit=lighting.flight.z+6371000.;
        vec3 globe=globeBackground(ray,limit);
        pixel=vec4(distantClouds(globe,ray,limit),1.);
        return;
    }
    vec4 surface=texelFetch(scene,p,0);
    if(lighting.immersion.y>0.) {
        pixel=vec4(underwater(p,ray,surface,depth),1.);
        return;
    }
    vec3 background;
    float range=lighting.farMeters;
    bool wet=surface.a>wetBase && surface.a<plantRangeBase;
    if(depth<=0.) background=globeBackground(ray,range);
    else if(surface.a<0.) {
        // Floating-point scene target stores a normal and rain coverage
        // for mapped water. Resolve once the opaque pass is complete.
        vec3 n=normalize(vec3(surface.xy,sqrt(max(0.,1.-dot(surface.xy,surface.xy)))));
        vec3 r=reflect(ray,n);
        vec3 dir=projectedDirection(r);
        float z=viewDepth(depth,blend.nearMeters);
        vec4 hit=traceWater(scene,sceneDepth,z,dir,blend.nearMeters);
        float packed=round(surface.z);
        float along=dot(ray,vec3(blend.forwardX,blend.forwardY,blend.forwardZ));
        vec3 metres=vec3(blend.eyeX,blend.eyeY,blend.eyeZ)+ray*(z/along);
        vec3 pWorld=metres*lighting.skyColor.w;
        float pixelAngle=2.*blend.tanHalfFov/float(textureSize(scene,0).y);
        float footprint=pixelAngle*(z/along)/max(.08,abs(ray.z));
        background=waterLight(pWorld,ray,n,floor(packed/64.)/31.,hit,mod(packed,64.)/63.,footprint);
        if(lighting.truck.w>0. || lighting.lantern[0].position.w>0.) {
            background+=.16*(truckLight(pWorld,n)+lanternLight(pWorld,n));
        }
    } else {
        vec2 slope;
        background=inkAndContact(p,surface,slope);
        if(wet) {
            float z=viewDepth(depth,blend.nearMeters);
            range=z/dot(ray,vec3(blend.forwardX,blend.forwardY,blend.forwardZ));
            background=wetGround(background,ray,slope,z,range,(surface.a-wetBase)*(wetSteps/(wetSteps-1.)));
        }
    }
    if (depth>0. && lighting.skyDirection.w>0.) {
        // Decode engine_scene.frag's distance tag. Character pixels have
        // unit alpha and are confined to the immediate workshop.
        float tag=abs(surface.a);
        bool terrain=tag>1.;
        float km=wet ? .001*range : surface.a>=plantRangeBase ? (tag-plantRangeBase)/plantRangeScale :
                 terrain ? tag-1. : 1./max(tag,.0001)-1.;
        range=1000.*km;
        // Leave the workshop untouched, including the moving layers below.
        if (range>20.)
            background=mix(background,aerialPerspective(background,ray,km),smoothstep(20.,80.,range));
        vec2 window=terrain ? lighting.terrainRange.xy : vec2(lighting.fadeStart,lighting.skyDirection.w);
        float horizontal=range*length(ray.xy)*lighting.skyColor.w;
        float fade=smoothstep(window.x,window.y,horizontal);
        if(terrain) fade=max(fade,lighting.flight.w);
        if(fade>0.) {
            float fallbackRange=lighting.farMeters;
            vec3 backdrop=globeBackground(ray,fallbackRange);
            background=mix(background,backdrop,fade);
            if(terrain) range=mix(range,fallbackRange,fade);
        }
    }
    background=distantClouds(background,ray,range);
    // A ray starting above 51 km cannot reach any local volume within
    // 42 km. Only the curved representation remains beyond that point.
    for (int i=0;i<3 && lighting.flight.z<51000.;i++)
        background=cloudLayer(background,ray,range,ray.z>=0. ? 2-i : i);
    if (blend.hasGlass != 0u) {
        vec4 glass = texelFetch(glassLayer, p, 0);
        background = glass.rgb + (1.0 - glass.a) * background;
    }
    vec4 rotor = blend.count > 0u ? texelFetch(propeller, p, 0) : vec4(0.0);
    vec4 parts = blend.internalCount > 0u ? texelFetch(internals, p, 0) : vec4(0.0);
    if (rotor.a <= 0.0 && parts.a <= 0.0) {
        pixel = vec4(background, 1.0);
        return;
    }
    float row = gl_FragCoord.y / float(textureSize(scene, 0).y);   // Vulkan: 0 at the top
    float shift = hash(uvec3(p, blend.seed)) - 0.5;
    float stretch = hash(uvec3(p, blend.seed ^ 0x9e3779b9u));
    float centre = mix(blend.centreTop, blend.centreBottom, row) + shift * blend.jitter;
    float scale = mix(0.8, 1.6, stretch);
    if (blend.rotorInFront != 0u) {
        background = expose(background, parts, blend.internalCount, centre, blend.internalHalfWidth * scale);
        background = expose(background, rotor, blend.count, centre, blend.halfWidth * scale);
    } else {
        background = expose(background, rotor, blend.count, centre, blend.halfWidth * scale);
        background = expose(background, parts, blend.internalCount, centre, blend.internalHalfWidth * scale);
    }
    pixel = vec4(background, 1.0);
}
