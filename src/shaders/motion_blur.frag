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

// Reciprocal depth is affine across a projected plane. Opposing taps cancel its slope,
// leaving an ink edge on the near side and a short contact shade in recesses.
// Run once, before glass and shutter accumulation, not per moving sub-frame.
vec3 inkAndContact(ivec2 p, vec4 surface) {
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
        edge = max(edge, (2.0*z-a-b)*scale);
        float c = inkDepth(min(p+4*d,last));
        float e = inkDepth(max(p-4*d,ivec2(0)));
        float recess = (c+e-2.0*z)*scale;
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
float eyeAltitude() {
    return clamp(.001*(blend.eyeZ+lighting.pole.w),0.,79.);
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
        end=sqrt(b*b+(80.-altitude)*(earth+80.+r))-b;
    }
    float rayleigh=3./(16.*pi)*(1.+mu*mu);
    const float g=.76;
    float mie=(1.-g*g)/(4.*pi*pow(1.+g*g-2.*g*mu,1.5));
    vec3 scatter=vec3(0);
    vec2 depth=vec2(0);
    float start=0.;
    // Short landscape rays need only a few midpoints. Concentrate sky
    // samples at the near end to resolve the dense aerosol layer.
    int steps=sky ? 10 : 3;
    for (int i=1;i<=steps;i++) {
        float stop=sky ? end*float(i*i)*.01 : end*float(i)/float(steps);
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
    if (!sky) {
        trans=transmission(depth);
        // Indirect sky light builds up with optical depth as well.
        twilight*=1.-trans.g;
    }
    return 24.*scatter+indirect*twilight;
}

vec3 celestialLight(vec3 ray,vec3 sun,float pixelAngle,float visibility) {
    vec3 background=vec3(0);
    vec3 moon=lighting.moon.xyz;
    float separation=length(ray-moon);
    if (visibility>.001) {
        // NASA equatorial panorama: RA increases leftwards from the centre.
        vec3 eq=vec3(dot(ray,lighting.equatorX.xyz),dot(ray,lighting.equatorY.xyz),dot(ray,lighting.pole.xyz));
        vec2 uv=vec2(.5-atan(eq.y,eq.x)/(2.*pi),.5-asin(clamp(eq.z,-1.,1.))/pi);
        float lod=log2(pixelAngle*float(textureSize(stars,0).x)/(2.*pi));
        vec3 catalog=textureLod(stars,uv,max(0.,lod)).rgb;
        // Compress the faint end of the long-exposure map. A bright Moon
        // washes out nearby stars through the same aerosol halo as the Sun.
        float moonlight=.5*(1.-dot(moon,sun))*smoothstep(-.02,.16,moon.z);
        float halo=moonlight/(1.+120.*separation*separation);
        background=pow(catalog,vec3(1.34))*visibility*(1.55-.75*moonlight-.65*halo);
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

vec3 atmosphereSky(vec3 ray) {
    vec3 sun=normalize(lighting.skyDirection.xyz);
    float pixelAngle=2.*blend.tanHalfFov/float(textureSize(scene,0).y);
    if (lighting.skyDirection.w==0.) return 1.-exp(-celestialLight(ray,sun,pixelAngle,1.));
    float altitude=eyeAltitude();
    float horizon=-sqrt(2.*altitude/(earth+altitude));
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

vec3 aerialPerspective(vec3 surface,vec3 ray,float km) {
    vec3 sun=normalize(lighting.skyDirection.xyz);
    vec3 trans;
    vec3 air=scatteredLight(sun,clamp(dot(ray,sun),-1.,1.),eyeAltitude(),ray.z,km,false,trans);
    // The painted surface is already display-referred. Apply extinction,
    // then expose the added light using the same response as the sky.
    return 1.-(1.-surface*trans)*exp(-air);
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
vec4 interfaceHit(vec3 ray,float z,out float travel) {
    vec3 dir=vec3(dot(ray,vec3(blend.rightX,blend.rightY,blend.rightZ))/(blend.aspect*blend.tanHalfFov),
                 -dot(ray,vec3(blend.upX,blend.upY,blend.upZ))/blend.tanHalfFov,
                  dot(ray,vec3(blend.forwardX,blend.forwardY,blend.forwardZ)));
    return traceWater(scene,sceneDepth,z,dir,blend.nearMeters,travel);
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
    vec3 crossing=eye+ray*min(exitM,90.);
    vec3 n=waterNormal(crossing*lighting.skyColor.w,lighting.immersion.y);
    vec2 slope=n.xy/n.z-lighting.immersion.zw;
    vec2 delta=crossing.xy-.5*(lighting.wakeBounds.xy+lighting.wakeBounds.zw);
    if(length(delta)<.5*(lighting.wakeBounds.z-lighting.wakeBounds.x)) slope+=wakeSlope(delta);
    n=normalize(vec3(slope,1.));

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
        float cosI=dot(ray,n);
        vec3 air=refract(ray,-n,ior);
        float fresnel=1.;
        if(cosI>0. && dot(air,air)>.5 && air.z>0.) {
            float travel;
            vec4 object=interfaceHit(air,exitM*forward,travel);
            vec3 sky=atmosphereSky(air);
            for(int i=2;i>=0;--i) sky=cloudLayer(sky,air,36000.,i);
            color=mix(sky,object.rgb,object.a);
            float cosT=dot(air,n);
            float rs=(ior*cosI-cosT)/(ior*cosI+cosT);
            float rp=(cosI-ior*cosT)/(cosI+ior*cosT);
            fresnel=.5*(rs*rs+rp*rp);
        }
        vec3 reflection=veil;
        if(fresnel>.08) {
            float travel;
            vec4 bounced=interfaceHit(reflect(ray,n),exitM*forward,travel);
            reflection=mix(veil,bounced.rgb,bounced.a*exp(-extinction*travel));
        }
        color=mix(color,reflection,fresnel);
    } else if(hit<90.) {
        color=inkAndContact(p,surface);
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
    vec4 surface=texelFetch(scene,p,0);
    if(lighting.immersion.y>0.) {
        pixel=vec4(underwater(p,ray,surface,depth),1.);
        return;
    }
    vec3 background;
    if(depth<=0.) background=atmosphereSky(ray);
    else if(surface.a<0.) {
        // Floating-point scene target stores a normal and rain coverage
        // for mapped water. Resolve once the opaque pass is complete.
        vec3 n=normalize(vec3(surface.xy,sqrt(max(0.,1.-dot(surface.xy,surface.xy)))));
        vec3 r=reflect(ray,n);
        vec3 dir=vec3(dot(r,vec3(blend.rightX,blend.rightY,blend.rightZ))/(blend.aspect*blend.tanHalfFov),
                      -dot(r,vec3(blend.upX,blend.upY,blend.upZ))/blend.tanHalfFov,
                      dot(r,vec3(blend.forwardX,blend.forwardY,blend.forwardZ)));
        float z=viewDepth(depth,blend.nearMeters);
        vec4 hit=traceWater(scene,sceneDepth,z,dir,blend.nearMeters);
        float packed=round(surface.z);
        float along=dot(ray,vec3(blend.forwardX,blend.forwardY,blend.forwardZ));
        vec3 metres=vec3(blend.eyeX,blend.eyeY,blend.eyeZ)+ray*(z/along);
        vec3 pWorld=metres*lighting.skyColor.w;
        background=waterLight(pWorld,ray,n,floor(packed/64.)/31.,hit,mod(packed,64.)/63.);
        if(lighting.truck.w>0. || lighting.lantern[0].position.w>0.) {
            background+=.16*(truckLight(pWorld,n)+lanternLight(pWorld,n));
        }
    } else background=inkAndContact(p,surface);
    float range=lighting.farMeters;
    if (depth>0. && lighting.skyDirection.w>0.) {
        // Decode engine_scene.frag's distance tag. Character pixels have
        // unit alpha and are confined to the immediate workshop.
        float tag=abs(surface.a);
        bool terrain=tag>1.;
        float km=surface.a>=plantRangeBase ? (tag-plantRangeBase)/plantRangeScale :
                 terrain ? tag-1. : 1./max(tag,.0001)-1.;
        range=1000.*km;
        // Leave the workshop untouched, including the moving layers below.
        if (range>20.)
            background=mix(background,aerialPerspective(background,ray,km),smoothstep(20.,80.,range));
        vec2 window=terrain ? lighting.terrainRange.xy : vec2(lighting.fadeStart,lighting.skyDirection.w);
        float horizontal=range*length(ray.xy)*lighting.skyColor.w;
        if (horizontal>window.x)
            background=mix(background,atmosphereSky(ray),smoothstep(window.x,window.y,horizontal));
    }
    // Composite back to front, including flights above or inside a layer.
    for (int i=0;i<3;i++)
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
