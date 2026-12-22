#version 450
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
// Set 1 is the same lighting buffer used by the workshop materials.  Only the
// prefix through ambient is needed here; retaining the std140 field order keeps
// skyDirection and skyColor at the exact offsets written by the CPU.
layout(set = 1, binding = 0) uniform SkyLighting {
    mat4 lampViewProjection;
    vec4 lampPosition;
    vec4 lampColor;
    vec4 lampAxis;
    vec4 skyDirection;
    vec4 skyColor;
    vec4 ambient;
} lighting;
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
    float eyeX,eyeY,eyeZ,lowCover,midCover,highCover,cloudBase,windX,windY,nearMeters;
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

// Depth is affine across a projected plane. Opposing taps cancel its slope,
// leaving an ink edge on the near side and a short contact shade in recesses.
// Run once, before glass and shutter accumulation, not per moving sub-frame.
vec3 inkAndContact(ivec2 p, vec3 base) {
    float z = texelFetch(sceneDepth, p, 0).r;
    if (z >= 1.0) return base;
    ivec2 last = textureSize(sceneDepth, 0) - 1;
    float scale = 1.0 / max(1.0 - z, 0.0001);
    float edge = 0.0, contact = 0.0;
    for (int i = 0; i < 2; ++i) {
        ivec2 d = i == 0 ? ivec2(1,0) : ivec2(0,1);
        float a = texelFetch(sceneDepth, min(p+d,last), 0).r;
        float b = texelFetch(sceneDepth, max(p-d,ivec2(0)), 0).r;
        edge = max(edge, (a + b - 2.0*z)*scale);
        float c = texelFetch(sceneDepth, min(p+4*d,last), 0).r;
        float e = texelFetch(sceneDepth, max(p-4*d,ivec2(0)), 0).r;
        float recess = (2.0*z - c - e)*scale;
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

float skyHash(vec3 cell) {
    return fract(sin(dot(cell, vec3(12.9898, 78.233, 37.719))) * 43758.5453);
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

vec3 atmosphereSky(vec3 ray) {
    vec3 sun = normalize(lighting.skyDirection.xyz);
    float sunElevation = sun.z;
    float daylight = smoothstep(-0.18, 0.12, sunElevation);
    float twilight = 1.0 - smoothstep(0.035, 0.28, abs(sunElevation));
    float horizon = 1.0 - clamp(ray.z, 0.0, 1.0);

    // The zenith/horizon blend provides the large-scale atmosphere even when
    // no terrain is in view.  The night branch remains visible instead of
    // being washed out by the daytime scattering terms.
    const vec3 nightZenith = vec3(0.002, 0.004, 0.018);
    const vec3 nightHorizon = vec3(0.012, 0.018, 0.055);
    const vec3 dayZenith = vec3(0.075, 0.23, 0.58);
    const vec3 dayHorizon = vec3(0.58, 0.76, 0.94);
    vec3 zenith = mix(nightZenith, dayZenith, daylight);
    vec3 horizonColor = mix(nightHorizon, dayHorizon, daylight);
    vec3 color = mix(zenith, horizonColor, pow(horizon, 0.62));

    float mu = clamp(dot(ray, sun), -1.0, 1.0);
    float rayleighPhase = 0.75 * (1.0 + mu * mu);
    float rayleighAmount = 0.035 + 0.24 * daylight + 0.30 * twilight;
    color += vec3(0.055, 0.16, 0.52) * rayleighPhase * rayleighAmount
           * (0.25 + 0.75 * horizon);

    // Forward-peaked Mie scattering produces the warm low-sun glow around
    // sunrise and sunset while remaining restrained at noon and at midnight.
    const float g = 0.76;
    float miePhase = (1.0 - g * g) / pow(1.0 + g * g - 2.0 * g * max(mu, 0.0), 1.5);
    float mieAmount = (0.018 + 0.11 * twilight + 0.045 * daylight) * miePhase;
    vec3 sunsetTint = mix(vec3(0.92, 0.20, 0.045), vec3(1.0, 0.74, 0.42), daylight);
    color += sunsetTint * mieAmount * smoothstep(0.0, 0.75, horizon);

    float sunAlignment = max(dot(ray, sun), 0.0);
    color += vec3(1.0, 0.83, 0.56) * pow(sunAlignment, 32.0) * (0.025 + 0.18 * twilight)
           + vec3(1.0, 0.92, 0.72) * pow(sunAlignment, 1800.0) * daylight;

    // A sparse deterministic star field is visible only above the horizon at
    // night, giving the user an unmistakable night sky without a texture.
    vec3 starCell = floor((ray + 1.0) * vec3(260.0, 360.0, 260.0));
    float star = step(0.9983, skyHash(starCell)) * smoothstep(-0.02, 0.18, ray.z);
    color += vec3(0.72, 0.82, 1.0) * star * (1.0 - daylight);
    return max(color, vec3(0.0));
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

vec3 cloudLayer(vec3 background, vec3 ray, float limit, float base, float height,
                float coverage, float opacity, float scale) {
    if (coverage<=0.) return background;
    vec3 origin=vec3(blend.eyeX-blend.windX,blend.eyeY-blend.windY,blend.eyeZ);
    float dz=abs(ray.z)<.0001 ? .0001 : ray.z;
    vec2 t=(vec2(base,base+height)-origin.z)/dz;
    float start=max(0.,min(t.x,t.y)), end=min(limit,max(t.x,t.y));
    if (end<=start) return background;
    vec3 sun=normalize(lighting.skyDirection.xyz);
    float day=smoothstep(-.16,.16,sun.z);
    float sunset=1.-smoothstep(.0,.32,abs(sun.z));
    float glow=pow(max(0.,dot(ray,sun)),12.);
    vec3 shade=mix(vec3(.016,.023,.048),vec3(.40,.49,.62),day);
    vec3 light=mix(vec3(.07,.09,.16),vec3(1.,.98,.93),day);
    light+=sunset*vec3(.44,.12,.02)+day*glow*vec3(.7,.57,.45);
    float stride=(end-start)/8.;
    vec3 sum=vec3(0);
    float transmission=1.;
    for(int i=0;i<8;i++) {
        float distance=start+(float(i)+.5)*stride;
        vec3 p=origin+ray*distance;
        float h=(p.z-base)/height;
        vec3 q=vec3(p.xy/scale,p.z/height*.74);
        float n=.66*cloudNoise(q)+.24*cloudNoise(q*2.7+14.)+.1*cloudNoise(q*6.9-35.);
        float profile=smoothstep(0.,.16,h)*(1.-smoothstep(.47,1.,h));
        float density=smoothstep(.64,.86,n+.66*coverage-.15*(1.-profile))*profile;
        density*=smoothstep(0.,.08,coverage)*(1.-smoothstep(18000.,36000.,distance));
        float alpha=1.-exp(-density*opacity*min(stride/height,.65));
        float lit=clamp(.24+.78*h-.29*density+.19*glow,0.,1.);
        sum+=transmission*alpha*mix(shade,light,lit);
        transmission*=1.-alpha;
        if (transmission<.015) break;
    }
    return sum+transmission*background;
}

void main() {
    ivec2 p = ivec2(gl_FragCoord.xy);
    float depth = texelFetch(sceneDepth, p, 0).r;
    // Perspective depth compresses kilometre-scale terrain into the last
    // fraction of the range. Only the untouched clear value is sky.
    vec3 ray=viewRay(p);
    vec3 background = depth >= 1.0
        ? atmosphereSky(ray)
        : inkAndContact(p, texelFetch(scene, p, 0).rgb);
    if (blend.lowCover+blend.midCover+blend.highCover>0.) {
        float cosine=dot(ray,vec3(blend.forwardX,blend.forwardY,blend.forwardZ));
        float farMeters=9100.+abs(blend.eyeZ);
        float range=depth>=1. ? 36000. : blend.nearMeters /
            (cosine*(1.-depth+depth*blend.nearMeters/farMeters));
        // Composite back to front, including flights above or inside a layer.
        if (ray.z>=0.) {
            background=cloudLayer(background,ray,range,7200.,900.,blend.highCover,1.3,3800.);
            background=cloudLayer(background,ray,range,3400.,1200.,blend.midCover,3.,2300.);
            background=cloudLayer(background,ray,range,blend.cloudBase,780.,blend.lowCover,5.,1350.);
        } else {
            background=cloudLayer(background,ray,range,blend.cloudBase,780.,blend.lowCover,5.,1350.);
            background=cloudLayer(background,ray,range,3400.,1200.,blend.midCover,3.,2300.);
            background=cloudLayer(background,ray,range,7200.,900.,blend.highCover,1.3,3800.);
        }
    }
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
