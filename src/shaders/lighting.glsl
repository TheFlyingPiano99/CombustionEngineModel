// The hangar's light, shared by the toon shaders: a sky through the open ends and the skylights, the hanging
// lamp - a spot under its enamel shade, shadow mapped - and the exhaust flames. Light falls in narrow, softened bands.
#ifndef LIGHTING_SET
#define LIGHTING_SET 0
#endif
layout(std140, set = LIGHTING_SET, binding = 0) uniform Lighting {
    mat4 lampViewProjection;
    vec4 lampPosition;      // w: range
    vec4 lampColor;         // w: a shadow map texel
    vec4 lampAxis;          // xyz: down the cable, the shade's axis
    vec4 skyDirection;
    vec4 skyColor;
    vec4 ambient;
    vec4 hallMin;
    vec4 hallMax;           // w: how much of the sky reaches under the roof
    ivec4 counts;           // x: flames
    vec4 flamePosition[8];  // w: range
    vec4 flameColor[8];
    vec4 canalWaves[8];     // xy: wave vector, z: phase, w: amplitude in metres
} lighting;
layout(set = LIGHTING_SET, binding = 1) uniform sampler2DShadow lampShadow;

float toonStep(float x) {
    return 0.28 * smoothstep(0.02, 0.09, x) + 0.34 * smoothstep(0.18, 0.26, x)
         + 0.38 * smoothstep(0.50, 0.60, x);
}

// 1 under the roof, 0 outside.
float shelter(vec3 p) {
    return all(greaterThan(p, lighting.hallMin.xyz)) && all(lessThan(p, lighting.hallMax.xyz)) ? 1.0 : 0.0;
}

vec3 skyLight(vec3 p, vec3 n) {
    float d = dot(n, lighting.skyDirection.xyz);
    // Cool occluded planes, warm sun and a little reflected light from the plank floor.
    float lit = smoothstep(0.04, 0.18, d);
    float indoors = shelter(p);
    vec3 sky = lighting.ambient.rgb * mix(vec3(0.83,0.92,1.12), vec3(1.0), lit);
    sky += lighting.skyColor.rgb * (0.32 + 0.34 * lit + 0.34 * smoothstep(0.55,0.68,d))
         * mix(vec3(0.78,0.88,1.06), vec3(1.10,1.02,0.88), lit);
    return sky * mix(1.0, lighting.hallMax.w, indoors)
         + vec3(0.115,0.071,0.038) * indoors * max(-n.z,0.0);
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
    float t = lighting.lampColor.w;
    return 0.25 * (texture(lampShadow, vec3(uv + vec2(-0.5, -0.5) * t, depth))
                 + texture(lampShadow, vec3(uv + vec2(0.5, -0.5) * t, depth))
                 + texture(lampShadow, vec3(uv + vec2(-0.5, 0.5) * t, depth))
                 + texture(lampShadow, vec3(uv + vec2(0.5, 0.5) * t, depth)));
}

// The lamp's and the flames' light at p, banded like the sun's.
vec3 localLight(vec3 p, vec3 n, bool shadowed) {
    vec3 toLamp = lighting.lampPosition.xyz - p;
    float d = length(toLamp);
    vec3 l = toLamp / max(d, 1e-4);
    float cone = smoothstep(0.34, 0.57, dot(-l, lighting.lampAxis.xyz));   // the shade's 70 degrees, softened
    float r = d / lighting.lampPosition.w;
    vec3 result = vec3(0.0);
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
    vec3 diffuse = skyLight(p, n) + localLight(p, n, shadowed);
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
    vec3 color = paint.rgb * diffuse + key * mix(1.0,0.75,shelter(p));
    color = mix(color * vec3(0.33,0.31,0.37), color, edge);
    return mix(color, paint.rgb, max(0.0,paint.a));
}
