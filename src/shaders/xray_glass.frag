#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(set = 1, binding = 3) uniform sampler2D sceneDepth;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

vec3 canal(vec3 p, float time) {
    // Same phases as the water solver. Resolve the short wind ripples
    // in the highlights only where the projected pixels can represent them.
    vec2 uv = p.xy;
    float swell = 0.0, ripple = 0.0;
    for (int i=0; i<8; ++i) {
        vec4 m = lighting.canalWaves[i];
        float phase = dot(m.xy,uv) + m.z;
        float h = m.w*sin(phase)*(1.0-smoothstep(.7,2.8,fwidth(phase)));
        if (i<3) swell += h;
        else ripple += h;
    }
    time *= .5;
    float offshore = max(0.0, p.x - lighting.hallMax.x);
    float warp = sin(uv.y * .28 + uv.x * .21 + .61*time)
               + .35*sin(uv.y * .76 - .83*time);
    float rolling = sin(uv.x * .87 + warp - .68*time)
                  + .51*sin(uv.x * 1.53 - uv.y * .19 + .51*time);
    float bands = smoothstep(-.12, .12, rolling + 18.0*swell);
    float wake = uv.x * 3.1 + warp * 1.3 + .32*sin(uv.y * 1.14) - 1.04*time;
    float width = max(.035, fwidth(wake));
    float detail = 1.0 - smoothstep(.5, 2.4, width);
    float broken = sin(.48*uv.y + .91*uv.x - .43*time)
                 + .54*sin(1.37*uv.y - .36*uv.x + .65*time);
    float crest = smoothstep(.82 - width*.22, .89 + width*.22, sin(wake));
    float glint = crest * smoothstep(.49, .69, broken) * detail * .58;
    glint += .18*smoothstep(.00045,.0022,ripple)*smoothstep(.0,.6,broken);
    // A jade shadow under the quay, blue-green reaches and warm sky flecks.
    vec3 paint = mix(vec3(.085,.295,.33), vec3(.13,.41,.42), bands);
    paint = mix(paint, vec3(.19,.49,.49), smoothstep(1.0,1.15,rolling));
    paint = mix(vec3(.065,.225,.255), paint, smoothstep(7.0,15.0,offshore + warp));
    paint = mix(paint, vec3(.40,.66,.60), glint);
    paint = mix(paint, vec3(.86,.85,.66), glint * smoothstep(.99,1.14,broken));
    paint = mix(vec3(.115,.36,.38), paint, .8);
    // Short, broken ochre and slate reflections beneath the opposite sheds.
    float wharf = smoothstep(151.0, 318.0, offshore + 9.0 * rolling);
    float sheds = sin(.112 * uv.y + .52 * warp + .22 * rolling);
    vec3 reflection = mix(vec3(.13,.25,.29), vec3(.42,.42,.31), smoothstep(.18,.36,sheds));
    return mix(paint, reflection, wharf * (.43 + .19 * bands));
}

void main() {
    float opaqueDepth = texelFetch(sceneDepth, ivec2(gl_FragCoord.xy), 0).r;
    if (gl_FragCoord.z >= opaqueDepth) discard;
    if (surfaceColor.a < -3.5) {
        vec3 paint = canal(worldPosition, camera.eye.w);
        if (surfaceColor.a < -4.5) {
            float h = surfaceColor.r;
            float flow = length(surfaceColor.gb);
            // Incoming swell colours broad bands; reserve scum and white
            // streaks for faster disturbed water around the bow and screw.
            float froth = smoothstep(.27,.65,flow) * smoothstep(.018,.056,h+.035*flow);
            paint *= 1.0 - .15*smoothstep(.012,.042,-h);
            paint = mix(paint, vec3(.38,.72,.68), .29*smoothstep(.018,.045,h));
            paint = mix(paint, vec3(.85,.94,.83), froth);
        }
        // The camera uses a 0.1-unit near plane. Perspective depth is
        // linear in reciprocal view distance. Reconstruct the path from
        // this fragment to the first opaque surface along the same ray.
        float dz = opaqueDepth - gl_FragCoord.z;
        float path = length(worldPosition-camera.eye.xyz) * dz /
                     max(.000001, .1*gl_FragCoord.w - dz);
        // Suspended silt: a little transmission just at the surface, then
        // rapid extinction. The long grazing path hides deeper objects.
        float transmission = opaqueDepth < 1.0 ? .43*exp(-1.32*path) : 0.0;
        pixel = vec4(paint, 1.0-transmission);
        return;
    }
    vec3 n = normalize(worldNormal);
    vec3 light = skyLight(worldPosition, n) + localLight(worldPosition, n, false);
    pixel = vec4(surfaceColor.rgb * mix(light, vec3(1.0), 0.55), surfaceColor.a);
}
