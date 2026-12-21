#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

// Flat painted water. The short pale strokes break up into islands along
// the quay, rather than displacing the surface or perturbing its normal.
vec3 canal(vec3 p, float time) {
    vec2 uv = p.xy;
    float offshore = max(0.0, p.x - lighting.hallMax.x);
    float warp = sin(uv.y * .28 + uv.x * .21 + .61*time)
               + .35*sin(uv.y * .76 - .83*time);
    float rolling = sin(uv.x * .87 + warp - .68*time)
                  + .51*sin(uv.x * 1.53 - uv.y * .19 + .51*time);
    float bands = smoothstep(-.05, .09, rolling);
    float wake = uv.x * 3.1 + warp * 1.3 + .32*sin(uv.y * 1.14) - 1.04*time;
    float width = max(.035, fwidth(wake));
    float detail = 1.0 - smoothstep(.5, 2.4, width);
    float broken = sin(.48*uv.y + .91*uv.x - .43*time)
                 + .54*sin(1.37*uv.y - .36*uv.x + .65*time);
    float crest = smoothstep(.82 - width*.22, .89 + width*.22, sin(wake));
    float glint = crest * smoothstep(.38, .56, broken) * detail;
    // A jade shadow under the quay, blue-green reaches and warm sky flecks.
    vec3 paint = mix(vec3(.085,.295,.33), vec3(.13,.41,.42), bands);
    paint = mix(paint, vec3(.19,.49,.49), smoothstep(1.0,1.15,rolling));
    paint = mix(vec3(.065,.225,.255), paint, smoothstep(7.0,15.0,offshore + warp));
    paint = mix(paint, vec3(.40,.66,.60), glint);
    paint = mix(paint, vec3(.86,.85,.66), glint * smoothstep(.99,1.14,broken));
    // Short, broken ochre and slate reflections beneath the opposite sheds.
    float wharf = smoothstep(151.0, 318.0, offshore + 9.0 * rolling);
    float sheds = sin(.112 * uv.y + .52 * warp + .22 * rolling);
    vec3 reflection = mix(vec3(.13,.25,.29), vec3(.42,.42,.31), smoothstep(.18,.36,sheds));
    return mix(paint, reflection, wharf * (.43 + .19 * bands));
}

void main() {
    if (surfaceColor.a < -3.5) {
        pixel = vec4(canal(worldPosition, camera.eye.w), 1.0);
        return;
    }
    vec3 n = normalize(worldNormal);
    pixel = vec4(paintedSurface(worldPosition, n, camera.eye.xyz, surfaceColor, true), 1.0);
}
