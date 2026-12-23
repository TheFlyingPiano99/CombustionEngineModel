#version 450
#extension GL_GOOGLE_include_directive : require
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec4 surfaceColor;
layout(set = 1, binding = 0) uniform sampler2D sceneColor;
layout(set = 1, binding = 3) uniform sampler2D sceneDepth;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
#define MAPPED_WATER
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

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

void main() {
    if (outsideWindow(worldPosition,camera.eye.xyz)) discard;
    float visibility=1.-windowFade(worldPosition,camera.eye.xyz);
    float opaqueDepth = texelFetch(sceneDepth, ivec2(gl_FragCoord.xy), 0).r;
    if (gl_FragCoord.z >= opaqueDepth) discard;
    if (surfaceColor.a < -3.5) {
        float bank=shore(worldNormal.xy);
        vec2 delta=worldPosition.xy/lighting.skyColor.w-.5*(lighting.wakeBounds.xy+lighting.wakeBounds.zw);
        if (bank<0. || length(delta)>=.5*(lighting.wakeBounds.z-lighting.wakeBounds.x)) discard;
        float depth=localDepth(worldNormal.z,bank);
        vec3 n=waterNormal(worldPosition,depth);
        float foam=rainRings(worldPosition.xy/lighting.skyColor.w);
        if(surfaceColor.a < -4.5) {
            // Once a pixel spans most of a cell the vertex slopes suffice.
            float footprint=max(length(dFdx(delta)),length(dFdy(delta)));
            vec2 slope=surfaceColor.xy;
            if(footprint<.2) slope=mix(wakeSlope(delta),slope,smoothstep(.08,.2,footprint));
            n=normalize(vec3(n.xy/n.z+slope,1.));
            foam+=surfaceColor.z;
        }
        vec3 incident=normalize(worldPosition-camera.eye.xyz);
        vec4 dir=camera.viewProjection*vec4(reflect(incident,n),0.);
        float z=1./gl_FragCoord.w;
        vec4 hit=traceWater(sceneColor,sceneDepth,z/lighting.skyColor.w,vec3(dir.x,-dir.y,dir.w),
                            camera.eye.w/lighting.skyColor.w);
        vec3 paint=waterLight(worldPosition,incident,n,foam,hit,depthTint(depth));
        paint+=.16*(truckLight(worldPosition,n)+lanternLight(worldPosition,n));
        float dz=opaqueDepth-gl_FragCoord.z;
        float path=length(worldPosition-camera.eye.xyz)*dz/max(.000001,camera.eye.w/z-dz);
        // Suspended silt: a little transmission just at the surface, then
        // rapid extinction. The long grazing path hides deeper objects.
        float transmission = opaqueDepth < 1.0 ? .43*exp(-1.32*path) : 0.0;
        pixel = vec4(paint, visibility*(1.0-transmission));
        return;
    }
    vec3 n = normalize(worldNormal);
    // Negative opacity above the water tags denotes window glass.
    // Keep a clear view straight through two panes, but catch the sky
    // and a small sun glint when looking along the sheet.
    if(surfaceColor.a<0.) {
        vec3 view=normalize(camera.eye.xyz-worldPosition);
        vec3 reflected=reflect(-view,n);
        float grazing=pow(1.-clamp(dot(view,n),0.,1.),5.);
        float glint=pow(max(0.,dot(reflected,lighting.source.xyz)),320.);
        vec3 sky=mix(surfaceColor.rgb,vec3(.32,.54,.79),smoothstep(.0,.85,reflected.z));
        vec3 direct=directLight(worldPosition,n);
        vec3 light=lighting.ambient.rgb+direct*(.55+grazing);
        pixel=vec4(sky*light+direct*glint*2.,
                   visibility*mix(-surfaceColor.a,.62,grazing));
        return;
    }
    vec3 light = skyLight(worldPosition, n) + localLight(worldPosition, n, false);
    pixel = vec4(surfaceColor.rgb * mix(light, vec3(1.0), 0.55), surfaceColor.a*visibility);
}
