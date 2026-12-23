#version 450
// A sun/moon facing card carries the model's light-space front depth.
// Write the actual canopy depth, never a flat rectangular blocker.
layout(set=0,binding=3) uniform sampler2DArray plantAtlas;
layout(location=2) in vec4 surfaceColor;
void main() {
    vec2 uv=surfaceColor.xy;
    float lod=clamp(log2(128.*max(length(dFdx(uv)),length(dFdy(uv)))),0.,7.);
    float border=.5*exp2(ceil(lod))/128.;
    vec2 p=clamp(uv,border,1.-border);
    vec4 depth=textureLod(plantAtlas,vec3((2.+p.x)/3.,p.y,surfaceColor.z),lod);
    if(depth.a<.32) discard;
    float offset=(2.*depth.r/depth.a-1.)*surfaceColor.w;
    gl_FragDepth=clamp(gl_FragCoord.z-offset+.016*surfaceColor.w,0.,1.);
}
