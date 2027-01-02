#version 450
#ifdef ROUTE_PRISM
layout(location = 0) in vec3 corners[8];
layout(location = 8) in vec4 material;
#else
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec4 material;
layout(location = 3) in uint part;
#endif
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
layout(location = 0) out vec3 worldPosition;
layout(location = 1) out vec3 worldNormal;
layout(location = 2) out vec4 surfaceColor;
layout(location = 3) flat out uint buildingID;
layout(location = 4) flat out int buildingSlot;
layout(location = 5) flat out vec3 cardGrid;
layout(location = 6) out float shoreDetail;

void main() {
#ifdef ROUTE_PRISM
    // One procedural box per fitted prism. Preserve the exact triangle
    // split and winding of the top, reversed bottom and four side panels.
    const int indices[36]=int[36](
        0,1,2,0,2,3, 7,6,5,7,5,4,
        0,4,5,0,5,1, 1,5,6,1,6,2,
        2,6,7,2,7,3, 3,7,4,3,4,0);
    int v=gl_VertexIndex%36;
    int first=v-v%3;
    vec3 a=corners[indices[first]];
    vec3 n=cross(corners[indices[first+1]]-a,corners[indices[first+2]]-a);
    vec3 normal=dot(n,n)>0. ? normalize(n) : vec3(0.,0.,1.);
    vec3 position=corners[indices[v]];
    uint part=material.w==-0.85 ? 0xfffffffeu : 0u;
#endif
    // One connected bank/bed topology, including the native DEM stitch.
    // The water instance keeps its natural grade outside a solved plane.
    bool terrain=material.w < -7.5;
    bool constrained=terrain && material.z > -1.e19;
    // Draw water first so it wins an exact depth tie on an unresolved
    // stream. Solid ground remains intact even in triangles with no soundings.
    bool water=terrain && gl_InstanceIndex==1;
    vec3 p=position;
    float bedDrop=terrain ? uintBitsToFloat(part&~255u) : 0.;
    shoreDetail=float((part>>2u)&63u)/63.;
    if(water) p.z=constrained ? material.z : position.z;
    else p.z-=bedDrop;
    vec3 local=camera.eye.w<=0. ? p-camera.eye.xyz : p;
    // Curve pavement stores the low coordinate parts in the unused
    // marking channels. Add them in camera space, as in route_draw.hpp.
    bool routeSurface=part==0xffffffffu && material.w==-3.625;
    if(routeSurface) local+=material.xyz;
    vec4 clip = camera.viewProjection * vec4(local, 1.0);
    bool marking=material.w==-3.5625;
    bool railHead=part==0xfffffffeu && material.w==-0.85;
    if(camera.eye.w==0.) {
        // Reversed Z. At grazing angles subpixel rasterization of two
        // coplanar meshes with different diagonals can differ by many
        // depth codes. Scale separation by inverse incidence and keep
        // flush steel and markings in front of the wearing surface.
        // Only clip depth changes. Shadows and tyre heights stay exact.
        float depth=max(clip.z,clip.w/65536.);
        if(routeSurface || marking || railHead) {
            float incidence=abs(dot(normal,local))/max(length(local),1.e-6);
            float separation=1.e-5/max(incidence,.01);
            clip.z+=depth*separation*(routeSurface ? 1. : 2.);
        } else if(material.w<=-3.625 && material.w>=-3.875) {
            clip.z+=depth*(material.w==-3.875 ? 1.e-6 : 2.e-6);
        }
    }
    gl_Position = vec4(clip.x, -clip.y, clip.z, clip.w);
    // Interpolate small offsets while travelling. Adjacent ground pixels
    // can be much closer together than the ULP of the absolute position.
    worldPosition = camera.eye.w==0. ? local : p;
    // The projected layer needs bank clearance, not a terrain normal.
    worldNormal = water ? vec3(float(part&1u),p.z-position.z,constrained ? 1. : 0.) : normal;
    surfaceColor = routeSurface ? vec4(0.,0.,0.,material.w) : material;
    if(marking) surfaceColor.w=0.;
    if(terrain) surfaceColor.z=(constrained ? material.z-position.z : 0.)+bedDrop;
    // Ordinary scene draws use instance zero. Older route uploads use
    // the number of newer coverage footprints as their first instance.
#ifdef ROUTE_PRISM
    // firstVertex carries the route coverage layer. The instance index
    // now addresses an individual sleeper section, rail or bridge member.
    buildingID=uint(gl_VertexIndex/36);
#else
    buildingID = terrain ? 0u : uint(gl_InstanceIndex);
#endif
    // Mission stamps share the road stencil. Keep all four glyphs flat.
    buildingSlot = material.w==-6.75 ? int(part) : (water ? -2 : -1);
    cardGrid = vec3(0.);
}
