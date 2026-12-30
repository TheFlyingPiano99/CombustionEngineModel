#version 450
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec4 material;
layout(location = 3) in uint part;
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
    // Reversed Z: separate nearly coincident fragments by a few floating
    // point depth codes, NOT a world-space height offset. Leave shadow
    // cameras (conventional depth), wheel contacts and silhouettes alone.
    // Pavement also wins over the gravel bevel at shared lips.
    if(camera.eye.w==0. && material.w<=-3.625 && material.w>=-3.875)
        clip.z+=max(clip.z,clip.w/65536.)*(material.w==-3.875 ? 1.e-6 : 2.e-6);
    bool marking=material.w==-3.5625;
    if(camera.eye.w==0. && marking) clip.z+=max(clip.z,clip.w/65536.)*4.e-6;
    gl_Position = vec4(clip.x, -clip.y, clip.z, clip.w);
    // Interpolate small offsets while travelling. Adjacent ground pixels
    // can be much closer together than the ULP of the absolute position.
    worldPosition = camera.eye.w==0. ? local : p;
    // The projected layer needs bank clearance, not a terrain normal.
    worldNormal = water ? vec3(float(part&1u),p.z-position.z,constrained ? 1. : 0.) : normal;
    surfaceColor = routeSurface ? vec4(0.,0.,0.,material.w) : material;
    if(marking) surfaceColor.w=0.;
    if(terrain) surfaceColor.z=(constrained ? material.z-position.z : 0.)+bedDrop;
    buildingID = 0u;
    buildingSlot = water ? -2 : -1;
    cardGrid = vec3(0.);
}
