#version 450
layout(location = 0) in vec3 position;
layout(location = 1) in vec4 paint;
layout(push_constant) uniform Item {
    mat3x4 model;  // three affine rows stored as columns
    vec4 light;    // direction to the Sun or Moon in view space, strength
    vec4 placement; // NDC scale, vertical centre, surface (1 dial, -1/-2 chart, -3..-7 book)
    vec4 origin;    // horizontal centre, ring depth, pivot height, cap base
    vec4 toBlade;   // view-to-needle quaternion
    vec4 bladeSize; // half width, half length, cap radius and top
} item;

layout(location = 0) out vec3 viewPosition;
layout(location = 1) flat out vec4 material;
layout(location = 2) out vec2 dial;
layout(location = 3) out vec3 receiver;
layout(location = 4) flat out vec4 bladeLight;
layout(location = 5) flat out vec4 size;
layout(location = 6) flat out vec4 keyLight;

vec3 inBladeFrame(vec3 v) {
    vec4 q=item.toBlade;
    return v+2*cross(q.xyz,cross(q.xyz,v)+q.w*v);
}

void main() {
    viewPosition = vec4(position,1) * item.model;
    keyLight = item.light;
    bool paper = item.placement.w < 0;
    material = paper ? vec4(0,0,0,item.placement.w) : paint;
    dial = paper ? (paint.rb * 256.0 + paint.ga) / 257.0 : position.xy;
    // Orthographic inspection camera, +Z towards the eye, reversed depth.
    vec2 p = viewPosition.xy * item.placement.xy;
    gl_Position = vec4(p.x + item.origin.x, -p.y - item.placement.z,
                       .35 + item.origin.y + .21 * viewPosition.z, 1);
    receiver=vec3(0);
    bladeLight=vec4(0);
    size=vec4(0);
    if(item.placement.w > 0) {
        vec3 pivot=vec4(0,0,item.origin.z,1)*item.model;
        receiver=inBladeFrame(viewPosition-pivot);
        bladeLight=vec4(inBladeFrame(item.light.xyz),item.origin.w);
        size=item.bladeSize;
    }
}
