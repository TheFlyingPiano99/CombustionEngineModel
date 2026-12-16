#version 450
// The inverted-hull outline: the mesh pushed out along its normals, drawn with its front faces culled. The
// width is the material's, but at least about a pixel and a half at any distance.
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec2 uv;
layout(push_constant) uniform Material {
    mat4 viewProjection;
    vec4 eye;       // xyz: camera, w: outline width in scene units
    vec4 baseColor;
    vec4 shade;     // rgb: outline colour
    vec4 emissive;
} material;

void main() {
    float width = max(material.eye.w, 0.0016 * distance(material.eye.xyz, position));
    vec4 clip = material.viewProjection * vec4(position + normalize(normal) * width, 1.0);
    gl_Position = vec4(clip.x, -clip.y, (clip.z + clip.w) * 0.5, clip.w);
}
