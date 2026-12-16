#version 450
layout(push_constant) uniform Material {
    mat4 viewProjection;
    vec4 eye;
    vec4 baseColor;
    vec4 shade;
    vec4 emissive;
} material;
layout(location = 0) out vec4 pixel;

void main() {
    pixel = vec4(material.shade.rgb, 1.0);
}
