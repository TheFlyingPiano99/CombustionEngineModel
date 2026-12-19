#version 450
layout(location = 0) in vec4 color;
layout(location = 1) flat in float additive;
layout(location = 0) out vec4 result;

void main() {
    vec3 linear = mix(color.rgb / 12.92, pow((color.rgb + 0.055) / 1.055, vec3(2.4)),
                      greaterThan(color.rgb, vec3(0.04045)));
    result = vec4(linear * color.a, color.a * (1 - additive));
}
