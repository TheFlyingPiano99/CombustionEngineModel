#version 450
layout(location = 0) in vec3 position;
layout(location = 1) in vec4 paint;
layout(push_constant) uniform Panel {
    mat4 projection;
} panel;
layout(location = 0) out vec4 color;
layout(location = 1) flat out float additive;

void main() {
    vec4 clip = panel.projection * vec4(position.xy, 0, 1);
    gl_Position = vec4(clip.x, -clip.y, (clip.z + clip.w) * 0.5, clip.w);
    color = paint;
    additive = position.z;
}
