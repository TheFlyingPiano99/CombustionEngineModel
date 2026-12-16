#version 450
// Motion blur: the weighted mean of the sub-frames rendered at jittered moments of the frame's exposure.
// The images are indexed by constants only, so no dynamic indexing feature is needed.
layout(set = 0, binding = 0) uniform sampler2D subframes[6];
layout(push_constant) uniform Blend {
    vec4 weights[2];  // per sub-frame, summing to one; unused ones are zero
} blend;
layout(location = 0) out vec4 pixel;

void main() {
    ivec2 p = ivec2(gl_FragCoord.xy);
    vec3 sum = texelFetch(subframes[0], p, 0).rgb * blend.weights[0].x
             + texelFetch(subframes[1], p, 0).rgb * blend.weights[0].y
             + texelFetch(subframes[2], p, 0).rgb * blend.weights[0].z
             + texelFetch(subframes[3], p, 0).rgb * blend.weights[0].w
             + texelFetch(subframes[4], p, 0).rgb * blend.weights[1].x
             + texelFetch(subframes[5], p, 0).rgb * blend.weights[1].y;
    pixel = vec4(sum, 1.0);
}
