#version 450
#extension GL_GOOGLE_include_directive : require
// MToon-style toon shading: a hard step between the lit base colour and the shade colour, shifted and
// softened by the material, under the scene's sun, with alpha-tested overlays (eyes, brows, lashes).
layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec2 texcoord;
layout(set = 0, binding = 0) uniform sampler2D baseMap;
layout(set = 0, binding = 1) uniform sampler2D shadeMap;
layout(set = 0, binding = 2) uniform sampler2D emissiveMap;
layout(push_constant) uniform Material {
    mat4 viewProjection;
    vec4 eye;
    vec4 baseColor;
    vec4 shade;
    vec4 emissive;
} material;
#define LIGHTING_SET 1
#include "lighting.glsl"
layout(location = 0) out vec4 pixel;

void main() {
    vec4 base = texture(baseMap, texcoord) * material.baseColor;
    if (base.a < 0.5) {
        discard;
    }
    vec3 n = normalize(gl_FrontFacing ? worldNormal : -worldNormal);
    vec3 view = normalize(material.eye.xyz - worldPosition);
    float toony = material.shade.a;
    float light = dot(n, normalize(vec3(0.35, -0.55, 0.8))) + material.emissive.a;
    float lit = clamp((light + 1.0 - toony) / max(2.0 - 2.0 * toony, 1e-3), 0.0, 1.0);
    vec3 shade = texture(shadeMap, texcoord).rgb * material.shade.rgb;
    vec3 color = mix(shade * 0.82, base.rgb, lit);
    // A faint rim light keeps her silhouette readable against the dark deck.
    float rim = pow(1.0 - clamp(dot(n, view), 0.0, 1.0), 4.0) * 0.18;
    // Under the roof the sky is dimmer; the lamp and the flames add their light, the lamp's shadowed.
    color *= mix(1.0, lighting.hallMax.w + 0.15, shelter(worldPosition));
    color += base.rgb * localLight(worldPosition, n, true);
    color += rim * base.rgb + texture(emissiveMap, texcoord).rgb * material.emissive.rgb;
    pixel = vec4(color, 1.0);
}
