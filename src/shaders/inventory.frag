#version 450
layout(location = 0) in vec3 toLamp;
layout(location = 1) flat in vec4 material;
layout(location = 2) in vec2 dial;
layout(location = 3) flat in vec2 shadowOffset;
layout(location = 0) out vec4 result;

void main() {
    // Faceted metal and flat enamel. Derive a two-sided normal so the
    // inside of the lid lights correctly as it turns through vertical.
    vec3 n = normalize(cross(dFdy(toLamp), dFdx(toLamp)));
    if (n.z < 0) n = -n;
    vec3 l = normalize(toLamp);
    float falloff = 34.0 / (9.0 + dot(toLamp,toLamp));
    float diffuse = max(dot(n,l),0);
    float sheen = pow(max(dot(n,normalize(l + vec3(0,0,1))),0),38) * material.a;
    vec3 albedo = pow(material.rgb,vec3(2.2));
    vec3 illumination = vec3(1,.855,.66) * falloff;
    vec3 color = albedo * (vec3(.32,.33,.36) + illumination * diffuse) + illumination * sheen * .56;
    if (dot(shadowOffset,shadowOffset) > 0) {
        vec2 p = dial - shadowOffset;
        float blade = max(abs(p.x) - .086 * (1 - abs(p.y)/.534), abs(p.y) - .534);
        float shadow = min(blade, length(p) - .105);
        color *= mix(.64,1,smoothstep(-.012,.025,shadow));
        color *= 1 - .25 * smoothstep(.74,.84,length(dial));
    }
    result = vec4(color,1);
}
