#version 450
layout(location=0) in vec3 position;
layout(push_constant) uniform View { vec4 camera; };
void main() {
    vec3 p=position-camera.xyz;
    gl_Position=vec4(p.x,(p.z-.2*p.y)*1.78,0.5*camera.w,camera.w);
}
