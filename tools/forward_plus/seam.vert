#version 450
// A diagonal shared edge forces helper lanes inside the verification scissor.
void main() {
    const vec2 p[6]=vec2[](vec2(-1,-1),vec2(1,-1),vec2(1,1),
                          vec2(1,1),vec2(-1,1),vec2(-1,-1));
    gl_Position=vec4(p[gl_VertexIndex],0,1);
}
