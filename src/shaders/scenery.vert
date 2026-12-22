#version 450
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec4 material;
layout(location=3) in vec4 positionAngle;
layout(location=4) in vec4 sizeTint;
layout(push_constant) uniform Camera { mat4 viewProjection; vec4 eye; } camera;
layout(location=0) out vec3 worldPosition;
layout(location=1) out vec3 worldNormal;
layout(location=2) out vec4 surfaceColor;

void main() {
    float tint=.84+.32*sizeTint.w;
    if (material.a==-7.) {
        vec3 center=positionAngle.xyz+vec3(0,0,.5*sizeTint.z);
        vec3 facing=normalize(camera.eye.xyz-center);
        vec3 right=length(facing.xy)>.001 ? normalize(vec3(-facing.y,facing.x,0)) : vec3(1,0,0);
        vec3 up=cross(facing,right);
        worldPosition=center+right*position.x*sizeTint.x+up*(position.z-.5)*sizeTint.z;
        worldNormal=normalize(facing+vec3(0,0,1.3));
        surfaceColor=vec4(.5+.5*position.x,1.-position.z,tint,-7.);
    } else {
        float c=cos(positionAngle.w),s=sin(positionAngle.w);
        mat2 rotation=mat2(c,s,-s,c);
        vec3 p=position*sizeTint.xyz;
        worldPosition=positionAngle.xyz+vec3(rotation*p.xy,p.z);
        vec3 n=normal/sizeTint.xyz;
        worldNormal=normalize(vec3(rotation*n.xy,n.z));
        vec3 color=material.rgb;
        if (color.r>.5 && color.g<.3 && sizeTint.w<.5) color=vec3(.27,.32,.34);
        surfaceColor=vec4(color*tint,0);
    }
    vec4 clip=camera.viewProjection*vec4(worldPosition,1);
    gl_Position=vec4(clip.x,-clip.y,.5*(clip.z+clip.w),clip.w);
}
