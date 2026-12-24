#version 450
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec4 material;
layout(push_constant) uniform Camera {
    mat4 viewProjection;
    vec4 eye;
} camera;
layout(location = 0) out vec3 worldPosition;
layout(location = 1) out vec3 worldNormal;
layout(location = 2) out vec4 surfaceColor;
layout(location = 3) flat out uint buildingID;
layout(location = 4) flat out int buildingSlot;
layout(location = 5) flat out vec3 cardGrid;

void main() {
    vec3 local=camera.eye.w<=0. ? position-camera.eye.xyz : position;
    vec4 clip = camera.viewProjection * vec4(local, 1.0);
    gl_Position = vec4(clip.x, -clip.y, clip.z, clip.w);
    // Interpolate small offsets while travelling. Adjacent ground pixels
    // can be much closer together than the ULP of the absolute position.
    worldPosition = camera.eye.w==0. ? local : position;
    worldNormal = normal;
    surfaceColor = material;
    buildingID = 0u;
    buildingSlot = -1;
    cardGrid = vec3(0.);
}
