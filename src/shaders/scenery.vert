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
    // Building parts above ground don't need the buried foundation skirt.
    bool elevated=sizeTint.w<0. && material.a!=-9.;
    float variation=elevated ? -1.-sizeTint.w : sizeTint.w;
    float tint=.84+.32*variation;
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
        // Bridge beams use the fourth component for longitudinal grade.
        if(material.a==-9.) {
            p.z+=p.x*sizeTint.w;
            tint=1.;
        }
        // The mapped height includes the roof, not just the walls.
        if(material.a==-6. || material.a==-5.) {
            float rise=min(.16*sizeTint.z,.52*sizeTint.y);
            p.z=min(position.z,1.)*(sizeTint.z-rise)+max(0.,position.z-1.)*rise/.22;
        }
        bool tower=material.a==-10. || material.a==-11.;
        float row=0.;
        if(tower) {
            // Both the glazing and the terrace share the exact same floor
            // line. Keep the top of the mechanical crown at mapped height.
            float floors=max(1.,round(sizeTint.z/(material.r*3.55)));
            row=position.z*floors;
            if(position.z>=0.) {
                row=round(row);
                p.z=row*sizeTint.z/floors;
            }
        }
        if(elevated) p.z=max(0.,p.z);
        worldPosition=positionAngle.xyz+vec3(rotation*p.xy,p.z);
        vec3 n=normal/sizeTint.xyz;
        if(material.a==-9.) n.x-=n.z*sizeTint.w;
        worldNormal=normalize(vec3(rotation*n.xy,n.z));
        vec3 color=material.a==-11. ? vec3(.29,.36,.42) : material.rgb;
        if (material.a==-5. && color.r>.5 && color.g<.3 && variation<.5) color=vec3(.27,.32,.34);
        surfaceColor=vec4(color*tint,0);
        if(material.a==-6. || material.a==-10.) {
            bool endWall=abs(normal.x)>.5;
            float radius=tower ? material.g : 1.;
            float halfWidth=radius*(endWall ? sizeTint.y : sizeTint.x);
            float bayWidth=tower ? 2.45 : 2.8+variation;
            float bays=max(1.,round(2.*halfWidth/(material.r*bayWidth)));
            float column=.5+.5*(endWall ? position.y : position.x)/radius;
            if(!tower) row=position.z*max(1.,round(sizeTint.z/(material.r*3.15)));
            if(elevated) row=max(0.,row);
            // Integer local face IDs don't change with perspective, mesh
            // LOD or the orientation of a building in world coordinates.
            float face=endWall ? (normal.x>0. ? 0. : 1.) : (normal.y>0. ? 2. : 3.);
            float seed=round(variation*65535.)+face*65536.;
            surfaceColor=vec4(column*bays,row,seed,tower ? -6.25 : -6.);
        }
    }
    vec4 clip=camera.viewProjection*vec4(worldPosition,1);
    gl_Position=vec4(clip.x,-clip.y,.5*(clip.z+clip.w),clip.w);
}
