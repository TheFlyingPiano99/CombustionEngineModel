#version 450
#extension GL_GOOGLE_include_directive : require
#define PLANT_UNIFORMS_ONLY
#include "lighting.glsl"
// ScenePass: 1 solid meshes, 2 wood/cards/particles, 3 grass, 4 tree shadows, 5 attached leaves, 6 traffic.
layout(constant_id=0) const uint scenePass=1u;
layout(location=0) in vec3 position;
layout(location=1) in vec3 normal;
layout(location=2) in vec4 material;
layout(location=3) in vec4 positionAngle;
layout(location=4) in vec4 sizeTint;
// Same view/eye prefix as the fragment stage, plus scenery-only data.
layout(push_constant) uniform SceneryCamera {
    mat4 viewProjection;
    vec4 eye;
    vec4 wind;    // east, north, gust phase, units per metre
    vec4 vehicle; // centre in metres, forward axis scaled by grass reach
    vec4 axles;   // half wheelbase, half track, signed speed, ground z
} camera;
layout(location=0) out vec3 worldPosition;
layout(location=1) out vec3 worldNormal;
layout(location=2) out vec4 surfaceColor;
layout(location=3) flat out uint buildingID;
layout(location=4) flat out int buildingSlot;
layout(location=5) flat out vec3 cardGrid; // cards: counts; walls: bay count and bay size in metres
layout(location=6) out float shoreDetail;

// Bearing in the model's frame. View 0 looks from -Y, increasing toward
// +X. Keep the fractional sector to blend adjacent captures at the seam.
float bearing(vec2 axis,float yaw) {
    float angle=dot(axis,axis)>.0000001 ? atan(axis.x,-axis.y) : 0.;
    return fract((angle-yaw)*.15915494309)*8.;
}
void projectVertex() {
    // In the relative camera pass grass already expanded from a
    // camera-relative patch, before adding any centimetre-sized offsets.
    if(camera.eye.w==0. && scenePass!=3u) worldPosition-=camera.eye.xyz;
    vec3 local=camera.eye.w<0. ? worldPosition-camera.eye.xyz : worldPosition;
    vec4 clip=camera.viewProjection*vec4(local,1);
    gl_Position=vec4(clip.x,-clip.y,clip.z,clip.w);
}
// Coherent bending at shared branch joints. Wind phase is integrated
// by the renderer so gusts don't jump when speed changes.
vec2 treeLean(vec3 local,float yaw,int species) {
    vec2 root=positionAngle.xy;
    float unit=max(.00001,camera.wind.w);
    vec2 delta=(camera.eye.xy-root)/unit;
    float distance2=dot(delta,delta);
    if(distance2>1200.*1200.) return vec2(0);
    vec2 lean=vec2(0);
    for(int i=0;i<4;i++) {
        vec4 impulse=lighting.impacts[i];
        if(all(equal(impulse.xy,root))) {
            float t=lighting.impactAge[i];
            lean+=impulse.zw*(.19*exp(-1.75*t)*sin(t*12.));
        }
    }
    float speed2=dot(camera.wind.xy,camera.wind.xy);
    if(speed2<.0001) return lean;
    float weight=1.-smoothstep(450.*450.,1200.*1200.,distance2);
    vec2 wind=camera.wind.xy*inversesqrt(speed2);
    float phase=.25*camera.wind.z;
    float wave=dot(root/unit,vec2(.082,.045))-phase;
    float seed=yaw+dot(root/unit,vec2(.128,.07));
    float gust=.62+.28*sin(wave)+.14*sin(2.*phase+seed);
    float crossWind=.18*cos(phase+seed);
    float branch=sin(5.*phase+seed+dot(local,vec3(13.,9.,7.)));
    gust+=.22*branch*min(1.,3.*length(local.xy));
    float flex=species==14 || species==20 ? .4 : species==1 || species==11 || species==17 ? 1.35 : 1.;
    float amplitude=.105*flex*weight*speed2/(speed2+110.);
    return lean+amplitude*(wind*gust+vec2(-wind.y,wind.x)*crossWind);
}

float flutter(float seed) {
    float speed=length(camera.wind.xy);
    return speed/(speed+6.)*(sin(2.*camera.wind.z+seed)+.4*sin(3.75*camera.wind.z+seed*3.));
}

// The canopy pipeline reverses input rates: one immutable instance per
// blade, four indexed tree transforms per crown. No per-tree copy of
// the blade layout. The CPU atlas baker expands these same corners.
void attachedLeaf() {
    int species=int(sizeTint.w)%32;
    float order=(float(gl_InstanceIndex)+.5)*sizeTint.y;
    if(order>vegetation(species,positionAngle.z).w) {
        gl_Position=vec4(0,0,-1,1);
        return;
    }
    int corner=gl_VertexIndex&3;
    float tip=corner>=2 ? 1. : 0.;
    float side=corner==0 || corner==3 ? -1. : 1.;
    float yaw=positionAngle.w;
    mat2 rotation=mat2(cos(yaw),sin(yaw),-sin(yaw),cos(yaw));
    vec3 along=normal,wide=material.xyz;
    worldPosition=positionAngle.xyz+sizeTint.z*vec3(rotation*position.xy,position.z);
    vec2 lean=treeLean(position,yaw,species);
    worldPosition.xy+=sizeTint.z*position.z*position.z*lean;
    float phase=order*245.3+yaw;
    float motion=flutter(phase);
    float len=length(along);
    along.xy=rotation*along.xy;
    wide.xy=rotation*wide.xy;
    along+=.19*len*vec3(camera.wind.xy/(6.+length(camera.wind.xy)),motion);
    worldPosition+=camera.wind.w*(tip*along+side*wide);
    worldNormal=normalize(cross(wide,along));
    buildingID=uint(species);
    surfaceColor=vec4(.5+.5*side,tip,material.w*(.84+.32*fract(sizeTint.w)),-4.25);
    cardGrid.x=float(gl_InstanceIndex%3);
    projectVertex();

    // Match the atlas's sub-texel sample. Filter only when the entire
    // blade is smaller than one pixel, never the light's shadow geometry.
    // Zooming in naturally restores the measured outline.
    if(camera.eye.w>=0. && gl_Position.w>0.) {
        vec3 up=vec3(camera.viewProjection[0].y,camera.viewProjection[1].y,camera.viewProjection[2].y);
        float extent=length(up)*camera.wind.w*max(len,2.*length(wide));
        float pixel=2.*gl_Position.w*lighting.pixelSize.y;
        if(extent<pixel) {
            vec3 delta=camera.wind.w*((.5-tip)*along-side*wide);
            vec4 centre=gl_Position+vec4(1,-1,1,1)*(camera.viewProjection*vec4(delta,0));
            centre.xy+=centre.w*lighting.pixelSize*vec2(side,1.-2.*tip)*.72;
            gl_Position=mix(centre,gl_Position,smoothstep(.35*pixel,pixel,extent));
        }
    }
}

void fallingLeaf() {
    float seed=fract(sizeTint.w),t=positionAngle.w;
    float phase=seed*6.2831853;
    float rocking=sin(t*(3.3+seed*2.7)+phase);
    float angle=phase+t*(1.3+seed)+.35*flutter(phase);
    float pitch=.65*rocking;
    vec2 axis=vec2(cos(angle),sin(angle));
    vec3 wide=vec3(-axis.y,axis.x,0);
    vec3 along=vec3(axis*cos(pitch),sin(pitch));
    vec3 root=positionAngle.xyz;
    root.xy+=camera.wind.w*.29*vec2(cos(phase),sin(phase))*(rocking-sin(phase));
    root.z+=camera.wind.w*.054*sin(t*8.+phase);
    wide=wide*cos(rocking)+cross(along,wide)*sin(rocking);
    int species=int(sizeTint.w);
    float scale=camera.wind.w*(1.-smoothstep(13.,14.,t));
    worldPosition=root+scale*(along*position.z*sizeTint.x+wide*position.x*sizeTint.y);
    worldNormal=normalize(cross(wide,along));
    buildingID=uint(species);
    surfaceColor=vec4(.5+.5*position.x,position.z,.88+.32*seed,-4.25);
    cardGrid.x=floor(3.*seed);
    projectVertex();
}
void plantShadow(vec3 center,vec2 corner,vec2 extent,float yaw,float asset) {
    // The light push replaces the vehicle fields only in the shadow pass.
    vec3 light=camera.vehicle.xyz;
    vec3 right=length(light.xy)>.0001 ? normalize(vec3(-light.y,light.x,0)) : vec3(1,0,0);
    vec3 up=cross(light,right);
    float height=dot(extent,camera.axles.xy);
    float depth=dot(extent,camera.axles.yx);
    worldPosition=center+corner.x*extent.x*right+corner.y*height*up;
    worldPosition.xy+=treeLean(vec3(0),yaw,int(asset)%32)*(1.3*position.z-.25)*sizeTint.z;
    cardGrid.y=vegetation(int(asset)%32,positionAngle.z).w;
    float layer=asset*8.+mod(floor(bearing(light.xy,yaw)+.5),8.);
    surfaceColor=vec4(.5+.5*corner.x,.5-.5*corner.y,layer,depth*camera.vehicle.w);
    projectVertex();
}

// Each 24-bit word contains two rows of four 3-bit samples. Adjacent
// patches share the outer samples, so cover is continuous at the edges.
vec2 grassSample(uvec2 rows,uvec2 p) {
    uint v=(rows[p.y>>1u]>>(3u*(p.x+4u*(p.y&1u))))&7u;
    float density=float(v&3u)/3.;
    return vec2(density,v>=4u ? density : 0.);
}
vec2 grassCover(vec2 uv) {
    uvec2 rows=uvec2(positionAngle.zw);
    if(all(equal(rows,uvec2(0x6db6dbu)))) return vec2(1,0);
    if(all(equal(rows,uvec2(0xffffffu)))) return vec2(1,1);
    vec2 p=uv*3.;
    uvec2 cell=min(uvec2(p),uvec2(2u));
    vec2 f=p-vec2(cell);
    return mix(mix(grassSample(rows,cell),grassSample(rows,cell+uvec2(1,0)),f.x),
               mix(grassSample(rows,cell+uvec2(0,1)),grassSample(rows,cell+1u),f.x),f.y);
}

// Keep the full set of ribbons up close; then switch to groups of the
// same roots rather than progressively deleting blades.
void grass(bool card) {
    float unit=camera.wind.w;
    float span=card ? material.y : 5.;
    vec2 patchM=positionAngle.xy/unit;
    // Hash individual roots, not just patches. All four corners use the
    // same seed, independent of the viewing direction.
    vec3 hash=fract(patchM.xyx*vec3(.1031,.1030,.0973)+normal.z*vec3(3.71,7.53,11.31));
    hash+=dot(hash,hash.yzx+33.33);
    hash=fract((hash.xxy+hash.yzz)*hash.zyx);
    vec2 uv=card ? position.xy+(hash.xy-.5)*(.94*normal.y/span)
                 : .25*(floor(position.xy*4.)+fract(position.xy*4.+hash.xy));
    vec2 cover=grassCover(uv);
    // Thin the roots on exposed rock without changing the map coverage
    // cache. Use the same triangle and slope band for blades and cards.
    vec2 elevationDelta=uv.x>uv.y ? sizeTint.yz-sizeTint.xy : sizeTint.zw-sizeTint.wx;
    float spanSquared=span*unit*span*unit;
    cover*=1.-smoothstep(.73*spanSquared,3.*spanSquared,dot(elevationDelta,elevationDelta));
    float z=sizeTint.x*(1.-max(uv.x,uv.y))+sizeTint.z*min(uv.x,uv.y)
           +abs(uv.x-uv.y)*(uv.x>uv.y ? sizeTint.y : sizeTint.w);
    vec3 patchEye=vec3(positionAngle.xy,z)-camera.eye.xyz;
    vec3 offset=vec3(span*unit*uv,0.);
    vec3 eye=-(patchEye+offset)/unit;
    vec3 root=(camera.eye.w==0. ? patchEye : vec3(positionAngle.xy,z))+offset;
    float d=length(eye);
    float seed=fract(normal.z+hash.z);
    float reach=length(camera.vehicle.zw);
    if(cover.x<.08 || (!card && hash.z>=cover.x) || d>=reach) {
        gl_Position=vec4(0,0,-1,1);
        return;
    }

    float t=position.z;
    vec2 p=patchM+span*uv;
    float h=(card ? .50 : .19+.26*seed)*(.85+.35*hash.x);
    float width=card ? 2.*(.74*normal.y+.12)*(.86+.28*hash.y) : normal.y*(.72+.56*fract(17.*seed));
    vec2 right=length(eye.xy)>.001 ? normalize(vec2(-eye.y,eye.x)) : vec2(1,0);
    float angle=6.2831853*fract(13.71*seed);
    vec2 lean=vec2(cos(angle),sin(angle));
    vec3 up=vec3(0,0,1);
    float fade=1.-smoothstep(.87*reach,reach,d);
    if(card) {
        h*=fade*sqrt(cover.x);
        width*=sqrt(cover.x);
    } else {
        vec2 axis=vec2(-lean.y,lean.x);
        if(dot(axis,right)<0.) right=-right;
        right=normalize(mix(axis,right,.45*smoothstep(8.,20.,d)));
    }
    float speed=length(camera.wind.xy);
    vec2 wind=camera.wind.xy/max(.01,speed);
    // Two spatial scales with fixed axes so changes in wind heading don't
    // rotate the gust pattern around the distant world origin.
    float gust=.73+.18*sin(dot(p,vec2(.73,.48))-camera.wind.z)
                   +.09*sin(dot(p,vec2(-1.3,1.76))+seed*3.-2.*camera.wind.z);
    vec2 bend=wind*(speed/(speed+4.))*gust+lean*(card?.05:.28);
    // Let the front bumper part the sward and each tire press it down
    // and outwards. A speed-dependent wake springs back behind the axle.
    vec2 rel=p-camera.vehicle.xy;
    if(camera.axles.x>0. && dot(rel,rel)<400. && abs(z/unit-camera.axles.w)<1.1) {
        vec2 f=camera.vehicle.zw/reach, side=vec2(-f.y,f.x);
        float s=dot(rel,f),r=dot(rel,side);
        float run=s*(camera.axles.z<0.?-1.:1.);
        float trail=min(15.,abs(camera.axles.z)*.85);
        float pressure=(1.-smoothstep(camera.axles.x,camera.axles.x+.55,run))*
                       (1.-smoothstep(camera.axles.x,camera.axles.x+.55+trail,-run));
        float wheel=1.-smoothstep(.10,.34,abs(abs(r)-camera.axles.y));
        float body=1.-smoothstep(.91,1.35,abs(r));
        vec2 push=normalize(side*(r<0.?-1.:1.)+.38*f*sign(camera.axles.z));
        bend=mix(bend,push,pressure*max(wheel,.72*body));
    }
    float arc=min(.98,length(bend));
    float rise=t*(1.-t*(1.-sqrt(1.-arc*arc)));
    vec2 x=right*(.5*width*normal.x)+bend*(h*t*t);
    float tint=1.-.30*cover.y/cover.x;
    if(card) {
        float yaw=floor(seed*4.)*1.570796327;
        // Span the ground footprint from front roots to rear tips. This
        // stays visible from overhead without sinking half the card below
        // ground. Follow the two terrain triangles on sloping patches.
        float pitch=clamp(eye.z/max(.001,d),0.,1.);
        vec2 shift=(.5-t)*width*vec2(right.y,-right.x)*fade;
        // Continue the local slope out to both ends of a wide card. A
        // horizontal base would float or cut into the hillside.
        vec2 q=uv+(right*(.5*width*normal.x)+shift)/span;
        float ground=sizeTint.x*(1.-max(q.x,q.y))+sizeTint.z*min(q.x,q.y)
                    +abs(q.x-q.y)*(q.x>q.y ? sizeTint.y : sizeTint.w);
        worldPosition=root+vec3(unit*(x+shift),(ground-z)+unit*(h*rise-.006));
        worldNormal=vec3(bearing(eye.xy,yaw),.5*width*unit,.5*h*unit);
        buildingID=floatBitsToUint(yaw);
        surfaceColor=vec4(.5+.5*normal.x,1.-t,material.x+.5*tint,pitch);
    } else {
        worldPosition=root+unit*(vec3(x,-.018)+up*h*rise);
        worldNormal=normalize(vec3(-bend*.65+lean*.27,1.));
        // Keep the material tag and the low-pass meadow sample flat. A
        // subpixel triangle must never interpolate into the atlas path.
        buildingSlot=-12;
        cardGrid=vec3(.96*tint,-elevationDelta/(span*unit));
        tint*=.77+.38*fract(seed*7.);
        surfaceColor=vec4(t,seed,tint,.5*normal.x);
    }
    projectVertex();
}

// Gate: span, warning flag (1 or 2), height, boom angle. All components
// share the hinge and local axes used by the road collision solver.
void levelCrossing() {
    float unit=camera.wind.w;
    float yaw=positionAngle.w,c=cos(yaw),s=sin(yaw);
    vec3 X=vec3(c,s,0),Y=vec3(-s,c,0),Z=vec3(0,0,1);
    vec3 foot=positionAngle.xyz;
    bool warning=sizeTint.y>1.5*unit;
    if(material.a==-19.) {
        vec3 center=foot+Z*(1.92*unit);
        vec3 face=normalize(camera.eye.xyz-center);
        vec3 right=length(face.xy)>.0001 ? normalize(vec3(-face.y,face.x,0)) : X;
        vec3 up=cross(face,right);
        float pitch=max(0.,face.z);
        vec3 delta=position.x*right+position.z*up*(2.1*length(face.xy)+pitch);
        worldPosition=center+unit*delta;
        worldNormal=vec3(dot(delta,X),dot(delta,Y),0.);
        surfaceColor=vec4(.5+.5*position.x,.5-.5*position.z,bearing(face.xy,yaw),pitch);
        cardGrid=vec3(c,s,float(warning));
        buildingSlot=-2;
    } else if(material.a==-17. || material.a==-20.) {
        float angle=sizeTint.w;
        vec3 along=cos(angle)*X+sin(angle)*Z;
        vec3 top=cross(along,Y);
        vec3 pivot=foot+unit*(1.1*Z-.32*Y);
        worldPosition=pivot+sizeTint.x*position.x*along;
        if(material.a==-20.) {
            vec3 across=cross(camera.eye.xyz-pivot,along);
            worldPosition+=unit*.12*position.z*(length(across)>.0001 ? normalize(across) : top);
            worldNormal=Z;
            surfaceColor=vec4(position.x,0,0,0);
            buildingSlot=-3;
        } else {
            worldPosition+=unit*(position.y*Y+position.z*top);
            worldNormal=mat3(along,Y,top)*normal;
            surfaceColor=vec4(material.rgb,0.);
        }
    } else {
        worldPosition=foot+unit*(mat3(X,Y,Z)*position);
        worldNormal=mat3(X,Y,Z)*normal;
        surfaceColor=vec4(material.rgb,0.);
        if(warning && material.a==-18.) {
            buildingSlot=-4;
            cardGrid.x=step(0.,position.x);
        }
    }
    projectVertex();
}

// Local +X is the driver's right and -Y is the face of the plate.
// In the distance the same payload drives a single cylindrical card.
void roadSign() {
    float c=cos(positionAngle.w),s=sin(positionAngle.w);
    vec3 X=vec3(c,s,0),Y=vec3(-s,c,0),Z=vec3(0,0,1);
    float unit=camera.wind.w;
    if(material.a==-23.) {
        worldPosition=positionAngle.xyz+unit*(mat3(X,Y,Z)*position);
        worldNormal=mat3(X,Y,Z)*normal;
        surfaceColor=vec4(material.rgb,0);
    } else {
        uvec4 data=floatBitsToUint(sizeTint);
        int kind=int(data.x>>24)-1,count=int(data.y>>24)-1;
        float width=kind==3 || kind==4 ? .17+.12*float(max(count,4)) : .54;
        vec3 delta=camera.eye.xyz-positionAngle.xyz;
        float front=dot(-Y,delta);
        vec2 uv=position.xz;
        bool card=material.a==-25.;
        if(card) {
            vec3 right=length(delta.xy)>.001 ? normalize(vec3(-delta.y,delta.x,0)) : X;
            float radius=max(.085,width*abs(dot(right,X)));
            float z=1.30+position.z*1.36;
            worldPosition=positionAngle.xyz+unit*(right*radius*position.x+Z*z);
            uv=vec2(position.x,(z-2.)/.54);
            front=dot(right,X);
        } else {
            worldPosition=positionAngle.xyz+unit*(X*position.x*width+Y*position.y+Z*(2.+.54*position.z));
            front=material.x;
        }
        worldNormal=front<0. ? Y : -Y;
        surfaceColor=vec4(uv,float(kind),float(count));
        cardGrid=vec3(data.xyz&0xffffffu);
        buildingID=data.w&0xffffffu;
        buildingSlot=(card ? -9 : -7)-(front<0. ? 1 : 0);
    }
    projectVertex();
}

// A pair of shared track sections, each with a packed 16-bit bearing
// and 8-bit crossfall. Extrude along their chord; never stretch across
// the track. Both the depth passes and the colour pass use this sweep.
vec3 railSide(float frame) {
    float yaw=mod(frame,65536.)*(6.28318530718/65536.);
    float bank=(floor(frame/65536.)-128.)*.001;
    return normalize(vec3(-sin(yaw),cos(yaw),bank));
}
void railway() {
    vec3 a=railSide(positionAngle.w),b=railSide(sizeTint.w);
    vec3 lateral=mix(a,b,position.x);
    vec3 tangent=sizeTint.xyz-positionAngle.xyz+(b-a)*position.y*camera.wind.w;
    tangent*=inversesqrt(max(dot(tangent,tangent),.000001));
    worldPosition=mix(positionAngle.xyz,sizeTint.xyz,position.x)
                  +camera.wind.w*(position.y*lateral+vec3(0,0,position.z));
    worldNormal=normal.x*vec3(lateral.y,-lateral.x,0)
               +normal.y*vec3(-tangent.y,tangent.x,0)+normal.z*cross(tangent,lateral);
    surfaceColor=vec4(material.rgb,-3.5);
    projectVertex();
}

// Shared ring at either end of the sweep (bridge_surface.hpp). Decode
// the half-turn separately so a reversed approach has identical corners.
void bridgeRing(vec4 ring,out vec3 p,out vec3 n) {
    uint bits=floatBitsToUint(ring.w);
    float angle=float(bits&1023u)*(3.14159265359/1024.);
    vec2 d=vec2(cos(angle),sin(angle))*((bits&1024u)==0u ? 1. : -1.);
    vec2 side=vec2(-d.y,d.x);
    float y=position.y*float((bits>>11u)&1023u)*.01;
    vec2 slope=(vec2((bits>>21u)&31u,bits>>26u)-16.)*.008;
    p=ring.xyz+camera.wind.w*vec3(side*y,position.z+y*slope.y);
    n=vec3(d*(normal.x-normal.z*slope.x)+side*(normal.y-normal.z*slope.y),normal.z);
}
// Match Masonry::edge. Interpolate the arch coordinates, not the
// polar angle: radial joints then converge on the true spring centre.
void masonryEdge(vec4 edge) {
    uint bits=floatBitsToUint(edge.w);
    float drop=.004*float(bits&4095u);
    float s=float((bits>>12u)&1023u)-500.;
    float radius=.01*(float(bits>>22u)-4.);
    vec2 arc=vec2(0.);
    if(radius>0.) {
        float angle=clamp(s,-400.,400.)*(3.14159265359/800.);
        arc=radius*vec2(sin(angle),cos(angle));
        arc.x+=.01*(s-clamp(s,-400.,400.));
    }
    worldPosition=edge.xyz+vec3(0.,0.,position.z*drop*camera.wind.w);
    vec2 d=sizeTint.xy-positionAngle.xy;
    worldNormal=vec3(vec2(d.y,-d.x)/max(.000001,length(d)),0.);
    // The radius is constant over the entire face. Keep the third
    // interpolant for the course height relative to the road edge.
    cardGrid.x=radius;
    float offset=radius==0. ? .01*(s+500.) : 0.;
    surfaceColor=vec4(arc+vec2(0.,(1.+position.z)*drop),position.z*drop-offset,-7.);
    projectVertex();
}
void bridgeSweep() {
    vec3 a,b,na,nb;
    bridgeRing(positionAngle,a,na);
    bridgeRing(sizeTint,b,nb);
    worldPosition=mix(a,b,position.x);
    worldNormal=normalize(mix(na,nb,position.x));
    surfaceColor=vec4(material.rgb,material.a==-27. ? -3.375 : 0.);
    if(material.a==-30.) {
        // The underside follows the circular opening, not the road grade.
        vec3 span=sizeTint.xyz-positionAngle.xyz;
        float run=max(.000001,length(span.xy));
        worldNormal=normalize(vec3(span.xy*(span.z/run),-run));
    }
    if(material.a==-31.) {
        // Coping and parapet use the same stone finish as the spandrel.
        vec2 axis=abs(sizeTint.xy-positionAngle.xy);
        float along=axis.x>axis.y ? worldPosition.x : worldPosition.y;
        surfaceColor=vec4(along/camera.wind.w,position.z,position.y*.22,-7.25);
    }
    projectVertex();
}

vec3 rigidRotate(vec3 v) {
    vec3 t=2.*cross(sizeTint.xyz,v);
    return v+sizeTint.w*t+cross(sizeTint.xyz,t);
}

void main() {
    shoreDetail=0.;
    buildingID=0u;
    buildingSlot=-1;
    cardGrid=vec3(0.);
    if(scenePass==6u) {
        worldPosition=positionAngle.xyz+rigidRotate(position);
        worldNormal=rigidRotate(normal);
        surfaceColor=material;
        if(material.w<=-30.) {
            int flags=int(positionAngle.w);
            bool on=material.w==-32. ? (flags&2)!=0 : material.w!=-33. && (flags&1)!=0;
            float glow=on ? (material.w==-31. ? .24 : .82) : 0.;
            float base=material.w==-30. || material.w==-33. ? .52 : .33;
            surfaceColor=vec4(material.rgb*(base+.67*glow),glow);
        }
        projectVertex();
        return;
    }
    if(scenePass==5u) { attachedLeaf(); return; }
    if(material.a==-4.375) { fallingLeaf(); return; }
    if(material.a==-29.) { masonryEdge(position.x==0. ? positionAngle : sizeTint); return; }
    if(material.a<=-27.) { bridgeSweep(); return; }
    if(material.a==-26.) { railway(); return; }
    if(material.a<=-23.) { roadSign(); return; }
    if(material.a==-22.) {
        vec3 face=normalize(camera.eye.xyz-positionAngle.xyz);
        vec3 right=length(face.xy)>.0001 ? normalize(vec3(-face.y,face.x,0)) : vec3(1,0,0);
        float pitch=max(0.,face.z),yaw=positionAngle.w;
        bool traffic=material.r>=3.;
        float height=traffic ? sizeTint.y : sizeTint.y*length(face.xy)+sizeTint.x*abs(face.z);
        vec3 delta=right*position.x*sizeTint.x+cross(face,right)*position.z*height;
        worldPosition=positionAngle.xyz+delta;
        mat2 local=mat2(cos(yaw),sin(yaw),-sin(yaw),cos(yaw));
        worldNormal=vec3(delta.xy*local/sizeTint.x,0);
        surfaceColor=vec4(.5+.5*position.x,.5-.5*position.z,bearing(face.xy,yaw),pitch);
        cardGrid=vec3(local[0],material.r);
        if(traffic) {
            // Flat, exact atlas address for both colour and normal/mask.
            cardGrid.z=abs(sizeTint.w);
            if(sizeTint.w<0.) {
                vec2 top=(right.xy*position.x+vec2(-right.y,right.x)*position.z)*local;
                surfaceColor.xy=.5+.5*vec2(top.x,-top.y);
            }
        }
        buildingID=floatBitsToUint(sizeTint.z); // per-vehicle lamp power
        buildingSlot=-6;
        projectVertex();
        return;
    }
    if(material.a==-21.) {
        // Bound the projected sloping beam by a single camera-facing quad.
        // Pass relative coordinates to avoid subtracting two far positions.
        vec3 view=normalize(camera.eye.xyz-positionAngle.xyz);
        vec3 r=length(view.xy)>.001 ? normalize(vec3(-view.y,view.x,0)) : vec3(1,0,0);
        vec3 u=cross(view,r);
        vec2 axis=vec2(cos(positionAngle.w),sin(positionAngle.w));
        mat3 basis=mat3(vec3(axis,sizeTint.w),vec3(-axis.y,axis.x,0),vec3(0,0,1));
        vec3 delta=r*position.x*dot(abs(r*basis),sizeTint.xyz)
                  +u*position.z*dot(abs(u*basis),sizeTint.xyz);
        worldPosition=positionAngle.xyz+delta;
        worldNormal=delta;
        surfaceColor=vec4(sizeTint.xyz,positionAngle.w);
        cardGrid=material.rgb;
        buildingID=floatBitsToUint(sizeTint.w);
        buildingSlot=-5;
        projectVertex();
        return;
    }
    if(material.a<=-16.) {
        levelCrossing();
        return;
    }
    if(scenePass==3u) {
        grass(material.a==-13.);
        return;
    }
    // Raised building parts have no ground-floor entrance or depth relief.
    bool bridge=material.a==-9. || material.a==-9.25;
    bool elevated=sizeTint.w<0. && !bridge;
    float tint=.84+.32*sizeTint.w;
    if ((scenePass==2u || scenePass==4u) && material.a==-7.) {
        // Include the flared foot and downhill roots in the capture.
        vec3 center=positionAngle.xyz+vec3(0,0,.40*sizeTint.z);
        vec2 extent=vec2(1.1*sizeTint.x,.65*sizeTint.z);
        cardGrid.y=vegetation(int(sizeTint.w)%32,positionAngle.z).w;
        if(scenePass==4u) {
            plantShadow(center,vec2(position.x,2.*position.z-1.),extent,positionAngle.w,floor(sizeTint.w));
            return;
        }
        vec3 facing=normalize(camera.eye.xyz-center);
        vec3 right=length(facing.xy)>.001 ? normalize(vec3(-facing.y,facing.x,0)) : vec3(1,0,0);
        vec3 up=cross(facing,right);
        float pitch=max(0.,facing.z);
        float projectedHeight=extent.y*length(facing.xy)+extent.x*pitch;
        worldPosition=center+right*position.x*extent.x+up*(2.*position.z-1.)*projectedHeight;
        // The card extends below the ground. Pivot at the actual foot,
        // not at the buried tip, so wind cannot slide the trunk sideways.
        worldPosition.xy+=treeLean(vec3(0),positionAngle.w,int(sizeTint.w)%32)*(1.3*position.z-.25)*sizeTint.z;
        worldNormal=vec3(bearing(facing.xy,positionAngle.w),extent);
        buildingID=floatBitsToUint(positionAngle.w);
        surfaceColor=vec4(.5+.5*position.x,1.-position.z,sizeTint.w,pitch);
    } else {
        bool house=material.a==-6. || material.a==-5. || material.a==-14.;
        bool tower=material.a==-10. || material.a==-11. || material.a==-15.;
        bool foundation=material.a==-6.5;
        float yaw=positionAngle.w;
        if(house || tower || foundation) {
            buildingSlot=int(round(yaw/16.));
            yaw-=16.*float(buildingSlot);
        }
        float c=cos(yaw),s=sin(yaw);
        mat2 rotation=mat2(c,s,-s,c);
        vec3 p=position*sizeTint.xyz;
        // Bridge beams use the fourth component for longitudinal grade.
        if(bridge) {
            p.z+=p.x*sizeTint.w;
            tint=1.;
        }
        if(house || tower || foundation) {
            buildingID=uint(elevated ? -1.-sizeTint.w : sizeTint.w) | (elevated ? 1u<<22 : 0u);
            tint=.88+.24*float(buildingID&1023u)/1023.;
            // Recess adjacent mapped parts by a stable few centimetres.
            // Hash the footprint, not Z: the foundation is a different
            // height but must meet the wall exactly, including in shadows.
            uint hash=buildingID*2654435761u ^ floatBitsToUint(sizeTint.x)*19349663u
                                            ^ floatBitsToUint(sizeTint.y)*73856093u;
            float inset=(.008+.032*float(hash>>16u)/65535.)*camera.wind.w;
            p.xy*=1.-min(vec2(.02),inset/max(sizeTint.xy,vec2(.0001)));
        }
        float variation=float(buildingID&1023u)/1023.;
        uint region=(buildingID>>10)&15u,kind=(buildingID>>14)&7u;
        float bayWidth=tower ? 2.45 : kind==3u ? 2.25 : kind==4u ? 4.8 :
                       kind==2u ? 2.9 : 2.8+variation;
        float storey=tower ? 3.55 : kind==4u ? 5.2 : kind==3u ? 3.6 : 3.1;
        float wallHeight=sizeTint.z,verticalScale=sizeTint.z;
        if(house) {
            uint form=(buildingID>>19)&7u;
            bool mountain=(buildingID&(1u<<17))!=0u;
            float pitch=mountain || region==1u ? .92 : region==2u || region==7u ? .40 : .64;
            if(kind==4u) pitch=.18;
            float rise=form==2u ? min(.12*sizeTint.z,.7*camera.wind.w)
                                : min(.33*sizeTint.z,pitch*(.85+.30*variation)*sizeTint.y);
            wallHeight-=rise;
            p.z=min(position.z,1.)*wallHeight+max(0.,position.z-1.)*rise;
            verticalScale=material.a==-5. ? rise : wallHeight;
        }
        if(house || tower) {
            // Decide entrance eligibility once from the actual ground
            // storey, never from a billboard's approximate roof pitch.
            cardGrid=max(vec3(1.),round(vec3(2.*sizeTint.xy,wallHeight)/
                         (camera.wind.w*vec3(bayWidth,bayWidth,storey))));
            if(2.*sizeTint.x<1.45*camera.wind.w*cardGrid.x || wallHeight<2.15*camera.wind.w*cardGrid.z)
                buildingID|=1u<<22; // no entrance, as for raised parts
        }
        if(material.a==-14. || material.a==-15.) {
            // Project the footprint, including its depth when viewed from
            // above, onto one eye-facing quad. The fragment pass cuts out
            // the silhouette and shades its roof and visible walls.
            vec3 halfSize=vec3(sizeTint.xy,.5*sizeTint.z);
            vec3 center=positionAngle.xyz+vec3(0,0,halfSize.z);
            vec3 toEye=camera.eye.xyz-center;
            float range=max(length(toEye),.0001);
            vec3 facing=toEye/range;
            vec3 right=length(facing.xy)>.0001 ? normalize(vec3(-facing.y,facing.x,0)) : vec3(1,0,0);
            vec3 up=cross(facing,right);
            vec3 localRight=vec3(right.xy*rotation,0);
            vec3 localFacing=vec3(facing.xy*rotation,facing.z);
            float w=dot(abs(localRight),halfSize);
            float h=dot(abs(vec3(up.xy*rotation,up.z)),halfSize);
            vec3 delta=right*(position.x*w)+up*(position.z*h);
            // A corner on the near side subtends more pixels than the
            // orthographic bounds. Project its worst-case magnification
            // back onto the centre plane; skylineCard trims the excess.
            float front=dot(abs(localFacing),halfSize);
            if(camera.eye.w>=0.) delta*=range/max(range-front,.25*range);
            worldPosition=center+delta;
            worldNormal=halfSize;
            surfaceColor=vec4(delta.xy*rotation,delta.z,yaw);
            // Low eleven bits carry zero or a one-based 32x32 tile index.
            buildingSlot|=tower ? 4096 : 2048;
            projectVertex();
            if(camera.eye.w<0.) return;
            // Depth-test a supporting plane of the actual box. When its
            // long axis dominates the view, tilt along that wall so the
            // far end doesn't come forward through intervening terrain.
            float x=localRight.x;
            // The nearer corner can advance by at most twice the short
            // axis projection times the tilt. Keep it inside the bounding
            // sphere's near plane, even when looking nearly end-on.
            float shortWidth=abs(localRight.y)*halfSize.y;
            float limit=clamp((length(halfSize)-front)/max(2.*shortWidth,.00001),0.,1.);
            float tilt=clamp(-localFacing.x*x/max(x*x,.000001),-limit,limit)
                      *smoothstep(.5,.8,abs(x)*halfSize.x/max(w,.00001));
            vec3 plane=localFacing+tilt*localRight;
            float base=min(.25*min(w,h),2.*camera.wind.w);
            float relief=elevated ? 0. : min(6.*camera.wind.w,max(.05*halfSize.x,base));
            float support=dot(abs(plane),halfSize)+relief;
            // Ray/plane intersection in reciprocal depth. Both reversed-Z
            // frusta use clip.z = A*clip.w + B. The correction is affine
            // on the quad, preserving interpolation and early depth tests.
            float B=camera.eye.w==0. ? camera.viewProjection[3].z :
                    (camera.viewProjection*vec4(camera.eye.xyz,1.)).z;
            gl_Position.z+=B*(support-dot(plane,surfaceColor.xyz))/max(range-support,.25*range);
            return;
        }
        float floors=cardGrid.z;
        float row=position.z*floors;
        if(tower) {
            // Vary setbacks, moving both edges of each terrace with their
            // matching storeys. The base still occupies the mapped footprint.
            float radius=max(abs(position.x),abs(position.y));
            float setback=mix(.25,1.15,variation);
            p.xy*=(1.-(1.-radius)*setback)/radius;
            // Both the glazing and the terrace share the exact same floor
            // line. Keep the top of the mechanical crown at mapped height.
            row=round(row);
            p.z=row*sizeTint.z/floors;
        }
        worldPosition=positionAngle.xyz+vec3(rotation*p.xy,p.z);
        vec3 n=normal/vec3(sizeTint.xy,verticalScale);
        if(bridge) n.x-=n.z*sizeTint.w;
        worldNormal=normalize(vec3(rotation*n.xy,n.z));
        if(material.a==-4.125) {
            // Quadratic bending fixes the roots and the base tangent.
            // Apply the inverse transpose of the bend to the shading normal.
            float t=max(0.,position.z);
            int species=int(sizeTint.w)%32;
            vec2 lean=treeLean(p/sizeTint.z,yaw,species);
            worldPosition.xy+=sizeTint.z*t*t*lean;
            worldNormal.z-=2.*t*dot(lean,worldNormal.xy);
            worldNormal=normalize(worldNormal);
        }
        vec3 color=material.a==-11. ? vec3(.29,.36,.42) : material.rgb;
        surfaceColor=vec4(color*tint,material.a==-9.25 ? -3.375 : 0.);
        if(material.a==-5.) surfaceColor=vec4(p.xy/material.r,material.g,-5.25);
        if(material.a==-4.125) {
            // The UV chart is in the rest pose so it bends with the limb.
            surfaceColor=material;
            buildingID=uint(sizeTint.w)%32u;
            cardGrid.x=.84+.32*fract(sizeTint.w);
        }
        if(material.a==-6. || material.a==-10.) {
            bool endWall=abs(normal.x)>.5;
            float radius=tower ? material.g : 1.;
            // Count bays on the mapped footprint, as on the distant card;
            // a centimetre of anti-overlap inset must not remove a column.
            float halfWidth=endWall ? sizeTint.y : sizeTint.x;
            float bays=endWall ? cardGrid.y : cardGrid.x;
            if(tower && radius<1.) {
                halfWidth*=1.-(1.-radius)*mix(.25,1.15,variation);
                bays=max(1.,round(2.*halfWidth/(material.r*bayWidth)));
            }
            float column=.5+.5*(endWall ? position.y : position.x)/radius;
            // Integer local face IDs don't change with perspective, mesh
            // LOD or the orientation of a building in world coordinates.
            uint face=endWall ? (normal.x>0. ? 0u : 1u) : (normal.y>0. ? 2u : 3u);
            buildingID|=face<<23;
            cardGrid=vec3(bays,2.*halfWidth/(material.r*bays),wallHeight/(material.r*floors));
            surfaceColor=vec4(column*bays,row,0.,tower ? -6.25 : -6.);
        }
    }
    projectVertex();
}
