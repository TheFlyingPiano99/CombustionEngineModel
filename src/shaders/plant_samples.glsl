// Match EngineScene::PlantAtlas. Each bank holds three data planes.
const int plantAssets=64+4;
const int fullLayers=32;
const int buildingStart=plantAssets*17;
int sideFrame(int asset) { return asset<64 ? fullLayers+asset*8 : (asset-64)*8; }
vec4 plantPlane(int plane,int frame,vec2 uv,float lod) {
    vec2 offset=vec2(0.);
    float scale=1.;
    if(frame>=fullLayers) {
        int sub=frame-fullLayers;
        frame=fullLayers+(sub>>3);
        offset=vec2((sub&1)+6*((sub>>2)&1),(sub>>1)&1);
        scale=.5;
        lod=clamp(lod-1.,0.,6.);
    }
    float border=.5*exp2(ceil(lod))/(128.*scale);
    vec2 p=scale*(offset+clamp(uv,border,1.-border));
    return textureLod(plantAtlas,vec3((float(plane)+p.x)/6.,p.y,float(frame)),lod);
}

// Each stamp has its own shedding key. Lower mips converge to the
// density of the whole shoot instead of blinking out as a group.
vec3 leafPaint(int species,vec2 uv,vec3 info) {
    float lod=clamp(log2(128.*max(length(dFdx(uv)),length(dFdy(uv)))),0.,7.);
    vec4 stamp=plantPlane(3+int(info.x),species,uv,lod);
    vec3 ink=stamp.rgb/max(stamp.a,.001);
    float order=fract(ink.b+info.z);
    float keep=mix(float(info.y>order),info.y,smoothstep(1.,4.,lod));
    if(stamp.a*keep<mix(.39,.14,smoothstep(0.,5.,lod))) discard;
    return ink.r*1.25*(vec3(1.)+vec3(.43,.11,-.27)*(ink.g-.5));
}

float retainedCoverage(float canopy,float bark,float retained,vec2 uv) {
    if(retained<=.001) return bark;
    if(retained>=.999) return canopy;
    float key=fract(dot(floor(uv*64.),vec2(.75487766,.56984029)));
    return mix(bark,canopy,smoothstep(key-.04,key+.04,retained));
}
