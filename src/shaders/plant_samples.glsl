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

// The model is thinned by instance, not by fragment. One stamp is
// exactly one leaf, including on narrow conifers and at coarse mips.
vec3 leafPaint(int species,vec2 uv,vec3 info) {
    // Leaf ink occupies 32x32 in a 128px plane. Stop at its own 1x1
    // mip and inset both edges before filtering, including shadow taps.
    const float side=32.;
    float lod=clamp(log2(side*max(length(dFdx(uv)),length(dFdy(uv)))),0.,5.);
    float border=.5*exp2(ceil(lod))/side;
    vec2 p=clamp(uv,border,1.-border)*(side/128.);
    vec4 stamp=textureLod(plantAtlas,vec3((3.+info.x+p.x)/6.,p.y,float(species)),lod);
    // Blue carries independent bark data, not premultiplied leaf ink.
    vec2 ink=stamp.rg/max(stamp.a,.001);
    if(stamp.a<mix(.46,.29,smoothstep(0.,4.,lod))) discard;
    return ink.r*1.25*(vec3(1.)+vec3(.43,.11,-.27)*(ink.g-.5));
}

float retainedCoverage(float canopy,float bark,float retained,vec2 uv) {
    if(retained<=.001) return bark;
    if(retained>=.999) return canopy;
    float key=fract(dot(floor(uv*64.),vec2(.75487766,.56984029)));
    return mix(bark,canopy,smoothstep(key-.04,key+.04,retained));
}
