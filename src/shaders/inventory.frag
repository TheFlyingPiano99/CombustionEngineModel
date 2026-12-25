#version 450
layout(location = 0) in vec3 toLamp;
layout(location = 1) flat in vec4 material;
layout(location = 2) in vec2 dial;
layout(location = 3) flat in vec2 shadowOffset;
layout(location = 0) out vec4 result;
layout(set = 0, binding = 0) uniform sampler2D chartPrint;

// Small, flat-colour woodcut on the folded cover. UVs follow the paper,
// including the ink grain, rather than swimming in screen space.
vec3 cover(vec2 p) {
    float x=p.x, y=p.y;
    vec3 cream=vec3(1,.84,.55), dark=vec3(.025,.105,.10);
    vec3 c=mix(vec3(.20,.51,.51),cream,smoothstep(.04,.55,y));
    if(length((p-vec2(.65,.27))*vec2(.53,1))<.108) c=vec3(.94,.28,.09);
    float ridge=.30+.37*abs(x-.39)+.018*sin(19*x)+.009*sin(35*x);
    if(y>ridge) c=y<.384+.019*sin(x*26) ? cream : vec3(.24,.36,.38);
    if(y>.52+.072*sin(5*x)-.011*sin(41*x)) c=vec3(.064,.229,.215);
    if(y>.64+.05*sin(7*x)) {
        c=vec3(.28,.39,.18);
        float river=.48+.16*sin(26*y);
        if(abs(x-river)<.026+.33*(y-.64)) c=vec3(.47,.78,.76);
    }
    for(int i=0;i<4;i++) {
        float k=float(i);
        vec2 q=p-vec2(i<2 ? .11+.135*k : .79+.135*(k-2),.52+.08*sin(k*4));
        if(q.y>0 && q.y<.34 && abs(q.x)<.31*q.y+.041*fract(q.y*13)) c=dark;
    }
    if(y>.835+.038*cos(x*6.28)) c=dark;
    vec2 rosette=(p-vec2(.5,.91))*vec2(.53,1);
    if(min(abs(rosette.x),abs(rosette.y))*3+max(abs(rosette.x),abs(rosette.y))<.055)
        c=cream;
    return c;
}

vec3 stationery(vec2 uv,vec3 normal,vec3 light) {
    bool folded=material.a < -1.5;
    vec3 pigment=folded ? cover(uv) : textureLod(chartPrint,uv,0).rgb;
    vec2 inset=min(uv,1-uv)*(folded ? vec2(.53,1) : vec2(1.6,1));
    float edge=min(inset.x,inset.y)/(folded ? .031 : .011);
    vec3 stock=vec3(1,.862,.647);
    if(edge<1) pigment=stock;
    if(abs(edge-.84)<.072 || abs(edge-1.11)<.04) pigment=vec3(.17,.22,.16);
    vec2 fibre=floor(uv*vec2(970,1550));
    float grain=fract(52.982*fract(dot(fibre,vec2(.06711,.00584))));
    float fold=abs(uv.x*6-round(uv.x*6));
    float valley=1-smoothstep(.0,.075,fold);
    float ridge=1-smoothstep(.002,.012,fold);
    pigment=mix(pigment,stock,.052+.16*ridge);
    float diffuse=max(0,dot(normal,light));
    vec3 shade=vec3(.58,.58,.56)+vec3(.49,.43,.365)*diffuse;
    return pigment*shade*(.97+.06*grain)*(1-.14*valley)*(1-.14*exp(-2*edge));
}

// The book uses a two-row atlas: the old spread above the destination.
// The sign of the projected UV Jacobian selects the visible side of
// each triangle, including regions curling back over the turning sheet.
vec3 bookStock(vec2 p,vec3 normal,vec3 light) {
    float diffuse=max(0,dot(normal,light));
    if(material.a == -6) {
        vec3 leather=texture(chartPrint,p).rgb;
        float hide=fract(52.982*fract(dot(floor(p*vec2(290,364)),vec2(.06711,.00584))));
        float bevel=smoothstep(.0,.018,min(min(p.x,1-p.x),min(p.y,1-p.y)));
        float gilt=smoothstep(.08,.38,leather.r);
        float shine=pow(max(0,dot(normal,normalize(light+vec3(0,0,1)))),18);
        return leather*(.54+.62*diffuse)*(.64+.36*bevel)*(.92+.16*hide)
             + vec3(1,.79,.42)*shine*(.011+.38*gilt);
    }
    if(material.a == -4 || material.a == -5) {
        vec2 dx=dFdx(p),dy=dFdy(p);
        bool right=dx.x*dy.y-dx.y*dy.x>0;
        bool verso=right!=(material.a == -4);
        p=vec2(.5+(right ? .5 : -.5)*p.x,.5*(p.y+float(verso)));
    }
    // Keep the atlas seam out of the texture filter at the page edges.
    float row=step(.5,p.y);
    p.y=clamp(p.y,.5*row+.001,.5*row+.499);
    vec3 stock=vec3(.95,.86,.66);
    if(material.a != -7) {
        // Take four subpixel samples on minified text. Bound the footprint
        // at grazing angles so the other side cannot bleed through the fold.
        vec2 dx=clamp(.25*dFdx(p),vec2(-.001),vec2(.001));
        vec2 dy=clamp(.25*dFdy(p),vec2(-.001),vec2(.001));
        stock=.25*(textureLod(chartPrint,p-dx-dy,0).rgb + textureLod(chartPrint,p+dx-dy,0).rgb
                  +textureLod(chartPrint,p-dx+dy,0).rgb + textureLod(chartPrint,p+dx+dy,0).rgb);
    }
    float crease=exp(-abs(p.x-.5)*53);
    return stock*(vec3(.60,.59,.56)+vec3(.48,.47,.45)*diffuse)*(1-.32*crease);
}

void main() {
    // Faceted metal and flat enamel. Derive a two-sided normal so the
    // inside of the lid lights correctly as it turns through vertical.
    vec3 n = normalize(cross(dFdy(toLamp), dFdx(toLamp)));
    if (n.z < 0) n = -n;
    vec3 l = normalize(toLamp);
    if(material.a <= -3) {
        result=vec4(bookStock(dial,n,l),1);
        return;
    }
    if(material.a < 0) {
        result=vec4(stationery(dial,n,l),1);
        return;
    }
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
