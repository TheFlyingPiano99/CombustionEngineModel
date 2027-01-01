#pragma once
#include "world/planet_world.hpp"
#include "common/geometry.hpp"

namespace SimulatorSandbox {

namespace foliage {
// Stable indices for the mesh batches, cutout atlas and shader palettes.
enum Species { oak,birch,maple,spruce,fir,larch,cedar,juniper,cypress,stonePine,olive,
               palm,banana,acacia,baobab,kapok,beech,willow,scotsPine,dawnRedwood,
               coastRedwood,eucalyptus,mangrove,teak,datePalm,alder,
               hazel,hawthorn,heather,maquis,thorn,hibiscus,count };
constexpr int variants=2,assets=variants*count;
static_assert(count==32); // also used by the GLSL atlas addressing
constexpr Species speciesOf(int asset) { return Species(asset%count); }
inline std::string assetName(int asset) {
    constexpr const char* names[]={"oak","birch","maple","spruce","fir","larch","cedar","juniper",
        "cypress","stonePine","olive","palm","banana","acacia","baobab","kapok","beech","willow",
        "scotsPine","dawnRedwood","coastRedwood","eucalyptus","mangrove","teak","datePalm","alder",
        "hazel","hawthorn","heather","maquis","thorn","hibiscus"};
    static_assert(std::size(names)==count);
    return std::string("plants/")+names[speciesOf(asset)]+(asset<count ? "_a" : "_b");
}
constexpr bool shrub(Species s) { return s>=hazel || s==juniper; }
constexpr bool deciduous(Species s) {
    return s==oak || s==maple || s==birch || s==larch || s==beech || s==willow ||
           s==dawnRedwood || s==alder || s==hazel || s==hawthorn;
}
constexpr bool needles(Species s) {
    return s==spruce || s==fir || s==larch || s==cedar || s==juniper || s==cypress ||
           s==stonePine || s==scotsPine || s==dawnRedwood || s==coastRedwood || s==heather;
}
struct Form { float height,width; }; // relative height, crown radius / height
constexpr std::array<Form,count> forms{{
    {1,.34f},{.96f,.23f},{.87f,.39f},{1,.215f},{1,.25f},{.95f,.23f},{.98f,.39f},{.29f,.61f},
    {.98f,.12f},{.88f,.48f},{.52f,.56f},{1,.33f},{.4f,.54f},{.72f,.68f},{.88f,.51f},{1,.43f},
    {1.24f,.36f},{.93f,.52f},{1.37f,.29f},{2.1f,.19f},{3.6f,.145f},{1.65f,.29f},
    {.61f,.59f},{1.35f,.38f},{1.2f,.29f},{1.12f,.29f},
    {.27f,.58f},{.24f,.68f},{.085f,.91f},{.165f,.72f},{.18f,.76f},{.16f,.61f}
}};
// Visible length and full width of one blade / needle / leaflet in mm.
// See docs/vegetation.md for representative taxa and botanical sources.
struct LeafRange {
    float minLength,maxLength,minWidth,maxWidth;
    Vector2 metres(float size,float shape) const {
        return {.001f*std::lerp(minLength,maxLength,size),
                .001f*std::lerp(minWidth,maxWidth,.76f*size+.24f*shape)};
    }
};
constexpr std::array<LeafRange,count> leafRanges{{
    {60, 140, 35, 78},            // oak
    {38, 72, 26, 56},             // birch
    {105, 165, 89, 145},          // maple
    {12, 25, 1, 1.6f},            // spruce
    {15, 30, 1.5f, 2},            // fir
    {12, 30, 0.7f, 1.3f},         // larch
    {20, 40, 1, 1.7f},            // cedar
    {6, 15, 1, 1.6f},             // juniper
    {2, 5, 0.9f, 1.7f},           // cypress
    {100, 150, 1.6f, 2},          // stonePine
    {35, 72, 9, 21},              // olive
    {520, 1050, 22, 47},          // palm
    {1900, 2200, 500, 700},       // banana
    {1.5f, 4, 0.5f, 1},           // acacia
    {58, 145, 30, 66},            // baobab
    {65, 178, 22, 54},            // kapok
    {50, 100, 30, 65},            // beech
    {80, 150, 10, 20},            // willow
    {30, 78, 1.2f, 2},            // scotsPine
    {8, 20, 1, 2},                // dawnRedwood
    {10, 20, 1.6f, 2.4f},         // coastRedwood
    {125, 265, 17, 30},           // eucalyptus
    {60, 145, 27, 64},            // mangrove
    {205, 440, 150, 310},         // teak
    {205, 400, 15, 29},           // datePalm
    {45, 100, 34, 81},            // alder
    {55, 118, 45, 105},           // hazel
    {19, 53, 16, 48},             // hawthorn
    {1.5f, 3, 0.6f, 1},           // heather
    {19, 38, 6.5f, 12.5f},        // maquis
    {4, 9, 1.2f, 2.5f},           // thorn
    {44, 90, 25, 50},             // hibiscus
}};
// Fraction of a stamp covered by the lamina, excluding the petiole
// and transparent gutter. Shared by the vector art and the mesh.
constexpr float inkLength=.93f,inkWidth=.94f;
constexpr float baseHeight_m=6, heightSpread_m=9;
constexpr float captureHeight_m(Species s) {
    return (baseHeight_m+.5f*heightSpread_m)*forms[s].height;
}

inline float ramp(float a,float b,float x) {
    const float t=std::clamp((x-a)/(b-a),0.f,1.f);
    return t*t*(3-2*t);
}

// A soft geographic approximation, not a species survey. Overlapping
// regions blend rather than imposing borders at a latitude or tile edge.
struct Climate {
    float tropical,savanna,mediterranean,boreal,aridity,south,highStart,highEnd;
    float pacific=0,centralChina=0,australia=0,monsoon=0;
    float highland(float elevation) const { return ramp(highStart,highEnd,elevation); }
};
inline Climate climateAt(world::Geodetic site) {
    const float lat=float(site.latitude_deg),lon=float(site.longitude_deg),a=std::abs(lat);
    const auto zone=[&](float west,float east,float bottom,float top,float margin) {
        return ramp(west-margin,west,lon)*(1-ramp(east,east+margin,lon))*
               ramp(bottom-margin,bottom,lat)*(1-ramp(top,top+margin,lat));
    };
    const float med=std::max({zone(-9,36,33,41,4),zone(-124,-117,32,39,4),
                              zone(-74,-70,-37,-31,3),zone(16,25,-35,-32,3),
                              zone(115,139,-36,-32,4)});
    const float desert=std::max({zone(-15,55,18,29,6),zone(119,141,-29,-21,5),
                                 zone(13,25,-26,-20,4),zone(-116,-106,28,34,4)});
    const float dry=std::max({desert,zone(-16,47,8,15,6),zone(14,39,-24,-10,7),
                              zone(35,47,-9,9,6),zone(-58,-43,-20,-9,6),
                              zone(121,145,-20,-14,5),zone(73,82,14,24,5)});
    const float tropical=(1-ramp(14,32,a))*(1-dry)*(1-med);
    const float boreal=ramp(48,64,a);
    const float height=world::mountainSnowLine_m(lat);
    return {tropical,dry,med,boreal,desert,1-ramp(-6,6,lat),.17f*height,.58f*height,
            zone(-124.4f,-123,37,41.8f,1),zone(108,110,29,31,2),
            zone(114,153,-43,-12,2),zone(74,107,8,24,5)};
}

inline Species choose(const Climate& c,float elevation,unsigned seed,float bank=0) {
    // Separate draws for community and species keep neighbours diverse,
    // with no dependence on clock, camera, or order of tile delivery.
    const auto bits=world::mixBits(seed);
    const float p=(bits&65535)/65536.f,q=(bits>>16)/65536.f;
    const float mountain=c.highland(elevation);
    const float local=float(world::mixBits(bits)>>8)/16777216.f;
    if(local<c.pacific*.58f*(1-ramp(450,950,elevation))) return coastRedwood;
    if(local<c.centralChina*(.12f+.35f*bank)*(1-ramp(1200,1900,elevation))) return dawnRedwood;
    if(local<c.australia*.69f*(1-c.aridity)*(1-ramp(1500,2100,elevation))) return eucalyptus;
    if(local<bank*.68f*(1-mountain)) {
        if(c.tropical>.5f) return elevation<8 ? mangrove : palm;
        if(c.aridity>.5f) return datePalm;
        if(c.savanna<.45f) return q<.55f ? alder : willow;
    }
    if(p<mountain) {
        const float scrub=ramp(c.highEnd,c.highEnd*1.52f,elevation);
        if(local<scrub) return q<.45f ? juniper : heather;
        if(c.savanna>.6f) return q<.63f ? juniper : thorn;
        if(c.tropical>.6f) return q<.5f ? cedar : q<.8f ? juniper : heather;
        return q<.35f ? spruce : q<.65f ? fir : q<.78f ? larch :
               q<.89f ? scotsPine : q<.95f ? juniper : heather;
    }
    const float r=(p-mountain)/(1-mountain);
    if(r<c.mediterranean) return q<.27f ? olive : q<.53f ? stonePine : q<.69f ? cypress :
                                q<.78f ? cedar : q<.91f ? maquis : juniper;
    const float rest=(r-c.mediterranean)/(1-c.mediterranean);
    if(local<c.monsoon*.42f) return teak;
    if(rest<c.savanna) {
        if(c.aridity>.55f) return q<.24f ? datePalm : q<.6f ? acacia : thorn;
        return q<.47f ? acacia : q<.63f ? baobab : q<.74f ? palm : thorn;
    }
    if(rest<c.savanna+c.tropical) return q<.42f ? kapok : q<.70f ? palm : q<.85f ? banana : hibiscus;
    if(rest<c.boreal) return q<.38f ? spruce : q<.57f ? fir : q<.72f ? larch :
                             q<.85f ? birch : q<.95f ? scotsPine : heather;
    return q<.33f ? oak : q<.55f ? maple : q<.735f ? birch : q<.82f ? beech :
           q<.88f ? scotsPine : q<.94f ? hazel : hawthorn;
}

// W stores foliage retention, then the altitude knot and autumn intensity.
constexpr int meadow=count, woodland=count+1, stride=count+2;
struct SpeciesColors { Vector3 summer,autumn,bark; };
const std::array<SpeciesColors,count>& speciesColors();
// The final 32 entries supply bark albedos for both geometry and cards.
using Palette=std::array<Vector4,2*stride+count>;
inline Palette palette(const Climate& c,double unixSeconds) {
    using namespace std::chrono;
    const auto today=floor<days>(sys_seconds{seconds{static_cast<long long>(std::floor(unixSeconds))}});
    const auto year=year_month_day{today}.year();
    const auto begin=sys_days{year/January/1};
    const auto length=(sys_days{(year+years{1})/January/1}-begin).count();
    const float phase=float((unixSeconds-duration<double>(begin.time_since_epoch()).count())/(86400.*length));
    const auto& paint=speciesColors();
    Palette out{};
    for(int i=0;i<count;++i) {
        const auto b=paint[i].bark;
        out[2*stride+i]={b.x,b.y,b.z,0};
    }
    for(int band=0;band<2;++band) {
        const float alpine=float(band);
        const float seasons=std::clamp(1-.96f*c.tropical-.84f*c.savanna-.49f*c.mediterranean+.42f*alpine,.025f,1.f);
        const float cold=std::max(c.boreal,alpine);
        const auto season=[&](float shift) {
            float t=phase+shift;
            t-=std::floor(t);
            const float bloom=ramp(.15f+.09f*cold,.34f+.09f*cold,t);
            const float gold=ramp(.64f-.09f*cold,.82f-.09f*cold,t);
            const float bare=ramp(.82f-.09f*cold,.96f-.09f*cold,t);
            return Vector3{bloom*(1-gold),gold-bare,
                           ramp(.16f+.09f*cold,.31f+.09f*cold,t)*(1-ramp(.31f+.09f*cold,.49f+.06f*cold,t))};
        };
        // Cross-fade hemispheres around the equator, never jump six months.
        const auto s=Vector3Lerp(season(0),season(.5f),c.south);
        const float winter=std::max(0.f,1-s.x-s.y);
        const float dry=std::clamp(.85f*c.aridity+c.savanna*(.48f+.18f*winter)+
                                    c.mediterranean*(.14f+.74f*s.x*(1-s.z)),0.f,1.f)*(1-.66f*alpine);
        auto* row=out.data()+band*stride;
        for(int i=0;i<stride;++i) {
            const bool grass=i==meadow;
            const bool sheds=i<count && deciduous(Species(i));
            Vector3 color=i<count ? paint[i].summer : grass ? Vector3{.42f,.60f,.23f} : Vector3{.13f,.31f,.115f};
            color=Vector3Lerp(color,{.055f,.30f,.117f},.33f*c.tropical);
            color=Vector3Lerp(color,{.15f,.31f,.234f},.33f*cold+.12f*c.boreal);
            color=Vector3Lerp(color,{.42f,.46f,.19f},.25f*c.mediterranean);
            const auto autumn=i<count ? paint[i].autumn : Vector3{.87f,.53f,.075f};
            const float response=seasons*(sheds || grass ? 1.f : i==woodland ? .62f : .155f);
            color=Vector3Lerp(color,{.45f,.68f,.12f},s.z*response*.57f);
            color=Vector3Lerp(color,grass ? Vector3{.63f,.504f,.188f} : autumn,s.y*response);
            color=Vector3Lerp(color,grass ? Vector3{.465f,.384f,.22f} : Vector3{.26f,.176f,.104f},winter*response);
            color=Vector3Lerp(color,grass ? Vector3{.79f,.59f,.255f} : Vector3{.53f,.43f,.16f},dry*(grass ? 1.f : .43f));
            // Leaf fall lags the start of colour change. Species stagger
            // bud break and senescence rather than switching on one day.
            const auto leafOut=[&](float t) {
                t-=std::floor(t);
                const float shift=.009f*(i%5);
                return ramp(.17f+.085f*cold+shift,.34f+.065f*cold+shift,t)*
                    (1-ramp(.69f-.085f*cold+shift,.925f-.085f*cold+shift,t));
            };
            const float leaf=sheds ? std::lerp(leafOut(phase),leafOut(phase+.5f),c.south) : 1.f;
            float retention=1-seasons*(1-leaf);
            if(i==baobab || i==teak || i==thorn || i==acacia)
                retention*=1-dry*(i==baobab?.84f:.47f);
            row[i]={color.x,color.y,color.z,retention};
        }
        row[meadow].w=band ? c.highEnd : c.highStart;
        row[woodland].w=seasons*s.y;
    }
    return out;
}
} // namespace foliage

} // namespace SimulatorSandbox
