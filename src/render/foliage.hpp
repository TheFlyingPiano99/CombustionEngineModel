#pragma once
#include "world/planet_world.hpp"
#include <raymath.h>

namespace foliage {
// Stable indices for the mesh batches, cutout atlas and shader palettes.
enum Species { oak,birch,maple,spruce,fir,larch,cedar,juniper,cypress,stonePine,olive,
               palm,banana,acacia,baobab,kapok,count };
static_assert(count==16);
struct Form { float height,width; }; // relative height, crown radius / height
constexpr std::array<Form,count> forms{{
    {1,.34f},{.96f,.23f},{.87f,.39f},{1,.215f},{1,.25f},{.95f,.23f},{.98f,.39f},{.29f,.61f},
    {.98f,.12f},{.88f,.48f},{.52f,.56f},{1,.33f},{.4f,.54f},{.72f,.68f},{.88f,.51f},{1,.43f}
}};
inline float ramp(float a,float b,float x) {
    const float t=std::clamp((x-a)/(b-a),0.f,1.f);
    return t*t*(3-2*t);
}

// A soft geographic approximation, not a species survey. Overlapping
// regions blend rather than imposing borders at a latitude or tile edge.
struct Climate {
    float tropical,savanna,mediterranean,boreal,aridity,south,highStart,highEnd;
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
    return {tropical,dry,med,boreal,desert,1-ramp(-6,6,lat),.17f*height,.58f*height};
}

inline Species choose(const Climate& c,float elevation,unsigned seed) {
    // Separate draws for community and species keep neighbours diverse,
    // with no dependence on clock, camera, or order of tile delivery.
    const auto bits=world::mixBits(seed);
    const float p=(bits&65535)/65536.f,q=(bits>>16)/65536.f;
    const float mountain=c.highland(elevation);
    if(p<mountain) {
        const float scrub=ramp(c.highEnd,c.highEnd*1.52f,elevation);
        if(q<scrub*.92f) return juniper;
        return q<.38f ? spruce : q<.71f ? fir : q<.89f ? larch : cedar;
    }
    const float r=(p-mountain)/(1-mountain);
    if(r<c.mediterranean) return q<.34f ? olive : q<.64f ? stonePine : q<.84f ? cypress : cedar;
    const float rest=(r-c.mediterranean)/(1-c.mediterranean);
    if(rest<c.savanna) return q<.55f ? acacia : q<.75f ? baobab : q<.9f ? palm : juniper;
    if(rest<c.savanna+c.tropical) return q<.46f ? kapok : q<.8f ? palm : banana;
    if(rest<c.boreal) return q<.45f ? spruce : q<.68f ? fir : q<.85f ? birch : larch;
    return q<.39f ? oak : q<.64f ? maple : q<.84f ? birch : q<.93f ? fir : spruce;
}

// First 16 entries are leaf albedos. The last two are grass and forest
// floor. W holds the elevation endpoints in the first entry of each row.
constexpr int meadow=count, woodland=count+1, stride=count+2;
using Palette=std::array<Vector4,2*stride>;
inline Palette palette(const Climate& c,double unixSeconds) {
    using namespace std::chrono;
    const auto today=floor<days>(sys_seconds{seconds{static_cast<long long>(std::floor(unixSeconds))}});
    const auto year=year_month_day{today}.year();
    const auto begin=sys_days{year/January/1};
    const auto length=(sys_days{(year+years{1})/January/1}-begin).count();
    const float phase=float((unixSeconds-duration<double>(begin.time_since_epoch()).count())/(86400.*length));
    constexpr std::array<Vector3,count> summer{{
        {.16f,.39f,.075f},{.31f,.52f,.12f},{.20f,.44f,.083f},{.062f,.233f,.132f},
        {.08f,.28f,.153f},{.25f,.46f,.11f},{.105f,.30f,.19f},{.17f,.31f,.21f},
        {.093f,.236f,.11f},{.16f,.34f,.13f},{.32f,.423f,.236f},{.112f,.384f,.136f},
        {.21f,.54f,.112f},{.32f,.425f,.105f},{.25f,.385f,.097f},{.075f,.328f,.142f}
    }};
    Palette out{};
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
            const bool deciduous=i==oak || i==birch || i==maple || i==larch;
            Vector3 color=i<count ? summer[i] : grass ? Vector3{.42f,.60f,.23f} : Vector3{.13f,.31f,.115f};
            color=Vector3Lerp(color,{.055f,.30f,.117f},.33f*c.tropical);
            color=Vector3Lerp(color,{.15f,.31f,.234f},.33f*cold+.12f*c.boreal);
            color=Vector3Lerp(color,{.42f,.46f,.19f},.25f*c.mediterranean);
            const auto autumn=i==maple ? Vector3{.77f,.106f,.038f} :
                              i==oak ? Vector3{.61f,.225f,.042f} : Vector3{.87f,.53f,.075f};
            const float response=seasons*(deciduous || grass ? 1.f : i==woodland ? .62f : .155f);
            color=Vector3Lerp(color,{.45f,.68f,.12f},s.z*response*.57f);
            color=Vector3Lerp(color,grass ? Vector3{.63f,.504f,.188f} : autumn,s.y*response);
            color=Vector3Lerp(color,grass ? Vector3{.465f,.384f,.22f} : Vector3{.26f,.176f,.104f},winter*response);
            color=Vector3Lerp(color,grass ? Vector3{.79f,.59f,.255f} : Vector3{.53f,.43f,.16f},dry*(grass ? 1.f : .43f));
            row[i]={color.x,color.y,color.z,0};
        }
        row[0].w=band ? c.highEnd : c.highStart;
    }
    return out;
}
} // namespace foliage
