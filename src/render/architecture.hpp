#pragma once
#include "render/foliage.hpp"
#include "world/map_tile.hpp"

namespace SimulatorSandbox {

namespace architecture {
using Building=world::MapTile::Building;
using Use=world::MapTile::BuildingUse;

// Broad vernacular families, not political boundaries. Local conditions
// modify these rather than replacing e.g. every seaside town with one style.
enum Region { continental, nordic, mediterranean, northAmerican, latinAmerican,
              eastAsian, monsoon, arid, subSaharan, pacific, southAsian };
enum Roof { gable, hip, terrace, swept, mansard, roofCount };

inline Region regionAt(world::Geodetic site) {
    const double lat=site.latitude_deg,lon=site.longitude_deg;
    if(lon<-32 && lon>-169) {
        if(lon<-130 && lat<30) return pacific;
        if(lat>=32 || (lat>=26 && lon>-98)) return northAmerican;
        return latinAmerican;
    }
    if(lon>94 || lon<=-169) {
        if(lat<-11 || (lat<25 && (lon>137 || lon<0))) return pacific;
        if(lat>55) return nordic;
        return lat>=23 ? eastAsian : monsoon;
    }
    if(lon>=66 && lat<37) return southAsian;
    if(lat<17 && lon<52) return subSaharan;
    if(lat<34 || (lon>35 && lat<41)) return arid;
    if(lat>=55) return nordic;
    if(lat<44 && lon<36) return mediterranean;
    return continental;
}

// One owner per quadrant for local meshes, billboards and roof bakes.
// A loaded child is authoritative even when it contains no buildings.
inline void forBuildings(world::TileKey key,const world::MapWindow& detail,auto visit,
                         const world::SkylineTile& skyline,const world::MapTile* parent) {
    std::array<bool,4> loaded{};
    for(int y=0;y<2;++y) for(int x=0;x<2;++x) {
        const world::TileKey child{key.zoom+1,key.x*2+x,key.y*2+y};
        const auto& local=detail[world::MapTile::slot(child)];
        const auto& fine=local && local->key==child ? local : skyline.children[y*2+x];
        if(!fine || fine->key!=child) continue;
        loaded[y*2+x]=true;
        for(auto b:fine->buildings) {
            b.u=(x+b.u)*.5f; b.v=(y+b.v)*.5f;
            b.length*=.5f; b.width*=.5f;
            visit(b);
        }
    }
    if(parent && parent->key==key) for(const auto& b:parent->buildings)
        if(!loaded[2*(b.v>=.5f)+(b.u>=.5f)]) visit(b);
}

struct District { float urban=0; bool seaside=false; };

// Temporary ~120 m bins on the scenery worker. Cache the neighbourhood
// estimate per occupied bin; never search all pairs of buildings.
class Neighbourhoods {
    struct Cell {
        float development=0;
        bool sea=false;
        District district{-1,false};
    };
    const world::MapWindow& maps;
    int side;
    float metres;
    std::vector<Cell> cells;
    Cell& at(world::TileKey key,int x,int y) {
        return cells[(world::MapTile::slot(key)*side+y)*side+x];
    }
    int bin(float uv) const { return std::clamp(int(uv*side),0,side-1); }
public:
    Neighbourhoods(const world::MapWindow& parents,const world::MapWindow& detail,float width,
                   const world::SkylineWindow& skyline=world::emptySkyline)
        : maps(parents),side(std::clamp(int(width/120+.5f),4,48)),metres(width/side) {
        if(width<=0) return;
        cells.resize(maps.size()*side*side);
        for(const auto& map:maps) if(map) {
            forBuildings(map->key,detail,[&](const Building& b) {
                at(map->key,bin(b.u),bin(b.v)).development+=b.developedArea(width);
            },skyline[world::skylineSlot(map->key)],map.get());
            if(map->ocean.empty()) continue;
            constexpr int pixels=world::MapTile::side;
            const int stride=std::max(1,pixels/(side*4));
            for(int y=stride/2;y<pixels;y+=stride) for(int x=stride/2;x<pixels;x+=stride)
                if(map->ocean[y*pixels+x]) at(map->key,x*side/pixels,y*side/pixels).sea=true;
        }
    }

    District sample(world::TileKey key,float u,float v) {
        const int x=bin(u),y=bin(v);
        auto& result=at(key,x,y).district;
        if(result.urban>=0) return result;
        float sum=0,weights=0;
        for(int j=-2;j<=2;++j) for(int i=-2;i<=2;++i) {
            int a=x+i,b=y+j;
            auto k=key;
            if(a<0) { a+=side; --k.x; }
            if(a>=side) { a-=side; ++k.x; }
            if(b<0) { b+=side; --k.y; }
            if(b>=side) { b-=side; ++k.y; }
            k.x&=world::tileSide(k.zoom)-1;
            const auto& map=maps[world::MapTile::slot(k)];
            if(!map || map->key!=k) continue;
            const auto& neighbour=at(k,a,b);
            result.seaside|=neighbour.sea && i*i+j*j<=5;
            const int weight=(2-std::abs(i))*(2-std::abs(j));
            sum+=weight*neighbour.development;
            weights+=weight;
        }
        result.urban=foliage::ramp(.10f,.42f,sum/(std::max(1.f,weights)*metres*metres));
        return result;
    }
};

struct Design {
    Region region;
    Use use;
    Roof roof;
    float height;
    bool highland,coastal,tower;

    // Exact integer in the existing instance float. See scenery.vert and
    // facade() for the same layout. The sign still identifies raised parts.
    float identity(unsigned seed,bool elevated) const {
        const unsigned code=(seed&1023u) | (unsigned(region)<<10) | (unsigned(use)<<14) |
            (unsigned(highland)<<17) | (unsigned(coastal)<<18) | (unsigned(roof)<<19);
        return elevated ? -1.f-float(code) : float(code);
    }
};
inline int roofIndex(float identity) {
    return int(identity<0 ? -1.f-identity : identity)>>19;
}

inline Design design(Region region,const foliage::Climate& climate,float elevation,District district,
                     const Building& b,float tileWidth,unsigned seed) {
    const float span=std::max(b.length,b.width)*tileWidth;
    const float depth=std::min(b.length,b.width)*tileWidth;
    const float area=span*depth;
    const bool tower=b.skyscraper(tileWidth);
    const bool urban=district.urban>float((seed>>10)&1023)/1024;
    const bool mountain=climate.highland(elevation)>float((seed>>20)&1023)/1024;
    const bool coast=district.seaside && elevation<80;
    Use use=b.use;
    if(use==Use::unknown) {
        if(tower) use=Use::office;
        else if(b.height<=13 && (area>1500 || (span>42 && !urban))) use=Use::industrial;
        else if(b.height>30 || (depth>=19 && (b.height>=14 || (urban && area>650)))) use=Use::office;
        else if(b.height>11 || area>380 || (urban && (area>160 || b.height>8))) use=Use::apartments;
        else use=Use::house;
    }
    const unsigned roll=world::mixBits(seed)%100;
    float height=b.height;
    if(height<=0) {
        const int extra=int(seed%3);
        if(use==Use::office) height=3.6f*((urban ? 5 : 2)+extra);
        else if(use==Use::apartments) height=3.1f*((urban ? 4 : 2)+extra);
        else if(use==Use::industrial) height=6.f+2*extra;
        else height=area<50 ? 3.5f : 5.f+3*(seed%2);
    }

    Roof roof=gable;
    if(tower || b.bottom>0 || height>24 || use==Use::office) roof=terrace;
    else if(use==Use::industrial) roof=span>60 || urban ? terrace : gable;
    else if(mountain && region!=arid) roof=region==eastAsian && roll<45 ? swept : gable;
    else if(urban && use==Use::apartments && roll<45) roof=terrace;
    else switch(region) {
        case continental: roof=roll<25 ? mansard : roll<55 ? hip : gable; break;
        case nordic: roof=roll<85 ? gable : hip; break;
        case mediterranean: roof=roll<35 ? terrace : roll<85 ? hip : gable; break;
        case northAmerican: roof=roll<40 ? hip : gable; break;
        case latinAmerican: roof=roll<45 && !coast ? terrace : hip; break;
        case eastAsian: roof=roll<60 ? swept : roll<85 ? hip : gable; break;
        case monsoon: roof=roll<28 ? swept : roll<70 ? hip : gable; break;
        case arid: roof=roll<90 ? terrace : hip; break;
        case subSaharan: roof=roll<60 ? hip : roll<85 ? gable : terrace; break;
        case pacific: roof=roll<60 || coast ? hip : gable; break;
        case southAsian: roof=roll<75 && !coast ? terrace : hip; break;
    }
    return {region,use,roof,height,mountain,coast,tower};
}
} // namespace architecture

} // namespace SimulatorSandbox
