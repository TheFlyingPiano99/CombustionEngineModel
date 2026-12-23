#pragma once
#include "world/map_tile.hpp"
#include <cctype>

namespace world {
// The high zoom Terrarium imagery flattens stretches of ocean to zero.
// Request the coarser bathymetric product separately from ground heights.
struct DepthTile {
    static constexpr int zoom=10, side=MapTile::side;
    static constexpr double circumference=40075016.68557849;
    static constexpr double span=circumference/(1<<zoom);
    TileKey key{};
    TerrainTile bed;
    std::vector<unsigned char> lakes; // log-encoded HydroLAKES mean depth; 0 = absent

    static TileKey parent(TileKey map) {
        return {zoom,map.x>>3,map.y>>3}; // z13 -> z10
    }
    static int slot(TileKey k) { return (k.y&1)*2+(k.x&1); }
    double west() const { return key.x*span-circumference/2; }
    double north() const { return circumference/2-key.y*span; }
    std::string lakeUrl() const {
        return "https://services5.arcgis.com/caWDr9qv9f34KIAZ/arcgis/rest/services/HydroLAKES_Polygons/FeatureServer/0/query?f=json&geometry="
            +std::to_string(west())+","+std::to_string(north()-span)+","+std::to_string(west()+span)+","+std::to_string(north())
            +"&geometryType=esriGeometryEnvelope&inSR=3857&outSR=3857&spatialRel=esriSpatialRelIntersects"
             "&outFields=Depth_avg&geometryPrecision=0&maxAllowableOffset=30&returnGeometry=true";
    }

    // Only numeric Esri JSON rings and one numeric attribute are requested.
    // Scan-convert on the download worker, preserving islands and clipping
    // large lakes to this tile. Never publish a partial/malformed raster.
    bool readLakes(std::string_view input) {
        auto features=input.find("\"features\"");
        if(features==input.npos || input.size()>2*1024*1024) return false;
        input.remove_prefix(features+10);
        std::vector<unsigned char> grid;
        int budget=8'000'000;
        try {
            while(true) {
                auto pos=input.find("\"Depth_avg\"");
                if(pos==input.npos) break;
                input.remove_prefix(pos+11);
                auto next=input.find("\"Depth_avg\"");
                auto record=input.substr(0,next);
                auto eat=[&](char c) {
                    while(!record.empty() && std::isspace(static_cast<unsigned char>(record.front())))
                        record.remove_prefix(1);
                    if(record.empty() || record.front()!=c) return false;
                    record.remove_prefix(1);
                    return true;
                };
                auto number=[&]() {
                    while(!record.empty() && std::isspace(static_cast<unsigned char>(record.front())))
                        record.remove_prefix(1);
                    double n=0;
                    auto parsed=std::from_chars(record.data(),record.data()+record.size(),n);
                    if(parsed.ec!=std::errc{} || !(std::abs(n)<21'000'000)) throw std::invalid_argument("Lake coordinate");
                    record.remove_prefix(parsed.ptr-record.data());
                    return n;
                };
                if(!eat(':')) return false;
                if(record.starts_with("null")) continue;
                const double depth=number();
                if(depth<=0 || depth>2000) continue;
                auto rings=record.find("\"rings\"");
                if(rings==record.npos) return false;
                record.remove_prefix(rings+7);
                if(!eat(':') || !eat('[')) return false;
                std::vector<mvt::Path> paths;
                do {
                    if(!eat('[')) return false;
                    auto& path=paths.emplace_back();
                    do {
                        if(!eat('[')) return false;
                        const double x=number();
                        if(!eat(',')) return false;
                        const double y=number();
                        if(!eat(']')) return false;
                        path.push_back({float((x-west())*side/span),float((north()-y)*side/span)});
                    } while(eat(','));
                    if(!eat(']')) return false;
                } while(eat(','));
                if(!eat(']')) return false;
                if(grid.empty()) grid.resize(side*side);
                mvt::fill(grid,paths,static_cast<unsigned char>(std::max(1L,std::lround(32*std::log1p(depth)))),budget);
            }
        } catch(const std::invalid_argument&) { return false; }
        lakes=std::move(grid);
        return true;
    }
    float sample(float u,float v,bool ocean) const {
        if(ocean) {
            const float floor=bed.seabed(u,v);
            return floor<0 ? -floor : 0;
        }
        if(lakes.empty()) return 0;
        const int x=std::clamp(int(u*side),0,side-1),y=std::clamp(int(v*side),0,side-1);
        return std::expm1(lakes[y*side+x]/32.f);
    }
};
using DepthData=std::shared_ptr<const DepthTile>;
using DepthWindow=std::array<DepthData,4>;
static_assert(StreamPolicy::parentSpan<=8); // at most two z10 tiles per axis

struct Sounding {
    enum Source { estimated, lakeMean, bathymetry };
    float meters=0;
    Source source=estimated;
};

// At z13 a cell spans several metres. Interpolate through tile seams the
// same way as the GPU, but never borrow an unrelated wrapping atlas slot.
inline const MapTile* mapAt(const MapWindow& maps,TileKey key,int& x,int& y) {
    constexpr int n=MapTile::side;
    if(x<0 || x>=n) {
        key.x=(key.x+(x<0 ? -1 : 1)+tileSide(key.zoom))%tileSide(key.zoom);
        x=(x+n)%n;
    }
    if(y<0 || y>=n) { key.y+=y<0 ? -1 : 1; y=(y+n)%n; }
    const auto& map=maps[MapTile::slot(key)];
    return map && map->key==key ? map.get() : nullptr;
}

inline float waterCoverage(const MapWindow& maps,const MapTile& map,float x,float y) {
    constexpr int n=MapTile::side;
    if(x>=.5f && x<n-.5f && y>=.5f && y<n-.5f) return map.wetness(x,y);
    auto tap=[&](int i,int j) {
        int px=i,py=j;
        auto tile=mapAt(maps,map.key,px,py);
        return tile ? tile->waterSample(px,py) : map.waterSample(i,j);
    };
    x-=.5f; y-=.5f;
    const int i=int(std::floor(x)),j=int(std::floor(y));
    return interpolateWater(tap(i,j),tap(i+1,j),tap(i,j+1),tap(i+1,j+1),x-i,y-j);
}

inline Sounding sounding(const DepthWindow& depths,const MapWindow& maps,TileKey key,float u,float v,
                         float cellMeters,float bankSlope=0) {
    constexpr int n=MapTile::side;
    const auto& map=maps[MapTile::slot(key)];
    if(!map || map->key!=key) return {};
    const int x=std::clamp(int(u*n),0,n-1),y=std::clamp(int(v*n),0,n-1);
    // A diagonal channel can extend into a cell whose centre is dry.
    if(waterCoverage(maps,*map,u*n,v*n)<.5f) return {};
    const bool sea=!map->ocean.empty() && map->ocean[y*n+x];
    const auto parent=DepthTile::parent(key);
    const auto& data=depths[DepthTile::slot(parent)];
    const float chart=data && data->key==parent ? data->sample(((key.x&7)+u)/8,((key.y&7)+v)/8,sea) : 0;
    if(chart>0 && bankSlope==0) return {chart,sea ? Sounding::bathymetry : Sounding::lakeMean};
    // Infer a channel where charts are missing. For ground contact also
    // limit coarse chart depths near a bank, even on a deep sea tile.
    float distance=48;
    for(int j=-1;j<=1;++j) for(int i=-1;i<=1;++i) {
        if(!i && !j) continue;
        const float scale=i && j ? 1.414214f : 1.f;
        for(int r=1;r*scale<distance;r+=std::max(1,r/3)) {
            int px=x+i*r,py=y+j*r;
            auto neighbor=mapAt(maps,key,px,py);
            if(!neighbor) break;
            if(neighbor->cover[py*n+px]!=MapTile::water) {
                distance=r*scale;
                break;
            }
        }
    }
    const float depth=chart>0 ? chart : std::min(sea ? 35.f : 14.f,.55f+distance*cellMeters*(sea ? .12f : .048f));
    if(bankSlope>0) {
        // The end of the bank search is not a sounding. Release the
        // approach ramp offshore instead of capping even abyssal water
        // at 47.5 pixels times the bank slope.
        const float ramp=std::min(depth,bankSlope*(distance-.5f)*cellMeters);
        const float t=std::clamp((distance-12.f)/36.f,0.f,1.f);
        return {std::lerp(ramp,depth,t*t*(3-2*t)),chart<=0 ? Sounding::estimated :
                sea ? Sounding::bathymetry : Sounding::lakeMean};
    }
    return {depth};
}

// Interpolate the bed between cell centres so tire contact doesn't step
// down entire soundings. At the waterline use the finer polygon distance.
inline float fordDepth(const DepthWindow& depths,const MapWindow& maps,TileKey key,
                       float u,float v,float cellMeters,float bank) {
    constexpr int n=MapTile::side;
    constexpr float slope=.14f;
    const float x=u*n-.5f,y=v*n-.5f;
    const int i=int(std::floor(x)),j=int(std::floor(y));
    const auto tap=[&](int a,int b) {
        const auto* tile=mapAt(maps,key,a,b);
        if(!tile) return sounding(depths,maps,key,u,v,cellMeters,slope).meters;
        return sounding(depths,maps,tile->key,(a+.5f)/n,(b+.5f)/n,cellMeters,slope).meters;
    };
    const float bed=std::lerp(std::lerp(tap(i,j),tap(i+1,j),x-i),
                              std::lerp(tap(i,j+1),tap(i+1,j+1),x-i),y-j);
    const float ramp=slope*cellMeters*bank/16;
    const float t=std::clamp((bank-22)/9.5f,0.f,1.f);
    return std::max(.01f,std::lerp(std::min(ramp,bed),bed,t*t*(3-2*t)));
}
} // namespace world
