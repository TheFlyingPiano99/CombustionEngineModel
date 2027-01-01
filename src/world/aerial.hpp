#pragma once
#include "world/map_tile.hpp"

namespace SimulatorSandbox {

namespace world {
// The shader ray casts in an eye-centred tangent frame. Only the two
// regional levels move; the base covers every longitude at all times.
struct AerialTile {
    static constexpr int side=128, pixels=side*side;
    static constexpr int count=64+16+64;
    TileKey key;
    std::array<std::uint32_t,pixels> texels;
    static int slot(TileKey k) {
        const int n=k.zoom==6 ? 4 : 8;
        return (k.zoom==9 ? 80 : k.zoom==6 ? 64 : 0)+(k.y%n)*n+k.x%n;
    }
    static unsigned tag(TileKey k) { return 1+k.y*tileSide(k.zoom)+k.x; }
};
using AerialData=std::shared_ptr<const AerialTile>;
using AerialWindow=std::array<AerialData,AerialTile::count>;

inline std::vector<TileKey> aerialPlan(Geodetic eye,double altitude) {
    std::vector<TileKey> result;
    if(altitude<=0) return result;
    for(const int z:{3,6,9}) {
        if((z==9 && altitude>262500) || (z==6 && altitude>2625000)) break;
        const int side=tileSide(z),radius=z==9 ? 3 : z==6 ? 2 : 4;
        const auto centre=tileFor(eye,z);
        const auto uv=tileUv(centre,eye);
        const int x0=centre.x-radius+(uv[0]>=.5);
        const int y0=std::clamp(centre.y-radius+int(uv[1]>=.5),0,side-2*radius);
        for(int y=y0;y<y0+2*radius;++y)
            for(int x=x0;x<x0+2*radius;++x)
                result.push_back({z,(x+side)%side,y});
    }
    const auto rank=[&](TileKey k) {
        const auto c=tileFor(eye,k.zoom);
        const int dx=std::abs(c.x-k.x);
        const double r=std::hypot(std::min(dx,tileSide(k.zoom)-dx),k.y-c.y);
        return (k.zoom==3 ? 0. : k.zoom==6 ? .3 : .6)+r;
    };
    std::stable_sort(result.begin(),result.end(),[&](TileKey a,TileKey b){return rank(a)<rank(b);});
    return result;
}

// Pack height (signed metres), categorical cover and a gently shaded
// relief term. Average the DEM before differencing, on the HTTP worker.
inline AerialData aerialTile(const TerrainTile& dem,const MapData& map) {
    if(!dem.valid()) return {};
    auto tile=std::make_shared<AerialTile>();
    tile->key=dem.key;
    constexpr int n=AerialTile::side;
    const auto height=[&](int x,int y) {
        const int i=x*dem.samplesPerSide/n,j=y*dem.samplesPerSide/n;
        const float h=.25f*(dem.at(i,j)+dem.at(i+1,j)+dem.at(i,j+1)+dem.at(i+1,j+1));
        return std::isfinite(h) ? h : 0.f;
    };
    const float step=float(40075016.686*std::cos(tileCenter(dem.key).latitude_deg*std::numbers::pi/180.)
                          /(n*tileSide(dem.key.zoom)));
    for(int y=0;y<n;++y) for(int x=0;x<n;++x) {
        const float h=height(x,y);
        const int i=(2*y+1)*MapTile::side/(2*n)*MapTile::side+(2*x+1)*MapTile::side/(2*n);
        const unsigned cover=map && i<int(map->cover.size()) ? map->cover[i] : h<=0 ? 255u : 0u;
        const float slope=(height(x+1,y)+height(x,y+1)-height(x-1,y)-height(x,y-1))/step;
        const auto shade=unsigned(std::clamp(128+85*slope,50.f,210.f));
        tile->texels[y*n+x]=unsigned(32768+std::clamp(int(std::round(h)),-12000,10000)) |
                             (cover<<16) | (shade<<24);
    }
    return tile;
}

struct RoofTile {
    static constexpr int side=64,pixels=side*side;
    TileKey key;
    std::array<std::uint32_t,pixels> texels{};
};
using RoofData=std::shared_ptr<const RoofTile>;
using RoofWindow=std::array<RoofData,std::tuple_size_v<SkylineWindow>>;
}

} // namespace SimulatorSandbox
