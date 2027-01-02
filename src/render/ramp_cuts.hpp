#pragma once
#include "render/road_paint.hpp"
#include "common/geometry.hpp"
#include <map>

namespace SimulatorSandbox {

namespace bridge_layout {
// Project only completed, raised approaches onto the route bins. A single
// long map segment may include two ramps and a stretch of exposed pavement.
class RampCuts {
    using Tile=world::MapTile;
    using Routes=world::mvt::Routes;
    using Interval=std::pair<float,float>;
    using Cuts=std::map<unsigned,std::vector<Interval>>;
    std::array<Cuts,std::tuple_size_v<world::MapWindow>> cuts;

    void cover(const Tile& tile,Vector2 mid,Vector2 half,float scale,bool rail,
               std::optional<int> layer,std::optional<std::uint64_t> source) {
        const auto& data=tile.transport;
        const auto bin=[](float v){return std::clamp(int(v*Tile::bins/Tile::side),0,Tile::bins-1);};
        const auto range=data[bin(mid.y)*Tile::bins+bin(mid.x)];
        for(unsigned j=0;j<(range&255);++j) {
            const unsigned k=data[(range>>8)+j];
            if((data[k+2]&(Routes::taxi|Routes::runway)) || bool(data[k+2]&256)!=rail) continue;
            // Match paint on the source level only. This lookup runs
            // after collision detection and never changes the contacts.
            if(layer && tile.routeLayer(k)!=*layer) continue;
            // Coincident ways can share mode, layer and direction. Their
            // paint still has independent lifetimes.
            if(source) {
                auto id=tile.strokeSource(k);
                if(id && id!=source) continue;
            }
            const auto a=Routes::unpack(data[k]),b=Routes::unpack(data[k+1]);
            const Vector2 line{b.x-a.x,b.y-a.y},q{mid.x-a.x,mid.y-a.y};
            const float length=Vector2Length(line);
            if(length<.001f) continue;
            const auto axis=Vector2Scale(line,1/length);
            // Match the traced centerline, not all pavement in the deck
            // footprint. Leave underpasses and parallel lanes alone.
            const float reach=std::abs(Vector2DotProduct(half,axis));
            if(reach<.96f*Vector2Length(half) ||
               std::abs(axis.x*q.y-axis.y*q.x)*scale>1.f) continue;
            const float t=Vector2DotProduct(q,axis);
            if(t+reach<=0 || t-reach>=length) continue;
            const float pad=.1f/scale; // join short panels without paint slivers
            cuts[Tile::slot(tile.key)][k+2].emplace_back(
                std::max(0.f,(t-reach-pad)/length),std::min(1.f,(t+reach+pad)/length));
        }
    }

public:
    // The curve worker knows the original segment and its exact station
    // interval. No spatial search or padding applies to these cuts.
    void interval(size_t slot,unsigned segment,float lo,float hi) {
        if(lo<hi) cuts[slot][segment+2].emplace_back(lo,hi);
    }

    void add(const world::MapWindow& maps,const world::Geodetic& centre,Vector2 half,bool rail,
             std::optional<int> layer={},std::optional<std::uint64_t> source={}) {
        const auto key=world::tileFor(centre,world::StreamPolicy{}.localZoom-2);
        const auto uv=world::tileUv(key,centre);
        const auto& map=maps[Tile::slot(key)];
        if(!map || map->key!=key || map->transport.empty()) return;
        const float scale=std::bit_cast<float>(map->transport[Routes::header-2]);
        const Vector2 mid{float(uv[0]*Tile::side),float(uv[1]*Tile::side)};
        const Vector2 offset{half.x/scale,-half.y/scale};
        // Include duplicated way buffers on either side of a tile seam.
        const float r=(Vector2Length(half)+8.f)/scale;
        const int n=world::tileSide(key.zoom);
        for(int y=mid.y<r ? -1 : 0;y<=int(mid.y+r>=Tile::side);++y)
            for(int x=mid.x<r ? -1 : 0;x<=int(mid.x+r>=Tile::side);++x) {
                const world::TileKey k{key.zoom,(key.x+x+n)%n,key.y+y};
                const auto& tile=maps[Tile::slot(k)];
                if(tile && tile->key==k && !tile->transport.empty())
                    cover(*tile,{mid.x-x*Tile::side,mid.y-y*Tile::side},offset,scale,rail,layer,source);
            }
    }

    RoadPaintWindow finish(const world::MapWindow& maps,bool* complete=nullptr) {
        if(complete) *complete=true;
        RoadPaintWindow result{};
        for(size_t i=0;i<cuts.size();++i) if(!cuts[i].empty()) {
            auto patch=std::make_shared<RoadPaint>();
            patch->source=maps[i];
            const auto& data=maps[i]->transport;
            auto& tail=patch->tail;
            for(auto& [at,ranges]:cuts[i]) {
                std::ranges::sort(ranges);
                size_t count=0;
                for(auto [lo,hi]:ranges) {
                    if(count && lo<=ranges[count-1].second)
                        ranges[count-1].second=std::max(ranges[count-1].second,hi);
                    else ranges[count++]={lo,hi};
                }
                if(count==1 && ranges[0]==Interval{0.f,1.f}) {
                    patch->flags.emplace_back(at,RoadPaint::clipped);
                    continue;
                }
                // A zero offset means entirely hidden. Otherwise replace
                // the dash phase by a word offset from the slot end and
                // store the phase with the cut count and UNORM16 bounds.
                if(data.size()+tail.size()+count+1>RoadPaint::capacity || tail.size()>=65535 || count>65535) {
                    if(complete) {*complete=false;return {};}
                    continue;
                }
                const unsigned offset=unsigned(tail.size()+1);
                patch->flags.emplace_back(at,(data[at]&65535u)|RoadPaint::clipped|(offset<<16));
                tail.push_back((data[at]&0xffff0000u)|unsigned(count));
                for(size_t j=0;j<count;++j) {
                    auto [lo,hi]=ranges[j];
                    tail.push_back(unsigned(lo*65535) | (unsigned(std::ceil(hi*65535))<<16));
                }
            }
            std::ranges::reverse(tail);
            result[i]=std::move(patch);
        }
        return result;
    }
};
} // namespace bridge_layout

} // namespace SimulatorSandbox
