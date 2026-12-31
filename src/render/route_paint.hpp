#pragma once
#include "render/ramp_cuts.hpp"
#include "world/route_parallel.hpp"
#include <mutex>
#include "world/route_tile_curve.hpp"

namespace route_draw {
struct PaintInterval {
    size_t way;
    double first,last;
};

// A tile keeps its uncut curve strokes through changes in 3D coverage.
// Only local ways need a reverse index into the GPU records.
struct PaintPlan {
    struct Segment {size_t slot; unsigned offset; double first,last;};
    std::vector<std::vector<Segment>> segments;
    bridge_layout::RoadPaintWindow uncut{};
    bridge_layout::RoadPaintWindow cover(std::span<const PaintInterval> runs) const {
        bridge_layout::RampCuts cuts;
        for(auto r:runs) for(auto s:segments.at(r.way)) {
            if(r.first>=s.last || r.last<=s.first) continue;
            const auto param=[&](double t){return float(std::clamp((t-s.first)/(s.last-s.first),0.,1.));};
            cuts.interval(s.slot,s.offset,param(r.first),param(r.last));
        }
        world::MapWindow sources{};
        for(size_t i=0;i<uncut.size();++i) if(uncut[i]) sources[i]=uncut[i]->source;
        bool complete=false;
        auto result=cuts.finish(sources,&complete);
        if(!complete) throw std::length_error("Route paint interval capacity");
        for(size_t i=0;i<uncut.size();++i) if(!result[i]) result[i]=uncut[i];
        return result;
    }
};

inline PaintPlan routePaint(const world::MapWindow& maps,const world::routes::Network& local,
        const world::routes::Network& outer,std::span<const std::vector<world::routes::PlanSample>> plans,world::routes::XY initial={},world::routes::RouteFocus* focus=nullptr,std::stop_token cancel={}) {
    using namespace world::routes;
    using Tile=world::MapTile;
    using Routes=world::mvt::Routes;
    using Paint=bridge_layout::RoadPaint;
    constexpr int scale=1<<(elevationZoom-generalZoom);
    constexpr int cells=Tile::bins/scale;
    struct Owner {
        std::array<unsigned char,scale*scale> modes{};
        std::vector<size_t> ways;
    };
    PaintPlan result;
    result.segments.resize(local.ways.size());
    std::map<world::TileKey,Owner> owners;
    for(auto network:{&local,&outer}) for(const auto& c:network->coverage) {
        const int x=c.area.x,y=c.area.y;
        auto& modes=owners[{generalZoom,x/scale,y/scale}].modes;
        modes[(y%scale)*scale+x%scale]|=c.mode==Mode::rail?2:1;
    }
    const auto attributes=[&](size_t w)->const Attributes& {
        return w<local.ways.size()?local.ways[w].attributes:outer.ways[w-local.ways.size()].attributes;
    };
    for(size_t w=0;w<plans.size();++w) {
        if(plans[w].size()<2) continue;
        auto [lo,hi]=std::ranges::minmax(plans[w],{},[](auto& p){return p.mercator.x;});
        auto [top,bottom]=std::ranges::minmax(plans[w],{},[](auto& p){return p.mercator.y;});
        for(auto& [key,owner]:owners) {
            // Include buffered strokes on both sides of each tile seam.
            if(lo.mercator.x/scale>key.x+1.5 || hi.mercator.x/scale<key.x-.5 ||
               top.mercator.y/scale>key.y+1.5 || bottom.mercator.y/scale<key.y-.5) continue;
            owner.ways.push_back(w);
        }
    }
    struct Output {
        std::vector<std::pair<size_t,PaintPlan::Segment>> segments;
    };
    std::vector<decltype(owners)::const_iterator> tiles;
    for(auto it=owners.begin();it!=owners.end();++it) tiles.push_back(it);
    std::vector<Output> results(tiles.size());
    std::mutex publish;
    std::array<size_t,std::tuple_size_v<bridge_layout::RoadPaintWindow>> published{};
    world::routes::parallelRoutes(tiles.size(),[&](size_t i,XY camera) {
        const auto key=tiles[i]->first;
        return tileDistance(camera.x,camera.y,key.x*scale,key.y*scale,scale);
    },[&](size_t index) {
        const auto& [key,owner]=*tiles[index];
        const auto slot=Tile::slot(key);
        const auto& original=maps[slot];
        if(original && original->key!=key) return;
        auto tile=std::make_shared<Tile>();
        tile->key=key;
        auto& data=tile->transport;
        Routes routes(key);
        int budget=8'000'000;
        for(auto w:owner.ways) {
            const auto& a=attributes(w);
            const auto& samples=plans[w];
            const auto path=tilePath(key,samples);
            const bool rail=a.mode==Mode::rail;
            const int width=int(std::clamp(std::round(Settings{}.profile(a).width),1.,255.));
            const bool soft=a.surface=="unpaved" || a.surface=="gravel" || a.surface=="dirt" ||
                a.surface=="ground" || a.surface=="grass" || a.surface=="sand" ||
                (a.surface.empty() && a.kind=="track");
            std::vector<unsigned> offsets(path.size()-1);
            routes.add(*tile,path,width,rail,a.bridge,budget,0,{.unpaved=!rail && soft},a.layer,{},offsets);
            if(w<local.ways.size()) for(size_t i=0;i<offsets.size();++i) if(offsets[i])
                results[index].segments.push_back({w,{size_t(slot),offsets[i],samples[i].parameter,samples[i+1].parameter}});
        }
        data.resize(Routes::header);
        data[Routes::header-2]=std::bit_cast<unsigned>(routes.metersPerPixel);
        data.insert(data.end(),routes.segments.begin(),routes.segments.end());
        if(original && !original->cover.empty()) tile->cover=original->cover;
        routes.findLevelCrossings(*tile);
        // Copy only records still needed from the original atlas. Keeping
        // a second full set of street records can overflow dense slots.
        std::map<unsigned,unsigned> relocated;
        for(int bin=0;bin<Tile::bins*Tile::bins;++bin) {
            const auto mode=owner.modes[(bin/Tile::bins/cells)*scale+(bin%Tile::bins)/cells];
            auto& list=routes.index[bin];
            std::erase_if(list,[&](unsigned k){return !(mode&(data[k+2]&256?2:1));});
            if(original && !original->transport.empty()) {
                const auto& old=original->transport;
                const auto range=old[bin];
                for(unsigned j=0;j<(range&255);++j) {
                    const auto k=old[(range>>8)+j],flags=old[k+2];
                    const bool air=flags&(Routes::taxi|Routes::runway);
                    if(!air && (mode&(flags&256?2:1))) continue;
                    auto [it,added]=relocated.emplace(k,unsigned(data.size()));
                    if(added) data.insert(data.end(),old.begin()+k,old.begin()+k+(air?7:3));
                    list.push_back(it->second);
                }
            }
            if(list.size()>255) throw std::length_error("Route paint bin capacity");
            data[bin]=list.empty()?0u:(unsigned(data.size())<<8)|unsigned(list.size());
            data.insert(data.end(),list.begin(),list.end());
        }
        if(original && !original->transport.empty()) {
            const auto& old=original->transport;
            if(auto start=old[Routes::header-1]) {
                data[Routes::header-1]=unsigned(data.size());
                data.insert(data.end(),old.begin()+start,old.end());
            }
        }
        if(data.size()>Paint::capacity) throw std::length_error("Route paint slot capacity");
        std::vector<unsigned char>().swap(tile->cover);
        decltype(tile->levelCrossings){}.swap(tile->levelCrossings);
        decltype(tile->routeLayers){}.swap(tile->routeLayers);
        auto paint=std::make_shared<Paint>();
        paint->source=std::move(tile);
        // A wrapped atlas slot can have multiple source keys. Resolve
        // ownership by source order regardless of which tile finishes first.
        std::lock_guard lock(publish);
        if(index+1>published[slot]) {
            published[slot]=index+1;
            result.uncut[slot]=std::move(paint);
        }
    },{initial,focus,cancel,true,[&](size_t i) {
        const auto key=tiles[i]->first;
        return XY{(key.x+.5)*scale,(key.y+.5)*scale};
    }});
    for(auto& output:results)
        for(auto& [way,segment]:output.segments) result.segments[way].push_back(segment);
    return result;
}
}
