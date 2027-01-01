#pragma once
#include <algorithm>
#include <chrono>
#include "world/route_sources.hpp"
#include <optional>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <map>
#include <array>
#include <set>
#include <stop_token>
#include <future>
#include <thread>
#include <vector>
#include <cmath>

namespace SimulatorSandbox {

namespace world::routes {
inline constexpr unsigned routeLanes() { return 3; }
inline constexpr double uploadRadius=750;
inline constexpr int geometryTileMetres=100;
inline constexpr int collisionBucketMetres=25;
inline XY geometryTileCentre(XY p) {
    return {geometryTileMetres*(std::floor(p.x/geometryTileMetres)+.5),
            geometryTileMetres*(std::floor(p.y/geometryTileMetres)+.5)};
}

// Each job writes a separate slot. Join all helpers before publishing
// the ordered result, including when a job throws.
inline double tileDistance(double x,double y,double left,double bottom,double side) {
    const double dx=std::max({left-x,0.,x-left-side});
    const double dy=std::max({bottom-y,0.,y-bottom-side});
    return dx*dx+dy*dy;
}
enum class TileState : unsigned char { finished,waiting,processing,blocked,omitted };
struct PendingTiles {
    std::vector<std::vector<XY>> tiles;
    std::vector<std::atomic<TileState>> state;
    std::stop_token cancel;
    explicit PendingTiles(size_t count):tiles(count),state(count) {
        for(auto& item:state) item=TileState::waiting;
    }
    // A tile may contain several ways or sheets. Show active work first,
    // and mark it complete only when all participating jobs have finished.
    std::map<XY,TileState> preview(bool keepFootprint=false) const {
        std::map<XY,TileState> result;
        const bool cancelled=cancel.stop_requested();
        if(cancelled && !keepFootprint) return result;
        for(size_t i=0;i<tiles.size();++i) {
            auto status=state[i].load();
            if(status==TileState::omitted) continue;
            if(cancelled && status==TileState::processing) status=TileState::waiting;
            for(auto p:tiles[i]) {
                auto& slot=result[p];
                slot=std::max(slot,status);
            }
        }
        return result;
    }
};
// Source and paint work use projected coordinates (south-positive Y).
// Geometry and scene work use metres in the east/north tangent frame.
inline constexpr int curveTileSide=1<<(elevationZoom-generalZoom-1);
struct DispatchView {
    XY eye{},forward{};
    double cosine=0,metresPerUnit=1;
    bool operator==(const DispatchView&) const = default;
    bool visible(XY centre,double radius) const {
        const double x=centre.x-eye.x,y=centre.y-eye.y;
        const double along=x*forward.x+y*forward.y;
        const double across=std::abs(x*forward.y-y*forward.x);
        const double guard=radius*std::hypot(forward.x,forward.y);
        return along>=-guard && across*cosine-along*std::sqrt(std::max(0.,1-cosine*cosine))<=guard;
    }
};
struct RouteFocus {
    std::atomic<std::shared_ptr<PendingTiles>> paint,geometry;
    std::mutex mutex;
    // A batch can end and be replaced between two display frames.
    std::array<std::set<XY>,2> completed,footprint;
    void publish(bool map,std::shared_ptr<PendingTiles> next) {
        std::lock_guard lock(mutex);
        auto previous=(map?paint:geometry).exchange(std::move(next));
        if(previous) {
            auto last=previous->preview(true);
            if(!last.empty()) footprint[map].clear();
            for(auto [point,state]:last) {
                footprint[map].insert(point);
                if(state==TileState::finished && !previous->cancel.stop_requested()) completed[map].insert(point);
            }
        }
    }
    std::map<XY,TileState> preview(bool map) {
        std::lock_guard lock(mutex);
        auto current=(map?paint:geometry).load();
        auto result=current?current->preview(true):std::map<XY,TileState>{};
        if(result.empty()) for(auto p:footprint[map]) result.emplace(p,TileState::waiting);
        auto centre=map?projected:local;
        std::erase_if(completed[map],[&](XY point){
            return std::max(std::abs(point.x-centre.x),std::abs(point.y-centre.y))>(map?32.:1800.);
        });
        for(auto point:completed[map]) {
            auto& state=result[point];
            if(state!=TileState::processing) state=TileState::finished;
        }
        return result;
    }
    XY local{},projected{},forward{};
    double cosine=0,projectedMetres=1;
    DispatchView view(bool map) {
        std::lock_guard lock(mutex);
        if(map) return {projected,{forward.x,-forward.y},cosine,projectedMetres};
        return {local,forward,cosine};
    }
    XY read(bool map) {
        std::lock_guard lock(mutex);
        return map?projected:local;
    }
};
struct RouteQueue {
    XY initial{};
    RouteFocus* focus=nullptr;
    std::stop_token cancel;
    bool map=false;
    std::function<XY(size_t)> tileCentre;
    std::function<std::vector<XY>(size_t)> footprint;
    std::function<bool(size_t,const DispatchView&)> visible;
};
struct RoutePriority {
    double distance;
    int tier=0;
    bool refresh=false;
    // Strict distance order for the nearest 100 m. Beyond that point
    // visibility may win only within the same 100 m distance band.
    double band=0;
    bool behind=false;
    RoutePriority inView(bool visible,double metresPerUnit=1) const {
        auto result=*this;
        result.band=std::floor(std::sqrt(distance)*metresPerUnit/geometryTileMetres);
        result.behind=result.band>0 && !visible;
        return result;
    }
    auto key() const { return std::tie(band,behind,distance,tier,refresh); }
    auto operator<=>(const RoutePriority& other) const { return key()<=>other.key(); }
    bool operator==(const RoutePriority& other) const { return key()==other.key(); }
};

// Caller holds the pool lock through selection and removal. No worker
// reserves a second job while processing the first.
template<class Item,class Rank>
std::optional<Item> takeNearest(std::vector<Item>& pool,Rank rank) {
    auto best=pool.end();
    std::optional<RoutePriority> score;
    for(auto it=pool.begin();it!=pool.end();++it) {
        const auto candidate=rank(*it);
        if(candidate && (!score || *candidate<*score || (*candidate==*score && *it<*best))) {
            best=it;
            score=candidate;
        }
    }
    if(!score) return {};
    auto item=*best;
    *best=pool.back();
    pool.pop_back();
    return item;
}

// All layers have the same maximum age for a pending set. A changed
// input invalidates it immediately. Never sleep to reach a refresh tick.
struct RouteBatch {
    using Clock=std::chrono::steady_clock;
    static constexpr auto interval=std::chrono::milliseconds(100);
    Clock::time_point next{};
    bool due(bool changed=false,Clock::time_point now=Clock::now()) {
        if(!changed && now<next) return false;
        next=now+interval;
        return true;
    }
};

class RouteScheduler {
    RouteBatch batch;
    std::vector<bool> claimed;
    RouteQueue queue;
    std::vector<size_t> pool;
    std::vector<std::optional<RoutePriority>> distances;
    std::shared_ptr<PendingTiles> labels;
    std::mutex dispatch;
    std::optional<DispatchView> view;
public:
    RouteScheduler(size_t count,RouteQueue input):claimed(count),queue(input),pool(count),distances(count) {
        for(size_t i=0;i<count;++i) pool[i]=i;
        if(queue.focus && (queue.tileCentre || queue.footprint)) {
            labels=std::make_shared<PendingTiles>(count);
            labels->cancel=queue.cancel;
            for(size_t i=0;i<count;++i) {
                if(queue.footprint) labels->tiles[i]=queue.footprint(i);
                else labels->tiles[i].push_back(queue.tileCentre(i));
            }
            queue.focus->publish(queue.map,labels);
        }
    }
    template<class Rank>
    std::optional<size_t> claim(Rank rank) {
        std::lock_guard lock(dispatch);
        if(queue.cancel.stop_requested()) return {};
        const auto current=queue.focus?queue.focus->view(queue.map):DispatchView{queue.initial};
        if(batch.due(!view || *view!=current)) {
            view=current;
            pool.clear();
            for(size_t i=0;i<claimed.size();++i) {
                if(claimed[i]) continue;
                if(queue.cancel.stop_requested()) return {};
                distances[i]=rank(i,current.eye);
                if(distances[i] && (queue.visible || labels)) {
                    const double side=queue.map ? curveTileSide : geometryTileMetres;
                    const bool visible=queue.visible ? queue.visible(i,current) :
                        std::ranges::any_of(labels->tiles[i],[&](XY p){return current.visible(p,.707107*side);});
                    distances[i]=distances[i]->inView(visible,current.metresPerUnit);
                }
                if(labels) labels->state[i]=distances[i]?TileState::waiting:TileState::omitted;
                if(distances[i]) pool.push_back(i);
            }
        }
        auto item=takeNearest(pool,[&](size_t i){return distances[i];});
        if(queue.cancel.stop_requested()) return {};
        if(item) {
            claimed[*item]=true;
            if(labels) labels->state[*item]=TileState::processing;
        }
        return item;
    }
    void finish(size_t index) {
        if(labels) labels->state[index]=TileState::finished;
    }
};

template<class Distance,class Work>
void parallelRoutes(size_t count,Distance distance,Work work,RouteQueue queue={}) {
    RouteScheduler pending(count,queue);
    auto rank=[&](size_t i,XY eye)->std::optional<RoutePriority> {
        return RoutePriority{distance(i,eye)};
    };
    auto run=[&] {
        while(auto index=pending.claim(rank)) {
            work(*index);
            pending.finish(*index);
        }
    };
    std::future<void> helpers[routeLanes()];
    for(unsigned i=0;i<routeLanes() && i<count;++i)
        helpers[i]=std::async(std::launch::async,run);
    for(auto& helper:helpers) if(helper.valid()) helper.get();
}
}

} // namespace SimulatorSandbox
