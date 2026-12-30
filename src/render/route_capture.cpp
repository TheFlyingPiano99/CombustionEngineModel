#include <raylib.h>
#include <chrono>
#include <new>
#include "render/route_capture.hpp"
#include "render/route_product.hpp"
#include "world/route_spans.hpp"
#include "world/route_window.hpp"

namespace route_inspection {
namespace {
constexpr double unit=test_stand::unitsPerMeter;
constexpr double range=90;
constexpr size_t cacheLimit=32u*1024*1024;
struct Options {
    BridgeSettings bridges;
    pavement::Refinement fill;
    bool operator==(const Options& rhs) const {
        return bridges.approach==rhs.bridges.approach && bridges.shortApproach==rhs.bridges.shortApproach &&
               bridges.maxApproachSlope==rhs.bridges.maxApproachSlope && fill.cornerRadius==rhs.fill.cornerRadius;
    }
};
Options settings() {
    Options out;
    auto& bridges=out.bridges;
    const auto positive=[](const char* name,double fallback) {
        const char* text=std::getenv(name);
        if(!text) return fallback;
        char* end=nullptr;
        const double value=std::strtod(text,&end);
        return end!=text && !*end && std::isfinite(value) && value>0 ? value : fallback;
    };
    bridges.approach=positive("ENGINE_ROUTE_BRIDGE_APPROACH_M",bridges.approach);
    bridges.shortApproach=positive("ENGINE_ROUTE_SHORT_BRIDGE_APPROACH_M",bridges.shortApproach);
    bridges.maxApproachSlope=positive("ENGINE_ROUTE_BRIDGE_MAX_SLOPE_PERCENT",100*bridges.maxApproachSlope)/100;
    auto& cfg=out.fill;
    if(const char* value=std::getenv("ENGINE_ROUTE_CORNER_RADIUS_M")) {
        char* end=nullptr;
        const double radius=std::strtod(value,&end);
        if(end!=value && !*end && radius>=0 && radius<=20) cfg.cornerRadius=radius;
    }
    return out;
}

struct Key {
    std::uint64_t frame=0,terrain=0,inputs=0;
    XY eye{};
    Options options;
    bool covers(const Key& other) const {
        return frame==other.frame && terrain==other.terrain && inputs==other.inputs &&
               options==other.options && Window{eye,range/3}.contains(other.eye);
    }
};
struct Request {
    Key key;
    world::LocalFrame frame;
    float terrainBase_m;
    std::vector<Input> inputs;
    std::vector<Area> areas;
    Limits limits;
    std::shared_ptr<const std::vector<EngineSceneVertex>> outer;
    std::shared_ptr<const void> native;
    std::span<const EngineSceneVertex> fine;
    std::span<const std::uint32_t> indices;
    std::stop_token cancel;
    world::MapWindow maps;
    size_t budget;
};
template<class T> size_t bytes(const std::vector<T>& data) {return data.capacity()*sizeof(T);}
size_t extra(const Way& way) {
    const auto& a=way.attributes;
    return bytes(way.points)+a.kind.capacity()+a.subclass.capacity()+a.surface.capacity()+
        a.access.capacity()+a.service.capacity();
}
size_t footprint(const Network& source) {
    size_t n=bytes(source.ways)+bytes(source.water)+bytes(source.coverage);
    for(const auto& way:source.ways) n+=extra(way);
    for(const auto& body:source.water) {
        n+=bytes(body.rings);
        for(const auto& ring:body.rings) n+=bytes(ring);
    }
    return n;
}
size_t footprint(const Snapshot& s) {
    const auto& d=s.drawing;
    size_t n=sizeof(s)+bytes(s.tested.sections)+bytes(s.tested.hits)+bytes(s.groups)+bytes(s.modes)+
        bytes(s.buried)+bytes(s.sharp)+bytes(s.rounded)+bytes(d.vertices)+bytes(d.indices)+bytes(d.first);
    for(const auto& g:s.groups) n+=bytes(g.hits);
    for(const auto& [cell,items]:d.cells) n+=sizeof(cell)+sizeof(items)+4*sizeof(void*)+bytes(items);
    if(s.product) {
        const auto& product=*s.product;
        const auto& roads=*product.traffic;
        const auto& body=product.structures;
        n+=sizeof(product)+bytes(product.connections.edges)+bytes(product.track.parts)+
           bytes(product.markings)+bytes(body.perimeter)+bytes(body.skin)+bytes(body.members.parts)+
           sizeof(roads)+bytes(roads.lanes)+bytes(roads.exits)+bytes(roads.cumulative)+bytes(roads.links);
        for(const auto& e:product.connections.edges) n+=bytes(e.exits);
        for(const auto& lane:roads.lanes) n+=bytes(lane.samples)+bytes(lane.along);
        for(const auto& row:roads.links) n+=bytes(row);
        for(const auto& row:roads.exits) n+=bytes(row);
        n+=roads.segments.cells.bucket_count()*2*sizeof(void*);
        for(const auto& [cell,items]:roads.segments.cells) n+=sizeof(cell)+sizeof(items)+4*sizeof(void*)+bytes(items);
        for(const auto& paint:product.coverage) if(paint) n+=sizeof(*paint)+bytes(paint->flags)+bytes(paint->tail);
    }
    return n;
}
// A single worker owns these entries. Frame changes invalidate all
// positions. Terrain changes retain vector data. A changed vector way
// misses its own lookup without invalidating the other curves.
struct Cache {
    Key key;
    XY terrainCentre{};
    std::shared_ptr<const Ground> terrain;
    size_t terrainBytes=0;
    std::shared_ptr<const Network> source;
    std::map<Way,Curve> curves;
    size_t retained=0;
    void dropTerrain() {
        terrain.reset();
        retained-=terrainBytes;
        terrainBytes=0;
    }
};
struct Completed {
    Cache cache;
    std::shared_ptr<Snapshot> snapshot=std::make_shared<Snapshot>();
    Statistics stats;
};

void generate(Request& request,Cache& previous,Completed& out) {
    namespace ri=route_inspection;
    const auto& result=out.snapshot;
    const auto& key=request.key;
    const auto& frame=request.frame;
    const auto eye=key.eye;
    const auto& bridges=key.options.bridges;
    const auto& cfg=key.options.fill;
    const auto terrainCancel=request.cancel;
    const auto terrainBase_m=request.terrainBase_m;
    auto& cache=out.cache;
    cache.key=key;
    result->reason="NO LOCAL ROUTES";
    if(request.inputs.empty() || terrainCancel.stop_requested()) return;
    const Window window{eye,range};
    // Keep an extra approach length of unchanged terrain around the
    // inspected area. Test actual outer, native and stitched faces.
    constexpr double margin=45,border=280+margin;
    const bool reusable=previous.key.frame==key.frame && previous.key.terrain==key.terrain;
    std::shared_ptr<const Network> network;
    if(previous.key.frame==key.frame && previous.key.inputs==key.inputs && previous.source) {
        network=std::move(previous.source);
        ++out.stats.sourceHits;
    } else {
        auto decoded=collect(request.areas,request.limits,request.inputs);
        // Keep only lightweight provenance here. The scene owns the DEM.
        for(auto& c:decoded.coverage) c.elevation.reset();
        network=std::make_shared<const Network>(std::move(decoded));
    }
    const auto& source=*network;
    if(source.ways.empty() || terrainCancel.stop_requested()) return;
    if(auto cost=footprint(source);cost<=request.budget) {
        cache.source=network;
        cache.retained+=cost;
    }
    const bool useIndex=reusable && previous.key.inputs==key.inputs && previous.terrain &&
                        Window{previous.terrainCentre,margin}.contains(eye);
    Corridor corridor;
    struct LocalWay {const Way* source;std::vector<XY> points;};
    std::vector<LocalWay> local;
    for(auto& way:source.ways) {
        if(terrainCancel.stop_requested()) return;
        std::vector<XY> points;
        for(auto p:way.points) points.push_back(localPoint(p,frame));
        double near=1e30;
        for(size_t i=1;i<points.size();++i) {
            XY a=points[i-1],b=points[i];
            double x=b.x-a.x,y=b.y-a.y;
            double t=std::clamp(((eye.x-a.x)*x+(eye.y-a.y)*y)/std::max(1e-14,x*x+y*y),0.,1.);
            near=std::min(near,std::hypot(a.x+x*t-eye.x,a.y+y*t-eye.y));
        }
        const double radius=Settings{}.profile(way.attributes).width*.5+Settings{}.departure+1;
        if(!useIndex && near<=std::sqrt(2.)*(range+margin)+radius) {
            const Window safe{eye,border-radius};
            for(size_t i=1;i<points.size();++i)
                if(!safe.contains(points[i-1]) || !safe.contains(points[i]))
                    corridor.add(points[i-1],points[i],radius);
        }
        if(near<=std::sqrt(2.)*range+radius) local.push_back({&way,std::move(points)});
    }
    std::shared_ptr<const Ground> ground;
    if(useIndex) {
        ground=std::move(previous.terrain);
        cache.terrainCentre=previous.terrainCentre;
        cache.terrainBytes=previous.terrainBytes;
        ++out.stats.groundHits;
    } else {
        previous.dropTerrain();
        auto index=std::make_shared<Ground>();
        TriangleView<EngineSceneVertex> view(*request.outer,request.fine,request.indices,unit);
        for(size_t i=0;i<view.count();++i) {
            if(i%1024==0 && terrainCancel.stop_requested()) return;
            auto a=view.vertex(i*3).position,b=view.vertex(i*3+1).position,c=view.vertex(i*3+2).position;
            const auto x=std::minmax({a.x,b.x,c.x}),y=std::minmax({a.y,b.y,c.y});
            if((x.first>(eye.x+border)*unit || x.second<(eye.x-border)*unit ||
                y.first>(eye.y+border)*unit || y.second<(eye.y-border)*unit) &&
               !corridor.overlaps(x.first/unit,y.first/unit,x.second/unit,y.second/unit)) continue;
            index->add(view.face(i));
        }
        cache.terrainCentre=eye;
        cache.terrainBytes=index->retainedBytes();
        ground=std::move(index);
    }
    const auto& terrain=*ground;
    cache.terrain=ground;
    cache.retained+=cache.terrainBytes;
    // Release the terrain lease before doing any expensive placement.
    request.outer.reset();
    request.native.reset();
    std::vector<WaterBody> water;
    for(auto& polygon:source.water) {
        auto& body=water.emplace_back();
        body.level=terrainBase_m;
        for(auto& ring:polygon.rings) {
            auto& out=body.rings.emplace_back();
            for(auto p:ring) out.push_back(localPoint(p,frame));
        }
    }
    std::vector<Crossing> prepared;
    for(auto& [input,points]:local) {
        if(terrainCancel.stop_requested()) return;
        const auto& way=*input;
        std::optional<Curve> curve;
        if(reusable) {
            auto it=previous.curves.find(way);
            if(it!=previous.curves.end()) {
                curve=std::move(it->second);
                ++out.stats.curveHits;
            }
        }
        if(!curve) {
            ++out.stats.curveBuilds;
            curve=fit(way.attributes,points,terrain);
            std::vector<Penetration> clips;
            if(!curve || !lift(*curve,terrain,clips)) {
                if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                    std::fprintf(stderr,"Incomplete curve %llu at %s, %zu points\n",
                        static_cast<unsigned long long>(way.attributes.id.value_or(0)),
                        curve?"terrain clearance":"terrain sampling",points.size());
                continue;
            }
        }
        const size_t cost=sizeof(Way)+sizeof(Curve)+4*sizeof(void*)+2*extra(way)+bytes(curve->stations);
        if(cache.retained-cache.terrainBytes+cost<=request.budget && cache.curves.try_emplace(way,*curve).second)
            cache.retained+=cost;
        auto intervals=spans(*curve,water,{},bridges);
        // Elevate complete spans and their dry approaches before cutting
        // either to the worker window. Keep the original frame at each cut.
        prepared.push_back(plan(std::move(*curve),intervals,bridges));
    }
    if(prepared.empty() || terrainCancel.stop_requested()) return;
    if(!elevate(prepared,terrain,bridges)) {result->reason="BRIDGE CLEARANCE";return;}
    std::vector<Curve> curves;
    for(auto& crossing:prepared) {
        for(auto& run:window.runs(crossing.curve)) {
            curves.push_back(std::move(run));
        }
    }
    if(curves.empty()) return;
    for(const auto& curve:curves) result->modes.push_back(curve.source.mode);
    auto surface=pavement::buildPrepared(curves,terrain,cfg,5,terrainCancel);
    if(terrainCancel.stop_requested()) return;
    result->tested=std::move(surface.network.tested);
    result->groups=group(result->tested,true);
    // Sample the matching terrain triangles once on the worker. A bridge
    // can have all eight corners exposed, including its bottom edges.
    for(auto& section:result->tested.sections) {
        std::uint8_t mask=0;
        for(int i=0;i<8;++i) {
            const auto p=section.corners[i];
            const auto solid=terrain.sample(p.xy());
            if(solid && solid->point.z>p.z) mask|=1u<<i;
        }
        result->buried.push_back(mask);
    }
    // Keep an already validated outline inspectable when a later stage
    // cannot produce the mesh. Never draw a previous attempt's sheets.
    for(auto view:{ri::View::sharp,ri::View::rounded}) {
        auto lines=ri::capture(surface.sheets,surface.network.resolved,view);
        if(lines) (view==ri::View::sharp?result->sharp:result->rounded)=std::move(*lines);
    }
    if(surface.network.failure) {
        const auto& failure=*surface.network.failure;
        result->reason=failure.reason;
        if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) {
            std::fprintf(stderr,"Failure at %.3f %.3f %.4f, source %llu\n",
                failure.position.x,failure.position.y,failure.position.z,
                static_cast<unsigned long long>(failure.source.value_or(0)));
            for(const auto& g:result->groups) if(g.a==g.b) {
                const auto& h=result->tested.hits[g.closest];
                std::fprintf(stderr,"Self %zu stations %.8f %.8f gap %.8f m dot %.8f sections %zu %zu hits %zu\n",
                    g.a,h.onA.distance,h.onB.distance,length(h.onA.position-h.onB.position),
                    dot(h.onA.tangent,h.onB.tangent),h.a,h.b,g.hits.size());
            }
        }
        return;
    }
    auto draw=route_draw::Drawing<EngineSceneVertex>::pack(surface.meshes,unit);
    if(!draw) {result->reason="DRAW PRECISION";return;}
    result->drawing=std::move(*draw);
    result->product=route_draw::prepare(result->drawing,surface,terrain,water,bridges,frame,
                                        request.maps,terrainCancel,result->productFailure);
    result->reason.clear();
}


}
struct Worker {
    bool streaming=false;
    std::function<void(std::stop_token)> admission;
    size_t budget=cacheLimit;
    Options options=settings();
    Key published{},pending{};
    Statistics stats{};
    std::shared_ptr<const Snapshot> current;
    Cache cache;
    std::stop_source stop{std::nostopstate};
    std::future<Completed> job;
    std::chrono::steady_clock::time_point retryAt{};
    void trim(bool inspecting) {
        if(cache.retained>budget) {
            cache={};
            ++stats.evictions;
        }
        if(!inspecting && !streaming && current && stats.activeBytes>budget-cache.retained) {
            current.reset();
            stats.activeBytes=0;
            ++stats.evictions;
        }
        stats.cacheBytes=cache.retained;
        if(current && stats.activeBytes<=budget-cache.retained) stats.cacheBytes+=stats.activeBytes;
    }
    ~Worker() {stop.request_stop();}
};
}

void EngineScene::enableRouteStreaming(std::function<void(std::stop_token)> admission) {
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    routeWorker->streaming=true;
    routeWorker->admission=std::move(admission);
}

void EngineScene::setRouteCacheBudget(std::size_t bytes) {
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    routeWorker->budget=std::min(bytes,route_inspection::cacheLimit);
    routeWorker->trim(inspectNetwork);
}

void EngineScene::inspectRoutes(bool enabled) {
    if(enabled==inspectNetwork) return;
    inspectNetwork=enabled;
    if(!routeWorker) return;
    if(enabled) {
        routeWorker->options=route_inspection::settings();
        if(routeSnapshot()) ++routeWorker->stats.reused;
    } else routeWorker->trim(false);
}

route_inspection::Statistics EngineScene::routeStatistics() const {
    return routeWorker?routeWorker->stats:route_inspection::Statistics{};
}

const route_inspection::Snapshot* EngineScene::routeSnapshot() const {
    return inspectNetwork?routeCandidate().get():nullptr;
}

std::shared_ptr<const route_inspection::Snapshot> EngineScene::routeCandidate() const {
    if(!routeWorker || !routeWorker->current) return {};
    constexpr double scale=test_stand::unitsPerMeter;
    const route_inspection::Key key{terrainEpoch,terrainGeneration,routeInputRevision,
                                    {observer.x/scale,observer.y/scale},routeWorker->options};
    return routeWorker->published.covers(key)?routeWorker->current:nullptr;
}

void EngineScene::updateRoutes() try {
    namespace ri=route_inspection;
    if(!routeWorker) routeWorker=std::make_shared<ri::Worker>();
    auto& w=*routeWorker;
    constexpr double scale=test_stand::unitsPerMeter;
    const ri::Key key{terrainEpoch,terrainGeneration,routeInputRevision,
                      {observer.x/scale,observer.y/scale},w.options};
    if(w.job.valid()) {
        if(!w.pending.covers(key)) w.stop.request_stop();
        if(w.job.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
        w.stats.pending=false;
        auto done=w.job.get();
        w.retryAt={};
        if(!w.stop.stop_requested() && w.pending.covers(key)) {
            w.stats.curveHits+=done.stats.curveHits;
            w.stats.curveBuilds+=done.stats.curveBuilds;
            w.stats.sourceHits+=done.stats.sourceHits;
            w.stats.groundHits+=done.stats.groundHits;
            w.stats.evictions+=done.stats.evictions;
            w.stats.activeBytes=done.stats.activeBytes;
            w.current=std::move(done.snapshot);
            w.cache=std::move(done.cache);
            w.published=w.pending;
            w.trim(inspectNetwork);
            ++w.stats.completed;
        } else {
            ++w.stats.cancelled;
            w.stats.cacheBytes=0;
        }
    }
    if((!inspectNetwork && !w.streaming) || routeCandidate() || !terrainBack || terrainVertices().empty() ||
       terrainMeshDirty || (terrainWork.valid() && terrainBack->terrainJob==TerrainJob::full)) return;
    const bool recovering=w.retryAt!=std::chrono::steady_clock::time_point{};
    if(recovering && std::chrono::steady_clock::now()<w.retryAt) return;

    w.pending=key;
    w.stop=std::stop_source{};
    ri::Request request{key,terrainFrame(),terrainBase_m,{}, {}, {},terrainStorage,nativeTerrain,
                        nativeVertices(),terrainIndices(),w.stop.get_token(),sourceMaps,recovering?0:w.budget};
    if(terrainCenter && terrainLod==0 && terrainCenter->zoom==world::routes::elevationZoom) {
        for(auto window:{&sourceMaps,&buildingWindow}) for(const auto& map:*window) {
            if(!map || !map->routeBytes) continue;
            request.inputs.push_back({map->key,map->routeBytes,routeInputRevision});
            request.limits=map->routeLimits;
        }
        for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x) {
            auto tile=*terrainCenter;
            tile.x=(tile.x+x+world::tileSide(tile.zoom))%world::tileSide(tile.zoom);
            tile.y+=y;
            auto found=terrainTiles.find(tile);
            request.areas.push_back({tile,found==terrainTiles.end()?nullptr:found->second});
        }
    }
    // One in-flight placement job, independent of terrain and the frame
    // loop. No references to the live scene cross the thread boundary.
    w.job=std::async(std::launch::async,[input=std::move(request),previous=std::move(w.cache),
                                         retired=std::move(w.current),admit=w.admission]() mutable {
        retired.reset();
        ri::Completed done;
        if(admit) admit(input.cancel);
        ri::generate(input,previous,done);
        done.stats.activeBytes=ri::footprint(*done.snapshot);
        if(done.cache.terrain && done.cache.retained+done.stats.activeBytes>input.budget) {
            done.cache.dropTerrain();
            ++done.stats.evictions;
        }
        return done;
    });
    w.stats.activeBytes=0;
    ++w.stats.submitted;
    w.stats.pending=true;
} catch(const std::bad_alloc&) {
    // A transient allocation failure says nothing about the geometry.
    // Release cached inputs and let a later frame submit the latest view
    // without retaining copies. Never cache failure as a completed area.
    if(!routeWorker) return;
    auto& w=*routeWorker;
    w.stats.pending=false;
    w.cache={};
    w.stats.cacheBytes=0;
    if(!w.current) w.stats.activeBytes=0;
    ++w.stats.evictions;
    w.retryAt=std::chrono::steady_clock::now()+std::chrono::seconds(1);
} catch(const std::exception& e) {
    if(!routeWorker) return;
    auto& w=*routeWorker;
    w.stats.pending=false;
    w.published=w.pending;
    auto result=std::make_shared<route_inspection::Snapshot>();
    result->reason="ROUTE WORKER FAILED";
    w.current=std::move(result);
    std::fprintf(stderr,"Route generation failed: %s\n",e.what());
}
