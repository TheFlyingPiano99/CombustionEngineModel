#include <raylib.h>
#include <chrono>
#include <new>
#include "render/route_capture.hpp"
#include "render/route_publication.hpp"
#include "world/route_spans.hpp"
#include "world/route_window.hpp"

namespace route_inspection {
namespace {
constexpr double unit=test_stand::unitsPerMeter;
constexpr double range=90;
constexpr size_t cacheLimit=32u*1024*1024;
Parameters settings() {
    Parameters out;
    const auto positive=[](const char* name,double fallback) {
        const char* text=std::getenv(name);
        if(!text) return fallback;
        char* end=nullptr;
        const double value=std::strtod(text,&end);
        return end!=text && !*end && std::isfinite(value) && value>0 ? value : fallback;
    };
    out.longRun=positive("ENGINE_ROUTE_BRIDGE_APPROACH_M",out.longRun);
    out.shortRun=positive("ENGINE_ROUTE_SHORT_BRIDGE_APPROACH_M",out.shortRun);
    out.roadSlope=out.railSlope=positive("ENGINE_ROUTE_BRIDGE_MAX_SLOPE_PERCENT",out.roadSlope);
    if(const char* value=std::getenv("ENGINE_ROUTE_CORNER_RADIUS_M")) {
        char* end=nullptr;
        const double radius=std::strtod(value,&end);
        if(end!=value && !*end && radius>=0 && radius<=20) out.corner=radius;
    }
    return out;
}

struct Key {
    std::uint64_t frame=0,terrain=0,inputs=0;
    XY eye{};
    Parameters options;
    Versions versions{};
    bool sameArea(const Key& other) const {
        return frame==other.frame && terrain==other.terrain && inputs==other.inputs &&
               Window{eye,range/3}.contains(other.eye);
    }
    bool covers(const Key& other) const {
        return sameArea(other) && options==other.options && versions==other.versions;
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
        bytes(s.buried)+bytes(s.details)+bytes(s.sharp)+bytes(s.rounded)+bytes(d.vertices)+bytes(d.indices)+bytes(d.first);
    for(const auto& g:s.groups) n+=bytes(g.hits);
    for(const auto& [cell,items]:d.cells) n+=sizeof(cell)+sizeof(items)+4*sizeof(void*)+bytes(items);
    if(s.product) {
        const auto& product=*s.product;
        const auto& roads=*product.traffic;
        const auto& body=product.structures;
        n+=sizeof(product)+sizeof(Graph)+bytes(product.connections->edges)+bytes(product.track.parts)+
           bytes(product.markings)+bytes(body.perimeter)+bytes(body.skin)+bytes(body.members.parts)+
           sizeof(roads)+bytes(roads.lanes)+bytes(roads.exits)+bytes(roads.cumulative)+bytes(roads.links);
        for(const auto& e:product.connections->edges) n+=bytes(e.exits);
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
struct ProfileGroup {size_t size;};
struct WayStages {
    std::shared_ptr<const ProfileGroup> group;
    std::shared_ptr<const Curve> trace,banked,cleared,elevated;
    std::shared_ptr<const Clearance> measured;
    std::shared_ptr<const std::vector<Span>> evidence;
    size_t retainedBytes(const Way& way) const {
        size_t n=sizeof(Way)+sizeof(*this)+sizeof(ProfileGroup)+6*sizeof(void*)+extra(way);
        for(const auto& c:{trace,banked,cleared,elevated}) if(c)
            n+=sizeof(Curve)+bytes(c->stations)+extra(way)-bytes(way.points)+2*sizeof(void*);
        return n+sizeof(Clearance)+bytes(measured->clips)+sizeof(*evidence)+bytes(*evidence)+4*sizeof(void*);
    }
};

// A deck can only tie to an original source knot on another way, and a
// dry approach can only continue from a coincident endpoint. Partition
// by these dependencies before computing joint profiles. Preserve source
// order inside every group so the cold and incremental solves agree.
struct Alignment {const Way* way;WayStages stages;};
std::map<size_t,std::vector<WayStages*>> profileGroups(std::span<Alignment> paths) {
    std::vector<size_t> parent;
    std::map<std::pair<Mode,XY>,size_t> ends;
    for(size_t i=0;i<paths.size();++i) {
        const auto& c=*paths[i].stages.cleared;
        parent.push_back(i);
        ends.emplace(std::pair{c.source.mode,c.stations.front().position.xy()},i);
        ends.emplace(std::pair{c.source.mode,c.stations.back().position.xy()},i);
    }
    const auto root=[&](size_t i) {
        while(parent[i]!=i) {parent[i]=parent[parent[i]];i=parent[i];}
        return i;
    };
    for(size_t i=0;i<paths.size();++i) {
        const auto& c=*paths[i].stages.cleared;
        for(const auto& station:c.stations) {
            if(station.sourceParameter!=std::floor(station.sourceParameter)) continue;
            const auto found=ends.find({c.source.mode,station.position.xy()});
            if(found!=ends.end()) parent[root(i)]=root(found->second);
        }
    }
    std::map<size_t,std::vector<WayStages*>> groups;
    for(size_t i=0;i<paths.size();++i) groups[root(i)].push_back(&paths[i].stages);
    return groups;
}

struct Cache {
    Key key;
    XY terrainCentre{};
    std::shared_ptr<const Ground> terrain;
    size_t terrainBytes=0;
    std::shared_ptr<const Network> source;
    std::map<Way,WayStages> curves;
    std::shared_ptr<const std::vector<WaterBody>> water;
    size_t profileCount=0;
    pavement::SurfaceStages surface;
    std::weak_ptr<const Snapshot> snapshot;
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

// Expand non-contact geometry only on the placement thread. Keep it
// separate from the fill used by tyre queries and the F8 triangle view.
void packDetails(Snapshot& snapshot) {
    using namespace route_draw;
    auto& out=snapshot.details;
    const auto& product=*snapshot.product;
    const auto& body=product.structures;
    out.reserve(3*(product.markings.size()+body.skin.size())+
                36*(product.track.parts.size()+body.members.parts.size()));
    const auto face=[&](Vec a,Vec b,Vec c,Vector4 colour) {
        const auto n=world::routes::unit(cross(b-a,c-a));
        for(auto p:{a,b,c}) out.push_back({{float(p.x*unit),float(p.y*unit),float(p.z*unit)},
                                          {float(n.x),float(n.y),float(n.z)},colour});
    };
    const auto material=[](Kind kind)->Vector4 {
        switch(kind) {
        case Kind::timber: return {.28f,.19f,.12f,0};
        case Kind::steel: return {.57f,.56f,.54f,-.85f};
        case Kind::web: return {.35f,.24f,.18f,-.35f};
        case Kind::guard: return {.63f,.65f,.67f,-.55f};
        case Kind::girder: return {.26f,.29f,.31f,-.35f};
        default: return {.48f,.46f,.43f,-3.25f};
        }
    };
    for(const auto& [kind,f]:body.skin) face(f[0],f[1],f[2],material(kind));
    for(auto parts:{&product.track.parts,&body.members.parts}) for(const auto& part:*parts) {
        const auto quad=[&](Vec a,Vec b,Vec c,Vec d) {
            face(a,b,c,material(part.kind));
            face(a,c,d,material(part.kind));
        };
        const auto& t=part.top;
        const auto& b=part.bottom;
        quad(t[0],t[1],t[2],t[3]);
        quad(b[3],b[2],b[1],b[0]);
        for(int i=0;i<4;++i) {
            const int j=(i+1)%4;
            quad(t[i],b[i],b[j],t[j]);
        }
    }
    for(const auto& mark:product.markings) {
        const auto& f=mark.triangle;
        face(f[0],f[1],f[2],{.94f,.83f,.56f,-3.5625f});
    }
}

// All inputs through step 8 belong to the same local window. A change
// downstream of elevation can skip projection and profile grouping too.
bool sameProfiles(const Parameters& a,const Parameters& b) {
    return a.roadBank==b.roadBank && a.railBank==b.railBank && a.lift==b.lift &&
        a.roadSlope==b.roadSlope && a.railSlope==b.railSlope &&
        a.shortRun==b.shortRun && a.longRun==b.longRun;
}

std::shared_ptr<const pavement::Alignments> prepareArea(Request& request,const Cache& previous,
                                                        Completed& out,const BridgeSettings& bridges) {
    const auto& result=out.snapshot;
    const auto& key=request.key;
    const auto& frame=request.frame;
    const auto eye=key.eye;
    const auto& p=key.options;
    result->parameters=p;
    const auto& prior=previous.key.options;
    const StageChanges changes{previous.key.versions,key.versions,out.stats.stages};
    const auto terrainCancel=request.cancel;
    const auto terrainBase_m=request.terrainBase_m;
    auto& cache=out.cache;
    cache.key=key;
    result->reason="NO LOCAL ROUTES";
    if(terrainCancel.stop_requested()) return {};
    if(request.inputs.empty()) {result->emptyWindow=true;return {};}
    if(previous.key.sameArea(key) && previous.key.eye==eye && previous.surface.elevated &&
       previous.terrain && previous.source && previous.water && sameProfiles(p,prior) &&
       !changes.changed(Stage::source,Stage::profile)) {
        request.outer.reset();
        request.native.reset();
        cache=previous;
        cache.key=key;
        cache.retained-=cache.surface.retainedBytes();
        cache.surface={};
        ++out.stats.groundHits;
        ++out.stats.sourceHits;
        out.stats.curveHits=previous.curves.size();
        changes.record(Stage::source,Stage::terrain,true);
        for(size_t i=0;i<previous.curves.size();++i) changes.record(Stage::trace,Stage::evidence,true);
        for(size_t i=0;i<previous.profileCount;++i) changes.record(Stage::profile,true);
        return previous.surface.elevated;
    }
    const Window window{eye,range};
    // Keep an extra approach length of unchanged terrain around the
    // inspected area. Test actual outer, native and stitched faces.
    constexpr double margin=45,border=280+margin;
    const bool reusable=previous.key.frame==key.frame && previous.key.terrain==key.terrain &&
                        !changes.changed(Stage::terrain,Stage::terrain);
    std::shared_ptr<const Network> network;
    if(previous.key.frame==key.frame && previous.key.inputs==key.inputs && previous.source &&
       !changes.changed(Stage::source,Stage::source)) {
        network=previous.source;
        ++out.stats.sourceHits;
    } else {
        auto decoded=collect(request.areas,request.limits,request.inputs);
        // Keep only lightweight provenance here. The scene owns the DEM.
        for(auto& c:decoded.coverage) c.elevation.reset();
        network=std::make_shared<const Network>(std::move(decoded));
    }
    changes.record(Stage::source,bool(out.stats.sourceHits));
    const auto& source=*network;
    if(terrainCancel.stop_requested()) return {};
    if(source.ways.empty()) {result->emptyWindow=true;return {};}
    if(auto cost=footprint(source);cost<=request.budget) {
        cache.source=network;
        cache.retained+=cost;
    }
    const bool useIndex=reusable && network==previous.source && previous.terrain &&
                        Window{previous.terrainCentre,margin}.contains(eye);
    Corridor corridor;
    struct LocalWay {const Way* source;std::vector<XY> points;};
    std::vector<LocalWay> local;
    for(auto& way:source.ways) {
        if(terrainCancel.stop_requested()) return {};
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
    changes.record(Stage::terrain,useIndex);
    if(useIndex) {
        ground=previous.terrain;
        cache.terrainCentre=previous.terrainCentre;
        cache.terrainBytes=previous.terrainBytes;
        ++out.stats.groundHits;
    } else {
        auto index=std::make_shared<Ground>();
        TriangleView<EngineSceneVertex> view(*request.outer,request.fine,request.indices,unit);
        for(size_t i=0;i<view.count();++i) {
            if(i%1024==0 && terrainCancel.stop_requested()) return {};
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
    cache.retained+=bytes(water);
    for(const auto& body:water) {
        cache.retained+=bytes(body.rings);
        for(const auto& ring:body.rings) cache.retained+=bytes(ring);
    }
    cache.water=std::make_shared<const std::vector<WaterBody>>(std::move(water));
    // Steps 4-8. Each way owns its trace and measured ribbon. Only deck
    // ties and approach extensions require neighbouring ways of its mode.
    const bool sameWater=previous.source && (network==previous.source || previous.source->water==source.water);
    std::vector<Alignment> paths;
    const bool sameWindow=previous.key.sameArea(key) && previous.key.eye==eye;
    for(const auto& [input,points]:local) {
        if(terrainCancel.stop_requested()) return {};
        const auto& way=*input;
        const bool rail=way.attributes.mode==Mode::rail;
        const double bank=rail?p.railBank:p.roadBank;
        const auto found=previous.curves.find(way);
        WayStages saved;
        if(reusable && found!=previous.curves.end()) saved=found->second;
        WayStages next;
        if(!changes.changed(Stage::trace,Stage::trace)) next.trace=saved.trace;
        changes.record(Stage::trace,bool(next.trace));
        if(next.trace) ++out.stats.curveHits;
        else {
            ++out.stats.curveBuilds;
            auto trace=traceCurve(way.attributes,points,terrain);
            if(!trace) continue;
            next.trace=std::make_shared<const Curve>(std::move(*trace));
        }
        if(next.trace==saved.trace && bank==(rail?prior.railBank:prior.roadBank) &&
           !changes.changed(Stage::bank,Stage::bank)) next.banked=saved.banked;
        changes.record(Stage::bank,bool(next.banked));
        if(!next.banked) next.banked=std::make_shared<const Curve>(limitBank(*next.trace,bank/100));
        if(next.banked==saved.banked && !changes.changed(Stage::measure,Stage::measure))
            next.measured=saved.measured;
        changes.record(Stage::measure,bool(next.measured));
        if(!next.measured) next.measured=std::make_shared<const Clearance>(inspect(*next.banked,terrain));
        if(next.measured==saved.measured && p.lift==prior.lift && !changes.changed(Stage::lift,Stage::lift))
            next.cleared=saved.cleared;
        changes.record(Stage::lift,bool(next.cleared));
        if(!next.cleared) {
            auto curve=smoothLift(*next.banked,terrain,*next.measured,p.lift);
            if(!curve) continue;
            next.cleared=std::make_shared<const Curve>(std::move(*curve));
        }
        if(next.cleared==saved.cleared && sameWater &&
           !changes.changed(Stage::source,Stage::source) && !changes.changed(Stage::evidence,Stage::evidence))
            next.evidence=saved.evidence;
        changes.record(Stage::evidence,bool(next.evidence));
        if(!next.evidence)
            next.evidence=std::make_shared<const std::vector<Span>>(spans(*next.cleared,*cache.water,{},bridges));
        if(next.evidence==saved.evidence && !changes.changed(Stage::profile,Stage::profile)) {
            next.elevated=saved.elevated;
            next.group=saved.group;
        }
        paths.push_back({input,std::move(next)});
    }
    if(paths.empty()) {result->emptyWindow=local.empty();return {};}
    bool reuseCuts=sameWindow && previous.surface.elevated && paths.size()==previous.curves.size();
    for(const auto& [id,members]:profileGroups(paths)) {
        const auto mode=paths[id].way->attributes.mode;
        const bool slopeChanged=mode==Mode::road?p.roadSlope!=prior.roadSlope:p.railSlope!=prior.railSlope;
        const auto& group=members.front()->group;
        bool reuse=group && group->size==members.size();
        for(const auto* stage:members) {
            if(!stage->elevated || stage->group!=group) reuse=false;
            for(const auto& span:*stage->evidence)
                if(slopeChanged || (span.arched?p.shortRun!=prior.shortRun:p.longRun!=prior.longRun)) reuse=false;
        }
        ++cache.profileCount;
        changes.record(Stage::profile,reuse);
        if(reuse) continue;
        reuseCuts=false;
        std::vector<Crossing> prepared;
        for(auto* stage:members) prepared.push_back(plan(*stage->cleared,*stage->evidence,bridges));
        if(terrainCancel.stop_requested()) return {};
        if(!elevate(prepared,terrain,bridges)) {result->reason="BRIDGE CLEARANCE";return {};}
        auto completed=std::make_shared<const ProfileGroup>(members.size());
        for(size_t i=0;i<prepared.size();++i) {
            members[i]->group=completed;
            members[i]->elevated=std::make_shared<const Curve>(std::move(prepared[i].curve));
        }
    }
    std::shared_ptr<const pavement::Alignments> elevated;
    if(reuseCuts) elevated=previous.surface.elevated;
    else {
        pavement::Alignments cuts;
        for(const auto& path:paths)
            for(auto& run:window.runs(*path.stages.elevated)) cuts.push_back(std::move(run));
        elevated=std::make_shared<const pavement::Alignments>(std::move(cuts));
    }
    for(auto& path:paths) {
        const auto cost=path.stages.retainedBytes(*path.way);
        if(cache.retained-cache.terrainBytes+cost<=request.budget &&
           cache.curves.try_emplace(*path.way,std::move(path.stages)).second) cache.retained+=cost;
    }
    if(elevated->empty()) {result->emptyWindow=true;return {};}
    return elevated;
}

void generate(Request& request,const Cache& previous,Completed& out) {
    namespace ri=route_inspection;
    const auto& key=request.key;
    const auto& p=key.options;
    const auto& prior=previous.key.options;
    const auto& frame=request.frame;
    const StageChanges changes{previous.key.versions,key.versions,out.stats.stages};
    BridgeSettings bridges;
    bridges.approach=p.longRun;
    bridges.shortApproach=p.shortRun;
    bridges.maxApproachSlope=p.roadSlope/100;
    bridges.railApproachSlope=p.railSlope/100;
    const auto terrainCancel=request.cancel;
    const auto elevated=prepareArea(request,previous,out,bridges);
    if(!elevated || terrainCancel.stop_requested()) return;
    auto& cache=out.cache;
    const auto& terrain=*cache.terrain;
    const auto& water=*cache.water;
    const auto& result=out.snapshot;
    const bool reuseCuts=elevated==previous.surface.elevated;
    const auto visible=previous.snapshot.lock();
    cache.snapshot=result;
    // A profile setting may have no consumers here (e.g. no bridges).
    const bool routingChanged=changes.changed(Stage::routing,Stage::routing);
    if(reuseCuts && visible && visible->product && p.height==prior.height && p.transition==prior.transition &&
       p.corner==prior.corner && p.boundary==prior.boundary &&
       !changes.changed(Stage::extrusion,Stage::transition) && !changes.changed(Stage::sharp,Stage::details)) {
        changes.record(Stage::extrusion,Stage::transition,true);
        changes.record(Stage::routing,!routingChanged);
        changes.record(Stage::sharp,Stage::details,true);
        cache.surface=previous.surface;
        cache.retained+=cache.surface.retainedBytes();
        *result=*visible;
        if(routingChanged) {
            auto product=std::make_shared<route_draw::Product>(*visible->product);
            route_draw::buildRouting(*product,*cache.surface.resolved,frame);
            result->product=std::move(product);
        }
        result->parameters=p;
        return;
    }
    for(const auto& curve:*elevated) result->modes.push_back(curve.source.mode);
    auto surface=pavement::buildStages(elevated,terrain,{},p,previous.surface,cache.surface,changes,terrainCancel);
    if(terrainCancel.stop_requested()) return;
    const bool sameNetwork=cache.surface.resolved && cache.surface.resolved==previous.surface.resolved;
    const auto* routing=sameNetwork && visible && !routingChanged
        ? visible->product.get():nullptr;
    const bool sameTest=visible && reuseCuts && prior.height==p.height &&
                        !changes.changed(Stage::extrusion,Stage::groups);
    cache.retained+=cache.surface.retainedBytes();
    result->tested=std::move(surface.network.tested);
    if(sameTest) {
        result->groups=visible->groups;
        result->buried=visible->buried;
    } else {
        result->groups=group(result->tested,true);
        for(const auto& section:result->tested.sections) {
            std::uint8_t mask=0;
            for(int i=0;i<8;++i) {
                const auto p=section.corners[i];
                const auto solid=terrain.sample(p.xy());
                if(solid && solid->point.z>p.z) mask|=1u<<i;
            }
            result->buried.push_back(mask);
        }
    }
    // Keep an already validated outline inspectable when a later stage
    // cannot produce the mesh. Never draw a previous attempt's sheets.
    for(auto view:{ri::View::sharp,ri::View::rounded}) {
        if(visible && sameNetwork && (view==ri::View::sharp ?
           cache.surface.sharp==previous.surface.sharp : cache.surface.rounded==previous.surface.rounded)) {
            if(view==ri::View::sharp) result->sharp=visible->sharp;
            else result->rounded=visible->rounded;
            continue;
        }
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
    changes.record(Stage::routing,routing!=nullptr);
    changes.record(Stage::details,false);
    result->product=route_draw::prepare(result->drawing,surface,terrain,water,bridges,frame,
                                        request.maps,terrainCancel,result->productFailure,routing);
    if(result->product && !terrainCancel.stop_requested()) packDetails(*result);
    result->reason.clear();
}


}
struct Worker {
    bool streaming=false;
    route_draw::Publication publication;
    route_draw::Publication::Revision uploaded;
    std::function<void(std::stop_token)> admission;
    size_t budget=cacheLimit;
    Parameters options=settings();
    Versions versions{};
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

world::routes::Parameters EngineScene::routeParameters() const {
    return routeWorker?routeWorker->options:route_inspection::settings();
}

bool EngineScene::setRouteParameters(const world::routes::Parameters& parameters) {
    for(const auto& control:world::routes::controls)
        if(!control.valid(parameters.*control.field)) return false;
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    routeWorker->options=parameters;
    return true;
}

void EngineScene::invalidateRouteStage(world::routes::Stage stage) {
    if(stage==world::routes::Stage::count) return;
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    ++routeWorker->versions[world::routes::index(stage)];
}

void EngineScene::inspectRoutes(bool enabled) {
    if(enabled==inspectNetwork) return;
    inspectNetwork=enabled;
    if(!routeWorker) return;
    if(enabled) {
        if(routeSnapshot()) ++routeWorker->stats.reused;
    } else routeWorker->trim(false);
}

route_inspection::Statistics EngineScene::routeStatistics() const {
    return routeWorker?routeWorker->stats:route_inspection::Statistics{};
}

const route_inspection::Snapshot* EngineScene::routeSnapshot() const {
    if(!inspectNetwork) return nullptr;
    if(!presentingRoutes) {
        if(!routeWorker) return nullptr;
        constexpr double scale=test_stand::unitsPerMeter;
        const route_inspection::Key view{terrainEpoch,terrainGeneration,routeInputRevision,
                                         {observer.x/scale,observer.y/scale},{}};
        return routeWorker->published.sameArea(view)?routeWorker->current.get():nullptr;
    }
    if(auto active=publishedRoutes()) return active;
    const auto candidate=routeCandidate();
    return candidate && !candidate->product ? candidate.get() : nullptr;
}

std::shared_ptr<const route_inspection::Snapshot> EngineScene::routeCandidate() const {
    if(!routeWorker || !routeWorker->current) return {};
    constexpr double scale=test_stand::unitsPerMeter;
    const route_inspection::Key key{terrainEpoch,terrainGeneration,routeInputRevision,
                                    {observer.x/scale,observer.y/scale},routeWorker->options,routeWorker->versions};
    return routeWorker->published.covers(key)?routeWorker->current:nullptr;
}

void EngineScene::stageRouteUpload(std::shared_ptr<const route_inspection::Snapshot> uploaded) {
    if(!routeWorker || !routeWorker->streaming) enableRouteStreaming();
    presentingRoutes=true;
    routeWorker->uploaded=std::move(uploaded);
}

void EngineScene::presentRoutes() {
    // Revalidate after terrain publication and immediately before the
    // traffic tick. An upload may have spanned several scene revisions.
    auto& w=*routeWorker;
    auto uploaded=std::move(w.uploaded);
    const auto candidate=routeCandidate();
    if(!candidate || w.publication.current()==candidate) return;
    const auto probes=route_draw::Publication::probes(truck);
    if(candidate->emptyWindow) w.publication.withdraw(probes);
    else if(w.publication.present(candidate,uploaded,probes)==route_draw::Publication::Result::occupied)
        w.stats.deferred=true;
}

void EngineScene::clearPublishedRoutes() {
    routeWorker->publication={};
    routeWorker->uploaded.reset();
}

const route_inspection::Snapshot* EngineScene::publishedRoutes() const {
    return presentingRoutes ? routeWorker->publication.current().get() : nullptr;
}

const bridge_layout::RoadPaintWindow& EngineScene::roadPaint() const {
    static const bridge_layout::RoadPaintWindow uncovered{};
    if(auto active=publishedRoutes()) return active->product->coverage;
    return presentingRoutes ? uncovered : rampPaint;
}

const std::shared_ptr<const traffic::Roads>& EngineScene::trafficNetwork() const {
    static const std::shared_ptr<const traffic::Roads> empty;
    if(auto active=publishedRoutes()) return active->product->traffic;
    return presentingRoutes ? empty : trafficRoads;
}

std::optional<float> EngineScene::routeHeight(Vector2 position,float ceiling,std::optional<float> previous) const {
    if(auto active=publishedRoutes()) {
        auto hit=active->drawing.contact({position.x,position.y},{ceiling,previous});
        if(hit) return float(hit->height);
    }
    return {};
}

std::optional<float> EngineScene::tyreHeight(float x,float y,float chassisZ) const {
    if(!publishedRoutes()) return {};
    // The suspension samples a small stencil around each hub. Use the
    // closest tyre's previous contact throughout that stencil, including
    // when the chassis could reach more than one deck at this XY.
    std::optional<float> previous;
    double best=1;
    for(const auto& probe:route_draw::Publication::probes(truck)) {
        const double dx=probe.position.x-x,dy=probe.position.y-y;
        const double distance=dx*dx+dy*dy;
        if(distance<best) {
            best=distance;
            previous=probe.wheel.previousHeight;
        }
    }
    return routeHeight({x,y},chassisZ+1.2f,previous);
}

void EngineScene::updateRoutes() try {
    namespace ri=route_inspection;
    if(!routeWorker) routeWorker=std::make_shared<ri::Worker>();
    auto& w=*routeWorker;
    constexpr double scale=test_stand::unitsPerMeter;
    ri::Key key{terrainEpoch,terrainGeneration,routeInputRevision,
                      {observer.x/scale,observer.y/scale},w.options,w.versions};
    if(w.job.valid()) {
        if(!w.pending.covers(key)) w.stop.request_stop();
        if(w.job.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
        w.stats.pending=false;
        auto done=w.job.get();
        w.retryAt={};
        if(!w.stop.stop_requested() && w.pending.covers(key)) {
            for(size_t i=0;i<w.stats.stages.size();++i) {
                auto& stage=w.stats.stages[i];
                const auto& delta=done.stats.stages[i];
                stage.builds+=delta.builds;
                stage.hits+=delta.hits;
                if(delta.builds) ++stage.identity;
            }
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
            w.cache=std::move(done.cache);
            w.trim(inspectNetwork);
        }
    }
    w.stats.deferred=false;
    if((!inspectNetwork && !w.streaming) || routeCandidate() || !terrainBack || terrainVertices().empty() ||
       terrainMeshDirty || (terrainWork.valid() && terrainBack->terrainJob==TerrainJob::full)) return;
    const bool recovering=w.retryAt!=std::chrono::steady_clock::time_point{};
    const bool tuning=w.current && w.published.sameArea(key);
    if((tuning && w.stats.activeBytes>w.budget) ||
       (recovering && std::chrono::steady_clock::now()<w.retryAt)) {
        w.stats.deferred=true;
        return;
    }
    // Preserve the original cut positions while moving within the valid
    // window. A parameter change alone must never shift the geometry.
    if(tuning) key.eye=w.published.eye;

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
    std::shared_ptr<const ri::Snapshot> retired;
    if(!tuning) retired=std::move(w.current);
    w.job=std::async(std::launch::async,[input=std::move(request),previous=std::move(w.cache),
                                         retired=std::move(retired),admit=w.admission]() mutable {
        retired.reset();
        ri::Completed done;
        if(admit) admit(input.cancel);
        ri::generate(input,previous,done);
        if(input.cancel.stop_requested()) {
            done.cache=std::move(previous);
            return done;
        }
        done.stats.activeBytes=ri::footprint(*done.snapshot);
        if(done.cache.terrain && done.cache.retained+done.stats.activeBytes>input.budget) {
            done.cache.dropTerrain();
            ++done.stats.evictions;
        }
        return done;
    });
    if(!tuning) w.stats.activeBytes=0;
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
    w.stats.deferred=true;
    w.retryAt=std::chrono::steady_clock::now()+std::chrono::seconds(1);
} catch(const std::exception& e) {
    if(!routeWorker) return;
    auto& w=*routeWorker;
    w.stats.pending=false;
    w.published=w.pending;
    auto result=std::make_shared<route_inspection::Snapshot>();
    result->parameters=w.pending.options;
    result->reason="ROUTE WORKER FAILED";
    w.current=std::move(result);
    std::fprintf(stderr,"Route generation failed: %s\n",e.what());
}
