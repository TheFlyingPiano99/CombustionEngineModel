#include "ui/primitives.hpp"
#include <chrono>
#include <new>
#include "render/route_capture.hpp"
#include "render/route_preload_worker.hpp"
#include "render/route_publication.hpp"
#include "render/route_paint.hpp"
#include "world/route_spans.hpp"
#include "world/route_window.hpp"
#include "world/route_district.hpp"
#include "world/route_timing.hpp"

namespace SimulatorSandbox {

namespace route_inspection {
namespace {
constexpr double unit=test_stand::unitsPerMeter;
constexpr double range=90,preloadRange=geometryRadius;
constexpr double cellSide=200,cellSolveRadius=cellSide/2+50;
constexpr double geometrySide=geometryTileMetres;
static_assert(cellSide==2*geometrySide);
// Trigger a replacement while most of the previous disk still overlaps.
constexpr double travelMargin=64;
constexpr size_t cacheLimit=256u*1024*1024;
Parameters settings() {
    Parameters out;
    const auto positive=[](const char* name,double fallback) {
        const char* text=std::getenv(name);
        if(!text) return fallback;
        char* end=nullptr;
        const double value=std::strtod(text,&end);
        return end!=text && !*end && std::isfinite(value) && value>0 ? value : fallback;
    };
    out.shortClearance=positive("ENGINE_ROUTE_SHORT_BRIDGE_HEIGHT_M",out.shortClearance);
    out.clearance=positive("ENGINE_ROUTE_BRIDGE_HEIGHT_M",out.clearance);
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
    double radius=range;
    bool nearby(const Key& other) const {
        return frame==other.frame && Window{eye,std::min(radius/3,travelMargin)}.contains(other.eye);
    }
    bool sameArea(const Key& other) const {
        return nearby(other) && terrain==other.terrain && inputs==other.inputs;
    }
    bool covers(const Key& other) const {
        return sameArea(other) && options==other.options && versions==other.versions;
    }
};
// Each release seals another field of data. Earlier fields and coverage
// remain immutable through the end of the frame that consumes the job.
struct Catalogue;
struct PreparedCell;
struct StageDelivery {
    std::atomic<std::shared_ptr<const PreparedCell>> prepared;
    std::uint64_t terrainContent=0;
    std::atomic<std::shared_ptr<const pavement::SurfaceStages>> rounded;
    std::atomic<std::shared_ptr<const Catalogue>> catalogue;
    std::atomic<std::shared_ptr<Preloads>> started;
    std::function<void(std::shared_ptr<const Catalogue>)> startOutlines;
    std::atomic<std::shared_ptr<const route_draw::PaintPlan>> paint;
    std::atomic<View> ready{View::normal};
    std::shared_ptr<const pavement::Alignments> elevated;
    bridge_layout::RoadPaintWindow coverage{};
    std::shared_ptr<const Snapshot> data;
};
struct DistrictData {
    std::shared_ptr<const Catalogue> catalogue;
    std::shared_ptr<const District> district;
    std::shared_ptr<const route_draw::PaintPlan> paint;
};
struct CurveCache {
    Key key;
    DistrictData data;
};
struct Request {
    Key key;
    world::LocalFrame frame;
    float terrainBase_m;
    std::vector<Input> inputs;
    std::vector<Area> areas;
    Limits limits;
    std::shared_ptr<const std::vector<SceneVertex>> outer;
    std::shared_ptr<const void> native;
    std::span<const SceneVertex> fine;
    std::span<const std::uint32_t> indices;
    std::stop_token cancel;
    world::MapWindow maps;
    size_t budget;
    std::shared_ptr<StageDelivery> stages;
    bool preload=false;
    bool compactDetails=false;
    std::shared_ptr<const Network> sharpSource;
    std::shared_ptr<HorizontalPlans> plans;
    std::shared_ptr<const route_draw::PaintPlan> sharpPaint;
    PreloadWorker* background=nullptr;
    std::stop_token curveCancel;
    PreloadWorker* outlines=nullptr;
    std::atomic<std::shared_ptr<const CurveCache>>* curves=nullptr;
    std::optional<Window> disk;
    std::future<DistrictData> districtWork;
    std::vector<route_draw::PaintInterval> intervals;
    std::vector<std::shared_ptr<const PreparedCell>> prepared;
    std::optional<std::uint64_t> terrainContent;
    std::shared_ptr<pavement::SheetCache> sheets;
    std::shared_ptr<world::routes::RouteFocus> focus;
};
// Stream revision numbers increase even when a trip brings back the
// same tiles. Revalidate their content on the worker before reusing a
// parked window across revisions. Within one revision this costs nothing.
struct Content {
    std::uint64_t terrain=0,source=0;
    static void mix(std::uint64_t& h,std::uint64_t value) {
        h=(h^value)*1099511628211ull;
    }
    void measureTerrain(const Request& r) {
        mix(terrain,std::bit_cast<unsigned>(r.terrainBase_m));
        auto vertices=[&](std::span<const SceneVertex> data) {
            mix(terrain,data.size());
            for(const auto& v:data) {
                for(float f:{v.position.x,v.position.y,v.solidHeight(),v.normal.x,v.normal.y,v.normal.z})
                    mix(terrain,std::bit_cast<unsigned>(f));
            }
        };
        vertices(*r.outer);
        vertices(r.fine);
        for(auto index:r.indices) mix(terrain,index);
    }
    void measureSource(const Request& r) {
        const auto tile=[&](world::TileKey k) {
            mix(source,k.zoom); mix(source,k.x); mix(source,k.y);
        };
        mix(source,r.limits.road);
        mix(source,r.limits.rail);
        for(auto& area:r.areas) {
            tile(area.key);
            mix(source,area.ready());
        }
        for(auto& input:r.inputs) {
            tile(input.key);
            mix(source,std::hash<std::string_view>{}(*input.bytes));
        }
        for(auto& map:r.maps) if(map) {
            tile(map->key);
            for(auto stroke:map->transport) mix(source,stroke);
        }
    }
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
// The same sampled ways that feed the texture atlas define the work list.
// A 50 m overlap keeps the window cuts outside each 200 m display cell.
using Cell=std::pair<int,int>;
XY cellCentre(Cell c) {return {c.first*cellSide,c.second*cellSide};}
Cell geometryChild(Cell parent,int i) {
    return {parent.first*2-1+(i&1),parent.second*2-1+(i>>1)};
}
XY geometryCentre(Cell c) {return {(c.first+.5)*geometrySide,(c.second+.5)*geometrySide};}
bool geometryEligible(Cell c,XY eye) {
    return Window{geometryCentre(c),geometrySide/2}.intersectsDisk(eye,preloadRange);
}
XY faceCell(const Facet& face) {
    const auto p=(face[0]+face[1]+face[2])*(1./3.);
    return geometryTileCentre(p.xy());
}
struct Catalogue {
    std::shared_ptr<HorizontalPlans> horizontal;
    std::shared_ptr<const Network> inner;
    Network outer;
    std::map<Cell,std::vector<size_t>> cells;
    size_t bytes=0;
    void indexPlans(std::span<const std::vector<PlanSample>> plans,bool fitting=false) {
        for(size_t w=0;w<plans.size();++w) {
            const auto& way=w<inner->ways.size()?inner->ways[w]:outer.ways[w-inner->ways.size()];
            const double reach=Settings{}.profile(way.attributes).width*.5+Settings{}.departure+1;
            const auto& path=plans[w];
            for(size_t j=1;j<path.size();++j) {
                const auto a=path[j-1].metres,b=path[j].metres;
                const int steps=std::max(1,int(std::ceil(std::hypot(a.x-b.x,a.y-b.y)/cellSide)));
                for(int k=0;k<steps;++k) {
                    const double t=double(k)/steps,u=double(k+1)/steps;
                    const auto bounds=[&](double x,double y) {
                        auto lo=std::lerp(x,y,t),hi=std::lerp(x,y,u);
                        if(hi<lo) std::swap(lo,hi);
                        return std::pair{int(std::ceil((lo-reach)/cellSide-.5)),int(std::floor((hi+reach)/cellSide+.5))};
                    };
                    const auto [x0,x1]=bounds(a.x,b.x);
                    const auto [y0,y1]=bounds(a.y,b.y);
                    for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
                        auto& ids=cells[{x,y}];
                        if(ids.empty() || ids.back()!=w) ids.push_back(w);
                    }
                }
            }
        }
        bytes=sizeof(*this)+footprint(outer)+(fitting?0:horizontal->retainedBytes());
        for(const auto& [cell,ids]:cells) bytes+=sizeof(cell)+sizeof(ids)+4*sizeof(void*)+ids.capacity()*sizeof(size_t);
    }
    // A wholly inner cell uses the original way order and indices. This
    // also makes its entire sharp stage reusable for a later local solve.
    std::shared_ptr<const Network> sources(Cell c,const world::LocalFrame& frame) const {
        std::set<size_t> selection;
        for(int y=c.second-1;y<=c.second+1;++y) for(int x=c.first-1;x<=c.first+1;++x) {
            auto it=cells.find({x,y});
            if(it!=cells.end()) selection.insert(it->second.begin(),it->second.end());
        }
        if(selection.empty() || *selection.rbegin()<inner->ways.size()) return inner;
        auto area=std::make_shared<Network>();
        for(auto id:selection) area->ways.push_back(id<inner->ways.size()?inner->ways[id]:outer.ways[id-inner->ways.size()]);
        area->water=inner->water;
        const auto centre=cellCentre(c);
        for(const auto& body:outer.water) {
            bool nearby=false;
            for(const auto& ring:body.rings) for(auto p:ring)
                if(Window{centre,cellSide*2}.contains(localPoint(p,frame))) {nearby=true;break;}
            if(nearby) area->water.push_back(body);
        }
        return area;
    }
};

// Compact the tile after details have sampled the continuous sheets. Keep
// crossing faces whole for the shader, with contact entries on both sides.
void keepGeometryTile(Snapshot& tile) {
    auto& draw=tile.drawing;
    const auto c=tile.centre;
    const auto r=tile.radius;
    const auto overlaps=[&](auto a,auto b,auto d,double scale) {
        return std::max({a.x,b.x,d.x})>=(c.x-r)*scale && std::min({a.x,b.x,d.x})<(c.x+r)*scale &&
               std::max({a.y,b.y,d.y})>=(c.y-r)*scale && std::min({a.y,b.y,d.y})<(c.y+r)*scale;
    };
    route_draw::Drawing<SceneVertex> local;
    std::vector<uint8_t> raised,casters;
    local.units=draw.units;
    std::vector<uint32_t> ids(draw.vertices.size(),UINT32_MAX),faces(draw.indices.size()/3,UINT32_MAX);
    tile.geometryTiles.try_emplace(c);
    for(size_t layer=0;layer<draw.first.size();++layer) {
        local.first.push_back(local.indices.size());
        const auto end=layer+1<draw.first.size()?draw.first[layer+1]:draw.indices.size();
        for(size_t i=draw.first[layer];i<end;i+=3) {
            const auto face=draw.triangle(i);
            if(!overlaps(face[0],face[1],face[2],1.)) continue;
            const auto offset=uint32_t(local.indices.size());
            faces[i/3]=offset;
            if(!tile.raisedFaces.empty()) raised.push_back(tile.raisedFaces[i/3]);
            if constexpr(!leanCache) if(faceCell(face)==c) tile.geometryTiles[c].push_back(offset);
            for(size_t j=0;j<3;++j) {
                auto source=draw.indices[i+j];
                if(ids[source]==UINT32_MAX) {
                    ids[source]=uint32_t(local.vertices.size());
                    local.vertices.push_back(draw.vertices[source]);
                }
                local.indices.push_back(ids[source]);
            }
        }
    }
    const int left=local.bin(c.x-r),bottom=local.bin(c.y-r);
    for(int y=bottom;y<bottom+local.tileBins;++y) for(int x=left;x<left+local.tileBins;++x) {
        const auto key=routeCellKey(x,y);
        if(auto it=draw.cells.find(key);it!=draw.cells.end())
            for(auto old:it->second) if(faces[old/3]!=UINT32_MAX) local.cells[key].push_back(faces[old/3]);
    }
    draw=std::move(local);
    tile.raisedFaces=std::move(raised);
    std::vector<SceneVertex> kept;
    for(size_t i=0;i+2<tile.details.size();i+=3) {
        auto tri=tile.details.begin()+i;
        if(overlaps(tri[0].position,tri[1].position,tri[2].position,unit)) {
            kept.insert(kept.end(),tri,tri+3);
            if(!tile.detailCasters.empty()) casters.push_back(tile.detailCasters[i/3]);
        }
    }
    tile.details=std::move(kept);
    tile.detailCasters=std::move(casters);
    if(draw.indices.empty() || (!leanCache && tile.geometryTiles[c].empty())) tile.geometryTiles.clear();
}

size_t footprint(const Snapshot& s) {
    const auto& d=s.drawing;
    size_t n=sizeof(s)+bytes(s.tested.sections)+bytes(s.tested.hits)+bytes(s.groups)+bytes(s.modes)+
        bytes(s.raisedFaces)+bytes(s.detailCasters)+bytes(s.prismCasters)+
        bytes(s.buried)+bytes(s.prisms)+bytes(s.details)+bytes(s.sharp)+bytes(s.rounded)+bytes(d.vertices)+bytes(d.indices)+bytes(d.first);
    if(s.curves) {
        n+=bytes(*s.curves);
        for(const auto& curve:*s.curves) n+=bytes(curve.stations);
    }
    for(const auto& [cell,indices]:s.geometryTiles)
        n+=sizeof(cell)+sizeof(indices)+4*sizeof(void*)+bytes(indices);
    for(const auto& g:s.groups) n+=bytes(g.hits);
    n+=d.cells.bucket_count()*2*sizeof(void*);
    for(auto cells:{&s.railCells,&s.barrierCells}) {
        n+=cells->bucket_count()*2*sizeof(void*);
        for(const auto& [cell,items]:*cells) n+=sizeof(cell)+sizeof(items)+4*sizeof(void*)+bytes(items);
    }
    for(const auto& [cell,items]:d.cells) n+=sizeof(cell)+sizeof(items)+4*sizeof(void*)+bytes(items);
    if(s.product || s.districtOnly) {
        const auto& roads=s.product?*s.product->traffic:*s.districtOnly;
        n+=sizeof(roads)+bytes(roads.lanes)+bytes(roads.exits)+bytes(roads.cumulative)+bytes(roads.links);
        if(auto& rail=roads.rail) {
            n+=sizeof(*rail)+bytes(rail->curves)+bytes(rail->edges)+bytes(rail->points)+bytes(rail->conflicts);
            for(auto& c:rail->curves) n+=bytes(c.stations);
            for(auto& e:rail->edges) n+=bytes(e.exits);
        }
        for(const auto& lane:roads.lanes) n+=bytes(lane.samples)+bytes(lane.along);
        for(const auto& row:roads.links) n+=bytes(row);
        for(const auto& row:roads.exits) n+=bytes(row);
        n+=roads.segments.cells.bucket_count()*2*sizeof(void*);
        for(const auto& [cell,items]:roads.segments.cells) n+=sizeof(cell)+sizeof(items)+4*sizeof(void*)+bytes(items);
    }
    if(s.product) {
        const auto& product=*s.product;
        const auto& body=product.structures;
        n+=sizeof(product)+sizeof(Graph)+bytes(product.connections->edges)+bytes(product.track.parts)+
           bytes(product.markings)+bytes(body.perimeter)+bytes(body.skin)+bytes(body.members.parts);
        for(const auto& e:product.connections->edges) n+=bytes(e.exits);
        for(const auto& paint:product.coverage) if(paint)
            n+=2*sizeof(*paint)+bytes(paint->flags)+bytes(paint->tail);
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
        return n+(measured?sizeof(Clearance)+bytes(measured->clips):0)+sizeof(*evidence)+bytes(*evidence)+4*sizeof(void*);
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
    Content content;
    XY terrainCentre{};
    std::shared_ptr<const Ground> terrain;
    size_t terrainBytes=0;
    std::shared_ptr<const Network> source;
    std::shared_ptr<const Catalogue> catalogue;
    std::shared_ptr<const District> district;
    std::shared_ptr<const route_draw::PaintPlan> paint;
    size_t districtBytes=0,sourceBytes=0;
    std::vector<size_t> runs;
    std::map<Way,WayStages> curves;
    std::shared_ptr<const std::vector<WaterBody>> water;
    size_t profileCount=0;
    pavement::SurfaceStages surface;
    bridge_layout::RoadPaintWindow coverage{};
    std::weak_ptr<const Snapshot> snapshot;
    size_t retained=0;
    void dropTerrain() {
        terrain.reset();
        retained-=terrainBytes;
        terrainBytes=0;
    }
};
// A reusable calculation, independent of the F8 vertex representation.
// Share the per-way results even if the arriving eye needs different cuts.
// The last terrain-cleared curve and final frames are enough to resume
// with different cuts or validate a sharp union after terrain changes.
struct PreparedCell {
    Key key;
    std::map<Way,std::shared_ptr<const Curve>> cleared;
    pavement::SurfaceStages surface;
    size_t bytes=0;
    Lines sharpLines,roundedLines;
    std::optional<std::uint64_t> terrainContent;
    PreparedCell(const Cache& cache,const Request& input,bool local=false):
        key(cache.key),terrainContent(input.terrainContent) {
        if(local) if(auto snapshot=cache.snapshot.lock()) {
            sharpLines=snapshot->sharp;
            roundedLines=snapshot->rounded;
        }
        surface.parameters=key.options;
        surface.rounded=cache.surface.rounded;
        if(surface.rounded)
            surface.sharpCurves=cache.surface.sharpCurves?cache.surface.sharpCurves:
                std::make_shared<const pavement::Alignments>(cache.surface.resolved->curves);
        bytes=sizeof(*this)+surface.retainedBytes()+route_inspection::bytes(sharpLines)+route_inspection::bytes(roundedLines);
        for(const auto& [way,stages]:cache.curves) {
            if(!stages.cleared) continue;
            cleared.emplace(way,stages.cleared);
            bytes+=sizeof(Way)+extra(way)+sizeof(Curve)+extra(way)-route_inspection::bytes(way.points)+
                   route_inspection::bytes(stages.cleared->stations)+8*sizeof(void*);
        }
    }
};
struct Completed {
    Cache cache;
    std::shared_ptr<Snapshot> snapshot=std::make_shared<Snapshot>();
    bool restored=false;
    Statistics stats;
};

}

// Expand non-contact geometry separately from the fill used by tyre
// queries and the F8 triangle view.
static Vector4 material(route_draw::Kind kind) {
    using route_draw::Kind;
    switch(kind) {
    case Kind::timber: return route_draw::tieProfile().tie.colour;
    case Kind::clip: return route_draw::tieProfile().clips.front().colour;
    case Kind::steel: return {.57f,.56f,.54f,-.85f};
    case Kind::web: return {.35f,.24f,.18f,-.35f};
    case Kind::guard: return {.63f,.65f,.67f,-.55f};
    case Kind::girder: return {.26f,.29f,.31f,-.35f};
    default: return {.48f,.46f,.43f,-3.25f};
    }
}

static void packPrisms(Snapshot& snapshot,route_draw::Product& product) {
    auto& out=snapshot.prisms;
    if(!snapshot.cell) out.reserve(product.track.parts.size()+product.structures.members.parts.size());
    for(auto parts:{&product.track.parts,&product.structures.members.parts}) {
        for(const auto& part:*parts) {
            Prism instance;
            instance.material=material(part.kind);
            for(size_t i=0;i<8;++i) {
                const auto p=(i<4?part.top[i]:part.bottom[i-4])*unit;
                instance.corners[i]={float(p.x),float(p.y),float(p.z)};
            }
            if(snapshot.cell) {
                const auto x=std::ranges::minmax(instance.corners,{},&Vector3::x);
                const auto y=std::ranges::minmax(instance.corners,{},&Vector3::y);
                const auto c=snapshot.centre;
                const auto r=snapshot.radius;
                if(x.max.x<(c.x-r)*unit || x.min.x>=(c.x+r)*unit ||
                   y.max.y<(c.y-r)*unit || y.min.y>=(c.y+r)*unit) continue;
            }
            if(part.kind==route_draw::Kind::steel || part.kind==route_draw::Kind::guard ||
               part.kind==route_draw::Kind::pier) {
                auto& cells=part.kind==route_draw::Kind::steel?snapshot.railCells:snapshot.barrierCells;
                auto x=std::ranges::minmax(instance.corners,{},&Vector3::x);
                auto y=std::ranges::minmax(instance.corners,{},&Vector3::y);
                const auto bin=snapshot.drawing.bin;
                for(int j=bin(y.min.y/unit);j<=bin(y.max.y/unit);++j)
                    for(int i=bin(x.min.x/unit);i<=bin(x.max.x/unit);++i) {
                        if(snapshot.cell && geometryTileCentre({(i+.5)*collisionBucketMetres,(j+.5)*collisionBucketMetres})!=snapshot.centre)
                            continue;
                        cells[routeCellKey(i,j)].push_back(uint32_t(out.size()));
                    }
            }
            out.push_back(instance);
            snapshot.prismCasters.push_back(part.castsShadow());
        }
        std::vector<route_draw::Detail>{}.swap(*parts);
    }
}

size_t detailVertexCount(const route_draw::Product& product) {
    const auto& body=product.structures;
    return 3*(product.markings.size()+body.skin.size())+
           36*(product.track.parts.size()+body.members.parts.size());
}

void packDetails(Snapshot& snapshot) {
    selectDetails(snapshot,snapshot.details,snapshot.detailCasters,{},0);
}

void selectDetails(const Snapshot& snapshot,std::vector<SceneVertex>& out,std::vector<uint8_t>& casters,
                   Vector2 eye,float reach) {
    using namespace route_draw;
    const auto& product=*snapshot.product;
    const auto& body=product.structures;
    if(!reach) out.reserve(detailVertexCount(product));
    const auto face=[&](Vec a,Vec b,Vec c,Vector4 colour,bool casts) {
        if(reach) {
            const auto x=std::minmax({float(a.x*unit),float(b.x*unit),float(c.x*unit)});
            const auto y=std::minmax({float(a.y*unit),float(b.y*unit),float(c.y*unit)});
            const float dx=std::clamp(eye.x,x.first,x.second)-eye.x;
            const float dy=std::clamp(eye.y,y.first,y.second)-eye.y;
            if(dx*dx+dy*dy>reach*reach) return;
        }
        const auto n=world::routes::unit(cross(b-a,c-a));
        casters.push_back(casts);
        // Mark flush steel for the same depth priority as line paint.
        const auto part=colour.w==-.85f ? UINT32_MAX-1 : 0u;
        for(auto p:{a,b,c}) out.push_back({{float(p.x*unit),float(p.y*unit),float(p.z*unit)},
                                          {float(n.x),float(n.y),float(n.z)},colour,part});
    };
    for(const auto& [kind,f]:body.skin) face(f[0],f[1],f[2],material(kind),kind==Kind::girder);
    for(auto parts:{&product.track.parts,&body.members.parts}) for(const auto& part:*parts) {
        const auto quad=[&](Vec a,Vec b,Vec c,Vec d) {
            face(a,b,c,material(part.kind),part.castsShadow());
            face(a,c,d,material(part.kind),part.castsShadow());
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
        face(f[0],f[1],f[2],{.94f,.83f,.56f,-3.5625f},false);
    }
}

namespace {
// All inputs through step 8 belong to the same local window. A change
// downstream of elevation can skip projection and profile grouping too.
bool sameProfiles(const Parameters& a,const Parameters& b) {
    return a.roadBank==b.roadBank && a.railBank==b.railBank && a.lift==b.lift &&
        a.roadSlope==b.roadSlope && a.railSlope==b.railSlope &&
        a.shortRun==b.shortRun && a.longRun==b.longRun &&
        a.shortClearance==b.shortClearance && a.clearance==b.clearance;
}

// Only a worker may wait for a curve cache miss. The renderer keeps
// using the last published paint and geometry throughout this handoff.
void collectDistrict(Request& request,Completed& out) {
    if(!request.districtWork.valid()) return;
    auto data=request.districtWork.get();
    if(data.catalogue && request.stages->startOutlines && !request.cancel.stop_requested())
        std::exchange(request.stages->startOutlines,{})(data.catalogue);
    if(request.cancel.stop_requested() || !data.district) return;
    auto& cache=out.cache;
    cache.catalogue=std::move(data.catalogue);
    cache.district=std::move(data.district);
    cache.paint=std::move(data.paint);
    out.snapshot->districtPaint=cache.paint->uncut;
    if(!request.intervals.empty()) cache.coverage=cache.paint->cover(request.intervals);
    const auto& district=*cache.district;
    cache.districtBytes=sizeof(district)+bytes(district.roads)+bytes(district.local)+bytes(district.joins);
    for(auto& c:district.roads) cache.districtBytes+=bytes(c.stations)+extra(Way{c.source,{}});
    cache.districtBytes+=sizeof(*cache.paint)+bytes(cache.paint->segments);
    for(auto& row:cache.paint->segments) cache.districtBytes+=bytes(row);
    for(auto& paint:cache.paint->uncut) if(paint)
        cache.districtBytes+=sizeof(*paint)+sizeof(world::MapTile)+bytes(paint->source->transport);
    cache.retained+=cache.districtBytes;
}

std::shared_ptr<const pavement::Alignments> prepareArea(Request& request,const Cache& previous,
                                                        Completed& out,const BridgeSettings& bridges) {
    const auto& result=out.snapshot;
    const auto& key=request.key;
    const auto& frame=request.frame;
    const auto eye=key.eye;
    RouteTimer timer;
    const double halfWidth=key.radius;
    result->radius=halfWidth;
    result->centre=eye;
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
    if(request.inputs.empty() && !request.sharpSource) {result->emptyWindow=true;return {};}
    if(previous.key.radius==halfWidth && previous.key.sameArea(key) && previous.key.eye==eye && previous.surface.elevated &&
       previous.terrain && previous.source && previous.water && previous.paint && sameProfiles(p,prior) &&
       !changes.changed(Stage::source,Stage::profile)) {
        request.outer.reset();
        request.native.reset();
        cache=previous;
        result->districtPaint=cache.paint->uncut;
        request.stages->paint.store(cache.paint);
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
    const Window window{eye,halfWidth};
    // Keep an extra approach length of unchanged terrain around the
    // inspected area. Test actual outer, native and stitched faces.
    constexpr double margin=45;
    const double border=halfWidth+190+margin;
    const bool reusable=previous.key.frame==key.frame && previous.key.terrain==key.terrain &&
                        !changes.changed(Stage::terrain,Stage::terrain);
    std::shared_ptr<const Network> network;
    const auto curves=request.curves?request.curves->load():nullptr;
    const bool joined=curves && curves->key.frame==key.frame && curves->key.inputs==key.inputs &&
        curves->key.versions[index(Stage::source)]==key.versions[index(Stage::source)] &&
        curves->key.versions[index(Stage::trace)]==key.versions[index(Stage::trace)];
    if(request.sharpSource) network=request.sharpSource;
    else if(joined) {
        network=curves->data.catalogue->inner;
        request.plans=curves->data.catalogue->horizontal;
        ++out.stats.sourceHits;
    }
    else if(previous.key.frame==key.frame && previous.key.inputs==key.inputs && previous.source &&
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
    timer.lap("decode");
    const auto& source=*network;
    if(terrainCancel.stop_requested()) return {};
    if(!request.plans) {
        if(network==previous.source && previous.catalogue && previous.key.frame==key.frame &&
           !changes.changed(Stage::trace,Stage::trace)) request.plans=previous.catalogue->horizontal;
        else request.plans=std::make_shared<HorizontalPlans>();
    }
    if(request.sharpSource) cache.paint=request.sharpPaint;
    else if(joined && curves->key.terrain==key.terrain &&
            curves->key.versions[index(Stage::terrain)]==key.versions[index(Stage::terrain)] &&
            curves->key.versions[index(Stage::routing)]==key.versions[index(Stage::routing)]) {
        request.stages->paint.store(curves->data.paint);
        request.stages->catalogue.store(curves->data.catalogue);
        request.districtWork=std::async(std::launch::deferred,[curves]{return curves->data;});
        collectDistrict(request,out);
        ++out.stats.districtHits;
    }
    else if(reusable && network==previous.source && previous.district && (!request.preload || previous.catalogue) &&
            !changes.changed(Stage::trace,Stage::trace) && !changes.changed(Stage::routing,Stage::routing)) {
        cache.catalogue=previous.catalogue;
        cache.district=previous.district;
        cache.paint=previous.paint;
        cache.districtBytes=previous.districtBytes;
        cache.retained+=cache.districtBytes;
        result->districtPaint=cache.paint->uncut;
        request.stages->paint.store(cache.paint);
        ++out.stats.districtHits;
    } else {
        auto build=[network,horizontal=request.plans,inputs=request.inputs,areas=request.areas,limits=request.limits,frame,
                    storage=request.outer,native=request.native,fine=request.fine,indices=request.indices,
                    terrainCancel=request.background?request.curveCancel:terrainCancel,maps=request.maps,preload=request.preload,delivery=request.stages,
                    store=request.curves,key,focus=request.focus]() mutable {
            DistrictData prepared;
            if(terrainCancel.stop_requested()) return prepared;
            RouteTimer timer;
            const auto& source=*network;
            auto district=std::make_shared<District>();
            const auto cells=outerCells(areas,inputs);
            std::vector<std::vector<PlanSample>> plans;
            auto outer=collect(cells,limits,inputs);
            // Conservative source bounds include the fitting departure. Each
            // cell resolves just its own way handles through HorizontalPlans.
            if(preload && delivery->startOutlines && !terrainCancel.stop_requested()) {
                auto early=std::make_shared<Catalogue>();
                early->inner=network;
                early->outer=outer;
                early->horizontal=horizontal;
                std::vector<std::vector<PlanSample>> knots;
                for(const Network* part:{network.get(),static_cast<const Network*>(&outer)})
                    for(const auto& way:part->ways) {
                        auto& row=knots.emplace_back();
                        for(auto p:way.points) row.push_back({localPoint(p,frame),p,0});
                    }
                early->indexPlans(knots,true);
                std::exchange(delivery->startOutlines,{})(std::move(early));
            }
            const auto geo=world::FloatingOrigin::fromEcef(frame.toEcef(world::LocalPosition{float(key.eye.x),float(key.eye.y),0}));
            const auto tile=world::tileFor(geo,world::routes::elevationZoom);
            const auto uv=world::tileUv(tile,geo);
            const XY camera{tile.x+uv[0],tile.y+uv[1]};
            district->build(source,outer,frame,TriangleView<SceneVertex>(
                *storage,fine,indices,unit),terrainCancel,&plans,horizontal.get(),camera,focus.get());
            if(terrainCancel.stop_requested()) return prepared;
            storage.reset();
            native.reset();
            prepared.paint=std::make_shared<const route_draw::PaintPlan>(route_draw::routePaint(maps,source,outer,plans,camera,focus.get(),terrainCancel));
            if(terrainCancel.stop_requested()) return prepared;
            if(preload) {
                auto catalogue=std::make_shared<Catalogue>();
                catalogue->horizontal=horizontal;
                catalogue->inner=network;
                catalogue->outer=std::move(outer);
                catalogue->indexPlans(plans);
                prepared.catalogue=std::move(catalogue);
                delivery->catalogue.store(prepared.catalogue);
            }
            prepared.district=std::move(district);
            if(store && prepared.catalogue && !terrainCancel.stop_requested())
                store->store(std::make_shared<const CurveCache>(CurveCache{key,prepared}));
            delivery->paint.store(prepared.paint);
            timer.lap("district");
            return prepared;
        };
        request.districtWork=request.background?request.background->submit(std::move(build),true):
                                                 std::async(std::launch::deferred,std::move(build));
        ++out.stats.districtBuilds;
        // Only routing and the final paint handoff require the joined district.
        if(!request.background) collectDistrict(request,out);
        if(terrainCancel.stop_requested()) return {};
    }
    if(auto cost=footprint(source);cost<=request.budget) {
        cache.source=network;
        cache.sourceBytes=cost;
        cache.retained+=cost;
    }
    if(source.ways.empty()) {result->emptyWindow=true;return {};}
    const bool useIndex=reusable && network==previous.source && previous.terrain && previous.key.radius>=halfWidth &&
                        Window{previous.terrainCentre,margin}.contains(eye);
    Corridor corridor;
    struct LocalWay {const Way* source;const HorizontalPlan* plan;};
    std::vector<LocalWay> local;
    for(auto& way:source.ways) {
        if(terrainCancel.stop_requested()) return {};
        // Distant cells read the already projected knots. During local
        // admission, avoid fitting off-camera ways on the nearby worker.
        const auto* plan=cache.catalogue?&request.plans->get(way,frame):nullptr;
        std::vector<XY> probe;
        if(!plan) for(auto p:way.points) probe.push_back(localPoint(p,frame));
        const auto& points=plan?plan->points:probe;
        double near=1e30;
        for(size_t i=1;i<points.size();++i) {
            XY a=points[i-1],b=points[i];
            double x=b.x-a.x,y=b.y-a.y;
            double t=std::clamp(((eye.x-a.x)*x+(eye.y-a.y)*y)/std::max(1e-14,x*x+y*y),0.,1.);
            near=std::min(near,std::hypot(a.x+x*t-eye.x,a.y+y*t-eye.y));
        }
        const double radius=Settings{}.profile(way.attributes).width*.5+Settings{}.departure+1;
        if(!useIndex && near<=std::sqrt(2.)*(window.radius+margin)+radius) {
            const Window safe{eye,border-radius};
            for(size_t i=1;i<points.size();++i)
                if(!safe.contains(points[i-1]) || !safe.contains(points[i]))
                    corridor.add(points[i-1],points[i],radius);
        }
        const double reach=request.disk && !request.sharpSource?request.disk->radius:std::sqrt(2.)*window.radius;
        if(near<=reach+radius) local.push_back({&way,plan?plan:&request.plans->get(way,frame)});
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
        TriangleView<SceneVertex> view(*request.outer,request.fine,request.indices,unit);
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
    timer.lap("ground");
    // Steps 4-8. Each way owns its trace and measured ribbon. Only deck
    // ties and approach extensions require neighbouring ways of its mode.
    const bool sameWater=previous.source && (network==previous.source || previous.source->water==source.water);
    std::vector<Alignment> paths;
    const bool sameWindow=previous.key.radius==key.radius && previous.key.sameArea(key) && previous.key.eye==eye;
    for(const auto& [input,horizontal]:local) {
        if(terrainCancel.stop_requested()) return {};
        const auto& way=*input;
        const bool rail=way.attributes.mode==Mode::rail;
        const double bank=rail?p.railBank:p.roadBank;
        const auto found=previous.curves.find(way);
        WayStages saved;
        if(reusable && found!=previous.curves.end()) saved=found->second;
        WayStages next;
        if(!saved.trace) {
            if(saved.cleared && sameProfiles(p,prior) && !changes.changed(Stage::trace,Stage::lift))
                next.cleared=saved.cleared;
            if(!next.cleared) for(const auto& cell:request.prepared) {
                // A fine DEM can return byte-for-byte unchanged after
                // a coarse LOD interval, with a new terrain revision.
                if(cell->key.frame!=key.frame || (cell->key.terrain!=key.terrain &&
                   (!request.terrainContent || request.terrainContent!=cell->terrainContent))) continue;
                const auto it=cell->cleared.find(way);
                if(it==cell->cleared.end()) continue;
                next.cleared=it->second;
                if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                    std::fprintf(stderr,"[route-reuse] prepared way from sharp preload\n");
                break;
            }
        }
        if(next.cleared) {
            ++out.stats.curveHits;
            changes.record(Stage::trace,Stage::lift,true);
        } else {
            if(!changes.changed(Stage::trace,Stage::trace)) next.trace=saved.trace;
            changes.record(Stage::trace,bool(next.trace));
            if(next.trace) ++out.stats.curveHits;
            else {
                ++out.stats.curveBuilds;
                auto trace=tracePlan(way.attributes,*horizontal,terrain);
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
    timer.lap("curves");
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
                if(slopeChanged || (span.arched ?
                   p.shortRun!=prior.shortRun || p.shortClearance!=prior.shortClearance :
                   p.longRun!=prior.longRun || p.clearance!=prior.clearance)) reuse=false;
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
    if(reuseCuts) {
        elevated=previous.surface.elevated;
        cache.coverage=previous.coverage;
        cache.runs=previous.runs;
    }
    else {
        pavement::Alignments cuts;
        std::vector<route_draw::PaintInterval> intervals;
        for(const auto& path:paths)
            for(auto& run:window.runs(*path.stages.elevated,request.disk)) {
                intervals.push_back({size_t(path.way-source.ways.data()),run.stations.front().sourceParameter,
                                     run.stations.back().sourceParameter});
                cache.runs.push_back(intervals.back().way);
                cuts.push_back(std::move(run));
            }
        if(!cuts.empty() && cache.paint) cache.coverage=cache.paint->cover(intervals);
        else if(request.districtWork.valid()) request.intervals=std::move(intervals);
        elevated=std::make_shared<const pavement::Alignments>(std::move(cuts));
    }
    cache.retained+=bytes(cache.runs);
    timer.lap("bridges-paint");
    for(auto& path:paths) {
        const auto cost=path.stages.retainedBytes(*path.way);
        if(cache.retained-cache.terrainBytes+cost<=request.budget &&
           cache.curves.try_emplace(*path.way,std::move(path.stages)).second) cache.retained+=cost;
    }
    if(elevated->empty()) {result->emptyWindow=true;return {};}
    return elevated;
}

void districtRouting(route_draw::Product& product,const Resolution& local,const Cache& cache,
                     const world::LocalFrame& frame) {
    product.connections=std::make_shared<const Graph>(graph(local));
    auto roads=cache.district->splice(local,cache.runs);
    product.traffic=std::make_shared<const traffic::Roads>(
        traffic::fromCurves(graph(roads),roads.curves,traffic::rules(frame.origin()).left,true,
                            roads.turnouts,roads.contacts));
    if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
        std::fprintf(stderr,"[district] %zu roads %zu joins %zu lanes %zu local runs\n",
            roads.curves.size(),roads.contacts.size(),product.traffic->lanes.size(),cache.runs.size());
}

void generate(Request& request,const Cache& previous,Completed& out,SolveMemory& memory) {
    namespace ri=route_inspection;
    const auto& key=request.key;
    const auto& p=key.options;
    const auto& prior=previous.key.options;
    const auto& frame=request.frame;
    const StageChanges changes{previous.key.versions,key.versions,out.stats.stages};
    BridgeSettings bridges;
    bridges.clearance=p.clearance;
    bridges.shortClearance=p.shortClearance;
    bridges.approach=p.longRun;
    bridges.shortApproach=p.shortRun;
    bridges.maxApproachSlope=p.roadSlope/100;
    bridges.railApproachSlope=p.railSlope/100;
    const auto terrainCancel=request.cancel;
    const auto onSharp=[&](auto work) {
        if(request.outlines) return request.outlines->submit(std::move(work),true).get();
        return work();
    };
    const auto elevated=onSharp([&]{return prepareArea(request,previous,out,bridges);});
    if(terrainCancel.stop_requested()) return;
    if(request.districtWork.valid() && (!elevated ||
       request.districtWork.wait_for(std::chrono::seconds(0))==std::future_status::ready))
        collectDistrict(request,out);
    if(!request.sharpSource && out.snapshot->emptyWindow && out.cache.district && !out.cache.district->roads.empty() &&
       !terrainCancel.stop_requested()) {
        route_draw::Product traffic;
        districtRouting(traffic,{},out.cache,frame);
        out.snapshot->districtOnly=std::move(traffic.traffic);
    }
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
    if(reuseCuts && visible && visible->product && (!routingChanged || previous.surface.resolved) && p.height==prior.height && p.sameTransitions(prior) &&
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
            collectDistrict(request,out);
            if(terrainCancel.stop_requested()) return;
            districtRouting(*product,*cache.surface.resolved,cache,frame);
            result->product=std::move(product);
        }
        result->parameters=p;
        return;
    }
    if constexpr(leanCache) result->curves=elevated;
    for(const auto& curve:*elevated) result->modes.push_back(curve.source.mode);
    auto& progress=*request.stages;
    progress.data=result;
    progress.elevated=elevated;
    progress.coverage=cache.coverage;
    progress.ready.store(View::curves);
    const bool sameTest=visible && reuseCuts && prior.height==p.height &&
                        !changes.changed(Stage::extrusion,Stage::groups);
    const auto publish=[&](Stage stage) {
        if constexpr(leanCache) if(stage==Stage::groups || stage==Stage::sharp) return;
        if(stage==Stage::groups) {
            result->tested=cache.surface.contacts->tested;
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
            progress.ready.store(View::volumes);
            return;
        }
        const bool sharp=stage==Stage::sharp;
        const auto view=sharp?View::sharp:View::rounded;
        const auto& sheets=sharp?cache.surface.sharp:cache.surface.rounded;
        auto& dst=sharp?result->sharp:result->rounded;
        if(visible && cache.surface.resolved==previous.surface.resolved &&
           sheets==(sharp?previous.surface.sharp:previous.surface.rounded)) {
            dst=sharp?visible->sharp:visible->rounded;
        } else if(auto lines=ri::capture(*sheets,cache.surface.resolved->resolved,view)) {
            dst=std::move(*lines);
        }
        progress.ready.store(view);
    };
    const auto* resume=&previous.surface;
    const auto* resumeVersions=&previous.key.versions;
    if(!reuseCuts) for(const auto& cell:request.prepared) {
        if(cell->key.eye==key.eye && cell->key.radius==key.radius && cell->surface.rounded) {
            resume=&cell->surface;
            resumeVersions=&cell->key.versions;
            break;
        }
    }
    if(!request.sharpSource && std::getenv("ENGINE_TEST_ROUTE_TRACE"))
        std::fprintf(stderr,"[outline-resume] x=%.1f radius=%.1f prepared=%zu rounded=%d reused=%d terrain=%llu\n",
            key.eye.x,key.radius,request.prepared.size(),int(bool(resume->rounded)),int(reuseCuts),
            static_cast<unsigned long long>(key.terrain));
    auto surface=onSharp([&]{
        const StageChanges outlineChanges{*resumeVersions,key.versions,out.stats.stages};
        auto outlines=pavement::buildStages(elevated,terrain,{},p,*resume,cache.surface,outlineChanges,
                                          terrainCancel,&memory,publish,true);
        if constexpr(leanCache) {
            auto& stage=cache.surface;
            stage.contacts.reset();
            stage.sharp.reset();
            stage.growth.reset();
            if(stage.rounded && stage.rounded!=resume->rounded) {
                auto compact=std::make_shared<pavement::Sheets>();
                compact->reserve(stage.rounded->size());
                for(const auto& sheet:*stage.rounded)
                    compact->push_back({sheet.sections,sheet.joins,{},sheet.rounded});
                stage.rounded=std::move(compact);
            }
            // The final resolved sweep drives heights and details. The
            // original tested rectangles have no consumers after fitting.
            outlines.network.tested={};
            if(stage.rounded) stage.sharpCurves=std::make_shared<const pavement::Alignments>(outlines.network.curves);
            stage.resolved.reset();
            if(request.sharpSource && stage.rounded)
                stage.resolved=std::make_shared<const Resolution>(std::move(outlines.network));
        }
        if(!request.sharpSource && !terrainCancel.stop_requested() && cache.surface.rounded) {
            // Publish an immutable handoff to the geometry worker, plus
            // a smaller entry for future overlaps after this job retires.
            if(request.preload) progress.prepared.store(std::make_shared<const PreparedCell>(cache,request,true));
            progress.rounded.store(std::make_shared<const pavement::SurfaceStages>(cache.surface));
        }
        return outlines;
    });
    if(request.sharpSource || terrainCancel.stop_requested()) return;
    if(auto rounded=progress.rounded.load()) {
        cache.surface=*rounded;
        // Use the same lattice in the starter and expanded windows so the
        // handoff preserves common seams. Rail pins and approach guides stay fixed.
        const pavement::Refinement spacing{.maxEdge=5.0,.eye=key.eye};
        surface=pavement::finishStages(std::move(surface),terrain,spacing,previous.surface,cache.surface,
                                       changes,terrainCancel,&memory,request.focus.get(),request.sheets.get());
        if(request.sheets && std::getenv("ENGINE_TEST_ROUTE_TRACE"))
            std::fprintf(stderr,"[geometry-window] solved=%zu triangulations=%zu\n",
                         surface.meshes.size(),size_t(surface.stages.triangulations));
    }
    RouteTimer timer;
    if(terrainCancel.stop_requested()) return;
    const bool sameNetwork=(cache.surface.resolved && cache.surface.resolved==previous.surface.resolved) ||
        (leanCache && reuseCuts && prior.height==p.height && p.sameTransitions(prior) &&
         !changes.changed(Stage::extrusion,Stage::transition));
    const auto* routing=sameNetwork && visible && !routingChanged
        ? visible->product.get():nullptr;
    if constexpr(leanCache) {
        // The finished drawing owns rendering and collision. Drop temporary
        // contact sweeps, triangulations and solver workspaces before caching.
        cache.surface.boundaries.reset();
        cache.surface.topology.reset();
        cache.surface.solved.reset();
    }
    cache.retained+=cache.surface.retainedBytes();
    if(surface.network.failure) {
        const auto& failure=*surface.network.failure;
        result->reason=failure.reason;
        if(std::getenv("ENGINE_TEST_ROUTE_TRACE")) {
            std::fprintf(stderr,"Failure %s at %.3f %.3f %.4f, source %llu, eye %.3f %.3f\n",failure.reason.c_str(),
                failure.position.x,failure.position.y,failure.position.z,
                static_cast<unsigned long long>(failure.source.value_or(0)),key.eye.x,key.eye.y);
            for(const auto& g:result->groups) if(g.a==g.b) {
                const auto& h=result->tested.hits[g.closest];
                std::fprintf(stderr,"Self %zu stations %.8f %.8f gap %.8f m dot %.8f sections %zu %zu hits %zu\n",
                    g.a,h.onA.distance,h.onB.distance,length(h.onA.position-h.onB.position),
                    dot(h.onA.tangent,h.onB.tangent),h.a,h.b,g.hits.size());
            }
        }
        return;
    }
    auto draw=route_draw::Drawing<SceneVertex>::pack(surface.meshes,unit,key.eye,request.focus.get(),terrainCancel);
    if(terrainCancel.stop_requested()) return;
    timer.lap("inspection-pack");
    if(!draw) {result->reason="DRAW PRECISION";return;}
    // Seal the footprint once on the worker. A later scheduling batch
    // describes replacement work, not the lifetime of this drawing.
    for(size_t i=0;i<draw->indices.size();i+=3)
        if constexpr(leanCache) result->geometryTiles.try_emplace(faceCell(draw->triangle(i)));
        else result->geometryTiles[faceCell(draw->triangle(i))].push_back(uint32_t(i));
    result->drawing=std::move(*draw);
    progress.ready.store(View::fill);
    collectDistrict(request,out);
    if(terrainCancel.stop_requested()) return;
    changes.record(Stage::routing,routing!=nullptr);
    changes.record(Stage::details,false);
    route_draw::Product district;
    if(!routing) {
        districtRouting(district,surface.network,cache,frame);
        routing=&district;
    }
    timer.lap("traffic");
    auto preparedProduct=route_draw::prepare(result->drawing,surface,terrain,water,bridges,frame,
                                        cache.coverage,terrainCancel,result->productFailure,routing);
    if(preparedProduct) {
        result->raisedFaces=std::move(preparedProduct->structures.raisedFaces);
        if(request.compactDetails) packPrisms(*result,*preparedProduct);
    }
    result->product=std::move(preparedProduct);
    if(result->product && !terrainCancel.stop_requested()) {
        result->compactDetails=request.compactDetails;
        if(!result->compactDetails) packDetails(*result);
        result->measureHeight();
    }
    timer.lap("details");
    result->reason.clear();
}


}
// Compact inspection data has a longer useful life than the much larger
// contact and surface workspaces. Keep both while memory permits.
struct Preloads {
    PreloadWorker worker;
    struct Point {
        float x,y,z;
        Point(Vec p):x(float(p.x)),y(float(p.y)),z(float(p.z)) {}
        operator Vec() const {return {x,y,z};}
    };
    struct Box {
        std::array<Point,8> corners;
        bool railway,touched;
        std::uint8_t buried;
    };
    struct Marker {Point a,b; bool self,fold;};
    struct Edge {Point a,b; bool hole;};
    struct Area {
        std::vector<Box> boxes;
        std::vector<Marker> markers;
        std::vector<Edge> edges,roundedEdges;
        XY eye{};
        bool partial=false;
        std::shared_ptr<const PreparedCell> prepared;
        struct Tile {
            std::function<void()> geometry;
            std::shared_ptr<std::atomic<std::shared_ptr<const Snapshot>>> incoming;
            std::shared_ptr<const Snapshot> mesh;
            size_t meshBytes=0;
            bool requested=false;
        };
        std::array<Tile,4> tiles;
        size_t size() const {
            return sizeof(*this)+bytes(boxes)+bytes(markers)+bytes(edges)+bytes(roundedEdges)+
                   (prepared?prepared->bytes:0)+tiles[0].meshBytes+tiles[1].meshBytes+tiles[2].meshBytes+tiles[3].meshBytes;
        }
        void capture(Cell cell,const Snapshot& s) {
            const auto centre=cellCentre(cell);
            const auto owns=[&](Vec p) {
                return std::floor(p.x/cellSide+.5)==cell.first && std::floor(p.y/cellSide+.5)==cell.second;
            };
            std::vector<bool> touched(s.tested.sections.size());
            for(auto& hit:s.tested.hits) touched[hit.a]=touched[hit.b]=true;
            for(size_t i=0;i<s.tested.sections.size();++i) {
                const auto& section=s.tested.sections[i];
                if(!owns((section.first.position+section.last.position)*.5)) continue;
                const auto& p=section.corners;
                boxes.push_back({{p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7]},
                                 s.modes[section.curve]==Mode::rail,touched[i],s.buried[i]});
            }
            const auto mark=[&](const Contact& hit,bool self) {
                if(owns(hit.onA.position)) markers.push_back({hit.onA.position,hit.onB.position,self,hit.fold});
            };
            for(const auto& hit:s.tested.hits) if(hit.fold) mark(hit,true);
            for(const auto& g:s.groups) if(!s.tested.hits[g.closest].fold) mark(s.tested.hits[g.closest],g.a==g.b);
            const auto collect=[&](const Lines& lines,std::vector<Edge>& target) {
                for(const auto& stroke:lines) {
                    // Clip the overlapping solve to its own cell. A long
                    // straight outline can have both ends outside the cell.
                    const Vec a=stroke.a,d=stroke.b-a;
                    double from=0,to=1;
                    const auto clip=[&](double p,double step) {
                        if(!step) return p>=-cellSide/2 && p<cellSide/2;
                        double lo=(-cellSide/2-p)/step,hi=(cellSide/2-p)/step;
                        if(lo>hi) std::swap(lo,hi);
                        from=std::max(from,lo);
                        to=std::min(to,hi);
                        return from<to;
                    };
                    if(clip(a.x-centre.x,d.x) && clip(a.y-centre.y,d.y))
                        target.push_back({a+d*from,a+d*to,stroke.hole});
                }
            };
            collect(s.sharp,edges);
            collect(s.rounded,roundedEdges);
        }
    };
    Key key{};
    std::shared_ptr<const Catalogue> catalogue;
    std::map<Cell,Area> ready;
    std::map<Cell,XY> visited;
    std::set<Cell> previousFootprint;
    std::vector<std::shared_ptr<const PreparedCell>> localResults;
    struct Lane {
        PreloadWorker helper;
        std::future<void> job;
    };
    struct Pool {
        std::mutex mutex;
        RouteView view;
        RouteBatch batch;
        std::vector<Cell> pending;
        std::map<Cell,std::stop_source> active;
        std::map<Cell,Area> completed;
        std::shared_ptr<pavement::SheetCache> sheets=leanCache?nullptr:std::make_shared<pavement::SheetCache>();
        ReadyGeometry<Cell> geometry;
        void moveTo(RouteView camera) {
            view=camera;
            geometry.update([camera](Cell c)->std::optional<RoutePriority>{
                const auto p=geometryCentre(c);
                const auto d=tileDistance(camera.eye.x,camera.eye.y,p.x-geometrySide/2,p.y-geometrySide/2,geometrySide);
                if(d>preloadRange*preloadRange) return {};
                return RoutePriority{d}.inView(DispatchView{camera.eye,camera.forward,camera.cosine}
                    .visible(p,.707107*geometrySide));
            });
        }
        std::function<Area(Cell,RouteView,std::stop_token)> build;
        static RoutePriority priority(Cell cell,const RouteView& view) {
            const auto c=cellCentre(cell);
            const auto d=tileDistance(view.eye.x,view.eye.y,c.x-cellSide/2,c.y-cellSide/2,cellSide);
            return RoutePriority{d}.inView(DispatchView{view.eye,view.forward,view.cosine}
                .visible(c,.707107*cellSide));
        }
        void run() {
            for(;;) {
                std::unique_lock lock(mutex);
                if(batch.due()) std::erase_if(pending,[&](Cell c){
                    return !eligible(c,view.eye) || active.contains(c) || completed.contains(c);
                });
                auto cell=takeNearest(pending,[&](Cell candidate)->std::optional<RoutePriority>{
                    if(!eligible(candidate,view.eye)) return {};
                    return priority(candidate,view);
                });
                if(!cell) return;
                const auto token=active.try_emplace(*cell).first->second.get_token();
                const auto camera=view;
                auto work=build;
                if(pending.empty()) build={};
                lock.unlock();
                Area result;
                try {result=work(*cell,camera,token);}
                catch(const std::exception& e) {
                    result.eye=camera.eye;
                    if(!token.stop_requested())
                        std::fprintf(stderr,"[sharp-preload] cell %d,%d deferred: %s\n",cell->first,cell->second,e.what());
                }
                lock.lock();
                active.erase(*cell);
                if(token.stop_requested()) continue;
                for(int i=0;i<4;++i) {
                    auto& tile=result.tiles[i];
                    if(tile.geometry) geometry.publish(geometryChild(*cell,i),std::move(tile.geometry));
                    tile.geometry={};
                }
                completed.emplace(*cell,std::move(result));
            }
        }
    };
    RouteBatch admission;
    XY lastEye{};
    std::shared_ptr<Pool> pool=std::make_shared<Pool>();
    using Lanes=std::array<Lane,routeLanes()>;
    std::unique_ptr<Lanes> lanes=std::make_unique<Lanes>();
    bool busy() const {
        return std::ranges::any_of(*lanes,[](const Lane& lane){return lane.job.valid();});
    }
    void cancelAll() {
        std::lock_guard lock(pool->mutex);
        pool->pending.clear();
        pool->completed.clear();
        pool->geometry.clear();
        if constexpr(!leanCache) pool->sheets=std::make_shared<pavement::SheetCache>();
        pool->build={};
        for(auto& [cell,token]:pool->active) token.request_stop();
    }
    size_t retained=0;
    static bool compatible(const Key& key,const Key& view) {
        return key.frame==view.frame &&
            sameProfiles(key.options,view.options) && key.options.height==view.options.height &&
            key.options.transition==view.options.transition && key.options.corner==view.options.corner &&
            std::equal(key.versions.begin(),key.versions.begin()+index(Stage::merge)+1,view.versions.begin());
    }
    bool matches(const Key& view) const {
        return key.frame==view.frame && key.inputs==view.inputs && key.terrain==view.terrain &&
               key.options==view.options && key.versions==view.versions;
    }
    // Revision counters cover the whole terrain. A recenter or a new
    // distant tile must not erase already displayed cells. Keep the last
    // sealed inspection copy until the replacement for that cell arrives.
    // Only the local worker may promote data, after content validation.
    void reset(const Key& view,std::shared_ptr<const Catalogue> source={}) {
        cancelAll();
        if(key.frame!=view.frame || source) previousFootprint.clear();
        else if(catalogue) {
            previousFootprint.clear();
            nearby(pool->view.eye,[&](Cell cell){previousFootprint.insert(cell);});
        }
        if(key.frame!=view.frame) {
            ready.clear();
            localResults.clear();
        }
        visited.clear();
        key=view;
        admission={};
        catalogue=std::move(source);
        retained=catalogue?catalogue->bytes:0;
        for(const auto& [cell,area]:ready) retained+=area.size();
        for(const auto& item:localResults) retained+=item->bytes;
    }
    ~Preloads() {cancelAll();}

    void keepLocal(std::shared_ptr<const PreparedCell> item) {
        std::erase_if(localResults,[&](const auto& old){
            if(old->key.eye!=item->key.eye || old->key.radius!=item->key.radius) return false;
            retained-=old->bytes;
            return true;
        });
        retained+=item->bytes;
        localResults.push_back(std::move(item));
    }
    // Only the active 1 km disk is requested. Entries outside that disk
    // are parked until an actual allocation needs the space.
    static bool eligible(Cell cell,XY eye) {
        return Window{cellCentre(cell),cellSide/2}.intersectsDisk(eye,sharpRadius);
    }
    template<class Visitor> void nearby(XY eye,Visitor visit) const {
        if(!catalogue) return;
        const int x=int(std::floor(eye.x/cellSide+.5)),y=int(std::floor(eye.y/cellSide+.5));
        constexpr int reach=int(sharpRadius/cellSide)+1;
        for(int j=y-reach;j<=y+reach;++j) for(int i=x-reach;i<=x+reach;++i) {
            const Cell cell{i,j};
            if(eligible(cell,eye) && catalogue->cells.contains(cell)) visit(cell);
        }
    }
    bool release(const RouteView& view) {
        auto victim=ready.end();
        auto prior=localResults.end();
        std::pair<int,double> worst{-1,0};
        for(auto it=ready.begin();it!=ready.end();++it) {
            if(eligible(it->first,view.eye)) continue;
            const auto rank=view.eviction(cellCentre(it->first),cellSide/2);
            if(rank>worst) {victim=it;worst=rank;}
        }
        for(auto it=localResults.begin();it!=localResults.end();++it) {
            const auto& area=(*it)->key;
            if(Window{area.eye,area.radius}.intersectsDisk(view.eye,geometryRadius)) continue;
            const auto rank=view.eviction(area.eye,area.radius);
            if(rank>worst) {prior=it;worst=rank;}
        }
        if(prior!=localResults.end()) {
            retained-=(*prior)->bytes;
            localResults.erase(prior);
        } else if(victim!=ready.end()) {
            retained-=victim->second.size();
            visited.erase(victim->first);
            ready.erase(victim);
        } else return false;
        return true;
    }
    void gather(Request& request) const {
        if(!matches(request.key)) return;
        if(key.versions==request.key.versions && key.options==request.key.options) request.sheets=pool->sheets;
        for(const auto& item:localResults)
            if(compatible(item->key,request.key) && Window{item->key.eye,item->key.radius+request.key.radius}.contains(request.key.eye))
                request.prepared.push_back(item);
        for(const auto& [cell,area]:ready) {
            if(area.prepared && compatible(area.prepared->key,request.key) &&
               Window{cellCentre(cell),request.key.radius+cellSolveRadius}.contains(request.key.eye))
                request.prepared.push_back(area.prepared);
        }
    }
    void poll(const Key& live,const RouteView& view,Statistics& stats,size_t budget) {
        if(!matches(live)) {
            // Keep the source index and the published tiles while replacing
            // work for changed settings, including geometry-only controls.
            const bool sameSource=key.frame==live.frame && key.inputs==live.inputs && key.terrain==live.terrain &&
                key.versions[index(Stage::source)]==live.versions[index(Stage::source)] &&
                key.versions[index(Stage::trace)]==live.versions[index(Stage::trace)];
            reset(live,sameSource?catalogue:nullptr);
            if(sameSource) for(auto& [cell,area]:ready) for(auto& tile:area.tiles) {
                tile.incoming.reset();
                tile.requested=false;
            }
        }
        std::map<Cell,Area> completed;
        {
            std::lock_guard lock(pool->mutex);
            pool->moveTo(view);
            for(auto& [cell,token]:pool->active)
                if(!eligible(cell,view.eye)) token.request_stop();
            std::erase_if(pool->pending,[&](Cell cell){return !eligible(cell,view.eye);});
            completed.swap(pool->completed);
        }
        for(auto& lane:*lanes) if(lane.job.valid() &&
           lane.job.wait_for(std::chrono::seconds(0))==std::future_status::ready) lane.job.get();
        for(auto& [pending,area]:completed) {
            visited[pending]=area.eye;
            if(!area.roundedEdges.empty() || (area.prepared && area.prepared->surface.rounded) ||
               (!area.boxes.empty() && !ready.contains(pending))) {
                auto& slot=ready[pending];
                if(slot.prepared || !slot.boxes.empty() || !slot.edges.empty()) retained-=slot.size();
                for(int i=0;i<4;++i) {
                    auto& child=area.tiles[i];
                    child.mesh=slot.tiles[i].mesh;
                    child.meshBytes=slot.tiles[i].meshBytes;
                }
                retained+=area.size();
                slot=std::move(area);
            }
        }
        for(auto& [cell,area]:ready) for(auto& tile:area.tiles) if(tile.incoming) {
            if(auto mesh=tile.incoming->exchange({})) {
                retained-=tile.meshBytes;
                if(mesh->product || !tile.mesh) {
                    tile.meshBytes=footprint(*mesh);
                    tile.mesh=std::move(mesh);
                }
                tile.incoming.reset();
                retained+=tile.meshBytes;
            } else if(tile.incoming.use_count()==1 && !tile.incoming->load()) {
                tile.incoming.reset();
                if(!geometryEligible(geometryChild(cell,int(&tile-area.tiles.data())),view.eye))
                    tile.requested=false;
            }
        }
        while(retained>budget && release(view)) ++stats.evictions;
        // Like TileMemory, a low free-memory sample by itself evicts nothing.
        // Reclaim on actual allocation pressure, or pause speculation.
        stats.sharpAreas=stats.sharpTotal=0;
        nearby(view.eye,[&](Cell cell){
            ++stats.sharpTotal;
            // Old cells remain visible during refresh but must not signal
            // that the new generation can already promote their results.
            auto found=ready.find(cell);
            if(found==ready.end() || !found->second.prepared) return;
            const auto& cached=found->second.prepared->key;
            if(compatible(cached,live) && cached.inputs==live.inputs && cached.terrain==live.terrain)
                ++stats.sharpAreas;
        });
        stats.sharpBytes=retained;
    }
    std::map<XY,TileState> preview(const RouteView& view) const {
        std::map<XY,TileState> result;
        for(auto cell:previousFootprint) if(eligible(cell,view.eye))
            result[cellCentre(cell)]=TileState::waiting;
        nearby(view.eye,[&](Cell cell){
            const auto it=ready.find(cell);
            const bool valid=it!=ready.end() && it->second.prepared &&
                compatible(it->second.prepared->key,key) &&
                it->second.prepared->key.terrain==key.terrain && it->second.prepared->key.inputs==key.inputs;
            result[cellCentre(cell)]=valid?TileState::finished:TileState::waiting;
        });
        std::lock_guard lock(pool->mutex);
        for(auto cell:pool->pending) result[cellCentre(cell)]=TileState::waiting;
        for(const auto& [cell,token]:pool->active)
            if(!token.stop_requested()) result[cellCentre(cell)]=TileState::processing;
        for(const auto& [cell,area]:pool->completed)
            if(area.prepared) result[cellCentre(cell)]=TileState::finished;
        if(catalogue) for(auto& [p,state]:result) {
            if(state!=TileState::waiting) continue;
            const Cell cell{int(std::round(p.x/cellSide)),int(std::round(p.y/cellSide))};
            auto it=catalogue->cells.find(cell);
            if(it==catalogue->cells.end()) continue;
            for(auto id:it->second) {
                const auto n=catalogue->inner->ways.size();
                if(!catalogue->horizontal->ready(id<n?catalogue->inner->ways[id]:catalogue->outer.ways[id-n])) {
                    state=TileState::blocked;
                    break;
                }
            }
        }
        // Keep sealed outlines visible across input refreshes.
        for(const auto& [cell,area]:ready) if(area.prepared && eligible(cell,view.eye))
            result.try_emplace(cellCentre(cell),TileState::finished);
        return result;
    }
    void schedule(Request request,const RouteView& view,const std::shared_ptr<Cache>& local,
                  const SolveMemory::Available& available,size_t budget) {
        if(!catalogue || catalogue->bytes>=budget) return;
        if(!admission.due(view.eye!=lastEye)) return;
        lastEye=view.eye;
        const auto limit=available?available()/(192u*1024*1024):lanes->size();
        const bool room=retained<budget || std::ranges::any_of(ready,[&](const auto& entry){
            return !eligible(entry.first,view.eye);
        });
        std::vector<Cell> candidates;
        nearby(view.eye,[&](Cell cell) {
            auto slot=ready.find(cell);
            if(!room && slot==ready.end()) return;
            if(slot!=ready.end()) for(int i=0;i<4;++i) {
                if(!slot->second.tiles[i].requested && geometryEligible(geometryChild(cell,i),view.eye)) {
                    candidates.push_back(cell);
                    return;
                }
            }
            const auto seen=visited.find(cell);
            if(seen!=visited.end() && Window{seen->second,travelMargin}.contains(view.eye)) return;
            if(slot!=ready.end() && !slot->second.partial && slot->second.prepared &&
               compatible(slot->second.prepared->key,key) &&
               slot->second.prepared->key.inputs==key.inputs && slot->second.prepared->key.terrain==key.terrain) return;
            candidates.push_back(cell);
        });
        std::unique_lock lock(pool->mutex);
        std::erase_if(candidates,[&](Cell c){return pool->active.contains(c) || pool->completed.contains(c);});
        pool->moveTo(view);
        pool->pending=std::move(candidates);
        if(pool->pending.empty() || !limit) {
            pool->pending.clear();
            pool->build={};
            return;
        }
        // Capture immutable inputs once. Each worker builds a private
        // request only after it has claimed a cell.
        request.key.radius=sharpRadius;
        gather(request);
        request.sheets=pool->sheets;
        pool->build=[base=std::make_shared<Request>(std::move(request)),source=catalogue,local,available]
                    (Cell cell,RouteView camera,std::stop_token token) {
            Request input{base->key,base->frame,base->terrainBase_m,{}, {}, {},base->outer,base->native,
                          base->fine,base->indices,token,{},base->budget,std::make_shared<StageDelivery>()};
            input.key.eye=cellCentre(cell);
            input.key.radius=cellSolveRadius;
            input.disk=Window{camera.eye,sharpRadius};
            input.terrainContent=base->terrainContent;
            for(const auto& item:base->prepared)
                if(Window{item->key.eye,item->key.radius+cellSolveRadius}.contains(input.key.eye))
                    input.prepared.push_back(item);
            const bool near=camera.eviction(input.key.eye,cellSide/2).first==0;
            Area area;
            for(int i=0;i<4;++i) area.tiles[i].requested=geometryEligible(geometryChild(cell,i),camera.eye);
            if(input.cancel.stop_requested()) return area;
            area.eye=input.disk->centre;
            const auto centre=cellCentre(cell);
            const auto farEdge=[&](XY eye) {
                return std::hypot(std::abs(centre.x-eye.x)+cellSide/2,std::abs(centre.y-eye.y)+cellSide/2);
            };
            area.partial=farEdge(area.eye)>sharpRadius;
            input.sharpSource=source->sources(cell,input.frame);
            input.plans=source->horizontal;
            if(input.cancel.stop_requested()) return area;
            const bool hot=local && local->source && input.sharpSource==source->inner &&
                           local->district && local->paint && (local->source==source->inner ||
                           (local->source->ways==source->inner->ways && local->source->water==source->inner->water));
            if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                std::fprintf(stderr,"[sharp-cell] %d,%d near=%d hot=%d local=%d inner=%d\n",
                    cell.first,cell.second,int(near),int(hot),int(bool(local)),int(input.sharpSource==source->inner));
            if(hot && local->key.options==input.key.options && local->key.versions==input.key.versions &&
               local->surface.rounded && farEdge(local->key.eye)<=local->key.radius) {
                if(auto current=local->snapshot.lock();current && !current->rounded.empty()) {
                    area.capture(cell,*current);
                    for(const auto& item:input.prepared)
                        if(item->key.eye==local->key.eye && item->key.radius==local->key.radius &&
                           item->key.terrain==input.key.terrain && item->key.inputs==input.key.inputs &&
                           item->surface.rounded==local->surface.rounded) {
                            area.prepared=item;
                            return area;
                        }
                    // A restored mesh can outlive its compact outline entry.
                    // scheduleWide validated its current terrain and source.
                    // Never mark an inspection-only copy as fully prepared.
                    auto restored=std::make_shared<PreparedCell>(*local,input);
                    restored->key.terrain=input.key.terrain;
                    restored->key.inputs=input.key.inputs;
                    area.prepared=std::move(restored);
                    return area;
                }
            }
            if(hot) {
                input.sharpSource=local->source;
                input.sharpPaint=local->paint;
            }
            Completed done;
            SolveMemory memory(available);
            // The terrain is the same as the local solve. Reuse complete
            // way traces in the overlap, then cut and intersect this window.
            const Cache cold;
            generate(input,hot?*local:cold,done,memory);
            if(input.cancel.stop_requested()) return area;
            const auto& snapshot=*done.snapshot;
            area.capture(cell,snapshot);
            if(done.cache.surface.rounded || !done.cache.curves.empty())
                area.prepared=std::make_shared<PreparedCell>(done.cache,input);
            auto& stages=done.cache.surface;
            if(stages.rounded && stages.resolved && !stages.resolved->failure &&
               Pool::priority(cell,camera).distance<=preloadRange*preloadRange) {
                // A connected sheet can cross several child tiles. Solve its
                // constraints once, on demand, without waiting for other sheets.
                struct SharedSheet {
                    std::once_flag once;
                    std::optional<pavement::Mesh> mesh;
                };
                auto shared=std::make_shared<std::vector<SharedSheet>>(stages.rounded->size());
                stages.contacts.reset();
                stages.sharp.reset();
                stages.growth.reset();
                auto sourceStages=std::make_shared<const pavement::SurfaceStages>(std::move(stages));
                for(int child=0;child<4;++child) {
                    auto& part=area.tiles[child];
                    if(!part.requested) continue;
                    const auto origin=geometryCentre(geometryChild(cell,child));
                    std::vector<size_t> relevant;
                    for(size_t id=0;id<sourceStages->rounded->size();++id) {
                        const auto& sheet=sourceStages->rounded->at(id);
                        if(sheet.rounded.loops.empty() || sheet.rounded.loops.front().empty()) continue;
                        auto lo=sheet.rounded.loops.front().front(),hi=lo;
                        for(const auto& ring:sheet.rounded.loops) for(auto p:ring) {
                            lo.x=std::min(lo.x,p.x); lo.y=std::min(lo.y,p.y);
                            hi.x=std::max(hi.x,p.x); hi.y=std::max(hi.y,p.y);
                        }
                        if(hi.x>=origin.x-geometrySide/2 && lo.x<origin.x+geometrySide/2 &&
                           hi.y>=origin.y-geometrySide/2 && lo.y<origin.y+geometrySide/2) relevant.push_back(id);
                    }
                    if(relevant.empty()) continue;
                    part.incoming=std::make_shared<std::atomic<std::shared_ptr<const Snapshot>>>();
                    part.geometry=[incoming=part.incoming,sourceStages,shared,relevant=std::move(relevant),
                                   ground=done.cache.terrain,sheets=base->sheets,centre=origin,available,token,
                                   water=done.cache.water,frame=input.frame,options=input.key.options]() {
                        pavement::Surface result;
                        result.network=*sourceStages->resolved;
                        for(auto id:relevant) {
                            if(token.stop_requested()) return;
                            auto& slot=shared->at(id);
                            const auto& sheet=sourceStages->rounded->at(id);
                            std::call_once(slot.once,[&]{
                                auto one=*sourceStages;
                                one.rounded=std::make_shared<const pavement::Sheets>(pavement::Sheets{sheet});
                                pavement::Surface surface;
                                surface.network=*one.resolved;
                                SolveMemory scratch(available);
                                StageRecords stats{};
                                Versions versions{};
                                auto solved=pavement::finishStages(std::move(surface),*ground,{.maxEdge=5.0,.eye=centre},{},
                                    one,{versions,versions,stats},token,&scratch,nullptr,sheets.get(),true);
                                if(one.solved && !solved.meshes.empty()) slot.mesh=std::move(solved.meshes.front());
                            });
                            if(!slot.mesh) return;
                            result.sheets.push_back(sheet);
                            result.meshes.push_back(*slot.mesh);
                        }
                        if(!token.stop_requested()) {
                            auto drawing=route_draw::Drawing<SceneVertex>::pack(result.meshes,unit,centre,nullptr,token);
                            if(!drawing || token.stop_requested()) return;
                            auto tile=std::make_shared<Snapshot>();
                            tile->centre=centre;
                            tile->radius=geometrySide/2;
                            tile->cell=true;
                            tile->parameters=options;
                            tile->drawing=std::move(*drawing);
                            BridgeSettings bridge;
                            bridge.clearance=options.clearance;
                            bridge.shortClearance=options.shortClearance;
                            bridge.approach=options.longRun;
                            bridge.shortApproach=options.shortRun;
                            bridge.maxApproachSlope=options.roadSlope/100;
                            bridge.railApproachSlope=options.railSlope/100;
                            // Traffic belongs to the district. Only keep packed
                            // details and tile-local support after preparation.
                            static const auto empty=[]{
                                auto p=std::make_shared<route_draw::Product>();
                                p->connections=std::make_shared<const Graph>();
                                p->traffic=std::make_shared<const traffic::Roads>();
                                return p;
                            }();
                            auto product=route_draw::prepare(tile->drawing,result,*ground,*water,bridge,frame,
                                                             {},token,tile->productFailure,empty.get());
                            if(product) {
                                tile->raisedFaces=std::move(product->structures.raisedFaces);
                                packPrisms(*tile,*product);
                                tile->product=std::move(product);
                                packDetails(*tile);
                                tile->product=empty;
                            }
                            keepGeometryTile(*tile);
                            tile->measureHeight();
                            if(!token.stop_requested() && !tile->drawing.indices.empty()) incoming->store(std::move(tile));
                        }
                        if(std::getenv("ENGINE_TEST_ROUTE_TRACE"))
                            std::fprintf(stderr,"[geometry-cell] %.0f %.0f solved=%zu\n",
                                         centre.x,centre.y,result.meshes.size());
                    };
                }
            }
            return area;
        };
        auto active=std::ranges::count_if(*lanes,[](const Lane& lane){return lane.job.valid();});
        for(auto& lane:*lanes) {
            if(size_t(active)>=limit || size_t(active)>=pool->pending.size()+pool->active.size()) break;
            if(lane.job.valid()) continue;
            lane.job=lane.helper.submit([state=pool]{state->run();});
            ++active;
        }
    }
};
void displayPreloads(const Inspection& frame,View view,const Camera& camera) {
    const auto& wide=*frame.wide;
    const auto outsideLocal=[&](Vec p) {
        const double radius=frame.outlines?frame.outlineRadius:frame.data?frame.data->radius:0;
        if(!radius) return true;
        if(radius>=preloadRange) return std::hypot(frame.centre.x-p.x,frame.centre.y-p.y)>radius;
        return !Window{frame.centre,radius}.contains(p.xy());
    };
    for(const auto& [cell,area]:wide.ready) {
        const auto centre=cellCentre(cell);
        const auto v=camera.view({centre.x,centre.y,camera.eye.z});
        // Conservative horizontal culling for a level camera. For a
        // pitched camera the individual segments perform the clipping.
        if(std::abs(camera.forward.z)<.01 && v.z< -cellSide) continue;
        if(view==View::sharp || view==View::rounded) {
            for(const auto& e:view==View::sharp?area.edges:area.roundedEdges) {
                const Vec a=e.a,b=e.b;
                if(outsideLocal((a+b)*.5)) camera.edge(a,b,e.hole?inside:outside,2);
            }
            continue;
        }
        for(const auto& box:area.boxes) {
            const auto& p=box.corners;
            const auto mid=[&](int i){return (Vec(p[i])+Vec(p[i+3]))*.5;};
            const auto a=mid(0),b=mid(4);
            if(!outsideLocal((a+b)*.5)) continue;
            const auto colour=box.railway?rail:road;
            const auto wire=[&](int i,int j) {
                auto c=colour;
                if((box.buried&(1<<i)) && (box.buried&(1<<j))) c.a=55;
                camera.edge(p[i],p[j],c);
            };
            for(int j=0;j<4;++j) {
                constexpr int next[]{1,3,0,2};
                wire(j,j+4);
                for(int k:{0,4}) wire(j+k,next[j]+k);
                if(box.touched) camera.edge(Vec(p[j])*.925+a*.075,Vec(p[j+4])*.925+b*.075,hit,1.3f);
            }
        }
        if(view==View::volumes) for(const auto& m:area.markers) {
            const Vec a=m.a,b=m.b;
            if(!outsideLocal(a)) continue;
            camera.edge(a,b,hit);
            camera.diamond(a,m.self,m.fold);
            if(length(a-b)>1e-6) camera.diamond(b,m.self,m.fold);
        }
    }
    if(frame.outlines) drawOutline(*frame.outlines,camera);
}
double Inspection::volumeHeight() const {
    if(data) return 2*data->tested.halfHeight;
    return wide?wide->key.options.height:0;
}
struct Worker {
    std::shared_ptr<world::routes::RouteFocus> focus=std::make_shared<world::routes::RouteFocus>();
    // Destruction joins consumers before the queues that supply them.
    std::atomic<std::shared_ptr<const CurveCache>> curves;
    std::shared_ptr<const route_draw::PaintPlan> framePaint;
    PreloadWorker curveWorker;
    std::stop_source curveStop{std::nostopstate};
    Preloads wide;
    PreloadWorker geometryWorker{false};
#ifdef ENGINE_ROUTE_PREVIEW
    std::shared_ptr<const Snapshot> fixture;
#endif
    bool streaming=false;
    bool fullWindow=false,menu=false;
    // The 64 m trigger starts the next window. It must not also kill a
    // useful full-radius solve every few seconds while driving towards its edge.
    bool advancing(const Key& job,const Key& live) const {
        if(!streaming || job.radius<preloadRange || job.frame!=live.frame ||
           job.inputs!=live.inputs || job.terrain!=live.terrain ||
           job.options!=live.options || job.versions!=live.versions) return false;
        const auto distance=[&](XY p){return std::hypot(p.x-live.eye.x,p.y-live.eye.y);};
        const auto offset=distance(job.eye);
        return offset<=job.radius/2 && (!publication.current() ||
            job.radius-offset>publication.current()->radius-distance(displayCentre));
    }
    bool intermediate=false;
    XY intermediateEye{};
    route_draw::Publication publication,vehicleSupport;
    XY displayCentre{};
    route_draw::Publication::Revision uploaded;
    std::function<void(std::stop_token)> admission;
    SolveMemory::Available processAvailable;
    size_t budget=cacheLimit;
    Parameters options=settings();
    Versions versions{};
    Key published{},pending{};
    std::optional<std::uint64_t> publishedTerrain;
    Statistics stats{};
    std::shared_ptr<const Snapshot> current;
    std::shared_ptr<Cache> cache;
    struct Parked {
        Key key;
        std::shared_ptr<const Snapshot> snapshot;
        std::shared_ptr<Cache> cache;
        size_t active;
    };
    std::vector<Parked> inactive;
    // GPU residency outlives the most recent publication and its workspace.
    std::vector<Scene::RouteRevision> resident;
    bridge_layout::RoadPaintWindow combinedPaint{},paintBase{};
    bool paintDirty=true;
    void remember(const Scene::RouteRevision& next) {
        std::erase_if(resident,[&](const auto& old){
            if(old==next) return true;
            if(old->centre==next->centre && old->radius<=next->radius) return true;
            const double extent=old->radius<preloadRange?std::sqrt(2.)*old->radius:old->radius;
            return next->radius>=preloadRange &&
                std::hypot(old->centre.x-next->centre.x,old->centre.y-next->centre.y)+extent<=next->radius;
        });
        resident.insert(resident.begin(),next);
        paintDirty=true;
    }
    std::optional<std::uint64_t> focusFrame;
    RouteView view;
    std::stop_source stop{std::nostopstate};
    std::future<Completed> job;
    std::shared_ptr<StageDelivery> pendingStages;
    std::chrono::steady_clock::time_point retryAt{};
    bool overlapsDisplay(XY eye) const {
        const auto& active=publication.current();
        return active && Window{displayCentre,active->radius+preloadRange}.contains(eye);
    }
    bool protectsDetail(XY eye) const {
        return overlapsDisplay(eye) && publication.current()->radius>=preloadRange;
    }
    bool enoughCoverage(const Key& area,XY eye) const {
        if(!protectsDetail(eye)) return true;
        return area.radius>=preloadRange;
    }
    void park() {
        if(current) inactive.push_back({published,std::move(current),std::move(cache),stats.activeBytes});
        stats.activeBytes=0;
    }
    bool releaseOne() {
        if(inactive.empty()) return false;
        auto victim=inactive.end();
        std::pair<int,double> worst{-1,0};
        for(auto it=inactive.begin();it!=inactive.end();++it) {
            const auto& area=it->key;
            if(std::ranges::find(resident,it->snapshot)!=resident.end()) continue;
            if(area.radius>=preloadRange && Window{area.eye,area.radius}.intersectsDisk(view.eye,geometryRadius)) continue;
            const auto rank=view.eviction(area.eye,area.radius);
            if(rank>worst) {victim=it;worst=rank;}
        }
        if(victim==inactive.end()) return false;
        inactive.erase(victim);
        ++stats.evictions;
        return true;
    }
    size_t retained() const {
        // Adjacent windows often share all three large immutable inputs.
        std::set<const void*> seen;
        const auto charge=[&](const std::shared_ptr<Cache>& item)->size_t {
            if(!item) return 0;
            size_t n=item->retained;
            if(!seen.insert(item->terrain.get()).second) n-=item->terrainBytes;
            if(!seen.insert(item->source.get()).second) n-=item->sourceBytes;
            if(!seen.insert(item->district.get()).second) n-=item->districtBytes;
            return n;
        };
        size_t total=charge(cache)+stats.activeBytes;
        for(auto& area:inactive) total+=charge(area.cache)+area.active;
        return total;
    }
    void trim(bool inspecting) {
        while(!inactive.empty() && retained()>budget) {
            if(releaseOne()) continue;
            // Keep the finished geometry, shed only duplicate workspaces.
            auto item=std::ranges::find_if(inactive,[](const Parked& area){return bool(area.cache);});
            if(item==inactive.end()) break;
            item->cache.reset();
        }
        if(cache && cache->retained>budget) {
            cache.reset();
            ++stats.evictions;
        }
        if(!inspecting && !streaming && current && retained()>budget) {
            current.reset();
            stats.activeBytes=0;
            ++stats.evictions;
        }
        stats.cacheBytes=retained();
        if(stats.cacheBytes>budget) stats.cacheBytes-=stats.activeBytes;
    }
    // A parked window or a content-equivalent revision may have reused
    // the original worker result without running the curve job again.
    void restoreCurves() {
        if(!streaming || !cache || !cache->catalogue || !cache->paint || !cache->district) return;
        auto prior=curves.load();
        if(prior && prior->data.paint==cache->paint && prior->key.inputs==published.inputs &&
           prior->key.terrain==published.terrain) return;
        curves.store(std::make_shared<const CurveCache>(CurveCache{
            published,{cache->catalogue,cache->district,cache->paint}}));
    }
    void recall(const Key& key) {
        std::erase_if(inactive,[&](const Parked& area){return area.key.frame!=key.frame;});
        if(current && published.nearby(key) && enoughCoverage(published,key.eye)) return;
        // A match from another terrain or source revision supplies
        // candidate subresults only. covers() still gates publication.
        // A larger disk can retain several revisions at the same centre.
        // Prefer a complete current revision over an older reusable input.
        auto match=std::ranges::find_if(inactive,[&](const Parked& area){
            return area.key.covers(key) && enoughCoverage(area.key,key.eye);
        });
        if(match==inactive.end()) match=std::ranges::find_if(inactive,[&](const Parked& area){
            return area.key.nearby(key) && enoughCoverage(area.key,key.eye);
        });
        if(match==inactive.end()) return;
        auto area=std::move(*match);
        inactive.erase(match);
        park();
        intermediate=false;
        published=area.key;
        cache=std::move(area.cache);
        current=std::move(area.snapshot);
        publishedTerrain=cache?std::optional{cache->content.terrain}:std::nullopt;
        stats.activeBytes=area.active;
        if(published.covers(key)) {
            restoreCurves();
            ++stats.windowHits;
            ++stats.reused;
        }
    }
    ~Worker() {
        curveStop.request_stop();
        stop.request_stop();
        wide.cancelAll();
        if(job.valid()) job.wait();
    }
};
}

void Scene::enableRouteStreaming(std::function<void(std::stop_token)> admission,
                                       std::function<std::size_t()> processAvailable,bool fullWindow) {
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    routeWorker->fullWindow=fullWindow;
    routeWorker->streaming=true;
    routeWorker->admission=std::move(admission);
    routeWorker->processAvailable=std::move(processAvailable);
}

void Scene::routeUploadStatus(std::size_t allocated,bool deferred) {
    auto& stats=routeWorker->stats;
    stats.pendingUploadBytes=allocated;
    stats.deferred|=deferred;
}

void Scene::setRouteCacheBudget(std::size_t bytes) {
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    routeWorker->budget=std::min(bytes,route_inspection::cacheLimit);
    routeWorker->trim(inspectNetwork);
}

world::routes::Parameters Scene::routeParameters() const {
    return routeWorker?routeWorker->options:route_inspection::settings();
}

bool Scene::setRouteParameters(const world::routes::Parameters& parameters) {
    for(const auto& control:world::routes::controls)
        if(!control.valid(parameters.*control.field)) return false;
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    routeWorker->options=parameters;
    return true;
}

void Scene::invalidateRouteStage(world::routes::Stage stage) {
    if(stage==world::routes::Stage::count) return;
    if(!routeWorker) routeWorker=std::make_shared<route_inspection::Worker>();
    ++routeWorker->versions[world::routes::index(stage)];
}

void Scene::inspectRoutes(bool enabled) {
    if(enabled==inspectNetwork) return;
    inspectNetwork=enabled;
    if(!routeWorker) return;
    if(enabled) {
        if(routeSnapshot()) ++routeWorker->stats.reused;
    } else routeWorker->trim(false);
}

route_inspection::Statistics Scene::routeStatistics() const {
    return routeWorker?routeWorker->stats:route_inspection::Statistics{};
}

static world::routes::XY routePreloadEye(const Scene& scene) {
    constexpr double scale=test_stand::unitsPerMeter;
    const auto eye=scene.preloadPosition();
    return {eye.x/scale,eye.y/scale};
}

bool Scene::hasRouteTerrain() const {
    return terrainLod==0 && terrainCenter && terrainCenter->zoom==world::routes::elevationZoom &&
           terrainTiles.contains(*terrainCenter);
}

const route_inspection::Snapshot* Scene::routeSnapshot() const {
    if(!inspectNetwork) return nullptr;
    if(!presentingRoutes) {
        if(!routeWorker) return nullptr;
        const route_inspection::Key view{routeEpoch,terrainGeneration,routeInputRevision,
                                         routePreloadEye(*this),{}};
        return routeWorker->published.sameArea(view) || (!hasRouteTerrain() && routeWorker->published.nearby(view))?
               routeWorker->current.get():nullptr;
    }
    if(auto active=publishedRoutes()) return active;
    const auto candidate=routeCandidate();
    return candidate && !candidate->product ? candidate.get() : nullptr;
}

#ifdef ENGINE_ROUTE_PREVIEW
void Scene::previewRouteCase(std::shared_ptr<const route_inspection::Snapshot> fixture) {
    routeWorker->fixture=std::move(fixture);
}
#endif

std::shared_ptr<const route_inspection::Snapshot> Scene::routeCandidate() const {
#ifdef ENGINE_ROUTE_PREVIEW
    if(routeWorker && routeWorker->fixture) return routeWorker->fixture;
#endif
    if(!routeWorker || !routeWorker->current) return {};
    const route_inspection::Key key{routeEpoch,terrainGeneration,routeInputRevision,
                                    routePreloadEye(*this),routeWorker->options,routeWorker->versions};
    const auto& prior=routeWorker->published;
    const bool retain=!hasRouteTerrain() && prior.nearby(key) && prior.options==key.options &&
                      prior.versions==key.versions && routeWorker->current->product;
    const bool advancing=routeWorker->intermediate && routeWorker->advancing(prior,key) &&
        world::routes::Window{routeWorker->intermediateEye,route_inspection::travelMargin}.contains(key.eye);
    return (retain || advancing || prior.covers(key)) && routeWorker->enoughCoverage(prior,key.eye)?
           routeWorker->current:nullptr;
}

route_inspection::Inspection Scene::routeInspection(route_inspection::View view) const {
    namespace ri=route_inspection;
    if(!inspectNetwork || !routeWorker || view==ri::View::normal || !ri::enabled(view)) return {};
    if(ri::statusOnly(view)) return {nullptr,nullptr,{},true};
    const auto& w=*routeWorker;
    const ri::Key key{routeEpoch,terrainGeneration,routeInputRevision,
                      routePreloadEye(*this),w.options,w.versions};
    const auto inspect=[&](ri::Inspection frame) {
        if(view!=ri::View::fill) return frame;
        frame.include(frame.data);
        if(w.published.frame==routeEpoch && w.current && w.current->available(view)) frame.include(w.current);
        for(const auto& item:w.resident) frame.include(item);
        if(w.wide.key.frame==routeEpoch) for(const auto& [cell,area]:w.wide.ready) {
            for(const auto& child:area.tiles) frame.include(child.mesh);
        }
        frame.ready=frame.ready || !frame.fill.empty();
        return frame;
    };
    // The first mode uses the complete, uncut worker atlas, including
    // strokes covered by the active mesh. Keep its ownership for this frame.
    if(view==ri::View::curves && w.streaming) {
        if(auto curves=w.curves.load();curves && curves->key.frame==key.frame) {
            const auto& paint=curves->data.paint;
            ri::Inspection frame{nullptr,&paint->uncut,{},true};
            frame.curvePaint={paint,frame.coverage};
            return frame;
        }
    }
    const auto* wide=(view==ri::View::volumes || view==ri::View::sharp || view==ri::View::rounded) &&
        w.wide.key.frame==key.frame && !w.wide.ready.empty()?&w.wide:nullptr;
    ri::Inspection fallback;
    if((view==ri::View::sharp || view==ri::View::rounded) && w.streaming) {
        // A sealed local union and the surrounding clipped cells are
        // owned by the sharp worker cache, independently of mesh upload.
        for(auto it=w.wide.localResults.rbegin();it!=w.wide.localResults.rend();++it) {
            const auto& item=*it;
            const auto& lines=view==ri::View::sharp?item->sharpLines:item->roundedLines;
            if(item->key.frame!=key.frame || lines.empty() ||
               !world::routes::Window{item->key.eye,item->key.radius}.contains(key.eye)) continue;
            ri::Inspection frame{nullptr,nullptr,{},true,&w.wide,item->key.eye};
            frame.outlines={item,&lines};
            frame.outlineRadius=item->key.radius;
            frame.outlineParameters=item->key.options;
            if(ri::Preloads::compatible(item->key,key)) return frame;
            // Keep the last outline during a rebuild, but let a matching
            // worker stage or restored snapshot supersede stale settings.
            if(!fallback.outlines) fallback=std::move(frame);
        }
    }
    if(w.job.valid() && !w.stop.stop_requested() && w.pending.covers(key) && w.pendingStages) {
        const auto& stage=*w.pendingStages;
        const auto ready=stage.ready.load();
        if(ready>=view) {
            if(ready==ri::View::curves)
                return {stage.data.get(),&stage.coverage,*stage.elevated,true,wide,w.pending.eye};
            if(stage.data->available(view)) return inspect({stage.data.get(),&stage.coverage,{},true,wide,w.pending.eye});
        }
    }
    const auto candidate=routeCandidate();
    if(candidate && candidate->available(view))
        return inspect({candidate.get(),candidate->product?&candidate->product->coverage:nullptr,{},true,wide,w.published.eye});
    if(fallback.outlines) return fallback;
    const auto* active=routeSnapshot();
    if(active && active->available(view)) return inspect({active,nullptr,{},true,wide,w.displayCentre});
    if(wide) return {nullptr,nullptr,{},true,wide};
    return inspect({candidate?candidate.get():active});
}

route_inspection::TileMap Scene::routeTiles(route_inspection::View mode,
                                                 const route_inspection::Inspection& frame) const {
    namespace ri=route_inspection;
    using world::routes::TileState;
    if(!routeWorker || mode==ri::View::normal || !ri::enabled(mode)) return {};
    const auto& w=*routeWorker;
    const bool uploads=mode==ri::View::uploads;
    const bool curves=mode==ri::View::curves,geometry=mode==ri::View::fill || ri::statusOnly(mode);
    using Point=world::routes::XY;
    std::map<Point,TileState> tiles;
    std::set<Point> grid,refresh;
    const auto cached=[&](Point p){
        if(tiles[p]==TileState::processing) refresh.insert(p);
        tiles[p]=TileState::finished;
    };
    const auto project=[&](Point p)->Point{
        const double side=world::tileSide(world::routes::elevationZoom);
        p.x-=side*std::floor(p.x/side);
        p.y=std::clamp(p.y,0.,side-1.e-6);
        const auto local=terrainFrame().toLocal(world::tileCoordinate(
            {world::routes::elevationZoom,int(p.x),int(p.y)},p.x-int(p.x),p.y-int(p.y)));
        return {local.east_m,local.north_m};
    };
    const double radius=uploads?world::routes::uploadRadius:geometry?ri::preloadRange:world::routes::sharpRadius;
    const auto inRange=[&](Point p){
        return world::routes::Window{p,(geometry?ri::geometrySide:ri::cellSide)/2}.intersectsDisk(w.view.eye,radius);
    };
    if(uploads) tiles=frame.uploads;
    else if(!curves && !geometry) tiles=w.wide.preview(w.view);
    else {
        for(auto [point,state]:w.focus->preview(curves)) {
            auto p=point;
            if(curves) p=project(p);
            if(geometry) {
                // Finishing one sheet or contact-index job does not mean
                // there is a drawable triangle in this display cell.
                if(state==TileState::finished) continue;
                p=world::routes::geometryTileCentre(p);
                if(!inRange(p)) continue;
            }
            tiles[p]=std::max(tiles[p],state);
        }
        if(geometry) {
            for(auto [p,state]:w.wide.preview(w.view)) {
                const ri::Cell parent{int(std::round(p.x/ri::cellSide)),int(std::round(p.y/ri::cellSide))};
                for(int i=0;i<4;++i) {
                    const auto child=ri::geometryCentre(ri::geometryChild(parent,i));
                    if(!inRange(child)) continue;
                    if(state!=TileState::finished) tiles.try_emplace(child,TileState::blocked);
                }
            }
            w.wide.pool->geometry.preview([&](ri::Cell cell,TileState state){
                tiles[ri::geometryCentre(cell)]=state;
            });
        }
    }
    if(curves) {
        constexpr int scale=world::routes::curveTileSide;
        const auto eye=w.focus->read(true);
        for(int y=-1;y<=1;++y) for(int x=-1;x<=1;++x)
            grid.insert(project({scale*(std::floor(eye.x/scale)+x+.5),scale*(std::floor(eye.y/scale)+y+.5)}));
        // A z13 atlas page contains four independent z14 curve jobs.
        const auto visit=[&](world::TileKey key,auto show) {
            const double side=std::ldexp(1.,world::routes::elevationZoom-key.zoom);
            for(double y=0;y<side;y+=scale) for(double x=0;x<side;x+=scale)
                show(project({scale*(std::floor((key.x*side+x)/scale)+.5),
                              scale*(std::floor((key.y*side+y)/scale)+.5)}));
        };
        for(auto map:{&sourceMaps,&buildingWindow}) for(const auto& tile:*map)
            if(tile && tile->key.zoom>=world::routes::generalZoom)
                visit(tile->key,[&](Point p){grid.insert(p);});
        if(auto data=w.curves.load();data && data->key.frame==routeEpoch && data->data.paint)
            for(const auto& paint:data->data.paint->uncut) if(paint && paint->source) {
                const auto key=paint->source->key;
                if(key.zoom==world::routes::generalZoom) visit(key,cached);
            }
    } else {
        const int reach=int(radius/ri::cellSide)+2;
        const int cx=int(std::round(w.view.eye.x/ri::cellSide)),cy=int(std::round(w.view.eye.y/ri::cellSide));
        for(int y=cy-reach;y<=cy+reach;++y) for(int x=cx-reach;x<=cx+reach;++x) {
            const auto p=ri::cellCentre({x,y});
            if(geometry) for(int i=0;i<4;++i) {
                const auto child=ri::geometryCentre(ri::geometryChild({x,y},i));
                if(inRange(child)) grid.insert(child);
            }
            else if(inRange(p)) grid.insert(p);
        }
        for(const auto& [cell,area]:w.wide.ready) {
            const auto p=ri::cellCentre(cell);
            if(!inRange(p)) continue;
            if(!geometry && area.prepared) cached(p);
        }
        if(uploads) {
            std::erase_if(tiles,[&](const auto& entry){return !inRange(entry.first);});
        } else if(mode==ri::View::geometry) {
            const auto finished=[&](const auto& snapshot) {
                if(snapshot && snapshot->product)
                    for(const auto& [p,indices]:snapshot->geometryTiles) if(inRange(p)) cached(p);
            };
            if(w.published.frame==routeEpoch) finished(w.current);
            for(const auto& item:w.resident) finished(item);
            if(w.wide.key.frame==routeEpoch) for(const auto& [cell,area]:w.wide.ready)
                for(const auto& child:area.tiles) finished(child.mesh);
        } else if(geometry) {
            for(const auto& [p,tile]:frame.fill) if(inRange(p)) cached(p);
        } else {
            const auto showMesh=[&](const auto& snapshot){
                if(snapshot) for(const auto& [p,indices]:snapshot->geometryTiles) {
                    const Point parent{ri::cellSide*std::round(p.x/ri::cellSide),ri::cellSide*std::round(p.y/ri::cellSide)};
                    if(inRange(parent)) cached(parent);
                }
            };
            for(const auto& snapshot:w.resident) showMesh(snapshot);
            if(w.published.frame==routeEpoch) showMesh(w.current);
        }
    }
    // A north-up overview keeps off-screen and distant tile states visible.
    double extent=radius+(geometry?ri::geometrySide:ri::cellSide);
    if(curves) for(auto p:grid)
        extent=std::max({extent,1.12*std::abs(p.x-w.view.eye.x),1.12*std::abs(p.y-w.view.eye.y)});
    if(curves) for(auto [p,state]:tiles)
        extent=std::max({extent,1.12*std::abs(p.x-w.view.eye.x),1.12*std::abs(p.y-w.view.eye.y)});
    ri::TileMap map;
    map.pointSize=geometry?5.f:7.f;
    const auto offset=[&](Point p) {
        return Vector2{float((p.x-w.view.eye.x)/(2*extent)),float((w.view.eye.y-p.y)/(2*extent))};
    };
    // Hollow footprints have no known route job yet. They must never
    // inflate the waiting/blocked counters during a catalogue handoff.
    for(auto p:grid) if(!tiles.contains(p)) map.hollow.push_back(offset(p));
    for(auto [p,state]:tiles) if(int(state)<(uploads?3:4))
        map.states[int(state)].push_back(offset(p));
    for(auto p:refresh) map.refresh.push_back(offset(p));
    const auto forward=w.view.forward;
    const double length=std::hypot(forward.x,forward.y);
    if(length>.001) map.heading={float(forward.x/length),float(-forward.y/length)};
    return map;
}

void Scene::stageRouteUpload(std::shared_ptr<const route_inspection::Snapshot> uploaded,bool menu) {
    if(!routeWorker || !routeWorker->streaming) enableRouteStreaming();
    presentingRoutes=true;
    routeWorker->menu=menu;
    routeWorker->uploaded=std::move(uploaded);
}

void Scene::presentRoutes() {
    // Revalidate after terrain publication and immediately before the
    // traffic tick. An upload may have spanned several scene revisions.
    auto& w=*routeWorker;
    auto uploaded=std::move(w.uploaded);
    const auto wheels=route_draw::Publication::probes(truck);
    // The detached eye can leave a supported truck kilometres behind.
    // Pin its contact data independently of the active traffic graph.
    // Drop the pin when the last wheel leaves or the frame is reset.
    w.vehicleSupport.withdraw(wheels);
    const auto nearTruck=[](world::routes::XY centre,const auto& probes,double radius) {
        const world::routes::Window area{centre,radius};
        return std::ranges::any_of(probes,[&](const auto& p){return area.contains(p.position,16);});
    };
    if(flightObserver && w.publication.current() && !w.overlapsDisplay(w.view.eye)) {
        w.publication.withdraw(wheels);
        if(w.publication.current() && !nearTruck(w.view.eye,wheels,route_inspection::range) && !w.vehicleSupport.current())
            w.vehicleSupport=std::move(w.publication);
    }
    const auto candidate=routeCandidate();
    if(!candidate || w.publication.current()==candidate) return;
    if(candidate->emptyWindow) {
        // A hole in the incoming vectors or a short empty starter is
        // not permission to remove the nearby published mesh.
        if(!w.overlapsDisplay(w.view.eye))
            w.publication.withdraw(wheels);
        return;
    }
    // Rejoin a detached truck to the incoming surface on return.
    const bool returning=w.vehicleSupport.current() && nearTruck(w.published.eye,wheels,candidate->radius);
    // The overlap can now outlive the vehicle's area. Transfer its
    // support only on the frame that has the new GPU buffer ready.
    route_draw::Publication incoming;
    const bool detach=!returning && !w.vehicleSupport.current() && w.publication.current() &&
       uploaded==candidate && candidate->product && !nearTruck(w.published.eye,wheels,candidate->radius) &&
       nearTruck(w.displayCentre,wheels,w.publication.current()->radius);
    auto& target=returning?w.vehicleSupport:detach?incoming:w.publication;
    using Result=route_draw::Publication::Result;
    const auto result=target.present(candidate,uploaded,truckInFrame()?&truck:nullptr);
    if(result==Result::installed || result==Result::unchanged) {
        w.intermediate=false;
        if(detach) {
            w.vehicleSupport=std::move(w.publication);
            w.publication=std::move(incoming);
        } else if(returning) w.publication=std::move(w.vehicleSupport);
        w.displayCentre=w.published.eye;
        w.remember(candidate);
        barrierCenter.reset();
    }
}

const std::vector<Scene::RouteRevision>& Scene::residentRoutes() const {
    static const std::vector<RouteRevision> none;
    return routeWorker?routeWorker->resident:none;
}

std::vector<Scene::RouteRevision> Scene::eligibleRouteCells(float radius) const {
    if(!presentingRoutes || !routeWorker || !routeWorker->fullWindow) return {};
    const auto& w=*routeWorker;
    if(w.wide.key.frame!=routeEpoch) return {};
    std::vector<RouteRevision> eligible;
    const double best=double(radius)*radius;
    for(const auto& [cell,area]:w.wide.ready) {
        for(const auto& tile:area.tiles) {
        const auto& mesh=tile.mesh;
        if(!mesh || !mesh->product || mesh->parameters!=w.options) continue;
        const auto p=mesh->centre;
        const double r=mesh->radius;
        constexpr double u=test_stand::unitsPerMeter;
        const auto d=world::routes::tileDistance(observer.x/u,observer.y/u,p.x-r,p.y-r,2*r);
        if(d>best) continue;
        if(std::ranges::any_of(w.resident,[&](const auto& live){
            if(live->cell) return live==mesh;
            if(live->parameters!=mesh->parameters) return false;
            return live->radius>=world::routes::geometryRadius &&
                std::hypot(std::abs(p.x-live->centre.x)+r,std::abs(p.y-live->centre.y)+r)<=live->radius;
        })) continue;
        eligible.push_back(mesh);
        }
    }
    return eligible;
}

Scene::RouteRevision Scene::nextRouteCell(float radius) const {
    auto cells=eligibleRouteCells(radius);
    if(cells.empty()) return {};
    constexpr double u=test_stand::unitsPerMeter;
    const world::routes::XY eye{observer.x/u,observer.y/u};
    return *std::ranges::min_element(cells,{},[&](const auto& item){
        const auto p=item->centre;
        const double r=item->radius;
        return world::routes::tileDistance(eye.x,eye.y,p.x-r,p.y-r,2*r);
    });
}

void Scene::installRouteCell(const RouteRevision& uploaded) {
    if(!uploaded || !uploaded->cell || !routeWorker || !uploaded->product) return;
    auto& w=*routeWorker;
    if(uploaded->parameters!=w.options || w.wide.key.frame!=routeEpoch || !std::ranges::any_of(w.wide.ready,[&](const auto& pair){
        return std::ranges::any_of(pair.second.tiles,[&](const auto& t){return t.mesh==uploaded;});
    })) return;
    // Keep district traffic independent of this short-lived display patch.
    // Complete windows own their overlap, including contact and paint.
    route_draw::Publication cell;
    const auto wheels=route_draw::Publication::probes(truck);
    const bool occupied=std::ranges::any_of(wheels,[&](const auto& probe){
        return std::ranges::any_of(w.resident,[&](const auto& prior){
            return !prior->cell && std::hypot(prior->centre.x-probe.position.x,
                                               prior->centre.y-probe.position.y)<=prior->radius;
        });
    });
    if(cell.present(uploaded,uploaded,truckInFrame() && !occupied?&truck:nullptr)!=
       route_draw::Publication::Result::installed) return;
    std::erase_if(w.resident,[&](const auto& old){return old->cell && old->centre==uploaded->centre;});
    // A tile rebuilt for an edit takes priority over an old district.
    // The matching completed district will replace these cells together.
    if(std::ranges::any_of(w.resident,[&](const auto& live){
        return !live->cell && live->parameters!=uploaded->parameters;
    })) w.resident.insert(w.resident.begin(),uploaded);
    else w.resident.push_back(uploaded);
    barrierCenter.reset();
    w.paintDirty=true;
}

bool Scene::reclaimRouteGeometry() {
    if(!routeWorker) return false;
    auto& w=*routeWorker;
    auto victim=w.resident.end();
    std::pair<int,double> worst{-1,0};
    for(auto it=w.resident.begin();it!=w.resident.end();++it) {
        const auto& s=**it;
        if(*it==w.publication.current() || *it==w.vehicleSupport.current() || *it==w.current ||
           world::routes::Window{s.centre,s.radius}.intersectsDisk(w.view.eye,world::routes::geometryRadius)) continue;
        const auto rank=w.view.eviction(s.centre,s.radius);
        if(rank>worst) {victim=it;worst=rank;}
    }
    if(victim==w.resident.end()) return false;
    std::erase_if(w.inactive,[&](const auto& entry){return entry.snapshot==*victim;});
    w.resident.erase(victim);
    w.paintDirty=true;
    ++w.stats.evictions;
    return true;
}

// Combine only corresponding stroke intervals. Independent levels and
// neighbouring rails keep their paint when an old window is still drawn.
const bridge_layout::RoadPaintWindow& Scene::residentRoutePaint() const {
    const auto& base=roadPaint();
    if(!routeWorker) return base;
    if(routeWorker->resident.empty() || (publishedRoutes() && routeWorker->resident.size()==1)) {
        if(routeWorker->paintDirty) {
            routeWorker->combinedPaint={};
            routeWorker->paintBase={};
            routeWorker->paintDirty=false;
        }
        return base;
    }
    auto& w=*routeWorker;
    if(!w.paintDirty && w.paintBase==base) return w.combinedPaint;
    w.paintBase=base;
    w.combinedPaint=base;
    bridge_layout::RampCuts cuts;
    world::MapWindow maps{};
    const auto add=[&](const auto& coverage) {
        for(size_t slot=0;slot<coverage.size();++slot) {
            const auto& patch=coverage[slot];
            if(!patch || patch->flags.empty()) continue;
            const auto& source=patch->source;
            auto& target=maps[slot];
            if(!target) target=source;
            if(target!=source && (target->key!=source->key || target->transport!=source->transport)) continue;
            for(auto [at,bits]:patch->flags) {
                unsigned offset=bits>>16;
                if(!offset) {cuts.interval(slot,at-2,0,1);continue;}
                const auto& tail=patch->tail;
                const auto count=tail[tail.size()-offset]&65535;
                for(unsigned i=0;i<count;++i) {
                    const auto range=tail[tail.size()-++offset];
                    cuts.interval(slot,at-2,float(range&65535)/65535.f,float(range>>16)/65535.f);
                }
            }
        }
    };
    for(size_t i=0;i<base.size();++i) if(base[i]) maps[i]=base[i]->source;
    for(const auto& item:w.resident) add(item->product->coverage);
    auto merged=cuts.finish(maps);
    for(size_t i=0;i<merged.size();++i) if(merged[i]) w.combinedPaint[i]=std::move(merged[i]);
    w.paintDirty=false;
    return w.combinedPaint;
}

void Scene::clearPublishedRoutes() {
    routeWorker->resident.clear();
    routeWorker->paintBase={};
    routeWorker->combinedPaint={};
    routeWorker->publication={};
    routeWorker->vehicleSupport={};
    routeWorker->uploaded.reset();
}

const route_inspection::Snapshot* Scene::publishedRoutes() const {
    return presentingRoutes ? routeWorker->publication.current().get() : nullptr;
}

const bridge_layout::RoadPaintWindow& Scene::roadPaint() const {
    static const bridge_layout::RoadPaintWindow uncovered{};
    if(auto active=publishedRoutes()) return active->product->coverage;
    if(!presentingRoutes) return uncovered;
    // Use the uncut version of the very same strokes throughout upload
    // and after withdrawing a mesh. Only publication enables the cuts.
    const auto candidate=routeCandidate();
    if(!candidate) {
        const auto& w=*routeWorker;
        if(w.job.valid() && !w.stop.stop_requested() && w.pendingStages &&
           w.pending.terrain==terrainGeneration && w.pending.inputs==routeInputRevision &&
           w.pending.frame==routeEpoch) {
            // The delivery retains this immutable plan until the next scene build.
            if(auto paint=w.pendingStages->paint.load()) return paint->uncut;
        }
        if(auto curves=w.curves.load();curves && curves->key.frame==routeEpoch) {
            routeWorker->framePaint=curves->data.paint;
            return routeWorker->framePaint->uncut;
        }
        return uncovered;
    }
    return candidate->product ? candidate->product->fallback : candidate->districtPaint;
}

const std::shared_ptr<const traffic::Roads>& Scene::trafficNetwork() const {
    static const std::shared_ptr<const traffic::Roads> empty;
    if(auto active=publishedRoutes()) return active->product->traffic;
    if(presentingRoutes) if(auto current=routeCandidate();current && current->emptyWindow)
        return current->districtOnly;
    return empty;
}

bool Scene::nearRouteRail(Vector2 position) const {
    for(const auto& item:residentRoutes()) {
        auto x=item->drawing.bin(position.x),y=item->drawing.bin(position.y);
        for(int j=y-1;j<=y+1;++j) for(int i=x-1;i<=x+1;++i)
            if(item->railCells.contains(world::routes::routeCellKey(i,j))) return true;
    }
    return false;
}

// Use the fitted member corners for contact too. The vehicle obstacle
// cache is refreshed after publication and after eight metres of travel.
void Scene::appendRouteBarriers(Vector2 center,bool launch) {
    constexpr float u=test_stand::unitsPerMeter;
    const auto& live=residentRoutes();
    const float reach=truck.winch.connected()?Winch::limit+21:18;
    for(const auto& item:live) {
        const auto covered=[&](double x,double y) {
            for(const auto& prior:live) {
                if(prior==item) break;
                if(prior->cell) continue;
                if(std::hypot(prior->centre.x-x,prior->centre.y-y)<=prior->radius) return true;
            }
            return false;
        };
        std::set<uint32_t> seen;
        const auto bin=item->drawing.bin;
        for(int y=bin(center.y-reach);y<=bin(center.y+reach);++y)
            for(int x=bin(center.x-reach);x<=bin(center.x+reach);++x) {
                auto it=item->barrierCells.find(world::routes::routeCellKey(x,y));
                if(it==item->barrierCells.end()) continue;
                for(auto id:it->second) {
                    if(!seen.insert(id).second) continue;
                    const auto& p=item->prisms[id].corners;
                    const auto a=Vector3Scale(Vector3Add(p[0],p[3]),.5f/u);
                    const auto b=Vector3Scale(Vector3Add(p[1],p[2]),.5f/u);
                    const auto mid=Vector3Scale(Vector3Add(a,b),.5f);
                    if(covered(mid.x,mid.y)) continue;
                    const float length=std::hypot(b.x-a.x,b.y-a.y);
                    if(length<1.e-5f) continue;
                    const float h=(p[0].z-p[4].z)*.5f/u;
                    barriers.push_back({mid.x,mid.y,mid.z-h,(b.x-a.x)/length,(b.y-a.y)/length,
                        .5f*length,Vector3Distance(p[0],p[3])*.5f/u,h,(b.z-a.z)/length});
                }
            }
        if(!launch || !item->product) continue;
        for(const auto& rim:item->product->structures.perimeter) {
            if(!rim.bridge) continue;
            const auto m=(rim.a+rim.b)*.5,d=rim.b-rim.a;
            const double n=std::hypot(d.x,d.y);
            if(n<1.e-5 || std::hypot(m.x-center.x,m.y-center.y)>reach+n*.5 || covered(m.x,m.y)) continue;
            barriers.push_back({float(m.x),float(m.y),float(m.z-.23),float(d.x/n),float(d.y/n),
                                float(n*.5),.05f,.23f,float(d.z/n)});
        }
    }
}

static float fittedRailHeight(const route_inspection::Snapshot& source,Vector2 point,float bed,float ceiling) {
    using namespace world::routes;
    const auto& cells=source.railCells;
    auto it=cells.find(routeCellKey(source.drawing.bin(point.x),source.drawing.bin(point.y)));
    if(it==cells.end()) return bed;
    float height=bed;
    for(auto id:it->second) {
        const auto& p=source.prisms[id].corners;
        const auto at=[&](int i) {
            auto v=p[i];
            return Vec{v.x,v.y,v.z}*(1./test_stand::unitsPerMeter);
        };
        for(int k=1;k<=2;++k) {
            const auto a=at(0),b=at(k),c=at(k+1);
            const auto det=orient(a.xy(),b.xy(),c.xy());
            if(std::abs(det)<1.e-10) continue;
            const XY q{point.x,point.y};
            const double x=orient(b.xy(),c.xy(),q)/det,y=orient(c.xy(),a.xy(),q)/det;
            if(std::min({x,y,1-x-y})< -1.e-6) continue;
            const float top=float(x*a.z+y*b.z+(1-x-y)*c.z);
            if(top<=ceiling && top<=bed+float(headAboveBed)+.05f) height=std::max(height,top);
        }
    }
    return height;
}

std::optional<float> Scene::routeHeight(Vector2 position,float ceiling,std::optional<float> previous) const {
    for(const auto& active:residentRoutes()) {
        if(active->cell && world::routes::geometryTileCentre({position.x,position.y})!=active->centre) continue;
        auto hit=active->drawing.contact({position.x,position.y},{ceiling,previous});
        if(hit) return fittedRailHeight(*active,position,float(hit->height),ceiling);
        const double x=position.x-active->centre.x,y=position.y-active->centre.y;
        if((active->radius>=world::routes::geometryRadius?std::hypot(x,y):std::max(std::abs(x),std::abs(y)))<=active->radius)
            break;
    }
    return {};
}

std::optional<float> Scene::tyreHeight(float x,float y,float chassisZ) const {
    if(!presentingRoutes) return {};
    const auto& support=routeWorker->vehicleSupport.current();
    if(residentRoutes().empty() && !support) return {};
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
            if(probe.wheel.previousHeight) previous=float(*probe.wheel.previousHeight);
            else previous.reset();
        }
    }
    if(support && best<1) {
        if(auto hit=support->drawing.contact({x,y},{chassisZ+1.2f,previous}))
            return fittedRailHeight(*support,{x,y},float(hit->height),chassisZ+1.2f);
    }
    return routeHeight({x,y},chassisZ+1.2f,previous);
}

void Scene::updateRoutes() try {
    namespace ri=route_inspection;
#ifdef ENGINE_ROUTE_PREVIEW
    if(routeWorker && routeWorker->fixture) return;
#endif
    if(!routeWorker) routeWorker=std::make_shared<ri::Worker>();
    auto& w=*routeWorker;
    ri::Key key{routeEpoch,terrainGeneration,routeInputRevision,
                      routePreloadEye(*this),w.options,w.versions};
    const world::routes::XY forward{trafficForward.x,trafficForward.y};
    if(w.view.eye!=key.eye || w.focusFrame!=key.frame || w.view.forward!=forward || w.view.cosine!=trafficConeCos) {
        const bool changedFrame=w.focusFrame!=key.frame;
        w.focusFrame=key.frame;
        const auto geo=world::FloatingOrigin::fromEcef(terrainFrame().toEcef(world::LocalPosition{float(key.eye.x),float(key.eye.y),0}));
        const auto tile=world::tileFor(geo,world::routes::elevationZoom);
        const auto uv=world::tileUv(tile,geo);
        std::lock_guard lock(w.focus->mutex);
        if(changedFrame) {
            w.focus->completed={};
            w.focus->footprint={};
            w.focus->geometry.store({});
            w.focus->paint.store({});
        }
        w.focus->local=key.eye;
        w.focus->forward=forward;
        w.focus->cosine=trafficConeCos;
        w.focus->projectedMetres=tileWidth_m;
        w.focus->projected={tile.x+uv[0],tile.y+uv[1]};
    }
    w.view={key.eye,{trafficForward.x,trafficForward.y},trafficConeCos};
    // Keep speculative data separately bounded and below the same
    // process limit as the local solver. Local work always takes priority.
    const size_t wideBudget=w.budget*2;
    const bool fine=hasRouteTerrain();
    if(!fine) w.wide.cancelAll();
    const auto& sharpKey=!fine && w.wide.key.frame==key.frame?w.wide.key:key;
    const auto adoptOutlines=[&] {
        if(!w.pendingStages) return;
        auto started=w.pendingStages->started.exchange({});
        if(!started || !fine || !started->matches(key)) return;
        w.wide.reset(key,started->catalogue);
        w.wide.pool.swap(started->pool);
        w.wide.lanes.swap(started->lanes);
    };
    adoptOutlines();
    w.wide.poll(sharpKey,w.view,w.stats,wideBudget);
    const auto collectSharp=[&] {
        if(w.pending.frame!=key.frame || !w.pendingStages) return;
        if(auto prepared=w.pendingStages->prepared.exchange({})) {
            w.wide.keepLocal(std::move(prepared));
            ++w.stats.sharpPromotions;
        }
    };
    const auto scheduleWide=[&] {
        if(!w.streaming || !w.wide.catalogue || !terrainBack || !terrainCenter || terrainLod!=0 ||
           terrainMeshDirty || !terrainStorage || (terrainWork.valid() && terrainBack->terrainJob==TerrainJob::full)) return;
        ri::Request preload{key,terrainFrame(),terrainBase_m,{}, {}, {},terrainStorage,nativeTerrain,
                            nativeVertices(),terrainIndices(),{}, {},w.budget,{}};
        const bool compatible=w.cache && w.cache->catalogue==w.wide.catalogue &&
                              w.published.terrain==key.terrain && w.published.inputs==key.inputs;
        if(w.pendingStages && w.pending.covers(key) && w.pendingStages->rounded.load())
            preload.terrainContent=w.pendingStages->terrainContent;
        else if(w.published.frame==key.frame && w.published.terrain==key.terrain)
            preload.terrainContent=w.publishedTerrain;
        w.wide.schedule(std::move(preload),w.view,compatible?w.cache:nullptr,w.processAvailable,wideBudget);
    };
    if(w.job.valid()) {
        collectSharp();
        // Camera travel alone does not supersede the loaded terrain.
        if(!fine || w.pending.frame!=key.frame || w.pending.inputs!=key.inputs ||
           w.pending.terrain!=key.terrain || w.pending.versions!=key.versions ||
           w.pending.options!=key.options) w.curveStop.request_stop();
        const bool useful=w.pending.covers(key) || w.advancing(w.pending,key);
        if(!fine || !useful) w.stop.request_stop();
        else if(!w.stop.stop_requested() && w.pendingStages) {
            if(!w.wide.catalogue && !w.fullWindow)
                if(auto district=w.pendingStages->catalogue.load()) w.wide.reset(key,std::move(district));
            scheduleWide();
        }
        if(w.job.wait_for(std::chrono::seconds(0))!=std::future_status::ready) return;
        w.stats.pending=false;
        auto done=w.job.get();
        adoptOutlines();
        collectSharp();
        const auto terrainContent=w.pendingStages->terrainContent;
        w.pendingStages.reset();
        w.retryAt={};
        if(!w.stop.stop_requested() && useful) {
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
            w.stats.districtHits+=done.stats.districtHits;
            w.stats.districtBuilds+=done.stats.districtBuilds;
            w.stats.evictions+=done.stats.evictions;
            if(done.restored) {
                // An in-flight preload can still be reading the old key.
                // Its content hashes remain valid across equivalent revisions.
                if(w.cache && !w.wide.busy()) w.cache->key=w.pending;
                ++w.stats.windowHits;
                ++w.stats.reused;
            } else {
                if(!w.published.nearby(w.pending) && w.published.frame==key.frame) w.park();
                w.stats.activeBytes=done.stats.activeBytes;
                w.stats.peakSolveBytes=std::max(w.stats.peakSolveBytes,done.stats.peakSolveBytes);
                w.current=std::move(done.snapshot);
                w.cache=std::make_shared<ri::Cache>(std::move(done.cache));
            }
            if(w.cache && w.cache->catalogue && w.wide.catalogue && w.wide.catalogue!=w.cache->catalogue &&
               w.wide.catalogue->horizontal==w.cache->catalogue->horizontal) {
                w.wide.retained-=w.wide.catalogue->bytes;
                w.wide.catalogue=w.cache->catalogue;
                w.wide.retained+=w.wide.catalogue->bytes;
            }
            if(w.cache && w.cache->catalogue && !w.wide.catalogue)
                w.wide.reset(key,w.cache->catalogue);
            w.intermediateEye=key.eye;
            w.intermediate=!w.pending.covers(key) && w.current && w.current->product;
            w.published=w.pending;
            w.publishedTerrain=terrainContent;
            w.restoreCurves();
            w.trim(inspectNetwork);
            ++w.stats.completed;
        } else {
            ++w.stats.cancelled;
            w.trim(inspectNetwork);
        }
    }
    w.stats.deferred=false;
    // Coarser ground cannot supersede a fine route or its inputs.
    if(!fine || (!inspectNetwork && !w.streaming) || !terrainBack || terrainVertices().empty() ||
       terrainMeshDirty || (terrainWork.valid() && terrainBack->terrainJob==TerrainJob::full)) return;
    if(!routeCandidate()) w.recall(key);
    // Let the first local upload finish before competing for memory or
    // replacing its candidate. Empty centres can still have nearby roads.
    const auto current=routeCandidate();
    const bool expand=w.streaming && current && w.published.radius<ri::preloadRange &&
                      (w.publication.current()==current || current->emptyWindow) &&
                      terrainCenter && terrainLod==0;
    if(current && !expand) {
        if(current->radius>=ri::preloadRange) scheduleWide();
        return;
    }
    const bool recovering=w.retryAt!=std::chrono::steady_clock::time_point{};
    const bool preserve=w.protectsDetail(key.eye);
    const bool anchored=w.current && w.published.nearby(key) && w.enoughCoverage(w.published,key.eye);
    const bool tuning=anchored && w.published.sameArea(key);
    if(w.processAvailable && !w.processAvailable()) {
        // A pending placement cannot acquire even its first allocation.
        if(!w.wide.release(w.view) && !w.releaseOne()) reclaimRouteGeometry();
        w.stats.deferred=true;
        return;
    }
    if((tuning && !w.fullWindow && w.stats.activeBytes>w.budget) ||
       (recovering && std::chrono::steady_clock::now()<w.retryAt)) {
        w.stats.deferred=true;
        return;
    }
    // Preserve the original cut positions while moving within the valid
    // window. A parameter change alone must never shift the geometry.
    if(anchored) {
        key.eye=w.published.eye;
        key.radius=expand?ri::preloadRange:w.published.radius;
    }

    // The menu can go straight to full coverage. Keep the same job alive
    // on entry and avoid replacing an occupied starter mesh at spawn.
    if(w.fullWindow || w.menu) key.radius=ri::preloadRange;
    if(!anchored && preserve) {
        key.radius=ri::preloadRange;
    }
    std::shared_ptr<const ri::Cache> previous=w.cache;
    if(!w.wide.ready.empty() && std::getenv("ENGINE_TEST_ROUTE_TRACE"))
        std::fprintf(stderr,"[sharp-move] eye=%.1f,%.1f tuning=%d expand=%d areas=%zu\n",
                     key.eye.x,key.eye.y,int(tuning),int(expand),w.wide.ready.size());
    // A compatible cell runs independently while the camera moves.
    // poll cancels individual cells outside the live disk.
    w.pending=key;
    w.stop=std::stop_source{};
    w.pendingStages=std::make_shared<ri::StageDelivery>();
    ri::Request request{key,terrainFrame(),terrainBase_m,{}, {}, {},terrainStorage,nativeTerrain,
                        nativeVertices(),terrainIndices(),w.stop.get_token(),sourceMaps,recovering?0:w.budget,w.pendingStages};
    request.focus=w.focus;
    request.compactDetails=w.fullWindow;
    w.wide.gather(request);
    request.preload=w.streaming;
    if(request.preload) {
        w.curveStop=std::stop_source{};
        request.curveCancel=w.curveStop.get_token();
        // Once the curve cache is available, hand it directly to the
        // outline workers, even if the scene never advances another frame.
        if(w.fullWindow && !w.wide.catalogue && !w.wide.busy()) {
            auto seed=std::make_shared<ri::Request>(ri::Request{key,terrainFrame(),terrainBase_m,{}, {}, {},
                terrainStorage,nativeTerrain,nativeVertices(),terrainIndices(),request.cancel,{},w.budget,{}});
            if constexpr(!ri::leanCache) request.sheets=std::make_shared<world::routes::pavement::SheetCache>();
            request.stages->startOutlines=[seed,sheets=request.sheets,view=w.view,available=w.processAvailable,wideBudget,
                                           delivery=request.stages.get(),focus=w.focus](auto catalogue) mutable {
                auto started=std::make_shared<ri::Preloads>();
                const auto latest=focus->view(false);
                view={latest.eye,latest.forward,latest.cosine};
                seed->terrainContent=delivery->terrainContent;
                started->reset(seed->key,std::move(catalogue));
                started->pool->sheets=sheets;
                started->schedule(std::move(*seed),view,nullptr,available,wideBudget);
                delivery->started.store(std::move(started));
            };
        }
        request.background=&w.curveWorker;
        request.curves=&w.curves;
        request.outlines=&w.wide.worker;
        if(key.radius>=ri::preloadRange) request.disk=world::routes::Window{key.eye,ri::preloadRange};
    }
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
    w.job=w.geometryWorker.submit([input=std::move(request),hasResult=bool(w.current) && previous==w.cache,previous=std::move(previous),
                                         admit=w.admission,free=w.processAvailable]() mutable {
        ri::Completed done;
        if(admit) admit(input.cancel);
        ri::RouteTimer timer;
        world::routes::SolveMemory memory(std::move(free));
        const ri::Cache cold;
        const auto& prior=previous?*previous:cold;
        ri::Content content;
        const auto live=input.key;
        const bool sameFrame=previous && prior.key.frame==live.frame;
        if(sameFrame && prior.key.terrain==live.terrain) content.terrain=prior.content.terrain;
        else content.measureTerrain(input);
        if(sameFrame && prior.key.inputs==live.inputs) content.source=prior.content.source;
        else content.measureSource(input);
        if(input.cancel.stop_requested()) return done;
        if(sameFrame && content.terrain==prior.content.terrain) input.key.terrain=prior.key.terrain;
        if(sameFrame && content.source==prior.content.source) input.key.inputs=prior.key.inputs;
        input.terrainContent=content.terrain;
        input.stages->terrainContent=content.terrain;
        timer.lap("input");
        if(hasResult && previous && prior.key.radius==input.key.radius && prior.key.covers(input.key)) {
            done.restored=true;
            return done;
        }
        ri::generate(input,prior,done,memory);
        if(!input.cancel.stop_requested()) ri::collectDistrict(input,done);
        done.cache.key=live;
        done.cache.content=content;
        done.stats.peakSolveBytes=memory.peak();
        if(input.cancel.stop_requested()) return done;
        done.stats.activeBytes=ri::footprint(*done.snapshot);
        timer.total(live.radius);
        if(timer.enabled)
            std::fprintf(stderr,"[route-result] radius=%.0f product=%d empty=%d reason=%s failure=%s\n",
                live.radius,int(bool(done.snapshot->product)),int(done.snapshot->emptyWindow),
                done.snapshot->reason.c_str(),done.snapshot->productFailure.c_str());
        if(done.cache.terrain && done.cache.retained+done.stats.activeBytes>input.budget) {
            done.cache.dropTerrain();
            ++done.stats.evictions;
        }
        return done;
    });
    ++w.stats.submitted;
    w.stats.pending=true;
} catch(const std::bad_alloc&) {
    // A transient allocation failure says nothing about the geometry.
    // Release cached inputs and let a later frame submit the latest view
    // without retaining copies. Never cache failure as a completed area.
    if(!routeWorker) return;
    auto& w=*routeWorker;
    w.stats.pending=false;
    if(!w.releaseOne()) {
        if(w.wide.release(w.view)) ++w.stats.evictions;
        else reclaimRouteGeometry();
    }
    if(!w.current) w.stats.activeBytes=0;
    w.stats.deferred=true;
    w.retryAt=std::chrono::steady_clock::now()+std::chrono::seconds(1);
} catch(const std::exception& e) {
    if(!routeWorker) return;
    auto& w=*routeWorker;
    w.stats.pending=false;
    if(w.current) {
        w.stats.deferred=true;
        w.retryAt=std::chrono::steady_clock::now()+std::chrono::seconds(1);
        std::fprintf(stderr,"Route refresh deferred: %s\n",e.what());
        return;
    }
    w.published=w.pending;
    auto result=std::make_shared<route_inspection::Snapshot>();
    result->parameters=w.pending.options;
    result->reason="ROUTE WORKER FAILED";
    w.current=std::move(result);
    std::fprintf(stderr,"Route generation failed: %s\n",e.what());
}

} // namespace SimulatorSandbox
