#include "world/route_sources.hpp"
#include "world/map_tile.hpp"
#include <nlohmann/json.hpp>
#include <map>
#include <set>

namespace SimulatorSandbox {

namespace world::routes {
std::optional<Limits> networkLimits(std::string_view metadata) {
    using Json=nlohmann::json;
    const auto json=Json::parse(metadata,nullptr,false);
    if(!json.is_object() || !json.contains("maxzoom") || !json["maxzoom"].is_number_integer() ||
       !json.contains("vector_layers") || !json["vector_layers"].is_array()) return {};
    const auto level=[](const Json& value) {
        return value.is_number_integer() && value>=0 && value<=22 ? value.get<int>() : -1;
    };
    const int provider=level(json["maxzoom"]);
    int common=-1,road=-1,rail=-1;
    for(const auto& layer:json["vector_layers"]) {
        if(!layer.is_object() || !layer.contains("id")) continue;
        const int z=layer.contains("maxzoom") ? std::min(provider,level(layer["maxzoom"])) : provider;
        if(layer["id"]=="transportation") common=z;
        if(layer["id"]=="road") road=z;
        if(layer["id"]=="railway") rail=z;
    }
    if(road<0) road=common;
    if(rail<0) rail=common;
    if(road<0 || rail<0) return {};
    return Limits{road,rail};
}

namespace {
TileKey parent(TileKey k,int zoom) {
    const auto shift=k.zoom-zoom;
    return {zoom,k.x>>shift,k.y>>shift};
}
int highest(const Area& area,int maximum) {
    return area.ready() ? maximum : std::min(generalZoom,maximum-1);
}

struct Decoded {
    std::vector<Way> ways;
    std::vector<Water> water;
};

std::optional<Mode> classify(const mvt::Feature& f) {
    const auto kind=f.kind,sub=f.subclass;
    if(f.layer=="railway" || kind=="rail" || kind=="minor_rail" || kind=="transit" ||
       sub=="rail" || sub=="light_rail" || sub=="tram" || sub=="narrow_gauge") return Mode::rail;
    if(f.layer=="road" || kind=="motorway" || kind=="trunk" || kind=="primary" || kind=="secondary" ||
       kind=="tertiary" || kind=="busway" || kind=="minor" || kind=="residential" || kind=="street" ||
       kind=="service" || kind=="track") return Mode::road;
    return {};
}

// Decode from the same immutable bytes for a cache hit and an online hit.
// No dependence on renderer quantization, prior bridge cuts or road masks.
std::optional<Decoded> decode(const Input& input) {
    if(!input.bytes || input.bytes->empty() || input.bytes->size()>maxVectorBytes) return {};
    Decoded result;
    bool valid=false;
    const auto key=input.key;
    const double scale=std::ldexp(1.,elevationZoom-key.zoom);
    int budget=1'000'000;
    try {
        mvt::Reader{*input.bytes}.fields([&](int field,std::string_view layer,std::uint64_t) {
            if(field!=3) return;
            mvt::visitLayer({layer},[&](auto name) {
                if(!name.empty()) valid=true;
                return name=="water" || name=="transportation" || name=="road" || name=="railway";
            },[&](const mvt::Feature& f) {
                const bool water=f.layer=="water";
                const auto mode=classify(f);
                if(water ? f.type!=3 : (f.type!=2 || !mode)) return;
                Water polygon{key,f.sourceId,{}};
                for(const auto& path:mvt::readPaths(f.geometry,f.extent,budget)) {
                    std::vector<XY> points;
                    for(auto p:path) {
                        XY q{(key.x+double(p.x)/MapTile::side)*scale,(key.y+double(p.y)/MapTile::side)*scale};
                        if(points.empty() || q!=points.back()) points.push_back(q);
                    }
                    if(water) {
                        if(points.size()<3) continue;
                        if(points.front()!=points.back()) points.push_back(points.front());
                        polygon.rings.push_back(std::move(points));
                    } else if(points.size()>1) {
                        result.ways.push_back({{f.sourceId,*mode,std::string(f.kind),std::string(f.subclass),
                            std::string(f.surface),std::string(f.access),std::string(f.service),f.widthMetres,
                            f.routeLayer,f.flow.direction,f.flow.limit,f.bridge,f.tunnel,f.flow.ramp,f.flow.circle},
                            std::move(points)});
                    }
                }
                if(!polygon.rings.empty()) result.water.push_back(std::move(polygon));
            });
        });
    } catch(const std::invalid_argument&) { return {}; }
      catch(const std::out_of_range&) { return {}; }
    if(!valid) return {};
    return result;
}

// Clip to half-open elevation footprints. A segment on a shared edge
// belongs to its east/south tile. Its neighbours retain their exact tips.
bool clip(XY& a,XY& b,TileKey area) {
    const double side=std::ldexp(1.,elevationZoom-area.zoom);
    const double x=area.x*side,y=area.y*side,dx=b.x-a.x,dy=b.y-a.y;
    double lo=0,hi=1;
    const auto slab=[&](double v,double delta,double low) {
        if(delta==0) return v>=low && v<low+side;
        const double t0=(low-v)/delta,t1=(low+side-v)/delta;
        lo=std::max(lo,std::min(t0,t1));
        hi=std::min(hi,std::max(t0,t1));
        return lo<hi;
    };
    if(!slab(a.x,dx,x) || !slab(a.y,dy,y)) return false;
    const auto point=[&](double t) {
        return XY{std::clamp(std::lerp(a.x,b.x,t),x,x+side),std::clamp(std::lerp(a.y,b.y,t),y,y+side)};
    };
    const auto start=point(lo),end=point(hi);
    a=start;
    b=end;
    return a!=b;
}

struct Fragment {
    Way way;
    bool cutStart,cutEnd;
};

void append(std::vector<Fragment>& parts,const Way& way,TileKey area) {
    bool continuing=false;
    for(size_t i=1;i<way.points.size();++i) {
        auto a=way.points[i-1],b=way.points[i];
        if(!clip(a,b,area)) { continuing=false; continue; }
        if(!continuing || parts.back().way.points.back()!=a)
            parts.push_back({{way.attributes,{a}},a!=way.points[i-1] || i>1,false});
        parts.back().way.points.push_back(b);
        parts.back().cutEnd=b!=way.points[i] || i+1<way.points.size();
        continuing=b==way.points[i];
    }
}

// Join only unique directed continuations at *exact* cuts. Keeping the
// source points on either side lets the curve fitter span the tile seam.
std::vector<Way> assemble(std::vector<Fragment> parts) {
    std::ranges::sort(parts,{},&Fragment::way);
    const auto unique=std::ranges::unique(parts,{},&Fragment::way);
    parts.erase(unique.begin(),unique.end());
    const auto n=parts.size();
    std::map<XY,std::vector<size_t>> starts;
    for(size_t i=0;i<n;++i) starts[parts[i].way.points.front()].push_back(i);
    std::vector<size_t> next(n,n),previous(n,n);
    for(size_t i=0;i<n;++i) {
        const auto& a=parts[i];
        const auto p=a.way.points.back();
        if(std::floor(p.x)!=p.x && std::floor(p.y)!=p.y) continue;
        const auto hit=starts.find(p);
        if(hit==starts.end()) continue;
        for(auto j:hit->second) {
            const auto& b=parts[j];
            if(i==j || a.way.attributes!=b.way.attributes ||
               (!a.way.attributes.id && !(a.cutEnd && b.cutStart))) continue;
            next[i]=next[i]==n ? j : n+1;
            previous[j]=previous[j]==n ? i : n+1;
        }
    }
    std::vector<Way> ways;
    auto chain=[&](size_t i) {
        if(parts[i].way.points.empty()) return;
        auto& way=ways.emplace_back(std::move(parts[i].way));
        parts[i].way.points.clear();
        while(next[i]<n && previous[next[i]]==i) {
            i=next[i];
            auto& points=parts[i].way.points;
            if(points.empty()) break;
            way.points.insert(way.points.end(),points.begin()+1,points.end());
            points.clear();
        }
    };
    for(size_t i=0;i<n;++i) if(previous[i]>=n || next[previous[i]]!=i) chain(i);
    for(size_t i=0;i<n;++i) chain(i); // closed loops
    std::ranges::sort(ways);
    return ways;
}
}

std::vector<TileKey> requests(std::span<const Area> areas,Limits limits) {
    std::set<TileKey> keys;
    for(const auto& area:areas) if(area.key.zoom==elevationZoom) {
        for(auto mode:{Mode::road,Mode::rail}) {
            const int z=highest(area,limits.maximum(mode));
            if(z<0 || z>22) continue;
            if(z<=elevationZoom) keys.insert(parent(area.key,z));
            else {
                const int scale=1<<(z-elevationZoom);
                for(int y=0;y<scale;++y) for(int x=0;x<scale;++x)
                    keys.insert({z,area.key.x*scale+x,area.key.y*scale+y});
            }
        }
    }
    return {keys.begin(),keys.end()};
}

Network collect(std::span<const Area> areas,Limits limits,std::span<const Input> inputs) {
    Network result;
    std::map<TileKey,const Input*> available;
    for(const auto& input:inputs) {
        auto& best=available[input.key];
        if(!best || best->revision<input.revision) best=&input;
    }
    // Both modes and the water polygons share the same source bytes.
    // Choose LOD independently, but parse each selected tile only once.
    std::map<TileKey,std::optional<Decoded>> decoded;
    std::vector<Fragment> fragments;
    std::set<TileKey> wet;
    for(const auto& area:areas) if(area.key.zoom==elevationZoom) {
        for(auto mode:{Mode::road,Mode::rail}) {
            const int z=highest(area,limits.maximum(mode));
            if(z<0 || z>22) continue;
            auto select=[&](auto& self,TileKey cell)->void {
                if(cell.zoom<z) {
                    for(int y=0;y<2;++y) for(int x=0;x<2;++x)
                        self(self,{cell.zoom+1,2*cell.x+x,2*cell.y+y});
                    return;
                }
                for(int zoom=z;zoom>=0;--zoom) {
                    const auto key=parent(cell,zoom);
                    const auto at=available.find(key);
                    if(at==available.end()) continue;
                    auto [it,inserted]=decoded.try_emplace(key);
                    if(inserted) it->second=decode(*at->second);
                    if(!it->second) continue;
                    const auto& data=*it->second;
                    result.coverage.push_back({cell,key,mode,at->second->revision,area.ready()?area.elevation:nullptr});
                    for(const auto& way:data.ways)
                        if(way.attributes.mode==mode) append(fragments,way,cell);
                    if(wet.insert(key).second)
                        result.water.insert(result.water.end(),data.water.begin(),data.water.end());
                    break; // an empty but valid tile also owns this area
                }
            };
            select(select,area.key);
        }
    }
    std::ranges::sort(result.coverage,{},[](const Coverage& c){return std::pair{c.area,c.mode};});
    std::ranges::sort(result.water);
    result.ways=assemble(std::move(fragments));
    return result;
}
}

} // namespace SimulatorSandbox
