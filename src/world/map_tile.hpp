#pragma once
#include "world/planet_world.hpp"
#include "world/airport.hpp"
#include "world/route_sources.hpp"
#include <algorithm>
#include <bit>
#include <charconv>
#include <memory>
#include <unordered_map>

namespace SimulatorSandbox {

namespace world {
// Samples are cell centres in row-major order. Match shoreDistance in lighting.glsl.
inline float interpolateWater(float a,float b,float c,float d,float x,float y) {
    const float wet=std::lerp(std::lerp(a,b,x),std::lerp(c,d,x),y);
    const bool mainWet=a>=.5f;
    if(mainWet!=(d>=.5f) || mainWet==(b>=.5f) || mainWet==(c>=.5f)) return wet;

    // At a checkerboard saddle the two dry weights are equal along the
    // river axis. Replace their contribution there with shallow water
    // (about half a cell inside the bank). Their harmonic mean smoothly
    // removes the correction on all four edges, including tile seams.
    const float p=mainWet ? x*(1-y) : (1-x)*(1-y);
    const float q=mainWet ? (1-x)*y : x*y;
    const float paired=2*p*q/std::max(p+q,1.e-8f);
    return wet+paired*(2*.625f-(mainWet ? b+c : a+d));
}

namespace mvt {
struct RoadRule {
    int direction=0,limit=0;
    bool circle=false,motorway=false,ramp=false;
};
}

struct MapTile {
    static constexpr int side = 512;
    enum Cover : unsigned char { land, grass, trees, water };
    TileKey key;
    // Opaque until the terrain worker selects an eligible route footprint.
    // Share the online cache payload. Offline restores retain the same bytes.
    std::shared_ptr<const std::string> routeBytes;
    routes::Limits routeLimits;
    std::vector<unsigned char> cover = std::vector<unsigned char>(side*side);
    // GPU byte: the upper six bits are signed shore distance biased by
    // 31.5, so bit 7 already identifies water. On DRY pixels the spare
    // low-bit pattern 11 means concrete. Keep cover unchanged for ecology.
    static constexpr unsigned char concrete=3;
    std::vector<unsigned char> surface;
    bool concreteAt(int x,int y) const {
        return !surface.empty() && (surface[y*side+x]&0x83u)==concrete;
    }
    // Ocean floor elevations are not soundings for inland water below
    // sea level. Keep the provider's classification separate from cover.
    std::vector<bool> ocean;
    std::vector<bool> flowing;
    // Preserve downstream way order, which the raster water mask loses.
    // Tile pixels, east and SOUTH. Only needed on local waterway tiles.
    struct Reach { float ax,ay,bx,by; bool stream,canal,start=false; };
    std::vector<Reach> reaches;
    // Built on the tile worker. A distant terrain quad can cover thousands
    // of texels; skip 64 dry cells at a time instead of sparsely probing it.
    std::vector<std::uint64_t> waterRows;
    bool hasWater=false;
    // Temporary priorities during scan conversion. A centreline crossing
    // a reservoir must not cut its level surface into two separate lakes.
    static constexpr unsigned char channel=water, basin=water+1, sea=water+2;
    void finishWater(bool horizon) {
        hasWater=false;
        waterRows.assign(side*side/64,0);
        for(int i=0;i<side*side;++i) {
            if(cover[i]<water) continue;
            hasWater=true;
            waterRows[i/64]|=std::uint64_t{1}<<(i%64);
            if(cover[i]==sea || cover[i]==channel) {
                auto& mask=cover[i]==sea ? ocean : flowing;
                if(mask.empty()) mask.resize(side*side);
                mask[i]=true;
            }
            cover[i]=horizon ? 255 : water;
        }
    }
    // Inclusive pixel bounds within this tile. Return a witness inside
    // the water, not the height of a possibly very high bank at a corner.
    int waterIn(int left,int top,int right,int bottom) const {
        if(waterRows.empty()) {
            for(int y=top;y<=bottom;++y) for(int x=left;x<=right;++x)
                if(cover[y*side+x]>=water) return y*side+x;
            return -1;
        }
        constexpr auto full=~std::uint64_t{0};
        if(!hasWater) return -1;
        for(int word=left/64;word<=right/64;++word) {
            const auto mask=(word==left/64 ? full<<(left%64) : full) &
                            (word==right/64 ? full>>(63-right%64) : full);
            for(int y=top;y<=bottom;++y) {
                const int k=y*(side/64)+word;
                if(const auto bits=waterRows[k]&mask) return 64*k+std::countr_zero(bits);
            }
        }
        return -1;
    }
    float waterSample(int i,int j) const {
        const int k=std::clamp(j,0,side-1)*side+std::clamp(i,0,side-1);
        if(!surface.empty()) return float(surface[k]>>2)/63;
        // The horizon's dry class 3 is concrete, not local water.
        if(!waterRows.empty()) return float((waterRows[k/64]>>(k%64))&1u);
        return float(cover[k]==water);
    }
    float wetness(float x,float y) const {
        x-=.5f; y-=.5f;
        int i=int(std::floor(x)),j=int(std::floor(y));
        return interpolateWater(waterSample(i,j),waterSample(i+1,j),
                                waterSample(i,j+1),waterSample(i+1,j+1),x-i,y-j);
    }
    // Test the shortest contiguous cross-section, not the length of a
    // connected component. A creek joining a wide river stays a creek.
    bool wideChannel(int x,int y,float cell_m) const {
        if(flowing.empty() || !flowing[y*side+x]) return false;
        for(auto [dx,dy]:{std::pair{1,0},{0,1},{1,1},{1,-1}}) {
            const int need=std::clamp(int(std::ceil(40.f/(cell_m*(dx && dy ? 1.4142f : 1.f)))),3,32);
            int width=1;
            for(int sign:{-1,1}) for(int i=1;width<need;++i) {
                const int u=x+sign*i*dx,v=y+sign*i*dy;
                if(u<0 || v<0 || u>=side || v>=side || !flowing[v*side+u]) break;
                ++width;
            }
            if(width<need) return false;
        }
        return true;
    }
    enum class BuildingUse : unsigned char { unknown, house, apartments, office, industrial };
    struct Building {
        float u, v, length, width, angle, height, bottom=0;
        BuildingUse use=BuildingUse::unknown;
        // A capped, storey-weighted footprint for neighbourhood estimates.
        // A single warehouse or a stack of elevated parts isn't a town.
        float developedArea(float tileWidth_m) const {
            if(bottom>0) return 0;
            const float area=length*width*tileWidth_m*tileWidth_m;
            return std::min(2200.f,area*std::clamp(height/6.f,1.f,4.f));
        }
        // Footprints are fractions of a tile. Compare the mapped vertical
        // span to BOTH full spans, before the renderer applies half-extents.
        bool skyscraper(float tileWidth_m) const {
            const float rise=height-bottom;
            return rise>=60.f && length>0 && width>0 &&
                   rise>=2.f*std::max(length,width)*tileWidth_m;
        }
    };
    std::vector<Building> buildings;
    // The GPU slot starts with the cover bytes, followed by a compact
    // spatial index into the vector line segments (see scene.frag).
    static constexpr int bins = 128, slotWords = 262144;
    static constexpr int coverWords = side*side/4;
    // Keep room at the end of each transport slot for the renderer's
    // partial-segment cuts at bridge approaches (not part of map data).
    static constexpr int rampWords = 1024;
    std::vector<std::uint32_t> transport;
    // Transport segments from one MVT path occupy a contiguous range.
    // Keep a single source reference per path outside the GPU slot.
    struct StrokeSource { unsigned first,end; std::uint64_t id; };
    std::vector<StrokeSource> strokeSources;
    std::optional<std::uint64_t> strokeSource(unsigned offset) const {
        auto it=std::ranges::upper_bound(strokeSources,offset,{},&StrokeSource::end);
        if(it==strokeSources.end() || offset<it->first) return {};
        return it->id;
    }
    // Bits 16..27 hold the 12 m dash phase. The remaining nibble
    // identifies the layer even across tile seams (8 denotes overflow).
    std::unordered_map<unsigned,int> routeLayers;
    std::unordered_map<unsigned,mvt::RoadRule> roadRules; // keyed by transport word offset
    int routeLayer(unsigned offset) const {
        const int tag=int(transport[offset+2]>>28);
        if(tag==8) return routeLayers.at(offset);
        return tag>8 ? tag-16 : tag;
    }
    unsigned roads = 0, rails = 0;
    struct Point { float x,y; };
    struct Airport { Point position; std::string name,icao,iata; };
    std::vector<Airport> airports;
    unsigned runwaySegments=0,taxiSegments=0,matchedRunways=0;
    unsigned pavementLayers=0; // bits 0..2: apron, taxiway and runway polygons
    unsigned airportLayers() const {
        return pavementLayers | (taxiSegments ? 8u : 0u) | (runwaySegments ? 16u : 0u);
    }
    struct Crossing {
        std::vector<Point> line; // wet section only, in tile pixels
        unsigned width;
        bool rail, tagged;
    };
    std::vector<Crossing> crossings;
    struct Place { Point centre; std::string name; float radius; };
    std::vector<Place> places;
    struct TrafficSign {
        enum Kind { yield,stop,speed,enter,exit,usSpeed };
        Point centre,travel; // centreline anchor and incoming unit direction, tile axes
        Kind kind;
        unsigned width;
        int limit=0; // signed mph if negative; zero selects the regional default
        bool builtUp=false,boundarySpeed=false,motorway=false;
    };
    std::vector<TrafficSign> signs;
    struct RoadJunction {
        Point centre,along,out; // tile pixels, through and departing unit vectors
        unsigned width;        // departing road, metres
    };
    std::vector<RoadJunction> roadJunctions;
    struct LevelCrossing {
        Point centre,road; // tile pixels; unit road direction, positive Y south
        float width,approach; // metres, including clearance for oblique tracks
        Point rail; // track tangent, used to distinguish ramps from unrelated flyovers
        int layer;
    };
    std::vector<LevelCrossing> levelCrossings;
    bool nearRoute(int x, int y) const {
        return !transport.empty() && transport[(y*bins/side)*bins+x*bins/side]!=0;
    }
    // Power-of-two torus, shared with the shader's mapSlot addressing.
    static constexpr int atlasSide = 8;
    static_assert(StreamPolicy::parentSpan <= atlasSide);
    static int slot(TileKey k) { return (k.y & (atlasSide-1))*atlasSide + (k.x & (atlasSide-1)); }
};
using MapData = std::shared_ptr<const MapTile>;
using MapWindow = std::array<MapData,MapTile::atlasSide*MapTile::atlasSide>;
// The parent supplies temporary coverage only in missing quadrants.
struct SkylineTile {
    MapData parent;
    std::array<MapData,4> children{};
    bool operator==(const SkylineTile&) const = default;
    std::optional<TileKey> key() const {
        if(parent) return parent->key;
        for(const auto& child:children) if(child) {
            const auto k=child->key;
            return TileKey{k.zoom-1,k.x/2,k.y/2};
        }
        return {};
    }
};
using SkylineWindow = std::array<SkylineTile,32*32>;
// Avoid materializing 5,120 temporary handles on the stack.
inline const SkylineWindow emptySkyline{};
inline int skylineSlot(TileKey key) { return (key.y&31)*32+(key.x&31); }
inline MapData& footprintSlot(SkylineWindow& window,TileKey key) {
    if(key.zoom==StreamPolicy{}.localZoom-2) return window[skylineSlot(key)].parent;
    const TileKey parent{key.zoom-1,key.x/2,key.y/2};
    return window[skylineSlot(parent)].children[2*(key.y&1)+(key.x&1)];
}

struct MapPlan {
    std::vector<TileKey> local, skyline;
};

inline MapPlan planMaps(const std::vector<TileKey>& terrain,Geodetic eye,
                        std::optional<Geodetic> ahead,float buildings_m,bool bakeGround=false) {
    MapPlan result;
    constexpr int zoom=StreamPolicy{}.localZoom-2;
    if(terrain.empty() || terrain.front().zoom!=zoom+2) return result;
    const int side=tileSide(zoom);
    const auto centre=tileFor(eye,zoom);
    const auto delta=[](int x,int origin,int n) { return (x-origin+n+n/2)%n-n/2; };
    // Measure to the nearest point of each tile, not its centre. At a
    // corner, all four adjoining tiles matter more than a distant sibling.
    const auto point=[&](Geodetic at) {
        const auto key=tileFor(at,zoom);
        auto p=tileUv(key,at);
        p[0]+=delta(key.x,centre.x,side);
        p[1]+=key.y-centre.y;
        return p;
    };
    const auto here=point(eye),next=ahead ? point(*ahead) : here;
    const auto fine=tileFor(eye,zoom+1);
    const auto rank=[&](TileKey k) {
        // On exact tile boundaries multiple neighbours have zero distance.
        // Always start the two tiles that actually own the observer.
        if(k==centre) return -2.;
        if(k==fine) return -1.;
        const int scale=1<<(k.zoom-zoom);
        const double half=.5/scale;
        const double x=delta(k.x,centre.x*scale,side*scale)/double(scale)+half;
        const double y=k.y/double(scale)-centre.y+half;
        const auto distance=[&](auto p) {
            return std::hypot(std::max(0.,std::abs(x-p[0])-half),std::max(0.,std::abs(y-p[1])-half));
        };
        return std::min(distance(here),distance(next)+.15);
    };
    for(auto key:terrain) if(key.zoom==zoom) result.local.push_back(key);
    const auto future=ahead ? tileFor(*ahead,zoom+1) : fine;
    const int dx=std::clamp(delta(future.x,fine.x,2*side),-1,1);
    const int dy=std::clamp(future.y-fine.y,-1,1);
    for(int y=-2;y<=2;++y) for(int x=-2;x<=2;++x) {
        if((std::abs(x)>1 || std::abs(y)>1) && (std::abs(x-dx)>1 || std::abs(y-dy)>1)) continue;
        if(fine.y+y<0 || fine.y+y>=2*side) continue;
        result.local.push_back({zoom+1,(fine.x+x+2*side)%(2*side),fine.y+y});
    }
    // Keep terrain-planner order for ties beyond the two central tiles.
    std::stable_sort(result.local.begin(),result.local.end(),[&](TileKey a,TileKey b){return rank(a)<rank(b);});
    // The third local map worker can cover the entire destination
    // region while the first two deliver its exact shore and streets.
    const auto coarse=tileFor(eye,zoom-2);
    if(std::ranges::find(terrain,coarse)!=terrain.end())
        result.local.insert(result.local.begin()+std::min<size_t>(2,result.local.size()),coarse);
    for(auto key:terrain) if(key.zoom==zoom-2 && key!=coarse) result.local.push_back(key);
    if(buildings_m<=0 && !bakeGround) return result;
    const double width=40075016.686*std::cos(tileCenter(centre).latitude_deg*std::numbers::pi/180.)/side;
    const double radius=std::min(buildings_m/width,double(StreamPolicy::outerRadiusTiles)*StreamPolicy::horizonScale/4.);
    // Prefetch one fine DEM tile beyond visibility; this ring has its
    // own low-priority workers and cannot occupy a local map worker.
    const double reach=radius+.27;
    const double ground=bakeGround ? StreamPolicy::outerRadiusTiles*StreamPolicy::horizonScale/4.+.27 : reach;
    // Cover the skyline quickly, then refine every visible quadrant.
    // Roof-only tiles beyond the card range come after both passes.
    for(auto origin:{centre,fine}) {
        const int scale=1<<(origin.zoom-zoom);
        const int span=side*scale,extent=int(std::ceil(ground*scale));
        const auto first=result.skyline.size();
        for(int y=-extent;y<=extent;++y) for(int x=-extent;x<=extent;++x) {
            if(origin.y+y<0 || origin.y+y>=span) continue;
            const TileKey k{origin.zoom,(origin.x+x+span)%span,origin.y+y};
            if(rank(k)<=ground && std::ranges::find(result.local,k)==result.local.end()) result.skyline.push_back(k);
        }
        std::stable_sort(result.skyline.begin()+first,result.skyline.end(),
                         [&](TileKey a,TileKey b){return rank(a)<rank(b);});
    }
    if(bakeGround && buildings_m>0)
        std::stable_partition(result.skyline.begin(),result.skyline.end(),[&](TileKey k){return rank(k)<=reach;});
    return result;
}
// The terrain's unwrapped UV repeats every 32 z13 tiles (64 z14).
// A directory, rather than wrapping at three, keeps the fine 3x3 window
// correctly aligned across the date line and leaves unloaded entries zero.
struct AirportAtlas {
    static constexpr unsigned slotWords=MapTile::slotWords-MapTile::coverWords;
    std::array<MapData,9> tiles{};
    std::array<unsigned,32*32> directory{};

    void select(const MapWindow& detail) {
        tiles={};
        directory={};
        unsigned slot=0;
        for(const auto& t:detail) {
            if(!t || !t->airportLayers() || t->transport.empty()) continue;
            if(slot==tiles.size()) break;
            const auto key=t->key;
            directory[(key.y&31)*32+(key.x&31)]=(slot<<5)|t->airportLayers();
            tiles[slot++]=t;
        }
    }
};
// Compact z11 masks are separate from the detail atlas: their toroidal
// slots can never replace a navigable shoreline or a building tile.
static_assert(StreamPolicy::horizonSpan==8);
using HorizonWindow = std::array<MapData,StreamPolicy::horizonSpan*StreamPolicy::horizonSpan>;
inline int horizonSlot(TileKey k) { return (k.y&7)*8+(k.x&7); }

// Read only the OpenMapTiles layers used by the simulation. All views are
// bounded by their enclosing protobuf message and expire on the worker.
namespace mvt {
struct Reader {
    std::string_view bytes;
    std::string_view take(std::size_t n) {
        if (n > bytes.size()) throw std::invalid_argument("Truncated vector tile");
        auto data = bytes.substr(0,n);
        bytes.remove_prefix(n);
        return data;
    }
    std::uint64_t number() {
        std::uint64_t n = 0;
        for (int shift=0; shift<64; shift+=7) {
            const unsigned b = static_cast<unsigned char>(take(1)[0]);
            n |= std::uint64_t(b & 127) << shift;
            if (b < 128) return n;
        }
        throw std::invalid_argument("Invalid tile integer");
    }
    int delta() {
        const auto n = number();
        if (n > 1'000'000) throw std::invalid_argument("Invalid tile coordinate");
        return int(n >> 1) ^ -int(n & 1);
    }
    template<class F> void fields(F visit) {
        while (!bytes.empty()) {
            const auto tag = number();
            std::string_view data;
            std::uint64_t n = 0;
            switch (tag & 7) {
            case 0: n = number(); break;
            case 1: case 5: {
                const auto fixed = take((tag & 7) == 1 ? 8 : 4);
                for (std::size_t i=0; i<fixed.size(); ++i)
                    n |= std::uint64_t(static_cast<unsigned char>(fixed[i])) << (8*i);
                break;
            }
            case 2: data = take(number()); break;
            default: throw std::invalid_argument("Unsupported tile wire type");
            }
            visit(int(tag >> 3), data, n);
        }
    }
};

using Point=MapTile::Point;
using Path = std::vector<Point>;
constexpr int side = MapTile::side;

// Evaluate a narrow distance band against the original subpixel vectors
// on the tile worker. Walking the major axis keeps long diagonals linear.
inline void shoreline(MapTile& tile,Point a,Point b,int& budget) {
    bool swap=std::abs(b.y-a.y)>std::abs(b.x-a.x);
    if(swap) { std::swap(a.x,a.y); std::swap(b.x,b.y); }
    if(a.x>b.x) std::swap(a,b);
    float dx=b.x-a.x,dy=b.y-a.y;
    if(dx<.0001f) return;
    if(tile.surface.empty()) tile.surface.resize(side*side,31);
    for(int i=std::max(0,int(a.x)-2);i<std::min(side,int(b.x)+3);++i) {
        float u=i+.5f-a.x;
        int k=int(a.y+dy*std::clamp(u/dx,0.f,1.f));
        for(int j=std::max(0,k-3);j<=std::min(side-1,k+3);++j) {
            if(--budget<0) throw std::invalid_argument("Excessive shoreline");
            float v=j+.5f-a.y,t=std::clamp((u*dx+v*dy)/(dx*dx+dy*dy),0.f,1.f);
            auto& d=tile.surface[swap ? i*side+j : j*side+i];
            d=static_cast<unsigned char>(std::min(float(d),16*std::hypot(u-t*dx,v-t*dy)));
        }
    }
}

// Even-odd scan conversion handles islands, lakes with holes and multipart
// features. Work in tile pixels, clipping the provider's buffered margins.
template<class T> inline void fill(std::vector<T>& output, const std::vector<Path>& paths,
                 std::type_identity_t<T> value, int& budget,MapTile* waterTile=nullptr) {
    std::array<std::vector<float>,side> rows;
    int first=side, last=0;
    for (const auto& path : paths) {
        if (path.size()<3) continue;
        auto a=path.back();
        for (auto b : path) {
            if(waterTile) shoreline(*waterTile,a,b,budget);
            const int lo=std::max(0,int(std::ceil(std::min(a.y,b.y)-.5f)));
            const int hi=std::min(side,int(std::ceil(std::max(a.y,b.y)-.5f)));
            for (int y=lo; y<hi; ++y) {
                if (--budget<0) throw std::invalid_argument("Tile too complex");
                rows[y].push_back(a.x+(b.x-a.x)*(y+.5f-a.y)/(b.y-a.y));
            }
            first=std::min(first,lo);
            last=std::max(last,hi);
            a=b;
        }
    }
    for (int y=first; y<last; ++y) {
        auto& row=rows[y];
        std::ranges::sort(row);
        for (std::size_t i=1; i<row.size(); i+=2) {
            int left=std::max(0,int(std::ceil(row[i-1]-.5f)));
            int right=std::min(side,int(std::ceil(row[i]-.5f)));
            for (int x=left; x<right; ++x) {
                if (--budget<0) throw std::invalid_argument("Tile too complex");
                auto& cell=output[y*side+x];
                cell=std::max(cell,value);
            }
        }
    }
}

inline MapTile::BuildingUse buildingUse(std::string_view value) {
    using Use=MapTile::BuildingUse;
    if(value=="house" || value=="detached" || value=="bungalow" || value=="cabin") return Use::house;
    if(value=="apartments" || value=="terrace" || value=="dormitory" || value=="hotel") return Use::apartments;
    if(value=="office" || value=="commercial" || value=="retail") return Use::office;
    if(value=="industrial" || value=="warehouse" || value=="hangar" || value=="barn") return Use::industrial;
    return Use::unknown;
}

inline void building(MapTile& tile, const Path& path, float height,float bottom=0,
                     MapTile::BuildingUse use=MapTile::BuildingUse::unknown) {
    // The input byte and geometry budgets bound decoding. Never truncate a
    // dense city tile by feature count: distance changes the mesh, not the population.
    if (path.size()<3) return;
    float area=0, longest=0, angle=0;
    auto a=path.back();
    for (auto b:path) {
        const float dx=b.x-a.x, dy=b.y-a.y, len=dx*dx+dy*dy;
        area+=a.x*b.y-b.x*a.y;
        if (len>longest) { longest=len; angle=std::atan2(dy,dx); }
        a=b;
    }
    if (area<=0) return; // interior ring in screen coordinates
    const float c=std::cos(angle), s=std::sin(angle);
    float l=1e9f,r=-1e9f,t=1e9f,b=-1e9f;
    for (auto p:path) {
        const float x=p.x*c+p.y*s, y=p.y*c-p.x*s;
        l=std::min(l,x); r=std::max(r,x); t=std::min(t,y); b=std::max(b,y);
    }
    const float u=((l+r)*c-(t+b)*s)/(2*side), v=((t+b)*c+(l+r)*s)/(2*side);
    if (u<0 || v<0 || u>=1 || v>=1 || r<=l || b<=t) return;
    const float scale=std::sqrt(std::min(1.f,area/(2*(r-l)*(b-t))))/side;
    tile.buildings.push_back({u,v,(r-l)*scale,(b-t)*scale,-angle,height,bottom<height ? bottom : 0.f,use});
}

// Index centerlines in small bins on the download worker. Keeping vectors
// instead of painting the cover pixels preserves narrow rails at low altitude.
struct Routes {
    static constexpr int bins=MapTile::bins;
    static constexpr int header=bins*bins+2;
    static constexpr unsigned taxi=1024,runway=2048,soft=4096,lighted=8192,levelCrossing=16384;
    enum Area : unsigned char { apron=1,taxiSurface=2,runwaySurface=3 };
    std::vector<unsigned char> pavement,airfield;
    std::vector<std::pair<Point,Point>> mappedRunways;
    const aviation::Catalog* catalog;
    std::vector<std::vector<unsigned>> index=std::vector<std::vector<unsigned>>(bins*bins);
    std::vector<unsigned> segments;
    std::vector<unsigned> wayStarts;
    std::unordered_map<unsigned,RoadRule> traffic;
    RoadRule rule(unsigned offset) const {
        auto it=traffic.find(offset);
        return it==traffic.end() ? RoadRule{} : it->second;
    }
    unsigned entries=0;
    float metersPerPixel;

    explicit Routes(TileKey key,const aviation::Catalog* source=nullptr) : catalog(source) {
        const auto center=tileCenter(key);
        const auto east=LocalFrame(center).toLocal(tileCoordinate(key,1,.5));
        metersPerPixel=2*std::hypot(east.east_m,east.north_m)/side;
    }

    // Endpoints are signed, including the tile provider's buffered margins.
    static unsigned pack(Point p) {
        const auto encode=[](float x){ return unsigned(std::lround(x*16)+32768); };
        return encode(p.x) | (encode(p.y)<<16);
    }
    static Point unpack(unsigned p) {
        return {(int(p&65535)-32768)/16.f,(int(p>>16)-32768)/16.f};
    }

    // Clip out duplicate provider margins. Do this after ALL layers are
    // decoded: the transportation layer can precede the water polygons.
    void crossings(MapTile& tile,int& budget) const {
        for(size_t i=0;i<segments.size();) {
            auto a=unpack(segments[i]),b=unpack(segments[i+1]);
            unsigned flags=segments[i+2];
            i+=3;
            if(flags&(runway|taxi)) { i+=4; continue; }
            float lo=0,hi=1;
            auto clip=[&](float x,float dx) {
                if(dx==0) return x>=0 && x<side;
                float l=-x/dx,h=(side-x)/dx;
                lo=std::max(lo,std::min(l,h));
                hi=std::min(hi,std::max(l,h));
                return lo<hi;
            };
            if(!clip(a.x,b.x-a.x) || !clip(a.y,b.y-a.y)) continue;
            auto at=[&](float t){return Point{std::lerp(a.x,b.x,t),std::lerp(a.y,b.y,t)};};
            auto wet=[&](float t){auto p=at(t);return tile.wetness(p.x,p.y)>=.5f;};
            const auto appendCrossing=[&](float start,float end) {
                const Point p=at(start),q=at(end);
                if(p.x==q.x && p.y==q.y) return;
                const bool rail=flags&256,tag=flags&512;
                auto& spans=tile.crossings;
                // Never concatenate different ways by feature order. In
                // particular a side arm may start at the last through
                // vertex. The bridge planner joins aligned ways later.
                if(!spans.empty() && !std::binary_search(wayStarts.begin(),wayStarts.end(),unsigned(i-3)) &&
                   spans.back().rail==rail && spans.back().width==(flags&255) &&
                   std::hypot(spans.back().line.back().x-p.x,spans.back().line.back().y-p.y)<.01f) {
                    spans.back().line.push_back(q);
                    spans.back().tagged|=tag;
                } else if(spans.size()<4096) spans.push_back({{p,q},flags&255,rail,tag});
            };
            const int n=1+int(3*(hi-lo)*std::hypot(b.x-a.x,b.y-a.y));
            bool inside=wet(lo);
            float start=lo,prev=lo;
            for(int j=1;j<=n;++j) {
                if(--budget<0) throw std::invalid_argument("Excessive route length");
                float t=std::lerp(lo,hi,float(j)/n);
                bool now=wet(t);
                if(inside!=now) {
                    float l=prev,h=t;
                    for(int k=0;k<6;++k) {
                        float m=(l+h)*.5f;
                        if(wet(m)==inside) l=m; else h=m;
                    }
                    if(inside) appendCrossing(start,h);
                    else start=h;
                    inside=now;
                }
                prev=t;
            }
            // Entry can occur in the very last sampling interval. Keep
            // the wet tail up to the bend so the ramp starts at the bank.
            if(inside) appendCrossing(start,hi);
        }
    }

    void add(MapTile& tile, const Path& path, int width, bool rail, bool bridge, int& budget,
             unsigned air=0,aviation::Paint paint={},int layer=0,RoadRule flow={},
             std::span<unsigned> offsets={},std::span<const unsigned char> owners={},unsigned owner=0) {
        wayStarts.push_back(unsigned(segments.size()));
        float along=0;
        const float reach=(width*.5f+1.f)/metersPerPixel;
        const auto bin=[](float x){ return int(std::floor(x*bins/side)); };
        for (std::size_t i=1;i<path.size();++i) {
            const auto a=path[i-1], b=path[i];
            const float dx=b.x-a.x, dy=b.y-a.y, len=std::hypot(dx,dy);
            if (len<.001f) continue;
            const float phase=std::fmod(along,12.f);
            along+=len*metersPerPixel;
            // Each paint job owns complete segments. Advance the phase even
            // across segments belonging to another part of the same path.
            if(!owners.empty() && owners[i-1]!=owner) continue;
            const int x0=std::max(0,bin(std::min(a.x,b.x)-reach));
            const int x1=std::min(bins-1,bin(std::max(a.x,b.x)+reach));
            const int y0=std::max(0,bin(std::min(a.y,b.y)-reach));
            const int y1=std::min(bins-1,bin(std::max(a.y,b.y)+reach));
            if (x1<x0 || y1<y0) continue;
            const unsigned offset=header+unsigned(segments.size());
            // Reserve room for an optional two-bit apron/taxi/runway mask.
            constexpr int limit=MapTile::slotWords-MapTile::coverWords-side*side/16-MapTile::rampWords;
            const unsigned words=air ? 7 : 3;
            if (offset+words+entries>=limit) {
                if(!offsets.empty()) throw std::length_error("Route paint segment capacity");
                return;
            }
            if(!offsets.empty()) offsets[i-1]=offset;
            const unsigned tag=layer>=-7 && layer<=7 ? unsigned(layer)&15 : 8;
            if(tag==8) tile.routeLayers.emplace(offset,layer);
            if(flow.direction || flow.limit || flow.circle || flow.motorway || flow.ramp) traffic.emplace(offset,flow);
            segments.insert(segments.end(),{pack(a),pack(b),unsigned(width)|(rail?256u:0u)|
                (bridge?512u:0u)|air|(paint.unpaved ? soft : 0u)|(paint.lighted ? lighted : 0u)|
                (unsigned(phase*256)<<16)|(tag<<28)});
            if(air) {
                float before=along-len*metersPerPixel;
                segments.insert(segments.end(),{paint.first,paint.second,std::bit_cast<unsigned>(paint.fromStart+before),
                                                std::bit_cast<unsigned>(paint.toEnd-before)});
                ++(air==runway ? tile.runwaySegments : tile.taxiSegments);
            } else ++(rail ? tile.rails : tile.roads);
            constexpr float binSize=float(side)/bins;
            for (int y=y0;y<=y1;++y) for (int x=x0;x<=x1;++x) {
                if (--budget<0) throw std::invalid_argument("Transportation layer too complex");
                const float cross=((x+.5f)*binSize-a.x)*dy-((y+.5f)*binSize-a.y)*dx;
                if (std::abs(cross)>len*(reach+.708f*binSize)) continue;
                auto& cell=index[y*bins+x];
                if (cell.size()>=255 || offset+words+entries>=limit) {
                    if(!offsets.empty()) throw std::length_error("Route paint bin capacity");
                    if(cell.size()>=255) continue;
                    return;
                }
                cell.push_back(offset);
                ++entries;
            }
        }
    }

    void airPath(MapTile& tile,const Path& path,bool strip,std::string_view ref,int& budget,int width=0) {
        if(path.size()<2) return;
        aviation::Paint paint;
        if(!strip) {
            paint.first=aviation::inscription(ref);
            add(tile,path,width ? width : 18,false,false,budget,taxi,paint);
            return;
        }
        auto a=path.front(),b=path.back();
        const float dx=b.x-a.x,dy=b.y-a.y;
        const float length=std::hypot(dx,dy)*metersPerPixel;
        if(length<.1f) return;
        mappedRunways.emplace_back(a,b);
        if(width) paint.width=width;
        // OSM ways are not necessarily digitized in designation order.
        auto split=ref.find_first_of("/-;");
        paint.first=aviation::designation(ref.substr(0,split));
        if(split!=ref.npos) paint.second=aviation::designation(ref.substr(split+1));
        if(paint.first) {
            const int heading=10*(int(paint.first&63)-1)+int((paint.first>>6)&63)-1;
            const double angle=heading*std::numbers::pi/18;
            if(dx*std::sin(angle)-dy*std::cos(angle)<0) std::swap(paint.first,paint.second);
        }
        const auto clipped=[](Point p){return p.x<=0 || p.y<=0 || p.x>=side || p.y>=side;};
        paint.fromStart=clipped(a) ? 10000.f : 0.f;
        paint.toEnd=length+(clipped(b) ? 10000.f : 0.f);
        if(catalog) catalog->match(tile.key,a.x,a.y,b.x,b.y,metersPerPixel,paint);
        if(paint.surveyed) ++tile.matchedRunways;
        add(tile,path,paint.width,false,false,budget,runway,paint);
    }

    // Some airports have only a pavement polygon or a missing centreline
    // on one side of a tile boundary. Use published end coordinates there;
    // keep the mapped line if present, even when its reference is missing.
    void missingRunways(MapTile& tile,int& budget) {
        if(!catalog || (airfield.empty() && !tile.airportLayers() && tile.airports.empty())) return;
        catalog->nearby(tile.key,[&](const aviation::Runway& r) {
            const auto [x,y]=catalog->pixel(tile.key,r.a);
            const auto [ex,ey]=catalog->pixel(tile.key,r.b);
            const float dx=ex-x,dy=ey-y,len=std::hypot(dx,dy),length=len*metersPerPixel;
            if(length<100 || length>8000 || r.displacedA+r.displacedB>=length) return;
            const int width=r.width>=5 ? int(std::round(r.width)) : 45;
            const float margin=(width*.5f+1)/metersPerPixel;
            float lo=0,hi=1;
            const auto clip=[&](float start,float delta) {
                if(delta==0) return start>=-margin && start<=side+margin;
                float a=(-margin-start)/delta,b=(side+margin-start)/delta;
                lo=std::max(lo,std::min(a,b));
                hi=std::min(hi,std::max(a,b));
                return lo<hi;
            };
            if(!clip(x,dx) || !clip(y,dy)) return;
            for(const auto& [a,b]:mappedRunways) {
                const float cross=(a.x-x)*dy-(a.y-y)*dx;
                const float angle=(b.x-a.x)*dy-(b.y-a.y)*dx;
                if(std::abs(cross)*metersPerPixel<len*65 &&
                   std::abs(angle)<.1f*len*std::hypot(b.x-a.x,b.y-a.y)) return;
            }
            aviation::Paint paint{r.low,r.high,lo*length-r.displacedA,
                                  (1-lo)*length-r.displacedB,width,r.unpaved,true,r.lighted};
            add(tile,{{x+lo*dx,y+lo*dy},{x+hi*dx,y+hi*dy}},width,false,false,budget,runway,paint);
            ++tile.matchedRunways;
        });
    }

    // A branch must terminate on a through road. A simple intersection
    // of two polylines is not enough: it might be an underpass. Work in
    // the existing segment bins and compare the MVT layer tags.
    void findRoadJunctions(MapTile& tile) const {
        auto& sites=tile.roadJunctions;
        tile.signs.clear();
        sites.clear();
        if(tile.roads<2) return;
        const auto& data=tile.transport;
        const auto dot=[](Point a,Point b){return a.x*b.x+a.y*b.y;};
        const auto sub=[](Point a,Point b){return Point{a.x-b.x,a.y-b.y};};
        const auto unit=[](Point d) {
            const float length=std::max(.0001f,std::hypot(d.x,d.y));
            return Point{d.x/length,d.y/length};
        };
        const auto bin=[](float x){return std::min(int(x*bins/side),bins-1);};
        constexpr unsigned skip=256|runway|taxi;
        const float slack=std::min(.09f,.75f/metersPerPixel);
        const auto endpoint=[&](unsigned branch,Point p,Point q,int travel) {
            if(p.x<0 || p.y<0 || p.x>side || p.y>side) return;
            const auto& cell=index[bin(p.y)*bins+bin(p.x)];
            if(cell.size()<2) return;
            const auto out=unit(sub(q,p));
            if(dot(out,out)<.99f) return;
            Point arms[2]{};
            unsigned widths[2]{};
            bool crosses=false,circle=false;
            float score[2]={.78f,.78f};
            const int z=tile.routeLayer(branch);
            for(unsigned k:cell) {
                if(k==branch || (data[k+2]&skip) || tile.routeLayer(k)!=z) continue;
                const auto a=unpack(data[k]),b=unpack(data[k+1]);
                const auto ab=sub(b,a),ap=sub(p,a);
                const float t=std::clamp(dot(ap,ab)/std::max(.0001f,dot(ab,ab)),0.f,1.f);
                if(std::hypot(ap.x-t*ab.x,ap.y-t*ab.y)>slack) continue;
                // Both arms can belong to one unsplit way, or to separate
                // features on either side of a bend in the bridge.
                for(auto end:{a,b}) {
                    const auto delta=sub(end,p);
                    if(dot(delta,delta)<=slack*slack) continue;
                    const auto d=unit(delta);
                    const float cosine=dot(d,out);
                    if(cosine<-.78f) crosses=true;
                    const int i=d.x*out.y>d.y*out.x;
                    if(std::abs(cosine)<score[i]) {
                        arms[i]=d;
                        widths[i]=data[k+2]&255;
                        circle|=rule(k).circle;
                        score[i]=std::abs(cosine);
                    }
                }
            }
            if(dot(arms[0],arms[1])>=-.78f) return;
            const auto along=unit(sub(arms[1],arms[0]));
            const unsigned width=data[branch+2]&255,major=std::min(widths[0],widths[1]);
            if(!crosses) sites.push_back({p,along,out,width});
            // Only the minor incoming leg yields. An X needs a real
            // shared vertex; grade-separated ways never qualify.
            const auto flow=rule(branch);
            if((flow.direction && flow.direction!=travel) || flow.circle ||
               (!circle && major<=width) || width>=14 || (data[branch+2]&512)) return;
            const float sine=std::abs(along.x*out.y-along.y*out.x);
            const float setBack=(major*.5f+2.f+.5f*width*std::abs(dot(out,along)))/std::max(.5f,sine);
            const Point at{p.x+out.x*setBack/metersPerPixel,p.y+out.y*setBack/metersPerPixel};
            using Sign=MapTile::TrafficSign;
            if(p.x>=side || p.y>=side || tile.signs.size()>=4096) return;
            const bool stop=!circle && (sine<.82f || (major>=11 && width<=9));
            tile.signs.push_back({at,{-out.x,-out.y},stop ? Sign::stop : Sign::yield,width});
        };
        for(unsigned k=header;k<data.size();) {
            const auto flags=data[k+2];
            if(!(flags&skip)) {
                const auto a=unpack(data[k]),b=unpack(data[k+1]);
                endpoint(k,a,b,-1);
                endpoint(k,b,a,1);
            }
            k+=flags&(taxi|runway) ? 7 : 3;
        }
    }

    static constexpr unsigned routeClass=256|512|taxi|runway;
    static Point sub(Point a,Point b) { return {a.x-b.x,a.y-b.y}; }
    static float cross(Point a,Point b) { return a.x*b.y-a.y*b.x; }

    // Work in the rail tile's coordinates, even if the approaching road
    // terminates on the opposite side of an unbuffered tile edge.
    static std::optional<MapTile::LevelCrossing> intersection(
        const MapTile& tracks,unsigned rail,const MapTile& roads,unsigned road,
        float scale,Point offset={}) {
        const auto& line=tracks.transport;
        const auto& street=roads.transport;
        if((street[road+2]&routeClass) || tracks.routeLayer(rail)!=roads.routeLayer(road)) return {};
        const auto a=unpack(line[rail]),r=sub(unpack(line[rail+1]),a);
        auto b=unpack(street[road]);
        const auto d=sub(unpack(street[road+1]),b);
        b.x+=offset.x; b.y+=offset.y;
        const float det=cross(r,d);
        if(det==0) return {}; // parallel tracks are not crossings
        const float t=cross(sub(b,a),d)/det,u=cross(sub(b,a),r)/det;
        const float len=std::hypot(d.x,d.y),railLen=std::hypot(r.x,r.y);
        const float width=float(street[road+2]&255);
        const float slack=std::min(.75f,.09f*scale);
        const float pastRail=std::max(-t,t-1)*railLen*scale;
        const float pastRoad=std::max(-u,u-1)*len*scale;
        // A way can stop inside the other surface rather than reaching
        // its centreline. Require the finite ends to actually overlap;
        // don't extend two unrelated approaches into a fictitious junction.
        if(pastRail>slack || pastRoad>slack) {
            if(std::min(pastRail,pastRoad)>slack || std::max(pastRail,pastRoad)>width*.5f) return {};
        }
        // Anchor the gate pair on the road axis even if a split in
        // the railway lies just inside the pavement. Otherwise the two
        // halves of one track could generate two offset pairs of gates.
        const Point p{a.x+t*r.x,a.y+t*r.y};
        const float sine=std::abs(det)/(len*railLen);
        const float cosine=std::sqrt(std::max(0.f,1-sine*sine));
        const float reach=(3.5f+(.5f*width+.8f)*cosine)/std::max(.03f,sine);
        return MapTile::LevelCrossing{p,{d.x/len,d.y/len},width,reach,
                                      {r.x/railLen,r.y/railLen},tracks.routeLayer(rail)};
    }

    static unsigned binAt(Point p) {
        const auto cell=[](float v){return std::clamp(int(v*bins/side),0,bins-1);};
        return cell(p.y)*bins+cell(p.x);
    }

    // Intersect finite way segments in their existing spatial bins on the
    // tile worker. Only the half-open bin containing the hit owns it, even
    // when both routes end at a shared node or the tile has a buffer.
    void findLevelCrossings(MapTile& tile) const {
        auto& sites=tile.levelCrossings;
        sites.clear();
        if(!tile.rails || !tile.roads) return;
        auto& data=tile.transport;
        // Separate 10 m buckets keep shared-node and parallel-track
        // merging local even on tiles with large railway yards.
        std::unordered_multimap<unsigned,size_t> nearby;
        const auto bucket=[](int x,int y){return (unsigned(y)<<16)|(unsigned(x)&65535u);};
        for(unsigned bin=0;bin<index.size();++bin) {
            const auto& cell=index[bin];
            if(cell.size()<2) continue;
            for(unsigned rail:cell) {
                if((data[rail+2]&routeClass)!=256) continue;
                for(unsigned road:cell) {
                    const auto hit=intersection(tile,rail,tile,road,metersPerPixel);
                    if(!hit) continue;
                    const auto p=hit->centre;
                    if(p.x<0 || p.y<0 || p.x>side || p.y>side) continue;
                    // The end of a stub can be in a different bin from
                    // the projected centreline, especially on wide roads.
                    const auto a=unpack(data[rail]),b=unpack(data[rail+1]);
                    const Point contact{std::clamp(p.x,std::min(a.x,b.x),std::max(a.x,b.x)),
                                        std::clamp(p.y,std::min(a.y,b.y),std::max(a.y,b.y))};
                    if(binAt(contact)!=bin || tile.wetness(p.x,p.y)>=.5f) continue;
                    data[road+2]|=levelCrossing;
                    data[rail+2]|=levelCrossing;
                    const int x=int(p.x*metersPerPixel/10),y=int(p.y*metersPerPixel/10);
                    size_t match=sites.size();
                    float nearest=10.f;
                    for(int i=x-1;i<=x+1;++i) for(int j=y-1;j<=y+1;++j) {
                        auto [it,end]=nearby.equal_range(bucket(i,j));
                        for(;it!=end;++it) {
                            const auto& site=sites[it->second];
                            const auto gap=sub(p,site.centre);
                            if(hit->layer!=site.layer || std::abs(cross(hit->road,site.road))>=.32f ||
                               std::abs(cross(hit->road,gap))*metersPerPixel>=1.6f) continue;
                            const float distance=std::hypot(gap.x,gap.y)*metersPerPixel;
                            if(distance<nearest) { match=it->second; nearest=distance; }
                        }
                    }
                    if(match==sites.size()) {
                        nearby.emplace(bucket(x,y),sites.size());
                        sites.push_back(*hit);
                    } else {
                        auto& site=sites[match];
                        site.approach=std::max(site.approach,hit->approach+nearest);
                        site.width=std::max(site.width,hit->width);
                    }
                }
            }
        }
    }

    // Only visit paired boundary bins when the neighbouring map arrives.
    // Includes corner-only neighbours; never modify a shared decoded tile.
    static void seamCrossings(const MapTile& tile,const MapTile& other,int dx,int dy,auto emit) {
        const auto& tracks=tile.transport;
        const auto& roads=other.transport;
        if(!tile.rails || !other.roads || tracks.empty() || roads.empty()) return;
        const float scale=std::bit_cast<float>(tracks[header-2]);
        const Point offset{float(dx*side),float(dy*side)};
        const auto edge=[](float& v,int step) {
            if(!step) return v>=0 && v<=side;
            const float boundary=step>0 ? float(side) : 0.f;
            if(std::abs(v-boundary)>.09f) return false;
            v=boundary;
            return true;
        };
        for(int y=dy>0 ? bins-1 : 0;y<(dy<0 ? 1 : bins);++y)
            for(int x=dx>0 ? bins-1 : 0;x<(dx<0 ? 1 : bins);++x) {
                const unsigned bin=y*bins+x;
                const auto a=tracks[bin],b=roads[(y-dy*(bins-1))*bins+x-dx*(bins-1)];
                if(!a || !b) continue;
                for(unsigned i=0;i<(a&255);++i) {
                    const unsigned rail=tracks[(a>>8)+i];
                    if((tracks[rail+2]&routeClass)!=256) continue;
                    for(unsigned j=0;j<(b&255);++j) {
                        const unsigned road=roads[(b>>8)+j];
                        auto hit=intersection(tile,rail,other,road,scale,offset);
                        if(!hit) continue;
                        auto& p=hit->centre;
                        if(!edge(p.x,dx) || !edge(p.y,dy) || binAt(p)!=bin) continue;
                        if(tile.wetness(p.x,p.y)<.5f && other.wetness(p.x-offset.x,p.y-offset.y)<.5f)
                            emit(*hit);
                    }
                }
            }
    }

    void finish(MapTile& tile) const {
        // Avoid scattering trees on open infield grass, but retain mapped woodland.
        for(size_t i=0;i<airfield.size();++i)
            if(airfield[i] && tile.cover[i]==MapTile::grass) tile.cover[i]=MapTile::land;
        if (!entries && pavement.empty()) return;
        auto& data=tile.transport;
        data.reserve(header+segments.size()+entries);
        data.resize(header);
        data[header-2]=std::bit_cast<unsigned>(metersPerPixel);
        data.insert(data.end(),segments.begin(),segments.end());
        findRoadJunctions(tile);
        findLevelCrossings(tile);
        for (std::size_t i=0;i<index.size();++i) {
            const auto& cell=index[i];
            if (cell.empty()) continue;
            data[i]=(unsigned(data.size())<<8)|unsigned(cell.size());
            data.insert(data.end(),cell.begin(),cell.end());
        }
        if(!pavement.empty()) {
            data[header-1]=unsigned(data.size());
            data.resize(data.size()+pavement.size()/16);
            for(unsigned i=0;i<pavement.size();++i) if(pavement[i]) {
                data[data[header-1]+i/16]|=unsigned(pavement[i])<<(2*(i%16));
                if(tile.cover[i]<MapTile::water) tile.cover[i]=MapTile::land;
            }
        }
    }
};

struct Value { std::string_view text; double number=0; };
inline std::vector<Path> readPaths(Reader geometry,int extent,int& budget) {
    std::vector<Path> paths;
    int x=0,y=0;
    while (!geometry.bytes.empty()) {
        const auto command=geometry.number();
        const auto op=command&7;
        if (op==7) continue;
        if (op!=1 && op!=2) throw std::invalid_argument("Invalid tile path");
        for (auto i=command>>3; i; --i) {
            x+=geometry.delta(); y+=geometry.delta();
            if (std::abs(x)>2*extent || std::abs(y)>2*extent || --budget<0)
                throw std::invalid_argument("Invalid geometry");
            if (op==1) paths.emplace_back();
            if (paths.empty()) throw std::invalid_argument("Missing move");
            paths.back().push_back({float(x)*side/extent,float(y)*side/extent});
        }
    }
    return paths;
}

// Both the 3D terrain and the navigation chart consume the same protobuf
// dictionaries. Only walk geometry for features selected by the caller.
struct Feature {
    std::optional<std::uint64_t> sourceId;
    std::string_view access,service;
    double widthMetres=0;
    std::string_view layer,kind,subclass,local,latin,english,ref,icao,iata,surface;
    Reader geometry{};
    int type=0, extent=0, rank=0, admin=0, width=0, routeLayer=0;
    bool bridge=false,tunnel=false,hidden=false;
    RoadRule flow;
    float height=0,renderHeight=0,levels=0,bottom=0;
    MapTile::BuildingUse use=MapTile::BuildingUse::unknown;
};

inline void visitLayer(Reader input,auto accept,auto visit) {
    std::string_view name;
    int extent=4096;
    std::vector<std::string_view> keys, features;
    std::vector<Value> values;
    input.fields([&](int id, std::string_view data, std::uint64_t n) {
        if (id==1) name=data;
        if (id==2) features.push_back(data);
        if (id==3) keys.push_back(data);
        if (id==4) {
            Value value;
            Reader{data}.fields([&](int type,std::string_view str,std::uint64_t num) {
                if (type==1) value.text=str;
                else if (type==2) value.number=std::bit_cast<float>(std::uint32_t(num));
                else if (type==3) value.number=std::bit_cast<double>(num);
                    else if (type==4) value.number=double(std::bit_cast<std::int64_t>(num));
                else if (type==6) value.number=(num & 1) ? -1.-double(num>>1) : double(num>>1);
                else value.number=double(num);
            });
            values.push_back(value);
        }
        if (id==5) extent=int(n);
    });
    if (extent<1 || extent>65536 || !accept(name)) return;
    for (auto feature:features) {
        Feature f{};
        f.layer=name;
        f.extent=extent;
        Reader{feature}.fields([&](int id,std::string_view data,std::uint64_t n) {
            if (id==1) f.sourceId=n;
            if (id==3) f.type=int(n);
            if (id==4) f.geometry.bytes=data;
            if (id!=2) return;
            Reader tags{data};
            while (!tags.bytes.empty()) {
                auto k=keys.at(tags.number());
                auto v=values.at(tags.number());
                if (k=="class") f.kind=v.text;
                else if (k=="access") f.access=v.text;
                else if (k=="service") f.service=v.text;
                else if (k=="subclass") f.subclass=v.text;
                else if(name=="building" && (k=="building:use" || k=="building" || k=="use")) {
                    const auto use=buildingUse(v.text);
                    if(use!=MapTile::BuildingUse::unknown && (k!="building" || f.use==MapTile::BuildingUse::unknown))
                        f.use=use;
                }
                else if (k=="surface") f.surface=v.text;
                else if(k=="oneway") {
                    if(v.text=="-1" || v.number==-1) f.flow.direction=-1;
                    else if(v.text=="yes" || v.text=="1" || v.number==1) f.flow.direction=1;
                } else if(k=="junction" && v.text=="roundabout") f.flow.circle=true;
                else if(k=="ramp" && (v.number==1 || v.text=="yes" || v.text=="1")) f.flow.ramp=true;
                else if(k=="maxspeed") {
                    int speed=0;
                    if(!v.text.empty()) {
                        const char* end=v.text.data()+v.text.size();
                        const auto result=std::from_chars(v.text.data(),end,speed);
                        if(result.ec!=std::errc{} || speed<=0 || speed>160) continue;
                        const std::string_view suffix(result.ptr,end);
                        if(suffix==" mph" || suffix=="mph") speed=-speed;
                        else if(!suffix.empty() && suffix!=" km/h") continue;
                    } else if(v.number>0 && v.number<=160) speed=int(v.number);
                    if(speed>=-100 && speed<=160) f.flow.limit=speed;
                }
                else if (k=="layer" && (name=="transportation" || name=="road" || name=="railway")) {
                    if(!v.text.empty()) std::from_chars(v.text.data(),v.text.data()+v.text.size(),f.routeLayer);
                    else if(v.number>=-100 && v.number<=100) f.routeLayer=int(v.number);
                }
                else if (k=="brunnel") { f.bridge=v.text=="bridge"; f.tunnel=v.text=="tunnel"; }
                else if (k=="hide_3d") f.hidden=v.number!=0;
                else if (k=="width" && (name=="aeroway" || name=="transportation" || name=="road" || name=="railway")) {
                    double width=v.number;
                    if(!v.text.empty()) {
                        const auto end=v.text.data()+v.text.size();
                        const auto parsed=std::from_chars(v.text.data(),end,width);
                        if(parsed.ec!=std::errc{}) continue;
                        const std::string_view unit(parsed.ptr,end);
                        if(unit==" ft" || unit=="ft") width*=.3048;
                        else if(!unit.empty() && unit!="m" && unit!=" m") continue;
                    }
                    if(width>0 && width<=120) f.widthMetres=width;
                    if(width>=2 && width<=120) f.width=int(std::round(width));
                }
                else if (k=="render_min_height" && v.number>0 && v.number<1000) f.bottom=float(v.number);
                else if (k=="render_height" || k=="height" || k=="building:levels" || k=="levels") {
                    double h=v.number;
                    if(!v.text.empty()) {
                        auto end=v.text.data()+v.text.size();
                        auto parsed=std::from_chars(v.text.data(),end,h);
                        if(parsed.ec!=std::errc{}) continue;
                        std::string_view suffix(parsed.ptr,end);
                        if(suffix==" ft" || suffix=="ft" || suffix=="'") h*=.3048;
                        else if(!suffix.empty() && suffix!="m" && suffix!=" m") continue;
                    }
                    if(h>0 && h<1000) {
                        if(k=="height") f.height=float(h);
                        else if(k=="render_height") f.renderHeight=float(h);
                        else if(h<250) f.levels=float(h);
                    }
                }
                else if (k=="name" || k=="housenumber") f.local=v.text;
                else if (k=="name:latin" || (name=="place" && k=="name_int" && f.latin.empty())) f.latin=v.text;
                else if (k=="name:en" || (name=="place" && k=="name_en")) f.english=v.text;
                else if (k=="ref") f.ref=v.text;
                else if (k=="icao") f.icao=v.text;
                else if (k=="iata") f.iata=v.text;
                else if (k=="rank" && v.number>0 && v.number<10000) f.rank=int(v.number);
                else if (k=="admin_level" && v.number>0 && v.number<100) f.admin=int(v.number);
            }
        });
        if(!f.height) f.height=f.renderHeight ? f.renderHeight : 3.1f*f.levels;
        visit(f);
    }
}

inline unsigned char waterClass(const Feature& feature) {
    if(feature.kind=="ocean" || feature.kind=="sea") return MapTile::sea;
    if(feature.kind=="river" || feature.kind=="stream" || feature.kind=="drain" ||
       feature.kind=="canal" || feature.layer=="waterway") return MapTile::channel;
    return MapTile::basin;
}

// Scratch data on the vector-tile worker only. Land use describes an area,
// not the surface of every garden or park inside it. Only consult it for
// otherwise unclassified dry pixels. Physical open ground wins over zoning.
struct Ground {
    static constexpr float developedThreshold=4500.f;
    enum Zone : unsigned char { unknown, developed, open };
    std::vector<unsigned char> zones;
    std::vector<float> density;
    int bins=0;

    void paint(const std::vector<Path>& paths,Zone zone,int& budget) {
        if(zones.empty()) zones.resize(side*side);
        fill(zones,paths,zone,budget);
    }

    // Missing land-use polygons: estimate built-up patches, not a single
    // urban flag for the whole tile. Splat each building onto a ~60 m
    // lattice and interpolate, with no neighbour searches per pixel.
    void estimate(const MapTile& tile,float width) {
        if(tile.buildings.size()<3 || width<=0) return;
        bins=std::clamp(int(width/60+.5f),4,96);
        density.resize((bins+1)*(bins+1));
        const float radius=120.f*bins/width;
        for(const auto& b:tile.buildings) {
            const float area=b.developedArea(width);
            if(area<=0) continue;
            const float x=b.u*bins,y=b.v*bins;
            for(int j=std::max(0,int(y-radius));j<=std::min(bins,int(y+radius));++j)
                for(int i=std::max(0,int(x-radius));i<=std::min(bins,int(x+radius));++i) {
                    const float r2=(i-x)*(i-x)+(j-y)*(j-y);
                    density[j*(bins+1)+i]+=area*std::max(0.f,1-r2/(radius*radius));
                }
        }
        // A bilinear sample cannot exceed its highest tap. Skip the
        // per-pixel interpolation altogether on sparsely settled tiles.
        if(*std::max_element(density.begin(),density.end())<=developedThreshold) bins=0;
    }
    bool paved(int index) const {
        if(!zones.empty() && zones[index]!=unknown) return zones[index]==developed;
        if(!bins) return false;
        const float x=(index%side+.5f)*bins/side,y=(index/side+.5f)*bins/side;
        const int stride=bins+1,k=int(y)*stride+int(x);
        const auto row=[&](int i){return std::lerp(density[i],density[i+1],x-int(x));};
        // ~20% coverage under the 120 m radial kernel.
        return std::lerp(row(k),row(k+stride),y-int(y))>developedThreshold;
    }
};

// Sample land-use and building density on the tile worker, before the
// scratch zoning raster is released. Require sustained development on
// one side and open land on the other, not the edge of a single garden.
inline void signLimits(MapTile& tile,const Routes& routes,const Ground& ground) {
    using Sign=MapTile::TrafficSign;
    if(!tile.roads) return;
    const auto& data=tile.transport;
    const float scale=routes.metersPerPixel;
    const auto urban=[&](Point p) {
        const int x=std::clamp(int(p.x),0,side-1),y=std::clamp(int(p.y),0,side-1);
        return ground.paved(y*side+x);
    };
    for(unsigned k=0;k<routes.segments.size() && tile.signs.size()<4096;) {
        const unsigned at=k+Routes::header,flags=data[at+2],width=flags&255;
        k+=(flags&(Routes::taxi|Routes::runway)) ? 7 : 3;
        if(flags&(256|512|Routes::taxi|Routes::runway|Routes::soft)) continue;
        const auto flow=routes.rule(at);
        if(flow.circle || ((width<9 || flow.ramp) && !flow.limit)) continue;
        const auto a=Routes::unpack(data[at]),b=Routes::unpack(data[at+1]);
        const float dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy)*scale;
        if(len<5) continue;
        const Point d{dx*scale/len,dy*scale/len};
        const auto point=[&](float t){return Point{a.x+t*dx/len,a.y+t*dy/len};};
        const auto inside=[](Point p){return p.x>=0 && p.x<side && p.y>=0 && p.y<side;};
        const auto add=[&](Point p,int sign,Sign::Kind kind,bool town,bool boundarySpeed=false) {
            if(!inside(p) || (flow.direction && flow.direction!=sign) || tile.signs.size()>=4096) return;
            tile.signs.push_back({p,{d.x*sign,d.y*sign},kind,width,flow.limit,town,boundarySpeed,flow.motorway});
        };
        bool boundary=false;
        if(width>=9 && !flow.motorway && !flow.ramp && (ground.bins || !ground.zones.empty())) {
            // Include end vertices: road features often split at the town line.
            const int count=1+int(len/18);
            for(int j=0;j<=count;++j) {
                const float t=len*j/count;
                if(!inside(point(t-90)) || !inside(point(t+90))) continue;
                const bool before=urban(point(t-10)),after=urban(point(t+10));
                if(before==after || before!=urban(point(t-45)) || before!=urban(point(t-90)) ||
                   after!=urban(point(t+45)) || after!=urban(point(t+90))) continue;
                float lo=t-10,hi=t+10;
                for(int n=0;n<5;++n) {
                    const float mid=.5f*(lo+hi);
                    if(urban(point(mid))==before) lo=mid; else hi=mid;
                }
                const float line=.5f*(lo+hi);
                const int in=after ? 1 : -1;
                add(point(line),in,Sign::enter,true);
                add(point(line),-in,Sign::exit,false);
                add(point(line+in*18),in,Sign::speed,true,true);
                add(point(line-in*18),-in,Sign::speed,false,true);
                boundary=true;
                j+=int(120.f*count/len);
            }
        }
        // Repeaters on long stretches, not at every tessellation vertex.
        if(!boundary && (flow.limit || len>=(width>=10 ? 125.f : 220.f))) {
            for(float t=std::min(24.f,len*.3f);t<len;t+=650.f) {
                add(point(t),1,Sign::speed,urban(point(t)));
                if(!flow.motorway || flow.direction<0)
                    add(point(len-t),-1,Sign::speed,urban(point(len-t)));
            }
        }
    }
}

// Both map resolutions paint the same dry materials. Water has higher
// scan-conversion priority; concrete is assigned only after finishWater.
inline void paintLand(MapTile& tile,Ground& ground,const Feature& feature,int& budget) {
    const auto name=feature.layer,kind=feature.kind,subclass=feature.subclass;
    MapTile::Cover cover;
    if(kind=="wood" || kind=="forest" || kind=="orchard" || kind=="scrub" ||
       subclass=="orchard" || subclass=="mangrove") cover=MapTile::trees;
    else if(kind=="grass" || kind=="park" || kind=="meadow" || kind=="garden" ||
            kind=="grassland" || kind=="heath" || kind=="recreation_ground" ||
            kind=="village_green" || subclass=="wet_meadow" || subclass=="reedbed")
        cover=MapTile::grass;
    else {
        const bool urban=kind=="residential" || kind=="commercial" || kind=="industrial" ||
            kind=="retail" || kind=="garages" || kind=="bus_station" || kind=="parking" ||
            kind=="suburb" || kind=="quarter" || kind=="neighbourhood";
        if(!urban && name!="landcover" && kind!="quarry" && kind!="farmland") return;
        ground.paint(readPaths(feature.geometry,feature.extent,budget),
                     urban ? Ground::developed : Ground::open,budget);
        return;
    }
    fill(tile.cover,readPaths(feature.geometry,feature.extent,budget),cover,budget);
}

using ProjectPath=void(*)(TileKey,Path&,bool rail);
inline void layer(MapTile& tile, Reader input, int& budget, Routes& routes,Ground& ground,bool detailOnly,
                  bool footprintsOnly=false,ProjectPath project=nullptr) {
    visitLayer(input,[&](auto name) {
        if(footprintsOnly) return name=="building";
        if(detailOnly) return name=="building" || name=="aeroway";
        return name=="water" || name=="waterway" || name=="building" || name=="landcover" ||
               name=="landuse" || name=="park" || name=="transportation" ||
               name=="aeroway" || name=="aerodrome_label" || name=="place";
    },[&](const Feature& feature) {
        const auto name=feature.layer,kind=feature.kind,subclass=feature.subclass;
        const int type=feature.type;
        const bool skip=feature.hidden || feature.tunnel, bridge=feature.bridge;
        const float height=feature.height;
        const bool transport=name=="transportation";
        if(name=="place") {
            const float radius=kind=="city" ? 18000.f : kind=="town" ? 7000.f : kind=="village" ? 3500.f : 0.f;
            auto label=!feature.latin.empty() ? feature.latin : feature.local;
            // Use an English label when the source has no Latin transcription.
            if(!feature.english.empty() && std::ranges::none_of(label,[](unsigned char c){
                return (c>='a' && c<='z') || (c>='A' && c<='Z');
            })) label=feature.english;
            if(type==1 && radius && !label.empty()) for(const auto& path:readPaths(feature.geometry,feature.extent,budget)) {
                if(!path.empty() && tile.places.size()<256)
                    tile.places.push_back({path.front(),std::string(label.substr(0,128)),radius});
            }
            return;
        }
        if(name=="aerodrome_label" && type==1) {
            for(auto& path:readPaths(feature.geometry,feature.extent,budget)) {
                auto p=path.front();
                if(p.x>=0 && p.y>=0 && p.x<side && p.y<side && tile.airports.size()<256)
                    tile.airports.push_back({p,std::string(feature.local.substr(0,192)),
                        std::string(feature.icao.substr(0,8)),std::string(feature.iata.substr(0,8))});
            }
            return;
        }
        if(name=="aeroway" && !skip) {
            if(kind=="aerodrome" && type==3) {
                if(routes.airfield.empty()) routes.airfield.resize(side*side);
                fill(routes.airfield,readPaths(feature.geometry,feature.extent,budget),1,budget);
                return;
            }
            if(kind!="runway" && kind!="taxiway" && kind!="taxilane" && kind!="apron") return;
            const auto paths=readPaths(feature.geometry,feature.extent,budget);
            if(type==2 && kind!="apron") {
                for(auto& path:paths) routes.airPath(tile,path,kind=="runway",feature.ref,budget,feature.width);
            } else if(type==3) {
                if(routes.pavement.empty()) routes.pavement.resize(side*side);
                const auto area=kind=="runway" ? Routes::runwaySurface :
                                kind=="apron" ? Routes::apron : Routes::taxiSurface;
                tile.pavementLayers|=1u<<(area-1);
                fill(routes.pavement,paths,area,budget);
            }
            return;
        }
        if (skip || (type!=3 && !(type==2 && (name=="waterway" || transport)))) return;
        int width=0;
        bool rail=false;
        const auto s=feature.surface;
        const bool dirt=s=="unpaved" || s=="gravel" || s=="dirt" || s=="ground" ||
                        s=="grass" || s=="sand" || (s.empty() && kind=="track");
        if (transport) {
            if (type!=2) return;
            rail=kind=="rail" || kind=="minor_rail" || kind=="transit" || subclass=="rail"
                || subclass=="light_rail" || subclass=="tram" || subclass=="narrow_gauge";
            // Full carriageway metres. Width also breaks ties between
            // overlapping road classes in the terrain shader.
            if (rail) width=4;
            else if (kind=="motorway" || kind=="trunk") width=14;
            else if (kind=="primary" || kind=="secondary") width=11;
            else if (kind=="tertiary" || kind=="busway") width=10;
            else if (kind=="minor" || kind=="residential" || kind=="street") width=dirt ? 6 : 9;
            else if (kind=="service" || kind=="track") width=dirt ? 4 : 7;
            else return;
        } else if (name!="water" && name!="waterway" && name!="building") {
            paintLand(tile,ground,feature,budget);
            return;
        }
        auto paths=readPaths(feature.geometry,feature.extent,budget);
        if (transport) {
            auto flow=feature.flow;
            flow.motorway=kind=="motorway"; // trunks have the same mesh width, not the same rules
            for (auto& path:paths) {
                if(project) project(tile.key,path,rail);
                const unsigned first=Routes::header+unsigned(routes.segments.size());
                routes.add(tile,path,width,rail,bridge,budget,0,{.unpaved=!rail && dirt},feature.routeLayer,flow);
                const unsigned end=Routes::header+unsigned(routes.segments.size());
                if(feature.sourceId && first!=end) tile.strokeSources.push_back({first,end,*feature.sourceId});
            }
        } else if (name=="building") {
            auto use=feature.use;
            if(use==MapTile::BuildingUse::unknown) use=buildingUse(subclass);
            if(use==MapTile::BuildingUse::unknown) use=buildingUse(kind);
            for (const auto& path:paths) building(tile,path,height,feature.bottom,use);
        } else if (type==3) {
            fill(tile.cover,paths,waterClass(feature),budget,&tile);
        }
        else for (const auto& path:paths) {
            for (std::size_t i=1; i<path.size(); ++i) {
                auto a=path[i-1], b=path[i];
                if(tile.reaches.size()<4096 && (a.x!=b.x || a.y!=b.y))
                    tile.reaches.push_back({a.x,a.y,b.x,b.y,kind=="stream" || kind=="drain",kind=="canal",i==1});
                const int steps=1+int(std::max(std::abs(a.x-b.x),std::abs(a.y-b.y)));
                for (int j=0; j<=steps; ++j) {
                    if (--budget<0) throw std::invalid_argument("Tile too complex");
                    int px=int(std::floor(std::lerp(a.x,b.x,float(j)/steps)));
                    int py=int(std::floor(std::lerp(a.y,b.y,float(j)/steps)));
                    if (px>=0 && py>=0 && px<side && py<side) {
                        auto& cell=tile.cover[py*side+px];
                        cell=std::max(cell,waterClass(feature));
                    }
                }
            }
        }
    });
}
} // namespace mvt

// One byte per distant pixel: water (255) or dry class (0..3).
// No extra atlas or distant building and route indices are needed.
inline MapData decodeHorizon(TileKey key,std::string_view bytes) {
    if(bytes.empty() || bytes.size()>2*1024*1024) return {};
    try {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        mvt::Ground ground;
        int budget=8'000'000;
        bool valid=false;
        mvt::Reader{bytes}.fields([&](int id,std::string_view data,std::uint64_t) {
            if(id!=3) return;
            valid=true;
            mvt::visitLayer({data},[](auto name){
                return name=="water" || name=="landcover" || name=="landuse" || name=="park";
            },[&](const mvt::Feature& feature) {
                if(feature.type!=3 || feature.hidden || feature.tunnel) return;
                if(feature.layer!="water") {
                    mvt::paintLand(*tile,ground,feature,budget);
                    return;
                }
                mvt::fill(tile->cover,mvt::readPaths(feature.geometry,feature.extent,budget),
                          mvt::waterClass(feature),budget);
            });
        });
        tile->finishWater(true);
        if(!ground.zones.empty()) for(int i=0;i<MapTile::side*MapTile::side;++i)
            if(tile->cover[i]==MapTile::land && ground.paved(i)) tile->cover[i]=MapTile::concrete;
        return valid ? tile : MapData{};
    } catch (const std::exception&) { return {}; }
}

inline constexpr std::size_t maxVectorBytes=8*1024*1024;
inline MapData decodeMap(TileKey key, std::string_view bytes,bool detailOnly=false,
                         const aviation::Catalog* catalog=nullptr,bool footprintsOnly=false,
                         std::shared_ptr<const std::string> source={},routes::Limits limits={},
                         mvt::ProjectPath project=nullptr) {
    if (bytes.empty() || bytes.size()>maxVectorBytes) return {};
    try {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        tile->routeBytes=std::move(source);
        tile->routeLimits=limits;
        mvt::Routes routes(key,catalog);
        mvt::Ground ground;
        int budget=8'000'000;
        bool valid=false;
        mvt::Reader{bytes}.fields([&](int id,std::string_view data,std::uint64_t) {
            if (id==3) {
                mvt::layer(*tile,{data},budget,routes,ground,detailOnly,footprintsOnly,project);
                valid=true;
            }
        });
        if(footprintsOnly) {
            std::vector<unsigned char>().swap(tile->cover);
            return valid ? tile : MapData{};
        }
        routes.missingRunways(*tile,budget);
        if(!detailOnly) tile->finishWater(false);
        routes.finish(*tile);
        if(detailOnly) {
            std::vector<unsigned char>().swap(tile->cover);
            return valid ? tile : MapData{};
        }
        constexpr int side=MapTile::side;
        ground.estimate(*tile,routes.metersPerPixel*side);
        if(tile->surface.empty()) tile->surface.resize(side*side,31);
        for(int i=0;i<side*side;++i) {
            int d=tile->surface[i];
            const auto cover=tile->cover[i];
            const auto material=cover==MapTile::land && ground.paved(i) ? MapTile::concrete : cover;
            tile->surface[i]=static_cast<unsigned char>(material |
                ((cover==MapTile::water ? 32+d : 31-d)<<2));
        }
        signLimits(*tile,routes,ground);
        routes.crossings(*tile,budget);
        tile->roadRules=std::move(routes.traffic);
        return valid ? tile : MapData{};
    } catch (const std::exception&) { return {}; }
}
} // namespace world

} // namespace SimulatorSandbox
