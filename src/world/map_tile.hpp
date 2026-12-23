#pragma once
#include "world/planet_world.hpp"
#include "world/airport.hpp"
#include <bit>
#include <charconv>
#include <memory>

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

struct MapTile {
    static constexpr int side = 512;
    enum Cover : unsigned char { land, grass, trees, water };
    TileKey key;
    std::vector<unsigned char> cover = std::vector<unsigned char>(side*side);
    // GPU byte: low two bits land cover, upper six signed shore distance
    // biased by 31.5. Keep cover unmodified for land use / map statistics.
    std::vector<unsigned char> surface;
    // Ocean floor elevations are not soundings for inland water below
    // sea level. Keep the provider's classification separate from cover.
    std::vector<bool> ocean;
    std::vector<bool> flowing;
    // Built on the tile worker. A distant terrain quad can cover thousands
    // of texels; skip 64 dry cells at a time instead of sparsely probing it.
    std::vector<std::uint64_t> waterRows;
    // Temporary priorities during scan conversion. A centreline crossing
    // a reservoir must not cut its level surface into two separate lakes.
    static constexpr unsigned char channel=water, basin=water+1, sea=water+2;
    void finishWater(bool horizon) {
        waterRows.assign(side*side/64,0);
        for(int i=0;i<side*side;++i) {
            if(cover[i]<water) continue;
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
        return surface.empty() ? float(cover[k]==water) : float(surface[k]>>2)/63;
    }
    float wetness(float x,float y) const {
        x-=.5f; y-=.5f;
        int i=int(std::floor(x)),j=int(std::floor(y));
        return interpolateWater(waterSample(i,j),waterSample(i+1,j),
                                waterSample(i,j+1),waterSample(i+1,j+1),x-i,y-j);
    }
    struct Building {
        float u, v, length, width, angle, height, bottom=0;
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
    // spatial index into the vector line segments (see engine_scene.frag).
    static constexpr int bins = 128, slotWords = 262144;
    static constexpr int coverWords = side*side/4;
    std::vector<std::uint32_t> transport;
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
// The terrain's unwrapped UV repeats every 16 z13 tiles (32 z14).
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
static_assert(StreamPolicy::horizonSpan==4);
using HorizonWindow = std::array<MapData,16>;
inline int horizonSlot(TileKey k) { return (k.y&3)*4+(k.x&3); }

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
inline void fill(std::vector<unsigned char>& output, const std::vector<Path>& paths,
                 unsigned char value, int& budget,MapTile* waterTile=nullptr) {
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

inline void building(MapTile& tile, const Path& path, float height,float bottom=0) {
    if (path.size()<3 || tile.buildings.size()>=30000) return;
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
    tile.buildings.push_back({u,v,(r-l)*scale,(b-t)*scale,-angle,height,bottom<height ? bottom : 0.f});
}

// Index centerlines in small bins on the download worker. Keeping vectors
// instead of painting the cover pixels preserves narrow rails at low altitude.
struct Routes {
    static constexpr int bins=MapTile::bins;
    static constexpr int header=bins*bins+2;
    static constexpr unsigned taxi=1024,runway=2048,soft=4096,lighted=8192;
    enum Area : unsigned char { apron=1,taxiSurface=2,runwaySurface=3 };
    std::vector<unsigned char> pavement,airfield;
    std::vector<std::pair<Point,Point>> mappedRunways;
    const aviation::Catalog* catalog;
    std::vector<std::vector<unsigned>> index=std::vector<std::vector<unsigned>>(bins*bins);
    std::vector<unsigned> segments;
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
            const int n=1+int(3*(hi-lo)*std::hypot(b.x-a.x,b.y-a.y));
            bool inside=wet(lo);
            float start=lo,prev=lo;
            for(int j=1;j<=n;++j) {
                if(--budget<0) throw std::invalid_argument("Excessive route length");
                float t=std::lerp(lo,hi,float(j)/n);
                bool now=wet(t);
                if(inside!=now || (j==n && inside)) {
                    float l=prev,h=t;
                    if(inside!=now) for(int k=0;k<6;++k) {
                        float m=(l+h)*.5f;
                        if(wet(m)==inside) l=m; else h=m;
                    }
                    if(inside) {
                        Point p=at(start),q=at(h);
                        bool rail=flags&256,tag=flags&512;
                        auto& spans=tile.crossings;
                        if(!spans.empty() && spans.back().rail==rail && spans.back().width==(flags&255) &&
                           std::hypot(spans.back().line.back().x-p.x,spans.back().line.back().y-p.y)<.01f) {
                            spans.back().line.push_back(q);
                            spans.back().tagged|=tag;
                        } else if(spans.size()<4096) spans.push_back({{p,q},flags&255,rail,tag});
                    } else start=h;
                    inside=now;
                }
                prev=t;
            }
        }
    }

    void add(MapTile& tile, const Path& path, int width, bool rail, bool bridge, int& budget,
             unsigned air=0,aviation::Paint paint={}) {
        float along=0;
        const float reach=(width*.5f+1.f)/metersPerPixel;
        const auto bin=[](float x){ return int(std::floor(x*bins/side)); };
        for (std::size_t i=1;i<path.size();++i) {
            const auto a=path[i-1], b=path[i];
            const float dx=b.x-a.x, dy=b.y-a.y, len=std::hypot(dx,dy);
            if (len<.001f) continue;
            const float phase=std::fmod(along,12.f);
            along+=len*metersPerPixel;
            const int x0=std::max(0,bin(std::min(a.x,b.x)-reach));
            const int x1=std::min(bins-1,bin(std::max(a.x,b.x)+reach));
            const int y0=std::max(0,bin(std::min(a.y,b.y)-reach));
            const int y1=std::min(bins-1,bin(std::max(a.y,b.y)+reach));
            if (x1<x0 || y1<y0) continue;
            const unsigned offset=header+unsigned(segments.size());
            // Reserve room for an optional two-bit apron/taxi/runway mask.
            constexpr int limit=MapTile::slotWords-MapTile::coverWords-side*side/16;
            const unsigned words=air ? 7 : 3;
            if (offset+words+entries>=limit) return;
            segments.insert(segments.end(),{pack(a),pack(b),unsigned(width)|(rail?256u:0u)|
                (bridge?512u:0u)|air|(paint.unpaved ? soft : 0u)|(paint.lighted ? lighted : 0u)|
                (unsigned(phase*256)<<16)});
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
                if (cell.size()>=48) continue;
                if (offset+words+entries>=limit) return;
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
    std::string_view layer,kind,subclass,local,latin,english,ref,icao,iata;
    Reader geometry{};
    int type=0, extent=0, rank=0, admin=0, width=0;
    bool bridge=false,tunnel=false,hidden=false;
    float height=0,renderHeight=0,levels=0,bottom=0;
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
            if (id==3) f.type=int(n);
            if (id==4) f.geometry.bytes=data;
            if (id!=2) return;
            Reader tags{data};
            while (!tags.bytes.empty()) {
                auto k=keys.at(tags.number());
                auto v=values.at(tags.number());
                if (k=="class") f.kind=v.text;
                else if (k=="subclass") f.subclass=v.text;
                else if (k=="brunnel") { f.bridge=v.text=="bridge"; f.tunnel=v.text=="tunnel"; }
                else if (k=="hide_3d") f.hidden=v.number!=0;
                else if (k=="width" && name=="aeroway") {
                    double width=v.number;
                    if(!v.text.empty()) {
                        const auto end=v.text.data()+v.text.size();
                        const auto parsed=std::from_chars(v.text.data(),end,width);
                        if(parsed.ec!=std::errc{}) continue;
                        const std::string_view unit(parsed.ptr,end);
                        if(unit==" ft" || unit=="ft") width*=.3048;
                        else if(!unit.empty() && unit!="m" && unit!=" m") continue;
                    }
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
                else if (k=="name:latin") f.latin=v.text;
                else if (k=="name:en") f.english=v.text;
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
       (feature.layer=="waterway" && feature.kind!="canal")) return MapTile::channel;
    return MapTile::basin;
}

inline void layer(MapTile& tile, Reader input, int& budget, Routes& routes,bool detailOnly) {
    visitLayer(input,[&](auto name) {
        if(detailOnly) return name=="building" || name=="aeroway";
        return name=="water" || name=="waterway" || name=="building" || name=="landcover" ||
               name=="landuse" || name=="park" || name=="transportation" ||
               name=="aeroway" || name=="aerodrome_label";
    },[&](const Feature& feature) {
        const auto name=feature.layer,kind=feature.kind,subclass=feature.subclass;
        const int type=feature.type;
        const bool skip=feature.hidden || feature.tunnel, bridge=feature.bridge;
        const float height=feature.height;
        const bool transport=name=="transportation";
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
        MapTile::Cover cover=MapTile::land;
        if (transport) {
            if (type!=2) return;
            rail=kind=="rail" || kind=="minor_rail" || kind=="transit" || subclass=="rail"
                || subclass=="light_rail" || subclass=="tram" || subclass=="narrow_gauge";
            if (rail) width=4;
            else if (kind=="motorway" || kind=="trunk") width=12;
            else if (kind=="primary" || kind=="secondary") width=9;
            else if (kind=="tertiary" || kind=="busway") width=7;
            else if (kind=="minor" || kind=="residential" || kind=="street") width=6;
            else if (kind=="service" || kind=="track") width=4;
            else return;
        } else if (name=="water" || name=="waterway") cover=MapTile::water;
        else if (kind=="wood" || kind=="forest" || kind=="orchard" || kind=="scrub") cover=MapTile::trees;
        else if (kind=="grass" || kind=="park" || kind=="meadow" || kind=="garden" || name=="park") cover=MapTile::grass;
        else if (name!="building") return;
        const auto paths=readPaths(feature.geometry,feature.extent,budget);
        if (transport) {
            for (const auto& path:paths) routes.add(tile,path,width,rail,bridge,budget);
        } else if (name=="building") {
            for (const auto& path:paths) building(tile,path,height,feature.bottom);
        } else if (type==3) {
            fill(tile.cover,paths,cover==MapTile::water ? waterClass(feature) : cover,
                 budget,cover==MapTile::water ? &tile : nullptr);
        }
        else for (const auto& path:paths) {
            for (std::size_t i=1; i<path.size(); ++i) {
                auto a=path[i-1], b=path[i];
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

// Only large water polygons matter at the horizon. Rasterize directly
// into the single-channel GPU mask, without building any route indices.
inline MapData decodeHorizon(TileKey key,std::string_view bytes) {
    if(bytes.empty() || bytes.size()>2*1024*1024) return {};
    try {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        int budget=8'000'000;
        bool valid=false;
        mvt::Reader{bytes}.fields([&](int id,std::string_view data,std::uint64_t) {
            if(id!=3) return;
            valid=true;
            mvt::visitLayer({data},[](auto name){ return name=="water"; },[&](const mvt::Feature& feature) {
                if(feature.type!=3 || feature.hidden || feature.tunnel) return;
                mvt::fill(tile->cover,mvt::readPaths(feature.geometry,feature.extent,budget),
                          mvt::waterClass(feature),budget);
            });
        });
        tile->finishWater(true);
        return valid ? tile : MapData{};
    } catch (const std::exception&) { return {}; }
}

inline MapData decodeMap(TileKey key, std::string_view bytes,bool detailOnly=false,
                         const aviation::Catalog* catalog=nullptr) {
    if (bytes.empty() || bytes.size()>2*1024*1024) return {};
    try {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        mvt::Routes routes(key,catalog);
        int budget=8'000'000;
        bool valid=false;
        mvt::Reader{bytes}.fields([&](int id,std::string_view data,std::uint64_t) {
            if (id==3) {
                mvt::layer(*tile,{data},budget,routes,detailOnly);
                valid=true;
            }
        });
        routes.missingRunways(*tile,budget);
        if(!detailOnly) tile->finishWater(false);
        routes.finish(*tile);
        if(detailOnly) {
            std::vector<unsigned char>().swap(tile->cover);
            return valid ? tile : MapData{};
        }
        constexpr int side=MapTile::side;
        if(tile->surface.empty()) tile->surface.resize(side*side,31);
        for(int i=0;i<side*side;++i) {
            int d=tile->surface[i];
            tile->surface[i]=static_cast<unsigned char>(tile->cover[i] |
                ((tile->cover[i]==MapTile::water ? 32+d : 31-d)<<2));
        }
        routes.crossings(*tile,budget);
        return valid ? tile : MapData{};
    } catch (const std::exception&) { return {}; }
}
} // namespace world
