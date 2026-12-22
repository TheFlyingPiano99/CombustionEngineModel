#pragma once
#include "world/planet_world.hpp"
#include <bit>
#include <memory>

namespace world {
struct MapTile {
    static constexpr int side = 512;
    enum Cover : unsigned char { land, grass, trees, water };
    TileKey key;
    std::vector<unsigned char> cover = std::vector<unsigned char>(side*side);
    struct Building { float u, v, length, width, angle, height; };
    std::vector<Building> buildings;
    // The GPU slot starts with the cover bytes, followed by a compact
    // spatial index into the vector line segments (see engine_scene.frag).
    static constexpr int bins = 128, slotWords = 262144;
    static constexpr int coverWords = side*side/4;
    std::vector<std::uint32_t> transport;
    unsigned roads = 0, rails = 0;
    bool nearRoute(int x, int y) const {
        return !transport.empty() && transport[(y*bins/side)*bins+x*bins/side]!=0;
    }
    // A window spans at most four consecutive parent tiles on either axis.
    static int slot(TileKey k) { return (k.y & 3)*4 + (k.x & 3); }
};
using MapData = std::shared_ptr<const MapTile>;
using MapWindow = std::array<MapData,16>;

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

struct Point { float x,y; };
using Path = std::vector<Point>;
constexpr int side = MapTile::side;

// Even-odd scan conversion handles islands, lakes with holes and multipart
// features. Work in tile pixels, clipping the provider's buffered margins.
inline void fill(MapTile& tile, const std::vector<Path>& paths, MapTile::Cover cover, int& budget) {
    std::array<std::vector<float>,side> rows;
    int first=side, last=0;
    for (const auto& path : paths) {
        if (path.size()<3) continue;
        auto a=path.back();
        for (auto b : path) {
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
                auto& cell=tile.cover[y*side+x];
                cell=std::max(cell,static_cast<unsigned char>(cover));
            }
        }
    }
}

inline void building(MapTile& tile, const Path& path, float height) {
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
    tile.buildings.push_back({u,v,(r-l)*scale,(b-t)*scale,-angle,height});
}

// Index centerlines in small bins on the download worker. Keeping vectors
// instead of painting the cover pixels preserves narrow rails at low altitude.
struct Routes {
    static constexpr int bins=MapTile::bins;
    static constexpr int header=bins*bins+1;
    std::vector<std::vector<unsigned>> index=std::vector<std::vector<unsigned>>(bins*bins);
    std::vector<unsigned> segments;
    unsigned entries=0;
    float metersPerPixel;

    explicit Routes(TileKey key) {
        const auto center=tileCenter(key);
        const auto east=LocalFrame(center).toLocal(tileCoordinate(key,1,.5));
        metersPerPixel=2*std::hypot(east.east_m,east.north_m)/side;
    }

    // Endpoints are signed, including the tile provider's buffered margins.
    static unsigned pack(Point p) {
        const auto encode=[](float x){ return unsigned(std::lround(x*16)+32768); };
        return encode(p.x) | (encode(p.y)<<16);
    }

    void add(MapTile& tile, const Path& path, int width, bool rail, bool bridge, int& budget) {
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
            if (offset+3+entries>=MapTile::slotWords-MapTile::coverWords) return;
            segments.insert(segments.end(),{pack(a),pack(b),unsigned(width)|(rail?256u:0u)|
                (bridge?512u:0u)|(unsigned(phase*256)<<16)});
            ++(rail ? tile.rails : tile.roads);
            constexpr float binSize=float(side)/bins;
            for (int y=y0;y<=y1;++y) for (int x=x0;x<=x1;++x) {
                if (--budget<0) throw std::invalid_argument("Transportation layer too complex");
                const float cross=((x+.5f)*binSize-a.x)*dy-((y+.5f)*binSize-a.y)*dx;
                if (std::abs(cross)>len*(reach+.708f*binSize)) continue;
                auto& cell=index[y*bins+x];
                if (cell.size()>=48) continue;
                if (offset+3+entries>=MapTile::slotWords-MapTile::coverWords) return;
                cell.push_back(offset);
                ++entries;
            }
        }
    }

    void finish(MapTile& tile) const {
        if (!entries) return;
        auto& data=tile.transport;
        data.reserve(header+segments.size()+entries);
        data.resize(header);
        data[header-1]=std::bit_cast<unsigned>(metersPerPixel);
        data.insert(data.end(),segments.begin(),segments.end());
        for (std::size_t i=0;i<index.size();++i) {
            const auto& cell=index[i];
            if (cell.empty()) continue;
            data[i]=(unsigned(data.size())<<8)|unsigned(cell.size());
            data.insert(data.end(),cell.begin(),cell.end());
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
    std::string_view layer,kind,subclass,local,latin,english,ref;
    Reader geometry{};
    int type=0, extent=0, rank=0, admin=0;
    bool bridge=false,tunnel=false,hidden=false;
    float height=0;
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
                else if (k=="render_height" && v.number>0 && v.number<1000) f.height=float(v.number);
                else if (k=="name" || k=="housenumber") f.local=v.text;
                else if (k=="name:latin") f.latin=v.text;
                else if (k=="name:en") f.english=v.text;
                else if (k=="ref") f.ref=v.text;
                else if (k=="rank" && v.number>0 && v.number<10000) f.rank=int(v.number);
                else if (k=="admin_level" && v.number>0 && v.number<100) f.admin=int(v.number);
            }
        });
        visit(f);
    }
}

inline void layer(MapTile& tile, Reader input, int& budget, Routes& routes) {
    visitLayer(input,[](auto name) {
        return name=="water" || name=="waterway" || name=="building" || name=="landcover" ||
               name=="landuse" || name=="park" || name=="transportation";
    },[&](const Feature& feature) {
        const auto name=feature.layer,kind=feature.kind,subclass=feature.subclass;
        const int type=feature.type;
        const bool skip=feature.hidden || feature.tunnel, bridge=feature.bridge;
        const float height=feature.height;
        const bool transport=name=="transportation";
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
            for (const auto& path:paths) building(tile,path,height);
        } else if (type==3) fill(tile,paths,cover,budget);
        else for (const auto& path:paths) {
            for (std::size_t i=1; i<path.size(); ++i) {
                auto a=path[i-1], b=path[i];
                const int steps=1+int(std::max(std::abs(a.x-b.x),std::abs(a.y-b.y)));
                for (int j=0; j<=steps; ++j) {
                    if (--budget<0) throw std::invalid_argument("Tile too complex");
                    int px=int(std::floor(std::lerp(a.x,b.x,float(j)/steps)));
                    int py=int(std::floor(std::lerp(a.y,b.y,float(j)/steps)));
                    if (px>=0 && py>=0 && px<side && py<side) tile.cover[py*side+px]=cover;
                }
            }
        }
    });
}
} // namespace mvt

inline MapData decodeMap(TileKey key, std::string_view bytes) {
    if (bytes.empty() || bytes.size()>2*1024*1024) return {};
    try {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        mvt::Routes routes(key);
        int budget=8'000'000;
        bool valid=false;
        mvt::Reader{bytes}.fields([&](int id,std::string_view data,std::uint64_t) {
            if (id==3) {
                mvt::layer(*tile,{data},budget,routes);
                valid=true;
            }
        });
        routes.finish(*tile);
        return valid ? tile : MapData{};
    } catch (const std::exception&) { return {}; }
}
} // namespace world
