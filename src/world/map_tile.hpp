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

struct Value { std::string_view text; double number=0; };
inline void layer(MapTile& tile, Reader input, int& budget) {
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
    if (extent<1 || extent>65536 || (name!="water" && name!="waterway" && name!="building"
        && name!="landcover" && name!="landuse" && name!="park")) return;
    for (auto feature:features) {
        std::string_view kind;
        Reader geometry{};
        bool skip=false;
        float height=0;
        int type=0;
        Reader{feature}.fields([&](int id,std::string_view data,std::uint64_t n) {
            if (id==3) type=int(n);
            if (id==4) geometry.bytes=data;
            if (id!=2) return;
            Reader tags{data};
            while (!tags.bytes.empty()) {
                auto k=keys.at(tags.number());
                auto v=values.at(tags.number());
                if (k=="class") kind=v.text;
                if (k=="brunnel" && v.text=="tunnel") skip=true;
                if (k=="hide_3d" && v.number) skip=true;
                if (k=="render_height" && v.number>0 && v.number<1000) height=float(v.number);
            }
        });
        if (skip || (type!=3 && !(type==2 && name=="waterway"))) continue;
        MapTile::Cover cover=MapTile::land;
        if (name=="water" || name=="waterway") cover=MapTile::water;
        else if (kind=="wood" || kind=="forest" || kind=="orchard" || kind=="scrub") cover=MapTile::trees;
        else if (kind=="grass" || kind=="park" || kind=="meadow" || kind=="garden" || name=="park") cover=MapTile::grass;
        else if (name!="building") continue;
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
        if (name=="building") {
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
    }
}
} // namespace mvt

inline MapData decodeMap(TileKey key, std::string_view bytes) {
    if (bytes.empty() || bytes.size()>2*1024*1024) return {};
    try {
        auto tile=std::make_shared<MapTile>();
        tile->key=key;
        int budget=8'000'000;
        bool valid=false;
        mvt::Reader{bytes}.fields([&](int id,std::string_view data,std::uint64_t) {
            if (id==3) {
                mvt::layer(*tile,{data},budget);
                valid=true;
            }
        });
        return valid ? tile : MapData{};
    } catch (const std::exception&) { return {}; }
}
} // namespace world
