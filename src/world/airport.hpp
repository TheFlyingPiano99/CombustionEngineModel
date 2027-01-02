#pragma once
#include "world/planet_world.hpp"
#include <charconv>

namespace SimulatorSandbox {

namespace world::aviation {

// Each character occupies six bits in the terrain shader. Never invent
// designators from the true bearing (magnetic variation and parallels).
inline unsigned inscription(std::string_view text) {
    if(text.size()>5) return 0;
    unsigned bits=0,shift=0;
    for(char c:text) {
        if(c>='a' && c<='z') c-=32;
        unsigned glyph=c>='0' && c<='9' ? c-'0'+1 : c>='A' && c<='Z' ? c-'A'+11 : 0;
        if(!glyph) return 0;
        bits|=glyph<<shift;
        shift+=6;
    }
    return bits;
}

inline unsigned designation(std::string_view s) {
    if(s.empty() || s.size()>3) return 0;
    auto digits=s;
    if(s.back()=='L' || s.back()=='R' || s.back()=='C') digits.remove_suffix(1);
    if(digits.empty() || digits.size()>2) return 0;
    int n=0;
    for(char c:digits) {
        if(c<'0' || c>'9') return 0;
        n=10*n+c-'0';
    }
    if(n<1 || n>36) return 0;
    return digits.size()==1 ? 1u|(inscription(s)<<6) : inscription(s);
}

struct Paint {
    unsigned first=0,second=0;
    float fromStart=0,toEnd=0; // signed metres at the beginning of a segment
    int width=45;
    bool unpaved=false, surveyed=false, lighted=false;
};

struct Runway {
    Geodetic a,b;
    unsigned low,high;
    float width,displacedA,displacedB;
    bool unpaved,lighted;
};

// OurAirports publishes one row per runway, including both end positions.
// Index only usable pairs, not the full CSV, and keep it immutable on workers.
class Catalog {
    std::unordered_map<TileKey,std::vector<Runway>,TileKeyHash> buckets;
    static constexpr int zoom=8;
    static bool fields(std::string_view line,std::array<std::string_view,20>& row) {
        for(auto& field:row) {
            if(line.starts_with('"')) {
                line.remove_prefix(1);
                size_t i=0;
                while((i=line.find('"',i))!=line.npos && line.substr(i,2)=="\"\"") i+=2;
                if(i==line.npos) return false;
                field=line.substr(0,i);
                line.remove_prefix(i+1);
            } else {
                field=line.substr(0,line.find(','));
                line.remove_prefix(field.size());
            }
            if(&field==&row.back()) return line.empty();
            if(!line.starts_with(',')) return false;
            line.remove_prefix(1);
        }
        return false;
    }
public:
    explicit Catalog(std::string_view csv) {
        while(!csv.empty()) {
            auto line=csv.substr(0,csv.find('\n'));
            csv.remove_prefix(std::min(csv.size(),line.size()+1));
            if(line.ends_with('\r')) line.remove_suffix(1);
            std::array<std::string_view,20> row;
            if(!fields(line,row) || row[7]!="0" || row[5].starts_with("WAT")) continue;
            const auto number=[&](int i,double fallback=NAN) {
                double d=0;
                auto s=row[i];
                auto r=std::from_chars(s.data(),s.data()+s.size(),d);
                return r.ec==std::errc{} && r.ptr==s.data()+s.size() && std::isfinite(d) ? d : fallback;
            };
            const Geodetic a{number(9),number(10),0},b{number(15),number(16),0};
            const unsigned low=designation(row[8]),high=designation(row[14]);
            if(!low || !high || !a.valid() || !b.valid()) continue;
            const auto surface=row[5];
            const bool soft=surface.starts_with("GR") || surface.starts_with("TURF") ||
                surface.starts_with("DIRT") || surface.starts_with("EARTH") || surface.starts_with("SAND");
            auto metres=[&](int i,int limit){return float(std::clamp(number(i,0)*.3048,0.,double(limit)));};
            buckets[tileFor(a,zoom)].push_back({a,b,low,high,metres(4,120),metres(13,3000),metres(19,3000),
                                               soft,row[6]=="1"});
        }
    }

    // Work in unwrapped tile pixels even if opposite ends straddle 180°.
    static std::pair<float,float> pixel(TileKey key,Geodetic geo) {
        const auto k=tileFor(geo,key.zoom);
        const auto uv=tileUv(k,geo);
        return {float(std::remainder(k.x-key.x+uv[0],double(tileSide(key.zoom)))*512),
                float((k.y-key.y+uv[1])*512)};
    }

    void nearby(TileKey key,auto visit) const {
        const auto cell=tileFor(tileCenter(key),zoom);
        const int n=tileSide(zoom);
        for(int j=-1;j<=1;++j) for(int i=-1;i<=1;++i) {
            auto it=buckets.find({zoom,(cell.x+i+n)%n,cell.y+j});
            if(it!=buckets.end()) for(const auto& r:it->second) visit(r);
        }
    }

    // Project the published thresholds onto the mapped centreline. A runway
    // may span many tiles; a clipped tile edge is never a new threshold.
    void match(TileKey key,float ax,float ay,float bx,float by,float scale,Paint& paint) const {
        float dx=bx-ax,dy=by-ay,len=std::hypot(dx,dy);
        if(len<.01f) return;
        dx/=len; dy/=len;
        const auto project=[&](Geodetic geo) {
            auto [x,y]=pixel(key,geo);
            x-=ax;
            y-=ay;
            return std::pair{(x*dx+y*dy)*scale,(x*dy-y*dx)*scale};
        };
        float best=65;
        nearby(key,[&](const Runway& r) {
            auto [a,u]=project(r.a);
            auto [b,v]=project(r.b);
            bool reverse=a>b;
            if(reverse) std::swap(a,b);
            float score=std::abs(u)+std::abs(v);
            if(score>=best || b-a<100 || a>120 || b<len*scale-120 ||
               std::abs(u-v)>.05f*(b-a) || r.displacedA+r.displacedB>=b-a) return;
            best=score;
            paint.first=reverse ? r.high : r.low;
            paint.second=reverse ? r.low : r.high;
            paint.fromStart=-a-(reverse ? r.displacedB : r.displacedA);
            paint.toEnd=b-(reverse ? r.displacedA : r.displacedB);
            if(r.width>=5) paint.width=int(std::round(r.width));
            paint.unpaved=r.unpaved;
            paint.lighted=r.lighted;
            paint.surveyed=true;
        });
    }
};
} // namespace world::aviation

} // namespace SimulatorSandbox
