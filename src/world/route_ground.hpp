#pragma once
#include "world/route_sources.hpp"
#include <cmath>
#include <span>

namespace SimulatorSandbox {

namespace world::routes {
struct Vec {
    bool operator==(const Vec&) const = default;
    double x=0,y=0,z=0;
    Vec operator+(Vec p) const { return {x+p.x,y+p.y,z+p.z}; }
    Vec operator-(Vec p) const { return {x-p.x,y-p.y,z-p.z}; }
    Vec operator*(double k) const { return {x*k,y*k,z*k}; }
    XY xy() const { return {x,y}; }
};
inline double dot(Vec a,Vec b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Vec cross(Vec a,Vec b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
inline double length(Vec a) { return std::sqrt(dot(a,a)); }
inline Vec unit(Vec v,Vec fallback={0,0,1}) {
    const double d=length(v);
    return d>1e-12 ? v*(1/d) : fallback;
}
inline double orient(XY a,XY b,XY c) { return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x); }

struct Sample { Vec point,normal; };
using Face=std::array<Sample,3>;
using Facet=std::array<Vec,3>;

// Indexing exactly follows the terrain draw. Both spans and the index
// buffer belong to the same worker snapshot. Z is the solid bed height.
template<class Vertex>
class TriangleView {
    std::span<const Vertex> outer,native;
    std::span<const std::uint32_t> indices;
    double units;
public:
    TriangleView(std::span<const Vertex> outer,std::span<const Vertex> native,
                 std::span<const std::uint32_t> indices,double unitsPerMetre)
        : outer(outer),native(native),indices(indices),units(unitsPerMetre) {}
    size_t count() const { return (indices.empty()?outer.size():indices.size())/3; }
    const Vertex& vertex(size_t k) const {
        const size_t i=indices.empty()?k:indices[k];
        return i<outer.size()?outer[i]:native[i-outer.size()];
    }
    Face face(size_t triangle) const {
        Face out;
        for(size_t j=0;j<3;++j) {
            const auto& v=vertex(3*triangle+j);
            out[j]={{v.position.x/units,v.position.y/units,v.solidHeight()/units},
                    {v.normal.x,v.normal.y,v.normal.z}};
        }
        return out;
    }
};

// A spatial lookup of the existing faces. No terrain samples or mesh generation.
class Ground {
    using Bin=std::pair<int,int>;
    struct Hash {
        size_t operator()(Bin b) const {return size_t(unsigned(b.first))*0x9e3779b9u+unsigned(b.second);}
    };
    static Bin bin(XY p) { return {int(std::floor(p.x/16)),int(std::floor(p.y/16))}; }
    struct Entry { Face face; Bin first; };
    std::vector<Entry> triangles;
    std::unordered_map<Bin,std::vector<size_t>,Hash> index;
public:
    size_t retainedBytes() const {
        size_t n=sizeof(*this)+triangles.capacity()*sizeof(Entry)+2*index.bucket_count()*sizeof(void*);
        for(const auto& item:index)
            n+=sizeof(item)+4*sizeof(void*)+item.second.capacity()*sizeof(size_t);
        return n;
    }
    void add(Face face);
    std::optional<Sample> sample(XY p) const;
    // The overlap is convex. The vertical difference of the two planes
    // attains its maximum at one of these vertices, even inside a strip.
    struct Overlap { Vec point; double deficit; };
    struct Cut {
        // A convex intersection has at most six distinct sites. Nearly
        // collinear cuts can alternate sides after rounding, retaining
        // additional coincident sites. Each pass emits at most floor(3n/2)
        // points (inside vertices plus two per outside run): 3 -> 4 -> 6 -> 9.
        static constexpr size_t capacity=9;
        std::array<Overlap,capacity> vertices;
        int count=0;
    };
    static Cut intersect(const Facet& ribbon,const Face& ground);
    template<class Visitor>
    void overlaps(const Facet& ribbon,Visitor visit) const {
        const auto& [a,b,c]=ribbon;
        const double left=std::min({a.x,b.x,c.x}),right=std::max({a.x,b.x,c.x});
        const double bottom=std::min({a.y,b.y,c.y}),top=std::max({a.y,b.y,c.y});
        const auto [x0,y0]=bin({left,bottom});
        const auto [x1,y1]=bin({right,top});
        for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
            const auto it=index.find({x,y});
            if(it==index.end()) continue;
            for(auto id:it->second) {
                const auto& entry=triangles[id];
                if(x!=std::max(x0,entry.first.first) || y!=std::max(y0,entry.first.second)) continue;
                // Dense terrain bins hold many disjoint faces. Avoid
                // polygon clipping unless the closed XY bounds overlap.
                const auto& [u,v,w]=entry.face;
                if((u.point.x<left && v.point.x<left && w.point.x<left) ||
                   (u.point.x>right && v.point.x>right && w.point.x>right) ||
                   (u.point.y<bottom && v.point.y<bottom && w.point.y<bottom) ||
                   (u.point.y>top && v.point.y>top && w.point.y>top)) continue;
                auto cut=intersect(ribbon,entry.face);
                if(cut.count) visit(cut);
            }
        }
    }
};
}

} // namespace SimulatorSandbox
