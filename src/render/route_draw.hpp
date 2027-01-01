#pragma once
#include "world/route_surface.hpp"
#include "world/route_spatial.hpp"
#include "world/route_parallel.hpp"
#include <unordered_map>
#include <mutex>

namespace SimulatorSandbox {

namespace route_draw {
using namespace world::routes;
struct Support { double height; Vec normal; size_t sheet,face; };
struct Wheel {
    double ceiling;
    std::optional<double> previousHeight;
};

// The tyre index addresses the packed vertex and index buffers directly.
// No second interpolation surface or independent bridge collision caps.
template<class Vertex> struct Drawing {
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<size_t> first;
    double units=1;
    // Each bucket holds offsets in draw order. A contact query only
    // needs the bucket under the wheel, even at a seam or overpass.
    std::unordered_map<std::uint64_t,std::vector<std::uint32_t>> cells;

    static constexpr int tileBins=geometryTileMetres/collisionBucketMetres;
    static_assert(tileBins==4 && tileBins*collisionBucketMetres==geometryTileMetres);
    static int bin(double x) {return int(std::floor(x/collisionBucketMetres));}
    static int collisionTile(int bucket) {
        return bucket/tileBins-int(bucket%tileBins<0);
    }
    Vec point(size_t index) const {
        const auto& v=vertices[indices[index]];
        const auto p=v.position;
        const auto low=v.material;
        return {(double(p.x)+low.x)/units,(double(p.y)+low.y)/units,(double(p.z)+low.z)/units};
    }
    Facet triangle(size_t offset) const {return {point(offset),point(offset+1),point(offset+2)};}
    size_t sheetAt(size_t offset) const {
        return size_t(std::upper_bound(first.begin(),first.end(),offset)-first.begin()-1);
    }
    // Query a reachable level. History is expressed in metres so it
    // remains meaningful across revisions with different sheet IDs.
    std::optional<Support> contact(XY p,Wheel wheel,std::optional<size_t> sheet={}) const {
        if(!std::isfinite(p.x) || !std::isfinite(p.y)) return {};
        auto it=cells.find(routeCellKey(bin(p.x),bin(p.y)));
        if(it==cells.end()) return {};
        std::optional<Support> best;
        auto score=[&](double z){return wheel.previousHeight?std::abs(z-*wheel.previousHeight):-z;};
        for(auto offset:it->second) {
            if(sheet && sheetAt(offset)!=*sheet) continue;
            auto [a,b,c]=triangle(offset);
            const double det=orient(a.xy(),b.xy(),c.xy());
            const double u=orient(b.xy(),c.xy(),p)/det,v=orient(c.xy(),a.xy(),p)/det,w=1-u-v;
            if(std::min({u,v,w})< -1e-9) continue;
            const double z=u*a.z+v*b.z+w*c.z;
            if(z>wheel.ceiling || (best && score(best->height)<=score(z))) continue;
            auto normal=[&](int i) {
                auto q=vertices[indices[offset+i]].normal;
                return Vec{q.x,q.y,q.z};
            };
            best=Support{z,unit(normal(0)*u+normal(1)*v+normal(2)*w),sheetAt(offset),offset/3};
        }
        return best;
    }
    static std::optional<Drawing> pack(std::span<const pavement::Mesh> meshes,double scale,XY initial={},RouteFocus* focus=nullptr,std::stop_token cancel={}) {
        if(!(scale>0 && std::isfinite(scale))) return {};
        Drawing out;
        out.units=scale;
        size_t faces=0;
        for(const auto& mesh:meshes) faces+=mesh.faces.size();
        out.cells.reserve(faces/32+1);
        // Keep one owner per 100 m geometry tile. A face crossing a tile
        // boundary contributes to both tiles in original draw order.
        struct Tile {
            int left,bottom;
            std::vector<std::uint32_t> offsets;
            decltype(out.cells) cells;
        };
        std::unordered_map<std::uint64_t,size_t> owners;
        std::vector<Tile> tiles;
        const auto tile=collisionTile;
        for(auto& mesh:meshes) {
            out.first.push_back(out.indices.size());
            if(mesh.normals.size()!=mesh.vertices.size() ||
               mesh.vertices.size()+out.vertices.size()>UINT32_MAX ||
               mesh.faces.size()*3+out.indices.size()>UINT32_MAX) return {};
            const auto base=std::uint32_t(out.vertices.size());
            for(size_t i=0;i<mesh.vertices.size();++i) {
                const auto p=mesh.vertices[i]*scale,n=mesh.normals[i];
                // Markings are separate decals. Reuse the three available
                // material channels for the low part of each coordinate.
                // The shader adds it after camera subtraction, so narrow
                // facets survive packing without snapping the boundary.
                const float x=float(p.x),y=float(p.y),z=float(p.z);
                out.vertices.push_back({{x,y,z},{float(n.x),float(n.y),float(n.z)},
                    {float(p.x-x),float(p.y-y),float(p.z-z),-3.625f},UINT32_MAX});
            }
            for(auto f:mesh.faces) {
                for(auto i:f) {
                    if(i>=mesh.vertices.size()) return {};
                    out.indices.push_back(base+i);
                }
            }
            // A sub-picometre rounding error can invert an almost collinear
            // face. Adjust the low part at the shared site opposite its
            // longest edge, then recheck the whole sheet before indexing.
            const auto start=out.first.back();
            for(unsigned pass=0;;++pass) {
                bool repaired=false;
                for(size_t offset=start;offset<out.indices.size();offset+=3) {
                    const auto face=out.triangle(offset);
                    const auto area=orient(face[0].xy(),face[1].xy(),face[2].xy());
                    if(area>0) continue;
                    const auto [a,b,c]=mesh.facet(mesh.faces[(offset-start)/3]);
                    if(pass>=4 || !(orient(a.xy(),b.xy(),c.xy())>0)) return {};
                    size_t k=0;
                    double longest=0;
                    for(size_t i=0;i<3;++i) {
                        auto d=face[(i+2)%3]-face[(i+1)%3];
                        if(double l=std::hypot(d.x,d.y);l>longest) {k=i;longest=l;}
                    }
                    if(!(longest>0)) return {};
                    const auto d=face[(k+2)%3]-face[(k+1)%3];
                    const double lift=(1e-11-area/longest)*scale/longest;
                    auto& low=out.vertices[out.indices[offset+k]].material;
                    low.x=float(low.x-lift*d.y);
                    low.y=float(low.y+lift*d.x);
                    repaired=true;
                }
                if(!repaired) break;
            }
            for(auto offset=std::uint32_t(start);offset<out.indices.size();offset+=3) {
                auto [a,b,c]=out.triangle(offset);
                const int x0=bin(std::min({a.x,b.x,c.x})),x1=bin(std::max({a.x,b.x,c.x}));
                const int y0=bin(std::min({a.y,b.y,c.y})),y1=bin(std::max({a.y,b.y,c.y}));
                for(int y=tile(y0);y<=tile(y1);++y) for(int x=tile(x0);x<=tile(x1);++x) {
                    auto [it,added]=owners.try_emplace(routeCellKey(x,y),tiles.size());
                    if(added) tiles.push_back({x*tileBins,y*tileBins});
                    tiles[it->second].offsets.push_back(offset);
                }
            }
        }
        std::mutex publish;
        auto distance=[&](size_t i,XY eye) {
            return tileDistance(eye.x,eye.y,collisionBucketMetres*tiles[i].left,collisionBucketMetres*tiles[i].bottom,geometryTileMetres);
        };
        auto indexTile=[&](size_t i) {
            auto& target=tiles[i];
            for(auto offset:target.offsets) {
                const auto [a,b,c]=out.triangle(offset);
                const int x0=bin(std::min({a.x,b.x,c.x})),x1=bin(std::max({a.x,b.x,c.x}));
                const int y0=bin(std::min({a.y,b.y,c.y})),y1=bin(std::max({a.y,b.y,c.y}));
                for(int y=std::max(y0,target.bottom);y<=std::min(y1,target.bottom+tileBins-1);++y)
                    for(int x=std::max(x0,target.left);x<=std::min(x1,target.left+tileBins-1);++x)
                        target.cells[routeCellKey(x,y)].push_back(offset);
            }
            std::lock_guard lock(publish);
            out.cells.merge(target.cells);
        };
        if(!focus) for(size_t i=0;i<tiles.size() && !cancel.stop_requested();++i) indexTile(i);
        else parallelRoutes(tiles.size(),distance,indexTile,{initial,focus,cancel,false,[&](size_t i) {
            return XY{collisionBucketMetres*tiles[i].left+geometryTileMetres*.5,collisionBucketMetres*tiles[i].bottom+geometryTileMetres*.5};
        }});
        if(cancel.stop_requested()) return {};
        return out;
    }
};
struct Paint {
    size_t route,face;
    Facet triangle;
};
// Decals are clipped to individual wearing faces. They have no indices
// in the support mesh and can be depth biased solely by the renderer.
template<class Vertex>
std::vector<Paint> markings(const Drawing<Vertex>& draw,const Sweep& sweep,
                            std::span<const pavement::Sheet> sheets,std::span<const Curve> curves) {
    std::vector<Paint> result;
    std::vector<bool> crossing(sweep.sections.size());
    for(auto& h:sweep.hits) if(curves[sweep.sections[h.a].curve].source.mode!=curves[sweep.sections[h.b].curve].source.mode)
        crossing[h.a]=crossing[h.b]=true;
    for(size_t layer=0;layer<sheets.size();++layer) for(auto id:sheets[layer].sections) {
        const auto& s=sweep.sections[id];
        const auto& c=curves[s.curve];
        if(c.source.mode!=Mode::road || crossing[id]) continue;
        auto half=[](Station p){return p.edge(.08/p.halfWidth);};
        auto other=[](Station p){return p.edge(-.08/p.halfWidth);};
        auto mark=[&](Facet strip) {
            if(orient(strip[0].xy(),strip[1].xy(),strip[2].xy())<0) std::swap(strip[1],strip[2]);
            world::routes::Face mask{};
            for(int i=0;i<3;++i) mask[i]={strip[i],{0,0,1}};
            const auto [a,b,c]=strip;
            const auto xx=std::minmax({a.x,b.x,c.x}),yy=std::minmax({a.y,b.y,c.y});
            auto bin=Drawing<Vertex>::bin;
            int x0=bin(std::min({a.x,b.x,c.x})),x1=bin(std::max({a.x,b.x,c.x}));
            int y0=bin(std::min({a.y,b.y,c.y})),y1=bin(std::max({a.y,b.y,c.y}));
            for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
                auto it=draw.cells.find(routeCellKey(x,y));
                if(it==draw.cells.end()) continue;
                for(auto offset:it->second) {
                    if(draw.sheetAt(offset)!=layer) continue;
                    auto f=draw.triangle(offset);
                    if(std::max({f[0].x,f[1].x,f[2].x})<xx.first || std::min({f[0].x,f[1].x,f[2].x})>xx.second ||
                       std::max({f[0].y,f[1].y,f[2].y})<yy.first || std::min({f[0].y,f[1].y,f[2].y})>yy.second) continue;
                    if(x!=std::max(x0,bin(std::min({f[0].x,f[1].x,f[2].x}))) ||
                       y!=std::max(y0,bin(std::min({f[0].y,f[1].y,f[2].y})))) continue;
                    auto cut=Ground::intersect(f,mask);
                    for(int i=2;i<cut.count;++i) {
                        Facet t{cut.vertices[0].point,cut.vertices[i-1].point,cut.vertices[i].point};
                        if(orient(t[0].xy(),t[1].xy(),t[2].xy())>1e-12)
                            result.push_back({s.curve,offset/3,t});
                    }
                }
            }
        };
        // Centre each three-metre dash on the six-metre station grid.
        for(double at=6*std::floor((s.first.distance+1.5)/6);at-1.5<s.last.distance;at+=6) {
            const double lo=std::max(at-1.5,s.first.distance),hi=std::min(at+1.5,s.last.distance);
            if(hi<=lo) continue;
            const auto a=c.at(lo),b=c.at(hi);
            mark({other(a),other(b),half(b)});
            mark({other(a),half(b),half(a)});
        }
    }
    return result;
}
}

} // namespace SimulatorSandbox
