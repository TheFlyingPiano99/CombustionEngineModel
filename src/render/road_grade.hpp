#pragma once
#include "world/map_tile.hpp"
#include "common/geometry.hpp"
#include <limits>
#include <optional>
#include <span>

namespace SimulatorSandbox {

namespace terrain {
// The valley detector sees both road and rail routes. Only a railway
// formation may change the DEM. Roads solve grade on the separate sweep.
// Positions here are in metres (or scaled renderer units), not DEM pixels.
class RoadGrade {
public:
    // Leave two millimetres per metre for Mercator/ENU skew and
    // rounding of the distant local-frame coordinates.
    static constexpr float maxBank=.098f;
    struct Bank {
        float centre,slope,halfWidth;
        float projected() const { return halfWidth/std::sqrt(1+slope*slope); }
        float at(float lateral) const { return centre+slope*lateral; }
    };

    struct Dip { int index; Vector2 axis; float run; bool rail; };
    std::vector<Dip> dips;
private:
    struct Strip {
        Vector2 a,normal;
        float length,halfWidth;
        bool rail;
    };
    struct Cell {
        int i;
        float sx,sy;
        Vector2 normal{};
        bool mapped=false,junction=false,rail=false;
    };
    // Only the local, uniform part of the lattice has road-scale detail.
    // Each entry points at a short list of strips, including the shoulders.
    struct Range { unsigned first=0,count=0; };
    std::vector<Range> index;
    std::vector<Strip> strips;
    std::vector<unsigned> candidates;
    struct Cached { unsigned id; int cell=-1; };
    using Cache=std::array<std::vector<Cached>,std::tuple_size_v<world::MapWindow>>;
    std::vector<float> eastAxis,northAxis;
    std::vector<Cell> cells;
    std::vector<unsigned char> road,locked;
    int row=0;
    float scale=1;

    static float ease(float t) {
        t=std::clamp(t,0.f,1.f);
        return t*t*(3-2*t);
    }
    // A one-cell apron keeps the grade through the last pavement triangle.
    // Fade back into the original hillside, not the next road's elevation.
    static float apron(float radius,float step) { return radius+1.415f*step; }
    static float shoulder(float step) { return 1.5f*step; }

    // Project each source segment just once. Rebuilding the normal
    // from per-cell UV differences introduces small steps at grid lines,
    // amplified by steep longitudinal grades. The native pixel lattice
    // is affine in tile space; the fallback grid uses the actual ENU frame.
    void routes(Cell& cell,const world::MapTile& tile,Vector2 lo,Vector2 hi,
                float pad,Cache& cache,const auto& local) {
        using R=world::mvt::Routes;
        const auto& data=tile.transport;
        if(data.empty() || !(tile.roads || tile.rails)) return;
        auto& table=cache[world::MapTile::slot(tile.key)];
        if(table.empty()) table.resize(tile.roads+tile.rails+3*(tile.taxiSegments+tile.runwaySegments));
        const auto bin=[](float x){ return std::clamp(int(x/4),0,R::bins-1); };
        const int i=cell.i;
        const float step=std::max(cell.sx,cell.sy);
        const Vector2 centre{eastAxis[i%row]+.5f*cell.sx,northAxis[i/row]+.5f*cell.sy};
        const int x0=bin(lo.x-pad),y0=bin(lo.y-pad);
        for(int y=y0;y<=bin(hi.y+pad);++y) for(int x=x0;x<=bin(hi.x+pad);++x) {
            const unsigned range=data[y*R::bins+x];
            for(unsigned j=0;j<(range&255);++j) {
                const unsigned k=data[(range>>8)+j], flags=data[k+2];
                if(flags&(R::taxi|R::runway)) continue;
                auto& item=table[(k-R::header)/3];
                if(item.cell==i) continue; // Same segment in several bins.
                if(item.cell<0) {
                    const auto a=local(R::unpack(data[k])),b=local(R::unpack(data[k+1]));
                    const auto d=Vector2Subtract(b,a);
                    const float length=Vector2Length(d);
                    if(!length || !(flags&255)) continue;
                    item.id=unsigned(strips.size());
                    strips.push_back({a,{-d.y/length,d.x/length},length,.5f*(flags&255)*scale,bool(flags&256)});
                }
                item.cell=i;
                const auto& [a,n,length,r,rail]=strips[item.id];
                const Vector2 tangent{n.y,-n.x};
                const auto delta=Vector2Subtract(centre,a);
                const float t=Vector2DotProduct(delta,tangent);
                const float end=t-std::clamp(t,0.f,length);
                const float side=std::abs(Vector2DotProduct(delta,n));
                const float reach=apron(r,step)+shoulder(step)+.5f*std::hypot(cell.sx,cell.sy);
                if(side*side+end*end>reach*reach) continue;
                if(rail) candidates.push_back(item.id);
                if(side>r+.5f*(cell.sx*std::abs(n.x)+cell.sy*std::abs(n.y)) ||
                   std::abs(end)>r+.5f*(cell.sx*std::abs(n.y)+cell.sy*std::abs(n.x))) continue;
                if(cell.mapped && std::abs(Vector2DotProduct(cell.normal,n))<.99999f)
                    cell.junction=true;
                cell.mapped=true;
                cell.normal=n;
                cell.rail|=rail;
            }
        }
    }

public:
    // Look for overlapping longitudinal approaches on the original DEM.
    void findValleys(const std::vector<float>& base,bool limitRoadSlope) {
        dips.clear();
        const float unit=scale;
        const int rows=int(base.size())/row;
        for(const auto& cell:cells) {
            // A dry road can follow the dip when there is no grade cap.
            if(!cell.rail && !limitRoadSlope) continue;
            if(cell.junction || std::max(cell.sx,cell.sy)>20*unit) continue;
            const auto n=cell.normal;
            const Vector2 axis{n.y,-n.x};
            const int i=cell.i;
            const float cap=cell.rail ? .04f : .12f;
            // Keep a single bottom per cross section and ignore mild valleys.
            const auto elevation=[&](float t) {
                const float x=i%row+axis.x*t*unit/cell.sx,y=i/row+axis.y*t*unit/cell.sy;
                if(x<0 || y<0 || x>=row-1 || y>=rows-1) return base[i];
                const int k=int(x)+row*int(y);
                return std::lerp(std::lerp(base[k],base[k+1],x-int(x)),
                                 std::lerp(base[k+row],base[k+row+1],x-int(x)),y-int(y));
            };
            const float step=std::max(cell.sx,cell.sy)/unit;
            if(elevation(-step)<=base[i] || elevation(step)<base[i]) continue;
            float best=.5f,run=0;
            for(float t=std::max(16.f,2*step);t<=120.f;t+=8.f) {
                const float gain=(std::min(elevation(t),elevation(-t))-base[i])/unit;
                if(gain-cap*t>best) { best=gain-cap*t; run=t; }
            }
            if(run>0) dips.push_back({i,axis,run,cell.rail});
        }
    }
    bool active() const { return !candidates.empty(); }
    bool onRoute(int i) const { return road[i]!=0; }

    // At a cut, derive the road normal from the pavement side only.
    // Every graded vertex belongs to a full quad, so both axes still
    // have at least one neighbour, including on the native perimeter.
    struct Stencil { int west,east,south,north; };
    Stencil stencil(int i) const {
        const int x=i%row;
        const bool pinned=onRoute(i);
        return {x>0 && (!pinned || road[i-1]), x+1<row && (!pinned || road[i+1]),
                i>=row && (!pinned || road[i-row]), i+row<int(road.size()) && (!pinned || road[i+row])};
    }
    void build(const world::MapWindow& maps,world::TileKey origin,std::span<const Vector2> atlas,
               std::span<const float> axis,auto fixed,std::span<const float> north={},float unit=1,
               const world::LocalFrame* frame=nullptr,Vector2 centre={}) {
        scale=unit;
        strips.clear();
        candidates.clear();
        dips.clear();
        index.clear();
        if(north.empty()) north=axis;
        cells.clear();
        eastAxis.assign(axis.begin(),axis.end());
        northAxis.assign(north.begin(),north.end());
        row=int(axis.size());
        road.assign(atlas.size(),0);
        locked.resize(atlas.size());
        for(int i=0;i<int(atlas.size());++i) locked[i]=fixed(i);
        if(origin.zoom!=world::StreamPolicy{}.localZoom ||
           std::ranges::none_of(maps,[](const auto& t){return t && (t->roads || t->rails);})) return;
        Cache cache;
        index.resize(atlas.size());
        constexpr int mask=world::StreamPolicy::horizonSpan*16-1;
        const int baseX=(origin.x&~mask)/4,baseY=(origin.y&~mask)/4;
        for(int y=0;y<int(north.size())-1;++y) for(int x=0;x<row-1;++x) {
            const int i=y*row+x;
            Cell cell{i,axis[x+1]-axis[x],north[y+1]-north[y]};
            const float step=std::max(cell.sx,cell.sy);
            if(step>20*unit) continue;
            const auto first=unsigned(candidates.size());
            Vector2 lo=atlas[i],hi=lo;
            for(int k:{i+1,i+row,i+row+1}) {
                lo=Vector2Min(lo,atlas[k]);
                hi=Vector2Max(hi,atlas[k]);
            }
            const auto du=Vector2Scale(Vector2Subtract(atlas[i+1],atlas[i]),1/cell.sx);
            const auto dv=Vector2Scale(Vector2Subtract(atlas[i+row],atlas[i]),1/cell.sy);
            if(!frame && du.x*dv.y==du.y*dv.x) continue;
            // Protect water from road cut/fill independently of water
            // leveling. A narrow stream can miss all four corners. Include
            // the half-pixel support of the interpolated shoreline.
            constexpr int side=world::MapTile::side;
            const float pad=std::max(.5f/side,(apron(0,step)+shoulder(step))*std::max(Vector2Length(du),Vector2Length(dv)));
            bool wet=false;
            for(int v=int(std::floor(lo.y-pad));v<=hi.y+pad && !wet;++v)
                for(int u=int(std::floor(lo.x-pad));u<=hi.x+pad;++u) {
                    const world::TileKey key{13,(baseX+u+8192)%8192,baseY+v};
                    const auto& tile=maps[world::MapTile::slot(key)];
                    if(!tile || tile->key!=key) continue;
                    const auto pixel=[&](Vector2 p){return Vector2{(p.x-u)*side,(p.y-v)*side};};
                    const auto a=pixel(lo),b=pixel(hi);
                    if(b.x>=-.5f && b.y>=-.5f && a.x<side+.5f && a.y<side+.5f &&
                       tile->waterIn(std::max(0,int(a.x-.5f)),std::max(0,int(a.y-.5f)),
                                     std::min(side-1,int(b.x+.5f)),std::min(side-1,int(b.y+.5f)))>=0) {
                        wet=true;
                        break;
                    }
                    routes(cell,*tile,a,b,pad*side,cache,[&](auto p) {
                        if(frame) {
                            // Buffered endpoints can lie outside this tile.
                            // tileCoordinate clamps UVs: carry the integer
                            // part first or the line turns at the seam.
                            const int x=int(std::floor(p.x/side)),y=int(std::floor(p.y/side));
                            const int n=world::tileSide(key.zoom);
                            const world::TileKey owner{key.zoom,(key.x+x+n)%n,key.y+y};
                            const auto q=frame->toLocal(world::tileCoordinate(owner,p.x/side-x,p.y/side-y));
                            return Vector2{float(q.east_m*unit-centre.x),float(q.north_m*unit-centre.y)};
                        }
                        const auto uv=pixel(atlas[i]);
                        const float dx=(p.x-uv.x)/side,dy=(p.y-uv.y)/side;
                        const float det=du.x*dv.y-du.y*dv.x;
                        return Vector2{axis[x]+(dx*dv.y-dy*dv.x)/det,north[y]+(dy*du.x-dx*du.y)/det};
                    });
                }
            if(wet) {
                for(int k:{i,i+1,i+row,i+row+1}) locked[k]=1;
                candidates.resize(first);
            } else {
                index[i]={first,unsigned(candidates.size())-first};
                if(cell.mapped) cells.push_back(cell);
            }
        }
        // A later quad may lock a corner shared by an earlier route.
        std::erase_if(cells,[&](const Cell& cell) {
            const int i=cell.i;
            return locked[i] || locked[i+1] || locked[i+row] || locked[i+row+1];
        });
        for(const auto& cell:cells) if(cell.rail) {
            const int i=cell.i;
            for(int k:{i,i+1,i+row,i+row+1}) road[k]=1;
        }
    }

    // Fractional grid coordinates. The callback reads only ungraded
    // elevations, including the current streaming interpolation phase.
    template<class Height>
    float sample(float x,float y,float original,const Height& height,float* slope=nullptr) const {
        if(!active()) return original;
        const int col=std::min(int(x),row-2),line=std::min(int(y),int(northAxis.size())-2);
        const int i=line*row+col;
        const auto [first,count]=index[i];
        if(!count) return original;
        const float u=x-col,v=y-line;
        const auto mix=[&](float a,float b,float c,float d) {
            return std::lerp(std::lerp(a,b,u),std::lerp(c,d,u),v);
        };
        const float protect=mix(locked[i],locked[i+1],locked[i+row],locked[i+row+1]);
        if(protect>=1) return original;
        const float sx=eastAxis[col+1]-eastAxis[col],sy=northAxis[line+1]-northAxis[line];
        const float step=std::max(sx,sy);
        const Vector2 p{eastAxis[col]+u*sx,northAxis[line]+v*sy};
        // Blending is local to competing footprints. A hard switch to
        // another tangent at a bend (or between two parallel roads)
        // would create a step, even with both banks individually legal.
        // Penalise shoulders so they never win over a nearby centreline.
        struct Hit { float side,distance,score; };
        const auto project=[&](const Strip& s) {
            const auto q=Vector2Subtract(p,s.a);
            const float t=q.x*s.normal.y-q.y*s.normal.x;
            const float end=t-std::clamp(t,0.f,s.length);
            const float side=Vector2DotProduct(q,s.normal);
            const float d=std::sqrt(side*side+end*end);
            return Hit{side,d,d+4*std::max(0.f,d-s.halfWidth)};
        };
        unsigned best=first;
        auto nearest=project(strips[candidates[first]]);
        for(unsigned j=first+1;j<first+count;++j) {
            const auto hit=project(strips[candidates[j]]);
            if(hit.score<nearest.score) {
                best=j;
                nearest=hit;
            }
        }
        // Preserve the pivot exactly, even at a junction.
        if(nearest.distance<1.e-5f*step) return original;
        const auto section=[&](const Strip& route,float side) -> std::optional<Bank> {
            const float dx=route.normal.x/sx,dy=route.normal.y/sy;
            const float cx=x-side*dx,cy=y-side*dy;
            const auto read=[&](float offset) -> std::optional<float> {
                const float a=cx+offset*dx,b=cy+offset*dy;
                if(a<0 || b<0 || a>row-1 || b>northAxis.size()-1) return {};
                const int j=std::min(int(b),int(northAxis.size())-2)*row+std::min(int(a),row-2);
                if(locked[j] || locked[j+1] || locked[j+row] || locked[j+row+1]) return {};
                return height(a,b);
            };
            const auto centre=read(0);
            if(!centre) return {};
            // Estimate the tangent of the interpolant at the pivot, not the
            // secant across two shoulders that may lie on different terraces.
            const float probe=std::min(.2f*scale,route.halfWidth);
            const auto minus=read(-probe),plus=read(probe);
            const float gradient=minus && plus ? (*plus-*minus)/(2*probe) :
                (plus.value_or(*centre)-minus.value_or(*centre))/probe;
            return Bank{*centre,std::clamp(gradient,-maxBank,maxBank),route.halfWidth};
        };
        float sum=0,weights=0,cover=0;
        for(unsigned j=first;j<first+count;++j) {
            const auto& route=strips[candidates[j]];
            const auto hit=j==best ? nearest : project(route);
            if(hit.score>=1.6f*nearest.score || hit.distance>=apron(route.halfWidth,step)+shoulder(step)) continue;
            const auto bank=section(route,hit.side);
            if(!bank) continue;
            if(j==best && slope) *slope=bank->slope;
            const float fade=1-ease((hit.distance-apron(bank->projected(),step))/shoulder(step));
            if(count==1) return std::lerp(original,bank->at(hit.side),fade*(1-ease(protect)));
            const float w=fade*(1-ease((hit.score-nearest.score)/(.6f*nearest.score)));
            sum+=w*(bank->at(hit.side)-original);
            weights+=w;
            cover=std::max(cover,w);
        }
        return weights>0 ? original+(1-ease(protect))*cover*(sum/weights) : original;
    }

};
}

} // namespace SimulatorSandbox
