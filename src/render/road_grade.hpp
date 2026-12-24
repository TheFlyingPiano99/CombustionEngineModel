#pragma once
#include "world/map_tile.hpp"
#include "render/terrain_spline.hpp"
#include <raymath.h>
#include <queue>
#include <span>

namespace terrain {
// Roads are painted on ABC/ACD terrain triangles, not separate meshes. Limit
// the derivative of each of those planes along and across the mapped centreline.
class RoadGrade {
    struct Cell {
        int i;
        float sx,sy;
        Vector2 directions[2]{};
        int count=0;
        bool rail=false;
        void add(Vector2 n,bool track) {
            rail|=track;
            if(count>2) return;
            for(int j=0;j<count;++j)
                if(std::abs(Vector2DotProduct(n,directions[j]))>.999999f) return;
            if(count<2) directions[count]=n;
            ++count;
        }
    };
    std::vector<Cell> cells;
    std::vector<unsigned char> road,locked;
    std::vector<ElevationBlend> offsets;
    bool pending=false;
    int row=0;

    // Use the GPU's tile coordinates and segment bins, including buffered
    // lines at tile boundaries. A narrow track can miss all four corners.
    static void routes(Cell& cell,const world::MapTile& tile,Vector2 lo,Vector2 hi,
                       Vector2 du,Vector2 dv) {
        using R=world::mvt::Routes;
        const auto& data=tile.transport;
        if(data.empty() || !(tile.roads || tile.rails)) return;
        const auto bin=[](float x){ return std::clamp(int(x/4),0,R::bins-1); };
        const float scale=std::bit_cast<float>(data[R::header-2]);
        const auto centre=Vector2Scale(Vector2Add(lo,hi),.5f);
        const auto half=Vector2Scale(Vector2Subtract(hi,lo),.5f);
        for(int y=bin(lo.y);y<=bin(hi.y);++y) for(int x=bin(lo.x);x<=bin(hi.x);++x) {
            const unsigned range=data[y*R::bins+x];
            for(unsigned j=0;j<(range&255);++j) {
                const unsigned k=data[(range>>8)+j], flags=data[k+2];
                if(flags&(R::taxi|R::runway)) continue;
                const auto a=R::unpack(data[k]),b=R::unpack(data[k+1]);
                const float r=.5f*(flags&255)/scale;
                if(std::max(a.x,b.x)+r<lo.x || std::min(a.x,b.x)-r>hi.x ||
                   std::max(a.y,b.y)+r<lo.y || std::min(a.y,b.y)-r>hi.y) continue;
                const Vector2 n{a.y-b.y,b.x-a.x};
                if(Vector2LengthSqr(n)==0 || std::abs((centre.x-a.x)*n.x+(centre.y-a.y)*n.y)>
                   half.x*std::abs(n.x)+half.y*std::abs(n.y)+r*Vector2Length(n)) continue;
                // Chain rule for the signed line distance in Mercator UVs.
                cell.add(Vector2Normalize({Vector2DotProduct(n,du),Vector2DotProduct(n,dv)}),flags&256u);
            }
        }
    }

    // A long continuous incline cannot always fit a per-vertex cut budget.
    // For those routes extend the ramp to its natural run-out. Both the
    // lower and upper distance envelopes obey each edge bound, hence so
    // does their midpoint. Only relax edges incident to a changed vertex.
    void finishRamps(std::vector<float>& z) const {
        struct Edges { float east=0,north=0; };
        std::vector<Edges> edges(z.size());
        const auto limit=[](float& value,float cap) {
            value=value ? std::min(value,cap) : cap;
        };
        for(const auto& c:cells) {
            // Reserve enough of each derivative for the other axis in
            // BOTH triangles, even if an adjacent constraint changes it.
            float x=1,y=1;
            for(int j=0;j<c.count && j<2;++j) {
                const auto n=c.directions[j];
                const float a=std::abs(n.x),b=std::abs(n.y);
                const float along=c.rail ? .039f : .118f;
                const float u=a*.098f+b*along,v=b*.098f+a*along;
                const float f=std::max((a*u+b*v)/.098f,(b*u+a*v)/along);
                x=std::min(x,u/f);
                y=std::min(y,v/f);
            }
            if(c.count>2) x=y=c.rail ? .0275f : .069f;
            for(int k:{c.i,c.i+row}) limit(edges[k].east,x*c.sx);
            for(int k:{c.i,c.i+1}) limit(edges[k].north,y*c.sy);
        }
        const auto envelope=[&](float sign) {
            auto h=z;
            if(sign<0) for(float& v:h) v=-v;
            using Item=std::pair<float,int>;
            std::priority_queue<Item,std::vector<Item>,std::greater<>> queue;
            const auto relax=[&](int a,int b,float cap) {
                if(cap && h[b]>h[a]+cap) {
                    h[b]=h[a]+cap;
                    queue.emplace(h[b],b);
                }
            };
            for(int i=0;i<int(h.size());++i) {
                const auto [e,n]=edges[i];
                if(e) { relax(i,i+1,e); relax(i+1,i,e); }
                if(n) { relax(i,i+row,n); relax(i+row,i,n); }
            }
            while(!queue.empty()) {
                const auto [value,i]=queue.top();
                queue.pop();
                if(h[i]!=value) continue;
                relax(i,i+1,edges[i].east);
                relax(i,i+row,edges[i].north);
                if(i%row) relax(i,i-1,edges[i-1].east);
                if(i>=row) relax(i,i-row,edges[i-row].north);
            }
            return h;
        };
        const auto floor=envelope(1),ceiling=envelope(-1);
        for(size_t i=0;i<z.size();++i) if(road[i]) z[i]=.5f*(floor[i]-ceiling[i]);
    }

public:
    // On the unmodified DEM find valleys where the two required ramp
    // lengths overlap. The grid only supplies candidates. The bridge
    // planner must still trace a connected dry way through each one.
    struct Dip { int index; Vector2 axis; float run; bool rail; };
    std::vector<Dip> dips;
private:
    void findDips(const std::vector<float>& base,const std::vector<float>& graded,float unit) {
        const int rows=int(base.size())/row;
        for(const auto& cell:cells) {
            if(cell.count!=1 || std::max(cell.sx,cell.sy)>20*unit) continue;
            const auto n=cell.directions[0];
            const Vector2 axis{n.y,-n.x};
            const int i=cell.i;
            if(graded[i]-base[i]<.45f*unit) continue;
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
public:
    // The solver scratch space and route constraints stay on the worker.
    void resume(const RoadGrade& from,bool sampleOnly=false) {
        offsets=from.offsets;
        pending=from.pending;
        // A footprint-only job samples the current field without
        // rebuilding the road grid that normally supplies these masks.
        if(sampleOnly) {
            dips=from.dips;
            road=from.road;
            row=from.row;
        }
    }
    bool active() const { return !offsets.empty(); }
    bool touchesRoad(int i) const {
        return active() && (road[i] || road[i+1] || road[i+row] || road[i+row+1]);
    }
    bool onRoute(int i) const { return road[i]!=0; }
    bool moving() const { return pending; }
    bool advance(float seconds) {
        if(!pending || seconds==0) return false;
        pending=false;
        for(auto& h:offsets) pending|=h.advance(seconds);
        return true;
    }
    float offset(int i) const { return active() ? offsets[i].value : 0.f; }
    void build(const world::MapWindow& maps,world::TileKey origin,std::span<const Vector2> atlas,
               std::span<const float> axis,auto fixed,std::span<const float> north={}) {
        if(north.empty()) north=axis;
        cells.clear();
        row=int(axis.size());
        road.assign(atlas.size(),0);
        locked.resize(atlas.size());
        for(int i=0;i<int(atlas.size());++i) locked[i]=fixed(i);
        if(origin.zoom!=world::StreamPolicy{}.localZoom ||
           std::ranges::none_of(maps,[](const auto& t){return t && (t->roads || t->rails);})) return;
        constexpr int mask=world::StreamPolicy::horizonSpan*16-1;
        const int baseX=(origin.x&~mask)/4,baseY=(origin.y&~mask)/4;
        for(int y=0;y<int(north.size())-1;++y) for(int x=0;x<row-1;++x) {
            const int i=y*row+x;
            Cell cell{i,axis[x+1]-axis[x],north[y+1]-north[y]};
            Vector2 lo=atlas[i],hi=lo;
            for(int k:{i+1,i+row,i+row+1}) {
                lo=Vector2Min(lo,atlas[k]);
                hi=Vector2Max(hi,atlas[k]);
            }
            const auto du=Vector2Scale(Vector2Subtract(atlas[i+1],atlas[i]),1/cell.sx);
            const auto dv=Vector2Scale(Vector2Subtract(atlas[i+row],atlas[i]),1/cell.sy);
            // Protect water from road cut/fill independently of water
            // leveling. A narrow stream can miss all four corners. Include
            // the half-pixel support of the interpolated shoreline.
            constexpr int side=world::MapTile::side;
            constexpr float pad=.5f/side;
            bool wet=false;
            for(int v=int(std::floor(lo.y-pad));v<=hi.y+pad && !wet;++v)
                for(int u=int(std::floor(lo.x-pad));u<=hi.x+pad;++u) {
                    const world::TileKey key{13,(baseX+u+8192)%8192,baseY+v};
                    const auto& tile=maps[world::MapTile::slot(key)];
                    if(!tile || tile->key!=key) continue;
                    const auto pixel=[&](Vector2 p){return Vector2{(p.x-u)*side,(p.y-v)*side};};
                    const auto a=pixel(lo),b=pixel(hi);
                    if(tile->waterIn(std::max(0,int(a.x-.5f)),std::max(0,int(a.y-.5f)),
                                     std::min(side-1,int(b.x+.5f)),std::min(side-1,int(b.y+.5f)))>=0) {
                        wet=true;
                        break;
                    }
                    if(b.x>=0 && b.y>=0 && a.x<side && a.y<side)
                        routes(cell,*tile,a,b,du,dv);
                }
            if(wet) for(int k:{i,i+1,i+row,i+row+1}) locked[k]=1;
            else if(cell.count) cells.push_back(cell);
        }
        // A later quad may lock a corner shared by an earlier route.
        std::erase_if(cells,[&](const Cell& cell) {
            const int i=cell.i;
            return locked[i] || locked[i+1] || locked[i+row] || locked[i+row+1];
        });
        for(const auto& cell:cells) {
            const int i=cell.i;
            for(int k:{i,i+1,i+row,i+row+1}) road[k]=1;
        }
    }

    // Project the along-route and transverse derivatives independently.
    // Shared vertices reconcile bends and at-grade intersections.
    void solve(std::vector<float> z,float maxCut,int shiftX,int shiftY,bool retain,int inner=Spline::half,float unit=1) {
        dips.clear();
        pending=false;
        if(cells.empty() && (!retain || offsets.empty())) { offsets.clear(); return; }
        const int oldRow=int(std::sqrt(offsets.size()));
        const auto base=z;
        const int rows=int(z.size())/row;
        // A projection may be poorly conditioned at a LOD seam. Constrain
        // every iterate to the original dry neighbourhood and a physical
        // earthwork budget; never manufacture a new peak or pit.
        std::vector<Vector2> bounds(z.size());
        for(int i=0;i<int(z.size());++i) {
            if(!road[i]) continue;
            float lo=z[i],hi=z[i];
            for(int y=std::max(0,i/row-1);y<=std::min(rows-1,i/row+1);++y)
                for(int x=std::max(0,i%row-1);x<=std::min(row-1,i%row+1);++x) {
                    if(locked[y*row+x]) continue;
                    lo=std::min(lo,z[y*row+x]);
                    hi=std::max(hi,z[y*row+x]);
                }
            bounds[i]={std::max(lo,z[i]-maxCut),std::min(hi,z[i]+maxCut)};
        }
        const auto limitHeight=[&](int i,float h){return std::clamp(h,bounds[i].x,bounds[i].y);};
        const auto triangle=[&](int a,int b,int c,float x,float y,float limit) {
            const float slope=x*(z[b]-z[a])+y*(z[c]-z[b]);
            const float excess=slope-std::clamp(slope,-limit,limit);
            if(excess==0) return 0.f;
            const float da=-x, db=x-y, dc=y;
            const float norm=da*da+db*db+dc*dc;
            if(!(norm>0)) return 0.f;
            const float step=excess/norm;
            const float oldA=z[a],oldB=z[b],oldC=z[c];
            z[a]=limitHeight(a,oldA-step*da);
            z[b]=limitHeight(b,oldB-step*db);
            z[c]=limitHeight(c,oldC-step*dc);
            return std::abs((oldA-z[a])*da+(oldB-z[b])*db+(oldC-z[c])*dc);
        };
        // Only revisit constraints sharing a vertex with a recent edit.
        // A steep junction must not keep solving every flat city block.
        std::vector<unsigned char> changed(z.size());
        for(int pass=0;pass<24;++pass) {
            float error=0;
            for(const auto& cell:cells) {
                const int i=cell.i;
                if(pass && changed[i]<pass && changed[i+1]<pass &&
                   changed[i+row]<pass && changed[i+row+1]<pass) continue;
                float residual=0;
                const auto project=[&](Vector2 n,float cap) {
                    const float x=n.x/cell.sx,y=n.y/cell.sy;
                    residual=std::max(residual,triangle(i,i+1,i+row+1,x,y,cap));
                    residual=std::max(residual,triangle(i,i+row,i+row+1,y,x,cap));
                };
                // Dense junction: bound the entire gradient. Leave a small
                // tolerance for neighbouring projections and float roundoff.
                if(cell.count<=2) {
                    for(int j=0;j<cell.count;++j) {
                        const auto n=cell.directions[j];
                        project(n,.098f);
                        project({-n.y,n.x},cell.rail ? .039f : .118f);
                    }
                } else {
                    const float cap=cell.rail ? .0275f : .069f;
                    project({1,0},cap);
                    project({0,1},cap);
                }
                if(residual>0) {
                    error=std::max(error,residual);
                    changed[i]=changed[i+1]=changed[i+row]=changed[i+row+1]=static_cast<unsigned char>(pass+1);
                }
            }
            if(error<.0002f) break;
        }
        const auto exceeds=[&](const Cell& c) {
            const int i=c.i;
            const auto test=[&](float x,float y) {
                if(c.count>2) return std::hypot(x,y)>(c.rail ? .0395f : .099f);
                for(int j=0;j<c.count;++j) {
                    const auto n=c.directions[j];
                    if(std::abs(x*n.x+y*n.y)>.099f || std::abs(y*n.x-x*n.y)>(c.rail?.0395f:.119f)) return true;
                }
                return false;
            };
            return test((z[i+1]-z[i])/c.sx,(z[i+row+1]-z[i+1])/c.sy) ||
                   test((z[i+row+1]-z[i+row])/c.sx,(z[i+row]-z[i])/c.sy);
        };
        if(std::ranges::any_of(cells,exceeds)) finishRamps(z);
        findDips(base,z,unit);
        // Diffuse cut/fill, not absolute height, into the shoulders. The
        // road edges stay pinned and unaffected terrain remains unchanged.
        std::vector<float> correction(z.size());
        for(size_t i=0;i<z.size();++i) correction[i]=z[i]-base[i];
        for(int pass=0;pass<8;++pass) {
            for(int y=1;y<rows-1;++y) for(int x=1+(y+pass)%2;x<row-1;x+=2) {
                const int i=y*row+x;
                if(road[i] || locked[i]) continue;
                const float fill=.22f*(correction[i-1]+correction[i+1]+correction[i-row]+correction[i+row]);
                correction[i]=fill;
            }
        }
        // Solve once on the final DEM, not on every animation frame.
        // Rebase the overlap in whole cells just like the terrain spline.
        std::vector<ElevationBlend> next(z.size());
        for(int i=0;i<int(z.size());++i) {
            const int x=i%row-row/2,y=i/row-rows/2;
            const int a=x+shiftX,b=y+shiftY;
            const bool overlap=retain && !locked[i] && std::max(std::abs(x),std::abs(y))<inner &&
                std::max(std::abs(a),std::abs(b))<std::min(inner,oldRow/2);
            if(overlap) next[i]=offsets[(oldRow/2+b)*oldRow+oldRow/2+a];
            next[i].delta=0;
            next[i].target(correction[i],overlap);
            pending|=next[i].phase<1;
        }
        offsets.swap(next);
        if(cells.empty() && !pending) offsets.clear();
    }

    // Fade from the exact constrained planes to the ordinary smooth
    // terrain query outside the pavement, sharing the same cut/fill.
    float sample(int i,float tx,float ty,float spline,float plane,bool delta=false) const {
        if(!active()) return spline;
        const int b=i+(tx>ty ? 1 : row),c=i+row+1;
        const float wa=1-std::max(tx,ty),wb=std::abs(tx-ty),wc=std::min(tx,ty);
        const auto blend=[&](const auto& v){ return wa*v[i]+wb*v[b]+wc*v[c]; };
        const float t=blend(road);
        const auto value=[&](int k){return delta ? offsets[k].delta : offsets[k].value;};
        const float shift=wa*value(i)+wb*value(b)+wc*value(c);
        return std::lerp(spline,plane,t*t*(3-2*t))+shift;
    }
};
}
