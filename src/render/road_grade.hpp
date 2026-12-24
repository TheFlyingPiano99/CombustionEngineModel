#pragma once
#include "world/map_tile.hpp"
#include <raymath.h>
#include <array>
#include <limits>
#include <span>

namespace terrain {
// Roads share the DEM's triangles. Correct crossfall in a section through
// each vertex, never by propagating height limits down a connected road.
class RoadGrade {
    struct Section {
        Vector2 toAxis{};
        float distance2=std::numeric_limits<float>::infinity();
    };
    struct Cell {
        int i;
        float sx,sy;
        Section corner[4]{};
        Vector2 normal{};
        bool mapped=false,junction=false,rail=false;
    };
    std::vector<float> eastAxis,northAxis;
    std::vector<Cell> cells;
    std::vector<unsigned char> road,locked;
    int row=0;

    // Use the GPU's tile coordinates and segment bins, including buffered
    // lines at tile boundaries. A narrow track can miss all four corners.
    static void routes(Cell& cell,const world::MapTile& tile,Vector2 lo,Vector2 hi,
                       Vector2 du,Vector2 dv,const std::array<Vector2,4>& corners) {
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
                // Convert signed pixel offsets to the local lattice using
                // the UV Jacobian. Compare finite segments at joins, but
                // never move a sample along the tangent beyond an endpoint.
                const Vector2 gradient{Vector2DotProduct(n,du),Vector2DotProduct(n,dv)};
                const float norm2=Vector2LengthSqr(gradient);
                if(norm2<=0) continue;
                const auto normal=Vector2Normalize(gradient);
                if(cell.mapped && std::abs(Vector2DotProduct(cell.normal,normal))<.99999f)
                    cell.junction=true;
                cell.mapped=true;
                cell.normal=normal;
                cell.rail|=bool(flags&256u);
                const Vector2 line{n.y,-n.x};
                const float len2=Vector2LengthSqr(line);
                for(int h=0;h<4;++h) {
                    const Vector2 q{corners[h].x-a.x,corners[h].y-a.y};
                    const float t=std::clamp(Vector2DotProduct(q,line)/len2,0.f,1.f);
                    const float distance2=Vector2DistanceSqr(q,Vector2Scale(line,t));
                    if(distance2<cell.corner[h].distance2)
                        cell.corner[h]={Vector2Scale(gradient,-Vector2DotProduct(q,n)/norm2),distance2};
                }
            }
        }
    }

    // Sample the original ABC/ACD triangles at the foot of the normal.
    // Axis spacing changes at LOD boundaries; never extrapolate from a
    // different cell size or pull a water/foundation height onto a road.
    float reference(const std::vector<float>& base,int i,Vector2 offset) const {
        int x=i%row,y=i/row;
        const float px=eastAxis[x]+offset.x,py=northAxis[y]+offset.y;
        const auto locate=[](const auto& axis,int& j,float value) {
            if(value<axis.front() || value>axis.back()) return false;
            while(j>0 && axis[j]>value) --j;
            while(j+1<int(axis.size()) && axis[j+1]<value) ++j;
            if(j+1==int(axis.size())) --j;
            return true;
        };
        if(!locate(eastAxis,x,px) || !locate(northAxis,y,py)) return base[i];
        const float u=(px-eastAxis[x])/(eastAxis[x+1]-eastAxis[x]);
        const float v=(py-northAxis[y])/(northAxis[y+1]-northAxis[y]);
        const int a=y*row+x,b=a+(u>=v ? 1 : row),c=a+row+1;
        if(locked[a] || locked[b] || locked[c]) return base[i];
        return base[a]+std::abs(u-v)*(base[b]-base[a])+std::min(u,v)*(base[c]-base[a]);
    }

public:
    // On the unmodified DEM find valleys where the two required ramp
    // lengths overlap. The grid only supplies candidates. The bridge
    // planner must still trace a connected dry way through each one.
    struct Dip { int index; Vector2 axis; float run; bool rail; };
    std::vector<Dip> dips;
private:
    void findDips(const std::vector<float>& base,float unit) {
        const int rows=int(base.size())/row;
        for(const auto& cell:cells) {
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
public:
    bool active() const { return !cells.empty(); }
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
               std::span<const float> axis,auto fixed,std::span<const float> north={}) {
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
                        routes(cell,*tile,a,b,Vector2Scale(du,side),Vector2Scale(dv,side),
                               {pixel(atlas[i]),pixel(atlas[i+1]),pixel(atlas[i+row]),pixel(atlas[i+row+1])});
                }
            if(wet) for(int k:{i,i+1,i+row,i+row+1}) locked[k]=1;
            else if(cell.mapped) cells.push_back(cell);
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

    // Clamp only the rise away from the mapped centreline. Read a frozen
    // surface so one cut cannot cause another, even on a long steep hill.
    void solve(std::vector<float>& z,float maxCut,float unit=1) {
        dips.clear();
        if(cells.empty()) return;
        const auto base=z;
        findDips(base,unit);
        const int rows=int(z.size())/row;
        std::vector<Section> sections(z.size());
        for(const auto& cell:cells) {
            // A distant coarse quad can cover an entire neighbourhood.
            if(std::max(cell.sx,cell.sy)>20*unit) continue;
            int k=0;
            for(int i:{cell.i,cell.i+1,cell.i+row,cell.i+row+1}) {
                const auto& section=cell.corner[k++];
                if(section.distance2<sections[i].distance2) sections[i]=section;
            }
        }
        bool changed=false;
        for(int i=0;i<int(z.size());++i) if(road[i]) {
            const auto offset=sections[i].toAxis;
            const float distance=Vector2Length(offset);
            if(distance<.001f*unit) continue;
            const float rise=reference(base,i,offset)-base[i];
            const float limit=.098f*distance;
            // Keep a hard local budget, including at a cliff or tile seam.
            // A sample on the centreline has no cut/fill allowance at all.
            const float budget=std::min(maxCut,.40f*distance);
            z[i]+=std::clamp(rise-std::clamp(rise,-limit,limit),-budget,budget);
            changed|=z[i]!=base[i];
        }
        if(!changed) return;
        // Diffuse cut/fill, not absolute height, into the shoulders. The
        // road edges stay pinned and unaffected terrain remains unchanged.
        std::vector<float> correction(z.size());
        for(size_t i=0;i<z.size();++i) correction[i]=z[i]-base[i];
        for(int pass=0;pass<8;++pass) {
            for(int y=1;y<rows-1;++y) for(int x=1+(y+pass)%2;x<row-1;x+=2) {
                const int i=y*row+x;
                if(road[i] || locked[i]) continue;
                const float fill=.22f*(correction[i-1]+correction[i+1]+correction[i-row]+correction[i+row]);
                if(fill==0) { correction[i]=0; continue; }
                // Fade over the hillside without growing a new local
                // extremum on a flat terrace beside a steep cut.
                float lo=base[i],hi=base[i];
                for(int j:{i-1,i+1,i-row,i+row}) if(!locked[j]) {
                    lo=std::min(lo,base[j]);
                    hi=std::max(hi,base[j]);
                }
                correction[i]=std::clamp(fill,lo-base[i],hi-base[i]);
            }
        }
        for(size_t i=0;i<z.size();++i)
            if(!road[i]) z[i]=base[i]+correction[i];
    }
};
}
