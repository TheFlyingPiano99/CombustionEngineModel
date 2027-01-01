#pragma once
#include "world/route_spans.hpp"
#include <set>

namespace SimulatorSandbox {

namespace world::routes {

// Use the nearest edge and guard the horizontal view cone by the
// footprint, as TileMemory does. A nearby area stays in the last tier
// even if the viewer turns away. The largest key is reclaimed first.
struct RouteView {
    XY eye{},forward{};
    double cosine=0;
    std::pair<int,double> eviction(XY centre,double halfWidth) const {
        const double x=centre.x-eye.x,y=centre.y-eye.y;
        const double radius=std::sqrt(2.)*halfWidth;
        const double distance=std::hypot(x,y)-radius;
        const double horizontal=std::hypot(forward.x,forward.y);
        const double along=x*forward.x+y*forward.y;
        const double across=std::abs(x*forward.y-y*forward.x);
        const double sine=std::sqrt(std::max(0.,1-cosine*cosine));
        const bool outside=across*cosine-along*sine>radius*horizontal || along < -radius*horizontal;
        return {distance<=halfWidth?0:outside?2:1,distance};
    }
};

// Extra bins follow long alignments beyond the local terrain square.
// These bins select existing triangles and introduce no elevation samples.
struct Corridor {
    std::set<std::pair<int,int>> cells;
    static int bin(double x) {return int(std::floor(x/64));}
    void add(XY a,XY b,double radius) {
        const int steps=std::max(1,int(std::ceil(std::hypot(b.x-a.x,b.y-a.y)/32)));
        for(int i=0;i<=steps;++i) {
            double t=double(i)/steps,x=std::lerp(a.x,b.x,t),y=std::lerp(a.y,b.y,t);
            // Account for half a step either side of the sample.
            for(int j=bin(y-radius-16);j<=bin(y+radius+16);++j)
                for(int k=bin(x-radius-16);k<=bin(x+radius+16);++k) cells.emplace(j,k);
        }
    }
    bool overlaps(double x0,double y0,double x1,double y1) const {
        if(cells.empty()) return false;
        const int left=bin(x0),right=bin(x1);
        for(int j=bin(y0);j<=bin(y1);++j) {
            auto it=cells.lower_bound({j,left});
            if(it!=cells.end() && it->first==j && it->second<=right) return true;
        }
        return false;
    }
};
// A local solve needs a collar for contacts and curve fitting. Bridge
// profiles are solved on the intact alignment before extracting any runs.
inline constexpr double geometryRadius=750,sharpRadius=1000;
struct Window {
    XY centre;
    double radius;
    bool contains(XY p,double extra=0) const {
        return std::max(std::abs(p.x-centre.x),std::abs(p.y-centre.y))<=radius+extra;
    }
    bool intersectsDisk(XY eye,double reach) const {
        const double dx=std::max(0.,std::abs(eye.x-centre.x)-radius);
        const double dy=std::max(0.,std::abs(eye.y-centre.y)-radius);
        return dx*dx+dy*dy<=reach*reach;
    }
    // Keep a full station beyond each cut and preserve the original frame
    // and source parameter. A way can enter and leave the window many times.
    std::vector<Curve> runs(const Curve& curve,std::optional<Window> disk={}) const {
        std::vector<Curve> result;
        const auto& s=curve.stations;
        const auto inside=[&](size_t i) {
            const auto xy=s[i].position.xy();
            return contains(xy,s[i].halfWidth) && (!disk ||
                std::hypot(xy.x-disk->centre.x,xy.y-disk->centre.y)<=disk->radius+s[i].halfWidth);
        };
        for(size_t i=0;i<s.size();) {
            if(!inside(i)) {++i;continue;}
            const auto first=i?i-1:0;
            size_t end=i+1;
            do {
                if(inside(i)) end=std::min(s.size(),i+2);
                ++i;
            } while(i<s.size() && i<=end);
            if(end-first<2) continue;
            auto& out=result.emplace_back(curve.source,std::vector<Station>{s.begin()+first,s.begin()+end},
                                           curve.closed && first==0 && end==s.size(),curve.bankLimit,curve.sourceOffset+s[first].distance);
            for(auto& p:out.stations) p.distance-=s[first].distance;
        }
        return result;
    }
};
}

} // namespace SimulatorSandbox
