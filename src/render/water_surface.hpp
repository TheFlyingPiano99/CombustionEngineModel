#pragma once
#include "render/terrain_spline.hpp"
#include <functional>
#include <limits>
#include <queue>

namespace terrain {
// A water constraint lives on each shared terrain corner, not in the
// material shader. The solve uses metres on all three axes.
class WaterSurface {
public:
    enum Kind : unsigned char { dry, river, lake, sea };
    static constexpr int wetBonus=4, parent=2, fine=3;
    struct Sample {
        Kind kind=dry;
        int quality=0; // measured wet pixel > bank, fine DEM > fallback
        float z=0;
        bool berth=false;
        // The cell extending to (+x,+y) can be dry even if two of its
        // corners support water on opposite sides of a narrow ridge.
        bool dryQuad=false;
    };
    bool wet(int i) const { return !mask.empty() && mask[i]!=dry; }
    float height(int i) const { return levels[i].value; }
    float target(int i) const { return levels[i].goal; }
    bool moving() const { return pending; }
    void clear() { levels.clear(); mask.clear(); pending=false; }
    bool advance(float seconds) {
        if(!pending || seconds==0) return false;
        pending=false;
        for(auto& h:levels) pending|=h.advance(seconds);
        return true;
    }

    // One connected solve across tile boundaries. The same quadrilateral
    // may contain both bank and water; constrain all four of its corners.
    void solve(const std::vector<Sample>& data,const std::vector<float>& axis,
               float seaLevel,float berthLevel,int shiftX,int shiftY,bool realtime) {
        const int n=int(axis.size()),count=n*n;
        if(std::ranges::none_of(data,[](const Sample& p){return p.kind!=dry;})) {
            clear();
            return;
        }
        const bool overlap=realtime && int(mask.size())==count;
        // Only the inner grid has invariant world spacing. Never reuse
        // a distant river station from a different bend after a shift.
        const auto oldAt=[&](int i) {
            const int x=i%n+shiftX,y=i/n+shiftY;
            const int radius=std::min(n/2,Spline::half);
            if(!overlap || x<0 || y<0 || x>=n || y>=n ||
               std::max({std::abs(i%n-n/2),std::abs(i/n-n/2),
                                     std::abs(x-n/2),std::abs(y-n/2)})>radius) return -1;
            return wet(y*n+x) ? y*n+x : -1;
        };
        std::vector<ElevationBlend> next(count);
        std::vector<Kind> seen(count,dry);
        std::vector<int> group;
        std::vector<float> samples,parentSamples,station;
        pending=false;
        // A change of map class isn't a dam. Solve a connected shoreline
        // once, including river mouths and changes of map resolution.
        for(int seed=0;seed<count;++seed) {
            if(data[seed].kind==dry || seen[seed]!=dry) continue;
            group.clear();
            group.push_back(seed);
            seen[seed]=data[seed].kind;
            int quality=-1;
            samples.clear();
            parentSamples.clear();
            bool dock=false,ocean=false,channel=false;
            int previous=-1,reference=-1;
            float closest=std::numeric_limits<float>::max();
            for(size_t j=0;j<group.size();++j) {
                const int i=group[j],x=i%n,y=i/n;
                neighbors(i,n,data,[&](int k){
                    if(seen[k]==dry) {
                        seen[k]=data[k].kind;
                        group.push_back(k);
                    }
                });
                dock|=data[i].berth;
                ocean|=data[i].kind==sea;
                channel|=data[i].kind==river;
                if(data[i].quality>quality) {
                    samples.clear();
                    quality=data[i].quality;
                }
                if(data[i].quality==quality) samples.push_back(data[i].z);
                if(data[i].quality==wetBonus+parent) parentSamples.push_back(data[i].z);
                if(const int old=oldAt(i); old>=0) {
                    const float distance=std::abs(axis[x])+std::abs(axis[y]);
                    if(distance<closest) { previous=old; reference=i; closest=distance; }
                }
            }
            float level=ocean ? seaLevel : dock ? berthLevel : median(samples);
            // Fine vertices are much denser near the player. A sliver of
            // high bank there mustn't lift a whole lake above its other
            // shores. Compare independent medians, not individual minima
            // or the coarse horizon, which may contain seabed estimates.
            if(!ocean && !dock && quality==wetBonus+fine && parentSamples.size()>=8)
                level=std::min(level,median(parentSamples));
            if(channel && group.size()>1) {
                profile(group,axis,data,station,next,level,ocean,quality);
            } else {
                for(int i:group) next[i].goal=level;
            }
            // Blend one vertical offset, not independent stations. Otherwise
            // a new tile or the end of the overlap can introduce a cliff
            // even when both the old and new profiles are perfectly flat.
            ElevationBlend blend;
            if(previous>=0) {
                blend=levels[previous];
                blend.target(next[reference].goal,true);
            }
            for(int i:group) {
                auto& h=next[i];
                h.start=h.goal+(blend.start-blend.goal);
                h.value=h.goal+(blend.value-blend.goal);
                h.phase=blend.phase;
            }
            pending|=blend.phase<1;
        }
        levels.swap(next);
        mask.swap(seen);
    }
private:
    bool pending=false;
    std::vector<Kind> mask;
    std::vector<ElevationBlend> levels;
    template<class F> static void neighbors(int i,int n,const std::vector<Sample>& data,F visit) {
        const int u=i%n,v=i/n;
        for(int y=std::max(0,v-1);y<=std::min(n-1,v+1);++y)
            for(int x=std::max(0,u-1);x<=std::min(n-1,u+1);++x) {
                if(y*n+x==i || data[y*n+x].kind==dry) continue;
                // Diagonals share one quad, edges share up to two.
                const int a=std::min(x,u),b=std::min(y,v),k=b*n+a;
                if((a<n-1 && b<n-1 && !data[k].dryQuad) ||
                   (x==u && a>0 && !data[k-1].dryQuad) ||
                   (y==v && b>0 && !data[k-n].dryQuad)) visit(y*n+x);
            }
    }
    static float median(std::vector<float>& v) {
        auto middle=v.begin()+v.size()/2;
        std::nth_element(v.begin(),middle,v.end());
        return *middle;
    }

    // For bends, measure distance THROUGH the channel rather than across
    // the land inside a meander. Subtract distances from the two ends to
    // cancel the lateral distance from a bank to the main flow.
    static void stations(const std::vector<int>& group,const std::vector<float>& axis,
                         const std::vector<Sample>& data,std::vector<float>& s,bool ocean) {
        const int n=int(axis.size());
        s.resize(n*n);
        // Straight reaches: project onto the centre axis. Opposite
        // banks then use exactly the same longitudinal station.
        double x=0,y=0;
        for(int i:group) { x+=axis[i%n]; y+=axis[i/n]; }
        x/=group.size(); y/=group.size();
        double xx=0,xy=0,yy=0;
        for(int i:group) {
            double u=axis[i%n]-x,v=axis[i/n]-y;
            xx+=u*u; xy+=u*v; yy+=v*v;
        }
        if(!ocean && std::hypot(xx-yy,2*xy)>.92*(xx+yy) &&
           std::ranges::all_of(group,[&](int i){return data[i].kind==river && !data[i].berth;})) {
            const double angle=.5*std::atan2(2*xy,xx-yy);
            const double c=std::cos(angle),t=std::sin(angle);
            float first=std::numeric_limits<float>::max();
            for(int i:group) {
                s[i]=float(c*axis[i%n]+t*axis[i/n]);
                first=std::min(first,s[i]);
            }
            for(int i:group) s[i]-=first;
            return;
        }
        auto distance=[&](int start) {
            for(int i:group) s[i]=std::numeric_limits<float>::infinity();
            using Item=std::pair<float,int>;
            std::priority_queue<Item,std::vector<Item>,std::greater<>> queue;
            if(ocean) {
                // All mouths are at sea level, even when separate pieces
                // of coastline are connected only via inland channels.
                for(int i:group) if(data[i].kind==sea) {
                    s[i]=0;
                    bool mouth=false;
                    neighbors(i,n,data,[&](int j){mouth|=data[j].kind!=sea;});
                    if(mouth) queue.emplace(0.f,i);
                }
            } else {
                s[start]=0;
                queue.emplace(0.f,start);
            }
            int last=start;
            while(!queue.empty()) {
                auto [d,i]=queue.top();
                queue.pop();
                if(d>s[i]) continue;
                last=i;
                neighbors(i,n,data,[&](int j) {
                    if(s[j]<=d) return;
                    // Collapse each standing body and its mouths to one
                    // station. No fitted grade can ever tilt that body.
                    const bool flow=data[i].kind==river && data[j].kind==river &&
                                    !(data[i].berth && data[j].berth);
                    const float t=flow ? d+std::hypot(axis[i%n]-axis[j%n],axis[i/n]-axis[j/n]) : d;
                    if(t<s[j]) { s[j]=t; queue.emplace(t,j); }
                });
            }
            return last;
        };
        const int a=distance(group.front());
        if(ocean) return;
        const int b=distance(a);
        float length=s[b];
        std::vector<float> forward;
        forward.reserve(group.size());
        for(int i:group) forward.push_back(s[i]);
        distance(b);
        for(size_t j=0;j<group.size();++j) {
            const int i=group[j];
            s[i]=std::clamp(.5f*(length+forward[j]-s[i]),0.f,length);
        }
    }

    static void profile(const std::vector<int>& group,const std::vector<float>& axis,
                        const std::vector<Sample>& data,std::vector<float>& s,
                        std::vector<ElevationBlend>& result,float level,bool ocean,int quality) {
        stations(group,axis,data,s,ocean);
        // Fit a single gentle grade over channel distance. Give every
        // reach one vote regardless of mesh density. Never use a padded
        // bank to infer a slope when an actual wet survey is available.
        struct Section {
            int rank=-1;
            float distance=0;
            std::vector<float> z;
        };
        std::vector<Section> sections;
        int anchor=-1;
        for(int i:group) {
            const auto& p=data[i];
            if(ocean ? p.kind==sea : p.berth) anchor=i;
            if(p.quality==0 || (quality>wetBonus && p.quality<=wetBonus)) continue;
            const size_t j=size_t(s[i]/120.f);
            if(j>=sections.size()) sections.resize(j+1);
            auto& bin=sections[j];
            if(p.quality<bin.rank) continue;
            if(p.quality>bin.rank) {
                bin.rank=p.quality;
                bin.distance=0;
                bin.z.clear();
            }
            bin.distance+=s[i];
            bin.z.push_back(p.z);
        }
        struct Point { float d,z; };
        std::vector<Point> line;
        for(auto& bin:sections) if(!bin.z.empty())
            line.push_back({bin.distance/bin.z.size(),median(bin.z)});

        // Long, overlapping baselines reject isolated DEM spikes, including
        // bad endpoints. A short reach has too little evidence for a grade.
        float grade=0;
        if(line.size()>=4) {
            std::vector<float> slopes;
            const size_t span=line.size()/2;
            for(size_t j=span;j<line.size();++j) {
                const auto a=line[j-span],b=line[j];
                if(b.d-a.d>=200.f) slopes.push_back((b.z-a.z)/(b.d-a.d));
            }
            if(slopes.size()>=3) {
                constexpr float maxGrade=.005f; // 5 m/km, even on a steep bank DEM
                grade=std::clamp(median(slopes),ocean ? 0.f : -maxGrade,maxGrade);
            }
        }
        if(anchor>=0) {
            level-=grade*s[anchor];
        } else if(grade!=0) {
            std::vector<float> offsets;
            for(auto p:line) offsets.push_back(p.z-grade*p.d);
            level=median(offsets);
            // Prefer a consistent receiving lake over the fitted intercept,
            // but never pin separate noisy contacts to contradictory levels.
            offsets.clear();
            for(int i:group) if(data[i].kind==lake && data[i].quality==quality) {
                const float offset=data[i].z-grade*s[i];
                if(std::abs(offset-level)<1.f) offsets.push_back(offset);
            }
            if(!offsets.empty()) level=median(offsets);
        }
        for(int i:group) result[i].goal=level+grade*s[i];
    }
};
}
