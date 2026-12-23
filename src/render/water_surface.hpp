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
        const auto oldAt=[&](int i,Kind kind) {
            const int x=i%n+shiftX,y=i/n+shiftY;
            const int radius=std::min(n/2,Spline::half);
            if(!overlap || x<0 || y<0 || x>=n || y>=n ||
               std::max({std::abs(i%n-n/2),std::abs(i/n-n/2),
                                     std::abs(x-n/2),std::abs(y-n/2)})>radius) return -1;
            return mask[y*n+x]==kind ? y*n+x : -1;
        };
        std::vector<ElevationBlend> next(count);
        std::vector<Kind> seen(count,dry);
        std::vector<int> group;
        std::vector<float> samples,parentSamples,station;
        pending=false;
        // Solve standing water first so mouths can use its exact datum.
        for(Kind kind:{sea,lake,river}) for(int seed=0;seed<count;++seed) {
            if(data[seed].kind!=kind || seen[seed]!=dry) continue;
            group.clear();
            group.push_back(seed);
            seen[seed]=kind;
            int quality=-1;
            samples.clear();
            parentSamples.clear();
            bool dock=false;
            int previous=-1;
            float closest=std::numeric_limits<float>::max();
            for(size_t j=0;j<group.size();++j) {
                const int i=group[j],x=i%n,y=i/n;
                neighbors(i,n,[&](int k){
                    if(seen[k]==dry && data[k].kind==kind) {
                        seen[k]=kind;
                        group.push_back(k);
                    }
                });
                dock|=data[i].berth;
                if(data[i].quality>quality) {
                    samples.clear();
                    quality=data[i].quality;
                }
                if(data[i].quality==quality) samples.push_back(data[i].z);
                if(kind==lake && data[i].quality==wetBonus+parent) parentSamples.push_back(data[i].z);
                if(const int old=oldAt(i,kind); old>=0) {
                    const float distance=std::abs(axis[x])+std::abs(axis[y]);
                    if(distance<closest) { previous=old; closest=distance; }
                }
            }
            float level=kind==sea ? seaLevel : dock ? berthLevel : median(samples);
            // Fine vertices are much denser near the player. A sliver of
            // high bank there mustn't lift a whole lake above its other
            // shores. Compare independent medians, not individual minima
            // or the coarse horizon, which may contain seabed estimates.
            if(kind==lake && !dock && quality==wetBonus+fine && parentSamples.size()>=8)
                level=std::min(level,median(parentSamples));
            if(kind==river && group.size()>1) {
                profile(group,axis,data,station,next,berthLevel);
            } else {
                for(int i:group) next[i].goal=level;
            }
            // A whole lake shares one clock, including newly visible banks.
            // Retain river station histories on the fixed near-field lattice.
            for(int i:group) {
                const int old=kind==river ? oldAt(i,kind) : previous;
                const float goal=next[i].goal;
                if(old>=0) next[i]=levels[old];
                next[i].target(goal,old>=0);
                pending|=next[i].phase<1;
            }
        }
        levels.swap(next);
        mask.swap(seen);
    }
private:
    bool pending=false;
    std::vector<Kind> mask;
    std::vector<ElevationBlend> levels;
    template<class F> static void neighbors(int i,int n,F visit) {
        for(int y=std::max(0,i/n-1);y<=std::min(n-1,i/n+1);++y)
            for(int x=std::max(0,i%n-1);x<=std::min(n-1,i%n+1);++x)
                if(y*n+x!=i) visit(y*n+x);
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
                         const std::vector<Sample>& data,std::vector<float>& s) {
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
        if(std::hypot(xx-yy,2*xy)>.92*(xx+yy)) {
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
            s[start]=0;
            queue.emplace(0.f,start);
            int last=start;
            while(!queue.empty()) {
                auto [d,i]=queue.top();
                queue.pop();
                if(d>s[i]) continue;
                last=i;
                neighbors(i,n,[&](int j) {
                    if(data[j].kind!=river || s[j]<=d) return;
                    const float t=d+std::hypot(axis[i%n]-axis[j%n],axis[i/n]-axis[j/n]);
                    if(t<s[j]) { s[j]=t; queue.emplace(t,j); }
                });
            }
            return last;
        };
        const int a=distance(group.front()),b=distance(a);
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
                        std::vector<ElevationBlend>& result,float berthLevel) {
        stations(group,axis,data,s);
        const int n=int(axis.size());
        struct Section {
            int quality=-1;
            std::vector<float> z;
            float distance=0;
            void add(float d,float height,int rank) {
                if(rank<quality) return;
                if(rank>quality) { z.clear(); distance=0; quality=rank; }
                distance+=d;
                z.push_back(height);
            }
        };
        // Aggregate across the channel and along short reaches. Ignore
        // high banks when wet DEM samples are available in the reach.
        std::vector<Section> sections;
        for(int i:group) {
            const size_t j=size_t(s[i]/120.f);
            if(j>=sections.size()) sections.resize(j+1);
            auto& bin=sections[j];
            bin.add(s[i],data[i].z,data[i].quality);
            if(data[i].berth) bin.add(s[i],berthLevel,101);
            neighbors(i,n,[&](int k){
                if(data[k].kind==lake || data[k].kind==sea)
                    bin.add(s[i],result[k].goal,100);
            });
        }
        struct Point { float d,z; bool fixed; };
        std::vector<Point> line;
        for(auto& bin:sections) if(!bin.z.empty())
            line.push_back({bin.distance/bin.z.size(),median(bin.z),bin.quality>=100});
        // Pool adjacent uphill reversals rather than fitting a sawtooth
        // through individual DEM pixels. Preserve dock and mouth levels.
        const float sign=line.back().z>=line.front().z ? 1.f : -1.f;
        struct Pool { float sum,weight; int count; };
        std::vector<Pool> pools;
        int anchor=0;
        for(int j=0;j<int(line.size());++j) {
            const float weight=line[j].fixed ? 1e6f : 1.f;
            if(line[j].fixed) anchor=j;
            Pool p{line[j].z*weight,weight,1};
            while(!pools.empty() && sign*(pools.back().sum/pools.back().weight-p.sum/p.weight)>0) {
                const auto q=pools.back();
                pools.pop_back();
                p={q.sum+p.sum,q.weight+p.weight,q.count+p.count};
            }
            pools.push_back(p);
        }
        int j=0;
        for(auto p:pools) for(int k=0;k<p.count;++k,++j)
            if(!line[j].fixed) line[j].z=p.sum/p.weight;
        // Limit spurious falls between noisy sections. Work outwards
        // from the fixed level, never changing that reference.
        for(int step:{-1,1}) for(int k=anchor+step;k>=0 && k<int(line.size());k+=step) {
            const auto& prev=line[k-step];
            const float limit=.015f*std::abs(line[k].d-prev.d);
            if(!line[k].fixed) line[k].z=std::clamp(line[k].z,prev.z-limit,prev.z+limit);
        }
        for(int i:group) {
            auto hi=std::lower_bound(line.begin(),line.end(),s[i],[](Point p,float d){return p.d<d;});
            float h;
            if(hi==line.begin()) h=hi->z;
            else if(hi==line.end()) h=line.back().z;
            else {
                const auto& lo=hi[-1];
                h=std::lerp(lo.z,hi->z,(s[i]-lo.d)/(hi->d-lo.d));
            }
            result[i].goal=h;
        }
    }
};
}
