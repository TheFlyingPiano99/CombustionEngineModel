#pragma once
#include "render/terrain_spline.hpp"
#include <functional>
#include <limits>
#include <queue>
#include <tuple>

namespace SimulatorSandbox {

namespace terrain {
// A water constraint lives on each shared terrain corner, not in the
// material shader. The solve uses metres on all three axes.
class WaterSurface {
public:
    enum Kind : unsigned char { dry, stream, river, lake, sea };
    static constexpr int wetBonus=4, parent=2, fine=3;
    struct Sample {
        Kind kind=dry;
        int quality=0; // measured wet pixel > bank, fine DEM > fallback
        float z=0;
        bool berth=false;
        // The cell extending to (+x,+y) can be dry even if two of its
        // corners support water on opposite sides of a narrow ridge.
        bool dryQuad=false;
        // Absolute lake surface in metres above sea level.
        float level_m=std::numeric_limits<float>::quiet_NaN();
        bool edgeOnly=false; // no resolved interior at this point
    };
    bool wet(int i) const { return !mask.empty() && mask[i]!=dry; }
    Kind kind(int i) const { return mask.empty() ? dry : mask[i]; }
    bool active() const { return !mask.empty(); }
    float height(int i) const { return levels[i].value; }
    bool spills(int i) const { return !mask.empty() && overbank[i]; }
    bool moving() const { return pending; }
    // Immutable reference for chart depths. Inland DEMs measure the
    // undisturbed channel, not the current (possibly tidal) surface.
    float soundingDatum(int i) const { return datum[i]; }
    // Only the approach to a lower receiving basin gets a channel cut.
    // These are static metres below the DEM, never animated water levels.
    float mouthCut(int i) const { return cuts.empty() ? 0.f : cuts[i]; }
    // The channel's datum and the bank's DEM are independent candidates
    // for the join. Keep the final, untided channel profile, not the
    // animated elevation of the water above it. Retain deeper hollows.
    bool hasMouths() const { return !mouthGrades.empty(); }
    float bedGrade(int i,float local) const {
        if(!hasMouths() || cuts[i]<=0 || !std::isfinite(mouthGrades[i])) return local;
        return std::lerp(local,mouthGrades[i],ElevationBlend::ease(std::min(1.f,cuts[i]/.5f)));
    }
    void clear() {
        levels.clear(); mask.clear(); datum.clear(); cuts.clear(); mouthGrades.clear();
        overbank.clear(); anchor.clear(); pending=false;
    }
    bool advance(float seconds) {
        if(!pending || seconds==0) return false;
        pending=false;
        for(auto& h:levels) pending|=h.advance(seconds);
        return true;
    }

    // The survey mask supplies seeds, not a retaining wall. Project a
    // level only onto connected low ground. A one-corner halo on the high
    // side lets the actual terrain triangles cut the water at the shoreline.
    // Neither elevations nor the original polygon/soundings are edited.
    template<class Passable>
    void spill(const std::vector<Kind>& core,const std::vector<Sample>& data,
               const std::vector<float>& ground,int n,float units,Passable passable) {
        if(!active()) return;
        const int count=n*n;
        std::vector<int> queue;
        const auto adjacent=[&](int i,auto visit) {
            if(i%n>0) visit(i-1);
            if(i%n<n-1) visit(i+1);
            if(i>=n) visit(i-n);
            if(i<count-n) visit(i+n);
        };
        const auto below=[&](int j,float level) {
            // A flattened apron or road cut is not evidence that the
            // original bank has been overtopped.
            return core[j]==dry && data[j].quality>=parent && data[j].z<level && ground[j]<level*units;
        };
        for(int i=0;i<count;++i) if(overbank[i] && core[i]>=river) {
            bool shore=false;
            adjacent(i,[&](int j) { shore|=below(j,levels[i].goal); });
            if(shore) queue.push_back(i);
        }
        // Only a successful wet path may turn on the overbank shader.
        std::fill(overbank.begin(),overbank.end(),false);
        for(size_t k=0;k<queue.size();++k) {
            const int i=queue[k];
            adjacent(i,[&](int j) {
                if(overbank[j] || !below(j,levels[i].goal) || !passable(i,j,levels[i].goal)) return;
                mask[j]=mask[i];
                levels[j]=levels[i];
                overbank[i]=overbank[j]=true;
                queue.push_back(j);
            });
        }
        for(int i:queue) if(core[i]==dry) {
            const int x=i%n,y=i/n;
            for(int b=std::max(0,y-1);b<=std::min(n-1,y+1);++b)
                for(int a=std::max(0,x-1);a<=std::min(n-1,x+1);++a) {
                    const int j=b*n+a;
                    if(core[j]!=dry || wet(j) || data[j].quality<parent || ground[j]<levels[i].goal*units) continue;
                    mask[j]=mask[i];
                    levels[j]=levels[i];
                }
        }
    }

    // One connected solve across tile boundaries. The same quadrilateral
    // may contain both bank and water; constrain all four of its corners.
    void solve(const std::vector<Sample>& data,const std::vector<float>& axis,
               float seaLevel,float berthLevel,int shiftX,int shiftY,bool realtime,
               std::vector<float>* tint=nullptr) {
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
            return anchor[y*n+x] && mask[y*n+x]==data[i].kind ? y*n+x : -1;
        };
        std::vector<ElevationBlend> next(count);
        std::vector<Kind> seen(count,dry);
        std::vector<int> group,unresolved;
        overbank.assign(count,false);
        cuts.clear();
        // Keep the basin's terrain reference separate from the water survey.
        // A high or low reading must not excavate (or fill) the approach.
        std::vector<float> grade(count);
        datum.resize(count);
        for(int i=0;i<count;++i) datum[i]=data[i].kind==sea ? seaLevel : data[i].z;
        std::vector<float> surveys,banks;
        std::vector<float> samples,parentSamples,station;
        pending=false;
        // A tributary is not a continuation of a lake or sea. Never fit a
        // channel through an unrelated basin, even at a shared map vertex.
        for(int seed=0;seed<count;++seed) {
            if(data[seed].kind==dry || seen[seed]!=dry) continue;
            if(data[seed].kind==stream) continue; // Only the mouth gets a plane.
            group.clear();
            surveys.clear();
            banks.clear();
            const auto kind=data[seed].kind;
            const bool ocean=kind==sea,channel=kind==river;
            group.push_back(seed);
            seen[seed]=data[seed].kind;
            int quality=-1;
            samples.clear();
            parentSamples.clear();
            bool dock=false,interior=false;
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
                interior|=!data[i].edgeOnly;
                if(kind==lake) {
                    if(!data[i].edgeOnly && std::isfinite(data[i].level_m)) surveys.push_back(data[i].level_m);
                    // Use real dry DEM neighbours only as a sanity check,
                    // never as the datum for a valid absolute survey.
                    for(int j:{i-n,i-1,i+1,i+n}) if(j>=0 && j<count &&
                       std::abs(j%n-x)<=1 && data[j].kind==dry && data[j].quality>=parent)
                        banks.push_back(data[j].z);
                }
                if(data[i].edgeOnly && !ocean) continue;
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
            // No reliable interior: leave tiny streams on their native grade.
            if(!interior && !ocean) {
                unresolved.insert(unresolved.end(),group.begin(),group.end());
                continue;
            }
            float level=ocean ? seaLevel : median(samples);
            if(kind==lake && quality==wetBonus+fine && parentSamples.size()>=8)
                level=std::min(level,median(parentSamples));
            // The workshop floor is a land datum, never a river gauge.
            if(dock && !ocean && quality<=wetBonus) level=berthLevel;
            const float basinGrade=level;
            bool pinned=ocean;
            if(!surveys.empty()) {
                const float survey=seaLevel+median(surveys);
                // Reject gross mismatches between the coarse polygon and
                // the local basin. A single high embankment is not evidence.
                if(banks.size()<8 || survey<=median(banks)+1.5f) {
                    level=survey;
                    pinned=true;
                }
            }
            if(channel && group.size()>1) {
                profile(group,axis,data,station,next,level,quality);
                samples.clear();
                for(int i:group) if(!data[i].edgeOnly && data[i].quality==quality)
                    samples.push_back(std::abs(data[i].z-next[i].goal));
                if(median(samples)>Spline::spacing_m) {
                    unresolved.insert(unresolved.end(),group.begin(),group.end());
                    continue;
                }
            } else {
                for(int i:group) next[i].goal=level;
            }
            // Blend one vertical offset, not independent stations. Otherwise
            // a new tile or the end of the overlap can introduce a cliff
            // even when both the old and new profiles are perfectly flat.
            ElevationBlend blend;
            if(previous>=0 && !pinned) {
                blend=levels[previous];
                blend.target(next[reference].goal,true);
            }
            for(int i:group) {
                // Provisional levels (e.g. a missing DEM at the quay)
                // cannot flood the neighbourhood. Only measured broad water
                // can supply a bank crossing; padding is not a source.
                overbank[i]=(pinned || (channel && quality>=wetBonus+parent)) && data[i].quality>=wetBonus;
                grade[i]=channel ? next[i].goal : basinGrade;
                auto& h=next[i];
                h.start=h.goal+(blend.start-blend.goal);
                h.value=h.goal+(blend.value-blend.goal);
                h.phase=blend.phase;
            }
            pending|=blend.phase<1;
        }
        for(int i:unresolved) seen[i]=dry;
        anchor.resize(count);
        for(int i=0;i<count;++i) anchor[i]=seen[i]!=dry && !data[i].edgeOnly;
        joinMouths(data,axis,seen,next,grade,tint);
        mouthGrades.clear();
        if(!cuts.empty()) {
            // Dry shoulders are graded by mouthCut alone. A later flood
            // can wet them, but must never turn them into channel bottom.
            for(int i=0;i<count;++i) if(seen[i]==dry) grade[i]=std::numeric_limits<float>::infinity();
            mouthGrades=std::move(grade);
        }
        if(std::ranges::all_of(seen,[](Kind k){return k==dry;})) { clear(); return; }
        levels.swap(next);
        mask.swap(seen);
    }
private:
    bool pending=false;
    std::vector<Kind> mask;
    std::vector<ElevationBlend> levels;
    std::vector<float> datum,cuts,mouthGrades;
    std::vector<bool> overbank,anchor;

    template<class F> static void neighbors(int i,int n,const std::vector<Sample>& data,F visit,bool across=false) {
        const int u=i%n,v=i/n;
        for(int y=std::max(0,v-1);y<=std::min(n-1,v+1);++y)
            for(int x=std::max(0,u-1);x<=std::min(n-1,u+1);++x) {
                if(y*n+x==i || (!across && data[y*n+x].kind!=data[i].kind)) continue;
                // Diagonals share one quad, edges share up to two.
                const int a=std::min(x,u),b=std::min(y,v),k=b*n+a;
                if((a<n-1 && b<n-1 && !data[k].dryQuad) ||
                   (x==u && a>0 && !data[k-1].dryQuad) ||
                   (y==v && b>0 && !data[k-n].dryQuad)) visit(y*n+x);
            }
    }
    // Join in downstream-first order. Distance is measured on the wet
    // graph, never across a peninsula. The receiving surface stays fixed;
    // a cubic ramp has zero slope at the mouth and at the upstream end.
    void joinMouths(const std::vector<Sample>& data,const std::vector<float>& axis,
                           std::vector<Kind>& seen,std::vector<ElevationBlend>& h,
                           std::vector<float>& grade,std::vector<float>* tint) {
        const int n=int(axis.size()),count=n*n;
        // Keep the nearest two *different* receiving elevations. On a
        // short reach between two basins, choosing only the nearest one
        // would move the entire step to the midpoint of the channel.
        struct Reach { float distance=0; int source=-1; };
        struct Pair { Reach a,b; };
        std::vector<Pair> reach;
        using Item=std::tuple<float,int,int>;
        std::priority_queue<Item,std::vector<Item>,std::greater<>> queue;
        std::vector<int> affected;
        for(Kind kind:{lake,river,stream}) {
            const float length=kind==stream ? 120.f : kind==river ? 600.f : 1200.f;
            const auto eligible=[&](int i) {
                return kind==stream ? data[i].kind==stream : seen[i]==kind;
            };
            for(int i=0;i<count;++i) if(eligible(i)) {
                neighbors(i,n,data,[&](int j) {
                    if(seen[j]<=kind || (data[i].edgeOnly && data[j].edgeOnly)) return;
                    // Do not turn a bad polygon (e.g. a lake on a hillside
                    // beside a river) into a ramp up the side of the valley.
                    const float local=kind==stream ? data[i].z : h[i].goal;
                    if(std::abs(local-h[j].goal)>12) return;
                    queue.emplace(0.f,i,j);
                },true);
            }
            if(queue.empty()) continue;
            reach.assign(count,{});
            while(!queue.empty()) {
                const auto [d,i,source]=queue.top();
                queue.pop();
                auto& [a,b]=reach[i];
                if(a.source<0) {
                    a={d,source};
                    affected.push_back(i);
                } else {
                    if(b.source>=0 || std::abs(h[a.source].goal-h[source].goal)<.05f) continue;
                    b={d,source};
                }
                neighbors(i,n,data,[&](int j) {
                    if(!eligible(j) || reach[j].b.source>=0) return;
                    const float t=d+std::hypot(axis[i%n]-axis[j%n],axis[i/n]-axis[j/n]);
                    if(t<length) queue.emplace(t,j,source);
                });
            }
            for(int i:affected) {
                const auto [a,b]=reach[i];
                if(kind==stream) {
                    seen[i]=stream;
                    h[i].target(data[i].z,false);
                    grade[i]=data[i].z;
                }
                const float t=ElevationBlend::ease(a.distance/length);
                const float u=b.source<0 ? 1.f : ElevationBlend::ease(b.distance/length);
                const float w=u==0 ? .5f : (1-u)*t/(t+u-t*u);
                const auto mix=[&](auto sample) {
                    const float first=std::lerp(sample(a.source),sample(i),t);
                    return b.source<0 ? first : std::lerp(first,sample(b.source),w);
                };
                // Use exactly the water's wet-path distances and two-mouth
                // weights, but apply them to the *unflooded* river profile.
                // Preserve genuine depressions and the receiving basin.
                const float upstream=grade[i];
                grade[i]=mix([&](int k){return grade[k];});
                if(kind!=lake && grade[i]<upstream) {
                    if(cuts.empty()) cuts.resize(count);
                    const float excess=data[i].quality>=wetBonus && !data[i].edgeOnly ?
                        std::max(0.f,data[i].z-upstream) : 0.f;
                    cuts[i]=upstream-grade[i]+excess*(1-t*(1-w));
                    // A mixed quad can put its downstream edge on a high
                    // DEM bank, even though its channel runs into the lake.
                    // Match that shared edge too, not the basin interior.
                    if(a.distance==0) neighbors(i,n,data,[&](int j) {
                        if(seen[j]<=kind || (!data[j].edgeOnly && data[j].quality>=wetBonus)) return;
                        const float lip=data[j].z-grade[j];
                        if(lip>0 && lip<=12) cuts[j]=std::max(cuts[j],lip);
                    },true);
                }
                if(tint) (*tint)[i]=mix([&](int k){return (*tint)[k];});
                if(t==0 && w==0) h[i]=h[a.source];
                else {
                    const float start=mix([&](int k){return h[k].value;});
                    const float goal=mix([&](int k){return h[k].goal;});
                    h[i]={start,goal,start,start==goal ? 1.f : 0.f};
                }
                // A blended mouth cannot anchor a later, unrelated tile
                // refresh: doing so would shift the whole upstream grade.
                anchor[i]=false;
            }
            // Neighbouring mouth samples may have different soundings.
            // Filter only the optical depth; never smooth chart contacts.
            if(tint && !affected.empty()) {
                std::vector<float> filtered(affected.size());
                for(int pass=0;pass<6;++pass) {
                    for(size_t k=0;k<affected.size();++k) {
                        const int i=affected[k];
                        float sum=(*tint)[i]*4,weight=4;
                        neighbors(i,n,data,[&](int j) {
                            if(seen[j]!=dry && (*tint)[j]>0) { sum+=(*tint)[j]; ++weight; }
                        },true);
                        filtered[k]=sum/weight;
                    }
                    for(size_t k=0;k<affected.size();++k) (*tint)[affected[k]]=filtered[k];
                }
            }
            affected.clear();
        }
        if(cuts.empty()) return;
        // Feather the channel cross-section onto the adjacent dry shoulder.
        // Never propagate through another wet cell or across distant LODs.
        constexpr float width=30.f;
        for(int i=0;i<count;++i) {
            if(cuts[i]<=0 || data[i].kind==dry) continue;
            const int x=i%n,y=i/n;
            for(int b=std::max(0,y-2);b<=std::min(n-1,y+2);++b)
                for(int a=std::max(0,x-2);a<=std::min(n-1,x+2);++a) {
                    const int j=b*n+a;
                    if(data[j].kind!=dry) continue;
                    const float d=std::hypot(axis[a]-axis[x],axis[b]-axis[y]);
                    if(d>=width) continue;
                    cuts[j]=std::max(cuts[j],cuts[i]*(1-ElevationBlend::ease(d/width)));
                }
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
                neighbors(i,n,data,[&](int j) {
                    if(s[j]<=d) return;
                    const float t=d+std::hypot(axis[i%n]-axis[j%n],axis[i/n]-axis[j/n]);
                    if(t<s[j]) { s[j]=t; queue.emplace(t,j); }
                });
            }
            return last;
        };
        const int a=distance(group.front());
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
                        std::vector<ElevationBlend>& result,float level,int quality) {
        stations(group,axis,data,s);
        // Fit a single gentle grade over channel distance. Give every
        // reach one vote regardless of mesh density. Never use a padded
        // bank to infer a slope when an actual wet survey is available.
        struct Section {
            float distance=0;
            std::vector<float> z;
        };
        std::vector<Section> sections;
        for(int i:group) {
            const auto& p=data[i];
            if(p.edgeOnly) continue;
            if(p.quality==0 || p.quality!=quality) continue;
            const size_t j=size_t(s[i]/120.f);
            if(j>=sections.size()) sections.resize(j+1);
            auto& bin=sections[j];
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
                grade=std::clamp(median(slopes),-maxGrade,maxGrade);
            }
        }
        if(grade!=0) {
            std::vector<float> offsets;
            for(auto p:line) offsets.push_back(p.z-grade*p.d);
            level=median(offsets);
        }
        for(int i:group) result[i].goal=level+grade*s[i];
    }
};
}

} // namespace SimulatorSandbox
