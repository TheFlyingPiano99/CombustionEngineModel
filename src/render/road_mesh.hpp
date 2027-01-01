#pragma once
#include "render/road_plan.hpp"
#include "render/road_grade.hpp"
#include <type_traits>
#include <queue>

namespace SimulatorSandbox {

namespace roads {
inline constexpr float asphalt=-3.625f, dirt=-3.75f, shoulder=-3.875f;

struct Section {
    Vector2 p,forward;
    int level;
    float half,roll=0,along=0;
    float right=0,leftward=0; // projected widths, clipped to the junction sector
    float deck=railway::noDeck,deckBank=0,deckGrade=0;
    float elevation=0;
    Vector2 edge(int sign) const {
        return Vector2Add(p,Vector2Scale(left(forward),sign<0 ? -right : leftward));
    }
};
struct Line {
    std::vector<Section> rings;
    bool soft;
    int start,end;
    float dashStart=0,dashScale=1;
    float speed=0;
    int flow=0;
};
struct Junction {
    Vector2 p;
    struct Arm { int line; bool end; float angle; };
    std::vector<Arm> arms;
    Vector2 axis{},positive{},negative{};
    float divider=0;
    bool fork=false,compact=false;
    Vector4 markings(Vector2 point,float surface) const {
        const auto d=Vector2Subtract(point,p);
        const auto along=dot(d,axis)>=0 ? positive : negative;
        // Negative width flags an interior: no shoulder across a turn.
        return {dot(d,left(along)),dot(d,along),-divider,surface};
    }
};

// On shallow forks a lane can run inside the through carriageway for
// tens of metres. A cap, or just narrowing the first section at the
// junction, leaves two complete roads competing for the same pixels.
// Sweep one widening throat until there is room for both carriageways.
// The small apron at the island nose keeps all three mouths at full width.
inline void shareForks(std::vector<Line>& lines,std::vector<Junction>& joints) {
    using Arm=Junction::Arm;
    const auto at=[&](Arm arm,size_t i) {
        const auto& r=lines[arm.line].rings;
        auto s=r[arm.end ? r.size()-1-i : i];
        if(arm.end) {
            s.forward=Vector2Negate(s.forward);
            s.deckGrade=-s.deckGrade;
            s.deckBank=-s.deckBank;
        }
        return s;
    };
    const auto joint=[&](Arm a)->int& { return a.end ? lines[a.line].end : lines[a.line].start; };
    std::vector<std::vector<Arm>> hubs(joints.size());
    std::vector<Arm> landings;
    std::unordered_multimap<uint64_t,Arm> tips;
    for(int i=0;i<int(lines.size());++i) for(bool end:{false,true}) {
        const Arm a{i,end,0};
        const auto s=at(a,0);
        if(joint(a)>=0) hubs[joint(a)].push_back(a);
        else if(s.deck!=railway::noDeck) landings.push_back(a);
        else tips.emplace(Network::key(Network::cell(s.p.x),Network::cell(s.p.y)),a);
    }
    const auto merge=[&](Arm a,Arm b) {
        if(a.line==b.line || joint(a)!=joint(b) || lines[a.line].soft!=lines[b.line].soft) return false;
        const auto A=at(a,0),B=at(b,0);
        if(dot(A.forward,B.forward)<.90f) return false;
        if(joint(a)<0 && Vector2Distance(A.p,B.p)>.8f*std::min(A.half,B.half)) return false;
        // The mouths are trimmed by their own widths, and the two
        // sample pitches differ. Walk to corresponding cross sections
        // along the local bisector rather than pairing equal indices.
        const int fork=int(joints.size());
        Line throat{{},lines[a.line].soft,joint(a),fork};
        const auto outbound=[&](Arm arm){return (arm.end ? -1 : 1)*lines[arm.line].flow;};
        const int fa=outbound(a),fb=outbound(b);
        throat.flow=fa==fb ? fa : 0;
        throat.speed=std::min(lines[a.line].speed,lines[b.line].speed);
        auto& rings=throat.rings;
        size_t i=0,j=0;
        Vector2 nose{};
        for(;;) {
            if(i+1>=lines[a.line].rings.size() || j+1>=lines[b.line].rings.size()) return false;
            const auto x=at(a,i),y=at(b,j);
            if(dot(x.forward,y.forward)<.84f) return false;
            const auto axis=Vector2Normalize(Vector2Add(x.forward,y.forward));
            const auto delta=Vector2Subtract(y.p,x.p);
            const float lead=dot(delta,axis);
            if(lead>1.1f) { ++i; continue; }
            if(lead< -1.1f) { ++j; continue; }
            const float side=cross(axis,delta);
            const auto mid=Vector2Lerp(x.p,y.p,.5f);
            const auto normal=left(axis);
            if(std::abs(side)>=x.half+y.half+1.f) {
                // Aim the apron fan at the gap between the inside edges,
                // not halfway between two unequal carriageway centres.
                nose=Vector2Add(mid,Vector2Scale(normal,.5f*(side>0 ? 1.f : -1.f)*(x.half-y.half)));
                break;
            }
            // Take the union of both lateral intervals. A narrow branch
            // initially contained in the main road must not pinch it.
            const float lo=std::min(-x.half,side-y.half),hi=std::max(x.half,side+y.half);
            const auto centre=Vector2Add(mid,Vector2Scale(normal,.5f*(lo+hi-side)));
            if(i==0 && A.deck!=railway::noDeck) rings.push_back(A);
            else rings.push_back({centre,axis,0,.5f*(hi-lo)});
            ++i;
            ++j;
        }
        // Leave a few metres for the rounded nose. Ease the initial
        // flare out of the stem so neither outside edge jumps at a fork.
        if(rings.size()<4) return false;
        rings.resize(rings.size()-2);
        auto& start=rings.front();
        if(throat.start>=0 && hubs[throat.start].size()==3) {
            // Meet a straight incoming stem on its tangent. Otherwise
            // the first few metres already carry half the branch angle.
            const auto origin=joints[throat.start].p;
            for(auto arm:hubs[throat.start]) if(arm.line!=a.line && arm.line!=b.line) {
                const auto stem=at(arm,0);
                const auto axis=direction(stem.p,origin);
                if(dot(axis,start.forward)<.98f || std::abs(stem.half-start.half)>.35f*start.half) break;
                start.p=Vector2Add(origin,Vector2Scale(axis,Vector2Distance(start.p,origin)));
                start.forward=axis;
                start.half=stem.half;
            }
        }
        const float run=std::min(3*start.half,Vector2Distance(start.p,rings.back().p));
        if(run<.1f) return false;
        for(size_t k=1;k+1<rings.size();++k) {
            auto& s=rings[k];
            const float d=Vector2Distance(start.p,s.p);
            if(d>=run) break;
            const float t=d/run,f=t*t*(3-2*t);
            s.p=Vector2Lerp(Vector2Add(start.p,Vector2Scale(start.forward,d)),s.p,f);
            s.half=std::lerp(start.half,s.half,f);
        }
        for(size_t k=1;k+1<rings.size();++k)
            rings[k].forward=direction(rings[k-1].p,rings[k+1].p);
        joints.push_back({Vector2Lerp(rings.back().p,nose,.5f),{}});
        joints.back().fork=true;
        for(auto arm:{a,b}) {
            auto& r=lines[arm.line].rings;
            const auto split=arm.line==a.line ? i : j;
            if(arm.end) r.resize(r.size()-split);
            else r.erase(r.begin(),r.begin()+split);
            joint(arm)=fork;
        }
        lines.push_back(std::move(throat));
        return true;
    };
    for(const auto& arms:hubs) if(arms.size()>=3)
        for(size_t i=0;i<arms.size();++i) for(size_t j=i+1;j<arms.size();++j)
            if(merge(arms[i],arms[j])) break;
    // At a tight Y, a branch can turn away within just a few samples.
    // Move the two mouths out to the first clear pair of inner kerbs.
    // Otherwise clipping the very first ring leaves a shoulder slicing
    // through the next ring of the other road. Never eat the next hub.
    for(size_t k=0;k<hubs.size();++k) {
        auto& arms=hubs[k];
        std::erase_if(arms,[&](Arm arm){return joint(arm)!=int(k);});
        if(arms.size()<2) continue;
        const auto origin=joints[k].p;
        for(auto& arm:arms) {
            const auto v=Vector2Subtract(at(arm,0).p,origin);
            arm.angle=std::atan2(v.y,v.x);
        }
        std::ranges::sort(arms,{},&Arm::angle);
        for(size_t n=0;n<arms.size();++n) {
            const auto a=arms[n],b=arms[(n+1)%arms.size()];
            const float gap=b.angle-a.angle+(n+1==arms.size() ? 2*PI : 0);
            if(gap>1.15f || a.line==b.line) continue;
            joints[k].compact=true;
            const auto trim=[&](Arm arm,size_t count) {
                auto& r=lines[arm.line].rings;
                if(arm.end) r.resize(r.size()-count);
                else r.erase(r.begin(),r.begin()+count);
            };
            size_t i=0,j=0;
            for(;;) {
                const auto x=at(a,i),y=at(b,j);
                const auto u=Vector2Subtract(x.p,origin),v=Vector2Subtract(y.p,origin);
                const auto axis=Vector2Normalize(Vector2Add(Vector2Normalize(u),Vector2Normalize(v)));
                const float run=dot(axis,u),other=dot(axis,v);
                if(std::max(run,other)>3*(x.half+y.half) ||
                   dot(axis,x.forward)<.45f || dot(axis,y.forward)<.45f) break;
                const float room=cross(axis,Vector2Subtract(y.p,x.p))-
                                 x.half*dot(axis,x.forward)-y.half*dot(axis,y.forward);
                if(room>=.85f) break;
                const bool stepA=i+2<lines[a.line].rings.size() && run<=other+1.f;
                const bool stepB=j+2<lines[b.line].rings.size() && other<=run+1.f;
                if(!stepA && !stepB) break;
                i+=stepA;
                j+=stepB;
            }
            trim(a,i);
            trim(b,j);
        }
    }
    // A ramp can consume the mapped split itself. In that case the
    // other outgoing lane is a loose tip in the very same end plane.
    for(auto a:landings) {
        const auto s=at(a,0);
        bool done=false;
        for(int y=Network::cell(s.p.y-s.half);!done && y<=Network::cell(s.p.y+s.half);++y)
            for(int x=Network::cell(s.p.x-s.half);!done && x<=Network::cell(s.p.x+s.half);++x) {
                auto [it,stop]=tips.equal_range(Network::key(x,y));
                for(;it!=stop;++it) {
                    const auto b=it->second;
                    if(std::abs(dot(s.forward,Vector2Subtract(at(b,0).p,s.p)))>.5f) continue;
                    if(merge(a,b)) { done=true; break; }
                }
            }
    }
}

template<class Vertex>
struct Mesh {
    Vector4 patch{}; // centre and slant radius, in scene units, shared with the paint pass
    std::vector<Line> lines;
    std::vector<Junction> joints;
    std::vector<bridge_layout::Strip> roadDecks; // excludes railway-only spans
    int levels=0;
    std::vector<Vertex> vertices;
    std::vector<uint32_t> indices;
    std::unordered_map<uint64_t,std::vector<unsigned>> cells;

    // Build the topology once on the terrain worker. A streaming height
    // blend only needs to solve the profile, not to walk the map again.
    void layout(Plan& plan,Vector2 centre,float reach,auto covered,float spacing=2.f) {
        std::vector<int> hubs(plan.nodes.size(),-1);
        const auto hub=[&](int node) {
            if(node<0) return -1;
            if(size_t(node)>=hubs.size()) hubs.resize(size_t(node)+1,-1);
            if(hubs[node]<0) {
                hubs[node]=int(joints.size());
                joints.push_back({plan.nodes[node].p,{}});
            }
            return hubs[node];
        };
        plan.trace([&](auto& path,float half,bool soft,bool loop,int first,int last,float speed,int flow) {
            // Reserve a flat landing before filleting each approach.
            const auto trim=[&](Vector2 a,Vector2 b) {
                return Vector2Lerp(a,b,std::min(.44f,(1.6f*half+1)/Vector2Distance(a,b)));
            };
            const auto a=path.front(),b=path.back();
            if(first>=0 && !plan.landing(first)) path.front()=trim(a,path[1]);
            if(last>=0 && !plan.landing(last)) path.back()=trim(b,path.size()==2 ? a : path[path.size()-2]);
            const auto pieces=railway::curve(path,loop,.78f*half);
            if(pieces.empty()) return;
            int previous=-2;
            bool newLine=true;
            bool hidden=true;
            Section prior{};
            railway::sample(pieces,centre,[&](int index,railway::Station s) {
                const bool end=Vector2DistanceSqr(s.p,pieces.back().b)<.0001f;
                Section next{s.p,s.forward,0,half};
                const auto* landing=index==0 ? plan.landing(first) : end ? plan.landing(last) : nullptr;
                if(landing) {
                    const auto ring=end ? landing->reverse() : *landing;
                    next={ring.p,ring.forward,0,ring.half,0,0,ring.half,ring.half,ring.z,ring.bank,ring.grade};
                }
                const bool skip=!landing && covered(s.p,s.forward);
                if(index==previous+1 && !(hidden && skip)) {
                    if(newLine) {
                        auto& line=lines.emplace_back(Line{{},soft,-1,-1});
                        line.speed=speed;
                        line.flow=flow;
                        if(previous==0 && !hidden && !plan.landing(first)) line.start=hub(first);
                        line.rings.push_back(prior);
                    }
                    auto& line=lines.back();
                    line.rings.push_back(next);
                    if(!skip && end && !landing) line.end=hub(last);
                    newLine=skip;
                } else newLine=true;
                hidden=skip;
                prior=next;
                previous=index;
            },spacing,reach);
        });
        shareForks(lines,joints);
        levels=int(joints.size());
        for(int j=0;j<int(lines.size());++j) {
            auto& l=lines[j];
            auto& rings=l.rings;
            for(size_t i=0;i<rings.size();++i) {
                auto& s=rings[i];
                if(i) s.along=rings[i-1].along+Vector2Distance(rings[i-1].p,s.p);
                const int joint=i==0 ? l.start : i+1==rings.size() ? l.end : -1;
                if(joint>=0) {
                    const auto d=Vector2Subtract(s.p,joints[joint].p);
                    joints[joint].arms.push_back({j,i!=0,std::atan2(d.y,d.x)});
                    s.level=joint;
                } else s.level=levels++;
            }
            if(closed(l)) rings.back().level=rings.front().level;
            // Blend from the finished deck width over the approach, not
            // just the last pair of vertices. Never move the apron mouth.
            for(bool reverse:{false,true}) {
                const auto& end=reverse ? rings.back() : rings.front();
                if(end.deck==railway::noDeck) continue;
                const float length=std::min(2.5f*end.half,rings.back().along*
                    (rings.front().deck!=railway::noDeck && rings.back().deck!=railway::noDeck ? .5f : 1.f));
                if(length<=0) continue;
                for(size_t k=1;k+1<rings.size();++k) {
                    auto& s=rings[reverse ? rings.size()-1-k : k];
                    const float t=std::abs(s.along-end.along)/length;
                    if(t>=1) break;
                    s.half=std::lerp(end.half,s.half,t*t*(3-2*t));
                }
            }
        }
        for(auto& j:joints) {
            std::ranges::sort(j.arms,{},&Junction::Arm::angle);
            if(j.fork || j.compact) continue; // don't paint through a merge or around an island
            // Only a real through pair gets a divider. Prefer the widest
            // continuous route, then the straightest at equal widths.
            float best=0;
            for(auto a:j.arms) for(auto b:j.arms) {
                if(a.angle>=b.angle || lines[a.line].soft || lines[b.line].soft) continue;
                const auto d=direction(j.p,mouth(a).p),e=direction(j.p,mouth(b).p);
                const float w=std::min(mouth(a).half,mouth(b).half),alignment=-dot(d,e);
                if(alignment<.82f || w+alignment<=best) continue;
                best=w+alignment;
                j.axis=Vector2Normalize(Vector2Subtract(d,e));
                j.positive=d;
                j.negative=Vector2Negate(e);
                j.divider=w;
            }
        }
        // Fit a whole number of 6 m dash periods between crossing centres.
        // A symmetric dash is unchanged when a way is digitised backwards.
        for(auto& l:lines) {
            const auto& r=l.rings;
            const auto extent=[&](int joint,const Section& s) {
                if(joint<0) return 0.f;
                // End at the centre of a dash gap, not half a dash
                // painted across the mouth of an unmarked apron.
                const auto& j=joints[joint];
                return j.divider==0 ? 3.f : std::abs(j.markings(s.p,asphalt).y);
            };
            const float length=r.back().along;
            l.dashStart=extent(l.start,r.front());
            const float ends=l.dashStart+extent(l.end,r.back());
            if((l.start>=0 && l.end>=0) || closed(l))
                l.dashScale=std::max(.5f,(6*std::round((length+ends)/6)-ends)/length);
            else if(l.end>=0) l.dashStart=-length-ends;
        }
    }
    static bool closed(const Line& line) {
        return line.start<0 && line.end<0 &&
               Vector2DistanceSqr(line.rings.front().p,line.rings.back().p)<.0001f;
    }
    Section& mouth(Junction::Arm a) {
        auto& r=lines[a.line].rings;
        return a.end ? r.back() : r.front();
    }

    template<class Inspect=std::nullptr_t>
    void grade(auto height,float unit,Inspect inspect=nullptr,bool limitSlope=false) {
        if(lines.empty()) return;
        // Incoming streets share a single level and horizontal tangent at
        // the crossing. Reserve each arm's angular sector on acute forks.
        for(auto& line:lines) for(auto& s:line.rings) s.right=s.leftward=s.half;
        for(auto& j:joints) for(size_t i=0;i<j.arms.size();++i) {
            if(j.fork) continue; // already separated by the shared throat
            const auto a=j.arms[i],b=j.arms[(i+1)%j.arms.size()];
            const float gap=b.angle-a.angle+(i+1==j.arms.size() ? 2*PI : 0);
            if(gap>=PI) continue;
            const auto limit=[&](Junction::Arm arm,bool positive) {
                auto& s=mouth(arm);
                auto& w=positive!=arm.end ? s.leftward : s.right;
                w=std::min(w,Vector2Distance(s.p,j.p)*std::tan(.5f*gap));
            };
            limit(a,true);
            limit(b,false);
        }

        // Ease the bank into shared aprons and rigid bridge end rings.
        // Crossfall and its transitions apply even without a grade cap.
        constexpr float bank=terrain::RoadGrade::maxBank;
        const auto run=[](const Section& a,const Section& b) {
            return std::min({Vector2Distance(a.p,b.p),Vector2Distance(a.edge(-1),b.edge(-1)),
                             Vector2Distance(a.edge(1),b.edge(1))});
        };
        for(auto& l:lines) {
            auto& r=l.rings;
            const int n=int(r.size());
            const bool loop=closed(l);
            std::vector<float> raw(n);
            for(int i=0;i<n;++i) {
                const auto& s=r[i];
                const float slope=std::clamp((height(s.edge(1))-height(s.edge(-1)))/(2*s.half),-bank,bank);
                raw[i]=s.half*slope/std::hypot(1.f,slope);
            }
            for(int i=0;i<n;++i) {
                float sum=0;
                for(int k=-2;k<=2;++k)
                    sum+=(3-std::abs(k))*raw[loop ? (i+k+2*(n-1))%(n-1) : std::clamp(i+k,0,n-1)];
                float d=16;
                if(l.start>=0 || r.front().deck!=railway::noDeck) d=std::min(d,r[i].along);
                if(l.end>=0 || r.back().deck!=railway::noDeck) d=std::min(d,r.back().along-r[i].along);
                const float t=d/16;
                // Neighbouring rings can be wider on a merge taper.
                const float maxRoll=r[i].half*bank/std::hypot(1.f,bank);
                r[i].roll=std::clamp(sum/9,-maxRoll,maxRoll)*(t*t*(3-2*t));
            }
            for(int pass=0;pass<=int(loop);++pass) {
                if(loop && std::abs(r[0].roll)>std::abs(r.back().roll)) r[0].roll=r.back().roll;
                if(loop) r.back().roll=r[0].roll;
                for(int k:{1,-1}) for(int i=k>0 ? 1 : n-2;i>=0 && i<n;i+=k) {
                    const float budget=.055f*std::max(0.f,run(r[i],r[i-k])-.01f*r[i].half);
                    const float prior=std::copysign(1.f,r[i].roll)*r[i-k].roll;
                    const float limit=budget+std::max(0.f,prior);
                    r[i].roll=std::clamp(r[i].roll,-limit,limit);
                }
            }
            for(auto& s:r) {
                if(s.deck!=railway::noDeck) s.roll=s.half*s.deckBank;
                else if(s.level<int(joints.size())) s.roll=0;
                else s.right=s.leftward=std::sqrt(s.half*s.half-s.roll*s.roll);
            }
        }
        struct Link { int to; float budget; int next; };
        std::vector<Link> links;
        std::vector<int> head(limitSlope ? levels : 0,-1);
        const auto connect=[&](int a,int b,float budget) {
            links.push_back({b,budget,head[a]});
            head[a]=int(links.size()-1);
        };
        std::vector<float> z(levels,railway::noDeck);
        for(int i=0;i<int(joints.size());++i) {
            const auto& j=joints[i];
            z[i]=height(j.p)+lift;
            for(auto arm:j.arms) {
                const auto& m=mouth(arm);
                for(auto p:{m.edge(-1),m.p,m.edge(1)})
                    for(float t:{.33f,.67f}) z[i]=std::max(z[i],height(Vector2Lerp(j.p,p,t))+lift);
            }
        }
        for(const auto& l:lines) for(const auto& s:l.rings) {
            auto& h=z[s.level];
            h=std::max({h,height(s.p)+lift,s.deck});
            for(int sign:{-1,1}) {
                const auto edge=s.edge(sign);
                h=std::max({h,height(edge)+lift-sign*s.roll,
                    height(Vector2Lerp(s.p,edge,.5f))+lift-.5f*sign*s.roll});
            }
        }
        // Continue a descending deck tangent into a parabolic vertical
        // curve. The remaining drop sets the run to zero grade. This is
        // a lower bound only on the incident street, not on streets below.
        for(const auto& l:lines) for(bool reverse:{false,true}) {
            const auto& r=l.rings;
            const auto& end=reverse ? r.back() : r.front();
            if(end.deck==railway::noDeck) continue;
            const float slope=reverse ? end.deckGrade : -end.deckGrade;
            const float drop=end.deck-height(end.p)-lift;
            if(slope<.005f || drop<=0) continue;
            const float length=std::min(24.f,2*drop/slope);
            for(size_t i=1;i<r.size();++i) {
                const auto& s=r[reverse ? r.size()-1-i : i];
                const float d=std::abs(s.along-end.along);
                if(d>=length) break;
                z[s.level]=std::max(z[s.level],end.deck-slope*d*(1-.5f*d/length));
            }
        }
        // A terrain crease can crest *between* stations. Check the actual
        // triangle diagonal and the two edges before solving, not just
        // the centreline. Use immutable lower bounds so reversing the
        // source order can't move a crest to the other side of a joint.
        const auto base=z;
        for(const auto& l:lines) {
            const Section* prev=nullptr;
            for(const auto& s:l.rings) {
                if(prev) {
                    const auto clearance=[&](int a,int b) {
                        const auto p=Vector2Lerp(prev->edge(a),s.edge(b),.5f);
                        return height(p)+lift-.5f*(base[prev->level]+a*prev->roll+base[s.level]+b*s.roll);
                    };
                    const float raise=std::max({0.f,clearance(-1,-1),clearance(-1,1),clearance(1,1)});
                    z[prev->level]=std::max(z[prev->level],base[prev->level]+raise);
                    z[s.level]=std::max(z[s.level],base[s.level]+raise);
                    if(limitSlope) {
                        const float d=.5f*(s.along+prev->along);
                        float ease=1;
                        if(l.start>=0) ease=std::min(ease,d/7);
                        if(l.end>=0) ease=std::min(ease,(l.rings.back().along-d)/7);
                        const float budget=std::max(0.f,gradeLimit*run(*prev,s)*ease-std::abs(prev->roll-s.roll));
                        if(s.deck==railway::noDeck) connect(prev->level,s.level,budget);
                        if(prev->deck==railway::noDeck) connect(s.level,prev->level,budget);
                    }
                }
                prev=&s;
            }
        }
        // The deck, including its bank, is authoritative at abutments.
        const auto solve=[&] {
            for(const auto& l:lines) for(const auto& s:l.rings)
                if(s.deck!=railway::noDeck) z[s.level]=s.deck;
            std::priority_queue<std::pair<float,int>> queue;
            if(limitSlope) for(int i=0;i<levels;++i) queue.emplace(z[i],i);
            while(!queue.empty()) {
                const auto [h,i]=queue.top();
                queue.pop();
                if(h<z[i]) continue;
                for(int k=head[i];k>=0;k=links[k].next) {
                    const auto& e=links[k];
                    if(z[e.to]>=h-e.budget) continue;
                    z[e.to]=h-e.budget;
                    queue.emplace(z[e.to],e.to);
                }
            }
            sweep(height,z,unit);
        };
        solve();
        if constexpr(!std::is_same_v<Inspect,std::nullptr_t>) {
            std::vector<float> raise(levels);
            inspect(raise);
            if(std::ranges::any_of(raise,[](float v){return v>0;})) {
                for(int i=0;i<levels;++i) z[i]+=raise[i];
                solve();
            }
        }
        for(auto& line:lines) for(auto& s:line.rings) s.elevation=z[s.level];
    }

    // Clip a terrain face to a road face in XY. Their height difference
    // is affine on the overlap, so the worst penetration occurs at one
    // of the clipped vertices, even on a diagonal or a native DEM seam.
    void clearTerrain(Vector3 p,Vector3 q,Vector3 r,float unit,std::vector<float>& raise) const {
        const auto lo=Vector3Min(p,Vector3Min(q,r)),hi=Vector3Max(p,Vector3Max(q,r));
        const float gap=.015f*unit;
        const auto test=[&](unsigned i) {
            const auto& a=vertices[indices[i]];
            if(a.material.w==shoulder) return;
            const auto& b=vertices[indices[i+1]];
            const auto& c=vertices[indices[i+2]];
            if(std::min({a.position.z,b.position.z,c.position.z})>=hi.z+gap) return;
            const auto u=Vector3Subtract(b.position,a.position),v=Vector3Subtract(c.position,a.position);
            const auto n=Vector3CrossProduct(u,v);
            if(n.z<1e-7f*unit*unit) return;
            const auto local=[&](Vector3 x) {
                const auto d=Vector3Subtract(x,a.position);
                return Vector3{d.x,d.y,Vector3DotProduct(n,d)/n.z+gap};
            };
            std::array<Vector3,8> poly{local(p),local(q),local(r)},out{};
            if(std::max({poly[0].z,poly[1].z,poly[2].z})<=0) return;
            int count=3;
            Vector3 start{};
            for(auto end:{u,v,Vector3{}}) {
                const auto side=[&](Vector3 x) {
                    return (end.x-start.x)*(x.y-start.y)-(end.y-start.y)*(x.x-start.x);
                };
                int m=0;
                auto prev=poly[count-1];
                float last=side(prev);
                for(int j=0;j<count;++j) {
                    const auto x=poly[j];
                    const float d=side(x);
                    if((d>=0)!=(last>=0)) out[m++]=Vector3Lerp(prev,x,last/(last-d));
                    if(d>=0) out[m++]=x;
                    prev=x;
                    last=d;
                }
                if(!m) return;
                count=m;
                poly=out;
                start=end;
            }
            float delta=0;
            for(int j=0;j<count;++j) delta=std::max(delta,poly[j].z/unit);
            for(auto k:{a.part,b.part,c.part}) raise[k]=std::max(raise[k],delta);
        };
        for(int y=Network::cell(lo.y/unit);y<=Network::cell(hi.y/unit);++y)
            for(int x=Network::cell(lo.x/unit);x<=Network::cell(hi.x/unit);++x) {
                const auto cell=cells.find(Network::key(x,y));
                if(cell!=cells.end()) for(unsigned i:cell->second) test(i);
            }
    }

    void sweep(auto height,const std::vector<float>& z,float unit) {
        vertices.clear();
        indices.clear();
        cells.clear();
        unsigned level=0;
        const auto vertex=[&](Vector2 p,float h,Vector4 surface) {
            vertices.push_back({{p.x*unit,p.y*unit,h*unit},{},surface,level});
            return uint32_t(vertices.size()-1);
        };
        const auto triangle=[&](uint32_t a,uint32_t b,uint32_t c) {
            const auto p=vertices[a].position,q=vertices[b].position,r=vertices[c].position;
            auto normal=Vector3CrossProduct(Vector3Subtract(q,p),Vector3Subtract(r,p));
            if(normal.z<0) { std::swap(b,c); normal=Vector3Negate(normal); }
            if(Vector3LengthSqr(normal)==0) return;
            for(auto i:{a,b,c}) vertices[i].normal=Vector3Add(vertices[i].normal,normal);
            const auto lo=Vector3Scale(Vector3Min(p,Vector3Min(q,r)),1/unit);
            const auto hi=Vector3Scale(Vector3Max(p,Vector3Max(q,r)),1/unit);
            for(int y=Network::cell(lo.y);y<=Network::cell(hi.y);++y)
                for(int x=Network::cell(lo.x);x<=Network::cell(hi.x);++x)
                    cells[Network::key(x,y)].push_back(unsigned(indices.size()));
            indices.insert(indices.end(),{a,b,c});
        };
        const auto quad=[&](unsigned a,unsigned b,unsigned c,unsigned d) {
            triangle(a,b,c);
            triangle(a,c,d);
        };
        // A thin wearing course on level ground. Where it clears the
        // hillside, carry the edge out and down to a buried gravel toe.
        // Duplicate the lip for a hard material/normal break, not a step.
        struct Edge { unsigned top,lip,toe; };
        const auto edge=[&](Vector2 p,float h,Vector2 out,Vector4 surface) {
            const float fill=std::max(0.f,h-height(p));
            const auto toe=Vector2Add(p,Vector2Scale(out,std::clamp(2*fill,.55f,4.f)));
            const Vector4 gravel{0,0,0,shoulder};
            return Edge{vertex(p,h,surface),vertex(p,h,gravel),
                        vertex(toe,std::min(h-.03f,height(toe)-.025f),gravel)};
        };
        const auto bank=[&](Edge a,Edge b) { quad(a.lip,b.lip,b.toe,a.toe); };
        struct Pair { Edge right,left; };
        // Close exposed ends too. At a dead end a driver can leave the
        // road straight ahead, so continue the bevel instead of a wall.
        const auto cap=[&](Pair m,const Section& s,int sign) {
            const auto out=Vector2Scale(s.forward,float(sign));
            const auto extend=[&](int side,Edge e) {
                const auto p=s.edge(side);
                const float h=z[s.level]+side*s.roll;
                const auto q=Vector2Add(p,Vector2Scale(out,std::clamp(2*(h-height(p)),.55f,4.f)));
                const auto toe=vertex(q,std::min(h-.03f,height(q)-.025f),{0,0,0,shoulder});
                triangle(e.lip,e.toe,toe);
                return toe;
            };
            const auto a=extend(sign,m.right),b=extend(-sign,m.left);
            quad(m.right.lip,m.left.lip,b,a);
        };
        std::vector<std::array<Pair,2>> mouths(lines.size());
        for(size_t j=0;j<lines.size();++j) {
            const auto& l=lines[j];
            const auto& r=l.rings;
            const bool connector=l.start>=0 && l.end>=0 && r.back().along<6;
            Pair prev{};
            for(size_t i=0;i<r.size();++i) {
                const auto& s=r[i];
                level=unsigned(s.level);
                const auto side=[&](int sign) {
                    // Measure from the real centreline. A clipped inside
                    // lip is not an outside shoulder and must not pull
                    // a stripe sideways into the adjacent arm.
                    const float x=s.level<int(joints.size()) ? (sign<0 ? -s.right : s.leftward) : sign*s.half;
                    return edge(s.edge(sign),z[s.level]+sign*s.roll,Vector2Scale(left(s.forward),float(sign)),
                                {x,l.dashStart+l.dashScale*s.along,connector ? 0.f : s.half,l.soft ? dirt : asphalt});
                };
                // Duplicate only the texture seam of a loop; interpolating
                // from the last station back to zero compresses every dash
                // into a single bay.
                const Pair cur{side(-1),side(1)};
                if(i==0) mouths[j][0]=cur;
                else {
                    quad(prev.right.top,cur.right.top,cur.left.top,prev.left.top);
                    bank(prev.right,cur.right);
                    bank(cur.left,prev.left);
                }
                if(i+1==r.size()) mouths[j][1]={cur.left,cur.right};
                prev=cur;
            }
            if(!closed(l)) {
                if(l.start<0 && r.front().deck==railway::noDeck) cap(mouths[j][0],r.front(),-1);
                if(l.end<0 && r.back().deck==railway::noDeck) cap(mouths[j][1],r.back(),1);
            }
        }
        for(int k=0;k<int(joints.size());++k) {
            auto& j=joints[k];
            level=unsigned(k);
            const bool soft=std::ranges::all_of(j.arms,[&](auto a){return lines[a.line].soft;});
            const auto paint=[&](Vector2 p){return j.markings(p,soft ? dirt : asphalt);};
            const auto centre=vertex(j.p,z[k],paint(j.p));
            const auto join=[&](Edge e) {
                const auto p=vertices[e.top].position;
                vertices.push_back({p,{},paint({p.x/unit,p.y/unit}),level});
                e.top=unsigned(vertices.size()-1);
                return e;
            };
            for(size_t i=0;i<j.arms.size();++i) {
                const auto a=j.arms[i],b=j.arms[(i+1)%j.arms.size()];
                const auto m=mouths[a.line][a.end];
                const auto next=join(mouths[b.line][b.end].right);
                auto corner=join(m.left);
                triangle(centre,join(m.right).top,corner.top);
                // Round the exposed kerb with tangents along the two arms.
                // Sweep the gravel around the same curve, never across an
                // incoming carriageway. Reflex gaps wrap around the outside
                // of a tight bend rather than cutting back across the fan.
                const auto& sa=mouth(a);
                const auto& sb=mouth(b);
                const auto p=sa.edge(a.end ? -1 : 1),q=sb.edge(b.end ? 1 : -1);
                const auto tangentAt=[&](Junction::Arm arm,const Section& s) {
                    if(!j.fork && !j.compact) return direction(j.p,s.p);
                    return arm.end ? Vector2Negate(s.forward) : s.forward;
                };
                const auto da=tangentAt(a,sa),db=tangentAt(b,sb);
                const float gap=b.angle-a.angle+(i+1==j.arms.size() ? 2*PI : 0);
                const float tangent=std::min({Vector2Distance(p,q)*.45f,
                    Vector2Distance(sa.p,j.p),Vector2Distance(sb.p,j.p)});
                const auto add=[&](Edge e) {
                    triangle(centre,corner.top,e.top);
                    bank(corner,e);
                    corner=e;
                };
                if(gap>PI+.01f) {
                    const int count=std::max(1,int(std::ceil((gap-PI)/.25f)));
                    for(int t=0;t<=count;++t) {
                        const float f=float(t)/count;
                        const float angle=a.angle+.5f*PI+f*(gap-PI);
                        const Vector2 out{std::cos(angle),std::sin(angle)};
                        const auto pt=Vector2Add(j.p,Vector2Scale(out,std::lerp(sa.half,sb.half,f)));
                        add(edge(pt,z[k],out,paint(pt)));
                    }
                } else if(tangent>.15f && gap<PI-.01f &&
                          cross(Vector2Subtract(p,j.p),Vector2Subtract(q,j.p))>.01f) {
                    const auto u=Vector2Subtract(p,Vector2Scale(da,tangent));
                    const auto v=Vector2Subtract(q,Vector2Scale(db,tangent));
                    for(int t=1;t<6;++t) {
                        const float f=t/6.f;
                        const auto mid=Vector2Lerp(u,v,f);
                        const auto x=Vector2Lerp(Vector2Lerp(p,u,f),mid,f);
                        const auto y=Vector2Lerp(mid,Vector2Lerp(v,q,f),f);
                        const auto pt=Vector2Lerp(x,y,f);
                        add(edge(pt,z[k],left(direction(y,x)),paint(pt)));
                    }
                }
                add(next);
            }
        }
        for(auto& v:vertices) v.normal=Vector3Normalize(v.normal);
    }
    struct Contact { float height,material; };
    std::optional<Contact> contact(Vector2 p,float unit) const {
        const auto it=cells.find(Network::key(Network::cell(p.x),Network::cell(p.y)));
        if(it==cells.end()) return {};
        std::optional<Contact> best;
        const auto at=[&](unsigned i){return vertices[indices[i]].position;};
        for(auto i:it->second) {
            const auto a=at(i),b=at(i+1),c=at(i+2);
            const Vector2 d{p.x*unit-a.x,p.y*unit-a.y},u{b.x-a.x,b.y-a.y},v{c.x-a.x,c.y-a.y};
            const float det=cross(u,v);
            if(det<=0) continue;
            // After a long flight, packing an edge in scene units and
            // interpolating along it can disagree by a millimetre. Use
            // an edge distance (not a fraction of a short triangle), as
            // on the adjoining bridge. Don't extrapolate past the rim.
            const float ds=cross(d,v),dt=cross(u,d),dw=det-ds-dt;
            const float tol=.002f*unit;
            if((ds<0 && ds*ds>tol*tol*Vector2LengthSqr(v)) ||
               (dt<0 && dt*dt>tol*tol*Vector2LengthSqr(u)) ||
               (dw<0 && dw*dw>tol*tol*Vector2DistanceSqr(u,v))) continue;
            const float sum=std::max(0.f,ds)+std::max(0.f,dt)+std::max(0.f,dw);
            const float s=std::max(0.f,ds)/sum,t=std::max(0.f,dt)/sum;
            const float h=a.z+s*(b.z-a.z)+t*(c.z-a.z);
            if(Vector3DistanceSqr({p.x*unit,p.y*unit,h},{patch.x,patch.y,patch.z})>=patch.w*patch.w) continue;
            const auto material=vertices[indices[i]].material.w;
            if(!best || h/unit>best->height || (h/unit==best->height && material>best->material))
                best=Contact{h/unit,material};
        }
        return best;
    }
};
} // namespace roads

} // namespace SimulatorSandbox
