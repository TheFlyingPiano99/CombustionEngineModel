#pragma once
#include "common/geometry.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <span>
#include <unordered_map>
#include <vector>

namespace SimulatorSandbox {

// Metres in the terrain's ENU frame. Gauge is measured between the
// running faces, not the centres of the heads.
namespace railway {
inline constexpr float gauge=1.435f,head=.035f,axis=gauge/2+head;
inline constexpr float pitch=.65f,bed=.035f,tie=.075f,crown=.21f;
inline constexpr float panel=crown-.009f,flange=.065f,apron=3.45f;
inline constexpr float detail=300,preload=520;
inline constexpr float noDeck=-std::numeric_limits<float>::infinity();
inline Vector2 left(Vector2 d) { return {-d.y,d.x}; }
inline float dot(Vector2 a,Vector2 b) { return Vector2DotProduct(a,b); }
inline Vector2 direction(Vector2 a,Vector2 b) { return Vector2Normalize(Vector2Subtract(b,a)); }

struct Station {
    Vector2 p,forward;
    float deck=noDeck;
    float z=0,bank=0;
    bool crossing=false; // interval to next station
    unsigned segment=0; // source segment, before filleting the way

    // Exact 24-bit integer in a float. Each shared end ring uses the
    // same bearing and cant, including on opposite sides of a draw call.
    Vector4 ring(float unit) const {
        const int yaw=int(std::round(std::atan2(forward.y,forward.x)*(32768/PI)))&65535;
        const int roll=128+int(std::round(bank*1000));
        return {unit*p.x,unit*p.y,unit*z,float(yaw+roll*65536)};
    }
};
using Line=std::vector<Station>;

// Straight tangents joined by circular fillets. Trim both incident
// links by the same distance. The analytic tangent is continuous and
// independent of how finely the renderer tessellates each arc.
struct Piece {
    Vector2 a,b,initial;
    float length,turn=0;
    unsigned segment=0;
    Station at(float fraction) const {
        if(turn==0) return {Vector2Lerp(a,b,fraction),initial};
        const float angle=turn*fraction,s=std::sin(angle),c=std::cos(angle);
        const auto side=left(initial);
        const auto offset=Vector2Add(Vector2Scale(initial,s),Vector2Scale(side,1-c));
        return {fraction==1 ? b : Vector2Add(a,Vector2Scale(offset,length/turn)),
                Vector2Add(Vector2Scale(initial,c),Vector2Scale(side,s))};
    }
};

inline std::vector<Piece> curve(std::span<const Vector2> points,bool loop,float deviation=.65f) {
    std::vector<Piece> result;
    if(points.size()<2) return result;
    auto last=points.front();
    const auto straight=[&](Vector2 p,size_t segment) {
        const float l=Vector2Distance(last,p);
        if(l>.001f) result.push_back({last,p,direction(last,p),l,0,unsigned(segment)});
        last=p;
    };
    for(size_t i=loop ? 0 : 1;i+1<points.size();++i) {
        const auto p=points[i],a=points[i ? i-1 : points.size()-2],b=points[i+1];
        const auto u=direction(a,p),v=direction(p,b);
        const float angle=std::atan2(dot(left(u),v),dot(u,v));
        if(std::abs(angle)<.0001f) { if(i) straight(p,i-1); continue; }
        const float half=.5f*std::abs(angle);
        const float trim=std::min({.47f*Vector2Distance(a,p),.47f*Vector2Distance(p,b),
                                   32.f,deviation/std::tan(.5f*half)});
        const auto start=Vector2Subtract(p,Vector2Scale(u,trim));
        const auto end=Vector2Add(p,Vector2Scale(v,trim));
        if(i) straight(start,i-1);
        result.push_back({start,end,u,trim*std::abs(angle)/std::tan(half),angle,unsigned(i)});
        last=end;
    }
    straight(loop && !result.empty() ? result.front().a : points.back(),points.size()-2);
    return result;
}

// Keep pitch uniform in arc length even through short map segments.
// The callback can skip whole pieces outside the streaming window.
template<class Emit>
void sample(const std::vector<Piece>& pieces,Vector2 centre,Emit emit,float spacing=pitch,float reach=preload) {
    float length=0;
    for(const auto& part:pieces) length+=part.length;
    if(length<.1f) return;
    const int count=std::max(1,int(std::round(length/spacing)));
    const float step=length/count;
    double start=0;
    int index=0;
    for(const auto& part:pieces) {
        const double end=start+part.length;
        const int stop=&part==&pieces.back() ? count+1 : std::min(count,int(std::ceil(end/step)));
        if(Vector2Distance(centre,part.a)>reach+part.length) index=stop;
        for(;index<stop;++index) {
            const float t=std::clamp(float((double(index)*step-start)/part.length),0.f,1.f);
            auto station=part.at(index==count ? 1.f : t);
            station.segment=part.segment;
            if(part.turn!=0 && t<.5f)
                station.segment=part.segment ? part.segment-1 : pieces.back().segment;
            if(Vector2DistanceSqr(station.p,centre)<=reach*reach) emit(index,station);
        }
        start=end;
    }
}

struct Network {
    std::vector<Line> lines;
    struct Span { unsigned line,i; };
    std::unordered_map<std::uint64_t,std::vector<Span>> cells;
    static std::uint64_t key(int x,int y) { return (std::uint64_t(unsigned(x))<<32)|unsigned(y); }
    static int cell(float x) { return int(std::floor(x/8.f)); }
    bool nearby(Vector2 p) const {
        if(cells.empty()) return false;
        for(int i=cell(p.x)-1;i<=cell(p.x)+1;++i)
            for(int j=cell(p.y)-1;j<=cell(p.y)+1;++j)
                if(cells.contains(key(i,j))) return true;
        return false;
    }
    void index() {
        cells.clear();
        for(unsigned j=0;j<lines.size();++j) {
            const auto& line=lines[j];
            for(unsigned i=1;i<line.size();++i) {
                const auto p=Vector2Lerp(line[i-1].p,line[i].p,.5f);
                // Include the full ramp, plus half an interval.
                const float r=line[i-1].crossing ? apron+.6f : 2.5f;
                for(int y=cell(p.y-r);y<=cell(p.y+r);++y)
                    for(int x=cell(p.x-r);x<=cell(p.x+r);++x)
                        cells[key(x,y)].push_back({j,i});
            }
        }
    }

    // Ordinary track pivots on the measured centreline or bridge deck.
    // Only an explicitly engineered formation may raise that profile.
    template<class Height>
    void profile(Height height,float availableFill=0) {
        std::vector<Vector2> elevations;
        for(auto& line:lines) {
            const int n=int(line.size());
            if(n<2) continue;
            elevations.resize(n);
            for(int i=0;i<n;++i) {
                const auto& s=line[i];
                const auto side=left(s.forward);
                const float a=height(Vector2Subtract(s.p,side)),b=height(Vector2Add(s.p,side));
                // The side samples determine cant only. Averaging them
                // would lift the centre of a hollow or shave off a crest.
                elevations[i]={std::max(height(s.p),s.deck),
                               std::clamp(.5f*(std::max(b,s.deck)-std::max(a,s.deck)),-.10f,.10f)};
                line[i].z=elevations[i].x; // unfiltered formation or deck
            }
            const bool loop=Vector2DistanceSqr(line.front().p,line.back().p)<.0001f;
            if(availableFill>0) for(int pass=0;pass<1+int(loop);++pass) {
                if(loop) elevations.front().x=elevations.back().x=std::max(elevations.front().x,elevations.back().x);
                for(int sign:{1,-1}) for(int i=sign>0 ? 1 : n-2;i>=0 && i<n;i+=sign) {
                    const float target=elevations[i-sign].x-.04f*Vector2Distance(line[i].p,line[i-sign].p);
                    elevations[i].x=std::min(line[i].z+availableFill,std::max(elevations[i].x,target));
                }
            }
            // A sudden change of cant would give one wheel a step even
            // on a perfectly smooth centreline. Spend only the remaining
            // grade budget on the change in height at either running face.
            for(int pass=0;pass<1+int(loop);++pass) {
                if(loop) elevations.front().y=elevations.back().y=std::min(elevations.front().y,elevations.back().y);
                for(int sign:{1,-1}) for(int i=sign>0 ? 1 : n-2;i>=0 && i<n;i+=sign) {
                    const auto prev=elevations[i-sign];
                    const float spare=.04f*Vector2Distance(line[i].p,line[i-sign].p)-std::abs(elevations[i].x-prev.x);
                    elevations[i].y=std::min(elevations[i].y,prev.y+std::max(0.f,spare)/axis);
                }
            }
            for(int i=0;i<n;++i) {
                Vector2 sum{};
                for(int k=-3;k<=3;++k) {
                    const int j=loop ? (i+k+3*(n-1))%(n-1) : std::clamp(i+k,0,n-1);
                    sum=Vector2Add(sum,Vector2Scale(elevations[j],float(4-std::abs(k))));
                }
                if(availableFill>0)
                    line[i].z=std::clamp(sum.x/16,line[i].z-bed,line[i].z+availableFill);
                line[i].bank=sum.y/16;
            }
        }
    }

    // Rounded contact envelope of a tire rolling over a narrow edge.
    // Probe only spans touching this cell, regardless of render LOD.
    float support(Vector2 p,float ground,float ceiling,float tireRadius) const {
        const auto it=cells.find(key(cell(p.x),cell(p.y)));
        if(it==cells.end()) return ground;
        auto edge=[&](float gap) {
            const float d=std::max(0.f,gap);
            return tireRadius-std::sqrt(std::max(0.f,tireRadius*tireRadius-d*d));
        };
        for(auto [j,i]:it->second) {
            const auto& a=lines[j][i-1];
            const auto& b=lines[j][i];
            // Use the two tangent planes; a perpendicular projection on
            // the chord leaves tiny uncovered wedges on the outer curve.
            const float u=dot(Vector2Subtract(p,a.p),a.forward);
            const float v=dot(Vector2Subtract(b.p,p),b.forward);
            if(u<-.0001f || v<-.0001f || u+v<=0) continue;
            const float t=std::clamp(u/(u+v),0.f,1.f);
            const auto axisY=left(Vector2Lerp(a.forward,b.forward,t));
            const float bank=std::lerp(a.bank,b.bank,t);
            const float lateral=dot(Vector2Subtract(p,Vector2Lerp(a.p,b.p,t)),axisY);
            const float y=std::abs(lateral)*std::sqrt(1+bank*bank);
            if(y>(a.crossing ? apron : 1.85f)) continue;
            const float z=std::lerp(a.z,b.z,t)+bank*lateral;
            if(z>ceiling) continue; // under a rail bridge
            float h=crown-edge(std::abs(y-axis)-head);
            if(a.crossing) {
                // A tire spans the flangeway, a train wheel flange does not.
                h=std::max(h,std::lerp(panel,-.025f,std::clamp((y-1.08f)/(apron-1.08f),0.f,1.f)));
            } else {
                h=std::max(h,bed-.42f*std::max(0.f,y-1.38f));
                const float end=std::max(0.f,y-1.29f);
                const float side=std::max(0.f,(std::abs(t-.5f)-.19f)*Vector2Distance(a.p,b.p));
                h=std::max(h,tie-edge(std::sqrt(end*end+side*side)));
            }
            ground=std::max(ground,z+h);
        }
        return ground;
    }
};
}

} // namespace SimulatorSandbox
