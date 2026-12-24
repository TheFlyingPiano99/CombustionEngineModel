#include "render/bridge_sweep.hpp"

namespace bridge_layout {
// Fraction of each bay occupied by the clear circular opening.
constexpr float openingRadius=.86f;

// Integrate a trapezoidal grade: level at the crown and at the landing,
// with the longest vertical curves that fit within the grade limit.
struct DeckDescent {
    float run=0,drop=0,ease=0;

    float fall(float distance) const {
        if(drop<=0) return 0;
        const float t=std::min(distance,run-distance);
        const float dz=drop/(run-ease)*(t<ease ? .5f*t*t/ease : t-.5f*ease);
        return distance<.5f*run ? dz : drop-dz;
    }
};

// Build the visible skin on the *finished* sweep. Each section shares
// both deck corners with the road and both lower corners with the barrel.
// The pier boxes are contact proxies / distant cards, never exposed faces.
struct StoneSpan { size_t first,last; int openings; };

// Cross-section in metres, outside to inside. The road is always
// on the left of the oriented perimeter. Use the same profile to
// close exposed ends as to sweep the two walls and rolled cap.
struct ProfilePoint { float y,z; Vector2 normal; };
constexpr float diagonal=.70710678f;
constexpr ProfilePoint coping[]={
    {-inset-.02f,.75f,{-1,0}},
    {-inset+.03f-.05f*diagonal,.75f+.05f*diagonal,{-diagonal,diagonal}},
    {-inset+.03f,.8f,{0,1}},
    {.17f,.8f,{0,1}},
    {.17f+.05f*diagonal,.75f+.05f*diagonal,{diagonal,diagonal}},
    {.22f,.75f,{1,0}}
};

struct Masonry {
    using Instance=EngineScene::Instance;
    std::vector<Instance>& walls;
    std::vector<Instance>& soffits;
    std::vector<Instance>& piers;
    float u;

    // One vertical edge per vec4. Store the drop in 4 mm steps and the
    // material chart in the remaining bits. Bias keeps w finite and normal.
    // The arch chart runs from -pi/2 to pi/2 in 800 steps, with another
    // metre of straight wall on either side. Plain faces use that field
    // for the course offset below the deck. See masonryEdge in scenery.vert.
    static unsigned depthCode(float drop) {
        return unsigned(std::clamp(std::lround(drop*250),0L,4095L));
    }
    Vector4 edge(Vector2 p,float top,float bottom,float x=0,float radius=0) const {
        unsigned bits=depthCode(top-bottom)|(4u<<22);
        if(radius>0) {
            const float ax=std::abs(x);
            const float chart=500+std::copysign(ax>=radius ?
                400+(ax-radius)*100 : std::asin(ax/radius)*(800/std::numbers::pi_v<float>),x);
            const auto s=unsigned(std::clamp(std::lround(chart),0L,1023L));
            const auto r=unsigned(std::clamp(std::lround(radius*100),1L,500L));
            bits+=(s<<12)|(r<<22);
        } else bits|=unsigned(std::clamp(std::lround(x*100),0L,1023L))<<12;
        return {p.x*u,p.y*u,top*u,std::bit_cast<float>(bits)};
    }

    void face(Vector4 a,Vector4 b,float side=-1) const {
        if(side>0) std::swap(a,b);
        walls.push_back({a,b});
    }

    // Close only exposed ends, never insert a cross-wall at an
    // internal sweep joint or across a side-road opening.
    void guardEnd(const Ring& r,float sign) const {
        face(edge(r.offset(-inset),r.z+.62f,r.z),edge(r.offset(.20f),r.z+.62f,r.z),sign);
        const auto cap=[&](ProfilePoint v) {
            const float bottom=.62f+std::max({0.f,-inset-v.y,v.y-.20f});
            return edge(r.offset(v.y),r.z+v.z,r.z+bottom,.8f-v.z);
        };
        for(size_t i=1;i<std::size(coping);++i) face(cap(coping[i-1]),cap(coping[i]),sign);
    }

    // Shoulder retaining walls continue down into the bank, rather
    // than exposing the side or underside of a grey suspended slab.
    void bank(const Strip& deck,auto& height) const {
        const auto& [a,b]=deck;
        for(float side:{-1.f,1.f}) {
            const auto p=a.offset(side*a.half),q=b.offset(side*b.half);
            face(edge(p,a.z,std::min(height(p)-.65f,a.z-.5f)),
                 edge(q,b.z,std::min(height(q)-.65f,b.z-.5f)),side);
        }
    }

    void span(std::span<const Bay> bays,int count,auto& height) const {
        if(bays.empty()) return;
        // Parameterize by the smoothed centreline, not by source-map
        // segments. A short bend must not restart an arch or a course.
        std::vector<float> runs{0};
        std::vector<Strip> decks;
        for(const auto& bay:bays) {
            decks.push_back(Strip::unpack(bay.deck.pack<Instance>(u),u));
            runs.push_back(runs.back()+Vector2Distance(bay.deck.a.p,bay.deck.b.p));
        }
        const float length=runs.back();
        if(length<.1f) return;
        const auto section=[&](float t) {
            auto it=std::upper_bound(runs.begin(),runs.end()-1,t);
            const auto i=size_t(it-runs.begin()-1);
            const auto& [a,b]=decks[i];
            const float f=std::clamp((t-runs[i])/std::max(.00001f,runs[i+1]-runs[i]),0.f,1.f);
            // Interpolate the actual corners, not the yaw. Renormalizing
            // an interpolated tangent alone would bow the wall outward.
            auto r=a.blend(b,f);
            const auto width=Vector2Lerp(Vector2Scale(a.forward,a.half),Vector2Scale(b.forward,b.half),f);
            r.forward=Vector2Normalize(width);
            r.half=Vector2Length(width);
            return r;
        };
        const float pitch=length/count,half=.5f*pitch;
        const float radius=half*openingRadius;
        const float cover=std::min(.34f,.19f*radius)+.16f;
        const float pierWidth=pitch-2*radius;
        const auto support=[&](float t) {
            auto r=section(t);
            const float base=height(r.p)-3,cap=r.z-.46f;
            piers.push_back({{r.p.x*u,r.p.y*u,.5f*(base+cap)*u,std::atan2(r.forward.y,r.forward.x)},
                             {.5f*pierWidth*u,r.half*u,.5f*std::max(.1f,cap-base)*u,0}});
        };
        support(0);
        for(int i=0;i<count;++i) {
            const float start=i*pitch,end=(i+1)*pitch,mid=.5f*(start+end);
            support(end);
            const auto crown=section(mid);
            const float spring=crown.z-cover-radius;
            const float foot=std::min(spring-1.f,height(crown.p)-3);
            // Merge deck joints with even angular samples so that the
            // intrados stays round right up to the vertical springings.
            std::vector<float> cuts{start,end};
            constexpr int steps=24;
            for(int j=0;j<=steps;++j)
                cuts.push_back(mid-radius*std::cos(j*(std::numbers::pi_v<float>/steps)));
            for(float t:runs) if(t>start && t<end) cuts.push_back(t);
            std::ranges::sort(cuts);
            // The barrel and lower pier faces start at exactly the
            // quantised bottom of the wall, not at a second rounded height.
            const auto underside=[&](float z,float x) {
                const float rise=std::sqrt(std::max(0.f,radius*radius-x*x));
                return z-.004f*depthCode(z-spring-rise);
            };
            for(size_t j=1;j<cuts.size();++j) {
                const float t=cuts[j-1],v=cuts[j];
                if(v-t<.00001f) continue;
                auto a=section(t),b=section(v);
                const float x=t-mid,y=v-mid;
                const bool open=std::abs(.5f*(x+y))<radius;
                const float za=underside(a.z,x),zb=underside(b.z,y);
                for(float side:{-1.f,1.f}) {
                    const auto p=a.offset(side*a.half),q=b.offset(side*b.half);
                    face(edge(p,a.z,za,x,radius),edge(q,b.z,zb,y,radius),side);
                    if(!open) face(edge(p,za,foot,a.z-za),edge(q,zb,foot,b.z-zb),side);
                }
                if(open) {
                    a.z=za;
                    b.z=zb;
                    soffits.push_back(Strip{a,b}.pack<Instance>(u));
                }
            }
            // Close both ends of the passage and the outer abutments.
            for(float side:{-1.f,1.f}) {
                const auto close=[&](Ring r,float z,float sign) {
                    const auto p=r.offset(-sign*r.half),q=r.offset(sign*r.half);
                    face(edge(p,z,foot),edge(q,z,foot));
                };
                const auto jamb=section(mid+side*radius);
                close(jamb,underside(jamb.z,radius),-side);
                if(side<0 ? i==0 : i+1==count) {
                    auto r=section(side<0 ? start : end);
                    close(r,r.z,side);
                }
            }
        }
    }
};

void stoneModels(Mesh& vault,Mesh& wall,Mesh& parapet) {
    // Intrados, wound down toward the passage. The two sides use the
    // same wall quad with opposite sweep directions.
    quad(vault,{0,1,0},{1,1,0},{1,-1,0},{0,-1,0},{.35f,.31f,.26f,-30});
    quad(wall,{0,0,-1},{1,0,-1},{1,0,0},{0,0,0},{0,0,0,-29});

    // Continuous masonry with a small weathered roll on the coping.
    // Course joints and individual rounded faces are shaded in metres,
    // independent of how often the road sweep was subdivided.
    const auto band=[&](ProfilePoint a,ProfilePoint b) {
        const auto v=[](float x,ProfilePoint p) {
            return EngineSceneVertex{{x,p.y/.22f,p.z},{0,p.normal.x,p.normal.y},{0,0,0,-31}};
        };
        smoothQuad(parapet,v(0,a),v(1,a),v(1,b),v(0,b));
    };
    for(float side:{-1.f,1.f}) {
        const float base=side<0 ? -inset : .20f;
        const ProfilePoint profile[]={
            {base-side*.012f,-.015f,{side,0}}, {base,.012f,{side,0}},
            {base,.62f,{side,0}}, {base+side*.02f,.64f,{side,0}},
            side<0 ? coping[0] : coping[std::size(coping)-1]
        };
        for(size_t i=1;i<std::size(profile);++i) {
            if(side<0) band(profile[i-1],profile[i]);
            else band(profile[i],profile[i-1]);
        }
    }
    for(size_t i=1;i<std::size(coping);++i) band(coping[i-1],coping[i]);
}
} // namespace bridge_layout
