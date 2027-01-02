#include "delivery/physics.hpp"
#include "car/truck_structure.hpp"
#include "workshop/launch_hull.hpp"

namespace SimulatorSandbox {

namespace delivery {
using namespace linearalgebra;

Motion Motion::world(const Motion& b) const {
    Vec3 arm=q*b.p;
    return {p+arm,velocity(arm)+q*b.v,w+q*b.w,normalize(q*b.q)};
}
Motion Motion::local(const Motion& b) const {
    auto inv=q.conjugate();
    return {inv*(b.p-p),inv*(b.v-velocity(b.p-p)),inv*(b.w-w),normalize(inv*b.q)};
}
Motion interpolate(const Motion& a,const Motion& b,float t) {
    return {lerp(a.p,b.p,t),lerp(a.v,b.v,t),lerp(a.w,b.w,t),slerp(a.q,b.q,t)};
}
bool inside(Vec3 c,float heading,Vec3 point,float len,float width,float angle) {
    auto offset=rotateZ(-heading)*(point-c);
    float a=std::abs(std::cos(angle-heading)),b=std::abs(std::sin(angle-heading));
    return std::abs(offset.z)<2.5f && std::abs(offset.x)+.5f*(len*a+width*b)<=4.5f &&
           std::abs(offset.y)+.5f*(len*b+width*a)<=2.f;
}
std::span<const Box> truckBed() {
    static const auto boxes=[] {
        std::vector<Box> result;
        truck_structure::members([&](Vec3 p,Vec3 h,float,truck_structure::Finish finish) {
            if(finish==truck_structure::Finish::iron) return;
            // Merge coplanar slats to avoid impulses across their seams.
            if(h.x>1.3f && p.y==0) result.push_back({p,{h.x,1.067f,h.z}});
            if(p.z>1.2f && p.z<1.3f) result.push_back({p+Vec3{0,0,.225f},h+Vec3{0,0,.225f}});
        });
        result.push_back({{1.15f,0,1.4f},{1.5f,1.05f,1.0f}});
        return result;
    }();
    return boxes;
}
std::span<const Box> launchDeck() {
    using Hull=workshop::LaunchHull;
    static const auto boxes=[] {
        std::vector<Box> out;
        for(size_t i=1;i<=Hull::fore;++i) {
            auto a=Hull::lines[i-1],b=Hull::lines[i];
            float x=(a.x+b.x)*.5f,dx=(b.x-a.x)*.5f,y=(a.width+b.width)*.5f;
            out.push_back({{x,0,Hull::floor-.05f},{dx,.87f*y,.05f}});
            for(float sign:{-1.f,1.f})
                out.push_back({{x,sign*.91f*y,.31f},{dx,.075f,.5f*(b.sheer-Hull::floor)}});
        }
        for(float x:Hull::seats) out.push_back({{x,0,.41f},{.145f,.7f,.024f}});
        out.push_back({{Hull::transom,0,.28f},{.06f,.65f,.22f}});
        out.push_back({{1.99f,0,.36f},{.19f,.43f,.24f}});
        return out;
    }();
    return boxes;
}

void Body::push(Vec3 arm,Vec3 impulse) {
    motion.v+=impulse*(1/mass);
    motion.w+=cross(arm,impulse)*(1/inertia);
}
namespace {
constexpr Vec3 axes[]={{1,0,0},{0,1,0},{0,0,1}};
struct Contact {Vec3 n{},arm{};float depth=1e6f;};
// Test both boxes' face normals and the nine possible edge pairs. Use the
// centre of the contacting feature for a stable face-to-face rest.
bool overlap(const Motion& b,Box box,Contact& hit) {
    auto delta=b.p-box.centre;
    if(std::abs(delta.x)>box.half.x+.53f || std::abs(delta.y)>box.half.y+.53f ||
       std::abs(delta.z)>box.half.z+.53f) return false;
    Vec3 basis[]{b.q*axes[0],b.q*axes[1],b.q*axes[2]};
    auto test=[&](Vec3 a) {
        float l=length(a);
        if(l<1e-5f) return true;
        a=a*(1/l);
        float h=dot({std::abs(a.x),std::abs(a.y),std::abs(a.z)},box.half);
        for(auto v:basis) h+=Body::half*std::abs(dot(v,a));
        float d=dot(delta,a),depth=h-std::abs(d);
        if(depth<-.0002f) return false;
        if(depth<hit.depth) {hit.depth=depth;hit.n=d<0?-a:a;}
        return true;
    };
    for(auto axis:axes) if(!test(axis)) return false;
    for(auto v:basis) {
        if(!test(v)) return false;
        for(auto axis:axes) if(!test(cross(axis,v))) return false;
    }
    for(auto v:basis) {
        float d=dot(v,hit.n);
        if(std::abs(d)>.003f) hit.arm-=v*std::copysign(Body::half,d);
    }
    // When the centre overhangs the deck the contact moves to the edge.
    auto p=hit.arm+delta;
    auto h=box.half;
    hit.arm=Vec3{std::clamp(p.x,-h.x,h.x),std::clamp(p.y,-h.y,h.y),std::clamp(p.z,-h.z,h.z)}-delta;
    return true;
}
Vec3 reaction(Vec3 velocity,Vec3 n,Vec3 arm,Vec3 second={},bool pair=false) {
    auto inv=[&](Vec3 axis) {
        auto a=cross(arm,axis),b=cross(second,axis);
        return (pair?2.f:1.f)/Body::mass+(dot(a,a)+dot(b,b))/Body::inertia;
    };
    float speed=dot(velocity,n);
    if(speed>=0) return {};
    float normal=-(speed<-.9f?1.12f:1.f)*speed/inv(n);
    auto slide=velocity-n*speed;
    float slip=length(slide);
    if(slip<1e-6f) return n*normal;
    auto tangent=slide*(1/slip);
    return n*normal-tangent*std::min(.47f*normal,slip/inv(tangent));
}
}
void Body::collide(Body& other) {
    if(length(motion.p-other.motion.p)>1.05f) return;
    auto local=other.motion.local(motion);
    Contact c;
    if(!overlap(local,{{},{half,half,half}},c)) return;
    auto n=other.motion.q*c.n,a=other.motion.q*c.arm,b=motion.p+a-other.motion.p;
    auto j=reaction(motion.velocity(a)-other.motion.velocity(b),n,a,b,true);
    push(a,j);other.push(b,-j);
    auto adjust=n*(.5f*std::max(0.f,c.depth));
    motion.p+=adjust;other.motion.p-=adjust;
}
void Body::advance(float dt,const Surface& ground,std::span<Deck> decks) {
    // All positions in one nearby inertial frame. Each substep travels
    // less than a quarter of the thinnest bed rail at ordinary road speeds.
    motion.v.z-=9.81f*dt;
    bool dry=false;
    for(auto& d:decks) if(d.boat) {
        auto p=d.frame.local(motion).p;
        if(std::abs(p.x)<1.9f && std::abs(p.y)<.72f && p.z>.15f) dry=true;
    }
    if(!dry && motion.p.z<ground.water+.53f) {
        // Eight submerged cells. Each cell has its own drag and lever arm.
        for(float x:{-.15f,.15f}) for(float y:{-.15f,.15f}) for(float z:{-.15f,.15f}) {
            auto arm=motion.q*Vec3{x,y,z};
            float fraction=std::clamp((ground.water-motion.p.z-arm.z+.15f)/.3f,0.f,1.f);
            auto v=ground.current-motion.velocity(arm);
            push(arm,(Vec3{0,0,9.81f*27}+v*(55+15*length(v)))*(fraction*dt));
        }
    }
    motion.p+=motion.v*dt;
    float spin=length(motion.w);
    if(spin>1e-6f) motion.q=normalize(axisAngle(motion.w,spin*dt)*motion.q);
    Id old=support;
    support=0; grounded=false;
    auto solve=[&](Deck& deck,Box box) {
        auto local=deck.frame.local(motion);
        Contact c;
        if(!overlap(local,box,c)) return;
        auto n=deck.frame.q*c.n,arm=deck.frame.q*c.arm;
        auto r=motion.p+arm-deck.frame.p;
        auto impulse=reaction(motion.velocity(arm)-deck.frame.velocity(r),n,arm);
        push(arm,impulse);
        deck.impulse-=impulse;
        deck.moment-=cross(r,impulse);
        motion.p+=n*std::max(0.f,c.depth);
        if(n.z>.55f && dot(motion.velocity(arm)-deck.frame.velocity(r),n)<.15f) {
            grounded=true;
            if(!support || old==deck.id) support=deck.id;
            motion.w=motion.w*std::exp(-2.f*dt);
        }
    };
    Deck land{0,{},{}};
    solve(land,{{motion.p.x,motion.p.y,ground.floor-1},{2,2,1}});
    for(auto& d:decks) {
        if(length(d.frame.p-motion.p)>(wagon(d.id)?7.f:5.f)) continue;
        for(auto box:d.boxes) solve(d,box);
    }
    for(auto& deck:decks) if(support==deck.id) relative=deck.frame.local(motion);
}
}

} // namespace SimulatorSandbox
