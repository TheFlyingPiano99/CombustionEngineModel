#pragma once
#include "mechanics/vehicle_mass.hpp"
#include "common/geometry.hpp"
#include <vector>

namespace SimulatorSandbox {

namespace workshop {
// Shared by the hull loft and the water solver. x is forward, y port,
// z upward from the design waterline. Widths are half-beams at the rail.
struct LaunchHull {
    struct Station { float x, width, sheer, keel, chine; };
    // A little rocker at the transom, with the forefoot rising into the
    // stem. Stations 1 and fore enclose the open part of the cockpit.
    static constexpr Station lines[]{
        {-2.00f,.65f,.48f,-.195f,.030f}, {-1.93f,.68f,.48f,-.205f,.025f},
        {-1.60f,.80f,.48f,-.228f,.020f}, {-.90f,.89f,.46f,-.240f,.018f},
        {0,.92f,.47f,-.245f,.018f}, {.80f,.86f,.52f,-.238f,.020f},
        {1.40f,.70f,.59f,-.210f,.030f}, {1.80f,.52f,.65f,-.155f,.055f},
        {2.06f,.34f,.70f,-.070f,.090f}, {2.26f,.18f,.745f,.040f,.185f},
        {2.40f,.036f,.78f,.210f,.330f}
    };
    static constexpr size_t fore=std::size(lines)-3;
    static constexpr float floor=.15f, transom=lines[0].x-.04f, pivot=.57f;
    static constexpr float seats[]{-1.26f,-.15f,1.25f};
    enum class Finish { bottom, boot, blue, jade, stripe, rail, lining, sole, cover };
    struct Panel {
        Vector3 a,b,c;
        Finish finish;
        bool exterior() const { return finish<=Finish::rail; }
    };

    // One continuous section: keel -> chine -> sheer -> inboard edge of
    // gunwale -> inside of plank -> sole centre. Never loft a second hull.
    static auto section(Station s, float side) {
        const auto plank=[&](float f) {
            return Vector3{s.x,side*s.width*(.85f+.15f*f),std::lerp(s.chine,s.sheer,f)};
        };
        return std::array<Vector3,10>{{
            {s.x,0,s.keel}, plank(0), plank(.12f), plank(.46f), plank(.78f), plank(.90f), plank(1),
            {s.x,side*(s.width-std::min(.058f,.55f*s.width)),s.sheer},
            {s.x,side*(.85f*s.width-.025f),floor}, {s.x,0,floor}
        }};
    }

    // The flanks, end decks and cockpit bulkheads share exact
    // seam vertices. Mirror the winding, not the choice of quad diagonal.
    static const std::vector<Panel>& panels() {
        static const auto loft=[] {
            std::vector<Panel> result;
            constexpr Finish bands[]{Finish::bottom,Finish::boot,Finish::blue,Finish::jade,
                Finish::stripe,Finish::rail,Finish::cover,Finish::lining,Finish::sole};
            for (float side : {-1.f,1.f}) {
                const auto triangle=[&](Vector3 a,Vector3 b,Vector3 c,Finish finish,bool reverse=false) {
                    if ((side<0)!=reverse) std::swap(b,c);
                    result.push_back({a,b,c,finish});
                };
                const auto strip=[&](Vector3 a,Vector3 b,Vector3 c,Vector3 d,Finish finish) {
                    triangle(a,b,c,finish);
                    triangle(a,c,d,finish);
                };
                for (size_t i=1;i<std::size(lines);++i) {
                    const auto a=section(lines[i-1],side), b=section(lines[i],side);
                    const bool deck=i==1 || i>fore;
                    for (int k=0;k<(deck?7:9);++k)
                        strip(a[k],a[k+1],b[k+1],b[k],bands[k]);
                    if (deck) strip(a[7],{a[7].x,0,a[7].z},{b[7].x,0,b[7].z},b[7],Finish::cover);
                }
                for (bool bow : {false,true}) {
                    const auto s=bow?lines[std::size(lines)-1]:lines[0];
                    const auto p=section(s,side);
                    // Continue each strake across the end. Split the top
                    // edge at the inboard rail so it mates with the deck.
                    const auto mid=[&](int k) { return Vector3{s.x,0,p[k].z}; };
                    triangle(mid(1),p[0],p[1],Finish::bottom,!bow);
                    for (int k=1;k<6;++k) {
                        triangle(mid(k),p[k],p[k+1],bands[k],!bow);
                        if (k==5) triangle(mid(k),p[6],p[7],bands[k],!bow);
                        triangle(mid(k),p[k==5?7:k+1],mid(k+1),bands[k],!bow);
                    }
                    const auto q=section(lines[bow?fore:1],side);
                    triangle(q[9],q[8],q[7],Finish::lining,bow);
                    triangle(q[9],q[7],{q[7].x,0,q[7].z},Finish::lining,bow);
                }
            }
            return result;
        }();
        return loft;
    }

    static Station station(float x) {
        for (size_t i=1;i<std::size(lines);++i) {
            const auto a=lines[i-1], b=lines[i];
            if (x>b.x) continue;
            const float t=std::clamp((x-a.x)/(b.x-a.x),0.f,1.f);
            return {x,std::lerp(a.width,b.width,t),std::lerp(a.sheer,b.sheer,t),
                    std::lerp(a.keel,b.keel,t),std::lerp(a.chine,b.chine,t)};
        }
        return lines[std::size(lines)-1];
    }

    static float seatHalfWidth(float x) {
        const float span=std::min(station(x-.145f).width,station(x+.145f).width);
        return .85f*span-.025f;
    }

    static constexpr vehicle_mass::Tank tank{{-.13f,0,.06f},{.128f,.19f,.108f}};
    static constexpr std::array<float,3> tillerMount{.026f,-.125f,.045f},tillerEnd{-.76f,-.22f,.045f};
    static Vector3 exhaustRim(size_t index) {
        const float side=index%2 ? -1.f : 1.f;
        return {transom-.16f,side*(.46f-.065f*float(index/2)),.36f};
    }

    static constexpr float posts[]{.08f,1.30f};
    static float postY(float x,float side) {
        return side*(x>1 ? seatHalfWidth(seats[2])-.045f : .62f);
    }

    vehicle_mass::Parts dry;
    float mass{}, rollInertia{}, pitchInertia{}, yawInertia{};
    Vector3 cg{};

    // Integrate the loft and outfit once per installation. The inner
    // lining is the back of the planking, not another layer of timber.
    static vehicle_mass::Parts structure() {
        vehicle_mass::Parts m;
        constexpr float timber=540;
        const auto point=[](Vector3 v){return linearalgebra::Vec3{v.x,v.y,v.z};};
        for(const auto& p:panels()) {
            if(p.finish==Finish::lining) continue;
            vehicle_mass::panel(m,timber,p.finish==Finish::sole?.012f:.016f,
                                point(p.a),point(p.b),point(p.c));
        }
        for (size_t i=1;i<std::size(lines);++i) {
            const auto a=lines[i-1], b=lines[i];
            for (float side : {-1.f,1.f})
                m.add(5.f*(b.x-a.x),{(a.x+b.x)*.5f,side*.4f*(a.width+b.width),.2f});
        }
        m.add(10,{transom,0,.32f}); // motor bracket and transom reinforcement
        for (float x : seats) {
            const float reach=seatHalfWidth(x);
            // 25 mm hardwood top with a deeper edge and two legs.
            layout_mass::addBox(m,timber,{x,0,.42f},{.145f,reach,.0125f});
            for(float side:{-1.f,1.f})
                layout_mass::addBox(m,timber,{x,side*.78f*reach,.27f},{.11f,.031f,.12f});
        }
        layout_mass::addRod(m,timber,{1.65f,0,.14f},{1.65f,0,2.52f},.028f);
        // Use the same tapered awning supports and fender stations as the mesh.
        for(float side:{-1.f,1.f}) {
            for(float x:posts) {
                const float y=postY(x,side);
                layout_mass::addRod(m,timber,{x,y,x>1?.455f:floor},{x,y,1.87f-.215f*std::abs(y)},.029f);
                layout_mass::addRod(m,timber,{x,0,1.87f},{x,side*.79f,1.70f},.018f);
            }
            for(float x:{-.93f,.58f}) m.add(.65f,{x,side*(station(x).width+.08f),.25f});
            // 650 g/m² canvas, including the vertical valance.
            const float kg=.65f*1.52f*(std::hypot(.8f,.17f)+.13f);
            vehicle_mass::box(m,kg,{.7f,.45f*side,1.79f},{1.52f,.8f,.3f});
        }
        m.add(1.3f,{.12f,0,1.53f}); // lantern and hanger
        // The chest includes the house battery. Paid-out cable and the
        // deployed anchor leave the on-board mass budget in weigh().
        vehicle_mass::box(m,26,{.65f,.12f,.34f},{.7f,.76f,.38f}); // chest and gear
        vehicle_mass::box(m,12,{-1.96f,.44f,.60f},{.36f,.51f,.20f}); // motor, drum and shelf
        return m;
    }

    void weigh(const vehicle_mass::Parts& drive,Vector3 position,Matrix rotation,float fuel,float capacity,bool aboard,
               float sternKg=0,float lockerKg=0) {
        auto m=vehicle_mass::crewed(dry,{-.65f,0,.72f},aboard);
        m.add(sternKg,{-2.f,.44f,.68f});
        m.add(lockerKg,{1.9f,0,.43f});
        auto motor=drive;
        tank.addFuel(motor,fuel,capacity);
        vehicle_mass::attach(m,motor,{position.x,position.y,position.z},
            {{rotation.m0,rotation.m1,rotation.m2,rotation.m4,rotation.m5,rotation.m6,
              rotation.m8,rotation.m9,rotation.m10}});
        const auto [kg,c,j]=vehicle_mass::balance(m);
        mass=kg;
        cg={c.x,c.y,c.z};
        rollInertia=j.x;
        pitchInertia=j.y;
        yawInertia=j.z;
    }
};
}

} // namespace SimulatorSandbox
