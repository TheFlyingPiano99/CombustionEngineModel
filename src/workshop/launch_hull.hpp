#pragma once
#include "layout/layout_mass.hpp"
#include <raymath.h>
#include <vector>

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

    float mass{}, rollInertia{}, pitchInertia{}, yawInertia{};
    Vector3 cg{};

    // Estimate a timber launch, not a hollow box displacing its entire beam.
    // Use the layout's engine mass (already includes the shaft) and the
    // fitted blades. The separate longitudinal inertia of each panel is
    // retained when shifting all the moments back to the loaded centre.
    void weigh(const MassProperties<float>& engine, float shaft, float blades, float fuel) {
        MassProperties<float> m;
        constexpr float timber=540, planking=.016f;
        // Integrate each timber triangle once. The lining is the back
        // of the planking, not another layer of structural mass.
        for (const auto& p : panels()) {
            if (p.finish==Finish::lining) continue;
            const auto ab=Vector3Subtract(p.b,p.a), ac=Vector3Subtract(p.c,p.a);
            const float area=.5f*Vector3Length(Vector3CrossProduct(ab,ac));
            const float kg=timber*area*(p.finish==Finish::sole?.012f:planking);
            const auto c=Vector3Scale(Vector3Add(Vector3Add(p.a,p.b),p.c),1.f/3);
            Vector3 variance{};
            for (const auto v : {p.a,p.b,p.c}) {
                const auto r=Vector3Subtract(v,c);
                variance=Vector3Add(variance,Vector3Multiply(r,r));
            }
            const auto d=Vector3Scale(variance,kg/12);
            m.add(kg,{c.x,c.y,c.z},{d.y+d.z,d.x+d.z,d.x+d.y});
        }
        for (size_t i=1;i<std::size(lines);++i) {
            const auto a=lines[i-1], b=lines[i];
            for (float side : {-1.f,1.f})
                m.add(5.f*(b.x-a.x),{(a.x+b.x)*.5f,side*.4f*(a.width+b.width),.2f});
        }
        m.add(10,{transom,0,.32f}); // motor bracket and transom reinforcement
        for (float x : seats) {
            const float reach=seatHalfWidth(x);
            const float across=7*reach*reach/3;
            m.add(7,{x,0,.38f},{across,.05f,across+.05f});
        }
        m.add(14,{.69f,0,1.6f},{4,4,6}); // canvas and supports
        m.add(26,{.65f,.12f,.34f}); // ice chest, tackle and anchor
        m.add(78,{-.65f,0,.72f},{7,8,4}); // seated operator
        const auto& c=engine.centre_m;
        // The motor's local +x points aft. Remove its origin offset before
        // applying the parallel-axis theorem again at the transom.
        auto own=engine.momentOfInertia_kgm2;
        for (int i=0;i<3;++i) {
            const float a=c[(i+1)%3], b=c[(i+2)%3];
            own[i]=std::max(0.f,own[i]-engine.mass_kg*(a*a+b*b));
        }
        m.add(engine.mass_kg,{transom-c[0],-c[1],pivot+c[2]},own);
        m.add(blades,{transom-shaft,0,pivot});
        m.add(fuel,{transom+.13f,0,pivot+.06f});
        mass=m.mass_kg;
        cg={m.centre_m[0],m.centre_m[1],m.centre_m[2]};
        rollInertia=m.momentOfInertia_kgm2[0]-mass*(cg.y*cg.y+cg.z*cg.z);
        pitchInertia=m.momentOfInertia_kgm2[1]-mass*(cg.x*cg.x+cg.z*cg.z);
        yawInertia=m.momentOfInertia_kgm2[2]-mass*(cg.x*cg.x+cg.y*cg.y);
    }
};
}
