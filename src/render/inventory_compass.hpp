#pragma once

#include "workshop/pocket_compass.hpp"
#include <raymath.h>
#include <array>
#include <cstdint>
#include <vector>

namespace inventory {

// Model units are case radii. +Z comes out of the glass towards the
// viewer. The fourth paint channel is polish, not opacity.
struct Vertex {
    Vector3 position;
    Color paint;
};

struct Compass {
    enum Part { casework, lid, card, needle, count };
    struct Range { uint32_t first, size; };
    std::array<Range, count> parts{};
    std::vector<Vertex> vertices;

    static constexpr float hingeY = .99f, hingeZ = .165f, pivotZ = .085f;

    // Raymath composes in application order. The face follows the
    // magnetic bearing, but only the needle can wobble on its pivot.
    static std::array<Matrix, count> transforms(const workshop::PocketCompass& motion) {
        const auto body = MatrixMultiply(MatrixRotateZ(motion.wrist()), MatrixRotateX(motion.pitch()));
        auto cover = MatrixMultiply(MatrixTranslate(0,-hingeY,-hingeZ), MatrixRotateX(-motion.lid()));
        cover = MatrixMultiply(cover, MatrixTranslate(0,hingeY,hingeZ));
        const auto dial = MatrixMultiply(MatrixRotateZ(motion.azimuth()), body);
        auto pointer = MatrixMultiply(MatrixRotateY(motion.roll()), MatrixRotateX(motion.rock()));
        pointer = MatrixMultiply(pointer, MatrixTranslate(0,0,pivotZ));
        return {body, MatrixMultiply(cover,body), dial, MatrixMultiply(pointer,dial)};
    }

    Compass() {
        vertices.reserve(32000);
        makeCase();
        finish(casework);
        makeLid();
        finish(lid);
        makeDial();
        finish(card);
        makeNeedle();
        finish(needle);
    }

private:
    static constexpr Color bronze{128,68,35,135}, brass{212,143,62,220}, gold{255,210,119,240};
    static constexpr Color patina{54,85,81,75}, ink{27,48,55,12}, leather{95,46,32,28};
    static constexpr Color cream{255,239,189,25}, red{204,48,32,80}, umber{62,33,25,48};

    void finish(Part part) {
        const uint32_t start = part == casework ? 0 : parts[part-1].first + parts[part-1].size;
        parts[part] = {start, uint32_t(vertices.size()) - start};
    }

    void tri(Vector3 a,Vector3 b,Vector3 c,Color paint) {
        vertices.insert(vertices.end(), {{a,paint},{b,paint},{c,paint}});
    }
    void quad(Vector3 a,Vector3 b,Vector3 c,Vector3 d,Color paint) {
        tri(a,b,c,paint);
        tri(a,c,d,paint);
    }
    static Vector3 polar(float angle,float r,float z) {
        return {std::sin(angle)*r,std::cos(angle)*r,z};
    }

    // One segment of a turned profile: annulus, bevel, barrel or cap.
    void band(float r0,float z0,float r1,float z1,Color paint,Vector3 center={},int n=96,bool horizontal=false) {
        const auto point = [=](float angle,float r,float z) {
            Vector3 p = polar(angle,r,z);
            if (horizontal) std::swap(p.x,p.z);
            return Vector3Add(center,p);
        };
        auto a=point(0,r0,z0), b=point(0,r1,z1);
        for(int i=1;i<=n;++i) {
            const float t=2*PI*i/n;
            const auto c=point(t,r1,z1),d=point(t,r0,z0);
            if(r1>0) tri(a,b,c,paint);
            if(r0>0) tri(a,c,d,paint);
            a=d; b=c;
        }
    }
    void disk(Vector3 p,float r,Color paint,int n=24) { band(0,0,r,0,paint,p,n); }

    void stroke(Vector3 a,Vector3 b,float width,Color paint) {
        const auto d=Vector3Scale(Vector3Normalize(Vector3{a.y-b.y,b.x-a.x,0}),width*.5f);
        quad(Vector3Subtract(a,d),Vector3Add(a,d),Vector3Add(b,d),Vector3Subtract(b,d),paint);
    }

    void makeCase() {
        // Rolled, reeded brass over an oxblood leather case.
        band(0,-.22f,.92f,-.22f,umber);
        band(.92f,-.22f,.995f,-.16f,bronze);
        band(.995f,-.16f,.995f,-.12f,brass);
        band(.995f,-.12f,.982f,-.1f,gold);
        band(.982f,-.1f,.982f,.035f,leather);
        band(.982f,.035f,1,.05f,bronze);
        band(1,.05f,1,.1f,brass);
        band(1,.1f,.97f,.134f,gold);
        band(.97f,.134f,.924f,.134f,brass);
        band(.924f,.134f,.913f,.125f,bronze);
        band(.913f,.125f,.87f,.125f,patina);
        band(.87f,.125f,.855f,.135f,gold);
        band(.855f,.135f,.834f,.1f,brass);
        band(.834f,.1f,.834f,-.02f,umber);
        band(.834f,-.02f,0,-.02f,ink);
        for(int i=0;i<96;++i) {
            const float t=2*PI*i/96;
            quad(polar(t,1.001f,.05f),polar(t,1.001f,.1f),
                 polar(t+.019f,1.001f,.1f),polar(t+.019f,1.001f,.05f),bronze);
            if(i%12==6) {
                const auto p=polar(t,.946f,.136f);
                band(.026f,0,.019f,.012f,bronze,p,12);
                disk(Vector3Add(p,{0,0,.012f}),.019f,gold,12);
                stroke(polar(t,.932f,.15f),polar(t,.96f,.15f),.009f,umber);
            }
        }
        // Fixed lubber mark at the front sight (camera forward).
        tri({-.065f,.93f,.14f},{.065f,.93f,.14f},{0,.8f,.14f},red);
        for(int i=-2;i<=2;++i) {
            const Vector3 axis{.132f*i,hingeY,hingeZ};
            band(.08f,-.066f,.08f,.066f,i%2 ? bronze : brass,axis,24,true);
            band(.083f,-.066f,.083f,-.052f,gold,axis,24,true);
            if(std::abs(i)==2) band(0,.033f*i,.08f,.033f*i,bronze,axis,24,true);
        }
        // Side crown and bow.
        const Vector3 crown{1.04f,0,-.047f};
        band(.11f,-.09f,.11f,.08f,bronze,crown,24,true);
        for(int i=0;i<5;++i)
            band(.12f,-.046f+i*.026f,.12f,-.031f+i*.026f,brass,crown,24,true);
        band(.11f,.08f,0,.08f,gold,crown,24,true);
        const Vector3 bow{1.24f,0,-.047f};
        band(.135f,0,.161f,.025f,gold,bow,40);
        band(.161f,.025f,.187f,0,brass,bow,40);
        band(.187f,0,.161f,-.025f,bronze,bow,40);
        band(.161f,-.025f,.135f,0,bronze,bow,40);
    }

    void makeLid() {
        band(0,.293f,.83f,.293f,patina);
        band(.59f,.295f,.613f,.295f,brass);
        for(int i=0;i<8;++i) {
            const float a=i*PI/4;
            const auto tip=polar(a,i%2 ? .4f : .691f,.298f);
            tri({0,0,.298f},tip,polar(a-.39f,.17f,.298f),gold);
            tri({0,0,.298f},tip,polar(a+.39f,.17f,.298f),brass);
        }
        disk({0,0,.3f},.081f,bronze);
        disk({0,0,.302f},.057f,gold);
        band(.83f,.293f,.93f,.274f,brass);
        band(.93f,.274f,.986f,.24f,gold);
        band(.986f,.24f,.986f,.181f,bronze);
        band(.986f,.181f,.944f,.155f,brass);
        band(.944f,.155f,.885f,.155f,gold);
        band(.885f,.155f,.84f,.21f,bronze);
        band(.84f,.21f,.815f,.207f,brass);
        band(.815f,.207f,.80f,.22f,gold);
        band(.80f,.22f,0,.22f,ink);
        // Enamel miniature on the inside. Invert Y because the lid
        // folds away from the viewer about the back hinge.
        disk({0,-.21f,.217f},.28f,{247,143,73,28},48);
        disk({0,-.21f,.216f},.237f,gold,48);
        tri({-.72f,.19f,.214f},{-.3f,-.33f,.214f},{.17f,.19f,.214f},patina);
        tri({-.46f,-.132f,.213f},{-.3f,-.33f,.213f},{-.176f,-.193f,.213f},cream);
        tri({-.23f,.22f,.212f},{.35f,-.23f,.212f},{.73f,.22f,.212f},{70,119,113,24});
        tri({.184f,-.102f,.211f},{.35f,-.23f,.211f},{.454f,-.107f,.211f},cream);
        for(int i=0;i<5;++i) {
            const float r=.66f-.115f*i,y=.225f+.078f*i;
            stroke({-r,y,.209f},{r,y,.209f},.025f,i%2 ? patina : brass);
        }
        for(int i=0;i<24;++i)
            disk(polar(i*PI/12,.744f,.208f),i%3 ? .011f : .024f,gold,8);
        for(int side:{-1,1}) {
            const float x=side*.19f;
            stroke({x,-.52f,.213f},{x+side*.08f,-.61f,.213f},.02f,gold);
            stroke({x,-.52f,.213f},{x-side*.11f,-.56f,.213f},.02f,gold);
        }
    }

    void makeDial() {
        band(0,0,.833f,0,cream);
        band(.772f,.002f,.833f,.002f,{226,190,126,22});
        band(.533f,.002f,.545f,.002f,bronze);
        band(.392f,.002f,.402f,.002f,brass);
        for(int i=0;i<120;++i) {
            const float a=2*PI*i/120;
            const float end=i%10==0 ? .755f : i%5==0 ? .643f : .761f;
            stroke(polar(a,.814f,.004f),polar(a,end,.004f),i%5 ? .008f : .019f,ink);
        }
        // Two-tone compass rose and eight small fleur tips.
        for(int i=0;i<16;++i) {
            const float a=i*PI/8;
            const auto tip=polar(a,i%2 ? .305f : .456f,.006f);
            tri({0,0,.006f},tip,polar(a-.19f,.126f,.006f),i%2 ? brass : patina);
            tri({0,0,.006f},tip,polar(a+.19f,.126f,.006f),i%2 ? bronze : ink);
            if(i%4==2) {
                tri(polar(a,.515f,.006f),polar(a-.058f,.568f,.006f),polar(a,.62f,.006f),bronze);
                tri(polar(a,.515f,.006f),polar(a+.058f,.568f,.006f),polar(a,.62f,.006f),brass);
            }
        }
        // Stroke lettering stays sharp when the card swings under the sight.
        const auto letter=[&](float x,float y,Color color,std::initializer_list<Vector2> path) {
            auto prev=*path.begin();
            for(auto p:path) {
                if(p.x!=prev.x || p.y!=prev.y)
                    stroke({x+prev.x,y+prev.y,.009f},{x+p.x,y+p.y,.009f},.026f,color);
                prev=p;
            }
        };
        letter(0,.652f,red,{{-.048f,-.076f},{-.048f,.076f},{.048f,-.076f},{.048f,.076f}});
        letter(.652f,0,ink,{{.048f,.072f},{-.045f,.072f},{-.045f,-.072f},{.048f,-.072f}});
        letter(.652f,0,ink,{{-.045f,0},{.035f,0}});
        letter(0,-.652f,ink,{{.052f,.072f},{-.049f,.072f},{-.049f,.013f},{.049f,-.013f},
                            {.049f,-.072f},{-.052f,-.072f}});
        letter(-.652f,0,ink,{{-.079f,.072f},{-.044f,-.072f},{0,.017f},{.044f,-.072f},{.079f,.072f}});
        band(.056f,.01f,.041f,pivotZ,bronze,{},32);
    }

    void makeNeedle() {
        // Tapered ridges pick up a moving highlight as the needle tips.
        for(int sign:{-1,1}) {
            const float y=float(sign);
            const Vector3 tip{0,.534f*y,0},mid{0,0,.036f};
            const Vector3 left{-.086f,0,0},right{.086f,0,0};
            tri(left,tip,mid,sign>0 ? Color{255,75,43,118} : Color{133,184,184,155});
            tri(right,mid,tip,sign>0 ? red : patina);
            tri(left,right,tip,umber);
        }
        band(.108f,-.016f,.108f,.026f,umber,{},36);
        band(.108f,.026f,.089f,.047f,gold,{},36);
        band(.089f,.047f,.052f,.047f,brass,{},36);
        band(.052f,.047f,.033f,.066f,bronze,{},24);
        disk({0,0,.066f},.033f,ink);
        disk({-.01f,.01f,.067f},.012f,cream,12);
    }
};

} // namespace inventory
