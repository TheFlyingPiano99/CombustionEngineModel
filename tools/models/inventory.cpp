#include "ui/primitives.hpp"
#include "fbx_writer.hpp"
#include "render/inventory_book.hpp"
#include "render/inventory_compass.hpp"

namespace SimulatorSandbox {

namespace stock {
namespace {
SceneVertex colored(Vector3 p,Color c,uint32_t binding=0) {
    return {p,{0,0,1},{c.r/255.f,c.g/255.f,c.b/255.f,c.a/255.f},binding};
}
using inventory::Vertex;
struct CompassDrawing {
    using Compass=inventory::Compass;
    using Part=Compass::Part;
    using enum inventory::Compass::Part;
    std::array<Compass::Range,count> parts{};
    std::vector<Vertex> vertices;
    static constexpr float hingeY=.99f, hingeZ=.165f, pivotZ=.085f;
    static constexpr float bladeWidth=.086f, bladeLength=.534f, capRadius=.053f;
    static constexpr float capBase=-.014f, capTop=.043f;
    CompassDrawing() {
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
    static constexpr Color graphite{58,58,58,32}, steel{125,125,125,62}, edge{161,161,161,75};
    static constexpr Color charcoal{43,43,43,32}, leather{68,68,68,21}, slate{91,91,91,67};
    static constexpr Color gunmetal{97,97,97,122}, satin{152,152,152,168}, silver{211,211,211,218};
    static constexpr Color lining{133,133,133,64};
    static constexpr Color face{214,214,214,8}, ink{30,30,30,10};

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
        // Rolled, reeded steel over a charcoal leather case.
        band(0,-.22f,.92f,-.22f,charcoal);
        band(.92f,-.22f,.995f,-.16f,gunmetal);
        band(.995f,-.16f,.995f,-.12f,satin);
        band(.995f,-.12f,.982f,-.1f,silver);
        band(.982f,-.1f,.982f,.035f,leather);
        band(.982f,.035f,1,.05f,gunmetal);
        band(1,.05f,1,.1f,satin);
        band(1,.1f,.97f,.134f,silver);
        band(.97f,.134f,.924f,.134f,satin);
        band(.924f,.134f,.913f,.125f,gunmetal);
        band(.913f,.125f,.87f,.125f,slate);
        band(.87f,.125f,.855f,.135f,silver);
        band(.855f,.135f,.834f,.1f,satin);
        band(.834f,.1f,.834f,-.02f,charcoal);
        band(.834f,-.02f,0,-.02f,ink);
        for(int i=0;i<96;++i) {
            const float t=2*PI*i/96;
            quad(polar(t,1.001f,.05f),polar(t,1.001f,.1f),
                 polar(t+.019f,1.001f,.1f),polar(t+.019f,1.001f,.05f),gunmetal);
            if(i%12==6) {
                const auto p=polar(t,.946f,.136f);
                band(.026f,0,.019f,.012f,gunmetal,p,12);
                disk(Vector3Add(p,{0,0,.012f}),.019f,silver,12);
                stroke(polar(t,.932f,.15f),polar(t,.96f,.15f),.009f,charcoal);
            }
        }
        // Fixed lubber mark at the front sight (camera forward).
        tri({-.065f,.93f,.14f},{.065f,.93f,.14f},{0,.8f,.14f},ink);
        for(int i=-2;i<=2;++i) {
            const Vector3 axis{.132f*i,hingeY,hingeZ};
            band(.08f,-.066f,.08f,.066f,i%2 ? gunmetal : satin,axis,24,true);
            band(.083f,-.066f,.083f,-.052f,silver,axis,24,true);
            if(std::abs(i)==2) band(0,.033f*i,.08f,.033f*i,gunmetal,axis,24,true);
        }
        // Side crown and bow.
        const Vector3 crown{1.04f,0,-.047f};
        band(.11f,-.09f,.11f,.08f,gunmetal,crown,24,true);
        for(int i=0;i<5;++i)
            band(.12f,-.046f+i*.026f,.12f,-.031f+i*.026f,satin,crown,24,true);
        band(.11f,.08f,0,.08f,silver,crown,24,true);
        const Vector3 bow{1.24f,0,-.047f};
        band(.135f,0,.161f,.025f,silver,bow,40);
        band(.161f,.025f,.187f,0,satin,bow,40);
        band(.187f,0,.161f,-.025f,gunmetal,bow,40);
        band(.161f,-.025f,.135f,0,gunmetal,bow,40);
    }

    void makeLid() {
        band(0,.293f,.83f,.293f,slate);
        band(.59f,.295f,.613f,.295f,satin);
        for(int i=0;i<8;++i) {
            const float a=i*PI/4;
            const auto tip=polar(a,i%2 ? .4f : .691f,.298f);
            tri({0,0,.298f},tip,polar(a-.39f,.17f,.298f),silver);
            tri({0,0,.298f},tip,polar(a+.39f,.17f,.298f),satin);
        }
        disk({0,0,.3f},.081f,gunmetal);
        disk({0,0,.302f},.057f,silver);
        band(.83f,.293f,.93f,.274f,satin);
        band(.93f,.274f,.986f,.24f,silver);
        band(.986f,.24f,.986f,.181f,gunmetal);
        band(.986f,.181f,.944f,.155f,satin);
        band(.944f,.155f,.885f,.155f,silver);
        band(.885f,.155f,.84f,.21f,gunmetal);
        band(.84f,.21f,.815f,.207f,satin);
        band(.815f,.207f,.80f,.22f,silver);
        // Plain recessed metal inside the cover.
        band(.80f,.22f,0,.22f,lining);
    }

    // Follow the scale tangentially so even three digits fit between
    // the rings. Reverse the baseline below the equator for readability.
    void bearing(int degrees,float angle) {
        const auto centre=polar(angle,.636f,.008f);
        const auto up=polar(angle,centre.y>0 ? 1.f : -1.f,0);
        const int digits=degrees<100 ? 2 : 3;
        for(int i=0;i<digits;++i,degrees/=10) {
            const float x=.072f*(.5f*(digits-1)-i);
            const auto trace=[&](std::initializer_list<Vector2> path) {
                const auto point=[&](Vector2 v) {
                    const float u=x+v.x*.024f,h=v.y*.022f;
                    return Vector3{centre.x+u*up.y+h*up.x,centre.y-u*up.x+h*up.y,centre.z};
                };
                auto a=point(*path.begin());
                for(auto it=path.begin()+1;it!=path.end();++it) {
                    const auto b=point(*it);
                    stroke(a,b,.013f,graphite);
                    a=b;
                }
            };
            switch(degrees%10) {
                case 0: trace({{0,2},{1,1.4f},{1,-1.4f},{0,-2},{-1,-1.4f},{-1,1.4f},{0,2}}); break;
                case 1: trace({{-.8f,1},{0,2},{0,-2}}); trace({{-.8f,-2},{.8f,-2}}); break;
                case 2: trace({{-1,1},{-.5f,2},{.5f,2},{1,1.3f},{1,.6f},{-1,-2},{1,-2}}); break;
                case 3: trace({{-1,2},{1,2},{-.3f,.2f},{.6f,.2f},{1,-.5f},{1,-1.4f},{.4f,-2},{-1,-2}}); break;
                case 4: trace({{.6f,-2},{.6f,2},{-1,-.6f},{1,-.6f}}); break;
                case 5: trace({{1,2},{-1,2},{-1,.2f},{.5f,.2f},{1,-.5f},{1,-1.4f},{.4f,-2},{-1,-2}}); break;
                case 6: trace({{.8f,2},{-.3f,1.7f},{-1,.4f},{-1,-1.4f},{0,-2},{1,-1.4f},{1,-.4f},{0,.2f},{-1,-.2f}}); break;
            }
        }
    }

    void makeDial() {
        // Keep the engraving subdued behind the moving blade.
        constexpr Color pewter{175,175,175,18}, etched{115,115,115,12};
        band(0,0,.833f,0,face);
        band(.739f,.001f,.833f,.001f,pewter);
        band(.723f,.002f,.732f,.002f,graphite);
        band(.545f,.002f,.555f,.002f,etched);
        band(.517f,.002f,.522f,.002f,etched);
        band(.372f,.002f,.38f,.002f,pewter);
        for(int i=0;i<180;++i) {
            const float a=2*PI*i/180;
            const float end=i%15==0 ? .723f : i%5==0 ? .743f : .779f;
            stroke(polar(a,.821f,.004f),polar(a,end,.004f),i%5 ? .007f : .015f,ink);
            if(i%15==0 && i%45) bearing(i*2,a);
        }
        // Sixteen split points, pierced lozenges between the cardinal
        // letters and a fine engraved ring around the central pin.
        for(int i=0;i<16;++i) {
            const float a=i*PI/8;
            const auto tip=polar(a,i%2 ? .316f : i%4 ? .425f : .502f,.005f);
            tri({0,0,.005f},tip,polar(a-PI/16,.153f,.005f),i%2 ? pewter : satin);
            tri({0,0,.005f},tip,polar(a+PI/16,.153f,.005f),i%2 ? etched : slate);
            if(i%4==2) {
                const auto diamond=[&](float radius,float width,float z,Color paint) {
                    quad(polar(a,.63f-radius,z),polar(a-width,.63f,z),
                         polar(a,.63f+radius,z),polar(a+width,.63f,z),paint);
                };
                diamond(.072f,.057f,.006f,graphite);
                diamond(.038f,.024f,.007f,face);
            }
        }
        band(.114f,.006f,.128f,.006f,graphite);
        band(.075f,.007f,.114f,.007f,pewter);
        const auto letter=[&](float x,float y,Color color,std::initializer_list<Vector2> path) {
            auto prev=*path.begin();
            for(auto p:path) {
                if(p.x!=prev.x || p.y!=prev.y)
                    stroke({x+prev.x,y+prev.y,.009f},{x+p.x,y+p.y,.009f},.026f,color);
                prev=p;
            }
        };
        letter(0,.636f,ink,{{-.048f,-.068f},{-.048f,.068f},{.048f,-.068f},{.048f,.068f}});
        letter(.652f,0,ink,{{.048f,.072f},{-.045f,.072f},{-.045f,-.072f},{.048f,-.072f}});
        letter(.652f,0,ink,{{-.045f,0},{.035f,0}});
        letter(0,-.636f,ink,{{.052f,.064f},{-.049f,.064f},{-.049f,.013f},{.049f,-.013f},
                            {.049f,-.064f},{-.052f,-.064f}});
        letter(-.636f,0,ink,{{-.065f,.072f},{-.036f,-.072f},{0,.017f},{.036f,-.072f},{.065f,.072f}});
        band(.032f,0,.016f,pivotZ,graphite,{},32);
    }

    void makeNeedle() {
        // Tapered ridges pick up a moving highlight as the needle tips.
        constexpr Color red{222,36,32,32}, deepRed{173,20,24,24};
        for(int sign:{-1,1}) {
            const float y=float(sign);
            const Vector3 tip{0,bladeLength*y,0},mid{0,0,.036f};
            const Vector3 left{-bladeWidth,0,0},right{bladeWidth,0,0};
            // Red enamel on the north half, bare steel on the south half.
            tri(left,tip,mid,sign>0 ? red : edge);
            tri(right,mid,tip,sign>0 ? deepRed : steel);
            tri(left,right,tip,sign>0 ? deepRed : graphite);
        }
        band(capRadius,capBase,capRadius,capTop,graphite,{},32);
        disk({0,0,capTop},capRadius,steel,32);
    }
};

} // namespace

fbx::Parts compassParts() {
    const CompassDrawing drawing;
    fbx::Parts result;
    constexpr const char* tags[]={"Case","Lid","Dial","Needle"};
    for(size_t i=0;i<drawing.parts.size();++i) {
        const auto range=drawing.parts[i];
        auto& mesh=result[tags[i]];
        for(size_t j=range.first;j<range.first+range.size;++j) {
            auto& v=drawing.vertices[j];
            mesh.push_back(colored(v.position,v.paint));
        }
    }
    return result;
}

fbx::Parts mapParts() {
    using Paper=workshop::PaperChart;
    Paper paper;
    fbx::Parts parts;
    auto& out=parts["Paper"];
    Paper::triangles([&](int a,int b,int c) {
        for(int i:{a,b,c}) {
            const auto p=Paper::uv(i);
            out.push_back({paper.point(i),{0,0,1},{p.x,p.y,0,0},uint32_t(i)});
        }
    });
    return parts;
}

fbx::Parts bookParts() {
    using Book=workshop::Book;
    fbx::Parts parts;
    fbx::Triangles out;
    constexpr float width=Book::width,half=Book::height*.5f;
    const auto quad=[&](Vector3 a,Vector3 b,Vector3 d,Vector3 e,Vector4 ca,Vector4 cb,Vector4 cd,Vector4 ce) {
        constexpr Vector3 n{0,0,1};
        out.insert(out.end(),{{a,n,ca},{b,n,cb},{d,n,cd},{a,n,ca},{d,n,cd},{e,n,ce}});
    };
    const auto face=[&](Vector3 a,Vector3 b,Vector3 d,Vector3 e,Color color) {
        auto c=colored({},color).material;
        quad(a,b,d,e,c,c,c,c);
    };
    const auto uv=[](float u,float v){return Vector4{u,v,0,0};};
    constexpr Color hide{30,30,36,9},rim{48,44,44,12},stock{232,208,161,0},line{189,149,95,0};
    constexpr float board=width+.005f,tall=half+.005f,base=-.030f,back=-.035f;
    for(int side:{-1,1}) {
        const auto p=[&](float x,float y,float z) {
            return side==1 ? Vector3{x,y,z} : Vector3{-x,y,z};
        };
        // Leather boards, sewn spine and the exposed fore-edges of the text block.
        for(float z:{base,back})
            face(p(0,tall,z),p(board,tall,z),p(board,-tall,z),p(0,-tall,z),hide);
        for(float x:{0.f,board})
            face(p(x,tall,base),p(x,tall,back),p(x,-tall,back),p(x,-tall,base),rim);
        for(float sign:{-1.f,1.f}) {
            const float y=sign*tall;
            face(p(0,y,base),p(board,y,base),p(board,y,back),p(0,y,back),rim);
            for(int i=0;i<Book::cols;++i) {
                const auto a=Book::surface(float(i)/Book::cols,0),b=Book::surface(float(i+1)/Book::cols,0);
                face(p(a.x,sign*half,base),p(b.x,sign*half,base),
                     p(b.x,sign*half,b.z),p(a.x,sign*half,a.z),stock);
            }
        }
        const float edge=Book::surface(1,0).z;
        for(int i=0;i<24;++i) {
            const float a=std::lerp(base,edge,i/24.f),b=std::lerp(base,edge,(i+1)/24.f);
            face(p(width,half,a),p(width,-half,a),p(width,-half,b),p(width,half,b),i%4 ? stock : line);
        }
        if(side<0) face(p(0,tall,0),p(0,-tall,0),p(0,-tall,back),p(0,tall,back),hide);
        out.swap(parts[side<0 ? "FrontBoard" : "BackBoard"]);
    }
    // A ribbon emerges below the binding, behind the printed pages.
    face({.012f,-half+.002f,-.012f},{.025f,-half+.002f,-.012f},
         {.030f,-half-.014f,-.012f},{.017f,-half-.019f,-.012f},{140,28,34,0});
    out.swap(parts["Ribbon"]);
    const auto front=[&](float x,float y){return Vector3{-x,y,back-.0001f};};
    quad(front(0,tall),front(board,tall),front(board,-tall),front(0,-tall),
         uv(0,0),uv(1,0),uv(1,1),uv(0,1));
    out.swap(parts["Cover"]);
    for(int side:{-1,1}) {
        const auto p=[&](float u,float v) {
            auto q=Book::surface(u,v);
            if(side>0) return q;
            q.x=-q.x;
            return q;
        };
        for(int i=0;i<Book::cols;++i) {
            const float a=float(i)/Book::cols,b=float(i+1)/Book::cols;
            const float x=.5f+.5f*side*a,y=.5f+.5f*side*b,v=0;
            quad(p(a,0),p(b,0),p(b,1),p(a,1),uv(x,v),uv(y,v),uv(y,v+.5f),uv(x,v+.5f));
        }
        out.swap(parts[side<0 ? "LeftPage" : "RightPage"]);
    }
    auto& leaf=parts["Leaf"];
    const auto add=[&](int x,int y) {
        const float u=float(x)/Book::cols,v=float(y)/Book::rows;
        leaf.push_back({Book::surface(u,v),{0,0,1},uv(u,v),uint32_t(Book::index(x,y))});
    };
    for(int y=0;y<Book::rows;++y) for(int x=0;x<Book::cols;++x) {
        add(x,y); add(x+1,y); add(x+1,y+1);
        add(x,y); add(x+1,y+1); add(x,y+1);
    }
    return parts;
}
}

} // namespace SimulatorSandbox
