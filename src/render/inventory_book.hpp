#pragma once
#include "render/inventory.hpp"
#include "ui/bible.hpp"

namespace SimulatorSandbox {

namespace inventory {

// The hinge is the book's origin. Positive z faces the reader. A spread
// occupies one row of the ink atlas, two pages side-by-side.
struct BookMesh {
    using Book=workshop::Book;
    using Mesh=std::vector<workshop_ui::Vertex>;
    uint32_t first=0,cover=0,pages=0,leaf=0,end=0;
    Matrix model{};
    Pose pose{};

    static Color uv(float x,float y) {
        const auto tx=uint16_t(std::clamp(x,0.f,1.f)*65535+.5f),ty=uint16_t(std::clamp(y,0.f,1.f)*65535+.5f);
        return {uint8_t(tx>>8),uint8_t(tx),uint8_t(ty>>8),uint8_t(ty)};
    }

    void build(Mesh& out,const scripture::Bible& reader,const Carousel& ring,float w,float h) {
        const auto& book=reader.book;
        const float open=book.opening();
        const float angle=PI*(1-open),c=std::cos(angle),s=std::sin(angle);
        constexpr float width=Book::width;
        const auto hinge=[&](Vector3 p) {
            return Vector3{p.x*c+p.z*s,p.y,-p.x*s+p.z*c};
        };
        model=MatrixTranslate(-width*.5f*(1-open),0,0);
        const float lift=ring.open ? 0.f : book.lift();
        pose=ring.present(Item::bible,w,h,lift,{{w*.5f,h*.5f},reader.scale(w,h)});
        model=MatrixMultiply(model,MatrixRotateXYZ({std::lerp(-.21f,-.32f*(1-open),lift),
                                                    .31f*(1-lift),.10f*(1-lift)}));
        static const auto& asset=fbx::asset("book");
        first=uint32_t(out.size());
        for(const auto& v:asset.require("FrontBoard")) out.push_back({hinge(v.position),paintBytes(v.material)});
        for(auto tag:{"BackBoard","Ribbon"})
            for(const auto& v:asset.require(tag)) out.push_back({v.position,paintBytes(v.material)});
        cover=uint32_t(out.size());
        for(const auto& v:asset.require("Cover"))
            out.push_back({hinge(v.position),uv(v.material.x,v.material.y)});
        pages=uint32_t(out.size());
        for(int side:{-1,1}) {
            // Expose the destination underneath the lifting leaf, while
            // leaving the opposite page in place until the back lands.
            const int row=book.turning() ? int((book.next>book.spread)==(side>0)) : reader.restingRow();
            for(const auto& v:asset.require(side<0 ? "LeftPage" : "RightPage"))
                out.push_back({side<0 ? hinge(v.position) : v.position,uv(v.material.x,v.material.y+row*.5f)});
        }
        leaf=uint32_t(out.size());
        if(book.turning()) for(const auto& v:asset.require("Leaf")) {
            if(v.part>Book::index(Book::cols,Book::rows)) throw std::runtime_error("book.fbx: invalid Leaf binding");
            const int x=v.part%(Book::cols+1),y=v.part/(Book::cols+1);
            const auto rest=Book::surface(float(x)/Book::cols,float(y)/Book::rows);
            const auto point=Vector3Add(book.point(x,y),Vector3Subtract(v.position,rest));
            out.push_back({point,uv(v.material.x,v.material.y)});
        }
        end=uint32_t(out.size());
    }
};
} // namespace inventory

} // namespace SimulatorSandbox
