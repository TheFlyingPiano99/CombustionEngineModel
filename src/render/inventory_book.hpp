#pragma once
#include "render/inventory.hpp"
#include "ui/bible.hpp"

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
        const auto tx=uint16_t(x*65535+.5f),ty=uint16_t(y*65535+.5f);
        return {uint8_t(tx>>8),uint8_t(tx),uint8_t(ty>>8),uint8_t(ty)};
    }

    void build(Mesh& out,const scripture::Bible& reader,const Carousel& ring,float w,float h) {
        const auto& book=reader.book;
        const float open=book.opening();
        const float angle=PI*(1-open),c=std::cos(angle),s=std::sin(angle);
        constexpr float width=Book::width,half=Book::height*.5f;
        const auto hinge=[&](Vector3 p) {
            return Vector3{p.x*c+p.z*s,p.y,-p.x*s+p.z*c};
        };
        model=MatrixTranslate(-width*.5f*(1-open),0,0);
        if(ring.open) {
            pose=ring.pose(Item::bible,w,h);
            pose.scale*=1.24f;
            model=MatrixMultiply(model,MatrixRotateXYZ({-.21f,.31f,.10f}));
        } else {
            pose={{w*.5f,h*std::lerp(1.48f,.5f,book.lift())},reader.scale(w,h)};
            model=MatrixMultiply(model,MatrixRotateX(-.32f*(1-open)));
        }
        const auto quad=[&](Vector3 a,Vector3 b,Vector3 d,Vector3 e,Color ca,Color cb,Color cd,Color ce) {
            out.insert(out.end(),{{a,ca},{b,cb},{d,cd},{a,ca},{d,cd},{e,ce}});
        };
        const auto face=[&](Vector3 a,Vector3 b,Vector3 d,Vector3 e,Color color) {
            quad(a,b,d,e,color,color,color,color);
        };
        first=uint32_t(out.size());
        constexpr Color hide{30,30,36,9},rim{48,44,44,12},stock{232,208,161,0},line{189,149,95,0};
        constexpr float board=width+.005f,tall=half+.005f,base=-.030f,back=-.035f;
        for(int side:{-1,1}) {
            const auto p=[&](float x,float y,float z) {
                return side==1 ? Vector3{x,y,z} : hinge({-x,y,z});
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
        }
        // A ribbon emerges below the binding, behind the printed pages.
        face({.012f,-half+.002f,-.012f},{.025f,-half+.002f,-.012f},
             {.030f,-half-.014f,-.012f},{.017f,-half-.019f,-.012f},{140,28,34,0});

        cover=uint32_t(out.size());
        const auto front=[&](float x,float y){return hinge({-x,y,back-.0001f});};
        quad(front(0,tall),front(board,tall),front(board,-tall),front(0,-tall),
             uv(0,0),uv(1,0),uv(1,1),uv(0,1));

        pages=uint32_t(out.size());
        for(int side:{-1,1}) {
            // Expose the destination underneath the lifting leaf, while
            // leaving the opposite page in place until the back lands.
            const int row=book.turning() ? int((book.next>book.spread)==(side>0)) : reader.restingRow();
            const auto p=[&](float u,float v) {
                auto q=Book::surface(u,v);
                if(side>0) return q;
                q.x=-q.x;
                return hinge(q);
            };
            for(int i=0;i<Book::cols;++i) {
                const float a=float(i)/Book::cols,b=float(i+1)/Book::cols;
                const float x=.5f+.5f*side*a,y=.5f+.5f*side*b,v=row*.5f;
                quad(p(a,0),p(b,0),p(b,1),p(a,1),uv(x,v),uv(y,v),uv(y,v+.5f),uv(x,v+.5f));
            }
        }
        leaf=uint32_t(out.size());
        if(book.turning()) for(int y=0;y<Book::rows;++y) for(int x=0;x<Book::cols;++x) {
            const auto tex=[](int i,int j){return uv(float(i)/Book::cols,float(j)/Book::rows);};
            quad(book.point(x,y),book.point(x+1,y),book.point(x+1,y+1),book.point(x,y+1),
                 tex(x,y),tex(x+1,y),tex(x+1,y+1),tex(x,y+1));
        }
        end=uint32_t(out.size());
    }
};
} // namespace inventory
