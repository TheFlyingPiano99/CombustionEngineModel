namespace bridge_layout {
// A bay is scaled by the same half-span in X and Z, so the opening
// stays circular even on narrow tracks and wide carriageways.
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

void stoneModels(Mesh& vault,Mesh& parapet) {
    constexpr Vector4 mortar{.22f,.205f,.174f,-9},wall{.43f,.39f,.31f,-9};
    constexpr Vector4 coping{.64f,.58f,.47f,-9};
    constexpr Vector4 blocks[]={{.50f,.46f,.38f,-9},{.56f,.50f,.41f,-9},
                                {.46f,.43f,.37f,-9},{.58f,.54f,.46f,-9}};
    constexpr int stones=21;
    constexpr float outer=.96f;
    const auto arc=[](float t,float radius,float side) {
        const float angle=(t-.5f)*std::numbers::pi_v<float>;
        return Vector3{radius*std::sin(angle),side,radius*std::cos(angle)-1};
    };
    // Both spandrels, radial voussoirs and the full underside. The joints
    // own their own strips instead of overlapping the stone faces.
    const auto slice=[&](float a,float b,Vector4 stone) {
        quad(vault,arc(a,openingRadius,-1),arc(a,openingRadius,1),
                   arc(b,openingRadius,1),arc(b,openingRadius,-1),stone);
        for(float side:{-1.f,1.f}) {
            const float l=side<0 ? a : b,r=side<0 ? b : a;
            const auto p=arc(l,outer,side),q=arc(r,outer,side);
            quad(vault,arc(l,openingRadius,side),arc(r,openingRadius,side),q,p,stone);
            quad(vault,p,q,{q.x,side,0},{p.x,side,0},wall);
        }
    };
    for(int i=0;i<stones;++i) {
        const float end=(i+1.f)/stones;
        const float joint=i+1==stones ? end : (i+.95f)/stones;
        slice(float(i)/stones,joint,i==stones/2 ? coping : blocks[(i*3+i/3)%4]);
        if(joint<end) slice(joint,end,mortar);
    }
    for(float side:{-1.f,1.f}) {
        for(float end:{-1.f,1.f}) {
            const float l=side*end<0 ? end*outer : end;
            const float r=side*end<0 ? end : end*outer;
            quad(vault,{l,side,-1},{r,side,-1},{r,side,0},{l,side,0},wall);
        }
        quad(vault,{side,-side,-1},{side,side,-1},{side,side,0},{side,-side,0},wall);
    }
    // Only the top edge of the spandrel follows the deck chord. Leave
    // the circular opening and its masonry ring unsheared.
    for(auto& v:vault) if(v.position.z<0) v.material.w=-9.5f;
    // Stagger the courses on a recessed mortar core. In the vertex shader
    // every block follows the panel grade, including the capstones.
    box(parapet,{0,0,-.16f},{1,.82f,.83f},mortar);
    for(int row=0;row<3;++row) {
        const int count=row==1 ? 7 : 6;
        const float step=2.f/count;
        for(int i=0;i<count;++i) {
            const float x=-1+(i+.5f)*step;
            if(row==2) box(parapet,{x,0,.84f},{step*.493f,1,.16f},coping);
            else box(parapet,{x,0,-.58f+.84f*row},{step*.493f,.92f,.403f},blocks[(i+2*row)%4]);
        }
    }
}
} // namespace bridge_layout
