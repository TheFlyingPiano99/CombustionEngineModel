#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace workshop {
// A translating, world-axis patch. Store *world* velocities: incoming cells
// are still canal water, not water travelling at the launch's speed. Shifting
// by whole cells preserves both the wake and its orientation through a turn.
class CanalWater {
public:
    static constexpr int side = 57;
    static constexpr float dx = .25f, depth = 1.2f;
    struct Cell { float u{}, v{}, height{}; }; // m/s and m above calm level
    float left() const { return ox*dx; }
    float bottom() const { return oy*dx; }
    Cell at(int i,int j) const { return water[j*side+i]; }
    Cell sample(float x,float y) const { return interpolate((x-left())/dx,(y-bottom())/dx); }

    // Incident canal swell plus the locally solved wake. These are
    // travelling linear gravity waves, not oscillators on the boat. The
    // hull and renderer sample the same world phases across grid shifts.
    Cell surface(float x,float y,float time) const {
        auto w=sample(x,y);
        const auto wave=[&](float kx,float ky,float amplitude,float phase) {
            const float k=std::hypot(kx,ky);
            const float omega=std::sqrt(9.81f*k*std::tanh(k*depth));
            const float eta=amplitude*std::sin(kx*x+ky*y-omega*time+phase);
            const float flow=omega*eta/(k*k*depth);
            w.height+=eta;
            w.u+=kx*flow;
            w.v+=ky*flow;
        };
        wave(.88f,.43f,.029f,0);
        wave(-.51f,1.31f,.018f,1.9f);
        wave(-1.85f,-.37f,.009f,3.8f);
        return w;
    }

    void follow(float x,float y) {
        const int nx = int(std::round(x/dx))-side/2, ny = int(std::round(y/dx))-side/2;
        if (ox==nx && oy==ny) return;
        for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
            const int a=i+nx-ox,b=j+ny-oy;
            next[j*side+i] = a>=0 && a<side && b>=0 && b<side ? at(a,b) : Cell{};
        }
        water.swap(next);
        ox=nx; oy=ny;
    }

    // Reaction to an external force. Bilinear weights conserve the applied
    // horizontal impulse across the four receiving water columns.
    void impulse(float x,float y,float ix,float iy) {
        const float a=(x-left())/dx,b=(y-bottom())/dx;
        if (a<0 || b<0 || a>=side-1 || b>=side-1) return;
        const int i=int(a),j=int(b);
        for (int r=0;r<=1;++r) for (int c=0;c<=1;++c) {
            auto& w=water[(j+r)*side+i+c];
            const float scale=(c ? a-i : 1-(a-i))*(r ? b-j : 1-(b-j))/(1000*dx*dx*depth);
            w.u+=ix*scale; w.v+=iy*scale;
        }
    }

    // Semi-Lagrangian transport followed by a staggered pressure gradient
    // and conservative linearised shallow-water continuity step. The CFL
    // limit is dx/sqrt(2*g*depth); take less than half that for bank cells.
    void advance(float dt) {
        while (dt>0) {
            const float step=std::min(dt,.02f);
            dt-=step;
            for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
                const auto w=at(i,j);
                next[j*side+i]=interpolate(i-w.u*step/dx,j-w.v*step/dx);
            }
            water.swap(next);
            for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
                auto& w=water[j*side+i];
                const float x=left()+dx*i;
                if (x<0 || x>88) { w={}; continue; }
                // Slip walls on real quays; sponge out radiating waves at
                // the artificial open edge so they don't return to the boat.
                const float edge=std::min({i,j,side-1-i,side-1-j});
                const float damp=std::exp(-step*(.35f+4*std::max(0.f,5-edge)));
                const float g=9.81f*step/dx;
                w.u = x>=88 || i==side-1 ? 0 : damp*(w.u-g*(at(i+1,j).height-w.height));
                w.v = j==side-1 ? 0 : damp*(w.v-g*(at(i,j+1).height-w.height));
            }
            for (int j=1;j<side-1;++j) for (int i=1;i<side-1;++i) {
                auto& w=water[j*side+i];
                const float div=(w.u-at(i-1,j).u+w.v-at(i,j-1).v)/dx;
                w.height=std::clamp(w.height-step*depth*div,-.25f,.25f);
            }
        }
    }
private:
    int ox=0,oy=0;
    std::vector<Cell> water=std::vector<Cell>(side*side), next=std::vector<Cell>(side*side);
    Cell interpolate(float a,float b) const {
        if (a<0 || b<0 || a>=side-1 || b>=side-1) return {};
        const int i=int(a), j=int(b);
        const auto mix=[](Cell x,Cell y,float f) {
            return Cell{x.u+(y.u-x.u)*f,x.v+(y.v-x.v)*f,x.height+(y.height-x.height)*f};
        };
        return mix(mix(at(i,j),at(i+1,j),a-i),mix(at(i,j+1),at(i+1,j+1),a-i),b-j);
    }
};
}
