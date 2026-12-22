#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include "workshop/canal_waves.hpp"

namespace workshop {
// A translating, world-axis patch. Incoming cells carry ambient waves
// rather than water travelling at the launch's speed. Shifting
// by whole cells preserves both the wake and its orientation through a turn.
class CanalWater {
public:
    static constexpr int side = 57;
    static constexpr float dx = .25f, depth = CanalWaves::depth;
    struct Cell { float u{}, v{}, height{}; }; // m/s and m above calm level
    float left() const { return ox*dx; }
    float bottom() const { return oy*dx; }
    Breeze breeze = Breeze::at(0);
    CanalWaves waves;
    float time = 0;

    explicit CanalWater(Breeze initial = Breeze::at(0)) : breeze(initial) {
        waves.drive(initial,1);
        updateIncident();
    }

    // When moored only the analytic field is visible. The first follow()
    // on departure places the grid around the launch at the current phase.
    void weather(double seconds,bool moored) {
        breeze=Breeze::at(seconds);
        if (moored) {
            time=float(seconds);
            waves.drive(breeze,1);
        }
    }

    // Only the disturbance is transported when the grid shifts. The incident
    // field is defined in world space including the newly uncovered cells.
    Cell sample(float x,float y) const { return interpolate((x-left())/dx,(y-bottom())/dx); }
    Cell surfaceCell(int i,int j) const {
        const auto w=at(i,j), a=incident[j*side+i];
        return {w.u+a.u,w.v+a.v,w.height+a.height};
    }

    // Reconstruct even sub-cell wind ripples at the hull, float and screw.
    Cell surface(float x,float y) const {
        auto w=sample(x,y);
        for (const auto& m : waves.modes) {
            const float eta=m.amplitude*std::sin(m.kx*x+m.ky*y-m.omega*time+m.phase);
            w.height+=eta;
            w.u+=m.kx*m.velocityScale*eta;
            w.v+=m.ky*m.velocityScale*eta;
        }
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
        updateIncident();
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
            // Split the linear wave evolution from the nonlinear transport.
            // Advect the TOTAL velocity and elevation, including the waves.
            // Subtract the unadvected reference before solving pressure and
            // continuity: its dispersive linear evolution is already exact.
            for (int n=0;n<side*side;++n) {
                auto& w=water[n];
                const auto a=incident[n];
                w.u+=a.u; w.v+=a.v; w.height+=a.height;
            }
            for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
                const auto w=at(i,j), a=incident[j*side+i];
                const auto moved=interpolate(std::clamp(i-w.u*step/dx,0.f,float(side-1)),
                                             std::clamp(j-w.v*step/dx,0.f,float(side-1)));
                next[j*side+i]={moved.u-a.u,moved.v-a.v,moved.height-a.height};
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
            time+=step;
            waves.drive(breeze,1-std::exp(-step/6.f));
            updateIncident();
        }
    }
private:
    Cell at(int i,int j) const { return water[j*side+i]; }
    std::vector<Cell> incident=std::vector<Cell>(side*side);
    void updateIncident() {
        std::fill(incident.begin(),incident.end(),Cell{});
        // Exact cell averages of the incident height and depth-averaged
        // orbital flow. Short ripples must not alias into metre-scale waves.
        const auto sinc=[](float x) { return x==0 ? 1.f : std::sin(x)/x; };
        for (const auto& m : waves.modes) {
            const float amp=m.amplitude*sinc(.5f*m.kx*dx)*sinc(.5f*m.ky*dx);
            const float cs=std::cos(m.kx*dx), sn=std::sin(m.kx*dx);
            for (int j=0;j<side;++j) {
                const float phase=m.kx*left()+m.ky*(bottom()+j*dx)-m.omega*time+m.phase;
                float a=amp*std::sin(phase), b=amp*std::cos(phase);
                for (int i=0;i<side;++i) {
                    auto& w=incident[j*side+i];
                    w.height+=a;
                    w.u+=a*m.kx*m.velocityScale;
                    w.v+=a*m.ky*m.velocityScale;
                    const float old=a;
                    a=cs*a+sn*b;
                    b=cs*b-sn*old;
                }
            }
        }
        // Cancel normal flow at either solid quay (u lives on the +x face).
        for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
            const float x=left()+i*dx;
            auto& w=incident[j*side+i];
            if (x<0 || x>88) w={};
            else if (x>=88) w.u=0;
        }
    }

    int ox=0,oy=0;
    std::vector<Cell> water=std::vector<Cell>(side*side), next=std::vector<Cell>(side*side);
    Cell interpolate(float a,float b) const {
        if (a<0 || b<0 || a>side-1 || b>side-1) return {};
        const int i=std::min(int(a),side-2), j=std::min(int(b),side-2);
        const auto mix=[](Cell x,Cell y,float f) {
            return Cell{x.u+(y.u-x.u)*f,x.v+(y.v-x.v)*f,x.height+(y.height-x.height)*f};
        };
        return mix(mix(at(i,j),at(i+1,j),a-i),mix(at(i,j+1),at(i+1,j+1),a-i),b-j);
    }
};
}
