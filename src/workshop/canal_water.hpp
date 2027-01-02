#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>
#include "common/geometry.hpp"
#include "workshop/canal_waves.hpp"

namespace SimulatorSandbox {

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
    double time = 0;
    Vector2 current() const { return drift; }
    // A reach is much larger than the 14 m patch. Don't resample the
    // map (or poll a download) for every panel or CFD substep.
    void updateCurrent(float x,float y,const auto& lookup) {
        const float distance2=(x-query.x)*(x-query.x)+(y-query.y)*(y-query.y);
        if(queried && time>=queryTime && time-queryTime<.5 && distance2<9) return;
        target=lookup(x,y);
        if(!std::isfinite(target.x) || !std::isfinite(target.y)) target={};
        if(!queried || distance2>side*dx*side*dx) drift=target;
        query={x,y};
        queryTime=time;
        queried=true;
    }

    // At Unix-epoch magnitudes float seconds skip entire minutes. Reduce
    // the phase in double before adding local coordinates or uploading it.
    float phaseAt(const CanalWaves::Mode& mode) const {
        return float(std::remainder(mode.phase-mode.omega*time,6.283185307179586));
    }

    explicit CanalWater(Breeze initial = Breeze::at(0)) : breeze(initial) {
        waves.drive(initial,1);
        updateIncident();
    }

    // When moored only the analytic field is visible. The first follow()
    // on departure places the grid around the launch at the current phase.
    void weather(double seconds,bool moored,std::optional<Breeze> measured={}) {
        const auto wind=measured.value_or(Breeze::at(seconds));
        const bool changed=wind.x!=breeze.x || wind.y!=breeze.y;
        breeze=wind;
        if(moored) {
            if(seconds>time && seconds-time<1) transportCurrent(float(seconds-time));
            time=seconds;
        }
        if(moored || (measured && changed)) {
            waves.drive(breeze,1);
            // A stationary patch does not necessarily shift on boarding.
            // Its cached incident field must match the new spectrum too.
            updateIncident();
        }
    }

    // The local shallow-water solver only resolves short wake modes.
    // Limit their active column to keep the explicit CFL step stable in
    // deep water. Incident modes use the full finite-depth dispersion.
    float activeDepth() const { return std::clamp(waves.waterDepth,.4f,3.5f); }

    // Only the disturbance is transported when the grid shifts. The incident
    // field is defined in world space including the newly uncovered cells.
    Cell sample(float x,float y) const { return interpolate((x-left())/dx,(y-bottom())/dx); }
    // Interpolate the cell-averaged incident field for immersed elements.
    // Sub-cell capillary waves should not excite the entire vehicle.
    Cell resolved(float x,float y) const {
        float a=(x-left())/dx,b=(y-bottom())/dx;
        if(a<0 || b<0 || a>side-1 || b>side-1) return surface(x,y);
        const auto w=interpolate(a,b), wave=interpolate(a,b,&incident);
        const auto flow=localCurrent(int(a+.5f),int(b+.5f));
        return {w.u+wave.u+flow.x,w.v+wave.v+flow.y,w.height+wave.height};
    }
    Cell disturbanceCell(int i,int j) const { return at(i,j); }
    Cell surfaceCell(int i,int j) const {
        const auto w=at(i,j), a=incident[j*side+i];
        const auto flow=localCurrent(i,j);
        return {w.u+a.u+flow.x,w.v+a.v+flow.y,w.height+a.height};
    }

    // Reconstruct even sub-cell wind ripples at the hull, float and screw.
    Cell surface(float x,float y) const {
        auto w=sample(x,y);
        const auto flow=bounded ? localCurrent(int(std::round((x-left())/dx)),int(std::round((y-bottom())/dx))) : drift;
        w.u+=flow.x;
        w.v+=flow.y;
        for (const auto& m : waves.modes) {
            const float eta=m.amplitude*m.depthGain*std::sin(m.kx*x+m.ky*y+phaseAt(m));
            w.height+=eta;
            w.u+=m.kx*m.velocityScale*eta;
            w.v+=m.ky*m.velocityScale*eta;
        }
        return w;
    }

    void setDepth(float meters) {
        const float old=waves.waterDepth;
        waves.setDepth(meters,time);
        if(old!=waves.waterDepth) updateIncident();
    }
    void translate(float east,float north) {
        ox+=int(std::round(east/dx));
        oy+=int(std::round(north/dx));
        for(auto& m:waves.modes)
            m.phase=float(std::remainder(m.phase-double(m.kx)*east-double(m.ky)*north,6.283185307179586));
        updateIncident();
    }

    void follow(float x,float y) {
        const int nx = int(std::round(x/dx))-side/2, ny = int(std::round(y/dx))-side/2;
        if (ox==nx && oy==ny) return;
        for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
            const int a=i+nx-ox,b=j+ny-oy;
            const bool inside=a>=0 && a<side && b>=0 && b<side;
            next[j*side+i] = inside ? at(a,b) : Cell{};
            if(bounded) nextDry[j*side+i]=inside && dry[b*side+a];
        }
        water.swap(next);
        if(bounded) dry.swap(nextDry);
        ox=nx; oy=ny;
        updateIncident();
    }

    bool hasBanks() const { return bounded; }

    // Sample the signed map mask more finely than a map texel without
    // projecting every 25 cm cell to geodetic coordinates each frame.
    void setBanks(const auto& coverage) {
        constexpr int stride=7, n=(side-1)/stride+1;
        static_assert((side-1)%stride==0);
        float bank[n][n];
        bounded=false;
        for(int j=0;j<n;++j) for(int i=0;i<n;++i) {
            bank[j][i]=coverage(left()+i*stride*dx,bottom()+j*stride*dx);
            bounded|=bank[j][i]<.5f;
        }
        if(!bounded) return;
        for(int j=0;j<side;++j) for(int i=0;i<side;++i) {
            int x=std::min(n-2,i/stride),y=std::min(n-2,j/stride);
            float u=float(i)/stride-x,v=float(j)/stride-y;
            dry[j*side+i]=std::lerp(std::lerp(bank[y][x],bank[y][x+1],u),
                                    std::lerp(bank[y+1][x],bank[y+1][x+1],u),v)<.5f;
            // The hull can sample a newly dry cell before the next step.
            if(dry[j*side+i]) water[j*side+i]={};
        }
    }

    // Swept volume is the moving solid boundary in the continuity equation.
    // Deposit signed m³ with a normalized quadratic kernel, not a prescribed
    // wake shape. A rising stern and an advancing bow have opposite signs.
    void displace(float x,float y,float volume) {
        const float a=(x-left())/dx,b=(y-bottom())/dx;
        const int i=int(a+.5f),j=int(b+.5f);
        if(i<1 || j<1 || i>=side-1 || j>=side-1) return;
        const auto weights=[](float d) {
            return std::array{.5f*(.5f-d)*(.5f-d),.75f-d*d,.5f*(.5f+d)*(.5f+d)};
        };
        const auto wx=weights(a-i),wy=weights(b-j);
        for(int r=0;r<3;++r) for(int c=0;c<3;++c)
            water[(j+r-1)*side+i+c-1].height+=volume*wx[c]*wy[r]/(dx*dx);
    }

    // Reaction to an external force. Bilinear weights conserve the applied
    // horizontal impulse across the four receiving water columns.
    void impulse(float x,float y,float ix,float iy) {
        const float a=(x-left())/dx,b=(y-bottom())/dx;
        if (a<0 || b<0 || a>=side-1 || b>=side-1) return;
        const int i=int(a),j=int(b);
        for (int r=0;r<=1;++r) for (int c=0;c<=1;++c) {
            auto& w=water[(j+r)*side+i+c];
            const float scale=(c ? a-i : 1-(a-i))*(r ? b-j : 1-(b-j))/(1000*dx*dx*activeDepth());
            w.u+=ix*scale; w.v+=iy*scale;
        }
    }

    // Semi-Lagrangian transport followed by a staggered pressure gradient
    // and conservative linearised shallow-water continuity step. The CFL
    // limit is dx/sqrt(2*g*depth); take less than half that for bank cells.
    void advance(float dt) {
        while (dt>0) {
            const float column=activeDepth();
            const float step=std::min({dt,.02f,.5f*dx/std::sqrt(2*9.81f*column)});
            dt-=step;
            transportCurrent(step);
            // Store only perturbations, so open edges admit the background
            // current without damping it or making a step in water height.
            // Transport incident waves analytically (phase) and subtract
            // that same, current-only departure from the nonlinear solve.
            for (int n=0;n<side*side;++n) {
                auto& w=water[n];
                if(bounded && dry[n]) { w={}; continue; }
                const auto a=incident[n];
                w.u+=a.u; w.v+=a.v; w.height+=a.height;
            }
            for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
                if(bounded && dry[j*side+i]) { next[j*side+i]={}; continue; }
                const auto w=at(i,j);
                const auto flow=localCurrent(i,j);
                const auto back=[&](float x,float u){return std::clamp(x-u*step/dx,0.f,float(side-1));};
                const auto moved=interpolate(back(i,w.u+flow.x),back(j,w.v+flow.y));
                const auto a=flow.x==0 && flow.y==0 ? incident[j*side+i] :
                    interpolate(back(i,flow.x),back(j,flow.y),&incident);
                next[j*side+i]={moved.u-a.u,moved.v-a.v,moved.height-a.height};
            }
            water.swap(next);
            for (int j=0;j<side;++j) for (int i=0;i<side;++i) {
                auto& w=water[j*side+i];
                // Open edges travel with the hull, not the original berth.
                const float edge=std::min({i,j,side-1-i,side-1-j});
                const float damp=std::exp(-step*(.35f+4*std::max(0.f,5-edge)));
                const float g=9.81f*step/dx;
                // Staggered velocities are face fluxes. Close both sides
                // of a dry cell, retaining reflective banks, not a drain.
                const int k=j*side+i;
                w.u = i==side-1 || (bounded && (dry[k] || dry[k+1])) ? 0 :
                      damp*(w.u-g*(at(i+1,j).height-w.height));
                w.v = j==side-1 || (bounded && (dry[k] || dry[k+side])) ? 0 :
                      damp*(w.v-g*(at(i,j+1).height-w.height));
            }
            for (int j=1;j<side-1;++j) for (int i=1;i<side-1;++i) {
                auto& w=water[j*side+i];
                const float div=(w.u-at(i-1,j).u+w.v-at(i,j-1).v)/dx;
                w.height=std::clamp(w.height-step*column*div,-.25f,.25f);
            }
            time+=step;
            waves.drive(breeze,1-std::exp(-step/6.f));
            updateIncident();
        }
    }
private:
    bool bounded=false;
    Vector2 drift{},target{},query{};
    bool queried=false;
    double queryTime=0;
    Vector2 localCurrent(int i,int j) const {
        if(!bounded || i<0 || j<0 || i>=side || j>=side) return drift;
        const int k=j*side+i;
        if(dry[k]) return {};
        // Suppress only the normal component next to a solid bank.
        return {(i && dry[k-1]) || (i+1<side && dry[k+1]) ? 0.f : drift.x,
                (j && dry[k-side]) || (j+1<side && dry[k+side]) ? 0.f : drift.y};
    }
    void transportCurrent(float dt) {
        const float blend=1-std::exp(-dt/1.5f);
        drift.x=std::lerp(drift.x,target.x,blend);
        drift.y=std::lerp(drift.y,target.y,blend);
        if(drift.x==0 && drift.y==0) return;
        for(auto& m:waves.modes)
            m.phase=float(std::remainder(m.phase-(double(m.kx)*drift.x+double(m.ky)*drift.y)*dt,
                                         6.283185307179586));
    }
    std::array<unsigned char,side*side> dry{},nextDry{};
    Cell at(int i,int j) const { return water[j*side+i]; }
    std::vector<Cell> incident=std::vector<Cell>(side*side);
    void updateIncident() {
        std::fill(incident.begin(),incident.end(),Cell{});
        // A cell average attenuates but does not remove frequencies above
        // Nyquist. Keep the 11-16 cm capillary waves in surface() and the
        // fragment shader, not in the 25 cm grid or its displaced mesh.
        const auto sinc=[](float x) { return x==0 ? 1.f : std::sin(x)/x; };
        for (const auto& m : waves.modes) {
            if(m.k*dx>=3.14159265f) continue;
            const float amp=m.amplitude*m.depthGain*sinc(.5f*m.kx*dx)*sinc(.5f*m.ky*dx);
            const float cs=std::cos(m.kx*dx), sn=std::sin(m.kx*dx);
            const float offset=phaseAt(m);
            for (int j=0;j<side;++j) {
                const float phase=m.kx*left()+m.ky*(bottom()+j*dx)+offset;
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
    }

    int ox=0,oy=0;
    std::vector<Cell> water=std::vector<Cell>(side*side), next=std::vector<Cell>(side*side);
    Cell interpolate(float a,float b,const std::vector<Cell>* field=nullptr) const {
        if (a<0 || b<0 || a>side-1 || b>side-1) return {};
        const int i=std::min(int(a),side-2), j=std::min(int(b),side-2);
        const auto mix=[](Cell x,Cell y,float f) {
            return Cell{x.u+(y.u-x.u)*f,x.v+(y.v-x.v)*f,x.height+(y.height-x.height)*f};
        };
        const auto& cells=field?*field:water;
        const auto k=j*side+i;
        return mix(mix(cells[k],cells[k+1],a-i),mix(cells[k+side],cells[k+side+1],a-i),b-j);
    }
};
}

} // namespace SimulatorSandbox
