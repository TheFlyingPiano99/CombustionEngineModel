#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace SimulatorSandbox {

// The material field is continuous in workshop metres. Only contacted
// quarter-metre cells require state; distant terrain has no simulation cost.
class Mud {
public:
    // The local weather feed already interpolates rain rates. A film
    // forms on sealed surfaces even in light rain, while the soil holds
    // moisture longer. No per-tile state or updates on individual tires.
    struct Rain {
        float film=0,soil=0;
        float filmTarget=0,soilTarget=0;
        void observe(float mmPerHour) {
            filmTarget=1-std::exp(-.65f*mmPerHour);
            soilTarget=std::sqrt(std::min(1.f,mmPerHour/8));
            film=std::max(film,filmTarget);
            soil=std::max(soil,soilTarget);
        }
        void advance(float seconds,float travel) {
            // Forget the previous weather cell on a fast flight.
            if(film>filmTarget) film=filmTarget+(film-filmTarget)*std::exp(-seconds/65-travel/1500);
            if(soil>soilTarget) soil=soilTarget+(soil-soilTarget)*std::exp(-seconds/240-travel/1500);
        }
    };
    struct Ground {
        float height = 0, saturation = 0;
        bool paved = false, blocked = false;
        // On mapped water height is the bed, not the free surface.
        float waterDepth=0;
        bool nearWater=false;
        float gravel=0, puddleDepth=0; // gravel fraction and standing rain (m)
        // Distinguish finishes that share a tire friction model.
        enum Finish { standard, grass, concrete, rail } finish=standard;
    };
    struct Cell {
        int x = 0, y = 0;
        // Positive depth is a rut; negative depth is a displaced berm.
        float depth = 0, churn = 0, last = 0;
    };
    static constexpr int side = 128;
    static constexpr float spacing = .25f;
    static constexpr int samples=4, resolution=side*samples;
    static constexpr float sampleSpacing=spacing/samples;
    static constexpr float density_kgpm3 = 1650, yieldStress_Pa = 45000, cohesion_Pa = 11500;
    static constexpr float internalFrictionAngle_rad = .46f, thixotropyTime_s = 18;

private:
    // Same rotated, metre-space lattices and unsigned arithmetic as the
    // terrain shader. No tile-local seeds: crossing a tile cannot reset it.
    static std::uint32_t hash(int x,int y,std::uint32_t seed) {
        auto h=std::uint32_t(x)*0x9e3779b9u+std::uint32_t(y)*0x85ebca6bu+seed;
        h=(h^(h>>16))*0x7feb352du;
        h=(h^(h>>15))*0x846ca68bu;
        return h^(h>>16);
    }
    static float ease(float t) { return t*t*(3-2*t); }
    static float noise(float x,float y,float a,float b,std::uint32_t seed,float* pools=nullptr) {
        const float u=a*x+b*y,v=a*y-b*x;
        const int i=int(std::floor(u)),j=int(std::floor(v));
        const float s=ease(u-i),t=ease(v-j);
        const auto h00=hash(i,j,seed),h10=hash(i+1,j,seed),h01=hash(i,j+1,seed),h11=hash(i+1,j+1,seed);
        const auto blend=[&](auto value) {
            return std::lerp(std::lerp(value(h00),value(h10),s),std::lerp(value(h01),value(h11),s),t);
        };
        // Independent high bits select 5% of basin sites. Interpolate the
        // influence, not a thresholded mask with hard cell borders.
        if(pools) *pools=blend([](unsigned h){return float((h>>16)%20u==0);});
        return blend([](unsigned h){return float(h&65535u)*(2.f/65535.f)-1.f;});
    }
public:
    // Signed shore units are sixteenths of a map pixel. The inner apron
    // and submerged bed are gravel, fading to the native ground inland.
    static float gravelFraction(float bank) {
        return ease(std::clamp((bank+18.f)/14.f,0.f,1.f));
    }
    // Bounded to +/-32 mm. Different orientations and non-harmonic scales
    // keep the suspension from being excited at one repeating frequency.
    static float roughness(float x,float y) {
        const float broad=noise(x,y,.31f,.17f,11);
        const float mid=noise(x+.52f*broad,y-.41f*broad,.832f,-.126f,23);
        const float fine=noise(x+.14f*mid,y+.226f*mid,1.43f,-1.16f,37);
        return .018f*broad+.010f*mid+.004f*fine;
    }
    struct Moisture { float saturation,puddleDepth; };
    static Moisture moisture(float x,float y,float rain) {
        const float valley=noise(x,y,.039f,.019f,41);
        const float edge=noise(x,y,.216f,.34f,53);
        // Warp the middle scale with both the broad drainage pattern
        // and local irregularities so neighbouring patches can merge.
        float pools;
        const float hollow=noise(x+5*valley,y+1.15f*edge,.106f,-.063f,67,&pools);
        const float grain=noise(x,y,-.71f,.89f,79);
        const float dry=std::clamp(.34f+.27f*valley+.38f*hollow+.18f*edge+.065f*grain,.08f,1.f);
        const float wet=std::min(1.f,dry+.34f*rain);
        const float pool=ease(std::clamp((pools-.19f)/.50f,0.f,1.f));
        return {wet,.5f*std::max(0.f,wet-.77f)*pool};
    }
    static int index(float metres) { return int(std::floor(metres/spacing)); }
    static unsigned slot(int x, int y) { return (unsigned(y)&(side-1))*side+(unsigned(x)&(side-1)); }

    // Pressure-sinkage law over a firm substrate. Shear remoulds the
    // soil; strength recovers between passes, compaction does not.
    float compress(float x,float y,float time,float dt,float saturation,float pressure,float slip,
                   float forwardX=1,float forwardY=0) {
        const int i=index(x),j=index(y);
        if(pressure<=0) {
            const auto* old=rut(i,j);
            return old ? old->depth : 0;
        }
        if (cells.empty()) cells.resize(side*side);
        auto& c=cell(i,j);
        c.churn *= std::exp(-(time-c.last)/thixotropyTime_s);
        c.last=time;
        c.churn+=std::min(1.f,dt*slip*4.f)*(1-c.churn);
        const float excess=std::max(0.f,pressure-yieldStress_Pa*(2-saturation-c.churn));
        const float soft=saturation*saturation;
        const float target=std::min(.34f,soft*(.03f+excess/900000.f+.14f*c.churn));
        const float cut=std::max(0.f,target-c.depth)*std::min(1.f,dt*(7+slip));
        c.depth+=cut;
        // Squeeze wet soil out to either side of the tread. The rest
        // compacts; a crossing wheel can flatten the bank again.
        if(cut>0) {
            imprint(x,y,forwardX,forwardY,cut,saturation);
            const int dx=int(std::round(-forwardY)),dy=int(std::round(forwardX));
            for(int sign:{-1,1}) {
                auto& bank=cell(i+sign*dx,j+sign*dy);
                bank.depth=std::max(-.09f,bank.depth-.32f*cut*saturation);
            }
        }
        return c.depth;
    }
    const Cell* rut(int x,int y) const {
        if(cells.empty()) return nullptr;
        const auto& c=cells[slot(x,y)];
        return c.x==x && c.y==y && std::abs(c.depth)>.002f ? &c : nullptr;
    }
    // Signed 3 mm steps cover the full 34 cm rut depth without flattening
    // deep tracks. Four adjacent samples per atlas word. The same
    // toroidal address is used in the shader, including at negative x/y.
    bool hasTracks() const { return !relief.empty(); }
    void writeTracks(std::uint32_t* dst,float x,float y) const {
        std::fill_n(dst,resolution*resolution/samples,0u);
        const int cx=index(x),cy=index(y);
        for(const auto offset:activeBlocks) {
            const auto& block=relief[offset];
            if(!block.used || std::abs(block.x-cx)>=side/2 || std::abs(block.y-cy)>=side/2) continue;
            auto* row=dst+(offset/side)*samples*side+offset%side;
            if(block.dirty) for(int j=0;j<samples;++j) {
                std::uint32_t packed=0;
                for(int i=0;i<samples;++i) {
                    const int value=int(std::round(block.height[j][i]/.003f));
                    packed|=std::uint32_t(value&255)<<(8*i);
                }
                block.packed[j]=packed;
            }
            block.dirty=false;
            for(int j=0;j<samples;++j) row[j*side]=block.packed[j];
        }
    }
private:
    // Keep visual detail independent of the contact solver: a footprint
    // can cross a wrapped cell boundary without modifying tire support.
    struct Relief {
        int x{},y{};
        bool used=false;
        float height[samples][samples]{};
        mutable bool dirty=true;
        mutable std::uint32_t packed[samples]{};
    };
    std::vector<Relief> relief;
    std::vector<unsigned> activeBlocks;
    void imprint(float x,float y,float fx,float fy,float cut,float wet) {
        if(cut<1e-7f) return;
        if(relief.empty()) relief.resize(side*side);
        // Sweep a soft tread and two shoulders at the actual substep
        // position. Integrate cuts, not the full depth on every pass.
        const int ix=int(std::floor(x/sampleSpacing)),iy=int(std::floor(y/sampleSpacing));
        const auto square=[](float v){return v*v;};
        for(int j=iy-4;j<=iy+4;++j) for(int i=ix-4;i<=ix+4;++i) {
            const float dx=(i+.5f)*sampleSpacing-x,dy=(j+.5f)*sampleSpacing-y;
            const float along=(dx*fx+dy*fy)/.22f;
            const float across=std::abs(dy*fx-dx*fy);
            const float span=1-square(along);
            if(span<=0) continue;
            const float tread=square(std::max(0.f,span-square(across/.16f)));
            const float bank=square(std::max(0.f,span-square((across-.19f)/.09f)));
            if(tread+bank==0) continue;
            const int bx=int(std::floor(float(i)/samples)),by=int(std::floor(float(j)/samples));
            auto& block=relief[slot(bx,by)];
            if(!block.used) activeBlocks.push_back(slot(bx,by));
            block.dirty=true;
            if(!block.used || block.x!=bx || block.y!=by) block={bx,by,true};
            auto& h=block.height[j-by*samples][i-bx*samples];
            h=std::clamp(h+cut*(.48f*wet*bank-tread),-.34f,.09f);
        }
    }

    Cell& cell(int x,int y) {
        auto& c=cells[slot(x,y)];
        if(c.x!=x || c.y!=y) c={x,y};
        return c;
    }
    std::vector<Cell> cells;
};

} // namespace SimulatorSandbox
