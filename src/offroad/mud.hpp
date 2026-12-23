#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

// The material field is continuous in workshop metres. Only contacted
// quarter-metre cells require state; distant terrain has no simulation cost.
class Mud {
public:
    struct Ground {
        float height = 0, saturation = 0;
        bool paved = false, blocked = false;
        // On mapped water height is the bed, not the free surface.
        float waterDepth=0;
        bool nearWater=false;
    };
    struct Cell {
        int x = 0, y = 0;
        // Positive depth is a rut; negative depth is a displaced berm.
        float depth = 0, churn = 0, last = 0;
    };
    static constexpr int side = 128;
    static constexpr float spacing = .25f;
    static constexpr float density_kgpm3 = 1650, yieldStress_Pa = 45000, cohesion_Pa = 11500;
    static constexpr float internalFrictionAngle_rad = .46f, thixotropyTime_s = 18;

    static float moisture(float x, float y, float rain) {
        // Also used by the near-field surface painter.
        const float hollows = std::sin(.23f*x + .18f*y) * std::cos(.29f*y - .07f*x);
        return std::clamp(.39f + .47f*hollows + .10f*std::sin(.77f*x-.38f*y) + .28f*rain, .08f, 1.f);
    }
    static float puddle(float saturation) { return std::max(0.f, saturation-.77f)*.50f; }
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
private:
    Cell& cell(int x,int y) {
        auto& c=cells[slot(x,y)];
        if(c.x!=x || c.y!=y) c={x,y};
        return c;
    }
    std::vector<Cell> cells;
};
