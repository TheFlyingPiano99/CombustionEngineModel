#pragma once
#include <array>
#include <cmath>
#include <cstdint>

namespace SimulatorSandbox {

namespace world::routes {
// Session values use the units shown in F8. Convert percentages and full
// rectangle height only when handing them to the owning operation.
struct Parameters {
    double roadBank=9.8,railBank=10,lift=5;
    double shortRun=32,longRun=125,roadSlope=12,railSlope=12;
    double height=3,transition=8,corner=2.5,boundary=5;
    double shortClearance=1,clearance=5;
    bool sameTransitions(const Parameters& other) const {
        return transition==other.transition && roadSlope==other.roadSlope;
    }
    bool operator==(const Parameters&) const = default;
};
struct Control {
    const char* label;
    const char* unit;
    double Parameters::*field;
    double step;
    bool valid(double value) const {
        if(!std::isfinite(value)) return false;
        // Sweep bounds are converted to integer spatial bins. Keep a
        // typed exponent from allocating an unbounded collider grid.
        if(field==&Parameters::height) return value>0 && value<=1000;
        if(field==&Parameters::corner) return value>=0 && value<=20;
        if(field==&Parameters::roadBank || field==&Parameters::railBank) return value>=0;
        return value>0;
    }
};
inline constexpr std::array<Control,13> controls{{
    {"5  Road bank","%",&Parameters::roadBank,.1},
    {"5  Rail bank","%",&Parameters::railBank,.1},
    {"7  Lift each way","m",&Parameters::lift,.5},
    {"8  Short approach","m",&Parameters::shortRun,1},
    {"8  Long approach","m",&Parameters::longRun,5},
    {"8/14 Road approach slope","%",&Parameters::roadSlope,.5},
    {"8  Rail approach slope","%",&Parameters::railSlope,.5},
    {"9  Total collider height","m",&Parameters::height,.1},
    {"14 Transition each way","m",&Parameters::transition,.5},
    {"16 Corner radius","m",&Parameters::corner,.5},
    {"17 Boundary blend","m",&Parameters::boundary,.5},
    {"8  Short bridge height","m",&Parameters::shortClearance,.25},
    {"8  Long bridge height","m",&Parameters::clearance,.5}
}};
enum class Stage { source,terrain,trace,bank,measure,lift,evidence,profile,extrusion,hits,groups,
                   turnouts,frames,elevations,transition,routing,sharp,growth,merge,boundary,mesh,solve,details,count };
struct StageRecord {
    std::uint64_t builds=0,hits=0,identity=0;
};
constexpr unsigned index(Stage stage) {return static_cast<unsigned>(stage);}
using StageRecords=std::array<StageRecord,index(Stage::count)>;
using Versions=std::array<std::uint64_t,index(Stage::count)>;

// Versions describe calculations, independently of job submission order.
struct StageChanges {
    const Versions& before;
    const Versions& after;
    StageRecords& records;
    bool changed(Stage first,Stage last) const {
        for(auto i=index(first);i<=index(last);++i) if(before[i]!=after[i]) return true;
        return false;
    }
    void record(Stage first,Stage last,bool reused) const {
        for(auto i=index(first);i<=index(last);++i) {
            auto& stage=records[i];
            if(reused) ++stage.hits;
            else ++stage.builds;
        }
    }
    void record(Stage stage,bool reused) const {record(stage,stage,reused);}
};
}

} // namespace SimulatorSandbox
