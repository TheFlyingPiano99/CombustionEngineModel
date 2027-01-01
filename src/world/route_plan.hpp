#pragma once
#include "world/route_contacts.hpp"

namespace SimulatorSandbox {

namespace world::routes::pavement {
// Local metres. Outer loops have positive signed area and holes negative.
using Ring=std::vector<XY>;
using Shape=std::vector<Ring>;
using Triangle=std::array<XY,3>;
constexpr double grid=1e-6;
double area(const Ring&);
double area(const Shape&);
enum class Op { unite, subtract, intersect };
std::optional<Shape> combine(const Shape&,Op=Op::unite,const Shape& clip={});
std::optional<std::vector<Triangle>> triangulate(const Shape&);

// Each ID refers to a section of the resolved sweep. A join is a shared
// cross-section between two charts of a returning route, never a kerb.
struct Boundary {
    std::vector<size_t> sections;
    bool join=false;
};
struct Outline {
    Shape loops;
    std::vector<std::vector<Boundary>> edges;
};
struct Sheet {
    std::vector<size_t> sections;
    std::vector<std::pair<XY,XY>> joins;
    Outline sharp,rounded;
};
// Attribute a completed Boolean boundary without changing its geometry.
Outline trace(Shape loops,const Sheet&,const Sweep&,double reach);
std::optional<std::vector<Sheet>> outlines(const Sweep&);
constexpr double defaultCornerRadius=2.5;
// Outward additions per original sheet. The two tangencies carry their
// outward unit directions for bounded grid rounding at merge time.
struct CornerPatch {
    XY corner;
    double reach;
    Ring ring;
    struct Tangency {size_t point;XY outward;};
    std::array<Tangency,2> ends{};
};
struct Growth {
    double radius,reach;
    std::vector<std::vector<CornerPatch>> patches;
};
std::optional<Growth> growCorners(std::span<const Sheet>,double radius=defaultCornerRadius,double maxReach=10);
std::vector<Sheet> mergeGrowth(std::span<const Sheet>,const Sweep&,const Growth&);
bool roundCorners(std::span<Sheet>,const Sweep&,double radius=defaultCornerRadius,double maxReach=10);
using Contours=std::vector<std::vector<Vec>>;
// Evaluate points on this sheet only. The optional mode lookup gives
// running rails priority where the boundary lies on their formation.
std::optional<Contours> heights(const Sheet&,const Sweep&,const Shape& samples,
                               std::span<const Mode> modes={},double reach=5);
}

} // namespace SimulatorSandbox
