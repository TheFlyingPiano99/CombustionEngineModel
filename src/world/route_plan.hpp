#pragma once
#include "world/route_contacts.hpp"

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
bool roundCorners(std::span<Sheet>,const Sweep&,double radius=defaultCornerRadius,double maxReach=10);
using Contours=std::vector<std::vector<Vec>>;
// Evaluate points on this sheet only. The optional mode lookup gives
// running rails priority where the boundary lies on their formation.
std::optional<Contours> heights(const Sheet&,const Sweep&,const Shape& samples,
                               std::span<const Mode> modes={},double reach=5);
}
