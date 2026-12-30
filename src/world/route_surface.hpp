#pragma once
#include "world/route_plan.hpp"
#include <stop_token>
#include <memory>
#include "world/route_parameters.hpp"

namespace world::routes::pavement {
using Id=std::uint32_t;
using FaceIds=std::array<Id,3>;
struct Constraint { Vec a,b; bool guide=false; };
struct Mesh {
    std::vector<Vec> vertices;
    std::vector<FaceIds> faces;
    std::vector<unsigned char> fixed,boundary;
    std::vector<Vec> normals;
    Facet facet(const FaceIds& f) const {return {vertices[f[0]],vertices[f[1]],vertices[f[2]]};}
};
struct Refinement {
    double maxEdge=1.5;
    double cornerRadius=defaultCornerRadius;
};
std::optional<Mesh> refine(const Contours& loops,std::span<const Constraint> lines={},Refinement cfg={},
                           const Ground* terrain=nullptr);
struct Solve {
    size_t iterations=0;
    double residual=0;
    bool converged=false;
};
Solve membrane(Mesh&,double tolerance=1e-8);
std::vector<Constraint> anchors(const Sheet&,const Sweep&,std::span<const Mode>,double gauge=trackGauge);
enum class Status { clear, missingGround, boundary, conflict, failed };
struct Check {
    Status status;
    Vec point{};
    double depth=0;
};
Check clearTerrain(Mesh&,const Ground&);
struct Surface {
    Resolution network;
    std::vector<Sheet> sheets;
    std::vector<Mesh> meshes;
    StageCounts stages;
};
// Input curves have already undergone span elevation. A failed result
// carries a located diagnostic and no publishable meshes.
Surface build(std::span<const Curve>,const Ground&,Refinement cfg={},double reach=5);
// One local window. The caller supplies the same elevated handle only
// while terrain, alignment order and window cuts are unchanged.
using Alignments=std::vector<Curve>;
using Sheets=std::vector<Sheet>;
struct BoundaryData {
    Contours elevations;
    std::vector<Constraint> pins;
};
using Boundaries=std::vector<BoundaryData>;
using Meshes=std::vector<Mesh>;
struct SurfaceStages {
    Parameters parameters;
    std::shared_ptr<const Alignments> elevated;
    std::shared_ptr<const ContactPlan> contacts;
    std::shared_ptr<const Resolution> resolved;
    std::shared_ptr<const Sheets> sharp,rounded;
    std::shared_ptr<const Growth> growth;
    std::shared_ptr<const Boundaries> boundaries;
    std::shared_ptr<const Meshes> topology,solved;
    double maxEdge=0;
    size_t retainedBytes() const;
};
Surface buildStages(std::shared_ptr<const Alignments>,const Ground&,Refinement,const Parameters&,
                    const SurfaceStages& previous,SurfaceStages& result,const StageChanges&,std::stop_token);
// The placement worker has already cleared the full ribbons before span elevation.
Surface buildPrepared(std::span<const Curve>,const Ground&,Refinement cfg={},double reach=5,
                      std::stop_token cancel={});
}
