#pragma once
#include "delivery/catalogue.hpp"
#include "car/traffic.hpp"
#include <future>

namespace SimulatorSandbox {

namespace world { struct MapTile; }
namespace delivery {
// Distances measured from the start of a directed lane, including on loop trips.
struct Access { int lane=-1; float distance{}; };
Access nearest(const traffic::Roads&,Vec3,float radius=30);
traffic::Route shortest(const traffic::Roads&,Access,Access);
struct District {
    std::shared_ptr<const traffic::Roads> roads;
    std::shared_ptr<const traffic::Scenery> obstacles;
    world::LocalFrame frame;
    float datum{};
    unsigned hangar{};
    std::string city,district;
    world::Geodetic geographic(Vec3 point) const;
    Vec3 local(world::Geodetic site) const;
    bool same(const District& d) const;
};
struct Planning {
    District district;
    State next;
    Id revision{},tracking{},phase{};
    Vec3 origin{};
    std::vector<world::Geodetic> line;
    std::vector<std::shared_ptr<const world::MapTile>> charts;
    void run(const Catalogue&,bool offers);
};
}

} // namespace SimulatorSandbox
