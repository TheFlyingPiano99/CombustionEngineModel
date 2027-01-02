#pragma once
#include "car/route_traffic.hpp"
#include "car/traffic_rules.hpp"
#include "render/route_structures.hpp"
#include "render/road_paint.hpp"
#include <stop_token>

namespace SimulatorSandbox {

namespace route_draw {
// A worker builds these alongside the packed wearing surface. All indices
// refer to the same local solve, including route IDs in the inspection data.
struct Product {
    std::shared_ptr<const Graph> connections;
    std::shared_ptr<const traffic::Roads> traffic;
    Structures structures;
    Details track;
    std::vector<Paint> markings;
    bridge_layout::RoadPaintWindow coverage,fallback;
};

inline void buildRouting(Product& product,const Resolution& network,const world::LocalFrame& frame) {
    product.connections=std::make_shared<const Graph>(graph(network));
    product.traffic=std::make_shared<const traffic::Roads>(
        traffic::fromCurves(*product.connections,network.curves,traffic::rules(frame.origin()).left,false,
                            network.turnouts,network.contacts));
}

template<class Vertex>
std::shared_ptr<Product> prepare(const Drawing<Vertex>& drawing,const pavement::Surface& surface,
                                     const Ground& terrain,std::span<const WaterBody> water,
                                     const BridgeSettings& bridges,const world::LocalFrame& frame,
                                     const bridge_layout::RoadPaintWindow& coverage,std::stop_token cancel,std::string& reason,
                                     const Product* unchangedNetwork=nullptr) {
    auto product=std::make_shared<Product>();
    const auto& network=surface.network;
    if(cancel.stop_requested()) return {};
    if(unchangedNetwork) {
        product->connections=unchangedNetwork->connections;
        product->traffic=unchangedNetwork->traffic;
    } else {
        buildRouting(*product,network,frame);
    }
    if(cancel.stop_requested()) return {};
    auto track=trackDetails(drawing,network,surface.sheets);
    if(!track) {reason="TRACK SUPPORT";return {};}
    product->track=std::move(*track);
    if(cancel.stop_requested()) return {};
    auto body=structures(surface,terrain,water,bridges);
    if(!body) {reason="STRUCTURE SUPPORT";return {};}
    railings(*body,network.curves);
    product->structures=std::move(*body);
    if(cancel.stop_requested()) return {};
    product->markings=markings(drawing,network.resolved,surface.sheets,network.curves);
    if(cancel.stop_requested()) return {};
    product->coverage=coverage;
    for(size_t i=0;i<coverage.size();++i) if(coverage[i]) {
        auto uncut=std::make_shared<bridge_layout::RoadPaint>();
        uncut->source=coverage[i]->source;
        product->fallback[i]=std::move(uncut);
    }
    return product;
}
}

} // namespace SimulatorSandbox
