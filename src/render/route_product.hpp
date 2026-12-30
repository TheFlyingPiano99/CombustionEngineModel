#pragma once
#include "car/route_traffic.hpp"
#include "car/traffic_rules.hpp"
#include "render/route_structures.hpp"
#include "render/ramp_cuts.hpp"
#include <stop_token>

namespace route_draw {
// A worker builds these alongside the packed wearing surface. All indices
// refer to the same local solve, including route IDs in the inspection data.
struct Product {
    std::shared_ptr<const Graph> connections;
    std::shared_ptr<const traffic::Roads> traffic;
    Structures structures;
    Details track;
    std::vector<Paint> markings;
    bridge_layout::RoadPaintWindow coverage;
};

inline void buildRouting(Product& product,const Resolution& network,const world::LocalFrame& frame) {
    product.connections=std::make_shared<const Graph>(graph(network));
    product.traffic=std::make_shared<const traffic::Roads>(
        traffic::fromCurves(*product.connections,network.curves,traffic::rules(frame.origin()).left));
}

template<class Vertex>
std::shared_ptr<const Product> prepare(const Drawing<Vertex>& drawing,const pavement::Surface& surface,
                                     const Ground& terrain,std::span<const WaterBody> water,
                                     const BridgeSettings& bridges,const world::LocalFrame& frame,
                                     const world::MapWindow& maps,std::stop_token cancel,std::string& reason,
                                     const Product* unchangedNetwork=nullptr) {
    auto product=std::make_shared<Product>();
    const auto& network=surface.network;
    if(cancel.stop_requested()) return {};
    if(unchangedNetwork) {
        product->connections=unchangedNetwork->connections;
        product->traffic=unchangedNetwork->traffic;
        product->coverage=unchangedNetwork->coverage;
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
    if(unchangedNetwork) return product;
    bridge_layout::RampCuts cuts;
    for(const auto& s:network.resolved.sections) {
        const auto half=(s.last.position-s.first.position)*.5;
        const auto p=s.first.position+half;
        const auto geo=world::FloatingOrigin::fromEcef(frame.toEcef(world::LocalPosition{float(p.x),float(p.y),float(p.z)}));
        const auto& way=network.curves[s.curve].source;
        cuts.add(maps,geo,{float(half.x),float(half.y)},way.mode==Mode::rail,way.layer,way.id);
    }
    bool complete=false;
    product->coverage=cuts.finish(maps,&complete);
    if(!complete) {reason="PAINT CAPACITY";return {};}
    return product;
}
}
