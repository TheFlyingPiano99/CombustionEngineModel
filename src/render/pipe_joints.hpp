#pragma once
#include "engine/scene_state.hpp"

namespace SimulatorSandbox {

// The hydraulic/gas graph already generates elbow centrelines. Terminate
// the two adjoining meshes *inside their sockets*, instead of drawing two
// square-capped tubes through a third curved tube. Never move a solver node,
// a through-run at a tee, an exhaust opening or an unrelated nearby pipe.
namespace pipe_mesh {
inline void seat(PipeRoute<float>& pipe,const PipeRoute<float>& elbow) {
    if (pipe.path_m.size()<2 || elbow.path_m.size()!=3 ||
        isGasPipe(pipe.role)!=isGasPipe(elbow.role) ||
        isOilPipe(pipe.role)!=isOilPipe(elbow.role) ||
        (pipe.role==PipeRole::fuelSupply)!=(elbow.role==PipeRole::fuelSupply)) return;
    const auto& centre=elbow.path_m[1];
    const auto distance=[](const auto& a,const auto& b) {
        return std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
    };
    for (bool back : {false,true}) {
        if (back && pipe.outlet) continue;
        const size_t i=back ? pipe.path_m.size()-1 : 0;
        auto& end=pipe.path_m[i];
        if (distance(end,centre)>.0001f) continue;
        const auto& next=pipe.path_m[back ? i-1 : 1];
        const float run=distance(end,next);
        for (size_t j : {0,2}) {
            const auto& socket=elbow.path_m[j];
            const float length=distance(end,socket);
            if (length<.0001f || length>run+.00001f ||
                length+distance(socket,next)>run+.000001f) continue;
            const float t=std::min(.83f,.48f*run/length);
            if (i<pipe.diameters_m.size())
                pipe.diameters_m[i]=std::lerp(pipe.diameters_m[i],elbow.diameterAt_m(j),t);
            for (int k=0;k<3;++k) end[k]=std::lerp(end[k],socket[k],t);
            break;
        }
    }
}

inline void seatAll(std::vector<PipeRoute<float>>& pipes,std::optional<FuelSupplyRoutes<float>>& fuel,
                    const SceneState<float>& state) {
    if (!state.pipeFittings) return;
    for (const auto& joint : *state.pipeFittings) {
        if (joint.route.role==PipeRole::fuelSupply && fuel) {
            seat(fuel->mechanical,joint.route);
            seat(fuel->delivery,joint.route);
            if (fuel->boost) seat(*fuel->boost,joint.route);
        } else for (auto& pipe : pipes) seat(pipe,joint.route);
    }
}
}

} // namespace SimulatorSandbox
