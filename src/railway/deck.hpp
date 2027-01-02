#pragma once
#include "delivery/physics.hpp"
#include "railway/stock.hpp"

namespace SimulatorSandbox::trains {
// Match the A1 drop sides and the A4's offset platform and stake sockets.
// All boxes are relative to the suspended FBX body, with Z zero at rail level.
inline std::span<const delivery::Box> wagonBoxes(Type type) {
    auto make=[](bool stake) {
        float centre=stake?.29f:0,half=stake?5.106f:3.405f,width=stake?1.36f:1.393f;
        float z=stake?.219f:.5f;
        std::vector<delivery::Box> out{{{centre,0,float(deckHeight)-.06f},{half,width,.06f}}};
        for(float sign:{-1.f,1.f}) {
            out.push_back({{centre,sign*width,float(deckHeight)+z},{half,.026f,z}});
            out.push_back({{centre+sign*half,0,float(deckHeight)+z},{.026f,width,z}});
            if(stake) {
                for(int i=-3;i<=3;++i)
                    out.push_back({{centre+1.536f*i,sign*1.43f,2.153f},{.054f,.045f,1.026f}});
                for(float y:{-.83f,.83f})
                    out.push_back({{centre+sign*(half+.066f),y,2.153f},{.047f,.042f,1.026f}});
            }
        }
        return out;
    };
    static const auto open=make(false),stake=make(true);
    if(type==Type::open) return open;
    if(type==Type::stake) return stake;
    return {};
}
inline delivery::Id wagonId(delivery::Id service,delivery::Id car) {
    // Separate from the truck/launch slots. Preserve all 32 low bits for car order.
    return delivery::railTag | ((service&0xffff)<<32) | (car&0xffffffff);
}
}
