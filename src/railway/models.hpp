#pragma once
#include "railway/stock.hpp"
#include "render/fbx_model.hpp"

namespace SimulatorSandbox::trains {
// The directional atlas bakes this same FBX stock in a neutral pose.
inline fbx::Triangles portrait(const Prototype& d,const fbx::Model& model,float scale) {
    auto mesh=model.require("Body");
    for(int i=0;i<d.count;++i) {
        model.append(mesh,"Axle",{float(d.axle[i]),0,float(d.wheelRadius(i))});
        for(float side:{-1.f,1.f})
            model.append(mesh,i==3?"Pony":"Wheel",
                         {float(d.axle[i]),side*float(wheelOffset),float(d.wheelRadius(i))},
                         MatrixRotateZ(side<0?PI:0));
    }
    for(auto& v:mesh) v.position=Vector3Scale(v.position,scale);
    return mesh;
}

inline void validateParts(const fbx::Model& model) {
    auto name=model.path.stem().string();
    if(name=="rail-station") {
        for(auto tag:{"Station","Apron","ClockHour","ClockMinute","PlatformLamp","Canopy","Sign","Platform","Sleeper","Clip","Lever","Post","TieBar","Target"})
            model.require(tag);
    }
    for(const auto& prototype:fleet) if(name==prototype.model) {
        for(auto tag:{"Body","Lamp","Wheel","Axle","Link"}) model.require(tag);
        if(name=="rail-t93")
            for(auto tag:{"Pony","Rod","Piston","Crosshead","Valve"}) model.require(tag);
    }
}
}
