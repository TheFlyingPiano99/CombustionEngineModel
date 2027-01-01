#pragma once
#include <cstdint>
#include <initializer_list>
#include <string>
#include <utility>

namespace SimulatorSandbox {

namespace route_fixture {
// Tiny uncompressed MVTs, including tile-buffer coordinates outside the extent.
inline std::string varint(std::uint64_t v) {
    std::string bytes;
    while(v>127) { bytes+=char((v&127)|128); v>>=7; }
    return bytes+char(v);
}
inline std::string number(int field,int value) { return varint(field*8)+varint(value); }
inline std::string blob(int field,std::string s) { return varint(field*8+2)+varint(s.size())+s; }
inline std::string layer(int id,std::string kind,std::initializer_list<std::pair<int,int>> points,
                         std::string streetName={}) {
    const bool wet=kind=="water";
    std::string geom;
    const auto delta=[](int x){return varint(x<0 ? -2*x-1 : 2*x);};
    int x=0,y=0,i=0;
    for(auto [u,v]:points) {
        if(i==0) geom+=varint(9);
        if(i==1) geom+=varint(8*(points.size()-1)+2);
        geom+=delta(u-x)+delta(v-y);
        x=u; y=v; ++i;
    }
    if(wet) geom+=varint(15);
    std::string table,tags;
    int index=0;
    auto tag=[&](std::string key,std::string value) {
        table+=blob(3,key)+blob(4,blob(1,value));
        tags+=varint(index)+varint(index);
        ++index;
    };
    tag("class",kind);
    if(!streetName.empty()) tag("name",streetName);
    if(id==10) {
        tag("brunnel","bridge");
        tag("width","6.25 m");
        tag("oneway","-1");
        tag("layer","2");
        tag("access","destination");
        tag("maxspeed","35");
        tag("surface","concrete");
    }
    const auto feature=number(1,id)+blob(2,tags)+number(3,wet?3:2)+blob(4,geom);
    return blob(3,blob(1,wet?"water":streetName.empty()?"transportation":"transportation_name")+blob(2,feature)+table+number(5,4096)+number(15,2));
}
}

} // namespace SimulatorSandbox
