#include "fbx_writer.hpp"
#include "render/engine_scene.hpp"
#include "mechanics/propeller.hpp"
#include "workshop/workshop_layout.hpp"
#include <iostream>
#include <numbers>

#include "render/vehicle_parts.hpp"

namespace stock {
using namespace vehicle_parts;
#include "render/mesh_primitives.inl"
using fbx::Parts;
#include "hangar.inl"
#include "trees.inl"
#include "launch.inl"
#include "truck_coachwork.inl"
#include "passenger.inl"
#include "winch.inl"
#include "vehicles.inl"

Parts compassParts();
Parts mapParts();
Parts bookParts();

void generate(const std::filesystem::path& directory) {
    std::filesystem::create_directories(directory/"plants");
    size_t vertices=0,files=0;
    const auto save=[&](const std::string& name,const Parts& parts,double unit=1.) {
        const auto path=directory/(name+".fbx");
        fbx::write(path,parts,unit);
        const auto loaded=fbx::load(path);
        for(const auto& [tag,original]:parts) {
            const auto& copy=loaded.require(tag);
            if(copy.size()!=original.size()) throw std::runtime_error(name+"/"+tag+": triangle count");
            for(size_t i=0;i<copy.size();++i) {
                const auto& a=original[i];
                const auto& b=copy[i];
                if(a.position.x!=b.position.x || a.position.y!=b.position.y || a.position.z!=b.position.z ||
                   a.normal.x!=b.normal.x || a.normal.y!=b.normal.y || a.normal.z!=b.normal.z ||
                   a.material.x!=b.material.x || a.material.y!=b.material.y || a.material.z!=b.material.z ||
                   a.material.w!=b.material.w || a.part!=b.part)
                    throw std::runtime_error(name+"/"+tag+": changed vertex "+std::to_string(i));
            }
            vertices+=original.size();
        }
        ++files;
    };
    save("compass",compassParts());
    save("map",mapParts());
    save("book",bookParts());
    Parts hangar;
    hangarParts(hangar);
    lampParts(hangar);
    wallParts(hangar);
    fuelParts(hangar);
    standParts(hangar);
    save("hangar",hangar,1./unitsPerMeter);
    for(const auto& c:garage::catalogue) {
        auto jig=std::make_unique<Car>();
        jig->configureChassis({c.model,c.body,c.wings});
        Parts parts;
        vehicleParts(parts,*jig);
        if(!jig->hasWinch()) for(bool light:{false,true}) trafficParts(parts,jig.get(),light);
        save(names[size_t(c.model)],parts);
    }
    Parts boat,winch;
    launchParts(boat);
    fishingParts(boat);
    save("launch",boat,1./unitsPerMeter);
    winchParts(winch);
    save("winch",winch);
    save("plants/palette",speciesPalette());
    for(int i=0;i<foliage::assets;++i) {
        const auto& tree=treeAsset(i);
        Parts parts;
        parts["Wood"]=tree.mesh;
        auto& anchors=parts["Leaves"];
        for(const auto& leaf:tree.leaves) {
            const auto a=leaf.axis;
            const auto b=leaf.acrossTint;
            const auto n=Vector3Normalize(Vector3CrossProduct(a,{b.x,b.y,b.z}));
            const float h=foliage::captureHeight_m(foliage::speciesOf(i));
            anchors.push_back({leaf.stem,n,{0,0,0,b.w}});
            anchors.push_back({leaf.corner(0,1,h),n,{a.x,a.y,a.z,b.w}});
            anchors.push_back({leaf.corner(1,0,h),n,b});
        }
        save(foliage::assetName(i),parts);
    }
    std::cout<<"Verified "<<files<<" FBX files, "<<vertices<<" vertices\n";
}
}

int main(int argc,char** argv) try {
    if(argc!=2) throw std::runtime_error("Usage: export_models OUTPUT_DIRECTORY");
    stock::generate(argv[1]);
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
