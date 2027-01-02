#include "fbx_writer.hpp"
#include "railway/stock.hpp"
#include "render/scene.hpp"
#include "mechanics/propeller.hpp"
#include "workshop/workshop_layout.hpp"
#include <iostream>
#include <numbers>

#include "render/vehicle_parts.hpp"

namespace SimulatorSandbox {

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
#include "equipment.inl"
#include "railway.inl"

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
    for(unsigned i=0;i<std::size(trains::fleet);++i)
        save(std::string(trains::fleet[i].model),rail_art::vehicle(trains::Type(i)));
    save("rail-station",rail_art::scenery());
    save("truck-crane",equipment::crane());
    save("flatbed-trailer",equipment::trailer());
    Parts crate;
    const Vector4 oak{.54f,.277f,.092f,.06f},sun{.70f,.40f,.156f,.04f},end{.34f,.153f,.051f,.1f};
    box(crate["Slats"],{},{.268f,.268f,.268f},end);
    for(float side:{-1.f,1.f}) {
        for(int i=-2;i<=2;++i) {
            const auto board=i%2?oak:sun;
            box(crate["Slats"],{side*.276f,0,.108f*i},{.008f,.27f,.052f},board);
            box(crate["Slats"],{0,side*.276f,.108f*i},{.27f,.008f,.052f},board);
            box(crate["Slats"],{.108f*i,0,side*.276f},{.052f,.27f,.008f},board);
        }
        for(float edge:{-.27f,.27f}) {
            box(crate["Frame"],{edge,side*.27f,0},{.03f,.03f,.30f},oak);
            box(crate["Frame"],{0,side*.27f,edge},{.24f,.03f,.03f},sun);
            box(crate["Frame"],{side*.27f,0,edge},{.03f,.24f,.03f},sun);
            for(float z:{-.27f,.27f}) {
                box(crate["Iron"],{edge,side*.298f,z},{.028f,.004f,.029f},dark);
                tube(crate["Iron"],{edge,side*.302f,z},{edge,side*.306f,z},.009f,.009f,brass);
            }
        }
        box(crate["Frame"],{0,side*.291f,0},{.313f,.008f,.024f},oak,MatrixRotateY(side*.7854f));
        for(float h:{-.04f,.04f})
            tube(crate["Eyes"],{side*.28f,h,.17f},{side*.32f,h,.17f},.009f,.009f,steel);
        tube(crate["Eyes"],{side*.32f,-.04f,.17f},{side*.32f,.04f,.17f},.009f,.009f,steel);
    }
    // A forged lifting bail above the centre of mass supplements the
    // side recovery bars. The throat can approach vertically between loads.
    for(float side:{-1.f,1.f})
        tube(crate["Eyes"],{0,.073f*side,.28f},{0,.073f*side,.37f},.011f,.011f,steel);
    tube(crate["Eyes"],{0,-.073f,.37f},{0,.073f,.37f},.011f,.011f,steel);
    save("delivery-crate",crate);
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

} // namespace SimulatorSandbox

int main(int argc,char** argv) try {
    if(argc!=2) throw std::runtime_error("Usage: export_models OUTPUT_DIRECTORY");
    SimulatorSandbox::stock::generate(argv[1]);
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
