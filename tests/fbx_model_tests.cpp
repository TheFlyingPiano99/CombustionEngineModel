#include "render/fbx_model.hpp"
#include "render/vehicle_parts.hpp"
#include "workshop/scene_units.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace SimulatorSandbox;

namespace {
void check(bool condition,const char* message) {
    if(!condition) throw std::runtime_error(message);
}

// Exercise editor-style data independently of the binary reference writer.
void checkEditedMesh(const char* path) {
    const auto model=fbx::load(path);
    const auto& panel=model.require("Panel");
    check(panel.size()==6,"Quad triangulation");
    for(size_t i=0;i<panel.size();i+=3) {
        const auto a=panel[i].position;
        const auto b=panel[i+1].position;
        const auto c=panel[i+2].position;
        const auto normal=Vector3CrossProduct(Vector3Subtract(b,a),Vector3Subtract(c,a));
        check(std::abs(normal.z-2)<1.e-5f,"Mirrored winding or area");
    }
    for(const auto& v:panel) {
        const bool right=v.part==7;
        check((right || v.part==8) && v.material.w==-4.125f,"Signed shader and integer binding");
        check(std::abs(v.position.x-(right ? 5.f : 3.f))<1.e-5f &&
              std::abs(v.position.z-1.5f)<1.e-5f,"Parent transform and centimetres");
        check(v.material.x==(right ? .2f : .9f) && v.material.z==(right ? .4f : .8f),"Indexed paint");
        check(std::abs(v.normal.z-1)<1.e-5f,"Generated normal on mirrored mesh");
    }
}

void checkMissingPart(const fbx::Model& model) {
    try { model.require("MissingHinge"); }
    catch(const std::runtime_error& error) {
        const std::string message=error.what();
        check(message.contains("MissingHinge") && message.contains("hangar.fbx"),"Incomplete binding diagnostic");
        return;
    }
    throw std::runtime_error("Missing mesh accepted");
}
}

int main(int argc,char** argv) try {
    check(argc==2,"Expected an ASCII FBX fixture");
    checkEditedMesh(argv[1]);
    using namespace vehicle_parts;
    const auto& hangar=fbx::asset("hangar");
    checkMissingPart(hangar);
    for(int design=0;design<5;++design) hangar.require("StandDeck"+std::to_string(design));
    for(auto tag:{"MountRing","MountBush","MountLeg","Tray","TrayBrace"}) hangar.require(tag);
    const auto& floor=hangar.require("Floor");
    check(std::ranges::all_of(floor,[](auto& v){return v.material.w==-2 || v.material.w==-3;}),
          "Plank shader tags lost");
    check(std::ranges::any_of(hangar.require("WallPlates"),[](auto& v){return v.part>0;}),
          "Wall plate hinges lost");
    const auto& plate=hangar.require("Console");
    fbx::Triangles moved;
    for(float level:{-1.f,-2.5f}) {
        moved.clear();
        hangar.append(moved,"Console",{0,0,level});
        check(moved.size()==plate.size() && moved[0].position.z==plate[0].position.z+level,
              "Stand placement did not follow floor");
    }

    for(auto name:names) {
        const auto& car=fbx::asset(name);
        check(!car.require("Glass").empty(),"Missing transparent pass");
        for(auto tag:{"WheelLeft","WheelRight"}) {
            const auto& wheel=car.require(tag);
            check(std::ranges::any_of(wheel,[](auto& v){return v.part&spin;}) &&
                  std::ranges::any_of(wheel,[](auto& v){return v.part&contact;}),
                  "Wheel missing spin or tread binding");
        }
        if(std::string_view(name)!="truck") {
            car.require("RimLink");
            car.require("Stud");
            for(auto tag:{"RimPinsLeft","RimPinsRight","StudPinsLeft","StudPinsRight"})
                car.require(tag);
        }
        unsigned lamps=0;
        for(auto& v:car.require("Lights")) {
            check(v.part<=8,"Invalid lens binding");
            if(v.part) lamps|=1u<<(v.part-1);
        }
        check(lamps==255,"Unbound lamp");
        for(auto tag:{"Axle","Differential","DriveShaft","Needle","GearLever","Spoke","Downpipe","Exhaust"})
            car.require(tag);
    }

    for(auto tag:{"Slats","Frame","Iron","Eyes"}) fbx::asset("delivery-crate").require(tag);
    const auto& winch=fbx::asset("winch");
    const auto& drum=winch.require("Drum");
    moved.clear();
    winch.append(moved,"Drum",{},MatrixRotateY(PI/2));
    check(std::abs(moved[0].position.x-drum[0].position.z)<1.e-6f &&
          std::abs(moved[0].position.z+drum[0].position.x)<1.e-6f,"Rotating drum axis");
    const auto& boat=fbx::asset("launch");
    const auto& hull=boat.require("Hull");
    const auto [low,high]=std::ranges::minmax_element(hull,{},[](auto& v){return v.position.x;});
    check(std::abs((high->position.x-low->position.x)/test_stand::unitsPerMeter-4.4f)<1.e-4f,
          "FBX scale changed launch length");
    boat.require("Shaft");
    boat.require("Collar");
    boat.require("OarLeft");
    boat.require("OarRight");
    check(boat.require("LanternLit").front().material.w>0,"Lit lens lost emission");

    for(auto tag:{"Case","Dial","Lid","Needle"}) fbx::asset("compass").require(tag);
    for(auto tag:{"FrontBoard","BackBoard","Cover","Leaf"}) fbx::asset("book").require(tag);
    fbx::asset("map").require("Paper");
    const auto& palette=fbx::asset("plants/palette");
    for(auto tag:{"Summer","Autumn","Bark"}) check(palette.require(tag).size()==32*3,"Species palette");
    size_t variants=0;
    for(const auto& file:std::filesystem::directory_iterator(palette.path.parent_path())) {
        if(file.path().extension()!=".fbx" || file.path()==palette.path) continue;
        const auto plant=fbx::load(file.path());
        check(std::ranges::all_of(plant.require("Wood"),[](auto& v){return v.material.w==-4.125f;}),
              "Branch wind tag lost");
        const auto& leaves=plant.require("Leaves");
        for(size_t i=0;i<leaves.size();i+=3) {
            const auto a=leaves[i+1].material,b=leaves[i+2].material;
            check(Vector3LengthSqr({a.x,a.y,a.z})>0 && Vector3LengthSqr({b.x,b.y,b.z})>0 && b.w>0,
                  "Leaf attachment lost axis, width or tint");
        }
        ++variants;
    }
    check(variants==64,"Incomplete vegetation catalogue");
    std::cout<<"FBX stock bindings verified\n";
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';
    return 1;
}
