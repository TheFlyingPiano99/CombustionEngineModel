#include "railway/models.hpp"
#include "car/equipment_layout.hpp"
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

void checkRunningBoards(const fbx::Triangles& body) {
    // All six supports must survive removal of the load bed.
    for(float side:{-1.f,1.f}) for(float station:{-.36f,.25f,.86f}) {
        bool plate=false,channel=false,web=false;
        for(size_t i=0;i<body.size();i+=3) {
            const auto a=body[i].position,b=body[i+1].position,c=body[i+2].position;
            if(std::max({std::abs(a.x-station),std::abs(b.x-station),std::abs(c.x-station)})>.07f) continue;
            const auto [inner,outer]=std::minmax({side*a.y,side*b.y,side*c.y});
            const auto [low,high]=std::minmax({a.z,b.z,c.z});
            plate|=inner<=.435f && outer>=.449f && low<.649f && high>.8f && high<.849f;
            channel|=inner<=.45f && outer>1.f && low>.61f && high>=.649f;
            web|=inner<=.45f && outer>.7f && low<=.649f && high>.8f;
        }
        check(plate && channel && web,"Missing T4 running board rail plate, channel or gusset");
    }
}

void checkTruckElbows(const fbx::Model& truck) {
    using namespace vehicle_parts;
    const auto& pipe=truck.require("Downpipe");
    const auto& fixed=truck.require("Exhaust");
    for(unsigned bank=0;bank<2;++bank) for(float travel:{-.025f,0.f,.025f}) {
        const auto socket=exhaustSocket(exhaustJoint(true,tailpipeRim(true,-3.14f,bank)));
        const Vector3 displacement{travel,0,-travel};
        const auto port=Vector3Add(collectorSeats[bank],displacement);
        unsigned outlet=0,inlet=0;
        for(size_t i=0;i<pipe.size();i+=3) {
            check(pipe[i].part<2,"Unbound T4 collector");
            if(pipe[i].part!=bank) continue;
            std::array<Vector3,3> points;
            for(int j=0;j<3;++j) {
                auto v=pipe[i+j];
                check(v.part==bank,"Mixed collector bindings on one triangle");
                flexDownpipe(v,displacement);
                auto p=points[j]=v.position;
                if(Vector3Distance(p,port)<tailpipeRadius+.0001f) ++inlet;
                if(Vector3Distance(p,socket)<tailpipeRadius+.0001f) {
                    ++outlet;
                    check(std::abs(p.x-socket.x)<1.e-6f && std::abs(v.normal.x)<1.e-6f,
                          "Downpipe must leave the elbow tangent to the tailpipe");
                    check(std::ranges::any_of(fixed,[&](const auto& other) {
                        return Vector3Equals(p,other.position) && Vector3Equals(v.normal,other.normal);
                    }),"Open seam between moving downpipe and fixed exhaust");
                }
                check(p.z<.695f || p.z>.925f || std::abs(p.y)<.305f || std::abs(p.y)>.435f,
                      "Downpipe intersects chassis rail");
                check(p.z<.72f || p.z>.9f || std::abs(p.x-1.10f)>.08f,
                      "Downpipe intersects front crossmember");
            }
            auto a=Vector3Subtract(points[1],points[0]),b=Vector3Subtract(points[2],points[0]);
            check(Vector3DotProduct(Vector3CrossProduct(a,b),pipe[i].normal)>0,"Folded exhaust elbow");
        }
        check(inlet>=12 && outlet>=12,"Missing T4 elbow sections");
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
    auto& depot=fbx::asset("rail-station");
    trains::validateParts(depot);
    const auto& walls=depot.require("Station");
    // All four gables must close the entire triangle between wall and ridge.
    for(float side:{-1.f,1.f}) for(bool wing:{false,true}) {
        bool closed=false;
        for(size_t i=0;i<walls.size();i+=3) {
            float low=100,high=-100,peak=-100;
            bool plane=true;
            for(size_t k=i;k<i+3;++k) {
                auto p=walls[k].position;
                plane&=std::abs((wing?p.x:p.y)-side*(wing?10.2f:3.3f))<.001f;
                low=std::min(low,wing?p.y:p.x);
                high=std::max(high,wing?p.y:p.x);
                peak=std::max(peak,p.z);
            }
            if(plane && high-low>(wing?5.49f:7.19f) && peak>(wing?5.42f:9.35f)) closed=true;
        }
        check(closed,"Station gable missing");
    }
    check(std::ranges::any_of(walls,[](auto& v){return v.position.z<-.75f;}),"Floating station base");
    for(auto& d:trains::fleet) {
        const auto& m=fbx::asset(d.model);
        trains::validateParts(m);
        auto image=trains::portrait(d,m,test_stand::unitsPerMeter);
        auto edited=m;
        edited.parts.at("Body").front().position.x+=.125f;
        auto replacement=trains::portrait(d,edited,test_stand::unitsPerMeter);
        check(image.size()>m.require("Body").size() &&
              std::abs(replacement.front().position.x-image.front().position.x-.125f*test_stand::unitsPerMeter)<.00001,
              "Edited FBX missing from atlas source");
        float extent=0,width=0,height=0;
        for(auto& v:m.require("Body")) {
            extent=std::max(extent,std::abs(v.position.x));
            width=std::max(width,std::abs(v.position.y));
            height=std::max(height,v.position.z);
        }
        check(std::abs(2*extent-d.length)<.001,"FBX vehicle length");
        check(2*width<=d.width+.001 && std::abs(height-d.height)<.001,"FBX clearance");
        for(auto tag:{"Wheel","Pony"}) {
            if(tag==std::string_view("Pony") && d.count!=4) continue;
            double radius=0,flange=0;
            for(auto& v:m.require(tag)) if(std::hypot(v.position.x,v.position.z)>d.radius+.01 ||
                (tag==std::string_view("Pony") && std::hypot(v.position.x,v.position.z)>.51))
                flange=std::max(flange,trains::wheelOffset+v.position.y);
            check(flange>.705 && flange<.7175,"flange fouls the running face");
            for(auto& v:m.require(tag)) if(std::abs(v.position.y+.058)<.0001)
                radius=std::max(radius,std::hypot(double(v.position.x),double(v.position.z)));
            check(std::abs(radius-d.wheelRadius(tag==std::string_view("Pony")?3:0))<.001,"tread radius");
        }
        if(d.model=="rail-t93") {
            for(auto& v:m.require("Body")) if(v.position.z>4.199f)
            {
                double r=std::hypot(v.position.x-3.40,v.position.y);
                check(std::abs(r-.232)<.001 || std::abs(r-.177)<.001,"stack lip");
            }
        }
    }
    auto broken=fbx::asset("rail-t93");
    broken.parts.erase("Valve");
    bool detected=false;
    try { trains::validateParts(broken); }
    catch(const std::runtime_error& e) { detected=std::string(e.what()).find("Valve")!=std::string::npos; }
    check(detected,"missing locomotive gear");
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

    const auto& crane=fbx::asset("truck-crane");
    const auto& flatbed=fbx::asset("flatbed-trailer");
    for(auto tag:rig::craneParts) crane.require(tag);
    for(auto tag:rig::trailerParts) flatbed.require(tag);
    check(crane.parts.size()==16,"Crane pivot inventory");
    check(std::ranges::any_of(flatbed.require("Deck"),[](auto& v){
        return std::abs(v.position.z-rig::floor)<.0001f;
    }),"Trailer support height");
    for(auto name:names) {
        const auto& car=fbx::asset(name);
        check(!car.require("Glass").empty(),"Missing transparent pass");
        for(auto tag:{"WheelLeft","WheelRight"}) {
            const auto& wheel=car.require(tag);
            check(std::ranges::any_of(wheel,[](auto& v){return v.part&spin;}) &&
                  std::ranges::any_of(wheel,[](auto& v){return v.part&contact;}),
                  "Wheel missing spin or tread binding");
        }
        if(std::string_view(name)=="truck") {
            checkTruckElbows(car);
            checkRunningBoards(car.require("Body"));
            car.require("Pintle");
            car.require("PintleLatch");
            const auto& bed=car.require("Bed");
            check(std::ranges::any_of(bed,[](auto& v){
                auto p=v.position;
                return std::abs(p.x+3.1f)<.001f && std::abs(p.z-1.119f)<.001f;
            }),"T4 floor and tail extent");
        } else {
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
