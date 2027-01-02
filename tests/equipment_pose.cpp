#include "render/scene.hpp"
#include "render/fbx_model.hpp"
#include <numbers>
#include <stdexcept>

using namespace SimulatorSandbox;

namespace pose {
#include "render/mesh_primitives.inl"
#include "render/equipment_draw.inl"

using namespace linearalgebra;

static Vec3 point(Vector3 v) {return {v.x,v.y,v.z};}

// Compare actual posed FBX vertices against the physical pivot plus the
// authored offset. This also works when an artist edits the mesh.
static void expect(const Mesh& mesh,Vec3 expected,const char* part) {
    if(!std::ranges::any_of(mesh,[&](auto& v){return length(point(v.position)-expected)<.00005f;}))
        throw std::runtime_error(std::string("Misaligned equipment part: ")+part);
}

static void checkRig(float side) {
    Car t;
    t.x=3;t.y=-8;t.heading=.73f;
    t.body.roll=.18f*side;
    t.body.pitch=-.11f;
    auto& c=t.crane;
    c.slew=side*1.56f;
    c.elevation=side>0?1.24f:Crane::rest;
    c.extension=side>0?rig::stroke:0;
    c.payout=c.extension+1.5f;
    c.deploy(t.anchor(c.tip()));
    c.swivel=.51f;
    c.hook.position.y+=.15f;
    const auto attitude=MatrixMultiply(MatrixMultiply(MatrixRotateX(t.body.roll),
        MatrixRotateY(-t.body.pitch)),MatrixRotateZ(t.heading));
    Mesh mesh;
    drawCrane(mesh,t,attitude);
    for(auto& v:mesh)
        v.position=Vector3Add(Vector3Transform(v.position,attitude),{t.x,t.y,t.body.z});
    auto vertex=[](const char* part){return point(fbx::asset("truck-crane").require(part).front().position);};
    auto arm=c.turn()*rotateY(-c.elevation);
    auto centre=c.tip()-c.turn()*Vec3{rig::sheave,0,0};
    auto rim=arm*(rotateY(c.freeLength()/rig::sheave)*vertex("TipSheave"));
    expect(mesh,t.anchor(centre+rim).position,"TipSheave");
    expect(mesh,t.anchor(rig::spindle+rig::heel+arm*vertex("Boom")).position,"Boom");
    expect(mesh,c.hook.position+rotateZ(c.swivel)*vertex("Hook"),"Hook");

    Flatbed b;
    b.place({-3,1,.5f},.6f);
    b.pitch=.14f;b.roll=.11f*side;
    b.wheels[0].height+=.095f*side;
    b.wheels[1].height-=.095f*side;
    mesh.clear();
    drawFlatbed(mesh,b);
    auto first=[](const char* part){return point(fbx::asset("flatbed-trailer").require(part).front().position);};
    constexpr float u=test_stand::unitsPerMeter;
    expect(mesh,b.anchor(rig::eye+first("Ring")).position*u,"Ring");
    expect(mesh,b.anchor({rig::axle+first("Rod").x,.59f+first("Rod").y,.65f+first("Rod").z}).position*u,"Rod");
}
}
int main() {
    pose::checkRig(-1);
    pose::checkRig(1);
}
