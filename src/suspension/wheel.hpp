#pragma once
#include "tire.hpp"

struct Wheel {
    Tire tire;
    static constexpr float mass_kg=31, polar=mass_kg*.205f*.205f;
    linearalgebra::Mat3 inertiaTensor{{.78f,0,0,0,polar,0,0,0,.78f}};
    float z=0, vz=0, spin=0, omega=0, steer=0;
    float groundZ=0; // last resolved contact plane, including rut depth
    bool aboveHub=false;
    float inertia() const {
        return inertiaTensor.m[4]+tire.inertiaTensor.m[4]+tire.mudMass()*Tire::outerRadius_m*Tire::outerRadius_m;
    }
};
