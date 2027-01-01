#pragma once
#include <cmath>
#include <stdexcept>

namespace SimulatorSandbox {

// A knuckle on the master rod follows its swing, not the crank's rotation.
// Coordinates in strokes, in the slave bore's frame. Derivatives are with
// respect to crank angle, used for both gas torque and reciprocating inertia.
template<class T>
struct ArticulatedRod {
    T lateral, axial, wrist, dropSlope, dropCurvature;

    static ArticulatedRod solve(T crank, T local, T length, T knuckle) {
        const T rod = length - knuckle;
        if (!(knuckle > 0 && rod > T(.5)*(1+knuckle/length)))
            throw std::invalid_argument("Link rod cannot reach through a complete revolution");
        const T s = T(.5)*std::sin(crank), c = T(.5)*std::cos(crank);
        const T h = std::sqrt(length*length-s*s);
        const T dh = -s*c/h, ddh = (s*s-c*c-dh*dh)/h;
        const T u = T(.5)*std::sin(local), v = T(.5)*std::cos(local);
        const T f = knuckle/length;
        const T x = -u+f*s, dx = -v+f*c;
        const T z = v+f*h;
        const T q = std::sqrt(rod*rod-x*x);
        const T dq = -x*dx/q;
        return {x,z,z+q,u-f*dh-dq,v-f*ddh+(dx*dx-x*x+dq*dq)/q};
    }
};

} // namespace SimulatorSandbox
