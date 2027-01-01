#pragma once
#include "common/linearalgebra.hpp"

namespace SimulatorSandbox {

namespace vehicle_rotation {
// Both solvers express velocities in horizontal, heading-aligned axes.
// The positive pitch convention is nose up (rotation around -Y).
inline linearalgebra::Quat tilt(float roll,float pitch) {
    return linearalgebra::rotateY(-pitch)*linearalgebra::rotateX(roll);
}

// Integrate angular velocity, not Euler angle derivatives. Keep the existing
// heading / pitch / roll interface for the renderer and driving controls.
// Return the change of horizontal basis for the linear velocity and CG.
inline float advance(float dt,float& heading,float& roll,float& pitch,
                     float& rollRate,float& pitchRate,float yaw) {
    using namespace linearalgebra;
    constexpr float tau=6.28318530718f;
    const Vec3 omega{rollRate,-pitchRate,yaw};
    const float rate=length(omega);
    if(rate<1e-8f) return 0;
    const auto q=normalize(axisAngle(omega,rate*dt)*tilt(roll,pitch));
    const auto nose=q*Vec3{1,0,0};
    const auto left=q*Vec3{0,1,0};
    const auto up=q*Vec3{0,0,1};
    // Two Euler triples describe the same pose. Carry the heading through
    // a vertical nose instead of forcing a half turn at the pole. Once
    // upright, use the actual forward bearing for the driving controls.
    const float horizontal=std::hypot(nose.x,nose.y);
    float turn=yaw*dt;
    if(horizontal>1e-5f) {
        const float side=nose.x<0 && up.z<.5f ? -1.f : 1.f;
        turn=std::atan2(side*nose.y,side*nose.x);
    }
    const float c=std::cos(turn),s=std::sin(turn);
    pitch=std::atan2(nose.z,c*nose.x+s*nose.y);
    roll=std::atan2(s*up.x-c*up.y,c*left.y-s*left.x);
    heading=std::remainder(heading+turn,tau);
    rollRate=c*omega.x+s*omega.y;
    pitchRate=s*omega.x-c*omega.y;
    return turn;
}
}

} // namespace SimulatorSandbox
