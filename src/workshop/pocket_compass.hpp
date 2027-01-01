#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include "ui/primitives.hpp"

namespace SimulatorSandbox {

namespace workshop {

// Heading is clockwise from world +Y. Needle error is measured in the
// *world*, counterclockwise from north, so a turn moves the casing under
// the pivot, not the magnetic field. All angles are radians.
class PocketCompass {
public:
    void toggle() { raised = !raised; }
    bool isRaised() const { return raised; }
    bool visible() const { return travel > 0; }
    float lift() const { return travel * travel * (3 - 2 * travel); }
    float lid() const {
        const float t=std::clamp((travel-.32f)/.68f,0.f,1.f);
        return 1.83f*t*t*(3-2*t);
    }
    float pitch() const { return -.32f-.35f*(1-lift()); }
    float azimuth() const { return heading + error; }
    float rock() const { return tilt; }
    float roll() const { return bank; }

    void advance(float seconds, Vector3 forward) {
        const float yaw = std::hypot(forward.x, forward.y) > 1e-4f
                          ? std::atan2(forward.x, forward.y) : heading;
        if (!visible()) heading = yaw;
        if ((!raised && !visible()) || !(seconds > 0)) return;

        // Spread the camera turn across the same substeps as the hand
        // motion. Never integrate a whole pause or a loading stall.
        const float dt = std::min(seconds, .1f);
        const int steps = int(std::ceil(dt * 240));
        const float h = dt / steps;
        const float turn = std::remainder(yaw - heading, 2 * pi) / steps;
        for (int i = 0; i < steps; ++i) {
            const float height = lift();
            travel = std::clamp(travel + (raised ? h : -h) / .74f, 0.f, 1.f);
            heading += turn;

            // Hand travels about 30 cm. A change of lift velocity gives
            // the slightly unbalanced needle an impulse at the jewel.
            const float velocity = .30f * (lift() - height) / h;
            const float impulse = velocity - handSpeed;
            handSpeed = velocity;
            const float delta = turn;
            const float side = std::sin(azimuth()), along = std::cos(azimuth());

            // I*w' = -mu*B*sin(error) - c*(w - w_case) + inertial torque.
            // ~1.1 s free period, underdamped with ~3 s settling time.
            speed += (-33 * std::sin(error) - 2.65f * speed) * h - 2.65f * delta
                     + (1.9f + 2.4f * side) * impulse;
            error = std::remainder(error + speed * h, 2 * pi);

            // Two quicker, softly damped modes on the loose pivot. Limit
            // travel at the glass and dial, without clipping the tips.
            // Resolve the previous lean in the blade's new basis: a
            // swinging needle precesses rather than rocking in a fixed plane.
            const float spin=delta+speed*h;
            const float c=std::cos(spin),s=std::sin(spin);
            const auto rotate=[&](float& x,float& y) {
                const float next=c*x+s*y;
                y=c*y-s*x;
                x=next;
            };
            rotate(tilt,bank);
            rotate(tiltSpeed,bankSpeed);
            rockAxis(tilt, tiltSpeed, (4.8f * along + 1.2f) * impulse + 4 * side * delta, h, .115f);
            rockAxis(bank, bankSpeed, 6 * side * impulse - 6 * along * delta, h, .26f);
        }
        heading = yaw;
        if (!visible()) {
            *this = {};
            heading = yaw;
        }
    }

private:
    static constexpr float pi = std::numbers::pi_v<float>;
    bool raised = false;
    float travel = 0, heading = 0, handSpeed = 0;
    float error = 0, speed = 0, tilt = 0, tiltSpeed = 0, bank = 0, bankSpeed = 0;

    static void rockAxis(float& angle, float& rate, float kick, float h, float limit) {
        rate += kick - (390 * angle + 5.2f * rate) * h;
        angle += rate * h;
        if (std::abs(angle) > limit) {
            angle = std::copysign(limit, angle);
            rate *= -.28f;
        }
    }
};

} // namespace workshop

} // namespace SimulatorSandbox
