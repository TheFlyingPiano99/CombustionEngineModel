#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include <raymath.h>

namespace workshop {
    // Interpolate around the point of interest, rather than flying through it
    // when the two stations face opposite directions.
    struct CameraPose {
        Vector3 eye{}, focus{};

        CameraPose toward(const CameraPose& goal, float t) const {
            if (t <= 0) return *this;
            if (t >= 1) return goal;
            const auto a = Vector3Subtract(eye, focus), b = Vector3Subtract(goal.eye, goal.focus);
            const float start = std::atan2(a.y, a.x);
            const float yaw = start + t * std::remainder(std::atan2(b.y, b.x) - start, 2 * std::numbers::pi_v<float>);
            const float pitch = std::lerp(std::atan2(a.z, std::hypot(a.x, a.y)),
                                          std::atan2(b.z, std::hypot(b.x, b.y)), t);
            const float radius = std::lerp(Vector3Length(a), Vector3Length(b), t);
            const auto center = Vector3Lerp(focus, goal.focus, t);
            const float horizontal = radius * std::cos(pitch);
            return {Vector3Add(center, {horizontal * std::cos(yaw), horizontal * std::sin(yaw),
                                        radius * std::sin(pitch)}), center};
        }
    };

    class CameraMotion {
    public:
        void redirect() {
            if (!ready) return;
            start = pose;
            progress = 0;
        }
        bool moving() const { return progress < 1.f; }
        CameraPose advance(CameraPose goal, float dt) {
            dt = std::clamp(dt, 0.f, .1f);
            if (moving()) {
                progress = std::min(1.f, progress + dt / .65f);
                pose = start.toward(goal, progress * progress * (3 - 2 * progress));
            } else pose = goal;

            // Filter mouse-orbit and zoom steps in listener space. Interpolating
            // directions as angles keeps the ears orthogonal through a 180 degree turn.
            if (!ready) ears = pose;
            else {
                const float f = 1 - std::exp(-dt / .045f);
                const auto direction = ears.toward(pose, f);
                ears.eye = Vector3Lerp(ears.eye, pose.eye, f);
                ears.focus = Vector3Add(ears.eye, Vector3Subtract(direction.focus, direction.eye));
            }
            ready = true;
            return pose;
        }
        CameraPose listener() const { return ears; }

    private:
        bool ready = false;
        float progress = 1;
        CameraPose pose{}, start{}, ears{};
    };
}
