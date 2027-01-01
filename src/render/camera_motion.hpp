#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>
#include "common/geometry.hpp"
#include "workshop/hangar.hpp"

namespace SimulatorSandbox::workshop {
    // Measure proximity to the opaque parts of the hangar in local metres.
    // The sliding doors are open. Only the gables above the eaves span the ends.
    inline float hangarSurfaceDistance(const hangar::Hall& hall,Vector3 eye) {
        const float height=eye.z-hall.floor_m;
        const float end=std::max(hall.aft_m-eye.x,eye.x-hall.fore_m);
        const float shell=std::max(std::abs(eye.y)-hall.halfWidth_m,height-hall.roofHeight_m(eye.y));
        const float wallsAndRoof=std::max(std::abs(shell),end);
        const float gable=std::max({std::abs(end),shell,hall.eaves_m-height});
        return std::min(wallsAndRoof,gable);
    }

    struct FlightSpeed {
        static constexpr float limit_m_s=100'000.f;
        float setting_m_s=35.f;
        void scroll(float wheel) {
            setting_m_s=std::clamp(setting_m_s*std::exp(.18f*wheel),3.f,limit_m_s);
        }
        float effective(bool boost,bool slow) const {
            return std::min(limit_m_s,setting_m_s*(boost ? 5.f : 1.f)*(slow ? .25f : 1.f));
        }
    };

    // Heading-relative boom shared by the launch and the truck. Keep wheel
    // zoom independent of the orbit so recentering never changes distance.
    struct ChaseCamera {
        static constexpr float followPitch=.29f;
        static constexpr float followSpeed_m_s=5.f/3.6f, followDelay_s=1.f;
        float zoom, yaw=0, pitch=followPitch, forwardTime=0;
        void interruptFollow() { forwardTime=0; }
        void resetOrbit() { yaw=0; pitch=followPitch; interruptFollow(); }
        void advance(float dt,float forward_m_s,bool dragging,Vector2 delta,float wheel) {
            zoom=std::clamp(zoom*std::exp(-.1f*wheel),3.7f,40.f);
            if(dragging) {
                yaw=std::remainder(yaw-delta.x*.008f,2*std::numbers::pi_v<float>);
                pitch=std::clamp(pitch+delta.y*.006f,.08f,1.35f);
            }
            // Only sustained longitudinal motion counts, never reversing,
            // wheel spin or lateral drift. Spend just the part of this
            // step beyond the qualifying second on the easing curve.
            if(dragging || !(forward_m_s>followSpeed_m_s)) {
                interruptFollow();
                return;
            }
            const float wait=followDelay_s-forwardTime;
            forwardTime=std::min(followDelay_s,forwardTime+std::max(dt,0.f));
            if(dt<=wait) return;
            const float decay=std::exp(-(dt-wait)*3.f);
            yaw*=decay;
            pitch=followPitch+(pitch-followPitch)*decay;
        }
        Vector3 arm(float heading=0) const {
            return {-std::cos(yaw+heading)*std::cos(pitch),-std::sin(yaw+heading)*std::cos(pitch),
                    std::sin(pitch)};
        }
        // Frame the vehicle below centre with the horizon still in view.
        float focusLift() const { return std::min(.12f,.55f*std::sin(pitch)); }
    };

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
        enum class Focus { blend, departure, arrival };

        // Longer transfers can clear intervening machinery while keeping
        // the same easing and the same listener as the nearby stations.
        void redirect(float seconds = .65f, float clearance = 0, Focus attention = Focus::blend) {
            if (!ready) return;
            start = pose;
            duration = std::max(.01f, seconds);
            lift = clearance;
            focus = attention;
            progress = 0;
        }
        bool moving() const { return progress < 1.f; }
        CameraPose advance(CameraPose goal, float dt) {
            dt = std::clamp(dt, 0.f, .1f);
            if (moving()) {
                progress = std::min(1.f, progress + dt / duration);
                const float t = progress * progress * (3 - 2 * progress);
                pose = start.toward(goal, t);
                pose.eye.z += 4 * lift * t * (1 - t);
                // Look ahead to the launch instead of following the floor
                // beneath the camera. Reverse the same shot when docking.
                if (focus != Focus::blend) {
                    const float remaining = focus == Focus::arrival ? 1 - t : t;
                    const float weight = remaining * remaining * remaining * remaining;
                    pose.focus = Vector3Lerp(start.focus, goal.focus, focus == Focus::arrival ? 1 - weight : weight);
                }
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
        Focus focus = Focus::blend;
        float progress = 1, duration = .65f, lift = 0;
        CameraPose pose{}, start{}, ears{};
    };
}
