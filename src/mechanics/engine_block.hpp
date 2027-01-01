#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>
#include <vector>
#include "layout/engine_layout.hpp"

namespace SimulatorSandbox {

// X runs along the crankshaft; Y is lateral and Z is up.
template<class T>
struct EngineBlockPose {
    std::array<T, 3> position_m{};
    std::array<T, 3> orientation_rad{}; // roll, pitch, yaw
};

template<class T>
struct EngineBlockParameters {
    // The block's mass and moments until the engine gets a layout; from then on they follow from it.
    T mass_kg;
    std::array<T, 3> momentOfInertia_kgm2;
    T mountFrequency_Hz = T(8);
    T mountDampingRatio = T(0.35);
};

template<class T>
class EngineBlock {
public:
    struct Load {
        std::array<T, 3> force{};
        std::array<T, 3> torque{};
    };

    explicit EngineBlock(const EngineBlockParameters<T>& parameters)
        : mass_kg(parameters.mass_kg), momentOfInertia_kgm2(parameters.momentOfInertia_kgm2),
          frequency_rad_s(T(2) * std::numbers::pi_v<T> * parameters.mountFrequency_Hz),
          dampingRate_per_s(T(2) * parameters.mountDampingRatio * frequency_rad_s) {
        if (!positive(mass_kg) || !positive(frequency_rad_s) || !positive(dampingRate_per_s)) {
            throw std::invalid_argument("Engine block needs positive mass, mount frequency and damping");
        }
        for (const T inertia : momentOfInertia_kgm2) {
            if (!positive(inertia)) {
                throw std::invalid_argument("Engine block needs positive moments of inertia");
            }
        }
    }

    EngineBlockPose<T> getPose() const { return pose; }
    // Equal and opposite reaction at the moving side of the mount.
    // Static weight is already included in the chassis mass.
    Load mountReaction() const {
        Load result{};
        const T spring = frequency_rad_s * frequency_rad_s;
        for (int i=0;i<3;++i) {
            result.force[i]=(mass_kg+rotorMass_kg)*(spring*pose.position_m[i]+dampingRate_per_s*linearSpeed_m_s[i]);
            result.torque[i]=(momentOfInertia_kgm2[i]+(i ? rotorTransverse_kgm2 : T(0)))*
                (spring*pose.orientation_rad[i]+dampingRate_per_s*angularSpeed_rad_s[i]);
        }
        return result;
    }

    /*
        The mass and moments (about the frame axes through the mount origin) the block moves with: set from the
        layout (see layout_mass) once the engine has one, so the parts placed decide how the block rocks.
    */
    void setMassProperties(T mass, const std::array<T, 3>& momentOfInertia, const std::array<T, 3>& centre_m) {
        if (!positive(mass) || !std::ranges::all_of(momentOfInertia, [](T inertia) { return positive(inertia); })) {
            throw std::invalid_argument("Engine block needs positive mass and moments of inertia");
        }
        mass_kg = mass;
        momentOfInertia_kgm2 = momentOfInertia;
        centreOfMass_m = centre_m;
    }
    T getMass_kg() const { return mass_kg; }
    const std::array<T, 3>& getMomentOfInertia_kgm2() const { return momentOfInertia_kgm2; }
    const std::array<T, 3>& getCentreOfMass_m() const { return centreOfMass_m; }

    // Mount motion includes the rotor carried by the bearings; dry block properties stay separate.
    // Azimuth-averaged transverse inertia of a thin rotor plus the hub's parallel-axis term.
    void setRotorPayload(T mass, T polar, T hubX) {
        rotorMass_kg = mass;
        rotorTransverse_kgm2 = T(.5) * polar + mass * hubX * hubX;
    }

    // The block's outer skin, in its own frame: drawn by the 3D view and the body the airflow pushes on.
    void setShell(std::vector<ShellPart<T>> parts) {
        for (const auto& part : parts) {
            const bool valid = part.shape == ShellShape::box
                ? positive(part.b_m[0]) && positive(part.b_m[1]) && positive(part.b_m[2])
                : positive(part.radiusA_m) && part.radiusB_m >= T(0);
            if (!valid) {
                throw std::invalid_argument("Engine shell parts need positive sizes");
            }
        }
        shell = std::move(parts);
    }
    const std::vector<ShellPart<T>>& getShell() const { return shell; }

    // External load (e.g. propeller thrust) added to the next updateConfiguration only.
    void addLoad(const Load& load) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            pendingLoad.force[axis] += load.force[axis];
            pendingLoad.torque[axis] += load.torque[axis];
        }
    }

    void updateConfiguration(T dt, Load load) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            load.force[axis] += pendingLoad.force[axis];
            load.torque[axis] += pendingLoad.torque[axis];
        }
        pendingLoad = {};
        // Implicit Euler for the spring-damper, measured from the static (gravity-loaded) rest pose.
        const T springRate_per_s2 = frequency_rad_s * frequency_rad_s;
        const T denominator = T(1) + dt * (dampingRate_per_s + dt * springRate_per_s2);
        for (std::size_t axis = 0; axis < 3; ++axis) {
            const auto advance = [&](T& position, T& speed, T acceleration) {
                speed = (speed + dt * (acceleration - springRate_per_s2 * position)) / denominator;
                position += dt * speed;
            };
            advance(pose.position_m[axis], linearSpeed_m_s[axis], load.force[axis] / (mass_kg + rotorMass_kg));
            advance(pose.orientation_rad[axis], angularSpeed_rad_s[axis],
                    load.torque[axis] / (momentOfInertia_kgm2[axis] + (axis ? rotorTransverse_kgm2 : T(0))));
        }
    }

    void applyImpulse(const Load& impulse) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            linearSpeed_m_s[axis] += impulse.force[axis] / (mass_kg + rotorMass_kg);
            angularSpeed_rad_s[axis] += impulse.torque[axis] / (momentOfInertia_kgm2[axis] + (axis ? rotorTransverse_kgm2 : T(0)));
        }
    }

private:
    static bool positive(T value) { return std::isfinite(value) && value > T(0); }

    T mass_kg;
    std::array<T, 3> momentOfInertia_kgm2;
    std::array<T, 3> centreOfMass_m{};
    T rotorMass_kg{}, rotorTransverse_kgm2{};
    T frequency_rad_s;
    T dampingRate_per_s;
    EngineBlockPose<T> pose;
    Load pendingLoad;
    std::array<T, 3> linearSpeed_m_s{};
    std::array<T, 3> angularSpeed_rad_s{};
    std::vector<ShellPart<T>> shell;
};

} // namespace SimulatorSandbox
