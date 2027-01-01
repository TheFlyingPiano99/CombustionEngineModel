#pragma once

namespace SimulatorSandbox {

template<typename T>
class MechanicalComponent {
public:
    virtual void calculateForces() = 0;
    virtual void updateConfiguration(T deltaTime) = 0;
    virtual ~MechanicalComponent() = default;
};

} // namespace SimulatorSandbox
