#pragma once

#include <algorithm>
#include <stdexcept>
#include <vector>
#include "mechanics/mechanical_component.hpp"
#include "gas/pipe_component.hpp"

namespace SimulatorSandbox {

/*
    Piston and cylinder. The gas above the piston lives in the combustion chamber pipe component; an
    optional crankcase pipe component sits below the piston (crankcase-scavenged two-stroke engines).
    Piston motion changes both volumes and uncovers the ports cut into the cylinder wall.
*/
template<typename T>
class Cylinder : public MechanicalComponent<T> {
public:
    void setVentPressure(T pressure) { ventPressure_kPa = pressure; }
    Cylinder(PipeComponent<T>& combustionChamber, T cylinderHeight_m, T pistonArea_m2, T clearanceVolume_m3,
             PipeComponent<T>* crankcase = nullptr, T crankcaseClearanceVolume_m3 = T(0), T pistonMass_kg = T(0))
        : combustionChamber(&combustionChamber), crankcase(crankcase), cylinderHeight_m(cylinderHeight_m),
          pistonArea_m2(pistonArea_m2), clearanceVolume_m3(clearanceVolume_m3),
          crankcaseClearanceVolume_m3(crankcaseClearanceVolume_m3), pistonMass_kg(pistonMass_kg) {
        if (!std::isfinite(cylinderHeight_m) || cylinderHeight_m <= T(0)
            || !std::isfinite(pistonArea_m2) || pistonArea_m2 <= T(0)
            || !std::isfinite(clearanceVolume_m3) || clearanceVolume_m3 <= T(0)
            || (crankcase && (!std::isfinite(crankcaseClearanceVolume_m3) || crankcaseClearanceVolume_m3 <= T(0)))) {
            throw std::invalid_argument("Cylinder needs positive stroke, piston area and clearance volumes");
        }
        if (!std::isfinite(pistonMass_kg) || pistonMass_kg < T(0)) {
            throw std::invalid_argument("Piston mass must be finite and nonnegative");
        }
        initializeNormalizedPistonDrop(T(0));
    }

    // A port in the cylinder wall whose opening area is controlled by the piston. Ports above the piston
    // (exhaust, transfer) open once the piston drop passes edgeDrop; skirt ports (piston-port intake) open
    // while the drop is below edgeDrop.
    void addPort(GasConnection<T>& connection, T width_m, T edgeDrop, bool opensTowardBottomDeadCenter) {
        if (!std::isfinite(width_m) || width_m < T(0) || !std::isfinite(edgeDrop)
            || edgeDrop < T(0) || edgeDrop > T(1)) {
            throw std::invalid_argument("Port needs nonnegative width and an edge inside the stroke");
        }
        ports.push_back({&connection, width_m, edgeDrop, opensTowardBottomDeadCenter});
        updatePorts();
    }

    void calculateForces() override {
        const T underside_kPa = crankcase ? crankcase->getPressure_kPa() : ventPressure_kPa;
        pistonForce_N = (combustionChamber->getPressure_kPa() - underside_kPa) * T(1000) * pistonArea_m2;
    }

    void updateConfiguration(T) override {}

    T getNormalizedPistonDrop() const { return normalizedPistonDrop; }
    T getCylinderHeight_m() const { return cylinderHeight_m; }
    T getPistonArea_m2() const { return pistonArea_m2; }
    T getPistonForce_N() const { return pistonForce_N; }
    T getPistonMass_kg() const { return pistonMass_kg; }
    // The cylinder's identification number, as stamped on the block (1 up; unique within an engine).
    unsigned getNumber() const { return number; }
    void setNumber(unsigned value) { number = value; }
    PipeComponent<T>& getCombustionChamber() { return *combustionChamber; }
    const PipeComponent<T>& getCombustionChamber() const { return *combustionChamber; }
    T getChamberVolume_m3(T drop) const { return clearanceVolume_m3 + pistonArea_m2 * cylinderHeight_m * drop; }
    T getCrankcaseVolume_m3(T drop) const {
        return crankcaseClearanceVolume_m3 + pistonArea_m2 * cylinderHeight_m * (T(1) - drop);
    }

    // Assigns the geometry without a thermodynamic process (used while assembling the engine).
    void initializeNormalizedPistonDrop(T drop) {
        normalizedPistonDrop = drop;
        combustionChamber->setVolume_m3(getChamberVolume_m3(drop));
        if (crankcase) {
            crankcase->setVolume_m3(getCrankcaseVolume_m3(drop));
        }
        updatePorts();
    }

    // Piston motion: adiabatically compresses or expands the gas on both sides of the piston.
    void changeNormalizedPistonDrop(T drop) {
        normalizedPistonDrop = drop;
        combustionChamber->changeVolume_m3(getChamberVolume_m3(drop));
        if (crankcase) {
            crankcase->changeVolume_m3(getCrankcaseVolume_m3(drop));
        }
        updatePorts();
    }

private:
    struct Port {
        GasConnection<T>* connection;
        T width_m;
        T edgeDrop;
        bool opensTowardBottomDeadCenter;
    };

    void updatePorts() {
        for (const auto& port : ports) {
            const T uncovered = port.opensTowardBottomDeadCenter ? normalizedPistonDrop - port.edgeDrop
                                                                 : port.edgeDrop - normalizedPistonDrop;
            port.connection->setOpeningArea_m2(port.width_m * cylinderHeight_m * std::max(T(0), uncovered));
        }
    }

    PipeComponent<T>* combustionChamber;
    T ventPressure_kPa = 0;
    PipeComponent<T>* crankcase;
    std::vector<Port> ports;
    T cylinderHeight_m;
    T pistonArea_m2;
    T clearanceVolume_m3;
    T crankcaseClearanceVolume_m3;
    T normalizedPistonDrop = T(0);
    T pistonForce_N = T(0);
    T pistonMass_kg = T(0);
    unsigned number = 0;
};

} // namespace SimulatorSandbox
