#pragma once

#include "gas/pipe_component.hpp"
#include "gas/control_volume_balance.hpp"

namespace SimulatorSandbox {

template<class T>
class CombustionEngine;

template<class T>
class GasConnection {
public:
    GasConnection(PipeComponent<T>& firstComponent, PipeComponent<T>& secondComponent,
                  T openingArea_m2, T dischargeCoefficient = T(0.7))
        : firstComponent(&firstComponent), secondComponent(&secondComponent),
          openingArea_m2(openingArea_m2), dischargeCoefficient(dischargeCoefficient) {
        if (&firstComponent == &secondComponent) {
            throw std::invalid_argument("A gas connection must join two different components");
        }
        if (!std::isfinite(openingArea_m2) || openingArea_m2 < T(0)
            || !std::isfinite(dischargeCoefficient) || dischargeCoefficient < T(0)
            || dischargeCoefficient > T(1)) {
            throw std::invalid_argument("Gas connection needs nonnegative area and a discharge coefficient in [0,1]");
        }
    }

    PipeComponent<T>& getFirstComponent() const { return *firstComponent; }
    PipeComponent<T>& getSecondComponent() const { return *secondComponent; }
    T getMassFlowRate_kg_s() const { return massFlowRate_kg_s; }
    T getDischargeCoefficient() const { return dischargeCoefficient; }
    T getOpeningArea_m2() const { return openingArea_m2; }

    /*
        A centrifugal impeller in the passage pumping from the first component toward the second (a supercharger
        stage). At tip speed U it gives the gas passing forward the Euler work psi U^2 per kg (psi: slip and
        power input factor) and delivers it at the stagnation state
            T0 = T1 + psi U^2 / cp,   p0 = p1 (1 + eta psi U^2 / (cp T1))^(gamma / (gamma - 1)),
        eta the stage's isentropic efficiency, through the passage's orifice into the second. Against a higher
        pressure than p0 the gas surges back through the passage. The work it did in the last step is
        getImpellerPower_W; a stopped impeller is a plain orifice.
    */
    void setImpeller(T workCoefficient, T efficiency) {
        if (!(workCoefficient > T(0)) || !(efficiency > T(0)) || !(efficiency <= T(1))) {
            throw std::invalid_argument("An impeller needs a positive work coefficient and an efficiency in (0, 1]");
        }
        impellerWorkCoefficient = workCoefficient;
        impellerEfficiency = efficiency;
    }
    void setImpellerTipSpeed_m_s(T tipSpeed_m_s) {
        if (!std::isfinite(tipSpeed_m_s)) {
            throw std::invalid_argument("Impeller tip speed must be finite");
        }
        impellerTipSpeed_m_s = impellerWorkCoefficient > T(0) ? std::abs(tipSpeed_m_s) : T(0);
    }
    T getImpellerTipSpeed_m_s() const { return impellerTipSpeed_m_s; }
    T getImpellerPower_W() const { return impellerPower_W; }

    // Ports and valves change the flow area as the mechanism moves.
    void setOpeningArea_m2(T newOpeningArea_m2) {
        if (!std::isfinite(newOpeningArea_m2) || newOpeningArea_m2 < T(0)) {
            throw std::invalid_argument("Gas connection opening area must be nonnegative and finite");
        }
        openingArea_m2 = newOpeningArea_m2;
    }

    // One explicit step: the orifice flow evaluated at the current state is applied for deltaTime.
    // Return value is mass entering the first component; rate is positive toward the second.
    void setOneWay(bool enabled) { oneWay = enabled; }
    T exchangeGas(T deltaTime) {
        return exchangeGasAudited(deltaTime, nullptr, nullptr);
    }

    // Fixed reservoirs are outside the audited domain: pass nullptr for
    // their side. The legacy 0D model stores no bulk axial momentum.
    T exchangeGasAudited(T deltaTime, gas_audit::Balance* firstAudit, gas_audit::Balance* secondAudit) {
        if (!std::isfinite(deltaTime) || deltaTime < T(0) || deltaTime > T(10)) {
            throw std::invalid_argument("Invalid gas exchange timestep");
        }
        impellerPower_W = T(0);
        if (deltaTime == T(0)) {
            return T(0);
        }
        const bool pumping = impellerTipSpeed_m_s > T(0);
        const T firstVolume_m3 = firstComponent->volume_m3;
        const T secondVolume_m3 = secondComponent->volume_m3;
        const auto pressuresEqual = [](T a, T b) {
            return std::abs(a - b) <= T(16) * std::numeric_limits<T>::epsilon() * std::max(a, b);
        };
        if (openingArea_m2 == T(0) || dischargeCoefficient == T(0)
            || (!pumping && pressuresEqual(firstComponent->pressure_kPa, secondComponent->pressure_kPa))) {
            massFlowRate_kg_s = T(0);
            return T(0);
        }
        auto first = firstComponent->composition;
        auto second = secondComponent->composition;
        // Flow and blowdown must start from the same internally mixed state.
        first.setTemperature(first.getTemperature_Kelvin());
        second.setTemperature(second.getTemperature_Kelvin());
        const T firstPressure = first.getPressure_kPa(firstVolume_m3);
        const T secondPressure = second.getPressure_kPa(secondVolume_m3);
        struct Gas {
            T mass_kg, gasConstant, cp, temperature;
        };
        const auto gasOf = [](const FuelComposition<T>& composition, T volume_m3, T pressure_kPa) {
            const auto& p = composition.properties();
            const auto fractions = composition.massFractions();
            T gasFraction = T(0);
            T gasConstant = T(0);
            T cp = T(0);
            for (std::size_t i = 1; i < fractions.size(); ++i) {
                gasFraction += fractions[i];
                gasConstant += fractions[i] * p.gasConstants[i];
                cp += fractions[i] * p.cp[i];
            }
            gasConstant /= gasFraction;
            cp /= gasFraction;
            const T gasMass = composition.mass_kg * gasFraction;
            return Gas{gasMass, gasConstant, cp, pressure_kPa * T(1000) * volume_m3 / gasMass / gasConstant};
        };
        // The impeller delivers the first component's gas at its stagnation state.
        Gas delivered = gasOf(first, firstVolume_m3, firstPressure);
        T deliveredPressure = firstPressure;
        T work_J_kg = T(0);
        if (pumping) {
            work_J_kg = impellerWorkCoefficient * impellerTipSpeed_m_s * impellerTipSpeed_m_s;
            const T gamma = delivered.cp / (delivered.cp - delivered.gasConstant);
            deliveredPressure = firstPressure * std::pow(T(1) + impellerEfficiency * work_J_kg
                                                                    / (delivered.cp * delivered.temperature),
                                                         gamma / (gamma - T(1)));
            delivered.temperature += work_J_kg / delivered.cp;
        }
        if (pressuresEqual(deliveredPressure, secondPressure)) {
            massFlowRate_kg_s = T(0);
            return T(0);
        }
        const bool firstIsUpstream = deliveredPressure > secondPressure;
        if (oneWay && !firstIsUpstream) {
            massFlowRate_kg_s = T(0);
            return T(0);
        }
        auto& upstream = firstIsUpstream ? first : second;
        auto& downstream = firstIsUpstream ? second : first;
        const T upstreamPressure = firstIsUpstream ? deliveredPressure : secondPressure;
        const T downstreamPressure = firstIsUpstream ? secondPressure : deliveredPressure;
        const Gas upstreamGas = firstIsUpstream ? delivered : gasOf(second, secondVolume_m3, secondPressure);
        const T gasConstant = upstreamGas.gasConstant;
        const T gasMass = upstreamGas.mass_kg;
        const T temperature = upstreamGas.temperature;
        const T gamma = upstreamGas.cp / (upstreamGas.cp - gasConstant);
        const T ratio = downstreamPressure / upstreamPressure;
        const T criticalRatio = std::pow(T(2) / (gamma + T(1)), gamma / (gamma - T(1)));
        T flowFactor;
        if (ratio <= criticalRatio) {
            flowFactor = std::sqrt(gamma)
                * std::pow(T(2) / (gamma + T(1)), (gamma + T(1)) / (T(2) * (gamma - T(1))));
        } else {
            const T logRatio = std::log(ratio);
            flowFactor = std::sqrt(T(2) * gamma / (gamma - T(1))
                * std::exp(T(2) / gamma * logRatio)
                * -std::expm1((gamma - T(1)) / gamma * logRatio));
        }
        const T rate = dischargeCoefficient * openingArea_m2 * upstreamPressure * T(1000)
                       / std::sqrt(gasConstant * temperature) * flowFactor;
        T transferredMass = rate * deltaTime;
        if (!std::isfinite(rate) || rate <= T(0) || !std::isfinite(transferredMass)) {
            throw std::runtime_error("Gas connection mass flow is not representable");
        }
        if (transferredMass >= gasMass) {
            throw std::invalid_argument("Gas exchange timestep would drain the upstream component; use a smaller timestep");
        }
        // A passive orifice has no inertia. Near balance an explicit full step can
        // overshoot, reversing the next step and ringing at half the solver rate.
        // Linearize the adiabatic pressure change (dp/dm = gamma R T / V)
        // on both sides. Fixed reservoirs do not change pressure. Leave a small
        // margin for the receiver's different composition and heat capacity.
        if (!pumping && ratio > criticalRatio) {
            const T complianceInverse = (firstComponent->hasFixedState() ? T(0) : T(1) / firstVolume_m3)
                                      + (secondComponent->hasFixedState() ? T(0) : T(1) / secondVolume_m3);
            const T slope_Pa_kg = gamma * gasConstant * temperature * complianceInverse;
            const T head_Pa = (upstreamPressure - downstreamPressure) * T(1000);
            if (transferredMass * slope_Pa_kg > T(0.95) * head_Pa) {
                transferredMass = T(0.95) * head_Pa / slope_Pa_kg;
            }
        }
        const auto source = upstream;
        const T outgoingEnergy = upstream.transferGasMass(-transferredMass, downstream, T(0));
        const T work_J = firstIsUpstream ? transferredMass * work_J_kg : T(0);
        downstream.transferGasMass(transferredMass, source, -outgoingEnergy + work_J);
        impellerPower_W = work_J / deltaTime;
        const T newFirstPressure = first.getPressure_kPa(firstVolume_m3);
        const T newSecondPressure = second.getPressure_kPa(secondVolume_m3);
        const T exchangedMass = firstIsUpstream ? -transferredMass : transferredMass;
        if (firstAudit || secondAudit) {
            const double gas = 1.0 - source.liquidFuelFraction;
            const double scale = transferredMass / gas;
            const gas_audit::Inventory flow{transferredMass,
                scale * (double(source.vaporisedFuelFraction) + source.gasFuelFraction),
                scale * source.oxygenFraction, scale * source.inertGasFraction,
                scale * source.exhaustGasFraction, 0, -outgoingEnergy};
            auto* sender = firstIsUpstream ? firstAudit : secondAudit;
            auto* receiver = firstIsUpstream ? secondAudit : firstAudit;
            if (sender) sender->send(flow);
            if (receiver) {
                receiver->receive(flow);
                receiver->receive({.energy_J = work_J});
            }
        }
        firstComponent->composition = first;
        secondComponent->composition = second;
        firstComponent->pressure_kPa = newFirstPressure;
        secondComponent->pressure_kPa = newSecondPressure;
        firstComponent->restoreFixedState();
        secondComponent->restoreFixedState();
        massFlowRate_kg_s = -exchangedMass / deltaTime;
        return exchangedMass;
    }

private:
    friend class CombustionEngine<T>;
    PipeComponent<T>* firstComponent;
    PipeComponent<T>* secondComponent;
    bool oneWay = false;
    T openingArea_m2;
    T dischargeCoefficient;
    T massFlowRate_kg_s = T(0);
    T impellerWorkCoefficient = T(0);              // 0: no impeller
    T impellerEfficiency = T(1);
    T impellerTipSpeed_m_s = T(0);
    T impellerPower_W = T(0);
};

} // namespace SimulatorSandbox
