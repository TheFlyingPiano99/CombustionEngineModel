#pragma once

#include "pipe_component.hpp"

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
    T getOpeningArea_m2() const { return openingArea_m2; }

    // Ports and valves change the flow area as the mechanism moves.
    void setOpeningArea_m2(T newOpeningArea_m2) {
        if (!std::isfinite(newOpeningArea_m2) || newOpeningArea_m2 < T(0)) {
            throw std::invalid_argument("Gas connection opening area must be nonnegative and finite");
        }
        openingArea_m2 = newOpeningArea_m2;
    }

    // One explicit step: the orifice flow evaluated at the current state is applied for deltaTime.
    // Return value is mass entering the first component; rate is positive toward the second.
    T exchangeGas(T deltaTime) {
        if (!std::isfinite(deltaTime) || deltaTime < T(0) || deltaTime > T(10)) {
            throw std::invalid_argument("Invalid gas exchange timestep");
        }
        if (deltaTime == T(0)) {
            return T(0);
        }
        const T firstVolume_m3 = firstComponent->volume_m3;
        const T secondVolume_m3 = secondComponent->volume_m3;
        const auto pressuresEqual = [](T a, T b) {
            return std::abs(a - b) <= T(16) * std::numeric_limits<T>::epsilon() * std::max(a, b);
        };
        if (openingArea_m2 == T(0) || dischargeCoefficient == T(0)
            || pressuresEqual(firstComponent->pressure_kPa, secondComponent->pressure_kPa)) {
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
        if (pressuresEqual(firstPressure, secondPressure)) {
            massFlowRate_kg_s = T(0);
            return T(0);
        }
        const bool firstIsUpstream = firstPressure > secondPressure;
        auto& upstream = firstIsUpstream ? first : second;
        auto& downstream = firstIsUpstream ? second : first;
        const T upstreamVolume_m3 = firstIsUpstream ? firstVolume_m3 : secondVolume_m3;
        const T upstreamPressure = std::max(firstPressure, secondPressure);
        const T downstreamPressure = std::min(firstPressure, secondPressure);
        const auto& p = upstream.properties();
        const auto fractions = upstream.massFractions();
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
        const T gasMass = upstream.mass_kg * gasFraction;
        const T temperature = upstreamPressure * T(1000) * upstreamVolume_m3 / gasMass / gasConstant;
        const T gamma = cp / (cp - gasConstant);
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
        const T transferredMass = rate * deltaTime;
        if (!std::isfinite(rate) || rate <= T(0) || !std::isfinite(transferredMass)) {
            throw std::runtime_error("Gas connection mass flow is not representable");
        }
        if (transferredMass >= gasMass) {
            throw std::invalid_argument("Gas exchange timestep would drain the upstream component; use a smaller timestep");
        }
        const auto source = upstream;
        const T outgoingEnergy = upstream.transferGasMass(-transferredMass, downstream, T(0));
        downstream.transferGasMass(transferredMass, source, -outgoingEnergy);
        const T newFirstPressure = first.getPressure_kPa(firstVolume_m3);
        const T newSecondPressure = second.getPressure_kPa(secondVolume_m3);
        const T exchangedMass = firstIsUpstream ? -transferredMass : transferredMass;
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
    T openingArea_m2;
    T dischargeCoefficient;
    T massFlowRate_kg_s = T(0);
};
