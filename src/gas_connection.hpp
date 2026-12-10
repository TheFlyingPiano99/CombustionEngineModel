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
        firstComponent.getPressure_kPa();
        secondComponent.getPressure_kPa();
        if (!std::isfinite(openingArea_m2) || openingArea_m2 < T(0)
            || !std::isfinite(dischargeCoefficient) || dischargeCoefficient < T(0)
            || dischargeCoefficient > T(1)) {
            throw std::invalid_argument("Gas connection needs nonnegative area and a discharge coefficient in [0,1]");
        }
    }

    PipeComponent<T>& getFirstComponent() const { return *firstComponent; }
    PipeComponent<T>& getSecondComponent() const { return *secondComponent; }
    T getMassFlowRate_kg_s() const { return massFlowRate_kg_s; }

    // Return value is mass entering the first component; rate is positive toward the second.
    T exchangeGas(T deltaTime) {
        if (!std::isfinite(deltaTime) || deltaTime < T(0) || deltaTime > T(10)) {
            throw std::invalid_argument("Invalid gas exchange timestep");
        }
        auto& volume = firstComponent->getGasVolume();
        auto& other = secondComponent->getGasVolume();
        const T availableVolume_m3 = firstComponent->getVolume_m3();
        const T otherVolume_m3 = secondComponent->getVolume_m3();
        volume.validateParcel();
        other.validateParcel();
        volume.getPressure_kPa(availableVolume_m3);
        other.getPressure_kPa(otherVolume_m3);
        if (deltaTime == T(0)) {
            return T(0);
        }
        auto first = volume;
        auto second = other;
        if (openingArea_m2 > T(0) && dischargeCoefficient > T(0)) {
            const T firstPressure = first.getPressure_kPa(availableVolume_m3);
            const T secondPressure = second.getPressure_kPa(otherVolume_m3);
            if (std::abs(firstPressure - secondPressure)
                > T(16) * std::numeric_limits<T>::epsilon() * std::max(firstPressure, secondPressure)) {
                // Flow and blowdown must start from the same internally mixed state.
                first.setTemperature(first.getTemperature_Kelvin());
                second.setTemperature(second.getTemperature_Kelvin());
            }
        }
        T remaining = deltaTime;
        unsigned int iteration = 0;
        while (openingArea_m2 > T(0) && dischargeCoefficient > T(0) && remaining > T(0)) {
            if (++iteration > 100000) {
                throw std::runtime_error("Gas exchange did not converge within its integration budget");
            }
            const T firstPressure = first.getPressure_kPa(availableVolume_m3);
            const T secondPressure = second.getPressure_kPa(otherVolume_m3);
            const T scale = std::max(firstPressure, secondPressure);
            if (std::abs(firstPressure - secondPressure)
                <= T(16) * std::numeric_limits<T>::epsilon() * scale) {
                break;
            }
            auto& upstream = firstPressure > secondPressure ? first : second;
            auto& downstream = firstPressure > secondPressure ? second : first;
            const T upstreamVolume_m3 = firstPressure > secondPressure ? availableVolume_m3 : otherVolume_m3;
            const T downstreamVolume_m3 = firstPressure > secondPressure ? otherVolume_m3 : availableVolume_m3;
            const T upstreamPressure = std::max(firstPressure, secondPressure);
            const T downstreamPressure = std::min(firstPressure, secondPressure);
            const auto p = upstream.properties();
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
            if (!std::isfinite(rate) || rate <= T(0)) {
                throw std::runtime_error("Gas connection mass flow is not representable");
            }
            const T stepTime = std::min(remaining, T(0.01) * gasMass / rate);
            const T proposedMass = rate * stepTime;
            if (!std::isfinite(proposedMass) || proposedMass <= T(0) || stepTime <= T(0)) {
                throw std::runtime_error("Gas connection integration step is not representable");
            }
            const auto transfer = [&](T mass, FuelComposition<T>& donor, FuelComposition<T>& receiver) {
                donor = upstream;
                receiver = downstream;
                const T outgoingEnergy = donor.transferGasMass(-mass, downstream, T(0));
                receiver.transferGasMass(mass, upstream, -outgoingEnergy);
            };
            FuelComposition<T> donor;
            FuelComposition<T> receiver;
            transfer(proposedMass, donor, receiver);
            const bool reachesEquilibrium =
                donor.getPressure_kPa(upstreamVolume_m3) < receiver.getPressure_kPa(downstreamVolume_m3);
            if (reachesEquilibrium) {
                T low = T(0);
                T high = proposedMass;
                for (int step = 0; step < std::numeric_limits<T>::digits; ++step) {
                    const T middle = (low + high) / T(2);
                    transfer(middle, donor, receiver);
                    if (donor.getPressure_kPa(upstreamVolume_m3) < receiver.getPressure_kPa(downstreamVolume_m3)) {
                        high = middle;
                    } else {
                        low = middle;
                    }
                }
                transfer(low, donor, receiver);
            }
            upstream = donor;
            downstream = receiver;
            if (reachesEquilibrium || stepTime == remaining) {
                break;
            }
            remaining -= stepTime;
        }
        const T exchangedMass = first.mass_kg - volume.mass_kg;
        const T rate = exchangedMass / deltaTime;
        if (!std::isfinite(rate)) {
            throw std::runtime_error("Average gas connection flow is not representable");
        }
        volume = first;
        other = second;
        massFlowRate_kg_s = -rate;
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
