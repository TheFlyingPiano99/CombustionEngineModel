#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include "constants.hpp"


template<class T>
class GasConnection;

template<class T>
struct FuelComposition {
    static_assert(std::is_floating_point_v<T>, "Thermodynamics requires a floating-point type");

public:
    unsigned int octaneRating = 95;
    T liquidFuelFraction = T(0);
    T vaporisedFuelFraction = T(0);
    T gasFuelFraction = T(0);
    T exhaustGasFraction = T(0);
    T liquidFuelTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T vaporisedFuelTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T gasFuelTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T exhaustGasTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T oxygenFraction = T(0);
    T inertGasFraction = T(0);
    T oxidizerTemperature_Kelvin = T(Constants::roomTemperature_Kelvin);
    T autoignitionIntegral = T(0);
    bool flameIgnited = false;
    T mass_kg = T(0);
    T volume_m3 = T(0.001);

    T getPressure_kPa() const {
        validateParcel();
        const auto p = properties();
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T pressure = T(0);
        for (std::size_t i = 1; i < fractions.size(); ++i) {
            pressure += fractions[i] * p.gasConstants[i] * kelvin[i];
        }
        pressure *= mass_kg / volume_m3 / T(1000);
        if (!std::isfinite(pressure) || pressure < T(0)) {
            throw std::runtime_error("Parcel pressure is not representable");
        }
        return pressure;
    }

    T getInternalEnergy_J() const {
        validateParcel();
        const auto p = properties();
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T energy = (fractions[1] + fractions[2]) * p.latentHeat;
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            energy += fractions[i] * (p.cp[i] * (kelvin[i] - T(Constants::roomTemperature_Kelvin))
                                      - p.gasConstants[i] * kelvin[i]);
        }
        energy *= mass_kg;
        if (!std::isfinite(energy)) {
            throw std::runtime_error("Parcel internal energy is not representable");
        }
        return energy;
    }

    T getTemperature_Kelvin() const {
        validateComposition();
        const auto p = properties();
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T capacity = T(0);
        T energy = T(0);
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            const T cv = fractions[i] * (p.cp[i] - p.gasConstants[i]);
            capacity += cv;
            energy += cv * kelvin[i];
        }
        if (capacity == T(0)) {
            return T(Constants::roomTemperature_Kelvin);
        }
        const T result = energy / capacity;
        if (!std::isfinite(result) || result <= T(0)) {
            throw std::runtime_error("Parcel temperature is not representable");
        }
        return result;
    }

    // Fractions are masses per unit total parcel mass; deltaTime is in seconds.
    void evolveThermodynamics(T deltaTime, T ambientTemperature_Kelvin,
                              T ambientPressure_kPa, bool spark = false) {
        evolve(deltaTime, ambientTemperature_Kelvin, ambientPressure_kPa, spark,
               false, volume_m3, T(10));
    }

    // Returns boundary work in joules, positive when the parcel expands.
    T evolveInVolume(T deltaTime, T ambientTemperature_Kelvin, T newVolume_m3,
                     bool spark = false, T heatTransferRate_per_s = T(10)) {
        validateParcel();
        if (!std::isfinite(newVolume_m3) || newVolume_m3 <= T(0)
            || (deltaTime == T(0) && newVolume_m3 != volume_m3)) {
            throw std::invalid_argument("A volume change requires a positive timestep and volume");
        }
        return evolve(deltaTime, ambientTemperature_Kelvin, T(101.325), spark,
                      true, newVolume_m3, heatTransferRate_per_s);
    }

private:
    friend class GasConnection<T>;

    T transferGasMass(T transferredMass_kg, const FuelComposition& sourceVolume,
                      T incomingEnergy_J) {
        validateParcel();
        if (!std::isfinite(transferredMass_kg)) {
            throw std::invalid_argument("Transferred gas mass must be finite");
        }
        if (transferredMass_kg == T(0)) {
            return T(0);
        }
        const auto p = properties();
        auto fractions = massFractions();
        const T initialEnergy = getInternalEnergy_J();
        T flowEnergy;
        if (transferredMass_kg > T(0)) {
            sourceVolume.validateComposition();
            const auto source = sourceVolume.massFractions();
            if (sourceVolume.octaneRating != octaneRating
                && (source[1] + source[2] + source[3]) > T(0)) {
                throw std::invalid_argument("Fuel/product gas exchange requires the same PRF octane rating");
            }
            T sourceGas = T(0);
            for (std::size_t i = 1; i < source.size(); ++i) {
                sourceGas += source[i];
            }
            if (sourceGas == T(0)) {
                throw std::invalid_argument("An incoming source volume must contain gas");
            }
            const T originalMass = mass_kg;
            this->mass_kg += transferredMass_kg;
            if (!std::isfinite(this->mass_kg)) {
                throw std::invalid_argument("Resulting parcel mass is not representable");
            }
            fractions[0] *= originalMass / this->mass_kg;
            for (std::size_t i = 1; i < fractions.size(); ++i) {
                fractions[i] = (originalMass * fractions[i] + transferredMass_kg * source[i] / sourceGas)
                              / this->mass_kg;
            }
            flowEnergy = incomingEnergy_J;
            this->setMassFractions(fractions);
            T cpTotal = T(0);
            T cvTotal = T(0);
            for (std::size_t i = 0; i < fractions.size(); ++i) {
                cpTotal += this->mass_kg * fractions[i] * p.cp[i];
                cvTotal += this->mass_kg * fractions[i] * (p.cp[i] - p.gasConstants[i]);
            }
            const T latent = this->mass_kg * (fractions[1] + fractions[2]) * p.latentHeat;
            this->setTemperature((initialEnergy + flowEnergy + cpTotal * T(Constants::roomTemperature_Kelvin) - latent) / cvTotal);
            this->autoignitionIntegral = T(0);
        } else {
            T gasFraction = T(0);
            T gasConstant = T(0);
            T gasCapacity = T(0);
            T oldCapacity = T(0);
            for (std::size_t i = 0; i < fractions.size(); ++i) {
                oldCapacity += mass_kg * fractions[i] * (p.cp[i] - p.gasConstants[i]);
                if (i != 0) {
                    gasFraction += fractions[i];
                    gasConstant += fractions[i] * p.gasConstants[i];
                    gasCapacity += fractions[i] * (p.cp[i] - p.gasConstants[i]);
                }
            }
            const T removed = -transferredMass_kg;
            if (gasFraction == T(0) || removed > mass_kg * gasFraction) {
                throw std::invalid_argument("Cannot remove more gas than the parcel contains");
            }
            const T originalMass = mass_kg;
            this->mass_kg -= removed;
            if (this->mass_kg == T(0)) {
                fractions.fill(T(0));
                this->setMassFractions(fractions);
                this->setTemperature(T(Constants::roomTemperature_Kelvin));
            } else {
                fractions[0] *= originalMass / this->mass_kg;
                for (std::size_t i = 1; i < fractions.size(); ++i) {
                    fractions[i] = std::max(T(0), originalMass * fractions[i]
                                           - removed * fractions[i] / gasFraction) / this->mass_kg;
                }
                this->setMassFractions(fractions);
                T newCapacity = T(0);
                for (std::size_t i = 0; i < fractions.size(); ++i) {
                    newCapacity += this->mass_kg * fractions[i] * (p.cp[i] - p.gasConstants[i]);
                }
                this->setTemperature(getTemperature_Kelvin()
                    * std::pow(newCapacity / oldCapacity, gasConstant / gasCapacity));
            }
            flowEnergy = this->getInternalEnergy_J() - initialEnergy;
        }
        if ((this->vaporisedFuelFraction + this->gasFuelFraction) == T(0) || this->oxygenFraction == T(0)) {
            this->flameIgnited = false;
            this->autoignitionIntegral = T(0);
        }
        this->getPressure_kPa();
        if (!std::isfinite(flowEnergy)) {
            throw std::runtime_error("Gas exchange energy is not representable");
        }
        return flowEnergy;
    }

    T evolve(T deltaTime, T ambientTemperature_Kelvin, T ambientPressure_kPa,
             bool spark, bool volumeBased, T newVolume_m3, T heatTransferRate_per_s) {
        auto mass = massFractions();
        const auto kelvinByPhase = temperatures();
        if (!std::isfinite(deltaTime) || deltaTime < T(0)
            || !std::isfinite(ambientTemperature_Kelvin) || ambientTemperature_Kelvin <= T(0)
            || !std::isfinite(ambientPressure_kPa) || ambientPressure_kPa <= T(0)
            || !std::isfinite(heatTransferRate_per_s) || heatTransferRate_per_s < T(0)
            || !std::isfinite(autoignitionIntegral) || autoignitionIntegral < T(0)
            || autoignitionIntegral > T(1)) {
            throw std::invalid_argument("Invalid thermodynamic timestep, environment or ignition state");
        }
        validateComposition();
        T totalMass = T(0);
        for (T fraction : mass) {
            totalMass += fraction;
        }
        // Bound both integration cost and the explicit ignition/heat-release step.
        if (deltaTime > T(10)) {
            throw std::invalid_argument("Thermodynamic timestep must not exceed 10 seconds");
        }
        if (deltaTime == T(0) || totalMass == T(0)) {
            if (volumeBased && deltaTime > T(0)) {
                volume_m3 = newVolume_m3;
            }
            return T(0);
        }
        const auto steps = static_cast<unsigned int>(std::ceil(deltaTime / T(0.0001)));
        const T dt = deltaTime / T(steps);
        const auto p = properties();
        const auto& cp = p.cp;
        const auto& gasConstants = p.gasConstants;
        const T molecularMass = p.molecularMass;
        const T isoMole = p.isoMole;
        const T oxygenPerFuel = p.oxygenPerFuel;
        const T productMolecularMass = p.productMolecularMass;
        const T latentHeat = p.latentHeat;
        const T heatingValue = p.heatingValue;
        const T referenceTemperature = T(Constants::roomTemperature_Kelvin);
        T energy = (mass[1] + mass[2]) * latentHeat;
        for (std::size_t i = 0; i < mass.size(); ++i) {
            energy += mass[i] * (cp[i] * (kelvinByPhase[i] - referenceTemperature)
                                - (volumeBased ? gasConstants[i] * kelvinByPhase[i] : T(0)));
        }
        const auto gasConstant = [&]() {
            T result = T(0);
            for (std::size_t i = 1; i < mass.size(); ++i) {
                result += mass[i] * gasConstants[i];
            }
            return result;
        };
        const auto heatCapacity = [&]() {
            T result = T(0);
            for (std::size_t i = 0; i < mass.size(); ++i) {
                result += mass[i] * (cp[i] - (volumeBased ? gasConstants[i] : T(0)));
            }
            return result;
        };
        const auto temperature = [&]() {
            return referenceTemperature
                   + (energy - (mass[1] + mass[2]) * latentHeat
                      + (volumeBased ? gasConstant() * referenceTemperature : T(0))) / heatCapacity();
        };
        const auto saturationPressure = [&](T kelvin) {
            if (kelvin <= T(0)) {
                return T(0);
            }
            // Clausius-Clapeyron anchored at the normal boiling points (kPa).
            const T heptane = T(101.325) * std::exp(T(31770) / T(8.314462618)
                                                * (T(1) / T(371.58) - T(1) / kelvin));
            const T iso = T(101.325) * std::exp(T(30790) / T(8.314462618)
                                            * (T(1) / T(372.39) - T(1) / kelvin));
            return isoMole * iso + (T(1) - isoMole) * heptane;
        };
        T induction = autoignitionIntegral;
        bool burning = flameIgnited;
        T kelvin = temperature();
        T boundaryWork_J = T(0);
        const T logVolumeChange = volumeBased ? std::log(newVolume_m3) - std::log(volume_m3) : T(0);
        const T halfLogVolumeStep = logVolumeChange / T(steps) / T(2);
        const auto volumeWork = [&]() {
            if (volumeBased && halfLogVolumeStep != T(0)) {
                const T capacity = heatCapacity();
                const T nextTemperature = kelvin * std::exp(-gasConstant() / capacity * halfLogVolumeStep);
                const T energyChange = capacity * (nextTemperature - kelvin);
                energy += energyChange;
                boundaryWork_J -= mass_kg * energyChange;
                kelvin = nextTemperature;
            }
        };
        for (unsigned int step = 0; step < steps; ++step) {
            volumeWork();
            const T currentVolume = volumeBased
                ? std::exp(std::log(volume_m3) + logVolumeChange * ((T(step) + T(0.5)) / T(steps)))
                : volume_m3;
            const T capacity = heatCapacity();
            energy += capacity * (ambientTemperature_Kelvin - kelvin)
                      * -std::expm1(-dt * heatTransferRate_per_s);

            const T condensable = mass[0] + mass[1];
            if (condensable > T(0)) {
                const T carrierMoles = mass[2] / molecularMass
                                       + mass[3] / productMolecularMass
                                       + mass[4] / T(31.998) + mass[5] / T(28.0134);
                const auto phaseResidual = [&](T vapor) {
                    const T candidateCapacity = capacity + (vapor - mass[1])
                        * (cp[1] - cp[0] - (volumeBased ? gasConstants[1] : T(0)));
                    const T candidateGasConstant = gasConstant() + (vapor - mass[1]) * gasConstants[1];
                    const T candidateTemperature = referenceTemperature
                        + (energy - (vapor + mass[2]) * latentHeat
                           + (volumeBased ? candidateGasConstant * referenceTemperature : T(0)))
                          / candidateCapacity;
                    if (candidateTemperature <= T(0)) {
                        return std::numeric_limits<T>::max();
                    }
                    const T vaporMoles = vapor / molecularMass;
                    const T partialPressure = volumeBased
                        ? mass_kg * vapor * gasConstants[1] * candidateTemperature / currentVolume / T(1000)
                        : (carrierMoles == T(0) ? ambientPressure_kPa
                           : ambientPressure_kPa * vaporMoles / (vaporMoles + carrierMoles));
                    return partialPressure - saturationPressure(candidateTemperature);
                };
                T equilibriumVapor;
                if (phaseResidual(T(0)) >= T(0)) {
                    equilibriumVapor = T(0);
                } else if (phaseResidual(condensable) <= T(0)) {
                    equilibriumVapor = condensable;
                } else {
                    T low = T(0);
                    T high = condensable;
                    for (int iteration = 0; iteration < std::numeric_limits<T>::digits; ++iteration) {
                        const T middle = (low + high) / T(2);
                        if (phaseResidual(middle) > T(0)) {
                            high = middle;
                        } else {
                            low = middle;
                        }
                    }
                    equilibriumVapor = (low + high) / T(2);
                }
                mass[1] += (equilibriumVapor - mass[1]) * -std::expm1(-dt / T(0.01));
                mass[0] = condensable - mass[1];
            }
            kelvin = temperature();
            const T combustible = mass[1] + mass[2];
            if (combustible > T(0) && mass[4] > T(0)) {
                burning = burning || spark || induction == T(1);
                T burnTime = burning ? dt : T(0);
                if (!burning && kelvin >= T(650)) {
                    // Douaud-Eyzat delay, seconds and atmospheres. Below ON 50,
                    // continue log(delay) with its ON-50 tangent, avoiding ON=0 singularity.
                    const T octaneFactor = octaneRating >= 50
                        ? std::pow(T(octaneRating) / T(100), T(3.402))
                        : std::pow(T(0.5), T(3.402))
                          * std::exp(T(3.402) * (T(octaneRating) - T(50)) / T(50));
                    const T logDelay = std::log(T(0.01768) * octaneFactor)
                        - T(1.7) * std::log((volumeBased
                            ? mass_kg * gasConstant() * kelvin / currentVolume / T(1000)
                            : ambientPressure_kPa) / T(101.325))
                        + T(3800) / kelvin;
                    const T delay = std::exp(logDelay);
                    const T timeToIgnition = (T(1) - induction) * delay;
                    if (timeToIgnition <= dt) {
                        induction = T(1);
                        burning = true;
                        burnTime = dt - timeToIgnition;
                    } else {
                        induction += dt / delay;
                    }
                }
                if (burning) {
                    const T burned = std::min(combustible * -std::expm1(-burnTime / T(0.002)),
                                              mass[4] / oxygenPerFuel);
                    const T vaporBurned = burned * (mass[1] / combustible);
                    const T gasBurned = burned - vaporBurned;
                    mass[1] = std::max(T(0), mass[1] - vaporBurned);
                    mass[2] = std::max(T(0), mass[2] - gasBurned);
                    mass[4] = std::max(T(0), mass[4] - burned * oxygenPerFuel);
                    mass[3] += burned * (T(1) + oxygenPerFuel);
                    energy += burned * heatingValue;
                    if (mass[4] == T(0) || mass[1] + mass[2] == T(0)) {
                        burning = false;
                        induction = T(0);
                    }
                }
            } else {
                burning = false;
                induction = T(0);
            }
            kelvin = temperature();
            volumeWork();
            if (!std::isfinite(kelvin) || kelvin <= T(0)) {
                throw std::runtime_error("Thermodynamic integration produced an invalid temperature");
            }
        }
        if (volumeBased
            && (!std::isfinite(mass_kg * gasConstant() * kelvin / newVolume_m3 / T(1000))
                || !std::isfinite(boundaryWork_J))) {
            throw std::runtime_error("Parcel pressure or work is not representable");
        }
        setMassFractions(mass);
        setTemperature(kelvin);
        autoignitionIntegral = induction;
        flameIgnited = burning;
        if (volumeBased) {
            volume_m3 = newVolume_m3;
        }
        return boundaryWork_J;
    }

    struct Properties {
        std::array<T, 6> cp;
        std::array<T, 6> gasConstants;
        T molecularMass;
        T isoMole;
        T oxygenPerFuel;
        T productMolecularMass;
        T latentHeat;
        T heatingValue;
    };

    Properties properties() const {
        if (octaneRating > 100) {
            throw std::invalid_argument("The PRF surrogate supports octane numbers from 0 to 100");
        }
        const T isoVolume = T(octaneRating) / T(100);
        const T isoMass = isoVolume * T(692)
                         / (isoVolume * T(692) + (T(1) - isoVolume) * T(684));
        const T heptaneMass = T(1) - isoMass;
        const T fuelMoles = isoMass / T(114.2285) + heptaneMass / T(100.2019);
        const T oxygenPerFuel = T(31.998) * (T(12.5) * isoMass / T(114.2285)
                                           + T(11) * heptaneMass / T(100.2019));
        const T productMolecularMass = (T(1) + oxygenPerFuel)
            / (T(17) * isoMass / T(114.2285) + T(15) * heptaneMass / T(100.2019));
        return {{isoMass * T(2120) + heptaneMass * T(2240), T(1700), T(1700),
                 T(1300), T(918), T(1040)},
                {T(0), T(8314.462618) * fuelMoles, T(8314.462618) * fuelMoles,
                 T(8314.462618) / productMolecularMass, T(8314.462618) / T(31.998),
                 T(8314.462618) / T(28.0134)},
                T(1) / fuelMoles, (isoMass / T(114.2285)) / fuelMoles,
                oxygenPerFuel, productMolecularMass,
                isoMass * T(307000) + heptaneMass * T(365000),
                isoMass * T(44300000) + heptaneMass * T(44600000)};
    }

    std::array<T, 6> massFractions() const {
        return {liquidFuelFraction, vaporisedFuelFraction, gasFuelFraction,
                exhaustGasFraction, oxygenFraction, inertGasFraction};
    }

    std::array<T, 6> temperatures() const {
        return {liquidFuelTemperature_Kelvin, vaporisedFuelTemperature_Kelvin,
                gasFuelTemperature_Kelvin, exhaustGasTemperature_Kelvin,
                oxidizerTemperature_Kelvin, oxidizerTemperature_Kelvin};
    }

    void setMassFractions(const std::array<T, 6>& fractions) {
        liquidFuelFraction = fractions[0];
        vaporisedFuelFraction = fractions[1];
        gasFuelFraction = fractions[2];
        exhaustGasFraction = fractions[3];
        oxygenFraction = fractions[4];
        inertGasFraction = fractions[5];
    }

    void setTemperature(T kelvin) {
        if (!std::isfinite(kelvin) || kelvin <= T(0)) {
            throw std::runtime_error("Thermodynamic integration produced an invalid temperature");
        }
        liquidFuelTemperature_Kelvin = vaporisedFuelTemperature_Kelvin
            = gasFuelTemperature_Kelvin = exhaustGasTemperature_Kelvin
            = oxidizerTemperature_Kelvin = kelvin;
    }

    void validateComposition() const {
        if (octaneRating > 100) {
            throw std::invalid_argument("The PRF surrogate supports octane numbers from 0 to 100");
        }
        const auto fractions = massFractions();
        const auto kelvin = temperatures();
        T total = T(0);
        for (std::size_t i = 0; i < fractions.size(); ++i) {
            if (!std::isfinite(fractions[i]) || fractions[i] < T(0) || fractions[i] > T(1)
                || !std::isfinite(kelvin[i]) || kelvin[i] <= T(0)) {
                throw std::invalid_argument("Mass fractions and absolute temperatures must be physical");
            }
            total += fractions[i];
        }
        if (total != T(0) && std::abs(total - T(1)) > T(64) * std::numeric_limits<T>::epsilon()) {
            throw std::invalid_argument("Nonempty parcel mass fractions must sum to one");
        }
    }

    void validateParcel() const {
        validateComposition();
        const auto fractions = massFractions();
        const bool empty = std::all_of(fractions.begin(), fractions.end(), [](T value) { return value == T(0); });
        if (!std::isfinite(mass_kg) || mass_kg < T(0)
            || !std::isfinite(volume_m3) || volume_m3 <= T(0)
            || (empty != (mass_kg == T(0)))) {
            throw std::invalid_argument("Parcel needs a positive volume and mass consistent with its composition");
        }
    }
};


