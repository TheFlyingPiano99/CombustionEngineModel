#include "gas/fuel_composition.hpp"
#include "workshop/dialogue.hpp"
#include "gas/gas_connection.hpp"
#include "editor/engine_document.hpp"
#include "editor/engine_editor.hpp"
#include "editor/engine_schematic.hpp"
#include "editor/engine_toolbox.hpp"
#include "editor/engine_editor_panel.hpp"
#include "common/constants.hpp"
#include "common/linearalgebra.hpp"
#include "audio/engine_audio_synthesis.hpp"
#include "audio/exhaust_audio_pump.hpp"
#include "airflow/CFD_simulation.hpp"
#include "character/engineer_girl.hpp"
#include "workshop/test_stand.hpp"
#include "character/character_animation.hpp"
#include "workshop/hangar.hpp"
#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <optional>
#include <numeric>
#include <iostream>
#include <numbers>
#include <chrono>
#include <limits>
#include <thread>
#include <vector>
#include <cmath>

namespace {
template<class T = double>
auto drawing(const char* file) {
    return engine_document::load<T>(std::filesystem::path(ENGINE_DESIGN_DIR) / file);
}

template<class T = double>
auto loadEngine(const char* file) {
    const auto doc = drawing<T>(file);
    return doc.assemble(doc.design);
}

void require(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void near(double actual, double expected, double tolerance, const char* message) {
    require(std::isfinite(actual) && std::abs(actual - expected) <= tolerance, message);
}

template<class T>
double totalMass(const FuelComposition<T>& fuel) {
    return double(fuel.liquidFuelFraction) + double(fuel.vaporisedFuelFraction)
           + double(fuel.gasFuelFraction) + double(fuel.exhaustGasFraction)
           + double(fuel.oxygenFraction) + double(fuel.inertGasFraction);
}

template<unsigned int octane>
FuelComposition<double> gasMixture(double temperature) {
    FuelComposition<double> fuel;
    fuel.octaneRating = octane;
    fuel.gasFuelFraction = 0.05;
    fuel.oxygenFraction = 0.22;
    fuel.inertGasFraction = 0.73;
    fuel.gasFuelTemperature_Kelvin = temperature;
    fuel.oxidizerTemperature_Kelvin = temperature;
    fuel.mass_kg = 0.0005;
    return fuel;
}

// Volume at which the parcel's current state has the requested absolute pressure.
template<class T>
T volumeFor(const FuelComposition<T>& fuel, T pressure_kPa) {
    return fuel.getPressure_kPa(T(1)) / pressure_kPa;
}

template<class T>
void setMass(PipeComponent<T>& pipe, T mass_kg) {
    auto composition = pipe.getComposition();
    composition.mass_kg = mass_kg;
    pipe.setComposition(composition);
}

void phaseChangeConservesEnergy() {
    FuelComposition<double> liquid;
    liquid.octaneRating = 100;
    liquid.liquidFuelFraction = 0.1;
    liquid.inertGasFraction = 0.9;
    liquid.mass_kg = 0.001;
    liquid.liquidFuelTemperature_Kelvin = liquid.oxidizerTemperature_Kelvin = 350;
    const double initialEnergy = liquid.getInternalEnergy_J();
    auto compressed = liquid;
    liquid.evolve(0.0001, 350, 0.001, false, 0);
    compressed.evolve(0.0001, 350, 0.00001, false, 0);
    require(liquid.vaporisedFuelFraction > 0, "Warm liquid must evaporate into dry gas");
    require(liquid.getTemperature_Kelvin() < 350, "Evaporation must absorb sensible heat");
    require(compressed.vaporisedFuelFraction < liquid.vaporisedFuelFraction,
            "A smaller volume must suppress evaporation");
    near(totalMass(liquid), 1, 1e-14, "Phase change must conserve mass");
    near(liquid.getInternalEnergy_J(), initialEnergy, 1e-10,
         "Rigid adiabatic evaporation must conserve internal energy");

    FuelComposition<double> vapor;
    vapor.octaneRating = 100;
    vapor.vaporisedFuelFraction = 1;
    vapor.vaporisedFuelTemperature_Kelvin = 300;
    vapor.mass_kg = 0.001;
    const double vaporEnergy = vapor.getInternalEnergy_J();
    vapor.evolve(0.0001, 300, 0.001, false, 0);
    require(vapor.liquidFuelFraction > 0, "Supersaturated pure vapor must condense");
    require(vapor.getTemperature_Kelvin() > 300, "Condensation must release latent heat");
    near(vapor.getInternalEnergy_J(), vaporEnergy, 1e-10, "Condensation must conserve internal energy");

    FuelComposition<double> boiling;
    boiling.octaneRating = 100;
    boiling.liquidFuelFraction = 1;
    boiling.liquidFuelTemperature_Kelvin = 400;
    boiling.mass_kg = 0.001;
    const double boilingEnergy = boiling.getInternalEnergy_J();
    boiling.evolve(0.0001, 400, 0.001, false, 0);
    require(boiling.vaporisedFuelFraction > 0, "Pure superheated liquid must boil");
    near(boiling.getInternalEnergy_J(), boilingEnergy, 1e-10, "Boiling must conserve internal energy");

    FuelComposition<double> cold;
    cold.octaneRating = 100;
    cold.liquidFuelFraction = 1;
    cold.liquidFuelTemperature_Kelvin = 200;
    cold.mass_kg = 0.001;
    cold.evolve(0.0001, 200, 0.001, false, 0);
    require(cold.getTemperature_Kelvin() > 0, "Energy-limited vaporization must not produce negative temperature");
}

void heatExchangeAndMixing() {
    FuelComposition<double> inert;
    inert.octaneRating = 100;
    inert.inertGasFraction = 1;
    inert.oxidizerTemperature_Kelvin = 500;
    inert.mass_kg = 0.001;
    inert.evolve(0.02, 300, 0.001);
    near(inert.oxidizerTemperature_Kelvin, 300 + 200 * std::exp(-0.02 / 0.1),
         1e-10, "Sensible heat exchange must follow Newton cooling");

    FuelComposition<double> mixed;
    mixed.octaneRating = 100;
    mixed.gasFuelFraction = mixed.inertGasFraction = 0.5;
    mixed.gasFuelTemperature_Kelvin = 400;
    mixed.oxidizerTemperature_Kelvin = 300;
    mixed.mass_kg = 0.001;
    const double energy = mixed.getInternalEnergy_J();
    mixed.evolve(0.0001, mixed.getTemperature_Kelvin(), 0.001, false, 0);
    near(mixed.getInternalEnergy_J(), energy, 1e-10, "Internal thermal mixing must conserve energy");
    near(mixed.gasFuelTemperature_Kelvin, mixed.oxidizerTemperature_Kelvin, 0,
         "Phases must share a thermal equilibrium temperature");
}

void combustionConservesMassAndEnergy() {
    auto fuel = gasMixture<100>(400);
    const double initialEnergy = fuel.getInternalEnergy_J();
    const double initialPressure = fuel.getPressure_kPa(0.0005);
    const double pressure = fuel.evolve(0.0001, 400, 0.0005, true, 0);
    const double burned = 0.05 - fuel.gasFuelFraction;
    const double oxygenPerFuel = 12.5 * 31.998 / 114.2285;
    require(burned > 0 && fuel.flameIgnited, "Spark must initiate combustion");
    near(0.22 - fuel.oxygenFraction, burned * oxygenPerFuel, 1e-14,
         "Combustion must consume stoichiometric oxygen");
    near(fuel.exhaustGasFraction, burned * (1 + oxygenPerFuel), 1e-14,
         "Exhaust must contain both reacted fuel and oxygen mass");
    near(totalMass(fuel), 1, 1e-14, "Combustion must conserve total mass");
    near(fuel.getInternalEnergy_J(), initialEnergy + fuel.mass_kg * burned * 44300000, 1e-10,
         "Constant-volume combustion must conserve internal plus chemical energy");
    near(pressure, fuel.getPressure_kPa(0.0005), 0, "Evolution must return the post-step pressure");
    require(pressure > initialPressure && fuel.getTemperature_Kelvin() > 400,
            "Combustion in a rigid volume must raise temperature and pressure");
    const double before = fuel.gasFuelFraction;
    fuel.evolve(0.0001, 400, 0.0005);
    require(fuel.gasFuelFraction < before, "Established combustion must persist without another spark");

    auto starved = gasMixture<100>(400);
    starved.gasFuelFraction = 0.1;
    starved.oxygenFraction = 0.001;
    starved.inertGasFraction = 0.899;
    starved.evolve(0.0001, 400, 0.0005, true);
    near(starved.oxygenFraction, 0, 1e-18, "Combustion must stop at the oxygen limit");
    near(starved.gasFuelFraction, 0.1 - 0.001 / oxygenPerFuel, 1e-14,
         "Oxygen-starved fuel must remain unburned");
    require(!starved.flameIgnited, "The flame must extinguish when oxygen is exhausted");
    near(totalMass(starved), 1, 1e-14, "Oxygen-limited combustion must conserve mass");

    auto burnout = gasMixture<100>(400);
    burnout.evolve(0.0001, 400, 0.0005, true, 0);
    burnout.evolve(0.05, 400, 0.0005, false, 0);
    require(!burnout.flameIgnited && burnout.gasFuelFraction > 0,
            "The flame must go out below the lean limit, not linger until the last fuel trace burns");
}

void vaporAndGasBothBurn() {
    auto fuel = gasMixture<100>(700);
    fuel.gasFuelFraction = fuel.vaporisedFuelFraction = 0.025;
    fuel.vaporisedFuelTemperature_Kelvin = 700;
    fuel.evolve(0.0001, 700, 0.0005, true);
    require(fuel.gasFuelFraction < 0.025 && fuel.vaporisedFuelFraction < 0.025,
            "Both combustible gas fields must participate in combustion");
    near(totalMass(fuel), 1, 1e-14, "Mixed vapor/gas combustion must conserve mass");
}

void ignitionDependsOnOctanePressureAndTemperature() {
    const auto evolveAt = [](auto& fuel, double dt, double kelvin, double pressure_kPa) {
        fuel.evolve(dt, kelvin, volumeFor(fuel, pressure_kPa));
    };
    auto lowOctane = gasMixture<70>(900);
    auto highOctane = gasMixture<100>(900);
    evolveAt(lowOctane, 0.0015, 900, 3000);
    evolveAt(highOctane, 0.0015, 900, 3000);
    require(lowOctane.flameIgnited && lowOctane.exhaustGasFraction > 0,
            "Low-octane fuel must autoignite sooner");
    require(!highOctane.flameIgnited && highOctane.exhaustGasFraction == 0,
            "High-octane fuel must resist autoignition at the same conditions");
    auto base = gasMixture<100>(900);
    auto hot = gasMixture<100>(1100);
    auto compressed = base;
    evolveAt(base, 0.0001, 900, 3000);
    evolveAt(hot, 0.0001, 1100, 3000);
    evolveAt(compressed, 0.0001, 900, 6000);
    const double delay = 0.01768 * std::pow(3000 / 101.325, -1.7) * std::exp(3800.0 / 900);
    near(base.autoignitionIntegral, 0.0001 / delay, 1e-12,
         "Induction must use seconds, atmospheres and the stated delay correlation");
    require(hot.autoignitionIntegral > base.autoignitionIntegral
            && compressed.autoignitionIntegral > base.autoignitionIntegral,
            "Higher temperature and pressure must shorten ignition delay");
    auto heptane = gasMixture<0>(900);
    evolveAt(heptane, 0.0001, 900, 3000);
    require(heptane.flameIgnited, "ON zero must have a finite positive ignition delay");

    auto almostIgnited = gasMixture<100>(900);
    almostIgnited.autoignitionIntegral = 0.99;
    evolveAt(almostIgnited, 0.0001, 900, 3000);
    const double burnTime = 0.0001 - 0.01 * delay;
    near(almostIgnited.gasFuelFraction, 0.05 * std::exp(-burnTime / 0.002), 1e-12,
         "Fuel must burn only during the part of the timestep after ignition");
}

void noUncommandedCombustion() {
    auto cold = gasMixture<95>(300);
    cold.evolve(0.1, 300, 0.0005);
    near(cold.gasFuelFraction, 0.05, 0, "Cold unignited fuel must not burn");
    require(cold.autoignitionIntegral == 0 && !cold.flameIgnited,
            "Cold fuel must not accumulate autoignition progress");
    FuelComposition<double> noOxygen;
    noOxygen.gasFuelFraction = 1;
    noOxygen.gasFuelTemperature_Kelvin = 1200;
    noOxygen.mass_kg = 0.0005;
    noOxygen.evolve(0.01, 1200, volumeFor(noOxygen, 3000.0), true);
    near(noOxygen.gasFuelFraction, 1, 0, "Fuel without oxygen must not burn, even with a spark");
    require(noOxygen.exhaustGasFraction == 0, "Fuel alone cannot create exhaust");
}

void timestepConsistencyAndFloat() {
    auto single = gasMixture<95>(900);
    auto divided = single;
    const double volume = volumeFor(single, 3000.0);
    single.evolve(0.004, 900, volume, true);
    for (int step = 0; step < 40; ++step) {
        divided.evolve(0.0001, 900, volume, true);
    }
    near(single.gasFuelFraction, divided.gasFuelFraction, 1e-8,
         "Subdividing a timestep must preserve fuel consumption");
    near(single.exhaustGasTemperature_Kelvin, divided.exhaustGasTemperature_Kelvin,
         0.1, "Subdividing a timestep must preserve heat release");

    FuelComposition<float> fuel;
    fuel.gasFuelFraction = 0.05f;
    fuel.oxygenFraction = 0.22f;
    fuel.inertGasFraction = 0.73f;
    fuel.mass_kg = 0.0005f;
    float pressure = 0;
    for (int step = 0; step < 100; ++step) {
        pressure = fuel.evolve(0.0001f, Constants::roomTemperature_Kelvin, 0.0005f, step == 0, 0);
    }
    near(totalMass(fuel), 1, 64 * std::numeric_limits<float>::epsilon(),
         "Float integration must conserve mass over repeated calls");
    require(std::isfinite(pressure) && pressure > 500,
            "Float volume evolution must produce a finite combustion pressure rise");
}

void invalidInputsAndNoOps() {
    auto fuel = gasMixture<95>(300);
    fuel.evolve(0, 300, 0.0005, true);
    require(!fuel.flameIgnited && fuel.gasFuelFraction == 0.05,
            "A zero timestep must not mutate state or latch a spark");
    FuelComposition<double> empty;
    near(empty.evolve(0.01, 400, 0.001, true), 0, 0, "An empty parcel must have zero pressure");
    require(totalMass(empty) == 0 && !empty.flameIgnited, "An empty parcel must be a no-op");
    const auto rejects = [](auto operation) {
        bool rejected = false;
        try {
            operation();
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "Invalid physical input must throw invalid_argument");
    };
    rejects([&] { fuel.evolve(-1, 300, 0.0005); });
    rejects([&] { fuel.evolve(11, 300, 0.0005); });
    rejects([&] { fuel.evolve(0.01, 0, 0.0005); });
    rejects([&] { fuel.evolve(0.01, 300, 0); });
    rejects([&] { fuel.evolve(0.01, 300, 0.0005, false, -1); });
    rejects([&] { fuel.evolve(std::numeric_limits<double>::quiet_NaN(), 300, 0.0005); });
    rejects([&] { fuel.evolve(0.01, std::numeric_limits<double>::infinity(), 0.0005); });
    rejects([&] { fuel.changeVolume_m3(0.0005, 0); });
    rejects([&] { fuel.changeVolume_m3(0, 0.0005); });
    fuel.oxygenFraction = -1;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    require(fuel.gasFuelFraction == 0.05 && fuel.oxygenFraction == -1,
            "Rejected input must not partially mutate the parcel");
    fuel.oxygenFraction = 0.1;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    fuel.oxygenFraction = 0.22;
    fuel.gasFuelTemperature_Kelvin = -10;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    fuel.gasFuelTemperature_Kelvin = 300;
    fuel.autoignitionIntegral = 2;
    rejects([&] { fuel.evolve(0.01, 300, 0.0005); });
    fuel.autoignitionIntegral = 0;
    fuel.gasFuelTemperature_Kelvin = std::numeric_limits<double>::max();
    bool numericalFailure = false;
    try {
        fuel.evolve(0.01, 300, 0.0005);
    } catch (const std::runtime_error&) {
        numericalFailure = true;
    }
    require(numericalFailure, "Nonfinite numerical results must be surfaced explicitly");
    require(fuel.gasFuelFraction == 0.05
            && fuel.gasFuelTemperature_Kelvin == std::numeric_limits<double>::max(),
            "Numerical failure must leave the original state unchanged");
}

void idealGasPressure() {
    FuelComposition<double> nitrogen;
    nitrogen.inertGasFraction = 1;
    nitrogen.oxidizerTemperature_Kelvin = 300;
    nitrogen.mass_kg = 0.001;
    const double gasConstant = 8314.462618 / 28.0134;
    near(nitrogen.getPressure_kPa(0.001), gasConstant * 300 / 1000, 1e-12,
         "Pressure must follow the ideal gas law with kPa units");
    near(nitrogen.getPressure_kPa(0.0005), 2 * gasConstant * 300 / 1000, 1e-12,
         "Halving volume at fixed temperature must double pressure");
    nitrogen.inertGasFraction = 0.9;
    nitrogen.liquidFuelFraction = 0.1;
    near(nitrogen.getPressure_kPa(0.0005), 1.8 * gasConstant * 300 / 1000, 1e-12,
         "Liquid fuel must not contribute ideal-gas pressure");
}

void adiabaticVolumeChange() {
    FuelComposition<double> nitrogen;
    nitrogen.inertGasFraction = 1;
    nitrogen.oxidizerTemperature_Kelvin = 500;
    nitrogen.mass_kg = 0.001;
    const double gasConstant = 8314.462618 / 28.0134;
    const double cv = 1040 - gasConstant;
    const double initialEnergy = nitrogen.getInternalEnergy_J();
    const double initialPressure = nitrogen.getPressure_kPa(0.0005);
    const double expectedTemperature = 500 * std::pow(0.5, gasConstant / cv);
    const double expandedPressure = nitrogen.changeVolume_m3(0.0005, 0.001);
    near(nitrogen.getTemperature_Kelvin(), expectedTemperature, 1e-10,
         "Adiabatic expansion must follow T*V^(gamma-1)=constant");
    near(expandedPressure, initialPressure * std::pow(0.5, 1040 / cv), 1e-10,
         "Adiabatic pressure must follow P*V^gamma=constant");
    near(expandedPressure, nitrogen.getPressure_kPa(0.001), 1e-12,
         "A volume change must return the pressure at the new volume");
    const double work = initialEnergy - nitrogen.getInternalEnergy_J();
    near(work, nitrogen.mass_kg * cv * (500 - expectedTemperature), 1e-10,
         "Expansion work must equal the lost internal energy");
    require(work > 0, "Expansion must produce positive work");
    nitrogen.changeVolume_m3(0.001, 0.0005);
    near(nitrogen.getTemperature_Kelvin(), 500, 1e-10, "Reversible compression must restore temperature");
    near(nitrogen.getInternalEnergy_J(), initialEnergy, 1e-10, "Compression must return the expansion work");

    auto charge = gasMixture<70>(900);
    const auto unchanged = charge;
    charge.changeVolume_m3(0.0005, 0.00025);
    require(charge.gasFuelFraction == unchanged.gasFuelFraction && charge.autoignitionIntegral == 0
            && !charge.flameIgnited && charge.getTemperature_Kelvin() > 900,
            "A volume change must only compress the gas, not run combustion or ignition");
}

FuelComposition<double> nitrogenVolume(double mass, double temperature) {
    FuelComposition<double> result;
    result.inertGasFraction = 1;
    result.mass_kg = mass;
    result.oxidizerTemperature_Kelvin = temperature;
    return result;
}

void pressureDrivenExchangeConservesState() {
    PipeComponent<double> donorPipe(nitrogenVolume(0.002, 500));
    PipeComponent<double> receiverPipe(nitrogenVolume(0.0005, 300));
    const auto& donor = donorPipe.getComposition();
    const auto& receiver = receiverPipe.getComposition();
    const double totalEnergy = donor.getInternalEnergy_J() + receiver.getInternalEnergy_J();
    const double initialDifference = donor.getPressure_kPa(0.001) - receiver.getPressure_kPa(0.001);
    GasConnection<double> connection(donorPipe, receiverPipe, 0.000002);
    const double transferred = connection.exchangeGas(0.002);
    require(transferred < 0 && donor.mass_kg < 0.002 && receiver.mass_kg > 0.0005,
            "Gas must flow from high pressure to low pressure and update both volumes");
    near(connection.getMassFlowRate_kg_s(), -transferred / 0.002, 0,
         "The connection must store a rate positive from its first component toward its second");
    const double rateBeforeNoOp = connection.getMassFlowRate_kg_s();
    connection.exchangeGas(0);
    near(connection.getMassFlowRate_kg_s(), rateBeforeNoOp, 0,
         "A zero timestep must preserve the last connection rate");
    near(donor.mass_kg + receiver.mass_kg, 0.0025, 1e-17, "Exchange must conserve total mass");
    near(donor.getInternalEnergy_J() + receiver.getInternalEnergy_J(), totalEnergy, 1e-10,
         "Exchange must conserve total internal energy including flow work");
    near(transferred, donor.mass_kg - 0.002, 1e-18, "Returned mass must be signed into the bound volume");
    require(donor.getTemperature_Kelvin() < 500 && receiver.getTemperature_Kelvin() > 300,
            "Blowdown must cool the donor and incoming enthalpy must heat the receiver");
    require(donor.getPressure_kPa(0.001) - receiver.getPressure_kPa(0.001) < initialDifference,
            "Exchange must reduce the pressure difference");
    near(donorPipe.getPressure_kPa(), donor.getPressure_kPa(0.001), 0,
         "Exchange must update the donor component's stored pressure");
    near(receiverPipe.getPressure_kPa(), receiver.getPressure_kPa(0.001), 0,
         "Exchange must update the receiving component's stored pressure");
    require(donorPipe.getPressure_kPa() - receiverPipe.getPressure_kPa() > 0.5 * initialDifference,
            "A single exchange step must not jump to pressure equilibrium");
    const auto donorBeforeDrain = donor;
    const double rateBeforeDrain = connection.getMassFlowRate_kg_s();
    bool drainRejected = false;
    try {
        connection.exchangeGas(10);
    } catch (const std::invalid_argument&) {
        drainRejected = true;
    }
    require(drainRejected && donor.mass_kg == donorBeforeDrain.mass_kg
            && connection.getMassFlowRate_kg_s() == rateBeforeDrain,
            "A step that would drain the donor must be rejected without changing state");
    for (int step = 0; step < 10000; ++step) {
        connection.exchangeGas(0.001);
    }
    require(std::abs(donorPipe.getPressure_kPa() - receiverPipe.getPressure_kPa()) < 0.01 * initialDifference,
            "Repeated small exchange steps must approach equal pressure");
    near(donor.getInternalEnergy_J() + receiver.getInternalEnergy_J(), totalEnergy, 1e-9,
         "Repeated exchange steps must conserve energy");
    require(donor.mass_kg > 0 && receiver.mass_kg > 0, "Exchange cannot overdraw a gas volume");

    FuelComposition<double> liquidMixture;
    liquidMixture.liquidFuelFraction = 0.4;
    liquidMixture.inertGasFraction = 0.6;
    liquidMixture.mass_kg = 0.001;
    PipeComponent<double> liquidPipe(liquidMixture);
    const auto& liquid = liquidPipe.getComposition();
    PipeComponent<double> vacuumPipe;
    const auto& vacuum = vacuumPipe.getComposition();
    GasConnection<double> liquidConnection(liquidPipe, vacuumPipe, 0.000001);
    liquidConnection.exchangeGas(0.001);
    near(liquid.mass_kg * liquid.liquidFuelFraction, 0.0004, 1e-18,
         "Pressure-driven gas exchange must retain liquid in its original volume");
    require(vacuum.mass_kg > 0 && vacuum.liquidFuelFraction == 0,
            "A vacuum may fill with gas but must not receive liquid");
    near(totalMass(vacuum), 1, 1e-14, "A filled vacuum must have normalized composition");

    liquidMixture = {};
    liquidMixture.liquidFuelFraction = 0.9;
    liquidMixture.inertGasFraction = 0.1;
    liquidMixture.mass_kg = 0.001;
    liquidMixture.oxidizerTemperature_Kelvin = 1000;
    liquidPipe.setComposition(liquidMixture);
    PipeComponent<double> gasPipe(nitrogenVolume(0.00028, 300));
    const auto& gas = gasPipe.getComposition();
    const double nonuniformEnergy = liquid.getInternalEnergy_J() + gas.getInternalEnergy_J();
    GasConnection<double> nonuniform(liquidPipe, gasPipe, 0.000001);
    require(nonuniform.exchangeGas(0.001) != 0,
            "Different initial phase temperatures must not stall pressure-driven exchange");
    near(liquid.getInternalEnergy_J() + gas.getInternalEnergy_J(), nonuniformEnergy, 1e-10,
         "Initial internal thermal mixing must conserve the connected volumes' energy");
}

void connectionFlowLawAndDirection() {
    PipeComponent<double> sourcePipe(nitrogenVolume(0.002, 300));
    PipeComponent<double> vacuumPipe;
    const auto& source = sourcePipe.getComposition();
    const auto& vacuum = vacuumPipe.getComposition();
    const auto initial = source;
    const double r = 8314.462618 / 28.0134;
    const double gamma = 1040 / (1040 - r);
    const double expectedRate = 0.7 * 0.000001 * source.getPressure_kPa(0.001) * 1000
        / std::sqrt(r * 300) * std::sqrt(gamma)
        * std::pow(2 / (gamma + 1), (gamma + 1) / (2 * (gamma - 1)));
    GasConnection<double> connection(sourcePipe, vacuumPipe, 0.000001);
    const double chokedMass = -connection.exchangeGas(0.000001);
    near(chokedMass, expectedRate * 0.000001, 1e-18,
         "Choked flow must follow the compressible-orifice law in SI units");

    PipeComponent<double> upstreamPipe(initial);
    PipeComponent<double> downstreamPipe(nitrogenVolume(0.0002, 300));
    const auto& upstream = upstreamPipe.getComposition();
    const auto& downstream = downstreamPipe.getComposition();
    GasConnection<double> choked(upstreamPipe, downstreamPipe, 0.000001);
    near(-choked.exchangeGas(0.000001), chokedMass, 1e-18,
         "Choked flow must be insensitive to downstream pressure below the critical ratio");
    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition(nitrogenVolume(0.0018, 300));
    GasConnection<double> subsonic(upstreamPipe, downstreamPipe, 0.000001);
    const double subsonicMass = -subsonic.exchangeGas(0.000001);
    require(subsonicMass > 0 && subsonicMass < chokedMass,
            "Subsonic flow near equal pressure must be smaller than choked flow");

    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition({});
    GasConnection<double> larger(upstreamPipe, downstreamPipe, 0.000002);
    near(-larger.exchangeGas(0.000001), 2 * chokedMass, 1e-18,
         "Opening area must control exchanged mass");
    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition({});
    GasConnection<double> reverse(downstreamPipe, upstreamPipe, 0.000001);
    near(reverse.exchangeGas(0.000001), chokedMass, 1e-18,
         "Flow must reverse automatically when the other volume has higher pressure");
    near(upstream.mass_kg, source.mass_kg, 1e-18, "Call orientation must not change donor evolution");
    near(downstream.getInternalEnergy_J(), vacuum.getInternalEnergy_J(), 1e-12,
         "Call orientation must not change received flow energy");
    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition({});
    GasConnection<double> restricted(upstreamPipe, downstreamPipe, 0.000001, 0.35);
    near(-restricted.exchangeGas(0.000001), chokedMass / 2, 1e-18,
         "Discharge coefficient must scale the exchanged mass");

    upstreamPipe.setComposition(initial);
    downstreamPipe.setComposition(nitrogenVolume(0.0005, 300));
    PipeComponent<double> dividedUpstreamPipe(upstream);
    PipeComponent<double> dividedDownstreamPipe(downstream);
    const auto& dividedUpstream = dividedUpstreamPipe.getComposition();
    const auto& dividedDownstream = dividedDownstreamPipe.getComposition();
    GasConnection<double> singleStep(upstreamPipe, downstreamPipe, 0.00001);
    GasConnection<double> divided(dividedUpstreamPipe, dividedDownstreamPipe, 0.00001);
    singleStep.exchangeGas(0.01);
    for (int step = 0; step < 100; ++step) {
        divided.exchangeGas(0.0001);
    }
    near(upstream.getPressure_kPa(0.001), dividedUpstream.getPressure_kPa(0.001), 0.05,
         "Pressure-driven integration must remain accurate under timestep subdivision");
    near(downstream.getPressure_kPa(0.001), dividedDownstream.getPressure_kPa(0.001), 0.05,
         "Receiver pressure must remain accurate under timestep subdivision");
}

void smallFloatOutflowFromLargeReservoir() {
    const auto runExchange = []<class T>() {
        constexpr T volume = T(1'000'000);
        PipeComponent<T> reservoir(FuelComposition<T>::createEnvironmentAir(T(350), volume), T(350), volume);
        auto gas = FuelComposition<T>::createEnvironmentAir(T(300), T(0.0025));
        gas.mass_kg *= T(0.5);
        PipeComponent<T> receiver(gas, T(300), T(0.0025));
        GasConnection<T> connection(reservoir, receiver, T(0.006));
        const T exchanged = connection.exchangeGas(T(1e-5));
        require(exchanged < T(0) && connection.getMassFlowRate_kg_s() > T(0),
                "Tiny reservoir outflows must report their mass and direction even below the donor's mass precision");
        return receiver.getTemperature_Kelvin();
    };
    const float floatTemperature = runExchange.template operator()<float>();
    const double doubleTemperature = runExchange.template operator()<double>();
    near(floatTemperature, doubleTemperature, 1e-3,
         "A tiny float outflow must transfer the same energy as the double-precision reference");
}

void exchangeIsIndependentOfThermodynamics() {
    auto hot = gasMixture<100>(900);
    hot.mass_kg = 0.001;
    hot.flameIgnited = true;
    FuelComposition<double> vacuum;
    vacuum.octaneRating = 100;
    PipeComponent<double> hotPipe(hot);
    PipeComponent<double> vacuumPipe(vacuum);
    GasConnection<double> connection(hotPipe, vacuumPipe, 0.000001);
    const double initialFuel = hot.mass_kg * hot.gasFuelFraction;
    const double initialOxygen = hot.mass_kg * hot.oxygenFraction;
    connection.exchangeGas(0.001);
    hot = hotPipe.getComposition();
    vacuum = vacuumPipe.getComposition();
    near(hot.mass_kg * hot.gasFuelFraction + vacuum.mass_kg * vacuum.gasFuelFraction,
         initialFuel, 1e-18, "Exchange must transfer fuel without burning it");
    near(hot.mass_kg * hot.oxygenFraction + vacuum.mass_kg * vacuum.oxygenFraction,
         initialOxygen, 1e-18, "Exchange must conserve oxygen without reacting it");
    require(hot.exhaustGasFraction == 0 && vacuum.exhaustGasFraction == 0
            && vacuum.autoignitionIntegral == 0 && !vacuum.flameIgnited,
            "Exchange must not run combustion or import flame history");
    const double mass = hot.mass_kg;
    hot.evolve(0.0001, 900, 0.001, false, 0);
    near(hot.mass_kg, mass, 0, "Thermodynamic evolution must not exchange gas");
    require(hot.exhaustGasFraction > 0, "Combustion must run only when thermodynamics are advanced");

    PipeComponent<double> firstPipe(nitrogenVolume(0.001, 600));
    PipeComponent<double> secondPipe(nitrogenVolume(0.002, 300));
    const auto& first = firstPipe.getComposition();
    const auto& second = secondPipe.getComposition();
    GasConnection<double> equal(firstPipe, secondPipe, 0.00001);
    near(equal.exchangeGas(1), 0, 0, "Equal-pressure volumes must not advect gas");
    near(first.oxidizerTemperature_Kelvin, 600, 0, "Equal-pressure exchange must not conduct heat");
    GasConnection<double> closed(firstPipe, secondPipe, 0);
    setMass(secondPipe, second.mass_kg / 2);
    near(closed.exchangeGas(1), 0, 0, "A closed connection must not transfer gas");
    GasConnection<double> zeroTime(firstPipe, secondPipe, 0.00001);
    near(zeroTime.exchangeGas(0), 0, 0, "A zero timestep must not transfer gas");

    FuelComposition<float> floatDonor;
    floatDonor.gasFuelFraction = 0.05f;
    floatDonor.oxygenFraction = 0.22f;
    floatDonor.inertGasFraction = 0.73f;
    floatDonor.mass_kg = 0.002f;
    auto floatReceiver = floatDonor;
    floatReceiver.mass_kg = 0.0001f;
    const double energy = floatDonor.getInternalEnergy_J() + floatReceiver.getInternalEnergy_J();
    PipeComponent<float> floatDonorPipe(floatDonor);
    PipeComponent<float> floatReceiverPipe(floatReceiver);
    GasConnection<float> floatConnection(floatDonorPipe, floatReceiverPipe, 0.0001f);
    const float floatInitialDifference = floatDonorPipe.getPressure_kPa() - floatReceiverPipe.getPressure_kPa();
    for (int step = 0; step < 500; ++step) {
        floatConnection.exchangeGas(0.001f);
    }
    floatDonor = floatDonorPipe.getComposition();
    floatReceiver = floatReceiverPipe.getComposition();
    near(floatDonor.mass_kg + floatReceiver.mass_kg, 0.0021, 5e-9,
         "Float pressure equalization must conserve mass");
    near(floatDonor.getInternalEnergy_J() + floatReceiver.getInternalEnergy_J(), energy, 0.01,
         "Float pressure equalization must conserve energy");
    require(std::abs(floatDonor.getPressure_kPa(0.001f) - floatReceiver.getPressure_kPa(0.001f))
                < 0.01f * floatInitialDifference,
            "Repeated float exchange steps must approach equal pressure");
}

void invalidParcelInputs() {
    const auto rejects = [](auto operation) {
        bool rejected = false;
        try {
            operation();
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "Invalid parcel input must throw invalid_argument");
    };
    PipeComponent<double> fuelPipe;
    require(fuelPipe.getPressure_kPa() == 0, "An empty component must have zero pressure");
    FuelComposition<double> fuel;
    fuel.inertGasFraction = 1;
    rejects([&] { fuel.getPressure_kPa(0.001); });
    rejects([&] { fuelPipe.setComposition(fuel); });
    require(fuelPipe.getComposition().mass_kg == 0 && fuelPipe.getPressure_kPa() == 0,
            "A rejected composition must leave the component unchanged");
    fuel.mass_kg = 0.001;
    fuelPipe.setComposition(fuel);
    near(fuelPipe.getPressure_kPa(), fuel.getPressure_kPa(0.001), 0,
         "Setting a composition must store its pressure");
    const double energy = fuel.getInternalEnergy_J();
    const double pressure = fuelPipe.getPressure_kPa();
    rejects([&] { fuelPipe.evolve(0.001, -1); });
    rejects([&] { fuelPipe.evolve(-0.001); });
    rejects([&] { fuelPipe.changeVolume_m3(0); });
    PipeComponent<double> emptyPipe;
    GasConnection<double> connection(fuelPipe, emptyPipe, 0.000001);
    rejects([&] { connection.exchangeGas(-0.002); });
    rejects([&] { connection.exchangeGas(std::numeric_limits<double>::infinity()); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, fuelPipe, 0.000001); });
    rejects([&] { setMass(emptyPipe, 0.001); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, -1); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, 0.000001, 1.1); });
    rejects([&] { GasConnection<double> invalid(fuelPipe, emptyPipe, 0.000001, std::numeric_limits<double>::quiet_NaN()); });
    fuel.octaneRating = 101;
    rejects([&] { fuel.getPressure_kPa(0.001); });
    rejects([&] { fuel.evolve(0.001, 300, 0.001); });
    rejects([&] { fuelPipe.setComposition(fuel); });
    auto differentFuel = gasMixture<100>(300);
    differentFuel.mass_kg = 0.002;
    emptyPipe.setComposition(differentFuel);
    rejects([&] { connection.exchangeGas(0.001); });
    near(fuelPipe.getComposition().mass_kg, 0.001, 0, "Rejected gas exchange must not change mass");
    near(fuelPipe.getComposition().getInternalEnergy_J(), energy, 0,
         "Rejected operations must not change energy");
    near(fuelPipe.getPressure_kPa(), pressure, 0, "Rejected operations must not change stored pressure");
    near(fuelPipe.getVolume_m3(), 0.001, 0, "Rejected operations must not change geometry");
}

void pressureIntegrationAndFloat() {
    auto charge = gasMixture<100>(Constants::roomTemperature_Kelvin);
    charge.mass_kg = 0.0005;
    CombustionEngine<double> engine(charge, Constants::roomTemperature_Kelvin, 0.0005);
    const double before = engine.getExhaustPressure(0);
    engine.getPipeComponent(0).setSpark(true);
    engine.evolveState(0.001);
    require(engine.getExhaustPressure(0) > before,
            "Engine pressure must expose the evolved parcel pressure");
    require(engine.getExhaustComposition().octaneRating == 100,
            "Engine and pipe integration must preserve runtime octane");
    FuelComposition<double> air;
    air.oxygenFraction = 0.23;
    air.inertGasFraction = 0.77;
    air.mass_kg = 0.02;
    PipeComponent<double> airPipe(air);
    auto& pipe = engine.getPipeComponent(0);
    const double initialMass = pipe.getComposition().mass_kg;
    auto inlet = pipe.connectGas(airPipe, 0.000001);
    const double received = inlet.exchangeGas(0.001);
    require(received > 0, "A higher-pressure connected volume must supply the pipe");
    near(pipe.getComposition().mass_kg, initialMass + received, 1e-18,
         "A pipe connection must update its actual gas volume");
    near(pipe.getPressure_kPa(), pipe.getComposition().getPressure_kPa(pipe.getVolume_m3()), 0,
         "A pipe connection must keep the engine pipe's stored pressure valid");
    near(airPipe.getPressure_kPa(), airPipe.getComposition().getPressure_kPa(airPipe.getVolume_m3()), 0,
         "A pipe connection must keep the supplying pipe's stored pressure valid");
    const double filledMass = pipe.getComposition().mass_kg;
    bool rejected = false;
    try {
        inlet.exchangeGas(-0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && pipe.getComposition().mass_kg == filledMass,
            "A failed pipe step must not change its composition");
    CombustionEngine<double> vacuum;
    vacuum.evolveState(0.001);
    near(vacuum.getExhaustPressure(0), 0, 0, "Default engine pipes must be valid empty parcels");
}

void explicitVolumeChangesAndStoredPressure() {
    const auto charge = nitrogenVolume(0.001, 500);
    PipeComponent<double> component(charge, 500, 0.001);
    PipeComponent<double> larger(charge, 500, 0.002);
    near(component.getPressure_kPa(), 2 * larger.getPressure_kPa(), 1e-12,
         "Identical mixtures must fill their component's available volume");
    const double initialEnergy = component.getComposition().getInternalEnergy_J();
    const double initialPressure = component.getPressure_kPa();
    const double gasConstant = 8314.462618 / 28.0134;
    const double cv = 1040 - gasConstant;
    PipeComponent<double> otherPipe(charge, 500, 0.002);
    auto port = component.connectGas(otherPipe, 0.000001);
    const double evolvedPressure = component.evolve(0.002, 0);
    near(component.getVolume_m3(), 0.001, 0, "Thermodynamic evolution must never change geometry");
    near(evolvedPressure, initialPressure, 1e-10,
         "Adiabatic rigid evolution of an inert gas must keep its pressure");
    near(component.getPressure_kPa(), evolvedPressure, 0,
         "Evolution must store the pressure it returns");
    const double expandedPressure = component.changeVolume_m3(0.002);
    near(component.getVolume_m3(), 0.002, 0, "An explicit volume change must update geometry");
    near(expandedPressure, initialPressure * std::pow(0.5, 1040 / cv), 1e-10,
         "Component expansion must update volume and adiabatic pressure together");
    near(component.getPressure_kPa(), expandedPressure, 0,
         "A volume change must store the pressure it returns");
    require(initialEnergy - component.getComposition().getInternalEnergy_J() > 0,
            "Expansion must do work on the surroundings");
    component.changeVolume_m3(0.001);
    near(component.getTemperature_Kelvin(), 500, 1e-10,
         "Reversible component compression must restore temperature");
    near(component.getComposition().getInternalEnergy_J(), initialEnergy, 1e-10,
         "Compression must return the expansion work");

    for (const double invalidVolume : {0.0, -0.001, std::numeric_limits<double>::infinity()}) {
        bool rejected = false;
        try {
            PipeComponent<double> invalid(charge, 500, invalidVolume);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "A component must reject invalid initial geometry");
        const double pressureBefore = component.getPressure_kPa();
        rejected = false;
        try {
            component.changeVolume_m3(invalidVolume);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected && component.getVolume_m3() == 0.001
                && component.getPressure_kPa() == pressureBefore,
                "Invalid volume changes must leave component geometry and pressure unchanged");
    }

    component.changeVolume_m3(0.002);
    otherPipe.setComposition(nitrogenVolume(0.001, component.getTemperature_Kelvin()));
    near(port.exchangeGas(0.001), 0, 1e-18,
         "An existing connection must use the component's current volume");
    otherPipe.changeVolume_m3(0.004);
    require(port.exchangeGas(0.001) < 0,
            "Gas exchange must use the receiving component's distinct volume");
    near(component.getVolume_m3(), 0.002, 0, "Gas transfer must not change component geometry");
    near(component.getPressure_kPa(), component.getComposition().getPressure_kPa(0.002), 0,
         "Gas transfer must keep the first component's stored pressure valid");
    near(otherPipe.getPressure_kPa(), otherPipe.getComposition().getPressure_kPa(0.004), 0,
         "Gas transfer must keep the second component's stored pressure valid");
    near(component.getComposition().mass_kg + otherPipe.getComposition().mass_kg, 0.002, 1e-17,
         "Unequal-volume exchange must conserve mass");

    PipeComponent<double> vacuum;
    near(vacuum.changeVolume_m3(0.002), 0, 0, "A vacuum must keep zero pressure when resized");
    near(vacuum.getVolume_m3(), 0.002, 0, "An empty component must retain its updated volume");

    CombustionEngine<double> engine(charge, 500, 0.001);
    engine.getPipeComponent(1).changeVolume_m3(0.002);
    engine.connecttPipeComponents(0, 1, 0.000001);
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) > 0,
            "Engine exchange must use component geometry, not just mixture mass");
    engine.evolveThermodynamics(0.001);
    near(engine.getPipeComponent(0).getVolume_m3(), 0.001, 0,
         "Engine exchange and evolution must preserve the first component's volume");
    near(engine.getPipeComponent(1).getVolume_m3(), 0.002, 0,
         "Engine exchange and evolution must preserve the second component's updated volume");
}

void engineConnectionsSurviveMovesAndExchange() {
    CombustionEngine<double> original(nitrogenVolume(0.001, 300));
    setMass(original.getPipeComponent(1), 0.0005);
    original.connecttPipeComponents(0, 1, 0.000001);
    auto* first = &original.getPipeComponent(0);
    auto* second = &original.getPipeComponent(1);
    const auto* link = &original.getGasConnection(0);
    original.exchangeGas(0.001);
    require(&original.getGasConnection(0) == link
            && &original.getGasConnection(0).getFirstComponent() == first
            && &original.getGasConnection(0).getSecondComponent() == second,
            "Engine exchange must preserve the connection's component identities");
    const double originalRate = original.getPipeConnectionFlowRate(0);

    auto moved = std::move(original);
    CombustionEngine<double> engine;
    engine = std::move(moved);
    require(&engine.getPipeComponent(0) == first && &engine.getPipeComponent(1) == second
            && &engine.getGasConnection(0).getFirstComponent() == first
            && &engine.getGasConnection(0).getSecondComponent() == second,
            "Moved connections must stay bound to the moved engine's components");
    near(engine.getPipeConnectionFlowRate(0), originalRate, 0,
         "Moving an engine must preserve connection diagnostics");
    setMass(engine.getPipeComponent(1), 0.002);
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) < 0,
            "A moved engine must exchange using its own component state");

    engine.connecttPipeComponents(1, 2, 0.000001);
    auto incompatibleFuel = gasMixture<100>(300);
    incompatibleFuel.mass_kg = 0.02;
    engine.getPipeComponent(2).setComposition(incompatibleFuel);
    bool rejected = false;
    try {
        engine.exchangeGas(0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "An invalid later link must reject the engine exchange");
}

void networkExchangePrecedesThermodynamics() {
    auto charge = gasMixture<95>(Constants::roomTemperature_Kelvin);
    charge.mass_kg = 0.001;
    CombustionEngine<double> engine(charge);
    setMass(engine.getPipeComponent(1), 0.0005);
    engine.connecttPipeComponents(0, 1, 0.000001);
    engine.exchangeGas(0.001);
    const double firstMass = engine.getPipeComponent(0).getComposition().mass_kg;
    const double secondMass = engine.getPipeComponent(1).getComposition().mass_kg;
    require(firstMass < 0.001 && secondMass > 0.0005,
            "The engine exchange phase must process configured connections");
    const double forwardRate = engine.getPipeConnectionFlowRate(0);
    require(forwardRate > 0, "A positive pipe connection rate must flow from its first pipe to its second");
    near(forwardRate, (0.001 - firstMass) / 0.001, 1e-14,
         "Pipe connection flow rate must be based on mass leaving its first pipe");
    near(engine.getExhaustFlowRate(0), -forwardRate, 0,
         "The first pipe's net inflow must oppose its outgoing connection rate");
    near(engine.getExhaustFlowRate(1), forwardRate, 0,
         "The second pipe's net inflow must equal its incoming connection rate");
    near(firstMass + secondMass, 0.0015, 1e-17, "The network exchange phase must conserve mass");
    near(engine.getPipeComponent(2).getComposition().mass_kg, 0.001, 0,
         "Unconnected components must not exchange gas");
    require(engine.getExhaustComposition().exhaustGasFraction == 0,
            "The engine exchange phase must not evolve combustion");
    setMass(engine.getPipeComponent(0), 0.0001);
    setMass(engine.getPipeComponent(1), 0.0014);
    engine.exchangeGas(0.001);
    require(engine.getPipeConnectionFlowRate(0) < 0,
            "A negative pipe connection rate must flow from the second pipe to the first");
    const double firstMassAfterReverse = engine.getPipeComponent(0).getComposition().mass_kg;
    const double secondMassAfterReverse = engine.getPipeComponent(1).getComposition().mass_kg;
    engine.getPipeComponent(0).setSpark(true);
    engine.evolveThermodynamics(0.001);
    near(engine.getPipeComponent(0).getComposition().mass_kg, firstMassAfterReverse, 0,
         "The engine thermodynamic phase must not exchange gas");
    near(engine.getPipeComponent(1).getComposition().mass_kg, secondMassAfterReverse, 0,
         "All network component masses must remain fixed during thermodynamics");
    require(engine.getExhaustComposition().exhaustGasFraction > 0,
            "The separate thermodynamic phase must evolve combustion");
    const double firstMassBeforeFailure = engine.getPipeComponent(0).getComposition().mass_kg;
    const double secondMassBeforeFailure = engine.getPipeComponent(1).getComposition().mass_kg;
    engine.connecttPipeComponents(1, 2, 0.000001);
    auto incompatibleFuel = gasMixture<100>(Constants::roomTemperature_Kelvin);
    incompatibleFuel.mass_kg = 0.003;
    engine.getPipeComponent(2).setComposition(incompatibleFuel);
    const double failedLinkRate = engine.getPipeConnectionFlowRate(1);
    bool rejected = false;
    try {
        engine.exchangeGas(0.001);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && engine.getPipeComponent(2).getComposition().mass_kg == 0.003
            && engine.getPipeConnectionFlowRate(1) == failedLinkRate
            && engine.getPipeComponent(1).getComposition().mass_kg != secondMassBeforeFailure,
            "A failing connection must not commit, while earlier connections keep their exchange");
}

void twoStrokeEngineRunsOnItsOwnCombustion() {
    auto params = drawing("two-stroke.xml");
    params.crankSpeed_rad_s = 300;
    params.throttleOpening = 1;
    auto engine = params.assemble(params.design);
    engine.setClutchEngaged(false);
    const double pi = std::numbers::pi;
    const double area = 0.25 * pi * params.design.bore_m * params.design.bore_m;
    const double swept = area * params.design.stroke_m;
    auto& cylinder = engine.getPipeComponent(params.layout.cylinders.at(0).chamberPipe);
    auto& crankcase = engine.getPipeComponent(params.scavenging->crankcase);
    near(cylinder.getVolume_m3(), swept / (params.design.compressionRatio - 1) * params.design.compressionRatio, 1e-12,
         "The two-stroke engine must start at bottom dead centre");
    near(crankcase.getVolume_m3(), swept / (params.scavenging->compression - 1), 1e-12,
         "At bottom dead centre the crankcase is at its clearance volume");
    require(engine.getGasConnection(params.cams.at(0).passage).getOpeningArea_m2() > 0
            && engine.getGasConnection(params.scavenging->transfer).getOpeningArea_m2() > 0
            && engine.getGasConnection(params.cams.at(1).passage).getOpeningArea_m2() == 0,
            "At bottom dead centre the exhaust valve and transfer ports are open and the intake valve is closed");

    const double startSpeed = engine.getCranckshaftSpeed_rad_s();
    for (int i = 0; i < 20'000; ++i) {
        engine.evolveState(1e-5);
    }
    const double drop = 0.5 * (1 - std::cos(engine.getCrankshaft()->getAngle_rad()));
    require(engine.getCranckshaftSpeed_rad_s() > startSpeed,
            "Combustion must accelerate the unloaded two-stroke engine");
    require(engine.getPipeComponent(params.exhaustPipes[0]).getComposition().exhaustGasFraction > 0,
            "Burned gas must be scavenged into the exhaust pipe");
    require(std::abs(cylinder.getVolume_m3() - (swept / (params.design.compressionRatio - 1) + swept * drop))
                < 0.15 * swept,
            "The chamber volume must follow the piston");
}

void fuelInjectorAlwaysHoldsFreshMixture() {
    auto injector = PipeFactory::createFuelInjector<double>();
    const auto fresh = injector.getComposition();
    const double freshPressure = injector.getPressure_kPa();
    auto burnt = FuelComposition<double>::createEnvironmentAir(900, 0.001);
    burnt.exhaustGasFraction = 0.5;
    burnt.oxygenFraction = 0.1;
    burnt.inertGasFraction = 0.4;
    burnt.mass_kg *= 3;
    PipeComponent<double> crankcase(burnt, 900, 0.001);
    GasConnection<double> link(injector, crankcase, 1e-4);
    const double crankcaseMass = crankcase.getComposition().mass_kg;
    link.exchangeGas(1e-4);
    require(link.getMassFlowRate_kg_s() < 0 && crankcase.getComposition().mass_kg < crankcaseMass,
            "Backflow must leave the crankcase");
    require(injector.getComposition().exhaustGasFraction == 0
            && injector.getComposition().mass_kg == fresh.mass_kg
            && injector.getPressure_kPa() == freshPressure,
            "Backflow must not contaminate or pressurize the fuel injector");

    injector.setSpark(true);
    injector.evolve(1e-3);
    near(injector.getTemperature_Kelvin(), fresh.getTemperature_Kelvin(), 0,
         "A fuel injector must not evolve away from its fresh state");

    // On the carburetted two-stroke it is the upstream air inlet that must
    // stay fresh, not the metered manifold that receives the fuel.
    const auto doc = drawing("two-stroke.xml");
    auto engine = doc.assemble(doc.design);
    const auto& inlet = engine.getPipeComponent(doc.passages.at(doc.throttle).from);
    const double initialPressure = inlet.getPressure_kPa();
    engine.setCrankingDrive(150, 100);
    for (int i = 0; i < 10'000; ++i) engine.evolveState(1e-5);
    require(inlet.getComposition().exhaustGasFraction == 0 && inlet.getComposition().gasFuelFraction == 0,
            "The intake reservoir must keep supplying fresh air");
    near(inlet.getPressure_kPa(), initialPressure, 1e-9, "The air inlet must stay at its initial pressure");
    require(engine.getPipeComponent(doc.intake).getComposition().gasFuelFraction > 0,
            "The carburettor must supply fuel downstream of the inlet");
}

// Audio settings without atmosphere, compressor, exhaust resonance and propeller, so the output is the filtered
// pulse times the gain.
EngineAudioSynthesis::Settings dryAudioSettings() {
    EngineAudioSynthesis::Settings settings;
    settings.enablePlayback = false;
    settings.gain_per_kPa = 0.08f;
    settings.enableAtmosphere = false;
    settings.enableCompressor = false;
    settings.enablePropeller = false;
    return settings;
}

// Peak of the steady-state output for a tone around an atmospheric mean pressure, fed in simulation-sized chunks.
std::pair<std::size_t, double> synthesizeTone(double frequency_Hz, double amplitude_kPa, double& mean,
                                              float volume = 1,
                                              const EngineAudioSynthesis::Settings& settings = dryAudioSettings()) {
    EngineAudioSynthesis audio(settings);
    audio.setVolume(volume);
    const double dt = 1e-5;
    std::vector<float> chunk;
    std::vector<float> output;
    for (int i = 0; i < 100'000; ++i) {
        chunk.push_back(static_cast<float>(101.325 + amplitude_kPa * std::sin(2 * std::numbers::pi * frequency_Hz * i * dt)));
        if (chunk.size() == 1'000) {
            const auto& samples = audio.synthesizeSamples(chunk, dt);
            output.insert(output.end(), samples.begin(), samples.end());
            chunk.clear();
        }
    }
    double peak = 0;
    mean = 0;
    const std::size_t settled = output.size() / 2;
    for (std::size_t i = settled; i < output.size(); ++i) {
        peak = std::max(peak, std::abs(static_cast<double>(output[i])));
        mean += output[i];
    }
    mean /= static_cast<double>(output.size() - settled);
    return {output.size(), peak};
}

void audioRejectsImagesAcrossSolverRates() {
    // At 10 kHz linear upsampling made a 1.5 kHz tone produce a second
    // audible tone at 8.5 kHz. At 100 kHz check just above output Nyquist.
    const auto render = [](double rate, double frequency, std::size_t chunkSize) {
        EngineAudioSynthesis audio(dryAudioSettings());
        std::vector<float> signal, result;
        const auto count = std::size_t(rate / 4);
        for (std::size_t i = 0; i < count; ++i) {
            signal.push_back(float(std::sin(2 * std::numbers::pi * frequency * i / rate)));
            if (signal.size() == chunkSize || i + 1 == count) {
                const auto& samples = audio.synthesizeSamples(signal, 1 / rate);
                result.insert(result.end(), samples.begin(), samples.end());
                signal.clear();
            }
        }
        require(result.size() >= 11995 && result.size() <= 12001, "Rate conversion must preserve duration");
        return result;
    };
    const auto amplitude = [](const std::vector<float>& audio, double hz) {
        double x = 0, y = 0;
        constexpr int count = 4800;
        for (int i = 0; i < count; ++i) {
            const double phase = 2 * std::numbers::pi * hz * i / 48000;
            const double sample = audio[audio.size() - count + i];
            x += sample * std::cos(phase);
            y += sample * std::sin(phase);
        }
        return 2 * std::hypot(x, y) / count;
    };
    for (double rate : audioSampleRates_Hz) {
        const auto audible = render(rate, 1500, 137);
        near(amplitude(audible, 1500), .08, .003, "Do not muffle the original exhaust harmonic");
        if (rate <= 25000) {
            require(amplitude(audible, rate - 1500) < .000008, "Upsampling must reject audible spectral images");
        }
        if (rate > 48000) {
            require(amplitude(render(rate, 24500, 137), 23500) < .00008, "Reject near-Nyquist foldback");
        }
    }
    require(render(25000, 1500, 1) == render(25000, 1500, 8192),
            "Filter phase and history must be independent of chunk boundaries");

    AudioRateGovernor governor;
    require(governor.update(.016f, 0, .01) == 0 && governor.update(.016f, 0, .01) == 0,
            "An isolated stall while priming must not reduce quality");
    governor.update(.016f, 0, .02);
    governor.update(.016f, 0, .03);
    require(governor.update(.016f, 0, .04) == -1, "Do not wait through repeated overruns while priming");
    AudioRateGovernor live;
    for (int i=0;i<180;++i)
        require(live.updateLive(.016f,.9f)==0,"Healthy live reserve must retain the selected rate");
    require(live.updateLive(.016f,.1f)==0 && live.updateLive(.016f,.1f)==0 &&
            live.updateLive(.016f,.9f)==0,"Transient queue dip discarded live exhaust history");
    require(live.updateLive(.016f,.1f)==0 && live.updateLive(.016f,.1f)==0 &&
            live.updateLive(.016f,.1f)==-1,"Sustained mixer pressure did not lower the live rate");
}

void audioSynthesisResamplesExhaustPulses() {
    double mean = 0;
    const auto [count, peak] = synthesizeTone(200, 1, mean);
    require(count >= 47'999 && count <= 48'001, "One simulated second must produce one second of 48 kHz audio");
    near(peak, 0.08, 0.002, "Audible exhaust pulses must pass with the configured gain");
    near(mean, 0, 1e-3, "The mean exhaust pressure must be removed");

    double ultrasonicMean = 0;
    const auto [ultrasonicCount, ultrasonicPeak] = synthesizeTone(45'000, 1, ultrasonicMean);
    require(ultrasonicPeak < 0.1 * 0.08, "Pulses above the output Nyquist frequency must not alias");

    EngineAudioSynthesis::Settings fullChain;
    fullChain.enablePlayback = false;
    const auto [loudCount, loudPeak] = synthesizeTone(200, 100, mean, 1, fullChain);
    require(loudPeak <= std::pow(10.0, fullChain.limiterCeiling_dBFS / 20) + 1e-6,
            "The limiter must keep very strong pulses below its ceiling");

    const auto [quietCount, quietPeak] = synthesizeTone(200, 1, mean, 0.25f);
    near(quietPeak, 0.25 * peak, 1e-6, "The volume must scale the output amplitude");

    // A volume change during playback is ramped instead of stepping the waveform.
    EngineAudioSynthesis audio(dryAudioSettings());
    std::vector<float> chunk;
    for (int i = 0; i < 10'000; ++i) {
        chunk.push_back(static_cast<float>(101.325 + std::sin(2 * std::numbers::pi * 200 * i * 1e-5)));
    }
    std::vector<float> output = audio.synthesizeSamples(chunk, 1e-5);
    const float lastLoud = output.back();
    audio.setVolume(0);
    for (int repeat = 0; repeat < 10; ++repeat) {
        const auto& samples = audio.synthesizeSamples(chunk, 1e-5);
        output.insert(output.end(), samples.begin(), samples.end());
    }
    const std::size_t changeIndex = output.size() / 11;
    require(std::abs(output[changeIndex] - lastLoud) < 0.01 && std::abs(output.back()) < 1e-6,
            "The volume must fade to the new level without a click");
    bool rejected = false;
    try {
        audio.setVolume(1.5f);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && audio.getVolume() == 0, "Volumes outside [0, 1] must be rejected");

    rejected = false;
    try {
        EngineAudioSynthesis::Settings invalid = dryAudioSettings();
        invalid.compressorRatio = 0.5f;
        EngineAudioSynthesis invalidAudio(invalid);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Invalid dynamics settings must be rejected");
}

// Feeds a phase-continuous 200 Hz tone of the given amplitude and returns the output samples.
std::vector<float> feedTone(EngineAudioSynthesis& audio, double amplitude_kPa, double duration_s, std::size_t& step) {
    const double dt = 1e-5;
    std::vector<float> chunk;
    std::vector<float> output;
    for (std::size_t i = 0; i < static_cast<std::size_t>(duration_s / dt + 0.5); ++i, ++step) {
        chunk.push_back(static_cast<float>(101.325 + amplitude_kPa * std::sin(2 * std::numbers::pi * 200 * step * dt)));
        if (chunk.size() == 1'000) {
            const auto& samples = audio.synthesizeSamples(chunk, dt);
            output.insert(output.end(), samples.begin(), samples.end());
            chunk.clear();
        }
    }
    return output;
}

double rmsOfTail(const std::vector<float>& samples, std::size_t count) {
    double energy = 0;
    for (std::size_t i = samples.size() - count; i < samples.size(); ++i) {
        energy += static_cast<double>(samples[i]) * samples[i];
    }
    return std::sqrt(energy / static_cast<double>(count));
}

void audioLimiterLowersGainAheadOfPeaks() {
    EngineAudioSynthesis::Settings settings = dryAudioSettings();
    const double ceiling = std::pow(10.0, settings.limiterCeiling_dBFS / 20);
    EngineAudioSynthesis audio(settings);
    std::size_t step = 0;
    feedTone(audio, 1, 0.1, step);
    // A sudden 100 times louder tone, far above the ceiling
    const auto output = feedTone(audio, 100, 0.2, step);
    double peak = 0;
    std::size_t run = 0;
    std::size_t longestRun = 0;
    for (const float sample : output) {
        const double magnitude = std::abs(static_cast<double>(sample));
        peak = std::max(peak, magnitude);
        run = magnitude >= ceiling - 1e-6 ? run + 1 : 0;
        longestRun = std::max(longestRun, run);
    }
    require(peak <= ceiling + 1e-6, "The limiter must keep every sample below its ceiling");
    require(peak > 0.9 * ceiling, "The limiter must not turn the level down far below its ceiling");
    const double reduced = audio.getLimiterGain();
    feedTone(audio, 0, 1.5, step);
    near(audio.getLimiterGain(), 1 - (1 - reduced) / std::numbers::e, .02, "Limiter release time must be 1.5 seconds");
    require(longestRun <= 2, "The limiter must lower the gain ahead of a peak instead of flattening it");
}

void audioCompressorRidesTheLoudnessSlowly() {
    EngineAudioSynthesis::Settings settings = dryAudioSettings();
    settings.gain_per_kPa = 0.3f;
    settings.enableCompressor = true;
    settings.compressorThreshold_dBFS = -30;
    settings.compressorRatio = 4;
    settings.compressorKnee_dB = 0;
    settings.compressorMakeup_dB = 0;
    EngineAudioSynthesis audio(settings);
    std::size_t step = 0;

    const double quietRms = rmsOfTail(feedTone(audio, 0.1, 1, step), 24'000);
    require(audio.getCompressorGainReduction_dB() == 0, "A level below the threshold must not be compressed");

    feedTone(audio, 1, 0.01, step);
    const double earlyReduction = audio.getCompressorGainReduction_dB();
    const double loudRms = rmsOfTail(feedTone(audio, 1, 1, step), 24'000);
    const double steadyReduction = audio.getCompressorGainReduction_dB();
    // 20 dB louder input, about 16.5 dB over the threshold: 4:1 leaves about 4 dB of it.
    near(steadyReduction, -16.5 * 0.75, 0.5, "The compressor must follow its ratio above the threshold");
    require(loudRms / quietRms > 1 && loudRms / quietRms < 3.5, "The compressor must reduce the loudness step");
    require(earlyReduction > 0.25 * steadyReduction, "A slow attack must let the first transient through");

    audio.setCoasting(true);
    feedTone(audio, 0.1, 1, step);
    require(audio.getCompressorGainReduction_dB() <= steadyReduction + .01,
            "Magneto cutoff must not turn up the coasting engine");
    audio.setCoasting(false);
    feedTone(audio, 0.1, 0.2, step);
    require(audio.getCompressorGainReduction_dB() < 0.5 * steadyReduction,
            "A slow release must hold most of the gain reduction after the level drops");
}

void audioAtmosphereLeavesDecayingTail() {
    const auto impulseResponse = [](bool atmosphere) {
        EngineAudioSynthesis::Settings settings = dryAudioSettings();
        settings.gain_per_kPa = 0.3f;
        settings.enableAtmosphere = atmosphere;
        EngineAudioSynthesis audio(settings);
        std::vector<float> pressure(450'000, 101.325f);
        std::fill_n(pressure.begin(), 10, 102.325f);  // small enough to stay below the limiter
        std::vector<float> output;
        for (std::size_t i = 0; i < pressure.size(); i += 1'000) {
            const std::vector<float> chunk(pressure.begin() + i, pressure.begin() + i + 1'000);
            const auto& samples = audio.synthesizeSamples(chunk, 1e-5);
            output.insert(output.end(), samples.begin(), samples.end());
        }
        return output;
    };
    const auto energy = [](const std::vector<float>& samples, double from_s, double to_s) {
        double sum = 0;
        for (std::size_t i = static_cast<std::size_t>(from_s * 48'000); i < static_cast<std::size_t>(to_s * 48'000); ++i) {
            sum += static_cast<double>(samples[i]) * samples[i];
        }
        return sum;
    };
    const auto dry = impulseResponse(false);
    const auto outdoor = impulseResponse(true);
    const double echoes = energy(outdoor, 0.1, 0.8);
    require(echoes > 100 * energy(dry, 0.1, 0.8) + 1e-12, "The surroundings must return echoes of a pulse");
    require(echoes < 0.005 * energy(outdoor, 0, 0.09),
            "A close listener must not hear a distant wall as a second engine");
    require(energy(outdoor, 4.0, 4.4) < 0.01 * echoes, "The echoes and the scattered tail must die away");
}

void propellerSoundFollowsBladesAndSlipstream() {
    constexpr double rate = 48'000;
    // RMS over `duration_s` after settling, and the amplitude of the blade passing tone in it.
    const auto measure = [&](PropellerSound& sound, double rpm, double power_W, double duration_s) {
        sound.setOperatingPoint(rpm, power_W);
        for (int i = 0; i < 0.3 * rate; ++i) {
            sound.process();
        }
        const double frequency_Hz = rpm / 60 * sound.getSettings().bladeCount;
        double energy = 0, inPhase = 0, quadrature = 0;
        const auto count = static_cast<std::size_t>(duration_s * rate);
        for (std::size_t i = 0; i < count; ++i) {
            const double sample = sound.process();
            const double angle = 2 * std::numbers::pi * frequency_Hz * double(i) / rate;
            energy += sample * sample;
            inPhase += sample * std::cos(angle);
            quadrature += sample * std::sin(angle);
        }
        const double n = double(count);
        return std::pair{std::sqrt(energy / n), 2 * std::hypot(inPhase, quadrature) / n};
    };

    PropellerSound tips({}, rate);
    tips.setPropwashEnabled(false);
    near(measure(tips, 0, 0, 0.2).first, 0, 1e-12, "A standing propeller must be silent");
    const auto [slowRms, slowTone] = measure(tips, 1200, 0, 1);
    const auto [fastRms, fastTone] = measure(tips, 2400, 0, 1);
    near(tips.getBladePassingFrequency_Hz(), 2400.0 / 60 * tips.getSettings().bladeCount, 1e-3,
         "The blades pass once per blade and revolution");
    near(fastRms / slowRms, 8, 1.2, "The tip sound pressure must grow with the cube of the tip Mach number");
    require(fastTone > 0.2 * fastRms, "The tip sound must carry the blade passing tone");

    PropellerSound wash({}, rate);
    wash.setTipVortexEnabled(false);
    require(measure(wash, 2000, 0, 0.2).first < 1e-12, "An unloaded propeller must not blow a slipstream");
    const double rms100 = measure(wash, 2000, 100e3, 2).first;
    near(wash.getSlipstreamSpeed_m_s(), 24.33, 0.05, "Momentum theory: v = cbrt(P / (2 rho A))");
    const double rms200 = measure(wash, 2000, 200e3, 2).first;
    near(rms200 / rms100, std::pow(2.0, 4.0 / 3), 0.5, "The propwash pressure must grow with the fourth power of v");

    // Switching off fades out without a click; then the propeller is silent.
    wash.setPropwashEnabled(false);
    double previous = wash.process();
    double largestStep = 0;
    for (int i = 0; i < 0.5 * rate; ++i) {
        const double sample = wash.process();
        largestStep = std::max(largestStep, std::abs(sample - previous));
        previous = sample;
    }
    require(std::abs(previous) < 1e-9, "A switched off propeller sound must fall silent");
    require(largestStep < 4 * rms200, "Switching the propeller sound off must fade instead of clicking");

    // In the synthesizer the propeller is heard on top of the exhaust, and switches on any thread.
    EngineAudioSynthesis::Settings settings = dryAudioSettings();
    settings.enablePropeller = true;
    EngineAudioSynthesis audio(settings);
    audio.setPropellerOperatingPoint(2400, 100e3);
    const std::vector<float> calm(20'000, 101.325f);
    audio.synthesizeSamples(calm, 1e-5);
    std::vector<float> heard = audio.synthesizeSamples(calm, 1e-5);
    require(rmsOfTail(heard, heard.size()) > 0.01, "The synthesizer must play the propeller sound");
    audio.setTipVortexSoundEnabled(false);
    audio.setPropwashSoundEnabled(false);
    audio.synthesizeSamples(calm, 1e-5);
    heard = audio.synthesizeSamples(calm, 1e-5);
    require(!audio.isTipVortexSoundEnabled() && !audio.isPropwashSoundEnabled()
            && rmsOfTail(heard, heard.size()) < 1e-6, "Both propeller sounds must switch off");

    bool rejected = false;
    try {
        PropellerSound invalid({.bladeCount = 0}, rate);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "A propeller without blades must be rejected");
}

void atmosphericPropagationModelsOutdoorPaths() {
    near(1000 * AtmosphericPropagation::airAbsorption_dB_m(1000, 293.15, 70, 101.325), 4.98, 0.1,
         "Air absorption at 1 kHz must match ISO 9613-1");
    near(1000 * AtmosphericPropagation::airAbsorption_dB_m(4000, 293.15, 70, 101.325), 22.9, 0.5,
         "Air absorption at 4 kHz must match ISO 9613-1");
    near(AtmosphericPropagation::speedOfSound(293.15), 343.3, 0.5, "Speed of sound at 20 degrees Celsius");

    constexpr double rate = 48'000;
    const auto impulseResponse = [&](const AtmosphericPropagation::Settings& settings, std::size_t length) {
        AtmosphericPropagation atmosphere(settings, rate);
        std::vector<double> response(length);
        for (std::size_t i = 0; i < length; ++i) {
            response[i] = atmosphere.process(i == 0 ? 1.0 : 0.0);
        }
        return response;
    };

    // A single clean wall: its echo arrives at the extra path length over the speed of sound.
    AtmosphericPropagation::Settings wall;
    wall.turbulence = 0;
    wall.scatteringLevel = 0;
    wall.reflectors = {{-20, 35, 0.8f, 0, 0}};
    const double echoDelay = AtmosphericPropagation(wall, rate).getEchoDelay_s(wall.reflectors[0]) * rate;
    const auto response = impulseResponse(wall, static_cast<std::size_t>(echoDelay) + 2'000);
    std::size_t peak = 1'000;
    for (std::size_t i = 1'000; i < response.size(); ++i) {
        if (std::abs(response[i]) > std::abs(response[peak])) {
            peak = i;
        }
    }
    require(std::abs(double(peak) - echoDelay) < 3, "The wall echo must arrive after its extra travel time");

    // The ground reflection interferes with the direct sound shortly after it.
    auto noGround = wall;
    noGround.groundReflectivity = 0;
    const auto withoutGround = impulseResponse(noGround, 200);
    const std::size_t groundDelay =
        static_cast<std::size_t>(std::lround(AtmosphericPropagation(wall, rate).getGroundReflectionDelay_s() * rate));
    require(std::abs(response[groundDelay + 1]) > 0.05 * response[0]
                && std::abs(withoutGround[groundDelay + 1]) < 1e-6 * withoutGround[0],
            "The ground reflection must follow the direct sound");

    // Default airfield with wind: the RMS level is the crossfade of direct and returned sound, and stays finite.
    AtmosphericPropagation airfield({}, rate);
    std::uint32_t seed = 12345;
    double inputEnergy = 0;
    double outputEnergy = 0;
    for (std::size_t i = 0; i < 8 * std::size_t(rate); ++i) {
        seed = seed * 1664525u + 1013904223u;
        const double noise = double(seed >> 8) / double(1u << 24) - 0.5;
        const double output = airfield.process(noise);
        require(std::isfinite(output), "Atmospheric propagation must stay finite");
        if (i > 2 * std::size_t(rate)) {
            inputEnergy += noise * noise;
            outputEnergy += output * output;
        }
    }
    near(std::sqrt(outputEnergy / inputEnergy), std::sqrt(0.6 * 0.6 + 0.4 * 0.4), 0.15,
         "A 40 % wet mix must keep the loudness of uncorrelated direct and returned sound");

    bool rejected = false;
    try {
        AtmosphericPropagation::Settings invalid;
        invalid.relativeHumidity_percent = 120;
        AtmosphericPropagation(invalid, rate);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Invalid atmospheric settings must be rejected");
}

void pistonMassLoadsTheCrankshaftAndBlock() {
    constexpr double dt = 1e-4;
    constexpr double area_m2 = 0.01;
    constexpr double stroke_m = 0.1;
    constexpr double clearance_m3 = 0.001;
    constexpr double shaftInertia = 0.1;
    constexpr double slope = 0.05;       // crank radius at 90 degrees
    const double curvature = -slope * slope / std::sqrt(0.2 * 0.2 - slope * slope);
    for (const double pistonMass : {0.0, 2.0}) {
        for (const double startSpeed : {0.0, 40.0}) {
            CombustionEngine<double> engine(std::size_t(0));
            const auto chamber = engine.addPipeComponent(PipeComponent<double>{});
            auto& crankshaft = engine.addCrankshaft(shaftInertia);
            crankshaft.setAngle_rad(std::numbers::pi / 2);
            crankshaft.setSpeed_rad_s(startSpeed);
            engine.addEngineBlock({20, {1, 2, 2}});
            auto& cylinder = engine.addCylinder(chamber, stroke_m, area_m2, clearance_m3,
                                                std::nullopt, 0, pistonMass);
            engine.connectPiston(cylinder, 0, 2, std::numbers::pi / 4, 0.2);
            if (startSpeed == 0) {
                auto& pipe = engine.getPipeComponent(chamber);
                pipe.setComposition(FuelComposition<double>::createEnvironmentAir(
                    Constants::roomTemperature_Kelvin, pipe.getVolume_m3()));
            }
            engine.evolveState(dt);
            const double acceleration = (crankshaft.getSpeed_rad_s() - startSpeed) / dt;
            const double pistonAcceleration = slope * acceleration + curvature * startSpeed * startSpeed;
            near(shaftInertia * acceleration,
                 slope * (cylinder.getPistonForce_N() - pistonMass * pistonAcceleration), 1e-8,
                 "Shaft torque must include pressure and the piston acceleration required by the linkage");
            const auto pose = engine.getEngineBlockPose().value();
            require(pose.orientation_rad[0] * acceleration < 0 || acceleration == 0,
                    "The engine block must roll opposite to crankshaft acceleration");
            if (pistonMass > 0) {
                require(pose.position_m[1] * pistonAcceleration > 0 && pose.position_m[2] * pistonAcceleration > 0,
                        "A banked piston must shake the mount laterally and vertically");
                require(pose.orientation_rad[1] * pistonAcceleration < 0
                            && pose.orientation_rad[2] * pistonAcceleration > 0,
                        "An off-center piston must also rock the block in pitch and yaw");
            } else {
                require(pose.position_m == std::array<double, 3>{},
                        "Pressure alone must not translate the assembly with a massless piston");
            }
        }
    }
}

void engineSceneTracksIndependentExhaustBanks() {
    CombustionEngine<double> engine(std::size_t(0));
    auto gas = gasMixture<100>(400);
    auto inert = gas;
    inert.inertGasFraction += inert.gasFuelFraction;
    inert.gasFuelFraction = 0;
    const auto hotBank = engine.addPipeComponent(PipeComponent<double>(gas, 620, 0.0002));
    const auto coldBank = engine.addPipeComponent(PipeComponent<double>(inert, 310, 0.0002));
    FuelComposition<double> vacuum;
    vacuum.octaneRating = gas.octaneRating;
    const auto room = engine.addPipeComponent(PipeComponent<double>(vacuum));
    engine.connecttPipeComponents(hotBank, room, 1e-6);
    engine.connecttPipeComponents(coldBank, room, 0);
    engine.addCrankshaft(1);
    engine.addEngineBlock({20, {1, 2, 2}});
    engine.addDriveshaft(1).setSpeed_rad_s(10);
    engine.getPipeComponent(hotBank).setSpark(true);
    constexpr double dt = 0.0001;
    engine.evolveState(dt);
    const auto state = engine.getEngineSceneState({hotBank, coldBank}, {0, 1});
    const auto& hot = state.exhaust[0];
    const auto& cold = state.exhaust[1];
    near(state.propellerAngle_rad, 10 * dt, 1e-12, "The scene must read the real output shaft angle");
    near(hot.wallTemperature_K, 620, 0, "Bank A must expose its own wall temperature");
    near(cold.wallTemperature_K, 310, 0, "Bank B must expose its own wall temperature");
    near(hot.burnedFuel_kg, (gas.mass_kg - hot.dischargedMass_kg) * 0.05 * -std::expm1(-dt / 0.002),
         1e-12, "Exhaust combustion telemetry must count fuel burned, not fuel lost through the outlet");
    require(hot.dischargedMass_kg > 0 && hot.exhaustFraction > 0,
            "The burning bank must report exhaust products and outward flow");
    require(cold.burnedFuel_kg == 0 && cold.dischargedMass_kg == 0 && cold.exhaustFraction == 0,
            "The inert bank must not report a flame or a plume");
}

void engineBlockMountSettlesAndStockV8Moves() {
    CombustionEngine<double> engine(std::size_t(0));
    auto& crankshaft = engine.addCrankshaft(0.5);
    engine.addEngineBlock({20, {1, 2, 2}});
    crankshaft.applyTorque_Nm(400);
    engine.evolveState(0.01);
    const double initialRoll = engine.getEngineBlockPose().value().orientation_rad[0];
    require(initialRoll < -0.01, "Accelerating the crankshaft must visibly deflect its mounts");
    for (int step = 0; step < 1000; ++step) {
        engine.evolveState(0.001);
    }
    near(engine.getEngineBlockPose().value().orientation_rad[0], 0, 1e-6,
         "The damped mounts must settle after the acceleration ends");
    crankshaft.applyTorque_Nm(-400);
    engine.evolveState(0.01);
    require(engine.getEngineBlockPose().value().orientation_rad[0] > 0.01,
            "Braking the crankshaft must reverse the direction of engine roll");

    auto v8 = loadEngine<float>("v8.xml");
    v8.setStarterEngaged(true);
    for (int step = 0; step < 1000; ++step) {
        v8.evolveState(1e-5f);
    }
    const auto pose = v8.getEngineBlockPose().value();
    require(std::abs(pose.orientation_rad[0]) > 1e-4f
                && (std::abs(pose.orientation_rad[1]) + std::abs(pose.orientation_rad[2])) > 1e-6f,
            "The stock V8 must produce roll and a piston-induced rocking moment when cranked");
}

void transmissionLocksDriveshaftToCrankshaft() {
    CombustionEngine<double> engine;
    engine.addCrankshaft(0.01).setSpeed_rad_s(300);
    auto& driveshaft = engine.addDriveshaft(0.04, 0, 2);
    engine.evolveState(1e-4);
    require(engine.getCranckshaftSpeed_rad_s() == 300 && engine.getDriveshaftSpeed_rad_s() == 0,
            "A disengaged clutch must leave both shafts independent");

    engine.setClutchEngaged(true);
    near(engine.getCranckshaftSpeed_rad_s(), 150, 1e-12,
         "Engaging must conserve angular momentum with the driveshaft inertia reflected by ratio^2");
    near(engine.getDriveshaftSpeed_rad_s(), 75, 1e-12, "The driveshaft must turn at crank speed / ratio");

    engine.applyDriveshaftTorque_Nm(-1);
    engine.evolveState(1e-4);
    near(engine.getCranckshaftSpeed_rad_s(), 150 - 1e-4 * 0.5 / 0.02, 1e-12,
         "A driveshaft load must reach the crankshaft divided by the ratio, against the combined inertia");

    const double startAngle = driveshaft.getAngle_rad();
    for (int i = 0; i < 1000; ++i) {
        engine.evolveState(1e-4);
    }
    near(engine.getDriveshaftSpeed_rad_s(), engine.getCranckshaftSpeed_rad_s() / 2, 1e-12,
         "The connected driveshaft must follow the crankshaft");
    const double travelled = std::remainder(driveshaft.getAngle_rad() - startAngle, 2 * std::numbers::pi);
    near(travelled, std::remainder(0.1 * engine.getDriveshaftSpeed_rad_s(), 2 * std::numbers::pi), 1e-6,
         "The driveshaft angle must advance continuously across crank angle wraps");

    engine.setClutchEngaged(false);
    const double shaftSpeed = engine.getDriveshaftSpeed_rad_s();
    engine.applyDriveshaftTorque_Nm(-1);
    engine.evolveState(1e-4);
    near(engine.getDriveshaftSpeed_rad_s(), shaftSpeed - 1e-4 / 0.04, 1e-12,
         "A disengaged driveshaft must carry its own load");
}

void sparkplugWindowWrapsAroundFullTurn() {
    const double degree = std::numbers::pi / 180;
    Crankshaft<double> crankshaft;
    SparkplugConnection<double> sparkplug(350 * degree, 30 * degree);
    sparkplug.setCrankshaft(&crankshaft);
    const auto firesAt = [&](double angle) {
        sparkplug.applyCrankshaftAngle_rad(angle * degree);
        return sparkplug.isFiring();
    };
    require(firesAt(355) && firesAt(5) && firesAt(-5) && firesAt(365),
            "The firing window must continue across the 2*pi wrap");
    require(!firesAt(340) && !firesAt(25) && !firesAt(-15),
            "The spark plug must not fire outside its window");
}

void magnetoSuppliesOneSparkPerPulse() {
    const double degree = std::numbers::pi / 180;
    Crankshaft<double> crankshaft;
    crankshaft.setSpeed_rad_s(300);
    Magneto<double> magneto(350 * degree, 30 * degree, 20000, 36);
    magneto.setCrankshaft(&crankshaft);
    magneto.applyCrankshaftAngle_rad(340 * degree);
    require(magneto.getVoltage() == 0, "The magneto must not supply voltage before the breaker opens");
    magneto.applyCrankshaftAngle_rad(-5 * degree);
    near(magneto.getVoltage(), 20000 * 300 / std::hypot(300.0, 36.0), 1e-9,
         "The pulse voltage must follow the coil's speed response, also across the 2*pi wrap");

    auto pipe = PipeFactory::createCylinder<double>(0.0001);
    SparkplugConnection<double> sparkplug(350 * degree, 30 * degree);
    sparkplug.setCylinderPipeComponent(&pipe);
    sparkplug.setMagneto(&magneto);
    sparkplug.applyCrankshaftAngle_rad(-5 * degree);
    pipe.evolve(1e-4);
    require(pipe.getComposition().exhaustGasFraction > 0 && magneto.getVoltage() == 0,
            "A sufficient pulse must jump the gap, ignite the charge and discharge the magneto");
    magneto.applyCrankshaftAngle_rad(5 * degree);
    require(magneto.getVoltage() == 0, "A discharged magneto must stay empty for the rest of its pulse");
    magneto.applyCrankshaftAngle_rad(90 * degree);
    magneto.applyCrankshaftAngle_rad(355 * degree);
    require(magneto.getVoltage() > 8000, "The magneto must recharge for the next revolution");

    crankshaft.setSpeed_rad_s(10);
    magneto.applyCrankshaftAngle_rad(90 * degree);
    magneto.applyCrankshaftAngle_rad(355 * degree);
    auto coldPipe = PipeFactory::createCylinder<double>(0.0001);
    sparkplug.setCylinderPipeComponent(&coldPipe);
    sparkplug.applyCrankshaftAngle_rad(355 * degree);
    coldPipe.evolve(1e-4);
    require(magneto.getVoltage() > 0 && magneto.getVoltage() < 8000
            && coldPipe.getComposition().exhaustGasFraction == 0,
            "Below the jump voltage at slow cranking the plug must not spark");

    near(magneto.getDragTorque_Nm(36), -0.05, 1e-15, "The magneto drag must peak at the corner speed");
    near(magneto.getDragTorque_Nm(-36), 0.05, 1e-15, "The magneto drag must oppose reverse rotation");
    require(std::abs(magneto.getDragTorque_Nm(360)) < 0.05 && magneto.getDragTorque_Nm(0) == 0,
            "The coil inductance must limit the drag at high speed");
    CombustionEngine<double> engine;
    engine.addCrankshaft(0.01).setSpeed_rad_s(36);
    engine.addMagneto(0, 20 * degree).setEnabled(false);
    engine.evolveState(1e-4);
    near(engine.getCranckshaftSpeed_rad_s(), 36 - 0.05 * 1e-4 / 0.01, 1e-12,
         "Even a disabled magneto must brake the crankshaft during the force phase");
}

void camValveFollowsFourStrokeCycle() {
    const double pi = std::numbers::pi;
    const double diameter = 0.03;
    const double lift = 0.005;
    CombustionEngine<double> engine;
    engine.addCrankshaft(0.01).setSpeed_rad_s(100);
    engine.connecttPipeComponents(0, 1, 1.0);
    auto& valve = engine.addValve(0, diameter, lift, 0, pi);
    auto& connection = engine.getGasConnection(0);
    near(connection.getOpeningArea_m2(), 0, 0, "A valve at its opening angle must start closed");

    const double peakArea = pi * diameter * lift;
    for (int quarter = 1; quarter <= 8; ++quarter) {
        valve.applyCrankshaftAngle_rad(std::fmod(quarter * pi / 2, 2 * pi));
        if (quarter % 2 == 1) {
            near(connection.getOpeningArea_m2(), quarter == 1 ? peakArea : 0, 1e-15,
                 "A four-stroke valve must open only in the first of its two crank turns");
        }
    }
    valve.applyCrankshaftAngle_rad(pi / 2);
    near(connection.getOpeningArea_m2(), peakArea, 1e-15, "The valve must reopen after a full cam turn");

    ValveConnection<double> wide(diameter, diameter, 0, pi, 0, 1);
    wide.applyCrankshaftAngle_rad(pi / 2);
    near(wide.getFlowArea_m2(), 0.25 * pi * diameter * diameter, 1e-15,
         "High lift must be limited by the valve throat area");

    for (int i = 0; i < 100; ++i) {
        engine.evolveState(1e-4);
    }
    const double s = std::sin(engine.getCrankshaft()->getAngle_rad());
    near(connection.getOpeningArea_m2(), pi * diameter * lift * s * s, 1e-12,
         "The crankshaft must drive the valve while the engine evolves");
}

void pipeWallExchangesHeatWithGasAndSurroundings() {
    auto hotAir = gasMixture<95>(900);
    hotAir.gasFuelFraction = 0;
    hotAir.inertGasFraction = 0.78;

    PipeComponent<double> fixedWall(hotAir, 300, 0.001);
    fixedWall.evolve(1e-3);
    require(fixedWall.getWallTemperature_Kelvin() == 300 && fixedWall.getTemperature_Kelvin() < 900,
            "By default the wall is an ideal reservoir at constant temperature");

    PipeComponent<double> pipe(hotAir, 300, 0.001);
    pipe.setWallThermalProperties(2.0);
    const double gasEnergy = pipe.getComposition().getInternalEnergy_J();
    for (int step = 0; step < 100; ++step) {
        pipe.evolve(1e-4, 50);
    }
    const double wallGain = 2.0 * (pipe.getWallTemperature_Kelvin() - 300);
    require(wallGain > 0, "Hot gas must heat the wall");
    near(pipe.getComposition().getInternalEnergy_J() + wallGain, gasEnergy, 1e-9,
         "Without external cooling the gas and wall energy must be conserved");

    // A wall much lighter than the gas with a very fast exchange: the coupled update must settle both at their
    // common temperature without the wall overshooting the gas, and still conserve energy exactly.
    PipeComponent<double> lightWall(hotAir, 300, 0.001);
    const double lightWallCapacity = 1e-6;
    lightWall.setWallThermalProperties(lightWallCapacity);
    const double lightGasEnergy = lightWall.getComposition().getInternalEnergy_J();
    lightWall.evolve(1e-2, 1000);
    require(lightWall.getWallTemperature_Kelvin() <= lightWall.getTemperature_Kelvin() + 1e-6,
            "A wall lighter than the gas must not overshoot the gas temperature");
    near(lightWall.getComposition().getInternalEnergy_J()
             + lightWallCapacity * (lightWall.getWallTemperature_Kelvin() - 300),
         lightGasEnergy, 1e-9, "A light wall must not create or destroy energy");

    PipeComponent<double> cooling(hotAir, 500, 0.001);
    cooling.setWallThermalProperties(100, 40, 300);
    cooling.evolve(1, 0);
    near(cooling.getWallTemperature_Kelvin(), 300 + 200 * std::exp(-40 / 100.0), 1e-9,
         "The wall must relax exactly towards the external temperature");
    bool rejected = false;
    try {
        cooling.setWallThermalProperties(-1);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "A negative wall heat capacity must be rejected");

    auto params = drawing("two-stroke.xml");
    params.crankSpeed_rad_s = 300;
    params.throttleOpening = 1;
    auto engine = params.assemble(params.design);
    engine.setClutchEngaged(false);
    for (int step = 0; step < 20'000; ++step) {
        engine.evolveState(1e-5);
    }
    require(engine.getPipeComponent(params.exhaustPipes[0]).getWallTemperature_Kelvin()
                > Constants::roomTemperature_Kelvin,
            "Hot exhaust gas must warm the exhaust pipe of the running engine");
}
void v12AircraftEngineFiresInMerlinOrder() {
    auto params = drawing("v12.xml");
    params.throttleOpening = 1;
    params.crankSpeed_rad_s = 250;
    auto engine = params.assemble(params.design);
    const double pi = std::numbers::pi;
    const double area = 0.25 * pi * params.design.bore_m * params.design.bore_m;
    const double clearance = area * params.design.stroke_m / (params.design.compressionRatio - 1);
    near(engine.getPipeComponent(params.layout.cylinders.at(0).chamberPipe).getVolume_m3(), clearance, 1e-12,
         "Cylinder A1 must start at its firing top dead centre");
    require(engine.getGasConnection(params.cams.at(0).passage).getOpeningArea_m2() == 0
                && engine.getGasConnection(params.cams.at(1).passage).getOpeningArea_m2() == 0,
            "Both valves of A1 must be closed at its firing top dead centre");
    for (std::size_t i = 0; i < 12; ++i) {
        near(engine.getPipeComponent(params.layout.cylinders.at(i).chamberPipe).getPressure_kPa(), PipeFactory::ambientPressure_kPa<double>(),
             1e-4, "Every cylinder must start full of charge at ambient pressure");
    }

    const double dt = 1e-5;
    for (int step = 0; step < 6'000; ++step) {
        engine.evolveState(dt);
    }
    std::array<double, 12> peakPressure{};
    std::array<double, 12> peakAngle{};
    for (double angle = 0; angle < 4 * pi; angle += engine.getCranckshaftSpeed_rad_s() * dt) {
        engine.evolveState(dt);
        for (std::size_t i = 0; i < 12; ++i) {
            const double pressure = engine.getPipeComponent(params.layout.cylinders.at(i).chamberPipe).getPressure_kPa();
            if (pressure > peakPressure[i]) {
                peakPressure[i] = pressure;
                peakAngle[i] = angle;
            }
        }
    }
    for (double pressure : peakPressure) {
        require(pressure > 2000, "Every cylinder must fire once per 720 degrees");
    }
    // 1A 6B 4A 3B 2A 5B 6A 1B 3A 4B 5A 2B; cylinders 0-5 are A1-A6 and 6-11 are B1-B6.
    const std::array<std::size_t, 12> firingOrder{0, 11, 3, 8, 1, 10, 5, 6, 2, 9, 4, 7};
    std::array<std::size_t, 12> observed{};
    std::iota(observed.begin(), observed.end(), std::size_t(0));
    std::sort(observed.begin(), observed.end(), [&](auto a, auto b) { return peakAngle[a] < peakAngle[b]; });
    const auto first = std::find(firingOrder.begin(), firingOrder.end(), observed[0]) - firingOrder.begin();
    for (std::size_t k = 0; k < 12; ++k) {
        require(observed[k] == firingOrder[(first + k) % 12], "The cylinders must fire in the Merlin firing order");
        if (k > 0) {
            near(peakAngle[observed[k]] - peakAngle[observed[k - 1]], pi / 3, pi / 18,
                 "The V12 must fire evenly every 60 degrees");
        }
    }
    require(engine.getPipeComponent(params.exhaustPipes[0]).getComposition().exhaustGasFraction > 0
                && engine.getPipeComponent(params.exhaustPipes[1]).getComposition().exhaustGasFraction > 0,
            "Both banks must exhaust burned gas");
    require(engine.isClutchEngaged() && engine.getDriveshaftRPM() > 0,
            "The propeller must turn through the reduction gear");
}

void v8AircraftEngineFiresInOrder() {
    auto params = drawing("v8.xml");
    params.throttleOpening = 1;
    auto engine = params.assemble(params.design);
    const double pi = std::numbers::pi;
    const double area = 0.25 * pi * params.design.bore_m * params.design.bore_m;
    const double swept = area * params.design.stroke_m;
    const double clearance = swept / (params.design.compressionRatio - 1);
    near(engine.getPipeComponent(params.layout.cylinders.at(0).chamberPipe).getVolume_m3(), clearance, 1e-12,
         "Cylinder A1 must start at its firing top dead centre");
    require(engine.getGasConnection(params.cams.at(0).passage).getOpeningArea_m2() == 0
                && engine.getGasConnection(params.cams.at(1).passage).getOpeningArea_m2() == 0,
            "Both valves of A1 must be closed at its firing top dead centre");
    for (std::size_t i = 0; i < 8; ++i) {
        near(engine.getPipeComponent(params.layout.cylinders.at(i).chamberPipe).getPressure_kPa(),
             PipeFactory::ambientPressure_kPa<double>(), 1e-4,
             "Every V8 cylinder must start full of charge at ambient pressure");
    }

    // Dual ignition: the right magneto alone must fire every cylinder once per cycle.
    engine.setMagnetoEnabled(0, false);
    constexpr double dt = 1e-5;
    double crankAngle = 0;
    std::array<double, 8> peakPressure{};
    std::array<double, 8> peakAngle{};
    for (std::size_t step = 0; step < 100'000 && crankAngle < 4 * pi; ++step) {
        if (step < 30'000) {
            engine.applyCrankShaftTorque_Nm(1500);
        }
        engine.evolveState(dt);
        crankAngle += engine.getCranckshaftSpeed_rad_s() * dt;
        for (std::size_t i = 0; i < 8; ++i) {
            const double pressure = engine.getPipeComponent(params.layout.cylinders.at(i).chamberPipe).getPressure_kPa();
            if (pressure > peakPressure[i]) {
                peakPressure[i] = pressure;
                peakAngle[i] = crankAngle;
            }
        }
    }
    for (double pressure : peakPressure) {
        require(pressure > 2000, "Every V8 cylinder must fire during a 720-degree cycle");
    }
    const std::array<std::size_t, 8> firingOrder{0, 7, 5, 1, 6, 2, 3, 4};
    std::array<std::size_t, 8> observed{};
    std::iota(observed.begin(), observed.end(), std::size_t(0));
    std::sort(observed.begin(), observed.end(), [&](auto a, auto b) { return peakAngle[a] < peakAngle[b]; });
    const auto first = std::find(firingOrder.begin(), firingOrder.end(), observed[0]) - firingOrder.begin();
    for (std::size_t k = 0; k < firingOrder.size(); ++k) {
        require(observed[k] == firingOrder[(first + k) % firingOrder.size()],
                "The V8 cylinders must fire in order 1-8-4-3-6-5-7-2");
        if (k > 0) {
            near(peakAngle[observed[k]] - peakAngle[observed[k - 1]], pi / 2, pi / 12,
                 "The V8 must fire evenly every 90 degrees");
        }
    }
    require(engine.getPipeComponent(params.exhaustPipes[0]).getComposition().exhaustGasFraction > 0
                && engine.getPipeComponent(params.exhaustPipes[1]).getComposition().exhaustGasFraction > 0,
            "Both V8 banks must exhaust burned gas");
    require(engine.getMagnetoCount() == 2 && engine.isClutchEngaged() && engine.getDriveshaftRPM() > 0,
            "The V8 must have two distributor magnetos and a driven propeller");
}

void engineWorkThreadRunsInRealTimeAndStopsSafely() {
    const auto throwsLogicError = [](auto&& operation) {
        try {
            operation();
        } catch (const std::logic_error&) {
            return true;
        }
        return false;
    };

    // Recorded pressure is resampled to a fixed simulated period across variable step lengths.
    {
        const auto doc = drawing("two-stroke.xml");
        auto engine = doc.assemble(doc.design);
        engine.startPressureRecording({doc.exhaustPipes[0]}, 1e-5);
        engine.evolveState(2.5e-5);
        engine.evolveState(0.5e-5);
        engine.evolveState(1e-5);
        std::vector<float> samples;
        require(engine.takeRecordedPressureSamples(samples) == 5 && samples.size() == 5
                    && engine.takeRecordedPressureSamples(samples) == 0,
                "Pressure samples must be taken every sample period of simulated time, including t = 0");
        near(engine.getSimulatedTime_s(), 4e-5, 1e-18, "Manual steps must advance the simulated time");
        engine.stopWorkThread();
    }

    auto params = drawing("two-stroke.xml");
    params.crankSpeed_rad_s = 300;
    params.throttleOpening = 1;
    auto engine = params.assemble(params.design);
    engine.setClutchEngaged(false);
    require(!engine.isWorkThreadRunning(), "The work thread must only start on request");
    engine.setCrankshaftExternalTorque_Nm(0.5);
    engine.startWorkThread();
    require(engine.isWorkThreadRunning(), "The work thread must run after it is started");
    require(throwsLogicError([&] { engine.startWorkThread(); }), "A running work thread must not be started twice");
    require(throwsLogicError([&] { engine.addPipeComponent(PipeComponent<double>{}); })
                && throwsLogicError([&] { engine.getPipeComponent(params.layout.cylinders.at(0).chamberPipe); })
                && throwsLogicError([&] { engine.evolveState(1e-5); })
                && throwsLogicError([&] { auto moved = std::move(engine); }),
            "Assembly, references, manual steps and moves must be rejected while the work thread runs");

    // Getters from this thread must get through between the work thread's steps.
    const auto start = std::chrono::steady_clock::now();
    std::size_t reads = 0;
    while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(300)) {
        const auto cylinder = engine.getPipeComponentState(params.layout.cylinders.at(0).chamberPipe);
        require(std::isfinite(engine.getCranckshaftRPM()) && cylinder.getPressure_kPa() > 0,
                "Snapshots taken while running must be valid");
        engine.setMagnetoEnabled(0, true);
        ++reads;
    }
    engine.stopWorkThread();
    const double realTime_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    const double simulated_s = engine.getSimulatedTime_s();
    near(simulated_s, std::round(simulated_s / 1e-5) * 1e-5, 1e-9,
         "Scheduling delays must not change the fixed simulation step");
    require(!engine.isWorkThreadRunning() && reads > 100,
            "The work thread must stop on request and must not starve other threads");
    require(simulated_s > 0.01 && simulated_s <= realTime_s + 0.05,
            "The work thread must advance the engine by the measured real time");
    require(engine.getPipeComponent(params.layout.cylinders.at(0).chamberPipe).getPressure_kPa() > 0,
            "References must be available again after the work thread stopped");
    auto moved = std::move(engine);
    near(moved.getSimulatedTime_s(), simulated_s, 0, "A stopped engine must be movable");

    // A failing simulation stops the thread and reports its error once to stopWorkThread.
    moved.startWorkThread();
    moved.setCrankshaftExternalTorque_Nm(std::numeric_limits<double>::max());
    while (moved.isWorkThreadRunning()) {
        std::this_thread::yield();
    }
    bool reported = false;
    try {
        moved.stopWorkThread();
    } catch (const std::exception&) {
        reported = true;
    }
    moved.stopWorkThread();
    require(reported, "A simulation error must be rethrown by stopWorkThread exactly once");
}

void throttleAndMixtureControlTheV8Intake() {
    const auto throwsLogicError = [](auto&& operation) {
        try {
            operation();
        } catch (const std::logic_error&) {
            return true;
        }
        return false;
    };
    CombustionEngine<double> bare(0);
    require(!bare.hasThrottle() && !bare.hasMixtureControl()
                && throwsLogicError([&] { bare.setThrottle(0.5); })
                && throwsLogicError([&] { (void)bare.getMixture(); }),
            "Engines without throttle or mixture control must reject these controls");

    auto params = drawing("v8.xml");
    params.throttleOpening = 1;
    auto engine = params.assemble(params.design);
    require(engine.hasInjectionSystem() && engine.hasThrottle() && engine.hasMixtureControl(),
            "The V8 must be fed by its carburettor");
    const auto& carburettor = params.carburettor;
    const double fullArea =
        0.25 * std::numbers::pi * carburettor.throttleBoreDiameter_m * carburettor.throttleBoreDiameter_m;
    const auto throttleArea = [&] { return engine.getGasConnection(params.throttle).getOpeningArea_m2(); };
    near(throttleArea(), fullArea, fullArea * 1e-12, "Wide open throttle must open the full area");
    engine.setThrottle(0);
    near(throttleArea(), carburettor.idleThrottleOpening * fullArea, fullArea * 1e-12,
         "A closed throttle must rest on the idle stop");
    engine.setThrottle(0.5);
    near(throttleArea(), fullArea * (carburettor.idleThrottleOpening + (1 - carburettor.idleThrottleOpening) * 0.5),
         fullArea * 1e-12, "The throttle area must grow linearly with the throttle position");
    require(throwsLogicError([&] { engine.setThrottle(1.5); }), "Throttle positions outside [0, 1] must be rejected");
    require(throwsLogicError([&] { engine.configureThrottle(params.throttle, 0.002); }),
            "A carburetted engine must not accept a second throttle");

    // The main jet meters fuel in proportion to the mixture setting.
    const auto fuelAirRatio = [&] {
        const double fraction = engine.getMixtureFuelMassFraction();
        return fraction / (1 - fraction);
    };
    engine.setMixture(1);
    const double fullRichRatio = fuelAirRatio();
    require(fullRichRatio > 1 / 16.0 && fullRichRatio < 1 / 9.0, "Full rich must be a rich but burnable mixture");
    engine.setMixture(0.5);
    near(fuelAirRatio(), 0.5 * fullRichRatio, 1e-12, "The mixture setting must scale the metered fuel-air ratio");
    engine.setMixture(0);
    near(engine.getMixtureFuelMassFraction(), 0, 1e-15, "Idle cut-off must meter no fuel");
    engine.setMixture(params.mixture);

    // Run with a wide open and then a closed throttle: closing it must starve the manifold.
    const auto runFor = [&](double duration_s) {
        for (double t = 0; t < duration_s; t += 1e-5) {
            engine.evolveState(1e-5);
        }
    };
    const double tankBefore = engine.getFuelTank_kg() + engine.getFloatBowlFuel_kg();
    engine.setThrottle(1);
    engine.setStarterEngaged(true);
    runFor(0.3);
    engine.setStarterEngaged(false);
    const double massBefore = engine.getPipeConnectionTransferredMass_kg(params.throttle);
    const double fuelBefore = engine.getTotalFuelConsumed_kg();
    runFor(0.2);
    const double openFlow = engine.getPipeConnectionTransferredMass_kg(params.throttle) - massBefore;
    const double openFuel = engine.getTotalFuelConsumed_kg() - fuelBefore;
    const double openPressure = engine.getPipeComponent(params.intake).getPressure_kPa();
    require(openFlow > 0, "Air must flow through the throttle into the manifold");
    near(openFuel / openFlow, fuelAirRatio(), 0.1 * fuelAirRatio(),
         "The carburettor must meter fuel in proportion to the air drawn through the throttle");
    near(engine.getFuelTank_kg() + engine.getFloatBowlFuel_kg(), tankBefore - engine.getTotalFuelConsumed_kg(), 1e-9,
         "Metered fuel must come out of the tank and the float bowl");
    engine.setThrottle(0);
    runFor(0.3);
    require(engine.getPipeComponent(params.intake).getPressure_kPa() < openPressure - 10,
            "Closing the throttle must lower the manifold pressure");
}

void injectedLiquidFuelJoinsTheCharge() {
    auto air = FuelComposition<double>::createEnvironmentAir(300, 0.001);
    const double mass = air.mass_kg;
    auto charge = air;
    charge.addLiquidFuel(1e-4, 300, 95);
    near(charge.mass_kg, mass + 1e-4, 1e-15, "Injected fuel must add its mass");
    near(charge.liquidFuelFraction * charge.mass_kg, 1e-4, 1e-15, "Injected fuel must arrive as liquid");
    near(charge.getTemperature_Kelvin(), 300, 1e-9, "Fuel at the charge temperature must not change it (energy conservation)");
    auto cooled = air;
    cooled.addLiquidFuel(1e-4, 250, 95);
    require(cooled.getTemperature_Kelvin() < 300 && cooled.getTemperature_Kelvin() > 250,
            "Fuel and air must settle at a common temperature in between");

    bool rejected = false;
    try {
        charge.addLiquidFuel(1e-5, 290, 87);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected, "Fuel with a different octane rating must not mix into a fuelled charge");

    auto inlet = PipeFactory::createAirInlet<double>();
    rejected = false;
    try {
        inlet.injectLiquidFuel(1e-5, 290, 95);
    } catch (const std::logic_error&) {
        rejected = true;
    }
    require(rejected, "Fuel must not be injected into a fixed-state pipe");
}

CFD_simulation::Settings smallTestStandAirflow(std::size_t cells) {
    static const auto v8 = loadEngine("v8.xml").getEngineLayout();
    auto settings = test_stand::airflowSettings(EngineSceneModel::v8, 2.1f, test_stand::makeEngineer(2.1f), *v8);
    settings.targetCellCount = cells;
    return settings;
}

PropellerAirflowCoupling::DiscLoads uniformDiscLoads(double time_s, float thrust_N) {
    PropellerAirflowCoupling::DiscLoads loads;
    loads.time_s = time_s;
    loads.hubX_m = test_stand::propellerHubX_m;
    loads.discRadius_m = 1.05f;
    constexpr int annuli = 8;
    float area = 0;
    for (int i = 0; i < annuli; ++i) {
        const float width = 0.85f * 1.05f / annuli;
        loads.radius_m.push_back(0.15f * 1.05f + (float(i) + 0.5f) * width);
        loads.width_m.push_back(width);
        area += 2 * std::numbers::pi_v<float> * loads.radius_m.back() * width;
    }
    for (int i = 0; i < annuli; ++i) {
        const float share = 2 * std::numbers::pi_v<float> * loads.radius_m[i] * loads.width_m[i] / area;
        loads.axialForce_N.push_back(-thrust_N * share);
        loads.tangentialForce_N.push_back(0.05f * thrust_N * share);
    }
    return loads;
}

void hangarBreezeEntersNormalToDoors() {
    const auto hall = hangar::hallAirflowSettings(hangar::hall(EngineSceneModel::v8, 2.1f));
    auto stand = smallTestStandAirflow(1000);
    require(hall.axialWind_m_s && hall.axialWind_m_s == stand.axialWind_m_s,
            "Both airflow grids must see the same outdoor breeze");
    // Isolate the freestream from deflections caused by the machinery.
    stand.obstacles.clear();
    stand.radiators.clear();
    CFD_simulation flow(stand);
    const auto wind = workshop::Breeze::at(5);
    flow.step(uniformDiscLoads(5, 0), .02f);
    const auto velocity = flow.getField()->sampleVelocity({0,0,0});
    require(wind.y > .1f && wind.x < -.1f, "Test a breeze oblique to the entrance");
    near(velocity[0], wind.x, 1e-5, "Door-normal wind must enter the stand");
    near(velocity[1], 0, 1e-5, "No crosswind should enter through the walls");
    near(velocity[2], 0, 1e-5, "Outdoor breeze must not induce vertical flow");
}

void cfdActuatorDiscDrivesMomentumTheorySlipstream() {
    CFD_simulation airflow(smallTestStandAirflow(30000));
    constexpr float thrust_N = 1500;
    double time_s = 0;
    for (int step = 0; step < 150; ++step) {
        time_s += 0.02;
        airflow.step(uniformDiscLoads(time_s, thrust_N), 0.02f);
    }
    PropellerAirflowCoupling::DiscFlow flow;
    std::uint64_t version = 0;
    require(airflow.getCoupling()->readFlow(flow, version) && flow.axial_m_s.size() == 8,
            "CFD must publish the flow through every annulus");
    float meanAxial = 0;
    for (const float axial : flow.axial_m_s) {
        meanAxial += axial / 8;
    }
    // Momentum theory induced velocity at the disc: sqrt(T / (2 rho A)), about 11 m/s.
    const float area = std::numbers::pi_v<float> * (1.05f * 1.05f - 0.1575f * 0.1575f);
    const float momentum = std::sqrt(thrust_N / (2 * 1.225f * area));
    require(meanAxial < -0.5f * momentum && meanAxial > -1.6f * momentum,
            "CFD inflow through the disc must follow momentum theory");
    float meanSwirl = 0;
    for (const float swirl : flow.tangential_m_s) {
        meanSwirl += swirl / 8;
    }
    require(meanSwirl > 0, "Tangential disc forces must swirl the air with the blades");
    require(flow.blockForce_N[0] < 0, "The slipstream must push the engine block aft");
    require(airflow.getMaxDivergence_m_s() < 0.15f * momentum, "Projection must keep the airflow divergence free");
    const auto field = airflow.getField();
    require(field && !field->empty(), "CFD must publish its field");
    const auto wind = [&](const auto& point) { return field->sampleVelocity(point); };
    const auto reaction = [&](float side) {
        const auto girl = test_stand::makeEngineer(EngineSceneModel::v8, 2.1f, std::array{-1.1f, side}, 0.f);
        workshop::Dialogue dialogue;
        for (int step = 0; step < 12; ++step) dialogue.wind(.1f, girl.windSpeed_m_s(wind), true);
        return dialogue.active();
    };
    require(!reaction(2.f) && reaction(.35f),
            "Only the engineer inside the CFD wake should react to the same powered propeller");
    const auto wake = field->sampleVelocity({-0.6f, 0, 0.6f});
    require(wake[0] < -0.4f * momentum, "The slipstream must reach past the engine block");
    const auto ahead = field->sampleVelocity({test_stand::propellerHubX_m + 0.9f, 0, 2.0f});
    require(std::abs(ahead[0]) < 0.5f * momentum, "Air outside the disc must stay slower than the slipstream");
}

// Fresh, still air surrounds the domain: under a steady thrust the slipstream settles instead of re-ingesting
// its own momentum through the open faces.
void cfdOpenBoundariesDrawInStillAir() {
    auto settings = smallTestStandAirflow(20000);
    CFD_simulation airflow(settings);
    constexpr float thrust_N = 1500;
    const float area = std::numbers::pi_v<float> * (1.05f * 1.05f - 0.1575f * 0.1575f);
    const float momentum = std::sqrt(thrust_N / (2 * 1.225f * area));
    const auto meanDiscInflow = [&] {
        PropellerAirflowCoupling::DiscFlow flow;
        std::uint64_t version = 0;
        airflow.getCoupling()->readFlow(flow, version);
        float mean = 0;
        for (const float axial : flow.axial_m_s) {
            mean += axial / float(flow.axial_m_s.size());
        }
        return mean;
    };
    double time_s = 0;
    float settled = 0;
    for (int step = 1; step <= 600; ++step) {
        time_s += 0.02;
        airflow.step(uniformDiscLoads(time_s, thrust_N), 0.02f);
        if (step == 300) {
            settled = meanDiscInflow();
        }
    }
    const float late = meanDiscInflow();
    require(late < -0.5f * momentum && late > -1.6f * momentum && std::abs(late - settled) < 0.15f * momentum,
            "A steady disc load must settle at the momentum theory inflow");
    // Air entering through the upstream and side faces comes in from rest.
    const auto field = airflow.getField();
    float fastestInflow = 0;
    const float x = settings.domainMax_m[0] - 0.5f * field->cell_m;
    for (float y = -1.5f; y <= 1.5f; y += 0.25f) {
        for (float z = -1.0f; z <= 1.5f; z += 0.25f) {
            fastestInflow = std::max(fastestInflow, std::abs(field->sampleVelocity({x, y, z})[0]));
        }
    }
    require(fastestInflow < 0.4f * momentum, "The upstream boundary must draw in still ambient air");
}

// The cambered wing behind the engine stands in the slipstream and turns it down behind its trailing edge;
// switched out of the flow, its cells are air again.
void cfdWingSwitchesInAndOutOfTheSlipstream() {
    CFD_simulation airflow(smallTestStandAirflow(30000));
    const auto wing = test_stand::flowObstacle(EngineSceneModel::v8, 2.1f);
    const auto chordPoint = [&](float x, float above_m) { return wing.wingPoint(x, above_m / wing.chord_m, 0.5f); };
    const auto solidAt = [&](const std::array<float, 3>& p) {
        const auto field = airflow.getField();
        int cell[3];
        const int n[3] = {field->nx, field->ny, field->nz};
        for (int axis = 0; axis < 3; ++axis) {
            cell[axis] = std::clamp(int((p[axis] - field->origin_m[axis]) / field->cell_m), 0, n[axis] - 1);
        }
        return field->solid[std::size_t(cell[0] + field->nx * (cell[1] + field->ny * cell[2]))] != 0;
    };
    const auto downwash = [&] {
        const auto field = airflow.getField();
        float mean = 0;
        for (int i = 0; i < 5; ++i) {
            mean += field->sampleVelocity(chordPoint(1.3f, (float(i) - 2) * 0.05f))[2] / 5;
        }
        return mean;
    };
    constexpr float thrust_N = 1500;
    double time_s = 0;
    const auto run = [&](int steps) {
        for (int step = 0; step < steps; ++step) {
            time_s += 0.02;
            airflow.step(uniformDiscLoads(time_s, thrust_N), 0.02f);
        }
    };
    run(200);
    require(airflow.areSwitchableObstaclesEnabled(), "The wing must start in the airflow");
    require(solidAt(chordPoint(0.3f, 0)) && solidAt(chordPoint(0.7f, 0)), "The wing section must be voxelised");
    const float withWing = downwash();
    airflow.setSwitchableObstaclesEnabled(false);
    run(200);
    require(!solidAt(chordPoint(0.3f, 0)) && !solidAt(chordPoint(0.7f, 0)),
            "A wing switched out of the airflow must leave open air");
    const float withoutWing = downwash();
    require(withWing < withoutWing - 0.3f, "The cambered wing must turn the slipstream down behind it");
    airflow.setSwitchableObstaclesEnabled(true);
    run(1);
    require(solidAt(chordPoint(0.3f, 0)), "The wing must return to the airflow when switched back in");
}

// Replacing an obstacle group (moving the flow obstacle from its dialog) turns its old cells back to air and
// voxelises it at its new place.
void cfdObstacleGroupMovesTheFlowObstacle() {
    CFD_simulation airflow(smallTestStandAirflow(30000));
    const auto solidAt = [&](const std::array<float, 3>& p) {
        const auto field = airflow.getField();
        int cell[3];
        const int n[3] = {field->nx, field->ny, field->nz};
        for (int axis = 0; axis < 3; ++axis) {
            cell[axis] = std::clamp(int((p[axis] - field->origin_m[axis]) / field->cell_m), 0, n[axis] - 1);
        }
        return field->solid[std::size_t(cell[0] + field->nx * (cell[1] + field->ny * cell[2]))] != 0;
    };
    const auto before = test_stand::flowObstacle(EngineSceneModel::v8, 2.1f);
    test_stand::FlowObstaclePose pose;
    pose.offset_m = {0, 0, 0.5f};
    const auto after = test_stand::flowObstacle(EngineSceneModel::v8, 2.1f, pose);
    const auto oldSpot = before.wingPoint(0.3f, 0, 0.5f);
    const auto newSpot = after.wingPoint(0.3f, 0, 0.5f);
    airflow.step(uniformDiscLoads(0.02, 0), 0.02f);
    require(solidAt(oldSpot) && !solidAt(newSpot), "The flow obstacle must start at its default place");
    airflow.setObstacleGroup(test_stand::flowObstacleGroup, {after.airflowObstacle()});
    airflow.step(uniformDiscLoads(0.04, 0), 0.02f);
    require(!solidAt(oldSpot) && solidAt(newSpot), "A moved obstacle group must leave air behind and fill its new place");
}

/*
    The air meets the engine's own shell: its parts are engine block cells, the radiators open cores the
    slipstream flows through. Their pressure loss slows the air through them, and the propeller hands the speed
    through the core on to the cooling system.
*/
void cfdEngineBodyAndRadiatorsComeFromTheLayout() {
    const auto layout = loadEngine("v8.xml").getEngineLayout();
    const auto settings = smallTestStandAirflow(30000);
    require(settings.radiators.size() == 1, "The V8's radiator must be a porous CFD core");
    const auto throughFlow = [&](float lossCoefficient) {
        auto modified = settings;
        modified.radiators[0].lossCoefficient = lossCoefficient;
        CFD_simulation airflow(modified);
        airflow.setSwitchableObstaclesEnabled(false);
        double time_s = 0;
        for (int step = 0; step < 150; ++step) {
            time_s += 0.02;
            airflow.step(uniformDiscLoads(time_s, 1500), 0.02f);
        }
        const auto field = airflow.getField();
        const auto flag = [&](const std::array<double, 3>& p) {
            int cell[3];
            const int n[3] = {field->nx, field->ny, field->nz};
            for (int axis = 0; axis < 3; ++axis) {
                cell[axis] = std::clamp(int((float(p[axis]) - field->origin_m[axis]) / field->cell_m), 0, n[axis] - 1);
            }
            return field->solid[std::size_t(cell[0] + field->nx * (cell[1] + field->ny * cell[2]))];
        };
        for (const auto& part : layout->shell) {
            if (part.shape == ShellShape::box && part.b_m[0] > 0.1 && part.b_m[1] > 0.05 && part.b_m[2] > 0.05) {
                require(flag(part.a_m) == 2, "The engine's big shell parts must be engine block cells in the CFD");
            }
        }
        for (const auto& vessel : layout->vessels) {
            if (vessel.role == VesselRole::radiator) {
                require(flag(vessel.centre_m) == 0, "The air must flow through the radiator core");
            }
        }
        PropellerAirflowCoupling::DiscFlow flow;
        std::uint64_t version = 0;
        require(airflow.getCoupling()->readFlow(flow, version), "The CFD must publish its flow");
        return flow.radiatorAirSpeed_m_s;
    };
    const float open = throughFlow(0);
    const float core = throughFlow(settings.radiators[0].lossCoefficient);
    require(open > 2 && core > 0.5f, "The slipstream must blow through the radiator");
    require(core < 0.9f * open, "The radiator core's pressure loss must slow the air through it");
}

void bladeElementPropellerCouplesWithCFD() {
    CFD_simulation airflow(smallTestStandAirflow(20000));
    // The net air force on the block is a few newtons; the wing's pressure field behind it would mask its sign.
    airflow.setSwitchableObstaclesEnabled(false);
    Propeller<float> propeller(drawing<float>("v8.xml").propeller);
    propeller.setHubPosition_m(test_stand::propellerHubX_m);
    propeller.setAirflowCoupling(airflow.getCoupling());
    PropellerAirflowCoupling::DiscLoads loads;
    std::uint64_t version = 0;
    double solved_s = 0;
    for (int step = 0; step < 1500; ++step) {
        propeller.calculateLoads(180.0f);
        propeller.advance(1e-3f);
        if (step % 10 == 9 && airflow.getCoupling()->readLoads(loads, version)) {
            airflow.step(loads, float(loads.time_s - solved_s));
            solved_s = loads.time_s;
        }
    }
    require(propeller.isAirflowCoupled(), "The propeller must take its inflow from the CFD");
    require(propeller.getThrust_N() > 500 && propeller.getMeanInflow_m_s() > 3,
            "The coupled propeller must pull and draw air through the disc");
    require(propeller.getTorque_Nm() < 0, "The air must resist the turning propeller");
    require(propeller.getBlockAirForce_N()[0] < 0, "The CFD slipstream force must reach the engine block");
    require(propeller.getRadiatorAirSpeed_m_s().value_or(0) > 0.5f,
            "The propeller must hand the CFD's radiator through-flow on to the cooling system");
}

void propellerThrustPullsTheEngineBlockForward() {
    const auto p = drawing("v8.xml");
    EngineBlock<double> block(p.block);
    Driveshaft<double> shaft(8);
    shaft.setPropeller(p.propeller);
    shaft.setEngineBlock(&block);
    constexpr double dt = 1e-3;
    for (int step = 0; step < 4000; ++step) {
        shaft.setSpeed_rad_s(180);
        shaft.calculateForces();
        shaft.updateConfiguration(dt);
        block.updateConfiguration(dt, {});
    }
    const double thrust_N = shaft.getThrust_N();
    const double mountRate_N_m = (p.block.mass_kg + p.propeller.bladeMass().mass_kg) * std::pow(2 * std::numbers::pi * p.block.mountFrequency_Hz, 2);
    require(thrust_N > 1000, "A turning propeller must pull");
    near(block.getPose().position_m[0], thrust_N / mountRate_N_m, 0.05 * thrust_N / mountRate_N_m,
         "The thrust must deflect the block forward against its mounts");
}

void cfdThreadFollowsTheEngineTime() {
    CFD_simulation airflow(smallTestStandAirflow(8000));
    airflow.start();
    const auto begin = std::chrono::steady_clock::now();
    double time_s = 0;
    while (std::chrono::steady_clock::now() - begin < std::chrono::milliseconds(400)) {
        time_s += 0.005;
        airflow.getCoupling()->publishLoads(uniformDiscLoads(time_s, 800));
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    airflow.stop();
    require(!airflow.isRunning(), "The CFD thread must stop");
    require(airflow.getSimulatedTime_s() > 0.5 * time_s, "The CFD thread must keep up with the loads' time");
    require(airflow.getField() && !airflow.getField()->empty(), "The CFD thread must publish fields");
}

void engineerSkirtAndHairBlowInTheSlipstream() {
    EngineerGirl still({}, 0);
    EngineerGirl blown({}, 0);
    for (int frame = 0; frame < 120; ++frame) {
        still.advance(1.0f / 60, [](const EngineerGirl::Vec3&) { return EngineerGirl::Vec3{}; });
        blown.advance(1.0f / 60, [](const EngineerGirl::Vec3&) { return EngineerGirl::Vec3{-14, 0, 0}; });
    }
    constexpr int hem = EngineerGirl::skirtRows - 1;
    float stillX = 0, stillZ = 0, blownX = 0, blownZ = 0;
    for (int column = 0; column < EngineerGirl::skirtColumns; ++column) {
        const auto s = still.getSkirtNode(hem, column);
        const auto b = blown.getSkirtNode(hem, column);
        require(std::isfinite(b[0]) && std::isfinite(b[2]), "The skirt must stay finite in the wind");
        require(s[2] < EngineerGirl::waistHeight_m - 0.25f, "In still air the skirt must hang down");
        stillX += s[0];
        stillZ += s[2];
        blownX += b[0];
        blownZ += b[2];
    }
    require(blownX < stillX - 0.3f, "The slipstream must blow the skirt downstream");
    require(blownZ > stillZ, "The slipstream must lift the hem");
    require(blown.getTail(0).back()[0] < still.getTail(0).back()[0] - 0.1f,
            "The slipstream must blow the twin tails downstream");
    require(blown.getTotalAirForce_N()[0] < -0.2f, "The air must push the cloth downstream");
    require(std::abs(still.getTotalAirForce_N()[0]) < 0.05f, "Still air must leave the cloth almost unloaded");
}

void sharedLinearAlgebraPreservesRigConventions() {
    using namespace common::linearalgebra;
    const Vec3 v{1, 2, -3};
    const Mat3 tensor{{2, 1, 0, 0, 3, 0, 0, 0, 4}};
    require(length(Mat3{} * v - v) == 0 && length(tensor * v - Vec3{2, 7, -12}) == 0,
            "Mat3 defaults to identity and stores columns consecutively");
    const Quat q = rotateZ(0.7f) * rotateX(-0.4f);
    const Mat3 rotation = Mat3::from(q);
    near(length(rotation * v - q * v), 0, 1e-5, "Matrices and quaternions rotate in the same direction");
    near(length(rotation.transpose() * (rotation * v) - v), 0, 1e-5, "Transposing a rotation undoes it");
    near(length((rotation * tensor) * v - rotation * (tensor * v)), 0, 1e-5, "Apply right matrix first");

    const character::Transform pose{{5, -2, 1}, q};
    const Mat4 world = character::Mat4::from(pose);
    near(length(world.direction(v) - rotation * v), 0, 1e-5, "Directions ignore translation");
    near(length(world.point(v) - pose * v), 0, 1e-5, "Rig and matrix transforms agree");
    near(length((world * Mat4::from(pose.inverse())).point(v) - v), 0, 1e-5, "Inverse cancels the pose");
}

// The engineer's VRM avatar, when CMake could download it.
const character::Model* engineerAvatar() {
    static const auto model = []() -> std::optional<character::Model> {
        if (!std::filesystem::exists(ENGINE_CHARACTER_MODEL)) {
            std::cout << "Character tests skipped: no avatar at " << ENGINE_CHARACTER_MODEL << '\n';
            return std::nullopt;
        }
        return character::Model::load(ENGINE_CHARACTER_MODEL);
    }();
    return model ? &*model : nullptr;
}

// Loads a synthetic avatar written as a binary glTF from its JSON and float binary chunk.
character::Model loadSyntheticVrm(const std::string& json, const std::vector<float>& data) {
    std::string jsonChunk = json;
    jsonChunk.resize((jsonChunk.size() + 3) & ~std::size_t(3), ' ');
    const auto bytes = data.size() * sizeof(float);
    const auto path = std::filesystem::temp_directory_path() / "combustion_engine_synthetic_test.vrm";
    {
        std::ofstream out(path, std::ios::binary);
        const auto word = [&](uint32_t value) { out.write(reinterpret_cast<const char*>(&value), 4); };
        word(0x46546C67u);
        word(2);
        word(uint32_t(12 + 8 + jsonChunk.size() + 8 + bytes));
        word(uint32_t(jsonChunk.size()));
        word(0x4E4F534Au);
        out.write(jsonChunk.data(), std::streamsize(jsonChunk.size()));
        word(uint32_t(bytes));
        word(0x004E4942u);
        out.write(reinterpret_cast<const char*>(data.data()), std::streamsize(bytes));
    }
    auto model = character::Model::load(path);
    std::filesystem::remove(path);
    return model;
}

// A user's VRM 0.x avatar faces -Z in Unity's convention; it must arrive turned to the VRM 1.0 frame with its
// humanoid, expressions and spring bones translated.
void vrm0AvatarLoadsIntoTheVrm1Frame() {
    const std::string json = R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],
        "nodes":[{"name":"Hips","translation":[0,0.9,0.1],"children":[1,2]},
                 {"name":"Hair","translation":[0.05,0.1,0]},{"name":"Body","mesh":0}],
        "meshes":[{"primitives":[{"attributes":{"POSITION":0},"targets":[{"POSITION":1}]}]}],
        "accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"},
                     {"bufferView":1,"componentType":5126,"count":3,"type":"VEC3"}],
        "bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36},{"buffer":0,"byteOffset":36,"byteLength":36}],
        "buffers":[{"byteLength":72}],
        "extensions":{"VRM":{"meta":{"title":"Test"},"humanoid":{"humanBones":[{"bone":"hips","node":0}]},
            "blendShapeMaster":{"blendShapeGroups":[{"name":"Joy","presetName":"joy",
                "binds":[{"mesh":0,"index":0,"weight":50}]}]},
            "secondaryAnimation":{"colliderGroups":[],"boneGroups":[{"comment":"Hair","stiffiness":0.8,
                "gravityPower":0.2,"gravityDir":{"x":1,"y":0,"z":0},"dragForce":0.4,"hitRadius":0.02,
                "bones":[1],"colliderGroups":[]}]}}}})";
    const std::vector<float> data{0.1f, 1.0f, 0.2f, 0.2f, 1.0f, 0.2f, 0.1f, 1.1f, 0.2f,
                                  0.01f, 0, 0.02f, 0.01f, 0, 0.02f, 0.01f, 0, 0.02f};
    const auto model = loadSyntheticVrm(json, data);
    const auto near = [](character::Vec3 a, character::Vec3 b) { return character::length(a - b) < 1e-5f; };
    require(model.vrmVersion == 0 && model.title == "Test" && model.bone("hips") == 0, "VRM 0.x meta and humanoid");
    require(near(model.vertices[0].position, {-0.1f, 1.0f, -0.2f}) && near(model.nodes[0].rest.translation, {0, 0.9f, -0.1f}),
            "A VRM 0.x avatar must be turned around to face +Z");
    const auto happy = model.expressions.find("happy");
    require(happy != model.expressions.end() && happy->second.morphs.size() == 1
                && std::abs(happy->second.morphs[0].second - 0.5f) < 1e-6f
                && near(model.morphs[happy->second.morphs[0].first].positionDeltas[0], {-0.01f, 0, -0.02f}),
            "The joy preset must become a half-weight 'happy' with turned morph deltas");
    require(model.springs.size() == 1 && model.springs[0].joints.size() == 2 && model.springs[0].joints[0].node == 1
                && model.nodes[model.springs[0].joints[1].node].parent == 1
                && near(model.springs[0].joints[0].gravityDirection, {-1, 0, 0}),
            "A VRM 0.x bone group must become a spring chain ending in a tail");
    character::Rig rig(model);
    std::vector<character::Rig::SkinnedVertex> skinned;
    rig.skin(skinned);
    require(near(skinned[0].position, {-0.1f, 1.9f, -0.3f}), "The turned mesh must ride on its turned node");
}

void characterRestPoseSkinsToTheBindPose() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    require(model->vertices.size() > 10'000 && model->primitives.size() > 5, "The avatar must have its meshes");
    for (const char* bone : {"hips", "head", "leftHand", "rightFoot", "leftLowerArm"}) {
        require(model->bone(bone) >= 0, "The avatar must map its humanoid bones");
    }
    require(model->expressions.contains("blink") && !model->springs.empty() && !model->constraints.empty(),
            "The avatar must bring expressions, spring bones and node constraints");
    character::Rig rig(*model);
    std::vector<character::Rig::SkinnedVertex> skinned;
    rig.skin(skinned);
    // Only clothes the avatar tucks under her skin (a collar rim) are lifted onto it; all else is the bind pose.
    std::vector<bool> clothing(skinned.size(), false);
    for (const auto& primitive : model->primitives) {
        if (primitive.material >= 0 && model->materials[primitive.material].name.find("_CLOTH") != std::string::npos) {
            for (uint32_t k = primitive.firstIndex; k < primitive.firstIndex + primitive.indexCount; ++k) {
                clothing[model->indices[k]] = true;
            }
        }
    }
    float worst = 0, lifted = 0;
    for (std::size_t i = 0; i < skinned.size(); ++i) {
        const float moved = character::length(skinned[i].position - model->vertices[i].position);
        (clothing[i] ? lifted : worst) = std::max(clothing[i] ? lifted : worst, moved);
    }
    require(lifted < 0.012f, "At rest the collider may only lift tucked-in cloth onto the skin");
    require(worst < 3e-3f, "Skinning the rest pose must reproduce the bind pose");

    // Lowering the arms must carry the twist helpers with them: no vertex is left out at T-pose reach.
    rig.setRotation("leftUpperArm", character::rotateZ(-1.2f));
    rig.setRotation("rightUpperArm", character::rotateZ(1.2f));
    rig.solve();
    rig.skin(skinned);
    float reach = 0;
    for (const auto& v : skinned) {
        if (v.position.y > 1.1f) {
            reach = std::max(reach, std::abs(v.position.x));
        }
    }
    require(reach < 0.3f, "Lowered arms must leave nothing stretched out at shoulder height");
}

// The avatar's own clothes are found from its tags and loaded by the wind panel by panel, within their swing limit.
void characterOwnClothRespondsToWind() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    character::Rig still(*model), windy(*model);
    bool hair = false, cloth = false;
    for (std::size_t k = 0; k < model->springs.size(); ++k) {
        hair |= model->springs[k].name == "Hair" && still.springKind(k) == character::Rig::SpringKind::hair;
        cloth |= model->springs[k].name == "TopsUpperLeg" && still.springKind(k) == character::Rig::SpringKind::cloth;
    }
    require(hair && cloth, "The spring tags must tell her hair from her shirt hem");
    float area = 0;
    for (const auto& panel : still.clothPanels()) {
        require(panel.area_m2 > 0 && panel.flatness >= 0 && panel.flatness <= 1,
                "Every cloth panel must have an area and a flatness");
        area += panel.area_m2;
    }
    require(area > 0.02f && area < 1.0f, "The shirt hem and sleeves must cover a plausible area");

    const auto calm = [](const character::Vec3&) { return character::Vec3{}; };
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -14}; };  // from her front
    for (int frame = 0; frame < 180; ++frame) {
        still.simulateSprings(1.0f / 60, calm);
        windy.simulateSprings(1.0f / 60, gale);
    }
    float stillZ = 0, windyZ = 0, widest = 0;
    for (const auto& spring : model->springs) {
        if (spring.name != "TopsUpperLeg") {
            continue;
        }
        const int head = spring.joints.front().node, tail = spring.joints.back().node;
        const auto a = still.world(tail).translation - still.world(head).translation;
        const auto b = windy.world(tail).translation - windy.world(head).translation;
        stillZ += still.world(tail).translation.z;
        windyZ += windy.world(tail).translation.z;
        const float c = character::dot(a, b) / (character::length(a) * character::length(b));
        widest = std::max(widest, std::acos(std::clamp(c, -1.0f, 1.0f)));
    }
    require(windyZ < stillZ - 0.01f, "The wind must blow the shirt hem downstream");
    require(widest < character::Rig::maxClothSwing_rad + 0.1f, "The hem must stay within its swing limit");
    character::Vec3 load;
    for (const auto& force : windy.airForces()) {
        load += force.force_N;
    }
    require(load.z < -0.05f, "The air must push her clothes and hair downstream");
}

// The air on a body's surface is read from the fluid around it, never from the obstacle's dead cells.
void airflowSampleOnABodyReadsTheAirAroundIt() {
    AirflowField field;
    field.nx = field.ny = field.nz = 7;
    field.cell_m = 0.1f;
    field.velocity_m_s.assign(343, {3, 0, 0});
    field.pressure_Pa.assign(343, 0);
    field.solid.assign(343, 0);
    for (int k = 2; k <= 4; ++k) {
        for (int j = 2; j <= 4; ++j) {
            for (int i = 2; i <= 4; ++i) {
                field.solid[std::size_t(i + 7 * (j + 7 * k))] = 1;
                field.velocity_m_s[std::size_t(i + 7 * (j + 7 * k))] = {0, 0, 0};
            }
        }
    }
    for (const AirflowField::Vec3 p : {AirflowField::Vec3{0.35f, 0.35f, 0.35f}, AirflowField::Vec3{0.3f, 0.4f, 0.33f}}) {
        require(std::abs(field.sampleVelocity(p)[0]) < 0.5f, "Plain sampling inside the body reads its dead cells");
        const auto air = field.sampleAirVelocity(p);
        require(std::abs(air[0] - 3) < 1e-4f && std::abs(air[1]) < 1e-6f && std::abs(air[2]) < 1e-6f,
                "Inside the body, the air sample must read the flow just outside it");
    }
    const auto edge = field.sampleAirVelocity({0.2f, 0.35f, 0.35f});
    require(std::abs(edge[0] - 3) < 1e-4f, "On the body's edge, only the fluid cells count");

    // A point on either leg is read just beside that leg's side of her body, not in her lee.
    const EngineerGirl girl({}, 0);
    for (const float side : {-1.0f, 1.0f}) {
        const auto out = girl.outsideAirflowObstacles({0.01f, side * 0.06f, 0.5f}, 0.1f);
        require(side * out[1] >= 0.2f && std::abs(out[2] - 0.5f) < 1e-5f,
                "A leg's wind sample must sit outside her body on that leg's side");
    }
}

// An avatar's own skirt, tagged the way VRoid exports it (a "Skirt" spring on J_Sec_*_Skirt bones), is told
// from her tags and swings as BET cloth panels: downstream, within the swing limit.
void avatarOwnSkirtRespondsToWind() {
    const std::string json = R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],
        "nodes":[{"name":"J_Bip_C_Hips","translation":[0,0.9,0],"children":[1,3]},
                 {"name":"J_Sec_L_Skirt_01","translation":[0.1,-0.05,0],"children":[2]},
                 {"name":"J_Sec_L_Skirt_02","translation":[0,-0.15,0]},{"name":"Body","mesh":0}],
        "meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
        "accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"}],
        "bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":36}],"buffers":[{"byteLength":36}],
        "extensions":{"VRM":{"meta":{"title":"Skirted"},"humanoid":{"humanBones":[{"bone":"hips","node":0}]},
            "secondaryAnimation":{"colliderGroups":[],"boneGroups":[{"comment":"Skirt","stiffiness":1,
                "gravityPower":0,"gravityDir":{"x":0,"y":-1,"z":0},"dragForce":0.4,"hitRadius":0.02,
                "bones":[1],"colliderGroups":[]}]}}}})";
    const auto model = loadSyntheticVrm(json, {0, 1.6f, 0, 0.05f, 1.6f, 0, 0, 1.65f, 0});
    character::Rig still(model), windy(model);
    require(model.springs.size() == 1 && still.springKind(0) == character::Rig::SpringKind::cloth
                && !still.clothPanels().empty(),
            "The avatar's own skirt must be told from her tags and loaded as cloth panels");
    const auto calm = [](const character::Vec3&) { return character::Vec3{}; };
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -14}; };  // from her front
    for (int frame = 0; frame < 180; ++frame) {
        still.simulateSprings(1.0f / 60, calm);
        windy.simulateSprings(1.0f / 60, gale);
    }
    const auto& joints = model.springs[0].joints;
    const int head = joints.front().node, tail = joints[1].node;
    const auto a = still.world(tail).translation - still.world(head).translation;
    const auto b = windy.world(tail).translation - windy.world(head).translation;
    const float swing = std::acos(std::clamp(character::dot(a, b) / (character::length(a) * character::length(b)), -1.0f, 1.0f));
    require(windy.world(tail).translation.z < still.world(tail).translation.z - 0.01f,
            "The wind must blow her skirt downstream");
    require(swing < character::Rig::maxClothSwing_rad + 0.05f, "Skirt spring motion must stay bounded");
    for (int frame = 0; frame < 90; ++frame) {
        windy.simulateSprings(1.0f / 60, [](const auto&) { return character::Vec3{0, 0, -35}; });
    }
    const auto c = windy.world(tail).translation - windy.world(head).translation;
    const float strongSwing = std::acos(std::clamp(character::dot(character::normalize(a), character::normalize(c)), -1.0f, 1.0f));
    require(strongSwing > 0.5f && strongSwing <= character::Rig::maxClothSwing_rad + 1e-4f,
            "Free spring panels should swing well beyond a ripple in a strong slipstream");
}

// The endpoint can be beyond the collider search radius on either side of the skin.
// A gust must not take a loose panel from one side to the other, even at 10 fps.
void windCannotBlowClothThroughThinSkin() {
    character::Model model;
    model.nodes.resize(1);
    model.joints.push_back({0, {}});
    model.materials.resize(2);
    model.materials[0].name = "Body_SKIN";
    model.materials[1].name = "Sleeve_CLOTH";
    for (const auto& p : std::array<character::Vec3, 6>{{
             {-0.3f, -0.3f, 0}, {0.3f, -0.3f, 0}, {0, 0.3f, 0},
             {-0.03f, -0.03f, 0.035f}, {0.03f, -0.03f, 0.035f}, {0, 0.03f, 0.035f}}}) {
        character::Vertex v;
        v.position = p;
        v.normal = {0, 0, 1};
        v.weights[0] = 1;
        model.vertices.push_back(v);
    }
    model.indices = {0, 1, 2, 3, 4, 5};
    model.primitives = {{0, 0, 3}, {1, 3, 3}};
    character::Rig rig(model);
    std::vector<character::Rig::SkinnedVertex> mesh;
    for (float speed : {35.0f, -35.0f, 0.0f}) {
        for (int step = 0; step < 10; ++step) {
            rig.simulateGarments(0.1f, [speed](const auto&) { return character::Vec3{0, 0, speed}; });
            rig.skin(mesh);
            for (int v = 3; v < 6; ++v) {
                require(mesh[v].position.z >= rig.clothMargin_m() - 1e-5f, "Cloth must never tunnel through skin");
            }
        }
        if (speed > 0) {
            require(mesh[3].position.z > 0.075f, "Free fabric must billow away from the body");
        } else if (speed < 0) {
            require(mesh[3].position.z < 0.006f, "Reversed wind must press the panel against the skin");
        } else {
            require(std::abs(mesh[3].position.z - 0.035f) < 1e-4f, "The panel must settle when the gust ends");
        }
    }
}

// Her shorts have no spring bones but should billow while their waistband remains fitted.
void characterGarmentsBillowWithoutClipping() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    character::Rig still(*model), windy(*model);
    require(windy.looseGarmentPointCount() > 100, "Her shorts and shirt must be loose garment fabric");
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -14}; };
    for (int frame = 0; frame < 60; ++frame) {
        windy.simulateGarments(1.0f / 60, gale);
    }
    std::vector<character::Rig::SkinnedVertex> rest, blown;
    still.skin(rest);
    windy.skin(blown);
    const auto moved = [&](const char* material) {
        float most = 0;
        for (const auto& primitive : model->primitives) {
            if (primitive.material < 0 || model->materials[primitive.material].name.find(material) == std::string::npos) {
                continue;
            }
            for (uint32_t k = primitive.firstIndex; k < primitive.firstIndex + primitive.indexCount; ++k) {
                const uint32_t v = model->indices[k];
                most = std::max(most, character::length(blown[v].position - rest[v].position));
            }
        }
        return most;
    };
    const float shorts = moved("Bottoms");
    require(shorts > 0.03f && shorts < 0.095f, "Loose shorts should billow several centimetres in the gale");
    require(moved("Tops") > 0.03f, "The shirt must respond even outside its spring-bone panels");
    require(moved("Shoes") < 1e-5f, "Her shoes must not flutter");
    require(windy.clothPenetration_m(blown) < 1e-4f, "Blown clothes must stay out of her body");
    require(still.clothPenetration_m(rest) < 1e-4f, "Her clothes must lie outside her skin at rest");

    for (int frame = 0; frame < 60; ++frame) {
        windy.simulateGarments(1.0f / 60, [](const auto&) { return character::Vec3{0, 0, -4}; });
    }
    windy.skin(blown);
    require(moved("Bottoms") < 0.4f * shorts, "Light air must not blow clothes as far as the gale");

    // Just one sleeve is inside the wake. A single whole-body wind reading would miss it.
    for (int frame = 0; frame < 60; ++frame) {
        windy.simulateGarments(1.0f / 60, [](const character::Vec3& at) {
            return character::Vec3{0, 0, at.x > 0.16f ? -24.0f : 0.0f};
        });
    }
    windy.skin(blown);
    float exposed = 0, sheltered = 0;
    for (std::size_t i = 0; i < rest.size(); ++i) {
        const float x = rest[i].position.x;
        if (std::abs(x) > 0.2f) {
            auto& shift = x > 0 ? exposed : sheltered;
            shift = std::max(shift, rest[i].position.z - blown[i].position.z);
        }
    }
    require(exposed > 0.025f && sheltered < 0.001f, "Only fabric in the local slipstream should billow");

    character::EngineerAnimator animator(windy);
    for (auto flow : {character::Vec3{0, 0, -30}, character::Vec3{32, 0, 3}, character::Vec3{0, 1.5f, 23}}) {
        for (int frame = 0; frame < 60; ++frame) {
            animator.update(1.0f / 60, [flow](const auto&) { return flow; });
            if (frame % 10 == 9) {
                windy.skin(blown);
                require(windy.clothPenetration_m(blown) < 1e-4f, "Changing gusts must not push fabric through the moving body");
            }
        }
    }

    // A leg crossed over the other and arms pressed to her sides would sink the skinned fabric into her.
    character::Rig posed(*model);
    posed.setRotation("leftUpperLeg", character::axisAngle({0, 0, 1}, -0.45f));
    posed.setRotation("rightUpperArm", character::axisAngle({0, 0, 1}, 1.5f));
    posed.setRotation("leftUpperArm", character::axisAngle({0, 0, 1}, -1.5f));
    posed.solve();
    std::vector<character::Rig::SkinnedVertex> skinned;
    posed.skin(skinned);
    require(posed.clothPenetration_m(skinned) < 1e-4f, "No pose may sink her clothes into her body");
}

void characterIdlesOnTheGroundAndBracesInTheWind() {
    const auto* model = engineerAvatar();
    if (!model) {
        return;
    }
    character::Rig calmRig(*model), windyRig(*model), breezyRig(*model);
    character::EngineerAnimator calm(calmRig), windy(windyRig), breezy(breezyRig);
    const auto still = [](const character::Vec3&) { return character::Vec3{}; };
    const auto gale = [](const character::Vec3&) { return character::Vec3{0, 0, -24}; };  // from her front
    const auto breeze = [](const character::Vec3&) { return character::Vec3{0, 0, -11}; };
    const float restFoot = calmRig.restWorld(model->bone("leftFoot")).translation.y;
    std::vector<character::Rig::SkinnedVertex> skinned;
    for (int frame = 0; frame < 240; ++frame) {
        calm.update(1.0f / 60, still);
        windy.update(1.0f / 60, gale);
        breezy.update(1.0f / 60, breeze);
        const float lowestFoot = std::min(calmRig.position("leftFoot").y, calmRig.position("rightFoot").y);
        require(std::abs(lowestFoot - restFoot) < 0.01f, "The idle animation must keep a foot on the ground");
        require(calmRig.position("leftHand").y < 1.05f && calmRig.position("rightHand").y < 1.05f,
                "Idle, her arms must hang down from the T-pose");
    }
    calmRig.skin(skinned);
    float lowestVertex = 1e9f;
    for (const auto& v : skinned) {
        lowestVertex = std::min(lowestVertex, v.position.y);
    }
    require(lowestVertex > -0.03f, "The idle pose must not sink through the deck");
    require(calm.brace() < 0.02f && windy.brace() > 0.9f, "The gale, and only the gale, must make her brace");
    require(breezy.brace() > 0.5f && breezy.reach() < 0.02f && windy.reach() > 0.9f,
            "She must lean into a stiff breeze but raise her hands only in the gale");
    require(windyRig.position("rightHand").y > windyRig.position("upperChest").y,
            "Braced, her right hand must hold her hair");
    if (model->bone("leftMiddleProximal") >= 0) {
        require(windyRig.position("leftMiddleProximal").y < windyRig.position("leftHand").y - 0.02f,
                "Holding her skirt down, her left fingers must point down along her thigh");
    }
    require(windyRig.position("head").z > calmRig.position("head").z + 0.02f, "Braced, she must lean into the wind");

    // The long hair streams downstream and loads the air.
    float calmTips = 0, windyTips = 0;
    int tips = 0;
    for (const auto& spring : model->springs) {
        if (spring.name == "Hair" && spring.joints.size() >= 6) {
            calmTips += calmRig.world(spring.joints.back().node).translation.z;
            windyTips += windyRig.world(spring.joints.back().node).translation.z;
            ++tips;
        }
    }
    require(tips > 0 && windyTips / float(tips) < calmTips / float(tips) - 0.04f, "The gale must blow her hair back");
    character::Vec3 load{};
    for (const auto& force : windyRig.airForces()) {
        load += force.force_N;
    }
    require(load.z < -0.05f, "The hair must drag on the air flowing past it");
}

void starterCranksOnlyAtCrankingSpeed() {
    // Magnetos off: the starter alone must settle at a slow cranking speed instead of spinning the engine up.
    auto engine = loadEngine("v8.xml");
    for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
        engine.setMagnetoEnabled(magneto, false);
    }
    const double noLoad_rpm = engine.getStarterParameters().noLoadSpeed_rpm;
    engine.setStarterEngaged(true);
    double peak_rpm = 0;
    for (double t = 0; t < 3; t += 1e-5) {
        engine.evolveState(1e-5);
        if (t > 1) {
            peak_rpm = std::max(peak_rpm, engine.getCranckshaftRPM());
        }
    }
    require(peak_rpm > 150 && peak_rpm < noLoad_rpm, "The starter must crank at a slow, magneto-sparking speed");

    // A running engine overruns the starter clutch: no torque, no braking.
    engine.setStarterEngaged(false);
    engine.getCrankshaft()->setSpeed_rad_s(2 * noLoad_rpm * std::numbers::pi / 30);
    engine.setStarterEngaged(true);
    near(engine.getStarterTorque_Nm(), 0, 0, "The overrunning clutch must free the starter above its speed");
    engine.getCrankshaft()->setSpeed_rad_s(0);
    near(engine.getStarterTorque_Nm(), engine.getStarterParameters().stallTorque_Nm, 1e-9,
         "At standstill the starter delivers its stall torque");
    engine.setStarterEngaged(false);
    near(engine.getStarterTorque_Nm(), 0, 0, "A released starter delivers no torque");
}

void electricalSystemPowersTheStarterAndCharges() {
    // A wire's resistance follows its routed length: a load at the end of a long thin wire sees less voltage.
    {
        ElectricalSystem<double> electrics({});
        const auto wired = [&](double length_m) {
            std::vector<ElectricDeviceLayout<double>> devices{{ElectricDeviceRole::battery, {0, 0, 0}, {0.1, 0.1, 0.1}},
                                                              {ElectricDeviceRole::instruments, {length_m, 0, 0}, {0.1, 0.1, 0.1}}};
            const std::vector<LayoutPoint<double>> path{{0, 0, 0}, {length_m, 0, 0}};
            const auto back = DevicePin::b;
            electrics.setLayout(devices, {{0, 1, path, 1e-6}, {0, 1, path, 1e-6, back, back}});
            electrics.step(1e-3, 0, false, 0);
            return electrics.getStatus().devices[1].voltage_V;
        };
        const double nearVoltage = wired(0.5);
        near(electrics.wireResistance_Ohm(0), 1.72e-8 * 0.5 / 1e-6, 1e-12, "A wire's resistance is rho L / A");
        const double farVoltage = wired(20);
        require(farVoltage < nearVoltage - 0.1, "A longer wire must drop more voltage");
        bool threw = false;
        try {
            electrics.setLayout({{ElectricDeviceRole::bus, {}, {}}}, {{0, 3, {}, 1e-6}});
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        require(threw, "A wire to a missing device must be rejected");
    }

    const auto run = [](auto& engine, double duration_s) {
        for (double t = 0; t < duration_s; t += 1e-5) {
            engine.evolveState(1e-5);
        }
    };
    const auto withoutSparks = [] {
        auto engine = loadEngine("v12.xml");
        for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
            engine.setMagnetoEnabled(magneto, false);
        }
        return engine;
    };

    // The battery drives the winding motor: a heavy current that sags the bus and drains the charge.
    auto engine = withoutSparks();
    const auto layout = engine.getEngineLayout();
    require(layout->electricDevices.size() == 9 && layout->wires.size() == 16,
            "The V12 must have supply and return conductors");
    run(engine, 0.01);
    const auto resting = engine.getElectricalStatus().value();
    require(resting.busVoltage_V > 24 && resting.busVoltage_V < 26, "The resting bus must sit at the battery's voltage");
    engine.setInertiaStarterSwitch(InertiaStarterSwitch::wind);
    run(engine, 0.3);
    const auto winding = engine.getElectricalStatus().value();
    require(winding.starterCurrent_A > 50 && winding.batteryCurrent_A > 50, "Winding must draw a heavy battery current");
    require(winding.busVoltage_V < resting.busVoltage_V - 1, "The starter's current must sag the bus");
    require(winding.batteryCharge < resting.batteryCharge, "Winding must drain the battery");
    const double batteryWound_rpm = engine.getInertiaStarterStatus()->flywheelSpeed_rpm;
    require(batteryWound_rpm > 100, "The battery must wind the flywheel");

    // Nothing switched on: the motor gets no voltage and the flywheel does not wind.
    auto dead = withoutSparks();
    dead.setBatteryMaster(false);
    dead.setInertiaStarterSwitch(InertiaStarterSwitch::wind);
    run(dead, 0.3);
    const auto unpowered = dead.getElectricalStatus().value();
    require(std::abs(unpowered.busVoltage_V) < 0.01 && dead.getInertiaStarterStatus()->flywheelSpeed_rpm < 1,
            "Without a battery or ground power the starter must not wind");
    require(std::none_of(unpowered.devices.begin(), unpowered.devices.end(), [](const auto& d) { return d.energised; }),
            "Nothing may be energised with every source off");
    require(dead.getEngineSceneState({0, 0}, {0, 0}).electrics->groundPowerCurrent_A == 0,
            "The disconnected cart cable must show no current");

    // The ground power cart alone holds the bus near its 28 V and winds faster than the battery.
    dead.setInertiaStarterSwitch(InertiaStarterSwitch::neutral);
    dead.setGroundPower(true);
    run(dead, 0.5);   // past the fuel boost pump's starting current
    require(dead.getElectricalStatus()->busVoltage_V > 27, "Ground power must hold the bus near 28 V");
    dead.setInertiaStarterSwitch(InertiaStarterSwitch::wind);
    run(dead, 0.3);
    require(dead.getInertiaStarterStatus()->flywheelSpeed_rpm > batteryWound_rpm,
            "Ground power's stiffer 28 V must wind the flywheel faster than the battery");
    const auto cartCurrent = dead.getElectricalStatus()->groundPowerCurrent_A;
    require(cartCurrent > 0.05 && dead.getEngineSceneState({0, 0}, {0, 0}).electrics->groundPowerCurrent_A == cartCurrent,
            "The cart cable visualization must receive the solved current while powering the starter");

    // The generator cuts in above its speed, charges the battery and loads the crankshaft.
    auto spinning = withoutSparks();
    spinning.getCrankshaft()->setSpeed_rad_s(2400 * std::numbers::pi / 30);
    run(spinning, 0.02);
    const auto charging = spinning.getElectricalStatus().value();
    require(charging.generatorOnline && charging.generatorCurrent_A > 5, "Above its speed the generator must cut in");
    require(charging.batteryCurrent_A < 0, "The generator must charge the battery");
    require(charging.generatorLoadTorque_Nm < 0, "The generator's load must brake the crankshaft");
    require(charging.generatorCurrent_A <= spinning.getElectricalParameters().generatorMaxCurrent_A + 1e-6,
            "The generator's current must be limited");
    spinning.setGeneratorField(false);
    run(spinning, 0.001);
    require(!spinning.getElectricalStatus()->generatorOnline, "Without its field the generator must drop off line");

    auto slow = withoutSparks();
    slow.getCrankshaft()->setSpeed_rad_s(400 * std::numbers::pi / 30);
    run(slow, 0.02);
    require(!slow.getElectricalStatus()->generatorOnline, "At low speed the cut-out must keep the generator off line");
}
void impellerPassagePumpsAgainstPressure() {
    const double volume = 0.005;
    const auto pipe = [&](double pressure_kPa) {
        PipeComponent<double> component(FuelComposition<double>::createEnvironmentAir(293, volume), 293, volume);
        component.setComposition(PipeFactory::createPremixedCharge(293.0, volume, pressure_kPa, 0.0));
        return component;
    };
    auto inlet = pipe(100);
    auto outlet = pipe(150);
    GasConnection<double> stage(inlet, outlet, 0.01, 0.9);
    stage.setImpeller(0.9, 0.72);
    require(stage.exchangeGas(1e-5) > 0, "A stopped impeller must let the higher pressure flow back");
    near(stage.getImpellerPower_W(), 0, 1e-12, "A stopped impeller does no work");
    inlet = pipe(100);
    outlet = pipe(150);
    stage.setImpellerTipSpeed_m_s(300);
    const double outletEnergy = outlet.getPressure_kPa();
    require(stage.exchangeGas(1e-5) < 0, "A fast impeller must pump against a higher pressure");
    require(stage.getImpellerPower_W() > 0, "The impeller must do work on the gas it pumps");
    require(outlet.getPressure_kPa() > outletEnergy, "The pumped gas must raise the delivery pressure");
}

void circuitNetworksRespectJunctionsAndOpenReturns() {
    const auto solved = solveCircuitNetwork<double>(6, {
        {0, 1, 2, 12}, {1, 2, 3, 0}, {2, 0, 3, 0}, {1, 0, 6, 0}, {2, 3, 1, 0}, {4, 5, 1, 7}
    });
    near(solved.flows[0], 2.4, 1e-12, "Source current must equal the sum of both load currents");
    near(solved.flows[1], 1.2, 1e-12, "Equal loop resistances split the current equally");
    near(solved.flows[2], solved.flows[1], 1e-12, "Current is conserved at an intermediate joint");
    near(solved.potentials[1] - solved.potentials[0], 7.2, 1e-12, "Loop drops balance the source EMF");
    near(solved.flows[4], 0, 0, "A dead end has potential but no through-current");
    near(solved.flows[5], 0, 0, "A floating isolated source does not leak current");
    near(solved.potentials[5] - solved.potentials[4], 7, 1e-12, "A floating source retains its terminal voltage");

    ElectricalSystem<double> electrics({});
    const std::vector<ElectricDeviceLayout<double>> devices{
        {ElectricDeviceRole::battery, {0, 0, 0}, {0.1, 0.1, 0.1}},
        {ElectricDeviceRole::instruments, {1, 0, 0}, {0.1, 0.1, 0.1}}
    };
    const WireLayout<double> supply{0, 1, {{0, 0, 0}, {1, 0, 0}}, 1e-6};
    auto returned = supply;
    returned.fromPin = returned.toPin = DevicePin::b;
    electrics.setLayout(devices, {supply, returned});
    electrics.step(0.01, 0, false, 0);
    const auto closed = electrics.getStatus();
    require(closed.wireCurrents_A[0] > 0, "Connecting both wires powers the instruments");
    near(closed.wireCurrents_A[0], -closed.wireCurrents_A[1], 1e-12, "The return carries the entire load current");
    electrics.setLayout(devices, {supply});
    electrics.step(0.01, 0, false, 0);
    const auto open = electrics.getStatus();
    near(open.wireCurrents_A[0], 0, 0, "Removing just the return opens the load");
    near(open.devices[1].voltage_V, 0, 1e-12, "An open return cannot supply voltage across the load");
}

void v12SuperchargerBoostsTheManifold() {
    auto params = drawing("v12.xml");
    params.throttleOpening = 1;
    params.crankSpeed_rad_s = 250;
    const auto run = [&](bool engaged, bool high, double* impellerRpm) {
        auto engine = params.assemble(params.design);
        require(engine.hasSupercharger(), "The V12 must have its supercharger");
        engine.setSuperchargerEngaged(engaged);
        engine.setSuperchargerHighGear(high);
        engine.setCrankingDrive(250, 1e5);
        double pressure = 0, power = 0;
        int samples = 0;
        for (int step = 0; step < 60'000; ++step) {
            engine.evolveState(1e-5);
            if (step >= 40'000) {
                const auto status = *engine.getSuperchargerStatus();
                pressure += status.deliveryPressure_kPa;
                power += status.gasPower_W;
                ++samples;
            }
        }
        const auto status = *engine.getSuperchargerStatus();
        if (impellerRpm) {
            *impellerRpm = status.impellerSpeed_rpm;
        }
        require(!engaged || (power > 0 && !status.slipping), "The engaged impellers must work the charge in step");
        return pressure / samples;
    };
    double low = 0, high = 0;
    const double plain = run(false, false, nullptr);
    const double boosted = run(true, false, &low);
    const double full = run(true, true, &high);
    require(plain < PipeFactory::ambientPressure_kPa<double>() * 1.05, "Disengaged, the stages must be plain passages");
    require(boosted > plain * 1.6, "The engaged supercharger must boost the manifold");
    require(full > boosted && high > low, "High gear must spin the impellers faster and boost more");
}

void crankingDriveTurnsTheEngineSlowly() {
    auto engine = loadEngine("v12.xml");
    const double target = 10 * std::numbers::pi / 30;
    engine.setCrankingDrive(target, 5000);
    for (int step = 0; step < 30'000; ++step) {
        engine.evolveState(1e-5);
    }
    near(engine.getCranckshaftSpeed_rad_s(), target, 0.02, "The cranking drive must hold its slow speed");
    require(engine.getCrankingDriveTorque_Nm() > 0, "Turning the engine over takes torque");
    engine.releaseCrankingDrive();
    for (int step = 0; step < 30'000; ++step) {
        engine.evolveState(1e-5);
    }
    require(engine.getCranckshaftSpeed_rad_s() < 0.5 * target, "Released, the engine must stop");
}

void spatialAudioTracksCamera() {
    spatial::Listener listener;
    listener.eye = {};
    spatial::Voice voice;
    const auto measure = [&](spatial::Point source) {
        voice.place(listener, source);
        std::array<double, 2> energy{};
        for (int i = 0; i < 12000; ++i) {
            const auto v = voice.process(float(.1 * std::sin(i * .49)));
            if (i < 7000) continue;
            energy[0] += v.left * v.left;
            energy[1] += v.right * v.right;
        }
        return energy;
    };
    const auto right = measure({2,0,0});
    listener.right = {-1,0,0};
    listener.forward = {0,-1,0};
    const auto left = measure({2,0,0});
    require(right[1] > 2 * right[0] && left[0] > 2 * left[1], "Turning around must exchange the near ear");
    const auto far = measure({12,0,0});
    require(far[0] < .1 * left[0], "Moving away must attenuate the source");
    const auto front = measure({0,-2,0}), back = measure({0,2,0}), high = measure({0,0,2});
    require(std::abs(front[0] - back[0]) > .01 && std::abs(high[0] - front[0]) > .01,
            "Front, rear and elevated sources need distinct responses");
}

void bladeMassLoadsOnlyTheOutputShaft() {
    auto engine = loadEngine("v8.xml");
    auto p = *engine.getPropellerParameters();
    // This regression compares the original aluminium planform against the
    // old wood and paddle variants, independent of the current V8 fitment.
    p.material = BladeMaterial::aluminium;
    p.bladeType = BladeType::standard;
    engine.reconfigurePropeller(p);
    const auto* shaft = engine.getDriveshaft();
    const auto* crank = engine.getCrankshaft();
    const auto* gear = engine.getTransmission();
    const double bare = crank->getMomentOfInertia_kgm2();
    const double effective = crank->getEffectiveMomentOfInertia_kgm2();
    const auto original = p.bladeMass();
    const double hub = shaft->getMomentOfInertia_kgm2() - original.polar_kgm2;
    require(original.mass_kg > 20 && original.mass_kg < 25 && hub > 0, "Blade and hub contributions must be separate");
    p.bladeCount *= 2;
    engine.reconfigurePropeller(p);
    near(shaft->getPropeller()->getBladeMass_kg(), 2 * original.mass_kg, 1e-8, "Each blade adds its own mass");
    near(shaft->getMomentOfInertia_kgm2(), hub + 2 * original.polar_kgm2, 1e-8, "Do not multiply the hub with the blades");
    near(gear->getMomentOfInertia_kgm2(), shaft->getMomentOfInertia_kgm2(), 1e-8, "Direct drive reflects all inertia");
    engine.setTransmissionGearRatio(2.5);
    p.material = BladeMaterial::wood;
    engine.reconfigurePropeller(p);
    near(shaft->getMomentOfInertia_kgm2(), hub + 2 * original.polar_kgm2 * 650 / 2700, 1e-8, "Material density loads the output");
    p.bladeType = BladeType::paddle;
    engine.reconfigurePropeller(p);
    require(p.bladeMass().polar_kgm2 > 2 * original.polar_kgm2 * 650 / 2700, "Broad tips must increase inertia");
    near(gear->getMomentOfInertia_kgm2(), shaft->getMomentOfInertia_kgm2() / 6.25, 1e-8, "Reflect inertia through reduction once");
    for (const auto type : {BladeType::standard, BladeType::paddle, BladeType::tapered, BladeType::wooden,
                            BladeType::navyB, BladeType::navyI, BladeType::navyD, BladeType::naca10, BladeType::marine}) {
        auto fit = p;
        fit.selectBlade(type);
        engine.reconfigurePropeller(fit);
        const auto blades = fit.bladeMass();
        require(blades.polar_kgm2 > 0 && std::isfinite(blades.polar_kgm2), "Finite blade inertia");
        near(shaft->getMomentOfInertia_kgm2(), hub + blades.polar_kgm2, 1e-8, "Each blade family loads the drive once");
        near(gear->getMomentOfInertia_kgm2(), (hub + blades.polar_kgm2)/6.25, 1e-8, "Reflect each blade family");
    }
    engine.reconfigurePropeller(p);
    require(crank->getMomentOfInertia_kgm2() == bare && crank->getEffectiveMomentOfInertia_kgm2() == effective,
            "Blades must not change the crankshaft or piston inertia");
    engine.setClutchEngaged(false);
    near(gear->getMomentOfInertia_kgm2(), 0, 1e-8, "An open clutch removes the reflected load");
    auto* unloaded = engine.getDriveshaft();
    unloaded->applyTorque_Nm(10);
    unloaded->updateConfiguration(.01);
    near(unloaded->getSpeed_rad_s(), .1 / shaft->getMomentOfInertia_kgm2(), 1e-8, "Free shaft must still carry the blades");
}

void v12GovernorAndEjectorPaths() {
    const auto params = drawing<float>("v12.xml");
    auto engine = params.assemble(params.design);
    const auto prop = engine.getPropellerParameters().value();
    require(prop.bladeCount == 4 && engine.getPropellerPitchStatus()->mode == PropellerPitchMode::constantSpeed,
            "The four-blade V12 hub must govern speed");
    engine.setTransmissionGearRatio(2.5f);
    near(engine.getPropellerGovernorEngineRPM(), 2850, .01, "Changing gears preserves commanded crank speed");
    engine.getCrankshaft()->setSpeed_rad_s(150.f);
    engine.evolveState(.00004f);
    const auto before = engine.getSimulatedTime_s();
    const auto rpm = engine.getCranckshaftRPM();
    auto revised = prop;
    revised.bladeCount = 5;
    revised.diameter_m = 3.048f;
    revised.pitchToDiameter += .05f;
    revised.spinner = SpinnerShape::tapered;
    engine.reconfigurePropeller(revised);
    require(before > 0 && engine.getSimulatedTime_s() == before && engine.getCranckshaftRPM() == rpm
            && engine.getPropellerParameters()->bladeCount == 5
            && engine.getPropellerPitchStatus()->mode == PropellerPitchMode::constantSpeed,
            "Live propeller edits must preserve elapsed time, RPM and governor mode");
    revised.variablePitch = false;
    engine.reconfigurePropeller(revised);
    require(engine.getPropellerPitchStatus()->mode == PropellerPitchMode::manual
            && engine.getPropellerPitchStatus()->pitchOffset_rad == 0, "Fixed blades must release the governor");
    Propeller<float> hub(prop);
    hub.setPitchMode(PropellerPitchMode::constantSpeed);
    hub.setGovernorSpeed_rad_s(125);
    hub.calculateLoads(140);
    hub.advance(.1f);
    require(hub.getPitchOffset_rad() > 0, "Overspeed must coarsen the blades");
    hub.calculateLoads(100);
    hub.advance(.1f);
    require(hub.getPitchOffset_rad() < 0, "Governor must be able to go finer than the V12 design angle");
    hub.advance(2.f);
    near(hub.getBladeAngle75_rad(), 0, 1e-6, "Underspeed must reach the absolute fine stop");
    hub.calculateLoads(200);
    hub.advance(2.f);
    near(hub.getBladeAngle75_rad(), 65 * std::numbers::pi / 180, 1e-6, "Governor must respect the coarse stop");
    auto flat = prop;
    flat.pitchToDiameter = 0;
    hub.reconfigure(flat);
    hub.setPitchOffset_rad(0);
    near(hub.getBladeAngle75_rad(), 0, 1e-6, "Zero design pitch must be valid");
    flat.pitchToDiameter = flat.pitchRatioAt75(flat.pitchControl.maximumAngle_rad);
    hub.reconfigure(flat);
    near(hub.getBladeAngle75_rad(), 65 * std::numbers::pi / 180, 1e-6, "Maximum design pitch must be valid");

    // Opposed bank fundamentals vanish in an equal-path sum. They must survive
    // at the off-axis listener, without inventing pulses in a steady flow.
    for (double rate : {10000., 25000., 50000.}) {
        EngineAudioSynthesis mix(dryAudioSettings());
        const auto sources = soundPositions(*engine.getEngineLayout(),
            {params.exhaustPipes[0], params.exhaustPipes[1]}, .85f);
        require(sources[0] != sources[1], "Each exhaust bank needs its own outlet position");
        mix.placeSources({.eye = {-2, -1.5f, 0}}, sources);
        std::vector<float> a(int(rate / 10), 1), b = a;
        const auto& steady = mix.synthesizeStereoSamples(a, 1 / rate, b);
        for (float v : steady) near(v, 0, 1e-6, "No delay priming transient");
        for (int i = 0; i < int(a.size()); ++i) {
            const float wave = float(std::sin(2 * std::numbers::pi * 142.5 * i / rate));
            a[i] += wave;
            b[i] -= wave;
        }
        const auto& signal = mix.synthesizeStereoSamples(a, 1 / rate, b);
        double energy = 0;
        for (float v : signal) energy += v * v;
        require(energy / signal.size() > .00005, "Do not cancel the V12 bank note");
    }
}

void blowerQuietAtLowLoad() {
    const auto rms = [](double speed, double work) {
        SuperchargerSound blower({}, 48000);
        blower.setOperatingPoint(speed, work, 0);
        double energy = 0;
        for (int i = 0; i < 24000; ++i) {
            const double v = blower.process();
            if (i >= 16000) energy += v * v;
        }
        return std::sqrt(energy / 8000);
    };
    const double loaded = rms(20000, 120000);
    require(loaded > .01 && loaded < .03 && rms(8000, 5000) < .05 * loaded,
            "Blower should be subdued at low RPM and audible under boost");
}

void superchargerSingsAtTheBladePassingFrequency() {
    constexpr double sampleRate_Hz = 44100;
    SuperchargerSound sound(SuperchargerSound::Settings{}, sampleRate_Hz);
    std::vector<double> samples(8192);
    for (auto& sample : samples) {
        sample = sound.process();
    }
    require(std::ranges::all_of(samples, [](double sample) { return sample == 0; }), "Stopped impellers are silent");
    sound.setOperatingPoint(18000, 100000, 0);
    for (int sample = 0; sample < 22050; ++sample) {
        sound.process();   // the smoothing settles
    }
    for (auto& sample : samples) {
        sample = sound.process();
    }
    const auto amplitude = [&](double frequency_Hz) {
        // Goertzel: the magnitude of one DFT bin
        const double coefficient = 2 * std::cos(2 * std::numbers::pi * frequency_Hz / sampleRate_Hz);
        double previous = 0, beforePrevious = 0;
        for (const double sample : samples) {
            const double value = sample + coefficient * previous - beforePrevious;
            beforePrevious = previous;
            previous = value;
        }
        return std::sqrt(previous * previous + beforePrevious * beforePrevious - coefficient * previous * beforePrevious);
    };
    const double bladePassing_Hz = sound.getBladePassingFrequency_Hz();
    near(bladePassing_Hz, 18000.0 / 60 * 16, 1.0, "16 vanes at 18000 rpm pass 4800 times a second");
    require(amplitude(bladePassing_Hz) > 5 * amplitude(0.83 * bladePassing_Hz),
            "The whine must stand out at the blade-passing frequency");
}

void electricPumpsLoadTheBusAndDimTheHangarLamp() {
    const auto run = [](auto& engine, double duration_s, auto&& probe) {
        for (double t = 0; t < duration_s; t += 1e-5) {
            engine.evolveState(1e-5);
            probe();
        }
    };
    const auto withoutSparks = [] {
        auto engine = loadEngine("v12.xml");
        for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
            engine.setMagnetoEnabled(magneto, false);
        }
        return engine;
    };
    const auto device = [](const auto& status, ElectricDeviceRole role) {
        return *std::find_if(status.devices.begin(), status.devices.end(),
                             [role](const auto& d) { return d.role == role; });
    };

    // On the ground power cart the hangar lamp shares the cart's cable with the engine: the pumps dim it.
    auto engine = withoutSparks();
    engine.setGroundPower(false);
    const auto cartIdle = engine.getElectricalStatus().value();
    const auto cartParameters = engine.getElectricalParameters();
    near(cartIdle.hangarLampCurrent_A, cartIdle.hangarLampVoltage_V * cartParameters.hangarLampPower_W /
         (cartParameters.groundPowerVoltage_V * cartParameters.groundPowerVoltage_V), 1e-10,
         "The lamp cable must carry the solved current at the cart voltage");
    near(cartIdle.radioCurrent_A, 0, 0, "The workshop radio must not draw any current by default");
    engine.setWorkshopRadio(true);
    const auto cartListening = engine.getElectricalStatus().value();
    require(cartListening.radioCurrent_A > 0 && cartListening.hangarLampVoltage_V < cartIdle.hangarLampVoltage_V,
            "Turning on the radio must load the cart and lower voltage at the lamp");
    WorkshopPower settings;
    settings.volume = 0;
    engine.setWorkshopPower(settings);
    const auto quiet = engine.getElectricalStatus().value();
    require(quiet.radioCurrent_A > 0 && quiet.radioCurrent_A < cartListening.radioCurrent_A,
            "Muted receiver still draws heater current");
    settings.lamp = false;
    settings.diode = 1.2f;
    settings.tap = .85f;
    engine.setWorkshopPower(settings);
    const auto dim = engine.getElectricalStatus().value();
    require(dim.hangarLampCurrent_A == 0 && dim.primary_A > 0 && dim.secondary_A == dim.radioCurrent_A &&
            dim.regulated_V < cartParameters.groundPowerVoltage_V, "Low transformer tap must cause regulator dropout");
    engine.setWorkshopPower({});
    near(cartListening.gridPower_W, 230.0 * cartListening.primary_A * 0.900316316, 1e-8,
         "Meter must show real line power rather than apparent power");
    require(cartListening.gridPower_W > quiet.gridPower_W && quiet.gridPower_W > dim.gridPower_W,
            "The grid meter must include the receiver and ceiling lamp");
    near(cartListening.radioVoltage_V, cartListening.hangarLampVoltage_V, 1e-10, "The radio shares the lamp's supply node");
    engine.setGroundPower(true);
    run(engine, 0.3, [] {});
    const auto idle = engine.getElectricalStatus().value();
    const double idleOil_kPa = engine.getLubricationState()->oilPressure_kPa;
    require(!device(idle, ElectricDeviceRole::primingPump).switchedOn, "The priming pump must start switched off");
    require(std::abs(device(idle, ElectricDeviceRole::primingPump).current_A) < 0.01, "A switched off pump draws nothing");
    engine.setElectricLoadSwitch(ElectricDeviceRole::primingPump, true);
    engine.setElectricLoadSwitch(ElectricDeviceRole::coolantPump, true);
    run(engine, 1.0, [] {});
    const auto pumping = engine.getElectricalStatus().value();
    const auto priming = device(pumping, ElectricDeviceRole::primingPump);
    require(priming.current_A < -5 && priming.motorSpeed > 0.8, "A switched on pump must spin up and draw current");
    require(engine.getLubricationState()->oilPressure_kPa > idleOil_kPa + 20,
            "The priming pump must raise the oil pressure of a standing engine");
    require(pumping.hangarLampLight < idle.hangarLampLight - 0.02, "The pumps' current must dim the hangar lamp");
    require(pumping.radioVoltage_V < idle.radioVoltage_V - 0.1,
            "Engine loads must also pull down the radio supply voltage");
    require(pumping.hangarLampCurrent_A < idle.hangarLampCurrent_A && pumping.radioCurrent_A < idle.radioCurrent_A,
            "Load-induced sag must lower the current shown on both workshop feeds");

    // The generator on line in parallel with the cart: the regulator hunts and the lamp flickers.
    auto running = withoutSparks();
    running.setGroundPower(true);
    running.setElectricLoadSwitch(ElectricDeviceRole::primingPump, true);
    running.setElectricLoadSwitch(ElectricDeviceRole::coolantPump, true);
    running.getCrankshaft()->setSpeed_rad_s(2400 * std::numbers::pi / 30);
    run(running, 0.2, [] {});
    double darkest = 1e9, brightest = 0;
    run(running, 0.3, [&] {
        running.getCrankshaft()->setSpeed_rad_s(2400 * std::numbers::pi / 30);
        const double light = running.getElectricalStatus()->hangarLampLight;
        darkest = std::min(darkest, light);
        brightest = std::max(brightest, light);
    });
    require(running.getElectricalStatus()->generatorOnline, "The generator must be on line");
    require(brightest - darkest > 0.02, "Generator and cart in parallel must make the hangar lamp flicker");
}
void pressurisedFluidsEscapeAndCanBeServiced() {
    auto engine = loadEngine<float>("v8.xml");
    engine.switchOffElectricalSystems();
    const auto run = [&](float kelvin, float speed) {
        engine.soakAtTemperature_K(kelvin);
        for (int i = 0; i < 250; ++i) {
            engine.getCrankshaft()->setSpeed_rad_s(speed);
            engine.evolveState(1e-5f);
        }
        return engine.fluidSoundState();
    };
    const auto normal = run(300, 180);
    require(normal[0].level() == 1 && normal[1].level() == 1, "Normal relief recirculates oil");
    const auto cold = run(275, 480);
    require(cold[0].rate() > 0 && cold[0].level() < 1 && cold[1].level() == 1,
            "Cold overspeed lifts the oil pump seal without losing coolant");
    const auto hot = run(408, 0);
    require(hot[0].rate() == 0 && hot[0].level() == cold[0].level(), "Resealing must not restore lost oil");
    require(hot[1].airborne_kg_s > 0 && hot[1].liquid_kg_s > 0 && hot[1].level() < 1,
            "Hot coolant vents through the cap even with a stopped pump");
    const auto hotter = run(420, 0);
    require(hotter[1].rate() > hot[1].rate() && hotter[1].airborne_kg_s / hotter[1].rate()
            > hot[1].airborne_kg_s / hot[1].rate(), "Superheat increases both discharge and steam share");
    for (const auto& fluid : hotter)
        near(fluid.remaining_kg + fluid.liquidLost_kg + fluid.airborneLost_kg, fluid.capacity_kg, 1e-10,
             "Expelled droplets and aerosol must balance the tank");
    const auto scene = engine.getEngineSceneState({0, 0}, {0, 0});
    require(scene.coolant->inventory.level() == hotter[1].level() &&
            scene.lubrication->inventory.level() == hotter[0].level(), "The scene must see the actual lost mass");
    engine.replenishFluids(true, false);
    require(engine.getLubricationState()->inventory.level() == 1 &&
            engine.getCoolantState()->inventory.level() == hotter[1].level(), "Oil service is independent");
    engine.replenishFluids(false, true);
    require(engine.getCoolantState()->inventory.level() == 1, "Coolant can be refilled");
    auto fresh = loadEngine<float>("v8.xml");
    for (const auto& fluid : fresh.fluidSoundState())
        require(fluid.level() == 1 && fluid.rate() == 0, "A fresh assembly starts full and quiet");

    engine.setAtmosphere(Atmosphere{});
    require(run(385, 0)[1].rate() == 0, "The V8 cap holds at 385 K at sea level");
    engine.setAtmosphere(Atmosphere::altitude(4500));
    require(run(385, 0)[1].rate() > 0, "Lower outside pressure must allow earlier venting");

    // Exhaust a small charge quickly, then drive the actual network dry and refilled.
    auto small = drawing<float>("v8.xml");
    small.coolant->coolantMass_kg = .0001f;
    auto dry = small.assemble(small.design);
    dry.setRadiatorOpening(1);
    dry.soakAtTemperature_K(420);
    for (int i = 0; i < 400; ++i) {
        dry.getCrankshaft()->setSpeed_rad_s(120);
        dry.evolveState(1e-5f);
    }
    require(dry.getCoolantState()->inventory.remaining_kg == 0 &&
            dry.getCoolantState()->radiatorFlow_m3_s == 0, "Empty jackets must lose coolant circulation");
    dry.soakAtTemperature_K(330);
    dry.replenishFluids(false, true);
    dry.evolveState(1e-5f);
    require(dry.getCoolantState()->radiatorFlow_m3_s > 0, "Refilling must restore circulation without reset");

    FluidInventory tiny(.01);
    tiny.discharge(1, 200000, 100000, 1000, .001, .2, 1);
    require(tiny.pickup() == 0 && tiny.remaining_kg == 0, "Discharge stops at an empty pickup");
    tiny.discharge(1, 200000, 100000, 1000, .001, .2, 1);
    require(tiny.rate() == 0, "A dry loop cannot keep emitting steam");
    WorkshopSound sound;
    sound.setLeaks(hot);
    double energy = 0;
    for (int i = 0; i < 4800; ++i) energy += std::abs(sound.process(1.0 / 48000));
    require(energy > 1, "Escaping coolant must be audible");
    sound.setLeaks(normal);
    for (int i = 0; i < 24000; ++i) sound.process(1.0 / 48000);
    require(sound.process(1.0 / 48000) == 0, "The hiss fades to silence after resealing");
}

void radiatorFlowRequiresADrivenCoolantPump() {
    auto engine = loadEngine("v8.xml");
    engine.switchOffElectricalSystems();
    engine.soakAtTemperature_K(380);
    engine.setRadiatorOpening(1);
    const auto radiatorFlow = [&] {
        return engine.getEngineSceneState({0, 0}, {0, 0}).coolant->flow_m3_s;
    };
    const auto step = [&](double crankSpeed) {
        engine.getCrankshaft()->setSpeed_rad_s(crankSpeed);
        engine.evolveState(1e-5);
    };
    step(0);
    near(radiatorFlow(), 0, 0, "Open radiator valves cannot circulate coolant when both pumps are stopped");
    const auto hasMovingCoolant = [&] {
        const auto scene = engine.getEngineSceneState({0, 0}, {0, 0});
        for (std::size_t i = 0; i < scene.liquidSpans.size(); ++i) {
            if (fluid_circuit::inCircuit(scene.layout->pipes[i].role, fluid_circuit::Circuit::coolant)
                && std::ranges::any_of(scene.liquidSpans[i], [](const auto& span) { return span.flow_m3_s != 0; })) {
                return true;
            }
        }
        return false;
    };
    require(!hasMovingCoolant(), "X-ray cannot show moving coolant with both pumps stopped");
    step(150);
    require(radiatorFlow() > 0, "The mechanical pump circulates coolant with the electrics off");
    require(hasMovingCoolant(), "X-ray receives signed flow on the driven coolant branches");
    engine.setElectricLoadSwitch(ElectricDeviceRole::coolantPump, true);
    step(0);
    near(radiatorFlow(), 0, 0, "An unpowered auxiliary pump cannot circulate coolant");
    engine.setBatteryMaster(true);
    for (int i = 0; i < 5000; ++i) {
        step(0);
    }
    require(radiatorFlow() > 0, "The powered auxiliary pump circulates coolant with the crank stopped");

    auto v12 = loadEngine("v12.xml");
    v12.switchOffElectricalSystems();
    const auto stepV12 = [&](double speed) {
        v12.getCrankshaft()->setSpeed_rad_s(speed);
        v12.evolveState(1e-5);
    };
    const auto checkCores = [&](bool flowing) {
        const auto scene = v12.getEngineSceneState({0, 0}, {0, 0});
        std::size_t coreCount = 0;
        double total = 0;
        for (std::size_t i = 0; i < scene.layout->vessels.size(); ++i) {
            if (scene.layout->vessels[i].role == VesselRole::radiator) {
                const double flow = scene.radiatorFlow_m3_s.at(i);
                if (flowing) {
                    require(flow > 0, "Each warm V12 radiator must flow from top to bottom with the pump driven");
                } else {
                    near(flow, 0, 0, "Neither V12 radiator can flow without both pump head and an open valve");
                }
                total += flow;
                ++coreCount;
            }
        }
        require(coreCount == 2, "Both V12 radiator cores report flow separately to X-ray");
        require(scene.radiatorValves && scene.radiatorValves->size() == coreCount,
                "Each V12 radiator inlet has a valve in X-ray");
        near(total, v12.getCoolantState()->radiatorFlow_m3_s, 1e-12, "The gauge reports the sum of both cores");
    };
    v12.soakAtTemperature_K(405);
    stepV12(150);
    checkCores(false);
    require(v12.getCoolantState()->boiling, "The V12 can boil without automatically opening the valves");
    v12.soakAtTemperature_K(300);
    v12.setRadiatorOpening(0.5);
    stepV12(150);
    const double partialFlow = v12.getCoolantState()->radiatorFlow_m3_s;
    require(partialFlow > 0, "Manual valves work even when the coolant is cold");
    v12.setRadiatorOpening(1);
    stepV12(150);
    require(v12.getCoolantState()->radiatorFlow_m3_s > partialFlow, "Opening the valves farther increases core flow");
    require(v12.getCoolantState()->radiatorHeat_W > 0, "Flow through both cores rejects heat to the air");
    checkCores(true);
    stepV12(0);
    checkCores(false);
}

void fuelSupplyFollowsItsPumpsFromAColdStart() {
    auto engine = loadEngine("v12.xml");
    engine.switchOffElectricalSystems();
    const auto electrics = engine.getElectricalStatus().value();
    require(!electrics.batteryMaster && !electrics.groundPower && !electrics.generatorField,
            "The cold start isolates all engine power sources");
    for (const auto& device : electrics.devices) {
        require(!device.switchable || !device.switchedOn, "The cold start switches off every electrical load");
    }
    for (std::size_t i = 0; i < engine.getMagnetoCount(); ++i) {
        require(!engine.getMagnetoEnabled(i), "The cold start switches off the magnetos");
    }

    const auto fuel = [&] { return engine.getEngineSceneState({0, 0}, {0, 0}).fuelSupply.value(); };
    const auto run = [&](double crankSpeed, double duration) {
        for (double t = 0; t < duration; t += 1e-5) {
            engine.getCrankshaft()->setSpeed_rad_s(crankSpeed);
            engine.evolveState(1e-5);
        }
    };
    const double fullTank = engine.getFuelTank_kg();
    const double mixture = engine.getMixture();
    engine.setMixture(0);
    run(150, 0.01);
    near(fuel().pumpedVolume_m3, 0, 0, "A driven pump cannot transfer fuel against the closed float needle");
    engine.setMixture(mixture);
    engine.setFuelPumpEnabled(false);
    run(150, 0.1);
    engine.setFuelPumpEnabled(true);
    run(0, 0.02);
    near(engine.getFuelTank_kg(), fullTank, 1e-12, "Without a driven pump the bowl cannot take fuel from the tank");

    engine.setElectricLoadSwitch(ElectricDeviceRole::fuelPump, true);
    run(0, 0.02);
    near(fuel().pumpedVolume_m3, 0, 1e-15, "A switched-on but unpowered boost pump cannot move fuel");
    engine.setBatteryMaster(true);
    run(0, 0.15);
    const auto boosted = fuel();
    require(boosted.pumpedVolume_m3 > 0, "The powered boost pump refills the bowl without crankshaft rotation");
    near(boosted.boostVolume_m3, boosted.pumpedVolume_m3, 1e-12, "Only the boost branch flows with a stopped crankshaft");
    near((fullTank - engine.getFuelTank_kg()) / 720.0, boosted.pumpedVolume_m3, 1e-12,
         "The X-ray reports actual fuel volume transferred out of the tank");

    engine.setBatteryMaster(false);
    engine.setElectricLoadSwitch(ElectricDeviceRole::fuelPump, false);
    run(150, 0.15);
    const auto running = fuel();
    require(running.pumpedVolume_m3 - running.boostVolume_m3 > 0,
            "The crank-driven branch supplies fuel independently of electrical power");

    const auto routes = fuelSupplyRoutes(*engine.getEngineLayout()).value();
    require(routes.boost && routes.mechanical.path_m.front() == routes.boost->path_m.front()
                && routes.mechanical.path_m.back() == routes.boost->path_m.back()
                && routes.mechanical.path_m.back() == routes.delivery.path_m.front(),
            "Both pump branches share tank and carburettor junctions");
    const auto smallEngine = loadEngine("two-stroke.xml");
    require(!fuelSupplyRoutes(*smallEngine.getEngineLayout()).value().boost,
            "The two-stroke has a mechanical feed without an electric boost branch");
}

void inertiaStarterWindsUpAndCranks() {
    // Magnetos off; a strong winding motor at its full voltage (no electrical system) so the flywheel is wound
    // up within a short test.
    auto doc = drawing("v8.xml");
    doc.electrical.reset();
    doc.layout.electricDevices.clear();
    doc.layout.wires.clear();
    auto engine = doc.assemble(doc.design);
    for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
        engine.setMagnetoEnabled(magneto, false);
    }
    auto parameters = engine.getInertiaStarterParameters();
    parameters.motorStallTorque_Nm = 60;
    engine.configureInertiaStarter(parameters);
    const auto run = [&](double duration_s, auto&& probe) {
        for (double t = 0; t < duration_s; t += 1e-5) {
            engine.evolveState(1e-5);
            probe();
        }
    };
    engine.setInertiaStarterSwitch(InertiaStarterSwitch::wind);
    run(0.5, [] {});
    const auto wound = engine.getInertiaStarterStatus().value();
    require(wound.phase == InertiaStarterPhase::winding && wound.flywheelSpeed_rpm > 8000,
            "Holding the switch down must wind the flywheel up");
    require(std::abs(engine.getCranckshaftRPM()) < 5, "Winding must not turn the crankshaft");

    // Released, the switch springs to neutral: the flywheel coasts and the crankshaft stays still.
    engine.setInertiaStarterSwitch(InertiaStarterSwitch::neutral);
    run(0.05, [] {});
    const auto coasting = engine.getInertiaStarterStatus().value();
    require(coasting.phase == InertiaStarterPhase::idle && coasting.flywheelSpeed_rpm > 0.95 * wound.flywheelSpeed_rpm
                && coasting.flywheelSpeed_rpm < wound.flywheelSpeed_rpm && coasting.clutchTorque_Nm == 0,
            "In neutral the flywheel must coast freely, disengaged");
    require(std::abs(engine.getCranckshaftRPM()) < 5, "A coasting flywheel must not turn the crankshaft");

    engine.setInertiaStarterSwitch(InertiaStarterSwitch::engage);
    const double capacity_Nm = parameters.clutchSlipTorque_Nm * parameters.clutchBreakawayFactor;
    double peakTorque_Nm = 0, peak_rpm = 0;
    bool slipped = false;
    run(1.0, [&] {
        const auto status = engine.getInertiaStarterStatus().value();
        peakTorque_Nm = std::max(peakTorque_Nm, status.clutchTorque_Nm);
        slipped = slipped || status.slipPower_W > 0;
        peak_rpm = std::max(peak_rpm, engine.getCranckshaftRPM());
    });
    const auto cranking = engine.getInertiaStarterStatus().value();
    require(cranking.phase == InertiaStarterPhase::meshed, "Holding the switch up must keep the jaw meshed");
    require(slipped && peakTorque_Nm <= capacity_Nm * (1 + 1e-9), "The slip clutch must limit the cranking torque");
    require(cranking.flywheelEnergy_J < wound.flywheelEnergy_J, "Cranking must draw on the flywheel's energy");
    require(peak_rpm > 50 && peak_rpm < wound.flywheelSpeed_rpm / parameters.reductionRatio * 1.3,
            "The jaw must crank the engine at about the flywheel speed over the reduction ratio");

    // A firing engine overruns the ramped jaw, which never brakes it; neutral then throws the jaw out.
    engine.getCrankshaft()->setSpeed_rad_s(1000 * std::numbers::pi / 30);
    run(0.01, [&] {
        require(engine.getInertiaStarterStatus()->clutchTorque_Nm == 0, "An overrunning engine must not be braked");
    });
    engine.setInertiaStarterSwitch(InertiaStarterSwitch::neutral);
    engine.evolveState(1e-5);
    require(engine.getInertiaStarterStatus()->phase == InertiaStarterPhase::idle,
            "Releasing the switch must throw the starter jaw out");
}

void oilAndCoolantCarryTheFrictionHeat() {
    // A float wall creeping towards its coolant changes by less than a float ulp per step; it must still move.
    FuelComposition<float> air;
    air.oxygenFraction = 0.22f;
    air.inertGasFraction = 0.78f;
    air.mass_kg = 0.001f;
    PipeComponent<float> jacketed(air, 300, 0.001f);
    jacketed.setWallThermalProperties(100, 1, 400);
    for (int step = 0; step < 100'000; ++step) {
        jacketed.evolve(1e-5f, 0);
    }
    near(jacketed.getWallTemperature_Kelvin(), 400 - 100 * std::exp(-0.01), 1e-3,
         "A float wall must relax towards its coolant even when each step is below float resolution");
    near(jacketed.takeExternalHeat_J(), -100 * (jacketed.getWallTemperature_Kelvin() - 300), 0.05,
         "The heat the wall takes from its coolant must be accounted for");
    near(jacketed.takeExternalHeat_J(), 0, 0, "Taking the external heat must reset it");

    // The V8 motored at a fixed speed, magnetos off, after soaking at a uniform temperature.
    const auto motor = [](double soak_K) {
        auto engine = loadEngine("v8.xml");
        engine.soakAtTemperature_K(soak_K);
        engine.setRadiatorOpening(soak_K >= 380 ? 1 : 0);
        for (std::size_t magneto = 0; magneto < engine.getMagnetoCount(); ++magneto) {
            engine.setMagnetoEnabled(magneto, false);
        }
        for (int step = 0; step < 30'000; ++step) {
            engine.getCrankshaft()->setSpeed_rad_s(150);
            engine.evolveState(1e-5);
        }
        return std::pair{*engine.getLubricationState(), *engine.getCoolantState()};
    };
    const auto [coldOil, coldCoolant] = motor(Constants::roomTemperature_Kelvin);
    const auto [warmOil, warmCoolant] = motor(360);
    require(coldOil.oilViscosity_Pas > 10 * warmOil.oilViscosity_Pas, "Warm oil must be much thinner than cold oil");
    require(coldOil.frictionPower_W > 1.5 * warmOil.frictionPower_W && warmOil.frictionPower_W > 0,
            "Thick cold oil must cost more friction than warm oil");
    require(warmOil.mainBearingTemperature_K > warmOil.oilTemperature_K + 0.01
                && warmOil.hottestRodBearingTemperature_K > warmOil.oilTemperature_K + 0.01,
            "Friction must heat the bearings above the oil that cools them");
    require(warmOil.oilTemperature_K > 360, "The heat the bearings shed must warm the oil");

    const auto [hotOil, hotCoolant] = motor(380);
    require(hotCoolant.radiatorHeat_W > 10 * std::max(coldCoolant.radiatorHeat_W, 1.0),
            "Opening the radiator valves must send coolant through the radiator");
}}

void engineLayoutMatchesTheCrankPhysics() {
    const auto check = [](auto engine, std::size_t outletCount, const char* name) {
        const std::string label = name;
        for (int step = 0; step < 2'000; ++step) {
            engine.getCrankshaft()->setSpeed_rad_s(150);
            engine.evolveState(1e-5);
        }
        const auto state = engine.getEngineSceneState({0, 0}, {0, 0});
        const auto& layout = *state.layout;
        require(layout.cylinders.size() == state.pistonDrop.size(), std::string(label + ": one layout cylinder per piston").c_str());
        const double theta = state.crankshaftAngle_rad;
        for (std::size_t i = 0; i < layout.cylinders.size(); ++i) {
            const auto& c = layout.cylinders[i];
            const double area_m2 = std::numbers::pi * c.bore_m * c.bore_m / 4;
            near(engine.getPipeComponent(c.chamberPipe).getVolume_m3(),
                 area_m2 * (c.clearanceHeight_m + c.stroke_m * state.pistonDrop[i]), 1e-9,
                 std::string(label + ": a layout cylinder must name its own combustion chamber").c_str());
            // The drawn piston follows the physics slider-crank, and its rod spans pin to crank pin.
            near(state.pistonDrop[i], (c.rodLength_m + c.crankRadius_m() - c.pistonPinDistance_m(theta)) / c.stroke_m, 1e-9,
                 std::string(label + ": the drawn piston must sit where the physics puts it").c_str());
            for (const double angle : {0.0, 0.7, 2.1, 4.0}) {
                const auto pin = c.crankPin(angle);
                const auto wrist = c.point(c.pistonPinDistance_m(angle));
                near(std::hypot(wrist[1] - pin[1], wrist[2] - pin[2]), c.rodLength_m, 1e-9,
                     std::string(label + ": the connecting rod must keep its length around the turn").c_str());
            }
            // The independently serialized angles are accurate to float precision.
            // Vee partners on one throw must share its crank pin.
            for (std::size_t j = 0; j < layout.cylinders.size(); ++j) {
                const auto& other = layout.cylinders[j];
                if (j == i || std::abs(other.bankAngle_rad - c.bankAngle_rad) < 1e-6
                    || std::abs(other.axialPosition_m - c.axialPosition_m) > 0.05) {
                    continue;
                }
                for (const double angle : {0.0, 1.3, 3.5}) {
                    near(c.crankPin(angle)[1], other.crankPin(angle)[1], 1e-7, std::string(label + ": vee partners share a crank pin").c_str());
                    near(c.crankPin(angle)[2], other.crankPin(angle)[2], 1e-7, std::string(label + ": vee partners share a crank pin").c_str());
                }
            }
        }
        std::size_t outlets = 0;
        for (const auto& route : layout.pipes) {
            outlets += route.outlet ? 1 : 0;
            require(route.path_m.size() >= 2, std::string(label + ": every route needs a path").c_str());
        }
        require(outlets == outletCount, std::string(label + ": the exhaust outlets drawn must match the engine's").c_str());
        if (layout.cylinders.size() > 1) {
            const auto manifold = std::ranges::find_if(layout.pipes, [](const auto& route) {
                return route.role == PipeRole::intake && !route.exterior;
            });
            require(manifold != layout.pipes.end(), "Aircraft intake must include a manifold");
            const auto& a = manifold->path_m.front();
            const auto& b = manifold->path_m.back();
            const auto onManifold = [&](const auto& p) {
                return p[0] >= a[0] && p[0] <= b[0] && p[1] == a[1] && p[2] == a[2];
            };
            for (const auto& route : layout.pipes) {
                if (route.exterior && route.pipeId == manifold->pipeId) {
                    require(onManifold(route.path_m.front()) || onManifold(route.path_m.back()),
                            "Intake runners and deliveries must reach the manifold centreline");
                }
            }
        }
        require(layout.starter && layout.starter->flywheelRadius_m > 0, std::string(label + ": the inertia starter must be placed").c_str());
    };
    check(loadEngine("v8.xml"), 2, "V8");
    check(loadEngine("v12.xml"), 12, "V12");
    check(loadEngine("two-stroke.xml"), 1, "two-stroke");
}

// Every oil and coolant pipe must end in a part, a tee or the block, and only heat exchangers on a loop cool.
void fluidCircuitsArePlumbedSoundly() {
    using fluid_circuit::Circuit;
    const auto describe = [](const fluid_circuit::Report& report) {
        std::string text;
        for (const auto& problem : report.problems) {
            text += "\n  " + problem;
        }
        return text;
    };
    const auto check = [&](auto engine, const char* name) {
        const std::string label = name;
        for (const Circuit circuit : {Circuit::oil, Circuit::coolant}) {
            const auto report = engine.getFluidCircuit(circuit);
            require(!report.empty(), (label + " must have oil and coolant plumbing").c_str());
            require(report.sound(), (label + "'s plumbing is unsound:" + describe(report)).c_str());
            require(report.engineOnLoop, (label + "'s fluid must flow through the block").c_str());
            for (std::size_t v = 0; v < report.vessels.size(); ++v) {
                require(report.vesselOnLoop[v], (label + ": every stock oil/coolant part must be on its loop").c_str());
            }
        }
        require(engine.isOilCoolerConnected(), (label + "'s oil cooler must be on the oil loop").c_str());
        const double area_m2 = engine.getRadiatorFaceArea_m2();
        require(area_m2 > 0.05, (label + "'s radiators must cool the coolant").c_str());

        const auto initialLayout = engine.getEngineLayout();
        const auto oilTopology = hydraulic_network::build(*initialLayout, engine.getFluidCircuit(Circuit::oil));
        hydraulic_network::Parameters<double> operating;
        const auto parked = hydraulic_network::solve(oilTopology, operating);
        for (const auto& segment : parked.segments) {
            near(segment.flow_m3_s, 0, 0, "A closed passive oil loop cannot circulate");
        }
        operating.pumpPressureRise_Pa = 300000;
        const auto running = hydraulic_network::solve(oilTopology, operating);
        require(running.engineFlow_m3_s > 0, "The pressure source must deliver oil through the engine");
        near(running.pumpFlow_m3_s, running.engineFlow_m3_s, 1e-12, "All the pumped oil must return from the engine");
        require(oilTopology.segments.size() > engine.getFluidCircuit(Circuit::oil).pipes.size(),
                "The galleries are split at the tee takeoffs");
        const auto coolantTopology = hydraulic_network::build(*initialLayout, engine.getFluidCircuit(Circuit::coolant));
        operating.exchangerResistanceMultiplier = std::nullopt;
        operating.coolantBypassResistancePerMetre_Pa_s_m4 = 6e6;
        const auto bypassed = hydraulic_network::solve(coolantTopology, operating);
        require(bypassed.engineFlow_m3_s > 0, "Closing the radiator valves lets coolant circulate internally");
        near(bypassed.exchangerFlow_m3_s, 0, 0, "No flow crosses closed radiator cores");
        near(bypassed.engineFlow_m3_s, bypassed.pumpFlow_m3_s, 1e-12,
             "The bypass must not route coolant around the cylinder jackets");

        // The actual X-ray snapshot at the manual crank speed uses only the routed cold loop.
        engine.switchOffElectricalSystems();
        engine.soakAtTemperature_K(293);
        engine.getCrankshaft()->setSpeed_rad_s(10 * std::numbers::pi / 30);
        engine.evolveState(1e-5);
        const auto coldScene = engine.getEngineSceneState({0, 0}, {0, 0});
        require(coldScene.oilGallery && !coldScene.oilGallery->empty(),
                "A plumbed oil circuit must expose internal gallery passages to the cutaway");
        for (const auto& port : oilTopology.enginePorts) {
            const auto& pipe = initialLayout->pipes[port.pipe];
            const auto index = port.end == 0 ? 0 : pipe.path_m.size() - 1;
            const auto& end = pipe.path_m[index];
            auto bore = pipe.diameterAt_m(index);
            for (const auto& other : oilTopology.enginePorts) {
                if (other.drain != port.drain) continue;
                const auto& route = initialLayout->pipes[other.pipe];
                const auto i = other.end == 0 ? 0 : route.path_m.size() - 1;
                if (route.path_m[i] == end) bore = std::max(bore, route.diameterAt_m(i));
            }
            require(std::ranges::any_of(*coldScene.oilGallery, [&](const auto& route) {
                const auto found = std::ranges::find(route.path_m, end);
                return found != route.path_m.end()
                    && route.diameterAt_m(std::size_t(found - route.path_m.begin())) == bore;
            }), "Every engine oil port must meet a gallery passage sized to the local bore");
        }
        for (const auto& tank : oilTopology.vessels) {
            if (tank.role != VesselRole::oilTank || tank.inlet != oilTopology.engineDrain) continue;
            require(std::ranges::any_of(*coldScene.oilGallery, [&](const auto& route) {
                return std::ranges::find(route.path_m, initialLayout->vessels[tank.vessel].centre_m) != route.path_m.end();
            }), "A shared wet sump must close the visible gallery loop");
        }
        require(coldScene.pipeFittings && std::ranges::any_of(*coldScene.pipeFittings, [&](const auto& fitting) {
                    return isCoolantPipe(fitting.route.role) && fitting.route.path_m.size() >= 3
                        && fitting.layoutPipe && *fitting.layoutPipe < coldScene.layout->pipes.size()
                        && isCoolantPipe(coldScene.layout->pipes[*fitting.layoutPipe].role);
                }), "Connected coolant pipes generate elbow fittings in the scene");
        const auto coolantReport = engine.getFluidCircuit(Circuit::coolant);
        for (std::size_t n = 0; n < coolantReport.pipes.size(); ++n) {
            const auto pipe = coolantReport.pipes[n];
            const auto role = coldScene.layout->pipes[pipe].role;
            const bool atRadiator = std::ranges::any_of(coolantReport.ports[n], [&](const auto& port) {
                return port.kind == fluid_circuit::Port::Kind::vessel
                    && coldScene.layout->vessels[port.index].role == VesselRole::radiator;
            });
            require(!coldScene.liquidSpans[pipe].empty(), "X-ray receives every coolant route");
            for (const auto& span : coldScene.liquidSpans[pipe]) {
                if (atRadiator) {
                    near(span.flow_m3_s, 0, 0, "Cold hand cranking cannot animate a blind radiator leg");
                } else if (role == PipeRole::coolantJacket || role == PipeRole::coolantBypass) {
                    require(span.flow_m3_s > 0, "Cold hand cranking circulates through the visible jackets and bypass");
                }
            }
        }

        auto missingJacket = *initialLayout;
        const auto jacket = std::ranges::find(missingJacket.pipes, PipeRole::coolantJacket, &PipeRoute<double>::role);
        require(jacket != missingJacket.pipes.end(), "The stock layout routes the water jacket explicitly");
        missingJacket.pipes.erase(jacket);
        require(!fluid_circuit::analyse(missingJacket, Circuit::coolant).sound(),
                "An end inside the casting does not substitute for a connected coolant jacket");

        // A pipe end left in mid-air is a leak: the layout is refused and nothing changes.
        auto leaking = *engine.getEngineLayout();
        const auto oil = engine.getFluidCircuit(Circuit::oil);
        leaking.pipes[oil.pipes.front()].path_m.back() = {0.0, 3.0, 3.0};
        require(!fluid_circuit::analyse(leaking, Circuit::oil).sound(), (label + ": a mid-air pipe end must be a leak").c_str());
        bool refused = false;
        try {
            engine.setLayout(leaking);
        } catch (const std::invalid_argument&) {
            refused = true;
        }
        require(refused, (label + ": setLayout must refuse a leaking circuit").c_str());
        require(engine.getEngineLayout()->pipes.size() == leaking.pipes.size()
                    && engine.getFluidCircuit(Circuit::oil).sound(),
                (label + ": a refused layout must leave the engine's plumbing untouched").c_str());

        // Leaving a radiator only one of its pipes (cutting the others, none teed into) makes it a dead end: it
        // stays in the layout but no longer cools.
        const auto base = *engine.getEngineLayout();
        const auto coolant = engine.getFluidCircuit(Circuit::coolant);
        const auto radiator = *std::ranges::find_if(coolant.vessels, [&](std::size_t v) {
            return base.vessels[v].role == VesselRole::radiator;
        });
        std::vector<std::size_t> radiatorPipes;
        for (std::size_t n = 0; n < coolant.pipes.size(); ++n) {
            const bool toRadiator = std::ranges::any_of(coolant.ports[n], [&](const fluid_circuit::Port& port) {
                return port.kind == fluid_circuit::Port::Kind::vessel && port.index == radiator;
            });
            const bool teed = std::ranges::any_of(coolant.ports, [&](const auto& other) {
                return std::ranges::any_of(other, [&](const fluid_circuit::Port& port) {
                    return port.kind == fluid_circuit::Port::Kind::pipe && port.index == coolant.pipes[n];
                });
            });
            if (toRadiator && !teed) {
                radiatorPipes.push_back(coolant.pipes[n]);
            }
        }
        std::optional<EngineLayout<double>> deadEnd;
        for (const std::size_t keep : radiatorPipes) {
            if (deadEnd) {
                break;
            }
            auto candidate = base;
            for (auto n = std::ptrdiff_t(base.pipes.size()) - 1; n >= 0; --n) {
                if (std::size_t(n) != keep && std::ranges::contains(radiatorPipes, std::size_t(n))) {
                    candidate.pipes.erase(candidate.pipes.begin() + n);
                }
            }
            const auto report = fluid_circuit::analyse(candidate, Circuit::coolant);
            if (report.sound() && !report.flowsThrough(radiator)) {
                deadEnd = std::move(candidate);
            }
        }
        require(deadEnd.has_value(), (label + ": a radiator left on one pipe must be a sound dead end").c_str());
        const auto& layout = *deadEnd;
        engine.setLayout(layout);
        require(engine.getRadiatorFaceArea_m2() < area_m2 - 1e-6,
                (label + ": a radiator off the loop must not cool the coolant").c_str());
        const auto after = engine.getEngineLayout();
        require(std::ranges::count(after->vessels, VesselRole::radiator, &VesselLayout<double>::role)
                    == std::ranges::count(layout.vessels, VesselRole::radiator, &VesselLayout<double>::role),
                (label + ": a bypassed radiator must stay in the layout").c_str());
        const auto editedReport = fluid_circuit::analyse(layout, Circuit::coolant);
        const auto editedTopology = hydraulic_network::build(layout, editedReport);
        operating.exchangerResistanceMultiplier = 1;
        operating.coolantBypassResistancePerMetre_Pa_s_m4 = std::nullopt;
        const auto hot = hydraulic_network::solve(coolantTopology, operating);
        for (const auto& segment : hot.segments) {
            if (initialLayout->pipes[segment.pipe].role == PipeRole::coolantBypass) {
                near(segment.flow_m3_s, 0, 0, "Fully open radiator valves close the routed bypass");
            } else {
                require(segment.flow_m3_s > 0, "All stock jacket and radiator lines flow once hot");
            }
        }
        const auto editedFlow = hydraulic_network::solve(editedTopology, operating);
        const auto core = std::ranges::find(editedFlow.vessels, radiator, &hydraulic_network::Solution<double>::Vessel::vessel);
        require(core != editedFlow.vessels.end(), "The disconnected core still has hydraulic ports");
        near(core->flow_m3_s, 0, 0, "A radiator dead end cannot carry flow when other branches circulate");
    };
    check(loadEngine("v12.xml"), "V12");
    check(loadEngine("v8.xml"), "V8");
    const auto twoStroke = loadEngine("two-stroke.xml");
    require(twoStroke.getFluidCircuit(Circuit::oil).empty() && twoStroke.getFluidCircuit(Circuit::coolant).empty(),
            "The air-cooled two-stroke has no oil or coolant circuit");
}

// The block's mass and moments follow from what the layout places on it.
void blockMassFollowsTheLayout() {
    const auto check = [](auto engine, double dryMass_kg, const char* name) {
        const std::string label = name;
        const auto mass = *engine.getBlockMassProperties();
        near(mass.mass_kg, dryMass_kg, 0.03 * dryMass_kg, (label + ": the stock layout must weigh the dry mass").c_str());
        for (const double inertia : mass.momentOfInertia_kgm2) {
            require(inertia > 0.003 * dryMass_kg && inertia < 0.5 * dryMass_kg,
                    (label + ": the moments must suit an engine of this size").c_str());
        }
        // Moving a heavy part outward raises the moments about the axes it moves away from.
        auto layout = *engine.getEngineLayout();
        const auto heaviest = std::ranges::max_element(layout.electricDevices, {}, [](const auto& device) {
            return device.halfSize_m[0] * device.halfSize_m[1] * device.halfSize_m[2];
        });
        require(heaviest != layout.electricDevices.end(), (label + " must have electric devices").c_str());
        heaviest->centre_m[1] += heaviest->centre_m[1] < 0 ? -0.4 : 0.4;
        for (auto& wire : layout.wires) {
            for (auto* end : {&wire.path_m.front(), &wire.path_m.back()}) {
                if (std::abs((*end)[0] - heaviest->centre_m[0]) < 1e-9 && std::abs((*end)[2] - heaviest->centre_m[2]) < 1e-9) {
                    (*end)[1] = heaviest->centre_m[1];
                }
            }
        }
        engine.setLayout(layout);
        const auto moved = *engine.getBlockMassProperties();
        near(moved.mass_kg, mass.mass_kg, 0.02 * mass.mass_kg, (label + ": moving a part keeps the mass").c_str());
        require(moved.momentOfInertia_kgm2[0] > 1.005 * mass.momentOfInertia_kgm2[0]
                    && moved.momentOfInertia_kgm2[2] > 1.005 * mass.momentOfInertia_kgm2[2]
                    && std::abs(moved.momentOfInertia_kgm2[1] / mass.momentOfInertia_kgm2[1] - 1) < 0.01,
                (label + ": a part moved sideways must raise only the roll and yaw moments: "
                 + std::to_string(mass.momentOfInertia_kgm2[0]) + "->" + std::to_string(moved.momentOfInertia_kgm2[0]) + ", "
                 + std::to_string(mass.momentOfInertia_kgm2[1]) + "->" + std::to_string(moved.momentOfInertia_kgm2[1]) + ", "
                 + std::to_string(mass.momentOfInertia_kgm2[2]) + "->" + std::to_string(moved.momentOfInertia_kgm2[2])).c_str());
        // A heavier casting makes a heavier block.
        layout.castingDensity_kg_m3 *= 1.5;
        engine.setLayout(layout);
        require(engine.getBlockMassProperties()->mass_kg > 1.1 * moved.mass_kg,
                (label + ": the castings' density must weigh in").c_str());
    };
    check(loadEngine("v12.xml"), 650, "V12");
    check(loadEngine("v8.xml"), 175, "V8");
    // The workshop single includes the inertia starter, its housing and the
    // electrical installation, unlike the old bare 4 kg bench engine.
    check(loadEngine("two-stroke.xml"), 4.68, "two-stroke");
}

// The shell grows round any interior part moved out of it, and the extra casting weighs in.
void shellGrowsRoundTheInterior() {
    const auto check = [](auto engine, const char* name) {
        const std::string label = name;
        auto layout = *engine.getEngineLayout();
        auto copy = layout;
        require(layout_design::encloseInterior(copy) == 0, (label + ": the stock shell must already enclose the interior").c_str());
        const auto cam = std::ranges::find(layout.shafts, ShaftRole::camshaft, &ShaftLayout<double>::role);
        require(cam != layout.shafts.end(), (label + " must have a camshaft").c_str());
        for (auto* end : {&cam->from_m, &cam->to_m}) {
            (*end)[2] += 0.12;
        }
        const auto moved = *cam;
        const auto before = *engine.getBlockMassProperties();
        engine.setLayout(layout);
        const auto grown = engine.getEngineLayout();
        require(grown->shell.size() > layout.shell.size(), (label + ": a raised camshaft must get a cover").c_str());
        bool covered = true;
        layout_design::shaftSamples<double>(moved, [&](const std::array<double, 3>& p) {
            covered = covered && shellContains(grown->shell, p, 1e-4);
        });
        require(covered, (label + ": the new cover must enclose the camshaft").c_str());
        require(engine.getBlockMassProperties()->mass_kg > before.mass_kg,
                (label + ": the new casting must weigh in").c_str());
    };
    check(loadEngine("v12.xml"), "V12");
    check(loadEngine("v8.xml"), "V8");
    auto twoStroke = *loadEngine("two-stroke.xml").getEngineLayout();
    require(layout_design::encloseInterior(twoStroke) == 0, "The two-stroke's shell must already enclose its interior");
}

// The editor picks parts by ray, finds them again after a rebuild and makes only reasonable changes, which the
// engine takes through setLayout or a rebuild from its document.
void engineEditorPicksAndAdjustsParts() {
    using namespace engine_editor;
    auto engine = loadEngine("v8.xml");
    const auto layout = *engine.getEngineLayout();
    // Every vessel can be picked by a ray shot at it from above.
    for (std::size_t i = 0; i < layout.vessels.size(); ++i) {
        const auto& centre = layout.vessels[i].centre_m;
        const auto hit = pick(layout, LayoutPoint<double>{centre[0], centre[1], centre[2] + 3}, {0.0, 0.0, -1.0});
        require(hit.has_value(), "A ray at a vessel must hit a part");
        const PartRef part = hit->part;
        const auto key = keyOf(layout, part);
        require(resolve(layout, key) == part, "A part's key must lead back to it");
    }
    // A cylinder is picked from inside its barrel, below the camshaft that covers its head.
    const auto& cylinder = layout.cylinders[2];
    const auto inside = cylinder.point(cylinder.headDistance_m() - 0.5 * cylinder.stroke_m);
    const auto axis = cylinder.axis();
    const auto cylinderHit = pick(layout, inside, {-axis[0], -axis[1], -axis[2]});
    require(cylinderHit && cylinderHit->part.kind == PartKind::cylinder,
            ("A ray down a cylinder's axis must pick a cylinder, not " +
             (cylinderHit ? partName(layout, cylinderHit->part) : std::string("nothing"))).c_str());
    require(partName(layout, cylinderHit->part).starts_with("CYLINDER "), "A cylinder is named by its number");

    // The radiator moves 3 cm down with its pipes still joined, and the block's balance follows it.
    const auto radiator = std::ranges::find(layout.vessels, VesselRole::radiator, &VesselLayout<double>::role);
    require(radiator != layout.vessels.end(), "The V8 must have a radiator");
    const PartRef radiatorPart{PartKind::vessel, std::size_t(radiator - layout.vessels.begin())};
    const auto radiatorKey = keyOf(layout, radiatorPart);
    auto moved = layout;
    apply(moved, LayoutEdit{radiatorKey, Adjustment::moveZ, -3});
    near(moved.vessels[radiatorPart.index].centre_m[2], radiator->centre_m[2] - 0.03, 1e-9,
         "The radiator must move 3 cm down");
    const double areaBefore = engine.getRadiatorFaceArea_m2();
    engine.setLayout(moved);
    near(engine.getRadiatorFaceArea_m2(), areaBefore, 1e-9, "The moved radiator must stay in the coolant loop");
    const auto afterMove = *engine.getEngineLayout();
    const auto found = resolve(afterMove, radiatorKey);
    require(found && std::abs(afterMove.vessels[found->index].centre_m[2] - (radiator->centre_m[2] - 0.03)) < 1e-9,
            "The radiator must be found again where it was moved to");
    // Growing it widens its face.
    auto grown = afterMove;
    apply(grown, LayoutEdit{radiatorKey, Adjustment::size, 2});
    engine.setLayout(grown);
    near(engine.getRadiatorFaceArea_m2(), areaBefore * 1.05 * 1.05 * 1.05 * 1.05, 1e-6,
         "A radiator grown two steps must have a 1.05^4 larger face");
    // Unreasonable changes are refused and leave the layout alone.
    auto far = grown;
    bool refused = false;
    try {
        apply(far, LayoutEdit{radiatorKey, Adjustment::moveY, 200});
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    require(refused, "A radiator moved 2 m aside must be refused");
    const std::size_t grownIndex = resolve(grown, radiatorKey)->index;
    require(far.vessels[grownIndex].centre_m == grown.vessels[grownIndex].centre_m,
            "A refused change must leave the layout alone");
    refused = false;
    try {
        apply(far, LayoutEdit{radiatorKey, Adjustment::turn, 1});
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    require(refused, "A radiator must stay square to the slipstream");
    // A thicker wire to the starter motor weighs more; the casting density scales the block's mass.
    const auto massBefore = engine.getBlockMassProperties()->mass_kg;
    auto wired = *engine.getEngineLayout();
    require(!wired.wires.empty(), "The V8 must have wiring");
    apply(wired, LayoutEdit{keyOf(wired, PartRef{PartKind::wire, 0}), Adjustment::crossSection, 3});
    near(wired.wires[0].crossSection_m2, engine.getEngineLayout()->wires[0].crossSection_m2 * 1.953125, 1e-12,
         "Three gauge steps must thicken the wire 1.25^3 times");
    apply(wired, LayoutEdit{{}, Adjustment::castingDensity, 5});
    engine.setLayout(wired);
    require(engine.getBlockMassProperties()->mass_kg > massBefore + 1,
            "A denser casting must make the block heavier");

    // A bigger bore rebuilds the engine with bigger cylinders, heavier pistons and a heavier block, and the
    // layout changes replay onto it.
    const auto doc = drawing("v8.xml");
    const auto reference = doc.design;
    auto design = reference;
    step(design, reference, DesignParameter::bore, 5);
    near(design.bore_m, reference.bore_m * 1.1, 1e-12, "Five bore steps must widen it by 10 %");
    near(design.pistonMass_kg, reference.pistonMass_kg * 1.331, 1e-9, "The piston must grow with the bore cubed");
    auto rebuilt = doc.assemble(design);
    auto rebuiltLayout = *rebuilt.getEngineLayout();
    near(rebuiltLayout.cylinders[0].bore_m, design.bore_m, 1e-12, "The rebuilt cylinders must have the new bore");
    std::vector<LayoutEdit> edits{{radiatorKey, Adjustment::moveZ, -3}};
    require(replay(rebuiltLayout, edits) == 0, "The radiator move must replay onto the rebuilt engine");
    rebuilt.setLayout(rebuiltLayout);
    require(rebuilt.getBlockMassProperties()->mass_kg > loadEngine("v8.xml").getBlockMassProperties()->mass_kg,
            "Bigger cylinders must make a heavier block");
    refused = false;
    try {
        step(design, reference, DesignParameter::bore, 20);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    require(refused, "A bore 50 % over the design must be refused");
    require(!drawing("two-stroke.xml").design.bankAngle_rad,
            "A single cylinder has no vee angle");
}

// The parts on the crank axis slide along it, the starter flywheel moves and swings round it and the generator
// carries its drive; every change keeps the drive train turning freely and the plumbing joined, or is refused.
void engineEditorPlacesTheDriveTrain() {
    using namespace engine_editor;
    const auto refused = [](EngineLayout<double> layout, const LayoutEdit& edit) {
        try {
            apply(layout, edit);
        } catch (const std::invalid_argument&) {
            return true;
        }
        return false;
    };
    const auto check = [&](auto engine, const std::string& name) {
        const auto layout = *engine.getEngineLayout();
        const auto say = [&](const std::string& what) { return name + ": " + what; };
        // Every bearing slides a step one way or the other with its oil feeds still joined.
        for (std::size_t i = 0; i < layout.bearings.size(); ++i) {
            const PartRef bearing{PartKind::bearing, i};
            const auto key = keyOf(layout, bearing);
            bool slid = false;
            for (const int steps : {1, -1}) {
                auto moved = layout;
                try {
                    apply(moved, LayoutEdit{key, Adjustment::moveX, steps});
                } catch (const std::invalid_argument&) {
                    continue;
                }
                near(moved.bearings[i].centre_m[0], layout.bearings[i].centre_m[0] + 0.002 * steps, 1e-12,
                     say("a bearing must slide 2 mm a step").c_str());
                engine.setLayout(moved);
                engine.setLayout(layout);
                slid = true;
                break;
            }
            require(slid, say(partName(layout, bearing) + " must slide a step").c_str());
        }
        const auto inner = keyOf(layout, PartRef{PartKind::bearing, 1});
        require(refused(layout, LayoutEdit{inner, Adjustment::moveX, 60})
                    && refused(layout, LayoutEdit{inner, Adjustment::moveX, -60}),
                say("a main bearing slid 12 cm must run into a throw").c_str());

        // The timing train slides as one, its cases and camshaft tails with it, but not into the rear main bearing
        // nor off the crankshaft's tail (on the V8 the starter's jaw closes it, so the train may only go forward).
        const auto gearKey = keyOf(layout, PartRef{PartKind::gear, 2});
        auto slid = layout;
        int way = -1;
        if (refused(layout, LayoutEdit{gearKey, Adjustment::moveX, way})) {
            way = 1;
        }
        apply(slid, LayoutEdit{gearKey, Adjustment::moveX, way});
        const double dx = 0.002 * way;
        for (std::size_t i = 0; i < layout.gears.size(); ++i) {
            near(slid.gears[i].centre_m[0], layout.gears[i].centre_m[0] + dx, 1e-12,
                 say("every timing gear must slide with the train").c_str());
        }
        for (std::size_t i = 0; i < layout.shell.size(); ++i) {
            if (layout.shell[i].mount == ShellMount::timingGears) {
                near(slid.shell[i].a_m[0], layout.shell[i].a_m[0] + dx, 1e-12,
                     say("the timing cases must slide with the train").c_str());
            }
        }
        for (std::size_t i = 0; i < layout.shafts.size(); ++i) {
            if (layout.shafts[i].role == ShaftRole::camshaft) {
                near(std::min(slid.shafts[i].from_m[0], slid.shafts[i].to_m[0]),
                     std::min(layout.shafts[i].from_m[0], layout.shafts[i].to_m[0]) + dx, 1e-12,
                     say("a camshaft's tail must follow its gear").c_str());
                const auto& shaft = layout.shafts[i];
                const auto& tail = shaft.from_m[0] < shaft.to_m[0] ? shaft.from_m : shaft.to_m;
                for (std::size_t n = 0; n < layout.pipes.size(); ++n) {
                    const auto& pipe = layout.pipes[n];
                    if (!isOilPipe(pipe.role)) continue;
                    for (auto end : {std::size_t(0), pipe.path_m.size() - 1}) {
                        if (pipe.path_m[end] == tail)
                            near(slid.pipes[n].path_m[end][0], tail[0] + dx, 1e-12,
                                 say("the camshaft oil feed must stay seated").c_str());
                    }
                }
            }
        }
        engine.setLayout(slid);
        engine.setLayout(layout);
        require(refused(layout, LayoutEdit{gearKey, Adjustment::moveX, 5}),
                say("the timing train must not slide into the rear main bearing").c_str());
        require(refused(layout, LayoutEdit{gearKey, Adjustment::moveX, -30}),
                say("the timing train must not slide off the crankshaft's tail").c_str());

        // The reduction gear slides with the shafts meeting it, but not into the crank.
        if (layout.reductionGear) {
            const auto key = keyOf(layout, PartRef{PartKind::reductionGear, 0});
            auto moved = layout;
            apply(moved, LayoutEdit{key, Adjustment::moveX, 2});
            const double x = layout.reductionGear->x_m + 0.004;
            near(moved.reductionGear->x_m, x, 1e-12, say("the reduction gear must slide 4 mm").c_str());
            for (const auto role : {ShaftRole::crankshaft, ShaftRole::propeller}) {
                require(std::ranges::any_of(moved.shafts, [&](const ShaftLayout<double>& shaft) {
                            return shaft.role == role
                                   && (std::abs(shaft.from_m[0] - x) < 1e-9 || std::abs(shaft.to_m[0] - x) < 1e-9);
                        }), say("the crankshaft and propeller shaft must still meet the reduction gear").c_str());
            }
            engine.setLayout(moved);
            engine.setLayout(layout);
            require(refused(layout, LayoutEdit{key, Adjustment::moveX, -200}),
                    say("the reduction gear must not slide into the crank").c_str());
        }

        // The starter flywheel swings round the crank axis; its housing is rebuilt round it and its motor follows.
        const auto starterKey = keyOf(layout, PartRef{PartKind::starter, 0});
        auto starter = layout;
        if (std::hypot(layout.starter->flywheelCentre_m[1], layout.starter->flywheelCentre_m[2]) < 1e-6) {
            require(refused(layout, LayoutEdit{starterKey, Adjustment::moveX, 3}),
                    say("a flywheel moved into the crankshaft's tail must be refused").c_str());
            apply(starter, LayoutEdit{starterKey, Adjustment::moveZ, -2});
        }
        const auto before = starter;
        apply(starter, LayoutEdit{starterKey, Adjustment::turn, 1});
        const auto& from = before.starter->flywheelCentre_m;
        const auto& to = starter.starter->flywheelCentre_m;
        near(std::hypot(to[1], to[2]), std::hypot(from[1], from[2]), 1e-12,
             say("a swung flywheel must keep its distance from the crank axis").c_str());
        const auto swing = [](const auto& a, const auto& b) {
            return std::abs(std::remainder(std::atan2(b[1], b[2]) - std::atan2(a[1], a[2]), 2 * std::numbers::pi));
        };
        near(swing(from, to), std::numbers::pi / 12, 1e-9, say("a swing step must be 15 degrees").c_str());
        require(std::ranges::any_of(starter.shell, [&](const ShellPart<double>& casting) {
                    return casting.mount == ShellMount::starter && casting.contains(to);
                }), say("the starter's drum must be rebuilt round the swung flywheel").c_str());
        const auto starterCastings = [](const EngineLayout<double>& l) {
            return std::ranges::count(l.shell, ShellMount::starter, &ShellPart<double>::mount);
        };
        require(starterCastings(starter) == starterCastings(before), say("the starter's old drum must go").c_str());
        const auto motor = std::ranges::find(starter.electricDevices, ElectricDeviceRole::starterMotor,
                                             &ElectricDeviceLayout<double>::role);
        if (motor != starter.electricDevices.end()) {
            const std::size_t m = std::size_t(motor - starter.electricDevices.begin());
            near(swing(before.electricDevices[m].centre_m, motor->centre_m), std::numbers::pi / 12, 1e-9,
                 say("the winding motor must swing with its flywheel").c_str());
            require(adjustments(starter, PartRef{PartKind::electricDevice, m}).empty(),
                    say("the winding motor moves only with its flywheel").c_str());
        }
        engine.setLayout(starter);
        engine.setLayout(layout);
        require(refused(layout, LayoutEdit{starterKey, Adjustment::moveY, 100}),
                say("a flywheel moved 1 m aside must be refused").c_str());

        // The generator carries its drive shaft and pad; it may not turn off its drive or leave the castings.
        const auto generator = std::ranges::find(layout.electricDevices, ElectricDeviceRole::generator,
                                                 &ElectricDeviceLayout<double>::role);
        require(generator != layout.electricDevices.end(), say("the engine must have a generator").c_str());
        const PartRef generatorPart{PartKind::electricDevice, std::size_t(generator - layout.electricDevices.begin())};
        const auto generatorKey = keyOf(layout, generatorPart);
        require(std::ranges::count(adjustments(layout, generatorPart), Adjustment::turn) == 0,
                say("a generator must not turn off its drive").c_str());
        const auto drive = std::ranges::find(layout.shafts, ShaftRole::accessory, &ShaftLayout<double>::role);
        require(drive != layout.shafts.end(), say("the generator must have a drive shaft").c_str());
        const std::size_t d = std::size_t(drive - layout.shafts.begin());
        auto lowered = layout;
        apply(lowered, LayoutEdit{generatorKey, Adjustment::moveZ, -1});
        near(lowered.shafts[d].from_m[2], drive->from_m[2] - 0.01, 1e-12, say("the drive must follow its generator").c_str());
        near(lowered.shafts[d].to_m[2], drive->to_m[2] - 0.01, 1e-12, say("the drive must follow its generator").c_str());
        for (std::size_t i = 0; i < layout.shell.size(); ++i) {
            if (layout.shell[i].mount == ShellMount::generatorDrive) {
                near(lowered.shell[i].a_m[2], layout.shell[i].a_m[2] - 0.01, 1e-12,
                     say("the drive pad must follow its generator").c_str());
            }
        }
        engine.setLayout(lowered);
        engine.setLayout(layout);
        auto rearward = layout;
        apply(rearward, LayoutEdit{generatorKey, Adjustment::moveX, -1});
        near(std::max(rearward.shafts[d].from_m[0], rearward.shafts[d].to_m[0]),
             std::max(drive->from_m[0], drive->to_m[0]), 1e-12, say("the drive pad must stay put").c_str());
        near(std::min(rearward.shafts[d].from_m[0], rearward.shafts[d].to_m[0]),
             std::min(drive->from_m[0], drive->to_m[0]) - 0.01, 1e-12,
             say("the drive shaft must stretch to its generator").c_str());
        const int outward = generator->centre_m[1] < 0 ? -1 : 1;
        require(refused(layout, LayoutEdit{generatorKey, Adjustment::moveY, 20 * outward}),
                say("a generator moved 20 cm out must leave its drive pad off the castings").c_str());
    };
    check(loadEngine("v8.xml"), "V8");
    check(loadEngine("v12.xml"), "V12");
}

// The engine shell must hide every part drawn only in X-ray mode, wherever the crank stands.
void engineShellEnclosesTheMovingParts() {
    const auto check = [](auto engine, double spinnerStart_m, const char* name) {
        const auto layout = engine.getEngineLayout();
        const std::string label = name;
        require(!layout->shell.empty() && !shellContains(layout->shell, std::array<double, 3>{0, 0, 3.0}),
                std::string(label + ": the engine needs a shell, and only round the engine").c_str());
        std::string missing;
        int misses = 0;
        const auto inside = [&](std::array<double, 3> p, const char* part) {
            // A generator's housing encloses its drive shaft like the shell does.
            const bool inDevice = std::any_of(layout->electricDevices.begin(), layout->electricDevices.end(), [&](const auto& d) {
                return std::abs(p[0] - d.centre_m[0]) <= d.halfSize_m[0] + 1e-4 && std::abs(p[1] - d.centre_m[1]) <= d.halfSize_m[1] + 1e-4
                       && std::abs(p[2] - d.centre_m[2]) <= d.halfSize_m[2] + 1e-4;
            });
            if (p[0] > spinnerStart_m || inDevice || shellContains(layout->shell, p, 1e-4)) {
                return;
            }
            if (++misses <= 12) {
                missing += std::string(" ") + part + "(" + std::to_string(p[0]) + "," + std::to_string(p[1]) + ","
                           + std::to_string(p[2]) + ")";
            }
        };
        const auto around = [&](std::array<double, 3> centre, double radius, const char* part, bool alongX = true,
                                std::array<double, 3> axis = {1, 0, 0}) {
            for (int k = 0; k < 8; ++k) {
                const double a = 2 * std::numbers::pi * k / 8;
                std::array<double, 3> p = centre;
                if (alongX) {
                    p[1] += radius * std::sin(a);
                    p[2] += radius * std::cos(a);
                } else {
                    // Across a cylinder axis (0, ay, az): along x and along the outward direction.
                    p[0] += radius * std::sin(a);
                    p[1] += radius * std::cos(a) * axis[2];
                    p[2] -= radius * std::cos(a) * axis[1];
                }
                inside(p, part);
            }
        };
        for (const auto& c : layout->cylinders) {
            const double bore = c.bore_m;
            const auto axis = c.axis();
            for (int step = 0; step < 12; ++step) {
                const double theta = 2 * std::numbers::pi * step / 12;
                const auto pin = c.crankPin(theta);
                around(pin, 0.27 * bore, "big end");
                for (const double side : {-1.0, 1.0}) {
                    around({pin[0] + side * 0.2 * bore, pin[1], pin[2]}, 0.23 * bore, "crank pin");
                }
                const double angle = std::atan2(pin[1], pin[2]);
                const double r = c.crankRadius_m();
                for (const double across : {-0.48 * bore, 0.48 * bore}) {
                    inside({pin[0], -0.93 * r * std::sin(angle) + across * std::cos(angle),
                            -0.93 * r * std::cos(angle) - across * std::sin(angle)}, "counterweight");
                }
                const double wrist = c.pistonPinDistance_m(theta);
                const auto wristPoint = c.point(wrist);
                inside({pin[0], 0.5 * (pin[1] + wristPoint[1]), 0.5 * (pin[2] + wristPoint[2])}, "rod");
                around(c.point(wrist + c.crownHeight_m()), 0.49 * bore, "piston crown", false, axis);
                around(c.point(wrist + c.crownHeight_m() - c.skirtLength_m()), 0.49 * bore, "piston skirt", false, axis);
            }
            around(c.point(c.headDistance_m()), 0.503 * bore, "liner top", false, axis);
        }
        for (const auto& shaft : layout->shafts) {
            const double reach = shaft.role == ShaftRole::camshaft ? 2.2 * shaft.radius_m : shaft.radius_m;
            if (shaft.role == ShaftRole::camshaft) {
                for (int k = 0; k <= 4; ++k) {
                    const double t = k / 4.0;
                    std::array<double, 3> p;
                    for (int j = 0; j < 3; ++j) {
                        p[j] = shaft.from_m[j] + t * (shaft.to_m[j] - shaft.from_m[j]);
                    }
                    around(p, reach, "camshaft");
                }
            } else {
                for (int k = 0; k <= 4; ++k) {
                    const double t = k / 4.0;
                    around({shaft.from_m[0] + t * (shaft.to_m[0] - shaft.from_m[0]), shaft.from_m[1], shaft.from_m[2]},
                           reach, "shaft");
                }
            }
        }
        for (const auto& bearing : layout->bearings) {
            for (const double side : {-0.5, 0.5}) {
                around({bearing.centre_m[0] + side * bearing.length_m, bearing.centre_m[1], bearing.centre_m[2]},
                       1.18 * bearing.radius_m, "bearing");
            }
        }
        if (const auto& gear = layout->reductionGear) {
            for (const double side : {-0.5, 0.5}) {
                around({gear->x_m + side * gear->width_m, 0, 0}, 1.12 * gear->ringRadius_m, "reduction gear");
            }
        }
        for (const auto& gear : layout->gears) {
            const double tip = gear.radius_m * (1 + 2.0 / gear.teeth);
            for (const double side : {-0.5, 0.5}) {
                around({gear.centre_m[0] + side * gear.width_m, gear.centre_m[1], gear.centre_m[2]}, tip, "timing gear");
            }
        }
        if (const auto& starter = layout->starter) {            const auto& c = starter->flywheelCentre_m;
            for (const double side : {-0.5, 0.5}) {
                around({c[0] + side * starter->flywheelWidth_m, c[1], c[2]}, starter->flywheelRadius_m, "starter flywheel");
            }
            around(starter->jaw_m, 0.01, "starter jaw");
        }
        for (const auto& route : layout->pipes) {
            if (!isGasPipe(route.role) || route.exterior) {
                continue;
            }
            for (std::size_t i = 0; i < route.path_m.size(); ++i) {
                around(route.path_m[i], 0.5 * route.diameterAt_m(i), "inner gas pipe");
            }
        }
        require(misses == 0, std::string(label + ": " + std::to_string(misses) + " points outside the shell:" + missing).c_str());
    };
    for (const char* file : {"v8.xml", "v12.xml", "two-stroke.xml"}) {
        const auto d = drawing(file);
        const auto back = d.hubX_m - .5 * d.propeller.diameter_m * d.propeller.hubGeometry().rear;
        check(d.assemble(d.design), back, file);
    }
}

// The drawn valve train follows the physics: every valve lifts as its ValveConnection does through the whole
// cycle, and the timing gears mesh from the crankshaft up to each camshaft at its speed ratio, behind the bores.
void valveTrainAndTimingGearsFollowTheCrank() {
    const auto check = [](auto engine, const char* name) {
        const std::string label = name;
        const auto fail = [&](const char* what) { return std::string(label + ": " + what); };
        bool opened = false;
        for (int step = 0; step < 4'000; ++step) {
            engine.getCrankshaft()->setSpeed_rad_s(400);
            engine.evolveState(1e-5);
            if (step % 250 != 0) {
                continue;
            }
            const auto state = engine.getEngineSceneState({0, 0}, {0, 0});
            const auto& valves = state.layout->valves;
            require(!valves.empty() && state.valveLift_m.size() == valves.size(), fail("every valve must be laid out").c_str());
            for (std::size_t v = 0; v < valves.size(); ++v) {
                near(valves[v].lift_m(state.crankCycleAngle_rad), state.valveLift_m[v], 1e-9,
                     fail("a drawn valve must lift as the physics has it").c_str());
                opened = opened || state.valveLift_m[v] > 0.5 * valves[v].maxLift_m;
            }
        }
        require(opened, fail("the valves must open during the run").c_str());
        const auto layout = engine.getEngineLayout();
        for (std::size_t c = 0; c < layout->cylinders.size(); ++c) {
            const auto count = [&](bool exhaust) {
                return std::count_if(layout->valves.begin(), layout->valves.end(),
                                     [&](const auto& v) { return v.cylinder == c && v.exhaust == exhaust; });
            };
            require(count(false) >= 1 && count(true) >= 1, fail("every cylinder needs an intake and an exhaust valve").c_str());
        }
        const auto& gears = layout->gears;
        require(gears.size() >= 5 && gears[0].speedRatio == 1 && std::hypot(gears[0].centre_m[1], gears[0].centre_m[2]) < 1e-12,
                fail("the timing train starts at a crank gear on the crankshaft").c_str());
        std::size_t cams = 0;
        for (const auto& shaft : layout->shafts) {
            if (shaft.role != ShaftRole::camshaft) {
                continue;
            }
            ++cams;
            const auto drive = std::find_if(gears.begin(), gears.end(), [&](const auto& g) {
                return std::abs(g.centre_m[1] - shaft.from_m[1]) < 1e-9 && std::abs(g.centre_m[2] - shaft.from_m[2]) < 1e-9;
            });
            require(drive != gears.end(), fail("every camshaft needs its gear").c_str());
            near(drive->speedRatio, shaft.speedRatio, 1e-12, fail("the cam gear turns the camshaft at its ratio").c_str());
            require(std::min(shaft.from_m[0], shaft.to_m[0]) <= drive->centre_m[0] - 0.5 * drive->width_m,
                    fail("the camshaft must reach through its gear").c_str());
        }
        require(gears.size() == 1 + 4 * cams, fail("three idlers and a cam gear per camshaft").c_str());
        for (std::size_t chain = 0; chain < cams; ++chain) {
            const auto* previous = &gears[0];
            for (std::size_t k = 0; k < 4; ++k) {
                const auto& gear = gears[1 + 4 * chain + k];
                near(std::hypot(gear.centre_m[1] - previous->centre_m[1], gear.centre_m[2] - previous->centre_m[2]),
                     gear.radius_m + previous->radius_m, 1e-7, fail("meshing gears touch at their pitch circles").c_str());
                near(gear.speedRatio, -previous->speedRatio * previous->radius_m / gear.radius_m, 1e-6,
                     fail("each mesh reverses the turn at the radius ratio").c_str());
                previous = &gear;
            }
        }
        for (const auto& gear : gears) {
            for (const auto& c : layout->cylinders) {
                require(gear.centre_m[0] + 0.5 * gear.width_m < c.axialPosition_m - 0.5 * c.bore_m,
                        fail("the timing gears stand behind the bores").c_str());
            }
        }
    };
    check(loadEngine("v8.xml"), "V8");
    check(loadEngine("v12.xml"), "V12");
}

void hangarLampSwingsInTheDraughtAndSettles() {
    // Its mean lean over the last ten seconds in a steady draught.
    const auto lean = [](const std::function<hangar::Vec3(hangar::Vec3)>& air, hangar::Lamp& lamp) {
        lamp.reset({0, 0, 8}, 3);
        float sum = 0;
        for (int i = 0; i < 12000; ++i) {
            lamp.step(0.005f, air);
            if (i >= 10000) {
                sum += lamp.getSwing_rad() / 2000;
            }
        }
        return sum;
    };
    hangar::Lamp gentle, strong, flexOnly;
    const float gentleLean = lean([](hangar::Vec3) { return hangar::Vec3{3, 0, 0}; }, gentle);
    const float strongLean = lean([](hangar::Vec3) { return hangar::Vec3{6, 0, 0}; }, strong);
    require(strong.getBulb_m()[0] > 0, "the draught blows the lamp downwind");
    require(strongLean > 0.03f, "a brisk draught leans the lamp visibly");
    // Small leans: the element loads grow with the wind speed squared.
    const float ratio = strongLean / gentleLean;
    require(ratio > 3 && ratio < 5, "its drag grows with the square of the wind");
    near(hangar::length(hangar::sub(strong.getBulb_m(), strong.getAnchor_m())), 3, 1e-4, "the flex keeps its length");
    // Blade element loads: air moving only past the upper flex still leans it.
    lean([](hangar::Vec3 p) { return p[2] > 6.5f ? hangar::Vec3{8, 0, 0} : hangar::Vec3{}; }, flexOnly);
    require(flexOnly.getBulb_m()[0] > 0.01f, "the flex's own drag leans the lamp");
    float peak = 0;
    for (int i = 0; i < 6000; ++i) {
        strong.step(0.005f, {});
        if (i > 5000) {
            peak = std::max(peak, strong.getSwing_rad());
        }
    }
    require(peak < 0.8f * strongLean, "in still air the swing dies away");
    require(peak > 0.005f, "but only slowly: the lamp keeps swinging a while");
}

void hangarWallPlatesHoldUntilTheWindPullsTheirNails() {
    hangar::WallPlate plate;
    plate.hinge_m = {0, -15, 3};
    plate.along = {1, 0, 0};
    plate.inward = {0, 1, 0};
    plate.width_m = 2.1f;
    plate.height_m = 2.7f;
    for (int i = 0; i < 2000; ++i) {
        plate.step(0.005f, hangar::WallPlate::uniform(15));
    }
    require(plate.angle_rad > 0.007f && plate.angle_rad < 0.04f,
            "a moderate pressure visibly flexes the plate without pulling it open");
    float widest = 0;
    for (int i = 0; i < 2000; ++i) {
        plate.step(0.005f, hangar::WallPlate::uniform(150));
        widest = std::max(widest, plate.angle_rad);
    }
    require(widest > 0.1f, "a strong pressure pulls the nail and swings the plate open");
    require(widest <= hangar::WallPlate::maxSwing_rad + 1e-6f, "the girt stops it");
    for (int i = 0; i < 4000; ++i) {
        plate.step(0.005f, hangar::WallPlate::uniform(0));
    }
    require(std::abs(plate.angle_rad) < 0.01f, "when the wind drops it hangs back in place");
    // The load is the elements': a pressure on its lowest row alone turns it further than one on its top row.
    hangar::WallPlate low = plate, high = plate;
    low.holdScale = high.holdScale = 0.05f;
    auto bottom = hangar::WallPlate::uniform(0), top = hangar::WallPlate::uniform(0);
    for (int e = 0; e < hangar::WallPlate::elementsAcross; ++e) {
        bottom[std::size_t(hangar::WallPlate::elementCount - 1 - e)].inwardPressure_Pa = 60;
        top[std::size_t(e)].inwardPressure_Pa = 60;
    }
    for (int i = 0; i < 2000; ++i) {
        low.step(0.005f, bottom);
        high.step(0.005f, top);
    }
    require(low.angle_rad > high.angle_rad + 0.02f, "a load far from the hinge turns the plate further");

    const auto hall = hangar::hall(EngineSceneModel::v12, 3.4f);
    const auto plates = hangar::wallPlates(hall);
    require(plates.size() > 100, "the walls are clad in many plates");
    float loosest = 10, firmest = 0;
    std::vector<float> gustLags;
    for (const auto& p : plates) {
        require(p.hinge_m[2] > hall.floor_m && p.hinge_m[2] <= hall.floor_m + hall.ridge_m + 1e-3f,
                "the plates hang between the floor and the roof");
        require(hangar::dot(p.inward, p.hinge_m) < 0, "their normals point into the hall");
        loosest = std::min(loosest, p.holdScale);
        firmest = std::max(firmest, p.holdScale);
        gustLags.push_back(p.gustLag_s);
    }
    std::ranges::sort(gustLags);
    require(std::ranges::adjacent_find(gustLags) == gustLags.end(), "every sheet has a distinct gust response time");
    auto quick = plates.front(), slow = quick;
    quick.gustLag_s = gustLags.front();
    slow.gustLag_s = gustLags.back();
    for (int i = 0; i < 10; ++i) {
        quick.step(0.005f, hangar::WallPlate::uniform(80));
        slow.step(0.005f, hangar::WallPlate::uniform(80));
    }
    require(quick.angle_rad > 2 * slow.angle_rad && slow.angle_rad > 0,
            "identical sheets with different response times do not swing together in the same gust");
    require(loosest < 0.5f && firmest > 1, "some nails hold far less than others");
    require(hall.roofHeight_m(0) > hall.roofHeight_m(10) && std::abs(hall.roofHeight_m(hall.halfWidth_m) - hall.eaves_m) < 1e-3f,
            "the roof arches from the eaves up to the ridge");
}

// The hall's coarse CFD under a propeller's uniform disc loads; returns the largest mean pressure difference
// across a wall plate, the air leaving through the aft door and how many plates it swings open.
std::tuple<float, float, int> hallAirflowUnderThrust(float thrust_N, bool print) {
    const auto model = EngineSceneModel::v12;
    constexpr float diameter = 3.4f;
    const auto hall = hangar::hall(model, diameter);
    CFD_simulation airflow(hangar::hallAirflowSettings(hall), std::make_shared<PropellerAirflowCoupling>());
    PropellerAirflowCoupling::DiscLoads loads;
    loads.hubX_m = test_stand::layout(model).propellerHubX_m;
    loads.discRadius_m = 0.5f * diameter;
    constexpr int annuli = 10;
    float area = 0;
    for (int i = 0; i < annuli; ++i) {
        const float width = 0.85f * loads.discRadius_m / annuli;
        loads.radius_m.push_back(0.15f * loads.discRadius_m + (float(i) + 0.5f) * width);
        loads.width_m.push_back(width);
        area += loads.radius_m.back() * width;
    }
    for (int i = 0; i < annuli; ++i) {
        loads.axialForce_N.push_back(-thrust_N * loads.radius_m[i] * loads.width_m[i] / area);
        loads.tangentialForce_N.push_back(0.05f * loads.axialForce_N.back());
    }
    auto plates = hangar::wallPlates(hall);
    float largest = 0, mean = 0;
    int samples = 0;
    std::vector<bool> pulled(plates.size(), false);
    for (int step = 1; step <= 160; ++step) {
        loads.time_s = 0.05 * step;
        airflow.step(loads, 0.05f);
        if (step > 80) {
            const auto field = airflow.getField();
            for (std::size_t i = 0; i < plates.size(); ++i) {
                auto& plate = plates[i];
                const auto air = hangar::plateAir(plate, *field);
                float p = 0;
                for (const auto& e : air) {
                    p += e.inwardPressure_Pa / hangar::WallPlate::elementCount;
                }
                plate.step(0.05f, air);
                pulled[i] = pulled[i] || std::abs(plate.angle_rad) > 0.1f;
                largest = std::max(largest, std::abs(p));
                mean += std::abs(p);
                ++samples;
            }
        }
    }
    const auto field = airflow.getField();
    const float door = field->sampleVelocity({hall.aft_m + 1, 0, 0})[0];
    const int pulledCount = int(std::ranges::count(pulled, true));
    if (print) {
        std::printf("hall CFD at %.0f N: largest plate dp %.2f Pa, mean %.2f Pa, aft door %.2f m/s, %d of %zu plates open\n",
                    thrust_N, largest, mean / float(std::max(samples, 1)), door, pulledCount, plates.size());
    }
    return {largest, door, pulledCount};
}

void hangarHallAirflowLoadsTheWallsOnlyInAStrongSlipstream() {
    // The V12's propeller pulls about 14 kN at full power.
    const auto [cruise, cruiseDoor, cruiseOpen] = hallAirflowUnderThrust(8000, false);
    const auto [full, fullDoor, fullOpen] = hallAirflowUnderThrust(14000, false);
    require(cruiseDoor < -1 && fullDoor < -1, "the slipstream leaves through the aft door");
    require(full > cruise, "a stronger slipstream loads the walls harder");
    require(cruiseOpen == 0, "below full power the plates stay nailed in place");
    require(fullOpen > 3 && fullOpen < 60, "at full power the slipstream's buffeting swings only the looser plates open");
}

void hangarCablesLieOnTheFloorAndFollowTheEngine() {
    const auto model = EngineSceneModel::v12;
    const float diameter = 3.4f;
    const auto ground = [&](float x, float y) { return hangar::groundHeight_m(model, diameter, x, y); };
    const hangar::Vec3 engineEnd{-0.8f, 0.4f, -0.2f};
    const hangar::Vec3 farEnd{-4.5f, 4.5f, hangar::hall(model, diameter).floor_m + 0.02f};
    hangar::Rope rope;
    rope.reset(engineEnd, farEnd, 9, ground, 0.012f);
    for (int i = 0; i < 600; ++i) {
        rope.step(1.0f / 60, engineEnd, farEnd, ground);
    }
    near(rope.getLength_m(), rope.getRestLength_m(), 0.03 * rope.getRestLength_m(), "the cable keeps its length");
    for (const auto& node : rope.getNodes()) {
        require(node[2] >= ground(node[0], node[1]) + 0.012f - 1e-3f, "the cable lies on the floor, not through it");
    }
    const auto lowest = std::ranges::min(rope.getNodes(), {}, [](const auto& n) { return n[2]; });
    require(lowest[2] < engineEnd[2] - 0.5f, "the cable hangs down from the engine to the floor");
    // The block lurches: the cable's hanging part is dragged along.
    const hangar::Vec3 moved = hangar::add(engineEnd, {0, 0.3f, 0});
    const auto before = rope.getNodes()[3];
    for (int i = 0; i < 60; ++i) {
        rope.step(1.0f / 60, moved, farEnd, ground);
    }
    require(rope.getNodes()[3][1] > before[1] + 0.1f, "the cable follows its engine end");
    require(rope.getNodes().front() == moved && rope.getNodes().back() == farEnd, "its ends stay pinned");
}

void engineSchematicTracksTopologyAndFlow() {
    using namespace engine_schematic;
    const auto params = drawing<float>("v12.xml");
    auto engine = params.assemble(params.design);
    auto scene = engine.getEngineSceneState(params.exhaustPipes, params.tailpipes, true);
    const auto graph = makeGraph(scene);
    require(std::ranges::none_of(graph.nodes, [](const Node& node) {
        return node.symbol == engine_components::Symbol::none;
    }), "Every schematic component and virtual junction must have a pictogram");
    const auto v8 = loadEngine<float>("v8.xml").getEngineSceneState({0, 0}, {0, 0}, true);
    const auto otherGraph = makeGraph(v8);
    for (const auto symbol : {engine_components::Symbol::pump, engine_components::Symbol::generator,
                              engine_components::Symbol::valve, engine_components::Symbol::butterfly}) {
        require(std::ranges::find(graph.nodes, symbol, &Node::symbol) != graph.nodes.end()
                && std::ranges::find(otherGraph.nodes, symbol, &Node::symbol) != otherGraph.nodes.end(),
                "Equivalent hardware across engine designs must use the same pictogram");
    }
    require(std::ranges::count_if(graph.nodes, [](const Node& node) {
        return node.part && node.part->kind == PartKind::valve;
    }) == std::ptrdiff_t(scene.layout->valves.size()), "Every simulated valve must be selectable in the schematic");
    const auto gas = std::ranges::find(graph.links, Signal::gas, &Link::signal);
    require(gas != graph.links.end() && scene.gasLinks[gas->index].fromPipe != scene.gasLinks[gas->index].toPipe,
            "Gas edges must represent real simulation connections");
    const auto linkCount = scene.gasLinks.size();
    engine.connecttPipeComponents(params.exhaustPipes[0], params.exhaustPipes[1], 0.001f);
    const auto refreshed = engine.getEngineSceneState({0, 0}, {0, 0}, true);
    require(refreshed.gasLinks.size() == linkCount + 1 &&
            refreshed.gasLinks.back().fromPipe == params.exhaustPipes[0] &&
            refreshed.gasLinks.back().toPipe == params.exhaustPipes[1] && !refreshed.gasLinks.back().valve &&
            refreshed.gasLinks[gas->index].valve == scene.gasLinks[gas->index].valve,
            "Adding a connection must refresh gas topology without changing the existing valve associations");
    const auto wire = std::ranges::find(graph.links, Signal::wire, &Link::signal);
    require(wire != graph.links.end() && scene.electrics, "The stock V12 must expose its electrical branches");
    scene.electrics->wireCurrent_A[wire->index] = -3;
    require(displacement(scene, *wire, 0.1) < 0 && displacement(scene, *wire, 0) == 0,
            "Reverse current must move markers backwards, and paused time must not move them");
    scene.electrics->wireCurrent_A[wire->index] = 0;
    require(displacement(scene, *wire, 0.1) == 0, "Zero current must hold the marker phase");

    view_settings::XRayGroups groups;
    const auto positions = place(graph, groups, 700);
    for (std::size_t a = 0; a < positions.cards.size(); ++a) {
        require(positions.cards[a].has_value(), "Every visible node needs a position");
        for (std::size_t b = a + 1; b < positions.cards.size(); ++b) {
            require(std::abs((*positions.cards[a])[0] - (*positions.cards[b])[0]) >= cardWidth
                 || std::abs((*positions.cards[a])[1] - (*positions.cards[b])[1]) >= cardHeight,
                    "Schematic component cards must never overlap");
        }
    }
    groups[Group::electrics] = false;
    const auto filtered = place(graph, groups, 700);
    require(std::ranges::count_if(filtered.cards, [](const auto& card) { return card.has_value(); })
                < std::ptrdiff_t(positions.cards.size()) && !filtered.cards[wire->to],
            "Hiding electrics must remove its wire cards and compact the schematic");
    require(std::ranges::any_of(graph.nodes, [](const auto& node) {
        return node.group == Group::coolant && node.label == "RADIATOR VALVE";
    }), "Radiator valves must be derived from the actual radiator inlet topology");
}

void forceDirectedSchematicFollowsConnectivity() {
    using namespace engine_schematic;
    Graph graph;
    graph.nodes.resize(8, {std::nullopt, Group::gas, "TEST NODE"});
    for (const auto [a, b] : {std::pair{0u, 7u}, {7u, 2u}, {2u, 0u}, {1u, 6u}, {6u, 3u}, {3u, 1u}}) {
        graph.links.push_back({a, b, Group::gas, Signal::none, 0, std::nullopt});
    }
    const auto graphPosition = place(graph, {}, 720);
    const auto distance = [&](std::size_t a, std::size_t b) {
        const auto p = *graphPosition.cards[a], q = *graphPosition.cards[b];
        return std::hypot(float(p[0] - q[0]) / cardWidth, float(p[1] - q[1]) / cardHeight);
    };
    require(std::max({distance(0, 7), distance(2, 7), distance(0, 2)}) < distance(0, 1),
            "Connected components must cluster together even when their IDs are far apart");
    require(graphPosition.cards == place(graph, {}, 720).cards, "Unchanged topology must produce a stable layout");

    graph.links.clear();
    constexpr std::array path{0u, 7u, 2u, 5u, 1u, 6u, 3u, 4u};
    for (std::size_t i = 1; i < path.size(); ++i) {
        graph.links.push_back({path[i - 1], path[i], Group::gas, Signal::none, 0, std::nullopt});
    }
    const auto chain = place(graph, {}, 720);
    const auto separation = [&](std::size_t a, std::size_t b) {
        const auto p = *chain.cards[path[a]], q = *chain.cards[path[b]];
        return std::hypot(float(p[0] - q[0]) / cardWidth, float(p[1] - q[1]) / cardHeight);
    };
    float neighborDistance = 0, distantDistance = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        neighborDistance += separation(i - 1, i);
    }
    for (std::size_t i = 0; i < 4; ++i) {
        distantDistance += separation(i, i + 4);
    }
    require(neighborDistance / 7 < distantDistance / 4,
            "Neighbors within a connected graph must be closer on average than distant nodes");
}

void schematicConnectorsFollowCardEdges() {
    using namespace engine_schematic;
    const auto horizontal = connectorRoute({10, 20}, {210, 20});
    require(horizontal.front() == Point{152, 34} && horizontal.back() == Point{210, 34}
            && std::ranges::all_of(horizontal, [](Point p) { return p[1] == 34; }),
            "Aligned cards must be joined by a straight connector between their facing edges");
    const auto vertical = connectorRoute({50, 140}, {20, 30});
    require(vertical.front() == Point{121, 140} && vertical.back() == Point{91, 58}
            && vertical[0][0] == vertical[1][0] && vertical[1][1] == vertical[2][1]
            && vertical[2][0] == vertical[3][0],
            "Offset cards must have an orthogonal connector from source edge to target edge in flow order");
}

void enlargedCoolantFittingsMatchTheirBranch() {
    auto engine = loadEngine<float>("v12.xml");
    auto layout = *engine.getEngineLayout();
    for (auto& pipe : layout.pipes) {
        if (!isCoolantPipe(pipe.role)) continue;
        pipe.diameter_m *= 1.5f;
        for (auto& diameter : pipe.diameters_m) diameter *= 1.5f;
    }
    engine.setLayout(std::move(layout));
    engine.evolveState(1e-5);
    const auto scene = engine.getEngineSceneState({0, 0}, {0, 0});
    bool found = false;
    for (const auto& fitting : *scene.pipeFittings) {
        if (!isCoolantPipe(fitting.route.role) || !fitting.liquidFlow) continue;
        found = true;
        const auto& branch = *fitting.liquidFlow;
        near(fitting.route.diameterAt_m(0), scene.layout->pipes[branch.pipe].diameterAtStation_m(branch.start_m),
             1e-6, "An enlarged fitting must meet the pipe's local bore without an oversized collar");
        const auto& spans = scene.liquidSpans[branch.pipe];
        require(std::ranges::any_of(spans, [&](const auto& span) {
            return span.from_m <= std::min(branch.start_m, branch.junction_m) + 1e-6f
                && span.to_m >= std::max(branch.start_m, branch.junction_m) - 1e-6f;
        }), "An elbow's flow bands must be driven by its adjoining hydraulic span");
    }
    require(found, "Enlarged coolant circuits must retain their generated fittings");
}

void toolboxEditsReachCircuitSolvers() {
    using namespace engine_editor;
    auto engine = loadEngine<float>("v12.xml");
    auto layout = *engine.getEngineLayout();
    const auto originalDevices = layout.electricDevices.size();
    const auto originalWires = layout.wires.size();
    apply(layout, ToolboxEdit{Tool::load});
    const auto battery = std::ranges::find(layout.electricDevices, ElectricDeviceRole::battery,
                                           &ElectricDeviceLayout<float>::role);
    const auto source = keyOf(layout, {PartKind::electricDevice, std::size_t(battery - layout.electricDevices.begin())});
    const auto load = keyOf(layout, {PartKind::electricDevice, originalDevices});
    apply(layout, ToolboxEdit{Tool::wire, source, load});
    ElectricalSystem<float> electrical(engine.getElectricalParameters());
    electrical.setLayout(layout.electricDevices, layout.wires);
    electrical.setBatteryMaster(true);
    electrical.step(0.001f, 0, false, 0);
    near(electrical.getStatus().wireCurrents_A[originalWires], 0, 1e-5, "An accessory needs a return wire");
    apply(layout, ToolboxEdit{Tool::wire, source, load, DevicePin::b, DevicePin::b});
    electrical.setLayout(layout.electricDevices, layout.wires);
    electrical.step(0.001f, 0, false, 0);
    const auto currents = electrical.getStatus().wireCurrents_A;
    require(currents[originalWires] > 0.5f, "A fully wired accessory must draw power from the battery");
    near(currents[originalWires], -currents[originalWires + 1], 1e-4, "Accessory terminal currents must balance");

    for (const auto [circuit, tool, pumpRole] : {
        std::tuple{fluid_circuit::Circuit::oil, Tool::oilCooler, VesselRole::oilPump},
        std::tuple{fluid_circuit::Circuit::coolant, Tool::radiator, VesselRole::coolantPump}}) {
        const auto base = fluid_circuit::analyse(layout, circuit);
        const auto tap = [&](std::size_t end) {
            for (std::size_t i = 0; i < base.ports.size(); ++i) {
                const auto port = base.ports[i][end];
                if (port.kind == fluid_circuit::Port::Kind::vessel && layout.vessels[port.index].role == pumpRole) {
                    return keyOf(layout, {PartKind::pipe, base.pipes[i]});
                }
            }
            throw std::logic_error("Stock pump needs two routed ports");
        };
        const auto vessel = layout.vessels.size();
        const auto firstPipe = layout.pipes.size();
        apply(layout, ToolboxEdit{tool, tap(0), tap(1)});
        const auto report = fluid_circuit::analyse(layout, circuit);
        require(report.sound() && report.flowsThrough(vessel), "A toolbox exchanger must join a closed hydraulic loop");
        require(layout.pipes[firstPipe].role == layout.pipes[firstPipe + 1].role,
                "Both branches use the same fluid pipe type regardless of flow direction");
        hydraulic_network::Parameters<float> parameters;
        parameters.pumpPressureRise_Pa = 200000;
        const auto result = hydraulic_network::solve(hydraulic_network::build(layout, report), parameters);
        require(std::ranges::any_of(result.segments, [&](const auto& span) {
            return span.pipe == firstPipe && std::abs(span.flow_m3_s) > 1e-8f;
        }), "The added exchanger must carry solved flow, not just appear in the schematic");
    }
    engine.setLayout(std::move(layout));
}

void deletingComponentsUpdatesLiveCircuits() {
    using namespace engine_editor;
    auto engine = loadEngine<float>("v12.xml");
    auto layout = *engine.getEngineLayout();
    Panel panel;
    const auto battery = std::ranges::find(layout.electricDevices, ElectricDeviceRole::battery,
                                           &ElectricDeviceLayout<float>::role);
    require(battery != layout.electricDevices.end(), "The stock circuit needs a battery");
    const auto index = std::size_t(battery - layout.electricDevices.begin());
    const auto originalWires = layout.wires;
    panel.follow(layout, PartRef{PartKind::electricDevice, index});
    const auto deleteBattery = panel.deletion();
    require(deleteBattery.has_value(), "Delete must target the selected component");
    apply(layout, *deleteBattery);
    engine.setLayout(layout);
    panel.record(*deleteBattery);
    const auto updated = engine.getEngineLayout();
    require(!std::ranges::contains(updated->electricDevices, ElectricDeviceRole::battery,
                                  &ElectricDeviceLayout<float>::role), "The live electrical system must lose the battery");
    std::size_t kept = 0;
    for (const auto& old : originalWires) {
        if (old.from == index || old.to == index) continue;
        const auto& wire = updated->wires.at(kept++);
        require(wire.from == old.from - (old.from > index) && wire.to == old.to - (old.to > index)
                && wire.fromPin == old.fromPin && wire.toPin == old.toPin,
                "Surviving wires must keep their original device and pin at each end");
    }
    engine.setBatteryMaster(true);
    engine.evolveState(1e-5f);
    const auto electrical = engine.getElectricalStatus();
    require(kept < originalWires.size() && electrical->wireCurrents_A.size() == kept,
            "The solver must lose every wire attached to the removed battery");

    const auto radiator = std::ranges::find(layout.vessels, VesselRole::radiator, &VesselLayout<float>::role);
    require(radiator != layout.vessels.end(), "The V12 needs a radiator for this test");
    const float area = engine.getRadiatorFaceArea_m2();
    panel.follow(layout, PartRef{PartKind::vessel, std::size_t(radiator - layout.vessels.begin())});
    const auto deleteRadiator = panel.deletion();
    require(deleteRadiator.has_value(), "The selected radiator must be a deletion target");
    const auto removed = apply(layout, *deleteRadiator);
    engine.setLayout(layout);
    panel.record(*deleteRadiator);
    require(removed.size() > 1 && engine.getRadiatorFaceArea_m2() < area
            && engine.getFluidCircuit(fluid_circuit::Circuit::coolant).sound(),
            "Removing a radiator and its routes must reduce cooling area without leaving broken plumbing");
    const auto cylinders = layout.cylinders.size();
    apply(layout, DeleteEdit{keyOf(layout, {PartKind::cylinder, 0})});
    engine.setLayout(layout);
    require(engine.getEngineLayout()->incomplete && engine.getEngineLayout()->cylinders.size() + 1 == cylinders,
            "A deleted cylinder must not be reconstructed from the old solver");
    auto [rebuilt, dropped] = panel.build<decltype(engine)>([](const Design<float>&) {
        return loadEngine<float>("v12.xml");
    });
    require(dropped == 0 && !panel.relocate(*rebuilt.getEngineLayout()) &&
            rebuilt.getElectricalStatus()->wireCurrents_A.size() == kept &&
            rebuilt.getRadiatorFaceArea_m2() == engine.getRadiatorFaceArea_m2(),
            "Reset must replay both removals without selecting a surviving neighbor");
}

void smokeBlendsAcrossStandFaces() {
    AirflowField fine, hall;
    for (auto* field : {&fine, &hall}) {
        field->nx = field->ny = field->nz = 8;
        field->cell_m = field == &fine ? 1.f : 3.f;
        field->velocity_m_s.assign(512, {field == &fine ? -5.f : -1.f, 0, 0});
    }
    const hangar::AirSampler air{&fine, &hall};
    near(air.velocity({8.1f, 4, 4})[0], -1, 1e-5, "Outside the stand smoke follows hall air");
    near(air.velocity({6, 4, 4})[0], -3, 1e-5, "Smoke crosses a blended overlap");
    near(air.velocity({4, 4, .1f})[0], -5, 1e-5, "The common floor is not an open boundary");
    auto p = hangar::Vec3{8.2f, 4, 4};
    float speed = 0;
    const auto open = [](const hangar::Vec3& position) { return position[0] > 4; };
    require(air.advect(p, 1.f, speed, open) && p[0] < 8, "Smoke enters the stand from the hall");
    near(speed, 1, 1e-5, "The first stand cell still carries the hall velocity");
    require(air.advect(p, .5f, speed, open) && speed > 1, "Smoke accelerates through the overlap");
    near(p[1], 4, 1e-6, "Straight flow must not acquire lateral turbulence");
    near(p[2], 4, 1e-6, "Straight flow must not acquire vertical turbulence");
    require(!air.advect(p, 2.f, speed, open), "A solid must break the trace");
    float last = -1;
    for (float x = 8.5f; x > 4; x -= .01f) {
        const float v = air.velocity({x, 4, 4})[0];
        require(v <= last + 1e-5f && last - v < .031f, "No velocity jump across grid faces");
        last = v;
    }
}

void passiveOutletSettlesWithoutChatter() {
    // Large V8-scale port, tiny pressure difference. A full explicit 40 us
    // step used to overshoot equilibrium and reverse on every subsequent step.
    auto charge = FuelComposition<float>::createEnvironmentAir(300, .0025f);
    charge.mass_kg *= 1.0001f;
    PipeComponent<float> pipe(charge, 300, .0025f);
    auto room = PipeFactory::createRoom<float>();
    GasConnection<float> outlet(pipe, room, .006f);
    for (int i = 0; i < 50; ++i) {
        outlet.exchangeGas(4e-5f);
        require(outlet.getMassFlowRate_kg_s() >= 0, "Passive blowdown must not reverse on alternate steps");
    }
    near(pipe.getPressure_kPa(), room.getPressure_kPa(), .0003, "Outlet should settle at ambient pressure");
    for (double rate : {10000., 25000., 50000.}) {
        ExhaustRadiation mic(1 / rate);
        for (int i = 0; i < 1000; ++i) {
            const float p = mic.pressure_kPa(i % 2 ? .101 : .099);
            if (i > 500) require(std::abs(p) < 1e-8, "Alternating solver residue must cancel at every rate");
        }
    }
}

void exhaustRadiationTracksOutletPulses() {
    constexpr double dt = 1.0 / 50000;
    ExhaustRadiation single(dt), twin(dt);
    require(single.pressure_kPa(0.1) == 0 && single.pressure_kPa(0.1) == 0, "Steady flow must be silent");
    double peak = 0;
    for (int i = 0; i < 2000; ++i) {
        const double flow = 0.1 + 0.02 * std::sin(2 * std::numbers::pi * 100 * i * dt);
        const double p = single.pressure_kPa(flow);
        require(std::abs(twin.pressure_kPa(2 * flow) - 2 * p) < 1e-8, "Coherent outlets must add");
        if (i > 500) peak = std::max(peak, std::abs(p));
    }
    require(peak > 0.00098 && peak < 0.00101, "100 Hz, 0.02 kg/s pulse should radiate about 1 Pa at 1 m");

    const auto params = drawing<float>("v8.xml");
    auto engine = params.assemble(params.design);
    const auto a = params.tailpipes[0], b = params.tailpipes[1];
    engine.startExhaustRecording({params.exhaustPipes[0]}, {a, b, a}, dt, 3);
    engine.evolveState(0.00005f);
    std::vector<float> p, flow, firstBank;
    engine.takeRecordedPressureSamples(p, &flow, &firstBank);
    require(firstBank.size() == 3 && std::abs(firstBank.back() -
                (.2 * firstBank.front() + .8 * engine.getPipeConnectionFlowRate(a))) < 1e-6,
            "The first exhaust stem must stay aligned with the sum through interpolation and overflow");
    const auto total = engine.getPipeConnectionFlowRate(a) + engine.getPipeConnectionFlowRate(b);
    require(p.size() == 3 && flow.size() == p.size() &&
            std::abs(flow.back() - (0.2 * flow.front() + 0.8 * total)) < 1e-6,
            "Distinct outlets must be summed once and interpolated on the pressure clock");
}

void stationaryExhaustDoesNotProduceStartupHiss() {
    constexpr float dt = 1.0f / 25000;
    const auto params = drawing<float>("v8.xml");
    auto engine = params.assemble(params.design);
    engine.switchOffElectricalSystems();
    engine.startPressureRecording({params.exhaustPipes[0], params.exhaustPipes[1]}, dt);
    EngineAudioSynthesis::Settings settings;
    settings.enablePlayback = false;
    EngineAudioSynthesis raw(settings), live(settings);
    bool reproduced = false;
    for (int chunk = 0; chunk < 4; ++chunk) {
        for (int i = 0; i < 250; ++i) engine.evolveState(dt);
        std::vector<float> pressures;
        engine.takeRecordedPressureSamples(pressures);
        const auto& audible = raw.synthesizeSamples(pressures, dt);
        reproduced |= std::ranges::any_of(audible, [](float sample) { return std::abs(sample) > 0.001f; });
        const auto& quiet = live.synthesizeSamples(pressures, dt, engine.getCranckshaftRPM());
        require(!quiet.empty() && std::ranges::all_of(quiet, [](float sample) { return sample == 0; }),
                "Stationary exhaust fluctuations must not become an audible signal");
    }
    require(reproduced, "The cold engine must reproduce the exhaust fluctuation without the stationary filter");
    const std::vector<float> steadyPressure(2500, 105.3f);
    live.setStarterOperatingPoint({.flywheelRPM = 4000, .motorRunning = true});
    const auto& winding = live.synthesizeSamples(steadyPressure, dt, 0);
    require(std::ranges::any_of(winding, [](float sample) { return std::abs(sample) > 0.001f; }),
            "The starter must remain audible while the crankshaft is still stopped");

    EngineAudioSynthesis cranking(settings);
    cranking.synthesizeSamples(steadyPressure, dt, 0);
    auto pulses = steadyPressure;
    for (std::size_t i = 500; i < 1000; ++i) pulses[i] += 2;
    const auto& moving = cranking.synthesizeSamples(pulses, dt, 120);
    require(std::ranges::any_of(moving, [](float sample) { return std::abs(sample) > 0.01f; }),
            "Exhaust pulses must become audible again during cranking");
}

int main() {    const std::array tests = {
        engineSchematicTracksTopologyAndFlow, forceDirectedSchematicFollowsConnectivity, schematicConnectorsFollowCardEdges,
        enlargedCoolantFittingsMatchTheirBranch, toolboxEditsReachCircuitSolvers, deletingComponentsUpdatesLiveCircuits,
        smokeBlendsAcrossStandFaces,
        passiveOutletSettlesWithoutChatter,
        exhaustRadiationTracksOutletPulses,
        stationaryExhaustDoesNotProduceStartupHiss,
        phaseChangeConservesEnergy, heatExchangeAndMixing, combustionConservesMassAndEnergy,
        vaporAndGasBothBurn, ignitionDependsOnOctanePressureAndTemperature,
        noUncommandedCombustion, timestepConsistencyAndFloat, invalidInputsAndNoOps,
        idealGasPressure, adiabaticVolumeChange,
        pressureDrivenExchangeConservesState, connectionFlowLawAndDirection, smallFloatOutflowFromLargeReservoir,
        exchangeIsIndependentOfThermodynamics, invalidParcelInputs,
        pressureIntegrationAndFloat, explicitVolumeChangesAndStoredPressure,
        engineConnectionsSurviveMovesAndExchange, networkExchangePrecedesThermodynamics,
        twoStrokeEngineRunsOnItsOwnCombustion, camValveFollowsFourStrokeCycle, fuelInjectorAlwaysHoldsFreshMixture,
        sparkplugWindowWrapsAroundFullTurn, magnetoSuppliesOneSparkPerPulse,
        pistonMassLoadsTheCrankshaftAndBlock, engineBlockMountSettlesAndStockV8Moves,
        engineSceneTracksIndependentExhaustBanks,
        transmissionLocksDriveshaftToCrankshaft, audioSynthesisResamplesExhaustPulses, audioRejectsImagesAcrossSolverRates,
        audioLimiterLowersGainAheadOfPeaks, audioCompressorRidesTheLoudnessSlowly, audioAtmosphereLeavesDecayingTail,
        atmosphericPropagationModelsOutdoorPaths, propellerSoundFollowsBladesAndSlipstream,
        pipeWallExchangesHeatWithGasAndSurroundings, v12AircraftEngineFiresInMerlinOrder,
        v8AircraftEngineFiresInOrder, engineWorkThreadRunsInRealTimeAndStopsSafely,
        throttleAndMixtureControlTheV8Intake, injectedLiquidFuelJoinsTheCharge, starterCranksOnlyAtCrankingSpeed, inertiaStarterWindsUpAndCranks,
        electricalSystemPowersTheStarterAndCharges,
        electricPumpsLoadTheBusAndDimTheHangarLamp,
        pressurisedFluidsEscapeAndCanBeServiced,
        radiatorFlowRequiresADrivenCoolantPump,
        fuelSupplyFollowsItsPumpsFromAColdStart,
        circuitNetworksRespectJunctionsAndOpenReturns,
        impellerPassagePumpsAgainstPressure,
        v12SuperchargerBoostsTheManifold, spatialAudioTracksCamera, v12GovernorAndEjectorPaths, blowerQuietAtLowLoad, bladeMassLoadsOnlyTheOutputShaft,
        crankingDriveTurnsTheEngineSlowly,
        superchargerSingsAtTheBladePassingFrequency,
        oilAndCoolantCarryTheFrictionHeat,
        cfdActuatorDiscDrivesMomentumTheorySlipstream, cfdOpenBoundariesDrawInStillAir, cfdWingSwitchesInAndOutOfTheSlipstream, cfdObstacleGroupMovesTheFlowObstacle, bladeElementPropellerCouplesWithCFD, propellerThrustPullsTheEngineBlockForward, cfdThreadFollowsTheEngineTime,
        engineerSkirtAndHairBlowInTheSlipstream, characterRestPoseSkinsToTheBindPose,
        avatarOwnSkirtRespondsToWind, airflowSampleOnABodyReadsTheAirAroundIt,
        characterIdlesOnTheGroundAndBracesInTheWind, characterOwnClothRespondsToWind, characterGarmentsBillowWithoutClipping,
        windCannotBlowClothThroughThinSkin, sharedLinearAlgebraPreservesRigConventions,
        vrm0AvatarLoadsIntoTheVrm1Frame, engineLayoutMatchesTheCrankPhysics, engineShellEnclosesTheMovingParts, fluidCircuitsArePlumbedSoundly, blockMassFollowsTheLayout, shellGrowsRoundTheInterior, engineEditorPicksAndAdjustsParts,
        cfdEngineBodyAndRadiatorsComeFromTheLayout, valveTrainAndTimingGearsFollowTheCrank,
        engineEditorPlacesTheDriveTrain, hangarLampSwingsInTheDraughtAndSettles,
        hangarWallPlatesHoldUntilTheWindPullsTheirNails, hangarCablesLieOnTheFloorAndFollowTheEngine,
        hangarBreezeEntersNormalToDoors,
        hangarHallAirflowLoadsTheWallsOnlyInAStrongSlipstream};
    std::size_t failures = 0;
    for (std::size_t testIndex = 0; testIndex < tests.size(); ++testIndex) {
        try {
            tests[testIndex]();
        } catch (const std::exception& error) {
            std::cerr << "Test group " << testIndex << ": " << error.what() << '\n';
            ++failures;
        }
    }
    if (failures) return 1;
    std::cout << tests.size() << " thermodynamics test groups passed\n";
}
