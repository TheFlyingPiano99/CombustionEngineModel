#include "fuel_composition.hpp"
#include "combustion_engine.hpp"

#include <iostream>

namespace {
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
    return fuel;
}

double isoOctaneEnthalpy(const FuelComposition<double>& fuel) {
    return fuel.liquidFuelFraction * 2120 * (fuel.liquidFuelTemperature_Kelvin - 298.15)
           + fuel.vaporisedFuelFraction * (1700 * (fuel.vaporisedFuelTemperature_Kelvin - 298.15) + 307000)
           + fuel.gasFuelFraction * (1700 * (fuel.gasFuelTemperature_Kelvin - 298.15) + 307000)
           + fuel.exhaustGasFraction * 1300 * (fuel.exhaustGasTemperature_Kelvin - 298.15)
           + (fuel.oxygenFraction * 918 + fuel.inertGasFraction * 1040)
             * (fuel.oxidizerTemperature_Kelvin - 298.15);
}

void phaseChangeConservesEnergy() {
    FuelComposition<double> liquid;
    liquid.octaneRating = 100;
    liquid.liquidFuelFraction = 0.1;
    liquid.inertGasFraction = 0.9;
    liquid.liquidFuelTemperature_Kelvin = liquid.oxidizerTemperature_Kelvin = 350;
    const double initialEnergy = isoOctaneEnthalpy(liquid);
    auto pressurized = liquid;
    liquid.evolveThermodynamics(0.0001, 350, 101.325);
    pressurized.evolveThermodynamics(0.0001, 350, 1000);
    require(liquid.vaporisedFuelFraction > 0, "Warm liquid must evaporate into dry gas");
    require(liquid.liquidFuelTemperature_Kelvin < 350, "Evaporation must absorb sensible heat");
    require(pressurized.vaporisedFuelFraction < liquid.vaporisedFuelFraction,
            "Higher pressure must suppress evaporation");
    near(totalMass(liquid), 1, 1e-14, "Phase change must conserve mass");
    near(isoOctaneEnthalpy(liquid), initialEnergy, 1e-8, "Evaporation must conserve enthalpy");

    FuelComposition<double> vapor;
    vapor.octaneRating = 100;
    vapor.vaporisedFuelFraction = 1;
    vapor.vaporisedFuelTemperature_Kelvin = 300;
    const double vaporEnergy = isoOctaneEnthalpy(vapor);
    vapor.evolveThermodynamics(0.0001, 300, 101.325);
    require(vapor.liquidFuelFraction > 0, "Supersaturated pure vapor must condense");
    require(vapor.vaporisedFuelTemperature_Kelvin > 300, "Condensation must release latent heat");
    near(isoOctaneEnthalpy(vapor), vaporEnergy, 1e-8, "Condensation must conserve enthalpy");

    FuelComposition<double> boiling;
    boiling.octaneRating = 100;
    boiling.liquidFuelFraction = 1;
    boiling.liquidFuelTemperature_Kelvin = 400;
    const double boilingEnergy = isoOctaneEnthalpy(boiling);
    boiling.evolveThermodynamics(0.0001, 400, 101.325);
    require(boiling.vaporisedFuelFraction > 0, "Pure superheated liquid must boil");
    near(isoOctaneEnthalpy(boiling), boilingEnergy, 1e-8, "Boiling must conserve enthalpy");
}

void heatExchangeAndMixing() {
    FuelComposition<double> inert;
    inert.octaneRating = 100;
    inert.inertGasFraction = 1;
    inert.oxidizerTemperature_Kelvin = 500;
    inert.evolveThermodynamics(0.02, 300, 101.325);
    near(inert.oxidizerTemperature_Kelvin, 300 + 200 * std::exp(-0.02 / 0.1),
         1e-10, "Sensible heat exchange must follow Newton cooling");

    FuelComposition<double> mixed;
    mixed.octaneRating = 100;
    mixed.gasFuelFraction = mixed.inertGasFraction = 0.5;
    mixed.gasFuelTemperature_Kelvin = 400;
    mixed.oxidizerTemperature_Kelvin = 300;
    const double energy = isoOctaneEnthalpy(mixed);
    const double equilibrium = 298.15 + (energy - 0.5 * 307000) / (0.5 * (1700 + 1040));
    mixed.evolveThermodynamics(0.0001, equilibrium, 101.325);
    near(isoOctaneEnthalpy(mixed), energy, 1e-8, "Internal thermal mixing must conserve energy");
    near(mixed.gasFuelTemperature_Kelvin, mixed.oxidizerTemperature_Kelvin, 0,
         "Phases must share a thermal equilibrium temperature");
}

void combustionConservesMassAndEnergy() {
    auto fuel = gasMixture<100>(400);
    const double initialEnergy = isoOctaneEnthalpy(fuel);
    fuel.evolveThermodynamics(0.0001, 400, 101.325, true);
    const double burned = 0.05 - fuel.gasFuelFraction;
    const double oxygenPerFuel = 12.5 * 31.998 / 114.2285;
    require(burned > 0 && fuel.flameIgnited, "Spark must initiate combustion");
    near(0.22 - fuel.oxygenFraction, burned * oxygenPerFuel, 1e-14,
         "Combustion must consume stoichiometric oxygen");
    near(fuel.exhaustGasFraction, burned * (1 + oxygenPerFuel), 1e-14,
         "Exhaust must contain both reacted fuel and oxygen mass");
    near(totalMass(fuel), 1, 1e-14, "Combustion must conserve total mass");
    near(isoOctaneEnthalpy(fuel), initialEnergy + burned * 44300000, 1e-8,
         "Combustion must account for chemical and sensible energy");
    const double before = fuel.gasFuelFraction;
    fuel.evolveThermodynamics(0.0001, 400, 101.325);
    require(fuel.gasFuelFraction < before, "Established combustion must persist without another spark");

    auto starved = gasMixture<100>(400);
    starved.gasFuelFraction = 0.1;
    starved.oxygenFraction = 0.001;
    starved.inertGasFraction = 0.899;
    starved.evolveThermodynamics(0.0001, 400, 101.325, true);
    near(starved.oxygenFraction, 0, 1e-18, "Combustion must stop at the oxygen limit");
    near(starved.gasFuelFraction, 0.1 - 0.001 / oxygenPerFuel, 1e-14,
         "Oxygen-starved fuel must remain unburned");
    require(!starved.flameIgnited, "The flame must extinguish when oxygen is exhausted");
    near(totalMass(starved), 1, 1e-14, "Oxygen-limited combustion must conserve mass");
}

void vaporAndGasBothBurn() {
    auto fuel = gasMixture<100>(700);
    fuel.gasFuelFraction = fuel.vaporisedFuelFraction = 0.025;
    fuel.vaporisedFuelTemperature_Kelvin = 700;
    fuel.evolveThermodynamics(0.0001, 700, 101.325, true);
    require(fuel.gasFuelFraction < 0.025 && fuel.vaporisedFuelFraction < 0.025,
            "Both combustible gas fields must participate in combustion");
    near(totalMass(fuel), 1, 1e-14, "Mixed vapor/gas combustion must conserve mass");
}

void ignitionDependsOnOctanePressureAndTemperature() {
    auto lowOctane = gasMixture<70>(900);
    auto highOctane = gasMixture<100>(900);
    lowOctane.evolveThermodynamics(0.0015, 900, 3000);
    highOctane.evolveThermodynamics(0.0015, 900, 3000);
    require(lowOctane.flameIgnited && lowOctane.exhaustGasFraction > 0,
            "Low-octane fuel must autoignite sooner");
    require(!highOctane.flameIgnited && highOctane.exhaustGasFraction == 0,
            "High-octane fuel must resist autoignition at the same conditions");
    auto base = gasMixture<100>(900);
    auto hot = gasMixture<100>(1100);
    auto compressed = base;
    base.evolveThermodynamics(0.0001, 900, 3000);
    hot.evolveThermodynamics(0.0001, 1100, 3000);
    compressed.evolveThermodynamics(0.0001, 900, 6000);
    const double delay = 0.01768 * std::pow(3000 / 101.325, -1.7) * std::exp(3800.0 / 900);
    near(base.autoignitionIntegral, 0.0001 / delay, 1e-14,
         "Induction must use seconds, atmospheres and the stated delay correlation");
    require(hot.autoignitionIntegral > base.autoignitionIntegral
            && compressed.autoignitionIntegral > base.autoignitionIntegral,
            "Higher temperature and pressure must shorten ignition delay");
    auto heptane = gasMixture<0>(900);
    heptane.evolveThermodynamics(0.0001, 900, 3000);
    require(heptane.flameIgnited, "ON zero must have a finite positive ignition delay");

    auto almostIgnited = gasMixture<100>(900);
    almostIgnited.autoignitionIntegral = 0.99;
    almostIgnited.evolveThermodynamics(0.0001, 900, 3000);
    const double burnTime = 0.0001 - 0.01 * delay;
    near(almostIgnited.gasFuelFraction, 0.05 * std::exp(-burnTime / 0.002), 1e-14,
         "Fuel must burn only during the part of the timestep after ignition");
}

void noUncommandedCombustion() {
    auto cold = gasMixture<95>(300);
    cold.evolveThermodynamics(0.1, 300, 101.325);
    near(cold.gasFuelFraction, 0.05, 0, "Cold unignited fuel must not burn");
    require(cold.autoignitionIntegral == 0 && !cold.flameIgnited,
            "Cold fuel must not accumulate autoignition progress");
    FuelComposition<double> noOxygen;
    noOxygen.gasFuelFraction = 1;
    noOxygen.gasFuelTemperature_Kelvin = 1200;
    noOxygen.evolveThermodynamics(0.01, 1200, 3000, true);
    near(noOxygen.gasFuelFraction, 1, 0, "Fuel without oxygen must not burn, even with a spark");
    require(noOxygen.exhaustGasFraction == 0, "Fuel alone cannot create exhaust");
}

void timestepConsistencyAndFloat() {
    auto single = gasMixture<95>(900);
    auto divided = single;
    single.evolveThermodynamics(0.004, 900, 3000, true);
    for (int step = 0; step < 40; ++step) {
        divided.evolveThermodynamics(0.0001, 900, 3000, step == 0);
    }
    near(single.gasFuelFraction, divided.gasFuelFraction, 1e-8,
         "Subdividing a timestep must preserve fuel consumption");
    near(single.exhaustGasTemperature_Kelvin, divided.exhaustGasTemperature_Kelvin,
         0.1, "Subdividing a timestep must preserve heat release");

    FuelComposition<float> fuel;
    fuel.gasFuelFraction = 0.05f;
    fuel.oxygenFraction = 0.22f;
    fuel.inertGasFraction = 0.73f;
    for (int step = 0; step < 100; ++step) {
        fuel.evolveThermodynamics(0.001f, 298.15f, 101.325f, step == 0);
    }
    near(totalMass(fuel), 1, 64 * std::numeric_limits<float>::epsilon(),
         "Float integration must conserve mass over repeated calls");
    require(std::isfinite(fuel.exhaustGasTemperature_Kelvin), "Float temperatures must remain finite");
}

void invalidInputsAndNoOps() {
    auto fuel = gasMixture<95>(300);
    fuel.evolveThermodynamics(0, 300, 101.325, true);
    require(!fuel.flameIgnited && fuel.gasFuelFraction == 0.05,
            "A zero timestep must not mutate state or latch a spark");
    FuelComposition<double> empty;
    empty.evolveThermodynamics(0.01, 400, 101.325, true);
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
    rejects([&] { fuel.evolveThermodynamics(-1, 300, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(11, 300, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(0.01, 0, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 0); });
    rejects([&] { fuel.evolveThermodynamics(std::numeric_limits<double>::quiet_NaN(), 300, 101.325); });
    rejects([&] { fuel.evolveThermodynamics(0.01, std::numeric_limits<double>::infinity(), 101.325); });
    fuel.oxygenFraction = -1;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    require(fuel.gasFuelFraction == 0.05 && fuel.oxygenFraction == -1,
            "Rejected input must not partially mutate the parcel");
    fuel.oxygenFraction = 0.1;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    fuel.oxygenFraction = 0.22;
    fuel.gasFuelTemperature_Kelvin = -10;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    fuel.gasFuelTemperature_Kelvin = 300;
    fuel.autoignitionIntegral = 2;
    rejects([&] { fuel.evolveThermodynamics(0.01, 300, 101.325); });
    fuel.autoignitionIntegral = 0;
    fuel.gasFuelTemperature_Kelvin = std::numeric_limits<double>::max();
    bool numericalFailure = false;
    try {
        fuel.evolveThermodynamics(0.01, 300, 101.325);
    } catch (const std::runtime_error&) {
        numericalFailure = true;
    }
    require(numericalFailure, "Nonfinite numerical results must be surfaced explicitly");
    require(fuel.gasFuelFraction == 0.05
            && fuel.gasFuelTemperature_Kelvin == std::numeric_limits<double>::max(),
            "Numerical failure must leave the original state unchanged");
}

void pressureAndConstantVolumeCombustion() {
    FuelComposition<double> nitrogen;
    nitrogen.inertGasFraction = 1;
    nitrogen.oxidizerTemperature_Kelvin = 300;
    nitrogen.mass_kg = 0.001;
    nitrogen.volume_m3 = 0.001;
    const double gasConstant = 8314.462618 / 28.0134;
    near(nitrogen.getPressure_kPa(), gasConstant * 300 / 1000, 1e-12,
         "Pressure must follow the ideal gas law with kPa units");
    nitrogen.volume_m3 /= 2;
    near(nitrogen.getPressure_kPa(), 2 * gasConstant * 300 / 1000, 1e-12,
         "Halving volume at fixed temperature must double pressure");
    nitrogen.inertGasFraction = 0.9;
    nitrogen.liquidFuelFraction = 0.1;
    near(nitrogen.getPressure_kPa(), 1.8 * gasConstant * 300 / 1000, 1e-12,
         "Liquid fuel must not contribute ideal-gas pressure");

    auto fuel = gasMixture<100>(400);
    fuel.mass_kg = 0.0005;
    fuel.volume_m3 = 0.0005;
    const double initialEnergy = fuel.getInternalEnergy_J();
    const double initialPressure = fuel.getPressure_kPa();
    const double work = fuel.evolveInVolume(0.0001, 400, fuel.volume_m3, true, 0);
    const double burned = 0.05 - fuel.gasFuelFraction;
    near(work, 0, 0, "A rigid chamber must perform no boundary work");
    near(fuel.getInternalEnergy_J(), initialEnergy + fuel.mass_kg * burned * 44300000,
         1e-10, "Constant-volume combustion must conserve internal plus chemical energy");
    require(fuel.getPressure_kPa() > initialPressure && fuel.getTemperature_Kelvin() > 400,
            "Combustion in a rigid chamber must raise temperature and pressure");
    near(totalMass(fuel), 1, 1e-14, "Volume-based combustion must conserve mass");
}

void adiabaticWorkAndVolumePhaseChange() {
    FuelComposition<double> nitrogen;
    nitrogen.inertGasFraction = 1;
    nitrogen.oxidizerTemperature_Kelvin = 500;
    nitrogen.mass_kg = 0.001;
    nitrogen.volume_m3 = 0.0005;
    const double gasConstant = 8314.462618 / 28.0134;
    const double cv = 1040 - gasConstant;
    const double initialEnergy = nitrogen.getInternalEnergy_J();
    const double initialPressure = nitrogen.getPressure_kPa();
    const double expectedTemperature = 500 * std::pow(0.5, gasConstant / cv);
    const double work = nitrogen.evolveInVolume(0.002, 298.15, 0.001, false, 0);
    near(nitrogen.getTemperature_Kelvin(), expectedTemperature, 1e-10,
         "Adiabatic expansion must follow T*V^(gamma-1)=constant");
    near(nitrogen.getPressure_kPa(), initialPressure * std::pow(0.5, 1040 / cv), 1e-10,
         "Adiabatic pressure must follow P*V^gamma=constant");
    near(work, nitrogen.mass_kg * cv * (500 - expectedTemperature), 1e-10,
         "Expansion work must equal the lost internal energy");
    near(nitrogen.getInternalEnergy_J() + work, initialEnergy, 1e-10,
         "The closed parcel must satisfy the first law");
    require(work > 0, "Expansion must produce positive work");
    const double compressionWork = nitrogen.evolveInVolume(0.002, 298.15, 0.0005, false, 0);
    near(nitrogen.getTemperature_Kelvin(), 500, 1e-10, "Reversible compression must restore temperature");
    near(work + compressionWork, 0, 1e-10, "A reversed adiabatic path must restore the work");
    require(compressionWork < 0, "Compression must require work");

    auto burning = gasMixture<100>(400);
    burning.mass_kg = 0.0005;
    burning.volume_m3 = 0.0005;
    const double combustionEnergy = burning.getInternalEnergy_J();
    const double combustionWork = burning.evolveInVolume(0.001, 400, 0.00075, true, 0);
    const double chemicalHeat = burning.mass_kg * (0.05 - burning.gasFuelFraction) * 44300000;
    near(burning.getInternalEnergy_J() + combustionWork, combustionEnergy + chemicalHeat,
         1e-9, "Simultaneous combustion and expansion must satisfy the first law");
    require(combustionWork > 0 && burning.getPressure_kPa() > 0,
            "An expanding burning charge must produce usable positive boundary work");

    FuelComposition<double> liquid;
    liquid.octaneRating = 100;
    liquid.liquidFuelFraction = 0.1;
    liquid.inertGasFraction = 0.9;
    liquid.mass_kg = 0.001;
    liquid.volume_m3 = 0.001;
    liquid.liquidFuelTemperature_Kelvin = liquid.oxidizerTemperature_Kelvin = 350;
    const double energy = liquid.getInternalEnergy_J();
    liquid.evolveInVolume(0.0001, 350, liquid.volume_m3, false, 0);
    require(liquid.vaporisedFuelFraction > 0 && liquid.getTemperature_Kelvin() < 350,
            "Evaporation into a chamber must cool the parcel");
    near(liquid.getInternalEnergy_J(), energy, 1e-10,
         "Rigid adiabatic phase change must conserve internal energy");
    liquid.liquidFuelFraction = 1;
    liquid.vaporisedFuelFraction = liquid.inertGasFraction = 0;
    liquid.liquidFuelTemperature_Kelvin = 200;
    liquid.evolveInVolume(0.0001, 200, liquid.volume_m3, false, 0);
    require(liquid.getTemperature_Kelvin() > 0, "Energy-limited vaporization must not produce negative temperature");
}

void reservoirFillingAndBlowdown() {
    FuelComposition<double> reservoir;
    reservoir.inertGasFraction = 1;
    reservoir.oxidizerTemperature_Kelvin = 300;
    FuelComposition<double> tank;
    tank.volume_m3 = 0.001;
    const double cv = 1040 - 8314.462618 / 28.0134;
    const double fillingEnergy = tank.exchangeGas(0.001, reservoir);
    near(tank.mass_kg, 0.001, 0, "Reservoir inflow must increase parcel mass");
    near(tank.getTemperature_Kelvin(), 1040 / cv * 300, 1e-10,
         "Adiabatic filling must include incoming flow work, not just internal energy");
    near(tank.getInternalEnergy_J(), fillingEnergy, 1e-10,
         "Incoming flow enthalpy must equal the initially empty tank's energy");
    near(fillingEnergy, 0.001 * 1040 * (300 - 298.15), 1e-12,
         "Reservoir enthalpy must use the model's energy reference");
    auto mixed = gasMixture<100>(500);
    mixed.mass_kg = 0.001;
    const double mixtureEnergy = mixed.getInternalEnergy_J();
    const double mixtureInflow = mixed.exchangeGas(0.0001, reservoir);
    near(mixed.getInternalEnergy_J(), mixtureEnergy + mixtureInflow, 1e-10,
         "Gas inflow into an existing different mixture must conserve flow energy");
    near(mixed.mass_kg * mixed.oxygenFraction, 0.001 * 0.22, 1e-18,
         "Nitrogen inflow must not change the existing oxygen mass");
    near(totalMass(mixed), 1, 1e-14, "Inflow must normalize all receiver species");
    const double beforeEnergy = tank.getInternalEnergy_J();
    const double beforeTemperature = tank.getTemperature_Kelvin();
    const double beforePressure = tank.getPressure_kPa();
    const double outflowEnergy = tank.exchangeGas(-0.0002, reservoir);
    near(tank.mass_kg, 0.0008, 1e-18, "Outflow must decrease parcel mass");
    near(tank.getTemperature_Kelvin(), beforeTemperature * std::pow(0.8, 1040 / cv - 1),
         1e-10, "Adiabatic blowdown must cool the retained gas");
    near(tank.getPressure_kPa(), beforePressure * std::pow(0.8, 1040 / cv), 1e-10,
         "Blowdown must reduce pressure according to retained mass and temperature");
    near(tank.getInternalEnergy_J() - beforeEnergy, outflowEnergy, 1e-10,
         "Outflow energy must account for the removed enthalpy");
    tank.exchangeGas(-tank.mass_kg, reservoir);
    require(tank.mass_kg == 0 && totalMass(tank) == 0 && tank.getPressure_kPa() == 0,
            "Complete gas removal must produce a valid vacuum");

    tank.mass_kg = 0.001;
    tank.liquidFuelFraction = 0.4;
    tank.inertGasFraction = 0.6;
    tank.exchangeGas(-0.0001, reservoir);
    near(tank.mass_kg * tank.liquidFuelFraction, 0.0004, 1e-18,
         "Gas outflow must not remove liquid");
    near(totalMass(tank), 1, 1e-14, "Gas exchange must preserve normalized composition");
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
    FuelComposition<double> fuel;
    require(fuel.getPressure_kPa() == 0, "An empty parcel must have zero pressure");
    fuel.inertGasFraction = 1;
    rejects([&] { fuel.getPressure_kPa(); });
    fuel.mass_kg = 0.001;
    const double energy = fuel.getInternalEnergy_J();
    rejects([&] { fuel.evolveInVolume(0.001, 300, 0); });
    rejects([&] { fuel.evolveInVolume(0, 300, 0.002); });
    rejects([&] { fuel.evolveInVolume(0.001, 300, 0.001, false, -1); });
    rejects([&] { fuel.exchangeGas(-0.002, fuel); });
    rejects([&] { fuel.exchangeGas(std::numeric_limits<double>::infinity(), fuel); });
    FuelComposition<double> empty;
    rejects([&] { fuel.exchangeGas(0.001, empty); });
    fuel.octaneRating = 101;
    rejects([&] { fuel.getPressure_kPa(); });
    rejects([&] { fuel.evolveThermodynamics(0.001, 300, 101.325); });
    fuel.octaneRating = 95;
    auto differentFuel = gasMixture<100>(300);
    rejects([&] { fuel.exchangeGas(0.001, differentFuel); });
    near(fuel.mass_kg, 0.001, 0, "Rejected gas exchange must not change mass");
    near(fuel.getInternalEnergy_J(), energy, 0, "Rejected operations must not change energy");
    require(fuel.volume_m3 == 0.001, "Rejected volume changes must not change volume");
}

void pressureIntegrationAndFloat() {
    auto charge = gasMixture<100>(298.15);
    charge.mass_kg = 0.0005;
    charge.volume_m3 = 0.0005;
    CombustionEngine<double> engine(charge);
    const double before = engine.getExhaustPressure(0);
    engine.evolveState(0.001, true);
    require(engine.getExhaustPressure(0) > before,
            "Engine pressure must expose the evolved parcel pressure");
    require(engine.getExhaustComposition().octaneRating == 100,
            "Engine and pipe integration must preserve runtime octane");
    FuelComposition<double> air;
    air.oxygenFraction = 0.23;
    air.inertGasFraction = 0.77;
    auto& pipe = engine.getExhaustPipe(0);
    const double initialMass = pipe.getComposition().mass_kg;
    pipe.evolveState(0.001, 0.001, air);
    near(pipe.getComposition().mass_kg, initialMass + 0.000001, 1e-18,
         "A prescribed pipe flow must exchange rate times timestep mass");
    near(pipe.getMassFlowRate_kg_s(), 0.001, 0, "Pipe must expose its last applied gas flow rate");
    const double filledMass = pipe.getComposition().mass_kg;
    bool rejected = false;
    try {
        pipe.evolveState(0.001, -100, air);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected && pipe.getComposition().mass_kg == filledMass
            && pipe.getMassFlowRate_kg_s() == 0.001,
            "A failed pipe step must not change composition or its reported flow");
    CombustionEngine<double> vacuum;
    vacuum.evolveState(0.001);
    near(vacuum.getExhaustPressure(0), 0, 0, "Default engine pipes must be valid empty parcels");

    FuelComposition<float> fuel;
    fuel.gasFuelFraction = 0.05f;
    fuel.oxygenFraction = 0.22f;
    fuel.inertGasFraction = 0.73f;
    fuel.mass_kg = 0.0005f;
    fuel.volume_m3 = 0.0005f;
    for (int step = 0; step < 100; ++step) {
        fuel.evolveInVolume(0.0001f, 298.15f, fuel.volume_m3, step == 0, 0);
    }
    require(std::isfinite(fuel.getPressure_kPa()) && fuel.getPressure_kPa() > 500,
            "Float volume evolution must produce a finite combustion pressure rise");
    near(totalMass(fuel), 1, 64 * std::numeric_limits<float>::epsilon(),
         "Float volume evolution must conserve parcel mass");
}
}

int main() {
    const std::array tests = {
        phaseChangeConservesEnergy, heatExchangeAndMixing, combustionConservesMassAndEnergy,
        vaporAndGasBothBurn, ignitionDependsOnOctanePressureAndTemperature,
        noUncommandedCombustion, timestepConsistencyAndFloat, invalidInputsAndNoOps,
        pressureAndConstantVolumeCombustion, adiabaticWorkAndVolumePhaseChange,
        reservoirFillingAndBlowdown, invalidParcelInputs, pressureIntegrationAndFloat};
    for (const auto test : tests) {
        test();
    }
    std::cout << tests.size() << " thermodynamics test groups passed\n";
}
