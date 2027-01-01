#pragma once
#include "gas/exchange_network.hpp"
#include <iostream>

namespace SimulatorSandbox {

// A straight, unrestricted exit into a reservoir at the stream's
// static pressure. The opposite closed end cannot affect the outlet
// in a single CFL step. Reverse both orientation and velocity.
inline void checkDuctOutlet() {
    using namespace cycle;
    constexpr double area = .001, dt = .00001, density = 1.2;
    const auto charge = [](double volume) {
        return Charge<double>({.77*density*volume,.23*density*volume},volume,330);
    };
    bool valid = true;
    for (double speed : {80.,-80.,5.,-5.,600.,-600.,610.,-610.}) {
        ExchangeNetwork<double> net;
        Duct<double> duct(.25,area,area,10);
        for (std::size_t i = 0; i < duct.size(); ++i)
            duct.set(i,Parcel<double>::from(charge(duct.cell(i).volume),speed));
        const auto ends = net.attach(std::move(duct));
        // Also check a supersonic stream above the usual downstream
        // critical pressure ratio for an initially stagnant nozzle.
        const auto external = net.volume(std::abs(speed) == 610 ?
            Charge<double>({3*.77*density*.001,3*.23*density*.001},.001,330) : charge(.001),true);
        const auto exit = speed > 0 ? ends.right : ends.left;
        const auto id = speed > 0 ? net.connect(exit,external,area) : net.connect(external,exit,area);
        const auto before = net.cell(exit);
        const double step = std::abs(speed) > 100 ? .000002 : dt;
        net.advance(step);
        const auto& after = net.cell(exit);
        const double ratio = net.link(id).transferred_kg/(density*area*speed*step);
        std::cout << "duct_outlet," << speed << ',' << ratio << ',' << after.gas.speed << '\n';
        valid &= std::abs(ratio-1) < 1e-9 && std::abs(after.gas.speed-speed) < 1e-8 &&
                 std::abs(after.gas.pressure-before.gas.pressure) < 1e-6 &&
                 std::abs(after.parcel.energy_J-before.parcel.energy_J) < 1e-9;
    }
    if (!valid) throw std::runtime_error("Unrestricted duct exit reflected a uniform stream");
}

} // namespace SimulatorSandbox
