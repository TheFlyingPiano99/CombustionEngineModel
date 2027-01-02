#include "editor/engine_document.hpp"
#include "gas/control_volume_balance.hpp"
#include "gas/cycle_charge.hpp"
#include "gas/two_zone.hpp"
#include "gas/petrol_flame.hpp"
#include "gas/duct.hpp"
#include "gas/exchange_network.hpp"
#include "gas/runner_network.hpp"
#include "engine/cycle_events.hpp"
#include "engine/fired_cycle.hpp"
#include "engine/shaft_cycle.hpp"
#include "engine/mounted_drive.hpp"
#include "engine/timed_shaft.hpp"
#include "engine/engine_workers.hpp"
#include "engine/engine_scheduler.hpp"
#include "engine_comparison.hpp"
#include "naca_bench.hpp"
#include "duct_outlet.hpp"
#include "engine/cycle_average.hpp"
#include "engine/scene_playback.hpp"
#include "car/catalogue.hpp"
#include "car/frame_pacing.hpp"
#include "car/manual_gear.hpp"
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

using namespace SimulatorSandbox;

namespace {
using Clock = std::chrono::steady_clock;
double elapsedUs(Clock::time_point start) {
    return std::chrono::duration<double,std::micro>(Clock::now()-start).count();
}
template<class T>
void checkProperties() {
    using namespace cycle;
    for (unsigned i = 0; i <= speciesCount; ++i) {
        Masses<T> masses{};
        if (i == speciesCount) masses = {T(.68),T(.19),T(.04),T(.03),T(.03),T(.01),T(.01),T(.01)};
        else masses[i] = 1;
        const Mixture<T> mix(masses);
        for (int k = (i == nitrogen || i == oxygen ? 100 : 200); k <= 6000; ++k) {
            const T t = T(k);
            const T recovered = mix.temperature(mix.u(t), T(4000));
            const T guess = k % 2 ? T(300) : T(950);
            const auto state = Mixture<T>::recover(masses,mix.u(t),guess);
            if (state.kelvin != mix.temperature(mix.u(t),guess) ||
                state.cp != mix.cp(state.kelvin) || state.gasConstant != mix.R())
                throw std::runtime_error("Transport state differs from bracketed inversion");
            if (!(mix.cv(t) > 0 && std::abs(recovered-t) <= 32*std::numeric_limits<T>::epsilon()*t))
                throw std::runtime_error("Mixture property inversion failed for species " +
                                         std::to_string(i) + " at " + std::to_string(k) + " K");
        }
        for (const T outside : {std::nextafter(mix.u(mix.lowerLimit()),-std::numeric_limits<T>::infinity()),
                                std::nextafter(mix.u(mix.maximum),std::numeric_limits<T>::infinity())}) {
            try {
                Mixture<T>::recover(masses,outside,T(300));
                throw std::runtime_error("Transport accepted energy outside the mixture range");
            } catch (const std::out_of_range&) {}
        }
    }
    // Independent midpoint quadrature of the NIST heat capacities over
    // 100–200 K. The entropy sample integrates (cp-R)/T.
    for (auto [species,molar,cp150,enthalpy,entropy] : {
             std::array{0.,.0280134,29.10878325,2910.763196,14.41259132},
             std::array{1.,.031998,29.13809651,2913.166203,14.43060471}}) {
        Masses<T> m{};
        m[std::size_t(species)] = 1;
        const Mixture<T> mix(m);
        if (!(std::abs(mix.cp(150)*molar-cp150) < 1e-4 &&
              std::abs((mix.h(200)-mix.h(100))*molar-enthalpy) < .01 &&
              std::abs(mix.thermalEntropyChange(100,200)*molar-entropy) < .0001))
            throw std::runtime_error("Dry air properties below 200 K");
    }
    Charge<T> cold({T(.77),T(.23)},1,298);
    const T w = cold.displace(7);
    if (!(cold.temperature_K() < 150 && cold.temperature_K() > 100 &&
          std::abs(w+cold.displace(1)) < 128*std::numeric_limits<T>::epsilon()*w))
        throw std::runtime_error("Cold air entropy or work drift");
    for (unsigned i = oxygen; i < speciesCount; ++i) {
        Masses<T> mass{1};
        mass[i] = T(1.e-10);
        try {
            Mixture<T>(mass).cp(i == oxygen ? T(99) : T(199));
            throw std::runtime_error("Unsupported low temperature accepted");
        } catch (const std::out_of_range&) {}
    }
    // Independent NIST Shomate molar samples (J/mol K).
    for (auto [t,n2,co2] : {std::array{300.,29.1248,37.2176}, std::array{1000.,32.6917,54.3047},
                             std::array{2500.,36.6154,61.4651}}) {
        const Mixture<T> n({1}), c({0,0,1});
        if (!(std::abs(n.cp(T(t))*.0280134/n2-1) < .01 &&
              std::abs(c.cp(T(t))*.0440094/co2-1) < .01))
            throw std::runtime_error("Reference heat capacity mismatch");
    }
}

template<class T>
void checkCharge() {
    using namespace cycle;
    constexpr double eps = std::numeric_limits<T>::epsilon();
    const auto near = [](double residual, double scale, const char* reason) {
        if (!(std::abs(residual) <= 128*eps*scale)) throw std::runtime_error(reason);
    };
    const T v = T(.001);
    Charge<T> air({T(.00077),T(.00023)},v,500);
    const auto u0 = air.energy_J(), p0 = air.pressure_Pa();
    const T work = air.displace(v/12);
    if (!(air.pressure_Pa() > 12*p0 && work < 0 && air.temperature_K() > 1000))
        throw std::runtime_error("Adiabatic compression did not heat the charge");
    const auto compressed = air.temperature_K();
    const auto mix = Mixture<T>(air.species_kg());
    near(mix.thermalEntropyChange(500,compressed)-mix.R()*std::log(12.),1000,"Compression entropy drift");
    near(air.displace(v)+work, std::abs(work), "Net adiabatic work");
    near(air.energy_J()-u0, std::abs(work), "Energy after expansion");
    for (bool iso : {false,true}) {
        const auto liquid = iso ? liquidIsoOctane : liquidHeptane, vapor = iso ? isoOctane : heptane;
        Masses<T> m{T(.00077),T(.00023)};
        const T dose = m[liquid] = T(.00004);
        Charge<T> charge(m,v,600);
        const T initial = charge.energy_J(), mass = charge.mass_kg();
        charge.evaporate(liquid,dose);
        if (!(charge.temperature_K() < 600 && charge.species_kg()[vapor] == dose))
            throw std::runtime_error("Evaporation failed");
        near(charge.energy_J()-initial,std::abs(initial),"Evaporation heat counted twice");
        const auto burned = charge.burn(vapor,dose);
        const double heat = double(dose)*(iso ? 44.3e6 : 44.6e6);
        near(burned-dose,dose,"Incomplete insulated reaction");
        near(charge.energy_J()-initial-heat,heat,"Insulated reaction imbalance");
        near(charge.mass_kg()-mass,mass,"Reaction mass imbalance");
        near(Mixture<T>(charge.species_kg()).u(charge.temperature_K())*mass-initial-heat,heat,
             "Reaction temperature inconsistent with energy");
        const T before = charge.energy_J(), sink = air.energy_J();
        const T amount = mass/20;
        const T expected = amount*Mixture<T>(charge.species_kg()).h(charge.temperature_K());
        const T transported = charge.transferTo(air,amount);
        near(transported-expected,heat,"Missing flow work");
        near(charge.energy_J()-before+expected,heat,"Transfer source imbalance");
        near(air.energy_J()-sink-expected,heat,"Transfer receiver imbalance");
        const T wallCapacity = 5, wall = 350;
        const T q = (wall-charge.temperature_K())*T(.01);
        const T after = wall-q/wallCapacity;
        charge.addHeat(q);
        near(charge.energy_J()-before+expected+wallCapacity*(after-wall),heat,"Wall heat imbalance");
    }
}

template<class T>
void checkZones() {
    using namespace cycle;
    constexpr T eps = std::numeric_limits<T>::epsilon();
    for (T phi : {T(0),T(.85),T(1.35)}) {
        Masses<T> m{T(.00077),T(.00023)};
        const T fuel = m[isoOctane] = phi*m[oxygen]/oxygenRatio<T>(isoOctane);
        const T v = T(.0001);
        Charge<T> initial(m,v,680);
        TwoZone<T> zones(initial);
        T consumed = 0, work = 0;
        for (int i = 0; i <= 130; ++i) {
            const T volume = v*(1+T(.00004)*i*i);
            const T swept = initial.mass_kg()*(i == 0 ? T(1e-8) : i < 100 ? T(.01) : T(2));
            const T p = zones.pressure_Pa(), old = zones.volume_m3();
            const auto result = zones.advance(volume,swept);
            if (i > 100 && result.fuel_kg) throw std::runtime_error("Reburn after extinction");
            if (phi && i < 100) {
                if (!(zones.burned().kelvin > zones.unburned().kelvin && result.fuel_kg > 0 &&
                      std::abs(result.work_J-(p+zones.pressure_Pa())/2*(volume-old)) < 32*eps*100))
                    throw std::runtime_error("Flame kernel or boundary work failure");
            }
            work += result.work_J;
            consumed += result.fuel_kg;
            for (const auto* zone : {&zones.unburned(),&zones.burned()}) {
                if (!zone->volume_m3) {
                    if (zone->mass() || zone->energy_J) throw std::runtime_error("Phantom zone inventory");
                    continue;
                }
                const Mixture<T> mix(zone->kg);
                const T pressure = zone->mass()*mix.R()*zone->kelvin/zone->volume_m3;
                if (!(std::abs(pressure-zones.pressure_Pa()) < 16*eps*pressure &&
                      std::abs(mix.u(zone->kelvin)*zone->mass()-zone->energy_J)
                          < 64*eps*zone->mass()*mix.cp(zone->kelvin)*zone->kelvin))
                    throw std::runtime_error("Unequal zone pressure or inconsistent internal energy");
            }
            const auto inventory = zones.species_kg();
            if (!(std::abs(zones.volume_m3()-volume) < 16*eps*v &&
                  std::abs(zones.energy_J()-initial.energy_J()+work-consumed*heatingValue<T>(isoOctane)) < 512*eps*3000 &&
                  std::abs(inventory[isoOctane]+consumed-fuel) < 512*eps*m[oxygen] &&
                  std::abs(inventory[oxygen]+oxygenRatio<T>(isoOctane)*consumed-m[oxygen]) < 512*eps*m[oxygen] &&
                  std::abs(zones.unburned().mass()+zones.burned().mass()-initial.mass_kg()) < 512*eps*initial.mass_kg()))
                throw std::runtime_error("Two-zone balance failure");
        }
        if (!(std::abs(consumed-std::min(fuel,m[oxygen]/oxygenRatio<T>(isoOctane))) < 512*eps*m[oxygen] &&
              (phi ? !zones.unburned().mass() : !zones.burned().mass())))
            throw std::runtime_error("Incorrect limiting reactant");
    }
}

void checkFlame() {
    using namespace cycle;
    using Flame = PetrolFlame<double>;
    constexpr double gap = .015, dt = .00001, speed = 5, bore = .08;
    const FlameSpeed<double> prescribed{speed,0,0};
    Flame middle(bore,{{0,0,0}}), edge(bore,{{.032,0,0}});
    const auto travel = [&](Flame& flame) {
        flame.spark(0);
        int i = 0;
        while (flame.entrainedFraction() < 1 && i++ < 2000) flame.advance(dt,gap,prescribed);
        return i*dt;
    };
    const double centerTime = travel(middle), offsetTime = travel(edge);
    if (!(offsetTime > centerTime*1.6 &&
          std::abs(speed*centerTime-std::hypot(.04,gap)) < 2*speed*dt &&
          std::abs(speed*offsetTime-std::hypot(.072,gap)) < 8*speed*dt))
        throw std::runtime_error("Plug location did not determine flame travel");

    const double fuel = .00023/oxygenRatio<double>(isoOctane);
    Charge<double> charge({.00077,.00023,0,0,fuel},.0001,650);
    TwoZone<double> sample(charge);
    const auto estimate = [&](double residual,double piston,double jet) {
        return FlameSpeed<double>::estimate(sample.unburned(),sample.pressure_Pa(),residual,piston,jet,gap,bore);
    };
    const auto fast = estimate(0,8,50);
    if (!(fast.laminar_m_s > estimate(.15,8,50).laminar_m_s &&
          fast.turbulent_m_s > estimate(0,8,0).turbulent_m_s &&
          fast.turbulent_m_s > estimate(0,4,50).turbulent_m_s &&
          estimate(.5,8,50).laminar_m_s == 0))
        throw std::runtime_error("Incorrect dilution or turbulence response");
    const auto burn = [&](Flame flame,int delay) {
        TwoZone<double> zones(charge);
        flame.spark(0);
        double reacted = 0;
        int half = 0;
        for (int i = 0; i < 3000; ++i) {
            if (i == delay) flame.spark(1);
            const auto share = flame.advance(dt,gap,fast);
            reacted += zones.advance(charge.volume_m3(),zones.unburned().mass()*share).fuel_kg;
            if (reacted < fuel/2) ++half;
            if (!(reacted <= fuel*(1+1e-12) && flame.reactedFraction() <= flame.entrainedFraction() &&
                  std::abs(reacted/fuel-flame.reactedFraction()) < 1e-12))
                throw std::runtime_error("Double combustion or broken entrainment");
        }
        if (!(std::abs(reacted-fuel) < fuel*1e-11 &&
              std::abs(zones.energy_J()-charge.energy_J()-fuel*44300000) < 1e-7))
            throw std::runtime_error("Overlapping front heat imbalance");
        return half;
    };
    const int single = burn(Flame(bore,{{.012,0,0}}),-1);
    const int duplicate = burn(Flame(bore,{{.012,0,0},{.012,0,0}}),0);
    const int both = burn(Flame(bore,{{.012,0,0},{-.012,0,0}}),0);
    const int late = burn(Flame(bore,{{.012,0,0},{-.012,0,.001}}),120);
    if (!(single == duplicate && both < late && late < single))
        throw std::runtime_error("Multiple spark geometry or timing ignored");
    std::cout << "flame,center_s=" << centerTime << ",offset_s=" << offsetTime
              << ",half_ticks=" << single << ',' << both << ',' << late << std::endl;
}

template<class T>
void checkCylinderWall() {
    using namespace cycle;
    constexpr T eps = std::numeric_limits<T>::epsilon(), surface = T(.03);
    const auto coefficient = CylinderWall<T>::coefficient(T(.0005),T(1e5),T(3));
    const CylinderWall<T> liner(300,0,surface,7200,460,45);
    auto sampled = liner;
    sampled.sample(.00025);
    sampled.deposit(.01*sampled.capacity_J_K());
    sampled.sample(.00025);
    if (sampled.updates() != 1 || sampled.temperature_K() <= 300)
        throw std::runtime_error("Wall sampling delayed the energy ledger");
    sampled.sample(.00001);
    sampled.deposit(-.03*sampled.capacity_J_K());
    sampled.sample(.00001);
    if (sampled.updates() != 3) throw std::runtime_error("Wall feedback missed age or heat limit");
    if (!(std::abs(liner.capacity_J_K()-surface*T(.004)*7200*460) < 4*eps*500))
        throw std::runtime_error("Liner capacity does not follow material or area");
    const Masses<T> masses{T(.00077),T(.00023)};
    const CylinderWall<T> poor(300,0,surface,7200,460,1);
    const auto conductance = [&](const auto& wall,T area,T factor) {
        return wall.contact(masses,600,area,factor,T(.001)).coupling;
    };
    if (!(conductance(liner,surface,coefficient) > conductance(poor,surface,coefficient) &&
          conductance(liner,surface,coefficient) > conductance(liner,surface/2,coefficient) &&
          coefficient > CylinderWall<T>::coefficient(T(.0005),T(1e5),T(0))))
        throw std::runtime_error("Missing material, area or speed response");

    for (T start : {T(150),T(950)}) {
        Charge<T> gas(masses,T(.0005),start);
        CylinderWall<T> wall(300,2,surface,7200,460,45);
        const auto initial = gas.energy_J();
        const Mixture<T> mix(masses);
        T lo = std::min(start,T(300)), hi = std::max(start,T(300));
        for (int i = 0; i < 50; ++i) {
            const T t = (lo+hi)/2;
            if (gas.mass_kg()*mix.u(t)-initial+wall.capacity_J_K()*(t-300) > 0) hi = t;
            else lo = t;
        }
        for (int i = 0; i < 1000; ++i) {
            const auto h = CylinderWall<T>::coefficient(gas.volume_m3(),gas.pressure_Pa(),3);
            const auto heat = wall.exchange(wall.contact(masses,gas.temperature_K(),surface,h,T(.02)));
            const auto before = gas.energy_J();
            const auto metal = wall.energy_J();
            gas.addHeat(heat.unburned_J);
            wall.receive(heat);
            if (!(std::abs((gas.energy_J()-before)+(wall.energy_J()-metal)) < 8*eps*1000))
                throw std::runtime_error("Wall transfer not equal and opposite");
        }
        if (!(std::abs(gas.temperature_K()-lo) < 256*eps*1000 &&
              std::abs(wall.temperature_K()-lo) < 256*eps*1000 &&
              std::abs(gas.energy_J()-initial+wall.energy_J()) < 512*eps*1000))
            throw std::runtime_error("Gas/metal equilibrium or total energy drift");
    }
    const Masses<T> rich{T(.00077),T(.00023),0,0,T(.000065)};
    TwoZone<T> zones(Charge<T>(rich,T(.0001),600));
    zones.advance(T(.0001),T(.00025));
    CylinderWall<T> wall(800,100,surface,7200,460,45);
    const auto contact = [&](const auto& z) {
        return wall.contact(z.kg,z.kelvin,surface*z.volume_m3/zones.volume_m3(),coefficient,T(.0001));
    };
    const auto heat = wall.exchange(contact(zones.unburned()),contact(zones.burned()));
    const auto before = zones.energy_J();
    zones.advance(zones.volume_m3(),0,heat.unburned_J,heat.burned_J);
    wall.receive(heat);
    if (!(heat.unburned_J > 0 && heat.burned_J < 0 &&
          std::abs(zones.energy_J()-before+wall.energy_J()) < 64*eps*1000))
        throw std::runtime_error("Two-zone heat exchange did not balance");
}

void checkEvents(const std::filesystem::path& dir) {
    using namespace cycle;
    for (const char* name : {"two-stroke", "v12", "om352"}) {
        const auto d = engine_document::load<double>(dir / (std::string(name)+".xml"));
        EventSchedule schedule(d);
        const double turn = 2*std::numbers::pi;
        const double period = d.ignition.cycle_rad < 1.5*turn ? turn : 2*turn;
        const auto run = [&](int divisions) {
            std::vector<std::array<std::size_t,3>> trace;
            double elapsed = 0, angle = turn-.037, last = angle;
            const auto step = [&](double dt,double start,double finish) {
                if (!(dt > 0 && start == last && finish >= start)) throw std::runtime_error("Invalid substep");
                elapsed += dt;
                last = finish;
            };
            const auto record = [&](const Event& e, int direction) {
                if (direction != 1 || std::abs(std::remainder(last-e.phase_rad,e.period_rad)) > 1e-10)
                    throw std::runtime_error("Event not at phase boundary");
                trace.push_back({std::size_t(e.kind),e.component,e.circuit});
            };
            // Accelerate from rest, coast, stop and hold. Total travel is two cycles.
            for (auto [from,to] : {std::pair{0.,period}, {period,period}, {period,0.}, {0.,0.}})
                for (int k = 0; k < divisions; ++k)
                    angle = schedule.advance(angle,1./divisions,std::lerp(from,to,double(k)/divisions),
                                             std::lerp(from,to,double(k+1)/divisions),0,step,record);
            if (std::abs(elapsed-4) > 1e-10 || std::abs(angle-turn+.037-2*period) > 1e-10)
                throw std::runtime_error("Event splitter lost time or crank travel");
            const std::size_t expected = 4*(d.cams.size()+d.layout.cylinders.size()*
                                           (d.ignition.magnetos + unsigned(bool(d.diesel))));
            if (trace.size() != expected) throw std::runtime_error(std::string("Event count: ")+name);
            return trace;
        };
        if (run(1) != run(257)) throw std::runtime_error("Event order changed on refinement");
        const double edge = d.cams.front().opening_rad-d.cams.front().offset_rad;
        int hits = 0;
        const auto record = [&](const Event& e, int direction) {
            if (e.kind == Boundary::valveOpen && !e.component) hits += direction;
        };
        const auto idle = [](double,double,double) {};
        schedule.advance(edge-.1,.1,1,1,0,idle,record);
        schedule.advance(edge,1,0,0,0,idle,record);
        schedule.advance(edge,.1,1,1,0,idle,record);
        if (hits != 1) throw std::runtime_error("Stall duplicated an event");
        schedule.advance(edge+.1,.2,-1,-1,0,idle,record);
        if (hits) throw std::runtime_error("Reverse crossing lost");
    }
}

void checkDucts() {
    using namespace cycle;
    using Tube = Duct<double>;
    const auto fill = [](Tube& duct, double velocity, bool pulse) {
        for (std::size_t i = 0; i < duct.size(); ++i) {
            const double x = (double(i)+.5)/duct.size();
            const double density = 1.15*(1+(pulse ? .001*std::exp(-x*x/.005) : 0));
            const double v = duct.cell(i).volume;
            duct.set(i,Parcel<double>::from(Charge<double>({density*v*.77,density*v*.23},v,300),velocity));
        }
    };
    const auto balance = [](const Tube& duct, Parcel<double> before) {
        const auto after = duct.inventory();
        if (!(std::abs(after.mass()-before.mass()) <= 1e-13 &&
              std::abs(after.energy_J-before.energy_J) <= 1e-8 &&
              std::abs(after.momentum_Ns-before.momentum_Ns-duct.wallImpulse_Ns()) <= 1e-11))
            throw std::runtime_error("Duct conservation failure");
    };
    for (bool periodic : {true,false}) {
        Tube tube(.5,.001,periodic ? .001 : .002,20,periodic ? Tube::Ends::periodic : Tube::Ends::closed);
        const double speed = periodic ? 40 : 0;
        fill(tube,speed,false);
        const auto before = tube.inventory();
        tube.advance(.003);
        balance(tube,before);
        for (std::size_t i = 0; i < tube.size(); ++i)
            if (!(std::abs(tube.cell(i).gas.speed-speed) < 1e-9 &&
                  std::abs(tube.cell(i).gas.density-1.15) < 1e-10))
                throw std::runtime_error("Uniform duct state drift");
    }
    const auto echo = [&](double length) {
        Tube tube(length,.001,.001,std::size_t(length/.005));
        fill(tube,0,true);
        const auto initial = tube.inventory();
        const double oneWay = length/tube.cell(0).gas.sound;
        const double p0 = tube.cell(tube.size()-1).gas.pressure;
        double peak = 0, arrival = 0, farPeak = 0;
        tube.advance(2.4*oneWay,[&](double time) {
            farPeak = std::max(farPeak,tube.cell(tube.size()-1).gas.pressure-p0);
            const double pressure = tube.cell(0).gas.pressure-p0;
            if (time > 1.5*oneWay && pressure > peak) { peak = pressure; arrival = time; }
        });
        balance(tube,initial);
        if (!(farPeak > 5 && peak > 5 && std::abs(arrival/(2*oneWay)-1) < .02))
            throw std::runtime_error("Expected positive reflected pressure near 2L/a");
        return arrival;
    };
    const double shortTime = echo(.5), longTime = echo(1);
    std::cout << "duct_echo," << shortTime << ',' << longTime << '\n';
    if (std::abs(longTime/shortTime-2) > .04) throw std::runtime_error("Echo failed length scaling");
}

void checkResolution() {
    using namespace cycle;
    struct Echo {
        double time, pressure, us;
        std::size_t steps;
        bool qualifies(const Echo& reference) const {
            return std::abs(time/reference.time-1) <= .02 && std::abs(pressure/reference.pressure-1) <= .10;
        }
    };
    const auto run = []<class T = double>(std::size_t count,double maxStep,
                                            int coarsen = -1,int refine = -1,T spacing = 0) {
        Duct<T> tube(1.,T(.002),T(.002),count);
        for (std::size_t i = 0; i < count; ++i) {
            const double x = (double(i)+.5)/count;
            const double v = tube.cell(i).volume;
            const double mass = .32*v*(1+.001*std::exp(-x*x/.02));
            tube.set(i,Parcel<T>::from(Charge<T>({T(mass*.73),0,T(mass*.14),T(mass*.13)},T(v),1100)));
        }
        Echo result{};
        const double p0 = tube.cell(count-1).gas.pressure;
        const auto transit = 1/tube.cell(0).gas.sound;
        const auto start = Clock::now();
        double elapsed = 0;
        int tick = 0;
        while (elapsed < 2.4*transit) {
            if (tick == coarsen) tube = tube.resized(tube.countFor(spacing));
            if (tick == refine) tube = tube.resized(count);
            ++tick;
            const double step = std::min(maxStep,2.4*transit-elapsed);
            tube.advance(T(step),[&](double dt) {
                ++result.steps;
                const double excess = tube.cell(0).gas.pressure-p0;
                if (elapsed+dt > 1.5*transit && excess > result.pressure) {
                    result.pressure = excess;
                    result.time = elapsed+dt;
                }
            });
            elapsed += step;
        }
        result.us = elapsedUs(start);
        if (!(result.pressure > 0)) throw std::runtime_error("Missing exhaust echo");
        return result;
    };
    const auto reference = run(640,5e-7);
    const auto baseline = run(320,1e-6);
    const auto uniform = Parcel<double>::from(Charge<double>({.00073,0,.00014,.00013},.003125,1100));
    const auto exact = GasState<double>::read(uniform,.003125);
    if (!(std::abs(reference.time*exact.sound/2-1) < .002 &&
          std::abs(reference.pressure/(exact.pressure*.001)-1) < .01 &&
          baseline.qualifies(reference)))
        throw std::runtime_error("Hot duct reference did not converge to linear acoustics");
    std::cout << "mesh_reference," << reference.time << ',' << reference.pressure << ',' << reference.us << '\n';
    const auto sweep = [&]<class T>(T spacing) {
        double pressure = 0, time = 0;
        for (int a=5; a<=85; a+=5) for (int b=90; b<=145; b+=5) {
            const auto echo = run(40,20e-6,a,b,spacing);
            pressure = std::max(pressure,std::abs(echo.pressure/reference.pressure-1));
            time = std::max(time,std::abs(echo.time/reference.time-1));
        }
        std::cout << "switch_echo," << 8*sizeof(T) << ',' << std::ceil(T(1)/spacing) << ','
                  << time << ',' << pressure << ',' << (time <= .02 && pressure <= .10) << std::endl;
        if (spacing <= T(1)/38 && !(time <= .02 && pressure <= .10))
            throw std::runtime_error("Budget mesh missed reflected pulse limits");
    };
    for (int density : {40,38,31,30,20,2}) {
        sweep(1./density);
        sweep(1.f/density);
    }
    for (auto count : {20u,40u,80u,160u}) {
        for (auto cap : {20e-6,10e-6,5e-6}) {
            const auto echo = run(count,cap);
            std::cout << "mesh_result," << count << ',' << cap << ',' << echo.steps << ','
                      << echo.time/reference.time-1 << ',' << echo.pressure/reference.pressure-1 << ','
                      << echo.us << ',' << echo.qualifies(reference) << '\n';
            // Compare deterministic cell update counts, not noisy wall time.
            if (count == 20 && (echo.qualifies(reference) || echo.steps*count >= reference.steps*320))
                throw std::runtime_error("Under-resolved exhaust passed qualification");
            if (count >= 40 && (!echo.qualifies(reference) || !echo.qualifies(baseline)))
                throw std::runtime_error("Exhaust echo outside time or amplitude limits");
            if (count == 40 && cap == 20e-6 && echo.steps*count > 8000)
                throw std::runtime_error("Excessive updates for the smooth acoustic case");
        }
    }
}

template<class T>
void checkRemesh() {
    using namespace cycle;
    constexpr double eps = std::numeric_limits<T>::epsilon();
    const DuctProfile profile{{{0,.05},{.31,.028},{.48,.055},{1,.062}}};
    Duct<T> tube(T(.155),T(.002),T(.003),7,Duct<T>::Ends::closed,&profile);
    for (std::size_t i=0; i<tube.size(); ++i) {
        const auto v = tube.cell(i).volume;
        auto p = Parcel<T>::from(Charge<T>({T(.77)*v,T(.23)*v},v,T(320)));
        p.fresh_kg = T(.7)*v;
        tube.set(i,p);
    }
    const auto uniform = tube.resized(6);
    for (std::size_t i=0; i<uniform.size(); ++i)
        if (std::abs(uniform.cell(i).gas.density-1) > 20*eps)
            throw std::runtime_error("Profile volume lost on remesh");
    for (std::size_t i=0; i<tube.size(); ++i) {
        const T v = tube.cell(i).volume;
        auto p = Parcel<T>::from(Charge<T>({T(.7)*v,T(.15)*v,T(.01*i)*v},v,T(320+65*i)),T(15*i));
        p.fresh_kg = T(.1*i)*v;
        tube.set(i,p);
    }
    tube.advance(T(1e-6));
    const auto before = tube.inventory();
    const auto impulse = tube.wallImpulse_Ns();
    for (auto count : {6u,7u,4u,2u,13u,7u}) {
        tube = tube.resized(count);
        const auto after = tube.inventory();
        const auto close = [](T a,T b) { return std::abs(a-b) <= 64*std::numeric_limits<T>::epsilon()*std::abs(a); };
        for (unsigned j=0; j<speciesCount; ++j)
            if (!close(before.kg[j],after.kg[j])) throw std::runtime_error("Remesh changed species mass");
        if (!(close(before.momentum_Ns,after.momentum_Ns) && close(before.energy_J,after.energy_J) &&
              close(before.fresh_kg,after.fresh_kg) && tube.wallImpulse_Ns() == impulse && tube.size() == count))
            throw std::runtime_error("Remesh changed gas inventory or impulse");
    }
}

template<class T>
void checkDuctTransitions() {
    using namespace cycle;
    using Tube = Duct<T>;
    constexpr T tol = std::is_same_v<T,float> ? T(2e-5) : T(1e-12);
    Tube tube(T(.8),T(.002),T(.002),32,Tube::Ends::periodic);
    for (std::size_t i = 0; i < tube.size(); ++i) {
        const auto v = tube.cell(i).volume;
        const T m = v*(T(1)+T(.002)*std::sin(T(2)*std::numbers::pi_v<T>*T(i)/T(tube.size())));
        auto p = Parcel<T>::from(Charge<T>({m*T(.77),m*T(.23)},v,350),T(3));
        p.fresh_kg = m*T(.25);
        tube.set(i,p);
    }
    const auto verify = [&] {
        const auto before = tube.inventory();
        tube.advance(T(.003));
        const auto after = tube.inventory();
        if (!(std::abs(after.mass()-before.mass()) <= tol*before.mass() &&
              std::abs(after.energy_J-before.energy_J) <= tol*std::abs(before.energy_J) &&
              std::abs(after.momentum_Ns-before.momentum_Ns) <= tol*before.mass()*T(400) &&
              std::abs(after.fresh_kg-before.fresh_kg) <= tol*before.mass()))
            throw std::runtime_error("Periodic duct conservation failure");
        for (unsigned j = 0; j < speciesCount; ++j)
            if (std::abs(after.kg[j]-before.kg[j]) > tol*before.mass())
                throw std::runtime_error("Species drift across duct update");
        for (std::size_t i = 0; i < tube.size(); ++i) {
            const auto& c = tube.cell(i);
            const auto direct = GasState<T>::read(c.parcel,c.volume);
            if (!(std::abs(direct.pressure-c.gas.pressure) <= tol*direct.pressure &&
                  c.parcel.fresh_kg >= 0 && c.parcel.fresh_kg <= c.parcel.mass()))
                throw std::runtime_error("Invalid composition after duct transition");
        }
    };
    verify();
    // Replace part of the periodic gas by hot products after the initial
    // uniform-composition wave. The old heat capacities must not survive.
    for (std::size_t i = 0; i < tube.size()/2; ++i) {
        const T v = tube.cell(i).volume;
        tube.set(i,Parcel<T>::from(Charge<T>({T(.7)*v,0,T(.2)*v,T(.1)*v},v,1200)));
    }
    verify();
}

void checkFloatTransport() {
    using namespace cycle;
    std::array<GasCell<float>,19> cells{};
    for (unsigned i=0; i<cells.size(); ++i) {
        auto& c = cells[i];
        c.volume = .001f+i*.00001f;
        const float kelvin = (i%2 ? 1100.f : 310.f)+20*i;
        Masses<float> kg{.0007f,.0002f};
        kg[carbonDioxide+i%6] = .00001f*(i+1);
        c.parcel = Parcel<float>::from(Charge<float>(kg,c.volume,kelvin),float(i)*9-60);
        c.gas.kelvin = i < 16 ? kelvin+i*.25f : 1250.f;
    }
    const auto check = [&](const auto& result) {
        for (unsigned i=0; i<result.size(); ++i) {
            const auto& c = cells[i];
            const auto a = GasState<float>::read(c.parcel,c.volume,c.gas.kelvin);
            const auto& b = result[i].gas;
            if (a.density != b.density || a.speed != b.speed || a.pressure != b.pressure ||
                a.kelvin != b.kelvin || a.sound != b.sound || a.gamma != b.gamma)
                throw std::runtime_error("Single-precision transport differs from scalar recovery");
        }
    };
#ifdef CYCLE_AVX_RECOVERY
    if (cycle::detail::canBatch()) {
        auto probe = cells;
        for (unsigned j=0; j<2; ++j) {
            GasCell<float>* group[8];
            for (unsigned k=0; k<8; ++k) group[k] = &probe[2*k+j];
            if (!cycle::detail::recoverBatch(group,j != 0))
                throw std::runtime_error("Ordinary eight-cell group fell back");
        }
        check(std::span(probe).first<16>());
    }
#endif
    const auto test = [&] {
        auto result = cells;
        cycle::detail::StateBatch<float> batch;
        for (auto& c : result) batch.add(c);
        batch.finish();
        check(result);
        for (unsigned count=1; count<8; ++count) {
            result=cells;
            for (unsigned i=0; i<2*count; ++i) batch.add(result[i]);
            batch.finish();
            check(std::span(result).first(2*count));
        }
    };
    test();
    cells[0].gas.kelvin = 1001.f; // Mixed interval crossing in a complete group.
    test();
    cells[2].parcel.kg[steam] = -1.e-10f;
    try {
        test();
        throw std::runtime_error("Single-precision transport accepted negative mass");
    } catch (const std::invalid_argument&) {}
}

void checkBatchedTransport() {
    using namespace cycle;
    const auto compare = [](const GasCell<double>& a,const GasCell<double>& b) {
        const auto& x = a.gas;
        const auto& y = b.gas;
        if (x.density != y.density || x.speed != y.speed || x.pressure != y.pressure ||
            x.kelvin != y.kelvin || x.sound != y.sound || x.gamma != y.gamma ||
            a.parcel.kg != b.parcel.kg || a.parcel.momentum_Ns != b.parcel.momentum_Ns ||
            a.parcel.energy_J != b.parcel.energy_J || a.parcel.fresh_kg != b.parcel.fresh_kg)
            throw std::runtime_error("Batched gas state differs from scalar recovery");
    };
    // Alternate polynomial intervals, include a partial group, and force
    // cold dry air, out-of-bracket guesses and different Newton counts.
    std::array<GasCell<double>,19> cells{};
    const std::array<double,19> temperatures{310,1280,555,1380,420,1500,650,2100,180,999,
                                             1000,1001,203,5100,240,850,405,1780,730};
    for (unsigned i=0; i<cells.size(); ++i) {
        auto& c = cells[i];
        c.volume = .001+i*.00001;
        Masses<double> kg{.0007,.0002};
        if (temperatures[i] > 200) kg[carbonDioxide+i%6] = .00001*(i+1);
        c.parcel = Parcel<double>::from(Charge<double>(kg,c.volume,temperatures[i]),int(i)*9-60);
        c.gas.kelvin = i < 8 ? temperatures[i]+i*.25 : (i%2 ? 1100. : 305.);
    }
    auto expected = cells;
    for (auto& c : expected) c.gas = GasState<double>::read(c.parcel,c.volume,c.gas.kelvin);
#ifdef CYCLE_AVX_RECOVERY
    if (cycle::detail::canBatch()) {
        auto probe = cells;
        for (int j=0; j<2; ++j) {
            GasCell<double>* group[]{&probe[j],&probe[j+2],&probe[j+4],&probe[j+6]};
            if (!cycle::detail::recoverBatch(group,j != 0))
                throw std::runtime_error("Ordinary four-cell group fell back");
            for (int k=j; k<8; k+=2) compare(probe[k],expected[k]);
        }
    }
#endif
    cycle::detail::StateBatch<double> batch;
    for (auto& c : cells) batch.add(c);
    batch.finish();
    for (unsigned i=0; i<cells.size(); ++i) compare(cells[i],expected[i]);
    cells[6].parcel.kg[steam] = -1.e-10;
    try {
        for (int i=0; i<8; i+=2) batch.add(cells[i]);
        batch.finish();
        throw std::runtime_error("Invalid inventory accepted in batch");
    } catch (const std::invalid_argument&) {}

    using Network = ExchangeNetwork<double>;
    Network net;
    const auto inlet = net.volume(Charge<double>({.001,.0003},.001,520),true);
    const auto outlet = net.volume(Charge<double>({.0007,.0002},.001,370));
    for (unsigned i=0; i<5; ++i) {
        Duct<double> d(.16,.0003,.0004,5+i);
        for (unsigned j=0; j<d.size(); ++j) {
            const double v = d.cell(j).volume;
            d.set(j,Parcel<double>::from(Charge<double>({.7*v,.2*v,.01*v*j},v,390+j*8.)));
        }
        const auto ends = net.attach(std::move(d));
        net.connect(inlet,ends.left,.00015);
        net.connect(ends.right,outlet,.0002);
    }
    auto scalar = net;
    for (int k=0; k<30; ++k) {
        net.advance(.00005);
        scalar.advance(.00005,{},Network::Recovery::scalar);
        compare(net.cell(outlet),scalar.cell(outlet));
        for (unsigned i=0; i<net.runners().size(); ++i)
            for (unsigned j=0; j<net.runners()[i].size(); ++j)
                compare(net.runners()[i].cell(j),scalar.runners()[i].cell(j));
        for (unsigned i=0; i<net.connections().size(); ++i) {
            const auto& link = net.link(i);
            compare(net.cell(link.a),scalar.cell(link.a));
            compare(net.cell(link.b),scalar.cell(link.b));
            if (link.transferred_kg != scalar.link(i).transferred_kg ||
                link.jetImpulse_Ns != scalar.link(i).jetImpulse_Ns || net.wallImpulse_Ns()!=scalar.wallImpulse_Ns())
                throw std::runtime_error("Batched end state changed nozzle transfers");
        }
    }
}

void checkNetwork() {
    using namespace cycle;
    // A pressure-limited compressor between two small chambers with
    // simultaneous filling and discharge. The coarse prediction must
    // converge toward the two reference steps in either link order.
    const auto chamberFlow=[](bool adaptive,bool reverse,int steps) {
        ExchangeNetwork<float> circuit;
        const auto air=[](float density,float volume=.001f) {
            return Charge<float>({density*volume*.77f,density*volume*.23f},volume,300.f);
        };
        const auto inlet=circuit.volume(air(1.15f)),a=circuit.volume(air(1));
        const auto b=circuit.volume(air(1)),outlet=circuit.volume(air(.85f));
        Duct<float> runner(1,.001f,.001f,2);
        for (int j=0;j<2;++j) runner.set(j,Parcel<float>::from(air(1,runner.cell(j).volume)));
        circuit.attach(std::move(runner));
        if (!reverse) circuit.connect(inlet,a,.0005f);
        if (!reverse) circuit.connect(b,outlet,.0005f);
        const auto stage=circuit.connect(a,b,.005f);
        if (reverse) circuit.connect(b,outlet,.0005f);
        if (reverse) circuit.connect(inlet,a,.0005f);
        circuit.compressor(stage,1000,.72f);
        const auto start=circuit.inventory();
        DuctPhase<float> phase;
        phase.combineTransfers=phase.fastNozzles=adaptive;
        double work=0;
        for (int i=0;i<steps;++i) {
            circuit.advance(40e-6f/steps,phase);
            work+=circuit.link(stage).shaft_J;
        }
        const auto end=circuit.inventory();
        const auto moved=circuit.link(stage).transferred_kg;
        if (!(moved>0 && std::abs(end.mass()-start.mass())<2e-9f &&
              std::abs(work-1000*moved)<1e-9 &&
              std::abs(end.energy_J-start.energy_J-work)<3*std::numeric_limits<float>::epsilon()*std::abs(start.energy_J)))
            throw std::runtime_error("Compressor exchange lost mass or shaft work");
        return moved;
    };
    const auto regular=chamberFlow(false,false,1), split=chamberFlow(false,false,2);
    const auto predicted=chamberFlow(true,false,1);
    if (predicted!=chamberFlow(true,true,1) || std::abs(predicted-split)>=std::abs(regular-split))
        throw std::runtime_error("Compressor prediction depended on link order or worsened the split-step error");
    using Network = ExchangeNetwork<double>;
    const auto charge = [](double density,double volume = .001) {
        return Charge<double>({density*volume*.77,density*volume*.23},volume,480);
    };
    const auto flow = [&](double inlet,double outlet,bool reed) {
        Network net;
        const auto a = net.volume(charge(inlet),true), b = net.volume(charge(outlet),true);
        const auto id = net.connect(a,b,.001,.7,reed);
        net.advance(.00001);
        return net.link(id);
    };
    const auto sonic = flow(4,1,false), lower = flow(4,.3,false), reverse = flow(1,4,false);
    if (!(sonic.choked && lower.choked && sonic.transferred_kg > 0 &&
          sonic.transferred_kg == lower.transferred_kg && reverse.transferred_kg == -sonic.transferred_kg &&
          flow(1,4,true).transferred_kg == 0 && !flow(4,3.8,false).choked))
        throw std::runtime_error("Nozzle choking, reverse flow or reed failure");

    Network net;
    {
        Network equal;
        const auto a = equal.volume(charge(1.001,1e-5)), b = equal.volume(charge(1.,1e-5));
        const auto nozzle = equal.connect(a,b,.001);
        const double head = equal.cell(a).gas.pressure-equal.cell(b).gas.pressure;
        equal.advance(.00002);
        if (!(equal.link(nozzle).transferred_kg > 0 &&
              std::abs(equal.cell(a).gas.pressure-equal.cell(b).gas.pressure) < .01*head))
            throw std::runtime_error("Passive restriction overshot equilibrium");
    }
    const auto plenum = net.volume(charge(4,.00001));
    const auto branch = net.volume(charge(1));
    Duct<double> duct(.25,.001,.001,10);
    for (std::size_t i = 0; i < duct.size(); ++i)
        duct.set(i,Parcel<double>::from(charge(1,duct.cell(i).volume)));
    const auto ends = net.attach(std::move(duct));
    const auto valve = net.connect(plenum,ends.left,0,.7,true);
    const auto port = net.connect(plenum,branch,0,.7,true);
    net.connect(ends.right,branch,.0002);
    const auto before = net.inventory();
    net.advance(.0001);
    if (net.link(valve).transferred_kg || net.link(port).transferred_kg)
        throw std::runtime_error("Closed timing window leaked");
    net.opening(valve,.0005);
    net.opening(port,.0005);
    net.advance(.001);
    const auto after = net.inventory();
    const double withdrawn = net.link(valve).transferred_kg + net.link(port).transferred_kg;
    if (!(net.link(valve).transferred_kg > 0 && net.link(port).transferred_kg > 0 && withdrawn < .00004 &&
          std::abs(after.energy_J-before.energy_J) < 1e-8 &&
          std::abs(after.momentum_Ns-net.wallImpulse_Ns()) < 1e-10))
        throw std::runtime_error("Branch transfer budget");
    for (unsigned i = 0; i < speciesCount; ++i)
        if (!(std::abs(after.kg[i]-before.kg[i]) < 1e-13 && net.cell(plenum).parcel.kg[i] >= 0))
            throw std::runtime_error("Branch species balance");
    net.opening(port,0);
    const auto delivered = net.link(port).transferred_kg;
    net.advance(.0001);
    if (net.link(port).transferred_kg != delivered) throw std::runtime_error("Piston port did not close");
}

void checkExhaustGeometry(const std::filesystem::path& dir) {
    using namespace cycle;
    using namespace engine_document;
    for (auto file : {"two-stroke.xml","canal-launch.xml","continental-r975-c4.xml","om352.xml"}) {
        auto d = load<double>(dir/file);
        const auto inputs = d.resolve(d.design);
        const auto engine = d.assemble(d.design);
        const auto layout = engine.getEngineLayout();
        const auto& pipes = layout->pipes;
        if (inputs.exhaust.empty()) throw std::runtime_error("Missing exhaust capacity");
        for (const auto& [id,group] : inputs.exhaust) {
            double volume = 0;
            for (const auto& p : pipes) if (p.role == PipeRole::exhaust && p.pipeId == id) {
                for (std::size_t k = 1; k < p.path_m.size(); ++k) {
                    const auto& a = p.path_m[k-1];
                    const auto& b = p.path_m[k];
                    const double x = p.diameterAt_m(k-1), y = p.diameterAt_m(k);
                    volume += std::numbers::pi/12*std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2])*(x*x+x*y+y*y);
                }
            }
            if (std::abs(volume-group.volume_m3) > 1e-12)
                throw std::runtime_error("Exhaust gas and 3D geometry disagree");
            std::cout << "tube_volume," << file << ',' << id << ',' << volume*1000 << ','
                      << group.collector_m3*1000 << std::endl;
            if (d.scavenging) {
                const auto branch = std::ranges::find(inputs.runners,id,&ResolvedDrawing::Runner::owner);
                if (branch == inputs.runners.end()) throw std::runtime_error("Missing exhaust branch");
                const auto passage = branch->passages.front();
                const auto& profile = inputs.profiles.at(passage);
                if (std::abs(volume-.00065356137017) > 1e-12 || group.collector_m3 ||
                    profile.stations.size() != 9 || profile.stations[5].diameter_m != .068)
                    throw std::runtime_error("Lost two-stroke expansion chamber");
                const auto& shape = engine.getCycleGeometry()->ducts.at(passage);
                for (std::size_t count : {7,18,37}) {
                    Duct<double> duct(shape.length_m,shape.inlet_m2,shape.outlet_m2,count,
                                      Duct<double>::Ends::closed,&profile);
                    double sum = 0;
                    for (std::size_t i = 0; i < count; ++i) {
                        const double v = duct.cell(i).volume;
                        sum += v;
                        duct.set(i,Parcel<double>::from(Charge<double>({v},v,300)));
                    }
                    duct.advance(.00015);
                    if (std::abs(volume-sum) > 1e-14 || std::abs(duct.inventory().momentum_Ns) > 1e-12)
                        throw std::runtime_error("Mesh changed tube volume or disturbed still gas");
                }
            } else if (d.layout.cylinders.size() == 9) {
                const double expected = id ? .004188264943 : .005235331178;
                if (group.collector_m3 || std::abs(volume-expected) > 1e-12)
                    throw std::runtime_error("Radial stubs share a phantom collector");
            } else if (!(group.collector_m3 > 0 && group.collector_m3 < volume))
                throw std::runtime_error("Separate exhaust collector missing");
        }
        FiredCycle<double> motor(d,.025);
        const auto initial = motor.inventory();
        if (d.diesel) {
            auto truck = d;
            double added = 0;
            for (const auto tail : truck.tailpipes) {
                auto& link = truck.passages.at(tail);
                const auto air = link.to;
                auto silencer = truck.volumes.at(link.from);
                link.to = truck.volumes.size();
                silencer.charge.mass_kg *= .005/silencer.volume_m3;
                silencer.volume_m3 = .005;
                added += silencer.charge.mass_kg;
                truck.volumes.push_back(silencer);
                truck.passages.push_back({link.to,air,.002,.72});
            }
            FiredCycle<double> installed(truck,.025);
            if (std::abs(installed.inventory().mass()-initial.mass()-added) > 1e-14)
                throw std::runtime_error("Silencer gas was counted as outside air");
        }
        // A legacy capacity edit at unchanged density cannot add another
        // collector or alter a fully described set of exhaust pipes.
        auto legacy = d;
        for (const auto& [id,group] : inputs.exhaust) {
            legacy.volumes[id].volume_m3 *= 2;
            legacy.volumes[id].charge.mass_kg *= 2;
        }
        const auto compared = FiredCycle<double>(legacy,.025).inventory();
        if (std::abs(initial.mass()-compared.mass()) > 1e-14 ||
            std::abs(initial.energy_J-compared.energy_J) > 1e-10)
            throw std::runtime_error("Legacy capacity changed a complete exhaust inventory");
        for (int i = 0; i < 100; ++i) motor.advance(.00002,40,40,{0,0,false,false});
        auto delta = motor.inventory();
        delta.add(initial,-1);
        delta.add(motor.totals.boundary,-1);
        if (std::abs(delta.mass()-motor.totals.metered_kg) > 1e-12)
            throw std::runtime_error("Exhaust group lost or duplicated charge");
        if (d.scavenging) {
            const auto& r = *std::ranges::find(inputs.runners,d.exhaustPipes[0],&ResolvedDrawing::Runner::owner);
            const auto passage = r.passages.front();
            const double length = inputs.value({Quantity::ductLength,passage});
            d.physical.inputs.push_back({{Quantity::ductLength,passage},1.1*length,"m",Origin::userDefined,"test",true});
            const auto edited = d.assemble(d.design);
            const auto shape = edited.getEngineLayout();
            const auto& p = shape->pipes.at(r.route);
            const auto& old = pipes.at(r.route);
            if (p.path_m.front() != old.path_m.front() || p.path_m.back() != old.path_m.back() ||
                std::abs(p.length_m()-1.1*length) > 1e-9 ||
                std::abs(std::ranges::max(p.diameters_m)-.068) > 1e-12 ||
                std::abs(d.resolve(d.design).value({Quantity::ductVolume,passage})-
                         1.1*inputs.value({Quantity::ductVolume,passage})) > 1e-12)
                throw std::runtime_error("Length edit erased the chamber profile");
        }
    }
}

void checkRunners(const std::filesystem::path& dir, bool scavenged) {
    using namespace cycle;
    const auto d = engine_document::load<double>(dir / (scavenged ? "jacobsen-ge12b.xml" : "v12.xml"));
    const auto resolved = d.resolve(d.design);
    const auto geometry = d.assemble(d.design).getCycleGeometry();
    const auto& c = d.layout.cylinders.front();
    const auto chamber = c.chamberPipe;
    constexpr double turn = 2*std::numbers::pi;
    const double swept = std::numbers::pi/4*d.design.bore_m*d.design.bore_m*d.design.stroke_m;
    const double clearance = swept/(d.design.compressionRatio-1);
    const double caseMin = scavenged ? swept/(d.scavenging->compression-1) : 0;
    const auto casing = scavenged ? d.scavenging->crankcase : d.volumes.size();
    const double start = scavenged ? 0 : turn/2;
    RunnerNetwork<double> model;
    auto& gas = model.gas;
    std::vector<std::size_t> ids;
    for (std::size_t i = 0; i < d.volumes.size(); ++i) {
        const auto& v = d.volumes[i];
        const bool fresh = i == d.intake || i == casing;
        const double volume = i == casing ? caseMin+swept :
                              i == chamber ? geometry->volume_m3[0].at(start) :
                              resolved.exhaust.contains(i) ? resolved.exhaust.at(i).volume_m3 : v.volume_m3;
        // Closed rig. Trace only charge that started upstream of the piston.
        const double m = volume*(i == casing ? 1.25 : 1.);
        ids.push_back(gas.volume(Charge<double>({m*.77,m*.23},volume,
                                i == chamber && scavenged ? 1050. : 420.),v.reservoir || volume >= 1,fresh ? 1. : 0.));
    }
    const auto before = gas.inventory();
    model.connect(d,resolved,*geometry,ids,.025);
    const auto initial = gas.inventory();
    if (!(std::abs(initial.mass()-before.mass()) < 1e-13 && std::abs(initial.energy_J-before.energy_J) < 1e-8 &&
          std::abs(initial.fresh_kg-before.fresh_kg) < 1e-13 && model.allocated_m3[d.intake] > 0 &&
          std::abs(gas.cell(ids[d.intake]).volume + model.allocated_m3[d.intake]-d.volumes[d.intake].volume_m3) < 1e-13))
        throw std::runtime_error("Runner assembly duplicated charge or volume");
    for (const auto& link : model.links) gas.opening(*link,0);
    for (const auto& [tail,id] : model.extraOutlets) gas.opening(id,0);
    if (scavenged) gas.opening(*model.links[*d.scavenging->reed],d.passages[*d.scavenging->reed].area_m2);
    double work = 0, peak = 0;
    constexpr int steps = 4000;
    // At first BDC the V12 exhaust opens before the tagged intake.
    // Finish a second cycle so that charge has an exhaust stroke.
    for (int k = 1; k <= (scavenged ? steps : 2*steps); ++k) {
        const double phase = start+2*turn*k/steps;
        const double volume = geometry->volume_m3.front().at(phase);
        const double drop = (volume-clearance)/swept;
        work += gas.displace(ids[chamber],volume);
        if (scavenged) {
            work += gas.displace(ids[casing],caseMin+swept*(1-drop)-model.allocated_m3[casing]);
            model.openings(d,*geometry,phase,drop);
        } else {
            // Motor the first cylinder. Other cylinders stay isolated.
            for (std::size_t i = 0; i < 2; ++i)
                gas.opening(*model.links[d.cams[i].passage],geometry->valveArea_m2[i].at(phase));
        }
        gas.advance(2*turn/(steps*300.));
        peak = std::max(peak,gas.cell(ids[chamber]).gas.pressure);
    }
    const auto end = gas.inventory();
    const auto exhaust = scavenged ? *d.scavenging->exhaustPort : d.cams[1].passage;
    const double lost = gas.link(*model.links[exhaust]).fresh_kg;
    std::cout << "runners," << d.name << ',' << peak << ',' << work << ',' << lost << ','
              << end.energy_J-before.energy_J+work << std::endl;
    if (!(peak > 150000 && std::abs(end.energy_J-before.energy_J+work) < 1e-7 &&
          std::abs(end.momentum_Ns-gas.wallImpulse_Ns()) < 1e-10 &&
          std::abs(end.fresh_kg-before.fresh_kg) < 1e-12 && lost > 0 && lost < before.fresh_kg))
        throw std::runtime_error("Motored/scavenged runner balance failure");
    for (unsigned i = 0; i < speciesCount; ++i)
        if (!(std::abs(end.kg[i]-before.kg[i]) < 1e-12)) throw std::runtime_error("Runner species imbalance");
}

struct FiredResult {
    double metered, reacted, escaped, work, peak, ca50, elapsed, massError, energyError;
    unsigned spontaneous, sparks, extrapolated;
    bool converged(const FiredResult& ref) const {
        return std::abs(ca50-ref.ca50) <= 1 && std::abs(peak/ref.peak-1) <= .03 &&
               std::abs(work/ref.work-1) <= .03 && std::abs(metered/ref.metered-1) <= .03;
    }
};
enum class IgnitionCase { normal, off, hot, lean };
FiredResult fired(engine_document::BasicDocument<double> d, double rpm, double throttle,
                  double dt, int cycles, IgnitionCase mode = IgnitionCase::normal, double dx = .025, int warm = 0,
                  cycle::FiredCycle<double>::Walls walls = cycle::FiredCycle<double>::Walls::conducting) {
    using namespace cycle;
    const auto chamber = d.layout.cylinders.front().chamberPipe;
    if (mode == IgnitionCase::lean) for (auto& v : d.volumes) {
        auto& m = v.charge;
        m.inertGasFraction += m.gasFuelFraction*.8;
        m.gasFuelFraction *= .2;
    }
    if (mode == IgnitionCase::hot) {
        d.crankAngle_rad = 0;
        auto& m = d.volumes[chamber].charge;
        m.oxidizerTemperature_Kelvin = m.gasFuelTemperature_Kelvin = 1100;
        m.mass_kg *= 8;
    }
    using Model = FiredCycle<double>;
    // Keep the published phase 5 comparisons insulated. Exercise conducting
    // chambers separately in the ignition and fresh-charge regressions.
    Model engine(d,dx,Model::Initial::motored,walls);
    const double omega = rpm*std::numbers::pi/30;
    const double duration = cycles*(d.scavenging ? 2 : 4)*std::numbers::pi/omega;
    std::vector<std::pair<double,double>> history;
    history.reserve(std::size_t(duration/dt)+2);
    const FiredCycle<double>::Controls input{throttle,mode == IgnitionCase::lean ? .15 : .8,
                                             mode == IgnitionCase::normal || mode == IgnitionCase::lean};
    for (double t = 0; t < warm*duration/cycles; ) {
        const double step = std::min(dt,warm*duration/cycles-t);
        engine.advance(step,omega,omega,input);
        t += step;
    }
    engine.startWindow();
    const auto initial = engine.inventory();
    const double initialWall = engine.wallEnergy_J();
    const double supply = engine.fuelSupply_kg();
    const double impulse = engine.wallImpulse_Ns();
    history.emplace_back(engine.angle(),0);
    const auto start = Clock::now();
    for (double t = 0; t < duration; ) {
        const double step = std::min(dt,duration-t);
        engine.advance(step,omega,omega,input);
        t += step;
        history.emplace_back(engine.angle(),engine.cylinder(0).burned_kg);
    }
    const double elapsed = elapsedUs(start)/1000;
    const auto& sum = engine.totals;
    // Signed external transfers plus an independent stoichiometric posting.
    auto delta = engine.inventory();
    delta.add(initial,-1);
    delta.add(sum.boundary,-1);
    const double work = sum.work_J+sum.caseWork_J;
    const double wall = engine.wallEnergy_J()-initialWall;
    const double energy = delta.energy_J+wall+work-sum.compressor_J-sum.fuelEnergy_J-sum.burned_kg*44300000;
    const double mass = delta.mass()-sum.metered_kg;
    const double oxidizer = sum.burned_kg*(12.5*31.998/114.2285);
    const double products = sum.burned_kg+oxidizer;
    const double carbon = products*(8*44.0094)/(8*44.0094+9*18.01528);
    delta.kg[isoOctane] += delta.kg[liquidIsoOctane]+sum.burned_kg-sum.metered_kg;
    delta.kg[liquidIsoOctane] = 0;
    delta.kg[oxygen] += oxidizer;
    delta.kg[carbonDioxide] -= carbon;
    delta.kg[steam] -= products-carbon;
    double maxSpecies = 0;
    for (auto e : delta.kg) maxSpecies = std::max(maxSpecies,std::abs(e));
    const auto& first = engine.cylinder(0);
    const auto phasing = [&](double fraction) {
        const double target = first.burned_kg*fraction;
        if (!target || cycles != 1) return std::numeric_limits<double>::quiet_NaN();
        const auto after = std::lower_bound(history.begin(),history.end(),target,
                            [](const auto& step, double x) { return step.second < x; });
        const auto before = after-1;
        const double phase = std::lerp(before->first,after->first,
                                        (target-before->second)/(after->second-before->second));
        return std::remainder(phase+d.layout.cylinders.front().crankOffset_rad,
                              (d.scavenging ? 2 : 4)*std::numbers::pi)*180/std::numbers::pi;
    };
    const double ca50 = phasing(.5);
    FiredResult result{sum.metered_kg,sum.burned_kg,sum.exhaustFuel_kg,work,first.peak_Pa,
                       ca50,elapsed,mass,energy,sum.autoIgnitions,sum.sparks,sum.extrapolated};
    std::cout << "fired," << d.name << ',' << int(mode) << ',' << rpm << ',' << throttle << ',' << dt
              << ',' << cycles << ',' << dx << ',' << sum.metered_kg << ',' << sum.burned_kg << ','
              << sum.exhaustFuel_kg << ',' << work << ',' << first.peak_Pa << ',' << ca50 << ','
              << sum.autoIgnitions << ',' << sum.sparks << ',' << sum.extrapolated << ',' << mass << ','
              << energy << ',' << maxSpecies << ',' << elapsed << ',' << phasing(.1) << ',' << phasing(.9)
              << ',' << sum.compressor_J << ',' << sum.caseWork_J << ',' << first.residual << std::endl;
    const double flow = initial.mass()+sum.metered_kg+std::abs(sum.boundary.mass());
    if (!(std::abs(wall-sum.wallHeat_J) <= 1e-9+1e-10*std::abs(wall) &&
          std::abs(mass) <= 1e-14+1e-10*flow && maxSpecies <= 1e-14+1e-10*flow &&
          std::abs(energy) <= 1e-9+1e-10*(std::abs(initial.energy_J)+std::abs(work)+sum.burned_kg*44300000+
                                          std::abs(sum.boundary.energy_J)+sum.compressor_J) &&
          std::abs(delta.fresh_kg-sum.metered_kg+sum.reactedFresh_kg) < 1e-14+1e-10*flow &&
          std::abs(delta.momentum_Ns-engine.wallImpulse_Ns()+impulse+sum.boundary.momentum_Ns) < 1e-9 &&
          std::abs(supply-engine.fuelSupply_kg()-sum.metered_kg) < 1e-10))
        throw std::runtime_error("Fired-cycle balance failure");
    return result;
}

void checkPetrol(const std::filesystem::path& dir) {
    auto single = engine_document::load<double>(dir/"two-stroke.xml");
    const auto normal = fired(single,3000,.85,.00002,3);
    const auto off = fired(single,3000,.85,.00002,2,IgnitionCase::off);
    const auto lean = fired(single,3000,.85,.00002,2,IgnitionCase::lean);
    const auto hot = fired(single,1500,.85,.00002,1,IgnitionCase::hot);
    if (!(normal.metered > 0 && normal.reacted > 0 && normal.escaped > 0 && normal.sparks == 3 &&
          !off.sparks && !off.reacted && off.escaped > normal.escaped &&
          lean.sparks == 2 && !lean.reacted && lean.metered > 0 && lean.metered < off.metered &&
          !hot.sparks && hot.spontaneous && hot.reacted > 0))
        throw std::runtime_error("Scavenging, metering or ignition response failed");
    const auto v12 = fired(engine_document::load<double>(dir/"v12.xml"),1500,.45,.00002,1);
    if (!(v12.reacted > 0 && v12.metered > 0 && v12.sparks == 24 && v12.peak > 1e6))
        throw std::runtime_error("Fired four-stroke replay failed");
    single.crankAngle_rad = std::numbers::pi;
    const auto test = fired(single,3000,.45,.00002,1,IgnitionCase::normal,.025,2);
    const auto reference = fired(single,3000,.45,.000005,1,IgnitionCase::normal,.025,2);
    if (!test.converged(reference)) throw std::runtime_error("Scavenged charge changed on refinement");
}

template<class T>
void checkSpray(const DieselParameters<T>& p) {
    using namespace cycle;
    constexpr T eps = std::numeric_limits<T>::epsilon();
    constexpr T volume = T(.00009), dt = T(1.e-5);
    const auto test = [&](T initialT, T oxygenMass) {
        DieselSpray<T> spray;
        auto parcel = Parcel<T>::from(Charge<T>({T(.001)-oxygenMass,oxygenMass},volume,initialT));
        const auto initial = parcel;
        parcel.fresh_kg = parcel.mass();
        T burned = 0, evaporated = 0;
        bool delayed = false, limited = false;
        int ignitions = 0;
        for (int i = 0; i < 500; ++i) {
            const T t = GasState<T>::read(parcel,volume).kelvin;
            const auto result = spray.advance(p,parcel,volume,t,dt,i ? T(0) : p.fullDose_kg,T(0),true);
            evaporated += result.evaporated_kg;
            burned += result.burned_kg;
            if (result.ignited) ++ignitions;
            delayed |= !burned && evaporated > 0 && spray.induction() > 0 && spray.induction() < 1;
            limited |= burned > 0 && burned < evaporated && parcel.kg[oxygen] > 0;
            if (!(parcel.kg[oxygen] >= 0 && parcel.kg[heptane] >= 0 &&
                  burned <= oxygenMass/oxygenRatio<T>(heptane)*(1+128*eps) &&
                  std::abs(parcel.energy_J-initial.energy_J-burned*heatingValue<T>(heptane)) < 1024*eps*3000 &&
                  std::abs(spray.liquid_kg()+parcel.kg[heptane]+burned-p.fullDose_kg) < 1024*eps*p.fullDose_kg))
                throw std::runtime_error("Diesel spray mass, oxygen or reaction energy failure");
        }
        if (initialT < 400) {
            if (ignitions || evaporated || burned) throw std::runtime_error("Cold spray autoignited");
        } else if (!(delayed && limited && ignitions == 1 && burned > 0))
            throw std::runtime_error("Diesel delay or mixing phase missing");
        return burned;
    };
    test(300,T(.00023));
    const auto full = test(900,T(.00023)), starved = test(900,T(.000015));
    if (!(full > p.fullDose_kg/2 && starved < full/5)) throw std::runtime_error("Diesel oxygen response");
}

void checkDiesel(const std::filesystem::path& dir) {
    using namespace cycle;
    auto d = engine_document::load<double>(dir/"om352.xml");
    checkSpray(*d.diesel);
    checkSpray(*engine_document::load<float>(dir/"om352.xml").diesel);
    d.crankAngle_rad = -std::numbers::pi/2;
    const auto run = [&](bool spark) {
        FiredCycle<double> engine(d,.025,FiredCycle<double>::Initial::motored);
        const double omega = 1600*std::numbers::pi/30;
        for (int i = 0; i < 900; ++i)
            engine.advance(.00002,omega,omega,{1.,1.,spark});
        const auto& sum = engine.totals;
        if (!(sum.metered_kg > 0 && sum.burned_kg > 0 && sum.burned_kg < sum.metered_kg &&
              !sum.sparks && sum.autoIgnitions > 0))
            throw std::runtime_error("No compression ignition during delivery");
        return std::array{sum.metered_kg,sum.burned_kg,sum.work_J,engine.pressure_Pa(0)};
    };
    if (run(false) != run(true)) throw std::runtime_error("Diesel responded to the spark switch");
}

using DieselRig = cycle::FiredCycle<double>;

void checkDieselWindow(const DieselRig& engine, cycle::Parcel<double> initial, double wallBefore,
                       double wallImpulseBefore = 0) {
    using namespace cycle;
    const auto& sum = engine.totals;
    auto delta = engine.inventory();
    delta.add(initial,-1);
    delta.add(sum.boundary,-1);
    const double mass = delta.mass()-sum.metered_kg;
    const double metal = engine.wallEnergy_J()-wallBefore-sum.linerHeat_J+sum.rejected_J;
    const double heat = sum.burned_kg*44600000;
    const double energy = delta.energy_J+metal+sum.work_J-sum.fuelEnergy_J-heat;
    const double fuel = delta.kg[heptane]+delta.kg[liquidHeptane]+sum.burned_kg-sum.metered_kg;
    const double flow = initial.mass()+sum.metered_kg+std::abs(sum.boundary.mass());
    const double oxygenUsed = sum.burned_kg*11*31.998/100.2019;
    const double products = sum.burned_kg+oxygenUsed;
    const double co2 = products*(7*44.0094)/(7*44.0094+8*18.01528);
    const double species = std::max({std::abs(delta.kg[nitrogen]),std::abs(delta.kg[oxygen]+oxygenUsed),
                                     std::abs(delta.kg[carbonDioxide]-co2),std::abs(delta.kg[steam]+co2-products)});
    // Both external reservoirs are stationary 0D nodes. No axial momentum
    // crosses that boundary. The network counts the jet reactions at walls.
    const double momentum = delta.momentum_Ns+sum.boundary.momentum_Ns-engine.wallImpulse_Ns()+wallImpulseBefore;
    if (!(std::abs(mass) <= 1e-14+1e-10*flow && std::abs(fuel) <= 1e-14+1e-10*flow &&
          species <= 1e-14+1e-10*flow && std::abs(momentum) <= 1e-9 &&
          std::abs(metal-sum.wallHeat_J) <= 1e-9+1e-10*std::abs(metal) &&
          std::abs(energy) <= 1e-9+1e-10*(std::abs(initial.energy_J)+std::abs(sum.work_J)+
                                        std::abs(sum.boundary.energy_J)+std::abs(metal)+heat)))
        throw std::runtime_error("Diesel mass, fuel or thermal balance failure");
}

void checkDieselStart(const std::filesystem::path& dir) {
    const auto d = engine_document::load<double>(dir/"om352.xml");
    const auto& p = *d.diesel;
    constexpr double rpmPerRad = 30/std::numbers::pi;
    const auto run = [&](double dt, double duration) {
        cycle::ShaftCycle<double> shaft(d,.025,d.crankSpeed_rad_s,false);
        const auto& engine = shaft.charge();
        const auto initial = engine.inventory();
        double omega = d.crankSpeed_rad_s;
        const auto& starter = *d.starter;
        double minimum = engine.gasTemperature_K(0), rpm600 = 0, firstFire = 0;
        double torque = 0, heatAt47ms = 0, torqueAtRelease = 0;
        bool engaged = true;
        if (omega != 0 || engine.angle() != 0 || engine.wallEnergy_J() ||
            std::abs(minimum-298.15) > 1e-8 || std::abs(engine.pressure_Pa(0)-101325) > 2000)
            throw std::runtime_error("Expected the original cold OM 352 at rest");
        double input = 0, losses = 0;
        for (int i = 1; i <= int(std::lround(duration/dt)); ++i) {
            const double rpm = omega*rpmPerRad;
            if (engaged && rpm >= starter.noLoadSpeed_rpm) {
                engaged = false;
                torqueAtRelease = torque;
            }
            const double drive = engaged ? starter.stallTorque_Nm*(1-rpm/starter.noLoadSpeed_rpm) : 0.;
            const double before = engine.angle();
            const auto work = shaft.advance(dt,{0.,1.,false,true},{drive});
            omega = shaft.speed_rad_s();
            if (!(omega > 0)) throw std::runtime_error("OM 352 stalled during cold start");
            torque = work.indicated_J/(engine.angle()-before);
            input += work.drive_J;
            losses += work.friction_J+work.accessories_J;
            minimum = std::min(minimum,engine.gasTemperature_K(0));
            if (i == int(std::lround(.047/dt)))
                heatAt47ms = engine.cylinder(0).linerHeat_J-engine.cylinder(0).wall.energy_J()-engine.cylinder(0).rejected_J;
            if (!firstFire && engine.totals.burned_kg > 0) firstFire = i*dt;
            if (!rpm600 && omega*rpmPerRad >= 600) rpm600 = i*dt;
        }
        checkDieselWindow(engine,initial,0);
        if (std::abs(engine.totals.indicated_J()+input-losses-shaft.kinetic().total()) > 1e-7)
            throw std::runtime_error("Cold start lost shaft work");
        std::cout << "cold_start," << dt << ',' << duration << ',' << minimum << ',' << heatAt47ms
                  << ',' << firstFire << ',' << rpm600 << ',' << omega*rpmPerRad << ','
                  << engine.totals.metered_kg << ',' << engine.totals.burned_kg << ','
                  << engine.wallEnergy_J() << std::endl;
        if (!(minimum > 100 && minimum < 200 && heatAt47ms > 0 && firstFire > .047 &&
              firstFire < rpm600 && rpm600 < duration && !engaged && torqueAtRelease > 0 &&
              engine.totals.sparks == 0 && engine.totals.autoIgnitions > 0))
            throw std::runtime_error("Unassisted diesel start failed");
        if (duration > .5 && std::abs(omega*rpmPerRad-p.idle_rpm) > .10*p.idle_rpm)
            throw std::runtime_error("Diesel governor did not hold idle after starter release");
        return std::array{minimum,heatAt47ms,firstFire,rpm600};
    };
    const auto base = run(.00002,.55), fine = run(.00001,.30);
    if (!(std::abs(base[0]-fine[0]) < .2 && std::abs(base[1]-fine[1]) < .01 &&
          std::abs(base[2]-fine[2]) < .0005 && std::abs(base[3]-fine[3]) < .001))
        throw std::runtime_error("Cold start changed on timestep refinement");

    // At rest the first volume change can be smaller than one float
    // increment. Check the actual host precision through engagement,
    // firing and release against the double replay at the same step.
    const auto host = engine_document::load<float>(dir/"om352.xml");
    cycle::ShaftCycle<float> model(host,.025f,0,false);
    bool engaged = true;
    double first = 0, crossing = 0;
    constexpr double dt = .00002;
    for (int i = 1; i <= 27500; ++i) {
        const double rpm = model.speed_rad_s()*rpmPerRad;
        if (rpm >= host.starter->noLoadSpeed_rpm) engaged = false;
        const double drive = engaged ? host.starter->stallTorque_Nm*(1-rpm/host.starter->noLoadSpeed_rpm) : 0.;
        model.advance(dt,{0,1,false,true},{drive});
        if (!first && model.charge().totals.burned_kg > 0) first = i*dt;
        if (!crossing && model.speed_rad_s()*rpmPerRad >= 600) crossing = i*dt;
    }
    const double rpm = model.speed_rad_s()*rpmPerRad;
    std::cout << "cold_float," << first << ',' << crossing << ',' << rpm << std::endl;
    if (!(std::abs(base[2]-first) < .0005 && std::abs(base[3]-crossing) < .001 &&
          std::abs(rpm-p.idle_rpm) < .10*p.idle_rpm && std::abs(model.temperatures().residual_J(model.charge())) < 1e-7))
        throw std::runtime_error("Cold start changed with host precision");
    // At rest tiny pressure changes can reverse the crank within one
    // tick. Exercise the full solver independently of neutral sleep.
    for (int i=0;i<=50;++i) {
        cycle::ShaftCycle<float> cold(host,.025f,0,false);
        cold.setAtmosphere({float(101.325-i*.25),15});
        for (int step=0;step<100;++step) {
            const auto work=cold.advance(dt,{0,1,false,false,0,false});
            if (!std::isfinite(cold.speed_rad_s()) || !(std::abs(work.hubResidual())<1e-10))
                throw std::runtime_error("Unpowered crank failed near rest under changing pressure");
        }
    }
    cycle::ShaftCycle<float> reverse(host,.025f,.005,false);
    const auto reversal = reverse.advance(dt,{0,0,false,false},{-450});
    if (!(reverse.speed_rad_s() < 0 && reversal.friction_J > 0 && std::abs(reversal.hubResidual()) < 1e-10))
        throw std::runtime_error("Lost shaft work through zero speed");
    for (const auto* name : {"v12.xml","two-stroke.xml"}) {
        const auto petrol = engine_document::load<float>(dir/name);
        cycle::ShaftCycle<float> test(petrol,.025f,0,false);
        const auto step = test.advance(dt,{.25f,.85f},{100});
        if (!(test.speed_rad_s() > 0 && std::abs(step.hubResidual()) < 1e-9))
            throw std::runtime_error("Initial petrol step lost shaft work at rest");
    }
}

void checkOverrun(const std::filesystem::path& dir) {
    using namespace cycle;
    auto d = engine_document::load<double>(dir/"om352.xml");
    const auto& p = *d.diesel;
    const auto setting = [&](double rpm) { return DieselSpray<double>::rack(p,rpm,1,1,true); };
    if (!(setting(p.rated_rpm) == 1 && setting((p.rated_rpm+p.cutoff_rpm)/2) == .5 &&
          setting(p.cutoff_rpm) == 0 && setting(0) == 0))
        throw std::runtime_error("Diesel pump governor did not limit delivery");
    d.crankAngle_rad = -std::numbers::pi/2;
    ManualGear gearbox;
    gearbox.currentGear = 3;
    const double ratio = gearbox.ratio(false)*garage::catalogue.front().finalDrive;
    const double wheel = 1600*std::numbers::pi/(30*ratio);
    const double omega = wheel*ratio;
    d.ratio = ratio;
    ShaftCycle<double> shaft(d,.025,omega,true,DieselRig::Initial::motored);
    const auto& engine = shaft.charge();
    double crankWork = 0;
    const auto drive = [&](double angle, bool enabled) {
        crankWork = 0;
        const double finish = engine.angle()+angle;
        while (engine.angle() < finish-1e-12) {
            const double dt = std::min(.00002,(finish-engine.angle())/omega);
            crankWork += shaft.hold(dt,{1.,1.,false,enabled}).brake_J;
        }
    };
    // Cut halfway through an open pump stroke, leaving a charged gallery.
    drive(-engine.angle()-p.advance_rad+.5*p.duration_rad,true);
    const auto residual = engine.inventory();
    const double supply = engine.fuelSupply_kg(), wall = engine.wallEnergy_J(), impulse = engine.wallImpulse_Ns();
    shaft.startWindow();
    drive(.5*p.duration_rad,false);
    if (engine.totals.metered_kg || engine.fuelSupply_kg() != supply)
        throw std::runtime_error("Diesel pump completed a cancelled injection");
    drive(4*std::numbers::pi,false);
    checkDieselWindow(engine,residual,wall,impulse);
    const double burned = engine.totals.burned_kg;
    if (!(burned > 0 && burned <= residual.kg[liquidHeptane]+residual.kg[heptane] &&
          !engine.totals.metered_kg && engine.fuelSupply_kg() == supply))
        throw std::runtime_error("Diesel overrun lost or created residual fuel");
    const auto before = engine.inventory();
    const double startWall = engine.wallEnergy_J(), startImpulse = engine.wallImpulse_Ns();
    shaft.startWindow();
    drive(4*std::numbers::pi,false);
    checkDieselWindow(engine,before,startWall,startImpulse);
    const double wheelTorque = crankWork/(4*std::numbers::pi/ratio);
    std::cout << "overrun," << burned << ',' << engine.totals.work_J << ',' << wheelTorque << std::endl;
    if (!(wheelTorque < 0 && engine.totals.work_J < 0 && !engine.totals.metered_kg &&
          engine.fuelSupply_kg() == supply))
        throw std::runtime_error("In-gear overrun lost pumping or shaft resistance");
}

void dieselSweep(const std::filesystem::path& dir) {
    using namespace cycle;
    std::cout << std::setprecision(10)
              << "engine,rpm,dt_s,delivered_kg,burned_kg,netFuelOut_kg,storedFuel_kg,chemical_J,"
                 "netGasIn_J,wall_J,deltaU_J,indicated_J,error_J,peak_Pa,wall_ms,us_per_tick\n";
    auto d = engine_document::load<double>(dir/"om352.xml");
    d.crankAngle_rad = 3*std::numbers::pi;
    constexpr int cycles = 5;
    for (double rpm : {1600.,2800.}) {
        const double omega = rpm*std::numbers::pi/30;
        const double duration = cycles*120/rpm;
        const auto run = [&](double dt) {
            DieselRig engine(d,.025,DieselRig::Initial::motored);
            const auto advance = [&] {
                const int ticks = int(std::ceil(duration/dt));
                for (int i = 0; i < ticks; ++i)
                    engine.advance(std::min(dt,duration-i*dt),omega,omega,{1.,1.,false,true});
                return ticks;
            };
            advance();
            const auto initial = engine.inventory();
            const double wall = engine.wallEnergy_J(), impulse = engine.wallImpulse_Ns();
            const double supply = engine.fuelSupply_kg();
            engine.startWindow();
            const auto start = Clock::now();
            const int ticks = advance();
            const double elapsed = elapsedUs(start);
            checkDieselWindow(engine,initial,wall,impulse);
            const auto& sum = engine.totals;
            auto delta = engine.inventory();
            delta.add(initial,-1);
            const double fuelOut = -sum.boundary.kg[heptane];
            const double stored = delta.kg[liquidHeptane]+delta.kg[heptane];
            const double chemical = sum.burned_kg*44600000;
            const double in = sum.boundary.energy_J+sum.fuelEnergy_J;
            const double residual = delta.energy_J+sum.wallHeat_J+sum.work_J-in-chemical;
            if (!(sum.burned_kg > 0 && sum.work_J > 0 && !sum.sparks &&
                  std::abs(supply-engine.fuelSupply_kg()-sum.metered_kg) < 1e-9))
                throw std::runtime_error("Diesel sweep lost supply or combustion");
            std::cout << "OM352," << rpm << ',' << dt << ',' << sum.metered_kg << ',' << sum.burned_kg
                      << ',' << fuelOut << ',' << stored << ',' << chemical << ',' << in << ',' << sum.wallHeat_J
                      << ',' << delta.energy_J << ',' << sum.work_J << ',' << residual << ','
                      << engine.cylinder(0).peak_Pa << ',' << elapsed/1000 << ',' << elapsed/ticks << std::endl;
            return std::array{sum.metered_kg,sum.burned_kg,sum.work_J,engine.cylinder(0).peak_Pa};
        };
        const auto base = run(.00002), fine = run(.00001);
        for (std::size_t i = 0; i < base.size(); ++i)
            if (!(std::abs(base[i]/fine[i]-1) <= .03))
                throw std::runtime_error("Diesel timestep comparison exceeded 3 percent");
    }
}

void checkTimeline(const std::filesystem::path& dir) {
    using namespace cycle;
    using namespace std::chrono_literals;
    truck_view::FramePacing clock;
    float served = clock.advance(.24f);
    for (int i = 0; i < 120; ++i) served += clock.advance(.016f);
    if (clock.skipped_s || clock.deferred > 1e-5f || std::abs(served-2.16f) > 1e-5f)
        throw std::runtime_error("Road clock lost a presentation stall");
    const auto d = engine_document::load<double>(dir/"two-stroke.xml");
    const auto run = [&](Time cadence, bool transfer) {
        TimedShaft<double> motor(d,.025,240,true);
        const bool audio = cadence != 2ms;
        if (audio) motor.record(1./25000);
        double lastSample = -1;
        std::size_t heard = 0;
        auto owner = motor.handoff(motor.owner(),Owner::stand);
        motor.submit(owner,0ns,{{.3,.86},{1,.1,5}});
        motor.submit(owner,3005us,{{.65,.9},{2,.25,9}});
        motor.submit(owner,13ms,{{.4,.85},{1,.2,7}});
        motor.submit(owner,13ms,{{.55,.88},{1,.4,8}});
        motor.submit(owner,41001us,{{.1,.9,false,false},{.5,-.1,8}});
        std::vector<std::array<double,5>> samples;
        Exchange sum;
        Time requested{};
        for (int i = 1; i <= 30; ++i) {
            const auto target = i*2ms;
            if (cadence == 347us && i == 11) motor.record(1./48000);
            if (cadence == 347us && i == 21) motor.mute();
            while (requested < target) {
                requested = std::min(requested+cadence,Time(target));
                sum.add(motor.advanceTo(owner,requested));
                if (transfer && requested == cadence) {
                    const auto previous = owner;
                    owner = motor.handoff(owner,Owner::vehicle);
                    owner = motor.handoff(owner,Owner::stand);
                    // The previous stand lease must stay invalid even after
                    // the engine has returned to the same host.
                    try {
                        motor.advanceTo(previous,target);
                        throw std::runtime_error("Old stand stepped after handoff");
                    } catch (const std::logic_error&) {}
                    owner = motor.handoff(owner,Owner::vehicle);
                }
            }
            const auto& gas = motor.state().charge();
            if (audio && (cadence != 347us || i <= 20)) {
                const auto block = motor.takeExhaust();
                block.render([&](const ExhaustPoint& point) {
                    if (!(point.time_s > lastSample && point.pressure_kPa > 0 &&
                          std::isfinite(point.flow_kg_s) && point.flow_kg_s == point.firstBank_kg_s))
                        throw std::runtime_error("Unordered exhaust or duplicate single-bank flow");
                    lastSample = point.time_s;
                    ++heard;
                });
            }
            samples.push_back({gas.angle(),motor.state().speed_rad_s(),gas.pressure_Pa(0),
                               gas.totals.work_J,gas.totals.metered_kg});
            if (motor.simulated() != target || sum.elapsed != target)
                throw std::runtime_error("Host lost time");
        }
        try {
            motor.submit(owner,40ms,{});
            throw std::runtime_error("Accepted late control");
        } catch (const std::invalid_argument&) {}
        if (audio && (heard < 1459 || heard > 1501))
            throw std::runtime_error("Unexpected sample count across rate switch");
        if (sum.steps != 3002 || std::abs(sum.crank_Nms-.0604955) > 1e-12 ||
            std::abs(sum.shaft_Nms+.01209975) > 1e-12 || !std::isfinite(sum.work_J))
            throw std::runtime_error("Boundary load impulse changed");
        return std::pair{samples,sum.work_J};
    };
    const auto reference = run(2ms,false);
    for (auto cadence : {347us,1321us}) {
        const auto actual = run(cadence,true);
        if (actual.first != reference.first || std::abs(actual.second-reference.second) > 1e-11)
            throw std::runtime_error("Predictive host cadence changed the trajectory");
    }

    auto road = engine_document::load<float>(dir/"danube-t4.xml");
    road.crankSpeed_rad_s = 120;
    auto engine = road.assemble(road.design);
    auto direct = road.assemble(road.design);
    engine.setHostInterval(125us);
    CombustionEngine<float>::HostInput input;
    input.throttle = .45f;
    input.mixture = .9f;
    input.crank_Nm = 50.f;
    input.shaft_Nm = -20.f;
    input.air = Atmosphere{};
    input.airSpeed_m_s = 7.f;
    direct.setHostInput(input);
    Exchange expected;
    for (int i = 0; i < 16; ++i) {
        direct.evolveState(.000125f);
        const auto reaction = direct.mountReaction();
        for (int k = 0; k < 3; ++k) {
            expected.force_Ns[k] += reaction.force[k]*.000125;
            expected.moment_Nms[k] += reaction.torque[k]*.000125;
        }
    }
    const auto roadLoad = engine.advanceVehicle(2ms,input);
    if (roadLoad.steps != 16 || roadLoad.elapsed != 2ms ||
        roadLoad.force_Ns != expected.force_Ns || roadLoad.moment_Nms != expected.moment_Nms ||
        engine.getCranckshaftRPM() != direct.getCranckshaftRPM() ||
        std::abs(roadLoad.shaft_Nms+.04) > 1e-12)
        throw std::runtime_error("Chassis load does not integrate each mount sample");
    const auto atHandoff=engine.getSimulatedTime_s();
    engine.startWorkThread();
    try {
        engine.advanceVehicle(2ms,input);
        throw std::runtime_error("Stand and chassis stepped simultaneously");
    } catch (const std::logic_error&) {}
    // Thread launch can take longer than a fixed sleep on a loaded
    // host. Wait for observed progress, keeping the step checks below.
    const auto deadline=std::chrono::steady_clock::now()+2s;
    while (engine.isWorkThreadRunning() && engine.getSimulatedTime_s()==atHandoff &&
           std::chrono::steady_clock::now()<deadline)
        std::this_thread::sleep_for(1ms);
    engine.stopWorkThread();
    const auto stand = engine.takeStandExchange();
    const auto after = engine.advanceVehicle(2ms,input);
    if (!stand.steps || stand.elapsed != stand.steps*125us || engine.takeStandExchange().steps ||
        after.elapsed != 2ms || std::abs(engine.getSimulatedTime_s()-
            std::chrono::duration<double>(stand.elapsed+4ms).count()) > 1e-10)
        throw std::runtime_error("Stand handoff skipped or repeated an interval");
}

void checkDrawingRollback(const std::filesystem::path& path,bool brakeTest) {
    using namespace std::chrono_literals;
    const auto file=path.filename().string();
    const auto original = engine_document::load<float>(path);
    auto reference = original.assemble(original.design);
    if(brakeTest) {
        // A controlled brake checks the drawing and shaft in isolation.
        // It does not establish a self-start or qualify a vehicle host.
        constexpr double speed=1200*std::numbers::pi/30;
        cycle::ShaftCycle<float> bench(original,.025f,speed,true,cycle::FiredCycle<float>::Initial::motored);
        const auto initial=bench.charge().angle();
        double brake=0;
        for(int i=0;i<5000;++i)
            brake+=bench.hold(.00002,{.6f,.8f,true,true}).brake_J;
        const auto& gas=bench.charge();
        if(!(gas.angle()>initial && std::isfinite(brake) &&
             std::isfinite(gas.totals.indicated_J()) && !reference.getSimulatedTime_s()))
            throw std::runtime_error("Predictive shaft failed the controlled load check");
        std::cout<<"predictive_brake,"<<file<<','<<bench.ductCells()<<','<<brake<<'\n';
    } else {
        cycle::TimedShaft<> motor(original,.025f,180,true,20us,cycle::FiredCycle<float>::Initial::motored);
        const auto lease = motor.owner();
        motor.submit(lease,0ns,{{.65f,.85f,true,true},{0,0,20},{},true});
        cycle::EngineScheduler::Request request;
        request.controlled = true;
        cycle::EngineScheduler scheduler(50,65,100ms);
        const auto plan = scheduler.plan(std::span{&request,1},0ns,2ms,1ns,1);
        const auto initial = motor.state().ductCells();
        // An impossible deadline exercises the production default
        // independently of scheduling noise or processor speed.
        for (int i=1; i<=61; ++i)
            cycle::EngineScheduler::runMotor(motor,lease,plan.modes[0],i*2ms,1ns);
        if (motor.state().ductCells() >= initial || !motor.state().charge().totals.metered_kg)
            throw std::runtime_error("Default interactive scheduling did not scale a running engine");
    }
    // Rollback starts with the original file. Never transfer hot
    // charges or learned history into the legacy assembly.
    const auto drawing = engine_document::load<float>(path);
    auto restored = drawing.assemble(drawing.design);
    const auto compare = [&] {
        if (restored.getCranckshaftRPM() != reference.getCranckshaftRPM() ||
            restored.getFuelTank_kg() != reference.getFuelTank_kg() ||
            restored.getSimulatedTime_s() != reference.getSimulatedTime_s())
            throw std::runtime_error("Cold rollback changed shaft, tank or time");
        for (std::size_t i=0; i<original.volumes.size(); ++i)
            if (restored.getPipeComponentState(i).getPressure_kPa() !=
                reference.getPipeComponentState(i).getPressure_kPa())
                throw std::runtime_error("Cold rollback changed gas state");
    };
    compare();
    for (auto* engine : {&reference,&restored}) {
        engine->setCrankingDrive(25.f,4000.f);
        for (int i=0; i<2500; ++i) engine->evolveState(.00002f);
    }
    compare();
    std::cout << "cold_rollback," << file << ',' << restored.getCranckshaftRPM() << std::endl;
}

void checkColdRollback(const std::filesystem::path& dir,bool allStock=false) {
    std::size_t failures=0;
    for (const auto name:engine_document::stockNames) {
        if(!allStock && name!="om352" && name!="v12") continue;
        const auto file=std::string(name)+".xml";
        try {
            checkDrawingRollback(dir/file,allStock);
        } catch(const std::exception& e) {
            if(!allStock) throw;
            ++failures;
            std::cerr<<file<<": "<<e.what()<<'\n';
        }
    }
    if(failures) throw std::runtime_error("One or more stock predictive drawings failed");
}

void checkPresentation(const std::filesystem::path& dir) {
    using namespace cycle;
    using namespace std::chrono_literals;
    auto d = engine_document::load<float>(dir/"v8.xml");
    d.crankSpeed_rad_s = 180;
    d.crankAngle_rad = 6.24f;
    const auto run = [&](bool audio, bool vary) {
        auto engine = d.assemble(d.design);
        engine.setHostInterval(40us);
        // Start both inertias at matched speed, avoiding a cold clutch
        // engagement that would slow the crank before the first frame.
        engine.setClutchEngaged(false);
        engine.getCrankshaft()->setSpeed_rad_s(d.crankSpeed_rad_s);
        engine.getDriveshaft()->setSpeed_rad_s(d.crankSpeed_rad_s/d.ratio);
        engine.setClutchEngaged(true);
        engine.recordPerformance(d.intake);
        ScenePlayback<float> playback;
        auto initial = engine.getSceneState(d.exhaustPipes,d.tailpipes);
        playback.present(initial,0);
        std::vector<std::array<double,5>> history;
        std::size_t sampleCount = 0;
        for (int i = 0; i < 50; ++i) {
            if (audio && (i == 0 || (vary && i == 20)))
                engine.startExhaustRecording({d.exhaustPipes[0],d.exhaustPipes[1]},
                    {d.tailpipes[0],d.tailpipes[1]}, i ? 1./48000 : 1./25000);
            if (audio && vary && i == 40) engine.stopPressureRecording();
            CombustionEngine<float>::HostInput input;
            input.throttle = i < 20 ? .8f : .45f;
            input.mixture = .9f;
            input.crank_Nm = 50.f;
            const auto part = vary ? (i%2 ? 520us : 1160us) : 2ms;
            engine.advanceVehicle(part,input);
            if (part != 2ms) engine.advanceVehicle(2ms-part,{});
            const auto totals = engine.performanceTotals();
            const auto p = engine.getPipeComponentState(d.layout.cylinders[0].chamberPipe).getPressure_kPa();
            history.push_back({totals.time,p,engine.getCrankshaft()->getAngle_rad(),totals.work,totals.fuel});
            if (audio) {
                std::vector<float> pressure, flow;
                sampleCount += engine.takeRecordedPressureSamples(pressure,&flow);
                if (pressure.size() != flow.size()) throw std::runtime_error("Mismatched exhaust channels");
            }
            if (!vary || i%3 == 0) {
                auto scene = engine.getSceneState(d.exhaustPipes,d.tailpipes);
                const double native = scene.crankshaftAngle_rad;
                playback.present(scene,scene.time_s-.001);
                if (i == 0 && !(initial.crankshaftAngle_rad > 6 && native < 1 &&
                                scene.crankshaftAngle_rad > 0 && scene.crankshaftAngle_rad < native))
                    throw std::runtime_error("Render interpolation reversed at wraparound");
                const auto& c = scene.layout->cylinders.front();
                const auto wrist = c.pistonPinDistance_m(scene.crankshaftAngle_rad);
                const auto drop = .5f+(c.rodLength_m-wrist)/c.stroke_m;
                if (std::abs(scene.pistonDrop.front()-drop) > 1e-5f ||
                    std::abs(scene.valveLift_m.front()-scene.layout->valves.front().lift_m(scene.crankCycleAngle_rad)) > 1e-6f)
                    throw std::runtime_error("Displayed piston or valve detached from the crank");
            }
        }
        if (audio && (sampleCount < 2499 || sampleCount > 2922))
            throw std::runtime_error("Legacy recording lost samples");
        if (!(history.back()[4] > 0 && std::abs(history.back()[3]) > 0))
            throw std::runtime_error("Presentation test needs fuel and load");
        return history;
    };
    const auto muted = run(false,false);
    if (muted != run(true,false) || muted != run(true,true))
        throw std::runtime_error("Presentation altered pressure, phase, work or fuel");
    ExhaustStream signal(0,1e-5,3);
    signal.capture({0,110,-1,-.4},{.00005,90,1,.4});
    auto batch = signal.take();
    double previous = -2;
    batch.render([&](const ExhaustPoint& sample) {
        if (sample.flow_kg_s <= previous || sample.flow_kg_s >= 0)
            throw std::runtime_error("Signed exhaust reversal lost");
        previous = sample.flow_kg_s;
    });
    if (batch.count != 3 || signal.dropped() != 3)
        throw std::runtime_error("Recording overflow changed the sample clock");
}

void checkWorkers(const std::filesystem::path& dir) {
    using namespace cycle;
    using namespace std::chrono_literals;
    using Pool = EngineWorkers<double>;
    using Motor = TimedShaft<double>;
    const auto d = engine_document::load<double>(dir/"v12.xml");
    {
        Motor rig(d,.025,180,true,20us,FiredCycle<double>::Initial::motored,true);
        const auto& gas = rig.state().charge();
        const auto stock = gas.inventory();
        const auto p0 = gas.pressure_Pa(0);
        const auto air = Atmosphere::altitude(2000);
        const auto inlet = d.passages[d.throttle].from;
        rig.submit(rig.owner(),0ns,{{.6,.85},{0,0,40},40.,false,air,.08});
        rig.advanceTo(rig.owner(),0ns);
        const auto& outside = gas.volume(inlet).gas;
        if (stock.mass() != gas.inventory().mass() || stock.energy_J != gas.inventory().energy_J ||
            p0 != gas.pressure_Pa(0) || std::abs(outside.pressure-1000.*air.pressure_kPa) > .01 ||
            std::abs(outside.kelvin-air.kelvin()) > 1e-6)
            throw std::runtime_error("Atmosphere step reset the charge or missed the intake");
        const auto initialPitch = rig.pitchOffset_rad();
        const auto x = rig.advanceTo(rig.owner(),2ms);
        if (initialPitch == rig.pitchOffset_rad() || !x.propeller_Nms || !x.thrust_Ns || x.elapsed != 2ms)
            throw std::runtime_error("Rig did not apply pitch, inflow and air");
    }
    const auto run = [&](unsigned count, unsigned threads) {
        Pool workers(threads);
        auto disc = std::make_shared<PropellerAirflowCoupling>();
        std::vector<std::unique_ptr<Motor>> motors;
        std::vector<Pool::Group> groups;
        for (unsigned i = 0; i < count; ++i) {
            auto& m = *motors.emplace_back(std::make_unique<Motor>(d,.025,180,true,20us,
                FiredCycle<double>::Initial::motored,true));
            const auto previous = m.owner();
            const auto lease = m.handoff(previous,Owner::vehicle);
            if (count == 1) {
                try {
                    m.connectPropeller(previous,disc,d.hubX_m);
                    throw std::runtime_error("Old owner attached a propeller");
                } catch (const std::logic_error&) {}
                m.connectPropeller(lease,disc,d.hubX_m);
            }
            m.submit(lease,0ns,{{.4+.12*i,.85},{0,0,20},20.});
            m.submit(lease,20ms,{{.45+.12*i,.85},{0,0,28},28.});
            if (i == 1) m.submit(lease,40ms,{{0,0,false,false},{0,0,95},95.});
            groups.push_back({{{&m,lease}}});
        }
        auto repeated = groups;
        repeated.push_back(groups.front());
        try {
            workers.advance(repeated,2ms);
            throw std::runtime_error("Worker accepted duplicate lease");
        } catch (const std::logic_error&) {}
        if (motors.front()->simulated() != 0ns) throw std::runtime_error("Partial worker dispatch");
        std::vector<std::array<double,9>> rows;
        std::vector<double> fuelAtCut(count);
        double windmillWork = 0, windmillTorque = 0;
        for (int step = 1; step <= 30; ++step) {
            const auto target = step*2ms;
            const auto loads = workers.advance(groups,target);
            for (unsigned i = 0; i < count; ++i) {
                const auto& m = *motors[i];
                const auto& gas = m.state().charge();
                const auto& x = loads[i][0];
                if (m.simulated() != target || x.elapsed != 2ms || x.steps != 100)
                    throw std::runtime_error("Worker skipped a flight interval");
                rows.push_back({gas.angle(),m.state().speed_rad_s(),gas.pressure_Pa(0),
                    gas.totals.metered_kg,gas.totals.burned_kg,gas.totals.work_J,
                    x.thrust_Ns,x.propeller_Nms,x.work_J});
                if (step == 20) fuelAtCut[i] = gas.totals.metered_kg;
                if (step > 20 && i == 1) {
                    windmillWork += x.work_J;
                    windmillTorque += x.propeller_Nms;
                }
            }
        }
        if (count == 1) {
            // The uncoupled four-engine comparison below also checks that
            // publishing loads alone cannot change prescribed flight inflow.
            PropellerAirflowCoupling::DiscLoads loads;
            std::uint64_t version=0;
            if (!disc->readLoads(loads,version) || version<2 || loads.time_s<.055 ||
                loads.hubX_m!=float(d.hubX_m) || loads.axialForce_N.empty() ||
                loads.axialForce_N.size()!=loads.tangentialForce_N.size() ||
                !std::ranges::any_of(loads.axialForce_N,[](float x){ return std::isfinite(x) && x!=0; }))
                throw std::runtime_error("Missing single V12 annular airflow loads");
            auto& m=*motors.front();
            try {
                m.connectPropeller(m.owner(),nullptr,d.hubX_m);
                throw std::runtime_error("Reattached a running propeller");
            } catch (const std::logic_error&) {}
        }
        if (count == 4) {
            std::cout << "flight_load_rig," << threads << ',' << windmillWork << ',' << windmillTorque;
            for (unsigned i = 0; i < count; ++i) {
                const double change = motors[i]->state().charge().totals.metered_kg-fuelAtCut[i];
                std::cout << ',' << change;
                if (i == 1 ? change != 0 : !(change > 0)) throw std::runtime_error("Coupled fuel controls");
            }
            std::cout << std::endl;
            if (!(windmillWork < 0 && windmillTorque > 0 && fuelAtCut[0] < fuelAtCut[2] &&
                  fuelAtCut[2] < fuelAtCut[3])) throw std::runtime_error("Missing back-drive or throttle response");
        }
        return rows;
    };
    const auto solo = run(1,1);
    const auto four = run(4,1);
    if (solo != run(1,4) || four != run(4,2) || four != run(4,4))
        throw std::runtime_error("Worker count changed engine results");
    for (std::size_t step = 0; step < solo.size(); ++step)
        if (solo[step] != four[4*step]) throw std::runtime_error("Independent flight loads interacted");

    const auto single = engine_document::load<double>(dir/"two-stroke.xml");
    Motor a(single,.025,120,true), b(single,.025,100,true);
    int samples = 0;
    Pool::Group pair{{{&a,a.owner()},{&b,b.owner()}},100us,
        [&](Time at, std::span<const double> speed, std::span<double> load) {
            if (a.simulated() != at || b.simulated() != at || at != samples++*100us)
                throw std::runtime_error("Asynchronous coupling boundary");
            load[0] = .01*(speed[0]-speed[1]);
            load[1] = -load[0];
        }};
    const auto result = Pool(2).advance(std::span{&pair,1},2ms);
    if (samples != 20 || result[0][0].shaft_Nms >= 0 ||
        result[0][0].shaft_Nms != -result[0][1].shaft_Nms)
        throw std::runtime_error("Lost shaft coupling impulse");
}

void checkScheduling(const std::filesystem::path& dir) {
    using namespace cycle;
    using namespace std::chrono_literals;
    using Scheduler = EngineScheduler;
    using Mode = Scheduler::Mode;
    using Request = Scheduler::Request;
    Scheduler scheduler(50,65,100ms);
    // Recorded durations are test inputs here. Do not rely on the CPU's
    // current speed to choose which engines should fit in the budget.
    std::array<Request,12> field{};
    for (auto& r : field) {
        r.adaptive = false; // qualification workload
        r.distance_m = 100;
        r.averageReady = true;
        r.history.observe(Mode::full,400us,2ms);
        r.history.observe(Mode::average,5us,2ms);
    }
    for (unsigned i = 0; i < 4; ++i) field[i].controlled = true;
    field[4].distance_m = 10;
    field[5].distance_m = 8;
    field[6].distance_m = 10;
    field[6].history.rates = {};
    field[6].history.observe(Mode::full,200us,2ms);
    field[6].history.observe(Mode::average,5us,2ms);
    field[7].traffic = true;
    field[8].inactive = field[8].isolated = field[8].stopped = true;
    field[9].inactive = field[9].isolated = true; // still turning
    field[10].stand = true;
    field[11].inactive = field[11].coupled = true;
    const auto plan = scheduler.plan(field,0ns,2ms,1100us,3);
    const std::vector<std::size_t> order{0,1,2,3,10,11,6,4,5,8,9};
    // With only 300 us free on each worker the two 400 us candidates
    // cannot run. There is still room for the 200 us candidate.
    if (plan.order != order || plan.protectedCount != 6 || plan.modes[7] != Mode::traffic ||
        plan.modes[8] != Mode::passive || plan.modes[9] != Mode::average || plan.modes[6] != Mode::full ||
        plan.modes[5] != Mode::average || plan.predictedProtected != 800us)
        throw std::runtime_error("Crowded field scheduling failed");
    const auto spare = scheduler.plan(field,0ns,2ms,1500us,3);
    if (spare.order[6] != 5 || spare.order[7] != 6 || spare.order[8] != 4)
        throw std::runtime_error("Proximity or measured cost ignored");
    const auto overload = scheduler.plan(field,0ns,2ms,300us,3);
    if (overload.predictedProtected <= 300us || overload.modes[11] != Mode::full ||
        std::ranges::count(overload.modes,Mode::full) != 6)
        throw std::runtime_error("Predicted overload lowered protected fidelity");
    auto r = field[4];
    const auto mode = [&](Time at) { return scheduler.plan(std::span{&r,1},at,2ms,1ms,1).modes[0]; };
    for (Mode last : {Mode::full,Mode::average}) {
        r.history.last = last;
        for (int i = 0; i < 20; ++i) {
            r.distance_m = i%2 ? 51 : 64;
            if (mode(200ms+i*2ms) != last) throw std::runtime_error("Fidelity chatter");
        }
        r.distance_m = last == Mode::full ? 66 : 49;
        if (mode(99ms) != last || mode(100ms) == last) throw std::runtime_error("Fidelity dwell failed");
    }
    r.controlled = true;
    if (mode(1ms) != Mode::full) throw std::runtime_error("Seat change waited for dwell");
    r.controlled = false;
    r.coupled = true;
    if (mode(1ms) != Mode::full) throw std::runtime_error("Tow waited for dwell");
    r.coupled = r.averageReady = false;
    if (mode(1ms) != Mode::full) throw std::runtime_error("Missing average fabricated");

    // Exercise all three physical paths under a deliberately impossible
    // deadline. The towed diesel receives work from the output, ignition
    // and fuel cut. The reduced single drives a small external brake.
    const auto truck = engine_document::load<double>(dir/"om352.xml");
    TimedShaft<double> tow(truck,.025,160,true,20us,FiredCycle<double>::Initial::motored);
    const double initialEnergy = tow.state().kinetic().total();
    tow.submit(tow.owner(),0ns,{{0,0,false,false},{0,-200}});
    auto d = engine_document::load<double>(dir/"two-stroke.xml");
    d.physical.inputs.push_back({{engine_document::Quantity::journalStart},90,"degC",
                                engine_document::Origin::userDefined,"parking fixture",true});
    ShaftCycle<double> parked(d,.025,0,false);
    ShaftCycle<double> running(d,.025,100*std::numbers::pi,true,FiredCycle<double>::Initial::motored);
    const FiredCycle<double>::Controls input{.65,.85};
    const ShaftCycle<double>::Load brake{0,1,20};
    for (int i = 0; i < 6000; ++i) running.hold(.00002,input,brake);
    CycleAverage<double> mean(running,input,brake,.00002);
    auto reduced = mean.capture(running,input);
    std::array scene{field[7],field[8],field[4],field[11]};
    EngineWorkers<double> pool(2);
    Exchange exchange;
    constexpr int windows = 40;
    for (int n = 0; n < windows; ++n) {
        const auto report = scheduler.advance(pool,scene,n*2ms,2ms,1ns,[&](std::size_t id, Mode fidelity) {
            if (id == 3 && fidelity == Mode::full) exchange.add(tow.advanceTo(tow.owner(),(n+1)*2ms));
            else if (id == 2 && fidelity == Mode::average) mean.advance(reduced,running,input,.002,brake);
            else if (id == 1 && fidelity == Mode::passive) parked.passive(.002);
            else throw std::runtime_error("Traffic scheduled or wrong fidelity selected");
        });
        if (report.protectedDeficit <= 0ns || report.deficit < report.protectedDeficit ||
            report.costs[3] <= 0ns || report.costs[0] != 0ns)
            throw std::runtime_error("Hidden protected deadline miss");
    }
    const auto& gas = tow.state().charge();
    const auto& stats = scheduler.counters;
    const auto losses = gas.totals.indicated_J()-exchange.work_J-(tow.state().kinetic().total()-initialEnergy);
    std::cout << "crowd," << stats.protectedMissed << ',' << stats.protectedBacklog.count() << ','
              << exchange.work_J << ',' << gas.totals.work_J << ',' << reduced.metered_kg << std::endl;
    if (!(stats.missed == windows && stats.protectedMissed == windows && stats.protectedBacklog > 0ns &&
          exchange.elapsed == windows*2ms && exchange.steps == windows*100 && exchange.work_J < 0 &&
          exchange.shaft_Nms > 0 && !gas.totals.metered_kg && !gas.totals.burned_kg &&
          gas.totals.work_J < 0 && losses > 0 && initialEnergy-exchange.work_J > tow.state().kinetic().total() &&
          reduced.metered_kg > 0 && reduced.output_J > 0 && reduced.heat_J > 0 &&
          parked.temperatures().journal_K() < 363.15 && !parked.charge().totals.metered_kg))
        throw std::runtime_error("Scheduled overload lost work, heat or simulation time");
}

void checkTickBudget() {
    using namespace cycle;
    using namespace std::chrono_literals;
    for (int i=0; i<=500; ++i) {
        const float g=1.1f+.001f*i;
        const double gamma=g;
        const double critical=std::pow(2/(gamma+1),gamma/(gamma-1));
        if (std::abs(ExchangeNetwork<float>::sonicRatio(g)-critical)>3e-7)
            throw std::runtime_error("Critical nozzle pressure ratio drift");
        for (int j=0; j<=500; ++j) {
            const float ratio=.5f+.001f*j;
            const double head=-std::expm1((gamma-1)/gamma*std::log(double(ratio)));
            if (std::abs(ExchangeNetwork<float>::jetHead(ratio,g)-head)>3e-7)
                throw std::runtime_error("Nozzle enthalpy drop drift");
        }
    }
    TickBudget ticks;
    for (int expected : {2,4,5,10}) {
        const auto initial=ticks.stride();
        for (int i=0; i<29; ++i) ticks.observe(3ms,2ms,2ms,180);
        if (ticks.stride()!=initial) throw std::runtime_error("Premature tick increase");
        ticks.observe(3ms,2ms,2ms,180);
        if (ticks.stride()!=expected) throw std::runtime_error("Overload did not increase tick");
    }
    for (int i=0; i<60; ++i) ticks.observe(1800us,2ms,2ms,180);
    if (ticks.stride()!=10) throw std::runtime_error("Tick changed in dead band");
    auto fast=ticks;
    fast.observe(3ms,2ms,2ms,400);
    if (fast.stride()!=5) throw std::runtime_error("Crank angle bound ignored");
    for (int expected : {5,4,2,1}) {
        for (int i=0; i<30; ++i) ticks.observe(1ms,2ms,2ms,180);
        if (ticks.stride()!=expected) throw std::runtime_error("Spare capacity did not refine tick");
    }
    Timeline<int> clock;
    auto lease=clock.owner();
    clock.submit(lease,57us,1);
    clock.submit(lease,57us,2);
    int control=0;
    Time at{};
    const auto advance=[&](Time target) {
        return clock.advanceTo(lease,target,[&](int value) {
            if (at!=57us || value!=control+1) throw std::runtime_error("Tick lost an ordered control");
            control=value;
        },[&](double dt,Exchange&) {
            at+=std::chrono::round<Time>(std::chrono::duration<double>(dt));
        },[&]{ return control ? 1 : 10; });
    };
    const auto first=advance(199us);
    lease=clock.handoff(lease,Owner::vehicle);
    const auto last=advance(2ms);
    if (control!=2 || first.longestTick!=57us || first.elapsed!=180us || last.longestTick!=20us ||
        first.elapsed+last.elapsed!=2ms || at!=2ms || clock.simulated()!=at)
        throw std::runtime_error("Adaptive clock shifted an event or discarded fractional time");
}

void checkAdaptive(const std::filesystem::path& dir, bool mesh = false) {
    checkTickBudget();
    using namespace cycle;
    using namespace std::chrono_literals;
    using Motor = TimedShaft<>;
    using Mode = EngineScheduler::Mode;
    const auto d = engine_document::load<float>(dir/"v12.xml");
    Motor motor(d,.025f,2000*std::numbers::pi/30,true,20us,FiredCycle<float>::Initial::motored,true);
    const auto lease = motor.owner();
    const Motor::Input input{{.45f,.85f,true,true},{0,0,20},20.f,true,Atmosphere::altitude(0),0.f};
    motor.submit(lease,0ns,input);
    auto reference = motor;
    EngineScheduler scheduler(50,65,100ms);
    if (motor.state().ductCells() != 180) throw std::runtime_error("Unexpected stock V12 mesh");
    std::array<EngineScheduler::Request,2> requests{};
    for (auto& r : requests) r.controlled = true;
    requests[1].coupled = true;
    const auto plan = scheduler.plan(requests,0ns,2ms,2ms,2);
    if (plan.protectedCount != 2 || plan.modes[0] != Mode::adaptive || plan.modes[1] != Mode::full)
        throw std::runtime_error("Adaptive scheduling lost protection or coupled integration");

    // At variable speed, keep the 200 us ceiling but shorten individual
    // ticks to sample the same phase on successive revolutions.
    {
        auto freeShaft = motor;
        auto freeInput = input;
        freeInput.holdSpeed = false;
        freeShaft.submit(lease,0ns,freeInput);
        auto strict = freeShaft;
        freeShaft.adaptive(lease);
        Exchange trace;
        for (int i=1; i<=70; ++i) {
            const auto part = freeShaft.advanceTo(lease,i*2ms);
            if (i==1 && (part.steps!=100 || freeShaft.state().ductCells()!=180))
                throw std::runtime_error("Initial flight input lost full resolution");
            if (i==8 && freeShaft.state().ductCells()!=48)
                throw std::runtime_error("Flight overload failed to reach minimum mesh");
            if (i>60) trace.add(part);
            freeShaft.meshBudget(lease,3ms,2ms,2ms);
        }
        if (trace.elapsed!=20ms || trace.longestTick!=200us || trace.steps<=100 || trace.steps>=250 ||
            trace.scaledTime+20us*(trace.steps-trace.scaledSteps)!=trace.elapsed)
            throw std::runtime_error("Free shaft lost phase sampling or skipped time");
        strict.advanceTo(lease,140ms);
        const auto status = freeShaft.state().electrical()->getStatus();
        const auto expected = strict.state().electrical()->getStatus();
        if (!(std::abs(status.batteryCharge-expected.batteryCharge)<.00001f &&
              std::abs(status.busVoltage_V-expected.busVoltage_V)<.1f &&
              std::abs(freeShaft.state().speed_rad_s()/strict.state().speed_rad_s()-1)<.01))
            throw std::runtime_error("Flight electrical or shaft state drift");
        // The first exchange after an input always gets the full mesh.
        // Reuse a previous cost decision only after renewed overload.
        for (const bool overloaded : {false,true}) {
            auto probe=freeShaft;
            auto changed=freeInput;
            changed.inflow_m_s=30.f;
            changed.pitchOffset_rad=.04f;
            probe.submit(lease,140ms,changed);
            const auto prior=probe.averaged();
            const auto event=probe.advanceTo(lease,142ms);
            if (event.steps!=100 || probe.state().ductCells()!=180 || probe.averaged()!=prior)
                throw std::runtime_error("Flight change did not force fresh integration");
            probe.meshBudget(lease,overloaded ? 3ms : 1ms,2ms,2ms);
            const auto next=probe.advanceTo(lease,144ms);
            if (next.elapsed!=2ms || probe.averaged()!=prior ||
                probe.state().ductCells()!=(overloaded ? 48 : 180) ||
                next.longestTick!=(overloaded ? 200us : 20us))
                throw std::runtime_error("Stale flight budget or unnecessary mesh ramp");
        }
        freeInput.controls.generator=false;
        freeShaft.submit(lease,140ms+57us,freeInput);
        freeShaft.advanceTo(lease,142ms);
        if (freeShaft.state().electrical()->getStatus().generatorCurrent_A!=0 ||
            freeShaft.state().ductCells()!=180 || freeShaft.advanceTo(lease,144ms).steps!=100)
            throw std::runtime_error("Field switch did not settle on the control boundary");
    }

    using Clock = std::chrono::steady_clock;
    std::array<double,3> ms{};
    double adaptiveCost = 0;
    std::array<int,3> counts{};
    const auto run = [&](Motor& m, Mode mode, Time end) {
        const auto before = m.averaged();
        const auto start = Clock::now();
        // Isolate phase reuse at fixed resolution in the numerical
        // control. The budget benchmark uses the normal scheduler.
        const bool fixedReplay = !mesh && mode == Mode::adaptive;
        if (fixedReplay) m.adaptive(lease);
        const auto x = fixedReplay ? m.advanceTo(lease,end) : EngineScheduler::runMotor(m,lease,mode,end);
        const auto elapsed = Clock::now()-start;
        const double cost = std::chrono::duration<double,std::milli>(elapsed).count();
        if (x.elapsed != 2ms || m.simulated() != end) throw std::runtime_error("Adaptive time gap");
        const auto replay = m.averaged()-before;
        if (mode == Mode::adaptive) adaptiveCost += cost;
        if (replay != 0ns && replay != x.elapsed) return;
        const int group = mode == Mode::full ? 0 : replay == 0ns ? 1 : 2;
        ms[group] += cost;
        ++counts[group];
    };
    const auto& s = motor.state();
    const auto& gas = s.charge();
    const auto& ref = reference.state().charge();
    double peak = 0, wallPeak = 0;
    std::size_t minimumCells = s.ductCells();
    bool tested = false;
    for (int i = 1; i <= 660; ++i) {
        const auto now = i*2ms;
        run(motor,plan.modes[0],now);
        minimumCells = std::min(minimumCells,s.ductCells());
        run(reference,Mode::full,now);
        for (int j = 0; j < 12; ++j) {
            const double error = std::abs(double(gas.pressure_Pa(j))/ref.pressure_Pa(j)-1);
            if (!std::isfinite(error)) throw std::runtime_error("Nonfinite V12 pressure difference");
            peak = std::max(peak,error);
            if (motor.averaged() == 0ns) wallPeak = peak;
        }
        if (tested || !s.usingAverage()) continue;
        tested = true;
        for (int change = 0; change < 3; ++change) {
            auto disturbed = motor;
            auto next = input;
            if (change == 0) next.controls = {0,0,false,false};
            if (change == 1) next.load.output_Nm = 50;
            if (change == 2) next.air = Atmosphere::altitude(1000);
            disturbed.submit(lease,now+57us,next);
            EngineScheduler::runMotor(disturbed,lease,Mode::adaptive,now+100us);
            if (disturbed.averaged()-motor.averaged() != 57us || disturbed.state().averageReady() ||
                disturbed.state().ductCells() != 180)
                throw std::runtime_error("Replay crossed a physical input change");
        }
        // Force overload and recovery independently of machine speed.
        auto budgeted = motor;
        constexpr std::array<std::size_t,8> levels{180,168,144,120,96,72,60,48};
        const auto dwell = [&](Time cost,std::size_t expected) {
            const auto prior = budgeted.state().ductCells();
            for (int n=1; n<=30; ++n) {
                budgeted.meshBudget(lease,cost,2ms,2ms);
                budgeted.advanceTo(lease,budgeted.simulated()+2ms);
                if (budgeted.state().ductCells() != (n==30 ? expected : prior))
                    throw std::runtime_error("Incorrect mesh level or dwell");
            }
            if (prior != expected && budgeted.state().averageReady())
                throw std::runtime_error("Mesh change kept incompatible replay samples");
        };
        for (auto cells : levels) if (cells < budgeted.state().ductCells()) dwell(3ms,cells);
        dwell(3ms,48);
        if (budgeted.state().ductCells() != budgeted.state().minimumDuctCells())
            throw std::runtime_error("Ducts did not reach two cells each");
        auto cutoff = budgeted;
        auto cut = input;
        cut.controls = {0,0,false,false};
        cutoff.submit(lease,cutoff.simulated()+57us,cut);
        const auto split=cutoff.advanceTo(lease,cutoff.simulated()+100us);
        if (cutoff.state().ductCells()!=180 || split.longestTick!=57us || split.steps!=4 ||
            cutoff.advanceTo(lease,cutoff.simulated()+2ms).steps!=100)
            throw std::runtime_error("Cutoff failed to restore base tick and full ducts at the event");
        for (std::size_t j=levels.size()-1; j>0; --j) dwell(1ms,levels[j-1]);
        auto strict = motor;
        const auto qualified=EngineScheduler::runMotor(strict,lease,Mode::full,now+2ms);
        if (qualified.steps!=100 || strict.averaged()!=motor.averaged() ||
            strict.state().usingAverage() || strict.state().ductCells()!=180)
            throw std::runtime_error("Explicit full mode continued replay");
        auto moved = motor;
        moved.handoff(lease,Owner::vehicle);
        if (moved.state().usingAverage() || moved.state().charge().angle() != gas.angle() ||
            moved.state().ductCells() != 180)
            throw std::runtime_error("Invalid adaptive handoff");
    }
    const auto& stats = motor.replayStats();
    const auto updates = gas.cylinder(0).wall.updates();
    const double work = gas.totals.indicated_J()/ref.totals.indicated_J()-1;
    const double fuel = double(gas.totals.metered_kg)/ref.totals.metered_kg-1;
    const double heat = gas.totals.wallHeat_J/ref.totals.wallHeat_J-1;
    const auto residual = s.temperatures().residual_J(gas);
    if (!(tested && stats.entries >= 2 && stats.refreshes >= 2 && counts[2] > 0 &&
          updates >= 2500 && updates < 4000 && std::abs(residual) < 1e-5 && std::isfinite(work+fuel+heat) &&
          gas.totals.sparks == ref.totals.sparks && reference.averaged() == 0ns))
        throw std::runtime_error("Adaptive replay, combustion or heat balance failed");
    const bool withinLimits = peak < .03 && std::abs(work) < .002 && std::abs(fuel) < .002 && std::abs(heat) < .002;
    if (mesh) {
        // The interactive budget experiment can run below qualified
        // resolution. Keep reporting deviations against the same limits.
        std::cout << "budget_mesh,initial_cells,minimum_cells,final_cells,within_v12_limits\nbudget_mesh,180,"
                  << minimumCells << ',' << s.ductCells() << ',' << withinLimits << '\n';
    } else if (!withinLimits || wallPeak >= .001) {
        throw std::runtime_error("Adaptive V12 accuracy outside limits");
    }
    std::cout << "adaptive,replay_us,entries,refreshes,rejections,wall_updates,pre_replay_peak_p,peak_p,"
                 "work,fuel,heat,thermal_residual_J,strict_ms,learning_ms,replay_ms,adaptive_ms\n"
              << "adaptive," << motor.averaged().count()*.001 << ',' << stats.entries << ',' << stats.refreshes
              << ',' << stats.rejections << ',' << updates << ',' << wallPeak << ',' << peak << ',' << work
              << ',' << fuel << ',' << heat << ',' << residual;
    for (int i=0; i<3; ++i) std::cout << ',' << ms[i]/counts[i];
    std::cout << ',' << adaptiveCost/counts[0] << std::endl;
}

void checkHandoffs(const std::filesystem::path& dir) {
    using namespace cycle;
    using namespace std::chrono_literals;
    using Motor = TimedShaft<double>;
    using Mode = EngineScheduler::Mode;
    const auto snapshot = [](const Motor& m) {
        const auto& s = m.state();
        const auto& g = s.charge();
        const auto& t = s.temperatures();
        const auto parcel = g.inventory();
        std::vector<double> state{g.angle(),s.speed_rad_s(),s.outputSpeed_rad_s(),s.impellerSpeed_rad_s(),
            s.kinetic().total(),g.fuelSupply_kg(),g.availableFuel_kg(false),g.liquid_kg(),
            parcel.energy_J,parcel.momentum_Ns,parcel.fresh_kg,g.pressure_Pa(0),g.totals.burned_kg,
            g.totals.metered_kg,double(g.totals.sparks),double(g.totals.autoIgnitions),t.stored_J(g),
            t.coolant_K(),t.oil_K(),t.journal_K(),t.case_K(),g.cylinder(0).wall.temperature_K(),
            s.electrical() ? s.electrical()->getStatus().batteryCharge : 0};
        state.insert(state.end(),parcel.kg.begin(),parcel.kg.end());
        return state;
    };
    // Keep the 3000 rpm single and separately exercise alternating
    // combustion at 4000 rpm. These are imposed speeds on a test rig.
    struct Point { const char* file; bool alternating; };
    for (auto [file,alternating] : {Point{"jacobsen-ge12b.xml",false},Point{"jacobsen-ge12b.xml",true},
                                   Point{"two-stroke.xml",false},Point{"om352.xml",false}}) {
        const auto d = engine_document::load<double>(dir/file);
        const auto period = alternating ? 15ms : d.scavenging ? 20ms : 80ms;
        const double speed = (d.scavenging ? 2 : 4)*std::numbers::pi / std::chrono::duration<double>(period).count();
        Motor motor(d,.025,speed,true,20us,FiredCycle<double>::Initial::motored);
        motor.trackCycles();
        auto lease = motor.owner();
        Motor::Input input{{.65,.85},{0,1,20},{},true};
        motor.submit(lease,0ns,input);
        const auto& s = motor.state();
        const auto& gas = s.charge();
        const auto& heat = s.temperatures();
        int laps = 0;
        const auto train = [&] {
            while (!s.averageReady() && laps < 120) {
                ++laps;
                motor.advanceTo(lease,motor.requested()+period);
                if (laps < 4 && s.averageReady()) throw std::runtime_error("Incomplete phase history accepted");
            }
            if (!s.averageReady()) throw std::runtime_error("Could not establish repeatable phase history");
        };
        if (motor.selectAverage(lease,true)) throw std::runtime_error("Untrained engine reduced");
        train();
        const auto from = motor.simulated();
        // A scheduled fuel cutoff during a reduced interval must take
        // effect at the event, even if the request crosses a partial tick.
        {
            Motor cutoff = motor;
            auto cut = input;
            cut.controls = {0,0,false,false};
            cutoff.submit(lease,from+57us,cut);
            EngineScheduler::runMotor(cutoff,lease,Mode::average,from+100us);
            if (cutoff.averaged() != 57us || cutoff.state().averageReady() || cutoff.state().usingAverage())
                throw std::runtime_error("Fuel cutoff used an averaged firing history");
        }
        const auto initial = gas.inventory();
        const auto start = gas.totals;
        const double energy = heat.stored_J(gas);
        const double battery = s.electrical() ? s.electrical()->getStatus().batteryCharge : 0;
        const auto fuel = gas.fuelSupply_kg();
        const auto angle = gas.angle();
        const auto first = snapshot(motor);
        if (!motor.selectAverage(lease,true) || first != snapshot(motor))
            throw std::runtime_error("Demotion changed physical state");
        Motor reference = motor;
        reference.trackCycles(false);
        for (int i = 1; i <= 2; ++i) {
            const auto target = from+period*i;
            const auto& ref = reference.state().charge();
            const auto a = gas.totals, b = ref.totals;
            reference.advanceTo(lease,target);
            const auto x = EngineScheduler::runMotor(motor,lease,Mode::average,target);
            const auto burn = gas.totals.burned_kg-a.burned_kg;
            const auto expected = ref.totals.burned_kg-b.burned_kg;
            const auto error = std::abs(burn-expected);
            std::cout << "phase," << file << ',' << laps+i << ',' << burn*1e6 << ',' << expected*1e6
                      << ',' << motor.averaged().count() << ',' << gas.totals.sparks-a.sparks
                      << ',' << int(s.lastRejection()) << std::endl;
            if (!(x.elapsed == period && motor.averaged() == period*i &&
                  gas.totals.sparks-a.sparks == ref.totals.sparks-b.sparks &&
                  gas.totals.autoIgnitions-a.autoIgnitions == ref.totals.autoIgnitions-b.autoIgnitions &&
                  error <= 1e-12+.05*expected && (!alternating || (burn > 0) == ((laps+i)%2 == 1))))
                throw std::runtime_error("Lost firing order or reduced burn diverged");
        }
        auto inventory = gas.inventory();
        inventory.add(initial,-1);
        inventory.add(gas.totals.boundary,-1);
        inventory.add(start.boundary);
        const double dose = gas.totals.metered_kg-start.metered_kg;
        const double residual = inventory.energy_J+gas.totals.work_J-start.work_J
            +gas.totals.caseWork_J-start.caseWork_J+gas.totals.wallHeat_J-start.wallHeat_J
            +gas.totals.chargeHeat_J-start.chargeHeat_J-gas.totals.fuelEnergy_J+start.fuelEnergy_J
            -(gas.totals.burned_kg-start.burned_kg)*(d.diesel ? 44600000 : 44300000);
        const double charge = s.electrical() ? s.electrical()->getStatus().batteryCharge : 0;
        std::cout << "continuity," << file << ',' << residual << ',' << inventory.mass()-dose
                  << ',' << charge-battery << ',' << heat.stored_J(gas)-energy << ','
                  << fuel-gas.fuelSupply_kg()-dose << ',' << gas.angle()-angle-2*s.period_rad()
                  << ',' << heat.residual_J(gas) << std::endl;
        if (!(std::abs(inventory.mass()-dose) < 1e-12 && std::abs(residual) < 1e-7 &&
              std::abs(fuel-gas.fuelSupply_kg()-dose) < 1e-12 &&
              std::abs(gas.angle()-angle-2*s.period_rad()) < 1e-8 &&
              std::abs(heat.residual_J(gas)) < 1e-7 && heat.stored_J(gas) != energy &&
              (!d.diesel || charge != battery)))
            throw std::runtime_error("Average reset a gas, fuel, battery or thermal inventory");

        // Test a mid-cycle return with an unfinished tick, then force
        // repeated exits and entries. Compare each first driven tick to
        // full integration of the same state with no ownership change.
        for (int i = 0; i < (alternating ? 3 : 1); ++i) {
            if (i) {
                lease = motor.handoff(lease,Owner::replay);
                train();
                if (!motor.selectAverage(lease,true)) throw std::runtime_error("History not reusable");
            }
            const auto at = motor.simulated()+3267us+i*2000us;
            motor.advanceTo(lease,at);
            if (!s.usingAverage()) throw std::runtime_error("Unexpected full step before takeover");
            const auto state = snapshot(motor);
            const auto previous = lease;
            Motor direct = motor;
            direct.trackCycles(false);
            lease = motor.handoff(previous,Owner::vehicle);
            if (s.usingAverage() || state != snapshot(motor) || motor.requested() != at)
                throw std::runtime_error("Takeover changed state or lost time");
            try {
                motor.selectAverage(previous,true);
                throw std::runtime_error("Old owner reduced a controlled engine");
            } catch (const std::logic_error&) {}
            const auto target = motor.simulated()+20us;
            auto driven = input;
            if (!alternating || i == 2) driven.holdSpeed = false;
            direct.submit(previous,at,driven);
            motor.submit(lease,at,driven);
            const auto normal = direct.advanceTo(previous,target);
            const auto resumed = EngineScheduler::runMotor(motor,lease,Mode::full,target);
            const double impulse = s.effectiveInertia(0)*(s.speed_rad_s()-direct.state().speed_rad_s());
            if (resumed.elapsed != 20us || resumed.steps != 2 || normal.shaft_Nms != resumed.shaft_Nms ||
                std::abs(impulse) > 1e-10 || snapshot(motor) != snapshot(direct))
                throw std::runtime_error("First controlled tick introduced an impulse or repeated an event");
        }
    }
}

void checkShaft(const std::filesystem::path& dir) {
    using namespace cycle;
    using Rig = ShaftCycle<double>;
    auto d = engine_document::load<double>(dir/"om352.xml");
    d.crankAngle_rad = 3*std::numbers::pi;
    d.ratio = 2;
    constexpr double rpm = 1600, omega = rpm*std::numbers::pi/30;
    const DieselRig::Controls cut{0,0,false,false};
    // An ideal motor on the brake shaft must supply all pumping work
    // over a full cycle plus the independently prescribed hub load.
    Rig held(d,.025,omega,true,DieselRig::Initial::motored);
    const auto initial = held.charge().inventory();
    double control = 0, brake = 0, hub = 0, reciprocating = 0, loss = 0;
    for (int i = 0; i < 3750; ++i) {
        const auto w = held.hold(.00002,cut,{0,20});
        control += w.controller_J;
        loss += w.friction_J+w.accessories_J;
        brake += w.brake_J;
        hub += w.output_J;
        reciprocating += std::abs(w.pistons_J);
    }
    const auto& sum = held.charge().totals;
    checkDieselWindow(held.charge(),initial,0);
    if (!(reciprocating > 1 && sum.work_J < 0 && std::abs(sum.ventWork_J) < 1e-8 &&
          std::abs(hub-20*4*std::numbers::pi/d.ratio) < 1e-8 &&
          std::abs(brake+loss-sum.work_J) < 1e-8 && std::abs(control+brake-hub) < 1e-8))
        throw std::runtime_error("Motored brake work or gear ratio failed");
    const auto accelerate = [&](int steps) {
        Rig model(d,.025,omega,true,DieselRig::Initial::motored);
        const auto before = model.kinetic();
        double out = 0, net = 0, shaft = 0, kinetic = 0, dissipated = 0;
        for (int i = 0; i < steps; ++i) {
            const auto w = model.advance(.013/steps,cut,{1250,220});
            if (!(std::abs(w.hubResidual()) < 2e-10 && std::abs(w.crankResidual()) < 1e-10))
                throw std::runtime_error("Unbalanced crank interval");
            out += w.output_J;
            dissipated += w.friction_J+w.accessories_J;
            net += w.drive_J;
            shaft += w.brake_J;
            kinetic += w.pistons_J;
        }
        const auto end = model.kinetic();
        const auto& gas = model.charge();
        const double travel = gas.angle()-d.crankAngle_rad;
        const double error = gas.totals.indicated_J()+net-out-dissipated-(end.total()-before.total());
        double pistonEnergy = 0;
        for (const auto& c : d.layout.cylinders) {
            const double slope = (c.pistonPinDistance_m(gas.angle()-1e-5)-c.pistonPinDistance_m(gas.angle()+1e-5))/2e-5;
            pistonEnergy += .5*d.design.pistonMass_kg*std::pow(model.speed_rad_s()*slope,2);
        }
        if (!(model.speed_rad_s() > omega && std::abs(error) < 1e-7 &&
              std::abs(pistonEnergy-end.pistons) < 1e-5 && std::abs(kinetic-end.pistons+before.pistons) < 1e-8 &&
              std::abs(net-1250*travel) < 1e-8 && std::abs(out-220*travel/d.ratio) < 1e-8 &&
              std::abs(shaft+net-out-end.hub+before.hub) < 1e-7 &&
              std::abs(end.hub-.5*d.hubShaftInertia*std::pow(model.outputSpeed_rad_s(),2)) < 1e-8))
            throw std::runtime_error("Acceleration or reciprocating inertia balance");
        std::cout << "shaft," << steps << ',' << model.speed_rad_s() << ',' << error << std::endl;
        return model.speed_rad_s();
    };
    if (std::abs(accelerate(650)/accelerate(1300)-1) > .001)
        throw std::runtime_error("Crank trajectory changed on refinement");

    auto single = engine_document::load<double>(dir/"two-stroke.xml");
    Rig scavenged(single,.025,300,false);
    const auto step = scavenged.hold(.00002,cut);
    const auto& gas = scavenged.charge().totals;
    if (!(gas.caseWork_J != 0 && !gas.ventWork_J &&
          std::abs(step.indicated_J-gas.work_J-gas.caseWork_J) < 1e-12))
        throw std::runtime_error("Missing or repeated crankcase work");
}

void checkContactLoss(const std::filesystem::path& dir) {
    using namespace cycle;
    using Rig = ShaftCycle<double>;
    {
        const auto packard = engine_document::load<double>(dir/"packard-v1650-7.xml");
        const auto& piston = packard.oil->piston;
        const ContactLoss<double> model(packard);
        for (double t : {293.15,500.,550.,950.}) {
            const double liner = packard.design.bore_m*(1+piston.linerExpansion_per_K*(t-293.15));
            const double skirt = (packard.design.bore_m-2*piston.coldClearance_m)*
                                 (1+piston.pistonExpansion_per_K*(t+piston.pistonTemperatureRise_K-293.15));
            if (std::abs(model.radialClearance_m(t)-(liner-skirt)/2) > 1e-15)
                throw std::runtime_error("Incorrect hot radial clearance");
        }
    }
    auto d = engine_document::load<double>(dir/"om352.xml");
    d.crankAngle_rad = 3*std::numbers::pi;
    const DieselRig::Controls cut{0,0,false,false};
    const auto sample = [&](const auto& drawing,double speed) {
        Rig model(drawing,.025,speed,false,DieselRig::Initial::motored);
        return model.hold(.00002,cut);
    };
    const auto forward = sample(d,150), reverse = sample(d,-150);
    if (!(forward.bearing_J > 0 && forward.rings_J > 0 &&
          std::abs(forward.friction_J-reverse.friction_J) < 1e-10 && !sample(d,0).friction_J))
        throw std::runtime_error("Contact losses changed sign on reversal");
    auto edited = d;
    edited.crankFriction = edited.shaftFriction = 100;
    if (sample(edited,150).friction_J != forward.friction_J)
        throw std::runtime_error("Legacy drag counted twice");
    edited.oil->initialTemperature_K = 373.15;
    if (!(sample(edited,150).bearing_J < forward.bearing_J))
        throw std::runtime_error("Journal drag insensitive to viscosity");
    edited = d;
    edited.oil->piston.ringTension_N *= 2;
    if (!(sample(edited,150).rings_J > forward.rings_J))
        throw std::runtime_error("Ring load ignored");
    edited = d;
    edited.physical.inputs.push_back({{engine_document::Quantity::bearingClearance},.018,"mm",
                                      engine_document::Origin::userDefined,"test",true});
    if (!(sample(edited,150).bearing_J > forward.bearing_J))
        throw std::runtime_error("Bearing clearance override ignored");
    Rig coast(d,.025,150,false,DieselRig::Initial::motored);
    const auto before = coast.kinetic();
    double heat = 0, oil = 0, accessories = 0;
    for (int i = 0; i < 4200; ++i) {
        const auto w = coast.advance(.00002,cut);
        heat += w.friction_J;
        accessories += w.accessories_J;
        oil += w.oilHeat_J;
        if (!(w.oilHeat_J >= 0 && w.linerHeat_J >= 0 && std::abs(w.friction_J-w.oilHeat_J-w.linerHeat_J) < 1e-12))
            throw std::runtime_error("Lost contact heat");
    }
    const auto& gas = coast.charge();
    const double change = coast.kinetic().total()-before.total();
    std::cout << "coast," << coast.speed_rad_s() << ',' << heat << ',' << oil << ',' << change << std::endl;
    if (!(coast.speed_rad_s() < 150 && heat > oil && oil > 0 &&
          std::abs(heat-oil-gas.wallEnergy_J()+gas.totals.wallHeat_J-gas.totals.rejected_J) < 1e-8 &&
          std::abs(change+heat+accessories-gas.totals.indicated_J()) < 1e-7))
        throw std::runtime_error("Unbalanced coast-down");
}

void checkAccessories(const std::filesystem::path& dir) {
    using namespace cycle;
    using Rig = ShaftCycle<double>;
    auto d = engine_document::load<double>(dir/"v12.xml");
    const auto& p = d.blower->parameters;
    constexpr double omega = 2000*std::numbers::pi/30, dt = .00002;
    for (unsigned gear : {0u,1u}) {
        Rig model(d,.025,omega,true,DieselRig::Initial::motored,gear);
        const auto initial = model.charge().inventory();
        double services = 0, gas = 0, bearing = 0, slip = 0, terminal = 0, oil = 0, water = 0, fuel = 0;
        const auto initialRotor = model.kinetic().impeller;
        for (int i = 0; i < 500; ++i) {
            const auto w = model.hold(dt,{.65,.85,true,true,gear});
            const auto& s = w.services;
            gas += w.compressor_J;
            bearing += w.blowerHeat_J;
            slip += w.clutchHeat_J;
            terminal += s.terminal_J;
            oil += s.oilPump_J;
            water += s.waterPump_J;
            fuel += s.fuelPump_J;
            services += w.accessories_J-s.total();
            if (!(s.generatorHeat_J >= -1e-12 && s.fuelPump_J+1e-12 >= s.fuelLift_J &&
                  std::abs(w.crankResidual()) < 1e-9 && std::abs(w.hubResidual()) < 1e-9))
                throw std::runtime_error("Negative accessory heat or lost shaft work");
            if (i == 0) {
                const auto status = model.electrical()->getStatus();
                for (const auto& device : status.devices) {
                    if (device.role != ElectricDeviceRole::generator) continue;
                    const double current = device.current_A;
                    const double delivered = current*device.voltage_V*dt;
                    const double copper = current*current*d.electrical->generatorArmatureResistance_Ohm*dt;
                    if (!(std::abs(s.terminal_J-delivered) < 1e-10 &&
                          std::abs(s.generator_J*d.electrical->generatorEfficiency-delivered-copper) < 1e-10))
                        throw std::runtime_error("Generator terminal or copper loss balance");
                }
            }
        }
        const auto& sum = model.charge().totals;
        auto delta = model.charge().inventory();
        delta.add(initial,-1);
        delta.add(sum.boundary,-1);
        const double energy = delta.energy_J+sum.work_J+sum.wallHeat_J-sum.fuelEnergy_J-sum.burned_kg*44300000;
        std::cout << "accessories," << gear << ',' << gas << ',' << bearing << ',' << terminal << ','
                  << oil << ',' << water << ',' << fuel << ',' << energy-gas << ',' << slip << ','
                  << model.impellerSpeed_rad_s()-omega*p.gearRatios[gear] << std::endl;
        if (!(gas > 0 && bearing > 0 && terminal > 0 && oil > 0 && water > 0 && fuel > 0 &&
              std::abs(energy-gas) < 1e-7 && std::abs(services-gas-bearing-slip) < 1e-8 &&
              std::abs(model.kinetic().impeller-initialRotor) < 1e-8 &&
              std::abs(model.impellerSpeed_rad_s()-omega*p.gearRatios[gear]) < 1e-9))
            throw std::runtime_error("Unbalanced accessory or impeller work");
        const auto before = model.kinetic();
        const auto shift = model.advance(dt,{.65,.85,true,true,1-gear,false});
        const auto after = model.kinetic();
        const double change = shift.indicated_J-shift.friction_J-shift.accessories_J;
        if (!(shift.clutchHeat_J > 0 && !shift.services.generator_J &&
              std::abs(shift.impeller_J-(after.impeller-before.impeller)) < 1e-8 &&
              std::abs(change-(after.total()-before.total())) < 1e-8 &&
              std::abs(model.impellerSpeed_rad_s()-omega*p.gearRatios[gear]) < 1))
            throw std::runtime_error("Unbalanced blower gear change");
    }
    const auto disconnect = [&](double load) {
        Rig model(d,.025,omega,true,DieselRig::Initial::motored);
        model.fitPropeller();
        const double initial = model.kinetic().hub;
        model.disconnectOutput();
        const double speed = model.outputSpeed_rad_s();
        const auto w = model.advance(dt,{0,0,false,false},{0,load});
        const double expected = speed-load*dt/(d.hubShaftInertia+d.propeller.bladeMass().polar_kgm2);
        if (!(std::abs(initial-model.kinetic().hub-w.output_J) < 1e-8 &&
              std::abs(w.hubResidual()) < 1e-8 && std::abs(model.outputSpeed_rad_s()-expected) < 1e-12))
            throw std::runtime_error("Disconnected propeller energy or speed");
        return model.speed_rad_s();
    };
    if (disconnect(0) != disconnect(900)) throw std::runtime_error("Disconnected propeller loaded the crank");
}

void shaftSweep(const std::filesystem::path& dir) {
    using namespace cycle;
    constexpr double dt = .00002, omega = 2000*std::numbers::pi/30;
    constexpr int ticks = 3000;
    std::cout << std::setprecision(10)
              << "engine,gear,indicated_J,rings_J,bearings_J,pumps_J,generator_J,compressor_J,"
                 "blowerLoss_J,impeller_J,brake_J,output_J,controller_J,shaftError_J,gasError_J,us_per_tick\n";
    for (auto file : {"om352.xml","v12.xml"}) {
        const auto d = engine_document::load<double>(dir/file);
        for (unsigned gear = 0; gear < (d.blower ? 2u : 1u); ++gear) {
            ShaftCycle<double> shaft(d,.025,omega,true,DieselRig::Initial::motored,gear);
            DieselRig::Controls input{.65,.85,true,true,gear};
            const auto tick = [&]() { return shaft.hold(dt,input,{0,150}); };
            for (int i = 0; i < ticks; ++i) tick();
            shaft.startWindow();
            const auto initial = shaft.kinetic();
            const auto& gas = shaft.charge();
            const auto contents = gas.inventory();
            double rings = 0, bearings = 0, pumps = 0, electrical = 0, blowerHeat = 0;
            double brake = 0, output = 0, control = 0;
            const auto start = Clock::now();
            for (int i = 0; i < ticks; ++i) {
                const auto w = tick();
                const auto& s = w.services;
                pumps += s.oilPump_J+s.waterPump_J+s.coolerPump_J+s.fuelPump_J;
                electrical += s.terminal_J+s.generatorHeat_J;
                rings += w.rings_J;
                bearings += w.bearing_J;
                blowerHeat += w.blowerHeat_J+w.clutchHeat_J;
                brake += w.brake_J;
                output += w.output_J;
                control += w.controller_J;
            }
            const double us = elapsedUs(start)/ticks;
            const auto final = shaft.kinetic();
            const auto& sum = gas.totals;
            const double residual = sum.indicated_J()+control-output-rings-bearings-pumps-electrical-
                                    sum.compressor_J-blowerHeat-(final.total()-initial.total());
            auto delta = gas.inventory();
            delta.add(contents,-1);
            delta.add(sum.boundary,-1);
            const double energy = delta.energy_J+sum.work_J+sum.wallHeat_J-sum.fuelEnergy_J-
                                  sum.burned_kg*(d.diesel ? 44600000 : 44300000)-sum.compressor_J;
            std::cout << file << ',' << gear << ',' << sum.indicated_J() << ',' << rings << ',' << bearings
                      << ',' << pumps << ',' << electrical << ',' << sum.compressor_J << ',' << blowerHeat
                      << ',' << final.impeller-initial.impeller << ',' << brake << ',' << output << ',' << control
                      << ',' << residual << ',' << energy << ',' << us << std::endl;
            if (!(std::abs(residual) < 1e-7 && std::abs(energy) < 1e-7 && sum.burned_kg > 0 &&
                  std::abs(brake+control-output) < 1e-7))
                throw std::runtime_error("Shaft timing run failed the work balance");
        }
    }
}

void checkCooling(const std::filesystem::path& dir) {
    using namespace cycle;
    using Rig = ShaftCycle<double>;
    auto d = engine_document::load<double>(dir/"om352.xml");
    d.coolant->initialTemperature_K = 350;
    d.oil->initialTemperature_K = 360;
    const auto run = [&](double interval, double air) {
        Rig model(d,.025,180,true,DieselRig::Initial::motored,0,{interval});
        const auto& t = model.temperatures();
        double source = 0;
        for (int i = 0; i < 873; ++i) {
            const auto w = model.hold(i%2 ? .000012 : .000018,{.5,1,false,true},{0,0,air});
            source += w.friction_J+w.services.oilPump_J+w.services.waterPump_J;
        }
        const auto& gas = model.charge();
        if (std::abs(t.residual_J(gas)) > 1e-8) throw std::runtime_error("Pending heat lost");
        model.flushCooling();
        const auto& ledger = t.totals;
        std::cout << "cooling," << interval << ',' << air << ',' << t.oil_K() << ',' << t.coolant_K() << ','
                  << ledger.radiator_J << ',' << t.stored_J(gas) << ',' << t.residual_J(gas) << std::endl;
        if (!(ledger.updates == 1+unsigned(.013098/interval) && ledger.oilCooler_J > 0 &&
              ledger.radiator_J > 0 && std::abs(t.residual_J(gas)) < 1e-8 &&
              std::abs(ledger.received_J-gas.totals.wallHeat_J-source) < 1e-8))
            throw std::runtime_error("Slow heat balance or interval");
        return std::array{ledger.radiator_J,t.stored_J(gas),t.coolant_K(),t.oil_K(),ledger.received_J};
    };
    const auto high = run(.002,30), low = run(.002,1), finer = run(.001,30);
    if (!(low[0] < high[0] && low[1] > high[1] && low[2] > high[2] &&
          std::abs((low[1]-high[1])-(high[0]-low[0])) < .01*high[0] &&
          std::abs(high[0]/finer[0]-1) < .001 && std::abs(high[2]-finer[2]) < .001 &&
          std::abs(high[3]-finer[3]) < .001))
        throw std::runtime_error("Radiator heat retention or thermal timestep dependence");

    auto packard = engine_document::load<double>(dir/"packard-v1650-7.xml");
    Rig model(packard,.025,200,true,DieselRig::Initial::motored);
    const auto initial = model.charge().inventory();
    double pump = 0;
    for (int i = 0; i < 500; ++i)
        pump += model.hold(.00002,{.7,.85},{0,0,20}).services.coolerPump_J;
    const auto& t = model.temperatures();
    const auto& gas = model.charge();
    const auto& sum = gas.totals;
    auto delta = gas.inventory();
    delta.add(initial,-1);
    delta.add(sum.boundary,-1);
    const double residual = delta.energy_J+sum.work_J+sum.wallHeat_J+sum.chargeHeat_J-
                            sum.fuelEnergy_J-sum.burned_kg*44300000-sum.compressor_J;
    std::cout << "charge_cooling," << pump << ',' << sum.chargeHeat_J << ',' << t.totals.chargeRadiator_J
              << ',' << residual << ',' << t.residual_J(gas) << std::endl;
    if (!(pump > 0 && sum.chargeHeat_J > 0 && t.totals.chargeRadiator_J > 0 &&
          std::abs(t.residual_J(gas)) < 1e-8 && std::abs(residual) < 1e-7))
        throw std::runtime_error("Charge cooler gas or thermal balance");
}

void checkAverages(const std::filesystem::path& dir) {
    using namespace cycle;
    using Rig = ShaftCycle<double>;
    using Mean = CycleAverage<double>;
    for (auto file : {"two-stroke.xml","om352.xml","v12.xml"}) {
        const auto d = engine_document::load<double>(dir/file);
        const double rpm = d.scavenging ? 3000 : 1500;
        const double speed = rpm*std::numbers::pi/30;
        const FiredCycle<double>::Controls input{.65,.85};
        const Rig::Load load{0,1,20};
        Rig full(d,.025,speed,true,FiredCycle<double>::Initial::motored);
        const int steps = d.scavenging ? 1000 : 4000;
        for (int i = 0; i < 6*steps; ++i) full.hold(.00002,input,load);
        Mean mean(full,input,load,.00002);
        auto state = mean.capture(full,input);
        auto free = state;
        const auto& gas = full.charge();
        const auto& t = full.temperatures();
        const auto heatBefore = t.totals.received_J;
        const double fuelBefore = gas.totals.metered_kg;
        double brake = 0;
        const auto start = Clock::now();
        for (int i = 0; i < steps/100; ++i) mean.advance(state,full,input,.002,load,true);
        const auto cost = elapsedUs(start);
        for (int i = 0; i < steps; ++i) brake += full.hold(.00002,input,load).brake_J;
        const double heat = t.totals.received_J-heatBefore;
        const double fuel = gas.totals.metered_kg-fuelBefore;
        const double workError = std::abs(state.work_J/brake-1);
        const double heatError = std::abs(state.heat_J/heat-1);
        const double fuelError = std::abs(state.metered_kg/fuel-1);
        std::cout << "average," << file << ',' << brake << ',' << heat << ',' << fuel << ','
                  << workError << ',' << heatError << ',' << fuelError << ',' << cost << std::endl;
        if (!(workError < .05 && heatError < .05 && fuelError < .05 &&
              std::abs(gas.angle()-state.angle) < 1e-8 &&
              std::abs(state.work_J+state.controller_J-state.output_J) < 1e-8 &&
              std::abs(gas.fuelSupply_kg()-state.remaining_kg) < .05*fuel))
            throw std::runtime_error("Local average failed the next-cycle comparison");
        mean.advance(free,full,input,.0002,load);
        const double kinetic = .5*mean.meanInertia_kgm2()*(free.speed*free.speed-speed*speed);
        if (std::abs(kinetic-free.work_J+free.output_J) > 1e-8)
            throw std::runtime_error("Reduced shaft lost work");
        auto edited = d;
        edited.design.bore_m *= 1.01;
        Rig changed(edited,.025,speed,true);
        try {
            mean.advance(free,changed,input,.002,load);
            throw std::runtime_error("Geometry edit retained stale cycle predictions");
        } catch (const std::logic_error&) {}
        auto cut = input;
        cut.mixture = 0;
        if (mean.matches(full,cut)) throw std::runtime_error("Cutoff reused the running cycle");
        auto cooling = load;
        cooling.airSpeed_m_s = 0;
        try {
            mean.advance(free,full,input,.002,cooling);
            throw std::runtime_error("Changed cooling reused stale cycle predictions");
        } catch (const std::logic_error&) {}
        if (d.blower || std::string_view(file) == "v12.xml") {
            full.fitPropeller();
            if (mean.matches(full,input)) throw std::runtime_error("New blade inertia ignored");
        }
    }
}

void checkPremix(const std::filesystem::path& dir) {
    using namespace cycle;
    using namespace engine_document;
    using Q = Quantity;
    const auto d = load<double>(dir/"two-stroke.xml");
    const auto inputs = d.resolve(d.design);
    auto observed = d;
    observed.physical.inputs.push_back({{Q::oilViscosity40},45,"cSt",Origin::estimated,"fixture"});
    observed.physical.inputs.push_back({{Q::oilViscosity40},52,"cSt",Origin::measured,"synthetic test reading"});
    for (int i = 0; i < 2; ++i) {
        const auto report = observed.resolve(observed.design);
        if (!report.at({Q::oilViscosity40}).supported ||
            std::abs(report.value({Q::oilViscosity40})-52e-6) > 1e-15 ||
            report.at({Q::oilViscosity100}).supported)
            throw std::runtime_error("Premix estimate displaced measurement");
        std::ranges::reverse(observed.physical.inputs);
    }
    observed.physical.inputs.push_back({{Q::oilViscosity100},65,"cSt",Origin::measured,"synthetic test reading"});
    try {
        observed.resolve(observed.design);
        throw std::runtime_error("Inverted viscosity curve accepted");
    } catch (const std::invalid_argument&) {}
    auto larger = d;
    larger.physical.inputs.push_back({{Q::journalRadius},.013,"m",Origin::userDefined,"test",true});
    if (larger.resolve(larger.design).value({Q::journalCapacity}) == inputs.value({Q::journalCapacity}))
        throw std::runtime_error("Journal geometry did not affect thermal mass");
    const auto run = [&](double interval) {
        ShaftCycle<double> engine(d,.025,100*std::numbers::pi,false,FiredCycle<double>::Initial::motored,0,{interval});
        const auto& t = engine.temperatures();
        const auto& gas = engine.charge();
        const auto initial = gas.inventory();
        double bearing = 0;
        for (int i = 0; i < 5000; ++i)
            bearing += engine.hold(.00002,{.65,.85}).bearing_J;
        engine.flushCooling();
        const auto& f = gas.totals;
        auto delta = gas.inventory();
        delta.add(initial,-1);
        delta.add(f.boundary,-1);
        const double residual = delta.energy_J+f.work_J+f.caseWork_J+f.wallHeat_J+f.chargeHeat_J-
                                f.fuelEnergy_J-f.burned_kg*44300000;
        const double expected = f.metered_kg*inputs.value({Q::oilDensity})/
                                (d.carburettor.fuelDensity_kg_m3*inputs.value({Q::premixRatio}));
        std::cout << "premix," << interval << ',' << t.journal_K() << ',' << t.case_K() << ','
                  << bearing << ',' << t.totals.journalToCase_J << ',' << residual << std::endl;
        if (!(t.journal_K() > t.case_K() && t.totals.journalToCase_J > 0 &&
              std::abs(bearing-t.totals.journal_J) < 1e-10 && std::abs(t.totals.premix_kg-expected) < 1e-15 &&
              std::abs(t.residual_J(gas)) < 1e-8 && std::abs(residual) < 1e-7))
            throw std::runtime_error("Premix journal or gas balance");
        try {
            engine.passive(1);
            throw std::runtime_error("Moving engine slept");
        } catch (const std::logic_error&) {}
        return std::array{t.journal_K(),t.case_K(),bearing};
    };
    const auto coarse = run(.002), fine = run(.001);
    if (!(std::abs(coarse[0]-fine[0]) < .02 && std::abs(coarse[1]-fine[1]) < .01 &&
          std::abs(coarse[2]/fine[2]-1) < .01))
        throw std::runtime_error("Premix heat sensitive to slow interval");
    auto hot = d;
    hot.physical.inputs.push_back({{Q::journalStart},90,"degC",Origin::userDefined,"test",true});
    ShaftCycle<double> parked(hot,.025,0,false);
    const auto& gas = parked.charge();
    const auto& t = parked.temperatures();
    const double angle = gas.angle(), fuel = gas.fuelSupply_kg(), energy = gas.inventory().energy_J;
    parked.passive(30);
    if (!(t.journal_K() < 363.15 && t.case_K() > 298.15 && t.totals.air_J > 0 && !t.totals.journal_J &&
          angle == gas.angle() && fuel == gas.fuelSupply_kg() && !gas.totals.burned_kg &&
          std::abs(gas.inventory().energy_J-energy+t.stored_J(gas)+t.totals.rejected_J()) < 1e-7))
        throw std::runtime_error("Parked engine changed phase, fuel or energy");
    ShaftCycle<double> tow(hot,.025,0,true);
    try {
        tow.passive(1);
        throw std::runtime_error("Mechanically coupled engine slept");
    } catch (const std::logic_error&) {}
}

void checkThermalFeedback(const std::filesystem::path& dir) {
    using namespace cycle;
    using Rig = ShaftCycle<double>;
    const auto run = [&](double oil, double water, double fill) {
        auto d = engine_document::load<double>(dir/"om352.xml");
        d.oil->initialTemperature_K = oil;
        d.coolant->initialTemperature_K = water;
        Rig model(d,.025,165,true,DieselRig::Initial::motored,0,{.002,fill,fill,fill});
        double friction = 0, pumps = 0;
        for (int i = 0; i < 1500; ++i) {
            const auto w = model.hold(.00002,{0,0,false,false},{0,0,20});
            friction += w.friction_J;
            pumps += w.services.oilPump_J+w.services.waterPump_J;
        }
        const auto& t = model.temperatures();
        const auto& gas = model.charge();
        const double wall = gas.cylinder(0).wall.temperature_K(), charge = gas.gasTemperature_K(0);
        std::cout << std::setprecision(10) << "feedback," << oil << ',' << water << ',' << fill << ','
                  << friction << ',' << pumps << ',' << wall << ',' << charge << ',' << t.oil_K()
                  << ',' << t.coolant_K() << ',' << t.residual_J(gas) << std::endl;
        if (!(std::abs(t.residual_J(gas)) < 1e-8 && std::isfinite(wall+charge+t.oil_K()+t.coolant_K()) &&
              friction > 0 && (fill ? pumps > 0 : pumps == 0 && t.totals.radiator_J == 0)))
            throw std::runtime_error("Depleted or operating circuits lost energy");
        return std::array{friction,wall,charge};
    };
    const auto cold = run(298.15,298.15,1), jacket = run(298.15,360,1), warm = run(360,360,1);
    if (!(warm[0] < jacket[0] && jacket[1] > cold[1] && jacket[2] > cold[2]))
        throw std::runtime_error("Thermal state did not feed back into friction and charge");
    run(298.15,298.15,0);
    const auto d = engine_document::load<double>(dir/"two-stroke.xml");
    Rig single(d,.025,100*std::numbers::pi,false);
    for (int i = 0; i < 2000; ++i) {
        const auto w = single.hold(.00002,{.85,.85});
        if (w.oilHeat_J || w.services.oilPump_J || w.services.waterPump_J ||
            !(w.journalHeat_J > 0) || std::abs(w.friction_J-w.linerHeat_J-w.journalHeat_J) > 1e-12)
            throw std::runtime_error("Premix acquired a circulating oil or coolant loop");
    }
    const auto& t = single.temperatures();
    if (!(t.totals.air_J > 0 && !t.totals.radiator_J && single.charge().totals.burned_kg > 0 &&
          std::abs(t.residual_J(single.charge())) < 1e-8))
        throw std::runtime_error("Air-cooled premix work or heat balance");
}

void premixStarts(const std::filesystem::path& dir, bool sensitivity) {
    using namespace cycle;
    using Q = engine_document::Quantity;
    std::cout << std::setprecision(10)
              << "drawing,dt_us,first_ms,rpm_500ms,rpm_1000ms,bearing_K,case_K,liner_K,"
                 "fuel_mg,journal_J,residual_J,gap_um,capacity_J_K,conductance_W_K,"
                 "to_case_J,viscosity_mPa_s,trial\n";
    for (auto file : {"two-stroke.xml","canal-launch.xml","jacobsen-ge12b.xml"}) {
        auto d = engine_document::load<double>(dir/file);
        for (auto& v : d.volumes) v.wall_K = 298.15;
        if (!d.starter) throw std::runtime_error("Missing prescribed starter curve");
        const auto run = [&](int us, const auto& drawing, std::string_view trial) {
            const auto fields = drawing.resolve(drawing.design);
            ShaftCycle<double> engine(drawing,.025,0,false);
            double first = 0, middle = 0;
            const auto& t = engine.temperatures();
            const auto& gas = engine.charge();
            for (int i = 1; i <= 1000000/us; ++i) {
                const double rpm = engine.speed_rad_s()*30/std::numbers::pi;
                const auto& s = *drawing.starter;
                const double drive = i*us > 250000 ? 0 :
                    s.stallTorque_Nm*std::clamp(1-rpm/s.noLoadSpeed_rpm,0.,1.);
                engine.advance(us*1e-6,{.65,.85},{drive});
                if (!first && gas.totals.burned_kg > 0) first = i*us*.001;
                if (i*us == 500000) middle = engine.speed_rad_s()*30/std::numbers::pi;
            }
            engine.flushCooling();
            const double rpm = engine.speed_rad_s()*30/std::numbers::pi;
            std::cout << file << ',' << us << ',' << first << ',' << middle << ',' << rpm << ','
                      << t.journal_K() << ',' << t.case_K() << ',' << gas.cylinder(0).wall.temperature_K()
                      << ',' << gas.totals.metered_kg*1e6 << ',' << t.totals.journal_J
                      << ',' << t.residual_J(gas) << ',' << fields.value({Q::bearingClearance})*1e6
                      << ',' << fields.value({Q::journalCapacity}) << ',' << fields.value({Q::journalConductance})
                      << ',' << t.totals.journalToCase_J << ',' << engine.journalViscosity_Pas()*1000
                      << ',' << trial << std::endl;
            if (!(first > 0 && middle > 0 && rpm > 0 && t.journal_K() > t.case_K() &&
                  std::abs(t.residual_J(gas)) < 1e-7))
                throw std::runtime_error("Premix cold start or energy balance failed");
            return std::array{first,rpm,t.journal_K(),gas.totals.metered_kg};
        };
        const auto coarse = run(20,d,"baseline");
        if (sensitivity) {
            const auto fields = d.resolve(d.design);
            for (auto quantity : {Q::bearingClearance,Q::journalConductance}) {
                const auto& value = fields.at({quantity}).input;
                if (value.origin != engine_document::Origin::estimated) continue;
                for (double scale : {.8,1.2}) {
                    auto trial = d;
                    auto field = value;
                    field.value *= scale;
                    field.origin = engine_document::Origin::userDefined;
                    field.source = "sensitivity only";
                    std::erase_if(trial.physical.inputs,[&](const auto& v) { return v.id == field.id; });
                    trial.physical.inputs.push_back(field);
                    run(20,trial,quantity == Q::bearingClearance ? "clearance" : "conductance");
                }
            }
            continue;
        }
        const auto fine = run(10,d,"baseline");
        if (!(std::abs(coarse[0]-fine[0]) < .5 && std::abs(coarse[1]/fine[1]-1) < .03 &&
              std::abs(coarse[2]-fine[2]) < .2 && std::abs(coarse[3]/fine[3]-1) < .03))
            throw std::runtime_error("Premix start failed refinement check");
    }
}

// Keep complete cycles separate so that transient reversals of brake
// work cannot cancel in a long mean.
void cycleHistory(const std::filesystem::path& dir) {
    using namespace cycle;
    std::cout << std::setprecision(10)
              << "engine,rpm,step_us,cycle,throttle,indicated_J,friction_J,other_J,"
                 "brake_J,received_J,metered_mg,burned_mg,wall1_K,wall_ms,"
                 "journal_J,premix_journal_40C_J,premix_brake_40C_J,journal_K,case_K\n";
    for (auto file : {"two-stroke.xml","om352.xml","v12.xml"}) {
        const auto d = engine_document::load<double>(dir/file);
        const int rpm = d.scavenging ? 3000 : 1500;
        const double omega = rpm*std::numbers::pi/30;
        const double area = std::numbers::pi*d.design.bore_m*d.design.bore_m/4;
        ContactLoss<double> original(d), warm(d);
        warm.setTemperature(313.15);
        for (int us : {20,10}) {
            const double dt = us*1e-6;
            const int steps = (d.scavenging ? 60000000 : 120000000)/rpm/us;
            ShaftCycle<double> engine(d,.025,rpm*std::numbers::pi/30,true,DieselRig::Initial::motored);
            const auto& gas = engine.charge();
            const auto& heat = engine.temperatures();
            for (int cycle = 1; cycle <= 10; ++cycle) {
                const double throttle = cycle <= 5 ? .65 : .30;
                const auto before = gas.totals;
                const auto startHeat = heat.totals.received_J;
                const auto initial = gas.angle();
                const auto start = Clock::now();
                double brake = 0, indicated = 0, friction = 0, other = 0;
                double journal = 0, reconstructed = 0, at40 = 0;
                for (int i = 0; i < steps; ++i) {
                    if (d.scavenging && !d.oil && d.layout.cylinders.size() == 1) {
                        // Replay the identical rod load at two film temperatures.
                        // No heat, force or control from this diagnostic feeds back.
                        const auto& c = d.layout.cylinders.front();
                        const double h = 1e-4, a = gas.angle();
                        const double curvature = (2*c.pistonPinDistance_m(a)-c.pistonPinDistance_m(a+h)-
                                                  c.pistonPinDistance_m(a-h))/(h*h);
                        const double load = std::abs((gas.pressure_Pa(0)-gas.underside_Pa())*area-
                                                     d.design.pistonMass_kg*curvature*omega*omega);
                        const auto loss = [&](const auto& model) {
                            return (model.mainTorque(load,omega)+model.rodTorque(load,omega))*omega*dt;
                        };
                        original.setTemperature(heat.journal_K());
                        reconstructed += loss(original);
                        at40 += loss(warm);
                    }
                    const auto w = engine.hold(dt,{throttle,.85},{0,0,20});
                    brake += w.brake_J;
                    journal += w.bearing_J;
                    indicated += w.indicated_J;
                    friction += w.friction_J;
                    other += w.accessories_J+w.impeller_J+w.crank_J+w.pistons_J;
                }
                const double elapsed = elapsedUs(start)/1000;
                const double angle = (d.scavenging ? 2 : 4)*std::numbers::pi;
                if (!(std::abs(gas.angle()-initial-angle) < 1e-8 &&
                      std::abs(brake+friction+other-indicated) < 1e-7 &&
                      std::abs(heat.residual_J(gas)) < 1e-6))
                    throw std::runtime_error("Incomplete averaging cycle or lost work");
                std::cout << file << ',' << rpm << ',' << us << ',' << cycle << ',' << throttle
                          << ',' << indicated << ',' << friction << ',' << other << ',' << brake
                          << ',' << heat.totals.received_J-startHeat
                          << ',' << (gas.totals.metered_kg-before.metered_kg)*1e6
                          << ',' << (gas.totals.burned_kg-before.burned_kg)*1e6
                          << ',' << gas.cylinder(0).wall.temperature_K() << ',' << elapsed << ',' << journal;
                if (reconstructed) {
                    if (std::abs(reconstructed-journal) > 1e-5)
                        throw std::runtime_error("Premix journal load reconstruction disagreed");
                    std::cout << ',' << at40 << ',' << brake+journal-at40;
                } else std::cout << ",,";
                std::cout << ',' << heat.journal_K() << ',' << heat.case_K() << std::endl;
            }
        }
    }
}

void warmupSweep(const std::filesystem::path& dir) {
    using namespace cycle;
    constexpr double dt = .00002;
    std::cout << std::setprecision(10)
              << "engine,time_s,wall1_K,oil_K,coolant_K,gasToWall_J,contacts_J,auxHeat_J,"
                 "rejected_J,stored_J,residual_J,burned_kg,elapsed_ms,us_per_tick\n";
    for (auto file : {"two-stroke.xml","om352.xml","v12.xml"}) {
        auto d = engine_document::load<double>(dir/file);
        for (auto& v : d.volumes) v.wall_K = 298.15;
        if (d.oil) d.oil->initialTemperature_K = 298.15;
        if (d.coolant) d.coolant->initialTemperature_K = 298.15;
        const double rpm = d.scavenging ? 3000 : 1600;
        ShaftCycle<double> model(d,.025,rpm*std::numbers::pi/30,false,DieselRig::Initial::motored);
        const auto& t = model.temperatures();
        const auto& gas = model.charge();
        double friction = 0, auxiliary = 0;
        const auto start = Clock::now();
        for (int i = 1; i <= 120000; ++i) {
            const auto w = model.hold(dt,{.65,.85},{0,0,20});
            friction += w.friction_J;
            auxiliary += w.services.oilPump_J+w.services.waterPump_J+w.services.coolerPump_J+
                         w.clutchHeat_J+w.blowerHeat_J;
            if (i != 6000 && i != 30000 && i != 60000 && i != 120000) continue;
            const double us = elapsedUs(start);
            const double residual = gas.totals.wallHeat_J+gas.totals.chargeHeat_J+friction+auxiliary-
                                    t.totals.rejected_J()-t.stored_J(gas);
            std::cout << file << ',' << i*dt << ',' << gas.cylinder(0).wall.temperature_K() << ',';
            if (d.oil) std::cout << t.oil_K();
            std::cout << ',';
            if (d.coolant) std::cout << t.coolant_K();
            std::cout << ',' << gas.totals.wallHeat_J << ',' << friction << ',' << auxiliary << ','
                      << t.totals.rejected_J() << ',' << t.stored_J(gas) << ',' << residual << ','
                      << gas.totals.burned_kg << ',' << us/1000 << ',' << us/i << std::endl;
            if (!(std::abs(residual) < 1e-6 && std::abs(t.residual_J(gas)) < 1e-6 && gas.totals.burned_kg > 0))
                throw std::runtime_error("Warm-up energy balance or combustion failure");
        }
    }
}

void checkBalances() {
    using namespace gas_audit;
    constexpr Tolerance budget{1e-14, 1e-12, 1e-9, 1e-10};
    constexpr double dt = 2e-5;
    FuelComposition<double> mix;
    mix.octaneRating = 100;
    mix.gasFuelFraction = .05;
    mix.oxygenFraction = .22;
    mix.inertGasFraction = .73;
    mix.gasFuelTemperature_Kelvin = mix.oxidizerTemperature_Kelvin = 600;
    mix.mass_kg = .001;
    PipeComponent<double> hot(mix, 350, .001);
    auto ambient = mix;
    ambient.gasFuelFraction = 0;
    ambient.oxygenFraction = .23;
    ambient.inertGasFraction = .77;
    ambient.oxidizerTemperature_Kelvin = 290;
    PipeComponent<double> cold(ambient, 290, .001);
    auto passage = hot.connectGas(cold, 1e-4);
    Balance source("upstream", 0, Inventory::gas(mix));
    Balance receiver("receiver", 0, Inventory::gas(ambient));
    auto omitted = receiver;
    if (!(passage.exchangeGasAudited(dt, &source, &receiver) < 0))
        throw std::runtime_error("Expected a nonzero transfer");
    source.verify(dt, Inventory::gas(hot.getComposition()), budget);
    receiver.verify(dt, Inventory::gas(cold.getComposition()), budget);
    bool detected = false;
    try {
        omitted.verify(dt, Inventory::gas(cold.getComposition()), budget);
    } catch (const std::runtime_error& error) {
        detected = std::string(error.what()).contains("receiver [0.000000, 0.000020] s: unbalanced mass_kg");
    }
    if (!detected) throw std::runtime_error("Omitted receiving transfer not detected");

    // A fixed reservoir supplies the open control volume, in reverse order.
    hot.setFixedState(true);
    auto reverse = cold.connectGas(hot, 1e-4);
    if (!(reverse.exchangeGasAudited(dt, &receiver, nullptr) > 0))
        throw std::runtime_error("Wrong reverse flow sign");
    receiver.verify(2*dt, Inventory::gas(cold.getComposition()), budget);

    Balance closed("rigid reaction", 0, Inventory::gas(mix));
    double heat = 0, burned = 0;
    mix.evolve(dt, 350, .001, true, 10, &heat, 0, &burned);
    if (!(burned > 0 && heat < 0)) throw std::runtime_error("Missing heat or reaction");
    closed.receive({.energy_J = heat});
    closed.receive(Inventory::reaction(burned, 31.998*12.5/114.2285, 44.3e6));
    closed.verify(dt, Inventory::gas(mix), budget);

    // Constant force accelerates the entire parcel. Both impulse and the
    // associated work must be supplied, not just its thermal energy.
    Balance moving("accelerating parcel", 0, Inventory::gas(ambient));
    const double force = 100, speed = force * dt / ambient.mass_kg;
    moving.receive({.momentum_Ns = force * dt, .energy_J = force * .5 * speed * dt});
    moving.verify(dt, Inventory::gas(ambient, speed), budget);
}

// Start and finish at BDC. The motor applies constant torque, not a speed
// constraint. Integrate exactly two turns, with no valves, friction or fuel.
struct CycleError {
    double gas, linkage, inertia;
};

CycleError motored(int steps, bool insulated) {
    constexpr double stroke = .09, area = .006, clearance = .00006;
    constexpr double pistonMass = .65, wallCapacity = 400, motor = 1.5;
    constexpr double pi = std::numbers::pi_v<double>;
    FuelComposition<double> gas;
    gas.mass_kg = .00065;
    gas.inertGasFraction = 1;
    gas.oxidizerTemperature_Kelvin = 320;
    PipeComponent<double> chamber(gas, 320, clearance + area*stroke);
    chamber.setWallThermalProperties(wallCapacity);
    Cylinder<double> piston(chamber, stroke, area, clearance, nullptr, 0, pistonMass);
    Crankshaft<double> crank(.12);
    crank.setAngle_rad(pi);
    crank.setSpeed_rad_s(160);
    CrankshaftConnection<double> rod(piston, crank);
    const auto kinetic = [&] {
        const double w = crank.getSpeed_rad_s();
        return .5 * crank.getEffectiveMomentOfInertia_kgm2() * w*w;
    };
    const double initialKE = kinetic(), initialU = gas.getInternalEnergy_J();
    const double initialPressure = chamber.getPressure_kPa();
    double pv = 0, shaft = 0, heat = 0;
    const double dtheta = 4*pi / steps;
    const auto start = Clock::now();
    for (int i=0; i<steps; ++i) {
        piston.calculateForces();
        const double pressure = chamber.getPressure_kPa(), volume = chamber.getVolume_m3();
        const double w = crank.getSpeed_rad_s();
        const auto [slope, curvature] = rod.getPistonMotion(crank.getAngle_rad());
        const double torque = slope * piston.getPistonForce_N();
        const double accel = (motor + torque - pistonMass*slope*curvature*w*w)
                             / crank.getEffectiveMomentOfInertia_kgm2();
        // The legacy integrator advances angle with its end-of-step speed:
        // dtheta = dt * (w + accel * dt). Solve for the positive small root.
        const double dt = 2*dtheta / (w + std::sqrt(w*w + 4*accel*dtheta));
        crank.applyTorque_Nm(motor);
        crank.updateConfiguration(dt);
        if (i + 1 == steps / 4 && !(chamber.getPressure_kPa() > initialPressure))
            throw std::runtime_error("No compression at first TDC");
        pv += 500*(pressure + chamber.getPressure_kPa()) * (chamber.getVolume_m3() - volume);
        shaft += torque*dtheta;
        const double wall = chamber.getWallTemperature_Kelvin();
        chamber.evolve(dt, insulated ? 0. : 10.);
        heat += wallCapacity * (wall - chamber.getWallTemperature_Kelvin());
    }
    const double cost = elapsedUs(start)/steps;
    const double deltaKE = kinetic() - initialKE;
    const double deltaU = chamber.getComposition().getInternalEnergy_J() - initialU;
    if (!(std::abs(crank.getAngle_rad()-pi) < 1e-10 && (insulated ? heat==0 : heat < 0)))
        throw std::runtime_error("Incomplete motored cycle or incorrect wall transfer");
    if (insulated && !(std::abs(deltaU) < 1e-8 && std::abs(pv) < 1e-8))
        throw std::runtime_error("Insulated cycle failed to recover its initial state");
    const CycleError error{deltaU + pv - heat, shaft - pv, deltaKE - shaft - motor*4*pi};
    std::cout << "motored," << steps << ',' << insulated << ',' << pv << ',' << shaft << ',' << heat
              << ',' << deltaU << ',' << deltaKE << ',' << error.gas << ',' << error.linkage << ',' << error.inertia
              << ',' << cost << '\n';
    return error;
}

void checkMotored() {
    std::cout << "case,steps,insulated,pV_J,shaft_J,heat_in_J,dU_J,dKE_J,gas_err_J,link_err_J,inertia_err_J,us_per_step\n";
    for (bool insulated : {true,false}) {
        auto coarse = motored(1000, insulated);
        for (int steps : {2000,4000,8000}) {
            const auto fine = motored(steps, insulated);
            // Symmetric insulated compression can cancel to roundoff.
            for (auto term : {&CycleError::gas, &CycleError::linkage, &CycleError::inertia})
                if (!(std::abs(fine.*term) <= .65 * std::abs(coarse.*term) + 1e-8))
                    throw std::runtime_error("Motored work discrepancy did not converge");
            coarse = fine;
        }
        if (std::abs(coarse.gas) > 1e-4 || std::abs(coarse.linkage) > .3 || std::abs(coarse.inertia) > .3)
            throw std::runtime_error("Motored work discrepancy exceeded the legacy error budget");
    }
    // Same sealed chamber and crank increments, with variable heat capacity.
    // Use independent pressure quadrature to check the entropy inversion.
    for (int steps : {1000,2000,4000,8000}) {
        cycle::Charge<double> charge({.00065}, .0006, 320.);
        const double initial = charge.energy_J();
        double work = 0, gross = 0;
        const auto start = Clock::now();
        for (int k = 1; k <= steps; ++k) {
            const double a = std::numbers::pi*(1.+4.*k/steps);
            const double s = .5*std::sin(a);
            const double drop = 2.5-.5*std::cos(a)-std::sqrt(4-s*s);
            const double v = .00006+.00054*drop, dv = v-charge.volume_m3();
            const double pressure = charge.pressure_Pa();
            charge.displace(v);
            const double dw = .5*(pressure+charge.pressure_Pa())*dv;
            work += dw;
            gross += std::abs(dw);
        }
        const double cost = elapsedUs(start)/steps;
        const double error = charge.energy_J()-initial+work;
        std::cout << "variable_cp," << steps << ',' << error << ',' << cost << '\n';
        if (!(gross > 0 && std::abs(error) <= 1e-8 + 1e-10*gross && std::abs(work) < 1e-7))
            throw std::runtime_error("Variable-cp motored cycle failed");
    }
}

// A speed-controlled brake is an input, never a target power. All events are
// indexed by solver tick, independent of host timing, audio and rendering.
struct Segment {
    int ticks;
    Atmosphere air;
    float throttle, mixture, brakeRPM;
};

struct Recording {
    const char* drawing;
    int cylinders;
    float dt;
    std::array<Segment, 3> segments;
};

constexpr Recording recordings[] = {
    {"two-stroke", 1, .00002f, {{{5000, {}, .45f, .8f, 3000},
                                 {7500, {}, .85f, .8f, 3600},
                                 {5000, {98, 20}, .35f, .75f, 3000}}}},
    {"om352", 6, .00002f, {{{5000, {}, .35f, 1, 1200},
                             {7500, {}, .85f, 1, 1800},
                             {5000, {98, 20}, .45f, 1, 1500}}}},
    {"v12", 12, .00002f, {{{5000, {}, .45f, .8f, 1500},
                            {7500, {}, .85f, .8f, 2100},
                            {5000, {98, 20}, .35f, .75f, 1800}}}}
};

struct Sample {
    double time, angle, speed, pressure, fuel, burned, brakeImpulse;
    bool operator==(const Sample&) const = default;
};

std::vector<Sample> replay(const Recording& input, const engine_document::Document& drawing,
                           bool split = false, double* us = nullptr) {
    auto engine = drawing.assemble(drawing.design);
    engine.switchOffElectricalSystems();
    engine.setClutchEngaged(false);
    engine.setFuelPumpEnabled(true);
    for (std::size_t i = 0; i < engine.getMagnetoCount(); ++i) engine.setMagnetoEnabled(i, true);
    auto& shaft = *engine.getCrankshaft();
    const auto& chamber = engine.getPipeComponent(drawing.layout.cylinders.front().chamberPipe);
    std::vector<Sample> trace;
    cycle::EventSchedule schedule(drawing);
    double phase = drawing.crankAngle_rad;
    std::size_t substeps = 0, events = 0;
    double impulse = 0;
    const auto start = Clock::now();
    for (const auto& segment : input.segments) {
        engine.setAtmosphere(segment.air);
        engine.setThrottle(segment.throttle);
        engine.setMixture(segment.mixture);
        const float omega = segment.brakeRPM * std::numbers::pi_v<float> / 30;
        for (int tick = 0; tick < segment.ticks; ++tick) {
            shaft.setSpeed_rad_s(omega);
            const double inertia = shaft.getEffectiveMomentOfInertia_kgm2();
            if (split) {
                phase = schedule.advance(phase,input.dt,omega,omega,engine.getAdditionalAdvance_rad(),
                    [&](double dt,double,double) { engine.evolveState(float(dt)); ++substeps; },
                    [&](const cycle::Event&,int) { ++events; });
            } else engine.evolveState(input.dt);
            impulse += inertia * (shaft.getSpeed_rad_s() - omega);
            trace.push_back({engine.getSimulatedTime_s(), engine.getCrankshaftAngle_rad(),
                             shaft.getSpeed_rad_s(), chamber.getPressure_kPa(),
                             engine.getTotalFuelConsumed_kg(), chamber.getTotalFuelBurned_kg(), impulse});
            const auto& s = trace.back();
            if (!std::isfinite(s.time + s.angle + s.speed + s.pressure + s.fuel + s.burned + s.brakeImpulse)
                || s.pressure <= 0 || s.fuel < 0 || s.burned < 0)
                throw std::runtime_error("Invalid state at tick " + std::to_string(trace.size()));
        }
    }
    if (us) *us = elapsedUs(start)/trace.size();
    if (split) std::cout << "split_counts," << substeps << ',' << events << '\n';
    return trace;
}

void petrolSweep(const std::filesystem::path& dir) {
    bool qualified = true;
    std::cout << std::setprecision(10)
              << "kind,engine,mode,rpm,throttle,dt_s,cycles,dx_m,metered_kg,burned_kg,escaped_kg,work_J,"
                 "peak_Pa,CA50,auto,sparks,extrapolated,mass_kg,energy_J,species_kg,wall_ms,CA10,CA90,"
                 "compressor_J,case_J,residual\n";
    for (const auto& recording : recordings) {
        if (recording.cylinders == 6) continue;
        const auto path = dir/(std::string(recording.drawing)+".xml");
        double cost = 0;
        replay(recording,engine_document::load<float>(path),false,&cost);
        std::cout << "legacy_us_per_tick," << recording.drawing << ',' << cost << std::endl;
        auto d = engine_document::load<double>(path);
        d.crankAngle_rad = (d.scavenging ? 1 : 3)*std::numbers::pi;
        for (int i = 0; i < 2; ++i) {
            const auto& segment = recording.segments[i];
            const auto run = [&](double dt) {
                return fired(d,segment.brakeRPM,segment.throttle,dt,1,IgnitionCase::normal,.025,2,
                             cycle::FiredCycle<double>::Walls::insulated);
            };
            const auto candidate = run(.00002), refined = run(.00001), reference = run(.000005);
            for (const auto& a : {candidate,refined}) {
                const double angle = std::abs(a.ca50-reference.ca50);
                const double pressure = std::abs(a.peak/reference.peak-1);
                const double work = std::abs(a.work/reference.work-1);
                const double fuel = std::abs(a.metered/reference.metered-1);
                const bool pass = a.converged(reference);
                qualified &= pass;
                std::cout << "refinement," << recording.drawing << ',' << segment.brakeRPM << ',' << angle
                          << ',' << pressure << ',' << work << ',' << fuel << ',' << (pass ? "pass" : "fail")
                          << std::endl;
            }
        }
    }
    if (!qualified) throw std::runtime_error("Petrol timestep screen failed");
}

void checkReplay(const std::filesystem::path& dir, const Recording& input) {
    const auto path = dir / (std::string(input.drawing) + ".xml");
    auto drawing = engine_document::load<float>(path);
    if (drawing.layout.cylinders.size() != input.cylinders)
        throw std::runtime_error("Unexpected cylinder count");
    drawing.reference.reset();
    double baseCost{};
    const auto first = replay(input, drawing, false, &baseCost);
    const auto second = replay(input, engine_document::load<float>(path));
    if (first.size() != second.size()) throw std::runtime_error("Replay length changed");
    for (std::size_t i = 0; i < first.size(); ++i)
        if (first[i] != second[i]) throw std::runtime_error("Replay diverged at tick " + std::to_string(i + 1));
    if (input.cylinders == 12) {
        double cost{};
        const auto refined = replay(input, drawing, true, &cost);
        const auto& a = first.back();
        const auto& b = refined.back();
        std::cout << "split_v12," << baseCost << ',' << cost << ',' << b.time-a.time << ','
                  << std::remainder(b.angle-a.angle,2*std::numbers::pi) << ',' << b.pressure-a.pressure
                  << ',' << b.fuel-a.fuel << ',' << b.brakeImpulse-a.brakeImpulse << '\n';
        if (!(std::abs(b.time-a.time) < 1e-8 && b.burned > 0))
            throw std::runtime_error("Event-resolved replay lost time or firing");
    }

    std::size_t tick = 0;
    for (const auto& segment : input.segments) {
        tick += segment.ticks;
        const auto& s = first.at(tick - 1);
        std::cout << input.drawing << ',' << std::numeric_limits<float>::digits << ',' << input.dt
                  << ',' << tick << ',' << segment.air.pressure_kPa << ',' << segment.air.temperature_C
                  << ',' << segment.throttle << ',' << segment.mixture << ',' << segment.brakeRPM
                  << ',' << s.time << ',' << s.angle << ',' << s.speed << ',' << s.pressure
                  << ',' << s.fuel << ',' << s.burned << ',' << s.brakeImpulse << '\n';
    }
    if (first.back().fuel <= 0 || first.back().burned <= 0 ||
        std::abs(first.back().time - tick * double(input.dt)) > input.dt)
        throw std::runtime_error("Replay did not advance through a fired sequence");
}
}

// Build a non-stock installation out of a drawing, an accessory circuit
// and interchangeable rotating parts. No stock engine identifier is used by the drive.
static void checkComponentAssembly(const std::filesystem::path& directory) {
    using Drive=cycle::MountedDrive<float>;
    auto parts=engine_document::load<float>(directory/"v8.xml");
    parts.name="Workshop component test";
    auto& layout=parts.layout;
    const auto bus=std::ranges::find(layout.electricDevices,ElectricDeviceRole::bus,&ElectricDeviceLayout<float>::role);
    if(bus==layout.electricDevices.end()) throw std::runtime_error("Missing supply bus");
    const auto junction=std::size_t(bus-layout.electricDevices.begin());
    const auto lamp=addElectricDevice(layout,ElectricDeviceRole::accessoryLoad,
                                     {.2f,.6f,.2f},{.025f,.025f,.025f});
    for(auto pin:{DevicePin::a,DevicePin::b}) addWire(layout,junction,lamp,2.5f,pin,pin);
    auto motor=[&] {
        auto host=Drive::assemble(parts);
        host.switchOffElectricalSystems();
        host.setBatteryMaster(true);
        host.setGroundPower(true);
        host.setFilament(lamp,30,true);
        host.setStarterEngaged(true);
        for(int i=0;i<100;++i) host.evolveState(.0004f);
        const auto status=host.getElectricalStatus();
        if(!host.predictiveInstalled() || !status || !(std::abs(status->devices.at(lamp).current_A)>.01f))
            throw std::runtime_error("Assembled accessory was not powered");
        const auto rpm=host.getCranckshaftRPM();
        const auto gear=parts.ratio*1.25f;
        host.setTransmissionGearRatio(gear);
        host.evolveState(.0004f);
        if(!(rpm>0) || std::abs(host.getCrankshaft()->getSpeed_rad_s()-
            gear*host.getDriveshaft()->getSpeed_rad_s())>.001f)
            throw std::runtime_error("Replacement reduction gear did not drive the hub");
        return rpm;
    };
    const auto standard=motor();
    parts.crankInertia*=2;
    const auto heavy=motor();
    if(!(heavy<standard)) throw std::runtime_error("Heavier crank did not slow spin-up");
    std::cout<<"predictive_components,"<<standard<<','<<heavy<<std::endl;
    layout.incomplete=true;
    auto draft=Drive::assemble(parts);
    if(draft.predictiveInstalled()) throw std::runtime_error("Dismantled engine has an active drive");
    try { draft.evolveState(.0004f); }
    catch(const std::logic_error&) { return; }
    throw std::runtime_error("Dismantled engine ran");
}

static void checkMountedDrawings(const std::filesystem::path& directory) {
    using Drive=cycle::MountedDrive<float>;
    checkComponentAssembly(directory);
    unsigned failed=0;
    for(auto name:engine_document::stockNames) try {
        auto d=engine_document::load<float>(directory/(std::string(name)+".xml"));
        auto engine=Drive::assemble(d,Drive::Initial::motored);
        engine.setFuelPumpEnabled(true);
        engine.setThrottle(.75f);
        engine.setMixture(.8f);
        for(std::size_t i=0;i<engine.getMagnetoCount();++i) engine.setMagnetoEnabled(i,true);
        constexpr float speed=1200*std::numbers::pi_v<float>/30;
        engine.getCrankshaft()->setSpeed_rad_s(speed);
        engine.getDriveshaft()->setSpeed_rad_s(speed/d.ratio);
        engine.startExhaustRecording({d.exhaustPipes[0],d.exhaustPipes[1]},
            {d.tailpipes[0],d.tailpipes[1]},1./48000);
        const auto us=cycle::MountedDrive<float>::interval(d).count();
        for(int i=0;i<300000/us;++i) engine.evolveState(float(us*1e-6));
        auto pose=engine.getSceneState(d.exhaustPipes,d.tailpipes);
        auto pressure=engine.getPipeComponentState(d.layout.cylinders.front().chamberPipe).getPressure_kPa();
        std::vector<float> p,flow;
        const auto count=engine.takeRecordedPressureSamples(p,&flow);
        const auto rpm=engine.getCranckshaftRPM();
        const auto fuel=engine.getTotalFuelConsumed_kg();
        std::cout<<"predictive_stand,"<<name<<','<<rpm<<','<<fuel<<','<<pressure<<','<<count<<std::endl;
        if(!engine.predictiveInstalled() || !std::isfinite(rpm) || rpm==1200 || !(pressure>0) ||
           !(fuel>0) || pose.pistonDrop.size()!=d.layout.cylinders.size() ||
           count<14399 || flow.size()!=p.size() ||
           !std::ranges::all_of(flow,[](float x){return std::isfinite(x);}) ||
           !std::ranges::any_of(flow,[](float x){return std::abs(x)>1e-7f;}))
            throw std::runtime_error("Missing shaft response, fuel use, pose or exhaust");
        auto restored=Drive::assemble(d);
        if(!restored.predictiveInstalled() || restored.getSimulatedTime_s()!=0)
            throw std::runtime_error("Cold reassembly failed");
        restored.switchOffElectricalSystems();
        for(int i=0;i<100;++i) restored.evolveState(float(us*1e-6));
        if(!(restored.getSimulatedTime_s()>0 && std::abs(restored.getCranckshaftRPM())<1))
            throw std::runtime_error("Unpowered engine failed to settle at rest");
        if(name=="v8") {
            d.design.pistonMass_kg*=1.02f;
            auto edited=Drive::assemble(d);
            edited.switchOffElectricalSystems();
            edited.setBatteryMaster(true);
            edited.setGroundPower(true);
            edited.setFuelPumpEnabled(true);
            edited.setThrottle(.75f);
            edited.setMixture(.8f);
            for(std::size_t i=0;i<edited.getMagnetoCount();++i) edited.setMagnetoEnabled(i,true);
            edited.setStarterEngaged(true);
            for(int i=0;i<2500;++i) {
                if(i==1300) edited.setStarterEngaged(false);
                edited.evolveState(float(us*1e-6));
            }
            std::cout<<"predictive_edited_start,"<<name<<','<<edited.getCranckshaftRPM()<<std::endl;
            if(!(edited.getCranckshaftRPM()>500 && edited.getTotalFuelConsumed_kg()>0))
                throw std::runtime_error("Cold start of edited stand failed");
        }
    } catch(const std::exception& e) {
        std::cerr<<name<<": "<<e.what()<<std::endl;
        ++failed;
    }
    if(failed) throw std::runtime_error("Predictive stand checks failed");
}

int main(int argc, char** argv) try {
    if(argc==3 && std::string_view(argv[2])=="--mounted") {
        checkMountedDrawings(argv[1]);
        return 0;
    }
    if(argc==3 && std::string_view(argv[2])=="--stock-qualification") {
        checkColdRollback(argv[1],true);
        return 0;
    }
    if (argc == 3 && (std::string_view(argv[2]) == "--premix-start" ||
                      std::string_view(argv[2]) == "--premix-sensitivity")) {
        premixStarts(argv[1],std::string_view(argv[2]) == "--premix-sensitivity");
        return 0;
    }
    comparison::checkComparison();
    if (argc == 3 && std::string_view(argv[2]) == "--naca-bench") {
        naca::report(std::cout,argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--compare") {
        comparison::report(std::cout,argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--mesh-waves") {
        checkResolution();
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--mesh-budget") {
        checkAdaptive(argv[1],true);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--adaptive") {
        checkAdaptive(argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--handoff") {
        checkHandoffs(argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--cycle-history") {
        cycleHistory(argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--warmup") {
        warmupSweep(argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--shaft") {
        shaftSweep(argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--diesel") {
        dieselSweep(argv[1]);
        return 0;
    }
    if (argc == 3 && std::string_view(argv[2]) == "--petrol") {
        petrolSweep(argv[1]);
        return 0;
    }
    if (argc != 2) throw std::invalid_argument("Expected the engine drawings directory");
    comparison::checkRatingIsolation(argv[1]);
    naca::checkBench(argv[1]);
    checkProperties<float>();
    checkProperties<double>();
    checkCharge<float>();
    checkCharge<double>();
    checkZones<float>();
    checkZones<double>();
    checkCylinderWall<float>();
    checkCylinderWall<double>();
    checkFlame();
    checkPetrol(argv[1]);
    checkDiesel(argv[1]);
    checkDieselStart(argv[1]);
    checkOverrun(argv[1]);
    checkTimeline(argv[1]);
    checkColdRollback(argv[1]);
    checkPresentation(argv[1]);
    checkWorkers(argv[1]);
    checkMountedDrawings(argv[1]);
    checkScheduling(argv[1]);
    checkAdaptive(argv[1]);
    checkHandoffs(argv[1]);
    checkShaft(argv[1]);
    checkContactLoss(argv[1]);
    checkAccessories(argv[1]);
    checkCooling(argv[1]);
    checkThermalFeedback(argv[1]);
    checkPremix(argv[1]);
    checkAverages(argv[1]);
    checkEvents(argv[1]);
    checkDucts();
    checkResolution();
    checkRemesh<float>();
    checkRemesh<double>();
    checkDuctTransitions<float>();
    checkDuctTransitions<double>();
    checkFloatTransport();
    checkBatchedTransport();
    checkNetwork();
    checkDuctOutlet();
    checkRunners(argv[1],false);
    checkExhaustGeometry(argv[1]);
    checkRunners(argv[1],true);
    checkBalances();
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    checkMotored();
    std::cout << "engine,precision_bits,dt_s,tick,kPa,C,throttle,mixture,brake_rpm,"
                 "elapsed_s,angle_rad,post_step_rad_s,chamber_kPa,fuel_kg,chamber_burned_kg,brake_Nms\n";
    for (const auto& input : recordings) checkReplay(argv[1], input);
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
