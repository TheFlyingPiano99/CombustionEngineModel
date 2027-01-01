#pragma once
#include "engine/fired_cycle.hpp"
#include "engine/thermal_circuit.hpp"

namespace SimulatorSandbox {

namespace cycle {
// A single rotating group. The gear ratio is crank speed / output speed.
// Driving torque acts on the crank, positive output torque loads the hub.
template<class T>
class ShaftCycle {
    using Drawing = engine_document::BasicDocument<T>;
    using Gas = FiredCycle<T>;
    using Controls = typename Gas::Controls;
    struct Motion { double slope, curvature; };
    struct State {
        double inertia{}, gasTorque{}, inertiaTorque{}, bearing{}, rings{};
    };
public:
    struct Load {
        double drive_Nm{}, output_Nm{}, airSpeed_m_s{};
        bool starter{};
    };
    struct Work {
        Services services;
        double indicated_J{}, drive_J{}, accessories_J{}, friction_J{};
        double compressor_J{}, blowerHeat_J{}, clutchHeat_J{}, impeller_J{};
        double bearing_J{}, rings_J{}, oilHeat_J{}, linerHeat_J{}, journalHeat_J{};
        double crank_J{}, pistons_J{}, hub_J{}, brake_J{}, output_J{}, controller_J{};
        double crankResidual() const {
            return indicated_J-friction_J-accessories_J-impeller_J-crank_J-pistons_J-brake_J;
        }
        double hubResidual() const {
            return brake_J+drive_J+controller_J-hub_J-output_J;
        }
    };
    struct Kinetic {
        double crank, pistons, hub, impeller;
        double total() const { return crank+pistons+hub+impeller; }
    };

    ShaftCycle(const Drawing& drawing, T dx, double initialSpeed, bool coupled,
               typename Gas::Initial initial = Gas::Initial::cold, unsigned initialGear = 0, CoolingSetup cooling = {},
               std::shared_ptr<const CycleGeometry<T>> geometry = {})
        : d(drawing), gas(d,dx,initial,Gas::Walls::conducting,std::move(geometry)), trial(gas), contacts(d,cooling.oilFill), services(d), thermal(d,cooling),
          ringTorque(gas.cylinders.size()), omega(initialSpeed), ratio(d.ratio),
          hubInertia(d.hubShaftInertia), connected(coupled) {
        if (!(std::isfinite(initialSpeed) && ratio > 0 && d.crankInertia > 0 && d.hubShaftInertia >= 0))
            throw std::invalid_argument("Invalid crank or gear");
        if (d.blower) {
            d.blower->parameters.validate();
            rotorInertia = d.blower->parameters.impellerInertia_kgm2;
            rotor = gearRatio(initialGear)*omega;
        }
    }
    ShaftCycle(Drawing&&,T,double,bool,typename Gas::Initial = Gas::Initial::cold,unsigned = 0,CoolingSetup = {},
               std::shared_ptr<const CycleGeometry<T>> = {}) = delete;
    const Gas& charge() const { return gas; }
    void useHostCircuit() { services.useHostCircuit(); }
    const auto& assembly() const { return gas.geometry; }
    double period_rad() const { return (d.scavenging ? 2 : 4)*std::numbers::pi; }
    double outputRatio() const { return ratio; }
    double outputInertia_kgm2() const { return hubInertia; }
    double journalViscosity_Pas() const { return contacts.viscosity_Pas(); }
    bool outputConnected() const { return connected; }
    double effectiveInertia(unsigned gear) const {
        const auto drive = gearRatio(gear);
        return inertia()+drive*drive*rotorInertia;
    }
    const auto& temperatures() const { return thermal; }
    void conditionBench(double flow_m3_s) {
        flushCooling();
        thermal.conditionBench(gas,flow_m3_s);
        resetHistory();
    }
    void settleBench(double elapsed_s, double chargeCoolant_K) {
        flushCooling();
        thermal.settleBench(gas,elapsed_s,chargeCoolant_K);
        resetHistory();
    }
    void setAtmosphere(Atmosphere air) {
        if (!(air.pressure_kPa > 0 && std::isfinite(air.pressure_kPa) &&
              air.kelvin() >= Mixture<T>::minimum && air.kelvin() <= Mixture<T>::maximum))
            throw std::invalid_argument("Invalid ambient air");
        flushCooling();
        gas.network.gas.setAtmosphere(T(air.pressure_kPa)*1000,T(air.kelvin()));
        thermal.setAtmosphere(air);
        resetHistory();
    }
    // History belongs to the assembly. Switching does no mechanical work.
    void trackCycles(bool enabled = true) {
        if (!enabled) gas.history.reset();
        else if (!gas.history && !gas.network.gas.runners().empty()) gas.history.emplace(period_rad());
    }
    bool averageReady() const { return gas.history && gas.history->ready(); }
    std::size_t ductCells() const { return gas.network.gas.cellCount(); }
    std::size_t minimumDuctCells() const { return 2*gas.network.gas.runners().size(); }
    bool remesh(T spacing, std::size_t reduction = 0) {
        if (!gas.network.gas.remesh(spacing,reduction)) return false;
        // A history frame is indexed by the old cells. Invalidation
        // alone keeps those buffers and would corrupt a later refinement.
        if (gas.history) gas.history.emplace(period_rad());
        return true;
    }
    void multirate(bool enabled) {
        if (gas.multirate == enabled) return;
        gas.multirate = enabled;
        for (auto& c : gas.cylinders) c.wall.clearSample();
    }
    void resetHistory() { if (gas.history) gas.history->invalidate(); }
    bool usingAverage() const { return gas.history && gas.history->usingMean(); }
    auto lastRejection() const {
        return gas.history ? gas.history->lastRejection : PhaseHistory<T>::Rejection::none;
    }
    bool selectAverage(bool requested) { return gas.history && gas.history->select(requested); }
    void flushCooling() {
        thermal.flush(gas);
        if (d.oil || thermal.hasPremix()) contacts.setTemperature(T(thermal.journal_K()));
    }
    // Aggregate the rotating input over a short electrical interval.
    // Always settle the circuit before handing state back to the host.
    void finishElectrical() {
        if (serviceTime>0) services.step(serviceTime,serviceTravel/serviceTime,serviceField);
        serviceTime=serviceTravel=0;
    }
    const auto& electrical() const { return services.electrical(); }
    auto& vehicleCircuit() { return services.vehicleCircuit(); }
    double oilPressure_Pa() const { return contacts.galleryPressure_Pa(std::abs(omega)); }
    double tank_kg() const { return gas.tank; }
    void fillTank() { gas.tank = d.carburettor.tankCapacity_kg; gas.tankCorrection = 0; }
    double crankInertia() const { return inertia()-reflected(); }

    // At a chassis boundary the clutch may lock two independently moving
    // shafts. Conserve generalized momentum, including piston inertia.
    // The gearbox can reverse the output, but neutral is always open.
    double setRoadDrive(double gearing, double outputInertia, bool lock) {
        if (!(outputInertia > 0 && std::isfinite(outputInertia) && std::isfinite(gearing)) ||
            (lock && !gearing) || d.blower)
            throw std::invalid_argument("Invalid road transmission");
        const double output = outputSpeed_rad_s(), crank = crankInertia();
        const bool sync = lock && (!connected || gearing != ratio);
        freeSpeed = output;
        hubInertia = outputInertia;
        connected = lock;
        if (gearing) ratio = gearing;
        if (!sync) return 0;
        const double slip = omega-ratio*output;
        const double impulse = slip/(1/crank+ratio*ratio/hubInertia);
        omega -= impulse/crank;
        return .5*impulse*slip;
    }

    // Momentum relative to the block, about its mount origin. Piston drop
    // is positive toward the crank. Only the rotor's actual polar inertia
    // contributes to roll, not the reflected piston or wheel inertia.
    EngineBlock<double>::Load roadMomentum() const {
        EngineBlock<double>::Load p;
        p.torque[0] = d.crankInertia*omega+hubInertia*outputSpeed_rad_s();
        for (const auto& c : d.layout.cylinders) {
            const auto axis = c.axis();
            const double along = -d.design.pistonMass_kg*motion(c,gas.angle()).slope*omega;
            p.force[1] += axis[1]*along;
            p.force[2] += axis[2]*along;
            p.torque[1] -= c.axialPosition_m*axis[2]*along;
            p.torque[2] += c.axialPosition_m*axis[1]*along;
        }
        return p;
    }
    double impellerSpeed_rad_s() const { return rotor; }
    double speed_rad_s() const { return omega; }
    double outputSpeed_rad_s() const { return connected ? omega/ratio : freeSpeed; }
    // A cold bench can be spun up before the worker starts. Mooring can
    // also stop both shafts between calls without discarding the charge.
    void setMountedSpeed(double speed) {
        if(!connected || !std::isfinite(speed)) throw std::invalid_argument("Invalid mounted speed");
        omega=speed;
        rotor=gearRatio(0)*speed;
        resetHistory();
    }
    // The host transmission has already synchronized the crank and propeller.
    void setMountedRatio(double gearing) {
        if(!connected || !std::isfinite(gearing) || gearing<=0)
            throw std::invalid_argument("Invalid mounted gear ratio");
        ratio=gearing;
        resetHistory();
    }
    void setHubInertia(double inertia) {
        if(!(inertia>0 && std::isfinite(inertia))) throw std::invalid_argument("Invalid propeller inertia");
        hubInertia=inertia;
    }
    // Vehicle recovery defaults to rest. A rolling start can supply both shaft speeds.
    // Keep charge, crank phase, temperatures and consumed fuel.
    void recoverRoadDrive(double crankSpeed=0, double wheelSpeed=0) {
        if(!std::isfinite(crankSpeed) || !std::isfinite(wheelSpeed)) throw std::invalid_argument("Invalid road speeds");
        if (d.blower) throw std::logic_error("Cannot recover a geared blower as a road drive");
        finishElectrical();
        disconnectOutput();
        omega = crankSpeed;
        freeSpeed = wheelSpeed;
    }
    // Fit blades before recording initial energy. The stand's bare
    // dynamometer and external vehicle gearbox do not carry blade mass.
    void fitPropeller() {
        if (gas.history) gas.history->invalidate();
        hubInertia = d.hubShaftInertia+d.propeller.bladeMass().polar_kgm2;
    }
    void disconnectOutput() {
        if (gas.history) gas.history->invalidate();
        freeSpeed = outputSpeed_rad_s();
        connected = false;
    }
    Kinetic kinetic() const { return kinetic(inertia(),omega); }
    void startWindow() {
        if (gas.history) gas.history->invalidate();
        gas.startWindow();
    }

    // A speed-controlled brake supplies the signed constraint work needed
    // to maintain the current speed through each firing and compression.
    Work hold(double dt, const Controls& controls, Load load = {}) {
        return integrate(dt,controls,load,true);
    }
    Work advance(double dt, const Controls& controls, Load load = {}, bool liveDrive = false) {
        return integrate(dt,controls,load,false,liveDrive);
    }

    // Only a stopped, isolated assembly may cool without a mechanical
    // tick. Keep trapped mass, crank angle and pending ignition unchanged.
    void passive(double seconds) {
        if (!(seconds >= 0 && std::isfinite(seconds))) throw std::invalid_argument("Invalid cooling time");
        if (connected || omega || rotor || freeSpeed) throw std::logic_error("Moving or coupled engine cannot sleep");
        if (!seconds) return;
        if (gas.history) gas.history->invalidate();
        flushCooling();
        for (auto& c : gas.cylinders) c.wall.clearSample();
        while (seconds > 0) {
            const double dt = std::min(seconds,.25);
            double toMetal = 0;
            auto& net = gas.network.gas;
            for (std::size_t i = 0; i < gas.cylinders.size(); ++i) {
                auto& c = gas.cylinders[i];
                const auto& cell = net.cell(c.chamber);
                const auto heat = gas.heatTransfer(i,T(gas.angle()),T(dt),0,false);
                auto next = cell.parcel;
                if (c.zones) {
                    c.zones->advance(cell.volume,0,heat.unburned_J,heat.burned_J,0);
                    next.energy_J = c.zones->energy_J();
                } else next.energy_J += heat.unburned_J;
                const double change = double(cell.parcel.energy_J)-next.energy_J;
                net.chamber(c.chamber,next,cell.volume);
                c.wall.deposit(change);
                toMetal += change;
            }
            gas.totals.wallHeat_J += toMetal;
            thermal.advance(gas,dt,0,0,toMetal,0,0,{});
            flushCooling();
            seconds -= dt;
        }
    }

private:
    const Drawing& d;
    Gas gas, trial;
    ContactLoss<T> contacts;
    AccessoryDrive<T> services;
    double serviceTime{}, serviceTravel{};
    bool serviceField{}, serviceReady{};
    ThermalCircuit<T> thermal;
    std::vector<double> ringTorque;
    Controls sampledControls{};
    double sampledAir{};
    double omega, ratio, hubInertia, freeSpeed{}, rotor{}, rotorInertia{};
    bool connected;

    double gearRatio(unsigned gear) const {
        if (!d.blower) return 0;
        const auto& p = d.blower->parameters;
        return p.gearRatios.at(p.fixedDrive ? 0 : gear);
    }
    double reflected() const { return connected ? hubInertia/(ratio*ratio) : 0; }
    Kinetic kinetic(double inertia, double speed) const {
        const double half = speed*speed/2;
        return {half*d.crankInertia,half*(inertia-d.crankInertia-reflected()),
                connected ? half*reflected() : .5*hubInertia*freeSpeed*freeSpeed,.5*rotorInertia*rotor*rotor};
    }
    Motion motion(const CylinderLayout<T>& c, double angle) const {
        const double phase = angle+c.crankOffset_rad;
        const double stroke = d.design.stroke_m, rod = d.design.rodRatio;
        if (c.knuckleRadius_m) {
            const auto pose = ArticulatedRod<double>::solve(angle,phase,rod,c.knuckleRadius_m/stroke);
            return {stroke*pose.dropSlope,stroke*pose.dropCurvature};
        }
        const double s = std::sin(phase), k = std::cos(phase);
        const double root = std::sqrt(rod*rod-.25*s*s), correction = .25*s*k/root;
        return {stroke*(.5*s+correction),
                stroke*(.5*k+(.25*(k*k-s*s)+correction*correction)/root)};
    }
    double inertia() const {
        double sum = d.crankInertia+reflected();
        for (const auto& c : d.layout.cylinders) {
            const double slope = motion(c,gas.angle()).slope;
            sum += d.design.pistonMass_kg*slope*slope;
        }
        return sum;
    }
    State state() {
        State result{d.crankInertia+reflected()};
        const double underside = gas.underside_Pa(), speed = std::abs(omega);
        double totalLoad = 0;
        for (std::size_t i = 0; i < d.layout.cylinders.size(); ++i) {
            const auto [slope,curvature] = motion(d.layout.cylinders[i],gas.angle());
            const double gauge = gas.pressure_Pa(i)-underside;
            const double load = std::abs(gauge*gas.area-d.design.pistonMass_kg*curvature*omega*omega);
            totalLoad += load;
            result.bearing += contacts.rodTorque(load,speed);
            ringTorque[i] = std::abs(slope)*contacts.pistonForce(gauge,speed*std::abs(slope),
                                                                gas.cylinders[i].wall.temperature_K());
            result.rings += ringTorque[i];
            result.inertia += d.design.pistonMass_kg*slope*slope;
            result.inertiaTorque += d.design.pistonMass_kg*slope*curvature*omega*omega;
            result.gasTorque += gauge*gas.area*slope;
        }
        result.bearing += contacts.mainTorque(totalLoad,speed);
        return result;
    }
    void dissipate(Work& w, double distance, double dt, double airSpeed, double fromGas, double fuel) {
        // Only heat the accepted trajectory. Premix journals have their
        // own thermal mass, distinct from both liner and circulating oil.
        const double heat = w.friction_J+w.blowerHeat_J+w.clutchHeat_J;
        if (thermal.hasPremix()) w.journalHeat_J = w.bearing_J;
        const double dry = contacts.circulating() ? 0 : (heat-w.rings_J-w.journalHeat_J)/ringTorque.size();
        for (std::size_t i = 0; i < ringTorque.size(); ++i) {
            auto& c = gas.cylinders[i];
            const double liner = contacts.linerShare()*ringTorque[i]*distance+dry;
            c.wall.deposit(liner);
            c.linerHeat_J += liner;
            w.linerHeat_J += liner;
        }
        gas.totals.linerHeat_J += w.linerHeat_J;
        w.oilHeat_J = contacts.circulating() ? heat-w.linerHeat_J : 0;
        const double volume = d.oil ? dt*contacts.galleryPressure_Pa(distance/dt)*
                                      d.oil->galleryConductance_m3/contacts.viscosity_Pas() : 0;
        thermal.advance(gas,dt,airSpeed,volume,fromGas,w.linerHeat_J,w.oilHeat_J,w.services,w.journalHeat_J,fuel);
        if (d.oil || thermal.hasPremix()) contacts.advance(dt,distance/dt,T(thermal.journal_K()));
    }
    void traverse(double dt, double predicted, const Controls& controls) {
        if (omega*predicted < 0) {
            const double stop = dt*omega/(omega-predicted);
            gas.advance(stop,omega,0,controls);
            gas.advance(dt-stop,0,predicted,controls);
        } else gas.advance(dt,omega,predicted,controls);
    }
    Work integrate(double dt, const Controls& controls, Load load, bool controlled, bool liveDrive = false) {
        if (!(dt > 0 && std::isfinite(dt+load.drive_Nm+load.output_Nm+load.airSpeed_m_s)))
            throw std::invalid_argument("Invalid shaft interval");
        const double gear = gearRatio(controls.gear);
        const bool locked = std::abs(gear*omega-rotor) <= 1e-10;
        const double driveInertia = locked ? gear*gear*rotorInertia : 0;
        if (d.blower) {
            if (locked) gas.impellerSpeed.reset();
            else gas.impellerSpeed = T(rotor);
        }
        // The generator torque from the last solve continues to do
        // mechanical work at every tick. Starting and field changes
        // always get an immediate solve, including the first sample.
        gas.freeShaft = !controlled;
        const bool running = gas.multirate && !controlled && !load.starter && omega>0;
        if (running && serviceReady && serviceField==controls.generator) {
            serviceTime+=dt;
            serviceTravel+=omega*dt;
            if (serviceTime>=.001) finishElectrical();
        } else {
            finishElectrical();
            services.step(dt,omega,controls.generator,load.starter);
            serviceField=controls.generator;
            serviceReady=running;
        }
        if (load.starter)
            load.drive_Nm += d.starter.value().torque_Nm(T(omega),services.vehicleCircuit().starterSupplyFraction());
        const auto start = state();
        const auto initial = kinetic(start.inertia,omega);
        const double torque = load.drive_Nm-(connected ? load.output_Nm/ratio : 0);
        const auto demand = [&](double distance) {
            return services.work(distance,dt,contacts,thermal.waterPickup(),thermal.coolerPickup(),
                                 thermal.benchFlow_m3_s());
        };
        const double aux = omega ? demand(std::abs(omega)*dt).total()/(omega*dt) : 0;
        const double drag = std::copysign(start.bearing+start.rings,omega)+aux;
        const double acceleration = (start.gasTorque+torque-start.inertiaTorque-drag)/(start.inertia+driveInertia);
        double predicted = controlled ? omega : omega+dt*acceleration;
        // A displacement subtracts two nearly equal chamber volumes.
        // Compare kinetic energy with the resolution of p*dV and the
        // cumulative work counters. Below that resolution use the torque
        // impulse above, retaining its sign and the actual gas trajectory.
        const double speed2 = std::max(omega*omega,predicted*predicted);
        constexpr double eps = std::numeric_limits<double>::epsilon();
        const bool interactive = std::is_same_v<T,float> && (gas.multirate || liveDrive);
        const bool liveStop = interactive &&
                              (std::abs(omega)<.1 || std::abs(omega)<=2*std::abs(dt*acceleration));
        bool tinyMotion = speed2 <= eps || liveStop;
        if (!controlled && !tinyMotion && speed2 < std::sqrt(eps)) {
            double scale = std::abs(gas.totals.work_J)+std::abs(gas.totals.ventWork_J);
            for (const auto& c : gas.cylinders) {
                const auto& cell = gas.network.gas.cell(c.chamber);
                scale += (double(cell.gas.pressure)+gas.underside_Pa())*cell.volume;
            }
            // Near a reversal the energy iteration divides by signed
            // travel, which can vanish even when both speeds are nonzero.
            // Do not iterate if roundoff alone exceeds its speed tolerance.
            const double moment = start.inertia+driveInertia;
            const double travel = .5*dt*std::abs(omega+predicted);
            tinyMotion = .5*moment*speed2 <= eps*scale ||
                         (std::abs(omega)<=2*std::abs(dt*acceleration) &&
                          dt*eps*scale >= travel*moment*1e-8);
        }
        // Work can run out partway through a tick. The live crank follows
        // the signed torque prediction used by traverse(), while an unloaded
        // impeller coasts to rest. Keep strict diagnostics for reference runs.
        const auto speedFromWork = [interactive](double energy,double moment,double direction,
                                                  double fallback,const char* failure) {
            if (energy < 0) {
                if (!interactive) throw std::runtime_error(failure);
                return fallback;
            }
            return std::copysign(std::sqrt(2*energy/moment),direction);
        };
        const double angle = gas.angle();
        const auto before = gas.totals;
        // A step close to a turning point can cross it in either direction.
        // Re-evaluate only these rare intervals instead of iterating the gas
        // network at every tick. No trial is counted as another firing.
        const bool nearStop = !controlled && !tinyMotion && std::abs(omega) <= 2*std::abs(dt*acceleration);
        if (gas.history && (sampledControls != controls || sampledAir != load.airSpeed_m_s ||
                            nearStop || omega <= 0 || predicted <= 0)) {
            gas.history->invalidate();
            sampledControls = controls;
            sampledAir = load.airSpeed_m_s;
        }
        if (nearStop) trial.restore(gas);
        for (int attempt = 0; attempt < 12; ++attempt) {
            if (attempt) gas.restore(trial);
            traverse(dt,predicted,controls);
            const double travel = gas.angle()-angle;
            const double distance = omega*predicted < 0 ?
                .5*dt*(omega*omega+predicted*predicted)/std::abs(omega-predicted) : std::abs(travel);
            const auto& after = gas.totals;
            Work w;
            w.indicated_J = after.indicated_J()-before.indicated_J();
            w.drive_J = load.drive_Nm*travel;
            w.output_J = connected ? load.output_Nm*travel/ratio : 0;
            w.services = demand(distance);
            w.services.fuelPump_J = after.fuelPump_J-before.fuelPump_J;
            w.services.fuelLift_J = after.lift_J-before.lift_J;
            w.compressor_J = after.compressor_J-before.compressor_J;
            if (d.blower) {
                const auto& p = d.blower->parameters;
                const double turns = locked ? distance*gear : std::abs(rotor)*dt;
                w.blowerHeat_J = turns*(p.bearingFriction_Nm+p.bearingDrag_Nms*turns/dt);
            }
            const double blower = w.compressor_J+w.blowerHeat_J;
            w.accessories_J = w.services.total()+blower;
            w.rings_J = start.rings*distance;
            w.bearing_J = start.bearing*distance;
            w.friction_J = w.rings_J+w.bearing_J;
            const double net = w.indicated_J+w.drive_J-w.output_J-w.services.total()-w.friction_J;
            const double change = net-(locked ? blower : 0);
            const double inertia = this->inertia();
            const double crankEnergy = .5*start.inertia*omega*omega+net;
            double end = predicted;
            if (!controlled && !tinyMotion) {
                const double energy = .5*(start.inertia+driveInertia)*omega*omega+change;
                if (nearStop && std::abs(travel) > 1e-14) {
                    // Discrete work equation divided by crank travel. This
                    // also determines the sign of the outgoing velocity.
                    const double corrected = omega+dt*(change-.5*(inertia-start.inertia)*predicted*predicted)
                                                       /(travel*(start.inertia+driveInertia));
                    if (std::abs(corrected-predicted) > 1e-8*(1+std::abs(predicted)) || energy < 0) {
                        predicted = corrected;
                        continue;
                    }
                }
                end = speedFromWork(energy,inertia+driveInertia,predicted,predicted,"Unresolved crank reversal");
            }
            if (d.blower) {
                const auto& p = d.blower->parameters;
                const double target = gear*end, limit = p.clutchSlipTorque_Nm*dt;
                const double needed = rotorInertia*(target-rotor)+(target+rotor ? 2*blower/(target+rotor) : 0);
                if (p.fixedDrive || (locked && std::abs(needed) <= limit)) rotor = target;
                else {
                    // Integrate the two shafts freely, then exchange a
                    // bounded impulse that cannot overshoot synchronism.
                    if (!controlled)
                        end = speedFromWork(crankEnergy,inertia,predicted,predicted,"Unresolved crank slip");
                    rotor = speedFromWork(initial.impeller-blower,rotorInertia,rotor,0,"Unresolved blower stop");
                    const double inverse = 1/rotorInertia+(controlled ? 0 : gear*gear/inertia);
                    const double slip = gear*end-rotor;
                    const double impulse = std::clamp(slip/inverse,-limit,limit);
                    w.clutchHeat_J = impulse*(slip-.5*inverse*impulse);
                    w.accessories_J += w.clutchHeat_J;
                    rotor += impulse/rotorInertia;
                    if (!controlled) end -= gear*impulse/inertia;
                }
            }
            if (!connected && hubInertia > 0) {
                const double next = freeSpeed-load.output_Nm*dt/hubInertia;
                w.output_J = .5*load.output_Nm*(freeSpeed+next)*dt;
                freeSpeed = next;
            }
            const auto final = kinetic(inertia,end);
            w.crank_J = final.crank-initial.crank;
            w.pistons_J = final.pistons-initial.pistons;
            w.hub_J = final.hub-initial.hub;
            w.impeller_J = final.impeller-initial.impeller;
            w.brake_J = w.indicated_J-w.accessories_J-w.impeller_J-w.friction_J-w.crank_J-w.pistons_J;
            if (controlled) w.controller_J = w.hub_J+w.output_J-w.drive_J-w.brake_J;
            dissipate(w,distance,dt,load.airSpeed_m_s,after.wallHeat_J-before.wallHeat_J,
                      double(after.metered_kg)-before.metered_kg);
            omega = end;
            if (gas.history && omega > 0 && !nearStop)
                gas.history->observe(gas,gas.network.gas,gas.cylinders.size(),omega);
            return w;
        }
        gas.restore(trial);
        throw std::runtime_error("Crank reversal did not converge");
    }
};
}

} // namespace SimulatorSandbox
