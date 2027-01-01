#pragma once
#include "engine/tick_budget.hpp"
#include "engine/shaft_cycle.hpp"
#include "audio/vehicle_exhaust.hpp"

namespace SimulatorSandbox {

namespace cycle {
// Cold road installation. The chassis owns the tyres and gearing decisions.
// One engine owns the crank, reflected wheel speed and electrics.
class PredictiveDrive {
    using Shaft = ShaftCycle<float>;
    struct Input {
        Shaft::Load load;
        FiredCycle<float>::Controls controls;
        double roadTorque;
    };
    engine_document::Document drawing;
    Shaft shaft;
    EngineBlock<double> block;
    Timeline<Input> clock;
    TickBudget ticks;
    bool interactive;
    bool fastRoad{};
    int roadStride=25;
    Time spare{};
    // A long step must divide a chassis exchange and stay within
    // 9 degrees at the current speed. Valve and injection events and
    // gas CFL substeps are still resolved within this mechanical step.
    int drivingStride() const {
        const double speed=shaft.speed_rad_s();
        if(speed<1.) return 1;
        for(int n:{25,20,10,5,4,2})
            if(n<=roadStride && speed*n*20e-6 <= 9*std::numbers::pi/180) return n;
        return 1;
    }
    Lease lease;
    std::optional<Atmosphere> air;
    double wind{};
    Input active{};
    EngineBlock<double>::Load previous{};
public:
    std::array<float,2> flow{};
    Exchange total;
    Time resting{};
    double clutchHeat_J{};
    bool locked{};
    Time lastTick{};
    explicit PredictiveDrive(engine_document::Document doc, const MassProperties<float>& mass,
                             bool scaleTicks = true, std::shared_ptr<const CycleGeometry<float>> geometry = {})
        : drawing(std::move(doc)), shaft(drawing,.025f,0,false,FiredCycle<float>::Initial::cold,0,{},std::move(geometry)),
          block({mass.mass_kg,{mass.momentOfInertia_kgm2[0],mass.momentOfInertia_kgm2[1],
                              mass.momentOfInertia_kgm2[2]},
                 drawing.block.mountFrequency_Hz,drawing.block.mountDampingRatio}),
          interactive(scaleTicks),lease(clock.handoff(clock.owner(),Owner::vehicle)) {
        if ((!drawing.diesel && !drawing.ignition.magnetos) ||
            drawing.blower || !drawing.starter || drawing.inertiaStarter)
            throw std::invalid_argument("Unsupported predictive road installation");
        circuit().setGroundPower(false);
    }
    PredictiveDrive(const PredictiveDrive&) = delete; // Shaft retains drawing references.
    const Shaft& state() const { return shaft; }
    void prioritizeDriving() {
        if(!interactive || fastRoad) return;
        shaft.remesh(.025f,shaft.ductCells());
        shaft.multirate(true);
        fastRoad=true;
    }
    ElectricalSystem<float>& circuit() { return shaft.vehicleCircuit(); }
    void fillTank() { shaft.fillTank(); }
    const auto& ignition() const { return drawing.ignition; }
    double airSpeed() const { return wind; }
    void recover(double crankSpeed=0, double outputSpeed=0) {
        shaft.recoverRoadDrive(crankSpeed,outputSpeed);
        circuit().setBatteryMaster(false);
        circuit().setGeneratorField(false);
        locked=false;
        previous={};
        flow={};
        ticks.reset();
        roadStride=25;
        spare={};
    }
    void ambient(Atmosphere value, float speed) {
        if (air != value) shaft.setAtmosphere(value);
        air = value;
        wind = speed;
    }
    EngineBlockPose<float> pose() const {
        const auto p = block.getPose();
        EngineBlockPose<float> result{};
        for (int i=0; i<3; ++i) {
            result.position_m[i] = float(p.position_m[i]);
            result.orientation_rad[i] = float(p.orientation_rad[i]);
        }
        return result;
    }
    Exchange advance(Time duration, const CombustionEngine<float>::HostInput& command,
                     double ratio, double inertia, double clutch,vehicle_audio::Feed* audio=nullptr) {
        if (duration <= Time{} || duration % clock.interval() != Time{})
            throw std::invalid_argument("Road interval must cover whole engine ticks");
        using Clock = std::chrono::steady_clock;
        const auto started = Clock::now();
        const auto start = clock.simulated();
        const auto before = shaft.charge().exhaust().discharged_kg;
        auto prior=before;
        const bool fire = command.ignition.value();
        const double torque = command.shaft_Nm.value();
        // Internal clutch torques appear on both shafts. Only the external
        // road/brake torque enters the total angular momentum balance.
        // Cold road test procedure. With the battery supplying the starter,
        // motor one complete four-stroke cycle with the stop lever pulled.
        // Release it by crank position, independently of wall time.
        const bool pump = fire && (!drawing.diesel ||
            shaft.charge().angle()-drawing.crankAngle_rad >= shaft.period_rad());
        const Input input{{command.crank_Nm.value(),-torque,wind,command.starter.value()},
                          {command.throttle.value(),drawing.diesel ? 1.f : drawing.mixture,fire,pump,0,fire},
                          torque-clutch*ratio};
        // Sitting in the cab before starting is not a motoring event.
        // Only a stationary, unloaded neutral installation can sleep.
        // In particular a tow in gear must run from its very first step.
        if (interactive && !fire && !input.load.starter && !ratio && !locked &&
            !shaft.outputConnected() && !shaft.speed_rad_s() && !shaft.outputSpeed_rad_s() &&
            !input.load.drive_Nm && !torque && !clutch) {
            const auto dt=std::chrono::duration<double>(duration).count();
            shaft.passive(dt);
            circuit().setGeneratorField(false);
            circuit().step(float(dt),0,false,0);
            clock.synchronize(lease,start+duration,clock.interval());
            active=input;
            ticks.reset();
            lastTick={};
            flow={};
            Exchange result;
            result.elapsed=duration;
            resting+=duration;
            total.add(result);
            return result;
        }
        const bool eligible = interactive && !input.load.starter && (!fire || pump) &&
                              shaft.speed_rad_s() > 0;
        const bool changed = active.controls.ignition != fire || active.load.starter != input.load.starter ||
            locked != shaft.outputConnected() || (locked && ratio != shaft.outputRatio()) ||
            (active.controls.throttle==0) != (input.controls.throttle==0);
        if (!eligible || changed) ticks.reset();
        const int stride=fastRoad ? (changed ? 1 : drivingStride()) : ticks.stride();
        clock.submit(lease,start,input);
        const auto result = clock.advanceTo(lease,start+duration,[&](Input in) {
            active = in;
            clutchHeat_J += shaft.setRoadDrive(ratio,inertia,locked);
        },[&](double dt, Exchange& out) {
            const auto work = shaft.advance(dt,active.controls,active.load,interactive);
            if(audio) {
                const auto mass=shaft.charge().exhaust().discharged_kg;
                audio->observe(dt,((mass[0]-prior[0])+(mass[1]-prior[1]))/dt);
                prior=mass;
            }
            const auto current = shaft.roadMomentum();
            EngineBlock<double>::Load load;
            for (int i=0; i<3; ++i) {
                load.force[i] = (previous.force[i]-current.force[i])/dt;
                load.torque[i] = (previous.torque[i]-current.torque[i])/dt;
            }
            previous = current;
            load.torque[0] += active.roadTorque;
            block.updateConfiguration(dt,load);
            const auto reaction = block.mountReaction();
            for (int i=0; i<3; ++i) {
                out.force_Ns[i] += dt*reaction.force[i];
                out.moment_Nms[i] += dt*reaction.torque[i];
            }
            out.crank_Nms += dt*active.load.drive_Nm;
            out.shaft_Nms -= dt*active.load.output_Nm;
            out.work_J += work.output_J;
        },[&]{ return stride; });
        if(fastRoad) shaft.finishElectrical();
        lastTick = result.longestTick;
        total.add(result);
        const auto after = shaft.charge().exhaust().discharged_kg;
        for (int i=0; i<2; ++i)
            flow[i] = float((after[i]-before[i])/std::chrono::duration<double>(duration).count());
        const auto cost=std::chrono::duration_cast<Time>(Clock::now()-started);
        if(fastRoad) {
            // Leave room for tyre contact, traffic and rendering. Tighten only
            // after sustained spare capacity, release on the first overrun.
            if(changed || cost>duration*2/5) { roadStride=25; spare={}; }
            else if(cost<duration/5 && stride==roadStride) {
                spare+=duration;
                if(spare>=std::chrono::milliseconds(100)) {
                    roadStride=roadStride==25 ? 20 : 10;
                    spare={};
                }
            } else spare={};
        } else if (eligible && shaft.speed_rad_s()>0)
            ticks.observe(cost,duration,duration,shaft.speed_rad_s());
        else ticks.reset();
        return result;
    }
};
}

} // namespace SimulatorSandbox
