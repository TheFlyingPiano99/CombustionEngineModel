#pragma once
#include "engine/engine_scheduler.hpp"
#include "render/vulkan_view.hpp"
#include "ui/gui.hpp"
#include <cstdio>

namespace SimulatorSandbox {

namespace flight_rig {
using namespace std::chrono_literals;
using Scheduler = cycle::EngineScheduler;

// The cold drawing supplies the view geometry only. All motion and
// combustion readings come from the selected predictive shaft.
template<class T>
inline void present(const cycle::TimedShaft<T>& motor, const typename cycle::TimedShaft<T>::Input& input,
                    const cycle::Exchange& loads, const engine_document::BasicDocument<T>& d, SceneState<float>& scene,
                    DashboardData& dash) {
    const auto& shaft = motor.state();
    const auto& gas = shaft.charge();
    const auto& thermal = shaft.temperatures();
    const double turn = 2*std::numbers::pi;
    const auto& layout = *scene.layout;
    scene.time_s = std::chrono::duration<double>(motor.simulated()).count();
    scene.crankshaftAngle_rad = float(std::fmod(gas.angle(),turn));
    scene.crankCycleAngle_rad = float(std::fmod(gas.angle(),shaft.period_rad()));
    scene.crankshaftSpeed_rad_s = float(shaft.speed_rad_s());
    scene.propellerAngle_rad = float(std::fmod((gas.angle()-d.crankAngle_rad)/shaft.outputRatio(),turn));
    scene.propellerSpeed_rad_s = float(shaft.outputSpeed_rad_s());
    scene.propellerPitchOffset_rad = float(motor.pitchOffset_rad());
    for (std::size_t i = 0; i < layout.valves.size(); ++i)
        scene.valveLift_m.at(i) = layout.valves[i].lift_m(scene.crankCycleAngle_rad);
    for (std::size_t i = 0; i < layout.cylinders.size(); ++i) {
        const auto& c = layout.cylinders[i];
        scene.pistonDrop.at(i) = .5f+(c.rodLength_m-c.pistonPinDistance_m(scene.crankshaftAngle_rad))/c.stroke_m;
        const auto& parcel = gas.volume(c.chamberPipe).parcel;
        auto& reading = scene.cylinderGas.at(i);
        reading.fuelFraction = float(parcel.kg[cycle::isoOctane]/parcel.mass());
        reading.exhaustFraction = float((parcel.kg[cycle::steam]+parcel.kg[cycle::carbonDioxide])/parcel.mass());
        reading.temperature_K = float(gas.gasTemperature_K(i));
        reading.wallTemperature_K = float(gas.cylinder(i).wall.temperature_K());
        const auto& zones = gas.cylinder(i).zones;
        reading.burning = zones && zones->burned().mass() > 0 && zones->unburned().mass() > 0;
    }
    const auto exhaust = gas.exhaust();
    for (std::size_t i = 0; i < scene.exhaust.size(); ++i) {
        auto& bank = scene.exhaust[i];
        bank.gasTemperature_K = float(gas.volume(d.exhaustPipes[i]).gas.kelvin);
        bank.dischargedMass_kg = exhaust.discharged_kg[i];
    }
    dash.engineName = "FLIGHT LOAD RIG / V12 1 OF 4";
    dash.status = "PREDICTIVE TEST RIG / PRESCRIBED AIR";
    dash.air = *input.air;
    dash.simulatedTime_s = scene.time_s;
    dash.crankshaftRPM = float(shaft.speed_rad_s()*60/turn);
    dash.propellerRPM = float(shaft.outputSpeed_rad_s()*60/turn);
    dash.power_kW = float(loads.work_J/(1000*std::chrono::duration<double>(loads.elapsed).count()));
    dash.gearRatio = float(d.ratio);
    dash.throttle = float(input.controls.throttle);
    dash.mixture = float(input.controls.mixture);
    dash.manifoldPressure_kPa = float(gas.volume(d.intake).gas.pressure/1000);
    dash.cylinderHeadTemperature_K = scene.cylinderGas.front().wallTemperature_K;
    dash.exhaustTemperature_K = scene.exhaust.front().gasTemperature_K;
    dash.oilTemperature_K = float(thermal.oil_K());
    dash.coolantTemperature_K = float(thermal.coolant_K());
    dash.magnetosEnabled.assign(d.ignition.magnetos,input.controls.ignition);
}

// Pressure and inflow are independent laboratory boundary steps. There
// is no aircraft trajectory or assumption of real-time performance.
template<class T = float>
inline int render(const std::filesystem::path& dir, bool adaptive = true, bool cruise = false) {
    using Motor = cycle::TimedShaft<T>;
    const auto d = engine_document::load<T>(dir/"v12.xml");
    const auto geometry = engine_document::load<float>(dir/"v12.xml");
    auto cold = geometry.assemble(geometry.design);
    auto scene = cold.getSceneState(geometry.exhaustPipes,geometry.tailpipes,false);
    scene.model = geometry.model;
    GUI gui;
    VulkanView view({}, {},dir/"canal-launch.xml",true);
    DashboardData dash;
    dash.ranges = geometry.ranges;
    dash.viewSettings = view.getSettings();
    dash.viewRanges = view.getRanges();
    std::array<std::unique_ptr<Motor>,4> motors;
    std::array<Scheduler::Request,4> requests{};
    std::array<typename Motor::Input,4> inputs{};
    std::array<cycle::Exchange,4> loads{};
    std::array<double,4> before{};
    Scheduler scheduler(50,65,100ms);
    cycle::EngineWorkers<T> workers(4);
    for (std::size_t i = 0; i < motors.size(); ++i) {
        auto& m = motors[i];
        m = std::make_unique<Motor>(d,T(.025),180,true,20us,cycle::FiredCycle<T>::Initial::motored,true);
        m->handoff(m->owner(),cycle::Owner::vehicle);
        requests[i].controlled = true;
        requests[i].adaptive = adaptive;
    }
    std::printf("Flight load rig gas precision %zu bits\n",8*sizeof(T));
    std::printf("rig,frame,engine,time_ms,altitude_m,pressure_kPa,inflow_m_s,pitch_rad,throttle,ignition,"
                "rpm,propeller_Nms,thrust_Ns,absorbed_J,metered_mg,worker_us,protected_deficit_us,presents%s\n",
                adaptive ? ",replayed_us,entries,refreshes,rejections,wall_updates_1,duct_cells,tick_us,steps" : "");
    const auto first = view.presentedFrames();
    constexpr auto dt = 2ms;
    const int steady = cruise ? 1250 : 12;
    const int frames = steady+24;
    for (int n = 0; n < frames; ++n) {
        if (!view.isOpen()) throw std::runtime_error("Flight load rig closed before completion");
        const auto at = dt*n;
        const int stage = n < steady ? 0 : 1+(n-steady)/12;
        const float altitude = 1000.f*stage;
        const auto air = Atmosphere::altitude(altitude);
        for (std::size_t i = 0; i < motors.size(); ++i) {
            auto& m = *motors[i];
            const bool cut = i == 1 && stage == 2;
            const double flow = cut ? 95 : 20+10*stage+2*i;
            inputs[i] = {{T(cut ? 0 : .45+.12*i),T(cut ? 0 : .85),!cut,!cut},
                         {0,0,flow},T(flow),false,air,T(.04*stage)};
            before[i] = m.state().charge().totals.metered_kg;
            m.submit(m.owner(),at,inputs[i]);
        }
        const auto report = scheduler.advance(workers,requests,at,dt,dt,[&](std::size_t i, auto mode) {
            auto& m = *motors[i];
            loads[i] = Scheduler::runMotor(m,m.owner(),mode,at+dt,dt);
        });
        view.readControls(gui,d.ignition.magnetos,bool(d.coolant),.002f);
        present(*motors[0],inputs[0],loads[0],d,scene,dash);
        dash.fuelFlow_kg_h = float((motors[0]->state().charge().totals.metered_kg-before[0])*1800000);
        gui.update(dash,.002f);
        view.draw(scene,gui,dash);
        for (std::size_t i = 0; i < motors.size(); ++i) {
            const auto& m = *motors[i];
            const auto& x = loads[i];
            const auto& in = inputs[i];
            const double fuel = (m.state().charge().totals.metered_kg-before[i])*1e6;
            if (m.simulated() != at+dt || x.elapsed != dt || !x.steps ||
                x.scaledTime+20us*(x.steps-x.scaledSteps) != dt ||
                (!adaptive && (x.steps != 100 || m.averaged() != 0ns)) ||
                !std::isfinite(x.work_J+x.propeller_Nms+x.thrust_Ns+fuel) ||
                (!in.controls.ignition && fuel != 0))
                throw std::runtime_error("Invalid flight load rig interval");
            std::printf("flight_load_rig,%d,%zu,%d,%.0f,%.6f,%.3f,%.8f,%.3f,%d,%.5f,%.8f,%.8f,%.8f,"
                        "%.9f,%.3f,%.3f,%llu",n+1,i+1,(n+1)*2,altitude,air.pressure_kPa,
                        *in.inflow_m_s,m.pitchOffset_rad(),in.controls.throttle,int(in.controls.ignition),
                        m.state().speed_rad_s()*30/std::numbers::pi,x.propeller_Nms,x.thrust_Ns,x.work_J,
                        fuel,report.costs[i].count()*.001,report.protectedDeficit.count()*.001,
                        static_cast<unsigned long long>(view.presentedFrames()-first));
            if (adaptive) {
                const auto& stats = m.replayStats();
                std::printf(",%.3f,%u,%u,%u,%llu,%zu,%lld,%llu",m.averaged().count()*.001,stats.entries,
                            stats.refreshes,stats.rejections,m.state().charge().cylinder(0).wall.updates(),
                            m.state().ductCells(),static_cast<long long>(x.longestTick.count()/1000),
                            static_cast<unsigned long long>(x.steps));
            }
            std::putchar('\n');
        }
        std::fflush(stdout);
    }
    if (view.presentedFrames()-first < 3) throw std::runtime_error("Flight load rig was not rendered");
    return 0;
}
}

} // namespace SimulatorSandbox
