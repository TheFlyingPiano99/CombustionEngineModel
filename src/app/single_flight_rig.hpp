#pragma once
#include "app/flight_rig.hpp"
#include "airflow/CFD_simulation.hpp"
#include "audio/exhaust_audio_pump.hpp"
#include "audio/master_volume.hpp"
#include "common/frame_monitor.hpp"
#include "workshop/test_stand.hpp"
#include "world/terrain_cache.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <set>
#include <thread>

namespace SimulatorSandbox {

namespace flight_rig {
// Load a fixed patch before starting either clock. Record the input bytes
// used by this run so separate replays can reject a changed cache.
inline void localWorld(VulkanView& view, auto decodeMap) {
    world::TerrainCache cache;
    world::MapWindow surface{}, detail{};
    const auto origin = world::tileFor(view.terrainOrigin(),world::TerrainCache::zoom);
    std::set<world::TileKey> keys;
    for (int y=-3; y<=3; ++y) for (int x=-3; x<=3; ++x) {
        const auto group = world::TerrainCache::keys({origin.zoom,origin.x+x,origin.y+y});
        keys.insert(group.begin(),group.end());
    }
    unsigned elevations=0, maps=0;
    std::uint64_t signature=14695981039346656037ull;
    for (auto k : keys) {
        const auto bytes=cache.read(k);
        if (bytes.empty()) continue;
        if (k.zoom==origin.zoom) {
            auto tile=VulkanView::decodeElevationTile(k,bytes);
            if (!tile.valid()) throw std::runtime_error("Invalid cached elevation");
            view.setElevationTile(std::make_shared<const world::TerrainTile>(std::move(tile)));
            ++elevations;
        } else {
            auto& target=k.zoom==origin.zoom-1 ? detail : surface;
            if (!decodeMap(k,bytes,target[world::MapTile::slot(k)],false))
                throw std::runtime_error("Invalid cached map");
            ++maps;
        }
        for (auto part : {k.zoom,k.x,k.y}) signature=(signature^part)*1099511628211ull;
        for (unsigned char c : bytes) signature=(signature^c)*1099511628211ull;
    }
    std::printf("single_world,%u,%u,%llu\n",elevations,maps,static_cast<unsigned long long>(signature));
    if (!maps || !elevations) throw std::runtime_error("Single V12 rig needs cached workshop terrain and roads");
    view.setMapWindow(surface,detail,{},*std::make_unique<world::SkylineWindow>());
}

inline int single(const std::filesystem::path& dir, bool longRun, auto decodeMap, bool prioritize=true) {
    using Clock=std::chrono::steady_clock;
    using Motor=cycle::TimedShaft<float>;
    const auto d=engine_document::load<float>(dir/"v12.xml");
    auto cold=d.assemble(d.design);
    auto scene=cold.getSceneState(d.exhaustPipes,d.tailpipes,false);
    scene.model=d.model;
    GUI gui;
    VulkanView view({}, {},dir/"canal-launch.xml",true,false,false);
    localWorld(view,decodeMap);
    DashboardData dash;
    dash.ranges=d.ranges;
    dash.viewSettings=view.getSettings();
    dash.viewRanges=view.getRanges();
    auto settings=test_stand::airflowSettings(
        d.model,d.propeller.diameter_m,test_stand::makeEngineer(d.model,d.propeller.diameter_m),
        *cold.getEngineLayout(),{},d.propeller.spinner,d.hubX_m,d.propeller.hubGeometry());
    // This rig prescribes its inflow. Keep the one-way workshop wake
    // on a coarser grid so it can follow the same physical time.
    const auto originalCells=settings.targetCellCount;
    settings.targetCellCount=std::min<std::size_t>(originalCells,12000);
    settings.maxLanes=1;
    auto air=std::make_unique<CFD_simulation>(settings);
    const auto grid=air->getGridSize();
    std::printf("single_air,%zu,%d,%d,%d,%zu\n",originalCells,grid[0],grid[1],grid[2],settings.maxLanes);
    Motor motor(d,.025f,180,true,20us,cycle::FiredCycle<float>::Initial::motored,true);
    const auto lease=motor.handoff(motor.owner(),cycle::Owner::vehicle);
    // Prescribed flight inflow. Let the CFD grid feel the actual annular
    // loads, without feeding the stationary workshop wake back into flight.
    auto blades=std::make_shared<PropellerAirflowCoupling>();
    // The propeller still integrates each station's impulse every tick.
    // Pass time-averaged forces to the one-way wake at display cadence.
    motor.connectPropeller(lease,blades,d.hubX_m,.016f);
    constexpr double period=1./25000;
    motor.record(period);
    MasterVolume::setGain(0);
    EngineAudioSynthesis audio;
    audio.configurePropeller(d.propeller.diameter_m,d.propeller.bladeCount);
    audio.placeSources(view.audioListener(),soundPositions(*cold.getEngineLayout(),d.exhaustPipes,d.hubX_m));
    ExhaustRadiation left(period),right(period);
    constexpr auto dt=2ms;
    const auto duration=longRun ? 150s : 20s;
    struct Step {
        double wall, cost, rpm, pitch, fuel, replay;
        int stage;
        std::size_t cells;
        cycle::Exchange loads;
        std::uint64_t samples;
        double start_s, solve_us, audio_us, blocked_us, snapshot_us;
        std::uint64_t cycles, cpu_ns;
        std::size_t depth;
    };
    std::vector<Step> steps;
    steps.reserve(duration/dt);
    std::mutex guard;
    std::atomic<bool> requested{true}, failed{};
    std::exception_ptr error, audioError;
    struct Chunk { cycle::ExhaustStream::Batch batch; double rpm, power; };
    std::deque<Chunk> queue;
    std::mutex audioGuard;
    std::condition_variable_any ready;
    std::uint64_t submitted=0, rendered=0;
    std::size_t peakQueue=0;
    bool promoted=false;
    // The device can block for an entire PCM block. Keep those waits off
    // the crank clock. Limit outstanding exhaust to 64 ms and never drop it.
    std::jthread playback([&](std::stop_token stop) {
        try {
            std::vector<float> first,second;
            for (;;) {
                std::unique_lock lock(audioGuard);
                if (!ready.wait(lock,stop,[&]{ return !queue.empty(); })) break;
                auto chunk=std::move(queue.front());
                queue.pop_front();
                lock.unlock();
                ready.notify_one();
                first.clear(); second.clear();
                chunk.batch.render([&](cycle::ExhaustPoint p) {
                    first.push_back(left.pressure_kPa(p.firstBank_kg_s));
                    second.push_back(right.pressure_kPa(p.flow_kg_s-p.firstBank_kg_s));
                });
                audio.setPropellerOperatingPoint(float(chunk.rpm/d.ratio),float(chunk.power));
                audio.synthesizeAudio(first,period,chunk.rpm,second);
                rendered+=first.size();
            }
        } catch (...) {
            audioError=std::current_exception();
            failed=true;
            ready.notify_all();
        }
    });
    auto displayed=scene;
    auto panel=dash;
    std::puts("single_frame,wall_s,frame_ms,presents,airflow_s,traffic,terrain,audio,underruns,shown_s,air_skipped_s");
    air->start();
    const auto start=Clock::now(), end=start+duration;
    // Dedicated protected engine. Publish snapshots on demand. No frame
    // can advance the engine or force it to discard accumulated lag.
    std::jthread worker([&](std::stop_token stop) {
        try {
            promoted=prioritize && performance::prioritizeWorker();
            const auto micros=[](auto elapsed) {
                return std::chrono::duration<double,std::micro>(elapsed).count();
            };
            PropellerAirflowCoupling::DiscLoads loads;
            std::uint64_t version=0;
            while (!stop.stop_requested()) {
                const auto at=motor.simulated();
                const auto due=start+at+dt;
                if (due>end) break;
                // Begin at the start of the interval. Its end is the
                // completion deadline, not the earliest possible start.
                const auto before=Clock::now();
                if (before>=end) break;
                const int stage=int((at/(longRun ? 2500ms : 900ms))%3);
                const float speed=20.f+10*stage;
                const Motor::Input in{{.45f,.85f,true,true},{0,0,speed},speed,false,
                                      Atmosphere::altitude(1000.f*stage),.04f*stage};
                if (steps.empty() || stage!=steps.back().stage) {
                    motor.submit(lease,at,in);
                    air->setAtmosphere(*in.air);
                }
                const auto fuel=motor.state().charge().totals.metered_kg;
                // Include inherited lag in the measured demand. Do not
                // spend the catch-up margin refining a late engine.
                const auto solveStart=Clock::now();
                const auto counterStart=performance::workerCounters();
                motor.adaptive(lease);
                const auto x=motor.advanceTo(lease,at+dt);
                const auto counterEnd=performance::workerCounters();
                const auto solveEnd=Clock::now();
                if (x.elapsed!=dt || x.scaledTime+20us*(x.steps-x.scaledSteps)!=dt ||
                    motor.simulated()!=at+dt || !std::isfinite(x.work_J+x.thrust_Ns+x.propeller_Nms))
                    throw std::runtime_error("Invalid single-engine exchange");
                if (blades->readLoads(loads,version)) air->getCoupling()->publishLoads(loads);
                const double rpm=motor.state().speed_rad_s()*30/std::numbers::pi;
                auto batch=motor.takeExhaust();
                const auto audioStart=Clock::now();
                double blocked=0;
                std::size_t depth;
                {
                    std::unique_lock lock(audioGuard);
                    if (queue.size()==32) {
                        const auto waitStart=Clock::now();
                        if (!ready.wait(lock,stop,[&]{return failed || queue.size()<32;})) break;
                        blocked=micros(Clock::now()-waitStart);
                    }
                    if (failed || stop.stop_requested()) break;
                    submitted+=batch.count;
                    queue.push_back({std::move(batch),rpm,x.work_J/.002});
                    depth=queue.size();
                    peakQueue=std::max(peakQueue,depth);
                }
                ready.notify_one();
                const auto audioEnd=Clock::now();
                motor.meshBudget(lease,std::chrono::duration_cast<cycle::Time>(Clock::now()-(start+at)),dt,dt);
                const auto finish=Clock::now();
                if (finish>end) break; // No credit for a late completion.
                // Release at the physical boundary. Avoid millisecond
                // timer overshoot for a sub-millisecond wait.
                while (Clock::now()<due && !stop.stop_requested()) std::this_thread::yield();
                const auto released=Clock::now();
                if (released>end) break;
                const double used=(motor.state().charge().totals.metered_kg-fuel)*1e6;
                steps.push_back({std::chrono::duration<double>(released-start).count(),
                    std::chrono::duration<double,std::micro>(finish-before).count(),rpm,motor.pitchOffset_rad(),
                    used,motor.averaged().count()*.001,stage,motor.state().ductCells(),x,submitted,
                    std::chrono::duration<double>(before-start).count(),micros(solveEnd-solveStart),
                    micros(audioEnd-audioStart),blocked,0,
                    counterEnd.cycles>=counterStart.cycles ? counterEnd.cycles-counterStart.cycles : 0,
                    counterEnd.cpu_ns>=counterStart.cpu_ns ? counterEnd.cpu_ns-counterStart.cpu_ns : 0,depth});
                if (requested.exchange(false)) {
                    const auto snapshotStart=Clock::now();
                    const std::scoped_lock lock(guard);
                    present(motor,in,x,d,scene,dash);
                    dash.engineName="FLIGHT LOAD RIG / SINGLE V12";
                    dash.fuelFlow_kg_h=float(used*1.8);
                    steps.back().snapshot_us=micros(Clock::now()-snapshotStart);
                }
            }
        } catch (...) { error=std::current_exception(); failed=true; }
    });
    auto last=start;
    float frame=0;
    const auto initial=view.presentedFrames();
    while (Clock::now()<end && !failed) {
        if (!view.isOpen()) throw std::runtime_error("Single V12 rig closed early");
        {
            const std::scoped_lock lock(guard);
            displayed=scene;
            panel=dash;
        }
        requested=true;
        view.readControls(gui,d.ignition.magnetos,bool(d.coolant),frame);
        gui.update(panel,frame);
        view.draw(displayed,gui,panel,air.get());
        const auto now=Clock::now();
        const auto world=view.baselineFrame();
        if (world.driving || world.roadSteps || cold.getSimulatedTime_s()!=0)
            throw std::runtime_error("Unexpected legacy drive during V12 test");
        std::printf("single_frame,%.9f,%.6f,%llu,%.6f,%zu,%llu,%d,%llu,%.6f,%.6f\n",
            std::chrono::duration<double>(now-start).count(),std::chrono::duration<double,std::milli>(now-last).count(),
            static_cast<unsigned long long>(view.presentedFrames()-initial),air->getSimulatedTime_s(),world.traffic,
            static_cast<unsigned long long>(world.terrainRevision),int(audio.isPlaybackAvailable()),
            static_cast<unsigned long long>(AudioOutput::underruns()),displayed.time_s,air->getSkippedTime_s());
        frame=std::chrono::duration<float>(now-last).count();
        last=now;
    }
    worker.join();
    playback.request_stop();
    playback.join();
    if (audioError) std::rethrow_exception(audioError);
    if (error) std::rethrow_exception(error);
    if (rendered!=submitted) throw std::runtime_error("Missing exhaust samples");
    std::printf("single_audio,%llu,%llu,%zu\n",static_cast<unsigned long long>(submitted),
                static_cast<unsigned long long>(rendered),peakQueue);
    std::printf("single_worker,%d,%d\n",int(prioritize),int(promoted));
    std::puts("single_step,wall_s,sim_ms,cost_us,altitude_m,inflow_m_s,pitch_rad,rpm,fuel_mg,work_J,thrust_Ns,propeller_Nms,cells,tick_us,steps,replay_us,samples,start_s,solve_us,audio_us,blocked_us,snapshot_us,solve_cycles,solve_cpu_ns,queue_depth");
    int ms=0;
    for (const auto& s : steps) {
        ms+=2;
        std::printf("single_step,%.9f,%d,%.3f,%d,%d,%.8f,%.5f,%.8f,%.8f,%.8f,%.8f,%zu,%lld,%llu,%.3f,%llu,%.9f,%.3f,%.3f,%.3f,%.3f,%llu,%llu,%zu\n",
            s.wall,ms,s.cost,1000*s.stage,20+10*s.stage,s.pitch,s.rpm,s.fuel,s.loads.work_J,
            s.loads.thrust_Ns,s.loads.propeller_Nms,s.cells,static_cast<long long>(s.loads.longestTick.count()/1000),
            static_cast<unsigned long long>(s.loads.steps),s.replay,static_cast<unsigned long long>(s.samples),
            s.start_s,s.solve_us,s.audio_us,s.blocked_us,s.snapshot_us,
            static_cast<unsigned long long>(s.cycles),static_cast<unsigned long long>(s.cpu_ns),s.depth);
    }
    return 0;
}
}

} // namespace SimulatorSandbox
