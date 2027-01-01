#pragma once
#include "engine/tick_budget.hpp"
#include "engine/exhaust_stream.hpp"
#include "engine/shaft_cycle.hpp"
#include <optional>

namespace SimulatorSandbox {

namespace cycle {
// A predictive engine and its controls move between hosts together. Times
// are absolute simulation times. The owner serializes requests per engine.
template<class T = float>
class TimedShaft {
public:
    using Shaft = ShaftCycle<T>;
    struct Input {
        typename FiredCycle<T>::Controls controls{};
        typename Shaft::Load load{};
        std::optional<T> inflow_m_s;
        bool holdSpeed{}; // dynamometer constraint
        std::optional<Atmosphere> air;
        std::optional<T> pitchOffset_rad;
    };

    TimedShaft(const engine_document::BasicDocument<T>& d, T spacing, double speed,
               bool coupled, Time tick = Time{20000},
               typename FiredCycle<T>::Initial initial = FiredCycle<T>::Initial::cold, bool blades = false)
        : shaft(d,spacing,speed,coupled,initial), timeline(tick), originalSpacing(spacing) {
        if (!blades) return;
        shaft.fitPropeller();
        prop.emplace(d.propeller);
        if (prop->hasVariablePitch()) {
            prop->setPitchMode(d.pitchMode);
            prop->setGovernorSpeed_rad_s(d.governorRPM*std::numbers::pi_v<T>/T(30)/d.ratio);
            prop->setCommandedPitchOffset_rad(d.commandedOffset_rad);
            if (d.pitchMode == PropellerPitchMode::manual)
                prop->setPitchOffset_rad(prop->getCommandedPitchOffset_rad());
        }
    }
    TimedShaft(engine_document::BasicDocument<T>&&,T,double,bool,Time = Time{20000},
               typename FiredCycle<T>::Initial = FiredCycle<T>::Initial::cold,bool = false) = delete;

    const Shaft& state() const { return shaft; }
    Time simulated() const { return timeline.simulated(); }
    Time requested() const { return timeline.requested(); }
    Time interval() const { return timeline.interval(); }
    Lease owner() const { return timeline.owner(); }
    // At 25 mm the first level targets 38 cells per metre. Retain the
    // same proportional change on other meshes. Subsequent levels remove
    // one cell per runner, independently stopping at two.
    void meshBudget(Lease lease, Time elapsed, Time budget, Time interval) {
        if (lease != owner()) throw std::logic_error("Stale engine owner");
        if (!automatic || simulated() != requested()) throw std::logic_error("Expected completed adaptive interval");
        if (elapsed < Time{} || budget <= Time{} || interval <= Time{})
            throw std::invalid_argument("Invalid mesh budget");
        // A free propeller can shed one level per completed 2 ms
        // interval under load. Refinement still requires sustained spare time.
        const bool flight = prop && !active.holdSpeed && !active.load.starter;
        // A control change forces a fresh full-resolution exchange. If
        // it also missed its deadline, reuse only the previous budget
        // settings. Never restore pre-change parcels or replay samples.
        const bool resume = prior && interval==std::chrono::milliseconds(2) &&
                            simulated()-prior->at==interval && flight && elapsed>budget;
        if (resume) ticks=prior->ticks;
        if (timeline.interval()==TickBudget::base && active.controls.pump && active.controls.ignition &&
            !active.load.starter && shaft.speed_rad_s()>0)
            ticks.observe(elapsed,budget,interval,shaft.speed_rad_s(),flight ? 10 : 4,flight);
        else ticks.reset();
        const bool demand = elapsed > budget && active.controls.pump && active.controls.ignition &&
                            shaft.speed_rad_s() > 0 && shaft.ductCells() > shaft.minimumDuctCells();
        const bool spare = meshLevel && elapsed < budget*4/5;
        // A direction change starts a fresh dwell window.
        if (demand) {
            sustained = std::max(Time{},sustained)+interval;
            if (flight && sustained>=std::chrono::milliseconds(2))
                nextMesh=resume ? prior->level : meshLevel+1;
        }
        else if (spare) sustained = std::min(Time{},sustained)-interval;
        else sustained = {};
        prior.reset();
    }
    Lease handoff(Lease previous, Owner to) {
        const auto lease = timeline.handoff(previous,to);
        selectAverage(lease,false);
        return lease;
    }
    void trackCycles(bool enabled = true) {
        if (!enabled) selectAverage(owner(),false);
        shaft.trackCycles(enabled);
    }
    // Interactive replay is decided on physical ticks, independently of
    // when the scheduler, renderer or audio device asks for results.
    void adaptive(Lease lease) {
        if (lease != owner()) throw std::logic_error("Stale engine owner");
        if (automatic) return;
        shaft.trackCycles();
        shaft.resetHistory();
        shaft.multirate(true);
        automatic = true;
    }
    bool selectAverage(Lease lease, bool requested) {
        if (lease != owner()) throw std::logic_error("Stale engine owner");
        if (automatic) {
            restoreMesh();
            automatic = false;
            shaft.multirate(false);
            if (!requested) shaft.resetHistory();
        }
        return shaft.selectAverage(requested);
    }
    Time averaged() const {
        return std::chrono::round<Time>(std::chrono::duration<double>(shaft.charge().replaySeconds()));
    }
    struct Statistics { unsigned entries{}, refreshes{}, rejections{}; };
    const Statistics& replayStats() const { return stats; }
    T pitchOffset_rad() const { return prop ? prop->getPitchOffset_rad() : T(0); }
    void connectPropeller(Lease lease, std::shared_ptr<PropellerAirflowCoupling> coupling, T hubX_m,
                          T interval_s=T(.002)) {
        if (lease != owner()) throw std::logic_error("Stale engine owner");
        if (!prop || simulated() != Time{}) throw std::logic_error("Connect blades before starting");
        prop->setHubPosition_m(hubX_m);
        prop->setAirflowCoupling(std::move(coupling),interval_s);
    }
    void submit(Lease lease, Time at, Input input) { timeline.submit(lease,at,input); }

    void record(double period_s, std::size_t capacity = 65536) {
        const auto initial = shaft.charge().exhaust();
        previousMass = initial.discharged_kg;
        previous = {std::chrono::duration<double>(simulated()).count(),initial.pressure_kPa};
        const bool switching = stream.has_value();
        stream.emplace(previous.time_s,period_s,capacity);
        stream->capture(previous,previous);
        if (switching) stream->take(); // The previous rate owns the common endpoint.
    }
    void mute() { stream.reset(); }
    ExhaustStream::Batch takeExhaust() { return stream.value().take(); }

    Exchange advanceTo(Lease lease, Time target, double coupledLoad_Nm = 0) {
        if (lease != owner()) throw std::logic_error("Stale engine owner");
        if (coupledLoad_Nm) selectAverage(lease,false);
        auto result=timeline.advanceTo(lease,target,
            [this](const Input& input) {
                shaft.finishElectrical();
                if (input.air && input.air != active.air) {
                    shaft.setAtmosphere(*input.air);
                    if (prop) prop->setAir(T(input.air->density()),T(input.air->soundSpeed()));
                }
                if (input.pitchOffset_rad) {
                    if (!prop || !prop->hasVariablePitch()) throw std::logic_error("Pitch needs variable blades");
                    prop->setPitchMode(PropellerPitchMode::manual);
                    prop->setCommandedPitchOffset_rad(*input.pitchOffset_rad);
                }
                if (input.inflow_m_s) {
                    if (!prop) throw std::logic_error("Flight input requires installed blades");
                    auto parameters = prop->getParameters();
                    if (parameters.flightSpeed_m_s != *input.inflow_m_s) {
                        parameters.flightSpeed_m_s = *input.inflow_m_s;
                        prop->reconfigure(parameters);
                    }
                }
                if (active.air != input.air || active.pitchOffset_rad != input.pitchOffset_rad ||
                    active.controls != input.controls || active.load.airSpeed_m_s != input.load.airSpeed_m_s ||
                    active.inflow_m_s != input.inflow_m_s || active.holdSpeed != input.holdSpeed ||
                    active.load.output_Nm != input.load.output_Nm || active.load.drive_Nm != input.load.drive_Nm ||
                    active.load.starter != input.load.starter) {
                    const auto previous=Resolution{simulated(),meshLevel,ticks};
                    restoreMesh();
                    if (automatic && prop && previous.level && !active.holdSpeed && !active.load.starter)
                        prior=previous;
                    shaft.resetHistory();
                }
                active = input;
            },
            [this,coupledLoad_Nm](double dt, Exchange& out) {
                auto load = active.load;
                load.output_Nm += coupledLoad_Nm;
                out.shaft_Nms -= load.output_Nm*dt;
                if (prop) {
                    prop->calculateLoads(T(shaft.outputSpeed_rad_s()));
                    load.output_Nm -= prop->getTorque_Nm();
                    out.propeller_Nms += prop->getTorque_Nm()*dt;
                    out.thrust_Ns += prop->getThrust_N()*dt;
                }
                if (automatic) {
                    // Same-time control events run first and cancel a
                    // pending reduction before any gas field is touched.
                    constexpr auto dwell = std::chrono::milliseconds(60);
                    if (nextMesh) setMeshLevel(nextMesh);
                    else if (sustained >= dwell) setMeshLevel(meshLevel+1);
                    else if (sustained <= -dwell) setMeshLevel(meshLevel-1);
                    if (shaft.usingAverage() && shaft.charge().angle() >= refreshAngle) {
                        shaft.resetHistory();
                        ++stats.refreshes;
                    }
                    if (!shaft.usingAverage() && active.controls.ignition && active.controls.pump &&
                        shaft.averageReady() && shaft.selectAverage(true)) {
                        // Never let replay become its own training data.
                        refreshAngle = shaft.charge().angle()+2*shaft.period_rad();
                        ++stats.entries;
                    }
                }
                const bool reduced = shaft.usingAverage();
                const auto work = active.holdSpeed ? shaft.hold(dt,active.controls,load)
                                                   : shaft.advance(dt,active.controls,load);
                if (automatic && reduced && !shaft.usingAverage()) {
                    ++stats.rejections;
                    restoreMesh();
                }
                if (automatic && shaft.speed_rad_s() <= 0) restoreMesh();
                if (prop) prop->advance(T(dt));
                // The load convention in ShaftCycle is positive resistance.
                // Exchange reports signed impulses applied to the engine.
                out.crank_Nms += active.load.drive_Nm*dt;
                out.work_J += work.output_J;
                if (stream) {
                    const auto output = shaft.charge().exhaust();
                    const auto& mass = output.discharged_kg;
                    const double first = (mass[0]-previousMass[0])/dt;
                    const double total = first+(mass[1]-previousMass[1])/dt;
                    const auto end = simulated()+std::chrono::round<Time>(std::chrono::duration<double>(dt));
                    const ExhaustPoint current{std::chrono::duration<double>(end).count(),
                                               output.pressure_kPa,total,first};
                    stream->capture(previous,current);
                    previous = current;
                    previousMass = mass;
                }
            },[this] { return tickStride(); });
        shaft.finishElectrical();
        return result;
    }
private:
    Shaft shaft;
    std::optional<Propeller<T>> prop;
    Timeline<Input> timeline;
    T originalSpacing;
    Time sustained{};
    TickBudget ticks;
    struct Resolution { Time at; std::size_t level; TickBudget ticks; };
    std::optional<Resolution> prior;
    std::size_t nextMesh{};
    int tickStride() const {
        const int stride = ticks.stride();
        if (stride == 1 || active.holdSpeed) return stride;
        // A free shaft drifts relative to the time grid. End at the first
        // base tick past each predicted phase sample so successive cycles
        // compare pressures at nearly the same angle, even during replay.
        const double spacing = PhaseHistory<T>::sampleSpacing(shaft.period_rad());
        const double phase = shaft.charge().angle()/spacing;
        const double remaining = (std::floor(phase)+1-phase)*spacing;
        const double delta = shaft.speed_rad_s()*std::chrono::duration<double>(TickBudget::base).count();
        return remaining < stride*delta ? std::max(1,int(std::ceil(remaining/delta))) : stride;
    }
    std::size_t meshLevel{};
    void setMeshLevel(std::size_t level) {
        if (level) shaft.remesh(originalSpacing*T(40)/T(38),level-1);
        else if (meshLevel) shaft.remesh(originalSpacing);
        meshLevel = level;
        nextMesh=0;
        sustained = {};
    }
    void restoreMesh() { setMeshLevel(0); ticks.reset(); prior.reset(); }
    bool automatic{};
    double refreshAngle{};
    Statistics stats{};
    Input active;
    std::optional<ExhaustStream> stream;
    ExhaustPoint previous;
    std::array<double,2> previousMass{};
};
}

} // namespace SimulatorSandbox
