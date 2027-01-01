#pragma once
#include "engine/shaft_cycle.hpp"

namespace SimulatorSandbox {

namespace cycle {
// Common fixed-ratio propeller host for the launch and the workshop.
// The existing engine owns the switches, starter, block, propeller and
// recorder. Only ShaftCycle integrates the gas and rotating assembly.
template<class T>
class MountedDrive final : public CombustionEngine<T>::Mounted {
    using Host=CombustionEngine<T>;
    using Drawing=engine_document::BasicDocument<T>;
    using Scene=SceneState<T>;
    Drawing drawing;
    ShaftCycle<T> shaft;
    EngineBlock<double>::Load previous;
    std::optional<Atmosphere> air;
    T impellerAngle{};

    void instruments() {
        this->tank=T(shaft.tank_kg());
        this->bowl=shaft.charge().fuelSupply_kg()-this->tank;
        this->consumed=shaft.charge().totals.metered_kg;
        this->oilK=T(shaft.temperatures().oil_K());
        this->oilPa=T(shaft.oilPressure_Pa());
        this->waterK=T(shaft.temperatures().coolant_K());
    }
    void readPipe(std::size_t id,PipeComponent<T>& pipe) const override {
        if(id>=drawing.volumes.size()) return;
        const auto& cell=shaft.charge().volume(id);
        auto gas=pipe.getComposition();
        gas.equilibrate(cell.gas.kelvin,cell.gas.pressure/T(1000),cell.volume);
        pipe.setVolume_m3(cell.volume);
        pipe.setComposition(gas);
        for(std::size_t i=0;i<drawing.layout.cylinders.size();++i)
            if(drawing.layout.cylinders[i].chamberPipe==id)
                pipe.setWallTemperature_Kelvin(T(shaft.charge().cylinder(i).wall.temperature_K()));
    }
    void pose(Scene& state) const override {
        const auto& gas=shaft.charge();
        const double period=shaft.period_rad();
        state.crankCycleAngle_rad=T(gas.angle()-std::floor(gas.angle()/period)*period);
        state.pistonDrop.clear();
        state.valveLift_m.clear();
        for(const auto& c:state.layout->cylinders)
            state.pistonDrop.push_back((c.pistonPinDistance_m(-c.crankOffset_rad)-
                                       c.pistonPinDistance_m(state.crankCycleAngle_rad))/c.stroke_m);
        for(const auto& v:state.layout->valves)
            state.valveLift_m.push_back(v.lift_m(state.crankCycleAngle_rad));
        const auto read=[&](auto& reading,std::size_t id) {
            const auto& cell=gas.volume(id);
            const auto& m=cell.parcel.kg;
            const auto mass=cell.parcel.mass();
            reading.temperature_K=cell.gas.kelvin;
            reading.fuelFraction=(m[isoOctane]+m[heptane]+m[liquidIsoOctane]+m[liquidHeptane])/mass;
            reading.exhaustFraction=(m[steam]+m[carbonDioxide])/mass;
        };
        for(std::size_t i=0;i<state.cylinderGas.size() && i<drawing.layout.cylinders.size();++i) {
            const auto& c=gas.cylinder(i);
            read(state.cylinderGas[i],drawing.layout.cylinders[i].chamberPipe);
            state.cylinderGas[i].temperature_K=gas.gasTemperature_K(i);
            state.cylinderGas[i].wallTemperature_K=T(c.wall.temperature_K());
            state.cylinderGas[i].burning=c.zones && c.zones->burned().mass()>0 && c.zones->unburned().mass()>0;
        }
        for(std::size_t i=0;i<state.pipeGas.size();++i) {
            const auto id=state.layout->pipes[i].pipeId;
            if(id && *id<drawing.volumes.size()) read(state.pipeGas[i],*id);
        }
        for(std::size_t i=0;i<state.gasLinks.size() && i<drawing.passages.size();++i)
            state.gasLinks[i].transferredMass_kg=gas.transferred_kg(i);
        for(unsigned i=0;i<2;++i) {
            typename Scene::Gas contents;
            read(contents,drawing.exhaustPipes[i]);
            state.exhaust[i].gasTemperature_K=contents.temperature_K;
            state.exhaust[i].exhaustFraction=contents.exhaustFraction;
        }
        if(state.fuelSupply && drawing.carburettor.tankCapacity_kg>0) {
            state.fuelSupply->tankFill=this->tank/drawing.carburettor.tankCapacity_kg;
            state.fuelSupply->pumpedVolume_m3=gas.totals.pumped_kg/drawing.carburettor.fuelDensity_kg_m3;
        }
        if(state.lubrication) {
            state.lubrication->pressure_kPa=this->oilPa/T(1000);
            state.lubrication->temperature_K=this->oilK;
        }
        if(state.coolant) state.coolant->temperature_K=this->waterK;
        if(state.supercharger) {
            state.supercharger->impellerAngle_rad=impellerAngle;
            state.supercharger->impellerSpeed_rad_s=T(shaft.impellerSpeed_rad_s());
        }
    }
    void step(Host& host,T dt) override {
        auto& crank=*host.crankshaft;
        auto& hub=*host.driveshaft;
        const T gearing=host.transmission->getGearRatio();
        if(gearing!=T(shaft.outputRatio())) {
            shaft.setMountedRatio(gearing);
            previous=shaft.roadMomentum();
        }
        if(crank.getSpeed_rad_s()!=T(shaft.speed_rad_s())) {
            shaft.setMountedSpeed(crank.getSpeed_rad_s());
            previous=shaft.roadMomentum();
        }
        if(host.outsideAir && air!=host.outsideAir) {
            air=host.outsideAir;
            shaft.setAtmosphere(*air);
        }
        const auto& supply=*host.injectionSystem;
        const bool fire=drawing.diesel || std::ranges::any_of(host.magnetos,[](const auto& m){return m->getEnabled();});
        // Keep the installed electrical network as the only source of
        // starter voltage and generator torque, including ground power.
        T drive=host.crankshaftExternalTorque_Nm;
        if(auto& assist=host.crankingDrive) {
            const auto delta=assist->targetSpeed_rad_s-crank.getSpeed_rad_s();
            assist->torque_Nm=std::clamp(T(shaft.effectiveInertia(0))*delta/dt,T(0),assist->maxTorque_Nm);
            drive+=assist->torque_Nm;
        }
        if(host.electrics) drive+=host.stepElectricsUnlocked(dt);
        drive+=host.starterTorqueUnlocked();
        host.pullRemaining_s=std::max(T(0),host.pullRemaining_s-dt);
        if(host.inertiaStarter)
            drive+=host.inertiaStarter->step(dt,crank.getSpeed_rad_s(),T(shaft.effectiveInertia(0)));
        const unsigned gear=host.supercharger && host.supercharger->isHighGear() ? 1u : 0u;
        const auto& gas=shaft.charge();
        const auto before=gas.exhaust();
        const auto angle=gas.angle();
        auto* prop=hub.getPropeller();
        T torque=host.driveshaftExternalTorque_Nm-hub.getFrictionCoefficient_Nms()*hub.getSpeed_rad_s();
        T wind=0;
        if(prop) {
            prop->calculateLoads(hub.getSpeed_rad_s());
            torque+=prop->getTorque_Nm()-prop->governorTorque_Nm();
            wind=prop->getRadiatorAirSpeed_m_s().value_or(0);
            if(host.coolant) wind*=host.coolant->getState().radiatorOpening;
        }
        shaft.setHubInertia(hub.getMomentOfInertia_kgm2());
        shaft.advance(dt,{supply.getThrottle(),supply.getMixture(),fire,supply.isFuelPumpEnabled(),gear,false},
                         {drive,-torque,wind,false});
        const auto after=gas.exhaust();
        const double left=(after.discharged_kg[0]-before.discharged_kg[0])/dt;
        const double right=(after.discharged_kg[1]-before.discharged_kg[1])/dt;
        this->exhaust={0,after.pressure_kPa,left+right,left};
        host.transferredMass_kg.at(drawing.throttle)=gas.transferred_kg(drawing.throttle);
        for(unsigned i=0;i<2;++i) if(!i || drawing.tailpipes[i]!=drawing.tailpipes.front())
            host.transferredMass_kg.at(drawing.tailpipes[i])=after.discharged_kg[i];
        constexpr double turn=2*std::numbers::pi;
        crank.setAngle_rad(T(std::fmod(gas.angle(),turn)));
        crank.setSpeed_rad_s(T(shaft.speed_rad_s()));
        hub.setAngle_rad(T(std::fmod(hub.getAngle_rad()+(gas.angle()-angle)/shaft.outputRatio(),turn)));
        hub.setSpeed_rad_s(T(shaft.outputSpeed_rad_s()));
        impellerAngle=T(std::fmod(impellerAngle+dt*shaft.impellerSpeed_rad_s(),turn));
        typename EngineBlock<T>::Load reaction{};
        const auto next=shaft.roadMomentum();
        for(int i=0;i<3;++i) {
            reaction.force[i]=T((previous.force[i]-next.force[i])/dt);
            reaction.torque[i]=T((previous.torque[i]-next.torque[i])/dt);
        }
        previous=next;
        reaction.torque[0]+=torque;
        if(prop) {
            host.engineBlock->setRotorPayload(prop->getBladeMass_kg(),prop->getBladeInertia_kgm2(),prop->getHubPosition_m());
            const auto force=prop->getBlockAirForce_N(),moment=prop->getBlockAirTorque_Nm();
            for(int i=0;i<3;++i) {
                reaction.force[i]+=force[i];
                reaction.torque[i]+=moment[i];
            }
            reaction.force[0]+=(drawing.propeller.bladeType==BladeType::marine ? -1 : 1)*prop->getThrust_N();
            prop->advance(dt);
        }
        host.engineBlock->updateConfiguration(dt,reaction);
        instruments();
    }
    MountedDrive(Drawing source,T speed,typename FiredCycle<T>::Initial initial,
                 std::shared_ptr<const CycleGeometry<T>> geometry)
        : drawing(std::move(source)),shaft(drawing,T(.025),speed,true,initial,0,{},std::move(geometry)) {
        shaft.useHostCircuit();
        shaft.fitPropeller();
        shaft.remesh(T(.025),shaft.ductCells());
        shaft.multirate(true);
        previous=shaft.roadMomentum();
        this->exhaust.pressure_kPa=shaft.charge().exhaust().pressure_kPa;
        instruments();
    }
public:
    static std::chrono::microseconds interval(const Drawing& drawing) {
        // Keep the small, high-speed two-strokes on a finer grid.
        return std::chrono::microseconds{drawing.scavenging ? 80 :
                                        drawing.layout.cylinders.size()>=8 ? 400 : 200};
    }
    // Assemble the component graph once. A workshop can replay its layout
    // edits on the host before the cycle takes ownership of the resolved drawing.
    using Initial=typename FiredCycle<T>::Initial;
    template<class Build>
    static Host assemble(Drawing source, Initial initial, Build build) {
        auto host=build(source);
        source.layout=*host.getEngineLayout();
        if(source.layout.incomplete) return host; // editable draft, never runnable
        host.setHostInterval(interval(source));
        {
            const auto lock=host.lockStopped("assemble predictive drive");
            if(host.simulatedTime_s!=0 || !host.crankshaft || !host.driveshaft || !host.engineBlock ||
               !host.injectionSystem || !host.transmission || !host.transmission->isConnected() || !host.geometry)
                throw std::invalid_argument("Predictive propeller drive needs a cold, coupled engine");
            host.mounted.reset(new MountedDrive(std::move(source),host.crankshaft->getSpeed_rad_s(),
                                                initial,host.geometry));
        }
        return host;
    }
    static Host assemble(Drawing source, Initial initial=Initial::cold) {
        return assemble(std::move(source),initial,[](const Drawing& d){return d.assemble(d.design);});
    }
};
}

} // namespace SimulatorSandbox
