#include "workshop/fishing_boat.hpp"
#include "editor/engine_document.hpp"
#include <numbers>

namespace workshop {
namespace {
constexpr float pi = std::numbers::pi_v<float>;
}
struct FishingBoat::Motor {
    CombustionEngine<float> engine;
    const float overspeed;
    explicit Motor(engine_document::Document& d)
        : engine(d.assemble(d.design)), overspeed(d.ranges.overspeedWarning_rpm) {
        engine.setFuelPumpEnabled(true); // crank-driven diaphragm pump
    }
};
FishingBoat::FishingBoat() = default;
FishingBoat::~FishingBoat() = default;

void FishingBoat::install(const std::filesystem::path& file) {
    install(engine_document::load<float>(file));
}

void FishingBoat::install(const engine_document::Document& document) {
    auto d = document;
    if (d.electrical || d.inertiaStarter || d.propeller.bladeType != BladeType::marine)
        throw std::invalid_argument("Launch requires a marine propeller and independent ignition");
    if (!d.starter) d.starter = StarterMotorParameters<float>{};
    if (d.starter->pullDuration_s <= 0) d.starter->pullDuration_s = .38f;
    auto candidate = std::make_unique<Motor>(d);
    auto scene = candidate->engine.getEngineSceneState(d.exhaustPipes,d.tailpipes);
    if (!scene.layout || !candidate->engine.getDriveshaft()->getPropeller())
        throw std::invalid_argument("Missing output shaft or propeller");
    rotor = std::move(scene);
    motor = std::move(candidate);
    firingsPerRev = float(rotor.layout->cylinders.size())*2*pi/std::max(.01f,d.ignition.cycle_rad);
    ignition = false;
    rpm = spin = throttle = pull = 0;
    load = {};
    shaft = d.hubX_m;
    propeller = d.propeller;
    pullDuration = d.starter ? d.starter->pullDuration_s : 0;
    layout = rotor.layout;
    hull.weigh(*motor->engine.getBlockMassProperties(),shaft,propeller.bladeMass().mass_kg,
               motor->engine.getFuelTank_kg());
}

void FishingBoat::dock() {
    if (!nearDock()) return;
    aboard = ignition = false;
    speed = sway = yaw = steer = throttle = pull = 0;
    heave = pitch = roll = heaveRate = pitchRate = rollRate = 0;
    x = dockX; y = 0; heading = pi/2; tilt = .14f;
    if (motor) {
        auto& e=motor->engine;
        e.setStarterEngaged(false);
        for (std::size_t m=0;m<e.getMagnetoCount();++m) e.setMagnetoEnabled(m,false);
        e.cancelStarterPull();
        e.getCrankshaft()->setSpeed_rad_s(0);
        e.getDriveshaft()->setSpeed_rad_s(0);
        rpm=0;
        load={};
        water=CanalWater{};
    }
}

void FishingBoat::advance(float dt, Controls k) {
    if (!motor || !aboard || !(dt > 0)) return;
    dt = std::min(dt,.1f);
    auto& e = motor->engine;
    if (k.pull && pull <= 0 && rpm < 600) {
        ignition = true;
        pull = pullDuration;
        e.setStarterEngaged(true);
    }
    if (k.kill) { ignition = false; pull = 0; e.cancelStarterPull(); }
    throttle = std::clamp(throttle + dt*k.throttle*.55f,0.f,1.f);
    steer += (k.steer*.45f-steer)*(1-std::exp(-dt*3.2f));
    tilt = std::clamp(tilt+dt*k.trim*.42f,-.08f,.48f);
    e.setThrottle(.085f + .915f*throttle);
    while (dt>0) {
        const float step=std::min(dt,.02f);
        time+=step;
        stepHull(step,k.paddle);
        water.advance(step);
        dt-=step;
    }
}

void FishingBoat::stepHull(float dt, bool paddle) {
    auto& e=motor->engine;
    auto* screw=e.getDriveshaft()->getPropeller();
    water.follow(x,y);
    const float fx=std::cos(heading),fy=std::sin(heading);
    const auto body=attitude();
    const auto cg=Vector3Transform(hull.cg,body);
    const float z0=heave+hull.cg.z;
    // Work in a horizontal, heading-aligned frame about the loaded CG.
    const auto world=[&](Vector3 r) {
        return Vector2{x+(r.x+cg.x)*fx-(r.y+cg.y)*fy,y+(r.x+cg.x)*fy+(r.y+cg.y)*fx};
    };
    const auto current=[&](Vector2 p) {
        const auto w=water.surface(p.x,p.y,time);
        return Vector3{w.u*fx+w.v*fy,w.v*fx-w.u*fy,w.height};
    };
    const auto velocity=[&](Vector3 r) {
        return Vector3{speed-yaw*r.y-pitchRate*r.z, sway+yaw*r.x-rollRate*r.z,
                       heaveRate+pitchRate*r.x+rollRate*r.y};
    };
    const auto axis=Vector3Transform({std::cos(steer)*std::cos(tilt),-std::sin(steer)*std::cos(tilt),
                                      std::sin(tilt)},body);
    const auto mount=Vector3Subtract(Vector3Transform({LaunchHull::transom,0,pivot},body),cg);
    const auto hub=Vector3Subtract(mount,Vector3Scale(axis,shaft));
    const auto inlet=current(world(Vector3Add(hub,Vector3Scale(axis,.35f))));
    const float h=current(world(hub)).z-z0-hub.z;
    const float discVertical=std::max(.01f,std::hypot(axis.x,axis.y));
    const float f=std::clamp(2*h/(propeller.diameter_m*discVertical),-1.f,1.f);
    load.wet=(std::acos(-f)+f*std::sqrt(1-f*f))/pi;
    const auto v=velocity(hub);
    const Vector3 relative{v.x-inlet.x,v.y-inlet.y,v.z};
    inletSpeed=Vector3DotProduct(relative,axis);
    screw->setWaterInflow(load.wet,load.wet>0 ? inletSpeed : Vector3DotProduct(v,axis));
    const float length=std::clamp(h/std::max(.01f,axis.z),0.f,shaft);
    const auto cross=Vector3Subtract(relative,Vector3Scale(axis,inletSpeed));
    const auto shaftDrag=Vector3Scale(cross,-.5f*1000*1.1f*.026f*length*Vector3Length(cross));
    float impulse=0;
    // Subcycle hydrodynamics to keep the quadratic load stable during immersion.
    for (float left = dt; left > 0;) {
        const float step = std::min(left,.002f);
        left -= step;
        const float omega = e.getDriveshaftSpeed_rad_s();
        rpm = e.getCranckshaftRPM();
        if (pull>0) {
            pull=std::max(0.f,pull-step);
            if (pull==0) e.setStarterEngaged(false);
        }
        if (ignition || std::abs(rpm)>5 || (load.wet>0 && std::abs(inletSpeed)>.05f)) {
            for (std::size_t m=0;m<e.getMagnetoCount();++m)
                e.setMagnetoEnabled(m, ignition && (motor->overspeed<=0 || rpm<motor->overspeed));
            const int count = int(std::ceil(step/.00002f));
            for (int i=0;i<count;++i) e.evolveState(step/count);
            spin = std::remainder(spin + omega*step,2*pi);
        }
        impulse+=screw->getThrust_N()*step;
    }
    rotor.propellerPitchOffset_rad=screw->getPitchOffset_rad();
    load.thrust=impulse/dt;
    load.torque=-screw->getTorque_Nm();
    constexpr float rho=1000, g=9.81f;
    Vector3 force{0,0,-g*hull.mass};
    Vector3 moment=Vector3Scale(axis,-load.torque);
    const auto apply=[&](Vector3 r,Vector3 push,bool reaction=true) {
        force=Vector3Add(force,push);
        moment=Vector3Add(moment,Vector3CrossProduct(r,push));
        if (reaction) {
            const auto p=world(r);
            water.impulse(p.x,p.y,-dt*(fx*push.x-fy*push.y),-dt*(fy*push.x+fx*push.y));
        }
    };
    apply(hub,Vector3Scale(axis,load.thrust),load.wet>0);
    apply(Vector3Add(hub,Vector3Scale(axis,length*.5f)),shaftDrag);
    if (paddle) apply({-1.6f,0,-z0},{62*std::cos(steer),-62*std::sin(steer),0});

    // Integrate displaced water over the actual V sections. Damping acts at
    // each wet panel, so a moving bow or a dipping rail sees a different
    // vertical load. Include the pressure centre's shift below the CG.
    float addedSway=0, addedYaw=0, wetted=0;
    for (size_t i=1;i<std::size(LaunchHull::lines);++i) {
        const auto a=LaunchHull::lines[i-1], b=LaunchHull::lines[i];
        const float dx=(b.x-a.x)*.5f;
        for (float t : {.25f,.75f}) {
            const float xx=std::lerp(a.x,b.x,t);
            const float beam=LaunchHull::flare*std::lerp(a.width,b.width,t);
            const auto centre=Vector3Subtract(Vector3Transform({xx,0,LaunchHull::keel},body),cg);
            const auto flow=current(world(centre));
            const float draft=std::clamp(flow.z-z0-centre.z,0.f,.45f);
            if (draft<=0) continue;
            const auto local=velocity(centre);
            const float u=local.x-flow.x, vSide=local.y-flow.y;
            const float sideArea=dx*draft;
            // Strip crossflow plus lift from sideslip. Yaw sweeps the bow
            // and stern in opposite directions, producing a resisting couple.
            const float lateral=-.5f*rho*sideArea*vSide*(1.35f*std::abs(vSide)+.95f*std::abs(u));
            const float area=2*dx*beam*std::min(1.f,draft/(LaunchHull::chine-LaunchHull::keel));
            const float resistance=-.5f*rho*area*u*(.004f+.009f*std::abs(u)+.00065f*u*u);
            apply({centre.x,centre.y,centre.z+.5f*draft},{resistance,lateral,0});
            const float entrained=.5f*pi*rho*draft*draft*dx;
            addedSway+=entrained;
            addedYaw+=entrained*centre.x*centre.x;
            wetted+=area;
            constexpr int panels=5;
            for (float side : {-1.f,1.f}) {
                const float yEdge=side*beam;
                const auto edge=Vector3Subtract(Vector3Transform({xx,yEdge,LaunchHull::chine},body),cg);
                const auto eta=current(world(edge)).z;
                for (int j=0;j<panels;++j) {
                    const float f=(j+.5f)/panels;
                    auto r=Vector3Lerp(centre,edge,f);
                    const float depth=std::clamp(std::lerp(flow.z,eta,f)-z0-r.z,0.f,.55f);
                    if (depth<=0) continue;
                    r.z+=depth*.5f;
                    const float vz=velocity(r).z;
                    const float pressure=rho*(g*depth-std::min(1.f,depth/.06f)*vz*(.82f+.5f*std::abs(vz)));
                    apply(r,{0,0,pressure*dx*beam/panels},false);
                }
            }
        }
    }

    // Rigid body in surge/sway/heave and roll/pitch/yaw. Rotate the velocity
    // into the new heading instead of snapping its direction to the keel.
    const float mass=hull.mass;
    const float addedHeave=.12f*rho*wetted;
    heaveRate+=dt*force.z/(mass+addedHeave);
    rollRate+=dt*moment.x/(hull.rollInertia+.12f*addedHeave);
    pitchRate-=dt*moment.y/(hull.pitchInertia+1.25f*addedHeave);
    yaw+=dt*moment.z/(hull.yawInertia+addedYaw);
    heave+=dt*heaveRate;
    roll+=dt*rollRate;
    pitch+=dt*pitchRate;
    speed+=dt*force.x/(mass*1.05f);
    sway+=dt*force.y/(mass+addedSway);
    const float turn=yaw*dt, cs=std::cos(turn), sn=std::sin(turn);
    const auto newCg=Vector3Transform(hull.cg,attitude());
    const float du=speed*dt+cg.x-cs*newCg.x+sn*newCg.y;
    const float dv=sway*dt+cg.y-sn*newCg.x-cs*newCg.y;
    x+=fx*du-fy*dv;
    y+=fy*du+fx*dv;
    const float forward=speed*cs+sway*sn;
    sway=sway*cs-speed*sn;
    speed=forward;
    heading=std::remainder(heading+turn,2*pi);
    const float edge=std::max(0.f,std::abs(y)-5.f);
    const float minX=4.f+5.4f*std::sqrt(std::max(0.f,1-edge*edge/16));
    if (x<minX || x>84 || std::abs(y)>155) {
        x=std::clamp(x,minX,84.f); y=std::clamp(y,-155.f,155.f);
        speed*=-.18f;
        sway*=-.18f;
    }
}
}
