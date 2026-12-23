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
    Vector3 hubVelocity{}; // relative to the transom, from the elastic mounts
    explicit Motor(engine_document::Document& d)
        : engine(d.assemble(d.design)), overspeed(d.ranges.overspeedWarning_rpm) {
        engine.setFuelPumpEnabled(true); // crank-driven diaphragm pump
        engine.getDriveshaft()->setPusher(true);
    }
};
FishingBoat::FishingBoat() = default;
FishingBoat::FishingBoat(FishingBoat&&) noexcept = default;
FishingBoat& FishingBoat::operator=(FishingBoat&&) noexcept = default;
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

Matrix FishingBoat::swivel() const {
    return MatrixMultiply(MatrixRotateY(tilt),MatrixRotateZ(pi-steer));
}

Matrix FishingBoat::motorRotation() const {
    const auto& [rx,ry,rz]=rotor.block.orientation_rad;
    return MatrixMultiply(MatrixRotateXYZ({rx,ry,rz}),swivel());
}

Vector3 FishingBoat::motorPosition() const {
    const auto& [dx,dy,dz]=rotor.block.position_m;
    return Vector3Add({LaunchHull::transom,0,pivot},Vector3Transform({dx,dy,dz},swivel()));
}

void FishingBoat::updateWeather(double seconds) {
    water.weather(seconds,!aboard);
    if (aboard) return;
    // The lines hold position and heading. No water-grid steps at the
    // mooring. Hand the pose and its derivatives straight to the hull solver.
    heave=.012f*float(std::sin(2.1*seconds));
    heaveRate=.012f*2.1f*float(std::cos(2.1*seconds));
    roll=.018f*float(std::sin(1.67*seconds+.8));
    rollRate=.018f*1.67f*float(std::cos(1.67*seconds+.8));
    pitch=.008f*float(std::sin(1.93*seconds-.4));
    pitchRate=.008f*1.93f*float(std::cos(1.93*seconds-.4));
}

void FishingBoat::board() {
    water.follow(x,y);
    aboard=true;
}

void FishingBoat::dock() {
    if (!nearDock()) return;
    aboard = ignition = false;
    speed = sway = yaw = steer = throttle = pull = 0;
    heave = pitch = roll = heaveRate = pitchRate = rollRate = 0;
    x = dockX; y = 0; heading = pi/2; tilt = .14f;
    travelRemainder={};
    if (motor) {
        auto& e=motor->engine;
        e.setStarterEngaged(false);
        for (std::size_t m=0;m<e.getMagnetoCount();++m) e.setMagnetoEnabled(m,false);
        e.cancelStarterPull();
        e.getCrankshaft()->setSpeed_rad_s(0);
        e.getDriveshaft()->setSpeed_rad_s(0);
        rpm=0;
        rotor.block={};
        motor->hubVelocity={};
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
    // The carburettor already supplies its XML idle stop at zero.
    e.setThrottle(throttle);
    while (dt>0) {
        const float step=std::min(dt,.02f);
        time+=step;
        stepHull(step,k.backPaddle ? -1.f : float(k.paddle));
        water.advance(step);
        dt-=step;
    }
}

void FishingBoat::stepHull(float dt, float paddle) {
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
        const auto w=water.surface(p.x,p.y);
        return Vector3{w.u*fx+w.v*fy,w.v*fx-w.u*fy,w.height};
    };
    const auto velocity=[&](Vector3 r) {
        return Vector3{speed-yaw*r.y-pitchRate*r.z, sway+yaw*r.x-rollRate*r.z,
                       heaveRate+pitchRate*r.x+rollRate*r.y};
    };
    constexpr float rho=1000, g=9.81f;
    Vector3 force{0,0,-g*hull.mass};
    Vector3 moment{};
    // Evaluate every panel against the same water state. Otherwise port
    // would see the wake from starboard during the very same time step.
    reactions.clear();
    const auto apply=[&](Vector3 r,Vector3 push,bool reaction=true) {
        force=Vector3Add(force,push);
        moment=Vector3Add(moment,Vector3CrossProduct(r,push));
        if (reaction) {
            reactions.push_back({world(r),{-dt*(fx*push.x-fy*push.y),-dt*(fy*push.x+fx*push.y)}});
        }
    };
    // Couple the spring-mounted screw to the incoming water at the
    // hydrodynamic substep, not at the (much slower) render rate.
    const int steps=std::max(1,int(std::ceil(dt/.002f)));
    const float step=dt/steps;
    load={};
    for (int n=0;n<steps;++n) {
        const auto axis=Vector3Transform(Vector3Transform({-1,0,0},motorRotation()),body);
        const auto localHub=screwPosition();
        const auto hub=Vector3Subtract(Vector3Transform(localHub,body),cg);
        const auto inlet=current(world(Vector3Add(hub,Vector3Scale(axis,.35f))));
        const float h=current(world(hub)).z-z0-hub.z;
        const float discVertical=std::max(.01f,std::hypot(axis.x,axis.y));
        const float f=std::clamp(2*h/(propeller.diameter_m*discVertical),-1.f,1.f);
        load.wet=(std::acos(-f)+f*std::sqrt(1-f*f))/pi;
        const auto v=Vector3Add(velocity(hub),Vector3Transform(motor->hubVelocity,body));
        const Vector3 relative{v.x-inlet.x,v.y-inlet.y,v.z};
        inletSpeed=Vector3DotProduct(relative,axis);
        screw->setWaterInflow(load.wet,load.wet>0 ? inletSpeed : Vector3DotProduct(v,axis));
        const float length=std::clamp(h/std::max(.01f,axis.z),0.f,shaft);
        const auto cross=Vector3Subtract(relative,Vector3Scale(axis,inletSpeed));
        const auto shaftDrag=Vector3Scale(cross,-.5f*rho*1.1f*.026f*length*Vector3Length(cross));

        const float omega=e.getDriveshaftSpeed_rad_s();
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
            rpm=e.getCranckshaftRPM();
            rotor.block=*e.getEngineBlockPose();
            motor->hubVelocity=Vector3Scale(Vector3Subtract(screwPosition(),localHub),1/step);
        } else {
            rotor.block={};
            motor->hubVelocity={};
            screw->calculateLoads(0);
        }
        const float thrust=screw->getThrust_N()/steps;
        const float torque=-screw->getTorque_Nm()/steps;
        load.thrust+=thrust;
        load.torque+=torque;
        // The spinning shaft points aft, opposite the direction of thrust.
        moment=Vector3Add(moment,Vector3Scale(axis,torque));
        apply(hub,Vector3Scale(axis,thrust),load.wet>0);
        apply(Vector3Add(hub,Vector3Scale(axis,length*.5f)),Vector3Scale(shaftDrag,1.f/steps));
    }
    rotor.propellerPitchOffset_rad=screw->getPitchOffset_rad();
    if (paddle) apply({-1.6f,0,-z0},{62*paddle*std::cos(steer),-62*paddle*std::sin(steer),0});

    // Clip the rendered exterior triangles against the local free surface.
    // The projected area and mean depth give displaced volume; the lateral
    // projection replaces the old full-depth strips in the crossflow model.
    float addedSway=0, addedYaw=0, wetted=0;
    struct Vertex { Vector3 r; float depth; };
    const auto vertex=[&](Vector3 point) {
        const auto r=Vector3Subtract(Vector3Transform(point,body),cg);
        const auto p=world(r);
        return Vertex{r,water.surface(p.x,p.y).height-z0-r.z};
    };
    const auto loadPanel=[&](Vertex a,Vertex b,Vertex c) {
        const auto area=Vector3Scale(Vector3CrossProduct(Vector3Subtract(b.r,a.r),Vector3Subtract(c.r,a.r)),.5f);
        const float sum=a.depth+b.depth+c.depth;
        if (sum<=0) return;
        const float depth=sum/3;
        const auto centre=Vector3Scale(Vector3Add(Vector3Add(a.r,b.r),c.r),1.f/3);
        // Centroid of linear pressure over the wet triangle, not the
        // centroid of its original (possibly mostly dry) area.
        const auto weighted=Vector3Add(Vector3Add(Vector3Scale(a.r,a.depth),Vector3Scale(b.r,b.depth)),
                                       Vector3Scale(c.r,c.depth));
        const auto r=Vector3Scale(Vector3Add(Vector3Scale(centre,3),Vector3Scale(weighted,1/sum)),.25f);
        const float vz=velocity(r).z;
        const float damping=std::min(1.f,depth/.06f)*vz*(.82f+.5f*std::abs(vz));
        apply(r,{0,0,rho*(-g*depth*area.z-damping*std::abs(area.z))},false);

        // Both sides contribute half of their vertical silhouette. Give
        // the water the opposite drag impulse at the actual wet panel.
        const float sideArea=.5f*std::abs(area.y);
        const float planArea=std::abs(area.z);
        const auto relativeFlow=Vector3Subtract(velocity(centre),current(world(centre)));
        const float u=relativeFlow.x, vSide=relativeFlow.y;
        const float lateral=-.5f*rho*sideArea*vSide*(1.35f*std::abs(vSide)+.95f*std::abs(u));
        const float resistance=-.5f*rho*planArea*u*(.004f+.009f*std::abs(u)+.00065f*u*u);
        apply(centre,{resistance,lateral,0});
        const float entrained=pi*rho*depth*sideArea;
        addedSway+=entrained;
        addedYaw+=entrained*centre.x*centre.x;
        wetted+=planArea;
    };
    for (const auto& panel : LaunchHull::panels()) {
        if (!panel.exterior()) continue;
        const Vertex points[]{vertex(panel.a),vertex(panel.b),vertex(panel.c)};
        Vertex wet[4];
        int n=0;
        auto prev=points[2];
        for (auto v : points) {
            if ((prev.depth>0)!=(v.depth>0))
                wet[n++]={Vector3Lerp(prev.r,v.r,prev.depth/(prev.depth-v.depth)),0};
            if (v.depth>0) wet[n++]=v;
            prev=v;
        }
        for (int i=2;i<n;++i) loadPanel(wet[0],wet[i-1],wet[i]);
    }

    for (const auto& [p,impulseXY] : reactions)
        water.impulse(p.x,p.y,impulseXY.x,impulseXY.y);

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
    // Carry sub-ULP travel forward rather than losing slow motion far
    // from the origin at high frame rates.
    const float dx=fx*du-fy*dv+travelRemainder.x,dy=fy*du+fx*dv+travelRemainder.y;
    const float nextX=x+dx,nextY=y+dy;
    travelRemainder={dx-(nextX-x),dy-(nextY-y)};
    x=nextX;
    y=nextY;
    const float forward=speed*cs+sway*sn;
    sway=sway*cs-speed*sn;
    speed=forward;
    heading=std::remainder(heading+turn,2*pi);
}
}
