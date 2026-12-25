#include "workshop/fishing_boat.hpp"
#include "mechanics/vehicle_rotation.hpp"
#include "editor/engine_document.hpp"
#include <numbers>

namespace workshop {
namespace {
constexpr float pi = std::numbers::pi_v<float>;
}
struct FishingBoat::Motor {
    CombustionEngine<float> engine;
    const float overspeed;
    vehicle_mass::Parts drive;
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
    motor->drive=vehicle_mass::engine(*motor->engine.getBlockMassProperties(),*layout,d.design.pistonMass_kg);
    hull.dry=LaunchHull::structure();
    // The layout already includes the rotating shaft. Count its hollow
    // aluminium guard, tubular tiller and empty sheet tank separately.
    constexpr float aluminium=float(layout_mass::aluminium_kg_m3);
    constexpr float steel=float(layout_mass::steel_kg_m3);
    layout_mass::addRod(motor->drive,aluminium*(1-11.f*11/(13*13)),{.085f,0,0},{shaft-.018f,0,0},.013f);
    layout_mass::addRod(motor->drive,steel*(1-16.5f*16.5f/(18*18)),LaunchHull::tillerMount,LaunchHull::tillerEnd,.018f);
    constexpr auto tank=LaunchHull::tank;
    const auto [x,y,z]=tank.size;
    vehicle_mass::box(motor->drive,steel*.0008f*2*(x*y+x*z+y*z),tank.centre,tank.size);
    const auto blades=propeller.bladeMass();
    const float j=blades.polar_kgm2;
    motor->drive.add(blades.mass_kg,{shaft,0,0},{j,.5f*j,.5f*j});
    weigh();
}

void FishingBoat::weigh() {
    if(motor) hull.weigh(motor->drive,motorPosition(),motorRotation(),motor->engine.getFuelTank_kg(),
                         motor->engine.getFuelTankCapacity_kg(),aboard,rig.sternKg(),rig.lockerKg());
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

void FishingBoat::updateWeather(double seconds,std::optional<Breeze> measured) {
    water.weather(seconds,!aboard && !tow && !adrift,measured);
    if (aboard || tow || adrift) return;
    // The lines hold position and heading. No water-grid steps at the
    // mooring. Hand the pose and its derivatives straight to the hull solver.
    const float exposure=std::min(1.f,std::sqrt(water.breeze.speedSquared()));
    heave=exposure*.012f*float(std::sin(2.1*seconds));
    heaveRate=exposure*.012f*2.1f*float(std::cos(2.1*seconds));
    roll=exposure*.018f*float(std::sin(1.67*seconds+.8));
    rollRate=exposure*.018f*1.67f*float(std::cos(1.67*seconds+.8));
    pitch=exposure*.008f*float(std::sin(1.93*seconds-.4));
    pitchRate=exposure*.008f*1.93f*float(std::cos(1.93*seconds-.4));
}

void FishingBoat::board() {
    water.follow(x,y);
    aboard=true;
    secured=adrift=false;
    weigh();
}

void FishingBoat::dock() {
    if (!nearDock()) return;
    leave();
    // Secure at the actual docking point, never teleport a cable end.
    secured=!tow && !rig.winch.connected() && !rig.anchor.deployed() && !rig.mooring.deployed();
    if(secured) {
        speed=sway=yaw=0;
        travelRemainder={};
    }
}

void FishingBoat::leave() {
    aboard=secured=false;
    adrift=true;
    throttle=pull=0;
    if(motor) {
        motor->engine.setStarterEngaged(false);
        motor->engine.cancelStarterPull();
        weigh();
    }
}

void FishingBoat::moor() {
    aground=false;
    tow.reset();
    rig.winch.disconnect();
    rig.anchor.stow();
    rig.mooring.stow();
    lines={};
    secured=adrift=false;
    aboard = ignition = false;
    speed = sway = yaw = steer = throttle = pull = 0;
    heave = pitch = roll = heaveRate = pitchRate = rollRate = 0;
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
        weigh();
    }
}

void FishingBoat::advance(float dt, Controls k,const LaunchBed* bed) {
    if (!motor || (!aboard && !tow && !adrift) || !(dt > 0)) return;
    dt = std::min(dt,.1f);
    auto& e = motor->engine;
    if(k.lamp) lantern=!lantern;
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
    weigh(); // steering and trim move the entire long-tail assembly
    while (dt>0) {
        const float step=std::min(dt,.02f);
        time+=step;
        const float east=x,north=y,bearing=heading;
        stepHull(step,k.backPaddle ? -1.f : float(k.paddle),bed);
        if(secured) {
            x=east; y=north; heading=bearing;
            speed=sway=yaw=0;
            travelRemainder={};
        }
        water.advance(step);
        dt-=step;
    }
    weigh(); // publish fuel burn and the final elastic mount pose
}

void FishingBoat::groundContact(float dt,const LaunchBed& bed,Vector3 invM,Vector3 invI) {
    // Work about the loaded CG in the same heading frame as stepHull.
    // Multiple simultaneous keel/chine contacts share the weight instead
    // of each applying a full spring force when a tile changes elevation.
    struct Contact {
        Vector3 arm,normal;
        float target,friction;
        float load=0;
        Vector3 drag{};
    };
    std::array<Contact,5*std::size(LaunchHull::lines)> contacts;
    size_t count=0;
    const auto body=attitude();
    const auto cg=Vector3Transform(hull.cg,body);
    const float top=bed.at({x,y}).surface+heave+hull.cg.z;
    const float c=std::cos(heading),s=std::sin(heading);
    const auto probe=[&](Vector3 local) {
        const auto p=Vector3Transform(local,body);
        const auto r=Vector3Subtract(p,cg);
        const auto column=bed.at({x+c*p.x-s*p.y,y+s*p.x+c*p.y});
        const float gap=top+r.z-column.floor();
        if(gap>.15f) return;
        const auto g=column.gradient;
        const auto n=Vector3Normalize({-c*g.x-s*g.y,s*g.x-c*g.y,1});
        // Speculative non-bouncing constraint. Limit depenetration speed
        // even if a streamed height refinement puts rock inside the hull.
        const float target=gap>0 ? -gap*n.z/dt : std::min(.45f,-.2f*gap*n.z/dt);
        const float mu=std::lerp(.42f,.18f,std::clamp(column.depth/.18f,0.f,1.f));
        contacts[count++]={r,n,target,mu};
    };
    for(auto line:LaunchHull::lines) {
        probe({line.x,0,line.keel});
        for(float sign:{-1.f,1.f}) {
            probe({line.x,sign*.85f*line.width,line.chine});
            probe({line.x,sign*line.width,line.sheer});
        }
    }
    if(!count) return;
    Vector3 v{speed,sway,heaveRate},w{rollRate,-pitchRate,yaw};
    for(int pass=0;pass<6;++pass) for(size_t i=0;i<count;++i) {
        auto& hit=contacts[i];
        const auto r=hit.arm,n=hit.normal;
        const auto atPoint=[&]{return Vector3Add(v,Vector3CrossProduct(w,r));};
        const auto apply=[&](Vector3 impulse) {
            v=Vector3Add(v,Vector3Multiply(invM,impulse));
            w=Vector3Add(w,Vector3Multiply(invI,Vector3CrossProduct(r,impulse)));
        };
        const auto inverse=[&](Vector3 axis) {
            const auto arm=Vector3CrossProduct(r,axis);
            return Vector3DotProduct(axis,Vector3Multiply(invM,axis))+
                   Vector3DotProduct(arm,Vector3Multiply(invI,arm));
        };
        const float load=std::max(0.f,hit.load+(hit.target-Vector3DotProduct(atPoint(),n))/inverse(n));
        if(load==0 && hit.load==0) continue;
        apply(Vector3Scale(n,load-hit.load));
        hit.load=load;
        // Coulomb friction acts along the actual bed. Cap the accumulated
        // tangent impulse, not the force per iteration or the boat speed.
        const auto vel=atPoint();
        const auto slip=Vector3Subtract(vel,Vector3Scale(n,Vector3DotProduct(vel,n)));
        auto drag=hit.drag;
        if(Vector3LengthSqr(slip)>1.e-10f)
            drag=Vector3Subtract(drag,Vector3Scale(slip,1/inverse(Vector3Normalize(slip))));
        const float magnitude=Vector3Length(drag);
        if(magnitude>hit.friction*load) drag=Vector3Scale(drag,hit.friction*load/magnitude);
        apply(Vector3Subtract(drag,hit.drag));
        hit.drag=drag;
    }
    float support=0;
    for(size_t i=0;i<count;++i) support+=contacts[i].load*contacts[i].normal.z;
    aground=support>.01f*dt*hull.mass*9.81f;
    speed=v.x; sway=v.y; heaveRate=v.z;
    rollRate=w.x; pitchRate=-w.y; yaw=w.z;
}

void FishingBoat::stepHull(float dt, float paddle,const LaunchBed* bed) {
    auto& e=motor->engine;
    auto* screw=e.getDriveshaft()->getPropeller();
    const float fx=std::cos(heading),fy=std::sin(heading);
    // Keep the bow in the undamped region and leave more grid astern.
    water.follow(x-2*fx,y-2*fy);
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
    // Clip the wetted height to the remaining water column. The wave
    // field still exists on dry cells, but can't drive a beached launch.
    const auto immersion=[&](Vector2 p,float height,float z) {
        if(!bed) return height-z;
        const auto column=bed->at(p);
        if(column.coverage<.5f) return -1.f;
        return std::min(height-z,column.depth);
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
    const auto react=[&](Vector3 r,Vector3 push,float volume=0.f) {
        reactions.push_back({world(r),{-dt*(fx*push.x-fy*push.y),-dt*(fy*push.x+fx*push.y)},volume});
    };
    const auto apply=[&](Vector3 r,Vector3 push,bool reaction=true) {
        force=Vector3Add(force,push);
        moment=Vector3Add(moment,Vector3CrossProduct(r,push));
        if (reaction) react(r,push);
    };
    const auto cable=[&](const auto& line) {
        const auto f=line.worldForce;
        if(dot(f,f)==0) return;
        const auto p=line.eye;
        apply(Vector3Subtract(Vector3Transform({p.x,p.y,p.z},body),cg),
              {fx*f.x+fy*f.y,fx*f.y-fy*f.x,f.z},false);
    };
    if(tow) cable(*tow);
    for(const auto& line:lines) cable(line);
    // Couple the spring-mounted screw to the incoming water at the
    // hydrodynamic substep, not at the (much slower) render rate.
    const int steps=std::max(1,int(std::ceil(dt/.002f)));
    const float step=dt/steps;
    load={};
    for (int n=0;n<steps;++n) {
        const auto axis=Vector3Transform(Vector3Transform({-1,0,0},motorRotation()),body);
        const auto localHub=screwPosition();
        const auto hub=Vector3Subtract(Vector3Transform(localHub,body),cg);
        const auto hubXY=world(hub);
        const float h=immersion(hubXY,current(hubXY).z,z0+hub.z);
        const float discVertical=std::max(.01f,std::hypot(axis.x,axis.y));
        const float f=std::clamp(2*h/(propeller.diameter_m*discVertical),-1.f,1.f);
        load.wet=(std::acos(-f)+f*std::sqrt(1-f*f))/pi;
        const auto v=Vector3Add(velocity(hub),Vector3Transform(motor->hubVelocity,body));
        const Vector3 across=Vector3Normalize({-axis.y,axis.x,0});
        // Sample upstream of the propeller's own deposition stencil.
        // Scale the offset with disc size and the grid resolution.
        const float upstream=std::max(CanalWater::dx,2*propeller.diameter_m);
        const auto ahead=Vector3Add(hub,Vector3Scale(axis,upstream));
        inletSpeed=screw->sampleWaterDisc(h,discVertical,[&](float radius) {
            if(load.wet==0) return Vector3DotProduct(v,axis);
            float advance=0;
            for(float side:{-1.f,1.f}) {
                const auto p=world(Vector3Add(ahead,Vector3Scale(across,side*radius)));
                const auto flow=water.resolved(p.x,p.y);
                advance+=.5f*Vector3DotProduct(Vector3Subtract(v,
                    {fx*flow.u+fy*flow.v,fx*flow.v-fy*flow.u,0}),axis);
            }
            return advance;
        });
        // The shaft crosses the surface at a different point than the
        // blades. Integrate its own transverse slip against the local flow.
        const int spans=std::max(1,int(std::ceil(shaft/CanalWater::dx)));
        const float ds=shaft/spans;
        for(int i=0;i<spans;++i) {
            const float distance=(i+.5f)*ds;
            const auto r=Vector3Add(hub,Vector3Scale(axis,distance));
            const auto p=world(r);
            const auto w=water.resolved(p.x,p.y);
            const float wet=std::clamp(.5f+immersion(p,w.height,z0+r.z)/std::max(.026f,ds*std::abs(axis.z)),0.f,1.f);
            if(!wet) continue;
            const auto motion=Vector3Add(velocity(r),Vector3Scale(Vector3Transform(motor->hubVelocity,body),1-(i+.5f)/spans));
            const auto slip=Vector3Subtract(motion,{w.u*fx+w.v*fy,w.v*fx-w.u*fy,0});
            const auto cross=Vector3Subtract(slip,Vector3Scale(axis,Vector3DotProduct(slip,axis)));
            apply(r,Vector3Scale(cross,-.5f*rho*1.1f*.026f*ds*wet*Vector3Length(cross)/steps));
        }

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
        apply(hub,Vector3Scale(axis,thrust),false);
        // Distribute each ring's wet thrust and the resolved horizontal
        // component of the swirl couple rather than one point jet.
        screw->waterLoads([&](float radius,float axial,float tangential) {
            for(float side:{-1.f,1.f}) {
                const auto arm=Vector3Scale(across,side*radius);
                const auto swirl=Vector3Scale(Vector3CrossProduct(axis,across),side*tangential);
                react(Vector3Add(hub,arm),Vector3Scale(Vector3Add(Vector3Scale(axis,axial),swirl),.5f/steps));
            }
        });
    }
    rotor.propellerPitchOffset_rad=screw->getPitchOffset_rad();
    if (paddle && (!bed || bed->at(world({-1.6f,0,-z0})).coverage>=.5f))
        apply({-1.6f,0,-z0},{62*paddle*std::cos(steer),-62*paddle*std::sin(steer),0});

    // The swept volume is relative to the ambient through-flow, not
    // the hull's own wake (already represented by the CFD reactions).
    const auto drift=water.current();
    const Vector3 ambient{fx*drift.x+fy*drift.y,fx*drift.y-fy*drift.x,0};
    // Clip the rendered exterior triangles against the local free surface.
    // The projected area and mean depth give displaced volume; the lateral
    // projection replaces the old full-depth strips in the crossflow model.
    float addedSway=0, addedYaw=0, wetted=0;
    struct Vertex { Vector3 r; float depth; };
    const auto vertex=[&](Vector3 point) {
        const auto r=Vector3Subtract(Vector3Transform(point,body),cg);
        const auto p=world(r);
        return Vertex{r,immersion(p,water.resolved(p.x,p.y).height,z0+r.z)};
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
        // Hydrostatic pressure is normal to the skin, including on the
        // transom. Static buoyancy is NOT a horizontal momentum source.
        apply(r,Vector3Scale(area,-rho*g*depth),false);
        const auto p=world(centre);
        const auto w=water.resolved(p.x,p.y);
        const auto motion=velocity(centre);
        const auto rel=Vector3Subtract(motion,{w.u*fx+w.v*fy,w.v*fx-w.u*fy,0});
        const auto normal=Vector3Normalize(area);
        const float vn=Vector3DotProduct(rel,normal);
        const auto tangent=Vector3Subtract(rel,Vector3Scale(normal,vn));
        // Local form pressure on the leading surface, skin friction and
        // crossflow lift of the submerged section at oblique incidence.
        auto dynamic=Vector3Scale(area,-.5f*rho*vn*std::abs(vn)*(vn>0?.85f:.16f));
        dynamic=Vector3Add(dynamic,Vector3Scale(tangent,-.5f*rho*.005f*
                                 Vector3Length(area)*Vector3Length(tangent)));
        const float sideArea=.5f*std::abs(area.y);
        const float planArea=std::abs(area.z);
        dynamic.y-=.5f*rho*sideArea*rel.y*(1.1f*std::abs(rel.y)+.95f*std::abs(rel.x));
        dynamic.z-=rho*planArea*std::min(1.f,depth/.06f)*rel.z*.82f;
        apply(centre,dynamic,false);
        react(centre,dynamic,dt*Vector3DotProduct(area,Vector3Subtract(motion,ambient)));
        const float entrained=pi*rho*depth*sideArea;
        addedSway+=entrained;
        addedYaw+=entrained*centre.x*centre.x;
        wetted+=planArea;
    };
    // Close the pressure envelope at the sheer. Normally dry, this models
    // trapped air when capsized. Without it an inverted hull has only
    // downward pressure on its bottom and accelerates deeper indefinitely.
    // Subdivide once so long panels cannot skip whole water cells.
    static const auto elements=[] {
        std::vector<LaunchHull::Panel> result;
        const auto split=[&](auto& self,LaunchHull::Panel p)->void {
            if(std::max({Vector3DistanceSqr(p.a,p.b),Vector3DistanceSqr(p.b,p.c),
                         Vector3DistanceSqr(p.c,p.a)})<.45f*.45f) {
                result.push_back(p);
                return;
            }
            const auto ab=Vector3Lerp(p.a,p.b,.5f),bc=Vector3Lerp(p.b,p.c,.5f),ca=Vector3Lerp(p.c,p.a,.5f);
            self(self,{p.a,ab,ca,p.finish});
            self(self,{ab,p.b,bc,p.finish});
            self(self,{ca,bc,p.c,p.finish});
            self(self,{ab,bc,ca,p.finish});
        };
        for(const auto& p:LaunchHull::panels()) if(p.exterior()) split(split,p);
        for(size_t i=1;i<std::size(LaunchHull::lines);++i) {
            const auto a=LaunchHull::lines[i-1],b=LaunchHull::lines[i];
            const Vector3 portA{a.x,a.width,a.sheer},portB{b.x,b.width,b.sheer};
            const Vector3 starA{a.x,-a.width,a.sheer},starB{b.x,-b.width,b.sheer};
            split(split,{starA,starB,portB,LaunchHull::Finish::cover});
            split(split,{starA,portB,portA,LaunchHull::Finish::cover});
        }
        return result;
    }();
    bool wetRail=false;
    for (const auto& panel : elements) {
        // The virtual cover is last. Skip its probes at normal trim.
        if(panel.finish==LaunchHull::Finish::cover && !wetRail) break;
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
        if(n && panel.finish==LaunchHull::Finish::rail) wetRail=true;
        for (int i=2;i<n;++i) loadPanel(wet[0],wet[i-1],wet[i]);
    }

    for (const auto& [p,impulseXY,volume] : reactions) {
        water.impulse(p.x,p.y,impulseXY.x,impulseXY.y);
        if(volume!=0) water.displace(p.x,p.y,volume);
    }

    // Rigid body in surge/sway/heave and roll/pitch/yaw. Rotate the velocity
    // into the new heading instead of snapping its direction to the keel.
    const float mass=hull.mass;
    const float addedHeave=.12f*rho*wetted;
    const Vector3 invM{1/(mass*1.05f),1/(mass+addedSway),1/(mass+addedHeave)};
    const Vector3 invI{1/(hull.rollInertia+.12f*addedHeave),1/(hull.pitchInertia+1.25f*addedHeave),
                       1/(hull.yawInertia+addedYaw)};
    heaveRate+=dt*force.z*invM.z;
    rollRate+=dt*moment.x*invI.x;
    pitchRate-=dt*moment.y*invI.y;
    yaw+=dt*moment.z*invI.z;
    speed+=dt*force.x*invM.x;
    sway+=dt*force.y*invM.y;
    aground=false;
    if(bed) groundContact(dt,*bed,invM,invI);
    heave+=dt*heaveRate;
    const float turn=vehicle_rotation::advance(dt,heading,roll,pitch,rollRate,pitchRate,yaw);
    const float cs=std::cos(turn), sn=std::sin(turn);
    const auto newCg=Vector3Transform(hull.cg,attitude());
    const float du=speed*dt+cg.x-cs*newCg.x+sn*newCg.y;
    const float dv=sway*dt+cg.y-sn*newCg.x-cs*newCg.y;
    // Carry sub-ULP travel forward rather than losing slow motion far
    // from the origin at high frame rates.
    const float dx=fx*du-fy*dv+travelRemainder.x,dy=fy*du+fx*dv+travelRemainder.y;
    const float nextX=x+dx,nextY=y+dy;
    travelRemainder={dx-(nextX-x),dy-(nextY-y)};
    // The renderer adds the terrain datum at the new location. Account
    // for the climb only once: the normal impulse already lifted the CG.
    if(bed && aground) heave+=bed->at({x,y}).surface-bed->at({nextX,nextY}).surface;
    x=nextX;
    y=nextY;
    const float forward=speed*cs+sway*sn;
    sway=sway*cs-speed*sn;
    speed=forward;
}
}
