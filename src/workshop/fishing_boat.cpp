#include "workshop/fishing_boat.hpp"
#include "mechanics/vehicle_rotation.hpp"
#include "editor/engine_document.hpp"
#include "engine/mounted_drive.hpp"
#include "audio/vehicle_exhaust.hpp"
#include <numbers>

namespace SimulatorSandbox {

namespace workshop {
namespace {
constexpr float pi = std::numbers::pi_v<float>;
}
struct FishingBoat::Motor {
    CombustionEngine<float> engine;
    const float overspeed;
    const std::array<std::size_t,2> tailpipes;
    const std::size_t pipe;
    const double cycleRevolutions;
    vehicle_mass::Parts drive;
    Vector3 hubVelocity{}; // relative to the transom, from the elastic mounts
    explicit Motor(engine_document::Document& d)
        : engine(cycle::MountedDrive<float>::assemble(d)), overspeed(d.ranges.overspeedWarning_rpm),
          tailpipes(d.tailpipes),pipe(d.exhaustPipes[0]),cycleRevolutions(d.ignition.cycle_rad/(2*pi)) {
        engine.setFuelPumpEnabled(true); // crank-driven diaphragm pump
        engine.getDriveshaft()->setPusher(true);
    }
};
FishingBoat::FishingBoat() = default;
FishingBoat::FishingBoat(FishingBoat&&) noexcept = default;
FishingBoat& FishingBoat::operator=(FishingBoat&&) noexcept = default;
FishingBoat::~FishingBoat() = default;

bool FishingBoat::predictiveInstalled() const {
    return motor && motor->engine.predictiveInstalled();
}

void FishingBoat::install(const std::filesystem::path& file) {
    install(engine_document::load<float>(file));
}

void FishingBoat::install(const engine_document::Document& document) {
    auto d = document;
    if (d.electrical || d.inertiaStarter || d.propeller.bladeType != BladeType::marine)
        throw std::invalid_argument("Launch requires a marine propeller and independent ignition");
    if (!d.starter) d.starter = StarterMotorParameters<float>{};
    if (d.starter->pullDuration_s <= 0) d.starter->pullDuration_s = .38f;
    // The predictive scavenging model needs a little more bypass air to
    // sustain a wet idle. Respect a wider stop on a refitted carburettor.
    d.carburettor.idleThrottleOpening=std::max(.004f,d.carburettor.idleThrottleOpening);
    auto candidate = std::make_unique<Motor>(d);
    if (!candidate->engine.predictiveInstalled()) throw std::invalid_argument("Incomplete launch assembly");
    auto scene = candidate->engine.getSceneState(d.exhaustPipes,d.tailpipes);
    if (!scene.layout || !candidate->engine.getDriveshaft()->getPropeller())
        throw std::invalid_argument("Missing output shaft or propeller");
    rotor = std::move(scene);
    motor = std::move(candidate);
    audioFeed.reset();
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
    rowing={};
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
    if(audioFeed && motor) motor->engine.stopPressureRecording();
    audioFeed.reset();
    rowing={};
    aground=onLand=false;
    splashes={};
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
    if(bed) {
        const auto center=bed->at({x,y});
        onLand=center.coverage<.5f || center.depth<=0;
    }
    dt = std::min(dt,.1f);
    auto& e = motor->engine;
    if(k.lamp) lantern=!lantern;
    if (k.pull && pull <= 0 && rpm < 600) {
        ignition = true;
        pull = pullDuration;
        e.setStarterEngaged(true);
    }
    if (k.kill) { ignition = false; pull = 0; e.cancelStarterPull(); }
    if(ignition && !audioFeed) {
        audioFeed=std::make_shared<vehicle_audio::Feed>(motor->cycleRevolutions);
        e.startExhaustRecording({motor->pipe},{motor->tailpipes[0],motor->tailpipes[1]},
            vehicle_audio::Feed::period,vehicle_audio::Feed::capacity);
    } else if(!ignition && audioFeed) {
        e.stopPressureRecording();
        audioFeed.reset();
    }
    throttle = std::clamp(throttle + dt*k.throttle*.55f,0.f,1.f);
    steer += (k.steer*.45f-steer)*(1-std::exp(-dt*3.2f));
    tilt = std::clamp(tilt+dt*k.trim*.42f,-.08f,.48f);
    // The carburettor already supplies its XML idle stop at zero.
    e.setThrottle(throttle);
    weigh(); // steering and trim move the entire long-tail assembly
    while (dt>0) {
        const float step=std::min(dt,bed && (aground || onLand || tow) ? .008f : .02f);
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
    if(audioFeed) audioFeed->collect(e);
    weigh(); // publish fuel burn and the final elastic mount pose
}

// Convex pieces in boat metres, independent of render LOD. The bed tests
// the actual vertices; planar obstacles use their tilted projected bounds.
namespace {
using Piece=std::array<Vector3,8>;
Piece boxCorners(Vector3 p,Vector3 half) {
    Piece result;
    for(int i=0;i<8;++i)
        result[i]=Vector3Add(p,{i&1 ? half.x : -half.x,i&2 ? half.y : -half.y,i&4 ? half.z : -half.z});
    return result;
}

const auto& launchStructure() {
    static const auto parts=[] {
        std::vector<Piece> result;
        const auto box=[&](Vector3 p,Vector3 half){result.push_back(boxCorners(p,half));};
        // Half sections preserve the V bottom, the stem and the flared
        // gunwales even when the boat is lying on its beam ends.
        for(float side:{-1.f,1.f}) {
            const auto pin=Rowing::lock(side);
            box({pin.x,pin.y,pin.z-.023f},{.048f,.031f,.07f});
            for(size_t i=1;i<std::size(LaunchHull::lines);++i) {
                const auto a=LaunchHull::section(LaunchHull::lines[i-1],side);
                const auto b=LaunchHull::section(LaunchHull::lines[i],side);
                result.push_back({a[0],a[1],a[6],a[7],b[0],b[1],b[6],b[7]});
                if(i==1 || i>LaunchHull::fore)
                    result.push_back({a[7],{a[7].x,0,a[7].z},a[6],a[1],b[7],{b[7].x,0,b[7].z},b[6],b[1]});
                else result.push_back({a[7],a[8],a[9],a[1],b[7],b[8],b[9],b[1]});
            }
            for(float x:LaunchHull::posts) {
                const float y=LaunchHull::postY(x,side);
                const float start=x>1 ? .455f : LaunchHull::floor,end=1.87f-.215f*std::abs(y);
                box({x,y,(start+end)*.5f},{.029f,.029f,(end-start)*.5f});
            }
            // Pitched canvas, rafters and the hanging valance.
            auto roof=boxCorners({.70f,.40f*side,1.88f},{.76f,.40f,.02f});
            for(auto& p:roof) p.z-=.2125f*std::abs(p.y);
            result.push_back(roof);
            box({.70f,.80f*side,1.67f},{.76f,.009f,.065f});
            for(float x:{-.93f,.58f}) {
                const auto rail=LaunchHull::station(x);
                const float y=side*(rail.width+.08f);
                box({x,y,.25f},{.102f,.102f,.102f});
                box({x,y-side*.05f,.5f*(rail.sheer+.325f)},{.055f,.065f,.5f*(rail.sheer-.325f)});
            }
        }
        for(float x:LaunchHull::seats) {
            const float reach=LaunchHull::seatHalfWidth(x);
            box({x,0,.42f},{.145f,reach,.035f});
            for(float side:{-1.f,1.f}) box({x,side*.78f*reach,.27f},{.11f,.031f,.12f});
        }
        box({.65f,.12f,.365f},{.37f,.39f,.215f}); // chest and lid
        box({1.65f,0,1.33f},{.028f,.028f,1.19f});
        box({1.65f,0,2.51f},{.055f,.055f,.055f});
        box({.12f,0,1.525f},{.092f,.092f,.095f});
        box({.12f,0,1.74f},{.009f,.009f,.13f});
        for(auto eye:BoatRig::eyes)
            box({eye.x,eye.y,eye.z-.078f},{.089f,.031f,.102f});
        box({-1.96f,.44f,.53f},{.18f,.255f,.044f});
        box({-2.f,.47f,.67f},{.17f,.24f,.105f}); // transom winch
        box({-2.03f,0,.51f},{.07f,.13f,.065f});
        return result;
    }();
    return parts;
}

void visitLaunchParts(const FishingBoat& b,auto visit) {
    const auto body=b.attitude();
    const auto emit=[&](Piece piece,Matrix rotation,Vector3 translation={}) {
        for(auto& p:piece) p=Vector3Add(translation,Vector3Transform(p,rotation));
        visit(piece);
    };
    for(const auto& part:launchStructure()) emit(part,body);
    if(b.rowing.visible) for(float side:{-1.f,1.f}) {
        const auto oar=b.rowing.pose(side,b.steer);
        const auto section=[&](float a,float c,float width,float depth) {
            Piece p;
            for(int i=0;i<8;++i)
                p[i]=oar.point(i&1 ? a : c,i&2 ? width : -width,i&4 ? depth : -depth);
            emit(p,body);
        };
        section(Rowing::grip,0,.027f,.027f);
        section(0,Rowing::shoulder,.027f,.027f);
        section(Rowing::shoulder,Rowing::tip,.092f,.018f);
    }
    const auto span=[&](Vector3 a,Vector3 c,float radius) {
        const auto delta=Vector3Scale(Vector3Subtract(c,a),.5f);
        emit(boxCorners(Vector3Lerp(a,c,.5f),{std::abs(delta.x)+radius,std::abs(delta.y)+radius,
                                              std::abs(delta.z)+radius}),body);
    };
    if(b.rod) {
        for(int i=1;i<=12;++i)
            span(b.rod->point((i-1)/12.f),b.rod->point(i/12.f),.021f-.014f*i/12);
        emit(boxCorners(b.rod->reel(),{.068f,.068f,.068f}),body);
    }
    const float flutter=.10f*std::sin(b.time*5);
    emit(boxCorners({1.325f,.5f*flutter,2.285f},{.325f,.5f*std::abs(flutter)+.004f,.165f}),body);
    const auto swivel=MatrixMultiply(b.motorRotation(),body);
    const auto pivot=Vector3Transform(b.motorPosition(),body);
    const auto motor=[&](Vector3 p,Vector3 half){emit(boxCorners(p,half),swivel,pivot);};
    motor({0,0,.065f},{.14f,.145f,.155f}); // casting, recoil starter and carburettor
    constexpr auto tank=LaunchHull::tank;
    motor({tank.centre.x,tank.centre.y,tank.centre.z},{tank.size.x*.5f,tank.size.y*.5f,.07f});
    motor({-.38f,-.175f,.045f},{.446f,.076f,.026f}); // tiller and grip
    size_t outlet=0;
    for(const auto& route:b.layout->pipes) if(route.exterior) {
        for(size_t i=1;i<route.path_m.size();++i) {
            const auto& a=route.path_m[i-1];
            const auto& c=route.path_m[i];
            const float r=.5f*std::max(route.diameterAt_m(i-1),route.diameterAt_m(i));
            motor({.5f*(a[0]+c[0]),.5f*(a[1]+c[1]),.5f*(a[2]+c[2])},
                  {.5f*std::abs(a[0]-c[0])+r,.5f*std::abs(a[1]-c[1])+r,.5f*std::abs(a[2]-c[2])+r});
        }
        if(route.outlet && route.path_m.size()>1) {
            const auto stub=[&](size_t k) {
                const auto& p=route.path_m[k];
                return Vector3Add(b.motorPosition(),Vector3Transform({p[0],p[1],p[2]},b.motorRotation()));
            };
            const size_t last=route.path_m.size()-1;
            const auto tip=stub(last),rim=LaunchHull::exhaustRim(outlet++);
            const auto bend=Vector3Add(tip,Vector3Scale(Vector3Normalize(Vector3Subtract(tip,stub(last-1))),.06f));
            const float r=std::max(.014f,.5f*route.diameterAt_m(last));
            const Vector3 low{bend.x,bend.y,rim.z},socket{-1.67f,rim.y,rim.z};
            span(tip,bend,r);
            span(bend,low,r);
            span(low,socket,r);
            span(socket,rim,r);
        }
    }
    const int spans=std::max(1,int(std::ceil(b.shaft/.35f)));
    const float half=b.shaft/(2*spans);
    for(int i=0;i<spans;++i) motor({(2*i+1)*half,0,0},{half,.022f,.022f});
    const float radius=.5f*b.propeller.diameter_m;
    motor({b.shaft,0,0},{.035f,radius,radius});
}
}

// Project once per sweep in heading-aligned metres. Both moving launches
// and vehicles approaching a stationary boat use the same colliders.
std::vector<planar_contact::Barrier> FishingBoat::colliders() const {
    std::vector<planar_contact::Barrier> result;
    if(!layout) return result;
    result.reserve(launchStructure().size()+32);
    visitLaunchParts(*this,[&](const Piece& part) {
        auto lo=part.front(),hi=lo;
        for(auto p:part) { lo=Vector3Min(lo,p); hi=Vector3Max(hi,p); }
        const auto centre=Vector3Scale(Vector3Add(lo,hi),.5f);
        const auto half=Vector3Scale(Vector3Subtract(hi,lo),.5f);
        result.push_back({centre.x,centre.y,centre.z,1,0,half.x,half.y,half.z,0});
    });
    return result;
}

void FishingBoat::groundContact(float dt,const LaunchBed& bed,Vector3 invM,Vector3 invI) {
    // Work about the loaded CG in the same heading frame as stepHull.
    // Multiple simultaneous keel/chine contacts share the weight instead
    // of each applying a full spring force when a tile changes elevation.
    contacts.clear();
    float penetration=0;
    const auto body=attitude();
    const auto cg=Vector3Transform(hull.cg,body);
    const float top=bed.at({x,y}).surface+heave+hull.cg.z;
    const float c=std::cos(heading),s=std::sin(heading);
    const auto probe=[&](Vector3 p) {
        const auto r=Vector3Subtract(p,cg);
        const auto column=bed.at({x+c*p.x-s*p.y,y+s*p.x+c*p.y});
        const float gap=top+r.z-column.floor();
        if(gap>.15f) return;
        const auto g=column.gradient;
        const auto n=Vector3Normalize({-c*g.x-s*g.y,s*g.x-c*g.y,1});
        // Correct overlap separately from the contact velocity. A positive
        // restitution target here repeatedly spun the hull when a winch
        // pulled a chine through uneven ground on short final substeps.
        penetration=std::max(penetration,-gap);
        const float target=-std::max(0.f,gap)*n.z/dt;
        const float mu=std::lerp(.42f,.18f,std::clamp(column.depth/.18f,0.f,1.f));
        contacts.push_back({r,n,target,mu});
    };
    visitLaunchParts(*this,[&](const Piece& part) {
        for(auto p:part) probe(p);
    });
    if(contacts.empty()) return;
    heave+=std::min(.45f*dt,.2f*penetration);
    Vector3 v{speed,sway,heaveRate},w{rollRate,-pitchRate,yaw};
    for(int pass=0;pass<6;++pass) for(auto& hit:contacts) {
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
    for(const auto& hit:contacts) support+=hit.load*hit.normal.z;
    // A sliding keel has a finite contact patch, not a frictionless
    // bearing about X. Bound rolling resistance by the normal impulse
    // times a 55 mm pressure offset; never reverse spin or right a wreck.
    const float resistance=.055f*support;
    w.x-=std::clamp(w.x,-resistance*invI.x,resistance*invI.x);
    w.y-=std::clamp(w.y,-resistance*invI.y,resistance*invI.y);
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
    const float datum=bed ? bed->at({x,y}).surface : 0.f;
    const auto immersion=[&](Vector2 p,float height,float z) {
        if(!bed) return height-z;
        const auto column=bed->at(p);
        if(column.coverage<.5f || column.depth<=0) return -1.f;
        return std::min(height+(column.surface-datum)-z,column.depth);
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
        if(load.wet>0 && load.wet<1) {
            // Only a surface-piercing disc flings a rooster tail.
            const float tipSpeed=.5f*propeller.diameter_m*std::abs(omega);
            const float jet=std::min(5.f,.19f*tipSpeed);
            splashes.eject(step,{hubXY.x,hubXY.y,z0+hub.z+h},
                           {-jet*(fx*axis.x-fy*axis.y),-jet*(fy*axis.x+fx*axis.y)},
                           .28f*tipSpeed,4*load.wet*(1-load.wet)*propeller.diameter_m);
        }
        if (pull>0) {
            pull=std::max(0.f,pull-step);
            if (pull==0) e.setStarterEngaged(false);
        }
        if (ignition || std::abs(rpm)>5 || (load.wet>0 && std::abs(inletSpeed)>.05f)) {
            for (std::size_t m=0;m<e.getMagnetoCount();++m)
                e.setMagnetoEnabled(m, ignition && (motor->overspeed<=0 || rpm<motor->overspeed));
            const int count = int(std::ceil(step/.00008f));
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
    // Load the actual moving blades, not a constant thrust at the stern.
    // A shorter inside stroke steers the boat. Reversing time on the same
    // path reverses the drive without teleporting the sculls between ends.
    const auto previous=rowing;
    if(!aboard || (bed && !bed->nearWater)) paddle=0;
    rowing.advance(dt,paddle);
    if(previous.visible && rowing.visible) for(float side:{-1.f,1.f}) {
        const auto oar=rowing.pose(side,steer);
        constexpr float centre=.5f*(Rowing::shoulder+Rowing::tip);
        const auto blade=oar.point(centre);
        const auto r=Vector3Subtract(Vector3Transform(blade,body),cg);
        const auto p=world(r);
        const auto w=current(p);
        const float h=immersion(p,w.z,z0+r.z);
        const float wet=std::clamp(.5f+h/.32f,0.f,1.f);
        if(!wet) continue;
        const auto change=Vector3Subtract(blade,previous.pose(side,steer).point(centre));
        const auto motion=Vector3Add(velocity(r),Vector3Transform(Vector3Scale(change,1/dt),body));
        const auto rel=Vector3Subtract(motion,{w.x,w.y,0});
        if(paddle && rowing.phase<=Rowing::drive) {
            const auto normal=Vector3Transform(oar.normal,body);
            const float slip=Vector3DotProduct(rel,normal);
            // 0.085 m² spoon, bounded by the rower's pull at the grip.
            const float pull=std::clamp(-.5f*rho*1.3f*.085f*slip*std::abs(slip),-110.f,110.f);
            apply(r,Vector3Scale(normal,wet*pull*(1-1.45f*std::max(0.f,side*steer))));
        }
        if(wet<1) splashes.eject(dt,{p.x,p.y,w.z},
            {.3f*(fx*rel.x-fy*rel.y),.3f*(fy*rel.x+fx*rel.y)},std::abs(rel.z),.16f);
    }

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
        if(n>=3 && panel.exterior()) {
            // Intersections with the waterplane are the two zero-depth
            // vertices of a clipped triangle. Integrate along that edge so
            // subdividing the bow plating doesn't multiply the spray.
            Vector3 edge[2];
            int hits=0;
            for(int i=0;i<n && hits<2;++i) if(wet[i].depth==0) edge[hits++]=wet[i].r;
            if(hits==2) {
                const auto r=Vector3Lerp(edge[0],edge[1],.5f);
                const auto p=world(r);
                const auto w=water.resolved(p.x,p.y);
                const auto rel=Vector3Subtract(velocity(r),{fx*w.u+fy*w.v,fx*w.v-fy*w.u,0});
                const auto normal=Vector3Normalize(Vector3CrossProduct(
                    Vector3Subtract(points[1].r,points[0].r),Vector3Subtract(points[2].r,points[0].r)));
                const float entry=Vector3DotProduct(normal,rel);
                if(entry>0 && (!bed || (bed->at(p).coverage>=.5f && bed->at(p).depth>0))) {
                    const float impact=1.6f*entry+.85f*std::max(0.f,-rel.z);
                    const float u=.34f*rel.x+entry*normal.x,v=.34f*rel.y+entry*normal.y;
                    splashes.eject(dt,{p.x,p.y,w.height},{fx*u-fy*v,fy*u+fx*v},
                                   impact,Vector3Distance(edge[0],edge[1]));
                }
            }
        }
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
    if(bed) heave+=bed->at({x,y}).surface-bed->at({nextX,nextY}).surface;
    x=nextX;
    y=nextY;
    const float forward=speed*cs+sway*sn;
    sway=sway*cs-speed*sn;
    speed=forward;
}
}

} // namespace SimulatorSandbox
