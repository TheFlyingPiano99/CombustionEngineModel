#pragma once
#include "car/car_body.hpp"
#include "car/crane.hpp"
#include "car/trailer.hpp"
#include "car/catalogue.hpp"
#include "mechanics/vehicle_rotation.hpp"
#include "car/manual_gear.hpp"
#include "mechanics/planar_contact.hpp"
#include "suspension/drive_connection.hpp"
#include "suspension/road_contact.hpp"
#include "engine/combustion_engine.hpp"
#include "workshop/canal_water.hpp"
#include "workshop/water_splash.hpp"
#include <filesystem>
#include <functional>
#include <memory>
#include <span>

namespace SimulatorSandbox {

namespace cycle { class PredictiveDrive; }
namespace engine_document { template<class T> struct BasicDocument; }
namespace vehicle_audio { class Feed; }
class Car {
public:
    using Ground = Mud::Ground;
    using Surface = std::function<Ground(float,float)>;
    using Barrier = planar_contact::Barrier;
    // Panel probes need only the free surface. Reserve bed soundings,
    // pavement and obstacle queries for the four tire contacts.
    struct WaterEnvironment {
        const workshop::CanalWater& ambient;
        float datumX;
        std::function<float(float,float)> coverage;
        std::function<float(float,float)> elevation;
        std::function<Vector2(float,float)> current{};
    };
    struct Controls {
        float throttle=0, steer=0, brake=0;
        int shift=0;
        bool start=false, stop=false, clutch=false, range=false, lamp=false, park=false, refuel=false;
        bool toggleAssist=false;
        Crane::Axes crane{};
        int winch=0; // +1 haul, -1 pay out
    };
    static constexpr float homeX=-17, homeY=0, wheelbase=3.36f;
    static constexpr auto stockDrawing="om352.xml";
    static constexpr float engineX=1.56f, engineZ=.96f;
    static constexpr float pipeEnd=-3.14f;
    static constexpr float longitudinal(int a) { return (a?-.5f:.5f)*wheelbase; }
    static constexpr float lateral(int i) { return (i?-.5f:.5f)*Axle::trackWidth_m; }
    using Vec3=linearalgebra::Vec3;
    garage::Livery livery;
    const garage::Specification& spec() const { return livery.spec(); }
    bool hasWinch() const { return livery.commercial(); }
    float axleX(int axle) const { return (axle ? -.5f : .5f)*spec().wheelbase; }
    float motorX() const { return hasWinch() ? engineX : .37f*spec().wheelbase; }
    float motorZ() const { return hasWinch() ? engineZ : spec().radius+.16f; }
    float exhaustX() const { return hasWinch() ? pipeEnd : spec().centre-.5f*spec().length; }
    float rideRadius() const { return hasWinch() ? Tire::loadedRadius_m : spec().radius-.018f; }
    bool hasBed() const { return hasWinch() && livery.mount==garage::Mount::timber; }
    bool hasCrane() const { return hasWinch() && livery.mount==garage::Mount::crane; }
    bool hasPintle() const { return livery.model==garage::Model::truck; }
    void fit(garage::Mount mount);
    Crane crane;
    delivery::Id trailer=0;
    Vec3 hitchForce{};
    Winch winch;
    std::optional<float> parkedClearance; // preserve an overturned pose across terrain rebases
    std::optional<Winch::Tow> incoming;
    struct Tow {
        Winch::End end{};
        Vec3 impulse{};
        float elapsed=0;
    };
    Winch::End anchor(Vec3 point) const;
    void disconnectWinch();
    CarBody body;
    planar_contact::VegetationImpact vegetationImpact;
    ManualGear gearbox;
    bool clutchAssist=true;
    DriveConnection drive;
    std::array<Axle,2> axles;
    linearalgebra::Mat3 tilt() const {
        return linearalgebra::Mat3::from(vehicle_rotation::tilt(body.roll,body.pitch));
    }
    Vec3 localHub(int a,int i) const {
        return {axleX(a),axles[a].lateral(i),axles[a].wheels[i].hubZ};
    }
    Vec3 hubPosition(int a,int i) const {
        const auto rotation=linearalgebra::rotateZ(heading)*vehicle_rotation::tilt(body.roll,body.pitch);
        return Vec3{x,y,body.z}+rotation*localHub(a,i);
    }
    // Velocity relative to the moving whole-vehicle CG in heading axes.
    Vec3 hubVelocity(const linearalgebra::Mat3& pose,Vec3 arm,int a,int i) const {
        const float lateralSpeed=body.gear[a].spanRate;
        const Vec3 relative{0,i?-lateralSpeed:lateralSpeed,axles[a].wheels[i].hubRate};
        return Vec3{speed,sway,body.vz}+cross(Vec3{body.rollRate,-body.pitchRate,yaw},arm)
               +pose*(relative-body.cgRate);
    }
    // Last terrain probes and wave-resolved depth above the bottom of
    // each tire, in front-left, front-right, rear-left, rear-right order.
    std::array<Ground,4> contacts{};
    std::array<float,4> immersion_m{};
    workshop::SplashEmitter splashes;
    Mud soil;
    std::unique_ptr<workshop::CanalWater> water;
    float displaced_m3=0, intakeDepth=0;
    bool drowned=false;
    static constexpr float intakeZ=engineZ+.39f;
    float x=homeX,y=homeY,heading=3.14159265f,speed=0,sway=0,yaw=0;
    float throttle=0,rpm=0,fuel=0,volts=0,battery=0,amps=0,oil=0,coolant=0;
    enum class Lamp { head, tail, stop, reverse };
    struct Bulb {
        Lamp kind;
        float watts;
        std::array<float,3> lens; // centre of the outward face in chassis metres
        std::size_t device=0;
        float current_A=0, light=0;
    };
    static constexpr std::array<Bulb,8> stockLamps{{
        {Lamp::head,42,{2.406f,.797f,1.20f},0,0,0}, {Lamp::head,42,{2.406f,-.797f,1.20f},0,0,0},
        {Lamp::tail,5,{-3.17f,.99f,.956f},0,0,0}, {Lamp::tail,5,{-3.17f,-.99f,.956f},0,0,0},
        {Lamp::stop,18,{-3.17f,.847f,.956f},0,0,0}, {Lamp::stop,18,{-3.17f,-.847f,.956f},0,0,0},
        {Lamp::reverse,21,{-3.17f,.704f,.956f},0,0,0}, {Lamp::reverse,21,{-3.17f,-.704f,.956f},0,0,0}
    }};
    std::array<Bulb,8> bulbs=stockLamps;
    float time=0,exhaust=0;
    std::array<float,2> tailpipeFlow{}; // smoothed outward kg/s, per bank
    std::shared_ptr<vehicle_audio::Feed> audioFeed;
    bool diesel=false;
    bool driving=false,ignition=false,parking=true,lights=false,braking=false,blocked=false;
    EngineBlockPose<float> mount{};
    struct DeleteDrive { void operator()(cycle::PredictiveDrive*) const; };
    std::unique_ptr<cycle::PredictiveDrive,DeleteDrive> engine;
    std::shared_ptr<const EngineLayout<float>> motorLayout;
    bool measureEngine=false;
    double engineBusy_s=0;
    std::uint64_t engineSteps=0;
    float pendingStepTime_s() const { return remainder; }
    std::array<std::array<float,3>,2> collectors{};
    bool nearBay() const { return std::hypot(x-homeX,y-homeY)<9 && std::hypot(speed,sway)<.6f; }
    enum class Timing { interactive, fixed };
    void install(const std::filesystem::path& file,garage::Livery finish={},Timing timing=Timing::interactive);
    void install(engine_document::BasicDocument<float> drawing,garage::Livery finish={},Timing timing=Timing::interactive);
    const cycle::PredictiveDrive* roadDrive() const { return engine.get(); }
    void prioritizeDriving();
    void configureChassis(garage::Livery finish);
    void settle(float height);
    void translateGround(float dz);
    void board();
    // Driver state is independent of rigid-body motion.
    bool coasting=false;
    void leave();
    void parkInPlace();
    void park();
    bool resolveTruck(Car& other);
    bool resolveBarriers(std::span<const Barrier> barriers);
    void advance(float dt,Controls keys,const Surface& surface,Atmosphere air={},
                 const WaterEnvironment* environment=nullptr,std::span<const Barrier> barriers={},
                 bool fineContact=false,Tow* tow=nullptr,Flatbed* flatbed=nullptr);
private:
    void clutchLocked(bool locked);
    struct WaterLoad {
        float forward=0,left=0,up=0,roll=0,pitch=0,yaw=0;
        std::array<float,4> hubLift{},torque{};
    } hydro;
    float wetTime=0,flooding=0;
    void waterForces(float dt,const std::array<Ground,4>& ground,const Surface& surface,
                     const WaterEnvironment* environment);
    void switchLamps(bool brakePedal);
    struct Chassis {
        static constexpr float base=.45f,roof=2.44f;
        planar_contact::Footprint footprint;
        float side,bottom,top;
    };
    Chassis chassisBounds(const linearalgebra::Mat3& pose) const;
    Vector2 travelRemainder{};
public:
    // Contact probes for bumper, hood, steps, tray, cab shoulders and roof.
    // Sample only while tipping; ordinary driving keeps four terrain queries.
    static constexpr Vec3 shell[]={
        {2.76f,.79f,.54f},{2.48f,.64f,1.52f},{.98f,1.09f,.65f},
        {-.50f,1.09f,.65f},{-3.16f,1.09f,.72f},{-3.07f,1.12f,1.78f},
        {-.46f,1.12f,1.78f},{1.17f,.91f,2.28f},{-.42f,.93f,2.29f},
        { .85f,.65f,2.44f},{-.24f,.65f,2.44f}
    };
private:
    // Sampled tangent planes in world axes, relative to the frame's XY
    // origin so the contacts remain accurate far from the workshop.
    Vec3 shellProbe(size_t index) const {
        auto p=shell[index];
        if(!hasWinch()) {
            p.x=spec().centre+(p.x+.21f)*spec().length/5.94f;
            p.y*=spec().width/2.24f;
            p.z*=spec().height/2.44f;
        }
        return p;
    }
    struct ShellPlane { Vec3 normal; float level; };
    std::array<ShellPlane,2*std::size(shell)> shellGround{};
    Vector2 shellOrigin{};
    bool probingShell=false;
    struct ContactFrame { RoadContact road; Vector2 ledge; };
    ContactFrame prepareContacts(const Surface& surface,const WaterEnvironment* environment);
    void step(float dt,Controls keys,ContactFrame& frame,Vec3 eye,Vec3 pull);
    float remainder=0,quietSeconds=0;
};

} // namespace SimulatorSandbox
