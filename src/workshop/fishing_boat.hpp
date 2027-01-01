#pragma once
#include "engine/scene_state.hpp"
#include "workshop/canal_water.hpp"
#include "workshop/water_splash.hpp"
#include "workshop/launch_hull.hpp"
#include "workshop/rowing.hpp"
#include "mechanics/planar_contact.hpp"
#include "workshop/launch_bed.hpp"
#include "workshop/boat_rig.hpp"
#include "workshop/fishing_game.hpp"
#include <filesystem>
#include <memory>
#include <vector>
#include "mechanics/propeller.hpp"

namespace SimulatorSandbox {

namespace engine_document { template<class T> struct BasicDocument; }
namespace vehicle_audio { class Feed; }

namespace workshop {
// Horizontal metres from the slipway datum; +x east. Local +x points
// to the bow. The entire motor swivels on one transom pivot.
struct FishingBoat {
    static constexpr float dockX = 10, pivot = LaunchHull::pivot;
    LaunchHull hull;
    // Positive pitch lifts the bow, positive roll lifts port.
    float sway=0, heave=0, pitch=0, roll=0;
    float heaveRate=0, pitchRate=0, rollRate=0;
    Matrix attitude(float fraction=1) const {
        return MatrixMultiply(MatrixRotateX(fraction*roll),MatrixRotateY(-fraction*pitch));
    }
    Matrix rotation(float fraction=1) const {
        return MatrixMultiply(attitude(fraction),MatrixRotateZ(heading));
    }
    float originHeight() const { return heave+hull.cg.z-Vector3Transform(hull.cg,attitude()).z; }
    float groundSpeed() const { return std::hypot(speed,sway); }
    float shaft = 0, pullDuration = 0, firingsPerRev = 1;
    SceneState<float> rotor{};
    PropellerParameters<float> propeller;
    struct Load { float thrust, torque, wet; };
    struct Controls {
        float throttle = 0, steer = 0, trim = 0;
        bool pull = false, kill = false, paddle = false, backPaddle = false;
        int winch=0;
        bool lamp=false;
        int mooring=0, anchor=0; // held: +1 haul in, -1 let out
    };
    float x = dockX, y = 0, heading = 1.5707963f, speed = 0, yaw = 0;
    float tilt = .14f, steer = 0, throttle = 0, rpm = 0, spin = 0, pull = 0, time = 0;
    bool aboard = false, ignition = false, adrift = false;
    std::shared_ptr<vehicle_audio::Feed> audioFeed;
    bool lantern=true,secured=false;
    bool aground=false, onLand=false;
    std::vector<planar_contact::Barrier> colliders() const;
    BoatRig rig;
    Rowing rowing;
    std::optional<FishingGame::Rod> rod;
    std::optional<Winch::Tow> tow;
    struct DeckLoad { Winch::Vec3 eye,worldForce; };
    std::array<DeckLoad,3> lines{};
    Load load{};
    CanalWater water;
    SplashEmitter splashes;
    float inletSpeed = 0;
    std::shared_ptr<const EngineLayout<float>> layout;
    FishingBoat();
    FishingBoat(FishingBoat&&) noexcept;
    FishingBoat& operator=(FishingBoat&&) noexcept;
    ~FishingBoat();
    void install(const std::filesystem::path& file);
    void install(const engine_document::BasicDocument<float>& document);
    bool predictiveInstalled() const;
    void updateWeather(double seconds,std::optional<Breeze> measured={});
    void board();
    void advance(float dt, Controls keys,const LaunchBed* bed=nullptr);
    // Motor-local +X runs down the shaft, aft. The elastic block pose
    // moves the complete long-tail assembly relative to its swivel.
    Matrix motorRotation() const;
    Vector3 motorPosition() const;
    Vector3 screwPosition() const {
        return Vector3Add(motorPosition(),Vector3Transform({shaft,0,0},motorRotation()));
    }
    // In the workshop's boat frame. All local launches return to the
    // same surveyed berth, independently of their own recovery points.
    Vector2 dockPoint{dockX,0};
    float dockDistance() const { return std::hypot(x-dockPoint.x,y-dockPoint.y); }
    static constexpr float dockRadius = 6;
    bool nearDock() const { return dockDistance() <= dockRadius; }
    void leave();
    void moor();
    void dock();
private:
    Vector2 travelRemainder{};
    Matrix swivel() const;
    void weigh();
    void stepHull(float dt, float paddle,const LaunchBed* bed);
    void groundContact(float dt,const LaunchBed& bed,Vector3 inverseMass,Vector3 inverseInertia);
    struct BedContact {
        Vector3 arm,normal;
        float target,friction;
        float load=0;
        Vector3 drag{};
    };
    std::vector<BedContact> contacts;
    struct Reaction { Vector2 position, impulse; float volume=0; };
    std::vector<Reaction> reactions;
    struct Motor;
    std::unique_ptr<Motor> motor;
};
}

} // namespace SimulatorSandbox
