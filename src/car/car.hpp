#pragma once
#include "car/car_body.hpp"
#include "car/manual_gear.hpp"
#include "suspension/drive_connection.hpp"
#include "engine/combustion_engine.hpp"
#include <filesystem>
#include <functional>
#include <memory>

class Car {
public:
    using Ground = Mud::Ground;
    using Surface = std::function<Ground(float,float)>;
    struct Controls {
        float throttle=0, steer=0, brake=0;
        int shift=0;
        bool start=false, stop=false, clutch=false, range=false, lamp=false, park=false, refuel=false;
    };
    static constexpr float homeX=-34, homeY=0, wheelbase=3.36f;
    static constexpr float engineX=1.56f, engineZ=.96f;
    static constexpr float pipeEnd=-3.14f;
    static constexpr float longitudinal(int a) { return (a?-.5f:.5f)*wheelbase; }
    static constexpr float lateral(int i) { return (i?-.5f:.5f)*Axle::trackWidth_m; }
    CarBody body;
    ManualGear gearbox;
    DriveConnection drive;
    std::array<Axle,2> axles;
    Mud soil;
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
    std::array<Bulb,8> bulbs{{
        {Lamp::head,42,{2.406f,.797f,1.20f}}, {Lamp::head,42,{2.406f,-.797f,1.20f}},
        {Lamp::tail,5,{-3.17f,.99f,.956f}}, {Lamp::tail,5,{-3.17f,-.99f,.956f}},
        {Lamp::stop,18,{-3.17f,.847f,.956f}}, {Lamp::stop,18,{-3.17f,-.847f,.956f}},
        {Lamp::reverse,21,{-3.17f,.704f,.956f}}, {Lamp::reverse,21,{-3.17f,-.704f,.956f}}
    }};
    float time=0,exhaust=0;
    bool driving=false,ignition=false,parking=true,lights=false,braking=false,blocked=false;
    EngineBlockPose<float> mount{};
    std::unique_ptr<CombustionEngine<float>> engine;
    std::array<std::size_t,2> outlets{};
    std::array<std::array<float,3>,2> collectors{};
    bool nearBay() const { return std::hypot(x-homeX,y-homeY)<9 && std::hypot(speed,sway)<.6f; }
    void install(const std::filesystem::path& file);
    void settle(float height);
    void park();
    void advance(float dt,Controls keys,const Surface& surface,Atmosphere air={});
private:
    void switchLamps(bool brakePedal);
    void step(float dt,Controls keys,const std::array<Ground,4>& ground);
    float remainder=0;
};
