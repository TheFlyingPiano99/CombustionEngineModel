#pragma once
#include <algorithm>
#include "common/geometry.hpp"
#include <cmath>
#include <random>

namespace SimulatorSandbox {

namespace workshop {
struct FishingGame {
    enum class State { stowed, waiting, bite, fighting, landed, lost };
    State state = State::stowed;
    float tension = 0, line = 0, timer = 0, weight = 0, fight = 0;
    int species = 0, caught = 0;
    // The bent rod is both visible equipment and part of the launch's
    // collision envelope. Coordinates are local to the hull, in metres.
    struct Rod {
        bool cast;
        float bend;
        Vector3 point(float t) const {
            return {-.62f+.37f*t,-.64f-(cast ? 1.95f : .32f)*t,.21f+(cast ? 1.55f : 2.f)*t-bend*t*t};
        }
        Vector3 reel() const { return {-.55f,cast ? -.97f : -.71f,.52f}; }
    };
    Rod rod() const {
        return {state==State::waiting || state==State::bite || state==State::fighting,
                state==State::fighting ? tension : state==State::bite ? .6f : 0};
    }
    void advance(float dt, float speed, bool cast, bool strike, bool reel);
    void stow() { state = State::stowed; }
private:
    std::mt19937 rng{std::random_device{}()};
};

inline void FishingGame::advance(float dt, float speed, bool cast, bool strike, bool reel) {
    const auto random = [&](float a,float b){ return std::uniform_real_distribution<float>(a,b)(rng); };
    if (cast) {
        if (state == State::waiting || state == State::fighting || state == State::bite)
            state = State::stowed;
        else if (std::abs(speed)<.6f) {
            state = State::waiting;
            timer = random(2.5f,7.f);
            species = std::uniform_int_distribution<int>(0,3)(rng);
            weight = random(.4f,1.8f) + .36f*species;
            line=1; tension=.38f; fight=0;
        }
        return;
    }
    if (state == State::stowed) return;
    timer -= dt;
    if (state == State::landed || state == State::lost) {
        if (timer<=0) state = State::stowed;
        return;
    }
    if (std::abs(speed)>1.1f) { state=State::lost; timer=3; return; }
    if (state==State::waiting && timer<=0) { state=State::bite; timer=1.6f; }
    if (state==State::bite) {
        if (strike) state=State::fighting;
        else if (timer<=0) { state=State::lost; timer=3; }
    }
    if (state!=State::fighting) return;
    fight+=dt;
    const float tug = .27f*std::sin(fight*4+species)+.12f*std::sin(fight*9);
    tension += dt*((reel ? .56f : -.55f) + tug);
    line = std::min(1.f,line+dt*(reel ? -.44f/(1+.18f*weight) : .073f));
    if (tension<=0 || tension>=1) { state=State::lost; timer=3; }
    else if (line<=0) { ++caught; state=State::landed; timer=5; }
}
}

} // namespace SimulatorSandbox
