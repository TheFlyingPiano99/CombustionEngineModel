#pragma once
#include "common/linearalgebra.hpp"
#include <array>

namespace SimulatorSandbox {

// Metres. The T4 datum is midway between axles. Trailer datum is below
// the centre of its floor at nominal ride height.
namespace rig {
using linearalgebra::Vec3;
inline constexpr Vec3 spindle{-1.66f,0,.925f}, heel{0,0,.86f}, drum{-.38f,0,.51f},
    pintle{-3.38f,0,.49f}, eye{2.72f,0,.49f}, leg{2.08f,0,.49f};
inline constexpr float nested=2.46f, stroke=4.4f, drumRadius=.126f, sheave=.104f, guideHeight=.156f,
    block=.27f, radius=.355f, track=.83f, axle=-.26f, floor=.88f;
inline constexpr std::array craneParts{"Base","Turntable","SlewPinion","Boom","ElevationGear",
    "Extension","ExtensionPinion","Drum","BrakeLever","Wrap","GuideSheave","TipSheave",
    "Cable","HookBlock","Hook","Latch"};
inline constexpr std::array trailerParts{"Frame","Deck","Ring","Leg","Axle","Wheel","Spring","Damper","Rod"};
}

} // namespace SimulatorSandbox
