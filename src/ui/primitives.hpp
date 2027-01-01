#pragma once
#include "common/geometry.hpp"

namespace SimulatorSandbox {

struct Rectangle { float x, y, width, height; };
struct Color { unsigned char r, g, b, a; };
inline constexpr Color WHITE{255,255,255,255}, BLACK{0,0,0,255}, GRAY{130,130,130,255}, RED{230,41,55,255};

inline Color Fade(Color color, float alpha) {
    color.a = static_cast<unsigned char>(255 * std::clamp(alpha,0.f,1.f));
    return color;
}
inline Color ColorBrightness(Color color, float amount) {
    auto adjust = [amount](float channel) {
        return static_cast<unsigned char>(std::lerp(channel, amount < 0 ? 0.f : 255.f, std::abs(amount)));
    };
    return {adjust(color.r),adjust(color.g),adjust(color.b),color.a};
}
constexpr bool CheckCollisionPointRec(Vector2 p, Rectangle r) {
    return p.x >= r.x && p.y >= r.y && p.x < r.x+r.width && p.y < r.y+r.height;
}
constexpr bool CheckCollisionPointCircle(Vector2 p, Vector2 center, float radius) {
    return Vector2DistanceSqr(p,center) <= radius*radius;
}
constexpr bool CheckCollisionRecs(Rectangle a, Rectangle b) {
    return a.x < b.x+b.width && b.x < a.x+a.width && a.y < b.y+b.height && b.y < a.y+a.height;
}
constexpr Rectangle GetCollisionRec(Rectangle a, Rectangle b) {
    if (!CheckCollisionRecs(a,b)) return {};
    const float x = std::max(a.x,b.x), y = std::max(a.y,b.y);
    return {x,y,std::min(a.x+a.width,b.x+b.width)-x,std::min(a.y+a.height,b.y+b.height)-y};
}

} // namespace SimulatorSandbox
