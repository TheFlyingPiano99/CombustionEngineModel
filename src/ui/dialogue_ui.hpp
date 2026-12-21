#pragma once
#include "ui/workshop_ui.hpp"
#include "workshop/dialogue.hpp"
#include <cmath>
#include <string>

namespace dialogue_ui {
    using namespace workshop_ui;

    inline Rectangle panel(float width, float height) {
        return {std::round((width - 864) / 2), height - 157, 864, 130};
    }
    inline Rectangle skip(Rectangle box) { return {box.x + box.width - 96, box.y + 84, 78, 32}; }

    // A little enamel portrait of the workshop mechanic. Expression and mouth
    // are drawn from the same clock as the letters, even when the engine is paused.
    inline void portrait(Vector2 center, const workshop::Dialogue& message, bool twinTails) {
        const auto at = [&](float x, float y) { return Vector2{center.x + x, center.y + y}; };
        const auto oval = [](Vector2 p, float rx, float ry, Color c) {
            ellipse(int(std::round(p.x)), int(std::round(p.y)), rx, ry, c);
        };
        const Color ink{56, 35, 44, 255};
        const Color hair = twinTails ? Color{213, 94, 103, 255} : Color{99, 53, 48, 255};
        const Color light = twinTails ? Color{254, 157, 146, 255} : Color{157, 91, 67, 255};
        const Color skin{255, 218, 183, 255}, gold{248, 191, 102, 255}, glass{52, 98, 109, 255};
        const bool alarm = message.speech().excited;
        const float t = message.elapsed();
        const bool blink = std::fmod(t + .3f, 3.2f) < .12f;
        circle(center, 64, ink);
        circle(center, 62, gold);
        circle(center, 59, {50, 93, 99, 255});
        circle(center, 54, {85, 140, 139, 255});
        for (float s : {-1.f, 1.f}) {
            const float x = s * (twinTails ? 39.f : 30.f);
            const float y = twinTails ? 3.f : 8.f;
            const float height = twinTails ? 27.f : 36.f;
            oval(at(x, y), 15, height, ink);
            oval(at(x, y), 13, height-2, hair);
            oval(at(x+s*4, y-8), 5, 14, light);
        }
        oval(at(0, 40), 33, 17, ink);
        oval(at(0, 40), 30, 15, twinTails ? Color{229, 115, 59, 255} : Color{255, 246, 232, 255});
        triangle(at(-17, 33), at(0, 52), at(17, 33), {33, 59, 71, 255});
        oval(at(0, -4), 41, 46, ink);
        oval(at(0, -5), 39, 44, hair);
        oval(at(0, 5), 34, 34, ink);
        oval(at(0, 5), 32, 32, skin);
        for (float s : {-1.f, 1.f}) {
            triangle(at(0,-29), at(s*36,-18), at(s*33,12), hair);
            triangle(at(0,-30), at(s*28,-22), at(s*26,-6), light);
            const float x = s*14;
            oval(at(s*22, 18), 6, 2.5f, {246, 147, 132, 255});
            line(at(s*8,alarm ? -7.f : -4.f), at(s*20,-6), 2.4f, ink);
            if (blink) line(at(x-6,9), at(x+6,9), 3, ink);
            else {
                oval(at(x,9), 5, alarm ? 9 : 7, ink);
                oval(at(x,12), 3, 3, glass);
                circle(at(x-1,6), 2, WHITE);
                line(at(x,3), at(s*21,1), 2.6f, ink);
            }
        }
        triangle(at(-26,-23), at(-2,1), at(8,-25), hair);
        triangle(at(-10,-25), at(13,-8), at(19,-26), hair);
        triangle(at(-19,-20), at(-5,-9), at(1,-21), light);
        if (!message.complete() && std::sin(t * 34) > -.25f) {
            oval(at(0,24), alarm ? 5 : 6, alarm ? 6 : 4, ink);
            oval(at(0,26), 3, 1.6f, light);
        } else {
            line(at(-5,22), at(0,alarm ? 21.f : 25.f), 2, ink);
            line(at(0,alarm ? 21.f : 25.f), at(5,22), 2, ink);
        }
        line(at(-32,-26), at(32,-26), 8, ink);
        for (float s : {-1.f, 1.f}) {
            const float x = s*16;
            circle(at(x,-31), 15, ink);
            circle(at(x,-31), 13, gold);
            circle(at(x,-31), 10, glass);
            line(at(x-6,-30), at(x+1,-37), 3, {185, 231, 220, 255});
            line(at(x-1,-27), at(x+5,-33), 1.5f, WHITE);
        }
    }

    inline void draw(const workshop::Dialogue& message, Rectangle box, Vector2 mouse, bool twinTails) {
        const float x = box.x, y = box.y;
        const Color cream{255, 244, 211, 255}, gold{247, 197, 117, 255}, ink{25, 45, 50, 255};
        rounded({x+3,y+6,box.width,box.height}, .18f, 8, {12, 21, 28, 155});
        rounded(box, .18f, 8, gold);
        rounded({x+2,y+2,860,126}, .16f, 8, {21, 44, 54, 247});
        line({x+140,y+103},{x+744,y+103},1,{100, 133, 129, 255});
        rounded({x+128,y-14,168,34}, .25f, 6, ink);
        rounded({x+130,y-12,164,30}, .22f, 6, {172, 66, 54, 255});
        text("ENGINEER", {x+163,y-6}, 20, cream);
        portrait({x+65,y+57}, message, twinTails);
        const auto shown = message.shown();
        text(std::string(shown.first).c_str(), {x+141,y+33}, 22, cream);
        text(std::string(shown.second).c_str(), {x+141,y+65}, 22, cream);
        const auto button = skip(box);
        const bool hover = CheckCollisionPointRec(mouse, button);
        rounded(button, .26f, 5, hover ? cream : gold);
        text(message.complete() ? "CLOSE" : "SKIP", {button.x+(message.complete()?12:18),button.y+7}, 18, ink);
        text(message.complete() ? "ENTER / CLOSE" : "ENTER / REVEAL", {x+141,y+110}, 13, gold);
        if (message.complete()) {
            const float base = y + 109 + 2 * std::sin(message.elapsed() * 5);
            triangle({x+727,base},{x+741,base},{x+734,base+7},gold);
        }
    }
}
