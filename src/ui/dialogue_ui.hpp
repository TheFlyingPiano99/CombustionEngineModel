#pragma once
#include "ui/workshop_ui.hpp"
#include "ui/rml_document.hpp"
#include "workshop/dialogue.hpp"
#include <cmath>
#include <string>

namespace SimulatorSandbox::dialogue_ui {
    using namespace workshop_ui;

    // A little enamel portrait of the workshop mechanic. Expression and mouth
    // are drawn from the same clock as the letters, even when the engine is paused.
    inline void portrait(Vector2 center, const workshop::Dialogue& message, bool twinTails, unsigned face=0, bool woman=false) {
        const auto at = [&](float x, float y) { return Vector2{center.x + x, center.y + y}; };
        const auto oval = [](Vector2 p, float rx, float ry, Color c) {
            ellipse(int(std::round(p.x)), int(std::round(p.y)), rx, ry, c);
        };
        const Color ink{56, 35, 44, 255};
        if(face) twinTails=woman && (face>>30 & 1);
        const auto tone=face>>24;
        const Color hair = face ? Color{uint8_t(face>>16),uint8_t(face>>8),uint8_t(face),255} : twinTails ? Color{213, 94, 103, 255} : Color{99, 53, 48, 255};
        const Color light = face ? ColorBrightness(hair,.24f) : twinTails ? Color{254, 157, 146, 255} : Color{157, 91, 67, 255};
        const Color skin=face ? Color{uint8_t(255-24*(tone%4)),uint8_t(217-32*(tone%4)),uint8_t(183-31*(tone%4)),255} : Color{255,218,183,255}, gold{248, 191, 102, 255}, glass{52, 98, 109, 255};
        const bool alarm = message.speech().excited;
        const float t = message.elapsed();
        const bool blink = std::fmod(t + .3f, 3.2f) < .12f;
        circle(center, 64, ink);
        circle(center, 62, gold);
        circle(center, 59, {50, 93, 99, 255});
        constexpr Color skies[]={{244,182,117,255},{153,190,181,255},{212,150,121,255},{161,185,196,255}};
        circle(center, 54, face?skies[(tone>>4)%4]:Color{85, 140, 139, 255});
        if(face) {
            circle(at(-32,-26),10,{255,228,162,255});
            for(int i=0;i<5;++i) oval(at(29+4*i,-14+std::sin(float(i))*3),6,4,{255,242,207,255});
        }
        for (float s : {-1.f, 1.f}) {
            const float x = s * (twinTails ? 39.f : 30.f);
            const float y = twinTails ? 3.f : 8.f;
            const float height = face && !woman ? 16.f : twinTails ? 27.f : 36.f;
            oval(at(x, y), 15, height, ink);
            oval(at(x, y), 13, height-2, hair);
            oval(at(x+s*4, y-8), 5, 14, light);
        }
        oval(at(0, 40), 33, 17, ink);
        oval(at(0, 40), 30, 15, face ? Color{uint8_t(60+tone%132),uint8_t(80+tone%64),uint8_t(98+tone%88),255} : twinTails ? Color{229, 115, 59, 255} : Color{255, 246, 232, 255});
        triangle(at(-17, 33), at(0, 52), at(17, 33), {33, 59, 71, 255});
        oval(at(0, -4), 41, 46, ink);
        oval(at(0, -5), 39, 44, hair);
        const float breadth=face?29+(tone>>2)%6:32;
        oval(at(0, 5), breadth+2, 34, ink);
        if(face) {
            oval(at(0,6),breadth,31,ColorBrightness(skin,-.17f));
            oval(at(-1,4),breadth-1,30,skin);
            for(float side:{-1.f,1.f}) {
                oval(at(side*breadth,12),5,7,ink);
                oval(at(side*breadth,12),4,6,skin);
                triangle(at(side*21,37),at(0,42),at(side*11,48),{255,242,207,255});
                if(tone&128) for(int i=0;i<3;++i)
                    circle(at(side*(18+i*3),14+i%2),.9f,{160,83,60,255});
            }
            triangle(at(-1,14),at(-3,17),at(2,17),ColorBrightness(skin,-.25f));
        } else oval(at(0, 5), 32, 32, skin);
        for (float s : {-1.f, 1.f}) {
            triangle(at(0,-29), at(s*36,-18), at(s*33,12), hair);
            triangle(at(0,-30), at(s*28,-22), at(s*26,-6), light);
            const float x = s*(face ? 12+tone%5 : 14);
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
        if(face && (tone&4)) {
            for(int i=-2;i<=2;++i) {
                oval(at(i*11,-22+std::abs(i)),10,10,hair);
                oval(at(i*11-3,-26+std::abs(i)),5,2,light);
            }
        } else triangle(at(-26,-23), at(-2,1), at(8,-25), hair);
        triangle(at(-10,-25), at(13,-8), at(19,-26), hair);
        if(!face || !(tone&4)) triangle(at(-19,-20), at(-5,-9), at(1,-21), light);
        if (!message.complete() && std::sin(t * 34) > -.25f) {
            oval(at(0,24), alarm ? 5 : 6, alarm ? 6 : 4, ink);
            oval(at(0,26), 3, 1.6f, light);
        } else {
            line(at(-5,22), at(0,alarm ? 21.f : 25.f), 2, ink);
            line(at(0,alarm ? 21.f : 25.f), at(5,22), 2, ink);
        }
        if(face) {
            // Profile layers share the engineer's blink and syllable clock.
            if(tone&8) {
                for(float s:{-1.f,1.f}) ring(at(s*14,9),10,11.6f,0,360,24,ink);
                line(at(-4,8),at(4,8),2,ink);
            }
            if(!woman && (tone&16)) for(float s:{-1.f,1.f})
                oval(at(6*s,20),7,3,hair);
            if(tone&32) {
                oval(at(-3,-34),35,14,ink);
                oval(at(-3,-35),33,12,Color{51,94,93,255});
                oval(at(4,-27),39,5,ink);
                line(at(-29,-32),at(28,-31),3,gold);
            } else if(woman) {
                for(int i=0;i<5;++i) oval(at(30+6*std::cos(i*1.257f),-21+6*std::sin(i*1.257f)),5,5,WHITE);
                circle(at(30,-21),4,gold);
            }
            return;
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

    class Panel {
        ui::Document view{"dialogue.rml"};
    public:
        std::string action(float width, float height, Vector2 mouse) {
            view.update(width, height, mouse);
            return view.action();
        }
        void draw(const workshop::Dialogue& message, float width, float height, Vector2 mouse, bool twinTails,unsigned face=0,bool woman=false) {
            const auto shown = message.shown();
            view.text("first", std::string(shown.first));
            view.text("second", std::string(shown.second));
            view.style("message", "complete", message.complete());
            view.update(width, height, mouse);
            view.render();
            const auto slot = view.box("portrait");
            portrait({slot.x, slot.y}, message, twinTails,face,woman);
        }
    };
}
