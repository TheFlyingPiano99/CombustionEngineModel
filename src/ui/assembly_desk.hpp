#pragma once
#include "mechanics/measured_assembly.hpp"
#include "ui/workshop_ui.hpp"
#include <algorithm>
#include <format>
#include <utility>

// A measured drawing is not a cold-start engine. The original drawing and
// the motored timing bench occupy the whole desk; no stock parts are mixed in.
class AssemblyDesk {
    using Assembly = engine_document::MeasuredAssembly;
    static constexpr Color paper{239,232,208,255}, ink{30,47,51,255}, accent{173,77,43,255};
    int tab = 0, scroll = 0, rotation = 0;
    float zoom = 1;
    Vector2 pan{};
    double angle = 0, rpm;
    bool running = false, dimensions = false;
    float yaw = .62f, tilt = .32f;
    std::size_t selected = 0;
    static constexpr int rows = 12;
    static Rectangle plateBox(float w, float h) { return {22,105,w-555,h-197}; }
    int rowCount() const {
        return int(tab == 0 ? model.cylinders.size() : tab == 1 ? model.drives.size() :
                   tab == 2 ? model.limits.size() : model.details.size());
    }
    void select(int n) {
        const int count = int(model.plates.size());
        dimensions = false;
        index = (n + count) % count;
        zoom = 1;
        pan = {};
        rotation = model.plates[index].quarterTurns;
    }
    static Rectangle control(int i, float w, float h) {
        if (i == 17) return {w-286,24,135,40};
        if (i == 0) return {w-140,24,116,40};
        if (i < 6) return {22 + 96.f*(i-1),h-69,90,40};
        if (i < 10) return {w-512 + 123.f*(i-6),105,117,40};
        if (i < 12) return {w-512 + 104.f*(i-10),h-127,98,36};
        return {w-512 + 98.f*(i-12),h-69,92,40};
    }
public:
    Assembly model;
    int index = 0;
    bool resume;
    explicit AssemblyDesk(Assembly drawing, bool resumeStand)
        : rpm(drawing.ratedRPM), model(std::move(drawing)), resume(resumeStand) { select(0); }

    bool input(workshop_ui::Input& in, Vector2 mouse, Vector2 delta, float w, float h) {
        int action = -1;
        for (int i = 0; i < 18; ++i) if (CheckCollisionPointRec(mouse,control(i,w,h))) {
            in.cursor = MOUSE_CURSOR_POINTING_HAND;
            if (in.clicked[MOUSE_BUTTON_LEFT]) action = i;
        }
        if (action == 0 || in.pressed[KEY_ESCAPE]) return false;
        if (action == 17) dimensions = !dimensions;
        const int offset = int(action == 2 || in.pressed[KEY_RIGHT])-int(action == 1 || in.pressed[KEY_LEFT]);
        if (offset && dimensions) selected = (selected + model.cylinders.size()+offset) % model.cylinders.size();
        else if (offset) select(index+offset);
        if (action == 3 || in.pressed[KEY_X]) select(index == 1 ? 0 : 1);
        if (action == 4 && dimensions) yaw += std::numbers::pi_v<float>/2;
        else if (action == 4) { rotation = (rotation+1)%4; pan = {}; }
        if (action == 5 && dimensions) { yaw = .62f; tilt = .32f; }
        else if (action == 5) select(index);
        if (action >= 6 && action <= 9) { tab = action-6; scroll = 0; }
        if (action == 10) scroll -= rows;
        if (action == 11) scroll += rows;
        if (action == 12) rpm = std::max(0.,rpm-model.ratedRPM/10);
        if (action == 13) rpm = std::min(model.ratedRPM,rpm+model.ratedRPM/10);
        if (action == 14 || in.pressed[KEY_SPACE]) running = !running;
        if (action == 15 || action == 16) {
            running = false;
            angle = model.wrap(angle + (action == 15 ? -1 : 1));
        }
        const auto box = plateBox(w,h);
        if (dimensions && CheckCollisionPointRec(mouse,box)) {
            if (in.buttons[MOUSE_BUTTON_RIGHT]) {
                yaw += delta.x*.01f;
                tilt = std::clamp(tilt+delta.y*.01f,-1.56f,1.56f);
            }
        } else if (CheckCollisionPointRec(mouse,box)) {
            const float scale = std::clamp(zoom*std::pow(1.2f,in.wheel),1.f,8.f);
            const auto update = [&](float& pos, float pointer, float step, float span) {
                pos = pointer + (pos-pointer)*scale/zoom;
                if (in.buttons[MOUSE_BUTTON_RIGHT]) pos += step;
                pos = std::clamp(pos,-span*(scale-1)/2,span*(scale-1)/2);
            };
            update(pan.x,mouse.x-box.x-box.width/2,delta.x,box.width);
            update(pan.y,mouse.y-box.y-box.height/2,delta.y,box.height);
            zoom = scale;
        } else scroll -= int(in.wheel);
        scroll = std::clamp(scroll,0,std::max(0,rowCount()-rows));
        if (running) angle = model.wrap(angle + 6*rpm*in.seconds/100);
        return true;
    }

    // Orthographic construction in inches. The swept volume is centred in
    // its own local frame, never joined to the crank by a guessed rod.
    void drawDimensions(Rectangle box) const {
        using namespace workshop_ui;
        const auto& c = model.cylinders[selected];
        const float a = float(c.axis_deg)*DEG2RAD, ca = std::cos(a), sa = std::sin(a);
        const float radius = float(model.bore_in/2), half = float(model.stroke_in/2);
        const float scale = std::min(box.width*.26f,box.height*.32f)/std::hypot(radius,half);
        const Vector2 centre{box.x+box.width*.31f,box.y+box.height*.48f};
        const auto project = [&](float x,float offset,float along) {
            const float y = ca*offset+sa*along, z = ca*along-sa*offset;
            return Vector2{centre.x+scale*(y*std::cos(yaw)+x*std::sin(yaw)),
                centre.y-scale*(z*std::cos(tilt)+(x*std::cos(yaw)-y*std::sin(yaw))*std::sin(tilt))};
        };
        const auto rim = [&](float phi,float height) {
            return project(radius*std::cos(phi),radius*std::sin(phi),height);
        };
        for (int i=0; i<96; ++i) {
            const float t = i*PI/48, next = (i+1)*PI/48;
            line(rim(t,half),rim(next,half),2,accent);
            line(rim(t,-half),rim(next,-half),2,ink);
            if (i%6==0) line(rim(t,half),rim(t,-half),1,{89,115,119,255});
        }
        line(project(0,0,-half),project(0,0,half),2,ink);
        text("TDC",project(0,0,half),16,accent);
        text("BDC",project(0,0,-half),16,ink);
        const Vector2 axis{box.x+box.width*.79f,centre.y};
        const float r = std::min(box.width*.15f,box.height*.22f);
        const auto point = [axis,r](double phi) {
            return Vector2{axis.x+r*float(std::sin(phi)),axis.y-r*float(std::cos(phi))};
        };
        ring(axis,r-1,r+1,0,360,96,ink);
        for (const auto& cyl : model.cylinders) {
            line(axis,point(cyl.axis_deg*DEG2RAD),1,{156,152,138,255});
            if (auto t = model.throwAzimuth(cyl,angle)) circle(point(*t),4,ink);
        }
        line(axis,point(a),2,accent);
        if (auto t = model.throwAzimuth(c,angle)) {
            line(axis,point(*t),3,ink);
            circle(point(*t),6,accent);
        }
        circle(axis,4,ink);
        const auto note = [&](float y,const std::string& value) {
            text(value.c_str(),{box.x+15,box.y+y},16,ink);
        };
        note(20,std::format("CYLINDER {}   /   SWEPT VOLUME   /   AXIS {:+.1f} DEG",c.id,c.axis_deg));
        note(50,std::format("Bore {} in   Stroke {} in   {:.2f} cc",model.bore_in,model.stroke_in,
                            model.displacementLitres()*1000/model.cylinders.size()));
        note(box.height-83,std::format("Crank end view / throw radius {} in",half));
        note(box.height-56,"Separate datums. No assumed rod or bank spacing.");
        note(box.height-29,"Prev / Next: cylinder     Right drag: orbit");
    }

    void draw(workshop_ui::Canvas& canvas,float w,float h,float aspect, bool validPlate) const {
        using namespace workshop_ui;
        const auto label = [](float x,float y,float size,const std::string& value,Color color,float width) {
            text(value.c_str(),{x,y},std::min(size,size*width/std::max(1.f,textWidth(value.c_str(),size))),color);
        };
        rectangle({0,0,w,h},ink);
        label(22,18,27,model.name,paper,w-325);
        label(22,58,16,model.source+"   /   MEASURED DRAWING   /   NO COMBUSTION MODEL",paper,w-325);
        const auto& sheet = model.plates[index];
        const auto box = plateBox(w,h);
        rectangle(box,paper);
        if (dimensions) drawDimensions(box);
        else if (validPlate) {
            if (rotation%2) aspect = 1/aspect;
            const float bw = zoom*std::min(box.width,box.height*aspect), bh = bw/aspect;
            const float x = box.x+(box.width-bw)/2+std::clamp(pan.x,-std::max(0.f,bw-box.width)/2,std::max(0.f,bw-box.width)/2);
            const float y = box.y+(box.height-bh)/2+std::clamp(pan.y,-std::max(0.f,bh-box.height)/2,std::max(0.f,bh-box.height)/2);
            const float l = std::max(x,box.x), r = std::min(x+bw,box.x+box.width);
            const float t = std::max(y,box.y), b = std::min(y+bh,box.y+box.height);
            // UI mode 2 uses the four paint bytes as two normalized 16-bit UVs.
            const auto point = [&](float px,float py) {
                float u = (px-x)/bw, v = (py-y)/bh;
                for (int k = 0; k < rotation; ++k) { const float old = u; u = v; v = 1-old; }
                const auto pack = [](float q) { return unsigned(std::clamp(q,0.f,1.f)*65535+.5f); };
                const auto a = pack(u), d = pack(v);
                canvas.vertices.push_back({{px,py,2}, {uint8_t(a>>8),uint8_t(a),uint8_t(d>>8),uint8_t(d)}});
            };
            point(l,t); point(r,t); point(r,b); point(l,t); point(r,b); point(l,b);
        } else label(40,150,18,"Cannot decode plate",accent,box.width-40);
        if (dimensions) label(22,82,16,"GEOMETRY   /   LOCAL SECTIONS",paper,box.width);
        else label(22,82,16,std::format("{}/{}   {}   /   PDF {}   /   Wheel: zoom   RMB: pan",index+1,model.plates.size(),sheet.label,sheet.page),paper,box.width);
        const float left = w-510;
        rectangle({left-5,153,492,h-294},paper);
        const auto lineText = [&](float y,const std::string& value, Color c = ink) {
            label(left+6,y,16,value,c,470);
        };
        lineText(165,std::format("{} x {:.4g} in   Stroke {:.4g} in   {:.3f} L",model.cylinders.size(),model.bore_in,model.stroke_in,model.displacementLitres()));
        lineText(191,std::format("{:.4g} hp at {:.0f} RPM  /  {:.2f} Nm  /  p.{}",model.ratedHP,model.ratedRPM,model.ratedTorqueNm(),model.dataPage));
        lineText(217,std::format("Bench {:.0f} RPM   /   {:.2f} m/s mean   /   {:.1f} deg",rpm,model.meanPistonSpeed(rpm),angle),accent);
        const char* headers[]{"Order    Axis    Phase    Checking windows","Drive / speed ratio / RPM / source","Limits / units / source","Equipment / specification / source"};
        lineText(251,headers[tab],accent);
        const float spacing = (h-485)/rows;
        if (tab == 0) {
            int row = 0;
            for (const auto& circuit : model.distributors) {
                std::string info;
                if (circuit.datum == DistributorCircuit::Datum::degreesBTDC) {
                    double wait = model.period();
                    std::string next;
                    for (const auto& c : model.cylinders) {
                        if (std::ranges::find(circuit.outputs,c.number) == circuit.outputs.end()) continue;
                        const double delay = model.wrap(c.phase_deg-circuit.setting-angle);
                        if (delay < wait) { wait = delay; next = c.id; }
                    }
                    info = std::format("{} deg BTDC / next {} in {:.1f} deg",circuit.setting,next,wait);
                } else info = std::format("{} in before TDC",circuit.setting);
                lineText(h-203+row*25,std::format("{}   {}   p.{}",circuit.name,info,circuit.page),accent);
                if (++row == 2) break;
            }
        }
        for (int i=scroll; i<std::min(scroll+rows,rowCount()); ++i) {
            const float y = 282+(i-scroll)*spacing;
            if (tab == 0) {
                const auto& c = model.cylinders[i];
                auto e = model.events(c,angle);
                const auto since = model.wrap(angle-c.phase_deg);
                lineText(y,std::format("{}     {:+.1f}    {:.1f}     {} {}    p.{}",c.id,c.axis_deg,c.phase_deg,
                     e.inlet ? "IN" : "",e.exhaust ? "EX" : "",model.orderPage),since < 10 ? accent : ink);
                rectangle({left+355,y+5,118,5},{178,171,153,255});
                rectangle({left+355,y+5,float(118*since/model.period()),5},accent);
            } else if (tab == 1) {
                const auto& d = model.drives[i];
                lineText(y,std::format("{}    x{}    {:.1f} RPM    p.{}",d.name,d.turnsPerCrank,d.turnsPerCrank*rpm,d.page));
            } else if (tab == 2) {
                const auto& lmt = model.limits[i];
                lineText(y,std::format("{}   {} - {} {}   p.{}",lmt.part,lmt.low,lmt.high,lmt.unit,lmt.page));
            } else {
                const auto& d = model.details[i];
                label(left+6,y,14,d.part,accent,103);
                label(left+117,y,15,std::format("{}  p.{}",d.specification,d.page),ink,360);
            }
        }
        label(left+218,h-116,15,std::format("{}-{} of {} / 1:100 time",std::min(rowCount(),scroll+1),std::min(rowCount(),scroll+rows),rowCount()),paper,265);
        const char* labels[]{"Back","Prev","Next","X-ray","Rotate","Fit","Cycle","Drives","Limits","Parts","Up","Down","RPM -","RPM +",running?"Stop":"Motor","-1 deg","+1 deg",dimensions?"Plates":"Geometry"};
        for (int i=0;i<18;++i) {
            const auto r = control(i,w,h);
            const bool on = i == tab+6 || (i==14 && running);
            rectangle(r,on?accent:paper);
            label(r.x+9,r.y+12,16,labels[i],on?paper:ink,r.width-15);
        }
    }
};
