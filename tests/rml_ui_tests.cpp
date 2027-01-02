#include "ui/chrome.hpp"
#include "ui/radio.hpp"
#include "audio/radio_stations.hpp"
#include <cmath>
#include "ui/panel_views.hpp"
#include "ui/vehicle_bay.hpp"
#include "ui/workshop_ui.hpp"
#include "world/route_parameters.hpp"
#include <stdexcept>

using namespace SimulatorSandbox;

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
}

int main() {
    workshop_ui::Canvas canvas;
    workshop_ui::Input input;
    workshop_ui::Frame frame(canvas, input);
    canvas.start(1280, 800);
    ui::Chrome chrome;
    ui::ChromeState state{};
    state.menu = true;
    state.total = 8;
    state.loaded = 3;
    chrome.update(state, 1280, 800, {640,450});
    require(chrome.action() == "start", "Enter workshop");
    chrome.render();
    require(canvas.vertices.size() > 1000, "RmlUi must emit text and panel geometry");
    state.paused = true;
    chrome.update(state, 1600, 800, {800,510});
    require(chrome.action() == "exit", "Resized pause menu");
    state.menu = false;
    state.visible = true;
    chrome.update(state, 1280, 800, {48,30});
    require(chrome.action() == "camera", "Camera menu");
    state.freeCamera = true;
    chrome.update(state, 1280, 800, {48,30});
    require(chrome.action() == "world", "Free camera reflows the world menu");
    state.visible = false;
    chrome.update(state, 1280, 800, {48,30});
    require(chrome.action().empty(), "Hidden menus cannot consume clicks");
    chrome.update(state, 1280, 800, {1220,30});
    require(chrome.action() == "visibility", "Restore controls");

    ui::Document routes("routes.rml");
    routes.repeat("parameter", world::routes::controls.size());
    routes.update(1280, 800, {24,75});
    require(routes.action() == "collapse", "F8 heading toggles the placement editor");
    routes.update(1280, 800, {204,140});
    require(routes.action() == "minus0", "F8 decrement");
    routes.update(1280, 800, {240,400});
    require(routes.action() == "edit9", "F8 requested corner radius");
    routes.update(1280, 800, {314,488});
    require(routes.action() == "plus12", "F8 last bridge control");
    const auto tile = routes.box("tile-map");
    routes.move("placement", {90,100});
    routes.update(1600, 800, {314,488});
    require(routes.action() != "plus12", "Moving the F8 panel releases the old target");
    routes.update(1600, 800, {390,524});
    require(routes.action() == "plus12", "F8 step buttons follow the stylesheet layout");
    bool painted = false;
    routes.render([&](const ui::Instrument& face) {
        painted = face.id == "tile-map" && face.box.x == tile.x + 320 && face.box.height == tile.height;
    });
    require(painted, "F8 tile instrument stays on the right after resize");
    routes.show("placement", false);
    routes.update(1600, 800, {390,524});
    require(routes.action().empty(), "F8 status views release the placement controls");

    ui::VehicleBay bay;
    bay.update({}, false, 1280, 800, {460,250});
    require(bay.action() == "model0", "Catalogue entries dispatch by model");
    bay.update({}, false, 1280, 800, {530,440});
    require(bay.action() == "body0", "Body finish swatch");
    bay.update({}, true, 1280, 800, {800,580});
    require(bay.action() == "order", "Retry after blocked spawn");
    bay.update({},false,1280,800,{790,210});
    require(bay.action()=="customize","Customize an existing truck");
    auto checkTabs=[&] {
        canvas.start(1280,800);
        bay.render();
        int vehicles=0,customize=0;
        for(auto& v:canvas.vertices) {
            if(v.position.y<196 || v.position.y>220 || v.color.r<240 || v.color.g<210) continue;
            if(v.position.x>573 && v.position.x<680) ++vehicles;
            if(v.position.x>697 && v.position.x<873) ++customize;
        }
        require(vehicles>100 && customize>200,"Both Vehicle Bay tabs paint visible lettering");
    };
    checkTabs();
    bay.customizing=true;
    bay.update({},false,1280,800,{620,210});
    require(bay.action()=="vehicles","Return to vehicle selection");
    checkTabs();
    bay.update({},false,1280,800,{800,580});
    require(bay.action().empty(),"No Apply without a parked truck");
    bay.trucks={"Timber T4","Bare T4"};
    bay.selected=1;
    bay.update({},false,1280,800,{510,290});
    require(bay.action()=="parked1","Select second truck");
    bay.update({},false,1280,800,{510,250});
    require(bay.action()=="parked0","Select first truck");
    bay.update({},false,1280,800,{800,580});
    require(bay.action()=="order","Apply selected mount");
    bay.render();

    ui::Document vehicle("vehicle.rml");
    vehicle.update(1280, 800, {256,210});
    require(vehicle.action() == "anchor", "Deploy anchor");
    vehicle.update(1280, 800, {230,244});
    require(vehicle.action() == "moor-in", "Mooring occupies the first trim row");
    vehicle.show("mooring", false);
    vehicle.update(1280, 800, {230,244});
    require(vehicle.action() == "anchor-in", "Anchor trim moves up when mooring is stowed");
    vehicle.show("deck", false);
    vehicle.update(1280, 800, {230,244});
    require(vehicle.action().empty(), "Hidden deck controls release vehicle input");

    ui::Document assembly("assembly.rml");
    assembly.update(1280, 800, {1200,40});
    require(assembly.action() == "back", "Assembly exit");
    ui::Document dialogue("dialogue.rml");
    dialogue.update(1280, 800, {1000,745});
    require(dialogue.action() == "skip", "Skip dialogue");
    dialogue.update(1280, 800, {500,700});
    require(dialogue.action() == "finish", "Reveal dialogue");

    std::shared_ptr<ui::Document> board;
    float scroll = 0;
    const ui::Surface surface{1280, 800, {66,193}};
    std::vector<ui::DialogControl> controls(36, {ui::DialogKind::toggle, "TEST", "ON"});
    ui::switchboard(surface, board, controls, scroll);
    require(board->action() == "breaker0", "Initial circuit row");
    ui::switchboard(surface, board, controls, scroll, -1);
    require(board->action() == "breaker3", "Scroll changes target");
    controls.resize(1);
    ui::switchboard(surface, board, controls, scroll);
    require(board->action() == "breaker0" && scroll == 0, "Shorter list resets scroll");

    std::shared_ptr<ui::Document> dashboard;
    const auto full = ui::computeLayout(surface, dashboard, 2, true, false);
    const auto compact = ui::computeLayout({1100, 720, {}}, dashboard, 1, false, false);
    require(full.gaugePlate.width > compact.gaugePlate.width && compact.magnetoSwitches.size() == 1,
            "Dashboard adapts to screen size and engine");
    require(compact.leverSlots[1].x > full.leverSlots[1].x, "Remaining levers reflow without coolant");
    // Station textures have a fixed 1280 by 800 coordinate system. These
    // anchors also check that the painted elements don't intercept controls.
    ui::computeLayout(surface, dashboard, 2, true, false);
    const auto hit = [&](Vector2 p, const char* expected) {
        dashboard->update(1280, 800, p);
        require(dashboard->action() == expected, expected);
    };
    hit({76,455}, "lever0");
    hit({202,455}, "lever1");
    hit({328,455}, "lever2");
    hit({141,664}, "magneto0");
    hit({299,664}, "magneto1");
    hit({64,712}, "starter");
    hit({428,714}, "slow");
    hit({574,714}, "blower");
    hit({720,714}, "gearLamp");

    for (bool boosted : {false, true}) {
        dashboard->style("gauges", "boosted", boosted);
        dashboard->show("interstage", boosted);
        dashboard->show("impeller", boosted);
        dashboard->update(1280, 800, {});
        int gauges = 0;
        dashboard->render([&](const ui::Instrument& face) {
            if (face.kind != "gauge") return;
            const int columns = boosted ? 5 : 4;
            const float width = 864.f / columns;
            require(std::abs(face.box.x - (404 + gauges % columns * width)) < .001f &&
                    face.box.y == 96 + gauges / columns * 292 &&
                    std::abs(face.box.width - width) < .001f && face.box.height == 292,
                    "Engine gauge moved on its plate");
            const auto dial = ui::dialBounds(dashboard->box("gauges"), face.box);
            require(dial.center.x == 404 + width * (gauges % columns + .5f) &&
                    dial.center.y == 228 + gauges / columns * 292 &&
                    dial.radius == width / 2 - 16, "Preserve dial geometry on fractional column widths");
            ++gauges;
        });
        require(gauges == (boosted ? 10 : 8), "Engine gauge count");
    }

    ui::Radio radio;
    require(radio.action({255,589}) == "power" && radio.action({467,589}) == "volume" &&
            radio.action({1025,589}) == "tuning", "Radio knob centers");
    require(radio.action({170,505}).empty(), "Grab area follows the circular power knob");
    require(radio.action({660,536}) == "band" && radio.action({760,536}) == "band",
            "The selector and both band labels share the switch");
    workshop_radio::Tuner tuner;
    for (bool fm : {false, true}) {
        if (fm) tuner.toggleBand();
        canvas.start(1280, 800);
        radio.draw(tuner, fm, 1, .7f, "RECEIVING");
        const auto& scale = workshop_radio::band(fm);
        const float needle = 178 + 924 * (tuner.frequency() - scale.low) / (scale.high - scale.low);
        bool foundNeedle = false, foundLamp = false;
        for (const auto& vertex : canvas.vertices) {
            const auto p = vertex.position;
            auto [r,g,b,a] = vertex.color;
            if (r == 150 && g == 45 && b == 26 && p.y == 406 &&
                std::abs(std::abs(p.x - needle) - 2.5f) < .001f) foundNeedle = true;
            if (p.x == 710 && p.y == 695 && r == (fm ? 222 : 42)) foundLamp = true;
        }
        require(foundNeedle && foundLamp, "Radio dial and power lamp");
    }

    ui::Document paper("paper.rml");
    paper.update(1280, 800, {});
    require(paper.box("frame").width == 1264 && paper.box("systems-sheet").y == 775,
            "Drawing sheet border and title block");
    ui::Document desk("desk.rml");
    desk.update(1280, 800, {});
    const auto graph = desk.box("schematic");
    require(graph.x == 14 && graph.y == 173 && graph.width == 1252 && graph.height == 613,
            "Schematic viewport and card coordinates");
    ui::Document propeller("propeller.rml");
    propeller.update(1280, 800, {});
    const auto elevation = propeller.box("elevation");
    require(elevation.x == 65 && elevation.y == 153 && elevation.width == 526 && elevation.height == 526,
            "Propeller front elevation");

    ui::Document dialog("dialog.rml");
    controls.front().text = "<div action='bad'>unsafe</div>";
    ui::dialogView({1280,800,{230,44}}, dialog, {}, controls, false);
    require(dialog.action() == "change0", "Dynamic text cannot inject actions");
    ui::dialogView({1280,800,{230,44}}, dialog, {400,0}, controls, false);
    require(dialog.action().empty(), "Dragged dialog releases the old target");
}
