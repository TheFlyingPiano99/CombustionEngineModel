#include "workshop_ui.hpp"
#include "workshop_layout.hpp"
#include "workshop_radio.hpp"
#include "gui.hpp"
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace {
    void require(bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    }

    void nestedFrameRestoresConsole() {
        using namespace workshop_ui;
        Canvas console, menu;
        console.start(width, height);
        menu.start(500, 300);
        Input controls, pointer;
        controls.seconds = 0.02f;
        pointer.seconds = 0.01f;
        Frame outer(console, controls);
        {
            Frame inner(menu, pointer);
            require(screenWidth() == 500 && frameTime() == pointer.seconds, "Menu must use its own frame");
        }
        require(screenWidth() == width && frameTime() == controls.seconds,
                "Leaving the menu must restore the console canvas and input");
    }

    void pickingMatchesMountedDrawing() {
        using namespace workshop_ui;
        const auto stand = test_stand::layout(EngineSceneModel::v8);
        for (auto station : {workshop::Station::console, workshop::Station::desk, workshop::Station::radio}) {
            const auto surface = workshop::surface(station, stand, -2.0f);
            const auto transform = surface.canvasToWorld(width, height);
            const auto eye = Vector3Add(surface.center, Vector3Scale(surface.normal(), 8));
            for (const auto target : {Vector3{0, 0, 0}, Vector3{410, 640, 0}, Vector3{1350, 840, 0}}) {
                const auto world = Vector3Transform(target, transform);
                const auto ray = Vector3Normalize(Vector3Subtract(world, eye));
                const auto hit = surface.intersect(eye, ray, width, height);
                require(hit && std::abs(hit->x - target.x) < 0.01f && std::abs(hit->y - target.y) < 0.01f,
                        "Mounted controls must pick at their drawn coordinates, including drags past the edge");
            }
            require(!surface.intersect(eye, surface.normal(), width, height),
                    "Pointer rays that face away from the surface must miss");
        }
    }

    void schematicScissorClipsGeometry() {
        using namespace workshop_ui;
        Canvas canvas;
        Input input;
        canvas.start(100, 80);
        Frame frame(canvas, input);
        scissor(20, 30, 40, 20);
        rectangle({-40, 10, 130, 90}, WHITE);
        require(!canvas.vertices.empty() && canvas.vertices.size() % 3 == 0,
                "Visible schematic geometry must survive clipping as complete triangles");
        for (const auto& vertex : canvas.vertices) {
            const auto [x, y, z] = vertex.position;
            require(x >= 19.999f && x <= 60.001f && y >= 29.999f && y <= 50.001f,
                    "Schematic geometry must stay within its drawing area");
        }
        const auto before = canvas.vertices.size();
        rectangle({10, 55, 20, 10}, WHITE);
        require(canvas.vertices.size() == before, "An offscreen component must not emit vertices");
    }

    void stationSelectionUsesPhysicalFurniture() {
        const auto stand = test_stand::layout(EngineSceneModel::v8);
        for (auto station : {workshop::Station::console, workshop::Station::desk, workshop::Station::radio}) {
            const auto surface = workshop::surface(station, stand, -2.0f);
            const auto back = Vector3Subtract(surface.boardCenter(), Vector3Scale(surface.normal(), 0.5f));
            const auto facing = surface.normal();
            const auto hit = workshop::stationHit(surface, back, facing);
            require(hit && std::abs(*hit - (0.5f - surface.boardHalfDepth)) < 0.01f,
                    "Clicking the back of a station must hit its physical board");
            const auto beyondEdge = Vector3Add(back, {surface.width, 0, 0});
            require(!workshop::stationHit(surface, beyondEdge, facing),
                    "Clicking past the side of the furniture must not switch cameras");
            const auto table = surface.tableCenter();
            const auto tableFront = Vector3Add(table, {0, -8, 0});
            require(workshop::stationHit(surface, tableFront, {0, 1, 0}).has_value(),
                    "Clicking the tabletop must also select its station");
        }
    }

    void floorDraggingProjectsAndKeepsTheRakeInItsDomain() {
        const auto hit = workshop::floorPoint({1, 2, 4}, {0.5f, -0.5f, -1}, 0);
        require(hit && hit->x == 3 && hit->y == 0, "Dragging must project the pointer onto the deck");
        require(!workshop::floorPoint({0, 0, 4}, {1, 0, 0}, 0) &&
                !workshop::floorPoint({0, 0, 4}, {0, 0, 1}, 0), "Parallel and skyward rays must not move equipment");
        constexpr auto model = EngineSceneModel::v8;
        const auto base = test_stand::smokeRake(model, 2.1f, 0, true);
        const auto moved = test_stand::smokeRake(model, 2.1f, 0, true, 1, {0.3f, 0.5f});
        require(std::abs(moved.x_m - base.x_m - 0.3f) < 1e-5f &&
                std::abs(moved.first_m[0] - base.first_m[0] - 0.5f) < 1e-5f &&
                moved.first_m[1] == base.first_m[1], "Dragging a horizontal rake must not change nozzle height");
        const auto edge = test_stand::smokeRake(model, 2.1f, 0, true, 1, {100, 100});
        const auto domain = test_stand::airflowDomain(model, 2.1f);
        require(edge.x_m < domain.max_m[0] && edge.last_m[0] < domain.max_m[1],
                "Dragged nozzles must stay inside the airflow domain");
    }

    void switchboardOwnsConsoleInputOnlyWhenOpen() {
        using namespace workshop_ui;
        Canvas canvas;
        canvas.start(width, height);
        Input pointer;
        pointer.buttons[MOUSE_BUTTON_LEFT] = pointer.clicked[MOUSE_BUTTON_LEFT] = true;
        Frame frame(canvas, pointer);
        GUI gui;
        EngineDashboardData data;
        data.electrics.emplace();
        gui.update(data, 0);
        const Vector2 electricButton{67, 64}, batteryTile{66, 193};
        const auto click = [&](Vector2 at, bool console) {
            pointer.mouse = at;
            return gui.readInput(0, false, !console, false, console);
        };
        click(electricButton, false);
        require(!click(batteryTile, true).toggleBatteryMaster, "The desk cannot open the console switchboard");
        click(electricButton, true);
        require(click(batteryTile, true).toggleBatteryMaster, "The open switchboard must route breaker clicks to the engine");
        require(!click(batteryTile, false).toggleBatteryMaster, "A console breaker is not active on the desk");
        click(electricButton, true);
        require(!click(batteryTile, true).toggleBatteryMaster, "Return must restore the instrument face and its input");
    }

    void radioReceptionRespondsToTuningAndSupply() {
        using namespace workshop_radio;
        const auto tuned = reception(950);
        const auto nearby = reception(965);
        require(tuned.strength == 1 && tuned.station == nearby.station && nearby.strength > 0 && nearby.strength < 1
                && reception(1100).strength == 0, "The AM dial must model full, partial and out-of-band reception");
        const auto rms = [](float strength, float supply) {
            Receiver receiver;
            float sum = 0;
            for (unsigned i = 0; i < Receiver::sampleRate; ++i) {
                const auto signal = receiver.process(0, strength, supply);
                if (i >= Receiver::sampleRate / 2) sum += signal * signal;
            }
            return std::sqrt(sum / (Receiver::sampleRate / 2));
        };
        const auto clean = rms(tuned.strength, 1);
        require(rms(tuned.strength, 0) == 0 && clean > 0 && clean < rms(nearby.strength, 1)
                && clean < rms(tuned.strength, 0.75f),
                "Noise must remain at perfect tuning, rise with detuning or voltage sag, and vanish with no power");
        const auto tone = [](float strength, float frequency) {
            Receiver receiver;
            float inPhase = 0, quadrature = 0;
            for (unsigned i = 0; i < Receiver::sampleRate; ++i) {
                const float phase = float(i) * 2 * PI * frequency / Receiver::sampleRate;
                const float output = receiver.process(0.5f * std::sin(phase), strength, 1);
                if (i >= Receiver::sampleRate / 2) {
                    inPhase += output * std::sin(phase);
                    quadrature += output * std::cos(phase);
                }
            }
            return 4 * std::hypot(inPhase, quadrature) / Receiver::sampleRate;
        };
        const auto centered = tone(tuned.strength, 600);
        const auto detuned = tone(nearby.strength, 600);
        require(centered > detuned && detuned > 0.02f && centered > 1.5f * tone(tuned.strength, 8000),
                "Nearby stations must carry music, and the AM filter must remove treble even on station");
    }
}

int main() {
    try {
        nestedFrameRestoresConsole();
        pickingMatchesMountedDrawing();
        schematicScissorClipsGeometry();
        stationSelectionUsesPhysicalFurniture();
        floorDraggingProjectsAndKeepsTheRakeInItsDomain();
        radioReceptionRespondsToTuningAndSupply();
        switchboardOwnsConsoleInputOnlyWhenOpen();
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
}
