#pragma once
#include "car/catalogue.hpp"
#include "ui/rml_document.hpp"

namespace SimulatorSandbox {

namespace ui {
class VehicleBay {
    Document view{"bay.rml"};
public:
    bool customizing=false;
    const char* refitError="";
    size_t selected=0;
    garage::Mount mount=garage::Mount::timber;
    std::vector<std::string> trucks;
    VehicleBay() {
        view.repeat("mount",garage::mountNames.size());
        for(size_t i=0;i<garage::mountNames.size();++i)
            view.text("mount"+std::to_string(i),garage::mountNames[i]);
        view.repeat("model", garage::catalogue.size());
        for (size_t i = 0; i < garage::catalogue.size(); ++i) {
            view.text("name"+std::to_string(i), garage::catalogue[i].name);
            view.text("description"+std::to_string(i), garage::catalogue[i].description);
        }
        for (const std::string part : {"body", "wing"}) {
            view.repeat(part, garage::paints.size());
            for (size_t i = 0; i < garage::paints.size(); ++i) {
                const auto& p = garage::paints[i];
                view.background(part+std::to_string(i), {uint8_t(255*p.r),uint8_t(255*p.g),uint8_t(255*p.b),255});
            }
        }
    }
    void update(const garage::Livery& order, bool failed, float width, float height, Vector2 mouse) {
        for (size_t i = 0; i < garage::catalogue.size(); ++i)
            view.style("model"+std::to_string(i), "selected", garage::catalogue[i].model == order.model);
        for (int i = 0; i < int(garage::paints.size()); ++i) {
            view.style("body"+std::to_string(i), "selected", order.body == i);
            view.style("wing"+std::to_string(i), "selected", order.wings == i);
        }
        view.text("body", garage::paints[order.body].name);
        view.text("wing", garage::paints[order.wings].name);
        view.show("spawn",!customizing);
        view.show("equipment",customizing);
        view.style("vehicles","selected",!customizing);
        view.style("customize","selected",customizing);
        view.text("order",customizing?"APPLY  [ENTER]":"SPAWN VEHICLE  [ENTER]");
        view.text("note",customizing?"ENGINE OFF   /   BRAKE ON   /   CLEAR LOAD AND CONNECTIONS":
            "REPLACES ONLY THE VEHICLE PARKED IN THE BAY");
        view.text("failure",customizing?refitError:"BAY OR YARD BLOCKED OR ENGINE UNAVAILABLE");
        if(customizing) {
            view.show("empty",trucks.empty());
            view.show("mount-list",!trucks.empty());
            view.repeat("parked",trucks.size());
            for(size_t i=0;i<trucks.size();++i) {
                auto id="parked"+std::to_string(i);
                view.text(id,trucks[i]);
                view.style(id,"selected",selected==i);
            }
            for(size_t i=0;i<garage::mountNames.size();++i)
                view.style("mount"+std::to_string(i),"selected",i==size_t(mount));
        }
        view.show("order",!customizing || !trucks.empty());
        view.show("note", !failed);
        view.show("failure", failed);
        view.update(width, height, mouse);
    }
    std::string action() const { return view.action(); }
    void render() { view.render(); }
};
}

} // namespace SimulatorSandbox
