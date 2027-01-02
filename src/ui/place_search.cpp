#include <RmlUi/Core/StringUtilities.h>
#include "ui/place_search.hpp"
#include "ui/workshop_ui.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <algorithm>
#include <cstdio>
#include <sstream>

namespace SimulatorSandbox {

namespace navigation {
namespace {
std::string encode(const std::string& query) {
    constexpr char digits[] = "0123456789ABCDEF";
    std::string url;
    for (unsigned char c : query) {
        if ((c>='a' && c<='z') || (c>='A' && c<='Z') || (c>='0' && c<='9')) url += char(c);
        else {
            url += '%';
            url += digits[c>>4];
            url += digits[c&15];
        }
    }
    return url;
}
}

PlaceSearch::Response PlaceSearch::lookup(std::string query, const Fetch& fetch) {
    Response reply{query};
    try {
        std::istringstream input(query);
        world::Geodetic location;
        char comma;
        if ((input >> location.latitude_deg >> comma >> location.longitude_deg) && comma==',' &&
            (input >> std::ws).eof()) {
            if (location.valid()) reply.places.push_back({query,"Coordinates",location});
            return reply;
        }
        std::string body;
        if (!fetch || !fetch("https://photon.komoot.io/api/?lang=en&limit=5&q="+encode(query),body)) {
            reply.failed = true;
            return reply;
        }
        const auto json = nlohmann::json::parse(body);
        const auto& features = json.at("features");
        if (!features.is_array()) reply.failed = true;
        for (const auto& feature : features) {
            try {
                const auto& coords = feature.at("geometry").at("coordinates");
                world::Geodetic point{coords.at(1).get<double>(),coords.at(0).get<double>(),0};
                if (!point.valid()) continue;
                const auto& props = feature.at("properties");
                auto name = props.value("name",props.value("street",std::string{}));
                if (name.empty()) continue;
                if (props.contains("housenumber")) name += " "+props.at("housenumber").get<std::string>();
                std::string region;
                for (auto key : {"city","state","country"}) {
                    auto part = props.value(key,std::string{});
                    if (part.empty() || part==name || part==region) continue;
                    if (!region.empty()) region += ", ";
                    region += part;
                }
                reply.places.push_back({std::move(name),std::move(region),point});
                if (reply.places.size()==5) break;
            } catch (const nlohmann::json::exception&) {
                // A missing name or invalid geometry needn't discard other places.
            }
        }
    } catch (const std::exception&) {
        reply.failed = true;
    }
    return reply;
}

void PlaceSearch::layout(Vector2 origin) {
    using namespace workshop_ui;
    if (!view) {
        view = std::make_unique<ui::Document>("search.rml");
        view->update(screenWidth(), screenHeight(), mousePosition());
    }
    const auto box = view->box("search");
    view->move("search", {std::clamp(origin.x, 0.f, std::max(0.f, screenWidth()-box.width)),
                          std::clamp(origin.y, 0.f, std::max(0.f, screenHeight()-box.height))});
    view->repeat("place", result.places.size());
    view->update(screenWidth(), screenHeight(), mousePosition());
}

std::optional<Place> PlaceSearch::controls(Vector2 origin) {
    using namespace workshop_ui;
    const bool click = buttonPressed(GLFW_MOUSE_BUTTON_LEFT);
    layout(origin);
    const auto action = view->action();
    if (keyPressed(GLFW_KEY_ESCAPE) || (click && (action.empty() || action == "dismiss"))) {
        active = false;
        return {};
    }
    const bool enter = keyPressed(GLFW_KEY_ENTER) || keyPressed(GLFW_KEY_KP_ENTER);
    bool edited = false;
    for (int c; (c=readCharacter())!=0;) {
        if (c<32 || query.size()>=128) continue;
        query += Rml::StringUtilities::ToUTF8(Rml::Character(c));
        edited = true;
    }
    if (keyDown(GLFW_KEY_LEFT_CONTROL) && keyPressed(GLFW_KEY_A)) {
        query.clear();
        edited = true;
    }
    if ((keyPressed(GLFW_KEY_BACKSPACE) || keyRepeated(GLFW_KEY_BACKSPACE)) && !query.empty()) {
        auto i=query.size()-1;
        while (i && (static_cast<unsigned char>(query[i])&192)==128) --i;
        query.resize(i);
        edited = true;
    }
    if (edited) {
        selected = 0;
        result = {};
        delay = .7f;
    }
    // A single outstanding transfer. Never replace a live async future (its
    // destructor would wait on the network); discard superseded responses.
    if (pending.valid() && pending.wait_for(std::chrono::seconds(0))==std::future_status::ready) {
        auto reply = pending.get();
        if (reply.query==query) {
            result=std::move(reply);
            // Do not turn the submit key into a choice before the list has been drawn.
            return {};
        }
    }
    delay -= frameTime();
    if (result.places.empty()) {
        if (!pending.valid() && query.find_first_not_of(' ')!=std::string::npos &&
            (enter || (delay<=0 && query.size()>=3 && query!=result.query))) {
            result = {};
            pending = std::async(std::launch::async,lookup,query,fetch);
        }
        return {};
    }
    const auto choose = [&](int index) {
        Place destination=std::move(result.places[index]);
        query.clear();
        result={};
        selected=0;
        return destination;
    };
    const int count = int(result.places.size());
    if (keyPressed(GLFW_KEY_DOWN)) selected = (selected+1)%count;
    if (keyPressed(GLFW_KEY_UP)) selected = (selected+count-1)%count;
    for (int i=0;i<count;++i) {
        if (action != "place"+std::to_string(i)) continue;
        cursor(MOUSE_CURSOR_POINTING_HAND);
        if (click) return choose(i);
    }
    if (enter) return choose(selected);
    return {};
}

void PlaceSearch::draw(Vector2 origin) {
    using namespace workshop_ui;
    constexpr Color ivory{247,240,217,255}, gold{255,192,109,255}, muted{173,193,192,255};
    layout(origin);
    view->show("status", result.places.empty());
    if (result.places.empty()) {
        const char* status = result.failed ? "OFFLINE / ENTER TO RETRY" :
            query.empty() ? "TYPE A CITY, STREET OR LANDMARK" :
            query==result.query ? "NO MATCH / TRY ANOTHER SPELLING" :
            pending.valid() ? "SEARCHING..." : "ENTER TO SEARCH";
        view->text("status", status);
    }
    for (size_t i = 0; i < result.places.size(); ++i) {
        const auto& location = result.places[i].location;
        char coords[64];
        std::snprintf(coords, sizeof(coords), "%.4f, %.4f", location.latitude_deg, location.longitude_deg);
        view->text("coordinates"+std::to_string(i), coords);
        view->style("place"+std::to_string(i), "selected", int(i) == selected);
    }
    view->update(screenWidth(), screenHeight(), mousePosition());
    view->render();
    // International names use the map's Unicode typeface in document-defined slots.
    placeText(query.empty() ? "Place or latitude, longitude" : query+"|",
              view->box("input"), query.empty() ? muted : ivory, true);
    for (size_t i = 0; i < result.places.size(); ++i) {
        const auto& place = result.places[i];
        placeText(place.name, view->box("name"+std::to_string(i)), int(i) == selected ? gold : ivory);
        placeText(place.region, view->box("region"+std::to_string(i)), muted);
    }
}
}

} // namespace SimulatorSandbox
