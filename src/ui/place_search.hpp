#pragma once
#include "world/global_coordinates.hpp"
#include <functional>
#include <future>
#include <optional>
#include <string>
#include <vector>
#include "ui/rml_document.hpp"

namespace SimulatorSandbox {

namespace navigation {
struct Place {
    std::string name, region;
    world::Geodetic location;
};

class PlaceSearch {
public:
    using Fetch = std::function<bool(const std::string&, std::string&)>;
    Fetch fetch;
    bool active = false;
    std::optional<Place> controls(Vector2 origin);
    void draw(Vector2 origin);
private:
    std::unique_ptr<ui::Document> view;
    void layout(Vector2 origin);
    struct Response {
        std::string query;
        std::vector<Place> places;
        bool failed = false;
    };
    static Response lookup(std::string query, const Fetch& fetch);
    std::future<Response> pending;
    Response result;
    std::string query;
    float delay = 0;
    int selected = 0;
};

// Use the map's font for international names instead of the instrument alphabet.
void placeText(const std::string& value, Rectangle area, Color color, bool alignEnd = false);
}

} // namespace SimulatorSandbox
