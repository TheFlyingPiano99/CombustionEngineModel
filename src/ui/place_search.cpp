#include "ui/place_search.hpp"
#include "ui/workshop_ui.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstdio>
#include <sstream>

namespace navigation {
namespace {
Rectangle row(Rectangle panel, int index) {
    return {panel.x+12, panel.y+83+46.f*index, panel.width-24, 43};
}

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

std::optional<Place> PlaceSearch::controls(Rectangle panel) {
    using namespace workshop_ui;
    const bool click = buttonPressed(MOUSE_BUTTON_LEFT);
    const auto mouse = mousePosition();
    if (keyPressed(KEY_ESCAPE) || (click && (!CheckCollisionPointRec(mouse,panel) ||
        (mouse.y < panel.y+30 && mouse.x > panel.x+panel.width-40)))) {
        active = false;
        return {};
    }
    const bool enter = keyPressed(KEY_ENTER) || keyPressed(KEY_KP_ENTER);
    bool edited = false;
    for (int c; (c=readCharacter())!=0;) {
        if (c<32 || query.size()>=128) continue;
        int n=0;
        const auto bytes=CodepointToUTF8(c,&n);
        query.append(bytes,n);
        edited = true;
    }
    if (keyDown(KEY_LEFT_CONTROL) && keyPressed(KEY_A)) {
        query.clear();
        edited = true;
    }
    if ((keyPressed(KEY_BACKSPACE) || keyRepeated(KEY_BACKSPACE)) && !query.empty()) {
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
    if (keyPressed(KEY_DOWN)) selected = (selected+1)%count;
    if (keyPressed(KEY_UP)) selected = (selected+count-1)%count;
    for (int i=0;i<count;++i) {
        if (!CheckCollisionPointRec(mouse,row(panel,i))) continue;
        cursor(MOUSE_CURSOR_POINTING_HAND);
        if (click) return choose(i);
    }
    if (enter) return choose(selected);
    return {};
}

void PlaceSearch::draw(Rectangle panel) const {
    using namespace workshop_ui;
    constexpr Color ivory{247,240,217,255}, gold{255,192,109,255}, muted{173,193,192,255};
    rectangle(panel,{24,34,37,255});
    border(panel,2,gold);
    const float x=panel.x+15,y=panel.y;
    text("WORLD / FLY TO",{x,y+11},14,gold);
    text("X",{panel.x+panel.width-25,y+10},15,ivory);
    Rectangle field{x-3,y+34,panel.width-24,34};
    rectangle(field,{11,17,19,255});
    border(field,1,muted);
    placeText(query.empty() ? "Place or latitude, longitude" : query+"|",
              {x+4,y+41,field.width-14,21},query.empty() ? muted : ivory,true);
    if (result.places.empty()) {
        const char* status = result.failed ? "OFFLINE / ENTER TO RETRY" :
            query.empty() ? "TYPE A CITY, STREET OR LANDMARK" :
            query==result.query ? "NO MATCH / TRY ANOTHER SPELLING" :
            pending.valid() ? "SEARCHING..." : "ENTER TO SEARCH";
        text(status,{x,y+97},13,muted);
    }
    int index=0;
    for (const auto& place : result.places) {
        const auto r=row(panel,index);
        const bool current = selected==index++;
        rectangle(r,current ? Color{56,76,80,255} : Color{35,47,51,255});
        if (CheckCollisionPointRec(mousePosition(),r)) border(r,1,ivory);
        placeText(place.name,{x+4,r.y+1,r.width-12,20},current ? gold : ivory);
        placeText(place.region,{x+4,r.y+21,r.width-133,20},muted);
        char coords[64];
        std::snprintf(coords,sizeof(coords),"%.4f, %.4f",place.location.latitude_deg,place.location.longitude_deg);
        text(coords,{r.x+r.width-123,r.y+27},10,muted);
    }
    text("UP/DOWN  SELECT    ENTER  FLY    ESC  BACK",{x,y+324},11,ivory);
    text("Photon / (c) OpenStreetMap contributors",{x,y+347},10,muted);
}
}
