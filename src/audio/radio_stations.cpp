#include "audio/radio_stations.hpp"
#include <pugixml.hpp>
#include <cctype>
#include <numbers>
#include <set>
#include <string_view>
#include <tuple>

namespace SimulatorSandbox::workshop_radio {
    namespace {
        double distance(Location a, Location b) {
            constexpr double rad = std::numbers::pi / 180;
            const auto x = std::sin((a.latitude - b.latitude) * rad / 2);
            const auto y = std::sin((a.longitude - b.longitude) * rad / 2);
            return 12742 * std::asin(std::sqrt(std::clamp(x*x +
                std::cos(a.latitude * rad) * std::cos(b.latitude * rad) * y*y, 0., 1.)));
        }

        bool hasWord(std::string_view text, std::string_view word) {
            for (auto i = text.find(word); i != text.npos; i = text.find(word, i + 1)) {
                const auto end = i + word.size();
                if ((!i || !std::isalpha((unsigned char)text[i-1])) &&
                    (end == text.size() || !std::isalpha((unsigned char)text[end]))) return true;
            }
            return false;
        }

        // Radio Browser has no carrier-frequency field. Recognize e.g. "95,3",
        // "FM 101.7", "AM 810" and "1080 kHz"; never treat a bitrate as a carrier.
        std::pair<bool, int> carrier(std::string name, std::string tags) {
            for (char& c : name) c = char(std::tolower((unsigned char)c));
            const bool medium = hasWord(name, "am") || hasWord(name, "khz") ||
                                hasWord(tags, "am") || hasWord(tags, "medium wave");
            for (std::size_t i = 0; i < name.size();) {
                if (!std::isdigit((unsigned char)name[i])) { ++i; continue; }
                int whole = 0;
                while (i < name.size() && std::isdigit((unsigned char)name[i]))
                    whole = std::min(10000, 10 * whole + name[i++] - '0');
                if (i + 1 < name.size() && (name[i] == '.' || name[i] == ',') &&
                    std::isdigit((unsigned char)name[i+1])) {
                    const int f = whole * 1000 + (name[i+1] - '0') * 100;
                    if (f >= fm.low && f <= fm.high) return {true, f};
                    i += 2;
                } else if (medium && whole >= am.low && whole <= am.high) return {false, whole};
                else if (hasWord(name, "fm") && whole >= 88 && whole <= 108) return {true, whole * 1000};
            }
            return {!medium, 0};
        }

        void place(Stations& stations, const Band& scale) {
            std::ranges::sort(stations, [](const Station& a, const Station& b) {
                return std::tie(a.distanceKm, a.name, a.url) < std::tie(b.distanceKm, b.name, b.url);
            });
            std::set<std::string_view> names, urls;
            std::set<int> occupied;
            // Keep the nearest service on a shared channel. Reserve the real
            // positions before spreading unlabelled streams over vacant slots.
            const auto capacity = 1 + (scale.high - scale.low) / (2 * scale.step);
            for (auto& s : stations) {
                if (names.size() >= capacity || names.contains(s.name) || urls.contains(s.url) ||
                    (s.frequency && !occupied.insert(s.frequency).second)) {
                    s.frequency = -1;
                    continue;
                }
                names.insert(s.name);
                urls.insert(s.url);
            }
            int next = scale.low;
            for (auto& s : stations) {
                if (s.frequency) continue;
                while (next <= scale.high && occupied.contains(next)) next += 2 * scale.step;
                if (next > scale.high) break;
                s.frequency = next;
                s.assigned = true;
                next += 2 * scale.step;
            }
            std::erase_if(stations, [](const Station& s) { return s.frequency <= 0; });
        }
    }

    void Tuner::select(bool online, Dial stations) {
        live = online;
        if (dial && !stations) { // receiver moved; prefer nearest again
            for (auto& tuned : memory.tuned) tuned = false;
        }
        if (stations && stations != dial) {
            for (bool onFM : {false, true}) {
                const auto& list = stations->stations(onFM);
                if (list.empty()) continue;
                auto& name = memory.station[onFM];
                auto& frequency = memory.frequency[1][onFM];
                if (memory.tuned[onFM]) {
                    if (name.empty()) continue; // deliberately tuned between stations
                    const auto saved = std::ranges::find(list, name, &Station::name);
                    if (saved != list.end()) {
                        if (std::abs(saved->frequency - frequency) >= band(onFM).step * .5f)
                            frequency = float(saved->frequency);
                        continue;
                    }
                }
                frequency = float(list.front().frequency);
                name = list.front().name;
                memory.tuned[onFM] = true;
            }
        }
        dial = std::move(stations);
    }

    void Tuner::turn(float drag, float wheel) {
        const auto& scale = band(isFM());
        if (!drag && !wheel) return;
        auto& current = memory.frequency[live][isFM()];
        current += drag * (scale.high - scale.low);
        const auto* list = channels();
        if (wheel && list && !list->empty()) {
            const bool up = wheel > 0;
            float next = up ? float(scale.high + 1) : float(scale.low - 1);
            for (const auto& channel : *list) {
                const int f = channel.frequency;
                if (up ? f > current && f < next : f < current && f > next) next = float(f);
            }
            if (next >= scale.low && next <= scale.high) current = next;
        } else current += scale.step * wheel;
        current = std::clamp(current, float(scale.low), float(scale.high));
        if (live) {
            memory.tuned[isFM()] = true;
            auto& name = memory.station[isFM()];
            name.clear();
            if (list) {
                const auto signal = reception(current, isFM(), list);
                if (signal.strength > 0) name = (*list)[signal.station].name;
            }
        }
    }

    Catalog parseCatalog(std::string& xml) {
        pugi::xml_document doc;
        Catalog result;
        if (!doc.load_buffer_inplace(xml.data(), xml.size())) return result;
        for (auto node : doc.child("result").children("station")) {
            if (!node.attribute("lastcheckok").as_bool() || node.attribute("hls").as_bool() ||
                std::string_view(node.attribute("codec").value()) != "MP3") continue;
            const Location point{node.attribute("geo_lat").as_double(999), node.attribute("geo_long").as_double(999)};
            if (!(std::abs(point.latitude) <= 90 && std::abs(point.longitude) <= 180)) continue;
            std::string url = node.attribute("url_resolved").value();
            if (!url.starts_with("https://") || url.size() > 4096) continue;
            std::string name = node.attribute("name").value();
            if (name.empty() || name.size() > 256) continue;
            std::replace_if(name.begin(), name.end(), [](unsigned char c) { return c < 32; }, ' ');
            const auto [isFM, frequency] = carrier(name, node.attribute("tags").value());
            result.push_back({{std::move(name), std::move(url), frequency}, point, isFM});
        }
        return result;
    }

    Directory discover(const Catalog& catalog, Location location) {
        Directory result;
        for (const auto& entry : catalog) {
            auto& channel = (entry.isFM ? result.fm : result.am).emplace_back(entry.station);
            channel.distanceKm = distance(location, entry.position);
        }
        place(result.am, am);
        place(result.fm, fm);
        return result;
    }
}
