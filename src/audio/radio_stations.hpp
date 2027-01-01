#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

namespace SimulatorSandbox::workshop_radio {
    struct Location {
        double latitude = 47.50, longitude = 19.04;
        bool operator==(const Location&) const = default;
    };

    struct Band {
        int low, high, step;
        std::array<int, 3> local;
    };
    inline constexpr Band am{530, 1710, 10, {650, 950, 1250}};
    inline constexpr Band fm{87500, 108000, 100, {88100, 97500, 104300}};
    inline constexpr const Band& band(bool isFM) { return isFM ? fm : am; }

    struct Station {
        std::string name, url;
        int frequency = 0; // kHz on both bands
        double distanceKm = 0;
        bool assigned = false;
    };
    using Stations = std::vector<Station>;
    struct Directory {
        Stations am, fm; // sorted nearest first
        const Stations& stations(bool isFM) const { return isFM ? fm : am; }
    };
    using Dial = std::shared_ptr<const Directory>;

    // Each source remembers its own band and each band its own dial position.
    struct Tuning {
        bool useFM[2]{false, true};
        float frequency[2][2]{{950, 97500}, {950, 97500}}; // [live][FM], kHz
        bool tuned[2]{}; // live frequency chosen, even if the radio is currently off
        std::string station[2]; // virtual frequencies can move between scans
        bool operator==(const Tuning&) const = default;
    };

    class Tuner {
    public:
        void select(bool online, Dial stations);
        const Tuning& settings() const { return memory; }
        void restore(const Tuning& saved) {
            memory = saved;
            dial.reset();
        }
        void toggleBand() { memory.useFM[live] = !memory.useFM[live]; }
        void turn(float drag, float wheel);
        bool isFM() const { return memory.useFM[live]; }
        bool isLive() const { return live; }
        float frequency() const { return memory.frequency[live][isFM()]; }
        const Stations* channels() const { return live && dial ? &dial->stations(isFM()) : nullptr; }
    private:
        bool live = false;
        Tuning memory;
        Dial dial;
    };

    struct Reception {
        std::size_t station;
        float strength;
    };

    inline Reception reception(float frequency, bool isFM = false, const Stations* live = nullptr) {
        const auto& scale = band(isFM);
        const auto count = live ? live->size() : scale.local.size();
        const float width = live ? scale.step * .5f : isFM ? 180.f : 33.f;
        Reception result{0, 0};
        for (std::size_t i = 0; i < count; ++i) {
            const int f = live ? (*live)[i].frequency : scale.local[i];
            const float strength = 1 - std::abs(frequency - f) / width;
            if (strength > result.strength) result = {i, strength};
        }
        return result;
    }

    // Parse in-place on the network worker, not the render or mixer thread.
    struct Listing {
        Station station;
        Location position;
        bool isFM;
    };
    using Catalog = std::vector<Listing>;
    Catalog parseCatalog(std::string& xml);
    Directory discover(const Catalog& catalog, Location location);
}
