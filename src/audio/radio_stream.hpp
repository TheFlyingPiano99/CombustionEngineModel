#pragma once
#include "audio/radio_http.hpp"
#include "audio/radio_stations.hpp"
#include <condition_variable>
#include <mutex>
#include <optional>
#include <thread>

namespace SimulatorSandbox::workshop_radio {
    class RadioStream {
    public:
        using Fetch = std::function<bool(const std::string&, const Download&)>;
        explicit RadioStream(Fetch fetch = download);
        ~RadioStream();
        Dial directory(std::optional<Location> receiver = {}) const;
        enum class State { off, scanning, staticOnly, buffering, playing, retrying };
        struct Signal { State state; float strength = 0; };
        // One call per mixer block. A null location disconnects and drains.
        Signal read(std::optional<Location> position, bool isFM, float frequency, std::span<float> block);
    private:
        void run();
        Fetch fetch;
        mutable std::mutex mutex;
        std::condition_variable changed;
        std::optional<Location> enabled;
        Location scanned;
        Dial stations;
        std::string url;
        std::vector<float> pcm;
        std::size_t head = 0, queued = 0;
        bool playing = false, retrying = false, stopping = false;
        unsigned generation = 0;
        std::jthread worker;
    };
}
