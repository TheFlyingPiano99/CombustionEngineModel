#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <optional>

namespace performance {
    struct FrameStats {
        double fps = 0;
        double meanMs = 0;
        double worstMs = 0;
        std::optional<double> residentMiB;
        double peakSampledMiB = 0;

        void debugPrint(std::FILE* output = stderr) const;
    };

    // Call once after a successful presentation, never per pass or simulation tick.
    class FrameMonitor {
    public:
        using Clock = std::chrono::steady_clock;
        bool presented(Clock::time_point now = Clock::now());
        const FrameStats& stats() const { return latest; }
        bool debug = false;

    private:
        FrameStats latest;
        std::optional<Clock::time_point> previous;
        Clock::time_point start{};
        Clock::duration longest{};
        std::uint64_t frames = 0;
    };
}
