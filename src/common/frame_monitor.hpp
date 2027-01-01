#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <algorithm>
#include <deque>

namespace SimulatorSandbox::performance {
    inline constexpr std::uint64_t processLimitBytes = 6'000'000'000ull;
    struct ProcessMemory {
        std::uint64_t committed, peakCommitted, resident;
    };
    std::optional<ProcessMemory> processMemory() noexcept;
    std::optional<double> residentMiB();
#ifdef _WIN32
    bool installProcessLimit() noexcept;
#endif

    // Per-thread measurements. CPU time can be quantized by the OS.
    // A cycle count is a work counter, not a duration.
    struct WorkerCounters {
        std::uint64_t cycles{}, cpu_ns{};
    };
    WorkerCounters workerCounters();
    bool prioritizeWorker();

    // Keep the frame straddling the cutoff so the rate is measured over
    // elapsed wall time, not the arithmetic mean of instantaneous rates.
    class AdaptiveRange {
        using Clock=std::chrono::steady_clock;
        std::deque<Clock::time_point> frames;
        Clock::time_point next{};
        float scale=1;
    public:
        static constexpr float minScale=.20f,maxScale=1.10f;
        float quality() const { return scale; }
        void restartWindow() { frames.clear(); }
        void presented(float minimumFps, Clock::time_point now=Clock::now()) {
            using namespace std::chrono;
            // React within a drive-off when targeting real time. Keep
            // the longer averaging window for lower user-selected floors.
            const bool responsive=minimumFps>=60;
            const auto window=seconds(responsive ? 2 : 10);
            if(frames.empty()) next=now+window;
            frames.push_back(now);
            while(frames.size()>1 && frames[1]<=now-window) frames.pop_front();
            if(now<next) return;
            next=now+seconds(responsive ? 1 : 5);
            const double fps=(frames.size()-1)/duration<double>(now-frames.front()).count();
            // Proportional to the fractional miss at the active edge of the
            // neutral band. Recover more slowly: the window still contains
            // frames rendered at the previous, cheaper settings.
            const double recoveryFps=responsive ? minimumFps+2 : 60;
            if(fps<minimumFps-(responsive ? 1 : 0)) {
                const double deficit=(minimumFps-fps)/minimumFps;
                scale=std::max(minScale,scale-float(std::min(.05,.08*deficit)));
            } else if(fps>recoveryFps) {
                const double surplus=(fps-recoveryFps)/recoveryFps;
                scale=std::min(maxScale,scale+float(std::min(.025,.04*surplus)));
            }
        }
    };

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
