#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <algorithm>
#include <deque>

namespace performance {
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
            if(frames.empty()) next=now+seconds(10);
            frames.push_back(now);
            while(frames.size()>1 && frames[1]<=now-seconds(10)) frames.pop_front();
            if(now<next) return;
            next=now+seconds(5);
            const double fps=(frames.size()-1)/duration<double>(now-frames.front()).count();
            // Proportional to the fractional miss at the active edge of the
            // neutral band. Recover more slowly: the window still contains
            // frames rendered at the previous, cheaper settings.
            constexpr double recoveryFps=60;
            if(fps<minimumFps) {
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
