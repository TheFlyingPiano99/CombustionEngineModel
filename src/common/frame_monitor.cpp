#include "common/frame_monitor.hpp"
#include <algorithm>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#elif defined(__linux__)
#include <unistd.h>
#elif defined(__APPLE__)
#include <mach/mach.h>
#endif

namespace performance {
    // Current physical memory resident in this process, not virtual address
    // space, total system memory or dedicated GPU memory.
    static std::optional<double> residentMiB() {
        constexpr double mib = 1024.0 * 1024;
#if defined(_WIN32)
        PROCESS_MEMORY_COUNTERS counters{};
        if (GetProcessMemoryInfo(GetCurrentProcess(), &counters, sizeof(counters)))
            return counters.WorkingSetSize / mib;
#elif defined(__linux__)
        if (auto* file = std::fopen("/proc/self/statm", "r")) {
            unsigned long pages = 0;
            const int read = std::fscanf(file, "%*s %lu", &pages);
            std::fclose(file);
            const long pageSize = sysconf(_SC_PAGESIZE);
            if (read == 1 && pageSize > 0) return double(pages) * pageSize / mib;
        }
#elif defined(__APPLE__)
        mach_task_basic_info_data_t info{};
        mach_msg_type_number_t count = MACH_TASK_BASIC_INFO_COUNT;
        if (task_info(mach_task_self(), MACH_TASK_BASIC_INFO, reinterpret_cast<task_info_t>(&info), &count)
            == KERN_SUCCESS) return info.resident_size / mib;
#endif
        return std::nullopt;
    }

    void FrameStats::debugPrint(std::FILE* output) const {
        std::fprintf(output, "[frame] %.1f FPS | mean %.2f ms | worst %.2f ms", fps, meanMs, worstMs);
        if (residentMiB)
            std::fprintf(output, " | RAM %.1f MiB | sampled peak %.1f MiB\n", *residentMiB, peakSampledMiB);
        else
            std::fprintf(output, " | RAM unavailable\n");
    }

    bool FrameMonitor::presented(Clock::time_point now) {
        if (!previous) {
            previous = start = now;
            return false;
        }
        if (now <= *previous) return false;
        longest = std::max(longest, now - *previous);
        previous = now;
        ++frames;
        const auto elapsed = now - start;
        if (elapsed < std::chrono::milliseconds(500)) return false;

        // Count complete intervals over real elapsed time. Averaging the
        // reciprocals of individual frame times would underweight slow frames.
        latest.fps = double(frames) / std::chrono::duration<double>(elapsed).count();
        latest.meanMs = 1000.0 / latest.fps;
        latest.worstMs = std::chrono::duration<double, std::milli>(longest).count();
        latest.residentMiB = residentMiB();
        if (latest.residentMiB) latest.peakSampledMiB = std::max(latest.peakSampledMiB, *latest.residentMiB);
        if (debug) latest.debugPrint();
        start = now;
        frames = 0;
        longest = {};
        return true;
    }
}
