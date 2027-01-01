#include "common/frame_monitor.hpp"
#include <algorithm>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#elif defined(__linux__)
#include <time.h>
#include <unistd.h>
#elif defined(__APPLE__)
#include <mach/mach.h>
#endif

namespace SimulatorSandbox::performance {
#if defined(_WIN32)
    bool installProcessLimit() noexcept {
        if (sizeof(SIZE_T)<8) return false;
        const HANDLE job=CreateJobObjectW(nullptr,nullptr);
        if (!job) {
            std::fprintf(stderr,"CreateJobObject failed (%lu)\n",GetLastError());
            return false;
        }
        SYSTEM_INFO info{};
        GetSystemInfo(&info);
        const auto cap=static_cast<SIZE_T>(processLimitBytes/info.dwPageSize*info.dwPageSize);
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION limit{};
        limit.BasicLimitInformation.LimitFlags=JOB_OBJECT_LIMIT_PROCESS_MEMORY;
        limit.ProcessMemoryLimit=cap;
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION actual{};
        BOOL member=FALSE;
        const bool ok=SetInformationJobObject(job,JobObjectExtendedLimitInformation,&limit,sizeof(limit)) &&
            AssignProcessToJobObject(job,GetCurrentProcess()) &&
            IsProcessInJob(GetCurrentProcess(),job,&member) && member &&
            QueryInformationJobObject(job,JobObjectExtendedLimitInformation,&actual,sizeof(actual),nullptr) &&
            (actual.BasicLimitInformation.LimitFlags & JOB_OBJECT_LIMIT_PROCESS_MEMORY) &&
            actual.ProcessMemoryLimit==cap;
        if(!ok) std::fprintf(stderr,"Process memory limit failed (%lu), member=%d, cap=%zu, reported=%zu\n",
                             GetLastError(),member,cap,actual.ProcessMemoryLimit);
        // The job survives while the process belongs to it. Do not set
        // KILL_ON_JOB_CLOSE or grant other processes a handle to the job.
        CloseHandle(job);
        return ok;
    }
#endif

    std::optional<ProcessMemory> processMemory() noexcept {
#if defined(_WIN32)
        PROCESS_MEMORY_COUNTERS_EX counters{};
        if (GetProcessMemoryInfo(GetCurrentProcess(),reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&counters),
                                 sizeof(counters)))
            return ProcessMemory{counters.PrivateUsage,counters.PeakPagefileUsage,counters.WorkingSetSize};
#endif
        return std::nullopt;
    }

    WorkerCounters workerCounters() {
        WorkerCounters result;
#if defined(_WIN32)
        const auto thread=GetCurrentThread();
        ULONG64 cycles{};
        if (QueryThreadCycleTime(thread,&cycles)) result.cycles=cycles;
        FILETIME created{},exited{},kernel{},user{};
        if (GetThreadTimes(thread,&created,&exited,&kernel,&user)) {
            const auto ticks=[](FILETIME t) {
                return (std::uint64_t(t.dwHighDateTime)<<32) | t.dwLowDateTime;
            };
            result.cpu_ns=100*(ticks(kernel)+ticks(user));
        }
#elif defined(__linux__)
        timespec t{};
        if (clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t)==0)
            result.cpu_ns=std::uint64_t(t.tv_sec)*1000000000+t.tv_nsec;
#endif
        return result;
    }

    bool prioritizeWorker() {
#if defined(_WIN32)
        // One step above the renderer, restricted to this worker's
        // lifetime. Leave process priority, power plan and affinity alone.
        return SetThreadPriority(GetCurrentThread(),THREAD_PRIORITY_ABOVE_NORMAL)!=0;
#else
        return false;
#endif
    }

    // Current physical memory resident in this process, not virtual address
    // space, total system memory or dedicated GPU memory.
    static std::optional<double> residentMiB() {
        constexpr double mib = 1024.0 * 1024;
#if defined(_WIN32)
        if (const auto sample=processMemory()) return sample->resident/mib;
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
