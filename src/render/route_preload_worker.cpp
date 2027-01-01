#include "render/route_preload_worker.hpp"
#ifdef _WIN32
#include <windows.h>
#elif defined(__linux__)
#include <sys/resource.h>
#endif

namespace SimulatorSandbox {

void route_inspection::lowerPreloadPriority() {
#ifdef _WIN32
    // Keep CPU priority below normal. Background mode also throttles
    // memory access and starves this geometry worker in dense districts.
    SetThreadPriority(GetCurrentThread(),THREAD_PRIORITY_BELOW_NORMAL);
#elif defined(__linux__)
    // Linux keeps niceness per thread.
    setpriority(PRIO_PROCESS,0,10);
#endif
}

} // namespace SimulatorSandbox
