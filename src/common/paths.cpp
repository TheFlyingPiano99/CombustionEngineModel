#include "common/game_identity.hpp"
#include "common/paths.hpp"
#include <cstdlib>
#include <stdexcept>
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#endif

namespace SimulatorSandbox {

namespace paths {
namespace fs = std::filesystem;
namespace {
    constexpr auto resourceDirectory = "PassingThrough";

    fs::path executable() {
#ifdef _WIN32
        std::wstring name(32768, L'\0');
        const auto n = GetModuleFileNameW(nullptr, name.data(), DWORD(name.size()));
        if (!n || n >= name.size()) throw std::runtime_error("Cannot locate executable");
        name.resize(n);
        return name;
#elif defined(__APPLE__)
        uint32_t size = 0;
        _NSGetExecutablePath(nullptr, &size);
        std::string name(size, '\0');
        if (_NSGetExecutablePath(name.data(), &size)) throw std::runtime_error("Cannot locate executable");
        return fs::canonical(name.c_str());
#else
        return fs::read_symlink("/proc/self/exe");
#endif
    }

    fs::path environment(const char* key) {
#ifdef _WIN32
        const auto* value = _wgetenv(fs::path(key).c_str());
#else
        const auto* value = std::getenv(key);
#endif
        return value && *value ? fs::path(value) : fs::path{};
    }

    fs::path home() {
        auto root = environment("HOME");
        if (!root.is_absolute()) throw std::runtime_error("Missing absolute user home directory");
        return root;
    }

    fs::path userRoot(const char* key, const char* fallback) {
        const auto root = environment(key);
        return (root.is_absolute() ? root : home() / fallback) / game::title;
    }
}

const fs::path& resources() {
    static const auto root = [] {
        const auto dir = executable().parent_path();
#ifdef __APPLE__
        if (dir.filename() == "MacOS") return dir.parent_path() / "Resources";
#endif
        // Single-config build trees, then multi-config builds and installed bin/.
        auto local = dir / "share" / resourceDirectory;
        if (fs::is_directory(local)) return local;
        return dir.parent_path() / "share" / resourceDirectory;
    }();
    return root;
}

fs::path data() {
#ifdef _WIN32
    return userRoot("LOCALAPPDATA", "AppData/Local");
#elif defined(__APPLE__)
    return home() / "Library/Application Support" / game::title;
#else
    return userRoot("XDG_DATA_HOME", ".local/share");
#endif
}

fs::path config() {
#ifdef _WIN32
    return userRoot("APPDATA", "AppData/Roaming");
#elif defined(__APPLE__)
    return data() / "Config";
#else
    return userRoot("XDG_CONFIG_HOME", ".config");
#endif
}

fs::path cache() {
    auto root = environment("ENGINE_CACHE_DIR");
    if (!root.empty()) {
        if (!root.is_absolute()) throw std::runtime_error("ENGINE_CACHE_DIR must be an absolute path");
        return root;
    }
#ifdef _WIN32
    return data() / "Cache";
#elif defined(__APPLE__)
    return home() / "Library/Caches" / game::title;
#else
    return userRoot("XDG_CACHE_HOME", ".cache");
#endif
}
}

} // namespace SimulatorSandbox
