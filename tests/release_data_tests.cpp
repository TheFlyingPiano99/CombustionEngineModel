#include "editor/engine_document.hpp"
#include "app/audio_preferences.hpp"
#include "common/paths.hpp"
#include "common/performance.hpp"
#include <iostream>

using namespace SimulatorSandbox;

namespace fs = std::filesystem;

// Invoked in separate processes either side of replacing the installed tree.
int main(int argc, char** argv) try {
    if (argc != 4) throw std::runtime_error("Expected operation, isolated home and stock directory");
    const fs::path home = argv[2];
    const auto data = paths::data();
    const auto config = paths::config();
    for (const auto& dir : {data, config}) {
        const auto relative = dir.lexically_relative(home);
        if (!home.is_absolute() || relative.empty() || *relative.begin() == "..")
            throw std::runtime_error("Refusing to use a real player directory");
    }
    const auto drawing = data / "saves" / "personal.xml";
    const auto settings = config / "audio-settings.cfg";
    performance::Archive archive(data / "profiles");
    const std::string name = "Upgrade test V8";
    const std::string_view operation = argv[1];
    if (operation == "save") {
        fs::create_directories(drawing.parent_path());
        fs::create_directories(config);
        auto engine = engine_document::loadStock(argv[3], 0);
        engine.name = name;
        engine_document::save(engine, drawing);
        archive.save({name, performance::timestamp(), 15, .8f, performance::grid({}, 0, 0, false)});
        if (!archive.notice.empty()) throw std::runtime_error(archive.notice);
        AudioPreferences preferences;
        preferences.master = .375f;
        if (!preferences.save(settings)) throw std::runtime_error("Failed to save settings");
    } else if (operation == "verify") {
        if (engine_document::load(drawing).name != name)
            throw std::runtime_error("Lost edited drawing");
        if (archive.records.size() != 1 || archive.current()->engine != name ||
            archive.current()->points.size() != 15)
            throw std::runtime_error("Lost saved profile");
        if (AudioPreferences::load(settings).master != .375f)
            throw std::runtime_error("Lost master volume");
    } else {
        throw std::runtime_error("Unknown operation");
    }
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
