#include "common/game_identity.hpp"
#include "editor/engine_dialog.hpp"
#include "common/paths.hpp"
#include <SDL3/SDL.h>
#include <future>
#include <stdexcept>

namespace SimulatorSandbox {

namespace engine_document {
namespace {
    // Steam Runtime 4 supplies SDL3 and D-Bus but no Zenity or KDialog.
    struct DialogSession {
        DialogSession() {
            if (!SDL_InitSubSystem(SDL_INIT_VIDEO))
                throw std::runtime_error(SDL_GetError());
        }
        ~DialogSession() { SDL_QuitSubSystem(SDL_INIT_VIDEO); }
    };

    using Selection = std::optional<std::filesystem::path>;
    using Response = std::promise<Selection>;

    void SDLCALL selected(void* user, const char* const* files, int) {
        // SDL owns the strings and may call back from another thread.
        auto& response = *static_cast<Response*>(user);
        try {
            if (!files) throw std::runtime_error(SDL_GetError());
            response.set_value(*files ? Selection(*files) : std::nullopt);
        } catch (...) {
            response.set_exception(std::current_exception());
        }
    }

    bool confirm(const char* message, const char* action) {
        const SDL_MessageBoxButtonData buttons[] = {
            {SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT, 0, "Cancel"}, {0, 1, action}
        };
        const SDL_MessageBoxData dialog{SDL_MESSAGEBOX_WARNING, nullptr, game::title,
                                        message, 2, buttons, nullptr};
        int choice = 0;
        return SDL_ShowMessageBox(&dialog, &choice) && choice == 1;
    }
}

bool retrySimulation(const char* message) {
    return confirm(message, "Retry");
}

Selection chooseFile(bool save) {
    using namespace std::chrono_literals;
    DialogSession session;
    const auto directory = paths::data() / "saves";
    std::filesystem::create_directories(directory);
    const auto initial = save ? directory / "engine.xml" : directory;
    const SDL_DialogFileFilter filter{"Engine configuration", "xml"};
    Response response;
    auto result = response.get_future();
    if (save)
        SDL_ShowSaveFileDialog(selected, &response, nullptr, &filter, 1, initial.c_str());
    else
        SDL_ShowOpenFileDialog(selected, &response, nullptr, &filter, 1, initial.c_str(), false);
    while (result.wait_for(10ms) != std::future_status::ready) SDL_PumpEvents();
    auto file = result.get();
    if (save && file && !file->has_extension()) {
        *file += ".xml";
        if (std::filesystem::exists(*file) && !confirm(("Replace " + file->string() + "?").c_str(), "Replace"))
            return {};
    }
    return file;
}
}

} // namespace SimulatorSandbox
