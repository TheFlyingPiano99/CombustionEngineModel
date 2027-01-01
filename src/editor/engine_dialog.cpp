#include "common/paths.hpp"
#include "editor/engine_dialog.hpp"
#include "common/game_identity.hpp"
#include <algorithm>
#include <array>
#include <stdexcept>
#include <vector>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <commdlg.h>
#else
#include <portable-file-dialogs.h>
#endif

namespace SimulatorSandbox {

namespace engine_document {
bool retrySimulation(const char* message) {
#ifdef _WIN32
    return MessageBoxA(GetActiveWindow(),message,game::title,
                       MB_RETRYCANCEL | MB_ICONERROR)==IDRETRY;
#else
    return pfd::message(game::title,message,pfd::choice::retry_cancel,
                        pfd::icon::error).result()==pfd::button::retry;
#endif
}

std::optional<std::filesystem::path> chooseFile(bool save) {
    const auto directory = paths::data() / "saves";
    std::filesystem::create_directories(directory);
    const auto caption = std::string(game::title) + (save ? " - Save engine configuration" : " - Load engine configuration");
#ifdef _WIN32
    // Run on the window thread so the picker belongs to the fullscreen
    // workshop. Let Windows append .xml *before* checking for overwrite.
    std::array<wchar_t, 32768> path{};
    if (save) std::ranges::copy(L"engine.xml", path.begin());
    OPENFILENAMEW dialog{};
    dialog.lStructSize = sizeof(dialog);
    dialog.hwndOwner = GetActiveWindow();
    const std::wstring wideCaption(caption.begin(), caption.end());
    dialog.lpstrTitle = wideCaption.c_str();
    dialog.lpstrFilter = L"Engine configuration (*.xml)\0*.xml\0";
    dialog.lpstrInitialDir = directory.c_str();
    dialog.lpstrFile = path.data();
    dialog.nMaxFile = DWORD(path.size());
    dialog.lpstrDefExt = L"xml";
    dialog.Flags = OFN_NOCHANGEDIR | OFN_PATHMUSTEXIST | OFN_EXPLORER
        | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
    if (save ? GetSaveFileNameW(&dialog) : GetOpenFileNameW(&dialog)) return std::filesystem::path(path.data());
    if (CommDlgExtendedError()) throw std::runtime_error("Cannot open the engine file picker");
    return {};
#else
    const std::vector<std::string> filter{"Engine configuration", "*.xml"};
    if (save) {
        const auto chosen = pfd::save_file(caption, (directory / "engine.xml").string(), filter).result();
        if (chosen.empty()) return {};
        auto path = std::filesystem::u8path(chosen);
        if (!path.has_extension()) path += ".xml";
        return path;
    }
    const auto chosen = pfd::open_file(caption, directory.string(), filter).result();
    if (chosen.empty()) return {};
    return std::filesystem::u8path(chosen.front());
#endif
}
}

} // namespace SimulatorSandbox
