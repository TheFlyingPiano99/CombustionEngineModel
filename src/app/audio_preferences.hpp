#pragma once
#include "audio/audio_presets.hpp"
#include "audio/radio_stations.hpp"
#include "electrical/workshop_power.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>

namespace SimulatorSandbox {

struct AudioPreferences {
    float master = .8f, ambience = 1;
    bool muted = false, tipVortex = true, propwash = true;
    double buffer = .1;
    std::size_t ceiling = defaultAudioSampleRate;
    bool live = false, powered = false;
    float radioVolume = WorkshopPower{}.volume;
    workshop_radio::Location location;
    workshop_radio::Tuning tuning;
    bool operator==(const AudioPreferences&) const = default;

    static AudioPreferences load(const std::filesystem::path& path) {
        std::error_code error;
        if (std::filesystem::file_size(path, error) > 4096 || error) return {};
        std::ifstream in(path);
        in.imbue(std::locale::classic());
        AudioPreferences p;
        std::string version;
        if (!(in >> version >> p.master >> p.ambience >> p.muted >> p.tipVortex >> p.propwash
                 >> p.buffer >> p.ceiling >> p.live >> p.powered >> p.radioVolume
                 >> p.location.latitude >> p.location.longitude >> p.tuning.tuned[0] >> p.tuning.tuned[1])
            || version != "WORKSHOP-AUDIO-1" || p.ceiling >= audioSampleRates_Hz.size()
            || std::ranges::find(bufferSizes_s, p.buffer) == bufferSizes_s.end()
            || !(p.master >= 0 && p.master <= 1 && p.ambience >= 0 && p.ambience <= 1 &&
                 p.radioVolume >= 0 && p.radioVolume <= 1 && std::abs(p.location.latitude) <= 90 &&
                 std::abs(p.location.longitude) <= 180)) return {};
        for (int source : {0, 1}) {
            if (!(in >> p.tuning.useFM[source])) return {};
            for (bool fm : {false, true}) {
                auto& f = p.tuning.frequency[source][fm];
                const auto& scale = workshop_radio::band(fm);
                if (!(in >> f) || !(f >= scale.low && f <= scale.high)) return {};
            }
        }
        for (auto& name : p.tuning.station)
            if (!(in >> std::quoted(name)) || name.size() > 256) return {};
        return p;
    }

    bool save(const std::filesystem::path& path) const {
        auto temp = path;
        temp += ".tmp";
        std::ofstream out(temp, std::ios::trunc);
        out.imbue(std::locale::classic());
        out << std::setprecision(std::numeric_limits<double>::max_digits10)
            << "WORKSHOP-AUDIO-1\n" << master << ' ' << ambience << ' ' << muted << ' ' << tipVortex
            << ' ' << propwash << ' ' << buffer << ' ' << ceiling << '\n'
            << live << ' ' << powered << ' ' << radioVolume << ' ' << location.latitude << ' '
            << location.longitude << ' ' << tuning.tuned[0] << ' ' << tuning.tuned[1] << '\n';
        for (int source : {0, 1})
            out << tuning.useFM[source] << ' ' << tuning.frequency[source][0] << ' '
                << tuning.frequency[source][1] << '\n';
        for (const auto& name : tuning.station) out << std::quoted(name) << '\n';
        out.close();
        if (!out) return false;
        std::error_code error;
        std::filesystem::rename(temp, path, error);
        return !error;
    }
};

} // namespace SimulatorSandbox
