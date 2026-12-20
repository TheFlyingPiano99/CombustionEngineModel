#include "audio/workshop_radio.hpp"

#include <raylib.h>
#include <chrono>
#include <fstream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>
#include "audio/engine_audio_synthesis.hpp"

namespace workshop_radio {
    namespace {
        using Playlist = std::vector<std::filesystem::path>;

        std::string extensionOf(const std::filesystem::path& path) {
            auto ext = path.extension().string();
            std::ranges::transform(ext, ext.begin(), [](char c) { return c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : c; });
            return ext;
        }

        Playlist tracksIn(const std::filesystem::path& folder) {
            Playlist tracks;
            if (!std::filesystem::exists(folder)) return tracks;
            for (const auto& entry : std::filesystem::directory_iterator(folder)) {
                if (!entry.is_regular_file()) continue;
                const auto ext = extensionOf(entry.path());
                if (ext == ".wav" || ext == ".ogg" || ext == ".mp3") tracks.push_back(entry.path());
            }
            std::ranges::sort(tracks);
            return tracks;
        }

        std::vector<std::int16_t> decode(const std::filesystem::path& path) {
            std::ifstream input(path, std::ios::binary | std::ios::ate);
            const auto size = static_cast<std::streamoff>(input.tellg());
            if (size <= 0 || size > std::numeric_limits<int>::max()) return {};
            std::vector<unsigned char> file(static_cast<std::size_t>(size));
            input.seekg(0);
            if (!input.read(reinterpret_cast<char*>(file.data()), size)) return {};
            const auto ext = extensionOf(path);
            struct TrackWave {
                Wave wave;
                ~TrackWave() { if (wave.data) UnloadWave(wave); }
            } track{LoadWaveFromMemory(ext.c_str(), file.data(), static_cast<int>(file.size()))};
            auto& wave = track.wave;
            if (!wave.data || !wave.frameCount) return {};
            WaveFormat(&wave, Receiver::sampleRate, 16, 1);
            if (!wave.data || !wave.frameCount || wave.sampleRate != Receiver::sampleRate ||
                wave.sampleSize != 16 || wave.channels != 1) return {};
            const auto* pcm = static_cast<const std::int16_t*>(wave.data);
            return {pcm, pcm + wave.frameCount};
        }
    }

    struct Player::Impl {
        struct Controls {
            bool on = false, audible = false;
            float frequency = 950, supply = 0, volume = 1;
        };

        explicit Impl(std::filesystem::path path) : directory(std::move(path)), worker([this](std::stop_token stop) {
            try {
                play(stop);
            } catch (const std::exception& e) {
                report(std::string("Radio: ") + e.what());
            }
        }) {}

        void report(std::string text) {
            const std::scoped_lock lock(mutex);
            status = std::move(text);
        }

        void play(std::stop_token stop) {
            using namespace std::chrono_literals;
            std::optional<AudioOutput> output;
            Receiver receiver;
            std::array<Playlist, stationFrequencies_kHz.size()> playlists;
            std::array<std::size_t, stationFrequencies_kHz.size()> next{};
            std::optional<std::size_t> station;
            std::vector<std::int16_t> track;
            std::size_t cursor = 0;
            bool wasOn = false, playing = false;
            std::array<std::int16_t, Receiver::sampleRate / 100> block{};
            while (!stop.stop_requested()) {
                Controls current;
                {
                    const std::scoped_lock lock(mutex);
                    current = controls;
                }
                if (!current.on) {
                    wasOn = false;
                } else if (!wasOn) {
                    std::filesystem::create_directories(directory);
                    for (std::size_t i = 0; i < playlists.size(); ++i) {
                        playlists[i] = tracksIn(directory / std::to_string(stationFrequencies_kHz[i]));
                    }
                    const auto loose = tracksIn(directory);
                    playlists[1].insert(playlists[1].end(), loose.begin(), loose.end());
                    next.fill(0);
                    station.reset();
                    track.clear();
                    wasOn = true;
                    report({});
                }
                if (!current.audible || !current.on) {
                    if (playing) {
                        for (auto& sample : block) sample = static_cast<std::int16_t>(32767 * receiver.process(0, 0, 0));
                        if (output) output->write(block.data(), block.size());
                        output.reset();
                        receiver = {};
                        playing = false;
                    }
                    std::this_thread::sleep_for(20ms);
                    continue;
                }
                if (!output) {
                    output.emplace(Receiver::sampleRate, 0.08);
                    if (!output->isOpen()) throw std::runtime_error("no audio output device is available");
                }
                playing = true;
                const auto signal = reception(current.frequency);
                const auto tuned = signal.strength > 0 ? std::optional{signal.station} : std::nullopt;
                if (tuned != station) {
                    track.clear();
                    cursor = 0;
                    station = tuned;
                    report(station && playlists[*station].empty() ? "NO TRACKS AT THIS STATION" : "");
                }
                if (station && cursor == track.size() && !playlists[*station].empty()) {
                    auto& entries = playlists[*station];
                    auto& index = next[*station];
                    index %= entries.size();
                    track = decode(entries[index]);
                    cursor = 0;
                    if (track.empty()) {
                        report("Radio cannot read " + entries[index].filename().string());
                        entries.erase(entries.begin() + index);
                    } else {
                        ++index;
                        report({});
                    }
                }
                for (auto& sample : block) {
                    const bool hasMusic = cursor < track.size();
                    const float music = hasMusic ? track[cursor++] / 32768.0f : 0.0f;
                    sample = static_cast<std::int16_t>(32767 * current.volume * receiver.process(
                        music, hasMusic ? signal.strength : 0.0f, current.supply));
                }
                output->write(block.data(), block.size());
            }
        }

        std::filesystem::path directory;
        mutable std::mutex mutex;
        Controls controls;
        std::string status;
        std::jthread worker;
    };

    Player::Player(std::filesystem::path directory) : impl(std::make_unique<Impl>(std::move(directory))) {
        std::error_code error;
        std::filesystem::create_directories(impl->directory, error);
        if (error) impl->report("Radio music folder: " + error.message());
    }
    Player::~Player() = default;
    void Player::update(bool on, bool audible, float frequency_kHz, float supply, float volume) {
        const std::scoped_lock lock(impl->mutex);
        impl->controls = {on, audible, frequency_kHz, supply, volume};
    }
    std::string Player::message() const {
        const std::scoped_lock lock(impl->mutex);
        return impl->status;
    }
}
