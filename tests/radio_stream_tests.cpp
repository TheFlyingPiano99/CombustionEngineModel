#include "audio/radio_stream.hpp"
#include "audio/audio_file.hpp"
#include "app/audio_preferences.hpp"
#include "audio/workshop_radio.hpp"
#include <atomic>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace SimulatorSandbox;

using namespace workshop_radio;
using namespace std::chrono_literals;

namespace {
    void require(bool ok, const char* message) {
        if (!ok) throw std::runtime_error(message);
    }

    std::string fixture() {
        return R"(<result>
          <station name="FM 97.5" geo_lat="48" geo_long="19" lastcheckok="1" codec="MP3" url_resolved="https://far/"/>
          <station name="Local 97,5" geo_lat="47.5" geo_long="19.04" lastcheckok="1" codec="MP3" url_resolved="https://near/"/>
          <station name="AM 810" geo_lat="47" geo_long="19" lastcheckok="1" codec="MP3" url_resolved="https://am/"/>
          <station name="No carrier" geo_lat="46" geo_long="19" lastcheckok="1" codec="MP3" url_resolved="https://other/"/>
          <station name="Bad" geo_lat="47" geo_long="19" lastcheckok="0" codec="MP3" url_resolved="https://bad/"/>
          <station name="No coordinates" lastcheckok="1" codec="MP3" url_resolved="https://unknown/"/>
          <station name="Playlist" geo_lat="47" geo_long="19" lastcheckok="1" codec="MP3" hls="1" url_resolved="https://list/"/>
        </result>)";
    }

    void preferencesRoundTrip(std::shared_ptr<Directory> dial) {
        const auto path = std::filesystem::current_path() /
            ("audio-test-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".cfg");
        require(AudioPreferences::load(path) == AudioPreferences{}, "missing settings use defaults");
        Tuner off;
        off.select(true, nullptr);
        off.turn(0, 3);
        Tuner powered;
        powered.restore(off.settings());
        powered.select(true, dial);
        require(powered.frequency() == 97800, "retain a manual frequency set before discovery");
        powered.toggleBand();
        require(powered.frequency() == 810, "auto-tune the untouched band independently");
        Tuner tuning;
        tuning.turn(0, 3);
        tuning.toggleBand();
        tuning.turn(0, -2);
        tuning.select(true, dial);
        tuning.turn(0, -1);
        tuning.toggleBand();
        tuning.turn(.001f, 0);
        AudioPreferences p;
        p.master = .37f;
        p.ambience = .6f;
        p.muted = true;
        p.tipVortex = p.propwash = false;
        p.buffer = .075;
        p.ceiling = 2;
        p.live = p.powered = true;
        p.location = {48.237, -12.912};
        p.tuning = tuning.settings();
        require(p.save(path), "save audio settings");
        p.radioVolume = .93f;
        require(p.save(path), "replace existing audio settings");
        const auto saved = AudioPreferences::load(path);
        require(saved == p, "restore audio settings and all four dial memories");
        Tuner restored;
        restored.restore(saved.tuning);
        restored.select(saved.live, nullptr);
        restored.select(saved.live, dial);
        require(!restored.isFM() && restored.frequency() == tuning.frequency(), "retain AM detuning after restart");
        restored.toggleBand();
        require(restored.frequency() == dial->fm.back().frequency, "scan must not override saved live station");
        auto moved = std::make_shared<Directory>(*dial);
        moved->fm.back().frequency = 90800;
        restored.restore(saved.tuning);
        restored.select(true, moved);
        restored.toggleBand();
        require(restored.frequency() == 90800, "find saved virtual station at its new frequency");
        restored.select(false, moved);
        require(restored.isFM() && restored.frequency() == 97300, "restore simulated FM");
        restored.toggleBand();
        require(restored.frequency() == 980, "restore simulated AM");
        p.master = 9;
        require(p.save(path) && AudioPreferences::load(path) == AudioPreferences{}, "reject out-of-range volume");
        std::ofstream(path) << "WORKSHOP-AUDIO-1\n0.25";
        require(AudioPreferences::load(path) == AudioPreferences{}, "ignore partial settings");
        std::filesystem::remove(path);

        const auto distant = cabinet({.04f, -.02f}), close = cabinet({.95f, -.475f});
        require(distant.left > .09f && close.left < .73f && close.right == -.5f*close.left,
                "gain at distance, with linked peak protection nearby");
    }

    void offline(const char* path) {
        auto xml = fixture();
        const auto d = discover(parseCatalog(xml), {});
        require(d.am.size() == 1 && d.am[0].frequency == 810, "AM band and carrier");
        require(d.fm.size() == 2 && d.fm.front().url == "https://near/" && d.fm.back().assigned,
                "closest co-channel, valid and assigned FM stations");
        xml = fixture();
        require(discover(parseCatalog(xml), {48,19}).fm.front().url == "https://far/", "location changes station selection");
        require(reception(97500, true, &d.fm).strength == 1 && reception(97560, true, &d.fm).strength == 0,
                "FM tuning width");
        Tuner tuner;
        auto dial = std::make_shared<Directory>(d);
        preferencesRoundTrip(dial);
        tuner.select(true, dial);
        require(tuner.isFM() && tuner.frequency() == 97500, "start at nearest FM station");
        tuner.turn(0, -1);
        require(tuner.frequency() == d.fm.back().frequency, "wheel seeks the next live carrier");
        tuner.toggleBand();
        require(!tuner.isFM() && tuner.frequency() == 810, "band switch selects nearest AM");
        tuner.select(false, dial);
        require(!tuner.channels() && tuner.frequency() == 950, "simulated dial is isolated");
        tuner.select(true, dial);
        tuner.toggleBand();
        require(tuner.frequency() == d.fm.back().frequency, "band and source changes preserve tuning");
        std::ifstream input(path, std::ios::binary);
        std::vector<unsigned char> mp3(std::istreambuf_iterator<char>(input), {});
        require(mp3.size() > 32768, "missing MP3 test data");
        const auto local = decode(path);
        require(local.size() > Receiver::sampleRate &&
                std::ranges::any_of(local, [](auto s) { return s != 0; }),
                "Local MP3 should decode into non-silent mono receiver samples");
        std::atomic<int> requests = 0;
        RadioStream stream([&](const std::string& url, const Download& sink) {
            ++requests;
            if (url.contains("radio-browser")) {
                auto data = fixture();
                return sink.receive({reinterpret_cast<const unsigned char*>(data.data()), data.size()});
            }
            if (url != "https://near/") return false;
            for (std::size_t offset = 0; offset + 377 < mp3.size(); offset += 377)
                if (!sink.receive({mp3.data() + offset, 377})) return false;
            return true;
        });
        std::array<float, 240> block{};
        using State = RadioStream::State;
        require(stream.read({}, true, 97500, block).state == State::off && !requests, "offline when disabled");
        double energy = 0;
        for (int i = 0; i < 400 && energy < .001; ++i) {
            const auto signal = stream.read(Location{}, true, 97500, block);
            if (signal.state == State::playing)
                for (auto v : block) energy += v*v;
            std::this_thread::sleep_for(5ms);
        }
        require(requests == 2 && energy >= .001, "decode fragmented MP3 into non-silent mixer blocks");
        require(stream.read(Location{}, false, 810, block).state == State::buffering, "drop FM samples on AM");
        require(stream.read(Location{}, true, 97500, block).state == State::buffering, "discard stale PCM on retune");
        require(stream.read(Location{}, true, 99000, block).state == State::staticOnly, "between carriers");
        require(stream.read({}, true, 97500, block).state == State::off, "disconnect on power or mode change");
        std::this_thread::sleep_for(350ms);
        require(requests == 2, "do not contact stations passed while tuning");
        require(!stream.directory(Location{48,19}),"A new workshop must not inherit the previous directory");
        stream.read(Location{48,19}, true, 99000, block);
        for (int i = 0; i < 200 && !stream.directory(); ++i) std::this_thread::sleep_for(5ms);
        require(stream.directory() && stream.directory()->fm.front().url == "https://far/" && requests == 2,
                "moving the receiver reuses the downloaded catalog");
    }

    void live() {
        RadioStream stream;
        std::array<float, 240> block{};
        for (int i = 0; !stream.directory() && i < 900; ++i) {
            stream.read(Location{}, true, 87550, block);
            std::this_thread::sleep_for(50ms);
        }
        const auto dial = stream.directory();
        require(dial && !dial->fm.empty() && !dial->am.empty(), "no live stations found");
        std::cout << "Available: " << dial->fm.size() << " FM, " << dial->am.size() << " AM\n";
        for (bool isFM : {true, false}) {
            bool heard = false;
            int attempts = 0;
            for (const auto& channel : dial->stations(isFM)) {
                if (++attempts > 6) break;
                std::cout << "Tuning " << channel.frequency << " kHz: " << channel.name << std::endl;
                double energy = 0;
                int consecutiveBlocks = 0;
                for (int i = 0; i < 1000; ++i) {
                    const auto signal = stream.read(Location{}, isFM, float(channel.frequency), block);
                    if (signal.state == RadioStream::State::retrying) break;
                    if (signal.strength > 0) {
                        ++consecutiveBlocks;
                        for (auto sample : block) energy += sample*sample;
                    } else {
                        consecutiveBlocks = 0;
                        energy = 0;
                    }
                    if (consecutiveBlocks >= 200 && energy > .01) { heard = true; break; }
                    std::this_thread::sleep_for(10ms);
                }
                if (heard) { std::cout << "Decoded two seconds of uninterrupted, non-silent PCM\n"; break; }
            }
            require(heard, "no non-silent live stream");
        }
    }
}

int main(int argc, char** argv) {
    try {
        require(argc == 2, "expected MP3 fixture or --live");
        if (std::string_view(argv[1]) == "--live") live();
        else offline(argv[1]);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
