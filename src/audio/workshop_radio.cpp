#include "common/paths.hpp"
#include "audio/workshop_radio.hpp"
#include "audio/dialogue_voice.hpp"
#include "audio/radio_stream.hpp"

#include <raylib.h>
#include <chrono>
#include <fstream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>
#include "audio/engine_audio_synthesis.hpp"
#include "audio/vehicle_engine_sound.hpp"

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

        // Overlap the last second with the first. Different loop lengths keep
        // the waterfront and workshop from repeating together.
        class Ambience {
            std::vector<std::int16_t> pcm;
            std::size_t cursor = 0, overlap = 0;
            float gain = 0;
            spatial::Voice voice{Receiver::sampleRate};
        public:
            Ambience(const std::filesystem::path& path, float rms) : pcm(decode(path)) {
                if (pcm.size() < 2 * Receiver::sampleRate) { pcm.clear(); return; }
                overlap = Receiver::sampleRate;
                double energy = 0;
                for (double sample : pcm) energy += sample * sample;
                gain = rms / float(std::max(1., std::sqrt(energy / pcm.size())));
            }
            void place(const spatial::Listener& l, spatial::Point p) { voice.place(l, p); }
            spatial::Stereo process(float level) {
                if (pcm.empty()) return {};
                float sample = pcm[cursor];
                const auto join = pcm.size() - overlap;
                if (cursor >= join) {
                    const auto i = cursor - join;
                    sample = std::lerp(sample, float(pcm[i]), float(i) / overlap);
                }
                if (++cursor == pcm.size()) cursor = overlap;
                return voice.process(level * gain * sample);
            }
        };
    }

    struct Player::Impl {
        struct Controls {
            bool on = false, audible = false;
            float frequency = 950, supply = 0, volume = 1;
            spatial::Listener listener;
            float ambience = 0;
            workshop::SpeechCue speech;
            bool live = false, isFM = false;
            Location position;
            spatial::LaunchSound launch;
            tire_audio::Frame tires{};
            spatial::WinchSound winch{};
            tire_audio::SplashFrame splashes{};
            spatial::TrafficSounds traffic{};
            std::chrono::steady_clock::time_point updated{};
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
            std::array<Playlist, am.local.size()> playlists;
            std::array<std::size_t, am.local.size()> next{};
            std::optional<std::size_t> station;
            std::vector<std::int16_t> track;
            std::size_t cursor = 0;
            bool wasOn = false, playing = false, wasLive = false, wasFM = false;
            auto lastState = RadioStream::State::off;
            const auto ambient = engine_paths::resources() / "assets/ambience";
            Ambience harbor(ambient / "harbor.mp3", .058f), shop(ambient / "metalshop.mp3", .032f);
            static_assert(Receiver::sampleRate==tire_audio::sampleRate);
            tire_audio::Mixer tires(ambient / "tires",decode);
            const auto drum=decode(ambient/"winch-motor.wav"),snap=decode(ambient/"winch-snap.wav");
            spatial::Voice recovery(Receiver::sampleRate);
            size_t crack=snap.size();
            unsigned breaks=0;
            float windGain=0,windTarget=0,windPitch=1,pitchTarget=1;
            // Keep the steady centre of the motor take and overlap the seam.
            constexpr int fade=Receiver::sampleRate/5;
            double head=fade;
            const auto winchSample=[&] {
                float value=crack<snap.size() ? snap[crack++]/24000.f : 0.f;
                windGain+=.002f*(windTarget-windGain);
                if(windGain>.00001f && drum.size()>6*fade) {
                    windPitch+=.001f*(pitchTarget-windPitch);
                    const auto end=drum.size()-2*fade;
                    const auto i=size_t(head);
                    const auto read=[&](size_t pos) {
                        return std::lerp(float(drum[pos]),float(drum[pos+1]),float(head-i));
                    };
                    float v=read(i);
                    if(i>=end-fade) v=std::lerp(v,read(i-(end-2*fade)),float(head-(end-fade))/fade);
                    value+=windGain*v/32768.f;
                    head+=windPitch;
                    if(head>=end) head-=end-2*fade;
                }
                return recovery.process(value);
            };
            float ambientGain = 0, targetGain = 0;
            spatial::Voice speaker(Receiver::sampleRate), engineer(Receiver::sampleRate);
            static_assert(Receiver::sampleRate==vehicle_audio::Feed::rate);
            vehicle_audio::Mixer vehicle;
            spatial::LaunchSound active;
            bool frameSuspended=false;
            spatial::Listener ear;
            // Only ambient traffic uses the approximate exhaust cadence.
            // Keep phase and spatial delay attached to a car, not its rank
            // in the nearest-three list as two cars pass the listener.
            struct RoadVoice {
                spatial::Voice sound{Receiver::sampleRate};
                std::uint64_t id=0;
                float phase=0,hz=0,targetHz=0,gain=0,target=0;
                spatial::Stereo sample() {
                    if(!target && gain<.00001f) { id=0; return sound.process(0); }
                    hz+=.002f*(targetHz-hz);
                    gain+=.002f*(target-gain);
                    phase+=hz/Receiver::sampleRate;
                    phase-=std::floor(phase);
                    const float x=6.2831853f*phase,wave=std::sin(x);
                    return sound.process(gain*(wave*(1.9f-1.2f*wave*wave)+.55f*std::sin(2*x)+.28f*std::sin(4*x)));
                }
            };
            std::array<RoadVoice,std::tuple_size_v<spatial::TrafficSounds>> motors{};
            DialogueVoice voice(Receiver::sampleRate);
            spatial::Room room(Receiver::sampleRate);
            std::array<float, Receiver::sampleRate / 100> block{};
            std::array<std::int16_t, 2 * block.size()> stereo{};
            const auto playBlock = [&] {
                std::size_t index = 0;
                vehicle.render(ear,active,frameSuspended);
                fresh=vehicle.measured;
                bridged=vehicle.replayed;
                dropped=vehicle.overwritten;
                missing=vehicle.unfilled;
                for (float value : block) {
                    ambientGain += .001f * (targetGain - ambientGain);
                    auto mix = cabinet(speaker.process(value));
                    mix += harbor.process(ambientGain);
                    mix += shop.process(ambientGain);
                    mix += engineer.process(voice.sample());
                    for(auto& motor:motors) mix+=motor.sample();
                    auto ears = room.process(mix);
                    ears += vehicle.output[index/2];
                    ears += tires.process();
                    ears += winchSample();
                    for (float ear : {ears.left, ears.right})
                        stereo[index++] = static_cast<std::int16_t>(32767 * std::clamp(ear, -1.f, 1.f));
                }
                output->write(stereo.data(), block.size());
            };
            AudioOutput::prioritizeMixer();
            while (!stop.stop_requested()) {
                Controls current;
                {
                    const std::scoped_lock lock(mutex);
                    current = controls;
                }
                const bool powered = current.on && current.audible && current.supply > .35f;
                const bool switched = current.live != wasLive || current.isFM != wasFM;
                if (switched || powered != wasOn) {
                    receiver = {};
                    station.reset();
                    track.clear();
                    cursor = 0;
                    lastState = RadioStream::State::off;
                    report({});
                    if (powered && !current.live) {
                        const auto& local = band(current.isFM).local;
                        for (std::size_t i = 0; i < playlists.size(); ++i)
                            playlists[i] = tracksIn(directory / std::to_string(local[i]));
                        if (!current.isFM) {
                            const auto loose = tracksIn(directory);
                            playlists[1].insert(playlists[1].end(), loose.begin(), loose.end());
                        }
                        next.fill(0);
                    }
                    wasOn = powered;
                    wasLive = current.live;
                    wasFM = current.isFM;
                }
                const auto online = stream.read(powered && current.live ? std::optional{current.position} : std::nullopt,
                                                current.isFM, current.frequency, block);
                speaker.place(current.listener, current.listener.radio);
                engineer.place(current.listener, current.listener.engineer);
                voice.setCue(current.speech);
                ear=current.listener;
                active=current.audible ? current.launch : spatial::LaunchSound{};
                const auto sinceFrame=std::chrono::steady_clock::now()-current.updated;
                frameSuspended=sinceFrame>=std::chrono::milliseconds(100) && sinceFrame<std::chrono::minutes(2);
                for(auto& motor:motors) motor.target=0;
                if(current.audible) for(const auto& src:current.traffic) if(src.id) {
                    auto it=std::ranges::find(motors,src.id,&RoadVoice::id);
                    if(it==motors.end()) it=std::ranges::find(motors,0,&RoadVoice::id);
                    if(it==motors.end()) continue; // wait for the departing voice to fade
                    if(!it->id) it->hz=src.firingHz;
                    it->id=src.id;
                    it->sound.place(current.listener,src.position);
                    it->targetHz=src.firingHz;
                    it->target=src.gain*(.13f+.24f*src.load);
                }
                tires.update(current.listener,current.audible ? current.tires : tire_audio::Frame{},
                             current.audible ? current.splashes : tire_audio::SplashFrame{});
                const auto& w=current.winch;
                const bool broken=w.breaks!=breaks;
                breaks=w.breaks;
                if(current.audible && (w.running || broken)) recovery.place(current.listener,w.position);
                if(!current.audible) crack=snap.size();
                else if(broken) crack=0;
                windTarget=current.audible && w.running ? .84f+.65f*w.load : 0.f;
                pitchTarget=std::clamp(.50f+3.6f*w.rate,.5f,1.3f);
                harbor.place(current.listener, current.listener.quay);
                shop.place(current.listener, current.listener.bench);
                targetGain = current.audible ? current.ambience : 0;
                if (!current.audible) {
                    if (playing) {
                        for (auto& sample : block) sample = current.volume * receiver.process(0, 0, 0);
                        if (output) playBlock();
                        output.reset();
                        receiver = {};
                        playing = false;
                    }
                    std::this_thread::sleep_for(20ms);
                    continue;
                }
                if (!output) {
                    output.emplace(Receiver::sampleRate, 0.10);
                    if (!output->isOpen()) throw std::runtime_error("no audio output device is available");
                }
                playing = true;
                if (!powered) {
                    for (auto& sample : block) sample = current.volume * receiver.process(0, 0, 0);
                    playBlock();
                    continue;
                }
                if (current.live) {
                    using State = RadioStream::State;
                    if (online.state != lastState) {
                        lastState = online.state;
                        switch (lastState) {
                        case State::scanning: report("SCANNING STATIONS"); break;
                        case State::retrying: report("OFFLINE - RETRYING"); break;
                        case State::buffering: report("BUFFERING"); break;
                        case State::playing: report("LIVE"); break;
                        default: report("NO SIGNAL"); break;
                        }
                    }
                    for (auto& sample : block)
                        sample = current.volume * receiver.process(online.strength ? sample : 0, online.strength,
                                                                   current.supply, current.isFM);
                    playBlock();
                    continue;
                }
                const auto signal = reception(current.frequency, current.isFM);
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
                    sample = current.volume * receiver.process(
                        music, hasMusic ? signal.strength : 0.0f, current.supply, current.isFM);
                }
                playBlock();
            }
        }

        std::filesystem::path directory;
        mutable std::mutex mutex;
        Controls controls;
        std::string status;
        RadioStream stream;
        std::atomic<std::uint64_t> fresh{},bridged{},dropped{},missing{};
        std::jthread worker;
    };

    Player::Player(std::filesystem::path directory) : impl(std::make_unique<Impl>(std::move(directory))) {
        std::error_code error;
        std::filesystem::create_directories(impl->directory, error);
        if (error) impl->report("Radio music folder: " + error.message());
    }
    Player::~Player() = default;
    Player::ExhaustStats Player::exhaustStats() const {
        return {impl->fresh.load(),impl->bridged.load(),impl->dropped.load(),impl->missing.load()};
    }
    void Player::update(bool on, bool audible, float frequency_kHz, float supply, float volume,
                        spatial::Listener listener, float ambience, workshop::SpeechCue speech,
                        bool live, bool isFM, Location location, spatial::LaunchSound launch,
                        const tire_audio::Frame& tires, spatial::WinchSound winch,
                        const tire_audio::SplashFrame& splashes, spatial::TrafficSounds traffic) {
        const std::scoped_lock lock(impl->mutex);
        impl->controls = {on, audible, frequency_kHz, supply, volume, listener, ambience, speech,
                          live, isFM, location, launch, tires, winch, splashes, traffic,std::chrono::steady_clock::now()};
    }
    Dial Player::directory(Location receiver) const { return impl->stream.directory(receiver); }
    std::string Player::message() const {
        const std::scoped_lock lock(impl->mutex);
        return impl->status;
    }
}
