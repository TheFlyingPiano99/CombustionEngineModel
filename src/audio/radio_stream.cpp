#include "audio/radio_stream.hpp"
#include "audio/workshop_radio.hpp"
#include <chrono>
#include <cstring>

// Use the frame API privately: raylib also links its own copy of dr_mp3.
#define DRMP3_API static
#define DRMP3_PRIVATE static
#define DR_MP3_NO_STDIO
#define DR_MP3_IMPLEMENTATION
#include <dr_mp3.h>

namespace workshop_radio {
    namespace {
        using namespace std::chrono_literals;
        constexpr unsigned rate = Receiver::sampleRate;

        // A transport chunk can end anywhere in a frame. Keep lookahead for
        // sync and preserve the bit reservoir and fractional clock across reads.
        class Decoder {
            drmp3dec decoder{};
            std::vector<unsigned char> pending;
            int missing = 0, phase = 0;
            float low = 0, filtered = 0;
        public:
            Decoder() { drmp3dec_init(&decoder); }
            bool feed(Bytes bytes, std::vector<float>& output) {
                pending.insert(pending.end(), bytes.begin(), bytes.end());
                output.clear();
                std::size_t offset = 0;
                while (pending.size() - offset >= 4096) {
                    const int available = int(pending.size() - offset);
                    drmp3dec_frame_info info{};
                    std::array<drmp3_int16, DRMP3_MAX_SAMPLES_PER_FRAME> samples;
                    int count = drmp3dec_decode_frame(&decoder, pending.data() + offset, available, samples.data(), &info);
                    if (!count) {
                        const int skip = std::clamp(info.frame_bytes, 1, available - 1536);
                        if ((missing += skip) > 128 * 1024) return false;
                        offset += skip;
                        continue;
                    }
                    missing = 0;
                    offset += info.frame_bytes;
                    const float alpha = 1 - std::exp(-2 * 3.141593f * 7800 / info.sample_rate);
                    for (int i = 0; i < count; ++i) {
                        const auto* p = &samples[i * info.channels];
                        const float mono = (p[0] + p[info.channels - 1]) / 65536.f;
                        const float previous = filtered;
                        low += alpha * (mono - low);
                        filtered += alpha * (low - filtered);
                        phase += rate;
                        while (phase >= info.sample_rate) {
                            phase -= info.sample_rate;
                            output.push_back(std::lerp(filtered, previous, float(phase) / rate));
                        }
                    }
                }
                pending.erase(pending.begin(), pending.begin() + offset);
                return true;
            }
        };
    }

    RadioStream::RadioStream(Fetch get) : fetch(std::move(get)), pcm(3 * rate), worker([this]{ run(); }) {}

    RadioStream::~RadioStream() {
        std::scoped_lock lock(mutex);
        stopping = true;
        changed.notify_all();
    }

    Dial RadioStream::directory(std::optional<Location> receiver) const {
        std::scoped_lock lock(mutex);
        if (receiver && *receiver != scanned) return {};
        return stations;
    }

    RadioStream::Signal RadioStream::read(std::optional<Location> position, bool isFM, float frequency,
                                          std::span<float> block) {
        std::scoped_lock lock(mutex);
        if (position && *position != scanned) stations.reset();
        Reception signal{};
        std::string_view target;
        if (position && stations) {
            const auto& list = stations->stations(isFM);
            signal = reception(frequency, isFM, &list);
            if (signal.strength > 0) target = list[signal.station].url;
        }
        if (position != enabled || target != url) {
            enabled = position;
            url = target;
            ++generation;
            head = queued = 0;
            playing = retrying = false;
            changed.notify_all();
        }
        if (!enabled) return {State::off};
        if (!stations) return {retrying ? State::retrying : State::scanning};
        if (url.empty()) return {State::staticOnly};
        if (queued >= rate / 3) playing = true;
        if (!playing || queued < block.size()) {
            playing = false;
            return {retrying ? State::retrying : State::buffering};
        }
        for (auto& sample : block) {
            sample = pcm[head];
            head = (head + 1) % pcm.size();
        }
        queued -= block.size();
        const float strength = isFM ? std::min(1.f, 2 * signal.strength) : signal.strength;
        return {State::playing, strength};
    }

    void RadioStream::run() {
        std::unique_lock lock(mutex);
        unsigned mirror = 0;
        Catalog catalog; // re-rank locally when the receiver moves
        while (!stopping) {
            changed.wait(lock, [&]{ return stopping || (enabled && (!stations || !url.empty())); });
            if (stopping) break;
            const auto ticket = generation;
            const auto stale = [&]{ return stopping || generation != ticket; };
            // Do not open a connection for every station passed while dragging.
            if (changed.wait_for(lock, 250ms, stale)) continue;
            const auto position = *enabled;
            const auto stream = url;
            lock.unlock();
            const auto cancelled = [&]{ std::scoped_lock guard(mutex); return stale(); };
            Dial found;
            if (stream.empty()) {
                if (catalog.empty()) {
                    std::string xml;
                    constexpr const char* servers[]{"de1", "at1", "de2"};
                    const std::string endpoint = std::string("https://") + servers[mirror++ % std::size(servers)] +
                        ".api.radio-browser.info/xml/stations/search?has_geo_info=true&hidebroken=true&codec=MP3&limit=100000";
                    const bool ok = fetch(endpoint, {cancelled, [&](Bytes data) {
                        if (cancelled() || xml.size() + data.size() > 64 * 1024 * 1024) return false;
                        xml.append(reinterpret_cast<const char*>(data.data()), data.size());
                        return true;
                    }});
                    if (ok && !cancelled()) catalog = parseCatalog(xml);
                }
                if (!catalog.empty() && !cancelled()) {
                    auto result = discover(catalog, position);
                    if (!result.am.empty() || !result.fm.empty()) found = std::make_shared<Directory>(std::move(result));
                }
            } else {
                Decoder decoder;
                std::vector<float> output;
                fetch(stream, {cancelled, [&](Bytes data) {
                    if (cancelled() || !decoder.feed(data, output)) return false;
                    std::scoped_lock guard(mutex);
                    if (stale()) return false;
                    // Some servers send a large initial burst. Bound latency
                    // by dropping only the oldest samples on overflow.
                    for (float sample : output) {
                        pcm[(head + queued) % pcm.size()] = sample;
                        if (queued == pcm.size()) head = (head + 1) % pcm.size();
                        else ++queued;
                    }
                    if (!output.empty()) retrying = false;
                    return true;
                }});
            }
            lock.lock();
            if (stale()) continue;
            if (found) {
                stations = std::move(found);
                scanned = position;
                retrying = false;
                continue;
            }
            retrying = true;
            changed.wait_for(lock, stream.empty() ? 5s : 3s, stale);
        }
    }
}
