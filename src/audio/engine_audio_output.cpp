// Platform audio backends for AudioOutput (see engine_audio_synthesis.hpp).
#include "audio/engine_audio_synthesis.hpp"
#include <cstdio>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#elif defined(ENGINE_AUDIO_USE_ALSA)
#include <alsa/asoundlib.h>
#endif

namespace SimulatorSandbox {

namespace {
    std::atomic<std::uint64_t> deviceUnderruns{0};
    std::atomic<bool> measureOutput{false};
}

void AudioOutput::measurePlayback(bool enabled) {
    measureOutput.store(enabled,std::memory_order_relaxed);
}

std::uint64_t AudioOutput::underruns() {
    return deviceUnderruns.load(std::memory_order_relaxed);
}

namespace spatial {
    namespace {
        struct Measurement { int degrees; std::int16_t pcm[2][128]; };
        #include "audio/kemar.inc"
    }

    Voice::Filter Voice::response(float azimuth, float elevation, unsigned rate) {
        const float row = std::clamp(elevation / 10 + 4, 0.f, 13.f);
        const int low = int(row);
        const float angle = std::abs(azimuth);
        Filter result;
        int offset = 0;
        for (int i = 0; i < low; ++i) offset += counts[i];
        for (int i = low; i <= std::min(low + 1, 13); ++i) {
            const auto* begin = measurements + offset;
            offset += counts[i];
            const float weight = 1 - std::abs(row - i);
            if (weight == 0) continue;
            const auto* end = measurements + offset;
            const auto* b = std::min(end - 1, std::lower_bound(begin, end, angle,
                [](const Measurement& m, float x) { return m.degrees < x; }));
            const auto* a = b == begin ? b : b - 1;
            const float t = a == b ? 0 : std::clamp((angle - a->degrees) / (b->degrees - a->degrees), 0.f, 1.f);
            // Compact measurements cover the right hemisphere. Mirror the
            // ears on the left. The radio runs at half the engine sample rate.
            for (int ear = 0; ear < 2; ++ear) {
                auto& out = (ear == 0) != (azimuth < 0) ? result.left : result.right;
                const auto coefficient = [&](int n) {
                    if (n < 0 || n >= 128) return 0.f;
                    return std::lerp(float(a->pcm[ear][n]), float(b->pcm[ear][n]), t);
                };
                const float ratio = 44100.f / rate;
                for (int k = 0; k < taps; ++k) {
                    const float x = k * ratio;
                    const int n = int(x);
                    if (n >= 128) break;
                    const auto value = [&](int j) {
                        if (rate >= 44100) return coefficient(j);
                        return .25f * (coefficient(j-1) + 2 * coefficient(j) + coefficient(j+1));
                    };
                    out[k] += weight * ratio / 32768.f * std::lerp(value(n), value(n+1), x - n);
                }
            }
        }
        return result;
    }
}

#if defined(_WIN32)

/*
    WinMM waveOut: a ring of blocks; writing waits until the device has finished playing the oldest one. The device
    is a jitter buffer: it stays paused until primeBlocks blocks are queued, and pauses again to refill whenever it
    runs dry, so a late chunk causes one gap instead of a stutter on every block.
*/
struct AudioOutput::Implementation {
    static constexpr std::size_t blockCount = 8;
    static constexpr std::size_t primeBlocks = 6;   // 75% reserve and two free refill blocks

    HWAVEOUT device = nullptr;
    HANDLE blockDone = nullptr;
    std::array<WAVEHDR, blockCount> headers{};
    std::array<std::vector<std::int16_t>, blockCount> blocks;
    std::size_t current = 0;
    std::size_t fill = 0;
    std::size_t blockSize = 0;
    const unsigned rate;
    std::uint64_t dropouts = 0;
    // Measure final, gain-adjusted WinMM blocks without recording audio.
    std::uint64_t frames{},clipped{};
    double energy{};
    int peak{},joinStep{},insideStep{},last[2]{};
    bool paused = false;
    bool open = false;

    Implementation(unsigned sampleRate_Hz, double bufferLatency_s) : rate(sampleRate_Hz) {
        blockSize = std::max<std::size_t>(
            64, static_cast<std::size_t>(sampleRate_Hz * bufferLatency_s / blockCount));
        WAVEFORMATEX format{};
        format.wFormatTag = WAVE_FORMAT_PCM;
        format.nChannels = 2;
        format.nSamplesPerSec = sampleRate_Hz;
        format.wBitsPerSample = 16;
        format.nBlockAlign = static_cast<WORD>(format.nChannels * format.wBitsPerSample / 8);
        format.nAvgBytesPerSec = format.nSamplesPerSec * format.nBlockAlign;

        blockDone = CreateEventW(nullptr, FALSE, FALSE, nullptr);
        if (!blockDone) {
            return;
        }
        if (waveOutOpen(&device, WAVE_MAPPER, &format, reinterpret_cast<DWORD_PTR>(blockDone), 0, CALLBACK_EVENT)
            != MMSYSERR_NOERROR) {
            CloseHandle(blockDone);
            blockDone = nullptr;
            return;
        }
        for (std::size_t i = 0; i < blockCount; ++i) {
            blocks[i].assign(2 * blockSize, 0);
            headers[i].lpData = reinterpret_cast<LPSTR>(blocks[i].data());
            headers[i].dwBufferLength = static_cast<DWORD>(2 * blockSize * sizeof(std::int16_t));
            waveOutPrepareHeader(device, &headers[i], sizeof(WAVEHDR));
            headers[i].dwFlags |= WHDR_DONE; // free until first queued
        }
        waveOutPause(device);
        paused = true;
        open = true;
    }

    void fadeBlock(bool fadeIn) {
        const auto frames=fill/2;
        const auto ramp=std::min(frames,std::max(std::size_t(1),std::size_t(rate/200)));
        for(std::size_t i=0;i<ramp;++i) {
            const double x=double(i)/ramp;
            const auto frame=fadeIn ? i : frames-1-i;
            for(int c=0;c<2;++c) {
                auto& sample=blocks[current][2*frame+c];
                sample=std::int16_t(sample*x*x*(3-2*x));
            }
        }
    }

    ~Implementation() {
        if (!open) {
            return;
        }
        // The mixer can stop long before the window and terrain workers
        // finish shutting down. Never restart a drained device to play an
        // old partial block. If playback is still active, taper its tail.
        if (fill && (paused || blocksInFlight())) {
            fadeBlock(false);
            submit();
        }
        if (paused) {
            waveOutRestart(device);   // play out what is still being primed
        }
        for (auto& header : headers) {
            while (!(header.dwFlags & WHDR_DONE)) {
                WaitForSingleObject(blockDone, 100);
            }
        }
        waveOutReset(device);
        for (auto& header : headers) {
            waveOutUnprepareHeader(device, &header, sizeof(WAVEHDR));
        }
        waveOutClose(device);
        CloseHandle(blockDone);
        if(frames) std::fprintf(stderr,
            "[pcm] hz=%u frames=%llu rms=%.6f peak=%d clipped=%llu max_join_step=%d max_inside_step=%d\n",
            rate,static_cast<unsigned long long>(frames),std::sqrt(energy/(2.*frames))/32768.,peak,
            static_cast<unsigned long long>(clipped),joinStep,insideStep);
        // Report off the refill path. The engine and the workshop use
        // separate devices, so a healthy exhaust queue can mask a dry mix.
        if(dropouts) std::fprintf(stderr,"[audio] %u Hz waveOut stream, %llu underruns\n",
            rate,static_cast<unsigned long long>(dropouts));
    }

    void waitUntilFree(WAVEHDR& header) {
        // The event is auto-reset and signalled per finished block, so re-check the flag after every wake-up.
        while (!(header.dwFlags & WHDR_DONE)) {
            WaitForSingleObject(blockDone, INFINITE);
        }
    }

    std::size_t blocksInFlight() const {
        return static_cast<std::size_t>(std::count_if(headers.begin(), headers.end(), [](const WAVEHDR& header) {
            return !(header.dwFlags & WHDR_DONE);
        }));
    }

    void submit() {
        if (!paused && blocksInFlight() == 0) {
            // The device ran dry: hold the new audio back until the buffer is primed again.
            deviceUnderruns.fetch_add(1, std::memory_order_relaxed);
            ++dropouts;
            // Restart from silence after a real gap. Preserve stereo phase.
            fadeBlock(true);
            waveOutPause(device);
            paused = true;
        }
        if(measureOutput.load(std::memory_order_relaxed)) {
            for(std::size_t i=0;i<fill;++i) {
                const int value=blocks[current][i];
                energy+=double(value)*value;
                peak=std::max(peak,std::abs(value));
                clipped+=std::abs(value)>=32767;
                if(frames || i>=2) {
                    auto& step=i<2 ? joinStep : insideStep;
                    step=std::max(step,std::abs(value-last[i%2]));
                }
                last[i%2]=value;
            }
            frames+=fill/2;
        }
        WAVEHDR& header = headers[current];
        header.dwBufferLength = static_cast<DWORD>(fill * sizeof(std::int16_t));
        header.dwFlags &= ~static_cast<DWORD>(WHDR_DONE);
        waveOutWrite(device, &header, sizeof(WAVEHDR));
        current = (current + 1) % blockCount;
        fill = 0;
        if (paused && blocksInFlight() >= primeBlocks) {
            waveOutRestart(device);
            paused = false;
        }
    }

    std::size_t queuedSamples() const {
        // Partial blocks have not been submitted to waveOut yet. Counting
        // them hides starvation while the mixer is still assembling a block.
        std::size_t queued = 0;
        for (const auto& header : headers) {
            if (!(header.dwFlags & WHDR_DONE)) {
                queued += header.dwBufferLength / sizeof(std::int16_t);
            }
        }
        return queued / 2;
    }

    std::size_t targetQueuedSamples() const { return primeBlocks * blockSize; }

    void write(const std::int16_t* samples, std::size_t count) {
        count *= 2; // frames to interleaved samples
        while (count > 0) {
            if (fill == 0) {
                waitUntilFree(headers[current]);
            }
            auto& block = blocks[current];
            const std::size_t copied = std::min(count, block.size() - fill);
            std::copy(samples, samples + copied, block.begin() + static_cast<std::ptrdiff_t>(fill));
            fill += copied;
            samples += copied;
            count -= copied;
            if (fill == block.size()) {
                submit();
            }
        }
    }
};

#elif defined(ENGINE_AUDIO_USE_ALSA)

// ALSA: snd_pcm_writei blocks once the configured latency worth of audio is queued; playback starts (and restarts
// after an underrun) once the buffer is full.
struct AudioOutput::Implementation {
    snd_pcm_t* device = nullptr;
    snd_pcm_uframes_t bufferSize = 0;
    bool open = false;

    Implementation(unsigned sampleRate_Hz, double bufferLatency_s) {
        if (snd_pcm_open(&device, "default", SND_PCM_STREAM_PLAYBACK, 0) < 0) {
            device = nullptr;
            return;
        }
        const auto latency_us = static_cast<unsigned>(bufferLatency_s * 1e6);
        if (snd_pcm_set_params(device, SND_PCM_FORMAT_S16, SND_PCM_ACCESS_RW_INTERLEAVED, 2, sampleRate_Hz, 1,
                               latency_us) < 0) {
            snd_pcm_close(device);
            device = nullptr;
            return;
        }
        snd_pcm_uframes_t periodSize = 0;
        if (snd_pcm_get_params(device, &bufferSize, &periodSize) < 0) {
            bufferSize = static_cast<snd_pcm_uframes_t>(sampleRate_Hz * bufferLatency_s);
        }
        open = true;
    }

    std::size_t queuedSamples() const {
        const snd_pcm_sframes_t available = snd_pcm_avail_update(device);
        if (available < 0 || static_cast<snd_pcm_uframes_t>(available) >= bufferSize) {
            return 0;
        }
        return static_cast<std::size_t>(bufferSize - static_cast<snd_pcm_uframes_t>(available));
    }

    std::size_t targetQueuedSamples() const { return std::max<std::size_t>(1, bufferSize * 6 / 10); }

    ~Implementation() {
        if (open) {
            snd_pcm_drain(device);
            snd_pcm_close(device);
        }
    }

    void write(const std::int16_t* samples, std::size_t count) {
        while (count > 0) {
            const snd_pcm_sframes_t written = snd_pcm_writei(device, samples, static_cast<snd_pcm_uframes_t>(count));
            if (written < 0) {
                // Recover from underruns (simulation slower than real time) and suspends.
                if (written == -EPIPE) deviceUnderruns.fetch_add(1, std::memory_order_relaxed);
                if (snd_pcm_recover(device, static_cast<int>(written), 1) < 0) {
                    return;
                }
                continue;
            }
            samples += 2 * written;
            count -= static_cast<std::size_t>(written);
        }
    }
};

#else

// No audio backend on this platform/build: samples are discarded.
struct AudioOutput::Implementation {
    bool open = false;
    Implementation(unsigned, double) {}
    void write(const std::int16_t*, std::size_t) {}
    std::size_t queuedSamples() const { return 0; }
    std::size_t targetQueuedSamples() const { return 1; }
};

#endif

void AudioOutput::prioritizeMixer() {
#if defined(_WIN32)
    SetThreadPriority(GetCurrentThread(),THREAD_PRIORITY_ABOVE_NORMAL);
#endif
}

AudioOutput::AudioOutput(unsigned sampleRate_Hz, double bufferLatency_s)
    : implementation(std::make_unique<Implementation>(sampleRate_Hz, bufferLatency_s)),
      master(sampleRate_Hz), seam(sampleRate_Hz) {}

AudioOutput::~AudioOutput() = default;

bool AudioOutput::isOpen() const { return implementation->open; }

void AudioOutput::write(std::int16_t* samples, std::size_t count) {
    if (implementation->open) {
        master.apply(samples, count);
        seam.apply(samples,count);
        implementation->write(samples, count);
    }
}

std::size_t AudioOutput::getQueuedSamples() const {
    return implementation->open ? implementation->queuedSamples() : 0;
}

std::size_t AudioOutput::getTargetQueuedSamples() const {
    return std::max<std::size_t>(1, implementation->targetQueuedSamples());
}

} // namespace SimulatorSandbox
