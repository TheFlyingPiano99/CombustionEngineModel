// Platform audio backends for AudioOutput (see engine_audio_synthesis.hpp).
#include "engine_audio_synthesis.hpp"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>

// WinMM waveOut: a ring of blocks; writing waits until the device has finished playing the oldest one.
struct AudioOutput::Implementation {
    static constexpr std::size_t blockCount = 4;

    HWAVEOUT device = nullptr;
    HANDLE blockDone = nullptr;
    std::array<WAVEHDR, blockCount> headers{};
    std::array<std::vector<std::int16_t>, blockCount> blocks;
    std::size_t current = 0;
    std::size_t fill = 0;
    bool open = false;

    Implementation(unsigned sampleRate_Hz, double bufferLatency_s) {
        const auto blockSize = std::max<std::size_t>(
            64, static_cast<std::size_t>(sampleRate_Hz * bufferLatency_s / blockCount));
        WAVEFORMATEX format{};
        format.wFormatTag = WAVE_FORMAT_PCM;
        format.nChannels = 1;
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
            blocks[i].assign(blockSize, 0);
            headers[i].lpData = reinterpret_cast<LPSTR>(blocks[i].data());
            headers[i].dwBufferLength = static_cast<DWORD>(blockSize * sizeof(std::int16_t));
            waveOutPrepareHeader(device, &headers[i], sizeof(WAVEHDR));
            headers[i].dwFlags |= WHDR_DONE; // free until first queued
        }
        open = true;
    }

    ~Implementation() {
        if (!open) {
            return;
        }
        if (fill > 0) {
            submit();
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
    }

    void waitUntilFree(WAVEHDR& header) {
        // The event is auto-reset and signalled per finished block, so re-check the flag after every wake-up.
        while (!(header.dwFlags & WHDR_DONE)) {
            WaitForSingleObject(blockDone, INFINITE);
        }
    }

    void submit() {
        WAVEHDR& header = headers[current];
        header.dwBufferLength = static_cast<DWORD>(fill * sizeof(std::int16_t));
        header.dwFlags &= ~static_cast<DWORD>(WHDR_DONE);
        waveOutWrite(device, &header, sizeof(WAVEHDR));
        current = (current + 1) % blockCount;
        fill = 0;
    }

    void write(const std::int16_t* samples, std::size_t count) {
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
#include <alsa/asoundlib.h>

// ALSA: snd_pcm_writei blocks once the configured latency worth of audio is queued.
struct AudioOutput::Implementation {
    snd_pcm_t* device = nullptr;
    bool open = false;

    Implementation(unsigned sampleRate_Hz, double bufferLatency_s) {
        if (snd_pcm_open(&device, "default", SND_PCM_STREAM_PLAYBACK, 0) < 0) {
            device = nullptr;
            return;
        }
        const auto latency_us = static_cast<unsigned>(bufferLatency_s * 1e6);
        if (snd_pcm_set_params(device, SND_PCM_FORMAT_S16, SND_PCM_ACCESS_RW_INTERLEAVED, 1, sampleRate_Hz, 1,
                               latency_us) < 0) {
            snd_pcm_close(device);
            device = nullptr;
            return;
        }
        open = true;
    }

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
                if (snd_pcm_recover(device, static_cast<int>(written), 1) < 0) {
                    return;
                }
                continue;
            }
            samples += written;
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
};

#endif

AudioOutput::AudioOutput(unsigned sampleRate_Hz, double bufferLatency_s)
    : implementation(std::make_unique<Implementation>(sampleRate_Hz, bufferLatency_s)) {}

AudioOutput::~AudioOutput() = default;

bool AudioOutput::isOpen() const { return implementation->open; }

void AudioOutput::write(const std::int16_t* samples, std::size_t count) {
    if (implementation->open) {
        implementation->write(samples, count);
    }
}
