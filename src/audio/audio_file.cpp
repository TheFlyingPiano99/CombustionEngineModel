#include "audio/audio_file.hpp"
#include "audio/workshop_radio.hpp"
#include <algorithm>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <memory>

#define DR_WAV_NO_STDIO
#define DR_WAV_IMPLEMENTATION
#include <dr_wav.h>
#define DR_MP3_NO_STDIO
#define DR_MP3_IMPLEMENTATION
#include <dr_mp3.h>
#define STB_VORBIS_NO_STDIO
#include <stb_vorbis.c>

namespace SimulatorSandbox {

namespace workshop_radio {
AudioFile loadAudio(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    const auto size = static_cast<std::streamoff>(input.tellg());
    if (size <= 0 || size > INT_MAX) return {};
    std::vector<unsigned char> bytes(static_cast<std::size_t>(size));
    input.seekg(0);
    if (!input.read(reinterpret_cast<char*>(bytes.data()), size)) return {};

    AudioFile result;
    auto ext = path.extension().string();
    std::ranges::transform(ext, ext.begin(), [](unsigned char ch) { return char(std::tolower(ch)); });
    if (ext == ".wav") {
        drwav wav{};
        if (!drwav_init_memory(&wav, bytes.data(), bytes.size(), nullptr)) return {};
        const std::unique_ptr<drwav, decltype(&drwav_uninit)> close(&wav, drwav_uninit);
        result = {wav.sampleRate, wav.channels, wav.bitsPerSample};
        std::int16_t buffer[4096];
        if (!wav.channels || wav.channels > std::size(buffer)) return {};
        while (const auto n = drwav_read_pcm_frames_s16(&wav, std::size(buffer)/wav.channels, buffer))
            result.samples.insert(result.samples.end(), buffer, buffer + n*wav.channels);
    } else if (ext == ".mp3") {
        drmp3_config config{};
        drmp3_uint64 frames = 0;
        auto* pcm = drmp3_open_memory_and_read_pcm_frames_s16(bytes.data(), bytes.size(), &config, &frames, nullptr);
        if (!pcm) return {};
        const auto release = [](short* p) { drmp3_free(p, nullptr); };
        const std::unique_ptr<short, decltype(release)> owner(pcm, release);
        result = {config.sampleRate, config.channels, 16, {pcm, pcm + frames*config.channels}};
    } else if (ext == ".ogg") {
        int channels = 0, rate = 0;
        short* pcm = nullptr;
        const int frames = stb_vorbis_decode_memory(bytes.data(), int(size), &channels, &rate, &pcm);
        const std::unique_ptr<short, decltype(&std::free)> owner(pcm, std::free);
        if (frames <= 0 || channels <= 0 || rate <= 0) return {};
        result = {unsigned(rate), unsigned(channels), 16, {pcm, pcm + std::size_t(frames)*channels}};
    }
    return result;
}

std::vector<std::int16_t> decode(const std::filesystem::path& path) {
    auto audio = loadAudio(path);
    if (audio.rate < 1000 || !audio.channels || audio.samples.empty()) return {};
    auto& pcm = audio.samples;
    const auto frames = pcm.size() / audio.channels;
    if (audio.channels > 1) {
        for (std::size_t i = 0; i < frames; ++i) {
            int sum = 0;
            for (unsigned c = 0; c < audio.channels; ++c) sum += pcm[i*audio.channels + c];
            pcm[i] = std::int16_t(sum / int(audio.channels));
        }
        pcm.resize(frames);
    }
    if (audio.rate == Receiver::sampleRate) return std::move(pcm);
    const double step = double(audio.rate) / Receiver::sampleRate;
    std::vector<std::int16_t> output(std::size_t(frames / step));
    for (std::size_t i = 0; i < output.size(); ++i) {
        const double pos = i * step;
        const auto j = std::size_t(pos);
        output[i] = std::int16_t(std::lerp(double(pcm[j]), double(pcm[std::min(j+1, frames-1)]), pos-j));
    }
    return output;
}
}

} // namespace SimulatorSandbox
