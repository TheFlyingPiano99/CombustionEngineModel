#pragma once
#include <memory>
#include <span>

namespace SimulatorSandbox {

namespace media {
// Always decode to RGBA for Vulkan uploads. Keep the source channel count
// so the terrain loader can reject non-RGB elevation tiles.
struct Image {
    int width{}, height{}, channels{};
    struct Release { void operator()(unsigned char*) const; };
    std::unique_ptr<unsigned char[], Release> pixels;
};
Image decodeImage(std::span<const unsigned char> bytes);
bool writePng(const char* path, int width, int height, const void* rgba);
}

} // namespace SimulatorSandbox
