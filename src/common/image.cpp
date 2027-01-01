#include "common/image.hpp"
#include <climits>
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

namespace SimulatorSandbox {

namespace media {
void Image::Release::operator()(unsigned char* pixels) const { stbi_image_free(pixels); }

Image decodeImage(std::span<const unsigned char> bytes) {
    Image image;
    if (!bytes.empty() && bytes.size() <= INT_MAX)
        image.pixels.reset(stbi_load_from_memory(bytes.data(), int(bytes.size()),
            &image.width, &image.height, &image.channels, STBI_rgb_alpha));
    return image;
}

bool writePng(const char* path, int width, int height, const void* rgba) {
    return stbi_write_png(path, width, height, 4, rgba, 0) != 0;
}
}

} // namespace SimulatorSandbox
