#pragma once
#include <functional>
#include <span>
#include <string>

namespace workshop_radio {
    using Bytes = std::span<const unsigned char>;
    struct Download {
        std::function<bool()> cancelled;
        std::function<bool(Bytes)> receive;
    };
    bool download(const std::string& url, const Download& sink);
}
