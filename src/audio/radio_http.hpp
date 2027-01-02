#pragma once
#include <functional>
#include <span>
#include <stop_token>
#include <string>

namespace SimulatorSandbox::workshop_radio {
    using Bytes = std::span<const unsigned char>;
    struct Download {
        std::function<bool()> cancelled;
        std::function<bool(Bytes)> receive;
    };
    bool download(const std::string& url, const Download& sink);

    inline bool downloadLimited(const std::string& url, std::string& body,std::size_t limit,
                                std::stop_token token={}) {
        body.clear();
        return workshop_radio::download(url, {
            [token] { return token.stop_requested(); },
            [&body,limit](workshop_radio::Bytes bytes) {
                if (body.size() + bytes.size() > limit) return false;
                body.append(reinterpret_cast<const char*>(bytes.data()), bytes.size());
                return true;
            }});
    }
}
