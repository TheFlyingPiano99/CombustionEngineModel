#include "audio/radio_http.hpp"
#include <array>
#include <cstdio>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winhttp.h>
#else
#include <curl/curl.h>
#endif

namespace SimulatorSandbox::workshop_radio {
    // The station directory is community maintained. Accept only direct TLS
    // audio URLs, with normal certificate checks, no credentials or cookies.
    bool download(const std::string& url, const Download& sink) {
        if (!url.starts_with("https://") || url.find_first_of("\\\r\n\t ") != url.npos ||
            url.substr(8, url.find('/', 8) - 8).find('@') != url.npos || sink.cancelled()) return false;
#ifdef _WIN32
        struct Handle {
            HINTERNET value;
            ~Handle() { if (value) WinHttpCloseHandle(value); }
        };
        std::wstring wide(url.size(), 0);
        const auto size = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, url.data(), int(url.size()),
                                              wide.data(), int(wide.size()));
        URL_COMPONENTS parts{};
        parts.dwStructSize = sizeof(parts);
        parts.dwHostNameLength = parts.dwUrlPathLength = parts.dwExtraInfoLength = DWORD(-1);
        if (!size || !WinHttpCrackUrl(wide.data(), size, 0, &parts) || parts.nScheme != INTERNET_SCHEME_HTTPS)
        {
            std::fprintf(stderr, "WinHTTP URL parse error: %lu scheme=%d\n", GetLastError(), int(parts.nScheme));
            return false;
        }
        const std::wstring host(parts.lpszHostName, parts.dwHostNameLength);
        std::wstring path = parts.dwUrlPathLength ? std::wstring(parts.lpszUrlPath, parts.dwUrlPathLength) : L"/";
        if (parts.dwExtraInfoLength) path.append(parts.lpszExtraInfo, parts.dwExtraInfoLength);
        bool delivered = false;
        const auto attempt = [&](DWORD accessType) {
            Handle session{WinHttpOpen(L"PassingThrough/1.0", accessType,
                                       WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0)};
            const auto fail = [](const char* stage) {
                std::fprintf(stderr, "WinHTTP %s error: %lu\n", stage, GetLastError());
                return false;
            };
            if (!session.value || !WinHttpSetTimeouts(session.value, 5000, 5000, 10000, 15000)) return fail("session");
            Handle connection{WinHttpConnect(session.value, host.c_str(), parts.nPort, 0)};
            if (!connection.value) return fail("connect");
            Handle request{WinHttpOpenRequest(connection.value, L"GET", path.c_str(), nullptr, WINHTTP_NO_REFERER,
                                              WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE)};
            if (!request.value) return fail("request");
            DWORD disabled = WINHTTP_DISABLE_COOKIES | WINHTTP_DISABLE_AUTHENTICATION;
            WinHttpSetOption(request.value, WINHTTP_OPTION_DISABLE_FEATURE, &disabled, sizeof(disabled));
            // Weather JSON is tiny, and PNG/MP3 are already compressed.
            // WinHTTP's automatic decompressor can abort before the first JSON byte.
            constexpr wchar_t headers[] = L"Accept-Encoding: identity\r\nIcy-MetaData: 0\r\n";
            if (sink.cancelled()) return false;
            if (!WinHttpSendRequest(request.value, headers, DWORD(-1),
                    WINHTTP_NO_REQUEST_DATA, 0, 0, 0) ||
                (!sink.cancelled() && !WinHttpReceiveResponse(request.value, nullptr))) {
                std::fprintf(stderr, "WinHTTP send/receive error: %lu\n", GetLastError());
                return false;
            }
            if (sink.cancelled()) return false;
            DWORD code = 0, length = sizeof(code);
            if (!WinHttpQueryHeaders(request.value, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                    WINHTTP_HEADER_NAME_BY_INDEX, &code, &length, WINHTTP_NO_HEADER_INDEX) || code != 200) {
                std::fprintf(stderr, "HTTP response: %lu\n", code);
                return false;
            }
            std::array<unsigned char, 8192> bytes;
            while (!sink.cancelled()) {
                DWORD n = 0;
                if (!WinHttpReadData(request.value, bytes.data(), DWORD(bytes.size()), &n)) return fail("read");
                if (!n) return true;
                delivered = true;
                if (!sink.receive({bytes.data(), n})) break;
            }
            return false;
        };
        // Respect configured proxies first, but public weather/elevation APIs
        // must still work on machines with a stale or broken PAC setting.
        if (attempt(WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY)) return true;
        return !delivered && !sink.cancelled() && attempt(WINHTTP_ACCESS_TYPE_NO_PROXY);
#else
        struct Curl {
            CURLcode status = curl_global_init(CURL_GLOBAL_DEFAULT);
            ~Curl() { if (status == CURLE_OK) curl_global_cleanup(); }
        };
        static Curl curl;
        if (curl.status != CURLE_OK) return false;
        auto* handle = curl_easy_init();
        if (!handle) return false;
        curl_easy_setopt(handle, CURLOPT_URL, url.c_str());
        curl_easy_setopt(handle, CURLOPT_USERAGENT, "PassingThrough/1.0");
        curl_easy_setopt(handle, CURLOPT_ACCEPT_ENCODING, "");
        curl_easy_setopt(handle, CURLOPT_FAILONERROR, 1L);
        curl_easy_setopt(handle, CURLOPT_NOSIGNAL, 1L);
        curl_easy_setopt(handle, CURLOPT_FOLLOWLOCATION, 1L);
        curl_easy_setopt(handle, CURLOPT_MAXREDIRS, 5L);
#if LIBCURL_VERSION_NUM >= 0x075500
        curl_easy_setopt(handle, CURLOPT_REDIR_PROTOCOLS_STR, "https");
#else
        curl_easy_setopt(handle, CURLOPT_REDIR_PROTOCOLS, long(CURLPROTO_HTTPS));
#endif
        curl_easy_setopt(handle, CURLOPT_CONNECTTIMEOUT, 5L);
        curl_easy_setopt(handle, CURLOPT_LOW_SPEED_LIMIT, 128L);
        curl_easy_setopt(handle, CURLOPT_LOW_SPEED_TIME, 8L);
        curl_easy_setopt(handle, CURLOPT_NOPROGRESS, 0L);
        curl_easy_setopt(handle, CURLOPT_XFERINFODATA, &sink);
        curl_easy_setopt(handle, CURLOPT_XFERINFOFUNCTION,
            +[](void* data, curl_off_t, curl_off_t, curl_off_t, curl_off_t) -> int {
                return static_cast<const Download*>(data)->cancelled();
            });
        curl_easy_setopt(handle, CURLOPT_WRITEDATA, &sink);
        curl_easy_setopt(handle, CURLOPT_WRITEFUNCTION,
            +[](char* p, size_t size, size_t n, void* data) -> size_t {
                const auto& target = *static_cast<const Download*>(data);
                return target.receive({reinterpret_cast<unsigned char*>(p), size*n}) ? size*n : 0;
            });
        const auto result = curl_easy_perform(handle);
        curl_easy_cleanup(handle);
        return result == CURLE_OK;
#endif
    }
}
