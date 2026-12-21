#include "audio/radio_http.hpp"
#include <array>
#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <winhttp.h>
#else
#include <curl/curl.h>
#endif

namespace workshop_radio {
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
            return false;
        const std::wstring host(parts.lpszHostName, parts.dwHostNameLength);
        std::wstring path = parts.dwUrlPathLength ? std::wstring(parts.lpszUrlPath, parts.dwUrlPathLength) : L"/";
        if (parts.dwExtraInfoLength) path.append(parts.lpszExtraInfo, parts.dwExtraInfoLength);
        Handle session{WinHttpOpen(L"CombustionEngineModel/1.0", WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY,
                                   WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0)};
        if (!session.value || !WinHttpSetTimeouts(session.value, 3000, 3500, 4000, 6000)) return false;
        Handle connection{WinHttpConnect(session.value, host.c_str(), parts.nPort, 0)};
        if (!connection.value) return false;
        Handle request{WinHttpOpenRequest(connection.value, L"GET", path.c_str(), nullptr, WINHTTP_NO_REFERER,
                                          WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE | WINHTTP_FLAG_ESCAPE_DISABLE)};
        if (!request.value) return false;
        DWORD disabled = WINHTTP_DISABLE_COOKIES | WINHTTP_DISABLE_AUTHENTICATION;
        WinHttpSetOption(request.value, WINHTTP_OPTION_DISABLE_FEATURE, &disabled, sizeof(disabled));
        DWORD compression = WINHTTP_DECOMPRESSION_FLAG_GZIP | WINHTTP_DECOMPRESSION_FLAG_DEFLATE;
        WinHttpSetOption(request.value, WINHTTP_OPTION_DECOMPRESSION, &compression, sizeof(compression));
        if (sink.cancelled() || !WinHttpSendRequest(request.value, L"Icy-MetaData: 0\r\n", DWORD(-1),
                WINHTTP_NO_REQUEST_DATA, 0, 0, 0) || !WinHttpReceiveResponse(request.value, nullptr)) return false;
        DWORD code = 0, length = sizeof(code);
        if (!WinHttpQueryHeaders(request.value, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                WINHTTP_HEADER_NAME_BY_INDEX, &code, &length, WINHTTP_NO_HEADER_INDEX) || code != 200) return false;
        std::array<unsigned char, 8192> bytes;
        while (!sink.cancelled()) {
            DWORD n = 0;
            if (!WinHttpReadData(request.value, bytes.data(), DWORD(bytes.size()), &n)) return false;
            if (!n) return true;
            if (!sink.receive({bytes.data(), n})) break;
        }
        return false;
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
        curl_easy_setopt(handle, CURLOPT_USERAGENT, "CombustionEngineModel/1.0");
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
