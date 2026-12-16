#ifndef HTTP__HPP
#define HTTP__HPP

#include <optional>
#include <string>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

// Minimal blocking HTTP/JSON client (libcurl). One curl handle per call => thread-safe.
// A reply is "ok" only for HTTP 200; a 200 with a non-json body yields an empty json object.
class Http {
public:
    explicit Http(std::string base_url);

    std::optional<json> get(const std::string& path, long timeout_ms = 500);
    std::optional<json> post(const std::string& path, const json& body, long timeout_ms = 500);

    const std::string& baseUrl() const { return base_; }

    // call once per process (curl_global_init / cleanup)
    static void globalInit();
    static void globalCleanup();

private:
    std::optional<json> perform(const std::string& path, const json* body, long timeout_ms);
    std::string base_;
};

#endif
