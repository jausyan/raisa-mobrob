#include "http_.hpp"
#include <curl/curl.h>

static size_t sink(char* p, size_t s, size_t n, void* u){
    static_cast<std::string*>(u)->append(p, s * n);
    return s * n;
}

Http::Http(std::string base_url) : base_(std::move(base_url)) {}

void Http::globalInit(){ curl_global_init(CURL_GLOBAL_DEFAULT); }
void Http::globalCleanup(){ curl_global_cleanup(); }

std::optional<json> Http::get(const std::string& path, long timeout_ms){
    return perform(path, nullptr, timeout_ms);
}

std::optional<json> Http::post(const std::string& path, const json& body, long timeout_ms){
    return perform(path, &body, timeout_ms);
}

std::optional<json> Http::perform(const std::string& path, const json* body, long timeout_ms){
    CURL* h = curl_easy_init();
    if (!h) return std::nullopt;
    std::string url = base_ + path, resp, payload;
    curl_slist* hdr = nullptr;
    curl_easy_setopt(h, CURLOPT_URL, url.c_str());
    curl_easy_setopt(h, CURLOPT_WRITEFUNCTION, &sink);
    curl_easy_setopt(h, CURLOPT_WRITEDATA, &resp);
    curl_easy_setopt(h, CURLOPT_TIMEOUT_MS, timeout_ms);
    curl_easy_setopt(h, CURLOPT_CONNECTTIMEOUT_MS, 500L);
    curl_easy_setopt(h, CURLOPT_NOSIGNAL, 1L);
    if (body) {
        payload = body->dump();
        hdr = curl_slist_append(hdr, "Content-Type: application/json");
        curl_easy_setopt(h, CURLOPT_HTTPHEADER, hdr);
        curl_easy_setopt(h, CURLOPT_POSTFIELDS, payload.c_str());
    }
    CURLcode rc = curl_easy_perform(h);
    long code = 0;
    curl_easy_getinfo(h, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdr);
    curl_easy_cleanup(h);
    if (rc != CURLE_OK || code != 200) return std::nullopt;
    json j = json::parse(resp, nullptr, false);
    if (j.is_discarded()) return json::object();
    return j;
}
