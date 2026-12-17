#include "hand_trigger_.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>

namespace {
std::string upper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::toupper(c); });
    return s;
}
// value text after "key": (string without quotes, or a bare token); false when the key is missing
bool field(const std::string &j, const char *key, std::string &out) {
    const std::string k = std::string("\"") + key + "\"";
    size_t i = j.find(k);
    if (i == std::string::npos) return false;
    i = j.find(':', i + k.size());
    if (i == std::string::npos) return false;
    ++i;
    while (i < j.size() && std::isspace(static_cast<unsigned char>(j[i]))) ++i;
    if (i >= j.size()) return false;
    if (j[i] == '"') {
        const size_t e = j.find('"', i + 1);
        if (e == std::string::npos) return false;
        out = j.substr(i + 1, e - i - 1);
        return true;
    }
    size_t e = i;
    while (e < j.size() && j[e] != ',' && j[e] != '}' && !std::isspace(static_cast<unsigned char>(j[e]))) ++e;
    out = j.substr(i, e - i);
    return !out.empty();
}
}  // namespace

HandReading parseHandJson(const std::string &text) {
    HandReading r;
    std::string v;
    if (!field(text, "present", v)) return r;
    r.present = v == "true";
    if (r.present) {
        if (!field(text, "label", r.label)) return r;
        if (field(text, "confidence", v)) r.confidence = std::atof(v.c_str());
    }
    r.ok = true;
    return r;
}

HandTrigger::HandTrigger(const HandTriggerParams &p) : p_(p) { p_.target = upper(p_.target); }

bool HandTrigger::step(const HandReading &r, double t) {
    const bool match = r.ok && r.present && upper(r.label) == p_.target && r.confidence >= p_.min_conf;
    if (!match) { expire(t); return false; }
    if (!holding_) { holding_ = true; t_start_ = t; }
    t_last_ = t;
    if (t - t_start_ >= p_.hold_s) {
        holding_ = false;
        if (t >= t_ready_) { t_ready_ = t + p_.cooldown_s; return true; }   // still cooling down: the hold restarts, no event
    }
    return false;
}

void HandTrigger::expire(double t) {
    if (holding_ && t - t_last_ > p_.max_gap_s) holding_ = false;
}
