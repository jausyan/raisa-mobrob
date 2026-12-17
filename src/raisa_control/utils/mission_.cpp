#include "mission_.hpp"
#include <cmath>
#include <nlohmann/json.hpp>

namespace {
using json = nlohmann::json;

bool readWaypoint(const json& j, const char* key, Waypoint& w, std::string& err) {
    if (!j.contains(key) || !j[key].is_object()) { err = std::string("missing '") + key + "'"; return false; }
    const json& o = j[key];
    if (!o.contains("name") || !o["name"].is_string()) { err = std::string(key) + ": missing name"; return false; }
    w.name = o["name"].get<std::string>();
    if (w.name.empty() || w.name.size() > 40) { err = std::string(key) + ": name must be 1..40 characters"; return false; }
    for (const char* f : {"x", "y", "yaw"}) {
        if (!o.contains(f) || !o[f].is_number()) { err = std::string(key) + ": missing number '" + f + "'"; return false; }
        const double v = o[f].get<double>();
        if (!std::isfinite(v) || std::fabs(v) > 1000.0) { err = std::string(key) + ": '" + f + "' out of range"; return false; }
    }
    w.x = o["x"].get<double>(); w.y = o["y"].get<double>(); w.yaw = o["yaw"].get<double>();
    return true;
}
}  // namespace

bool parseMissionCommand(const std::string& text, MissionCommand& out, std::string& err) {
    json j = json::parse(text, nullptr, false);
    if (j.is_discarded() || !j.is_object()) { err = "not a JSON object"; return false; }
    MissionCommand c;
    if (!j.contains("type") || !j["type"].is_string()) { err = "missing type"; return false; }
    c.type = j["type"].get<std::string>();
    if (c.type == "delivery") {
        if (!readWaypoint(j, "sender", c.sender, err) || !readWaypoint(j, "receiver", c.receiver, err)) return false;
    } else if (c.type == "guide") {
        if (!readWaypoint(j, "dest", c.dest, err)) return false;
    } else if (c.type == "help") {
        if (!j.contains("waypoints") || !j["waypoints"].is_array() || j["waypoints"].empty() || j["waypoints"].size() > 12) {
            err = "help: 'waypoints' must be a list of 1..12 waypoints"; return false;
        }
        for (const json& o : j["waypoints"]) {
            json tmp = {{"w", o}};
            Waypoint w;
            if (!readWaypoint(tmp, "w", w, err)) return false;
            c.waypoints.push_back(w);
        }
    } else { err = "unknown type '" + c.type + "'"; return false; }
    if (j.contains("home") && !j["home"].is_null()) {
        if (!readWaypoint(j, "home", c.home, err)) return false;
        c.has_home = true;
    }
    out = c;
    return true;
}

std::string uiToJson(const UiState& s) {
    json b = json::array();
    for (const auto& x : s.buttons) b.push_back({{"id", x.id}, {"label", x.label}, {"danger", x.danger}});
    json j = {{"mission", s.mission}, {"stage", s.stage}, {"text", s.text}, {"detail", s.detail}, {"buttons", b},
              {"step", s.step}, {"steps", s.steps}, {"dist", s.dist}, {"timeout_left", s.timeout_left}, {"stamp", s.stamp}};
    return j.dump();
}
