#include "gesture_.hpp"
#include <nlohmann/json.hpp>

bool parseGestureJson(const std::string &text, GestureState &out) {
    auto j = nlohmann::json::parse(text, nullptr, false);
    if (j.is_discarded() || !j.is_object()) return false;

    GestureState s;
    s.stamp = j.value("stamp", 0.0);
    s.gesture = j.value("gesture", std::string(""));
    s.raw_gesture = j.value("raw_gesture", std::string(""));
    s.present = j.value("present", false);
    s.stable = j.value("stable", false);
    s.x = j.value("x", 0.5);
    s.y = j.value("y", 0.5);
    s.bearing_rad = j.value("bearing_rad", 0.0);
    s.hold_s = j.value("hold_s", 0.0);
    out = s;
    return true;
}

std::string GestureTrigger::step(const GestureState &gs, double age_s, double max_age_s, double now_s) {
    if (age_s > max_age_s || !gs.stable || gs.gesture.empty()) {
        released_ = true;
        return "";
    }

    if (gs.gesture == last_gesture_) {
        if (require_release_ && !released_) return "";
        if ((now_s - last_fire_t_) < cooldown_s_) return "";
    }

    last_gesture_ = gs.gesture;
    last_fire_t_ = now_s;
    released_ = false;
    return gs.gesture;
}

void GestureTrigger::markDone(double now_s) {
    last_fire_t_ = now_s;
    released_ = false;
}

void GestureTrigger::reset() {
    last_gesture_.clear();
    last_fire_t_ = -1e9;
    released_ = true;
}

std::string resolveGestureAction(const std::string &gesture,
                                 const std::unordered_map<std::string, std::string> &actions) {
    if (gesture.empty()) return "none";
    auto it = actions.find(gesture);
    if (it == actions.end() || it->second.empty()) return "none";
    return it->second;
}

