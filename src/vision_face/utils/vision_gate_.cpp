#include "vision_gate_.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>

GateCmd VisionGate::parseCommand(const std::string &text) {
    std::string u = text;
    std::transform(u.begin(), u.end(), u.begin(), [](unsigned char c) { return std::toupper(c); });
    auto has = [&](const char *w) { return u.find(w) != std::string::npos; };
    if (has("PAUSE") || has("HOLD")) return GateCmd::PAUSE;
    if (has("RESUME") || has("ACTIVATE") || has("START")) return GateCmd::RESUME;
    return GateCmd::NONE;
}

int VisionGate::parseRes(const std::string &json) {
    const size_t k = json.find("\"res\"");
    if (k == std::string::npos) return -1;
    size_t i = json.find(':', k);
    if (i == std::string::npos) return -1;
    ++i;
    while (i < json.size() && std::isspace(static_cast<unsigned char>(json[i]))) ++i;
    if (i >= json.size() || !std::isdigit(static_cast<unsigned char>(json[i]))) return -1;
    return std::atoi(json.c_str() + i);
}

void VisionGate::onCommand(GateCmd c) {
    if (c == GateCmd::PAUSE) cmd_pause_ = true;
    else if (c == GateCmd::RESUME) cmd_pause_ = false;
}

void VisionGate::onGoal(double t) {
    goal_ = true; moving_seen_ = false; t_goal_ = t; t_status_ = -1e9;
}

void VisionGate::onNavStatus(int res, double t) {
    t_status_ = t;
    if (res == 1) {
        if (!goal_) { goal_ = true; t_goal_ = t; }                  // navigating without a goal_pose seen here (web UI, patrol): same hold
        moving_seen_ = true;
        return;
    }
    if (!goal_) return;
    const bool believable = moving_seen_ || t - t_goal_ > p_.start_grace_s;   // an old "finished" status can still be on the topic right after a goal
    if ((res == 3 || res == 4 || res == 6) && believable) finish(t);
}

bool VisionGate::navHold(double t) const {
    if (!p_.nav_gate) return false;
    if (goal_) {
        if (t - t_goal_ > p_.max_hold_s) return false;
        if (t_status_ >= t_goal_ && t - t_status_ > p_.status_stale_s) return false;
        return true;
    }
    return t - t_end_ < p_.release_delay_s;
}
