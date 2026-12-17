#include "nav_monitor_.hpp"

void NavMonitor::begin(const double t){
    active_ = true; moving_ = false;
    t0_ = t; last_dist_ = 99.0; dist_now_ = 0.0; idle_since_ = -1.0;
}

void NavMonitor::onStatus(const int res, const int reason, const double dist){
    res_ = res; reason_ = reason;
    if (dist > 0.0) { last_dist_ = dist; dist_now_ = dist; }
}

NavEvent NavMonitor::step(const double t, std::string& why){
    if (!active_) return NavEvent::NONE;
    if (!moving_) {                                               // ignore stale terminal states from the previous goal
        if (res_ == 1) { moving_ = true; t_move_ = t; return NavEvent::STARTED; }
        if (res_ == 6 && reason_ != 0) { active_ = false; why = "Reeman refused the goal, reason=" + std::to_string(reason_); return NavEvent::FAILED; }
        if (t - t0_ > p_.start_timeout) { active_ = false; why = "navigation did not start"; return NavEvent::FAILED; }
        return NavEvent::NONE;
    }
    if (res_ == 3 && reason_ == 0) { active_ = false; return NavEvent::ARRIVED; }
    if (res_ == 3) { active_ = false; why = "navigation failed (reason=" + std::to_string(reason_) + ")"; return NavEvent::FAILED; }
    const bool idle = res_ == 6 && reason_ == 0 && t - t_move_ > 2.0;
    if (idle) { if (idle_since_ < 0.0) idle_since_ = t; } else idle_since_ = -1.0;   // one dropped poll shows up as a single idle sample: not the end
    if (res_ == 4 || (idle && t - idle_since_ >= p_.idle_confirm)) {         // stopped, or status stayed idle: the base is done
        active_ = false;
        if (last_dist_ < p_.arrive_dist) return NavEvent::ARRIVED;
        why = (res_ == 4 ? "cancelled / blocked, " : "navigation ended ") + std::to_string(last_dist_) + " m from the goal";
        return NavEvent::FAILED;
    }
    if (t - t0_ > p_.goal_timeout) { active_ = false; why = "timeout"; return NavEvent::FAILED; }
    return NavEvent::NONE;
}
