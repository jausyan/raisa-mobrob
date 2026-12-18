#ifndef NAV_MONITOR__HPP
#define NAV_MONITOR__HPP

#include <string>

// Decides from Reeman's nav status (res / reason / dist) whether one goal has started, arrived or failed.
// res: 6 idle/accepted, 1 moving, 3 finished (reason 0 = arrived), 4 stopped. On this firmware res=4 is ambiguous
// (dist is zeroed when a trip is stopped), so it counts as "arrived" only if the last non-zero distance was small.
enum class NavEvent { NONE, STARTED, ARRIVED, FAILED };

struct NavMonitorParams {
    double arrive_dist = 0.6;      // m
    double start_timeout = 8.0;    // s from begin() until res becomes "moving"
    double goal_timeout = 300.0;   // s from begin() until the goal must be done
    double idle_confirm = 2.0;     // s the base must report "idle" without a break before that counts as finished: the bridge makes up an idle status when one poll of the base fails
};

class NavMonitor {
public:
    explicit NavMonitor(const NavMonitorParams& p = NavMonitorParams()) : p_(p) {}

    void begin(const double t);                                   // a goal was just sent
    void reset() { active_ = false; }
    void onStatus(const int res, const int reason, const double dist);
    NavEvent step(const double t, std::string& why);              // call periodically; `why` is set on FAILED

    bool moving() const { return active_ && moving_; }
    double distance() const { return dist_now_; }

private:
    NavMonitorParams p_;
    bool active_ = false, moving_ = false;
    int res_ = 6, reason_ = 0;
    double t0_ = 0, t_move_ = 0, idle_since_ = -1.0, last_dist_ = 99.0, dist_now_ = 0;
};

#endif
