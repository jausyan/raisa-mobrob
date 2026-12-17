#ifndef VISION_GATE__HPP
#define VISION_GATE__HPP

#include <string>

/**
 * Keeps vision_face off the base while the robot navigates (no ROS in here, so it is unit-tested).
 *
 * vision_face (autonomous) drives the base with its own turn / move commands. Those fight a navigation goal, so while the base
 * navigates the vision is held: it neither moves nor stops the base (a stop would interrupt the navigation). Two inputs:
 *   - the navigation itself: a goal on `goal_pose` (or reeman/nav_status = moving) holds the vision until the status says the goal
 *     finished, then `release_delay_s` later it is released and aligns to the face (the "last alignment") by itself;
 *   - a text command on `vision_face/command`, e.g. "NAV-GO:VISION-PAUSE" / "NAV-DONE:VISION-RESUME" (any text with PAUSE / RESUME in it).
 * The vision drives only when neither holds. The plain `vision_face/pause` topic keeps working on top of this.
 */
struct GateParams {
    bool nav_gate = true;            // false: only the commands count
    double release_delay_s = 1.0;    // after the goal finished, wait this long (the base settles) before the vision may drive
    double start_grace_s = 6.0;      // a finish report is only believed once the base was seen moving, or this long after the goal
    double max_hold_s = 600.0;       // never hold longer than this for one goal (a lost status must not freeze the vision for ever)
    double status_stale_s = 5.0;     // nav status silent this long after the goal started = the bridge is gone, release
};

enum class GateCmd { NONE, PAUSE, RESUME };

class VisionGate {
public:
    explicit VisionGate(const GateParams &p = GateParams()) : p_(p) {}

    // "...PAUSE..." / "...HOLD..." -> PAUSE, "...RESUME..." / "...ACTIVATE..." / "...START..." -> RESUME (case-insensitive, PAUSE wins), else NONE
    static GateCmd parseCommand(const std::string &text);
    // "res" of a reeman/nav_status JSON ({"res":1,"reason":0,"dist":2.0}); -1 when absent
    static int parseRes(const std::string &json);

    void onCommand(GateCmd c);
    void onGoal(double t);                       // a goal was sent to the base
    void onNavStatus(int res, double t);         // res: 6 idle/accepted, 1 moving, 3 finished, 4 stopped
    bool navHold(double t) const;
    bool commandHold() const { return cmd_pause_; }
    bool paused(double t) const { return cmd_pause_ || navHold(t); }
    const char *reason(double t) const { return cmd_pause_ ? "COMMAND" : navHold(t) ? "NAV" : "OPEN"; }

private:
    void finish(double t) { goal_ = false; t_end_ = t; }
    GateParams p_;
    bool cmd_pause_ = false;
    bool goal_ = false, moving_seen_ = false;
    double t_goal_ = 0.0, t_end_ = -1e9, t_status_ = -1e9;
};

#endif
