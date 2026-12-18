#ifndef GESTURE__HPP
#define GESTURE__HPP

#include <string>
#include <unordered_map>

/// Stabilized hand-gesture reading published on topic `vision/gesture` (std_msgs/String JSON).
struct GestureState {
    double stamp{0.0};
    std::string gesture;       // stabilized gesture ("open_palm", "fist", "point", "victory", or "")
    std::string raw_gesture;   // latest unsmoothed gesture
    bool present{false};
    bool stable{false};
    double x{0.5};
    double y{0.5};
    double bearing_rad{0.0};   // + = robot's left (ROS yaw convention)
    double hold_s{0.0};
};

/// Parse a JSON message from `vision/gesture`. Returns false on invalid JSON or non-object.
bool parseGestureJson(const std::string &text, GestureState &out);

/// Edge-trigger + cooldown gate so holding a gesture executes its task once without re-firing.
class GestureTrigger {
public:
    GestureTrigger(double cooldown_s = 3.0, bool require_release = true)
        : cooldown_s_(cooldown_s), require_release_(require_release) {}

    /// Returns the gesture name to dispatch, or "" if nothing should trigger right now.
    std::string step(const GestureState &gs, double age_s, double max_age_s, double now_s);

    /// Call when a triggered task finishes so cooldown starts after task completion.
    void markDone(double now_s);

    void reset();

private:
    double cooldown_s_;
    bool require_release_;
    std::string last_gesture_;
    double last_fire_t_{-1e9};
    bool released_{true};
};

/// Look up the configured task name for a gesture (returns "none" when unmapped).
std::string resolveGestureAction(const std::string &gesture,
                                 const std::unordered_map<std::string, std::string> &actions);

#endif

