#ifndef BASE_CMD__HPP
#define BASE_CMD__HPP

#include <algorithm>
#include <cmath>

// The base runs /cmd/turn (angle) and /cmd/move (distance) itself, with its own velocity ramp. Safety clamps for what ROS may ask.
// ROS side (Vector3Stamped): x = signed value (turn: degrees, + = left; move: centimetres, + = forward), y = speed (turn: rad/s argument of
// the SDK, move: m/s). x = 0 means STOP.
// The base answers 400 "Request body is not correct" to a non-integer angle / distance (measured), so both are sent as whole degrees / cm.
struct BaseCmdLimits {
    double max_turn_deg = 60.0;     // per command
    double max_turn_speed = 0.6;    // SDK "speed" argument (0.5 -> ~55 deg/s measured)
    double max_move_cm = 30.0;      // per command
    double max_move_speed = 0.2;    // m/s argument (0.2 -> ~40 cm/s peak measured)
    double min_speed = 0.05;
};

struct BaseTurn { int direction{1}; double angle_deg{0}; double speed{0}; bool stop{true}; };   // direction 1 = left (SDK)
struct BaseMove { int direction{1}; double distance_cm{0}; double speed{0}; bool stop{true}; };  // direction 1 = forward (SDK)

inline BaseTurn clampTurn(double deg, double speed, const BaseCmdLimits& l) {
    BaseTurn t;
    if (!std::isfinite(deg) || !std::isfinite(speed) || std::fabs(deg) < 0.5) return t;           // stop (also for garbage)
    t.stop = false;
    t.direction = deg > 0 ? 1 : 0;
    t.angle_deg = std::round(std::min(std::fabs(deg), l.max_turn_deg));
    t.speed = std::clamp(speed, l.min_speed, l.max_turn_speed);
    return t;
}

inline BaseMove clampMove(double cm, double speed, const BaseCmdLimits& l) {
    BaseMove m;
    if (!std::isfinite(cm) || !std::isfinite(speed) || std::fabs(cm) < 0.5) return m;
    m.stop = false;
    m.direction = cm > 0 ? 1 : 0;
    m.distance_cm = std::round(std::min(std::fabs(cm), l.max_move_cm));
    m.speed = std::clamp(speed, l.min_speed, l.max_move_speed);
    return m;
}

#endif
