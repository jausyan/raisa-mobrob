#ifndef SERVO__HPP
#define SERVO__HPP

// Visual servoing on a face: turn until it is centred, then drive until it is `target_dist` away.
// Pure controller (no ROS, no HTTP): bearing/range in, velocity command and phase out.

struct ServoParams {
    double kp_yaw = 1.2;              // 1/s
    double deadband_deg = 3.0;        // centred when |bearing| is below this
    double max_vth = 0.35;            // rad/s
    double kp_dist = 0.5;             // 1/s
    double max_vx = 0.25;             // m/s
    double target_dist = 1.0;         // m from the face
    double dist_tol = 0.1;            // m
    double drive_cone_deg = 10.0;     // only drive forward while |bearing| is below this
    double min_free = 0.6;            // m of free lidar space ahead required to drive
    double lost_timeout = 0.5;        // s without a face before the robot gives up (shorter gaps keep turning to the last bearing)
    double filter_alpha = 0.5;        // low-pass on bearing and range (1 = no filter)
};

enum class ServoPhase { SEARCH, ALIGN, APPROACH, ENGAGED, LOST };

struct ServoInput {
    bool face{false};
    double bearing{0};                // rad, + = left
    bool range_valid{false};
    double range{0};                  // m
    double free_ahead{99.0};          // m
    double t{0};                      // s
};

struct ServoOutput {
    double vx{0}, vth{0};             // m/s, rad/s (+ = left)
    ServoPhase phase{ServoPhase::SEARCH};
    double bearing{0};                // filtered, rad
    double range{0};                  // filtered, m
    bool range_valid{false};
};

class FaceServo {
public:
    explicit FaceServo(const ServoParams& p = ServoParams()) : p_(p) {}
    void reset();
    ServoOutput step(const ServoInput& in);
    ServoPhase phase() const { return phase_; }
    const ServoParams& params() const { return p_; }

private:
    ServoParams p_;
    ServoPhase phase_ = ServoPhase::SEARCH;
    bool seen_ = false, have_range_ = false;
    double last_seen_ = 0, b_ = 0, r_ = 0;
};

#endif
