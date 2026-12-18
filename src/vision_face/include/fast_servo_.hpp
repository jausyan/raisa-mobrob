#ifndef FAST_SERVO__HPP
#define FAST_SERVO__HPP

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "face_pose_.hpp"
#include "face_servo_.hpp"   // RecoveryTarget

/// Fast face tracking with the base's own closed-loop motions (/cmd/turn and /cmd/move, through reeman_bridge base_turn / base_move).
/// Measured on the robot (2026-12-16): unlike /cmd/speed the base honours their `speed` argument (peak ~2x speed), ramps up and down
/// smoothly by itself, starts 0.3-0.9 s after the command and then ends after 1-2 s. It always OVERSHOOTS the requested value, by a
/// repeatable amount (same left/right, forward/back): turn +3.2 deg @0.2, +9.1 @0.5, +21 @1.0; move +3.4 cm @0.1, +7.3 cm @0.2.
/// So the servo asks for (wanted - overshoot), picks the speed from the size of the error (big error = fast, small = slow and gentle),
/// then waits for the base to be still and measures again:  look - ONE smooth motion - look.
struct FastParams
{
  double face_dist = 0.5;
  double dist_tol = 0.06;
  double deadband_deg = 5.0;
  double drive_cone_deg = 8.0;
  // turn: speed argument by error size, overshoot table {speed, degrees}
  double turn_slow = 0.2, turn_fast = 0.5;
  double fast_turn_above_deg = 12.0;
  std::vector<std::pair<double, double>> turn_overshoot_deg{{0.2, 3.2}, {0.5, 9.1}, {1.0, 21.0}};
  double min_turn_cmd_deg = 2.0;
  double max_turn_cmd_deg = 55.0;
  // move: speed argument by distance, overshoot table {speed, cm}
  bool fwd_enabled = true;
  double move_slow = 0.1, move_fast = 0.2;
  double fast_move_above_m = 0.30;
  std::vector<std::pair<double, double>> move_overshoot_cm{{0.1, 3.4}, {0.2, 7.3}};
  double min_move_cmd_cm = 3.0;
  double max_move_cmd_cm = 25.0;
  // timing
  double busy_min_s = 1.3;        // after a command: the base may start up to ~0.9 s late, never decide before this
  double lost_timeout = 0.5;
  bool recovery = true;
  double recovery_timeout = 10.0;
};

struct FastCommand
{
  enum class Kind { NONE, TURN, MOVE };
  Kind kind = Kind::NONE;
  double value = 0.0;             // TURN: degrees (+ left); MOVE: centimetres (+ forward)
  double speed = 0.0;             // the SDK speed argument
  std::string state = "SEARCH";   // SEARCH ALIGN APPROACH ON_TARGET BLOCKED SETTLE HOLD RECOVER LOST
};

/// linear interpolation in a {x, y} table, linear extrapolation outside it
double interpolate(const std::vector<std::pair<double, double>> & table, double x);

class FastServo
{
public:
  explicit FastServo(const FastParams & p = FastParams()) : p_(p) {}
  void reset();
  FastCommand step(const std::optional<FacePose> & pose, double t, bool forward_ok = true,
                   const std::optional<RecoveryTarget> & recovery = std::nullopt, bool stationary = true);
  bool busy(double t) const { return t < ready_at_; }
  const FastParams & params() const { return p_; }

private:
  FastParams p_;
  std::optional<double> last_seen_;
  double ready_at_ = -1e9;
  std::string last_label_ = "SETTLE";
};

#endif  // FAST_SERVO__HPP
