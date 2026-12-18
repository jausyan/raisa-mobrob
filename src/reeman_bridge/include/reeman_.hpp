#ifndef REEMAN__HPP
#define REEMAN__HPP

#include <atomic>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include "http_.hpp"
#include "math_.hpp"

// ---- data returned by the Reeman SLAM web API (firmware RSNF1-v4.0.12_08; all lengths in metres) ----
struct ReemanPose { double x{0}, y{0}, theta{0}; };

struct ReemanNavStatus {
    int res{6};            // 6 = idle / accepted, 1 = moving, 3 = finished, 4 = stopped / cancelled
    int reason{0};         // with res 3: 0 = arrived; with res 6: error code (2 e-stop, 4 point not found, ...)
    std::string goal;
    double dist{0.0};      // distance to goal (m)
    double mileage{0.0};
    json raw;
};

struct ReemanBaseState { int battery{0}; int charge_flag{0}; bool estop_pressed{false}; };  // emergencyButton 0 = pressed

struct ReemanWaypoint { std::string name, type; double x{0}, y{0}, theta{0}; };

struct ReemanMap {
    std::string name;
    int width{0}, height{0};
    double resolution{0.05}, origin_x{0}, origin_y{0};
    std::vector<uint8_t> rgb;    // decoded PNG, row 0 = top. unknown (135,204,207) free (228,235,250) occupied (17,23,37)
};

// endpoint paths that differ between firmware versions (the PDF documents /robot/..., the robot answers /reeman/...)
struct ReemanPaths {
    std::string nav_status = "/reeman/nav_status";
    std::string mode       = "/reeman/get_mode";
    std::string waypoints  = "/reeman/position";
};

constexpr double REEMAN_MIN_SPEED = 0.3;   // API range of /cmd/max_speed
constexpr double REEMAN_MAX_SPEED = 1.0;

class ReemanApi {
public:
    explicit ReemanApi(const std::string& base_url, ReemanPaths paths = ReemanPaths());

    // ---- read (every call returns nullopt when the base is unreachable or answers an error) ----
    std::optional<ReemanPose>               getPose();
    std::optional<std::vector<Vec2>>        getLaser();
    // The firmware answers HTTP 500 "error_code 004" while no goal exists: reported as idle (res 6) as long as
    // the base answered something else within the last 2 s.
    std::optional<ReemanNavStatus>          getNavStatus();
    std::optional<int>                      getMode();               // 1 mapping, 2 navigation
    std::optional<ReemanBaseState>          getBaseState();
    std::optional<std::vector<ReemanWaypoint>> getWaypoints();
    std::optional<std::string>              getCurrentMapName();
    std::optional<ReemanMap>                getMap();
    std::optional<std::vector<Vec2>>        getGlobalPlan();

    // ---- write (these change the state of the robot) ----
    bool postNav(double x, double y, double theta);
    bool postNavName(const std::string& waypoint);
    bool cancelGoal();
    bool setMaxSpeed(double v);                 // clamped to 0.3 .. 1.0
    bool setMode(int mode);
    bool saveMap();
    bool drive(double vx, double vth);          // /cmd/speed, must be repeated ~every 300 ms
    bool turn(int direction, double angle_deg, double speed);   // /cmd/turn: the base turns by itself (direction 1 = left); angle 0 = stop
    bool move(int direction, double distance_cm, double speed); // /cmd/move: the base moves by itself (direction 1 = forward); distance 0 = stop

private:
    std::optional<json> get(const std::string& path, long timeout_ms = 500);
    Http http_;
    ReemanPaths paths_;
    std::atomic<int64_t> last_ok_ms_{0};
};

// {"name","type","pose":{"x","y","theta"}} list, same shape the base uses (consumed by waypoint_runner)
json waypointsToJson(const std::vector<ReemanWaypoint>& wps);

#endif
