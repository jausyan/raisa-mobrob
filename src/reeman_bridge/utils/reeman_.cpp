#include <cmath>
#include "reeman_.hpp"
#include <algorithm>
#include <chrono>
#include "codec_.hpp"

static int64_t nowMs(){
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

ReemanApi::ReemanApi(const std::string& base_url, ReemanPaths paths) : http_(base_url), paths_(std::move(paths)) {}

std::optional<json> ReemanApi::get(const std::string& path, long timeout_ms){
    auto r = http_.get(path, timeout_ms);
    if (r) last_ok_ms_ = nowMs();
    return r;
}

std::optional<ReemanPose> ReemanApi::getPose(){
    auto r = get("/reeman/pose");
    if (!r || !r->contains("x")) return std::nullopt;
    return ReemanPose{r->value("x", 0.0), r->value("y", 0.0), r->value("theta", 0.0)};
}

std::optional<std::vector<Vec2>> ReemanApi::getLaser(){
    auto r = get("/reeman/laser", 1500);
    if (!r || !r->contains("coordinates")) return std::nullopt;
    std::vector<Vec2> pts;
    for (const auto& p : (*r)["coordinates"])
        if (p.is_array() && p.size() >= 2) pts.push_back({p[0].get<double>(), p[1].get<double>()});
    return pts;
}

std::optional<ReemanNavStatus> ReemanApi::getNavStatus(){
    auto r = http_.get(paths_.nav_status);       // not via get(): a 500 here must not count as "base alive"
    ReemanNavStatus s;
    if (!r) {
        if (nowMs() - last_ok_ms_ > 2000) return std::nullopt;     // base really unreachable
        s.raw = json{{"res", 6}, {"reason", 0}, {"goal", ""}, {"dist", 0.0}, {"mileage", 0.0}};
        return s;                                                   // 500 while idle
    }
    last_ok_ms_ = nowMs();
    s.res = r->value("res", 0);
    s.reason = r->value("reason", 0);
    s.goal = r->value("goal", "");
    s.dist = r->value("dist", 0.0);
    s.mileage = r->value("mileage", 0.0);
    s.raw = *r;
    return s;
}

std::optional<int> ReemanApi::getMode(){
    auto r = get(paths_.mode);
    if (!r || !r->contains("mode")) return std::nullopt;
    return r->value("mode", 0);
}

std::optional<ReemanBaseState> ReemanApi::getBaseState(){
    auto r = get("/reeman/base_encode");
    if (!r) return std::nullopt;
    ReemanBaseState b;
    b.battery = r->value("battery", 0);
    b.charge_flag = r->value("chargeFlag", 0);
    b.estop_pressed = r->value("emergencyButton", 1) == 0;       // 0 = pressed, 1 = released
    return b;
}

std::optional<std::vector<ReemanWaypoint>> ReemanApi::getWaypoints(){
    auto r = get(paths_.waypoints);
    if (!r || !r->contains("waypoints") || !(*r)["waypoints"].is_array()) return std::nullopt;
    std::vector<ReemanWaypoint> out;
    for (const auto& w : (*r)["waypoints"]) {
        if (!w.contains("pose")) continue;
        out.push_back({w.value("name", "?"), w.value("type", ""), w["pose"].value("x", 0.0),
                       w["pose"].value("y", 0.0), w["pose"].value("theta", 0.0)});
    }
    return out;
}

std::optional<std::string> ReemanApi::getCurrentMapName(){
    auto r = get("/reeman/current_map");
    if (!r) return std::nullopt;
    return r->value("name", "");
}

std::optional<ReemanMap> ReemanApi::getMap(){
    auto r = get("/reeman/map", 5000);
    if (!r || !r->contains("image_url")) return std::nullopt;
    std::string url = (*r)["image_url"];
    auto comma = url.find(',');
    if (comma == std::string::npos) return std::nullopt;
    ReemanMap m;
    if (!decodePng(b64decode(url.substr(comma + 1)), m.width, m.height, m.rgb)) return std::nullopt;
    m.resolution = r->value("resolution", 0.05);
    m.origin_x = r->value("origin_x", 0.0);
    m.origin_y = r->value("origin_y", 0.0);
    return m;
}

std::optional<std::vector<Vec2>> ReemanApi::getGlobalPlan(){
    auto r = get("/reeman/global_plan");            // 500 while there is no plan
    if (!r || !r->contains("coordinates")) return std::nullopt;
    std::vector<Vec2> out;
    for (const auto& p : (*r)["coordinates"])
        if (p.is_array() && p.size() >= 2) out.push_back({p[0].get<double>(), p[1].get<double>()});
    return out;
}

bool ReemanApi::postNav(double x, double y, double theta){
    return http_.post("/cmd/nav", {{"x", x}, {"y", y}, {"theta", theta}}).has_value();
}

bool ReemanApi::postNavName(const std::string& waypoint){
    return http_.post("/cmd/nav_name", {{"point", waypoint}}).has_value();
}

bool ReemanApi::cancelGoal(){ return http_.post("/cmd/cancel_goal", json::object()).has_value(); }

bool ReemanApi::setMaxSpeed(double v){
    return http_.post("/cmd/max_speed", {{"speed", std::clamp(v, REEMAN_MIN_SPEED, REEMAN_MAX_SPEED)}}).has_value();
}

bool ReemanApi::setMode(int mode){ return http_.post("/cmd/set_mode", {{"mode", mode}}).has_value(); }

bool ReemanApi::saveMap(){ return http_.post("/cmd/save_map", json::object()).has_value(); }

bool ReemanApi::drive(double vx, double vth){ return http_.post("/cmd/speed", {{"vx", vx}, {"vth", vth}}).has_value(); }

bool ReemanApi::turn(int direction, double angle_deg, double speed){
    return http_.post("/cmd/turn", {{"direction", direction}, {"angle", static_cast<int>(std::lround(angle_deg))}, {"speed", speed}}).has_value(); }
bool ReemanApi::move(int direction, double distance_cm, double speed){
    return http_.post("/cmd/move", {{"distance", static_cast<int>(std::lround(distance_cm))}, {"direction", direction}, {"speed", speed}}).has_value(); }

json waypointsToJson(const std::vector<ReemanWaypoint>& wps){
    json a = json::array();
    for (const auto& w : wps)
        a.push_back({{"name", w.name}, {"type", w.type}, {"pose", {{"x", w.x}, {"y", w.y}, {"theta", w.theta}}}});
    return a;
}
