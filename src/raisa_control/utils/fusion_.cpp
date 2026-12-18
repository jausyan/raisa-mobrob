#include "fusion_.hpp"
#include <algorithm>

double rangeAtBearing(const std::vector<Vec2>& pts, const Vec2& robot, const double yaw, const double bearing,
                      const double tol, const double min_r, const double max_r){
    double best = -1.0;
    for (const auto& p : pts) {
        double r = dist(p, robot);
        if (r < min_r || r > max_r) continue;
        double b = wrapAngle(std::atan2(p.y - robot.y, p.x - robot.x) - yaw);
        if (std::fabs(wrapAngle(b - bearing)) > tol) continue;
        if (best < 0 || r < best) best = r;
    }
    return best;
}

double freeAhead(const std::vector<Vec2>& pts, const Vec2& robot, const double yaw, const double half_angle, const double max_r){
    double best = max_r;
    for (const auto& p : pts) {
        double r = dist(p, robot);
        if (r < 0.15) continue;                                   // robot body / noise
        double b = wrapAngle(std::atan2(p.y - robot.y, p.x - robot.x) - yaw);
        if (std::fabs(b) <= half_angle) best = std::min(best, r);
    }
    return best;
}

double fuseRange(const double lidar, const double face, const double rel_tol, const double abs_tol){
    if (lidar <= 0) return face;
    if (face <= 0) return lidar;
    return std::fabs(lidar - face) <= std::max(abs_tol, rel_tol * face) ? lidar : face;
}
