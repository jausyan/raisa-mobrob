#include "waypoint_queue_.hpp"
#include <cmath>

void WaypointQueue::addPoint(const double x, const double y){
    q_.push_back({x, y, 0.0, false});
    fixYaws();
}

void WaypointQueue::addGoal(const double x, const double y, const double yaw){
    q_.push_back({x, y, yaw, true});
    fixYaws();
}

void WaypointQueue::fixYaws(){
    for (size_t i = 0; i < q_.size(); ++i) {
        if (q_[i].fixed_yaw) continue;
        if (i + 1 < q_.size()) q_[i].yaw = std::atan2(q_[i + 1].y - q_[i].y, q_[i + 1].x - q_[i].x);
        else if (i > 0) q_[i].yaw = std::atan2(q_[i].y - q_[i - 1].y, q_[i].x - q_[i - 1].x);
    }
}
