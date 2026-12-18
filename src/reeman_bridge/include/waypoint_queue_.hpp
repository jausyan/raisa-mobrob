#ifndef WAYPOINT_QUEUE__HPP
#define WAYPOINT_QUEUE__HPP

#include <cstddef>
#include <vector>

struct Waypoint2D { double x{0}, y{0}, yaw{0}; bool fixed_yaw{false}; };

// Ordered list of goals clicked in RViz. A point without a heading looks towards the next one;
// the last one keeps the previous heading unless it was given explicitly.
class WaypointQueue {
public:
    void addPoint(const double x, const double y);                     // heading derived
    void addGoal(const double x, const double y, const double yaw);    // heading fixed
    void clear() { q_.clear(); }
    bool empty() const { return q_.empty(); }
    size_t size() const { return q_.size(); }
    const Waypoint2D& at(size_t i) const { return q_.at(i); }

private:
    void fixYaws();
    std::vector<Waypoint2D> q_;
};

#endif
