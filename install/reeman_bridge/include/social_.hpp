#ifndef SOCIAL__HPP
#define SOCIAL__HPP

#include <vector>
#include "math_.hpp"

// ---------------- perception: person-sized blobs in a 2D point set, tracked over time ----------------
struct PersonParams {
    double min_size = 0.08;        // bounding-box diagonal of a blob (m)
    double max_size = 0.45;
    double cluster_radius = 0.12;  // points closer than this belong to one blob
    double move_threshold = 0.25;  // a blob that moved this far from where it was first seen is "dynamic"
    double sticky_s = 4.0;         // a dynamic blob that stopped counts as a person for this long
    double range = 5.0;            // ignore points farther than this from the robot
};

// centroids of person-sized blobs (order-free spatial-hash clustering)
std::vector<Vec2> detectBlobs(const std::vector<Vec2>& points, const Vec2& robot, const PersonParams& p);

struct Track {
    int id{0};
    Vec2 origin, pos;
    double seen{0}, moved{0};      // time stamps (s)
    bool dynamic{false};
};

class PeopleTracker {
public:
    explicit PeopleTracker(const PersonParams& p = PersonParams()) : p_(p) {}
    void update(const std::vector<Vec2>& detections, const double t);
    // tracks that moved (static pillars and walls never do) and moved recently
    std::vector<Track> people(const double t) const;
    const std::vector<Track>& tracks() const { return tracks_; }

private:
    PersonParams p_;
    std::vector<Track> tracks_;
    int next_id_ = 1;
};

// ---------------- policy: slow down, hold, resume ----------------
enum class SocialState { CLEAR, SLOW, HOLD };

struct SocialParams {
    double d_stop = 1.0;           // person closer than this while navigating -> cancel the goal and hold
    double d_slow = 2.5;           // closer than this -> reduce the speed limit
    double d_resume = 1.5;         // must be farther than this ...
    double resume_delay = 1.5;     // ... for this long to resume
    double v_max = 0.7;
    double v_min = 0.3;            // Reeman API floor
};

// speed limit for a person at distance d: v_max beyond d_slow, v_min at d_stop, linear in between
double speedForDistance(const double d, const SocialParams& p);

struct SocialAction {
    SocialState state{SocialState::CLEAR};
    double max_speed{0.0};
    bool cancel_goal{false};       // caller: remember the goal and cancel it
    bool resume_goal{false};       // caller: re-send the remembered goal
};

class SocialPolicy {
public:
    explicit SocialPolicy(const SocialParams& p = SocialParams()) : p_(p) {}
    // nearest_person: distance to the nearest relevant person (very large if none)
    SocialAction step(const double nearest_person, const bool navigating, const bool have_goal, const double t);
    SocialState state() const { return st_; }

private:
    SocialParams p_;
    SocialState st_ = SocialState::CLEAR;
    double clear_since_ = 0.0;
};

#endif
