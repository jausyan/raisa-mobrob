#include "social_.hpp"
#include <algorithm>
#include <map>
#include <numeric>
#include <unordered_map>

std::vector<Vec2> detectBlobs(const std::vector<Vec2>& points, const Vec2& robot, const PersonParams& p){
    std::vector<Vec2> pts;
    for (const auto& q : points)
        if (std::isfinite(q.x) && std::isfinite(q.y) && dist(q, robot) < p.range) pts.push_back(q);

    const size_t n = pts.size();
    std::vector<int> par(n);
    std::iota(par.begin(), par.end(), 0);
    auto find = [&](int a){ while (par[a] != a) a = par[a] = par[par[a]]; return a; };
    std::unordered_map<long long, std::vector<int>> grid;
    auto key = [&](int cx, int cy){ return (static_cast<long long>(cx) << 32) ^ static_cast<unsigned>(cy); };
    for (size_t i = 0; i < n; ++i) {
        int cx = std::floor(pts[i].x / p.cluster_radius), cy = std::floor(pts[i].y / p.cluster_radius);
        for (int dx = -1; dx <= 1; ++dx)
            for (int dy = -1; dy <= 1; ++dy) {
                auto it = grid.find(key(cx + dx, cy + dy));
                if (it == grid.end()) continue;
                for (int j : it->second) if (dist(pts[i], pts[j]) <= p.cluster_radius) par[find(i)] = find(j);
            }
        grid[key(cx, cy)].push_back(i);
    }
    struct Box { double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9, sx = 0, sy = 0; int n = 0; };
    std::map<int, Box> boxes;
    for (size_t i = 0; i < n; ++i) {
        auto& b = boxes[find(i)];
        b.x0 = std::min(b.x0, pts[i].x); b.x1 = std::max(b.x1, pts[i].x);
        b.y0 = std::min(b.y0, pts[i].y); b.y1 = std::max(b.y1, pts[i].y);
        b.sx += pts[i].x; b.sy += pts[i].y; ++b.n;
    }
    std::vector<Vec2> out;
    for (auto& kv : boxes) {
        const Box& b = kv.second;
        double diag = std::hypot(b.x1 - b.x0, b.y1 - b.y0);
        if (b.n >= 3 && diag >= p.min_size && diag <= p.max_size) out.push_back({b.sx / b.n, b.sy / b.n});
    }
    return out;
}

void PeopleTracker::update(const std::vector<Vec2>& detections, const double t){
    std::vector<bool> used(tracks_.size(), false);
    for (const auto& d : detections) {
        int best = -1;
        double bd = 0.5;
        for (size_t k = 0; k < tracks_.size(); ++k)
            if (!used[k] && dist(tracks_[k].pos, d) < bd) { bd = dist(tracks_[k].pos, d); best = static_cast<int>(k); }
        if (best < 0) {
            Track tr; tr.id = next_id_++; tr.origin = tr.pos = d; tr.seen = tr.moved = t;
            tracks_.push_back(tr); used.push_back(true);
            continue;
        }
        Track& tr = tracks_[best];
        used[best] = true;
        if (dist(tr.pos, d) > 0.03) tr.moved = t;
        tr.pos = d; tr.seen = t;
        if (dist(tr.origin, d) > p_.move_threshold) tr.dynamic = true;
    }
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track& tr){ return t - tr.seen > 1.5; }), tracks_.end());
}

std::vector<Track> PeopleTracker::people(const double t) const {
    std::vector<Track> out;
    for (const auto& tr : tracks_) if (tr.dynamic && t - tr.moved < p_.sticky_s) out.push_back(tr);
    return out;
}

double speedForDistance(const double d, const SocialParams& p){
    double f = std::clamp((d - p.d_stop) / (p.d_slow - p.d_stop), 0.0, 1.0);
    return p.v_min + (p.v_max - p.v_min) * f;
}

SocialAction SocialPolicy::step(const double nearest_person, const bool navigating, const bool have_goal, const double t){
    SocialAction a;
    if (st_ == SocialState::HOLD) {
        if (nearest_person <= p_.d_resume) clear_since_ = t;            // someone still near: keep waiting
        if (t - clear_since_ > p_.resume_delay) {
            a.resume_goal = true;
            st_ = SocialState::CLEAR;
            a.state = st_; a.max_speed = p_.v_max;
        } else {
            a.state = SocialState::HOLD; a.max_speed = p_.v_min;
        }
        return a;
    }
    if (nearest_person <= p_.d_stop && navigating && have_goal) {
        a.cancel_goal = true;
        st_ = SocialState::HOLD;
        clear_since_ = t;
        a.state = st_; a.max_speed = p_.v_min;
    } else if (nearest_person < p_.d_slow) {
        st_ = SocialState::SLOW;
        a.state = st_; a.max_speed = speedForDistance(nearest_person, p_);
    } else {
        st_ = SocialState::CLEAR;
        a.state = st_; a.max_speed = p_.v_max;
    }
    return a;
}
