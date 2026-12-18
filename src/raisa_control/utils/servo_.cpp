#include "servo_.hpp"
#include <algorithm>
#include <cmath>
#include "math_.hpp"

void FaceServo::reset(){
    phase_ = ServoPhase::SEARCH;
    seen_ = have_range_ = false;
    last_seen_ = b_ = r_ = 0;
}

ServoOutput FaceServo::step(const ServoInput& in){
    ServoOutput o;
    const double dead = p_.deadband_deg * DEG2RAD;

    if (in.face) {
        b_ = seen_ ? p_.filter_alpha * in.bearing + (1 - p_.filter_alpha) * b_ : in.bearing;
        if (in.range_valid) { r_ = have_range_ ? p_.filter_alpha * in.range + (1 - p_.filter_alpha) * r_ : in.range; have_range_ = true; }
        seen_ = true;
        last_seen_ = in.t;
    } else if (!seen_ || in.t - last_seen_ > p_.lost_timeout) {
        phase_ = seen_ ? ServoPhase::LOST : ServoPhase::SEARCH;
        o.phase = phase_;
        return o;                                                   // zero command
    }
    // short loss: keep turning towards where the face was (b_ is held), never drive

    o.bearing = b_; o.range = r_; o.range_valid = have_range_;
    const double ab = std::fabs(b_);
    o.vth = (ab > dead) ? std::clamp(p_.kp_yaw * b_, -p_.max_vth, p_.max_vth) : 0.0;

    const double err = have_range_ ? r_ - p_.target_dist : 0.0;
    const bool visible = in.face;
    // hysteresis: ENGAGED holds until the person moves clearly away or off-centre
    if (phase_ == ServoPhase::ENGAGED && visible && have_range_ && err < p_.dist_tol + 0.2 && ab < 3 * dead) {
        o.vth = 0.0; o.phase = phase_;
        return o;
    }
    if (ab > dead) {
        phase_ = ServoPhase::ALIGN;
    } else if (have_range_ && err > p_.dist_tol) {
        phase_ = ServoPhase::APPROACH;
    } else if (have_range_) {
        phase_ = ServoPhase::ENGAGED;
    } else {
        phase_ = ServoPhase::ALIGN;                                 // centred but no range: cannot approach
    }

    if (phase_ == ServoPhase::APPROACH && visible && ab < p_.drive_cone_deg * DEG2RAD && in.free_ahead > p_.min_free)
        o.vx = std::clamp(p_.kp_dist * err, 0.0, p_.max_vx);
    o.phase = phase_;
    return o;
}
