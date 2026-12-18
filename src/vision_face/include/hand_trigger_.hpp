#ifndef HAND_TRIGGER__HPP
#define HAND_TRIGGER__HPP

#include <string>

/**
 * The hand classifier (package vision_hand: MediaPipe landmarks + the RandomForest in hand_model.pkl, classes Batu / Gunting / Kertas)
 * publishes one JSON per camera frame on `vision_face/hand`:
 *   {"stamp":12.3,"present":true,"label":"Kertas","confidence":0.97}      or   {"stamp":12.4,"present":false}
 * HandTrigger turns that stream into ONE trigger event: the target class (default KERTAS = paper = open palm) seen with enough
 * confidence for hold_s without a gap longer than max_gap_s. After a trigger nothing fires again for cooldown_s.
 */
struct HandReading {
    bool ok = false;            // the message could be parsed
    bool present = false;
    std::string label;
    double confidence = 0.0;
};

HandReading parseHandJson(const std::string &text);

struct HandTriggerParams {
    std::string target = "KERTAS";   // compared case-insensitively
    double min_conf = 0.8;
    double hold_s = 0.7;
    double max_gap_s = 0.3;          // a frame without the target for longer than this restarts the hold
    double cooldown_s = 3.0;
};

class HandTrigger {
public:
    explicit HandTrigger(const HandTriggerParams &p = HandTriggerParams());
    bool step(const HandReading &r, double t);   // true exactly when the trigger fires
    void expire(double t);                       // call regularly: no reading for longer than max_gap_s ends a running hold
    void reset() { holding_ = false; }
    bool holding() const { return holding_; }
    double heldFor(double t) const { return holding_ ? t - t_start_ : 0.0; }

private:
    HandTriggerParams p_;
    bool holding_ = false;
    double t_start_ = 0.0, t_last_ = 0.0, t_ready_ = -1e9;
};

#endif
