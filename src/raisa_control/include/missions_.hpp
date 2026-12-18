#ifndef MISSIONS__HPP
#define MISSIONS__HPP

#include "control_.hpp"
#include "mission_.hpp"

struct InteractiveParams {
    NavMonitorParams nav;
    double wait_sender_s = 120.0;      // delivery: how long the sender has to put the item and press KIRIM
    double wait_receiver_s = 120.0;    // delivery: how long the receiver has to take the item and press SELESAI
    double wait_start_s = 60.0;        // guide: how long the visitor has to press MULAI
    double arrived_hold_s = 8.0;       // guide: "we are here" stays on the screen this long
    double result_hold_s = 8.0;        // the final screen (done / cancelled / failed) stays this long, then the stage goes IDLE
    // visual servoing with vision_face once the robot has arrived where a person waits (sender, receiver, guide start)
    bool approach_person = false;      // true: after arriving, vision_face aligns the robot to the face and sets the talking distance
    double approach_timeout_s = 25.0;  // no face engaged within this: carry on anyway (the person may not be there yet)
    double approach_hold_s = 1.5;      // stay centred this long before the mission carries on
    double approach_wait_vf_s = 1.5;   // wait this long for vision_face/state to appear; none = vision_face is not running, step skipped
    bool vision_orders = true;         // also order the vision on /vision/order (RAISA-GO:VISION-FACE / -HAND / -PAUSE): needs vision_face with orders
    double help_wait_s = 600.0;        // help: how long to wait for a raised hand (Kertas) before giving up
    double help_menu_s = 60.0;         // help: time to choose on the kiosk (mode, then the waypoints)
    bool guide_skip_ready = false;     // guide: do not ask for MULAI (the visitor asked for help already)
    double vision_pause_confirm_s = 1.5;  // before every drive to a waypoint: vision_face is paused and its state must read PAUSED (waited up to this long)
    FaceParams face;                   // face.* / servo.* / camera.* as for centeringFace()
};

enum class MissionResult { DONE, CANCELLED, FAILED };

// Publishes mission/ui at ~2 Hz while a mission runs (the kiosk page and the window manager rely on it).
class UiPublisher {
public:
    explicit UiPublisher(const std::shared_ptr<RaisaController> &node) : node_(node) {}
    void setMission(const std::string &mission) { s_.mission = mission; }
    void set(const std::string &stage, const std::string &text, const std::string &detail = "",
             const std::vector<UiButton> &buttons = {}, int step = 0, int steps = 0);
    void tick(double dist = -1.0, double timeout_left = -1.0);   // throttled republish with fresh dist / timeout
    void now();                                                  // publish immediately
    const UiState &state() const { return s_; }
private:
    std::shared_ptr<RaisaController> node_;
    UiState s_;
    double last_{-1e9};
};

// vision_face is told to hold still (vision_face/pause = true) and the state PAUSED is awaited (up to confirm_s). vision_face is un-paused only
// inside approachPerson(); everywhere else (every drive to a waypoint, every wait for a button) it is paused, so it can never fight the navigation.
// Returns at once when vision_face is not running (no state topic).
void holdVision(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, double confirm_s, bool order = false);

// After arriving where a person waits: let vision_face centre on the face and set the distance (centeringFace). Best effort:
// returns false only when the mission was cancelled; no face / vision_face off = the mission just carries on.
bool approachPerson(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const InteractiveParams &p,
                    const std::string &where, int step, int steps, bool force = false);   // force: also when approach_person is off (help)

// Delivery: go to the sender, wait for KIRIM, go to the receiver, wait for SELESAI, optionally go home.
MissionResult runDelivery(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const MissionCommand &c, const InteractiveParams &p);

// Guide: wait for MULAI, go to the destination ("follow me"), announce arrival, optionally go home.
MissionResult runGuide(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const MissionCommand &c, const InteractiveParams &p);

// Help: the vision looks for a raised hand (class Kertas) while the kiosk invites people to raise one; the trigger turns the vision to the face,
// the robot aligns to the person, the kiosk offers delivery / guide, the visitor picks the waypoints, then runDelivery / runGuide take over.
MissionResult runHelp(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const MissionCommand &c, const InteractiveParams &p);

// Shows the final screen for result_hold_s, then IDLE.
void showResult(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, MissionResult r, const std::string &why, double hold_s);

#endif
