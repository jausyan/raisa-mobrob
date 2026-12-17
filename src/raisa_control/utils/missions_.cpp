#include "missions_.hpp"

namespace {
const UiButton kCancel{"cancel", "BATAL", true};

// moves to a waypoint while keeping the screen alive; false = cancelled / failed (stop requested tells which)
bool goTo(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const Waypoint &w, const InteractiveParams &p) {
    holdVision(node, rate, p.vision_pause_confirm_s, p.vision_orders);  // vision paused BEFORE the goal is sent ...
    double last_pause = node->now().seconds();
    return moveTo(node, rate, w.x, w.y, w.yaw, p.nav, [&](const NavStatus &s) {
        ui.tick(s.dist, -1.0);
        if (node->now().seconds() - last_pause >= 1.0) { node->publishVisionPause(true); if (p.vision_orders) node->publishVisionOrder("RAISA-GO:VISION-PAUSE"); last_pause = node->now().seconds(); }   // ... and kept paused while driving
    });
}

MissionResult cancelled(const std::shared_ptr<RaisaController> &node, const InteractiveParams &p) {
    stopRobot(node);
    for (int i = 0; i < 3; i++) { node->publishVisionPause(true); if (p.vision_orders) node->publishVisionOrder("RAISA-GO:VISION-PAUSE"); }
    node->clearStopRequest();
    return MissionResult::CANCELLED;
}
}  // namespace

void holdVision(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, double confirm_s, bool order) {
    const double t0 = node->now().seconds();
    while (rclcpp::ok()) {
        node->publishVisionPause(true);
        if (order) node->publishVisionOrder("RAISA-GO:VISION-PAUSE");
        rclcpp::spin_some(node);
        const VisionFaceData vf = node->getVisionFace();
        const bool alive = vf.have_state && vf.state_age < 1.0;
        const double waited = node->now().seconds() - t0;
        if (alive && !visionFaceDrives(vf, 1.0)) return;                     // PAUSED, or pose-only (DETECTED / NO_FACE): it cannot drive
        if (!alive && waited >= 0.5) return;                                 // no vision_face: nothing to hold
        if (waited >= confirm_s) { RCLCPP_WARN(node->get_logger(), "vision_face did not report PAUSED (state %s), going on", vf.state.c_str()); return; }
        rate.sleep();
    }
}

bool approachPerson(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const InteractiveParams &p,
                    const std::string &where, int step, int steps, bool force) {
    if (!p.approach_person && !force) return true;
    if (p.vision_orders) node->publishVisionOrder("RAISA-GO:VISION-FACE");          // the vision looks for the face again (it was paused or waiting for a hand)
    // vision_face publishes its state all the time (also paused): none = it is not running, so there is nobody to servo with
    const double t0 = node->now().seconds();
    VisionFaceData vf;
    while (rclcpp::ok() && node->now().seconds() - t0 < p.approach_wait_vf_s) {
        rclcpp::spin_some(node);
        vf = node->getVisionFace();
        if (vf.have_state && vf.state_age < p.face.vf_state_fresh_s) break;
        rate.sleep();
    }
    if (!vf.have_state || vf.state_age >= p.face.vf_state_fresh_s) {
        RCLCPP_WARN(node->get_logger(), "approach: vision_face is not running, step skipped");
        return true;
    }
    ui.set("APPROACH", "Mendekati Anda...", where, {}, step, steps);
    const bool ok = centeringFace(node, rate, p.face, static_cast<float>(p.approach_timeout_s), static_cast<float>(p.approach_hold_s),
                                  [&] { ui.tick(-1.0, -1.0); });
    holdVision(node, rate, p.vision_pause_confirm_s, p.vision_orders);   // centeringFace paused it on exit; make sure, then the next goal can go
    if (node->isStopRequested()) return false;
    if (!ok) RCLCPP_WARN(node->get_logger(), "approach: no face engaged at %s, carrying on", where.c_str());
    node->clearButtons();                                       // a tap on a screen without buttons must not cancel the next stage
    return true;
}

void UiPublisher::set(const std::string &stage, const std::string &text, const std::string &detail, const std::vector<UiButton> &buttons,
                      int step, int steps) {
    s_.stage = stage; s_.text = text; s_.detail = detail; s_.buttons = buttons; s_.step = step; s_.steps = steps;
    s_.dist = -1; s_.timeout_left = -1;
    now();
}

void UiPublisher::tick(double dist, double timeout_left) {
    s_.dist = dist; s_.timeout_left = timeout_left;
    if (node_->now().seconds() - last_ >= 0.5) now();
}

void UiPublisher::now() {
    s_.stamp = node_->now().seconds();
    last_ = s_.stamp;
    node_->publishUi(uiToJson(s_));
}

MissionResult runDelivery(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const MissionCommand &c, const InteractiveParams &p) {
    ui.setMission("delivery");
    const int steps = c.has_home ? 5 : 4;
    node->clearStopRequest();

    ui.set("GO_SENDER", "Menuju titik pengirim", c.sender.name, {kCancel}, 1, steps);
    if (!goTo(node, rate, ui, c.sender, p)) {
        if (node->isStopRequested()) return cancelled(node, p);
        ui.set("FAILED", "Robot tidak bisa mencapai titik pengirim", c.sender.name, {}, 1, steps);
        return MissionResult::FAILED;
    }

    if (!approachPerson(node, rate, ui, p, c.sender.name, 2, steps)) return cancelled(node, p);
    ui.set("AT_SENDER", "Letakkan barang di atas robot, lalu tekan KIRIM", c.sender.name, {{"sent", "KIRIM", false}, kCancel}, 2, steps);
    const std::string b = waitForButton(node, rate, {"sent"}, p.wait_sender_s, [&](double left) { ui.tick(-1.0, left); });
    if (b == "cancel") return cancelled(node, p);
    if (b.empty()) {                                           // nobody came: leave, do not carry an empty tray around
        ui.set("CANCELLED", "Waktu habis, pengiriman dibatalkan", c.sender.name, {}, 2, steps);
        return MissionResult::CANCELLED;
    }

    ui.set("GO_RECEIVER", "Mengantar barang ke penerima", c.receiver.name, {kCancel}, 3, steps);
    if (!goTo(node, rate, ui, c.receiver, p)) {
        if (node->isStopRequested()) return cancelled(node, p);
        ui.set("FAILED", "Robot tidak bisa mencapai titik penerima", c.receiver.name, {}, 3, steps);
        return MissionResult::FAILED;
    }

    if (!approachPerson(node, rate, ui, p, c.receiver.name, 4, steps)) return cancelled(node, p);
    ui.set("AT_RECEIVER", "Barang sudah sampai. Ambil barang, lalu tekan SELESAI", c.receiver.name, {{"received", "SELESAI", false}}, 4, steps);
    const std::string r = waitForButton(node, rate, {"received"}, p.wait_receiver_s, [&](double left) { ui.tick(-1.0, left); });
    if (r == "cancel") return cancelled(node, p);

    if (c.has_home) {
        ui.set("GO_HOME", "Kembali ke posisi awal", c.home.name, {}, 5, steps);
        if (!goTo(node, rate, ui, c.home, p) && node->isStopRequested()) return cancelled(node, p);
    }
    return MissionResult::DONE;
}

MissionResult runGuide(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const MissionCommand &c, const InteractiveParams &p) {
    ui.setMission("guide");
    const int steps = c.has_home ? 3 : 2;
    node->clearStopRequest();

    if (!approachPerson(node, rate, ui, p, c.dest.name, 1, steps)) return cancelled(node, p);
    if (!p.guide_skip_ready) {
        ui.set("READY", "Saya akan mengantar Anda. Tekan MULAI jika siap", c.dest.name, {{"start", "MULAI", false}, kCancel}, 1, steps);
        const std::string b = waitForButton(node, rate, {"start"}, p.wait_start_s, [&](double left) { ui.tick(-1.0, left); });
        if (b == "cancel") return cancelled(node, p);
        if (b.empty()) {
            ui.set("CANCELLED", "Tidak ada respons, panduan dibatalkan", c.dest.name, {}, 1, steps);
            return MissionResult::CANCELLED;
        }
    }

    ui.set("GO", "Silakan ikuti saya", c.dest.name, {kCancel}, 2, steps);
    if (!goTo(node, rate, ui, c.dest, p)) {
        if (node->isStopRequested()) return cancelled(node, p);
        ui.set("FAILED", "Robot tidak bisa mencapai tujuan", c.dest.name, {}, 2, steps);
        return MissionResult::FAILED;
    }

    ui.set("ARRIVED", "Kita sudah sampai", c.dest.name, {}, 2, steps);
    const double t0 = node->now().seconds();
    while (rclcpp::ok() && node->now().seconds() - t0 < p.arrived_hold_s) {
        rclcpp::spin_some(node);
        if (node->isStopRequested()) return cancelled(node, p);
        ui.tick(-1.0, p.arrived_hold_s - (node->now().seconds() - t0));
        rate.sleep();
    }
    if (c.has_home) {
        ui.set("GO_HOME", "Kembali ke posisi awal", c.home.name, {}, 3, steps);
        if (!goTo(node, rate, ui, c.home, p) && node->isStopRequested()) return cancelled(node, p);
    }
    return MissionResult::DONE;
}


namespace {
// waypoint choice on the kiosk: >= 0 index into c.waypoints, -1 timed out, -2 cancelled
int pickWaypoint(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const MissionCommand &c, const InteractiveParams &p,
                 const char *stage, const std::string &text, int skip, int step, int steps) {
    std::vector<UiButton> buttons;
    std::vector<std::string> accept;
    for (size_t i = 0; i < c.waypoints.size(); i++) {
        if (static_cast<int>(i) == skip) continue;
        buttons.push_back({"wp:" + std::to_string(i), c.waypoints[i].name, false});
        accept.push_back("wp:" + std::to_string(i));
    }
    buttons.push_back(kCancel);
    node->clearButtons();
    ui.set(stage, text, "", buttons, step, steps);
    const std::string b = waitForButton(node, rate, accept, p.help_menu_s, [&](double left) { ui.tick(-1.0, left); });
    if (b == "cancel") return -2;
    if (b.empty()) return -1;
    return std::atoi(b.c_str() + 3);
}

void pauseVisionNow(const std::shared_ptr<RaisaController> &node, const InteractiveParams &p) {
    for (int i = 0; i < 3; i++) { node->publishVisionPause(true); if (p.vision_orders) node->publishVisionOrder("RAISA-GO:VISION-PAUSE"); }
}
}  // namespace

MissionResult runHelp(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, const MissionCommand &c, const InteractiveParams &p) {
    ui.setMission("help");
    const int steps = 4;
    node->clearStopRequest();
    node->clearButtons();
    node->clearTriggers();

    // 1. the vision looks for a raised hand (class Kertas); nothing in this stage can move the base
    node->publishVisionPause(true);
    if (p.vision_orders) node->publishVisionOrder("RAISA-GO:VISION-HAND");
    {
        const double t0 = node->now().seconds();
        VisionFaceData vf;
        while (rclcpp::ok() && node->now().seconds() - t0 < p.approach_wait_vf_s + 1.0) {
            rclcpp::spin_some(node);
            vf = node->getVisionFace();
            if (vf.have_state && vf.state_age < p.face.vf_state_fresh_s) break;
            rate.sleep();
        }
        if (!vf.have_state || vf.state_age >= p.face.vf_state_fresh_s) {
            ui.set("FAILED", "Penglihatan robot tidak aktif", "vision_face tidak berjalan", {}, 1, steps);
            return MissionResult::FAILED;
        }
    }
    ui.set("SEARCH_HELP", "Butuh bantuan? Angkat tangan Anda dengan telapak terbuka", "", {kCancel}, 1, steps);
    node->publishSay("Apakah ada yang butuh bantuan? Silakan angkat tangan");
    const double t0 = node->now().seconds();
    bool triggered = false;
    while (rclcpp::ok() && !triggered) {
        rclcpp::spin_some(node);
        if (node->isStopRequested()) return cancelled(node, p);
        while (const auto b = node->popButton()) if (*b == "cancel") return cancelled(node, p);
        while (const auto t = node->popTrigger()) if (t->rfind("HAND:", 0) == 0) triggered = true;
        const double left = p.help_wait_s - (node->now().seconds() - t0);
        if (left <= 0) {
            ui.set("CANCELLED", "Tidak ada yang meminta bantuan", "", {}, 1, steps);
            pauseVisionNow(node, p);
            return MissionResult::CANCELLED;
        }
        ui.tick(-1.0, left);
        rate.sleep();
    }
    RCLCPP_INFO(node->get_logger(), "help: raised hand seen, turning to the person");
    node->publishSay("Baik, saya datang");

    // 2. the vision turns to the face (the trigger did it already; the order makes it certain) and the robot aligns to the person
    if (!approachPerson(node, rate, ui, p, "", 2, steps, true)) return cancelled(node, p);

    // 3. what can the robot do for you
    ui.setMission("help");
    std::vector<UiButton> menu;
    std::vector<std::string> accept;
    if (c.waypoints.size() >= 2) { menu.push_back({"mode:delivery", "Antar Barang", false}); accept.push_back("mode:delivery"); }
    menu.push_back({"mode:guide", "Antar Saya ke Tujuan", false}); accept.push_back("mode:guide");
    menu.push_back(kCancel);
    node->clearButtons();
    ui.set("MENU", "Apa yang bisa saya bantu?", "", menu, 3, steps);
    node->publishSay("Apa yang bisa saya bantu?");
    const std::string mode = waitForButton(node, rate, accept, p.help_menu_s, [&](double left) { ui.tick(-1.0, left); });
    if (mode == "cancel") return cancelled(node, p);
    if (mode.empty()) { ui.set("CANCELLED", "Waktu habis", "", {}, 3, steps); return MissionResult::CANCELLED; }

    MissionCommand d;
    d.home = c.home; d.has_home = c.has_home;
    if (mode == "mode:delivery") {
        const int s = pickWaypoint(node, rate, ui, c, p, "PICK_SENDER", "Ambil barang dari mana?", -1, 4, steps);
        if (s == -2) return cancelled(node, p);
        if (s < 0) { ui.set("CANCELLED", "Waktu habis", "", {}, 4, steps); return MissionResult::CANCELLED; }
        const int r = pickWaypoint(node, rate, ui, c, p, "PICK_RECEIVER", "Antar barang ke mana?", s, 4, steps);
        if (r == -2) return cancelled(node, p);
        if (r < 0) { ui.set("CANCELLED", "Waktu habis", "", {}, 4, steps); return MissionResult::CANCELLED; }
        d.type = "delivery"; d.sender = c.waypoints[s]; d.receiver = c.waypoints[r];
        return runDelivery(node, rate, ui, d, p);
    }
    const int g = pickWaypoint(node, rate, ui, c, p, "PICK_DEST", "Anda ingin diantar ke mana?", -1, 4, steps);
    if (g == -2) return cancelled(node, p);
    if (g < 0) { ui.set("CANCELLED", "Waktu habis", "", {}, 4, steps); return MissionResult::CANCELLED; }
    d.type = "guide"; d.dest = c.waypoints[g];
    InteractiveParams pg = p;
    pg.guide_skip_ready = true;                                 // the person asked for help already: no second "press MULAI"
    return runGuide(node, rate, ui, d, pg);
}

void showResult(const std::shared_ptr<RaisaController> &node, rclcpp::Rate &rate, UiPublisher &ui, MissionResult r, const std::string &why, double hold_s) {
    if (r == MissionResult::DONE) ui.set("DONE", "Terima kasih", why, {});
    else if (r == MissionResult::CANCELLED && ui.state().stage != "CANCELLED") ui.set("CANCELLED", "Dibatalkan", why, {});
    const double t0 = node->now().seconds();
    while (rclcpp::ok() && node->now().seconds() - t0 < hold_s) {
        rclcpp::spin_some(node);
        node->clearStopRequest();
        ui.tick();
        rate.sleep();
    }
    ui.set("IDLE", "", "", {});
}
