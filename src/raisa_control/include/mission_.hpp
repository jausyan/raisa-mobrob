#ifndef MISSION__HPP
#define MISSION__HPP

#include <string>
#include <vector>

// ---- interactive missions (guide / delivery), driven from the web panel (package raisa_web) ----
// Topics: mission/command (String JSON, web -> robot), mission/button (String, kiosk -> robot), mission/ui (String JSON, robot -> kiosk).
// Command JSON (all coordinates in the Reeman MAP frame, yaw in rad):
//   {"type":"delivery","sender":{"name":"A","x":1.0,"y":2.0,"yaw":0.0},"receiver":{...},"home":{...}}   home is optional
//   {"type":"guide","dest":{"name":"Lab","x":..,"y":..,"yaw":..},"home":{...}}
//   {"type":"help","waypoints":[{"name":..,"x":..,"y":..,"yaw":..}, ...],"home":{...}}   1..12 waypoints the visitor may choose from on the kiosk

struct Waypoint {
    std::string name;
    double x{0}, y{0}, yaw{0};
};

struct MissionCommand {
    std::string type;                  // "delivery" | "guide" | "help"
    Waypoint sender, receiver, dest, home;
    std::vector<Waypoint> waypoints;   // help: the choices shown on the kiosk
    bool has_home{false};
};

// false + a reason in `err` for anything malformed (unknown type, missing / non-finite numbers, absurd coordinates, empty or long names)
bool parseMissionCommand(const std::string& json, MissionCommand& out, std::string& err);

struct UiButton {
    std::string id;                    // sent to mission/button: start | sent | received | cancel | mode:delivery | mode:guide | wp:<n>
    std::string label;
    bool danger{false};
};

struct UiState {
    std::string mission;               // "delivery" | "guide" | "help" | ""
    std::string stage;                 // IDLE SEARCH_HELP APPROACH MENU PICK_SENDER PICK_RECEIVER PICK_DEST GO_SENDER AT_SENDER GO_RECEIVER AT_RECEIVER GO_HOME READY GO ARRIVED DONE CANCELLED FAILED
    std::string text;                  // what the screen says (Indonesian)
    std::string detail;                // second line
    std::vector<UiButton> buttons;
    int step{0}, steps{0};
    double dist{-1};                   // m left to the goal, -1 = unknown
    double timeout_left{-1};           // s until the stage gives up, -1 = none
    double stamp{0};
};

std::string uiToJson(const UiState& s);

#endif
