#ifndef VISION__HPP
#define VISION__HPP

#include <string>
#include <vector>

// ---- what the vision side (raisa-vision / face tracker) tells us, in image pixels ----
// Wire format on topic `vision/faces` (std_msgs/String, JSON):
//   {"stamp":12.3,"img_w":960,"img_h":540,"faces":[{"id":1,"cx":480,"cy":250,"w":90,"h":110,"conf":0.93}]}
// "x","y" (top-left) are accepted instead of "cx","cy". "id" is optional (-1 = untracked).
struct Face {
    int id{-1};
    double cx{0}, cy{0}, w{0}, h{0}, conf{1.0};
};

struct FaceFrame {
    double stamp{0};
    int img_w{960}, img_h{540};
    std::vector<Face> faces;
};

struct CameraParams {
    double hfov_deg = 70.0;        // horizontal field of view (calibrate: C922 is ~78 deg diagonal at 16:9)
    double face_height_m = 0.22;   // real height of a detected face box, for the size-based range
};

// ---- what `vision_face` (src/vision_face) publishes: vision_face/pose (PoseStamped, camera optical frame: x right, y down, z forward,
// all zeros = no face), vision_face/detected (Bool), vision_face/state (String) ----
struct VisionFaceData {
    bool have_state{false};
    double state_age{1e9};         // s since the last vision_face/state
    std::string state;             // SEARCH ALIGN SETTLE APPROACH ON_TARGET BLOCKED HOLD RECOVER LOST PAUSED | DETECTED NO_FACE (pose-only)
    bool detected{false};          // a face is in the last pose (detected topic and a non-zero pose)
    double pose_age{1e9};          // s since the last vision_face/pose
    double x{0}, y{0}, z{0};       // m, camera optical frame
    bool have_err{false};
    double err_age{1e9};           // s since the last vision_face/error
    double dist_err{0};            // m, vision_face/error z = face distance - face_dist (+ = still too far)
};

// + = face to the LEFT (same sign as a yaw), radians; from vision_face/pose
double bearingOfPose(double x, double z);

// true when vision_face is in autonomous mode and drives the base itself (any servo state); false in pose-only mode
// (DETECTED / NO_FACE), when paused, or with no state at all. Then centeringFace must not drive on top of it.
bool visionFaceDrives(const VisionFaceData& v, double max_state_age);

// the face is centred and at face_dist (vision_face's own ON_TARGET), seen in the last pose_fresh_s
bool visionFaceOnTarget(const VisionFaceData& v, double max_state_age, double pose_fresh_s);

// CENTERED = what centeringFace() calls done, judged on two numbers only:
//   horizontal: |bearing| = |atan2(-x, z)| <= center_tol_deg  (the face's left/right offset only; the vertical offset y is ignored)
//   distance  : vision_face/error z = distance - face_dist within +-dist_tol_m  (accept_closer: nearer than face_dist also counts,
//               the base never reverses because it has no rear lidar)
// and the face is in a fresh pose. Does not depend on vision_face's state string.
bool visionFaceCentered(const VisionFaceData& v, double center_tol_deg, double dist_tol_m, bool accept_closer,
                        double pose_fresh_s, double err_fresh_s);

bool parseFaceFrame(const std::string& json, FaceFrame& out);

// + = face is to the LEFT of the optical axis (counter-clockwise, same sign as a yaw), radians
double faceBearing(const Face& f, const int img_w, const CameraParams& c);

// pinhole range from the face box height (m); rough, the lidar range is preferred when available
double faceRange(const Face& f, const int img_w, const CameraParams& c);

// the face to servo on: the previous one if still visible, otherwise the most central of the confident ones
const Face* pickTarget(const FaceFrame& fr, const int locked_id, const double min_conf, const int img_w, const CameraParams& c);

#endif
