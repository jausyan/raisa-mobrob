#include "vision_.hpp"
#include <cmath>
#include <nlohmann/json.hpp>
#include "math_.hpp"

bool parseFaceFrame(const std::string& text, FaceFrame& out){
    auto j = nlohmann::json::parse(text, nullptr, false);
    if (j.is_discarded() || !j.is_object() || !j.contains("faces") || !j["faces"].is_array()) return false;
    FaceFrame fr;
    fr.stamp = j.value("stamp", 0.0);
    fr.img_w = j.value("img_w", 960);
    fr.img_h = j.value("img_h", 540);
    for (const auto& e : j["faces"]) {
        Face f;
        f.id = e.value("id", -1);
        f.w = e.value("w", 0.0);
        f.h = e.value("h", 0.0);
        f.conf = e.value("conf", 1.0);
        if (e.contains("cx")) { f.cx = e.value("cx", 0.0); f.cy = e.value("cy", 0.0); }
        else { f.cx = e.value("x", 0.0) + f.w / 2; f.cy = e.value("y", 0.0) + f.h / 2; }
        if (f.w <= 0 || f.h <= 0) continue;
        fr.faces.push_back(f);
    }
    out = fr;
    return true;
}

static double focalPx(const int img_w, const CameraParams& c){
    return (img_w / 2.0) / std::tan(c.hfov_deg * DEG2RAD / 2.0);
}

double faceBearing(const Face& f, const int img_w, const CameraParams& c){
    return -std::atan((f.cx - img_w / 2.0) / focalPx(img_w, c));
}

double faceRange(const Face& f, const int img_w, const CameraParams& c){
    if (f.h <= 0) return -1.0;
    return focalPx(img_w, c) * c.face_height_m / f.h;
}

const Face* pickTarget(const FaceFrame& fr, const int locked_id, const double min_conf, const int img_w, const CameraParams& c){
    const Face* best = nullptr;
    double best_b = 1e9;
    for (const auto& f : fr.faces) {
        if (f.conf < min_conf) continue;
        if (locked_id >= 0 && f.id == locked_id) return &f;
        double b = std::fabs(faceBearing(f, img_w, c));
        if (b < best_b) { best_b = b; best = &f; }
    }
    return best;
}

double bearingOfPose(double x, double z) { return std::atan2(-x, z); }

bool visionFaceDrives(const VisionFaceData& v, double max_state_age) {
    if (!v.have_state || v.state_age > max_state_age) return false;
    return v.state != "DETECTED" && v.state != "NO_FACE" && v.state != "PAUSED";
}

bool visionFaceOnTarget(const VisionFaceData& v, double max_state_age, double pose_fresh_s) {
    return v.have_state && v.state_age <= max_state_age && v.state == "ON_TARGET" && v.detected && v.pose_age <= pose_fresh_s;
}

bool visionFaceCentered(const VisionFaceData& v, double center_tol_deg, double dist_tol_m, bool accept_closer,
                        double pose_fresh_s, double err_fresh_s) {
    if (!v.detected || v.pose_age > pose_fresh_s || !v.have_err || v.err_age > err_fresh_s || v.z <= 0.0) return false;
    if (std::fabs(bearingOfPose(v.x, v.z)) > center_tol_deg * M_PI / 180.0) return false;
    return accept_closer ? v.dist_err <= dist_tol_m : std::fabs(v.dist_err) <= dist_tol_m;
}
