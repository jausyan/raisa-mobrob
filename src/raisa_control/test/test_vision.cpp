#include <gtest/gtest.h>
#include "vision_.hpp"
#include "math_.hpp"

TEST(vision, parsesCentreAndTopLeftBoxes) {
  FaceFrame fr;
  ASSERT_TRUE(parseFaceFrame(R"({"stamp":1.5,"img_w":960,"img_h":540,"faces":[{"id":3,"cx":480,"cy":200,"w":90,"h":110,"conf":0.9},{"x":10,"y":20,"w":40,"h":60}]})", fr));
  ASSERT_EQ(fr.faces.size(), 2u);
  EXPECT_EQ(fr.faces[0].id, 3);
  EXPECT_DOUBLE_EQ(fr.faces[1].cx, 30.0);
  EXPECT_DOUBLE_EQ(fr.faces[1].cy, 50.0);
  EXPECT_EQ(fr.faces[1].id, -1);
}
TEST(vision, rejectsGarbageAndEmptyBoxes) {
  FaceFrame fr;
  EXPECT_FALSE(parseFaceFrame("not json", fr));
  EXPECT_FALSE(parseFaceFrame(R"({"nofaces":1})", fr));
  ASSERT_TRUE(parseFaceFrame(R"({"faces":[{"cx":1,"cy":1,"w":0,"h":5}]})", fr));
  EXPECT_TRUE(fr.faces.empty());
}
TEST(vision, bearingSignAndScale) {
  CameraParams c; c.hfov_deg = 90.0;                    // fx = img_w/2
  Face centre; centre.cx = 480;
  Face left; left.cx = 0;                               // left edge of the image = 45 deg to the left
  Face right; right.cx = 960;
  EXPECT_NEAR(faceBearing(centre, 960, c), 0.0, 1e-9);
  EXPECT_NEAR(faceBearing(left, 960, c), 45.0 * DEG2RAD, 1e-9);
  EXPECT_NEAR(faceBearing(right, 960, c), -45.0 * DEG2RAD, 1e-9);
}
TEST(vision, rangeFromFaceSize) {
  CameraParams c; c.hfov_deg = 90.0; c.face_height_m = 0.22;      // fx = 480 px
  Face f; f.h = 105.6;                                             // 480 * 0.22 / 105.6 = 1.0 m
  EXPECT_NEAR(faceRange(f, 960, c), 1.0, 1e-9);
}
TEST(vision, picksLockedThenMostCentral) {
  CameraParams c;
  FaceFrame fr; fr.img_w = 960;
  Face a; a.id = 1; a.cx = 100; a.cy = 0; a.w = a.h = 50;
  Face b; b.id = 2; b.cx = 470; b.cy = 0; b.w = b.h = 50;
  Face lowconf; lowconf.id = 3; lowconf.cx = 480; lowconf.w = lowconf.h = 50; lowconf.conf = 0.1;
  fr.faces = {a, b, lowconf};
  EXPECT_EQ(pickTarget(fr, -1, 0.5, 960, c)->id, 2);   // most central of the confident ones
  EXPECT_EQ(pickTarget(fr, 1, 0.5, 960, c)->id, 1);    // locked one wins even if off-centre
  fr.faces = {lowconf};
  EXPECT_EQ(pickTarget(fr, -1, 0.5, 960, c), nullptr);
}

// ---- vision_face wiring ----
static VisionFaceData vfd(const std::string &state, double state_age = 0.1, bool det = true, double pose_age = 0.1) {
    VisionFaceData v;
    v.have_state = true;
    v.state = state;
    v.state_age = state_age;
    v.detected = det;
    v.pose_age = pose_age;
    return v;
}

TEST(VisionFace, BearingSignMatchesYaw) {
    EXPECT_NEAR(bearingOfPose(0.0, 1.0), 0.0, 1e-12);
    EXPECT_GT(bearingOfPose(-0.5, 1.0), 0.0);          // face to the left of the optical axis (x is right) = positive
    EXPECT_LT(bearingOfPose(0.5, 1.0), 0.0);
    EXPECT_NEAR(bearingOfPose(-1.0, 1.0), M_PI / 4, 1e-9);
}

TEST(VisionFace, DrivesOnlyInAutonomousStates) {
    for (const char *st : {"SEARCH", "ALIGN", "SETTLE", "APPROACH", "ON_TARGET", "BLOCKED", "HOLD", "RECOVER", "LOST"})
        EXPECT_TRUE(visionFaceDrives(vfd(st), 1.0)) << st;
    for (const char *st : {"DETECTED", "NO_FACE", "PAUSED"}) EXPECT_FALSE(visionFaceDrives(vfd(st), 1.0)) << st;
    EXPECT_FALSE(visionFaceDrives(vfd("ALIGN", 2.0), 1.0));        // stale: vision_face is gone
    EXPECT_FALSE(visionFaceDrives(VisionFaceData(), 1.0));         // never heard from it
}

TEST(VisionFace, OnTargetNeedsStateAndFreshFace) {
    EXPECT_TRUE(visionFaceOnTarget(vfd("ON_TARGET"), 1.0, 0.5));
    EXPECT_FALSE(visionFaceOnTarget(vfd("APPROACH"), 1.0, 0.5));
    EXPECT_FALSE(visionFaceOnTarget(vfd("ON_TARGET", 0.1, false), 1.0, 0.5));      // zero pose / not detected
    EXPECT_FALSE(visionFaceOnTarget(vfd("ON_TARGET", 0.1, true, 0.9), 1.0, 0.5));  // pose too old
    EXPECT_FALSE(visionFaceOnTarget(vfd("ON_TARGET", 3.0), 1.0, 0.5));             // state too old
}

// ---- "centred" = horizontal bearing + distance only ----
static VisionFaceData centeredCase(double x, double y, double z, double dist_err, double pose_age = 0.1, double err_age = 0.1, bool det = true) {
    VisionFaceData v;
    v.detected = det; v.pose_age = pose_age; v.x = x; v.y = y; v.z = z;
    v.have_err = true; v.err_age = err_age; v.dist_err = dist_err;
    return v;
}

TEST(VisionFaceCentered, OnlyTheHorizontalOffsetCounts) {
    // 3 deg off horizontally at 0.5 m (x = -z*tan), at the right distance: centred
    EXPECT_TRUE(visionFaceCentered(centeredCase(-0.5 * std::tan(3 * M_PI / 180), 0.0, 0.5, 0.0), 5, 0.08, true, 0.5, 1.0));
    // a big VERTICAL offset (y) does not matter
    EXPECT_TRUE(visionFaceCentered(centeredCase(0.0, 0.40, 0.5, 0.0), 5, 0.08, true, 0.5, 1.0));
    // 8 deg off horizontally: not centred, whatever the distance
    EXPECT_FALSE(visionFaceCentered(centeredCase(-0.5 * std::tan(8 * M_PI / 180), 0.0, 0.5, 0.0), 5, 0.08, true, 0.5, 1.0));
    EXPECT_FALSE(visionFaceCentered(centeredCase(0.5 * std::tan(8 * M_PI / 180), 0.0, 0.5, 0.0), 5, 0.08, true, 0.5, 1.0));   // either side
}

TEST(VisionFaceCentered, DistanceMustBeAligned) {
    EXPECT_TRUE(visionFaceCentered(centeredCase(0, 0, 0.55, 0.05), 5, 0.08, true, 0.5, 1.0));
    EXPECT_FALSE(visionFaceCentered(centeredCase(0, 0, 0.9, 0.40), 5, 0.08, true, 0.5, 1.0));        // still too far
    EXPECT_TRUE(visionFaceCentered(centeredCase(0, 0, 0.3, -0.20), 5, 0.08, true, 0.5, 1.0));        // closer: accepted (cannot reverse)
    EXPECT_FALSE(visionFaceCentered(centeredCase(0, 0, 0.3, -0.20), 5, 0.08, false, 0.5, 1.0));      // unless the strict mode is on
}

TEST(VisionFaceCentered, NeedsAFreshFace) {
    EXPECT_FALSE(visionFaceCentered(centeredCase(0, 0, 0.5, 0, 0.9), 5, 0.08, true, 0.5, 1.0));      // pose too old
    EXPECT_FALSE(visionFaceCentered(centeredCase(0, 0, 0.5, 0, 0.1, 2.0), 5, 0.08, true, 0.5, 1.0)); // error too old
    EXPECT_FALSE(visionFaceCentered(centeredCase(0, 0, 0.5, 0, 0.1, 0.1, false), 5, 0.08, true, 0.5, 1.0));
    EXPECT_FALSE(visionFaceCentered(VisionFaceData(), 5, 0.08, true, 0.5, 1.0));
}
