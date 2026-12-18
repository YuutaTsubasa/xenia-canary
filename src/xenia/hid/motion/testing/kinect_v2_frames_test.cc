/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include <cmath>
#include <limits>
#include <vector>

#include "xenia/hid/motion/kinect_v2_frames.h"
#include "xenia/hid/motion/virtual_kinect_v1.h"

#include "third_party/catch/include/catch.hpp"

namespace xe::hid::motion::test {

namespace {

// A Kinect v2 frame that sees nothing but one pixel, whose table entry is
// (table_x, table_y) in SDK camera space, at `mm`.
DepthImage OnePoint(float table_x, float table_y, uint16_t mm) {
  std::vector<float> table(size_t(kV2DepthWidth) * kV2DepthHeight * 2, 0.0f);
  table[0] = table_x;
  table[1] = table_y;
  DepthImage depth;
  depth.width = kV2DepthWidth;
  depth.height = kV2DepthHeight;
  depth.millimetres.assign(size_t(kV2DepthWidth) * kV2DepthHeight, 0);
  depth.millimetres[0] = mm;
  depth.rays = KinectV2TableToRays(table);
  return depth;
}

// Where the one point lands in the virtual v1's picture: the middle of the
// pixels it covers.
bool FindPoint(const DepthImage& v1, float& x, float& y) {
  float sum_x = 0, sum_y = 0;
  int count = 0;
  for (uint32_t py = 0; py < v1.height; ++py) {
    for (uint32_t px = 0; px < v1.width; ++px) {
      if (v1.millimetres[size_t(py) * v1.width + px]) {
        sum_x += px + 0.5f;
        sum_y += py + 0.5f;
        ++count;
      }
    }
  }
  if (!count) {
    return false;
  }
  x = sum_x / count;
  y = sum_y / count;
  return true;
}

}  // namespace

// A Kinect v1 sends its picture as the camera sees it, not mirrored
// (docs/kinect-pscam.md section 11). Something on the sensor's own left, the
// SDK's +X, is on the left of that picture; something above is at the top.
TEST_CASE("Kinect v2 points keep their side in the v1 picture",
          "[motion][kinect_v2]") {
  float x, y;
  REQUIRE(FindPoint(ReprojectToV1Depth(OnePoint(0.3f, 0.0f, 2000)), x, y));
  REQUIRE(x < 320);
  REQUIRE(std::abs(y - 240.0f) <= 1.0f);

  REQUIRE(FindPoint(ReprojectToV1Depth(OnePoint(-0.3f, 0.0f, 2000)), x, y));
  REQUIRE(x >= 320);

  REQUIRE(FindPoint(ReprojectToV1Depth(OnePoint(0.0f, 0.2f, 2000)), x, y));
  REQUIRE(y < 240);
  REQUIRE(std::abs(x - 320.0f) <= 1.0f);
}

TEST_CASE("Kinect v2 point lands where the v1 lens puts it",
          "[motion][kinect_v2]") {
  float x, y;
  REQUIRE(FindPoint(ReprojectToV1Depth(OnePoint(0.3f, -0.1f, 2000)), x, y));
  CameraIntrinsics lens = V1DepthLens();
  // x/z = -0.3, y/z = +0.1 in lens space.
  REQUIRE(std::abs(x - (lens.centre_x - 0.3f * lens.focal_x)) <= 1.0f);
  REQUIRE(std::abs(y - (lens.centre_y + 0.1f * lens.focal_y)) <= 1.0f);
}

TEST_CASE("An empty Kinect v2 table is not taken as real",
          "[motion][kinect_v2]") {
  std::vector<float> table(size_t(kV2DepthWidth) * kV2DepthHeight * 2, 0.0f);
  REQUIRE_FALSE(KinectV2TableLooksValid(table, kV2DepthWidth, kV2DepthHeight));
  table[0] = 0.72f;
  table[1] = 0.6f;
  REQUIRE(KinectV2TableLooksValid(table, kV2DepthWidth, kV2DepthHeight));
  table[0] = std::nanf("");
  REQUIRE_FALSE(KinectV2TableLooksValid(table, kV2DepthWidth, kV2DepthHeight));
  REQUIRE_FALSE(KinectV2TableLooksValid(table, 10, 10));
}

TEST_CASE("Each depth pixel takes the colour where the mapping points",
          "[motion][kinect_v2]") {
  // A 4x2 colour image: pixel (x, y) has red x * 10, green y * 10.
  std::vector<uint8_t> colour(4 * 2 * 4);
  for (uint32_t y = 0; y < 2; ++y) {
    for (uint32_t x = 0; x < 4; ++x) {
      uint8_t* p = &colour[(y * 4 + x) * 4];
      p[0] = uint8_t(x * 10);
      p[1] = uint8_t(y * 10);
      p[2] = 7;
      p[3] = 0;  // the SDK's alpha is not used
    }
  }
  const float inf = std::numeric_limits<float>::infinity();
  // Four depth pixels: one on (3, 1), one rounding to (1, 0), one with no
  // place (no depth reading), one outside the colour image.
  std::vector<float> points = {3.0f, 1.0f, 0.6f, -0.4f, -inf, -inf,
                               4.0f, 0.0f};
  auto rgba = KinectV2ColourOnDepth(points, colour, 4, 2);
  REQUIRE(rgba.size() == 16);
  REQUIRE(rgba[0] == 30);
  REQUIRE(rgba[1] == 10);
  REQUIRE(rgba[2] == 7);
  REQUIRE(rgba[3] == 255);
  REQUIRE(rgba[4] == 10);
  REQUIRE(rgba[5] == 0);
  REQUIRE(rgba[7] == 255);
  REQUIRE(rgba[11] == 0);
  REQUIRE(rgba[15] == 0);

  // A colour image of the wrong size gives no colour at all.
  auto none = KinectV2ColourOnDepth(points, colour, 5, 2);
  for (size_t i = 3; i < none.size(); i += 4) {
    REQUIRE(none[i] == 0);
  }
}

TEST_CASE("A Kinect v2 body maps onto the v1's joints",
          "[motion][kinect_v2]") {
  std::vector<KinectV2Joint> joints;
  for (int32_t type = 0; type < int32_t(kV2JointCount); ++type) {
    joints.push_back({type, 0.01f * type, 0.0f, 2.0f, 2});
  }
  joints[3] = {3, 0.1f, 0.5f, 2.2f, 2};    // Head
  joints[20] = {20, 0.0f, 0.3f, 2.1f, 1};  // SpineShoulder, inferred
  joints[15].state = 0;                    // FootLeft not tracked
  joints.push_back({99, 9.0f, 9.0f, 9.0f, 2});  // unknown: left out

  Body body = KinectV2Body(joints, 0x1234567800000042ull);
  REQUIRE(body.tracking_id == 0x42);
  auto at = [&](Joint joint) { return body.joints[size_t(joint)]; };
  auto state = [&](Joint joint) { return body.joint_states[size_t(joint)]; };
  REQUIRE(at(Joint::kHead)[0] == Approx(0.1f));
  REQUIRE(at(Joint::kHead)[1] == Approx(0.5f));
  REQUIRE(at(Joint::kHead)[2] == Approx(2.2f));
  REQUIRE(state(Joint::kHead) == JointState::kTracked);
  REQUIRE(at(Joint::kShoulderCenter)[1] == Approx(0.3f));
  REQUIRE(state(Joint::kShoulderCenter) == JointState::kInferred);
  REQUIRE(at(Joint::kHipCenter)[0] == Approx(0.0f));       // SpineBase
  REQUIRE(at(Joint::kSpine)[0] == Approx(0.01f));          // SpineMid
  REQUIRE(at(Joint::kHandRight)[0] == Approx(0.11f));      // same index
  REQUIRE(state(Joint::kFootLeft) == JointState::kNotTracked);
  REQUIRE(at(Joint::kFootRight)[0] == Approx(0.19f));
}

TEST_CASE("Kinect v2 flying pixels are taken out, surfaces are kept",
          "[motion][kinect_v2]") {
  constexpr uint32_t kWidth = 20, kHeight = 10;
  // An arm 2 m away in columns 5 to 11, the wall 3 m away, and between them
  // a column of mixed readings on each side.
  std::vector<uint16_t> depth(kWidth * kHeight);
  for (uint32_t y = 0; y < kHeight; ++y) {
    for (uint32_t x = 0; x < kWidth; ++x) {
      depth[y * kWidth + x] = x >= 5 && x <= 11    ? 2000
                              : x == 4 || x == 12 ? 2500
                                                  : 3000;
    }
  }
  depth[5 * kWidth + 8] = 0;  // a lone hole in the arm
  std::vector<uint16_t> out(depth.size(), 0xFFFF);
  KinectV2RemoveFlyingPixels(depth, kWidth, kHeight, out);
  for (uint32_t y = 0; y < kHeight; ++y) {
    CHECK(out[y * kWidth + 4] == 0);
    CHECK(out[y * kWidth + 12] == 0);
    CHECK(out[y * kWidth + 7] == 2000);  // beside the hole
    CHECK(out[y * kWidth + 8] == (y == 5 ? 0 : 2000));
    CHECK(out[y * kWidth + 0] == 3000);  // the picture's edge
    CHECK(out[y * kWidth + 19] == 3000);
  }
}

TEST_CASE("Kinect v2 flying pixel filter keeps a slanted surface",
          "[motion][kinect_v2]") {
  // A floor: 30 mm farther with every row, as seen about 3 m away.
  constexpr uint32_t kWidth = 8, kHeight = 12;
  std::vector<uint16_t> depth(kWidth * kHeight);
  for (uint32_t i = 0; i < depth.size(); ++i) {
    depth[i] = uint16_t(3000 - 30 * (i / kWidth));
  }
  std::vector<uint16_t> out(depth.size());
  KinectV2RemoveFlyingPixels(depth, kWidth, kHeight, out);
  CHECK(out == depth);
}

}  // namespace xe::hid::motion::test
