/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/hid/motion/test_device.h"

#include <cmath>
#include <utility>

#include "third_party/catch/include/catch.hpp"

namespace xe::hid::motion::test {

TEST_CASE("The test device is always there and sees one player",
          "[motion][test_device]") {
  TestMotionDevice device;
  REQUIRE(device.Open());
  REQUIRE(device.status().state == MotionDeviceState::kRunning);

  SensorFrame frame;
  REQUIRE(device.GetNewestFrame(frame));
  REQUIRE(frame.number >= 1);
  REQUIRE(frame.bodies.size() == 1);
  REQUIRE(frame.depth.width == 640);
  REQUIRE(frame.depth.height == 480);
  // The player stands in the middle, 2.5 m away, nearer than the back wall.
  uint16_t middle = frame.depth.millimetres[size_t(220) * 640 + 320];
  REQUIRE(middle > 2300);
  REQUIRE(middle < 2600);

  // Asking again within the same 1/30 s gives nothing new.
  SensorFrame again = frame;
  again.number = frame.number + 1000000;
  REQUIRE_FALSE(device.GetNewestFrame(again));
}

TEST_CASE("The test player raises a hand in front of them now and then",
          "[motion][test_device]") {
  Body standing = TestMotionDevice::StandingPlayer();
  // Standing for the first 4 s.
  Body early = TestMotionDevice::RaisingHandPlayer(1.0);
  REQUIRE(early.joints == standing.joints);
  // Then the right hand is up at the shoulder, nearer the sensor.
  for (double seconds : {5.0, 8.0, 11.5, 17.0}) {
    Body up = TestMotionDevice::RaisingHandPlayer(seconds);
    const auto& hand = up.joints[size_t(Joint::kHandRight)];
    const auto& shoulder = up.joints[size_t(Joint::kShoulderRight)];
    REQUIRE(hand[1] > shoulder[1]);
    REQUIRE(hand[2] < shoulder[2] - 0.4f);
    // The left hand stays down.
    REQUIRE(up.joints[size_t(Joint::kHandLeft)] ==
            standing.joints[size_t(Joint::kHandLeft)]);
  }
  // And it moves from side to side.
  float x5 = TestMotionDevice::RaisingHandPlayer(5.0)
                 .joints[size_t(Joint::kHandRight)][0];
  float x7 = TestMotionDevice::RaisingHandPlayer(7.0)
                 .joints[size_t(Joint::kHandRight)][0];
  REQUIRE(x5 - x7 > 0.25f);
  // And comes down again at the start of the next 12 s.
  REQUIRE(TestMotionDevice::RaisingHandPlayer(13.0).joints == standing.joints);
}

TEST_CASE("The test player can raise a hand above the head",
          "[motion][test_device]") {
  Body standing = TestMotionDevice::StandingPlayer();
  REQUIRE(TestMotionDevice::HandAboveHeadPlayer(1.0).joints == standing.joints);
  Body up = TestMotionDevice::HandAboveHeadPlayer(6.0);
  const auto& hand = up.joints[size_t(Joint::kHandRight)];
  const auto& head = up.joints[size_t(Joint::kHead)];
  REQUIRE(hand[1] > head[1] + 0.3f);
  // Straight up, not reaching towards the sensor.
  REQUIRE(hand[2] > head[2] - 0.2f);
  // It never moves more than 20 cm between two frames.
  for (int frame = 1; frame < 12 * 30; ++frame) {
    auto before = TestMotionDevice::HandAboveHeadPlayer((frame - 1) / 30.0)
                      .joints[size_t(Joint::kHandRight)];
    auto after = TestMotionDevice::HandAboveHeadPlayer(frame / 30.0)
                     .joints[size_t(Joint::kHandRight)];
    REQUIRE(std::hypot(after[0] - before[0], after[1] - before[1],
                       after[2] - before[2]) < 0.2f);
  }
}

TEST_CASE("The test player can hold a hand anywhere", "[motion][test_device]") {
  Body body = TestMotionDevice::PointingPlayer({0.1f, 0.2f, 0.4f});
  auto shoulder = body.joints[size_t(Joint::kShoulderRight)];
  auto hand = body.joints[size_t(Joint::kHandRight)];
  REQUIRE(hand[0] - shoulder[0] == Approx(0.1f));
  REQUIRE(hand[1] - shoulder[1] == Approx(0.2f));
  // Nearer the sensor.
  REQUIRE(shoulder[2] - hand[2] == Approx(0.4f));
  // It gets there a little at a time, and then stays.
  auto moved = TestMotionDevice::MoveTowards({0, 0, 0}, {0, 0.1f, 0}, 0.04f);
  REQUIRE(moved[1] == Approx(0.04f));
  moved = TestMotionDevice::MoveTowards(moved, {0, 0.1f, 0}, 0.1f);
  REQUIRE(moved[1] == 0.1f);
}

TEST_CASE("The test player's left arm is the right one in a mirror",
          "[motion][test_device]") {
  Body body = TestMotionDevice::PointingPlayer({0.1f, 0.2f, 0.4f});
  TestMotionDevice::PointArm(body, {0.1f, 0.2f, 0.4f}, true);
  for (auto [left, right] : {std::pair(Joint::kElbowLeft, Joint::kElbowRight),
                             std::pair(Joint::kWristLeft, Joint::kWristRight),
                             std::pair(Joint::kHandLeft, Joint::kHandRight)}) {
    const auto& l = body.joints[size_t(left)];
    const auto& r = body.joints[size_t(right)];
    REQUIRE(l[0] == Approx(-r[0]));
    REQUIRE(l[1] == Approx(r[1]));
    REQUIRE(l[2] == Approx(r[2]));
  }
}

}  // namespace xe::hid::motion::test
