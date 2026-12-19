/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_HID_MOTION_TIME_OF_FLIGHT_H_
#define XENIA_HID_MOTION_TIME_OF_FLIGHT_H_

#include <cstdint>
#include <vector>

#include "xenia/hid/motion/motion_types.h"

// Making a time-of-flight camera's depth (a Kinect v2's) look like the
// Kinect v1's, which a title's tracker is made for.
//
// The order follows dsons/xenia-kinect2 (BSD-3-Clause): even out the noise in
// the sensor's own picture, see it through the v1's lens, and only then clear
// the edges, in that larger picture. Clearing them in the sensor's own,
// coarser picture takes too much off the arms and legs, and the title's
// tracker can lose the player.

namespace xe {
namespace hid {
namespace motion {

// The distances a Kinect v1 gives a reading for.
constexpr uint16_t kV1NearestMillimetres = 400;
constexpr uint16_t kV1FarthestMillimetres = 4500;

// Evens out the noise: each reading becomes the weighted mean of the 3x3
// readings around it that are on the same surface (about as far away), so
// edges stay sharp and missing readings stay missing. For the sensor's own
// picture, before it is reprojected.
class DepthSmoother {
 public:
  void Apply(DepthImage& depth);

 private:
  std::vector<uint16_t> smoothed_;  // used again for each frame
};

// Clears the readings along edges, where a time-of-flight camera mixes the
// near and the far surface into distances that nothing is at, and those
// outside the v1's range. A reading stays if the 3x3 pixels around it, a
// missing one counting as 0, differ by at most 60 mm or 1/25 of its
// distance. Colour stays. For the picture through the v1's lens. After
// Kinect2ToKinect1::ConvertDepth in dsons/xenia-kinect2 (BSD-3-Clause,
// src/xenia/kernel/xboxkrnl/nui_kinect2_convert.h).
class DepthEdgeCleaner {
 public:
  void Apply(DepthImage& depth);

 private:
  // Each pixel's smallest and largest of the three in its row.
  std::vector<uint16_t> row_low_, row_high_;
};

}  // namespace motion
}  // namespace hid
}  // namespace xe

#endif  // XENIA_HID_MOTION_TIME_OF_FLIGHT_H_
