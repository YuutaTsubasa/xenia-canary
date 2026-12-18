/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_HID_MOTION_KINECT_V2_FRAMES_H_
#define XENIA_HID_MOTION_KINECT_V2_FRAMES_H_

#include <cstdint>
#include <span>
#include <vector>

#include "xenia/hid/motion/motion_types.h"

// The parts of the Kinect v2 backend that need no Kinect: turning what the
// Kinect for Windows SDK 2.0 reports into motion-capture types. Kept apart
// from the device code so they build and are tested on every platform.

namespace xe {
namespace hid {
namespace motion {

// The Kinect v2's depth image size.
constexpr uint32_t kV2DepthWidth = 512;
constexpr uint32_t kV2DepthHeight = 424;

// The SDK's depth-to-camera-space table (ICoordinateMapper::
// GetDepthFrameToCameraSpaceTable) gives, per depth pixel, X and Y such that
// the point seen at depth z metres is (X * z, Y * z, z) in the SDK's camera
// space: +X to the sensor's left (the player's right), +Y up, +Z out of the
// sensor. Our lens space looks out of the camera with +x right and +y down,
// so both axes turn round. `table` is X, Y pairs; the result is the rays of
// DepthImage::rays. Entries that are not finite stay not finite (the
// reprojection skips them).
std::vector<float> KinectV2TableToRays(std::span<const float> table);

// Whether a table looks real. Until the sensor has sent its calibration the
// SDK may hand back a table of zeros; a real one spreads out to the edges of
// the roughly 70 by 60 degree view.
bool KinectV2TableLooksValid(std::span<const float> table, uint32_t width,
                             uint32_t height);

// Takes the "flying pixels" out of a Kinect v2 depth picture. Along every
// edge, a time-of-flight camera's pixels see both surfaces at once and read
// somewhere between the two, differently in every frame; a Kinect v1 reads
// nothing there, and a title's tracker, made for the v1, takes them for part
// of the hand or arm. A pixel is cleared (0, no reading) when the readings
// in the 3x3 pixels around it lie farther apart than 60 mm or 1/25 of its
// own distance, whichever is more. The rule and its limits are
// dsons/xenia-kinect2's (BSD-3-Clause, nui_kinect2_convert.h); unlike there,
// missing readings do not count, so a lone hole does not grow.
// `depth` and `out` are `width` x `height` millimetres, and not the same
// memory.
void KinectV2RemoveFlyingPixels(std::span<const uint16_t> depth, uint32_t width,
                                uint32_t height, std::span<uint16_t> out);

// The Kinect v2's colour image size.
constexpr uint32_t kV2ColourWidth = 1920;
constexpr uint32_t kV2ColourHeight = 1080;

// The colour of each depth pixel's point (DepthImage::rgba). `points` is
// the SDK's depth-frame-to-colour mapping (ICoordinateMapper::
// MapDepthFrameToColorSpace): for each depth pixel, X and Y, the place in
// the colour image (`colour_rgba`, `colour_width` x `colour_height`, R G B
// A) where the colour camera saw that point; pixel (0, 0)'s centre is at
// (0, 0). A point the mapping has no place for (not finite, or outside the
// colour image, as for pixels without a depth reading) gets A = 0.
std::vector<uint8_t> KinectV2ColourOnDepth(std::span<const float> points,
                                           std::span<const uint8_t> colour_rgba,
                                           uint32_t colour_width,
                                           uint32_t colour_height);

// The SDK tracks up to six people, each with 25 joints.
constexpr uint32_t kV2BodyCount = 6;
constexpr uint32_t kV2JointCount = 25;

// One of the SDK's Joint records (IBody::GetJoints), laid out as the SDK
// lays it out: its JointType, its place in camera space (metres, the same
// axes as our skeleton space) and its TrackingState (0 not tracked,
// 1 inferred, 2 tracked).
struct KinectV2Joint {
  int32_t type;
  float x, y, z;
  int32_t state;
};
static_assert(sizeof(KinectV2Joint) == 20);

// A person the SDK tracks, as a Body: its 25 joints mapped onto the v1's 20.
// The v2's spine base, spine middle and spine at the shoulders stand in for
// the v1's hip centre, spine and shoulder centre; neck, hand tips and thumbs
// have no v1 joint. Joints of an unknown type are left out.
Body KinectV2Body(std::span<const KinectV2Joint> joints, uint64_t tracking_id);

}  // namespace motion
}  // namespace hid
}  // namespace xe

#endif  // XENIA_HID_MOTION_KINECT_V2_FRAMES_H_
