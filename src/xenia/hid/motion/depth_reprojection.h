/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_HID_MOTION_DEPTH_REPROJECTION_H_
#define XENIA_HID_MOTION_DEPTH_REPROJECTION_H_

#include <array>
#include <cstdint>
#include <vector>

#include "xenia/hid/motion/motion_types.h"

// Moving a depth image from one camera into another, imaginary one.
//
// A Kinect v2's depth camera is not a Kinect v1's: another resolution
// (512x424), a wider lens and a different place. Resampling its picture
// would stretch the player; instead every depth pixel becomes a point in
// space, the point is moved into the target camera and projected through
// the target's lens, and where several points land on one target pixel the
// nearest wins (as a real camera would see it).
//
// Written from the standard pinhole and Brown-Conrady lens models; the
// distortion inversion is the usual fixed-point iteration.
//
// Lens space throughout: metres, +x to the image's right, +y down, +z
// forward from the lens.

namespace xe {
namespace hid {
namespace motion {

// Where the target camera is relative to the source: a point p in the
// source's lens space is rotation * p + translation in the target's.
// Row-major rotation. The default is "the same place".
// A box of pixels, its edges included.
struct PixelArea {
  int32_t left = 0, top = 0, right = -1, bottom = -1;
  bool Contains(int32_t x, int32_t y) const {
    return x >= left && x <= right && y >= top && y <= bottom;
  }
};

struct CameraPose {
  std::array<float, 9> rotation = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::array<float, 3> translation = {0, 0, 0};
};

// The ray (x/z, y/z) of a pixel position (u, v) through `lens`, with the
// lens distortion removed. Pixel (0, 0)'s centre is at (0.5, 0.5).
std::array<float, 2> PixelToRay(const CameraIntrinsics& lens, float u, float v);

// The pixel position a ray (x/z, y/z) falls on through `lens`, distortion
// applied. The inverse of PixelToRay.
std::array<float, 2> RayToPixel(const CameraIntrinsics& lens, float x, float y);

// Reprojects `source` into a camera with `target_lens`, `target_width` x
// `target_height` pixels, standing at `pose` from the source. Pixels
// nothing lands on are 0 (no reading); the target's own distortion is
// ignored (an imaginary camera has none). Each source point covers as many
// target pixels as its size there needs (up to 3x3), so a coarser source
// does not leave a grid of holes. If `source` has colour, the target does
// too: each pixel the colour of the point that won it (A = 0 where none).
// If it has finer colour (DepthImage::has_fine_colour), each target pixel a
// point covers reads its own spot of the colour picture instead: everywhere,
// or with `fine_colour_areas` only inside those boxes, since it is slow.
DepthImage ReprojectDepth(
    const DepthImage& source, const CameraIntrinsics& target_lens,
    uint32_t target_width, uint32_t target_height, const CameraPose& pose = {},
    const std::vector<PixelArea>* fine_colour_areas = nullptr);

// The same for a target camera in the source's own place, only turned. Then
// which source pixel a target pixel sees does not depend on the depth there,
// so it is worked out once and each frame is a table look-up, several times
// faster than ReprojectDepth. The picture is the same: each target pixel has
// a list of the source pixels that cover it, and the nearest reading wins.
// (Taking only the source pixel closest to its centre made thin limbs a pixel
// thinner, and a title's tracker then put the elbow of a player 3.2 m away
// 20 cm off.) Unlike there, a pixel without a reading keeps its colour.
class DepthRemap {
 public:
  // Writes into `target`, whose memory is used again. Works the table out
  // again when the source's rays or lens, the target or the turn changed.
  // False, with a picture without readings, if `source` has neither usable
  // rays nor a lens.
  bool Apply(const DepthImage& source, const CameraIntrinsics& target_lens,
             uint32_t target_width, uint32_t target_height,
             const std::array<float, 9>& rotation,
             const std::vector<PixelArea>* fine_colour_areas,
             DepthImage& target);

 private:
  // A source pixel that covers a target pixel.
  struct Candidate {
    uint32_t source;    // its index
    float depth_scale;  // target depth / source depth
    // Where in the source picture the target pixel looks (pixel centres at
    // whole numbers).
    float fx, fy;
  };

  bool UpToDate(const DepthImage& source, const CameraIntrinsics& target_lens,
                uint32_t target_width, uint32_t target_height,
                const std::array<float, 9>& rotation) const;
  void Build(const DepthImage& source, const CameraIntrinsics& target_lens,
             uint32_t target_width, uint32_t target_height,
             const std::array<float, 9>& rotation);

  // Target pixel i's are candidates_[starts_[i]] up to starts_[i + 1], in the
  // order of the source picture.
  std::vector<uint32_t> starts_;
  std::vector<Candidate> candidates_;
  // The candidate each target pixel of this frame came from, -1: none.
  std::vector<int32_t> winners_;
  // What the lists were made for.
  uint32_t source_width_ = 0, source_height_ = 0;
  uint32_t target_width_ = 0, target_height_ = 0;
  CameraIntrinsics source_lens_, target_lens_;
  std::array<float, 9> rotation_ = {};
  std::vector<float> rays_;
};

}  // namespace motion
}  // namespace hid
}  // namespace xe

#endif  // XENIA_HID_MOTION_DEPTH_REPROJECTION_H_
