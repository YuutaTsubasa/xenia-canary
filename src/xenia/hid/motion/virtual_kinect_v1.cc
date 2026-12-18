/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/hid/motion/virtual_kinect_v1.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "xenia/base/byte_order.h"

namespace xe {
namespace hid {
namespace motion {

CameraIntrinsics V1DepthLens() {
  CameraIntrinsics lens;
  lens.focal_x = kV1DepthFocalLength;
  lens.focal_y = kV1DepthFocalLength;
  lens.centre_x = kV1DepthWidth * 0.5f;
  lens.centre_y = kV1DepthHeight * 0.5f;
  return lens;
}

DepthImage ReprojectToV1Depth(
    const DepthImage& source, const CameraPose& pose,
    const std::vector<PixelArea>* fine_colour_areas) {
  return ReprojectDepth(source, V1DepthLens(), kV1DepthWidth, kV1DepthHeight,
                        pose, fine_colour_areas);
}

CameraPose V1TiltPose(float degrees) {
  const float angle = degrees * std::numbers::pi_v<float> / 180.0f;
  const float c = std::cos(angle), s = std::sin(angle);
  // Lens space has +y down: a camera tilted up sees what was straight
  // ahead lower in its picture (y' = y cos + z sin).
  CameraPose pose;
  pose.rotation = {1, 0, 0, 0, c, s, 0, -s, c};
  return pose;
}

std::vector<PixelArea> V1HeadAreas(const std::vector<Body>& bodies,
                                   const CameraPose& pose, float half_metres) {
  std::vector<PixelArea> areas;
  const CameraIntrinsics lens = V1DepthLens();
  const auto& r = pose.rotation;
  const auto& t = pose.translation;
  for (const Body& body : bodies) {
    const size_t head = size_t(Joint::kHead);
    if (body.joint_states[head] == JointState::kNotTracked) {
      continue;
    }
    // Skeleton space (+x the player's right, +y up) to lens space (+x the
    // picture's right, +y down), then where the v1 stands.
    const auto& joint = body.joints[head];
    const float px = -joint[0], py = -joint[1], pz = joint[2];
    const float x = r[0] * px + r[1] * py + r[2] * pz + t[0];
    const float y = r[3] * px + r[4] * py + r[5] * pz + t[1];
    const float z = r[6] * px + r[7] * py + r[8] * pz + t[2];
    if (z <= 0.1f) {
      continue;
    }
    const float u = lens.focal_x * x / z + lens.centre_x;
    const float v = lens.focal_y * y / z + lens.centre_y;
    const float half = half_metres * lens.focal_x / z;
    PixelArea area;
    area.left = std::max(0, int32_t(std::floor(u - half)));
    area.top = std::max(0, int32_t(std::floor(v - half)));
    area.right =
        std::min(int32_t(kV1DepthWidth) - 1, int32_t(std::ceil(u + half)));
    area.bottom =
        std::min(int32_t(kV1DepthHeight) - 1, int32_t(std::ceil(v + half)));
    if (area.left <= area.right && area.top <= area.bottom) {
      areas.push_back(area);
    }
  }
  return areas;
}

void FillV1DepthTable(std::span<uint16_t, kV1DepthTableEntries> table) {
  for (size_t i = 0; i < table.size(); ++i) {
    table[i] = uint16_t(i);
  }
}

bool EncodeV1DepthFrame(const DepthImage& depth, std::span<uint8_t> out) {
  if (depth.width != kV1DepthWidth || depth.height != kV1DepthHeight ||
      depth.millimetres.size() != size_t(kV1DepthWidth) * kV1DepthHeight ||
      out.size() != kV1DepthFrameBytes) {
    return false;
  }
  auto* pixels = reinterpret_cast<uint16_t*>(out.data());
  for (size_t i = 0; i < depth.millimetres.size(); ++i) {
    uint16_t mm = std::min(depth.millimetres[i], kV1DepthMaxValue);
    pixels[i] = xe::byte_swap(mm);
  }
  return true;
}

namespace {

// Full-range BT.601 (as JPEG uses), rounded and kept in 0..255.
uint8_t ToByte(float value) {
  return uint8_t(std::clamp(value + 0.5f, 0.0f, 255.0f));
}
float Luma(const uint8_t* rgba) {
  return 0.299f * rgba[0] + 0.587f * rgba[1] + 0.114f * rgba[2];
}

void EncodeUyvy(const DepthImage& depth, std::span<uint8_t> out) {
  for (uint32_t y = 0; y < kV1ColourHeight; ++y) {
    for (uint32_t x = 0; x < kV1ColourWidth; x += 2) {
      size_t i = size_t(y) * kV1ColourWidth + x;
      const uint8_t* left = &depth.rgba[i * 4];
      const uint8_t* right = left + 4;
      uint8_t* pair = &out[i * 2];
      if (!left[3] && !right[3]) {
        std::fill_n(pair, 4, kV1ColourGrey);
        continue;
      }
      // A pixel the colour camera didn't see borrows its neighbour's colour.
      if (!left[3]) left = right;
      if (!right[3]) right = left;
      float r = (left[0] + right[0]) * 0.5f;
      float g = (left[1] + right[1]) * 0.5f;
      float b = (left[2] + right[2]) * 0.5f;
      pair[0] = ToByte(128.0f - 0.168736f * r - 0.331264f * g + 0.5f * b);
      pair[1] = ToByte(Luma(left));
      pair[2] = ToByte(128.0f + 0.5f * r - 0.418688f * g - 0.081312f * b);
      pair[3] = ToByte(Luma(right));
    }
  }
}

}  // namespace

bool EncodeV1ColourFrame(const DepthImage& depth, std::span<uint8_t> out) {
  if (depth.width != kV1ColourWidth || depth.height != kV1ColourHeight ||
      !depth.has_colour()) {
    return false;
  }
  if (out.size() == kV1ColourFrameBytes * 2) {
    EncodeUyvy(depth, out);
    return true;
  }
  if (out.size() != kV1ColourFrameBytes) {
    return false;
  }
  for (uint32_t y = 0; y < kV1ColourHeight; ++y) {
    for (uint32_t x = 0; x < kV1ColourWidth; ++x) {
      size_t i = size_t(y) * kV1ColourWidth + x;
      const uint8_t* rgba = &depth.rgba[i * 4];
      // GRBG: green where x + y is even, red on even rows, blue on odd.
      size_t channel = (x + y) % 2 == 0 ? 1 : (y % 2 == 0 ? 0 : 2);
      out[i] = rgba[3] ? rgba[channel] : kV1ColourGrey;
    }
  }
  return true;
}

void ScaleV1ColourFrame(std::span<uint8_t> frame, float brightness) {
  if (!(brightness >= 0.0f) || std::abs(brightness - 1.0f) < 1.0f / 512) {
    return;
  }
  // Every possible byte once, then a look-up for each of the frame's.
  std::array<uint8_t, 256> scaled;
  for (int i = 0; i < 256; ++i) {
    scaled[i] = ToByte(i * brightness);
  }
  if (frame.size() == kV1ColourFrameBytes * 2) {
    // U Y0 V Y1: even bytes are chroma, odd bytes luma.
    std::array<uint8_t, 256> chroma;
    for (int i = 0; i < 256; ++i) {
      chroma[i] = ToByte(128.0f + (i - 128.0f) * brightness);
    }
    for (size_t i = 0; i < frame.size(); i += 2) {
      frame[i] = chroma[frame[i]];
      frame[i + 1] = scaled[frame[i + 1]];
    }
    return;
  }
  for (uint8_t& value : frame) {
    value = scaled[value];
  }
}

}  // namespace motion
}  // namespace hid
}  // namespace xe
