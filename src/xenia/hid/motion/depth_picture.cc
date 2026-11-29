/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/hid/motion/depth_picture.h"

#include <algorithm>
#include <cmath>

#include "xenia/hid/motion/depth_reprojection.h"

namespace xe {
namespace hid {
namespace motion {

namespace {

void PutU16(std::vector<uint8_t>& out, size_t at, uint32_t value) {
  out[at] = uint8_t(value);
  out[at + 1] = uint8_t(value >> 8);
}

void PutU32(std::vector<uint8_t>& out, size_t at, uint32_t value) {
  PutU16(out, at, value & 0xFFFF);
  PutU16(out, at + 2, value >> 16);
}

uint8_t Grey(uint16_t mm) {
  if (!mm) {
    return 0;
  }
  constexpr int kNear = 500, kFar = 4500;
  int clamped = std::clamp(int(mm), kNear, kFar);
  // 255 at 0.5 m down to 40 at 4.5 m, so the far wall is still not black.
  return uint8_t(255 - (clamped - kNear) * (255 - 40) / (kFar - kNear));
}

}  // namespace

DepthSummary SummarizeDepth(const DepthImage& depth) {
  DepthSummary summary;
  const size_t count = size_t(depth.width) * depth.height;
  if (!count || depth.millimetres.size() != count) {
    return summary;
  }
  size_t with_reading = 0;
  for (uint16_t mm : depth.millimetres) {
    if (!mm) {
      continue;
    }
    ++with_reading;
    if (!summary.nearest_mm || mm < summary.nearest_mm) {
      summary.nearest_mm = mm;
    }
    if (mm < 3000) {
      ++summary.nearer_than_3m;
    }
  }
  summary.with_reading = float(with_reading) / float(count);
  summary.middle_mm =
      depth.millimetres[size_t(depth.height / 2) * depth.width +
                        depth.width / 2];
  return summary;
}

HeadSummary SummarizeHead(const DepthImage& depth,
                          const std::array<float, 3>& head) {
  HeadSummary summary;
  if (!depth.width || !depth.height || !depth.lens.valid() ||
      head[2] <= 0.1f) {
    return summary;
  }
  auto pixel = RayToPixel(depth.lens, head[0] / head[2], head[1] / head[2]);
  const int32_t x = int32_t(std::floor(pixel[0]));
  const int32_t y = int32_t(std::floor(pixel[1]));
  if (x < 0 || y < 0 || x >= int32_t(depth.width) ||
      y >= int32_t(depth.height)) {
    return summary;
  }
  summary.in_picture = true;
  summary.x = x;
  summary.y = y;
  const int32_t half = std::max(
      1, int32_t(std::lround(0.15f * depth.lens.focal_x / head[2])));
  summary.size = uint32_t(half * 2 + 1);
  if (!depth.has_colour()) {
    return summary;
  }
  const int32_t left = std::max(0, x - half);
  const int32_t right = std::min(int32_t(depth.width) - 1, x + half);
  const int32_t top = std::max(0, y - half);
  const int32_t bottom = std::min(int32_t(depth.height) - 1, y + half);
  auto at = [&](int32_t px, int32_t py) {
    return &depth.rgba[(size_t(py) * depth.width + px) * 4];
  };
  auto luma = [](const uint8_t* rgba) {
    return 0.299f * rgba[0] + 0.587f * rgba[1] + 0.114f * rgba[2];
  };
  double sum = 0, sum_squares = 0, saturation = 0, steps = 0;
  size_t coloured = 0, step_count = 0;
  for (int32_t py = top; py <= bottom; ++py) {
    for (int32_t px = left; px <= right; ++px) {
      const uint8_t* rgba = at(px, py);
      if (!rgba[3]) {
        continue;
      }
      ++coloured;
      float l = luma(rgba);
      sum += l;
      sum_squares += double(l) * l;
      saturation += std::max({rgba[0], rgba[1], rgba[2]}) -
                    std::min({rgba[0], rgba[1], rgba[2]});
      if (px < right && at(px + 1, py)[3]) {
        steps += std::abs(luma(at(px + 1, py)) - l);
        ++step_count;
      }
      if (py < bottom && at(px, py + 1)[3]) {
        steps += std::abs(luma(at(px, py + 1)) - l);
        ++step_count;
      }
    }
  }
  const size_t area = size_t(right - left + 1) * size_t(bottom - top + 1);
  summary.with_colour = float(coloured) / float(area);
  if (coloured) {
    double mean = sum / coloured;
    summary.brightness = float(mean);
    summary.contrast =
        float(std::sqrt(std::max(0.0, sum_squares / coloured - mean * mean)));
    summary.saturation = float(saturation / coloured);
  }
  if (step_count) {
    summary.sharpness = float(steps / step_count);
  }
  return summary;
}

std::vector<uint8_t> DepthToBitmap(const DepthImage& depth) {
  const size_t count = size_t(depth.width) * depth.height;
  if (!count || depth.millimetres.size() != count) {
    return {};
  }
  // BITMAPFILEHEADER (14) + BITMAPINFOHEADER (40) + 256 grey palette
  // entries, then rows padded to 4 bytes. A negative height means the rows
  // are stored top first.
  const uint32_t row_bytes = (depth.width + 3) & ~3u;
  const uint32_t pixels_at = 14 + 40 + 256 * 4;
  std::vector<uint8_t> out(pixels_at + size_t(row_bytes) * depth.height, 0);
  out[0] = 'B';
  out[1] = 'M';
  PutU32(out, 2, uint32_t(out.size()));
  PutU32(out, 10, pixels_at);
  PutU32(out, 14, 40);
  PutU32(out, 18, depth.width);
  PutU32(out, 22, uint32_t(-int32_t(depth.height)));
  PutU16(out, 26, 1);  // planes
  PutU16(out, 28, 8);  // bits per pixel
  PutU32(out, 46, 256);  // palette entries
  for (uint32_t i = 0; i < 256; ++i) {
    size_t at = 54 + i * 4;
    out[at] = out[at + 1] = out[at + 2] = uint8_t(i);
  }
  for (uint32_t y = 0; y < depth.height; ++y) {
    for (uint32_t x = 0; x < depth.width; ++x) {
      out[pixels_at + size_t(y) * row_bytes + x] =
          Grey(depth.millimetres[size_t(y) * depth.width + x]);
    }
  }
  return out;
}

std::vector<uint8_t> ColourToBitmap(const DepthImage& depth) {
  if (!depth.width || !depth.height || !depth.has_colour()) {
    return {};
  }
  // BITMAPFILEHEADER (14) + BITMAPINFOHEADER (40), then B G R rows padded
  // to 4 bytes, top first (negative height).
  const uint32_t row_bytes = (depth.width * 3 + 3) & ~3u;
  const uint32_t pixels_at = 14 + 40;
  std::vector<uint8_t> out(pixels_at + size_t(row_bytes) * depth.height, 0);
  out[0] = 'B';
  out[1] = 'M';
  PutU32(out, 2, uint32_t(out.size()));
  PutU32(out, 10, pixels_at);
  PutU32(out, 14, 40);
  PutU32(out, 18, depth.width);
  PutU32(out, 22, uint32_t(-int32_t(depth.height)));
  PutU16(out, 26, 1);   // planes
  PutU16(out, 28, 24);  // bits per pixel
  for (uint32_t y = 0; y < depth.height; ++y) {
    for (uint32_t x = 0; x < depth.width; ++x) {
      const uint8_t* rgba = &depth.rgba[(size_t(y) * depth.width + x) * 4];
      uint8_t* bgr = &out[pixels_at + size_t(y) * row_bytes + x * 3];
      bool seen = rgba[3] != 0;
      bgr[0] = seen ? rgba[2] : 0x80;
      bgr[1] = seen ? rgba[1] : 0x80;
      bgr[2] = seen ? rgba[0] : 0x80;
    }
  }
  return out;
}

}  // namespace motion
}  // namespace hid
}  // namespace xe
