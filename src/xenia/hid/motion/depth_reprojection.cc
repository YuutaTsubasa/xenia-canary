/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/hid/motion/depth_reprojection.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace xe {
namespace hid {
namespace motion {

namespace {

// Brown-Conrady: where an ideal ray (x, y) ends up through the lens.
std::array<float, 2> Distort(const CameraIntrinsics& lens, float x, float y) {
  float r2 = x * x + y * y;
  float radial = 1.0f + r2 * (lens.k1 + r2 * (lens.k2 + r2 * lens.k3));
  float xd =
      x * radial + 2.0f * lens.p1 * x * y + lens.p2 * (r2 + 2.0f * x * x);
  float yd =
      y * radial + lens.p1 * (r2 + 2.0f * y * y) + 2.0f * lens.p2 * x * y;
  return {xd, yd};
}

bool HasDistortion(const CameraIntrinsics& lens) {
  return lens.k1 != 0.0f || lens.k2 != 0.0f || lens.k3 != 0.0f ||
         lens.p1 != 0.0f || lens.p2 != 0.0f;
}

// The colour at (x, y) in `image`, pixel (0, 0)'s centre at (0, 0), mixed
// from the four pixels around it. False outside the image.
bool SampleColour(const ColourImage& image, float x, float y, uint8_t* out) {
  // Written so that NaN fails too.
  if (!(x >= 0.0f && y >= 0.0f && x <= float(image.width - 1) &&
        y <= float(image.height - 1))) {
    return false;
  }
  uint32_t x0 = uint32_t(x), y0 = uint32_t(y);
  uint32_t x1 = std::min(x0 + 1, image.width - 1);
  uint32_t y1 = std::min(y0 + 1, image.height - 1);
  // In whole numbers, two channels at a time: this runs for every pixel of
  // every frame. The four weights add up to 256, so each channel's sum fits
  // the 16 bits it has.
  uint32_t ax = uint32_t((x - float(x0)) * 16.0f + 0.5f);
  uint32_t ay = uint32_t((y - float(y0)) * 16.0f + 0.5f);
  const uint8_t* pixels = image.rgba.data();
  uint32_t even = 0x00800080, odd = 0x00800080;  // a half, to round
  auto add = [&](uint32_t px, uint32_t py, uint32_t weight) {
    uint32_t pixel;
    std::memcpy(&pixel, pixels + (size_t(py) * image.width + px) * 4, 4);
    even += (pixel & 0x00FF00FF) * weight;
    odd += ((pixel >> 8) & 0x00FF00FF) * weight;
  };
  add(x0, y0, (16 - ax) * (16 - ay));
  add(x1, y0, ax * (16 - ay));
  add(x0, y1, (16 - ax) * ay);
  add(x1, y1, ax * ay);
  uint32_t mixed = ((even >> 8) & 0x00FF00FF) | (odd & 0xFF00FF00);
  std::memcpy(out, &mixed, 4);
  out[3] = 255;
  return true;
}

// The colour at (fx, fy) in `source`'s pixel grid (pixel centres at whole
// numbers), a place on the surface of source pixel (sx, sy). Where that
// place is in the colour picture is mixed from the neighbouring pixels'
// places, leaving out neighbours on another surface (a depth step), so an
// edge does not pick up the background's colour. False when it has none.
bool FineColour(const DepthImage& source, uint32_t sx, uint32_t sy, float fx,
                float fy, uint8_t* out) {
  const size_t index = size_t(sy) * source.width + sx;
  const int mm = source.millimetres[index];
  const int tolerance = std::max(30, mm / 32);
  // Stay within one pixel of the point's own.
  fx = std::clamp(fx, float(sx) - 1.0f, float(sx) + 1.0f);
  fy = std::clamp(fy, float(sy) - 1.0f, float(sy) + 1.0f);
  // Rounded down; neither is below -1.
  int x0 = int(fx + 1.0f) - 1, y0 = int(fy + 1.0f) - 1;
  float ax = fx - float(x0), ay = fy - float(y0);
  // Nearly every pixel: all four neighbours on the same surface. Their
  // places mixed without a branch for each; if one has no place, the sum is
  // not finite, and the slower way below leaves it out.
  if (x0 >= 0 && y0 >= 0 && x0 + 1 < int(source.width) &&
      y0 + 1 < int(source.height)) {
    const size_t n = size_t(y0) * source.width + x0;
    const uint16_t* near_mm = &source.millimetres[n];
    const uint16_t* below_mm = near_mm + source.width;
    // A missing reading (0) is too far from mm unless mm is tiny as well.
    auto off = [mm](uint16_t other) { return std::abs(int(other) - mm); };
    int farthest = std::max(std::max(off(near_mm[0]), off(near_mm[1])),
                            std::max(off(below_mm[0]), off(below_mm[1])));
    if (farthest <= tolerance && mm > tolerance) {
      const float* a = &source.colour_points[n * 2];
      const float* b = a + size_t(source.width) * 2;
      float w00 = (1.0f - ax) * (1.0f - ay), w10 = ax * (1.0f - ay);
      float w01 = (1.0f - ax) * ay, w11 = ax * ay;
      float x = w00 * a[0] + w10 * a[2] + w01 * b[0] + w11 * b[2];
      float y = w00 * a[1] + w10 * a[3] + w01 * b[1] + w11 * b[3];
      if (std::abs(x) + std::abs(y) < 1e9f) {
        return SampleColour(*source.colour_image, x, y, out);
      }
    }
  }
  float weight_sum = 0.0f, place_x = 0.0f, place_y = 0.0f;
  for (int j = 0; j < 2; ++j) {
    for (int i = 0; i < 2; ++i) {
      int px = x0 + i, py = y0 + j;
      float weight = (i ? ax : 1.0f - ax) * (j ? ay : 1.0f - ay);
      if (weight <= 0.0f || px < 0 || py < 0 || px >= int(source.width) ||
          py >= int(source.height)) {
        continue;
      }
      size_t n = size_t(py) * source.width + px;
      int n_mm = source.millimetres[n];
      float cx = source.colour_points[n * 2];
      float cy = source.colour_points[n * 2 + 1];
      // The last part is "not finite" (the SDK's "no place" is minus
      // infinity) without a function call; true for NaN too.
      if (!n_mm || std::abs(n_mm - mm) > tolerance ||
          !(std::abs(cx) + std::abs(cy) < 1e9f)) {
        continue;
      }
      weight_sum += weight;
      place_x += weight * cx;
      place_y += weight * cy;
    }
  }
  if (weight_sum < 1e-3f) {
    place_x = source.colour_points[index * 2];
    place_y = source.colour_points[index * 2 + 1];
  } else {
    place_x /= weight_sum;
    place_y /= weight_sum;
  }
  return SampleColour(*source.colour_image, place_x, place_y, out);
}

}  // namespace

std::array<float, 2> PixelToRay(const CameraIntrinsics& lens, float u,
                                float v) {
  float xd = (u - lens.centre_x) / lens.focal_x;
  float yd = (v - lens.centre_y) / lens.focal_y;
  if (!HasDistortion(lens)) {
    return {xd, yd};
  }
  // Find the ideal ray whose distorted image is (xd, yd). Each round takes
  // the tangential shift off and divides by the radial scale, both
  // evaluated at the current guess; this converges for the distortion of
  // real depth cameras even in the corners, where simply subtracting the
  // error overshoots.
  float x = xd, y = yd;
  for (int i = 0; i < 20; ++i) {
    float r2 = x * x + y * y;
    float radial = 1.0f + r2 * (lens.k1 + r2 * (lens.k2 + r2 * lens.k3));
    float dx = 2.0f * lens.p1 * x * y + lens.p2 * (r2 + 2.0f * x * x);
    float dy = lens.p1 * (r2 + 2.0f * y * y) + 2.0f * lens.p2 * x * y;
    x = (xd - dx) / radial;
    y = (yd - dy) / radial;
  }
  if (!std::isfinite(x) || !std::isfinite(y)) {
    return {xd, yd};  // a lens this strong is out of the model's range
  }
  return {x, y};
}

std::array<float, 2> RayToPixel(const CameraIntrinsics& lens, float x,
                                float y) {
  auto d =
      HasDistortion(lens) ? Distort(lens, x, y) : std::array<float, 2>{x, y};
  return {d[0] * lens.focal_x + lens.centre_x,
          d[1] * lens.focal_y + lens.centre_y};
}

DepthImage ReprojectDepth(const DepthImage& source,
                          const CameraIntrinsics& target_lens,
                          uint32_t target_width, uint32_t target_height,
                          const CameraPose& pose,
                          const std::vector<PixelArea>* fine_colour_areas) {
  DepthImage target;
  target.width = target_width;
  target.height = target_height;
  target.lens = target_lens;
  target.millimetres.assign(size_t(target_width) * target_height, 0);
  // The colour goes with the depth: a target pixel takes the colour of the
  // point that won it.
  const bool with_colour = source.has_colour();
  const bool with_fine_colour = source.has_fine_colour();
  if (with_colour) {
    target.rgba.assign(target.millimetres.size() * 4, 0);
  }
  // Reading the fine colour is slow, and several points can land on a target
  // pixel before the nearest one does. So note who won each pixel and where
  // on its surface the pixel looks, and read each colour once at the end.
  // Only filled in for pixels with a depth. Kept between frames: it is 5 MB,
  // and fresh memory that size is slow to touch.
  struct Winner {
    uint32_t sx, sy;
    float fx, fy;
  };
  static thread_local std::vector<Winner> winner_memory;
  Winner* winners = nullptr;
  if (with_colour && with_fine_colour &&
      !(fine_colour_areas && fine_colour_areas->empty())) {
    winner_memory.resize(target.millimetres.size());
    winners = winner_memory.data();
  }
  auto fine_here = [&](int32_t x, int32_t y) {
    if (!fine_colour_areas) {
      return true;
    }
    for (const PixelArea& area : *fine_colour_areas) {
      if (area.Contains(x, y)) {
        return true;
      }
    }
    return false;
  };

  const size_t pixel_count = size_t(source.width) * source.height;
  if (source.millimetres.size() != pixel_count || !target_lens.valid()) {
    return target;
  }
  const bool have_rays = source.rays.size() == pixel_count * 2;
  if (!have_rays && !source.lens.valid()) {
    return target;
  }
  // How many target pixels one source pixel spans at equal depth; scaled by
  // the depth change below.
  const float source_focal =
      have_rays ? 0.0f : 0.5f * (source.lens.focal_x + source.lens.focal_y);
  const auto& r = pose.rotation;
  const auto& t = pose.translation;

  for (uint32_t sy = 0; sy < source.height; ++sy) {
    for (uint32_t sx = 0; sx < source.width; ++sx) {
      size_t index = size_t(sy) * source.width + sx;
      uint16_t mm = source.millimetres[index];
      if (!mm) {
        continue;
      }
      float ray_x, ray_y;
      if (have_rays) {
        ray_x = source.rays[index * 2];
        ray_y = source.rays[index * 2 + 1];
        if (!std::isfinite(ray_x) || !std::isfinite(ray_y)) {
          continue;  // a pixel the device's table has no ray for
        }
      } else {
        auto ray = PixelToRay(source.lens, sx + 0.5f, sy + 0.5f);
        ray_x = ray[0];
        ray_y = ray[1];
      }
      float z = mm * 0.001f;
      float px = ray_x * z, py = ray_y * z, pz = z;
      float qx = r[0] * px + r[1] * py + r[2] * pz + t[0];
      float qy = r[3] * px + r[4] * py + r[5] * pz + t[1];
      float qz = r[6] * px + r[7] * py + r[8] * pz + t[2];
      if (qz <= 0.0f) {
        continue;  // behind the target camera
      }
      float u = target_lens.focal_x * qx / qz + target_lens.centre_x;
      float v = target_lens.focal_y * qy / qz + target_lens.centre_y;

      // The source pixel's size in target pixels. With a ray table the
      // source lens is unknown, so neighbouring rays give its width.
      float span;
      if (have_rays) {
        size_t next = sx + 1 < source.width ? index + 1 : index - 1;
        float ray_step = std::abs(source.rays[next * 2] - ray_x);
        span = std::isfinite(ray_step) ? ray_step * z * target_lens.focal_x / qz
                                       : 1.0f;
      } else {
        span = (target_lens.focal_x / source_focal) * (z / qz);
      }
      int size = std::clamp(int(std::ceil(span)), 1, 3);

      uint32_t out_mm = uint32_t(std::lround(qz * 1000.0f));
      if (!out_mm || out_mm > 0xFFFF) {
        continue;
      }
      // The footprint is centred on (u, v).
      int x0 = int(std::floor(u - size * 0.5f + 0.5f));
      int y0 = int(std::floor(v - size * 0.5f + 0.5f));
      for (int dy = 0; dy < size; ++dy) {
        int ty = y0 + dy;
        if (ty < 0 || ty >= int(target_height)) {
          continue;
        }
        for (int dx = 0; dx < size; ++dx) {
          int tx = x0 + dx;
          if (tx < 0 || tx >= int(target_width)) {
            continue;
          }
          size_t cell_index = size_t(ty) * target_width + tx;
          uint16_t& cell = target.millimetres[cell_index];
          if (!cell || out_mm < cell) {
            cell = uint16_t(out_mm);  // the nearest point wins
            if (with_colour) {
              // With finer colour, each target pixel of the footprint reads
              // its own spot: its offset from (u, v), in source pixels. The
              // target's axes run the source's way (only a tilt between).
              if (winners && fine_here(tx, ty)) {
                float step = span > 0.0f && std::isfinite(span) ? span : 1.0f;
                winners[cell_index] = {sx, sy, sx + (tx + 0.5f - u) / step,
                                       sy + (ty + 0.5f - v) / step};
              } else {
                std::memcpy(&target.rgba[cell_index * 4],
                            &source.rgba[index * 4], 4);
              }
            }
          }
        }
      }
    }
  }
  if (winners) {
    auto read_fine = [&](size_t i) {
      if (!target.millimetres[i]) {
        return;
      }
      const Winner& won = winners[i];
      uint8_t* to = &target.rgba[i * 4];
      if (!FineColour(source, won.sx, won.sy, won.fx, won.fy, to)) {
        size_t from = size_t(won.sy) * source.width + won.sx;
        std::memcpy(to, &source.rgba[from * 4], 4);
      }
    };
    if (!fine_colour_areas) {
      for (size_t i = 0; i < target.millimetres.size(); ++i) {
        read_fine(i);
      }
    } else {
      // Only the boxes' pixels have a winner noted. Where boxes overlap, a
      // pixel is read twice, to the same colour.
      for (const PixelArea& area : *fine_colour_areas) {
        int32_t left = std::max(area.left, 0);
        int32_t right = std::min(area.right, int32_t(target_width) - 1);
        int32_t top = std::max(area.top, 0);
        int32_t bottom = std::min(area.bottom, int32_t(target_height) - 1);
        for (int32_t y = top; y <= bottom; ++y) {
          for (int32_t x = left; x <= right; ++x) {
            read_fine(size_t(y) * target_width + x);
          }
        }
      }
    }
  }
  return target;
}

bool DepthRemap::UpToDate(const DepthImage& source,
                          const CameraIntrinsics& target_lens,
                          uint32_t target_width, uint32_t target_height,
                          const std::array<float, 9>& rotation) const {
  // Compared as bytes, so that a ray that is not a number equals itself.
  return !starts_.empty() && source.width == source_width_ &&
         source.height == source_height_ && target_width == target_width_ &&
         target_height == target_height_ && rotation == rotation_ &&
         !std::memcmp(&target_lens, &target_lens_, sizeof(target_lens)) &&
         !std::memcmp(&source.lens, &source_lens_, sizeof(source.lens)) &&
         source.rays.size() == rays_.size() &&
         (rays_.empty() || !std::memcmp(source.rays.data(), rays_.data(),
                                        rays_.size() * sizeof(float)));
}

void DepthRemap::Build(const DepthImage& source,
                       const CameraIntrinsics& target_lens,
                       uint32_t target_width, uint32_t target_height,
                       const std::array<float, 9>& rotation) {
  source_width_ = source.width;
  source_height_ = source.height;
  target_width_ = target_width;
  target_height_ = target_height;
  source_lens_ = source.lens;
  target_lens_ = target_lens;
  rotation_ = rotation;
  rays_ = source.rays;

  const size_t source_count = size_t(source.width) * source.height;
  const bool have_rays = source.rays.size() == source_count * 2;
  const auto& r = rotation;
  // Where each source pixel lands, at any depth.
  struct Landing {
    float u, v, depth_scale;  // depth_scale 0: nowhere
  };
  std::vector<Landing> landings(source_count, Landing{0.0f, 0.0f, 0.0f});
  for (uint32_t sy = 0; sy < source.height; ++sy) {
    for (uint32_t sx = 0; sx < source.width; ++sx) {
      const size_t index = size_t(sy) * source.width + sx;
      std::array<float, 2> ray =
          have_rays ? std::array<float, 2>{source.rays[index * 2],
                                           source.rays[index * 2 + 1]}
                    : PixelToRay(source.lens, sx + 0.5f, sy + 0.5f);
      if (!std::isfinite(ray[0]) || !std::isfinite(ray[1])) {
        continue;
      }
      const float x = r[0] * ray[0] + r[1] * ray[1] + r[2];
      const float y = r[3] * ray[0] + r[4] * ray[1] + r[5];
      const float z = r[6] * ray[0] + r[7] * ray[1] + r[8];
      if (z <= 0.01f) {
        continue;  // behind or beside the target camera
      }
      landings[index] = {target_lens.focal_x * x / z + target_lens.centre_x,
                         target_lens.focal_y * y / z + target_lens.centre_y, z};
    }
  }
  // Which target pixels each source pixel covers, as in ReprojectDepth.
  auto for_each_covered = [&](auto&& covered) {
    for (uint32_t sy = 0; sy < source.height; ++sy) {
      for (uint32_t sx = 0; sx < source.width; ++sx) {
        const size_t index = size_t(sy) * source.width + sx;
        const Landing& at = landings[index];
        if (at.depth_scale == 0.0f) {
          continue;
        }
        float span = 1.0f;
        if (have_rays) {
          const size_t next = sx + 1 < source.width ? index + 1 : index - 1;
          const float ray_step =
              source.width > 1
                  ? std::abs(source.rays[next * 2] - source.rays[index * 2])
                  : NAN;
          if (std::isfinite(ray_step)) {
            span = ray_step * target_lens.focal_x / at.depth_scale;
          }
        } else {
          span = target_lens.focal_x /
                 (0.5f * (source.lens.focal_x + source.lens.focal_y)) /
                 at.depth_scale;
        }
        const int size = std::clamp(int(std::ceil(span)), 1, 3);
        const float step = span > 0.0f ? span : 1.0f;
        const float left = std::floor(at.u - size * 0.5f + 0.5f);
        const float top = std::floor(at.v - size * 0.5f + 0.5f);
        // Far outside, where the numbers may not fit an int.
        if (!(left > -4.0f && top > -4.0f && left < float(target_width) &&
              top < float(target_height))) {
          continue;
        }
        for (int ty = std::max(int(top), 0);
             ty < std::min(int(top) + size, int(target_height)); ++ty) {
          for (int tx = std::max(int(left), 0);
               tx < std::min(int(left) + size, int(target_width)); ++tx) {
            covered(size_t(ty) * target_width + tx,
                    Candidate{uint32_t(index), at.depth_scale,
                              sx + (tx + 0.5f - at.u) / step,
                              sy + (ty + 0.5f - at.v) / step});
          }
        }
      }
    }
  };
  // Once to count each target pixel's list, once to fill them.
  starts_.assign(size_t(target_width) * target_height + 1, 0);
  for_each_covered([&](size_t i, const Candidate&) { ++starts_[i + 1]; });
  for (size_t i = 1; i < starts_.size(); ++i) {
    starts_[i] += starts_[i - 1];
  }
  candidates_.resize(starts_.back());
  std::vector<uint32_t> next(starts_.begin(), starts_.end() - 1);
  for_each_covered([&](size_t i, const Candidate& candidate) {
    candidates_[next[i]++] = candidate;
  });
}

bool DepthRemap::Apply(const DepthImage& source,
                       const CameraIntrinsics& target_lens,
                       uint32_t target_width, uint32_t target_height,
                       const std::array<float, 9>& rotation,
                       const std::vector<PixelArea>* fine_colour_areas,
                       DepthImage& target) {
  const size_t target_count = size_t(target_width) * target_height;
  target.width = target_width;
  target.height = target_height;
  target.lens = target_lens;
  target.millimetres.resize(target_count);
  const bool with_colour = source.has_colour();
  target.rgba.resize(with_colour ? target_count * 4 : 0);

  const size_t source_count = size_t(source.width) * source.height;
  if (!source_count || source.millimetres.size() != source_count ||
      !target_lens.valid() ||
      (source.rays.size() != source_count * 2 && !source.lens.valid())) {
    std::fill(target.millimetres.begin(), target.millimetres.end(),
              uint16_t(0));
    std::fill(target.rgba.begin(), target.rgba.end(), uint8_t(0));
    return false;
  }
  if (!UpToDate(source, target_lens, target_width, target_height, rotation)) {
    Build(source, target_lens, target_width, target_height, rotation);
  }

  winners_.resize(target_count);
  for (size_t i = 0; i < target_count; ++i) {
    const uint32_t end = starts_[i + 1];
    // Without any reading, the first one, for its colour.
    int32_t winner = starts_[i] < end ? int32_t(starts_[i]) : -1;
    uint32_t nearest = 0x10000;
    for (uint32_t n = starts_[i]; n < end; ++n) {
      const Candidate& candidate = candidates_[n];
      const uint32_t mm = uint32_t(
          source.millimetres[candidate.source] * candidate.depth_scale + 0.5f);
      if (mm && mm < nearest) {
        nearest = mm;
        winner = int32_t(n);
      }
    }
    target.millimetres[i] = nearest <= 0xFFFF ? uint16_t(nearest) : 0;
    winners_[i] = winner;
  }
  if (!with_colour) {
    return true;
  }
  // A pixel without a depth reading keeps its colour, if the device saw one.
  for (size_t i = 0; i < target_count; ++i) {
    uint32_t colour = 0;
    if (winners_[i] >= 0) {
      std::memcpy(&colour,
                  &source.rgba[size_t(candidates_[winners_[i]].source) * 4], 4);
    }
    std::memcpy(&target.rgba[i * 4], &colour, 4);
  }
  if (!source.has_fine_colour()) {
    return true;
  }
  const PixelArea everywhere = {0, 0, int32_t(target_width) - 1,
                                int32_t(target_height) - 1};
  auto read_area = [&](const PixelArea& area) {
    const int32_t right = std::min(area.right, everywhere.right);
    const int32_t bottom = std::min(area.bottom, everywhere.bottom);
    for (int32_t y = std::max(area.top, 0); y <= bottom; ++y) {
      for (int32_t x = std::max(area.left, 0); x <= right; ++x) {
        const size_t i = size_t(y) * target_width + x;
        if (winners_[i] >= 0) {
          const Candidate& won = candidates_[winners_[i]];
          // Leaves the depth pixel's own colour when it has no finer one.
          FineColour(source, won.source % source.width,
                     won.source / source.width, won.fx, won.fy,
                     &target.rgba[i * 4]);
        }
      }
    }
  };
  if (!fine_colour_areas) {
    read_area(everywhere);
  } else {
    for (const PixelArea& area : *fine_colour_areas) {
      read_area(area);
    }
  }
  return true;
}

}  // namespace motion
}  // namespace hid
}  // namespace xe
