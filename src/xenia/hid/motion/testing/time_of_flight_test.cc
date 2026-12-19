/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/hid/motion/time_of_flight.h"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "third_party/catch/include/catch.hpp"

namespace xe {
namespace hid {
namespace motion {
namespace test {

namespace {

DepthImage Wall(uint32_t width, uint32_t height, uint16_t mm) {
  DepthImage image;
  image.width = width;
  image.height = height;
  image.millimetres.assign(size_t(width) * height, mm);
  return image;
}

// The spread of the readings of a box, in millimetres.
double Spread(const DepthImage& image, uint32_t left, uint32_t right) {
  double sum = 0, squares = 0, count = 0;
  for (uint32_t y = 2; y + 2 < image.height; ++y) {
    for (uint32_t x = left; x < right; ++x) {
      const double mm = image.millimetres[y * image.width + x];
      sum += mm;
      squares += mm * mm;
      ++count;
    }
  }
  return std::sqrt(squares / count - sum / count * (sum / count));
}

}  // namespace

TEST_CASE("Smoothing evens a surface out and keeps its edge",
          "[motion][time_of_flight]") {
  // An arm 2 m away in front of a wall 3 m away, both noisy.
  DepthImage image = Wall(60, 40, 0);
  uint32_t random = 1;
  for (uint32_t y = 0; y < 40; ++y) {
    for (uint32_t x = 0; x < 60; ++x) {
      random = random * 1103515245 + 12345;
      image.millimetres[y * 60 + x] =
          uint16_t((x < 30 ? 2000 : 3000) + int((random >> 16) % 13) - 6);
    }
  }
  const double before = Spread(image, 2, 28);
  DepthSmoother smoother;
  smoother.Apply(image);
  CHECK(Spread(image, 2, 28) < before * 0.5);
  for (uint32_t y = 0; y < 40; ++y) {
    for (uint32_t x = 0; x < 60; ++x) {
      const int surface = x < 30 ? 2000 : 3000;
      REQUIRE(std::abs(image.millimetres[y * 60 + x] - surface) <= 6);
    }
  }
}

TEST_CASE("Smoothing leaves missing readings and their neighbours alone",
          "[motion][time_of_flight]") {
  DepthImage image = Wall(9, 9, 2000);
  image.millimetres[4 * 9 + 4] = 0;
  const auto before = image.millimetres;
  DepthSmoother smoother;
  smoother.Apply(image);
  CHECK(image.millimetres == before);
}

TEST_CASE("Cleaning clears the readings along an edge",
          "[motion][time_of_flight]") {
  // An arm at 2 m, columns 10 to 19, in front of a wall at 3 m, with a
  // mixed reading on each side.
  DepthImage image = Wall(30, 12, 3000);
  for (uint32_t y = 0; y < 12; ++y) {
    std::fill_n(&image.millimetres[y * 30 + 10], 10, uint16_t(2000));
    image.millimetres[y * 30 + 9] = 2400;
    image.millimetres[y * 30 + 20] = 2700;
  }
  DepthEdgeCleaner cleaner;
  cleaner.Apply(image);
  for (uint32_t y = 0; y < 12; ++y) {
    for (uint32_t x = 0; x < 30; ++x) {
      const int expected = x < 8 || x > 21      ? 3000
                           : x >= 11 && x <= 18 ? 2000
                                                : 0;
      REQUIRE(image.millimetres[y * 30 + x] == expected);
    }
  }
}

TEST_CASE("Cleaning keeps slanted surfaces and the v1's range",
          "[motion][time_of_flight]") {
  DepthImage image = Wall(40, 20, 0);
  for (uint32_t y = 0; y < 20; ++y) {
    for (uint32_t x = 0; x < 40; ++x) {
      image.millimetres[y * 40 + x] = uint16_t(2000 + y * 25);
    }
  }
  const auto before = image.millimetres;
  DepthEdgeCleaner cleaner;
  cleaner.Apply(image);
  CHECK(image.millimetres == before);

  for (int mm : {399, 400, 4500, 4501}) {
    DepthImage wall = Wall(8, 8, uint16_t(mm));
    cleaner.Apply(wall);
    const int expected = mm >= 400 && mm <= 4500 ? mm : 0;
    CHECK(std::count(wall.millimetres.begin(), wall.millimetres.end(),
                     expected) == 64);
  }
}

TEST_CASE("Eight pixels at a time give what one at a time gives",
          "[motion][time_of_flight]") {
  // A picture 9 wide or less is done one by one; a wide one mostly by eights.
  // So cut each pixel's surroundings out of a wide one and compare.
  DepthImage wide = Wall(64, 24, 0);
  uint32_t random = 7;
  for (uint16_t& mm : wide.millimetres) {
    random = random * 1103515245 + 12345;
    const uint32_t r = random >> 16;
    mm = uint16_t(r % 11 == 0 ? 0 : r % 13 == 0 ? r * 2 : 2500 + r % 90);
  }
  DepthSmoother smoother;
  DepthEdgeCleaner cleaner;
  DepthImage smoothed = wide, cleaned = wide;
  smoother.Apply(smoothed);
  cleaner.Apply(cleaned);
  for (uint32_t y = 1; y + 1 < 24; ++y) {
    for (uint32_t x = 1; x + 1 < 64; ++x) {
      DepthImage cut = Wall(3, 3, 0);
      for (uint32_t i = 0; i < 9; ++i) {
        cut.millimetres[i] =
            wide.millimetres[(y - 1 + i / 3) * 64 + x - 1 + i % 3];
      }
      DepthImage cut_too = cut;
      smoother.Apply(cut);
      cleaner.Apply(cut_too);
      REQUIRE(cut.millimetres[4] == smoothed.millimetres[y * 64 + x]);
      REQUIRE(cut_too.millimetres[4] == cleaned.millimetres[y * 64 + x]);
    }
  }
}

// Not part of the normal run: xenia-hid-motion-tests "[.benchmark]" -s.
TEST_CASE("Time to make a Kinect v2 frame look like a v1's",
          "[.benchmark][motion][time_of_flight]") {
  DepthSmoother smoother;
  DepthEdgeCleaner cleaner;
  double smooth_ms = 0, clean_ms = 0;
  for (int i = 0; i < 200; ++i) {
    DepthImage sensor = Wall(512, 424, 2000), title = Wall(640, 480, 2000);
    const auto start = std::chrono::steady_clock::now();
    smoother.Apply(sensor);
    const auto middle = std::chrono::steady_clock::now();
    cleaner.Apply(title);
    const auto end = std::chrono::steady_clock::now();
    smooth_ms +=
        std::chrono::duration<double, std::milli>(middle - start).count();
    clean_ms += std::chrono::duration<double, std::milli>(end - middle).count();
  }
  WARN("smoothing " << smooth_ms / 200 << " ms, cleaning " << clean_ms / 200
                    << " ms a frame");
}

}  // namespace test
}  // namespace motion
}  // namespace hid
}  // namespace xe
