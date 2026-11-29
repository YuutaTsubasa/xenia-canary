/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include <vector>

#include "xenia/hid/motion/depth_picture.h"

#include "third_party/catch/include/catch.hpp"

namespace xe::hid::motion::test {

namespace {

// 5x3: a wall at 4 m with one pixel missing and a near point in the middle.
DepthImage SmallPicture() {
  DepthImage depth;
  depth.width = 5;
  depth.height = 3;
  depth.millimetres.assign(15, 4000);
  depth.millimetres[0] = 0;
  depth.millimetres[7] = 1200;  // row 1, column 2: the middle
  return depth;
}

}  // namespace

TEST_CASE("A depth summary counts readings and finds the nearest",
          "[motion][depth_picture]") {
  DepthSummary summary = SummarizeDepth(SmallPicture());
  REQUIRE(summary.with_reading == Approx(14.0f / 15.0f));
  REQUIRE(summary.nearest_mm == 1200);
  REQUIRE(summary.middle_mm == 1200);
  REQUIRE(summary.nearer_than_3m == 1);

  DepthSummary none = SummarizeDepth(DepthImage());
  REQUIRE(none.with_reading == 0.0f);
  REQUIRE(none.nearest_mm == 0);
}

TEST_CASE("A depth picture becomes a grey bitmap, top row first",
          "[motion][depth_picture]") {
  std::vector<uint8_t> bmp = DepthToBitmap(SmallPicture());
  // Rows of 5 pixels are padded to 8 bytes.
  const size_t pixels_at = 14 + 40 + 256 * 4;
  REQUIRE(bmp.size() == pixels_at + 8 * 3);
  REQUIRE(bmp[0] == 'B');
  REQUIRE(bmp[1] == 'M');
  REQUIRE(bmp[28] == 8);
  // Stored top row first: no reading (black) at the very start.
  REQUIRE(bmp[pixels_at + 0] == 0);
  // The near point is lighter than the wall beside it.
  uint8_t near = bmp[pixels_at + 8 + 2];
  uint8_t wall = bmp[pixels_at + 8 + 1];
  REQUIRE(near > wall);
  REQUIRE(wall > 0);

  REQUIRE(DepthToBitmap(DepthImage()).empty());
}

TEST_CASE("A coloured picture becomes a 24-bit bitmap, top row first",
          "[motion][depth_picture]") {
  DepthImage picture = SmallPicture();
  // Without colour there is nothing to save.
  REQUIRE(ColourToBitmap(picture).empty());
  picture.rgba.assign(picture.millimetres.size() * 4, 0);
  picture.rgba[0] = 10;  // top-left: R G B = 10 20 30
  picture.rgba[1] = 20;
  picture.rgba[2] = 30;
  picture.rgba[3] = 255;
  std::vector<uint8_t> bmp = ColourToBitmap(picture);
  // Rows of 5 pixels (15 bytes) are padded to 16.
  const size_t pixels_at = 14 + 40;
  REQUIRE(bmp.size() == pixels_at + 16 * 3);
  REQUIRE(bmp[28] == 24);
  REQUIRE(bmp[pixels_at + 0] == 30);  // stored B G R
  REQUIRE(bmp[pixels_at + 1] == 20);
  REQUIRE(bmp[pixels_at + 2] == 10);
  REQUIRE(bmp[pixels_at + 3] == 0x80);  // no colour: grey
}

TEST_CASE("A head summary measures the colour around the head",
          "[motion][depth_picture]") {
  // 100x100, lens 100 px focal, centre in the middle.
  DepthImage picture;
  picture.width = picture.height = 100;
  picture.lens.focal_x = picture.lens.focal_y = 100.0f;
  picture.lens.centre_x = picture.lens.centre_y = 50.0f;
  picture.millimetres.assign(100 * 100, 2000);

  // A head 2 m ahead, 0.4 m right and 0.2 m up: pixel (70, 40), and 15 cm
  // at 2 m is 7.5 pixels, so 8 each side.
  const std::array<float, 3> head = {0.4f, -0.2f, 2.0f};
  HeadSummary no_colour = SummarizeHead(picture, head);
  REQUIRE(no_colour.in_picture);
  REQUIRE(no_colour.x == 70);
  REQUIRE(no_colour.y == 40);
  REQUIRE(no_colour.size == 17);
  REQUIRE(no_colour.with_colour == 0.0f);

  // Flat grey: no contrast, no sharpness, no saturation.
  picture.rgba.assign(100 * 100 * 4, 255);
  for (size_t i = 0; i < 100 * 100; ++i) {
    picture.rgba[i * 4 + 0] = picture.rgba[i * 4 + 1] =
        picture.rgba[i * 4 + 2] = 100;
  }
  HeadSummary flat = SummarizeHead(picture, head);
  REQUIRE(flat.with_colour == 1.0f);
  REQUIRE(flat.brightness == Approx(100.0f).margin(0.01f));
  REQUIRE(flat.contrast == Approx(0.0f).margin(0.01f));
  REQUIRE(flat.sharpness == Approx(0.0f).margin(0.01f));
  REQUIRE(flat.saturation == 0.0f);

  // Black and white columns, red in one: contrast, sharpness, saturation.
  for (uint32_t y = 0; y < 100; ++y) {
    for (uint32_t x = 0; x < 100; ++x) {
      uint8_t* rgba = &picture.rgba[(size_t(y) * 100 + x) * 4];
      uint8_t v = x % 2 ? 200 : 0;
      rgba[0] = rgba[1] = rgba[2] = v;
    }
  }
  HeadSummary striped = SummarizeHead(picture, head);
  REQUIRE(striped.contrast > 90.0f);
  REQUIRE(striped.sharpness > 90.0f);
  // Half the pixels lose their colour: half covered.
  for (size_t i = 0; i < 100 * 100; i += 2) {
    picture.rgba[i * 4 + 3] = 0;
  }
  HeadSummary half = SummarizeHead(picture, head);
  REQUIRE(half.with_colour == Approx(0.5f).margin(0.05f));

  // Behind the camera or outside the picture: nothing measured.
  REQUIRE_FALSE(SummarizeHead(picture, {0.0f, 0.0f, -1.0f}).in_picture);
  REQUIRE_FALSE(SummarizeHead(picture, {5.0f, 0.0f, 1.0f}).in_picture);
}

}  // namespace xe::hid::motion::test
