/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

#include "xenia/hid/motion/depth_reprojection.h"
#include "xenia/hid/motion/virtual_kinect_v1.h"

#include "third_party/catch/include/catch.hpp"

namespace xe::hid::motion::test {

namespace {

// A wide depth camera shaped like a Kinect v2's (512x424, about 70 degrees
// wide). The values are typical, not any real unit's calibration.
CameraIntrinsics WideLens() {
  CameraIntrinsics lens;
  lens.focal_x = 365.0f;
  lens.focal_y = 365.0f;
  lens.centre_x = 256.0f;
  lens.centre_y = 212.0f;
  return lens;
}

// What the wide camera sees of a flat wall `wall_mm` away, square to it,
// with a box `box_mm` away covering the pixels in [x0, x1) x [y0, y1).
DepthImage DrawScene(uint16_t wall_mm, uint16_t box_mm = 0, uint32_t x0 = 0,
                     uint32_t x1 = 0, uint32_t y0 = 0, uint32_t y1 = 0) {
  DepthImage depth;
  depth.width = 512;
  depth.height = 424;
  depth.lens = WideLens();
  depth.millimetres.assign(size_t(512) * 424, wall_mm);
  for (uint32_t y = y0; y < y1; ++y) {
    for (uint32_t x = x0; x < x1; ++x) {
      depth.millimetres[size_t(y) * 512 + x] = box_mm;
    }
  }
  return depth;
}

uint16_t At(const DepthImage& image, uint32_t x, uint32_t y) {
  return image.millimetres[size_t(y) * image.width + x];
}

}  // namespace

TEST_CASE("Pixel and ray conversions are inverses",
          "[motion][depth_reprojection]") {
  CameraIntrinsics lens = WideLens();
  lens.k1 = 0.09f;  // a mild barrel distortion, as on depth cameras
  lens.k2 = -0.27f;
  lens.k3 = 0.09f;  // without it k2 folds the corners back onto the image
  lens.p1 = 0.001f;
  for (float u : {10.5f, 256.0f, 400.25f, 501.5f}) {
    for (float v : {5.5f, 212.0f, 380.75f}) {
      auto ray = PixelToRay(lens, u, v);
      auto pixel = RayToPixel(lens, ray[0], ray[1]);
      REQUIRE(pixel[0] == Approx(u).margin(0.01f));
      REQUIRE(pixel[1] == Approx(v).margin(0.01f));
    }
  }
  // Without distortion the centre is straight ahead.
  auto centre = PixelToRay(WideLens(), 256.0f, 212.0f);
  REQUIRE(centre[0] == Approx(0.0f).margin(1e-6f));
  REQUIRE(centre[1] == Approx(0.0f).margin(1e-6f));
}

TEST_CASE("A wall stays at its distance and leaves no holes",
          "[motion][depth_reprojection]") {
  DepthImage v1 = ReprojectToV1Depth(DrawScene(2000));
  REQUIRE(v1.width == kV1DepthWidth);
  REQUIRE(v1.height == kV1DepthHeight);
  // The v1's view (58.5 degrees) is inside the wide camera's (70), so the
  // wall fills it, every pixel, at 2 m.
  for (uint32_t y = 0; y < kV1DepthHeight; y += 7) {
    for (uint32_t x = 0; x < kV1DepthWidth; x += 7) {
      REQUIRE(std::abs(int(At(v1, x, y)) - 2000) <= 1);
    }
  }
}

TEST_CASE("Moving the target camera changes the depth it sees",
          "[motion][depth_reprojection]") {
  // The v1 standing 0.3 m behind the source: the wall is 0.3 m farther.
  CameraPose pose;
  pose.translation = {0.0f, 0.0f, 0.3f};
  DepthImage v1 = ReprojectToV1Depth(DrawScene(2000), pose);
  REQUIRE(std::abs(int(At(v1, 320, 240)) - 2300) <= 1);
}

TEST_CASE("The nearer surface wins where two land on one pixel",
          "[motion][depth_reprojection]") {
  // A box 1 m away in the middle of the wide picture, wall at 3 m.
  DepthImage v1 = ReprojectToV1Depth(DrawScene(3000, 1000, 236, 276, 192, 232));
  REQUIRE(At(v1, 320, 240) == 1000);  // the box, in the v1's centre
  REQUIRE(At(v1, 20, 20) == 3000);    // the wall, at the edge
  // The box keeps its angular size: 40 wide pixels at f=365 are about
  // 62 v1 pixels at f=571.26.
  uint32_t box_pixels = 0;
  for (uint32_t x = 0; x < kV1DepthWidth; ++x) {
    box_pixels += At(v1, x, 240) == 1000;
  }
  REQUIRE(box_pixels >= 60);
  REQUIRE(box_pixels <= 65);
}

TEST_CASE("Colour goes with the point that wins a pixel",
          "[motion][depth_reprojection]") {
  // The scene of the test above, with the wall blue and the box red.
  DepthImage scene = DrawScene(3000, 1000, 236, 276, 192, 232);
  scene.rgba.resize(scene.millimetres.size() * 4);
  for (size_t i = 0; i < scene.millimetres.size(); ++i) {
    bool box = scene.millimetres[i] == 1000;
    scene.rgba[i * 4 + 0] = box ? 255 : 0;
    scene.rgba[i * 4 + 1] = 0;
    scene.rgba[i * 4 + 2] = box ? 0 : 255;
    scene.rgba[i * 4 + 3] = 255;
  }
  DepthImage v1 = ReprojectToV1Depth(scene);
  REQUIRE(v1.has_colour());
  auto colour = [&](uint32_t x, uint32_t y) {
    const uint8_t* p = &v1.rgba[(size_t(y) * v1.width + x) * 4];
    return std::array<int, 4>{p[0], p[1], p[2], p[3]};
  };
  REQUIRE(colour(320, 240) == std::array<int, 4>{255, 0, 0, 255});  // box
  REQUIRE(colour(20, 20) == std::array<int, 4>{0, 0, 255, 255});    // wall

  // Without colour in, none comes out.
  REQUIRE_FALSE(ReprojectToV1Depth(DrawScene(2000)).has_colour());
}

TEST_CASE("Finer colour gives each target pixel its own spot",
          "[motion][depth_reprojection]") {
  // A wall seen by the wide camera, and a colour picture four times as
  // fine as the depth, lined up with it: depth pixel x covers colour pixels
  // 4x to 4x + 3. The colour's red rises one step per colour pixel.
  DepthImage wall = DrawScene(2000);
  auto picture = std::make_shared<ColourImage>();
  picture->width = 512 * 4;
  picture->height = 424 * 4;
  picture->rgba.assign(size_t(picture->width) * picture->height * 4, 0);
  for (uint32_t y = 0; y < picture->height; ++y) {
    for (uint32_t x = 0; x < picture->width; ++x) {
      uint8_t* p = &picture->rgba[(size_t(y) * picture->width + x) * 4];
      p[0] = uint8_t(std::clamp(int(x) - 970, 0, 255));
      p[3] = 255;
    }
  }
  wall.colour_points.resize(wall.millimetres.size() * 2);
  wall.rgba.resize(wall.millimetres.size() * 4);
  for (uint32_t y = 0; y < 424; ++y) {
    for (uint32_t x = 0; x < 512; ++x) {
      size_t i = size_t(y) * 512 + x;
      float cx = 4.0f * x + 1.5f, cy = 4.0f * y + 1.5f;
      wall.colour_points[i * 2] = cx;
      wall.colour_points[i * 2 + 1] = cy;
      std::memcpy(&wall.rgba[i * 4],
                  &picture->rgba[(size_t(cy) * picture->width + size_t(cx)) *
                                 4],
                  4);
    }
  }
  DepthImage coarse = ReprojectToV1Depth(wall);
  wall.colour_image = picture;
  REQUIRE(wall.has_fine_colour());
  DepthImage fine = ReprojectToV1Depth(wall);

  // Where each v1 pixel on the middle row looks, in the colour picture.
  CameraIntrinsics v1 = V1DepthLens();
  auto expected_red = [&](uint32_t x) {
    float ray = (x + 0.5f - v1.centre_x) / v1.focal_x;
    float depth_x = ray * WideLens().focal_x + WideLens().centre_x - 0.5f;
    return 4.0f * depth_x + 1.5f - 970.0f;
  };
  auto worst = [&](const DepthImage& image) {
    float error = 0.0f;
    for (uint32_t x = 300; x < 398; ++x) {
      float red = image.rgba[(size_t(240) * image.width + x) * 4];
      error = std::max(error, std::abs(red - expected_red(x)));
    }
    return error;
  };
  REQUIRE(worst(fine) <= 1.5f);
  REQUIRE(worst(coarse) > worst(fine));

  // Limited to boxes: the fine colour inside them, the coarse outside, and
  // the same depth.
  std::vector<PixelArea> areas(1);
  areas[0].left = 300;
  areas[0].top = 230;
  areas[0].right = 349;
  areas[0].bottom = 259;
  DepthImage boxed = ReprojectToV1Depth(wall, {}, &areas);
  REQUIRE(boxed.millimetres == fine.millimetres);
  size_t inside = 0, differs = 0;
  for (uint32_t y = 0; y < boxed.height; ++y) {
    for (uint32_t x = 0; x < boxed.width; ++x) {
      size_t i = (size_t(y) * boxed.width + x) * 4;
      const DepthImage& want = areas[0].Contains(x, y) ? fine : coarse;
      if (std::memcmp(&boxed.rgba[i], &want.rgba[i], 4)) {
        ++differs;
      }
      inside += areas[0].Contains(x, y);
    }
  }
  REQUIRE(inside == 50 * 30);
  REQUIRE(differs == 0);
  std::vector<PixelArea> none;
  REQUIRE(ReprojectToV1Depth(wall, {}, &none).rgba == coarse.rgba);
}

TEST_CASE("Head areas are where the heads are in the v1's picture",
          "[motion][depth_reprojection]") {
  std::vector<Body> bodies(3);
  const size_t head = size_t(Joint::kHead);
  // Straight ahead, 2.5 m away.
  bodies[0].joint_states[head] = JointState::kTracked;
  bodies[0].joints[head] = {0.0f, 0.0f, 2.5f};
  // Not tracked: no area.
  bodies[1].joints[head] = {0.5f, 0.0f, 2.0f};
  // To the player's right and up: the picture's left and up, clipped.
  bodies[2].joint_states[head] = JointState::kTracked;
  bodies[2].joints[head] = {1.2f, 0.9f, 2.0f};
  auto areas = V1HeadAreas(bodies, {}, 0.25f);
  REQUIRE(areas.size() == 2);
  // 0.25 m at 2.5 m is 57 pixels.
  CHECK(areas[0].left == 262);
  CHECK(areas[0].right == 378);
  CHECK(areas[0].top == 182);
  CHECK(areas[0].bottom == 298);
  CHECK(areas[1].left == 0);
  CHECK(areas[1].top == 0);
  CHECK(areas[1].right < 320);
  CHECK(areas[1].bottom < 240);
  // Tilting the v1 up moves the head down in its picture.
  auto tilted = V1HeadAreas(bodies, V1TiltPose(10.0f), 0.25f);
  REQUIRE(tilted.size() == 2);
  CHECK(tilted[0].top > areas[0].top + 50);
}

// Not run by default (hidden tag): how long one Kinect v2 frame takes to
// become the v1's picture with each kind of colour. Run with
// xenia-hid-motion-tests "[.benchmark]" -s.
TEST_CASE("Reprojection time for a Kinect v2 frame",
          "[.benchmark][motion][depth_reprojection]") {
  // A wall 3.5 m away with a player-sized box 2.5 m away, and a full HD
  // colour picture lined up with it.
  DepthImage frame = DrawScene(3500, 2500, 200, 312, 60, 424);
  auto picture = std::make_shared<ColourImage>();
  picture->width = 1920;
  picture->height = 1080;
  picture->rgba.resize(size_t(1920) * 1080 * 4);
  for (size_t i = 0; i < picture->rgba.size(); ++i) {
    picture->rgba[i] = uint8_t(i * 7 + (i >> 12));
  }
  frame.colour_points.resize(frame.millimetres.size() * 2);
  frame.rgba.assign(frame.millimetres.size() * 4, 200);
  for (uint32_t y = 0; y < 424; ++y) {
    for (uint32_t x = 0; x < 512; ++x) {
      size_t i = size_t(y) * 512 + x;
      frame.colour_points[i * 2] = 3.0f * x + 192.0f;
      frame.colour_points[i * 2 + 1] = 2.5f * y + 10.0f;
    }
  }
  frame.colour_image = picture;
  std::vector<Body> bodies(1);
  bodies[0].joint_states[size_t(Joint::kHead)] = JointState::kTracked;
  bodies[0].joints[size_t(Joint::kHead)] = {0.0f, 0.5f, 2.5f};
  const CameraPose pose = V1TiltPose(-5.0f);
  const auto heads = V1HeadAreas(bodies, pose);
  const std::vector<PixelArea> none;
  auto time = [&](const char* what, const std::vector<PixelArea>* areas) {
    ReprojectToV1Depth(frame, pose, areas);  // warm up
    constexpr int kRounds = 30;
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < kRounds; ++i) {
      ReprojectToV1Depth(frame, pose, areas);
    }
    std::chrono::duration<double, std::milli> took =
        std::chrono::steady_clock::now() - start;
    WARN(what << ": " << took.count() / kRounds << " ms a frame");
  };
  time("fine colour everywhere", nullptr);
  time("fine colour around the head", &heads);
  time("no fine colour", &none);

  // What the camera does now: the table, then both of the title's frames.
  DepthRemap remap;
  DepthImage seen;
  std::vector<uint8_t> depth_out(kV1DepthFrameBytes);
  std::vector<uint8_t> colour_out(kV1ColourFrameBytes);
  auto time_table = [&](const char* what, auto&& one_frame) {
    auto first = std::chrono::steady_clock::now();
    one_frame();
    auto start = std::chrono::steady_clock::now();
    constexpr int kRounds = 100;
    for (int i = 0; i < kRounds; ++i) {
      one_frame();
    }
    std::chrono::duration<double, std::milli> took =
        std::chrono::steady_clock::now() - start;
    std::chrono::duration<double, std::milli> once = start - first;
    WARN(what << ": " << took.count() / kRounds << " ms a frame, the first "
              << once.count() << " ms");
  };
  time_table("table, fine colour around the head", [&]() {
    remap.Apply(frame, V1DepthLens(), kV1DepthWidth, kV1DepthHeight,
                pose.rotation, &heads, seen);
  });
  time_table("encoding depth and colour", [&]() {
    EncodeV1DepthFrame(seen, depth_out);
    EncodeV1ColourFrame(seen, colour_out);
    ScaleV1ColourFrame(colour_out, 2.86f);
  });
}

TEST_CASE("The table gives a turned camera's depths without holes",
          "[motion][depth_reprojection]") {
  const CameraPose pose = V1TiltPose(-10.0f);
  DepthRemap remap;
  DepthImage fast;
  REQUIRE(remap.Apply(DrawScene(2500), V1DepthLens(), kV1DepthWidth,
                      kV1DepthHeight, pose.rotation, nullptr, fast));
  const DepthImage slow = ReprojectToV1Depth(DrawScene(2500), pose);
  REQUIRE(fast.width == kV1DepthWidth);
  REQUIRE(fast.height == kV1DepthHeight);
  size_t holes = 0, off = 0;
  for (size_t i = 0; i < slow.millimetres.size(); ++i) {
    if (!slow.millimetres[i]) {
      continue;
    }
    if (!fast.millimetres[i]) {
      ++holes;  // the old way spreads a pixel past the edge of the view
    } else if (std::abs(int(fast.millimetres[i]) - slow.millimetres[i]) > 8) {
      ++off;
    }
  }
  REQUIRE(holes <= 2 * kV1DepthWidth);
  REQUIRE(off == 0);
  for (uint32_t y = 100; y < 380; ++y) {
    for (uint32_t x = 100; x < 540; ++x) {
      REQUIRE(At(fast, x, y) != 0);
    }
  }
}

TEST_CASE("The table follows the turn, the depth and the rays",
          "[motion][depth_reprojection]") {
  DepthRemap remap;
  DepthImage seen;
  auto look = [&](const DepthImage& source, float degrees) {
    return remap.Apply(source, V1DepthLens(), kV1DepthWidth, kV1DepthHeight,
                       V1TiltPose(degrees).rotation, nullptr, seen);
  };
  REQUIRE(look(DrawScene(2000), 0.0f));
  REQUIRE(At(seen, 320, 240) == 2000);
  REQUIRE(look(DrawScene(3000), 0.0f));  // the same table, a new frame
  REQUIRE(At(seen, 320, 240) == 3000);
  REQUIRE(look(DrawScene(3000), -20.0f));
  const uint16_t turned = At(seen, 320, 240);
  REQUIRE(turned != 3000);
  REQUIRE(look(DrawScene(3000), 0.0f));
  REQUIRE(At(seen, 320, 240) == 3000);

  // Rays of their own, one of them missing.
  DepthImage rayed = DrawScene(1500);
  for (uint32_t y = 0; y < rayed.height; ++y) {
    for (uint32_t x = 0; x < rayed.width; ++x) {
      auto ray = PixelToRay(rayed.lens, x + 0.5f, y + 0.5f);
      rayed.rays.push_back(ray[0]);
      rayed.rays.push_back(ray[1]);
    }
  }
  rayed.rays[0] = NAN;
  REQUIRE(look(rayed, 0.0f));
  REQUIRE(At(seen, 320, 240) == 1500);

  // Nothing says where its pixels look.
  DepthImage blind = DrawScene(1500);
  blind.lens = {};
  REQUIRE_FALSE(look(blind, 0.0f));
  REQUIRE(At(seen, 320, 240) == 0);
}

TEST_CASE("The table gives the same picture as ReprojectDepth",
          "[motion][depth_reprojection]") {
  // A thin arm in front of a wall, every source pixel its own colour, some
  // without a reading; with a lens and with a ray table.
  DepthImage source = DrawScene(3000, 1500, 236, 243, 100, 300);
  for (uint32_t i = 0; i < source.millimetres.size(); ++i) {
    if (i % 97 == 0) {
      source.millimetres[i] = 0;
    }
    source.rgba.insert(source.rgba.end(),
                       {uint8_t(i), uint8_t(i >> 8), uint8_t(i >> 16), 255});
  }
  DepthImage rayed = source;
  for (uint32_t y = 0; y < rayed.height; ++y) {
    for (uint32_t x = 0; x < rayed.width; ++x) {
      auto ray = PixelToRay(rayed.lens, x + 0.5f, y + 0.5f);
      rayed.rays.push_back(ray[0]);
      rayed.rays.push_back(ray[1]);
    }
  }
  DepthRemap remap;
  for (const DepthImage* picture : {&source, &rayed}) {
    for (float degrees : {0.0f, -10.0f, 20.0f, -27.0f}) {
      const CameraPose pose = V1TiltPose(degrees);
      DepthImage fast;
      REQUIRE(remap.Apply(*picture, V1DepthLens(), kV1DepthWidth,
                          kV1DepthHeight, pose.rotation, nullptr, fast));
      const DepthImage slow = ReprojectToV1Depth(*picture, pose);
      size_t depth_off = 0, colour_off = 0;
      for (size_t i = 0; i < slow.millimetres.size(); ++i) {
        const int a = fast.millimetres[i], b = slow.millimetres[i];
        depth_off += !a != !b || std::abs(a - b) > 1;
        colour_off += b && std::memcmp(&fast.rgba[i * 4], &slow.rgba[i * 4], 4);
      }
      // A point may fall on the other side of a pixel's edge by rounding, and
      // two points 1 mm apart may change places.
      INFO(degrees << " degrees, depth " << depth_off << ", colour "
                   << colour_off);
      CHECK(depth_off <= slow.millimetres.size() / 500);
      CHECK(colour_off <= slow.millimetres.size() / 50);
    }
  }
}

TEST_CASE("Points behind the target camera are dropped",
          "[motion][depth_reprojection]") {
  CameraPose pose;
  pose.translation = {0.0f, 0.0f, -2.5f};  // the v1 2.5 m in front
  DepthImage v1 = ReprojectToV1Depth(DrawScene(2000), pose);
  for (uint16_t mm : v1.millimetres) {
    REQUIRE(mm == 0);
  }
}

TEST_CASE("A ray table gives the same picture as its lens",
          "[motion][depth_reprojection]") {
  DepthImage with_lens = DrawScene(2500, 1500, 200, 300, 150, 250);
  DepthImage with_rays = with_lens;
  with_rays.lens = {};  // only the rays are known
  with_rays.rays.resize(size_t(512) * 424 * 2);
  for (uint32_t y = 0; y < 424; ++y) {
    for (uint32_t x = 0; x < 512; ++x) {
      auto ray = PixelToRay(WideLens(), x + 0.5f, y + 0.5f);
      with_rays.rays[(size_t(y) * 512 + x) * 2] = ray[0];
      with_rays.rays[(size_t(y) * 512 + x) * 2 + 1] = ray[1];
    }
  }
  DepthImage a = ReprojectToV1Depth(with_lens);
  DepthImage b = ReprojectToV1Depth(with_rays);
  size_t differing = 0;
  for (size_t i = 0; i < a.millimetres.size(); ++i) {
    differing += a.millimetres[i] != b.millimetres[i];
  }
  // Footprints may differ by a pixel at the box's edges only.
  REQUIRE(differing < a.millimetres.size() / 200);
}

TEST_CASE("Pixels without a ray are left out", "[motion][depth_reprojection]") {
  DepthImage depth = DrawScene(2000);
  depth.lens = {};
  depth.rays.resize(size_t(512) * 424 * 2);
  for (uint32_t y = 0; y < 424; ++y) {
    for (uint32_t x = 0; x < 512; ++x) {
      auto ray = PixelToRay(WideLens(), x + 0.5f, y + 0.5f);
      // The left half has no rays, as a device's table may have at its edges.
      float nan = std::nanf("");
      depth.rays[(size_t(y) * 512 + x) * 2] = x < 256 ? nan : ray[0];
      depth.rays[(size_t(y) * 512 + x) * 2 + 1] = x < 256 ? nan : ray[1];
    }
  }
  DepthImage v1 = ReprojectToV1Depth(depth);
  for (uint16_t mm : v1.millimetres) {
    REQUIRE((mm == 0 || (mm > 1990 && mm < 2010)));
  }
  REQUIRE(At(v1, 160, 240) == 0);
  REQUIRE(At(v1, 480, 240) != 0);
}

}  // namespace xe::hid::motion::test
