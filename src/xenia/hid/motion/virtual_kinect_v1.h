/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_HID_MOTION_VIRTUAL_KINECT_V1_H_
#define XENIA_HID_MOTION_VIRTUAL_KINECT_V1_H_

#include <cstddef>
#include <cstdint>
#include <span>

#include "xenia/hid/motion/depth_reprojection.h"
#include "xenia/hid/motion/motion_types.h"

// The virtual Kinect v1: what an Xbox 360 Kinect camera hands to a title's
// NUI library through PsCamDeviceRequest, made from any motion device's
// frames. This file has the depth side; colour and calibration replies come
// in later commits.
//
// What the title expects comes from our own tracing (docs/kinect-pscam.md
// §11): its tracker reads a 640x480 frame of big-endian 16-bit values in
// sensor order (not mirrored), and looks every value up in the table the
// driver returned for request code 24, treating the result as millimetres
// (0 = no reading, above 3999 = far, 8192 or more = invalid). So the
// virtual camera returns an identity table and writes millimetres directly.

namespace xe {
namespace hid {
namespace motion {

// The depth frame a request code 5 read (depth stream) receives.
constexpr uint32_t kV1DepthWidth = 640;
constexpr uint32_t kV1DepthHeight = 480;
constexpr size_t kV1DepthFrameBytes =
    size_t(kV1DepthWidth) * kV1DepthHeight * sizeof(uint16_t);  // 614400

// The virtual v1's depth lens: an ideal pinhole at 640x480 with the Kinect
// v1's nominal focal length. The Kinect for Windows SDK 1.8 publishes it as
// NUI_CAMERA_DEPTH_NOMINAL_FOCAL_LENGTH_IN_PIXELS = 285.63 at 320x240, so
// 571.26 at 640x480 (a 58.5 degree wide view), centred.
constexpr float kV1DepthFocalLength = 571.26f;
CameraIntrinsics V1DepthLens();

// Another device's depth image as the virtual v1 would see it from `pose`
// (where the v1 stands relative to that device's depth camera): 640x480,
// through V1DepthLens(), ready for EncodeV1DepthFrame.
DepthImage ReprojectToV1Depth(
    const DepthImage& source, const CameraPose& pose = {},
    const std::vector<PixelArea>* fine_colour_areas = nullptr);

// Where a virtual v1 tilted `degrees` above level stands relative to a
// level camera at the same place: turned about the lens's x axis, so that
// tilting down (negative) brings what was below the picture into it. For
// ReprojectToV1Depth, so the virtual tilt motor turns the virtual v1's view
// inside another device's wider picture.
CameraPose V1TiltPose(float degrees);

// Where the tracked heads in `bodies` (skeleton space, the depth camera's)
// are in the virtual v1's picture from `pose`: for each, a square
// `half_metres` out from the head on every side at its distance. Clipped to
// the picture; heads behind the lens or outside the picture have none. For
// ReprojectToV1Depth's fine_colour_areas: a title's identity code looks for
// faces there.
std::vector<PixelArea> V1HeadAreas(const std::vector<Body>& bodies,
                                   const CameraPose& pose,
                                   float half_metres = 0.25f);

// Request code 24's table: one entry per raw depth value 0..8191.
constexpr size_t kV1DepthTableEntries = 8192;

// The largest value written to a depth frame. The title takes anything
// above 3999 mm as "far", and treats 8192 or more as invalid, so farther
// readings are clamped here to stay "far" instead of turning invalid.
constexpr uint16_t kV1DepthMaxValue = uint16_t(kV1DepthTableEntries - 1);

// Fills request code 24's table (host byte order; the guest-facing code
// swaps it when storing): raw value i means i millimetres, and 0 stays
// "no reading".
void FillV1DepthTable(std::span<uint16_t, kV1DepthTableEntries> table);

// Writes `depth`, which must already be a 640x480 image seen through the
// virtual v1's own depth lens, as a code 5 depth frame: big-endian
// millimetres, top row first, in sensor order. Readings beyond
// kV1DepthMaxValue are clamped; 0 stays 0. Returns false (writing nothing)
// when `depth` is not 640x480 or `out` is not kV1DepthFrameBytes long.
bool EncodeV1DepthFrame(const DepthImage& depth, std::span<uint8_t> out);

// The colour frame a request code 5 read (colour stream) receives: one byte
// a pixel, 640x480, the raw picture of the v1's colour sensor. Every title
// in Free-Riders-Recompiled#421's logs asks for this size; one starting the
// camera in its "Studio" mode (init flag 0x40) would ask for two bytes a
// pixel, in a format not known yet.
constexpr uint32_t kV1ColourWidth = 640;
constexpr uint32_t kV1ColourHeight = 480;
constexpr size_t kV1ColourFrameBytes =
    size_t(kV1ColourWidth) * kV1ColourHeight;  // 307200
// The grey written where the picture has no colour.
constexpr uint8_t kV1ColourGrey = 0x80;

// Writes the colour of `depth`, which must be a 640x480 image seen through
// the virtual v1's depth lens with colour (DepthImage::rgba), as a code 5
// colour frame. With the all-zero registration the camera reports
// (request 11), the title takes colour pixel (x, y) to show what depth
// pixel (x, y) shows, so the depth camera's view is the colour's too.
//
// The v1's colour sensor has a Bayer filter: each pixel sees one of red,
// green or blue, in 2x2 tiles of G R on even rows and B G on odd rows
// (GRBG, as libfreenect documents the Kinect v1's raw colour), and the
// title works out the full colours itself. So each pixel here is the one
// channel its place in the tile sees. Pixels without colour (A = 0) are
// kV1ColourGrey. Sensor order, top row first, like the depth frame.
// A title that asks for two bytes a pixel (Dance Central: 614400 bytes)
// gets the picture as YUV 4:2:2 instead, in the byte order libfreenect
// documents for the v1's raw YUV mode, U Y0 V Y1 for each pair of pixels
// (full-range BT.601). Grey is 0x80 there too.
// Returns false (writing nothing) when `depth` is not 640x480 with colour
// or `out` is neither kV1ColourFrameBytes nor twice that long.
bool EncodeV1ColourFrame(const DepthImage& depth, std::span<uint8_t> out);

// Makes a colour frame (either size above) as bright as the v1's sensor
// would give at `brightness` times the light of the device's own picture:
// a title sets the camera's exposure and gain itself and expects the
// picture to follow them in proportion (docs/kinect-pscam.md section
// 14.8). Bayer values and YUV luma are multiplied, YUV chroma is
// multiplied around its middle (so a colour keeps its hue), and anything
// past full is clipped, as a sensor's is. Does nothing at 1.
void ScaleV1ColourFrame(std::span<uint8_t> frame, float brightness);

}  // namespace motion
}  // namespace hid
}  // namespace xe

#endif  // XENIA_HID_MOTION_VIRTUAL_KINECT_V1_H_
