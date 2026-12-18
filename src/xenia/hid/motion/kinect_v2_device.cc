/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/hid/motion/kinect_v2_device.h"

#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "xenia/base/logging.h"
#include "xenia/base/threading.h"
#include "xenia/hid/motion/kinect_v2_frames.h"
#include "xenia/hid/motion/kinect_v2_sdk.h"

// After platform_win.h, which sets up windows.h (NOMINMAX) for Xenia.
#include <wrl/client.h>

namespace xe {
namespace hid {
namespace motion {

namespace {

using Microsoft::WRL::ComPtr;

// A sensor takes a second or two after Open to report itself available and
// send its calibration, longer when the Kinect service is still letting go
// of the sensor after another program (or the last game) closed it; past
// this, Open gives up.
constexpr auto kStartTimeout = std::chrono::seconds(15);
// How often the capture thread looks for a new frame (the sensor sends one
// every 33 ms) and, while waiting for the sensor, for it to be ready.
constexpr auto kFramePollInterval = std::chrono::milliseconds(4);
constexpr auto kWaitPollInterval = std::chrono::milliseconds(50);

}  // namespace

KinectV2Device::KinectV2Device(bool keep_waiting)
    : keep_waiting_(keep_waiting) {}

KinectV2Device::~KinectV2Device() { Close(); }

bool KinectV2Device::Open() {
  if (thread_.joinable()) {
    return status().state == MotionDeviceState::kRunning;
  }
  HMODULE library = LoadLibraryW(L"Kinect20.dll");
  if (!library) {
    SetStatus(MotionDeviceState::kDriverMissing,
              "Kinect for Windows Runtime 2.0 is not installed "
              "(Kinect20.dll was not found)");
    return false;
  }
  library_ = library;
  SetStatus(MotionDeviceState::kNotFound, "Waiting for a Kinect v2");
  stopping_ = false;
  thread_ = std::thread([this]() { CaptureMain(); });

  bool running;
  {
    std::unique_lock<std::mutex> guard(lock_);
    status_changed_.wait_for(guard, kStartTimeout, [this]() {
      return status_.state == MotionDeviceState::kRunning ||
             status_.state == MotionDeviceState::kFailed;
    });
    running = status_.state == MotionDeviceState::kRunning;
    if (!running && keep_waiting_ &&
        status_.state == MotionDeviceState::kNotFound) {
      // The runtime works but the sensor is not ready yet: most often the
      // Kinect service still letting go of it after the last game. Nothing
      // else would be tried, so keep the capture thread waiting for it.
      status_.reason =
          "No Kinect v2 became ready within 15 seconds; Xenia keeps waiting "
          "for it and starts using it as soon as it is ready";
      return true;
    }
  }
  if (!running) {
    Close();
    std::lock_guard<std::mutex> guard(lock_);
    if (status_.state == MotionDeviceState::kNotFound) {
      status_.reason =
          "No Kinect v2 became ready within 15 seconds (is it plugged in, "
          "with its power supply on?)";
    }
  }
  return running;
}

void KinectV2Device::Close() {
  if (thread_.joinable()) {
    stopping_ = true;
    thread_.join();
  }
  if (library_) {
    FreeLibrary(HMODULE(library_));
    library_ = nullptr;
  }
}

MotionCapabilities KinectV2Device::capabilities() const {
  MotionCapabilities capabilities;
  capabilities.depth = true;
  capabilities.bodies = true;
  capabilities.max_bodies = kV2BodyCount;
  return capabilities;
}

MotionStatus KinectV2Device::status() const {
  std::lock_guard<std::mutex> guard(lock_);
  return status_;
}

bool KinectV2Device::GetNewestFrame(SensorFrame& frame) {
  std::lock_guard<std::mutex> guard(lock_);
  if (newest_.number <= frame.number) {
    return false;
  }
  frame = newest_;
  return true;
}

void KinectV2Device::SetStatus(MotionDeviceState state, std::string reason) {
  {
    std::lock_guard<std::mutex> guard(lock_);
    status_.state = state;
    status_.reason = std::move(reason);
  }
  status_changed_.notify_all();
}

void KinectV2Device::CaptureMain() {
  xe::threading::set_name("Kinect v2");
  // Short work for each frame, which must not wait for a busy title's
  // threads: the SDK only keeps the newest frame.
  SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
  // The runtime is a COM library; this thread is the only one that uses it.
  HRESULT com_result = CoInitializeEx(nullptr, COINIT_MULTITHREADED);

  [this]() {
    auto get_sensor =
        reinterpret_cast<kinect20::GetDefaultKinectSensorFunction>(
            GetProcAddress(HMODULE(library_), "GetDefaultKinectSensor"));
    ComPtr<kinect20::IKinectSensor> sensor;
    if (!get_sensor || FAILED(get_sensor(&sensor)) || !sensor ||
        FAILED(sensor->Open())) {
      SetStatus(MotionDeviceState::kFailed,
                "The Kinect for Windows Runtime 2.0 would not start");
      return;
    }
    ComPtr<kinect20::IDepthFrameSource> source;
    ComPtr<kinect20::IDepthFrameReader> reader;
    ComPtr<kinect20::IFrameDescription> description;
    ComPtr<kinect20::ICoordinateMapper> mapper;
    int width = 0, height = 0;
    if (FAILED(sensor->get_DepthFrameSource(&source)) ||
        FAILED(source->OpenReader(&reader)) ||
        FAILED(source->get_FrameDescription(&description)) ||
        FAILED(description->get_Width(&width)) ||
        FAILED(description->get_Height(&height)) || width <= 0 || height <= 0 ||
        FAILED(sensor->get_CoordinateMapper(&mapper))) {
      SetStatus(MotionDeviceState::kFailed,
                "The Kinect v2's depth camera would not start");
      sensor->Close();
      return;
    }
    XELOGI("Motion capture: Kinect v2 runtime loaded, depth {}x{}", width,
           height);
    // The colour camera is optional: without it, depth alone still works.
    // Its picture gives each depth pixel its colour (DepthImage::rgba), which
    // titles' Kinect identity code needs to find the player's face.
    ComPtr<kinect20::IColorFrameSource> colour_source;
    ComPtr<kinect20::IColorFrameReader> colour_reader;
    ComPtr<kinect20::IFrameDescription> colour_description;
    int colour_width = 0, colour_height = 0;
    if (FAILED(sensor->get_ColorFrameSource(&colour_source)) ||
        FAILED(colour_source->OpenReader(&colour_reader)) ||
        FAILED(colour_source->get_FrameDescription(&colour_description)) ||
        FAILED(colour_description->get_Width(&colour_width)) ||
        FAILED(colour_description->get_Height(&colour_height)) ||
        colour_width <= 0 || colour_height <= 0) {
      XELOGW("Motion capture: the Kinect v2's colour camera would not start; "
             "going on with depth only");
      colour_reader.Reset();
    } else {
      XELOGI("Motion capture: Kinect v2 colour {}x{}", colour_width,
             colour_height);
    }

    // Body tracking is optional too. The bodies only feed the log's head
    // reports; titles track the player in the depth picture themselves.
    ComPtr<kinect20::IBodyFrameSource> body_source;
    ComPtr<kinect20::IBodyFrameReader> body_reader;
    if (FAILED(sensor->get_BodyFrameSource(&body_source)) ||
        FAILED(body_source->OpenReader(&body_reader))) {
      XELOGW("Motion capture: the Kinect v2's body tracking would not start");
      body_reader.Reset();
    }
    kinect20::IBody* body_objects[kV2BodyCount] = {};
    std::vector<Body> bodies;

    std::vector<uint16_t> depth(size_t(width) * height);
    std::vector<uint16_t> clean_depth(depth.size());
    // The newest colour picture. Frames share it rather than copy it.
    std::shared_ptr<ColourImage> colour;
    // Pictures to use again once nobody else holds them: each is 8 MB, too
    // much to allocate and clear 30 times a second.
    std::vector<std::shared_ptr<ColourImage>> colour_pool;
    std::vector<float> colour_points(size_t(width) * height * 2);
    bool colour_logged = false;
    std::vector<float> rays;
    uint64_t frame_number = 0;
    // Our clock when the sensor's was 0.
    std::optional<std::chrono::steady_clock::time_point> sensor_clock_start;
    bool running = false;
    const auto started = std::chrono::steady_clock::now();
    while (!stopping_) {
      BOOLEAN available = FALSE;
      if (FAILED(sensor->get_IsAvailable(&available)) || !available) {
        if (running) {
          running = false;
          XELOGW("Motion capture: the Kinect v2 was unplugged or stopped");
          SetStatus(MotionDeviceState::kNotFound,
                    "The Kinect v2 was unplugged or stopped");
        }
        std::this_thread::sleep_for(kWaitPollInterval);
        continue;
      }
      if (rays.empty()) {
        // Each pixel's direction, from the sensor's own calibration. It is
        // there once the sensor has started; until then, keep waiting.
        UINT32 count = 0;
        kinect20::PointF* entries = nullptr;
        if (SUCCEEDED(
                mapper->GetDepthFrameToCameraSpaceTable(&count, &entries)) &&
            entries) {
          std::span<const float> table(reinterpret_cast<const float*>(entries),
                                       size_t(count) * 2);
          if (KinectV2TableLooksValid(table, width, height)) {
            rays = KinectV2TableToRays(table);
          }
          CoTaskMemFree(entries);
        }
        if (rays.empty()) {
          std::this_thread::sleep_for(kWaitPollInterval);
          continue;
        }
      }
      if (!running) {
        running = true;
        sensor_clock_start.reset();  // it may have started again
        XELOGI("Motion capture: the Kinect v2 is ready, {} s after start",
               std::chrono::duration_cast<std::chrono::seconds>(
                   std::chrono::steady_clock::now() - started)
                   .count());
        SetStatus(MotionDeviceState::kRunning, "");
      }

      if (colour_reader) {
        // The colour camera runs on its own (30 frames a second, 15 in a
        // dark room); keep its newest picture for the next depth frame.
        ComPtr<kinect20::IColorFrame> colour_frame;
        if (SUCCEEDED(colour_reader->AcquireLatestFrame(&colour_frame)) &&
            colour_frame) {
          std::shared_ptr<ColourImage> picture;
          for (const auto& pooled : colour_pool) {
            if (pooled.use_count() == 1) {
              // Pairs with the other thread letting go of the picture.
              std::atomic_thread_fence(std::memory_order_acquire);
              picture = pooled;
              break;
            }
          }
          if (!picture) {
            picture = std::make_shared<ColourImage>();
            colour_pool.push_back(picture);
          }
          picture->width = uint32_t(colour_width);
          picture->height = uint32_t(colour_height);
          picture->rgba.resize(size_t(colour_width) * colour_height * 4);
          if (SUCCEEDED(colour_frame->CopyConvertedFrameDataToArray(
                  UINT(picture->rgba.size()), picture->rgba.data(),
                  kinect20::ColorImageFormat::kRgba))) {
            colour = std::move(picture);
          } else {
            colour.reset();
          }
        }
      }

      ComPtr<kinect20::IDepthFrame> frame;
      if (FAILED(reader->AcquireLatestFrame(&frame)) || !frame ||
          FAILED(
              frame->CopyFrameDataToArray(UINT(depth.size()), depth.data()))) {
        std::this_thread::sleep_for(kFramePollInterval);
        continue;
      }
      // When the sensor took it, by the sensor's own clock (it counts 100 ns
      // steps): frames are 33 ms apart there, while the time they reach this
      // thread also depends on what else the computer is doing.
      auto captured_at = std::chrono::steady_clock::now();
      kinect20::TimeSpan sensor_time = 0;
      if (SUCCEEDED(frame->get_RelativeTime(&sensor_time)) && sensor_time > 0) {
        const auto on_sensor =
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::nanoseconds(int64_t(sensor_time) * 100));
        if (!sensor_clock_start) {
          sensor_clock_start = captured_at - on_sensor;
        }
        captured_at = *sensor_clock_start + on_sensor;
      }
      if (body_reader) {
        // Body frames come with the depth frames; keep the newest people.
        ComPtr<kinect20::IBodyFrame> body_frame;
        if (SUCCEEDED(body_reader->AcquireLatestFrame(&body_frame)) &&
            body_frame &&
            SUCCEEDED(body_frame->GetAndRefreshBodyData(kV2BodyCount,
                                                        body_objects))) {
          bodies.clear();
          for (auto* body : body_objects) {
            BOOLEAN tracked = FALSE;
            UINT64 id = 0;
            KinectV2Joint joints[kV2JointCount] = {};
            if (body && SUCCEEDED(body->get_IsTracked(&tracked)) && tracked &&
                SUCCEEDED(body->GetJoints(kV2JointCount, joints)) &&
                SUCCEEDED(body->get_TrackingId(&id))) {
              bodies.push_back(KinectV2Body(joints, id));
            }
          }
        }
      }
      std::vector<uint8_t> depth_colour;
      const bool mapped =
          colour && SUCCEEDED(mapper->MapDepthFrameToColorSpace(
                        UINT(depth.size()), depth.data(), UINT(depth.size()),
                        reinterpret_cast<kinect20::ColorSpacePoint*>(
                            colour_points.data())));
      if (mapped) {
        depth_colour = KinectV2ColourOnDepth(colour_points, colour->rgba,
                                             colour->width, colour->height);
        if (!colour_logged) {
          colour_logged = true;
          XELOGI("Motion capture: Kinect v2 depth frames now carry colour");
        }
      }
      // After the mapping above, which gives the cleared pixels their colour.
      KinectV2RemoveFlyingPixels(depth, uint32_t(width), uint32_t(height),
                                 clean_depth);
      std::lock_guard<std::mutex> guard(lock_);
      newest_.number = ++frame_number;
      newest_.captured_at = captured_at;
      newest_.depth.width = uint32_t(width);
      newest_.depth.height = uint32_t(height);
      newest_.depth.lens = {};  // the rays say where each pixel looks
      newest_.depth.millimetres = clean_depth;
      newest_.depth.rgba = std::move(depth_colour);
      // The whole colour picture too, so the game's 640x480 picture gets the
      // colour camera's detail rather than the depth grid's.
      if (mapped) {
        newest_.depth.colour_image = colour;
        newest_.depth.colour_points = colour_points;
      } else {
        newest_.depth.colour_image.reset();
        newest_.depth.colour_points.clear();
      }
      if (newest_.depth.rays.size() != rays.size()) {
        newest_.depth.rays = rays;
      }
      newest_.bodies = bodies;
    }
    for (auto* body : body_objects) {
      if (body) {
        body->Release();
      }
    }
    sensor->Close();
  }();

  if (SUCCEEDED(com_result)) {
    CoUninitialize();
  }
}

}  // namespace motion
}  // namespace hid
}  // namespace xe
