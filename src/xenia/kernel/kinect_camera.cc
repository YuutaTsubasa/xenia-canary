/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/kernel/kinect_camera.h"

#include <array>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <span>
#include <string>

#include "xenia/base/cvar.h"
#include "xenia/base/filesystem.h"
#include "xenia/base/logging.h"
#include "xenia/cpu/processor.h"
#include "xenia/emulator.h"
#include "xenia/gpu/command_processor.h"
#include "xenia/hid/input_system.h"
#include "xenia/hid/motion/depth_picture.h"
#include "xenia/hid/motion/motion_capture.h"
#include "xenia/hid/motion/virtual_kinect_v1.h"
#include "xenia/kernel/kernel_state.h"
#include "xenia/kernel/xthread.h"
#include "xenia/memory.h"

DEFINE_bool(motion_tracker_readback, true,
            "While a game uses the Kinect camera, read back what its shaders "
            "export to memory, as readback_memexport = true does. The game's "
            "skeleton tracker needs it: without it the game may not find the "
            "player, or only guesses where the hands are.",
            "HID");
DEFINE_string(motion_tracker_resolve_readback, "full",
              "While a game uses the Kinect camera, read back its resolves "
              "(render-to-texture copies) at least this way, whatever "
              "readback_resolve says: fast, full or none. The game's skeleton "
              "tracker reads one on the CPU; with none it never finds the "
              "player. full copies a resolve when the CPU first touches it; "
              "fast hands over the previous frame's copy, and then the "
              "tracker often guesses where a raised hand is.",
              "HID");

namespace {
// motion_tracker_resolve_readback as a mode.
xe::gpu::ReadbackResolveMode TrackerResolveReadback() {
  const std::string& mode = cvars::motion_tracker_resolve_readback;
  if (mode == "full") {
    return xe::gpu::ReadbackResolveMode::kFull;
  }
  if (mode == "none") {
    return xe::gpu::ReadbackResolveMode::kDisabled;
  }
  return xe::gpu::ReadbackResolveMode::kFast;
}
}  // namespace
DEFINE_bool(motion_save_depth_pictures, false,
            "Save what the Kinect camera hands the game as pictures: every "
            "10 s for the first two minutes, in the kinect_depth folder next "
            "to the log, the device's own depth and the depth the game got "
            "(.bmp, near is light). For sending with a report.",
            "HID");

namespace xe {
namespace kernel {

namespace {

// What the title gives up on (§2, code 35's callback treats it as final).
// The console's exact value for "no camera" is not known; this is NT's
// STATUS_DEVICE_NOT_CONNECTED.
constexpr X_STATUS kStatusDeviceNotConnected = X_STATUS(0xC000009D);
// What queued frame reads finish with once the camera stops: NT's
// STATUS_CANCELLED. The title only needs a failure here, and every read
// finished, or it waits for them forever when it shuts down (section 7).
constexpr X_STATUS kStatusCancelled = X_STATUS(0xC0000120);
// A wrong buffer length in a frame read: NT's STATUS_INFO_LENGTH_MISMATCH.
constexpr X_STATUS kStatusLengthMismatch = X_STATUS(0xC0000004);

// Request codes (§2). Only those handled so far are listed.
enum PsCamRequest : uint32_t {
  kRequestGetState = 0,
  kRequestStop = 2,
  kRequestReadFrame = 5,
  kRequestCalibrationOld = 11,
  kRequestVersion = 13,
  kRequestDepthTable = 24,
  kRequestTiming = 25,
  kRequestStart = 27,
  kRequestUnknown33 = 33,
  kRequestColourSettings = 35,
  kRequestGetColourSettings = 36,
};

// The device state code 0 reports at block+4 (§3).
enum PsCamState : uint32_t {
  kStateNoDevice = 0,
  kStateStreaming = 2,
  kStateIdle = 4,  // present and ready to start
};

// A frame read's block (section 4): +20 callback, +24 stream, +28 buffer,
// +32 buffer length, +40 where the frame information goes. As word indices:
constexpr size_t kReadCallback = 5;
constexpr size_t kReadStream = 6;
constexpr size_t kReadBuffer = 7;
constexpr size_t kReadLength = 8;
constexpr size_t kReadInfo = 10;

// The frame information a read points to: the frame number at +0 and, at
// +8, the time the frame was taken in milliseconds (big-endian 64-bit). The
// title's NUI library copies that time into its image and skeleton frames,
// and games time gestures by how much it moves between frames: Kinect
// Sports: Season Two skips every gesture update while it stays the same, so
// "Raise hand above head to start" never saw the hand go up. Found by
// dsons/xenia-kinect2 (BSD-3-Clause,
// src/xenia/kernel/xboxkrnl/xboxkrnl_nui_camera.cc).
void WriteFrameInfo(Memory* memory, uint32_t info, uint32_t frame_number,
                    uint64_t capture_ms) {
  auto* bytes = memory->TranslateVirtual<uint8_t*>(info);
  xe::store_and_swap<uint32_t>(bytes, frame_number);
  xe::store_and_swap<uint64_t>(bytes + 8, capture_ms);
}

uint64_t CaptureMilliseconds(std::chrono::steady_clock::time_point taken) {
  return uint64_t(std::chrono::duration_cast<std::chrono::milliseconds>(
                      taken.time_since_epoch())
                      .count());
}
// A colour-settings request's block (code 35, section 2): +20 callback, as
// in a frame read, and +24 where the driver puts the number it gave these
// settings. Colour frames carry that number (a byte at +44 of their read)
// so the title knows which settings each one was taken with.
constexpr size_t kSettingsCallback = 5;
constexpr size_t kSettingsNumber = 6;
constexpr size_t kColourSettingsByte = 44;
// The 92-byte colour settings in a code 35 or 36 block start at +28
// (docs/kinect-pscam.md section 14.8). As word indices into the block:
// +28 flags, whose low 4 bits say which of exposure (1) and gains 6, 7
// and 8 (2, 4, 8) are set; +52 automatic exposure (1 = on); +76, +80, +84
// the three gains, 16.16 (0x10000 = 1.0); +88 the exposure in
// milliseconds, 16.16; +92 the mains frequency the exposure steps follow.
constexpr size_t kSettingsFlags = 7;
constexpr size_t kSettingsAutoExposure = 13;
constexpr size_t kSettingsGains = 19;  // three words
constexpr size_t kSettingsExposure = 22;
constexpr size_t kSettingsMains = 23;
constexpr uint32_t kSettingsKnownMask = 0xF;
constexpr uint32_t kSettingsExposureFlag = 1;
// 60 Hz mains: the library's default exposure steps.
constexpr uint32_t kMainsHertz = 60;
// How many of the title's exposure changes are logged.
constexpr uint32_t kExposureLogs = 20;
enum PsCamStream : uint32_t {
  kStreamColour = 2,
  kStreamDepth = 4,
};

// How often the worker looks for a new device frame when nothing wakes it.
constexpr auto kWorkerPollInterval = std::chrono::milliseconds(5);
// The longest the end of a title waits for the worker's call to it.
constexpr auto kTitleEndWait = std::chrono::milliseconds(500);
// Depth reads waiting this long with no new device frame are logged once.
using Clock = std::chrono::steady_clock;
constexpr auto kStallWarning = std::chrono::seconds(3);
// How often, and how many times, ReportDepth runs.
constexpr auto kDepthReportInterval = std::chrono::seconds(10);
constexpr uint32_t kDepthReports = 12;

const char* RequestName(uint32_t request) {
  switch (request) {
    case kRequestGetState:
      return "get state";
    case kRequestStop:
      return "stop";
    case kRequestReadFrame:
      return "read frame";
    case kRequestCalibrationOld:
      return "calibration";
    case kRequestVersion:
      return "version";
    case kRequestDepthTable:
      return "depth table";
    case kRequestTiming:
      return "timing";
    case kRequestStart:
      return "start";
    case kRequestUnknown33:
      return "unknown 33";
    case kRequestColourSettings:
      return "colour settings";
    case kRequestGetColourSettings:
      return "get colour settings";
    default:
      return "not handled";
  }
}

hid::motion::MotionCaptureSystem* MotionSystem(KernelState* kernel_state) {
  auto input_system = kernel_state->emulator()->input_system();
  return input_system ? input_system->GetMotionCapture() : nullptr;
}

}  // namespace

KinectCamera::KinectCamera(KernelState* kernel_state)
    : kernel_state_(kernel_state) {}

KinectCamera::~KinectCamera() {
  // Stops the worker without running guest code: the title is gone.
  if (worker_) {
    {
      std::lock_guard<std::mutex> guard(lock_);
      worker_running_ = false;
    }
    wake_.notify_all();
    worker_->Wait(0, 0, 0, nullptr);
    worker_.reset();
  }
}

bool KinectCamera::DeviceChosen() {
  auto motion = MotionSystem(kernel_state_);
  return motion && motion->kind() != hid::motion::MotionDeviceKind::kNone;
}

bool KinectCamera::CameraPresent() {
  if (!DeviceChosen()) {
    return false;
  }
  return MotionSystem(kernel_state_)->Acquire();
}

X_STATUS KinectCamera::Request(uint32_t block) {
  if (!block) {
    return X_STATUS_INVALID_PARAMETER;
  }
  auto* words =
      kernel_state_->memory()->TranslateVirtual<xe::be<uint32_t>*>(block);
  const uint32_t request = words[0];
  X_STATUS result = HandleRequest(block, request, words);

  // The first time each request comes, and every start and stop: enough for
  // a tester's log to show how far the title got with the camera.
  bool log = request == kRequestStart || request == kRequestStop;
  {
    std::lock_guard<std::mutex> guard(lock_);
    if (request < request_logged_.size() && !request_logged_[request]) {
      request_logged_[request] = true;
      log = true;
    }
  }
  if (log) {
    if (request == kRequestGetState) {
      XELOGI("Kinect camera: title asked for the camera state, answered {}",
             uint32_t(words[1]));
    } else {
      XELOGI("Kinect camera: title sent request {} ({}), answered {:08X}",
             request, RequestName(request), uint32_t(result));
    }
  }
  return result;
}

X_STATUS KinectCamera::HandleRequest(uint32_t block, uint32_t request,
                                     xe::be<uint32_t>* words) {
  if (request == kRequestGetState) {
    // No device: state 0, and the title carries on without Kinect, as it
    // does on a console with nothing plugged in.
    if (!CameraPresent()) {
      words[1] = kStateNoDevice;
    } else {
      std::lock_guard<std::mutex> guard(lock_);
      words[1] = streaming_ ? kStateStreaming : kStateIdle;
    }
    return X_STATUS_SUCCESS;
  }

  if (!CameraPresent()) {
    return kStatusDeviceNotConnected;
  }
  // The title sends these through a wrapper that would wait for a callback
  // (+16/+20) if the result were STATUS_PENDING; finishing them here and
  // returning success is just as good for it (§0).
  switch (request) {
    case kRequestStart: {
      std::lock_guard<std::mutex> guard(lock_);
      streaming_ = true;
      used_by_title_ = true;
      gpu::SetMemexportReadbackRequired(cvars::motion_tracker_readback);
      gpu::SetResolveReadbackRequired(TrackerResolveReadback());
      return X_STATUS_SUCCESS;
    }
    case kRequestStop: {
      // Queued reads are cancelled by the worker, where guest callbacks
      // can run.
      {
        std::lock_guard<std::mutex> guard(lock_);
        streaming_ = false;
        gpu::SetMemexportReadbackRequired(false);
        gpu::SetResolveReadbackRequired(gpu::ReadbackResolveMode::kDisabled);
      }
      wake_.notify_all();
      return X_STATUS_SUCCESS;
    }
    case kRequestReadFrame:
      return QueueFrameRead(block, words);
    case kRequestVersion: {
      // Version 4.0 (section 12): below 5.1 the title asks for the older
      // calibration format, code 11, which has a safe all-zero answer.
      auto* bytes = reinterpret_cast<uint8_t*>(words);
      bytes[4] = 4;  // major
      bytes[5] = 0;  // minor
      return X_STATUS_SUCCESS;
    }
    case kRequestCalibrationOld:
      return ReplyCalibration(words);
    case kRequestColourSettings: {
      // Colour-camera settings (exposure, white balance). The virtual
      // camera has none to change, but the title's Kinect identity waits
      // for a colour frame taken with its own face settings, so take them:
      // the worker numbers them and calls back, as the driver does
      // (section 2).
      if (!words[kSettingsCallback]) {
        return X_STATUS_INVALID_PARAMETER;
      }
      {
        std::lock_guard<std::mutex> guard(lock_);
        settings_requests_.push_back(block);
      }
      StartWorker();
      wake_.notify_all();
      return X_STATUS_PENDING;
    }
    case kRequestGetColourSettings:
      return ReplyColourSettings(words);
    case kRequestUnknown33:
      // Its meaning is unknown and the title ignores the result.
      return X_STATUS_SUCCESS;
    case kRequestDepthTable:
      return ReplyDepthTable(words);
    case kRequestTiming:
      return ReplyTiming(words);
    default:
      XELOGW("PsCamDeviceRequest: request code {} not handled yet", request);
      return X_STATUS_NOT_IMPLEMENTED;
  }
}

// Code 36 (section 14.8): the exposure and gains in force. The title's
// identity code lets the camera find its own exposure for 2 s, switches it
// to manual and asks this to learn where it stopped, then changes exposure
// and gain itself with code 35 until the face is as bright as it wants
// (CompleteSettings). Answered at once: the title sends it with no
// callback and reads the block when the request returns.
X_STATUS KinectCamera::ReplyColourSettings(xe::be<uint32_t>* words) {
  std::lock_guard<std::mutex> guard(lock_);
  words[kSettingsFlags] =
      (uint32_t(words[kSettingsFlags]) & ~kSettingsKnownMask) |
      kSettingsKnownMask;
  for (size_t i = 0; i < exposure_.gains.size(); ++i) {
    words[kSettingsGains + i] = exposure_.gains[i];
  }
  words[kSettingsExposure] = exposure_.milliseconds;
  words[kSettingsMains] = kMainsHertz;
  return X_STATUS_SUCCESS;
}

// Code 24 (§2, §11): +8 points at a u16 table of +12 entries, raw depth
// value to millimetres. The virtual Kinect v1 delivers millimetres, so the
// table maps each value to itself.
X_STATUS KinectCamera::ReplyDepthTable(xe::be<uint32_t>* words) {
  const uint32_t table_address = words[2];
  const uint32_t entries = words[3];
  if (!table_address || entries > hid::motion::kV1DepthTableEntries) {
    return X_STATUS_INVALID_PARAMETER;
  }
  std::array<uint16_t, hid::motion::kV1DepthTableEntries> table;
  hid::motion::FillV1DepthTable(table);
  auto* out = kernel_state_->memory()->TranslateVirtual<xe::be<uint16_t>*>(
      table_address);
  for (uint32_t i = 0; i < entries; ++i) {
    out[i] = table[i];
  }
  return X_STATUS_SUCCESS;
}

// Code 5 (section 4): one frame read. The title keeps four depth and four
// colour reads queued and sends each again, unchanged, after using its
// frame. A read is finished later, on the worker, through the callback at
// +20; the request itself returns STATUS_PENDING.
X_STATUS KinectCamera::QueueFrameRead(uint32_t block, xe::be<uint32_t>* words) {
  const uint32_t stream = words[kReadStream];
  const uint32_t length = words[kReadLength];
  if (!words[kReadCallback] || !words[kReadBuffer]) {
    return X_STATUS_INVALID_PARAMETER;
  }
  if (stream != kStreamDepth && stream != kStreamColour) {
    return X_STATUS_INVALID_PARAMETER;
  }
  if (stream == kStreamDepth && length != hid::motion::kV1DepthFrameBytes) {
    return kStatusLengthMismatch;
  }
  {
    std::lock_guard<std::mutex> guard(lock_);
    if (stream == kStreamDepth) {
      depth_reads_.push_back(block);
    } else {
      if (!colour_read_logged_) {
        colour_read_logged_ = true;
        XELOGI("Kinect camera: title queued its first colour frame read");
      }
      // Colour reads are finished with each depth frame (FillColourRead);
      // they are cancelled when the camera stops.
      colour_reads_.push_back(block);
    }
  }
  StartWorker();
  wake_.notify_all();
  return X_STATUS_PENDING;
}

bool KinectCamera::WaitForIdleWorker(std::unique_lock<std::mutex>& guard) {
  return idle_.wait_for(guard, kTitleEndWait, [this]() {
    return !worker_busy_;
  });
}

void KinectCamera::StopForTitleEnd() {
  std::unique_lock<std::mutex> guard(lock_);
  title_ending_ = true;
  if (!WaitForIdleWorker(guard)) {
    XELOGW("Kinect camera: the title ends while a call to it still runs");
  }
}

void KinectCamera::ResetForNextTitle() {
  {
    std::unique_lock<std::mutex> guard(lock_);
    WaitForIdleWorker(guard);
    const size_t dropped =
        depth_reads_.size() + colour_reads_.size() + settings_requests_.size();
    if (dropped) {
      XELOGI("Kinect camera: dropped {} requests of the title that ended",
             dropped);
    }
    // Their blocks, buffers and callbacks were the old title's.
    depth_reads_.clear();
    colour_reads_.clear();
    settings_requests_.clear();
    streaming_ = false;
    used_by_title_ = false;
    gpu::SetMemexportReadbackRequired(false);
    gpu::SetResolveReadbackRequired(gpu::ReadbackResolveMode::kDisabled);
    exposure_ = ColourExposure();
    exposure_logs_ = 0;
    request_logged_ = {};
    colour_read_logged_ = false;
    worker_reset_ = true;
    title_ending_ = false;
  }
  wake_.notify_all();
}

void KinectCamera::ForgetTitle() {
  settings_number_ = 0;
  depth_frame_logged_ = false;
  colour_frame_logged_ = false;
  colour_picture_logged_ = false;
  fine_colour_logged_ = false;
  depth_failure_logged_ = false;
  stall_logged_ = false;
  cancel_logged_ = false;
  settings_logged_ = false;
  last_depth_frame_ = {};
  // Each title gets its own depth reports in the log.
  first_depth_at_ = {};
  depth_reports_ = 0;
  frames_since_report_ = 0;
  colour_frames_since_report_ = 0;
  fill_time_since_report_ = {};
}

void KinectCamera::StartWorker() {
  std::lock_guard<std::mutex> guard(lock_);
  if (worker_) {
    return;
  }
  worker_running_ = true;
  worker_ = object_ref<XHostThread>(new XHostThread(
      kernel_state_, 128 * 1024, 0,
      [this]() {
        WorkerMain();
        return 0;
      },
      kernel_state_->GetSystemProcess()));
  // It runs guest callbacks, so the debugger must be able to suspend it.
  worker_->set_can_debugger_suspend(true);
  worker_->set_name("Kinect Camera");
  worker_->Create();
  // A few milliseconds for each frame, which must not wait for a busy
  // title's threads: then the title misses frames.
  worker_->thread()->set_priority(threading::ThreadPriority::kAboveNormal);
}

void KinectCamera::WorkerMain() {
  while (true) {
    std::deque<uint32_t> cancelled;
    std::deque<uint32_t> settings;
    bool want_depth = false;
    {
      std::unique_lock<std::mutex> guard(lock_);
      worker_busy_ = false;
      idle_.notify_all();
      wake_.wait_for(guard, kWorkerPollInterval);
      if (!worker_running_) {
        return;
      }
      if (title_ending_) {
        continue;
      }
      if (worker_reset_) {
        worker_reset_ = false;
        ForgetTitle();
      }
      worker_busy_ = true;
      settings.swap(settings_requests_);
      if (!streaming_) {
        cancelled.swap(depth_reads_);
        cancelled.insert(cancelled.end(), colour_reads_.begin(),
                         colour_reads_.end());
        colour_reads_.clear();
      } else {
        want_depth = !depth_reads_.empty();
      }
    }
    auto now = Clock::now();
    if (!want_depth || last_depth_frame_ == Clock::time_point()) {
      last_depth_frame_ = now;
    } else if (!stall_logged_ && now - last_depth_frame_ > kStallWarning) {
      stall_logged_ = true;
      auto motion = MotionSystem(kernel_state_);
      std::string reason =
          motion ? motion->status().reason : std::string("no motion system");
      XELOGW(
          "Kinect camera: the title has waited {} s for a depth frame and the "
          "device sent none ({})",
          std::chrono::duration_cast<std::chrono::seconds>(kStallWarning)
              .count(),
          reason.empty() ? std::string("the device says it is running")
                         : reason);
    }
    if (!cancelled.empty() && !cancel_logged_) {
      cancel_logged_ = true;
      XELOGI(
          "Kinect camera: cancelled {} frame reads because the camera is not "
          "started",
          cancelled.size());
    }
    for (uint32_t block : cancelled) {
      CompleteRead(block, kStatusCancelled, 0);
    }
    for (uint32_t block : settings) {
      CompleteSettings(block);
    }
    if (!want_depth) {
      continue;
    }
    auto motion = MotionSystem(kernel_state_);
    if (motion) {
      // A device that draws its own picture turns it with the motor.
      motion->SetViewTilt(float(tilt_.angle()));
    }
    if (!motion || !motion->GetNewestFrame(frame_) ||
        frame_.number == delivered_frame_ || frame_.depth.empty()) {
      continue;  // no new depth yet
    }
    delivered_frame_ = frame_.number;
    last_depth_frame_ = now;
    uint32_t block;
    {
      std::lock_guard<std::mutex> guard(lock_);
      if (depth_reads_.empty()) {
        continue;
      }
      block = depth_reads_.front();
      depth_reads_.pop_front();
    }
    const auto fill_start = Clock::now();
    if (FillDepthRead(block)) {
      // A colour frame first: the title pairs the newest colour frame with
      // the next depth frame it gets.
      uint32_t colour_block = 0;
      {
        std::lock_guard<std::mutex> guard(lock_);
        if (!colour_reads_.empty()) {
          colour_block = colour_reads_.front();
          colour_reads_.pop_front();
        }
      }
      uint32_t colour_bytes = colour_block ? FillColourRead(colour_block) : 0;
      fill_time_since_report_ += Clock::now() - fill_start;
      if (colour_block) {
        ++colour_frames_since_report_;
        CompleteRead(colour_block, X_STATUS_SUCCESS, colour_bytes);
      }
      ReportDepth(now);
      ReportTilt();
      if (!depth_frame_logged_) {
        depth_frame_logged_ = true;
        XELOGI(
            "Kinect camera: first depth frame handed to the title ({}x{} from "
            "the device, {} bodies seen)",
            frame_.depth.width, frame_.depth.height, frame_.bodies.size());
      }
      CompleteRead(block, X_STATUS_SUCCESS,
                   uint32_t(hid::motion::kV1DepthFrameBytes));
    } else {
      if (!depth_failure_logged_) {
        depth_failure_logged_ = true;
        XELOGW("Kinect camera: a depth frame did not fit the title's buffer");
      }
      CompleteRead(block, kStatusLengthMismatch, 0);
    }
  }
}

// Writes the newest depth frame into a read's buffer, as the virtual
// Kinect v1 sees it, and its frame number where +40 points.
bool KinectCamera::FillDepthRead(uint32_t block) {
  auto memory = kernel_state_->memory();
  auto* words = memory->TranslateVirtual<xe::be<uint32_t>*>(block);
  const hid::motion::DepthImage* depth = &frame_.depth;
  filled_angle_ = tilt_.angle();
  if (depth->width != hid::motion::kV1DepthWidth ||
      depth->height != hid::motion::kV1DepthHeight) {
    // Another camera's picture: seen again through the v1's lens, from the
    // same place, turned as far as the virtual motor is. A real v1 looks
    // down at the floor when the title tilts it; the device does not move,
    // but its picture is taller than the v1's, so the virtual v1 can look
    // further down inside it.
    // The device's full colour picture is slow to read (on a tester's PC
    // 30 to 60 ms a frame, so the title got far fewer than 30 frames a
    // second); it is read only around the heads, where the title's identity
    // code looks for faces. Elsewhere the colour is the depth pixels' own.
    const auto pose = hid::motion::V1TiltPose(float(filled_angle_));
    const auto head_areas = hid::motion::V1HeadAreas(frame_.bodies, pose);
    // A Kinect v2's readings are made to look like a v1's on the way: the
    // noise evened out before, the edges cleared after (time_of_flight.h).
    if (frame_.depth.time_of_flight) {
      smoother_.Apply(frame_.depth);
    }
    remap_.Apply(frame_.depth, hid::motion::V1DepthLens(),
                 hid::motion::kV1DepthWidth, hid::motion::kV1DepthHeight,
                 pose.rotation, &head_areas, reprojected_);
    if (frame_.depth.time_of_flight) {
      edge_cleaner_.Apply(reprojected_);
    }
    depth = &reprojected_;
    if (frame_.depth.has_fine_colour() && !fine_colour_logged_) {
      fine_colour_logged_ = true;
      XELOGI(
          "Kinect camera: around the heads the game's colour picture now "
          "comes from the device's {}x{} colour picture",
          frame_.depth.colour_image->width, frame_.depth.colour_image->height);
    }
  }
  title_depth_ = depth;
  auto* buffer = memory->TranslateVirtual<uint8_t*>(words[kReadBuffer]);
  if (!hid::motion::EncodeV1DepthFrame(
          *depth, std::span<uint8_t>(buffer, words[kReadLength]))) {
    return false;
  }
  ++frame_number_;
  // When the device took it, not now: how long the picture above took to make
  // differs from frame to frame, and the title works speeds out from this.
  frame_capture_ms_ = CaptureMilliseconds(frame_.captured_at);
  if (uint32_t info = words[kReadInfo]) {
    WriteFrameInfo(memory, info, frame_number_, frame_capture_ms_);
  }
  return true;
}

// Writes a colour frame into a read's buffer and returns its length. When
// the picture the title last got has colour (the device saw it), it is that
// picture's colour as the v1's raw Bayer frame: the title's identity code
// looks for the player's face in it (docs/kinect-pscam.md section 14.5).
// Otherwise it is plain grey (0x80, a middle grey). Either way it carries
// the frame number of the depth frame and, in the byte at +44, the number
// of the colour settings in force (CompleteSettings), so the identity code
// finds a frame taken with its own settings.
uint32_t KinectCamera::FillColourRead(uint32_t block) {
  auto memory = kernel_state_->memory();
  auto* words = memory->TranslateVirtual<xe::be<uint32_t>*>(block);
  const uint32_t length = words[kReadLength];
  std::span<uint8_t> buffer(
      memory->TranslateVirtual<uint8_t*>(words[kReadBuffer]), length);
  const bool coloured =
      title_depth_ && hid::motion::EncodeV1ColourFrame(*title_depth_, buffer);
  if (!coloured) {
    std::memset(buffer.data(), hid::motion::kV1ColourGrey, buffer.size());
  }
  // As bright as the exposure and gain the title set (section 14.8): its
  // identity code only takes a face sample once the face is as bright as
  // it asked for.
  float brightness;
  {
    std::lock_guard<std::mutex> guard(lock_);
    brightness = exposure_.brightness();
  }
  hid::motion::ScaleV1ColourFrame(buffer, brightness);
  if (coloured && !colour_picture_logged_) {
    colour_picture_logged_ = true;
    XELOGI("Kinect camera: colour frames now show the device's picture");
  }
  if (uint32_t info = words[kReadInfo]) {
    WriteFrameInfo(memory, info, frame_number_, frame_capture_ms_);
  }
  memory->TranslateVirtual<uint8_t*>(block)[kColourSettingsByte] =
      settings_number_;
  if (!colour_frame_logged_) {
    colour_frame_logged_ = true;
    XELOGI(
        "Kinect camera: first colour frame handed to the title ({} bytes, "
        "{}, settings {})",
        length, coloured ? "the device's picture" : "grey", settings_number_);
  }
  return length;
}

void KinectCamera::ReportDepth(Clock::time_point now) {
  if (depth_reports_ >= kDepthReports || !title_depth_) {
    return;
  }
  if (first_depth_at_ == Clock::time_point()) {
    first_depth_at_ = now;
    reported_device_frame_ = frame_.number;
  }
  ++frames_since_report_;
  if (now - first_depth_at_ < kDepthReportInterval * (depth_reports_ + 1)) {
    return;
  }
  ++depth_reports_;
  auto summary = hid::motion::SummarizeDepth(*title_depth_);
  XELOGI(
      "Kinect camera: depth report {}/{}: {} frames in the last {} s (the "
      "device made {}; {} with a colour frame; {:.1f} ms each to turn into "
      "the game's pictures); the "
      "game's picture has a reading in {}% of pixels, nearest {} mm, middle "
      "{} mm, {} pixels nearer than 3 m",
      depth_reports_, kDepthReports, frames_since_report_,
      std::chrono::duration_cast<std::chrono::seconds>(kDepthReportInterval)
          .count(),
      frame_.number - reported_device_frame_, colour_frames_since_report_,
      std::chrono::duration<double, std::milli>(fill_time_since_report_)
              .count() /
          frames_since_report_,
      int(summary.with_reading * 100.0f + 0.5f), summary.nearest_mm,
      summary.middle_mm, summary.nearer_than_3m);
  frames_since_report_ = 0;
  colour_frames_since_report_ = 0;
  fill_time_since_report_ = {};
  reported_device_frame_ = frame_.number;
  ReportHead();
  SaveDepthPicture(*title_depth_, fmt::format("{:02}_game", depth_reports_));
  if (title_depth_ != &frame_.depth) {
    SaveDepthPicture(frame_.depth,
                     fmt::format("{:02}_device", depth_reports_));
  }
}

// Logs the colour around the first tracked player's head in the picture the
// title got, as numbers only: the title's face finder looks there, and a
// tester can send these without sending a picture of themselves.
void KinectCamera::ReportHead() {
  const hid::motion::Body* body = nullptr;
  for (const auto& candidate : frame_.bodies) {
    if (candidate.joint_states[size_t(hid::motion::Joint::kHead)] !=
        hid::motion::JointState::kNotTracked) {
      body = &candidate;
      break;
    }
  }
  if (!body) {
    XELOGI("Kinect camera: head report {}/{}: the device sees no head",
           depth_reports_, kDepthReports);
    return;
  }
  // Skeleton space (+x the player's right, +y up) to lens space (+x the
  // image's right, +y down), then turned as the virtual motor is when the
  // title's picture was reprojected.
  const auto& joint = body->joints[size_t(hid::motion::Joint::kHead)];
  std::array<float, 3> head = {-joint[0], -joint[1], joint[2]};
  if (title_depth_ != &frame_.depth) {
    const auto& r = hid::motion::V1TiltPose(float(filled_angle_)).rotation;
    head = {r[0] * head[0] + r[1] * head[1] + r[2] * head[2],
            r[3] * head[0] + r[4] * head[1] + r[5] * head[2],
            r[6] * head[0] + r[7] * head[1] + r[8] * head[2]};
  }
  auto summary = hid::motion::SummarizeHead(*title_depth_, head);
  if (!summary.in_picture) {
    XELOGI(
        "Kinect camera: head report {}/{}: the head ({:.2f} m away) is "
        "outside the game's picture",
        depth_reports_, kDepthReports, joint[2]);
    return;
  }
  if (summary.with_colour == 0.0f) {
    XELOGI(
        "Kinect camera: head report {}/{}: head at pixel {},{}, {:.2f} m "
        "away, {}x{} pixels around it; no colour there",
        depth_reports_, kDepthReports, summary.x, summary.y, joint[2],
        summary.size, summary.size);
    return;
  }
  XELOGI(
      "Kinect camera: head report {}/{}: head at pixel {},{}, {:.2f} m "
      "away, {}x{} pixels around it; colour in {}% of them, brightness "
      "{:.0f}, contrast {:.1f}, sharpness {:.1f}, saturation {:.1f} "
      "(0-255)",
      depth_reports_, kDepthReports, summary.x, summary.y, joint[2],
      summary.size, summary.size, int(summary.with_colour * 100.0f + 0.5f),
      summary.brightness, summary.contrast, summary.sharpness,
      summary.saturation);
}

void KinectCamera::ReportTilt() {
  if (!title_depth_ || filled_angle_ == shown_angle_) {
    ++frames_at_angle_;
    return;
  }
  auto summary = hid::motion::SummarizeDepth(*title_depth_);
  XELOGI(
      "Kinect camera: the motor moved from {} to {} degrees after {} frames; "
      "the game's picture now has a reading in {}% of pixels, middle {} mm",
      shown_angle_, filled_angle_, frames_at_angle_,
      int(summary.with_reading * 100.0f + 0.5f), summary.middle_mm);
  SaveDepthPicture(*title_depth_,
                   fmt::format("tilt_{}_game", filled_angle_));
  shown_angle_ = filled_angle_;
  frames_at_angle_ = 1;
}

void KinectCamera::SaveDepthPicture(const hid::motion::DepthImage& depth,
                                    const std::string& name) {
  if (!cvars::motion_save_depth_pictures) {
    return;
  }
  std::vector<uint8_t> bitmap = hid::motion::DepthToBitmap(depth);
  if (bitmap.empty()) {
    return;
  }
  std::filesystem::path folder =
      kernel_state_->emulator()->storage_root() / "kinect_depth";
  std::error_code error;
  std::filesystem::create_directories(folder, error);
  if (!saving_logged_) {
    saving_logged_ = true;
    XELOGI("Kinect camera: saving depth pictures in {}",
           xe::path_to_utf8(folder));
  }
  auto save = [](const std::filesystem::path& path,
                 const std::vector<uint8_t>& bytes) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    file.write(reinterpret_cast<const char*>(bytes.data()),
               std::streamsize(bytes.size()));
    if (!file) {
      XELOGW("Kinect camera: could not save {}", xe::path_to_utf8(path));
    }
  };
  save(folder / (name + ".bmp"), bitmap);
  // The colour the title's colour frames are made from, beside it.
  std::vector<uint8_t> colour = hid::motion::ColourToBitmap(depth);
  if (!colour.empty()) {
    save(folder / (name + "_colour.bmp"), colour);
  }
}

// Finishes a read the way the title expects (section 0): callback(block,
// status, bytes transferred), on this worker.
void KinectCamera::CompleteRead(uint32_t block, X_STATUS status,
                                uint32_t bytes) {
  auto* words =
      kernel_state_->memory()->TranslateVirtual<xe::be<uint32_t>*>(block);
  const uint32_t callback = words[kReadCallback];
  uint64_t args[] = {block, status, bytes};
  kernel_state_->processor()->Execute(worker_->thread_state(), callback, args,
                                      xe::countof(args));
}

// Finishes a colour-settings request (code 35): gives the settings the next
// number and calls back with success, on this worker. The title keeps the
// numbers in a byte, so they count 0 to 255 and round again. Its callback
// may send the next request straight away; that one waits for the next
// turn of the worker.
void KinectCamera::CompleteSettings(uint32_t block) {
  auto* words =
      kernel_state_->memory()->TranslateVirtual<xe::be<uint32_t>*>(block);
  settings_number_ = uint8_t(settings_number_ + 1);
  words[kSettingsNumber] = settings_number_;
  // The exposure and gains these settings ask for. With automatic exposure
  // on, the camera keeps its own (the device's picture as it comes), so
  // code 36 reports the defaults; otherwise each value the flags mark as
  // set replaces the one in force, as a camera keeps a register.
  {
    std::lock_guard<std::mutex> guard(lock_);
    const ColourExposure before = exposure_;
    const uint32_t flags = words[kSettingsFlags];
    if (words[kSettingsAutoExposure]) {
      exposure_ = ColourExposure();
    } else {
      if ((flags & kSettingsExposureFlag) && words[kSettingsExposure]) {
        exposure_.milliseconds = words[kSettingsExposure];
      }
      for (size_t i = 0; i < exposure_.gains.size(); ++i) {
        if ((flags & (kSettingsExposureFlag << (i + 1))) &&
            words[kSettingsGains + i]) {
          exposure_.gains[i] = words[kSettingsGains + i];
        }
      }
    }
    if ((exposure_.milliseconds != before.milliseconds ||
         exposure_.gains != before.gains) &&
        exposure_logs_ < kExposureLogs) {
      ++exposure_logs_;
      XELOGI(
          "Kinect camera: the title set exposure {:.1f} ms, gain {:.2f}; the "
          "colour picture is now {:.2f} times as bright as the device's",
          exposure_.milliseconds / 65536.0, exposure_.gains[1] / 65536.0,
          exposure_.brightness());
    }
  }
  if (!settings_logged_) {
    settings_logged_ = true;
    XELOGI("Kinect camera: took the title's first colour settings");
  }
  const uint32_t callback = words[kSettingsCallback];
  uint64_t args[] = {block, X_STATUS_SUCCESS, 0};
  kernel_state_->processor()->Execute(worker_->thread_state(), callback, args,
                                      xe::countof(args));
}

// Code 11 (section 12): the depth-to-colour registration, used only to
// line the colour picture up with depth (the player's video), never by the
// skeleton tracker. The reply runs to +4215 and the title does not clear
// it, so every byte is written. All zero means "colour pixel = twice the
// depth pixel, no parallax", which has no divisions and no NaN; a failure
// instead would stop the title's start sequence (section 12).
X_STATUS KinectCamera::ReplyCalibration(xe::be<uint32_t>* words) {
  constexpr size_t kReplyEnd = 4216;  // bytes, from the block's start
  auto* bytes = reinterpret_cast<uint8_t*>(words);
  std::memset(bytes + 4, 0, kReplyEnd - 4);
  return X_STATUS_SUCCESS;
}

// Code 25 (§2, §5): 14 timing words at +4..+56, in microseconds. +4 and +24
// look like the depth and colour frame periods. +36 left 0 makes the title
// skip its frame-timing lock (code 15), which a virtual camera has no clock
// to lock to.
X_STATUS KinectCamera::ReplyTiming(xe::be<uint32_t>* words) {
  constexpr uint32_t kFramePeriodMicroseconds = 33333;  // 30 frames a second
  for (uint32_t i = 1; i <= 14; ++i) {
    words[i] = 0;
  }
  words[1] = kFramePeriodMicroseconds;  // +4
  words[6] = kFramePeriodMicroseconds;  // +24
  return X_STATUS_SUCCESS;
}

}  // namespace kernel
}  // namespace xe
