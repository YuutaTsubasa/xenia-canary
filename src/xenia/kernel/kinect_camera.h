/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2026 Xenia Canary. All rights reserved.                          *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_KERNEL_KINECT_CAMERA_H_
#define XENIA_KERNEL_KINECT_CAMERA_H_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>

#include "xenia/base/byte_order.h"
#include "xenia/hid/motion/depth_reprojection.h"
#include "xenia/hid/motion/motion_types.h"
#include "xenia/hid/motion/time_of_flight.h"
#include "xenia/hid/motion/virtual_tilt.h"
#include "xenia/kernel/xobject.h"
#include "xenia/xbox.h"

namespace xe {
namespace kernel {

class KernelState;
class XHostThread;

// The Kinect camera driver behind PsCamDeviceRequest: what a title's NUI
// library talks to for depth and colour frames. Its frames come from the
// host's motion-capture system (hid/motion) through the virtual Kinect v1.
//
// Owned by KernelState, so that anything it runs in the background stops
// before the kernel goes away. Everything follows our own tracing of how a
// title calls the driver, in docs/kinect-pscam.md (section numbers in the
// code refer to it).
class KinectCamera {
 public:
  explicit KinectCamera(KernelState* kernel_state);
  ~KinectCamera();

  // One PsCamDeviceRequest: `block` is the guest address of the request
  // block, whose first word is the request code. Returns an NTSTATUS.
  X_STATUS Request(uint32_t block);

  // Whether the player chose a motion-capture device (motion_device is not
  // none). Without one, the XAM Kinect functions keep Xenia's earlier
  // behaviour (driven by the console settings' Kinect flag).
  bool DeviceChosen();
  // Whether a camera is there for the title. Opens the host device the
  // first time it is asked.
  bool CameraPresent();
  // Whether the running title has started the camera at least once.
  bool UsedByTitle() const { return used_by_title_; }

  // The Kinect's tilt motor and accelerometer, as XAM's tilt functions see
  // them. Virtual for now: no backend drives a real motor yet.
  hid::motion::VirtualTilt& tilt() { return tilt_; }

  // Around the end of a title, when another one starts in the same process
  // (from the dashboard, or back to it). The first stops calling the title
  // back and waits for a call that is running; the second, once the title's
  // threads are gone and before its memory is freed, drops what it had
  // queued and starts over for the next title.
  void StopForTitleEnd();
  void ResetForNextTitle();

 private:
  X_STATUS HandleRequest(uint32_t block, uint32_t request,
                         xe::be<uint32_t>* words);
  X_STATUS ReplyDepthTable(xe::be<uint32_t>* words);
  X_STATUS ReplyTiming(xe::be<uint32_t>* words);
  X_STATUS ReplyCalibration(xe::be<uint32_t>* words);
  X_STATUS ReplyColourSettings(xe::be<uint32_t>* words);
  X_STATUS QueueFrameRead(uint32_t block, xe::be<uint32_t>* words);

  // The worker: completes queued frame reads with the newest frames, and
  // cancels them all once the camera stops. Guest callbacks run on it.
  void StartWorker();
  void WorkerMain();
  // Called with lock_ held; false when the worker did not finish in time.
  bool WaitForIdleWorker(std::unique_lock<std::mutex>& guard);
  // On the worker: forgets what it kept and counted for the last title.
  void ForgetTitle();
  bool FillDepthRead(uint32_t block);
  uint32_t FillColourRead(uint32_t block);
  // Every 10 s for the first two minutes of depth: a log line on what the
  // title was given, and with motion_save_depth_pictures the pictures.
  void ReportDepth(std::chrono::steady_clock::time_point now);
  // When the virtual motor's angle changed since the last frame: a log
  // line on how many frames the title got at the old angle, and with
  // motion_save_depth_pictures the first picture at the new one.
  void ReportHead();
  void ReportTilt();
  // With motion_save_depth_pictures: `depth` as <name>.bmp in the
  // kinect_depth folder.
  void SaveDepthPicture(const hid::motion::DepthImage& depth,
                        const std::string& name);
  void CompleteRead(uint32_t block, X_STATUS status, uint32_t bytes);
  void CompleteSettings(uint32_t block);

  KernelState* kernel_state_;
  hid::motion::VirtualTilt tilt_;
  std::mutex lock_;
  std::condition_variable wake_;
  // Under lock_: whether the worker must leave guest memory and code alone,
  // whether it is using them now, and whether it must forget the last title.
  std::condition_variable idle_;
  bool title_ending_ = false;
  bool worker_busy_ = false;
  bool worker_reset_ = false;
  bool streaming_ = false;  // between a start (27) and a stop (2)
  // Frame reads (code 5) waiting for a frame: request block addresses.
  std::deque<uint32_t> depth_reads_;
  std::deque<uint32_t> colour_reads_;
  // Colour-settings requests (code 35) waiting for the worker to call back.
  std::deque<uint32_t> settings_requests_;

  object_ref<XHostThread> worker_;
  std::atomic<bool> worker_running_ = false;
  std::atomic<bool> used_by_title_ = false;

  // Worker-only: the newest device frame and the frame counter the title
  // sees.
  hid::motion::SensorFrame frame_;
  uint64_t delivered_frame_ = 0;
  uint32_t frame_number_ = 0;
  // When the last depth frame was taken (milliseconds, steady clock); colour
  // frames carry the same time.
  uint64_t frame_capture_ms_ = 0;
  // Worker-only: the number given to the newest colour settings (code 35).
  uint8_t settings_number_ = 0;
  // The exposure and gains the newest colour settings put in force, both
  // 16.16 as in the settings: exposure in milliseconds, gains 6, 7 and 8
  // where 0x10000 is 1.0. The defaults are what the virtual camera reports
  // after automatic exposure: one frame time and every gain 1.0, so the
  // device's own picture is the picture at these settings. Under lock_:
  // code 36 reads them on the title's thread.
  struct ColourExposure {
    uint32_t milliseconds = 0x00215555;  // 33.333 ms
    std::array<uint32_t, 3> gains = {0x10000, 0x10000, 0x10000};
    // How bright the picture is against the device's own: in proportion to
    // exposure times gain 7, the master gain, as the title expects. Gains 6
    // and 8 only add white balance to it.
    float brightness() const {
      float value = float(milliseconds) / float(ColourExposure().milliseconds) *
                    float(gains[1]) / 65536.0f;
      return value < 1.0f / 64 ? 1.0f / 64 : value > 64.0f ? 64.0f : value;
    }
  };
  ColourExposure exposure_;
  uint32_t exposure_logs_ = 0;

  // For the log, so a tester's xenia.log shows how far a title got with the
  // camera: each request code is logged the first time it comes (under
  // lock_), and the worker logs its first frame and a stall once.
  std::array<bool, 64> request_logged_ = {};
  bool colour_read_logged_ = false;
  bool depth_frame_logged_ = false;
  bool colour_frame_logged_ = false;
  bool colour_picture_logged_ = false;
  bool fine_colour_logged_ = false;
  bool depth_failure_logged_ = false;
  bool stall_logged_ = false;
  bool cancel_logged_ = false;
  bool settings_logged_ = false;
  std::chrono::steady_clock::time_point last_depth_frame_ = {};

  // Worker-only, for ReportDepth: the picture the title got last (the
  // device's own or reprojected_), when depth started and how many frames
  // went since the last report.
  hid::motion::DepthImage reprojected_;
  hid::motion::DepthRemap remap_;
  hid::motion::DepthSmoother smoother_;
  hid::motion::DepthEdgeCleaner edge_cleaner_;
  const hid::motion::DepthImage* title_depth_ = nullptr;
  std::chrono::steady_clock::time_point first_depth_at_ = {};
  uint32_t depth_reports_ = 0;
  uint32_t frames_since_report_ = 0;
  // Of those, how many came with a colour frame.
  uint32_t colour_frames_since_report_ = 0;
  // What making those frames took, and the device's frame number back then.
  std::chrono::steady_clock::duration fill_time_since_report_ = {};
  uint64_t reported_device_frame_ = 0;
  // Worker-only, for ReportTilt: the motor angle the last picture was made
  // at, the one before it, and how many frames went at that one.
  int32_t filled_angle_ = 0;
  int32_t shown_angle_ = 0;
  uint32_t frames_at_angle_ = 0;
  bool saving_logged_ = false;
};

}  // namespace kernel
}  // namespace xe

#endif  // XENIA_KERNEL_KINECT_CAMERA_H_
