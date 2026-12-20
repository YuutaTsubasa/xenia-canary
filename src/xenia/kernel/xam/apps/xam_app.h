/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2020 Ben Vanik. All rights reserved.                             *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_KERNEL_XAM_APPS_XAM_APP_H_
#define XENIA_KERNEL_XAM_APPS_XAM_APP_H_

#include <atomic>
#include <mutex>

#include "xenia/kernel/kernel_state.h"
#include "xenia/kernel/xam/app_manager.h"

namespace xe {
namespace kernel {
namespace xam {
namespace apps {

struct X_NUI_TITLE_INITIALIZE_DATA {
  xe::be<uint64_t> xam_version;
  xe::be<uint64_t> xtl_version;
  xe::be<uint32_t> flags;
  // 0x04 padding
};
static_assert_size(X_NUI_TITLE_INITIALIZE_DATA, 0x18);

class XamApp : public App {
 public:
  explicit XamApp(KernelState* kernel_state);

  X_HRESULT ExecuteDispatchMessage(uint32_t message, uint32_t buffer_ptr,
                                   uint32_t buffer_length,
                                   uint32_t* extended_error) override;

  void OnTitleEnded() override;

 private:
  // Kinect identity (docs/kinect-pscam.md section 14): tells the title's
  // identity callback that the skeleton in this 0x2B002 frame is a
  // signed-in player.
  void AnnounceIdentity(const uint8_t* frame);
  // Takes the title's result of learning a face (0x2C003): gives the entry
  // to the signed-in player and tells the title (0x2C00F).
  void TakeEnrollResult(const uint8_t* result);
  // After the title fails to learn the face of the announced skeleton,
  // announces it again a little later, a few times at most.
  void RetryAnnounce(uint32_t tracking_id);
  // Logs whether the title's skeleton tracker sees anyone in 0x2B002 frames.
  void ReportTracking(const uint8_t* frame);

  // The callback the title registered with 0x2C009, the guest block handed
  // to it, and the tracking id of the skeleton last announced.
  std::atomic<uint32_t> identity_callback_ = 0;
  uint32_t identity_block_ = 0;
  // Guards the announce state below: 0x2B002 frames and the title's result
  // (0x2C003) come from different threads.
  std::mutex identity_mutex_;
  uint32_t identified_tracking_id_ = 0;
  // The skeleton whose own identify job was last cancelled (0x2C00E).
  uint32_t cancelled_tracking_id_ = 0;
  // Frames the announced skeleton has been missing, and the skeleton waiting
  // to be announced with the frames it has been tracked in a row.
  uint32_t missing_frames_ = 0;
  uint32_t steady_tracking_id_ = 0;
  uint32_t steady_frames_ = 0;
  // After the title fails to learn a face, frames to wait before announcing
  // that skeleton again, and how many times the last failed one has failed.
  uint32_t announce_wait_frames_ = 0;
  uint32_t failed_tracking_id_ = 0;
  uint32_t failures_ = 0;

  // ReportTracking's counts.
  std::mutex tracking_mutex_;
  bool tracking_seen_ = false;
  uint32_t tracking_frames_total_ = 0;
  uint32_t tracking_frames_ = 0;
  uint32_t tracking_frames_with_someone_ = 0;
  uint32_t tracking_reports_ = 0;
  // Frames since the last report with a hand above the head, those where the
  // title's tracker saw that hand rather than guessed it, and the highest.
  uint32_t hand_up_frames_ = 0;
  uint32_t hand_up_seen_frames_ = 0;
  float hand_up_metres_ = -10.0f;
};

}  // namespace apps
}  // namespace xam
}  // namespace kernel
}  // namespace xe

#endif  // XENIA_KERNEL_XAM_APPS_XAM_APP_H_
