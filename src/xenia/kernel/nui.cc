/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2020 Ben Vanik. All rights reserved.                             *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/kernel/nui.h"
#include "xenia/base/assert.h"
#include "xenia/kernel/kernel_state.h"
#include "xenia/kernel/kinect_camera.h"
#include "xenia/xbox.h"

namespace xe {
namespace kernel {
NUIController::NUIController() {};
bool NUIController::NuiInitialized() {
  // With a motion-capture device chosen, the Kinect is ready when that
  // device runs.
  auto camera = KernelState::shared()->kinect_camera();
  if (camera->DeviceChosen()) {
    return camera->CameraPresent();
  }
  // TODO(boma): Proper device readiness.
  return (KernelState::shared()->xconfig()->ReadSetting<uint32_t>(
              X_CONFIG_CATEGORY::XCONFIG_USER_CATEGORY,
              XCONFIG_USER_RETAIL_FLAGS) &
          X_RETAIL_FLAGS::KinectInitialized) != 0;
}
uint32_t NUIController::GetNUIDataPtr() { return nui_data_ptr; }
char NUIController::GetUnknown2() { return nui_unknown_2; }
void NUIController::SetTiltCallback(uint32_t callback) {
  tilt_callback_ = callback;
}
void NUIController::SetEngagedTrackingId(uint32_t tracking_id) {
  engaged_tracking_id = tracking_id;
}
uint32_t NUIController::GetEngagedTrackingId() { return engaged_tracking_id; }
uint32_t NUIController::GetInitFlags() { return init_flags_; }
void NUIController::SetInitFlags(uint32_t flags) { init_flags_ = flags; }
uint64_t NUIController::GetNUIVersion(uint32_t index) {
  if (index > 1) {
    // You set index out of bounds
    assert_always();
    return 0;
  }
  return nui_versions_[index];
}
void NUIController::SetNUIVersion(uint64_t version, uint32_t index) {
  nui_versions_[index] = version;
}
uint64_t NUIController::GetSessionId() { return session_id; }
void NUIController::SetSessionId(uint64_t id) { session_id = id; }

uint32_t NUIController::NuiHudCheck(uint64_t tracking_id) {
  if (!GetNUIDataPtr() || !GetUnknown2() || !NuiInitialized()) {
    return X_ERROR_ACCESS_DENIED;
  }
  if (tracking_id) {
    SetEngagedTrackingId(tracking_id);
  };
  return X_ERROR_SUCCESS;
};
int32_t NUIController::GetEntryUser(uint32_t entry) {
  return entry < kIdentityEntries ? entry_users_[entry].load() : -1;
}
void NUIController::SetEntryUser(uint32_t entry, int32_t user) {
  if (entry < kIdentityEntries) {
    entry_users_[entry] = user;
  }
}
bool NUIController::FirstCalls(std::atomic<uint64_t>& calls, uint32_t limit) {
  // The title's number in the high half, its calls so far in the low half.
  const uint64_t title = uint64_t(titles_ended_.load()) << 32;
  uint64_t seen = calls.load();
  uint64_t next;
  do {
    next = (seen >> 32 << 32) == title ? seen + 1 : title + 1;
    if (uint32_t(next) > limit) {
      return false;
    }
  } while (!calls.compare_exchange_weak(seen, next));
  return true;
}

}  // namespace kernel
}  // namespace xe
