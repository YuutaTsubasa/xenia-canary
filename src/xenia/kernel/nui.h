/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2020 Ben Vanik. All rights reserved.                             *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#ifndef XENIA_KERNEL_NUI_H_
#define XENIA_KERNEL_NUI_H_

#include <array>
#include <atomic>
#include <cstdint>
#include "xenia/base/byte_order.h"

namespace xe {
namespace kernel {

class NUIController {
  /* NUI Notes:
     - init_flags_:
       - set by 0x2B003
       - set to 0 by title shutdown, alongside version_id
       - known values:
          - 0x40000000
          - 0x200
     - nui_versions_:
       - set by 0x2B003 (XAM and XTL versions)
       - set to 0 by title shutdown, alongside init_flags_
       - must be XAM vesion 5
  */
 public:
  NUIController();
  ~NUIController() = default;

  bool NuiInitialized();
  uint32_t GetNUIDataPtr();
  char GetUnknown2();
  void SetTiltCallback(uint32_t callback);
  uint32_t GetEngagedTrackingId();
  void SetEngagedTrackingId(uint32_t tracking_id);
  uint32_t GetInitFlags();
  void SetInitFlags(uint32_t flags);
  uint64_t GetNUIVersion(uint32_t index);
  void SetNUIVersion(uint64_t version, uint32_t index);
  uint64_t GetSessionId();
  void SetSessionId(uint64_t id);
  uint32_t NuiHudCheck(uint64_t tracking_id);

  // Kinect identity (docs/kinect-pscam.md section 14): a title's NUI library
  // keeps 8 identity entries, one per face it has learned, and asks XAM
  // which signed-in player each belongs to (XamUserNuiGetUserIndex). An
  // entry belongs to no one until the title reports that it learned a face
  // into it (XAM message 0x2C003).
  static constexpr uint32_t kIdentityEntries = 8;
  // The user index the entry belongs to, or -1 for no one.
  int32_t GetEntryUser(uint32_t entry);
  void SetEntryUser(uint32_t entry, int32_t user);

  // For log lines about a call a title may make every frame: whether this is
  // one of the first `limit` calls since the title started. `calls` belongs
  // to the log line. Several titles can run one after another in a process,
  // so a count for the whole process would leave the later ones out.
  bool FirstCalls(std::atomic<uint64_t>& calls, uint32_t limit);
  void OnTitleEnded() { ++titles_ended_; }

 private:
  std::atomic<uint32_t> titles_ended_ = 0;
  uint32_t nui_data_ptr = 0x1;  // Meant to be a ptr to a larger structure
  char nui_unknown_2 = 0x1;     // exists at 0x50 within nui data structure
  uint32_t engaged_tracking_id =
      0x0;  // exists at 0x118 within nui data structure
  uint64_t session_id = 0x0;
  uint32_t tilt_callback_ = 0x0;
  uint32_t init_flags_ = 0x0;
  uint64_t nui_versions_[2] = {};
  std::array<std::atomic<int32_t>, kIdentityEntries> entry_users_ = {
      -1, -1, -1, -1, -1, -1, -1, -1};
};

enum X_TILT_STATUS_FLAGS : uint32_t {
  // 0x1 and 0x2 moving: a title's NUI library resets its skeleton tracker
  // while either is set (docs/kinect-pscam.md section 13).
  TILT_STATUS_UNK1 = 0x1,
  TILT_STATUS_UNK2 = 0x2,
  TILT_STATUS_STALLED = 0x4,
  TILT_STATUS_ERROR = 0x8,
  // Makes the library aim the camera again (section 13).
  TILT_STATUS_REAIM = 0x10,
};

// Layout from 0x20 on as a title reads it (docs/kinect-pscam.md section 13).
struct X_NUI_TILT_STATUS {
  be<uint32_t> buffer_size;
  be<uint32_t> signature;      // 'XtSs'
  be<uint32_t> unknown_08[6];  // never read
  // Gravity from the accelerometer (x, y, z); only the direction is used.
  // The library reads the tilt angle as atan2(z, y).
  be<int32_t> gravity_long_avg[3];
  be<X_TILT_STATUS_FLAGS> flags;
  // The floor last remembered (XamNuiCameraRememberFloor): plane nx, ny, nz,
  // d. d != 0 means one is remembered.
  be<float> floor_plane[4];
  // Bit 0: tilting is locked.
  be<uint32_t> lock_flags;
  // Gravity when the floor was remembered.
  be<int32_t> floor_gravity[3];
};
static_assert_size(X_NUI_TILT_STATUS, 0x50);

}  // namespace kernel
}  // namespace xe

#endif  // XENIA_KERNEL_NUI_H_
