/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2021 Ben Vanik. All rights reserved.                             *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 */

#include "xenia/kernel/xam/apps/xam_app.h"

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "xenia/base/logging.h"
#include "xenia/base/string_util.h"
#include "xenia/base/cvar.h"
#include "xenia/cpu/processor.h"
#include "xenia/kernel/kernel_state.h"
#include "xenia/kernel/nui.h"
#include "xenia/kernel/xam/xam_content_device.h"
#include "xenia/kernel/xam/xam_module.h"
#include "xenia/kernel/xam/xam_uri.h"
#include "xenia/kernel/xenumerator.h"
#include "xenia/vfs/devices/xcontent_container_device.h"
#include "xenia/kernel/xthread.h"

#include <map>
#include <mutex>

/* Notes:
   - Messages ids that start with 0x00021xxx are UI calls
   - Messages ids that start with 0x00023xxx are used for the user profile
   - Messages ids that start with 0x0002Bxxx are used by the Kinect device
   usually for camera related functions
   - Messages ids that start with 0x0002Cxxx are used by the XamNuiIdentity
   functions
*/

DECLARE_bool(motion_sign_in_first_user);

namespace xe {
namespace kernel {
namespace xam {
namespace apps {

XamApp::XamApp(KernelState* kernel_state) : App(kernel_state, 0xFE) {}

X_HRESULT XamApp::ExecuteDispatchMessage(uint32_t message, uint32_t buffer_ptr,
                                         uint32_t buffer_length,
                                         uint32_t* extended_error) {
  // NOTE: buffer_length may be zero or valid.
  auto buffer = memory_->TranslateVirtual(buffer_ptr);
  switch (message) {
    case 0x0002000E: {
      X_ENUMERATE_PARAM* data_ptr =
          reinterpret_cast<X_ENUMERATE_PARAM*>(buffer);

      XELOGD(
          "XEnumerateCrossTitle({:04X}, {:04X}, {:04X}, {:04X}, {}, {}, "
          "{:04X})",
          data_ptr->user_index.get(), data_ptr->flags.get(),
          data_ptr->private_enum_structure_ptr.get(),
          data_ptr->buffer_ptr.get(), data_ptr->buffer_size.get(),
          data_ptr->items_requested.get(), data_ptr->items_returned_ptr.get());

      if (!data_ptr->buffer_ptr || !data_ptr->private_enum_structure_ptr) {
        return X_E_INVALIDARG;
      }

      auto enum_struct =
          memory_->TranslateVirtual<X_KENUMERATOR_CONTENT_AGGREGATE*>(
              data_ptr->private_enum_structure_ptr);

      auto e = kernel_state_->object_table()->LookupObject<XEnumerator>(
          enum_struct->handle);

      if (!e) {
        return X_E_INVALIDARG;
      }

      assert_true(enum_struct->magic == kXObjSignature);

      XCONTENT_DATA_INTERNAL* content_data_ptr =
          memory_->TranslateVirtual<XCONTENT_DATA_INTERNAL*>(
              data_ptr->buffer_ptr);

      std::memset(content_data_ptr, 0, data_ptr->buffer_size);

      uint32_t item_count = 0;
      X_RESULT result =
          e->WriteItems(reinterpret_cast<uint8_t*>(content_data_ptr),
                        data_ptr->buffer_size, &item_count);

      result = X_HRESULT_FROM_WIN32(result);

      xe::be<uint32_t>* items_returned_ptr =
          memory_->TranslateVirtual<xe::be<uint32_t>*>(
              data_ptr->items_returned_ptr);

      *items_returned_ptr = item_count;

      return result;
    }
    case 0x00020021: {
      struct XContentQueryVolumeDeviceType {
        char root_name[64];
        xe::be<uint32_t> is_title_process;
        xe::be<DeviceType> device_type_ptr;
        xe::be<uint32_t> overlapped_ptr;
      }* data = reinterpret_cast<XContentQueryVolumeDeviceType*>(buffer);
      assert_true(buffer_length == sizeof(XContentQueryVolumeDeviceType));

      std::string target;
      if (!kernel_state_->file_system()->FindSymbolicLink(
              std::string(data->root_name) + ':', target)) {
        return X_E_INVALIDARG;
      }

      // Only apply this check to XContent packages
      if (!target.starts_with("\\Device\\Package_")) {
        return X_E_INVALIDARG;
      }

      xe::be<DeviceType>* device_type_ptr =
          memory_->TranslateVirtual<xe::be<DeviceType>*>(
              static_cast<uint32_t>(data->device_type_ptr.get()));

      switch (kernel_state_->deployment_type_) {
        case XDeploymentType::kDownload:
        case XDeploymentType::kInstalledToHDD: {
          *device_type_ptr = DeviceType::HDD;
        } break;
        case XDeploymentType::kOpticalDisc: {
          *device_type_ptr = DeviceType::ODD;
        } break;
        default: {
          *device_type_ptr = DeviceType::Invalid;
        } break;
      }

      XELOGD("XContentQueryVolumeDeviceType('{}', {:08X}, {:08X}, {:08X})",
             data->root_name,
             static_cast<uint32_t>(data->is_title_process.get()),
             static_cast<uint32_t>(data->device_type_ptr.get()),
             static_cast<uint32_t>(data->overlapped_ptr.get()));

      return X_E_SUCCESS;
    }
    case 0x00021012: {
      uint32_t enabled = xe::load_and_swap<uint32_t>(buffer);
      XELOGD("XEnableGuestSignin: {}", enabled ? "true" : "false");
      return X_E_SUCCESS;
    }
    case 0x00022005: {
      struct XTITLE_GET_DEPLOYMENT_TYPE {
        xe::be<uint32_t> deployment_type_ptr;
        xe::be<uint32_t> overlapped_ptr;
      }* data = reinterpret_cast<XTITLE_GET_DEPLOYMENT_TYPE*>(buffer);
      assert_true(!buffer_length ||
                  buffer_length == sizeof(XTITLE_GET_DEPLOYMENT_TYPE));
      auto deployment_type =
          memory_->TranslateVirtual<uint32_t*>(data->deployment_type_ptr);
      *deployment_type = static_cast<uint32_t>(kernel_state_->deployment_type_);
      XELOGD("XTitleGetDeploymentType({:08X}, {:08X}",
             data->deployment_type_ptr.get(), data->overlapped_ptr.get());
      return X_E_SUCCESS;
    }
    // XamLaunchURI. The export (xam 0x816FC4B0 -> 0x8199FBC8) validates the
    // string, packs it into a 1028-byte request and sends it here as
    // { flags, caller_app_id, char uri[1020] }. This is the worker at
    // 0x819A06D0.
    //
    // The dashboard navigates by URI: every hub tile is one of these. Most
    // of them - My Games and My Apps included - resolve back to the
    // dashboard's OWN title id, so nothing is launched at all. The resolved
    // string goes into the launch data and a notification tells the running
    case 0x00022003: {
      struct XAM_LAUNCH_URI {
        xe::be<uint32_t> flags;
        xe::be<uint32_t> caller_app_id;
        char uri[1020];
      }* data = reinterpret_cast<XAM_LAUNCH_URI*>(buffer);
      if (!buffer || buffer_length < 8) {
        return X_E_INVALIDARG;
      }
      const size_t room = buffer_length - offsetof(XAM_LAUNCH_URI, uri);
      const std::string uri(
          data->uri, strnlen(data->uri, std::min(room, sizeof(data->uri))));
      const uint32_t flags = data->flags;
      const uint32_t caller_app_id = data->caller_app_id;

      // Which of a record's two expansions to take. Real xam asks app 0xFC
      // for message 0x00058003 (0x819A07B0) and takes the
      // Dash.MP.ContentExplorer.lex flavour unless that call fails or
      // answers 0x001510F1. Nothing here implements that message, so the
      // answer is the failing one - the BuiltIn.ContentApp.xzp flavour, a
      // package the dashboard already carries. It is NOT dispatched for
      // real: XLiveBaseApp reads an async task out of the buffer before it
      // looks at the message, and this call has no buffer to read.
      const bool prefer_content_explorer = false;

      UriResolution resolved;
      const X_HRESULT resolve_result = ResolveUri(
          uri, (flags & 0x80000000) != 0, prefer_content_explorer, &resolved);
      if (XFAILED(resolve_result)) {
        XELOGE("XamLaunchURI('{}', flags {:08X}): {:08X}", uri, flags,
               resolve_result);
        return resolve_result;
      }

      // A URI that came back naming a different title would have to be
      // launched. Nothing does that yet, and reporting success would leave
      // the caller waiting on a launch that never comes.
      if (!resolved.has_title_id ||
          resolved.title_id != kernel_state_->title_id()) {
        XELOGE(
            "XamLaunchURI('{}') -> '{}': launching another title is not "
            "implemented",
            uri, resolved.uri);
        return X_E_FAIL;
      }
      if (!(flags & 0x4)) {
        XELOGE(
            "XamLaunchURI('{}') -> '{}': flags {:08X} ask for a reboot to "
            "the dashboard, which is not implemented",
            uri, resolved.uri, flags);
        return X_E_FAIL;
      }

      // The 0x3FC launch blob sub_819A0440 builds, byte for byte:
      //   +0x00  zero
      //   +0x04  0x0C, the launch-data command: navigate to a URI
      //   +0x08  the caller's app id
      constexpr size_t kLaunchDataSize = 0x3FC;
      constexpr size_t kUriOffset = 0x0C;
      constexpr uint32_t kNavigateToUri = 0x0C;
      std::vector<uint8_t> launch_data(kLaunchDataSize, 0);
      xe::store_and_swap<uint32_t>(launch_data.data() + 0x04, kNavigateToUri);
      xe::store_and_swap<uint32_t>(launch_data.data() + 0x08, caller_app_id);
      const std::string& navigate_uri = resolved.args;
      const size_t copied =
          std::min(navigate_uri.size(), kLaunchDataSize - kUriOffset - 1);
      std::memcpy(launch_data.data() + kUriOffset, navigate_uri.data(), copied);

      auto xam = kernel_state_->GetKernelModule<XamModule>("xam.xex");
      xam->loader_data().launch_data = std::move(launch_data);

      // Deliberately at error level. This is the one line that says whether
      // a tile got as far as the dashboard, and the default log_level is 0 -
      // errors only - so anything quieter would not survive a user's log.
      XELOGE("XamLaunchURI('{}') -> '{}', navigating title {:08X} to '{}'", uri,
             resolved.uri, resolved.title_id, navigate_uri);
      kernel_state_->BroadcastNotification(
          kXNotificationSystemStorageDevicesChanged, 0);
      kernel_state_->BroadcastNotification(
          kXNotificationSystemPushBackURI,
          (caller_app_id << 16) | kNavigateToUri);
      return X_E_SUCCESS;
    }
    case 0x0002B001: {
      // Games used in:
      // 42560819, 373307D9
      uint32_t ms_delay = xe::load_and_swap<uint32_t>(buffer);

      XELOGD("XNuiDelayUI unimplemented({:08X})", ms_delay);
      return X_E_SUCCESS;
    }
    case 0x0002B002: {
      // Sent every frame by the Kinect library in titles such as Sonic Free
      // Riders, Game Party: In Motion and EA SPORTS Active 2. Its argument
      // holds two small numbers (0 and 5 in Free Riders), a mask (0x2DFF)
      // and four floats that look like the floor's plane: a normal close to
      // (0, 1, 0) and the camera's height. It looks like the title telling
      // the system what it sees, so take it and say it worked; the title got
      // a failure on every frame before. Free Riders' hand cursor still comes
      // up with this answer.
      static bool logged = false;
      if (!logged && buffer_ptr) {
        logged = true;
        auto words = reinterpret_cast<const xe::be<uint32_t>*>(buffer);
        auto floats = reinterpret_cast<const xe::be<float>*>(buffer);
        XELOGI(
            "XamApp: Kinect message 0x2B002 (first of many): {:08X} {:08X} "
            "{:08X} {:08X}, plane {} {} {} {}",
            uint32_t(words[0]), uint32_t(words[1]), uint32_t(words[2]),
            uint32_t(words[3]), float(floats[4]), float(floats[5]),
            float(floats[6]), float(floats[7]));
      }
      if (buffer_ptr) {
        ReportTracking(buffer);
        AnnounceIdentity(buffer);
      }
      return X_E_SUCCESS;
    }
    case 0x0002B003: {
      // Games used in:
      // 4D5309C9
      // It only receives buffer
      X_NUI_TITLE_INITIALIZE_DATA* args =
          reinterpret_cast<X_NUI_TITLE_INITIALIZE_DATA*>(buffer);
      XELOGD("XNuiTitleInitialize({:016X}, {:016X}, flags: 0x{:08X}), Stubbed",
             args->xam_version.get(), args->xtl_version.get(),
             args->flags.get());
      X_HRESULT result = X_E_FAIL;

      if (args->xam_version == 5) {
        kernel_state_->nui()->SetNUIVersion(uint64_t(args->xam_version), 0);
        kernel_state_->nui()->SetNUIVersion(uint64_t(args->xtl_version), 1);
        kernel_state_->nui()->SetInitFlags(uint32_t(args->flags));
        if ((args->flags & 0x80000000) == 0) {
          XELOGD("Todo: write data to two pointers");
          result = X_E_SUCCESS;
        }
      }
      if ((args->flags & 0x40000000) == 0) {
        XELOGD(
            "Todo: call XamNuiGetDeviceStatus and if status does not have flag "
            "1 set but has flags 4 and 0x40 call XamShowNuiTroubleshooterUI");
      }

      return result;
    }
    case 0x0002B004: {
      // Games used in:
      // Emerald Dashboard
      // Called with no buffer

      kernel_state_->nui()->SetNUIVersion(0, 0);
      kernel_state_->nui()->SetNUIVersion(0, 1);
      kernel_state_->nui()->SetInitFlags(0);
      kernel_state_->nui()->SetTiltCallback(0);

      XELOGD("XNuiTitleShutdown stubbed");
      return X_E_SUCCESS;
    }
    case 0x0002A004:
    case 0x0002A005:
    case 0x0002A006: {
      // The title's NUI library keeps what it learned of faces in a blob
      // XAM stores for it, named "NuiIdentity" (docs/kinect-pscam.md
      // section 14.9). Right after learning a face it reads the blob
      // (0x2A005: +0 name, +8 the address of the blob's id, +16 buffer, +20
      // the address of its size), merges, checks the name (0x2A006) and
      // writes it back (0x2A004). Nothing is kept yet: say nothing is
      // stored and that the write worked. They all failed before, which
      // only dropped the save.
      if (!buffer_ptr) {
        return X_E_INVALIDARG;
      }
      if (message == 0x0002A005) {
        const uint32_t id_ptr = xe::load_and_swap<uint32_t>(buffer + 12);
        const uint32_t size_ptr = xe::load_and_swap<uint32_t>(buffer + 20);
        if (id_ptr) {
          xe::store_and_swap<uint64_t>(memory_->TranslateVirtual(id_ptr), 0);
        }
        if (size_ptr) {
          xe::store_and_swap<uint32_t>(memory_->TranslateVirtual(size_ptr),
                                       0);
        }
      }
      static std::atomic<uint64_t> logged{0};
      if (kernel_state_->nui()->FirstCalls(logged, 6)) {
        XELOGI("XamApp: the title {} its stored face data (0x{:05X}); said {}",
               message == 0x0002A004   ? "wrote"
               : message == 0x0002A005 ? "asked for"
                                       : "named",
               message,
               message == 0x0002A005 ? "nothing is stored" : "it worked");
      }
      return X_E_SUCCESS;
    }
    case 0x0002C003: {
      // The title's result of learning a face (the enroll job 0x2C006
      // started): {hr, tracking id, entry, flags}. On a console XAM then
      // knows whose face that entry holds. Give it to the signed-in player
      // and tell the title to ask again whose each entry is (0x2C00F), so
      // the skeleton it hands the game carries that player's user index
      // (docs/kinect-pscam.md section 14.9).
      if (!buffer_ptr) {
        return X_E_INVALIDARG;
      }
      TakeEnrollResult(buffer);
      return X_E_SUCCESS;
    }
    case 0x0002C009: {
      // Registers (non-zero) or removes (zero) a Kinect identity callback.
      // TODO(knuckleslee): Invoke the callback for identity notifications.
      if (!buffer_ptr) {
        return X_E_INVALIDARG;
      }
      {
        const uint32_t callback = xe::load_and_swap<uint32_t>(buffer);
        identity_callback_ = callback;
        XELOGI("XamApp: Kinect identity callback {:08X}{}", callback,
               cvars::motion_sign_in_first_user
                   ? ""
                   : " (never called back: motion_sign_in_first_user is off)");
      }
      return X_E_SUCCESS;
    }
    // Causes dashboard to correctly process language/region change. It does not
    // contain any buffer.
    case 0x8000000D: {
      const bool is_pc_enabled =
          (kernel_state_->xconfig()->ReadSetting<uint8_t>(
               XCONFIG_USER_CATEGORY, XCONFIG_USER_PC_FLAGS) &
           X_PC_FLAGS::PCEnabled) != 0;

      return is_pc_enabled ? X_E_ACCESS_DENIED : X_E_SUCCESS;
    }
  }
  // A title may send the same unknown message every frame. Say what it looked
  // like the first few times, with the words it points at, any names those
  // words point at, and where in the title it came from, so a log tells us
  // what the message is for; then stay quiet instead of filling the log.
  static std::mutex unknown_mutex;
  static std::map<uint32_t, uint32_t> unknown_counts;
  uint32_t seen;
  {
    std::lock_guard<std::mutex> lock(unknown_mutex);
    seen = ++unknown_counts[message];
  }
  if (seen <= 3) {
    std::string words, names;
    // True when every page from address to address + 48 is committed and
    // readable.
    auto readable = [this](uint32_t address) {
      auto heap = memory_->LookupHeap(address);
      return heap && heap->QueryRangeAccess(address, address + 48) !=
                         xe::memory::PageAccess::kNoAccess;
    };
    if (buffer_ptr) {
      for (uint32_t i = 0; i < 8; ++i) {
        uint32_t word = xe::load_and_swap<uint32_t>(buffer + i * 4);
        words += fmt::format("{}{:08X}", i ? " " : "", word);
        // A word in the title's image may be a name, such as the resource or
        // task the message is about. Only a word whose pages are mapped can
        // be read: Fruit Ninja Kinect sends a word in that range that isn't,
        // and reading it crashed Xenia.
        if (word >= 0x82000000 && word < 0x90000000 && readable(word)) {
          auto text = memory_->TranslateVirtual<const char*>(word);
          std::string name;
          while (name.size() < 48 && text[name.size()] >= 0x20 &&
                 text[name.size()] < 0x7F) {
            name += text[name.size()];
          }
          if (name.size() >= 3 && !text[name.size()]) {
            names += fmt::format(", word {} names \"{}\"", i, name);
          }
        }
      }
    }
    uint32_t caller = 0;
    if (XThread::IsInThread()) {
      caller = static_cast<uint32_t>(
          XThread::GetCurrentThread()->thread_state()->context()->lr);
    }
    XELOGE(
        "Unimplemented XAM message app={:08X}, msg={:08X}, arg1={:08X}, "
        "arg2={:08X}, called from {:08X}, words at arg1: {}{}{}",
        app_id(), message, buffer_ptr, buffer_length, caller,
        words.empty() ? "none" : words, names,
        seen == 3 ? " (not logged again)" : "");
  }
  return X_E_FAIL;
}

// Says in the log whether the title's own skeleton tracker sees anyone, so a
// tester's log shows why nobody was announced: the first frame with a
// tracked skeleton, and every 300 frames (about 10 s) how many had one, the
// first 12 times. Each report also says how high the first player's hands
// went compared with the head, as the title's tracker sees them, and whose
// skeleton the title thinks it is: Kinect Sports waits for a hand above the
// head, and neither can be seen from outside.
void XamApp::ReportTracking(const uint8_t* frame) {
  constexpr uint32_t kSkeletons = 6;
  constexpr uint32_t kSkeletonBytes = 448;
  constexpr uint32_t kSkeletonTracked = 2;
  constexpr uint32_t kFramesPerReport = 300;
  constexpr uint32_t kReports = 12;
  // In a skeleton: the 20 joints (x, y, z, w) at +32 and their states at
  // +352 (2 = seen, 1 = guessed), in the Kinect SDK's order.
  constexpr uint32_t kJoints = 32;
  constexpr uint32_t kJointStates = 352;
  constexpr uint32_t kHead = 3;
  constexpr uint32_t kHands[] = {7, 11};
  uint32_t tracked = 0;
  const uint8_t* player = nullptr;
  for (uint32_t i = 0; i < kSkeletons; ++i) {
    const uint8_t* skeleton = frame + 48 + i * kSkeletonBytes;
    if (xe::load_and_swap<uint32_t>(skeleton) == kSkeletonTracked) {
      ++tracked;
      if (!player) {
        player = skeleton;
      }
    }
  }
  std::lock_guard<std::mutex> lock(tracking_mutex_);
  if (tracked && !tracking_seen_) {
    tracking_seen_ = true;
    XELOGI("XamApp: the title's skeleton tracker found {} player(s), {} "
           "frames in",
           tracked, tracking_frames_total_);
  }
  ++tracking_frames_total_;
  ++tracking_frames_;
  tracking_frames_with_someone_ += tracked ? 1 : 0;
  if (player) {
    auto height = [&](uint32_t joint) {
      return xe::load_and_swap<float>(player + kJoints + joint * 16 + 4);
    };
    bool up = false;
    bool seen = false;
    for (uint32_t hand : kHands) {
      const float above = height(hand) - height(kHead);
      hand_up_metres_ = std::max(hand_up_metres_, above);
      if (above > 0.0f) {
        up = true;
        seen |= xe::load_and_swap<uint32_t>(player + kJointStates + hand * 4) ==
                2;
      }
    }
    hand_up_frames_ += up ? 1 : 0;
    hand_up_seen_frames_ += seen ? 1 : 0;
  }
  if (tracking_frames_ == kFramesPerReport) {
    if (tracking_reports_ < kReports) {
      ++tracking_reports_;
      XELOGI(
          "XamApp: skeleton report {}/{}: the title tracked someone in {} of "
          "the last {} frames",
          tracking_reports_, kReports, tracking_frames_with_someone_,
          kFramesPerReport);
      if (player) {
        XELOGI(
            "XamApp: hand report {}/{}: a hand above the head in {} frames "
            "(seen, not guessed, in {}), at most {:.2f} m above it; the title "
            "has the skeleton as entry {}, player {}",
            tracking_reports_, kReports, hand_up_frames_, hand_up_seen_frames_,
            hand_up_metres_, xe::load_and_swap<int32_t>(player + 8),
            xe::load_and_swap<int32_t>(player + 12));
      }
    }
    tracking_frames_ = 0;
    tracking_frames_with_someone_ = 0;
    hand_up_frames_ = 0;
    hand_up_seen_frames_ = 0;
    hand_up_metres_ = -10.0f;
  }
}

// The Kinect identity state was the old title's: its callback, the block
// handed to it (freed with the title's other system memory), the skeletons
// it knew and whose its entries were. The next title's skeletons count from
// 1 again, so one that kept its number would never be announced.
void XamApp::OnTitleEnded() {
  identity_callback_ = 0;
  identity_block_ = 0;
  {
    std::lock_guard<std::mutex> lock(identity_mutex_);
    identified_tracking_id_ = 0;
    cancelled_tracking_id_ = 0;
    missing_frames_ = 0;
    steady_tracking_id_ = 0;
    steady_frames_ = 0;
    announce_wait_frames_ = 0;
    failed_tracking_id_ = 0;
    failures_ = 0;
  }
  {
    std::lock_guard<std::mutex> lock(tracking_mutex_);
    tracking_seen_ = false;
    tracking_frames_total_ = 0;
    tracking_frames_ = 0;
    tracking_frames_with_someone_ = 0;
    tracking_reports_ = 0;
    hand_up_frames_ = 0;
    hand_up_seen_frames_ = 0;
    hand_up_metres_ = -10.0f;
  }
  for (uint32_t i = 0; i < NUIController::kIdentityEntries; ++i) {
    kernel_state_->nui()->SetEntryUser(i, -1);
  }
  kernel_state_->nui()->OnTitleEnded();
}

// With motion_sign_in_first_user, says that the first tracked skeleton in a
// 0x2B002 frame is a signed-in player, as a console's XAM does once it has
// recognised someone's face (docs/kinect-pscam.md section 14). The frame
// holds the title's 6 skeletons at +48, 448 bytes each: tracking state at
// +0 (2 = tracked), tracking id at +4 and identity entry at +8. The title's
// callback takes 0x2C006 with {tracking id, identity entry, flags}.
//
// The order follows dsons/xenia-kinect2 (BSD-3-Clause,
// src/xenia/kernel/xam/xam_nui.cc), whose Kinect Sports: Season Two signs
// the player in. The title's NUI library starts its own identify job (entry
// -4) on a new player, and an enrollment sent over it is lost when that job
// ends (-5, as in every #421 log). So: cancel that job first (0x2C00E
// {tracking id}) and wait a frame; then give entry 0 to the signed-in player,
// have the title read whose each entry is (0x2C00F), and enroll the player
// into entry 0 (0x2C006 {tracking id, 0, 0x20}; flag 0x20: into that entry,
// which must already belong to someone).
void XamApp::AnnounceIdentity(const uint8_t* frame) {
  const uint32_t callback = identity_callback_;
  if (!cvars::motion_sign_in_first_user || !callback ||
      !kernel_state_->xam_state()->GetUserProfile(uint32_t(0))) {
    return;
  }
  constexpr uint32_t kSkeletons = 6;
  constexpr uint32_t kSkeletonBytes = 448;
  constexpr uint32_t kSkeletonTracked = 2;
  constexpr uint32_t kSteadyFrames = 30;  // about a second
  constexpr int32_t kIdentifying = -4;    // the title's own job is running
  constexpr uint32_t kEnrollEntry = 0;
  constexpr uint32_t kEnrollIntoEntry = 0x20;
  uint32_t tracking_id = 0;
  int32_t entry = -1;
  bool cancel = false;
  {
    // Decide under the lock, but queue the callback after letting go of it:
    // Dispatch takes the kernel's global lock.
    std::lock_guard<std::mutex> lock(identity_mutex_);
    if (announce_wait_frames_) {
      --announce_wait_frames_;
      return;
    }
    bool still_there = false;
    for (uint32_t i = 0; i < kSkeletons; ++i) {
      const uint8_t* skeleton = frame + 48 + i * kSkeletonBytes;
      if (xe::load_and_swap<uint32_t>(skeleton) != kSkeletonTracked) {
        continue;
      }
      const uint32_t id = xe::load_and_swap<uint32_t>(skeleton + 4);
      if (id == identified_tracking_id_) {
        still_there = true;
      } else if (!tracking_id) {
        tracking_id = id;
      }
    }
    if (still_there) {
      missing_frames_ = 0;
      return;
    }
    // The tracker drops a skeleton for a frame now and then, most of all in
    // the first seconds. Forget the announced one only after it has been
    // gone for a while, and announce a new one only once it has stayed:
    // in test build 18 Kinect Sports announced the same skeleton twice in a
    // row this way, and the title failed both times.
    if (identified_tracking_id_) {
      if (++missing_frames_ < kSteadyFrames) {
        return;
      }
      identified_tracking_id_ = 0;  // they left; announce whoever is next
    }
    if (!tracking_id) {
      steady_frames_ = 0;
      return;
    }
    if (tracking_id != steady_tracking_id_) {
      steady_tracking_id_ = tracking_id;
      steady_frames_ = 0;
    }
    if (++steady_frames_ < kSteadyFrames) {
      return;
    }
    for (uint32_t i = 0; i < kSkeletons; ++i) {
      const uint8_t* skeleton = frame + 48 + i * kSkeletonBytes;
      if (xe::load_and_swap<uint32_t>(skeleton) == kSkeletonTracked &&
          xe::load_and_swap<uint32_t>(skeleton + 4) == tracking_id) {
        entry = xe::load_and_swap<int32_t>(skeleton + 8);
      }
    }
    if (entry == kIdentifying && cancelled_tracking_id_ != tracking_id) {
      cancelled_tracking_id_ = tracking_id;
      cancel = true;
    } else {
      identified_tracking_id_ = tracking_id;
      missing_frames_ = 0;
    }
  }
  if (!identity_block_) {
    identity_block_ = memory_->SystemHeapAlloc(16);
  }
  const uint32_t block = identity_block_;
  auto kernel_state = kernel_state_;
  if (cancel) {
    XELOGI(
        "XamApp: the title is identifying skeleton {:08X} on its own; "
        "cancelling that first (0x2C00E)",
        tracking_id);
    kernel_state_->QueueDispatch([kernel_state, callback, block,
                                  tracking_id]() {
      auto thread = XThread::GetCurrentThread();
      if (!thread) {
        return;
      }
      auto* words =
          kernel_state->memory()->TranslateVirtual<xe::be<uint32_t>*>(block);
      words[0] = tracking_id;
      words[1] = 0;
      words[2] = 0;
      words[3] = 0;
      uint64_t args[] = {0x0002C00E, block};
      uint64_t result = kernel_state->processor()->Execute(
          thread->thread_state(), callback, args, xe::countof(args));
      XELOGI("XamApp: the identity callback answered {:08X} to the cancel",
             uint32_t(result));
    });
    return;
  }
  kernel_state_->nui()->SetEntryUser(kEnrollEntry, 0);
  XELOGI(
      "XamApp: told the title's Kinect identity callback that skeleton {:08X} "
      "(entry {}) is the signed-in player, into entry {}",
      tracking_id, entry, kEnrollEntry);
  // On the kernel's dispatch thread, a guest thread of its own: the title
  // sends 0x2B002 from its identity worker, which may hold the locks the
  // callback takes.
  kernel_state_->QueueDispatch([kernel_state, callback, block,
                                tracking_id]() {
    auto thread = XThread::GetCurrentThread();
    if (!thread) {
      return;
    }
    auto* words =
        kernel_state->memory()->TranslateVirtual<xe::be<uint32_t>*>(block);
    words[0] = 0;
    words[1] = 0;
    words[2] = 0;
    words[3] = 0;
    uint64_t reread[] = {0x0002C00F, block};
    kernel_state->processor()->Execute(thread->thread_state(), callback,
                                       reread, xe::countof(reread));
    words[0] = tracking_id;
    words[1] = kEnrollEntry;
    words[2] = kEnrollIntoEntry;
    uint64_t args[] = {0x0002C006, block};
    uint64_t result = kernel_state->processor()->Execute(
        thread->thread_state(), callback, args, xe::countof(args));
    XELOGI("XamApp: the identity callback answered {:08X}", uint32_t(result));
  });
}

// The title can fail to learn a face that is still in front of the Kinect:
// in test build 18 (Free-Riders-Recompiled#421) Kinect Sports, Kinect Sports:
// Season Two and Kinectimals Now with Bears answered 0x83010008 two log lines
// after the first announcement, while their own tracker kept the player in
// every frame. Each tracking id was announced only once, so they never tried
// again; Kinectimals and Nike+ learned the face only when the player got a
// new tracking id. So after a failure, announce the same skeleton again
// about a second later, up to kMaxTries times.
void XamApp::RetryAnnounce(uint32_t tracking_id) {
  constexpr uint32_t kWaitFrames = 30;
  constexpr uint32_t kMaxTries = 5;
  std::lock_guard<std::mutex> lock(identity_mutex_);
  if (tracking_id != identified_tracking_id_) {
    return;  // the title already gave up on that one, or someone else came
  }
  if (tracking_id != failed_tracking_id_) {
    failed_tracking_id_ = tracking_id;
    failures_ = 0;
  }
  if (++failures_ >= kMaxTries) {
    XELOGI(
        "XamApp: the title failed {} times on skeleton {:08X}; not asking "
        "again",
        failures_, tracking_id);
    return;
  }
  identified_tracking_id_ = 0;
  cancelled_tracking_id_ = 0;  // cancel its identify job again if it runs
  announce_wait_frames_ = kWaitFrames;
  XELOGI(
      "XamApp: will tell the title about skeleton {:08X} again in {} frames "
      "(try {} of {})",
      tracking_id, kWaitFrames, failures_ + 1, kMaxTries);
}

void XamApp::TakeEnrollResult(const uint8_t* result) {
  const uint32_t hr = xe::load_and_swap<uint32_t>(result);
  const uint32_t tracking_id = xe::load_and_swap<uint32_t>(result + 4);
  const int32_t entry = xe::load_and_swap<int32_t>(result + 8);
  int32_t user = -1;
  for (uint32_t i = 0; i < XUserMaxUserCount; ++i) {
    if (kernel_state_->xam_state()->GetUserProfile(i)) {
      user = int32_t(i);
      break;
    }
  }
  const bool learned = hr == 0 && entry >= 0 &&
                       uint32_t(entry) < NUIController::kIdentityEntries;
  if (!learned || user < 0 || !cvars::motion_sign_in_first_user) {
    // -5: it ran out of time; -1 with 0x83010008: the skeleton was lost.
    XELOGI(
        "XamApp: the title did not learn the face of skeleton {:08X} (result "
        "{:08X}, entry {}){}",
        tracking_id, hr, entry,
        learned ? ", and there is no signed-in player to give it to" : "");
    if (!learned) {
      RetryAnnounce(tracking_id);
    }
    return;
  }
  kernel_state_->nui()->SetEntryUser(uint32_t(entry), user);
  XELOGI(
      "XamApp: the title learned the face of skeleton {:08X} into entry {}; "
      "that entry is now player {}",
      tracking_id, entry, user);
  const uint32_t callback = identity_callback_;
  if (!callback) {
    return;
  }
  if (!identity_block_) {
    identity_block_ = memory_->SystemHeapAlloc(16);
  }
  const uint32_t block = identity_block_;
  auto kernel_state = kernel_state_;
  kernel_state_->QueueDispatch([kernel_state, callback, block]() {
    auto thread = XThread::GetCurrentThread();
    if (!thread) {
      return;
    }
    uint64_t args[] = {0x0002C00F, block};
    uint64_t result = kernel_state->processor()->Execute(
        thread->thread_state(), callback, args, xe::countof(args));
    XELOGI(
        "XamApp: told the title to look up whose its identity entries are; "
        "it answered {:08X}",
        uint32_t(result));
  });
}

}  // namespace apps
}  // namespace xam
}  // namespace kernel
}  // namespace xe
