/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/vendor/mediatek/hardware/hdmi_aidl/BnMtkHdmiService_AIDL.h>
#include <android-base/unique_fd.h>
#include <linux/mtk_hdmitx.h>
#include <sys/types.h>

#include <mutex>
#include <optional>

namespace aidl {
namespace vendor {
namespace mediatek {
namespace hardware {
namespace hdmi_aidl {

constexpr size_t kEventBufferSize = 4096;
constexpr int kEventSocketSize = 64 * 1024;
constexpr int kOverflowTimeoutMs = 100;

constexpr const char* kDevice = "/dev/hdmitx";
constexpr const char* kStateFile = "/sys/class/switch/hdmi/state";
constexpr const char* kUevent = "change@/devices/virtual/switch/hdmi";

constexpr const char* kBootConfigPartition = "/dev/block/by-name/logo";
constexpr off64_t kBootConfigOffset = -512;
constexpr uint32_t kBootConfigAuto = 100;
constexpr uint32_t kBootConfigValid = 1 << 7;
constexpr uint32_t kBootConfigDepthShift = 8;
constexpr uint32_t kBootConfigColorShift = 16;
constexpr uint32_t kBootConfigFractional = 1 << 24;
constexpr uint32_t kBootConfigHdrMode = 1 << 26;
constexpr uint32_t kBootConfigForceHdr = 1 << 29;

constexpr const char* kAutoModeProperty = "persist.vendor.hdmi.auto";
constexpr const char* kColorDepthProperty = "persist.vendor.hdmi.color_depth";
constexpr const char* kColorFormatProperty = "persist.vendor.hdmi.color_format";
constexpr const char* kDisplaySizeProperty = "vendor.display-size";
constexpr const char* kForceHdrProperty = "persist.vendor.hdmi.force_hdr";
constexpr const char* kResolutionProperty = "persist.vendor.hdmi.resolution";

struct OutputMode {
    int32_t resolution;
    uint32_t colorSpace;
    uint32_t colorDepth;
    uint32_t hdrMode;

    bool operator==(const OutputMode&) const = default;
};

class MtkHdmiService : public BnMtkHdmiService_AIDL {
  public:
    MtkHdmiService();

    ndk::ScopedAStatus enable_hdcp(bool enable, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus enable_hdmi(bool enable, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus enable_hdmi_hdr(bool enable, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus get_auto_disp_mode(parcelable_get_auto_disp_mode* _aidl_return) override;
    ndk::ScopedAStatus get_resolution_mask(parcelable_get_resolution_mask* _aidl_return) override;
    ndk::ScopedAStatus setEDIDInfo(const EDID_t_AIDL& edid, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus setEDIDInfoMore(const EDID_More_t_AIDL& edid,
                                       Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus setHdmiModeValues(int32_t mode, int32_t value,
                                         Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus setHdmiSettingsCallback(
            const std::shared_ptr<IMtkHdmiCallback_AIDL>& callback) override;
    ndk::ScopedAStatus set_allm_mode(int32_t mode, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus set_auto_mode(bool enable, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus set_color_depth(int32_t colorDepth, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus set_color_format(int32_t colorFormat, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus set_mode_type(int32_t type, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus set_qms_mode(int32_t mode, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus set_video_resolution(int32_t resolution, Result_AIDL* _aidl_return) override;
    ndk::ScopedAStatus getHdmiModeValues(int32_t mode,
                                         parcelable_get_hdmi_mode_values* _aidl_return) override;

    void handleEvents();

  private:
    void loadHdcpKey();
    void updateConnection();
    void handleHotplug(bool connected);
    bool setResolutionLocked(int32_t requested);
    void updateBootConfig(int32_t resolution, uint32_t colorFormat, uint32_t colorDepth,
                          uint32_t hdrMode);

    ::android::base::unique_fd mDeviceFd;
    ::android::base::unique_fd mEventFd;
    std::mutex mLock;
    HDMI_EDID_T mEdid = {};
    std::optional<OutputMode> mMode;
    bool mIsConnected = false;
};

}  // namespace hdmi_aidl
}  // namespace hardware
}  // namespace mediatek
}  // namespace vendor
}  // namespace aidl
