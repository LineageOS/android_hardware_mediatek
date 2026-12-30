/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "vendor.mediatek.hardware.hdmi_aidl-service.mediatek"

#include "MtkHdmiService.h"

#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/properties.h>
#include <android-base/strings.h>
#include <cutils/uevent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <array>
#include <string>

#include "HdcpKey.h"
#include "HdmiMode.h"

namespace aidl {
namespace vendor {
namespace mediatek {
namespace hardware {
namespace hdmi_aidl {

using ::android::base::GetBoolProperty;
using ::android::base::GetIntProperty;
using ::android::base::GetUintProperty;
using ::android::base::ReadFileToString;
using ::android::base::ReadFullyAtOffset;
using ::android::base::SetProperty;
using ::android::base::Trim;
using ::android::base::unique_fd;
using ::android::base::WriteFullyAtOffset;

namespace {

ndk::ScopedAStatus toStatus(bool success, Result_AIDL* _aidl_return) {
    *_aidl_return = success ? Result_AIDL::OK : Result_AIDL::ERROR;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus unsupported() {
    return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
}

uint32_t toDriverFormat(uint32_t colorFormat) {
    switch (colorFormat) {
        case kColorFormatAuto:
        case HDMI_RGB:
            return colorFormat;
        default:
            return HDMI_YCBCR_444;
    }
}

uint32_t toDriverDepth(uint32_t colorDepth) {
    switch (colorDepth) {
        case 12:
            return HDMI_DEEP_COLOR_12_BIT;
        case 10:
            return HDMI_DEEP_COLOR_10_BIT;
        default:
            return HDMI_NO_DEEP_COLOR;
    }
}

}  // namespace

MtkHdmiService::MtkHdmiService()
    : mDeviceFd(open(kDevice, O_RDWR | O_CLOEXEC)),
      mEventFd(uevent_open_socket(kEventSocketSize, true)) {
    if (!mDeviceFd.ok()) {
        PLOG(FATAL) << "Failed to open " << kDevice;
    }
    if (!mEventFd.ok()) {
        PLOG(FATAL) << "Failed to open the uevent socket";
    }

    loadHdcpKey();
    if (ioctl(mDeviceFd.get(), MTK_HDMI_AUDIO_VIDEO_ENABLE, true) < 0) {
        PLOG(ERROR) << "Failed to enable HDMI";
    }
    updateConnection();
}

ndk::ScopedAStatus MtkHdmiService::enable_hdcp(bool, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::enable_hdmi(bool, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::enable_hdmi_hdr(bool enable, Result_AIDL* _aidl_return) {
    return toStatus(SetProperty(kForceHdrProperty, enable ? "1" : "0"), _aidl_return);
}

ndk::ScopedAStatus MtkHdmiService::get_auto_disp_mode(parcelable_get_auto_disp_mode*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::get_resolution_mask(
        parcelable_get_resolution_mask* _aidl_return) {
    std::lock_guard<std::mutex> lock(mLock);

    _aidl_return->result = Result_AIDL::OK;
    if (mIsConnected) {
        _aidl_return->edid.edid = {
                static_cast<int32_t>(mEdid.ui4_ntsc_resolution),
                static_cast<int32_t>(mEdid.ui4_pal_resolution),
                static_cast<int32_t>(mEdid.ui4_sink_hdmi_4k2kvic),
                static_cast<int32_t>(mEdid.ui2_sink_colorimetry),
        };
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus MtkHdmiService::setEDIDInfo(const EDID_t_AIDL&, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::setEDIDInfoMore(const EDID_More_t_AIDL&, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::setHdmiModeValues(int32_t, int32_t, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::setHdmiSettingsCallback(
        const std::shared_ptr<IMtkHdmiCallback_AIDL>&) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::set_allm_mode(int32_t, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::set_auto_mode(bool enable, Result_AIDL* _aidl_return) {
    return toStatus(SetProperty(kAutoModeProperty, enable ? "1" : "0"), _aidl_return);
}

ndk::ScopedAStatus MtkHdmiService::set_color_depth(int32_t colorDepth, Result_AIDL* _aidl_return) {
    return toStatus(SetProperty(kColorDepthProperty, std::to_string(colorDepth)), _aidl_return);
}

ndk::ScopedAStatus MtkHdmiService::set_color_format(int32_t colorFormat,
                                                    Result_AIDL* _aidl_return) {
    return toStatus(SetProperty(kColorFormatProperty, std::to_string(colorFormat)), _aidl_return);
}

ndk::ScopedAStatus MtkHdmiService::set_mode_type(int32_t, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::set_qms_mode(int32_t, Result_AIDL*) {
    return unsupported();
}

ndk::ScopedAStatus MtkHdmiService::set_video_resolution(int32_t resolution,
                                                        Result_AIDL* _aidl_return) {
    std::lock_guard<std::mutex> lock(mLock);
    return toStatus(setResolutionLocked(resolution), _aidl_return);
}

ndk::ScopedAStatus MtkHdmiService::getHdmiModeValues(int32_t, parcelable_get_hdmi_mode_values*) {
    return unsupported();
}

void MtkHdmiService::handleEvents() {
    std::array<char, kEventBufferSize> buffer;
    pollfd pollFd = {.fd = mEventFd.get(), .events = POLLIN};
    bool overflowed = false;

    while (true) {
        if (poll(&pollFd, 1, overflowed ? kOverflowTimeoutMs : -1) == 0) {
            overflowed = false;
            updateConnection();
            continue;
        }

        const ssize_t size =
                uevent_kernel_multicast_recv(mEventFd.get(), buffer.data(), buffer.size() - 1);
        if (size <= 0) {
            if (size < 0 && errno == ENOBUFS) {
                LOG(WARNING) << "Missed uevents";
                overflowed = true;
            }
            continue;
        }
        buffer[size] = '\0';
        if (strcmp(buffer.data(), kUevent) != 0) {
            continue;
        }

        const char* const end = buffer.data() + size;
        for (const char* entry = buffer.data(); entry < end; entry += strlen(entry) + 1) {
            int state;
            if (sscanf(entry, "SWITCH_STATE=%d", &state) == 1) {
                handleHotplug(state == 1);
            }
        }
    }
}

void MtkHdmiService::loadHdcpKey() {
    if (!installHdcpKey()) {
        LOG(ERROR) << "Failed to install the HDCP key";
        return;
    }

    hdmi_hdcp_key key = {};
    if (ioctl(mDeviceFd.get(), MTK_HDMI_HDCP_KEY, &key) < 0) {
        PLOG(ERROR) << "Failed to load the HDCP key";
    }
}

void MtkHdmiService::updateConnection() {
    std::string state;
    if (!ReadFileToString(kStateFile, &state)) {
        PLOG(ERROR) << "Failed to read " << kStateFile;
        return;
    }

    const bool connected = Trim(state) == "1";
    if (connected != mIsConnected) {
        handleHotplug(connected);
    }
}

void MtkHdmiService::handleHotplug(bool connected) {
    std::lock_guard<std::mutex> lock(mLock);

    LOG(INFO) << "HDMI " << (connected ? "connected" : "disconnected");
    mIsConnected = connected;
    if (!connected) {
        return;
    }

    HDMI_EDID_T edid = {};
    if (ioctl(mDeviceFd.get(), MTK_HDMI_GET_EDID, &edid) < 0) {
        PLOG(ERROR) << "Failed to get the EDID";
        return;
    }

    const bool isSameSink = memcmp(&edid, &mEdid, sizeof(edid)) == 0;
    mEdid = edid;
    mMode.reset();

    const bool isAuto = GetBoolProperty(kAutoModeProperty, true);
    setResolutionLocked(isAuto && !isSameSink
                                ? kResolutionAuto
                                : GetIntProperty(kResolutionProperty, kResolutionAuto));
}

bool MtkHdmiService::setResolutionLocked(int32_t requested) {
    const uint32_t colorFormat =
            toDriverFormat(GetUintProperty(kColorFormatProperty, kColorFormatAuto));
    const uint32_t colorDepth = toDriverDepth(GetUintProperty(kColorDepthProperty, 8u));
    const uint32_t hdrMode =
            GetBoolProperty(kForceHdrProperty, true) ? HDMI_FORCE_HDR : HDMI_FORCE_DEFAULT;

    const int32_t resolution = selectResolution(mEdid, requested);
    const OutputColor color = selectColor(mEdid, resolution, colorFormat, colorDepth);
    const OutputMode mode = {
            .resolution = resolution,
            .colorSpace = color.space,
            .colorDepth = color.depth,
            .hdrMode = hdrMode,
    };

    updateBootConfig(resolution, colorFormat, colorDepth, hdrMode);
    if (mode == mMode) {
        return true;
    }

    LOG(INFO) << "Setting resolution " << resolution << ", color space " << color.space
              << ", color depth " << color.depth << ", HDR mode " << hdrMode;

    hdmi_para_setting colorSetting = {.u4Data1 = color.space, .u4Data2 = color.depth};
    if (ioctl(mDeviceFd.get(), MTK_HDMI_COLOR_DEEP, &colorSetting) < 0) {
        PLOG(ERROR) << "Failed to set the color";
    }
    if (ioctl(mDeviceFd.get(), MTK_HDMI_HDR_ENABLE, hdrMode) < 0) {
        PLOG(ERROR) << "Failed to set the HDR mode";
    }

    SetProperty(kResolutionProperty, std::to_string(resolution));
    SetProperty(kDisplaySizeProperty, getDisplaySize(resolution));

    if (ioctl(mDeviceFd.get(), MTK_HDMI_VIDEO_CONFIG, resolution) < 0) {
        PLOG(ERROR) << "Failed to set the resolution";
        return false;
    }
    mMode = mode;
    return true;
}

void MtkHdmiService::updateBootConfig(int32_t resolution, uint32_t colorFormat, uint32_t colorDepth,
                                      uint32_t hdrMode) {
    if (GetBoolProperty(kAutoModeProperty, true)) {
        resolution = kBootConfigAuto;
    }

    uint32_t config = kBootConfigValid | kBootConfigFractional | kBootConfigHdrMode | resolution |
                      colorDepth << kBootConfigDepthShift | colorFormat << kBootConfigColorShift;
    if (hdrMode == HDMI_FORCE_HDR) {
        config |= kBootConfigForceHdr;
    }

    unique_fd fd(open(kBootConfigPartition, O_RDWR | O_CLOEXEC));
    const off64_t offset = lseek64(fd.get(), kBootConfigOffset, SEEK_END);
    if (offset < 0) {
        PLOG(ERROR) << "Failed to open " << kBootConfigPartition;
        return;
    }

    uint32_t current;
    if (ReadFullyAtOffset(fd, &current, sizeof(current), offset) && current == config) {
        return;
    }
    if (!WriteFullyAtOffset(fd, &config, sizeof(config), offset)) {
        PLOG(ERROR) << "Failed to update the boot config";
    }
}

}  // namespace hdmi_aidl
}  // namespace hardware
}  // namespace mediatek
}  // namespace vendor
}  // namespace aidl
