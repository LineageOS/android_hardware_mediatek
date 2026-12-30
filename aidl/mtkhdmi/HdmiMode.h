/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <linux/mtk_hdmitx.h>

#include <cstdint>

namespace aidl {
namespace vendor {
namespace mediatek {
namespace hardware {
namespace hdmi_aidl {

constexpr int32_t kResolutionAuto = 100;
constexpr int32_t kResolutionFallback = HDMI_VIDEO_1280x720p_59_94Hz;
constexpr uint32_t kColorFormatAuto = 100;

constexpr uint32_t kTmdsRate2160p30 = 297;
constexpr uint32_t kTmdsRate10Bit = 372;
constexpr uint32_t kTmdsRate12Bit = 446;
constexpr uint32_t kTmdsRate2160p60 = 594;

struct OutputColor {
    uint32_t space;
    uint32_t depth;
};

int32_t selectResolution(const HDMI_EDID_T& edid, int32_t requested);
OutputColor selectColor(const HDMI_EDID_T& edid, int32_t resolution, uint32_t format,
                        uint32_t depth);
const char* getDisplaySize(int32_t resolution);

}  // namespace hdmi_aidl
}  // namespace hardware
}  // namespace mediatek
}  // namespace vendor
}  // namespace aidl
