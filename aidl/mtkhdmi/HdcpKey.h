/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <linux/tee.h>

#include <array>
#include <cstdint>

namespace aidl {
namespace vendor {
namespace mediatek {
namespace hardware {
namespace hdmi_aidl {

constexpr const char* kTeeDevice = "/dev/tee0";
constexpr uint32_t kTeeInstallHdcpKey = 0;
constexpr std::array<uint8_t, TEE_IOCTL_UUID_LEN> kTeeHdmiUuid = {
        0x99, 0x98, 0x60, 0x25, 0x2c, 0x8d, 0x43, 0xca,
        0x95, 0x98, 0xb9, 0x0e, 0x32, 0x4e, 0x9d, 0x3b,
};

bool installHdcpKey();

}  // namespace hdmi_aidl
}  // namespace hardware
}  // namespace mediatek
}  // namespace vendor
}  // namespace aidl
