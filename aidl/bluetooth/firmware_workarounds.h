/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

namespace aidl::android::hardware::bluetooth::impl {

static constexpr char kErroneousDataReportingWorkaroundProperty[] =
        "ro.vendor.bluetooth.workaround.erroneous_data_reporting";

class FirmwareWorkarounds {
  public:
    FirmwareWorkarounds();

    std::optional<std::vector<uint8_t>> RewriteEvent(const std::vector<uint8_t>& event) const;

  private:
    static constexpr uint8_t kCommandCompleteEvent = 0x0e;
    static constexpr uint8_t kCommandStatusEvent = 0x0f;
    static constexpr uint16_t kReadDefaultErroneousDataReporting = (0x03 << 10) | 0x005a;
    static constexpr uint16_t kWriteDefaultErroneousDataReporting = (0x03 << 10) | 0x005b;

    std::vector<uint8_t> ReturnParameters(uint16_t opcode, uint8_t status) const;

    bool erroneous_data_reporting_;
};

}  // namespace aidl::android::hardware::bluetooth::impl
