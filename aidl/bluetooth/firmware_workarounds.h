/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace aidl::android::hardware::bluetooth::impl {

static constexpr char kErroneousDataReportingWorkaroundProperty[] =
        "ro.vendor.bluetooth.workaround.erroneous_data_reporting";
static constexpr char kSniffSubratingWorkaroundProperty[] =
        "ro.vendor.bluetooth.workaround.sniff_subrating";

class FirmwareWorkarounds {
  public:
    FirmwareWorkarounds();

    void OnCommand(const uint8_t* data, size_t length);
    std::optional<std::vector<uint8_t>> RewriteEvent(const std::vector<uint8_t>& event) const;

  private:
    static constexpr uint8_t kCommandCompleteEvent = 0x0e;
    static constexpr uint8_t kCommandStatusEvent = 0x0f;
    static constexpr uint16_t kConnectionHandleMask = 0x0fff;
    static constexpr uint16_t kSniffSubrating = (0x02 << 10) | 0x0011;
    static constexpr uint16_t kReadDefaultErroneousDataReporting = (0x03 << 10) | 0x005a;
    static constexpr uint16_t kWriteDefaultErroneousDataReporting = (0x03 << 10) | 0x005b;

    std::vector<uint8_t> ReturnParameters(uint16_t opcode, uint8_t status) const;

    bool erroneous_data_reporting_;
    bool sniff_subrating_;
    std::atomic<uint16_t> sniff_subrating_handle_{0};
};

}  // namespace aidl::android::hardware::bluetooth::impl
