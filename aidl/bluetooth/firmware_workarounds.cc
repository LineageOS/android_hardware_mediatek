/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "firmware_workarounds.h"

#include <cutils/properties.h>

#include "hci_internals.h"

namespace aidl::android::hardware::bluetooth::impl {

using ::android::hardware::bluetooth::hci::kEventHeaderSize;
using ::android::hardware::bluetooth::hci::kEventLengthOffset;

FirmwareWorkarounds::FirmwareWorkarounds()
    : erroneous_data_reporting_(
              property_get_bool(kErroneousDataReportingWorkaroundProperty, false)) {}

std::optional<std::vector<uint8_t>> FirmwareWorkarounds::RewriteEvent(
        const std::vector<uint8_t>& event) const {
    if (event.size() < kEventHeaderSize + 4 || event[0] != kCommandStatusEvent) {
        return std::nullopt;
    }

    uint8_t status = event[kEventHeaderSize];
    uint16_t opcode = event[kEventHeaderSize + 2] | (event[kEventHeaderSize + 3] << 8);
    std::vector<uint8_t> parameters = ReturnParameters(opcode, status);
    if (parameters.empty()) {
        return std::nullopt;
    }

    std::vector<uint8_t> complete = {kCommandCompleteEvent, 0, event[kEventHeaderSize + 1],
                                     event[kEventHeaderSize + 2], event[kEventHeaderSize + 3]};
    complete.insert(complete.end(), parameters.begin(), parameters.end());
    complete[kEventLengthOffset] = complete.size() - kEventHeaderSize;
    return complete;
}

std::vector<uint8_t> FirmwareWorkarounds::ReturnParameters(uint16_t opcode, uint8_t status) const {
    if (erroneous_data_reporting_ && opcode == kReadDefaultErroneousDataReporting) {
        return {status, 0};
    }
    if (erroneous_data_reporting_ && opcode == kWriteDefaultErroneousDataReporting) {
        return {status};
    }
    return {};
}

}  // namespace aidl::android::hardware::bluetooth::impl
