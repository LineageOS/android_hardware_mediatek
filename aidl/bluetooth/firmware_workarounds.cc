/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "android.hardware.bluetooth.service.mediatek"

#include "firmware_workarounds.h"

#include <cutils/properties.h>
#include <log/log.h>

#include "hci_internals.h"

namespace aidl::android::hardware::bluetooth::impl {

using ::android::hardware::bluetooth::hci::kCommandHeaderSize;
using ::android::hardware::bluetooth::hci::kEventHeaderSize;
using ::android::hardware::bluetooth::hci::kEventLengthOffset;

FirmwareWorkarounds::FirmwareWorkarounds()
    : erroneous_data_reporting_(
              property_get_bool(kErroneousDataReportingWorkaroundProperty, false)),
      sniff_subrating_(property_get_bool(kSniffSubratingWorkaroundProperty, false)),
      le_extended_advertising_(property_get_bool(kLeExtendedAdvertisingWorkaroundProperty, false)),
      spurious_le_adv_enable_(property_get_bool(kSpuriousLeAdvEnableWorkaroundProperty, false)) {}

void FirmwareWorkarounds::OnCommand(const uint8_t* data, size_t length) {
    if (length < kCommandHeaderSize) {
        return;
    }

    uint16_t opcode = data[0] | (data[1] << 8);
    if (spurious_le_adv_enable_) {
        if (opcode == kHciReset) {
            le_advertising_enable_pending_.store(0, std::memory_order_release);
        } else if (opcode == kLeSetAdvertisingEnable) {
            le_advertising_enable_pending_.fetch_add(1, std::memory_order_acq_rel);
        }
    }

    if (sniff_subrating_ && length >= kCommandHeaderSize + 2 && opcode == kSniffSubrating) {
        sniff_subrating_handle_ = (data[kCommandHeaderSize] | (data[kCommandHeaderSize + 1] << 8)) &
                                  kConnectionHandleMask;
    }
}

bool FirmwareWorkarounds::ShouldDropEvent(const std::vector<uint8_t>& event) {
    if (!spurious_le_adv_enable_ || event.size() < kEventHeaderSize + 3 ||
        event[0] != kCommandCompleteEvent) {
        return false;
    }

    uint16_t opcode = event[kEventHeaderSize + 1] | (event[kEventHeaderSize + 2] << 8);
    if (opcode != kLeSetAdvertisingEnable) {
        return false;
    }

    uint32_t pending = le_advertising_enable_pending_.load(std::memory_order_acquire);
    while (pending > 0) {
        if (le_advertising_enable_pending_.compare_exchange_weak(pending, pending - 1,
                                                                 std::memory_order_acq_rel)) {
            return false;
        }
    }

    ALOGW("Dropping unexpected Command Complete for LE_SET_ADVERTISING_ENABLE (0x%04x)", opcode);
    return true;
}

std::optional<std::vector<uint8_t>> FirmwareWorkarounds::RewriteEvent(
        const std::vector<uint8_t>& event) const {
    if (!event.empty() && event[0] == kCommandCompleteEvent) {
        return RewriteCommandComplete(event);
    }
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

std::optional<std::vector<uint8_t>> FirmwareWorkarounds::RewriteCommandComplete(
        const std::vector<uint8_t>& event) const {
    size_t features = kEventHeaderSize + 4;
    if (!le_extended_advertising_ || event.size() < features + kLeFeaturesLength) {
        return std::nullopt;
    }

    uint16_t opcode = event[kEventHeaderSize + 1] | (event[kEventHeaderSize + 2] << 8);
    if (opcode != kLeReadLocalSupportedFeatures) {
        return std::nullopt;
    }

    std::vector<uint8_t> complete = event;
    complete[features + 1] &= ~kLeExtendedAndPeriodicAdvertising;
    return complete;
}

std::vector<uint8_t> FirmwareWorkarounds::ReturnParameters(uint16_t opcode, uint8_t status) const {
    if (erroneous_data_reporting_ && opcode == kReadDefaultErroneousDataReporting) {
        return {status, 0};
    }
    if (erroneous_data_reporting_ && opcode == kWriteDefaultErroneousDataReporting) {
        return {status};
    }
    if (sniff_subrating_ && opcode == kSniffSubrating) {
        uint16_t handle = sniff_subrating_handle_;
        return {status, static_cast<uint8_t>(handle), static_cast<uint8_t>(handle >> 8)};
    }
    return {};
}

}  // namespace aidl::android::hardware::bluetooth::impl
