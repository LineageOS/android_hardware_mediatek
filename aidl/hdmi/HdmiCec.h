/*
 * SPDX-FileCopyrightText: 2022 The Android Open Source Project
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/tv/hdmi/cec/BnHdmiCec.h>
#include <aidl/android/hardware/tv/hdmi/cec/CecMessageType.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "HdmiTx.h"

namespace android {
namespace hardware {
namespace tv {
namespace hdmi {
namespace cec {
namespace implementation {

using ::aidl::android::hardware::tv::hdmi::cec::BnHdmiCec;
using ::aidl::android::hardware::tv::hdmi::cec::CecLogicalAddress;
using ::aidl::android::hardware::tv::hdmi::cec::CecMessage;
using ::aidl::android::hardware::tv::hdmi::cec::CecMessageType;
using ::aidl::android::hardware::tv::hdmi::cec::IHdmiCecCallback;
using ::aidl::android::hardware::tv::hdmi::cec::Result;
using ::aidl::android::hardware::tv::hdmi::cec::SendMessageResult;

constexpr int32_t kCecVersion = 0x06;
constexpr uint32_t kDefaultVendorId = 0x000ce7;
constexpr char kVendorIdProperty[] = "ro.vendor.hdmicec.vendor_id";

struct HdmiCec : public BnHdmiCec {
    explicit HdmiCec(std::shared_ptr<HdmiTx> hdmiTx);

    ::ndk::ScopedAStatus addLogicalAddress(CecLogicalAddress addr, Result* _aidl_return) override;
    ::ndk::ScopedAStatus clearLogicalAddress() override;
    ::ndk::ScopedAStatus enableAudioReturnChannel(int32_t portId, bool enable) override;
    ::ndk::ScopedAStatus getCecVersion(int32_t* _aidl_return) override;
    ::ndk::ScopedAStatus getPhysicalAddress(int32_t* _aidl_return) override;
    ::ndk::ScopedAStatus getVendorId(int32_t* _aidl_return) override;
    ::ndk::ScopedAStatus sendMessage(const CecMessage& message,
                                     SendMessageResult* _aidl_return) override;
    ::ndk::ScopedAStatus setCallback(const std::shared_ptr<IHdmiCecCallback>& callback) override;
    ::ndk::ScopedAStatus setLanguage(const std::string& language) override;
    ::ndk::ScopedAStatus enableWakeupByOtp(bool value) override;
    ::ndk::ScopedAStatus enableCec(bool value) override;
    ::ndk::ScopedAStatus enableSystemCecControl(bool value) override;

    void handleMessage();

  private:
    static void serviceDied(void* cookie);
    CecMessage replaceInvalidPhysicalAddress(const CecMessage& message);

    const std::shared_ptr<HdmiTx> mHdmiTx;
    const uint32_t mCecVendorId;

    std::mutex mLock;
    std::shared_ptr<IHdmiCecCallback> mCallback;
    std::vector<uint8_t> mLogicalAddresses;
    uint16_t mPhysicalAddress = kInvalidPhysicalAddress;

    ::ndk::ScopedAIBinder_DeathRecipient mDeathRecipient;
};

}  // namespace implementation
}  // namespace cec
}  // namespace hdmi
}  // namespace tv
}  // namespace hardware
}  // namespace android
