/*
 * SPDX-FileCopyrightText: 2022 The Android Open Source Project
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/tv/hdmi/connection/BnHdmiConnection.h>
#include <aidl/android/hardware/tv/hdmi/connection/Result.h>

#include <memory>
#include <mutex>
#include <vector>

#include "HdmiTx.h"

namespace android {
namespace hardware {
namespace tv {
namespace hdmi {
namespace connection {
namespace implementation {

using ::aidl::android::hardware::tv::hdmi::connection::BnHdmiConnection;
using ::aidl::android::hardware::tv::hdmi::connection::HdmiPortInfo;
using ::aidl::android::hardware::tv::hdmi::connection::HdmiPortType;
using ::aidl::android::hardware::tv::hdmi::connection::HpdSignal;
using ::aidl::android::hardware::tv::hdmi::connection::IHdmiConnectionCallback;

constexpr int32_t kPortId = 1;

struct HdmiConnection : public BnHdmiConnection {
    explicit HdmiConnection(std::shared_ptr<HdmiTx> hdmiTx);

    ::ndk::ScopedAStatus getPortInfo(std::vector<HdmiPortInfo>* _aidl_return) override;
    ::ndk::ScopedAStatus isConnected(int32_t portId, bool* _aidl_return) override;
    ::ndk::ScopedAStatus setCallback(
            const std::shared_ptr<IHdmiConnectionCallback>& callback) override;
    ::ndk::ScopedAStatus setHpdSignal(HpdSignal signal, int32_t portId) override;
    ::ndk::ScopedAStatus getHpdSignal(int32_t portId, HpdSignal* _aidl_return) override;

    void handleHotplug(bool connected);

  private:
    static void serviceDied(void* cookie);

    const std::shared_ptr<HdmiTx> mHdmiTx;

    std::mutex mLock;
    std::shared_ptr<IHdmiConnectionCallback> mCallback;
    bool mConnected;
    uint16_t mPhysicalAddress;
    HpdSignal mHpdSignal = HpdSignal::HDMI_HPD_PHYSICAL;

    ::ndk::ScopedAIBinder_DeathRecipient mDeathRecipient;
};

}  // namespace implementation
}  // namespace connection
}  // namespace hdmi
}  // namespace tv
}  // namespace hardware
}  // namespace android
