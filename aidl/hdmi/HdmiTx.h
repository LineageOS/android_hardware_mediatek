/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/tv/hdmi/cec/CecMessage.h>
#include <aidl/android/hardware/tv/hdmi/cec/SendMessageResult.h>
#include <android-base/unique_fd.h>

#include <functional>
#include <mutex>
#include <optional>
#include <vector>

namespace android {
namespace hardware {
namespace tv {
namespace hdmi {

using ::aidl::android::hardware::tv::hdmi::cec::CecMessage;
using ::aidl::android::hardware::tv::hdmi::cec::SendMessageResult;

constexpr uint16_t kInvalidPhysicalAddress = 0xffff;
constexpr size_t kEventBufferSize = 4096;
constexpr int kEventSocketSize = 64 * 1024;
constexpr int kOverflowTimeoutMs = 100;

class HdmiTx {
  public:
    enum class Event {
        DISCONNECTED = 0,
        CONNECTED = 1,
        MESSAGE_SENT = 2,
        MESSAGE_RECEIVED = 3,
    };

    HdmiTx();

    bool isConnected() const;
    uint16_t getPhysicalAddress() const;
    void enableCec(bool enable);
    void enableSystemCecControl(bool enable);
    bool setLogicalAddresses(const std::vector<uint8_t>& addresses);
    SendMessageResult sendMessage(const CecMessage& message);
    std::optional<CecMessage> receiveMessage();
    void handleEvents(const std::function<void(Event)>& handler);

  private:
    ::android::base::unique_fd mDeviceFd;
    ::android::base::unique_fd mEventFd;
    std::mutex mSendLock;
    uint32_t mMessageTag = 0;
};

}  // namespace hdmi
}  // namespace tv
}  // namespace hardware
}  // namespace android
