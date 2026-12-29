/*
 * SPDX-FileCopyrightText: 2022 The Android Open Source Project
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "android.hardware.tv.hdmi-service.mediatek"

#include "HdmiConnection.h"

#include <android-base/logging.h>

#include <utility>

using ndk::ScopedAStatus;

namespace android {
namespace hardware {
namespace tv {
namespace hdmi {
namespace connection {
namespace implementation {

HdmiConnection::HdmiConnection(std::shared_ptr<HdmiTx> hdmiTx)
    : mHdmiTx(std::move(hdmiTx)),
      mConnected(mHdmiTx->isConnected()),
      mPhysicalAddress(mHdmiTx->getPhysicalAddress()),
      mDeathRecipient(AIBinder_DeathRecipient_new(serviceDied)) {}

void HdmiConnection::serviceDied(void* cookie) {
    LOG(ERROR) << "HDMI connection callback died";
    auto hdmiConnection = static_cast<HdmiConnection*>(cookie);
    std::lock_guard<std::mutex> lock(hdmiConnection->mLock);
    hdmiConnection->mCallback = nullptr;
}

ScopedAStatus HdmiConnection::getPortInfo(std::vector<HdmiPortInfo>* _aidl_return) {
    *_aidl_return = {{.type = HdmiPortType::OUTPUT,
                      .portId = kPortId,
                      .cecSupported = true,
                      .arcSupported = false,
                      .eArcSupported = false,
                      .physicalAddress = mHdmiTx->getPhysicalAddress()}};
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiConnection::isConnected(int32_t portId, bool* _aidl_return) {
    std::lock_guard<std::mutex> lock(mLock);
    *_aidl_return = portId == kPortId && mConnected;
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiConnection::setCallback(
        const std::shared_ptr<IHdmiConnectionCallback>& callback) {
    std::lock_guard<std::mutex> lock(mLock);
    if (mCallback != nullptr) {
        AIBinder_unlinkToDeath(mCallback->asBinder().get(), mDeathRecipient.get(), this);
    }
    mCallback = callback;
    if (mCallback != nullptr) {
        AIBinder_linkToDeath(mCallback->asBinder().get(), mDeathRecipient.get(), this);
    }
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiConnection::setHpdSignal(HpdSignal signal, int32_t portId) {
    if (portId != kPortId) {
        return ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }
    std::lock_guard<std::mutex> lock(mLock);
    mHpdSignal = signal;
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiConnection::getHpdSignal(int32_t portId, HpdSignal* _aidl_return) {
    if (portId != kPortId) {
        return ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }
    std::lock_guard<std::mutex> lock(mLock);
    *_aidl_return = mHpdSignal;
    return ScopedAStatus::ok();
}

void HdmiConnection::handleHotplug(bool connected) {
    const uint16_t physicalAddress = mHdmiTx->getPhysicalAddress();

    std::lock_guard<std::mutex> lock(mLock);
    if (connected == mConnected && physicalAddress == mPhysicalAddress) {
        return;
    }
    mConnected = connected;
    mPhysicalAddress = physicalAddress;
    if (mCallback != nullptr) {
        mCallback->onHotplugEvent(connected, kPortId);
    }
}

}  // namespace implementation
}  // namespace connection
}  // namespace hdmi
}  // namespace tv
}  // namespace hardware
}  // namespace android
