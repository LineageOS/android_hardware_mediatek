/*
 * SPDX-FileCopyrightText: 2022 The Android Open Source Project
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "android.hardware.tv.hdmi-service.mediatek"

#include "HdmiCec.h"

#include <android-base/logging.h>
#include <android-base/properties.h>

#include <algorithm>
#include <utility>

#include "hdmitx.h"

using ndk::ScopedAStatus;

namespace android {
namespace hardware {
namespace tv {
namespace hdmi {
namespace cec {
namespace implementation {

namespace {

bool hasPhysicalAddress(const CecMessage& message) {
    if (message.body.size() < 3) {
        return false;
    }
    switch (static_cast<CecMessageType>(message.body[0])) {
        case CecMessageType::ACTIVE_SOURCE:
        case CecMessageType::INACTIVE_SOURCE:
        case CecMessageType::REPORT_PHYSICAL_ADDRESS:
            return true;
        default:
            return false;
    }
}

}  // namespace

HdmiCec::HdmiCec(std::shared_ptr<HdmiTx> hdmiTx)
    : mHdmiTx(std::move(hdmiTx)),
      mCecVendorId(base::GetUintProperty<uint32_t>(kVendorIdProperty, kDefaultVendorId)),
      mDeathRecipient(AIBinder_DeathRecipient_new(serviceDied)) {}

void HdmiCec::serviceDied(void* cookie) {
    LOG(ERROR) << "CEC callback died";
    auto hdmiCec = static_cast<HdmiCec*>(cookie);
    std::lock_guard<std::mutex> lock(hdmiCec->mLock);
    hdmiCec->mCallback = nullptr;
}

ScopedAStatus HdmiCec::addLogicalAddress(CecLogicalAddress addr, Result* _aidl_return) {
    if (addr < CecLogicalAddress::TV || addr >= CecLogicalAddress::UNREGISTERED) {
        *_aidl_return = Result::FAILURE_INVALID_ARGS;
        return ScopedAStatus::ok();
    }

    std::lock_guard<std::mutex> lock(mLock);
    auto addresses = mLogicalAddresses;
    const auto address = static_cast<uint8_t>(addr);
    if (std::find(addresses.begin(), addresses.end(), address) == addresses.end()) {
        addresses.push_back(address);
    }

    if (addresses.size() > HDMITX_CEC_MAX_LOGICAL_ADDRESSES) {
        *_aidl_return = Result::FAILURE_BUSY;
    } else if (!mHdmiTx->setLogicalAddresses(addresses)) {
        *_aidl_return = Result::FAILURE_UNKNOWN;
    } else {
        mLogicalAddresses = std::move(addresses);
        *_aidl_return = Result::SUCCESS;
    }
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::clearLogicalAddress() {
    std::lock_guard<std::mutex> lock(mLock);
    mLogicalAddresses.clear();
    mHdmiTx->setLogicalAddresses(mLogicalAddresses);
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::enableAudioReturnChannel(int32_t portId __unused, bool enable __unused) {
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::getCecVersion(int32_t* _aidl_return) {
    *_aidl_return = kCecVersion;
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::getPhysicalAddress(int32_t* _aidl_return) {
    *_aidl_return = mHdmiTx->getPhysicalAddress();
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::getVendorId(int32_t* _aidl_return) {
    *_aidl_return = mCecVendorId;
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::sendMessage(const CecMessage& message, SendMessageResult* _aidl_return) {
    *_aidl_return = mHdmiTx->sendMessage(replaceInvalidPhysicalAddress(message));
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::setCallback(const std::shared_ptr<IHdmiCecCallback>& callback) {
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

ScopedAStatus HdmiCec::setLanguage(const std::string& language __unused) {
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::enableWakeupByOtp(bool value __unused) {
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::enableCec(bool value) {
    mHdmiTx->enableCec(value);
    return ScopedAStatus::ok();
}

ScopedAStatus HdmiCec::enableSystemCecControl(bool value) {
    mHdmiTx->enableSystemCecControl(value);
    return ScopedAStatus::ok();
}

CecMessage HdmiCec::replaceInvalidPhysicalAddress(const CecMessage& message) {
    std::lock_guard<std::mutex> lock(mLock);
    const uint16_t physicalAddress = mHdmiTx->getPhysicalAddress();
    if (physicalAddress != kInvalidPhysicalAddress) {
        mPhysicalAddress = physicalAddress;
    }

    CecMessage validMessage = message;
    if (hasPhysicalAddress(message) && message.body[1] == 0xff && message.body[2] == 0xff) {
        validMessage.body[1] = mPhysicalAddress >> 8;
        validMessage.body[2] = mPhysicalAddress & 0xff;
    }
    return validMessage;
}

void HdmiCec::handleMessage() {
    const auto message = mHdmiTx->receiveMessage();
    if (!message || message->body.empty()) {
        return;
    }

    std::lock_guard<std::mutex> lock(mLock);
    if (mCallback != nullptr) {
        mCallback->onCecMessage(*message);
    }
}

}  // namespace implementation
}  // namespace cec
}  // namespace hdmi
}  // namespace tv
}  // namespace hardware
}  // namespace android
