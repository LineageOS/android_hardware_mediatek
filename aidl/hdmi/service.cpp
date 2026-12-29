/*
 * SPDX-FileCopyrightText: 2022 The Android Open Source Project
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "android.hardware.tv.hdmi-service.mediatek"

#include <android-base/logging.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

#include "HdmiCec.h"
#include "HdmiConnection.h"
#include "HdmiTx.h"

using android::hardware::tv::hdmi::HdmiTx;
using android::hardware::tv::hdmi::cec::implementation::HdmiCec;
using android::hardware::tv::hdmi::connection::implementation::HdmiConnection;

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(1);
    ABinderProcess_startThreadPool();

    auto hdmiTx = std::make_shared<HdmiTx>();

    auto hdmiCec = ndk::SharedRefBase::make<HdmiCec>(hdmiTx);
    const std::string cecInstance = std::string() + HdmiCec::descriptor + "/default";
    CHECK_EQ(AServiceManager_addService(hdmiCec->asBinder().get(), cecInstance.c_str()), STATUS_OK);

    auto hdmiConnection = ndk::SharedRefBase::make<HdmiConnection>(hdmiTx);
    const std::string connectionInstance = std::string() + HdmiConnection::descriptor + "/default";
    CHECK_EQ(AServiceManager_addService(hdmiConnection->asBinder().get(),
                                        connectionInstance.c_str()),
             STATUS_OK);

    hdmiTx->handleEvents([&](HdmiTx::Event event) {
        switch (event) {
            case HdmiTx::Event::DISCONNECTED:
                hdmiConnection->handleHotplug(false);
                break;
            case HdmiTx::Event::CONNECTED:
                hdmiConnection->handleHotplug(true);
                break;
            case HdmiTx::Event::MESSAGE_RECEIVED:
                hdmiCec->handleMessage();
                break;
            default:
                break;
        }
    });
    return 0;
}
