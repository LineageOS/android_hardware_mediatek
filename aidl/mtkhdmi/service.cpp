/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "vendor.mediatek.hardware.hdmi_aidl-service.mediatek"

#include <android-base/logging.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>

#include "MtkHdmiService.h"

using ::aidl::vendor::mediatek::hardware::hdmi_aidl::MtkHdmiService;

int main() {
    ABinderProcess_setThreadPoolMaxThreadCount(0);
    ABinderProcess_startThreadPool();

    const auto service = ndk::SharedRefBase::make<MtkHdmiService>();
    const std::string instance = std::string() + MtkHdmiService::descriptor + "/default";
    CHECK_EQ(AServiceManager_addService(service->asBinder().get(), instance.c_str()), STATUS_OK);

    service->handleEvents();
    return EXIT_FAILURE;
}
