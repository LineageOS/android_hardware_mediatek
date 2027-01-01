/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_shell"

#include "composer_shell.h"

#include <string>

#include <android-base/logging.h>
#include <android/binder_manager.h>
#include <android/binder_process.h>
#include <binder/ProcessState.h>
#include <log/log.h>
#include <sched.h>

#ifdef HWC2_DEVICE
#include <hidl/HidlTransportSupport.h>
#include <hwbinder/ProcessState.h>
#endif

#define MAX_THREAD_NAME_LENGTH 15
#define DEFAULT_SERVICE_NAME "composer-service"

void setThreadName(const char* name) {
    std::string full_name(name);

    // remove the path
    size_t pos = full_name.find_last_of("/");
    if (pos != std::string::npos) {
        full_name.erase(0, pos + 1);
    }

    pos = full_name.find_last_of("@");
    size_t head_pos = full_name.find_last_of(".", pos);
    if (head_pos != std::string::npos) {
        head_pos += 1;
    } else {
        head_pos = 0;
    }
    std::string thread_name = full_name.substr(head_pos, MAX_THREAD_NAME_LENGTH);
    if (thread_name.empty()) {
        thread_name = std::string(DEFAULT_SERVICE_NAME).substr(0, MAX_THREAD_NAME_LENGTH);
    }
    pthread_setname_np(pthread_self(), thread_name.c_str());
}

int main(int argc, char** argv) {
    ALOGI("HWC3 starting up...");

    // same as SF main thread
    struct sched_param param = {0};
    param.sched_priority = 2;
    if (sched_setscheduler(0, SCHED_FIFO | SCHED_RESET_ON_FORK, &param) != 0) {
        ALOGE("Couldn't set SCHED_FIFO: %d", errno);
    }

#ifdef HWC2_DEVICE
    android::ProcessState::initWithDriver("/dev/vndbinder");
    android::ProcessState::self()->setThreadPoolMaxThreadCount(4);
    android::ProcessState::self()->startThreadPool();

    android::hardware::configureRpcThreadpool(4, false);
    android::hardware::ProcessState::self()->startThreadPool();
#endif

    ABinderProcess_setThreadPoolMaxThreadCount(4);
    ABinderProcess_startThreadPool();
    if (argc > 0) {
        setThreadName(argv[0]);
    } else {
        setThreadName(DEFAULT_SERVICE_NAME);
    }

    auto composer = ndk::SharedRefBase::make<ComposerShell>();
    if (composer == nullptr) {
        ALOGE("failed to create ComposerShell");
        return EXIT_FAILURE;
    }

#if AIDL_VERSION_MINOR >= 3
    if (const int32_t status = composer->getInitStatus(); status != 0) {
        ALOGE("failed to initialize MediaTek hwcomposer: %d", status);
        return EXIT_FAILURE;
    }
#endif

    const std::string instance = std::string() + ComposerShell::descriptor + "/default";
    binder_status_t status =
            AServiceManager_addService(composer->asBinder().get(), instance.c_str());
    if (status != STATUS_OK) {
        ALOGE("failed to add service");
        return EXIT_FAILURE;
    }

    ABinderProcess_joinThreadPool();

    return EXIT_FAILURE;
}
