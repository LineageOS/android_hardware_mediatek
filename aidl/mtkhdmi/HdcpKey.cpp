/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "vendor.mediatek.hardware.hdmi_aidl-service.mediatek"

#include "HdcpKey.h"

#include <android-base/logging.h>
#include <android-base/unique_fd.h>
#include <fcntl.h>
#include <sys/ioctl.h>

#include <algorithm>

namespace aidl {
namespace vendor {
namespace mediatek {
namespace hardware {
namespace hdmi_aidl {

using ::android::base::unique_fd;

namespace {

template <typename T>
bool callTee(const unique_fd& fd, int request, T* arg) {
    tee_ioctl_buf_data data = {
            .buf_ptr = reinterpret_cast<uintptr_t>(arg),
            .buf_len = sizeof(T),
    };
    if (ioctl(fd.get(), request, &data) < 0) {
        PLOG(ERROR) << "Failed to call the TEE";
        return false;
    }
    if (arg->ret != 0) {
        LOG(ERROR) << "TEE returned 0x" << std::hex << arg->ret;
        return false;
    }
    return true;
}

}  // namespace

bool installHdcpKey() {
    unique_fd fd(open(kTeeDevice, O_RDWR | O_CLOEXEC));
    if (!fd.ok()) {
        PLOG(ERROR) << "Failed to open " << kTeeDevice;
        return false;
    }

    tee_ioctl_open_session_arg openArg = {.clnt_login = TEE_IOCTL_LOGIN_PUBLIC};
    std::copy(kTeeHdmiUuid.begin(), kTeeHdmiUuid.end(), openArg.uuid);
    if (!callTee(fd, TEE_IOC_OPEN_SESSION, &openArg)) {
        return false;
    }

    tee_ioctl_invoke_arg invokeArg = {.func = kTeeInstallHdcpKey, .session = openArg.session};
    const bool installed = callTee(fd, TEE_IOC_INVOKE, &invokeArg);

    tee_ioctl_close_session_arg closeArg = {.session = openArg.session};
    ioctl(fd.get(), TEE_IOC_CLOSE_SESSION, &closeArg);
    return installed;
}

}  // namespace hdmi_aidl
}  // namespace hardware
}  // namespace mediatek
}  // namespace vendor
}  // namespace aidl
