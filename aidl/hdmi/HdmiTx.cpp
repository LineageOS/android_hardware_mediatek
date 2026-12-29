/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "android.hardware.tv.hdmi-service.mediatek"

#include "HdmiTx.h"

#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/strings.h>
#include <cutils/uevent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>

#include <algorithm>
#include <array>
#include <string>

#include "hdmitx.h"

namespace android {
namespace hardware {
namespace tv {
namespace hdmi {

using ::aidl::android::hardware::tv::hdmi::cec::CecLogicalAddress;
using ::android::base::ReadFileToString;
using ::android::base::Trim;

HdmiTx::HdmiTx()
    : mDeviceFd(open(HDMITX_DEVICE, O_RDWR | O_CLOEXEC)),
      mEventFd(uevent_open_socket(kEventSocketSize, true)) {
    if (!mDeviceFd.ok()) {
        PLOG(FATAL) << "Failed to open " << HDMITX_DEVICE;
    }
    if (!mEventFd.ok()) {
        PLOG(FATAL) << "Failed to open the uevent socket";
    }

    enableCec(true);
    receiveMessage();
}

bool HdmiTx::isConnected() const {
    std::string state;
    if (!ReadFileToString(HDMITX_CEC_STATE, &state)) {
        PLOG(ERROR) << "Failed to read " << HDMITX_CEC_STATE;
        return false;
    }
    return Trim(state) != "0";
}

uint16_t HdmiTx::getPhysicalAddress() const {
    hdmitx_cec_address address = {};
    if (ioctl(mDeviceFd.get(), HDMITX_CEC_GET_ADDRESS, &address) < 0) {
        PLOG(ERROR) << "Failed to get the physical address";
        return kInvalidPhysicalAddress;
    }
    return address.physical != 0 ? address.physical : kInvalidPhysicalAddress;
}

void HdmiTx::enableCec(bool enable) {
    if (ioctl(mDeviceFd.get(), HDMITX_CEC_ENABLE, enable) < 0) {
        PLOG(ERROR) << "Failed to set CEC to " << enable;
    }
}

void HdmiTx::enableSystemCecControl(bool enable) {
    if (ioctl(mDeviceFd.get(), HDMITX_CEC_SYSTEM_CONTROL, enable) < 0) {
        PLOG(ERROR) << "Failed to set system CEC control to " << enable;
    }
}

bool HdmiTx::setLogicalAddresses(const std::vector<uint8_t>& addresses) {
    hdmitx_cec_address_config config = {
            .count = static_cast<uint8_t>(addresses.size()),
            .physical_address = getPhysicalAddress(),
    };
    std::copy(addresses.begin(), addresses.end(), config.logical_addresses);

    if (ioctl(mDeviceFd.get(), HDMITX_CEC_SET_ADDRESSES, &config) < 0) {
        PLOG(ERROR) << "Failed to set the logical addresses";
        return false;
    }
    return true;
}

SendMessageResult HdmiTx::sendMessage(const CecMessage& message) {
    std::lock_guard<std::mutex> lock(mSendLock);

    hdmitx_cec_tx_message request = {
            .tag = ++mMessageTag,
            .initiator = static_cast<uint8_t>(message.initiator),
            .destination = static_cast<uint8_t>(message.destination),
            .opcode = HDMITX_CEC_OPCODE_NONE,
    };
    if (!message.body.empty()) {
        request.opcode = message.body[0];
        request.operand_count = std::min<size_t>(message.body.size() - 1, HDMITX_CEC_MAX_OPERANDS);
        std::copy_n(message.body.begin() + 1, request.operand_count, request.operands);
    }

    if (ioctl(mDeviceFd.get(), HDMITX_CEC_SEND_MESSAGE, &request) < 0) {
        PLOG(ERROR) << "Failed to send a CEC message";
        return SendMessageResult::FAIL;
    }
    if (!request.queued) {
        LOG(ERROR) << "The driver rejected a CEC message";
        return SendMessageResult::FAIL;
    }
    return request.result.no_response ? SendMessageResult::NACK : SendMessageResult::SUCCESS;
}

std::optional<CecMessage> HdmiTx::receiveMessage() {
    hdmitx_cec_command command = {.id = HDMITX_CEC_COMMAND_GET_PENDING};
    if (ioctl(mDeviceFd.get(), HDMITX_CEC_COMMAND, &command) < 0 || !command.result) {
        return std::nullopt;
    }

    hdmitx_cec_rx_message response = {};
    if (ioctl(mDeviceFd.get(), HDMITX_CEC_GET_MESSAGE, &response) < 0) {
        PLOG(ERROR) << "Failed to receive a CEC message";
        return std::nullopt;
    }

    const size_t size = std::clamp<size_t>(response.size, 1, HDMITX_CEC_MAX_FRAME_SIZE);
    CecMessage message;
    message.initiator = static_cast<CecLogicalAddress>(response.frame[0] >> 4);
    message.destination = static_cast<CecLogicalAddress>(response.frame[0] & 0xf);
    message.body.assign(response.frame + 1, response.frame + size);
    return message;
}

void HdmiTx::handleEvents(const std::function<void(Event)>& handler) {
    std::array<char, kEventBufferSize> buffer;
    pollfd pollFd = {.fd = mEventFd.get(), .events = POLLIN};
    bool overflowed = false;

    while (true) {
        if (poll(&pollFd, 1, overflowed ? kOverflowTimeoutMs : -1) == 0) {
            overflowed = false;
            handler(Event::MESSAGE_RECEIVED);
            continue;
        }

        const ssize_t size =
                uevent_kernel_multicast_recv(mEventFd.get(), buffer.data(), buffer.size() - 1);
        if (size <= 0) {
            if (size < 0 && errno == ENOBUFS) {
                LOG(WARNING) << "Missed uevents";
                overflowed = true;
            }
            continue;
        }
        buffer[size] = '\0';
        if (strcmp(buffer.data(), HDMITX_CEC_UEVENT) != 0) {
            continue;
        }

        const char* const end = buffer.data() + size;
        for (const char* entry = buffer.data(); entry < end; entry += strlen(entry) + 1) {
            int state;
            if (sscanf(entry, "SWITCH_STATE=%d", &state) == 1) {
                handler(static_cast<Event>(state));
            }
        }
    }
}

}  // namespace hdmi
}  // namespace tv
}  // namespace hardware
}  // namespace android
