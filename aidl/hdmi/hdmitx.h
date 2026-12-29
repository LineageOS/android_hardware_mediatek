/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <linux/ioctl.h>
#include <linux/types.h>

#define HDMITX_DEVICE "/dev/hdmitx"
#define HDMITX_CEC_STATE "/sys/class/switch/cec_hdmi/state"
#define HDMITX_CEC_UEVENT "change@/devices/virtual/switch/cec_hdmi"

#define HDMITX_CEC_MAX_LOGICAL_ADDRESSES 3
#define HDMITX_CEC_MAX_OPERANDS 14
#define HDMITX_CEC_MAX_FRAME_SIZE 16
#define HDMITX_CEC_OPCODE_NONE 0xffff
#define HDMITX_CEC_COMMAND_GET_PENDING 0

struct hdmitx_cec_address_config {
    __u8 count;
    __u8 logical_addresses[HDMITX_CEC_MAX_LOGICAL_ADDRESSES];
    __u16 physical_address;
    __u16 service;
};

struct hdmitx_cec_rx_message {
    __u8 size;
    __u8 send_index;
    __u8 retransmit_count;
    __u32 tag;
    __u8 frame[HDMITX_CEC_MAX_FRAME_SIZE + 1];
};

struct hdmitx_cec_tx_result {
    __u32 tag;
    __u32 no_response;
};

struct hdmitx_cec_tx_message {
    __u32 tag;
    __u8 initiator;
    __u8 destination;
    __u16 opcode;
    __u8 operands[HDMITX_CEC_MAX_OPERANDS];
    __u32 operand_count;
    __u8 queued;
    struct hdmitx_cec_tx_result result;
};

struct hdmitx_cec_address {
    __u8 logical;
    __u16 physical;
};

struct hdmitx_cec_command {
    __u32 id;
    __u32 result;
};

#define HDMITX_CEC_SET_ADDRESSES _IOWR('H', 19, struct hdmitx_cec_address_config)
#define HDMITX_CEC_GET_MESSAGE _IOWR('H', 20, struct hdmitx_cec_rx_message)
#define HDMITX_CEC_SEND_MESSAGE _IOWR('H', 21, struct hdmitx_cec_tx_message)
#define HDMITX_CEC_ENABLE _IOWR('H', 22, __u32)
#define HDMITX_CEC_GET_ADDRESS _IOWR('H', 23, struct hdmitx_cec_address)
#define HDMITX_CEC_COMMAND _IOWR('H', 30, struct hdmitx_cec_command)
#define HDMITX_CEC_SYSTEM_CONTROL _IOWR('H', 39, __s32)
