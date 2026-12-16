/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdint.h>

#include <hardware/hardware.h>

// The id of this module
#define HWC_HARDWARE_MODULE_ID "hwcomposer"

// Name of the sensors device to open
#define HWC_HARDWARE_COMPOSER "composer"

// Shared by HWC1, HWC2 and HWC3
#define HWC_HEADER_VERSION 1

#define HWC_MODULE_API_VERSION_0_1 HARDWARE_MODULE_API_VERSION(0, 1)

#define HWC_DEVICE_API_VERSION_1_0 HARDWARE_DEVICE_API_VERSION_2(1, 0, HWC_HEADER_VERSION)
#define HWC_DEVICE_API_VERSION_1_1 HARDWARE_DEVICE_API_VERSION_2(1, 1, HWC_HEADER_VERSION)
#define HWC_DEVICE_API_VERSION_1_2 HARDWARE_DEVICE_API_VERSION_2(1, 2, HWC_HEADER_VERSION)
#define HWC_DEVICE_API_VERSION_1_3 HARDWARE_DEVICE_API_VERSION_2(1, 3, HWC_HEADER_VERSION)
#define HWC_DEVICE_API_VERSION_1_4 HARDWARE_DEVICE_API_VERSION_2(1, 4, HWC_HEADER_VERSION)
#define HWC_DEVICE_API_VERSION_1_5 HARDWARE_DEVICE_API_VERSION_2(1, 5, HWC_HEADER_VERSION)

#define HWC_DEVICE_API_VERSION_2_0 HARDWARE_DEVICE_API_VERSION_2(2, 0, HWC_HEADER_VERSION)

#define HWC_DEVICE_API_VERSION_3_0 HARDWARE_DEVICE_API_VERSION_2(3, 0, HWC_HEADER_VERSION)

typedef struct hwc_module {
    /**
     * Common methods of the hardware composer module.  This *must* be the first member of
     * hwc_module as users of this structure will cast a hw_module_t to
     * hwc_module pointer in contexts where it's known the hw_module_t references a
     * hwc_module.
     */
    struct hw_module_t common;
} hwc_module_t;

typedef void (*hwc_function_pointer_t)();
typedef void* hwc_callback_data_t;

typedef struct hwc_device {
    struct hw_device_t common;

    void (*getCapabilities)(struct hwc_device* device, uint32_t* outCount,
                            int32_t* out_capabilities);

    hwc_function_pointer_t (*getFunction)(struct hwc_device* device, int32_t descriptor);
} hwc_device_t;
