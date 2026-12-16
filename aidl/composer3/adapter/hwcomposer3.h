/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <hardware/hardware.h>

#include "hwc_module_def.h"

typedef uint64_t hwc3_display_t;
typedef uint64_t hwc3_layer_t;
typedef uint32_t hwc3_config_t;
typedef uint32_t hwc3_vsync_period_t;

// TODO remove it after change the interface
enum {
    HWC3_CALLBACK_INVALID = 0,
    HWC3_CALLBACK_HOTPLUG = 1,
    HWC3_CALLBACK_REFRESH = 2,
    HWC3_CALLBACK_VSYNC = 3,
    HWC3_CALLBACK_VSYNC_2_4 = 4,
    HWC3_CALLBACK_VSYNC_PERIOD_TIMING_CHANGED = 5,
    HWC3_CALLBACK_SEAMLESS_POSSIBLE = 6,
    HWC3_CALLBACK_REFRESH_RATE_CHANGED_DEBUG = 7,
};
