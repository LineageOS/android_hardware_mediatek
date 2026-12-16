/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/graphics/composer3/BnComposer.h>
#include <aidl/android/hardware/graphics/composer3/BnComposerClient.h>

#include "hwcomposer3.h"

using namespace aidl::android::hardware::graphics;

ndk::ScopedAStatus toBinderStatus(int32_t res);

//=============================================================================
// AIDL to hwc3_xxxx_t
inline hwc3_display_t toHwc3Display(int64_t display_id) {
    return static_cast<hwc3_display_t>(display_id);
}

inline hwc3_layer_t toHwc3Layer(int64_t layer_id) {
    return static_cast<hwc3_layer_t>(layer_id);
}

inline hwc3_config_t toHwc3Config(int32_t config) {
    return static_cast<hwc3_config_t>(config);
}

//=============================================================================
// AIDL to hwc2_xxxx_t
// AIDL use int. we do not want to do bit operation for sign value, so keep it with legacy type.
inline uint8_t toComponentMask(composer3::FormatColorComponent& mask) {
    return static_cast<uint8_t>(mask);
}

// AIDL use int. we do not want to chage the type of map index, so keep it with legacy type.
inline uint32_t toHwc2ZOrder(const composer3::ZOrder& z_order) {
    return static_cast<uint32_t>(z_order.z);
}

int32_t getTransformHint(const std::vector<float>& matrix);

// int
// TODO remove it after adjust the interface
inline int32_t toHwc2MetadataKey(composer3::PerFrameMetadataKey key) {
    return static_cast<int32_t>(key);
}

//=============================================================================
// hwc3_xxxx_t to AIDL
inline int64_t fromHwc3DisplayToInt64(hwc3_display_t display) {
    return static_cast<int64_t>(display);
}

inline int32_t fromHwc3VsyncPeriodToInt32(hwc3_vsync_period_t period) {
    return static_cast<int32_t>(period);
}
