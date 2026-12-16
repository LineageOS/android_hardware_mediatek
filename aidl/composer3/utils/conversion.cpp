/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_shell"

#include "conversion.h"

#include <log/log.h>
#include <cmath>

ndk::ScopedAStatus toBinderStatus(int32_t res) {
    if (res != 0) {
        return ndk::ScopedAStatus::fromServiceSpecificError(res);
    }
    return ndk::ScopedAStatus::ok();
}

int32_t getTransformHint(const std::vector<float>& array) {
    const size_t MATRIX_SIZE = 4 * 4;
    if (array.size() < MATRIX_SIZE) {
        ALOGW("%s: try to get a hint from an invalid transform, array size: %zu", __func__,
              array.size());
        return HAL_COLOR_TRANSFORM_ARBITRARY_MATRIX;
    }

    int32_t hint = HAL_COLOR_TRANSFORM_IDENTITY;
    for (size_t i = 0; i < MATRIX_SIZE; i++) {
        if (i == 0 || i == 5 || i == 10 || i == 15) {
            if (array[i] != 1.0f) {
                hint = HAL_COLOR_TRANSFORM_ARBITRARY_MATRIX;
                break;
            }
        } else {
            if (array[i] != 0.0f) {
                hint = HAL_COLOR_TRANSFORM_ARBITRARY_MATRIX;
                break;
            }
        }
    }
    return hint;
}
