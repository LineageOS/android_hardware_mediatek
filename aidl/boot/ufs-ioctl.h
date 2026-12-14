//
// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#pragma once

#include <cstdint>

#define UFS_SDC_DEV "/dev/block/sdc"

namespace aidl::android::hardware::boot {
int ufs_ioctl_set_boot_part(int32_t in_slot);
};
