//
// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#include <android-base/logging.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/types.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstdint>

#include "ufs-bsg.h"
#include "ufs-ioctl.h"

/* Copied from MediaTek 4.19 kernel include/scsi/ufs/ufs-mtk-ioctl.h */
#define UFS_IOCTL_QUERY 0x5388

struct ufs_ioctl_query_data {
    __u32 opcode;
    __u8 idn;
    __u8 idx;
    __u16 buf_byte;
    __u8* buf_ptr;
};

namespace aidl::android::hardware::boot {

int ufs_ioctl_set_boot_part(int32_t in_slot) {
    __u32 boot_lun_id = (in_slot == 1) ? 2 : 1;
    struct ufs_ioctl_query_data idata = {};
    int fd, ret = 0;

    fd = open(UFS_SDC_DEV, O_RDWR);
    if (fd < 0) {
        ret = errno;
        LOG(ERROR) << "Failed to open " UFS_SDC_DEV ": " << strerror(ret);
        return ret;
    }

    idata.opcode = QUERY_REQ_OP_WRITE_ATTR;
    idata.idn = QUERY_ATTR_IDN_BOOT_LU_EN;
    idata.idx = 0;
    idata.buf_byte = sizeof(boot_lun_id);
    idata.buf_ptr = reinterpret_cast<__u8*>(&boot_lun_id);

    if (ioctl(fd, UFS_IOCTL_QUERY, &idata) < 0) {
        ret = errno;
        LOG(ERROR) << "Failed to set UFS boot LUN via " UFS_SDC_DEV ": " << strerror(ret);
    }

    close(fd);
    return ret;
}

};  // namespace aidl::android::hardware::boot
