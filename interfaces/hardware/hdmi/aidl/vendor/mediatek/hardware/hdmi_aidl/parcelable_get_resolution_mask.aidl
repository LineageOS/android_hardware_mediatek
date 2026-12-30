/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

package vendor.mediatek.hardware.hdmi_aidl;

import vendor.mediatek.hardware.hdmi_aidl.EDID_t_AIDL;
import vendor.mediatek.hardware.hdmi_aidl.Result_AIDL;

@VintfStability
parcelable parcelable_get_resolution_mask {
    Result_AIDL result = Result_AIDL.OK;
    EDID_t_AIDL edid;
}
