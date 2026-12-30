/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

package vendor.mediatek.hardware.hdmi_aidl;

import vendor.mediatek.hardware.hdmi_aidl.Result_AIDL;

@VintfStability
parcelable parcelable_get_auto_disp_mode {
    Result_AIDL result = Result_AIDL.OK;
    int mode;
}
