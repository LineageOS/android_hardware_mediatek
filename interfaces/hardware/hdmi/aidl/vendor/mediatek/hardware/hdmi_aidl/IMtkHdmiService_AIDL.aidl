/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

package vendor.mediatek.hardware.hdmi_aidl;

import vendor.mediatek.hardware.hdmi_aidl.EDID_More_t_AIDL;
import vendor.mediatek.hardware.hdmi_aidl.EDID_t_AIDL;
import vendor.mediatek.hardware.hdmi_aidl.IMtkHdmiCallback_AIDL;
import vendor.mediatek.hardware.hdmi_aidl.Result_AIDL;
import vendor.mediatek.hardware.hdmi_aidl.parcelable_get_auto_disp_mode;
import vendor.mediatek.hardware.hdmi_aidl.parcelable_get_hdmi_mode_values;
import vendor.mediatek.hardware.hdmi_aidl.parcelable_get_resolution_mask;

@VintfStability
interface IMtkHdmiService_AIDL {
    Result_AIDL enable_hdcp(in boolean enable);
    Result_AIDL enable_hdmi(in boolean enable);
    Result_AIDL enable_hdmi_hdr(in boolean enable);
    parcelable_get_auto_disp_mode get_auto_disp_mode();
    parcelable_get_resolution_mask get_resolution_mask();
    Result_AIDL setEDIDInfo(in EDID_t_AIDL edid);
    Result_AIDL setEDIDInfoMore(in EDID_More_t_AIDL edid);
    Result_AIDL setHdmiModeValues(in int mode, in int value);
    void setHdmiSettingsCallback(in IMtkHdmiCallback_AIDL callback);
    Result_AIDL set_allm_mode(in int mode);
    Result_AIDL set_auto_mode(in boolean enable);
    Result_AIDL set_color_depth(in int colorDepth);
    Result_AIDL set_color_format(in int colorFormat);
    Result_AIDL set_mode_type(in int type);
    Result_AIDL set_qms_mode(in int mode);
    Result_AIDL set_video_resolution(in int resolution);
    parcelable_get_hdmi_mode_values getHdmiModeValues(in int mode);
}
