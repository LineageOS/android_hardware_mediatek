/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */
///////////////////////////////////////////////////////////////////////////////
// THIS FILE IS IMMUTABLE. DO NOT EDIT IN ANY CASE.                          //
///////////////////////////////////////////////////////////////////////////////

// This file is a snapshot of an AIDL file. Do not edit it manually. There are
// two cases:
// 1). this is a frozen version file - do not edit this in any case.
// 2). this is a 'current' file. If you make a backwards compatible change to
//     the interface (from the latest frozen version), the build system will
//     prompt you to update this file with `m <name>-update-api`.
//
// You must not make a backward incompatible change to any AIDL file built
// with the aidl_interface module type with versions property set. The module
// type is used to build AIDL files in a way that they can be used across
// independently updatable components of the system. If a device is shipped
// with such a backward incompatible change, it has a high risk of breaking
// later when a module using the interface is updated, e.g., Mainline modules.

package vendor.mediatek.hardware.hdmi_aidl;
@VintfStability
interface IMtkHdmiService_AIDL {
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL enable_hdcp(in boolean enable);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL enable_hdmi(in boolean enable);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL enable_hdmi_hdr(in boolean enable);
  vendor.mediatek.hardware.hdmi_aidl.parcelable_get_auto_disp_mode get_auto_disp_mode();
  vendor.mediatek.hardware.hdmi_aidl.parcelable_get_resolution_mask get_resolution_mask();
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL setEDIDInfo(in vendor.mediatek.hardware.hdmi_aidl.EDID_t_AIDL edid);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL setEDIDInfoMore(in vendor.mediatek.hardware.hdmi_aidl.EDID_More_t_AIDL edid);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL setHdmiModeValues(in int mode, in int value);
  void setHdmiSettingsCallback(in vendor.mediatek.hardware.hdmi_aidl.IMtkHdmiCallback_AIDL callback);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL set_allm_mode(in int mode);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL set_auto_mode(in boolean enable);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL set_color_depth(in int colorDepth);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL set_color_format(in int colorFormat);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL set_mode_type(in int type);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL set_qms_mode(in int mode);
  vendor.mediatek.hardware.hdmi_aidl.Result_AIDL set_video_resolution(in int resolution);
  vendor.mediatek.hardware.hdmi_aidl.parcelable_get_hdmi_mode_values getHdmiModeValues(in int mode);
}
