/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

package vendor.mediatek.hardware.hdmi_aidl;

@VintfStability
interface IMtkHdmiCallback_AIDL {
    oneway void onHdmiSettingsChange(in int mode, in int value);
}
