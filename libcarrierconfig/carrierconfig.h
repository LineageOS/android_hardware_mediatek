//
// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#pragma once

enum {
    RFX_STATUS_KEY_CONFIG_DEVICE_VOLTE_AVAILABLE = 126,
    RFX_STATUS_KEY_CONFIG_DEVICE_VT_AVAILABLE = 127,
    RFX_STATUS_KEY_CONFIG_DEVICE_WFC_AVAILABLE = 128,
    RFX_STATUS_KEY_CONFIG_DEVICE_VONR_AVAILABLE = 129,
    RFX_STATUS_KEY_CONFIG_DEVICE_VINR_AVAILABLE = 130,
};

typedef struct CarrierConfigValueStruct {
    int key;
    char* value;
} CarrierConfigValue;

int getStartIndex(const char* mccmnc);
unsigned int getKeyCount(const char* mccmnc);
int getValuesByMccMnc(const char* mccmnc, CarrierConfigValue* data);
