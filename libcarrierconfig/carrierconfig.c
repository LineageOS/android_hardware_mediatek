//
// SPDX-FileCopyrightText: The LineageOS Project
// SPDX-License-Identifier: Apache-2.0
//

#include <stdlib.h>
#include <string.h>

#include "carrierconfig.h"

/*
 * Advertise IMS capabilities for all carriers.
 * Leave carrier-specific availability to AOSP CarrierConfig.
 */
static const CarrierConfigValue carrierConfigData[] = {
        {RFX_STATUS_KEY_CONFIG_DEVICE_VOLTE_AVAILABLE, "1"},
        {RFX_STATUS_KEY_CONFIG_DEVICE_VT_AVAILABLE, "1"},
        {RFX_STATUS_KEY_CONFIG_DEVICE_WFC_AVAILABLE, "1"},
        {RFX_STATUS_KEY_CONFIG_DEVICE_VONR_AVAILABLE, "1"},
        {RFX_STATUS_KEY_CONFIG_DEVICE_VINR_AVAILABLE, "1"},
};

#define KEY_COUNT (sizeof(carrierConfigData) / sizeof(carrierConfigData[0]))

int getStartIndex(const char* mccmnc) {
    (void)mccmnc;
    return 0;
}

unsigned int getKeyCount(const char* mccmnc) {
    (void)mccmnc;
    return KEY_COUNT;
}

int getValuesByMccMnc(const char* mccmnc, CarrierConfigValue* data) {
    (void)mccmnc;

    if (data == NULL) {
        return 0;
    }

    for (unsigned int i = 0; i < KEY_COUNT; i++) {
        data[i].key = carrierConfigData[i].key;
        data[i].value = strdup(carrierConfigData[i].value);
    }

    return KEY_COUNT;
}
