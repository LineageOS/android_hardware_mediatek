#
# Copyright (C) 2026 The LineageOS Project
#
# SPDX-License-Identifier: Apache-2.0
#

MTK_NON_5G_PLATFORMS := mt6761 mt6765 mt6768 mt6779 mt6781 mt6785 mt6789
MTK_NON_MULTISTA_PLATFORMS := mt6761 mt6765 mt6768 mt6781 mt6785 mt6789 mt6833 mt6835 mt6855 mt6858 mt8168 mt8169 mt8188 mt8696
MTK_NON_6GHZ_PLATFORMS := $(MTK_NON_MULTISTA_PLATFORMS) mt6779 mt6853 mt6873 mt6875 mt6877 mt6883 mt6885 mt6889 mt6891 mt6893
MTK_NON_CONNAC3_PLATFORMS := $(MTK_NON_6GHZ_PLATFORMS) mt6878 mt6879 mt6886 mt6895 mt6897 mt6899 mt6983

PRODUCT_PACKAGES += \
    MssiDeviceAsWebcamOverlay \
    MssiFrameworkOverlay \
    MssiNetworkStackOverlay \
    MssiWifiOverlay

ifeq ($(ENABLE_VENDOR_RIL_SERVICE), true)
PRODUCT_PACKAGES += \
    MssiFrameworkTelephonyOverlay \
    MssiTelephonyOverlay

PRODUCT_PACKAGES_ENG += \
    MssiCarrierConfigOverlay

ifeq (,$(filter $(TARGET_BOARD_PLATFORM),$(MTK_NON_5G_PLATFORMS)))
PRODUCT_PACKAGES += \
    MssiFrameworkTelephony5gOverlay
endif
endif

ifeq (,$(filter $(TARGET_BOARD_PLATFORM),$(MTK_NON_MULTISTA_PLATFORMS)))
PRODUCT_PACKAGES += \
    MssiWifiMultiStaOverlay

ifeq (,$(filter $(TARGET_BOARD_PLATFORM),$(MTK_NON_6GHZ_PLATFORMS)))
PRODUCT_PACKAGES += \
    MssiWifi6gOverlay
endif

ifeq (,$(filter $(TARGET_BOARD_PLATFORM),$(MTK_NON_CONNAC3_PLATFORMS)))
PRODUCT_PACKAGES += \
    MssiWifiConnac3ChipsetOverlay
endif
endif

ifneq ($(call math_gt_or_eq,$(BOARD_SHIPPING_API_LEVEL),34),)
PRODUCT_PACKAGES += \
    MssiWifiQoSOverlay
endif

ifneq ($(call math_gt_or_eq,$(BOARD_SHIPPING_API_LEVEL),202504),)
PRODUCT_PACKAGES += \
    MssiWifiCountryOverlay \
    MssiWifiOweOverlay
endif
