/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/graphics/composer3/BnComposer.h>
#include <aidl/android/hardware/graphics/composer3/BnComposerClient.h>

#include "hwcomposer3.h"

using namespace aidl::android::hardware::graphics;

typedef enum {
#if AIDL_VERSION_MINOR >= 4
    // MediaTek's 3.4 module uses a different descriptor table.
    HWC3_FUNCTION_INVALID = 0,
    HWC3_FUNCTION_ACCEPT_DISPLAY_CHANGES = 1,
    HWC3_FUNCTION_CREATE_LAYER = 2,
    HWC3_FUNCTION_CREATE_VIRTUAL_DISPLAY = 3,
    HWC3_FUNCTION_DESTROY_LAYER = 4,
    HWC3_FUNCTION_DESTROY_VIRTUAL_DISPLAY = 5,
    HWC3_FUNCTION_DUMP = 6,
    HWC3_FUNCTION_GET_ACTIVE_CONFIG = 7,
    HWC3_FUNCTION_GET_CHANGED_COMPOSITION_TYPES = 8,
    HWC3_FUNCTION_GET_CLIENT_TARGET_SUPPORT = 9,
    HWC3_FUNCTION_GET_COLOR_MODES = 10,
    HWC3_FUNCTION_GET_DISPLAY_ATTRIBUTE = 11,
    HWC3_FUNCTION_GET_DISPLAY_CONFIGS = 12,
    HWC3_FUNCTION_GET_DISPLAY_NAME = 13,
    HWC3_FUNCTION_GET_DISPLAY_REQUESTS = 14,
    HWC3_FUNCTION_GET_DISPLAY_TYPE = 15,
    HWC3_FUNCTION_GET_DOZE_SUPPORT = 16,
    HWC3_FUNCTION_GET_HDR_CAPABILITIES = 17,
    HWC3_FUNCTION_GET_MAX_VIRTUAL_DISPLAY_COUNT = 18,
    HWC3_FUNCTION_GET_RELEASE_FENCES = 19,
    HWC3_FUNCTION_PRESENT_DISPLAY = 20,
    HWC3_FUNCTION_REGISTER_CALLBACK = 21,
    HWC3_FUNCTION_SET_ACTIVE_CONFIG = 22,
    HWC3_FUNCTION_SET_CLIENT_TARGET = 23,
    HWC3_FUNCTION_SET_COLOR_MODE = 24,
    HWC3_FUNCTION_SET_COLOR_TRANSFORM = 25,
    HWC3_FUNCTION_SET_POWER_MODE = 27,
    HWC3_FUNCTION_SET_VSYNC_ENABLED = 28,
    HWC3_FUNCTION_VALIDATE_DISPLAY = 29,
    HWC3_FUNCTION_GET_PER_FRAME_METADATA_KEYS = 30,
    HWC3_FUNCTION_SET_READBACK_BUFFER = 31,
    HWC3_FUNCTION_GET_READBACK_BUFFER_ATTRIBUTES = 32,
    HWC3_FUNCTION_GET_READBACK_BUFFER_FENCE = 33,
    HWC3_FUNCTION_GET_RENDER_INTENTS = 34,
    HWC3_FUNCTION_SET_COLOR_MODE_WITH_RENDER_INTENT = 35,
    HWC3_FUNCTION_GET_DATASPACE_SATURATION_MATRIX = 36,
    HWC3_FUNCTION_GET_DISPLAY_IDENTIFICATION_DATA = 37,
    HWC3_FUNCTION_GET_DISPLAY_CAPABILITIES = 38,
    HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLING_ATTRIBUTES = 39,
    HWC3_FUNCTION_SET_DISPLAYED_CONTENT_SAMPLING_ENABLED = 40,
    HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLE = 41,
    HWC3_FUNCTION_GET_DISPLAY_BRIGHTNESS_SUPPORT = 42,
    HWC3_FUNCTION_SET_DISPLAY_BRIGHTNESS = 43,
    HWC3_FUNCTION_GET_DISPLAY_CONNECTION_TYPE = 44,
    HWC3_FUNCTION_GET_DISPLAY_VSYNC_PERIOD = 45,
    HWC3_FUNCTION_SET_ACTIVE_CONFIG_WITH_CONSTRAINTS = 46,
    HWC3_FUNCTION_SET_AUTO_LOW_LATENCY_MODE = 47,
    HWC3_FUNCTION_GET_SUPPORTED_CONTENT_TYPES = 48,
    HWC3_FUNCTION_SET_CONTENT_TYPE = 49,
    HWC3_FUNCTION_GET_CLIENT_TARGET_PROPERTY = 50,
    HWC3_FUNCTION_SET_HWC_VERSION = 51,
    HWC3_FUNCTION_SET_LAYER_COMMAND = 52,
    HWC3_FUNCTION_UPDATE_ADDITIONAL_PARAMETER = 53,
    HWC3_FUNCTION_SET_BOOT_DISPLAY_CONFIG = 54,
    HWC3_FUNCTION_CLEAR_BOOT_DISPLAY_CONFIG = 55,
    HWC3_FUNCTION_GET_PREFERRED_BOOT_DISPLAY_CONFIG = 56,
    HWC3_FUNCTION_GET_DISPLAY_DECORATION_SUPPORT = 58,
    HWC3_FUNCTION_SET_IDLE_TIMER_ENABLED = 59,
    HWC3_FUNCTION_GET_DISPLAY_PHYSICAL_ORIENTATION = 60,
    HWC3_FUNCTION_SET_EXPECTED_PRESENT_TIME = 61,
    HWC3_FUNCTION_GET_CLIENT_TARGET_PROPERTY_WITH_BRIGHTNESS = 62,
    HWC3_FUNCTION_CREATE_LAYER_WITH_CACHE_SIZE = 63,
    HWC3_FUNCTION_CREATE_VIRTUAL_DISPLAY_WITH_CACHE_SIZE = 64,
    HWC3_FUNCTION_SET_OUTPUT_BUFFER_WITH_SLOT = 65,
    HWC3_FUNCTION_SET_CLIENT_TARGET_CACHE_SIZE = 66,
    HWC3_FUNCTION_SET_CLIENT_TARGET_WITH_SLOT = 67,
    HWC3_FUNCTION_FLUSH_COMMAND = 68,
    HWC3_FUNCTION_GET_OVERLAY_SUPPORT = 69,
    HWC3_FUNCTION_GET_HDR_CONVERSION_CAPABILITIES = 70,
    HWC3_FUNCTION_SET_HDR_CONVERSION_STRATEGY = 71,
    HWC3_FUNCTION_SET_REFRESH_RATE_CHANGED_CALLBACK_DEBUG_ENABLED = 72,
    HWC3_FUNCTION_GET_DISPLAY_CONFIGURATIONS = 73,
    HWC3_FUNCTION_NOTIFY_EXPECTED_PRESENT = 74,
    HWC3_FUNCTION_CREATE_LAYER_BATCH_COMMAND = 75,
    HWC3_FUNCTION_GET_MAX_LAYER_PICTURE_PROFILES = 76,
    HWC3_FUNCTION_START_HDCP_NEGOTIATION = 78,
    HWC3_FUNCTION_GET_LUTS = 79,
    HWC3_FUNCTION_MAX_NUM,
#else
    // HWC2.1
    HWC3_FUNCTION_INVALID = 0,
    HWC3_FUNCTION_ACCEPT_DISPLAY_CHANGES,
    HWC3_FUNCTION_CREATE_LAYER,
    HWC3_FUNCTION_CREATE_VIRTUAL_DISPLAY,
    HWC3_FUNCTION_DESTROY_LAYER,
    HWC3_FUNCTION_DESTROY_VIRTUAL_DISPLAY,
    HWC3_FUNCTION_DUMP,
    HWC3_FUNCTION_GET_ACTIVE_CONFIG,
    HWC3_FUNCTION_GET_CHANGED_COMPOSITION_TYPES,
    HWC3_FUNCTION_GET_CLIENT_TARGET_SUPPORT,
    HWC3_FUNCTION_GET_COLOR_MODES,
    HWC3_FUNCTION_GET_DISPLAY_ATTRIBUTE,
    HWC3_FUNCTION_GET_DISPLAY_CONFIGS,
    HWC3_FUNCTION_GET_DISPLAY_NAME,
    HWC3_FUNCTION_GET_DISPLAY_REQUESTS,
    HWC3_FUNCTION_GET_DISPLAY_TYPE,
    HWC3_FUNCTION_GET_DOZE_SUPPORT,
    HWC3_FUNCTION_GET_HDR_CAPABILITIES,
    HWC3_FUNCTION_GET_MAX_VIRTUAL_DISPLAY_COUNT,
    HWC3_FUNCTION_GET_RELEASE_FENCES,
    HWC3_FUNCTION_PRESENT_DISPLAY,
    HWC3_FUNCTION_REGISTER_CALLBACK,
    HWC3_FUNCTION_SET_ACTIVE_CONFIG,
    HWC3_FUNCTION_SET_CLIENT_TARGET,
    HWC3_FUNCTION_SET_COLOR_MODE,
    HWC3_FUNCTION_SET_COLOR_TRANSFORM,
    HWC3_FUNCTION_SET_CURSOR_POSITION,
    HWC3_FUNCTION_SET_LAYER_BLEND_MODE,
    HWC3_FUNCTION_SET_LAYER_BUFFER,
    HWC3_FUNCTION_SET_LAYER_COLOR,
    HWC3_FUNCTION_SET_LAYER_COMPOSITION_TYPE,
    HWC3_FUNCTION_SET_LAYER_DATASPACE,
    HWC3_FUNCTION_SET_LAYER_DISPLAY_FRAME,
    HWC3_FUNCTION_SET_LAYER_PLANE_ALPHA,
    HWC3_FUNCTION_SET_LAYER_SIDEBAND_STREAM,
    HWC3_FUNCTION_SET_LAYER_SOURCE_CROP,
    HWC3_FUNCTION_SET_LAYER_SURFACE_DAMAGE,
    HWC3_FUNCTION_SET_LAYER_TRANSFORM,
    HWC3_FUNCTION_SET_LAYER_VISIBLE_REGION,
    HWC3_FUNCTION_SET_LAYER_Z_ORDER,
    HWC3_FUNCTION_SET_OUTPUT_BUFFER,
    HWC3_FUNCTION_SET_POWER_MODE,
    HWC3_FUNCTION_SET_VSYNC_ENABLED,
    HWC3_FUNCTION_VALIDATE_DISPLAY,

    // HWC2.2
    HWC3_FUNCTION_SET_LAYER_PER_FRAME_METADATA,
    HWC3_FUNCTION_GET_PER_FRAME_METADATA_KEYS,
    HWC3_FUNCTION_SET_READBACK_BUFFER,
    HWC3_FUNCTION_GET_READBACK_BUFFER_ATTRIBUTES,
    HWC3_FUNCTION_GET_READBACK_BUFFER_FENCE,
    HWC3_FUNCTION_GET_RENDER_INTENTS,
    HWC3_FUNCTION_SET_COLOR_MODE_WITH_RENDER_INTENT,
    HWC3_FUNCTION_GET_DATASPACE_SATURATION_MATRIX,

    // HWC2.3
    HWC3_FUNCTION_GET_DISPLAY_IDENTIFICATION_DATA,
    HWC3_FUNCTION_GET_DISPLAY_CAPABILITIES,
    HWC3_FUNCTION_SET_LAYER_COLOR_TRANSFORM,
    HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLING_ATTRIBUTES,
    HWC3_FUNCTION_SET_DISPLAYED_CONTENT_SAMPLING_ENABLED,
    HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLE,
    HWC3_FUNCTION_SET_LAYER_PER_FRAME_METADATA_BLOBS,
    HWC3_FUNCTION_GET_DISPLAY_BRIGHTNESS_SUPPORT,
    HWC3_FUNCTION_SET_DISPLAY_BRIGHTNESS,

    // HWC2.4
    HWC3_FUNCTION_GET_DISPLAY_CONNECTION_TYPE,
    HWC3_FUNCTION_GET_DISPLAY_VSYNC_PERIOD,
    HWC3_FUNCTION_SET_ACTIVE_CONFIG_WITH_CONSTRAINTS,
    HWC3_FUNCTION_SET_AUTO_LOW_LATENCY_MODE,
    HWC3_FUNCTION_GET_SUPPORTED_CONTENT_TYPES,
    HWC3_FUNCTION_SET_CONTENT_TYPE,
    HWC3_FUNCTION_GET_CLIENT_TARGET_PROPERTY,
    HWC3_FUNCTION_SET_LAYER_GENERIC_METADATA,
    HWC3_FUNCTION_GET_LAYER_GENERIC_METADATA_KEY,

    // HWC3
    // some behavior of composer3 is different with composer2, we add a API to notify hwcomposer
    // library, then it can do corresponding flow
    HWC3_FUNCTION_SET_HWC_VERSION,

    // HWC3.1
    HWC3_FUNCTION_SET_BOOT_DISPLAY_CONFIG,
    HWC3_FUNCTION_CLEAR_BOOT_DISPLAY_CONFIG,
    HWC3_FUNCTION_GET_PREFERRED_BOOT_DISPLAY_CONFIG,
    HWC3_FUNCTION_SET_LAYER_BRIGHTNESS,
    HWC3_FUNCTION_SET_BLOCKING_REGION,
    HWC3_FUNCTION_GET_DISPLAY_DECORATION_SUPPORT,
    HWC3_FUNCTION_SET_IDLE_TIMER_ENABLED,
    HWC3_FUNCTION_GET_DISPLAY_PHYSICAL_ORIENTATION,
    HWC3_FUNCTION_SET_EXPECTED_PRESENT_TIME,
    HWC3_FUNCTION_GET_CLIENT_TARGET_PROPERTY_WITH_BRIGHTNESS,

    HWC3_FUNCTION_CREATE_LAYER_WITH_CACHE_SIZE,
    HWC3_FUNCTION_SET_LAYER_BUFFER_WITH_SLOT,
    HWC3_FUNCTION_CREATE_VIRTUAL_DISPLAY_WITH_CACHE_SIZE,
    HWC3_FUNCTION_SET_OUTPUT_BUFFER_WITH_SLOT,
    HWC3_FUNCTION_SET_CLIENT_TARGET_CACHE_SIZE,
    HWC3_FUNCTION_SET_CLIENT_TARGET_WITH_SLOT,
    HWC3_FUNCTION_FLUSH_COMMAND,

    // HWC3.2
    HWC3_FUNCTION_GET_OVERLAY_SUPPORT,
    HWC3_FUNCTION_GET_HDR_CONVERSION_CAPABILITIES,
    HWC3_FUNCTION_SET_HDR_CONVERSION_STRATEGY,
    HWC3_FUNCTION_SET_REFRESH_RATE_CHANGED_CALLBACK_DEBUG_ENABLED,
    HWC3_FUNCTION_CLEAR_LAYER_BUFFER_SLOTS,

#if AIDL_VERSION_MINOR >= 3
    // HWC3.3
    HWC3_FUNCTION_GET_DISPLAY_CONFIGURATIONS,
    HWC3_FUNCTION_NOTIFY_EXPECTED_PRESENT,
    HWC3_FUNCTION_CREATE_LAYER_BATCH_COMMAND,
#endif

    HWC3_FUNCTION_MAX_NUM,
#endif
} hwc3_function_descriptor_t;

typedef int32_t (*HWC3_PFN_SET_HWC_VERSION)(uint32_t major, uint32_t minor, uint32_t patch);
typedef int32_t (*HWC3_PFN_SET_BOOT_DISPLAY_CONFIG)(hwc_device_t* device, hwc3_display_t display,
                                                    hwc3_config_t config);
typedef int32_t (*HWC3_PFN_CLEAR_BOOT_DISPLAY_CONFIG)(hwc_device_t* device, hwc3_display_t display);
typedef int32_t (*HWC3_PFN_GET_PREFERRED_BOOT_DISPLAY_CONFIG)(hwc_device_t* device,
                                                              hwc3_display_t display,
                                                              hwc3_config_t* config);
typedef int32_t (*HWC3_PFN_SET_LAYER_BRIGHTNESS)(hwc_device_t* device, hwc3_display_t display,
                                                 hwc3_layer_t layer, float brightness);
typedef int32_t (*HWC3_PFN_SET_LAYER_BLOCKING_REGION)(
        hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
        const std::vector<std::optional<common::Rect>>* blocking_region);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_DECORATION_SUPPORT)(
        hwc_device_t* device, hwc3_display_t display,
        std::optional<common::DisplayDecorationSupport>* support);
typedef int32_t (*HWC3_PFN_SET_IDLE_TIMER_ENABLED)(hwc_device_t* device, hwc3_display_t display,
                                                   int32_t timeout);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_PHYSICAL_ORIENTATION)(hwc_device_t* device,
                                                             hwc3_display_t display,
                                                             common::Transform* orientation);
typedef int32_t (*HWC3_PFN_SET_EXPECTED_PRESENT_TIME)(hwc_device_t* device, hwc3_display_t display,
                                                      int64_t timestamp_nanos);
typedef int32_t (*HWC3_PFN_GET_CLIENT_TARGET_PROPERTY_WITH_BRIGHTNESS)(
        hwc_device_t* device, hwc3_display_t display, composer3::ClientTargetProperty* property,
        float* brightness, composer3::DimmingStage* dimming_state);

typedef int32_t (*HWC3_PFN_CREATE_LAYER_WITH_CACHE_SIZE)(hwc_device_t* device,
                                                         hwc3_display_t display,
                                                         int32_t buffer_cache_size,
                                                         hwc3_layer_t* outLayer);
typedef int32_t (*HWC3_PFN_SET_LAYER_BUFFER_WITH_SLOT)(hwc_device_t* device, hwc3_display_t display,
                                                       hwc3_layer_t layer, int32_t slot,
                                                       bool use_cache, buffer_handle_t buffer,
                                                       int32_t acquire_fence);
typedef int32_t (*HWC3_PFN_CREATE_VIRTUAL_DISPLAY_WITH_CACHE_SIZE)(hwc_device_t* device,
                                                                   uint32_t width, uint32_t height,
                                                                   int32_t buffer_cache_size,
                                                                   common::PixelFormat* format,
                                                                   hwc3_display_t* outDisplay);
typedef int32_t (*HWC3_PFN_SET_OUTPUT_BUFFER_WITH_SLOT)(hwc_device_t* device,
                                                        hwc3_display_t display, int32_t slot,
                                                        bool use_cache, buffer_handle_t buffer,
                                                        int32_t releaseFence);
typedef int32_t (*HWC3_PFN_SET_CLIENT_TARGET_CACHE_SIZE)(hwc_device_t* device,
                                                         hwc3_display_t display,
                                                         int32_t buffer_cache_size);
typedef int32_t (*HWC3_PFN_SET_CLIENT_TARGET_WITH_SLOT)(hwc_device_t* device,
                                                        hwc3_display_t display, int32_t slot,
                                                        bool use_cache, buffer_handle_t target,
                                                        int32_t acquireFence,
                                                        common::Dataspace dataspace,
                                                        const std::vector<common::Rect>* damage);

// callback
typedef void (*HWC3_PFN_HOTPLUG)(hwc_callback_data_t callback_data, hwc3_display_t display,
                                 bool connected);
typedef void (*HWC3_PFN_REFRESH)(hwc_callback_data_t callback_data, hwc3_display_t display);
typedef void (*HWC3_PFN_VSYNC)(hwc_callback_data_t callback_data, hwc3_display_t display,
                               int64_t timestamp);
typedef void (*HWC3_PFN_VSYNC_2_4)(hwc_callback_data_t callback_data, hwc3_display_t display,
                                   int64_t timestamp, hwc3_vsync_period_t vsyncPeriodNanos);
typedef void (*HWC3_PFN_VSYNC_PERIOD_TIMING_CHANGED)(
        hwc_callback_data_t callback_data, hwc3_display_t display,
        composer3::VsyncPeriodChangeTimeline* updated_timeline);
typedef void (*HWC3_PFN_SEAMLESS_POSSIBLE)(hwc_callback_data_t callback_data,
                                           hwc3_display_t display);
#if AIDL_VERSION_MINOR >= 2
typedef void (*HWC3_PFN_REFRESH_RATE_CHANGED_DEBUG)(hwc_callback_data_t callback_data,
                                                    composer3::RefreshRateChangedDebugData* data);
#endif

// device
typedef int32_t (*HWC3_PFN_DESTROY_VIRTUAL_DISPLAY)(hwc_device_t* device, hwc3_display_t display);
typedef void (*HWC3_PFN_DUMP)(hwc_device_t* device, std::string* str);
typedef uint32_t (*HWC3_PFN_GET_MAX_VIRTUAL_DISPLAY_COUNT)(hwc_device_t* device);
#if AIDL_VERSION_MINOR >= 3
// The vendor registers all callbacks in one call. Field order is part of the ABI.
struct Hwc3Callbacks {
    void (*hotplug)(hwc_callback_data_t, hwc3_display_t, bool);
    void (*refresh)(hwc_callback_data_t, hwc3_display_t);
    void (*vsync)(hwc_callback_data_t, hwc3_display_t, int64_t, hwc3_vsync_period_t);
    void (*vsyncPeriodTimingChanged)(hwc_callback_data_t, hwc3_display_t,
                                     composer3::VsyncPeriodChangeTimeline*);
    void (*seamlessPossible)(hwc_callback_data_t, hwc3_display_t);
#if AIDL_VERSION_MINOR >= 4
    void (*vsyncIdle)(hwc_callback_data_t, hwc3_display_t);
#endif
    void (*refreshRateChangedDebug)(hwc_callback_data_t, composer3::RefreshRateChangedDebugData*);
    void (*hotplugEvent)(hwc_callback_data_t, hwc3_display_t, common::DisplayHotplugEvent);
#if AIDL_VERSION_MINOR >= 4
    void (*hdcpLevelsChanged)(hwc_callback_data_t, hwc3_display_t,
                              aidl::android::hardware::drm::HdcpLevels*);
#endif
};

typedef int32_t (*HWC3_PFN_REGISTER_CALLBACK)(hwc_device_t* device,
                                              hwc_callback_data_t callback_data,
                                              Hwc3Callbacks* callbacks);
#else
typedef int32_t (*HWC3_PFN_REGISTER_CALLBACK)(hwc_device_t* device, int32_t descriptor,
                                              hwc_callback_data_t callback_data,
                                              hwc_function_pointer_t pointer);
#endif
typedef int32_t (*HWC3_PFN_GET_DATASPACE_SATURATION_MATRIX)(hwc_device_t* device,
                                                            common::Dataspace dataspace,
                                                            float* outMatrix);

// display
typedef int32_t (*HWC3_PFN_ACCEPT_DISPLAY_CHANGES)(hwc_device_t* device, hwc3_display_t display);
typedef int32_t (*HWC3_PFN_DESTROY_LAYER)(hwc_device_t* device, hwc3_display_t display,
                                          hwc3_layer_t layer);
typedef int32_t (*HWC3_PFN_GET_ACTIVE_CONFIG)(hwc_device_t* device, hwc3_display_t display,
                                              hwc3_config_t* out_config);
typedef int32_t (*HWC3_PFN_GET_CHANGED_COMPOSITION_TYPES)(
        hwc_device_t* device, hwc3_display_t display, std::vector<int64_t>* changed_layer,
        std::vector<composer3::Composition>* composition_types);
typedef int32_t (*HWC3_PFN_GET_CLIENT_TARGET_SUPPORT)(hwc_device_t* device, hwc3_display_t display,
                                                      uint32_t width, uint32_t height,
                                                      int32_t format, int32_t dataspace);
typedef int32_t (*HWC3_PFN_GET_COLOR_MODES)(hwc_device_t* device, hwc3_display_t display,
                                            std::vector<composer3::ColorMode>* color_modes);
typedef int32_t (*HWC3_PFN_GET_RENDER_INTENTS)(hwc_device_t* device, hwc3_display_t display,
                                               composer3::ColorMode mode,
                                               std::vector<composer3::RenderIntent>* intents);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_ATTRIBUTE)(hwc_device_t* device, hwc3_display_t display,
                                                  hwc3_config_t config,
                                                  composer3::DisplayAttribute attribute,
                                                  int32_t* out_value);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_CONFIGS)(hwc_device_t* device, hwc3_display_t display,
                                                std::vector<int32_t>* configs);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_NAME)(hwc_device_t* device, hwc3_display_t display,
                                             std::string* name);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_REQUESTS)(hwc_device_t* device, hwc3_display_t display,
                                                 int32_t* out_display_requests,
                                                 std::vector<int64_t>* request_mask_layers,
                                                 std::vector<int32_t>* request_masks);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_TYPE)(hwc_device_t* device, hwc3_display_t display,
                                             int32_t* out_type);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_IDENTIFICATION_DATA)(hwc_device_t* device,
                                                            hwc3_display_t display,
                                                            composer3::DisplayIdentification* id);
typedef int32_t (*HWC3_PFN_GET_DOZE_SUPPORT)(hwc_device_t* device, hwc3_display_t display,
                                             int32_t* out_support);
typedef int32_t (*HWC3_PFN_GET_HDR_CAPABILITIES)(hwc_device_t* device, hwc3_display_t display,
                                                 composer3::HdrCapabilities* caps);
typedef int32_t (*HWC3_PFN_GET_RELEASE_FENCES)(
        hwc_device_t* device, hwc3_display_t display, std::vector<int64_t>* layers,
        std::vector<ndk::ScopedFileDescriptor>* release_fences);
typedef int32_t (*HWC3_PFN_PRESENT_DISPLAY)(hwc_device_t* device, hwc3_display_t display,
                                            int32_t* out_present_fence);
typedef int32_t (*HWC3_PFN_SET_ACTIVE_CONFIG)(hwc_device_t* device, hwc3_display_t display,
                                              hwc3_config_t config);
typedef int32_t (*HWC3_PFN_SET_COLOR_MODE)(hwc_device_t* device, hwc3_display_t display,
                                           int32_t mode);
typedef int32_t (*HWC3_PFN_SET_COLOR_MODE_WITH_RENDER_INTENT)(hwc_device_t* device,
                                                              hwc3_display_t display,
                                                              composer3::ColorMode mode,
                                                              composer3::RenderIntent intent);
typedef int32_t (*HWC3_PFN_SET_COLOR_TRANSFORM)(hwc_device_t* device, hwc3_display_t display,
                                                const float* matrix, int32_t hint);
typedef int32_t (*HWC3_PFN_GET_PER_FRAME_METADATA_KEYS)(
        hwc_device_t* device, hwc3_display_t display,
        std::vector<composer3::PerFrameMetadataKey>* keys);
typedef int32_t (*HWC3_PFN_SET_OUTPUT_BUFFER)(hwc_device_t* device, hwc3_display_t display,
                                              buffer_handle_t buffer, int32_t release_fence);
typedef int32_t (*HWC3_PFN_SET_POWER_MODE)(hwc_device_t* device, hwc3_display_t display,
                                           composer3::PowerMode mode);
typedef int32_t (*HWC3_PFN_GET_READBACK_BUFFER_ATTRIBUTES)(hwc_device_t* device,
                                                           hwc3_display_t display,
                                                           int32_t* out_format,
                                                           int32_t* out_dataspace);
typedef int32_t (*HWC3_PFN_GET_READBACK_BUFFER_FENCE)(hwc_device_t* device, hwc3_display_t display,
                                                      int32_t* out_fence);
typedef int32_t (*HWC3_PFN_SET_READBACK_BUFFER)(hwc_device_t* device, hwc3_display_t display,
                                                buffer_handle_t buffer, int32_t release_fence);
typedef int32_t (*HWC3_PFN_SET_VSYNC_ENABLED)(hwc_device_t* device, hwc3_display_t display,
                                              bool enabled);
typedef int32_t (*HWC3_PFN_VALIDATE_DISPLAY)(hwc_device_t* device, hwc3_display_t display,
                                             uint32_t* out_num_types, uint32_t* out_num_requests);
typedef int32_t (*HWC3_PFN_SET_CURSOR_POSITION)(hwc_device_t* device, hwc3_display_t display,
                                                hwc3_layer_t layer, int32_t x, int32_t y);

// layer
typedef int32_t (*HWC3_PFN_SET_LAYER_SURFACE_DAMAGE)(
        hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
        const std::vector<std::optional<common::Rect>>* damage);
typedef int32_t (*HWC3_PFN_SET_LAYER_PER_FRAME_METADATA)(
        hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
        const std::vector<std::optional<composer3::PerFrameMetadata>>* metadata);
typedef int32_t (*HWC3_PFN_SET_LAYER_PER_FRAME_METADATA_BLOBS)(
        hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
        const std::vector<std::optional<composer3::PerFrameMetadataBlob>>* metadata_blob);
typedef int32_t (*HWC3_PFN_SET_LAYER_BLEND_MODE)(hwc_device_t* device, hwc3_display_t display,
                                                 hwc3_layer_t layer, common::BlendMode mode);
typedef int32_t (*HWC3_PFN_SET_LAYER_COLOR)(hwc_device_t* device, hwc3_display_t display,
                                            hwc3_layer_t layer, const composer3::Color* color);
typedef int32_t (*HWC3_PFN_SET_LAYER_COMPOSITION_TYPE)(hwc_device_t* device, hwc3_display_t display,
                                                       hwc3_layer_t layer,
                                                       composer3::Composition type);
typedef int32_t (*HWC3_PFN_SET_LAYER_DATASPACE)(hwc_device_t* device, hwc3_display_t display,
                                                hwc3_layer_t layer, common::Dataspace dataspace);
typedef int32_t (*HWC3_PFN_SET_LAYER_DISPLAY_FRAME)(hwc_device_t* device, hwc3_display_t display,
                                                    hwc3_layer_t layer, const common::Rect* frame);
typedef int32_t (*HWC3_PFN_SET_LAYER_PLANE_ALPHA)(hwc_device_t* device, hwc3_display_t display,
                                                  hwc3_layer_t layer, float alpha);
typedef int32_t (*HWC3_PFN_SET_LAYER_SIDEBAND_STREAM)(hwc_device_t* device, hwc3_display_t display,
                                                      hwc3_layer_t layer,
                                                      const native_handle_t* stream);
typedef int32_t (*HWC3_PFN_SET_LAYER_SOURCE_CROP)(hwc_device_t* device, hwc3_display_t display,
                                                  hwc3_layer_t layer, const common::FRect* crop);
typedef int32_t (*HWC3_PFN_SET_LAYER_TRANSFORM)(hwc_device_t* device, hwc3_display_t display,
                                                hwc3_layer_t layer, common::Transform transform);
typedef int32_t (*HWC3_PFN_SET_LAYER_VISIBLE_REGION)(
        hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
        const std::vector<std::optional<common::Rect>>* visible);
typedef int32_t (*HWC3_PFN_SET_LAYER_Z_ORDER)(hwc_device_t* device, hwc3_display_t display,
                                              hwc3_layer_t layer, uint32_t z);
typedef int32_t (*HWC3_PFN_SET_LAYER_COLOR_TRANSFORM)(hwc_device_t* device, hwc3_display_t display,
                                                      hwc3_layer_t layer, const float* matrix);
typedef int32_t (*HWC3_PFN_GET_DISPLAYED_CONTENT_SAMPLING_ATTRIBUTES)(
        hwc_device_t* device, hwc3_display_t display, int32_t* format, int32_t* dataspace,
        uint8_t* supported_components);
typedef int32_t (*HWC3_PFN_SET_DISPLAYED_CONTENT_SAMPLING_ENABLED)(hwc_device_t* device,
                                                                   hwc3_display_t display,
                                                                   bool enabled,
                                                                   uint8_t component_mask,
                                                                   uint64_t max_frames);
typedef int32_t (*HWC3_PFN_GET_DISPLAYED_CONTENT_SAMPLE)(hwc_device_t* device,
                                                         hwc3_display_t display,
                                                         uint64_t max_frames, uint64_t timestamp,
                                                         composer3::DisplayContentSample* samples);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_CAPABILITIES)(
        hwc_device_t* device, hwc3_display_t display,
        std::vector<composer3::DisplayCapability>* caps);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_BRIGHTNESS_SUPPORT)(hwc_device_t* device,
                                                           hwc3_display_t display,
                                                           bool* out_support);
typedef int32_t (*HWC3_PFN_SET_DISPLAY_BRIGHTNESS)(
        hwc_device_t* device, hwc3_display_t display,
        const composer3::DisplayBrightness* display_brightness);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_CONNECTION_TYPE)(hwc_device_t* device,
                                                        hwc3_display_t display, uint32_t* out_type);
typedef int32_t (*HWC3_PFN_GET_DISPLAY_VSYNC_PERIOD)(hwc_device_t* device, hwc3_display_t display,
                                                     hwc3_vsync_period_t* out_vsync_period);
typedef int32_t (*HWC3_PFN_SET_ACTIVE_CONFIG_WITH_CONSTRAINTS)(
        hwc_device_t* device, hwc3_display_t display, hwc3_config_t config,
        const composer3::VsyncPeriodChangeConstraints* vsync_period_change_constraints,
        composer3::VsyncPeriodChangeTimeline* out_timeline);
typedef int32_t (*HWC3_PFN_SET_AUTO_LOW_LATENCY_MODE)(hwc_device_t* device, hwc3_display_t display,
                                                      bool on);
typedef int32_t (*HWC3_PFN_GET_SUPPORTED_CONTENT_TYPES)(hwc_device_t* device,
                                                        hwc3_display_t display,
                                                        std::vector<composer3::ContentType>* types);
typedef int32_t (*HWC3_PFN_SET_CONTENT_TYPE)(hwc_device_t* device, hwc3_display_t display,
                                             composer3::ContentType content_type);
typedef int32_t (*HWC3_PFN_SET_LAYER_GENERIC_METADATA)(hwc_device_t* device, hwc3_display_t display,
                                                       hwc3_layer_t layer, uint32_t key_length,
                                                       const char* key, bool mandatory,
                                                       uint32_t value_length, const uint8_t* value);
typedef void (*HWC3_PFN_GET_LAYER_GENERIC_METADATA_KEY)(hwc_device_t* device, uint32_t key_index,
                                                        uint32_t* out_key_length, char* out_key,
                                                        bool* out_mandatory);
typedef int32_t (*HWC3_PFN_FLUSH_COMMAND)(hwc_device_t* device, hwc3_display_t display);

#if AIDL_VERSION_MINOR >= 2
typedef int32_t (*HWC3_PFN_GET_OVERLAY_SUPPORT)(hwc_device_t* device,
                                                composer3::OverlayProperties* properties);
typedef int32_t (*HWC3_PFN_GET_HDR_CONVERSION_CAPABILITIES)(
        hwc_device_t* device, std::vector<common::HdrConversionCapability>* capabilities);
typedef int32_t (*HWC3_PFN_SET_HDR_CONVERSION_STRATEGY)(
        hwc_device_t* device, const common::HdrConversionStrategy* strategy,
        common::Hdr* chosen_hdr);
typedef int32_t (*HWC3_PFN_SET_REFRESH_RATE_CHANGED_CALLBACK_DEBUG_ENABLED)(hwc_device_t* device,
                                                                            int64_t in_display,
                                                                            bool enabled);
typedef int32_t (*HWC3_PFN_CLEAR_LAYER_BUFFER_SLOTS)(hwc_device_t* device, hwc3_display_t display,
                                                     hwc3_layer_t layer,
                                                     const std::vector<int32_t>* slots);
#endif

#if AIDL_VERSION_MINOR >= 3
typedef int32_t (*HWC3_PFN_GET_DISPLAY_CONFIGURATIONS)(
        hwc_device_t* device, hwc3_display_t display, int32_t max_frame_interval_ns,
        std::vector<composer3::DisplayConfiguration>* configurations);
typedef int32_t (*HWC3_PFN_NOTIFY_EXPECTED_PRESENT)(
        hwc_device_t* device, hwc3_display_t display,
        const composer3::ClockMonotonicTimestamp* expected_present_time, int32_t frame_interval_ns);
typedef int32_t (*HWC3_PFN_CREATE_LAYER_BATCH_COMMAND)(hwc_device_t* device, hwc3_display_t display,
                                                       hwc3_layer_t layer,
                                                       int32_t buffer_slot_count);
#endif

#if AIDL_VERSION_MINOR >= 4
typedef int32_t (*HWC3_PFN_SET_LAYER_COMMAND)(hwc_device_t* device, hwc3_display_t display,
                                              hwc3_layer_t layer, composer3::LayerCommand* command);
typedef int32_t (*HWC3_PFN_UPDATE_ADDITIONAL_PARAMETER)(hwc_device_t* device,
                                                        hwc3_display_t display);
typedef int32_t (*HWC3_PFN_GET_MAX_LAYER_PICTURE_PROFILES)(hwc_device_t* device,
                                                           hwc3_display_t display,
                                                           int32_t* max_profiles);
typedef int32_t (*HWC3_PFN_START_HDCP_NEGOTIATION)(
        hwc_device_t* device, hwc3_display_t display,
        const aidl::android::hardware::drm::HdcpLevels* levels);
typedef int32_t (*HWC3_PFN_GET_LUTS)(hwc_device_t* device, hwc3_display_t display,
                                     const std::vector<composer3::Buffer>* buffers,
                                     std::vector<composer3::Luts>* luts);
#endif
