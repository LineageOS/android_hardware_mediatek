/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_adapter"

#include "function_dispatcher.h"

#include <log/log.h>

#include "conversion.h"

using namespace aidl::android::hardware::graphics;

static void onHotplugHook(hwc_callback_data_t callback_data, hwc3_display_t display,
                          bool connected) {
    FunctionDispatcher* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback == nullptr) {
        ALOGE("%s: composer callback of FunctionDispatcher is nullptr", __func__);
        return;
    }
    dispatcher->m_callback->onHotplug(fromHwc3DisplayToInt64(display), connected);
}

static void onRefreshHook(hwc_callback_data_t callback_data, hwc3_display_t display) {
    FunctionDispatcher* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback == nullptr) {
        ALOGE("%s: composer callback of FunctionDispatcher is nullptr", __func__);
        return;
    }
    dispatcher->m_callback->onRefresh(fromHwc3DisplayToInt64(display));
}

static void onVsync_2_4_Hook(hwc_callback_data_t callback_data, hwc3_display_t display,
                             int64_t timestamp, hwc3_vsync_period_t vsync_period_nanos) {
    FunctionDispatcher* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback == nullptr) {
        ALOGE("%s: composer callback of FunctionDispatcher is nullptr", __func__);
        return;
    }
    dispatcher->m_callback->onVsync(fromHwc3DisplayToInt64(display), timestamp,
                                    fromHwc3VsyncPeriodToInt32(vsync_period_nanos));
}

static void onVsyncPeriodTimingChangedHook(hwc_callback_data_t callback_data,
                                           hwc3_display_t display,
                                           composer3::VsyncPeriodChangeTimeline* updated_timeline) {
    FunctionDispatcher* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback == nullptr) {
        ALOGE("%s: composer callback of FunctionDispatcher is nullptr", __func__);
        return;
    }
    composer3::VsyncPeriodChangeTimeline timeline;
    timeline.newVsyncAppliedTimeNanos = updated_timeline->newVsyncAppliedTimeNanos;
    timeline.refreshRequired = updated_timeline->refreshRequired;
    timeline.refreshTimeNanos = updated_timeline->refreshTimeNanos;
    dispatcher->m_callback->onVsyncPeriodTimingChanged(fromHwc3DisplayToInt64(display),
                                                       *updated_timeline);
}

static void onSeamlessPossibleHook(hwc_callback_data_t callback_data, hwc3_display_t display) {
    FunctionDispatcher* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback == nullptr) {
        ALOGE("%s: composer callback of FunctionDispatcher is nullptr", __func__);
        return;
    }
    dispatcher->m_callback->onSeamlessPossible(fromHwc3DisplayToInt64(display));
}

#if AIDL_VERSION_MINOR >= 2
static void onRefreshRateChangedDebugHook(hwc_callback_data_t callback_data,
                                          composer3::RefreshRateChangedDebugData* changed_data) {
    FunctionDispatcher* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback == nullptr) {
        ALOGE("%s: composer callback of FunctionDispatcher is nullptr", __func__);
        return;
    }
    dispatcher->m_callback->onRefreshRateChangedDebug(*changed_data);
}
#endif

#if AIDL_VERSION_MINOR >= 3
static void onHotplugEventHook(hwc_callback_data_t callback_data, hwc3_display_t display,
                               common::DisplayHotplugEvent event) {
    auto* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback != nullptr) {
        dispatcher->m_callback->onHotplugEvent(fromHwc3DisplayToInt64(display), event);
    }
}

#if AIDL_VERSION_MINOR >= 4
static void onVsyncIdleHook(hwc_callback_data_t callback_data, hwc3_display_t display) {
    auto* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback != nullptr) {
        dispatcher->m_callback->onVsyncIdle(fromHwc3DisplayToInt64(display));
    }
}

static void onHdcpLevelsChangedHook(hwc_callback_data_t callback_data, hwc3_display_t display,
                                    aidl::android::hardware::drm::HdcpLevels* levels) {
    auto* dispatcher = static_cast<FunctionDispatcher*>(callback_data);
    if (dispatcher->m_callback != nullptr && levels != nullptr) {
        dispatcher->m_callback->onHdcpLevelsChanged(fromHwc3DisplayToInt64(display), *levels);
    }
}
#endif

static const Hwc3Callbacks kCallbacks{
        .hotplug = onHotplugHook,
        .refresh = onRefreshHook,
        .vsync = onVsync_2_4_Hook,
        .vsyncPeriodTimingChanged = onVsyncPeriodTimingChangedHook,
        .seamlessPossible = onSeamlessPossibleHook,
#if AIDL_VERSION_MINOR >= 4
        .vsyncIdle = onVsyncIdleHook,
#endif
        .refreshRateChangedDebug = onRefreshRateChangedDebugHook,
        .hotplugEvent = onHotplugEventHook,
#if AIDL_VERSION_MINOR >= 4
        .hdcpLevelsChanged = onHdcpLevelsChangedHook,
#endif
};
#endif

//=============================================================================

FunctionDispatcher::FunctionDispatcher(hwc_device_t* device)
    : m_callback(nullptr), m_hwc_device(device) {
    memset(&m_func_list, 0, sizeof(m_func_list));
#if AIDL_VERSION_MINOR >= 3
    m_vendor_callbacks = kCallbacks;
#endif
}

FunctionDispatcher::~FunctionDispatcher() {}

int32_t FunctionDispatcher::init(uint32_t major, uint32_t minor, uint32_t patch) {
    int32_t res = -ENODEV;
    if (m_hwc_device == nullptr) {
        ALOGI("%s: failed to init function list with null device", __func__);
        return res;
    }

    res = initFunctionPointer(major, minor, patch);
    if (res) {
        ALOGI("%s: failed to init function list with error: %d", __func__, res);
        return res;
    }

    return res;
}

void FunctionDispatcher::unregisterCallback() {
#if AIDL_VERSION_MINOR >= 3
    Hwc3Callbacks callbacks{};
    m_func_list.m_fp_register_callback(m_hwc_device, nullptr, &callbacks);
#else
    m_func_list.m_fp_register_callback(m_hwc_device, HWC3_CALLBACK_HOTPLUG, this, nullptr);
    m_func_list.m_fp_register_callback(m_hwc_device, HWC3_CALLBACK_REFRESH, this, nullptr);
    m_func_list.m_fp_register_callback(m_hwc_device, HWC3_CALLBACK_VSYNC, this, nullptr);
    m_func_list.m_fp_register_callback(m_hwc_device, HWC3_CALLBACK_VSYNC_2_4, this, nullptr);
    m_func_list.m_fp_register_callback(m_hwc_device, HWC3_CALLBACK_VSYNC_PERIOD_TIMING_CHANGED,
                                       this, nullptr);
    m_func_list.m_fp_register_callback(m_hwc_device, HWC3_CALLBACK_SEAMLESS_POSSIBLE, this,
                                       nullptr);
#if AIDL_VERSION_MINOR >= 2
    m_func_list.m_fp_register_callback(m_hwc_device, HWC3_CALLBACK_REFRESH_RATE_CHANGED_DEBUG, this,
                                       nullptr);
#endif
#endif

    m_callback = nullptr;
}

int32_t FunctionDispatcher::initFunctionPointer(uint32_t major, uint32_t minor, uint32_t patch) {
#define InitFunc(desc, fp)                                                            \
    initFunction(desc, fp, &num_must_func, &num_must_failed_func, &num_optional_func, \
                 &num_optional_failed_func)

    size_t num_must_func = 0;
    size_t num_must_failed_func = 0;
    size_t num_optional_func = 0;
    size_t num_optional_failed_func = 0;

    // HWC3
    InitFunc(HWC3_FUNCTION_SET_HWC_VERSION, &m_func_list.m_fp_set_hwc_version);
    if (m_func_list.m_fp_set_hwc_version != nullptr) {
        m_func_list.m_fp_set_hwc_version(major, minor, patch);
    }

    // HWC2.1
    InitFunc(HWC3_FUNCTION_ACCEPT_DISPLAY_CHANGES, &m_func_list.m_fp_accept_display_changes);
    InitFunc(HWC3_FUNCTION_DESTROY_LAYER, &m_func_list.m_fp_destroy_layer);
    InitFunc(HWC3_FUNCTION_DESTROY_VIRTUAL_DISPLAY, &m_func_list.m_fp_destroy_virtual_display);
    InitFunc(HWC3_FUNCTION_DUMP, &m_func_list.m_fp_dump);
    InitFunc(HWC3_FUNCTION_GET_ACTIVE_CONFIG, &m_func_list.m_fp_get_active_config);
    InitFunc(HWC3_FUNCTION_GET_CHANGED_COMPOSITION_TYPES,
             &m_func_list.m_fp_get_changed_composition_types);
    InitFunc(HWC3_FUNCTION_GET_CLIENT_TARGET_SUPPORT, &m_func_list.m_fp_get_client_target_support);
    InitFunc(HWC3_FUNCTION_GET_COLOR_MODES, &m_func_list.m_fp_get_color_modes);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_ATTRIBUTE, &m_func_list.m_fp_get_display_attribute);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_CONFIGS, &m_func_list.m_fp_get_display_configs);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_NAME, &m_func_list.m_fp_get_display_name);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_REQUESTS, &m_func_list.m_fp_get_display_requests);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_TYPE, &m_func_list.m_fp_get_display_type);
    InitFunc(HWC3_FUNCTION_GET_DOZE_SUPPORT, &m_func_list.m_fp_get_doze_support);
    InitFunc(HWC3_FUNCTION_GET_HDR_CAPABILITIES, &m_func_list.m_fp_get_hdr_capabilities);
    InitFunc(HWC3_FUNCTION_GET_MAX_VIRTUAL_DISPLAY_COUNT,
             &m_func_list.m_fp_get_max_virtual_display_count);
    InitFunc(HWC3_FUNCTION_GET_RELEASE_FENCES, &m_func_list.m_fp_get_release_fences);
    InitFunc(HWC3_FUNCTION_PRESENT_DISPLAY, &m_func_list.m_fp_present_display);
    InitFunc(HWC3_FUNCTION_REGISTER_CALLBACK, &m_func_list.m_fp_register_callback);
    InitFunc(HWC3_FUNCTION_SET_ACTIVE_CONFIG, &m_func_list.m_fp_set_active_config);
    InitFunc(HWC3_FUNCTION_SET_COLOR_MODE, &m_func_list.m_fp_set_color_mode);
    InitFunc(HWC3_FUNCTION_SET_COLOR_TRANSFORM, &m_func_list.m_fp_set_color_transform);
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_SET_CURSOR_POSITION, &m_func_list.m_fp_set_cursor_position);
    InitFunc(HWC3_FUNCTION_SET_LAYER_BLEND_MODE, &m_func_list.m_fp_set_layer_blend_mode);
    InitFunc(HWC3_FUNCTION_SET_LAYER_COLOR, &m_func_list.m_fp_set_layer_color);
    InitFunc(HWC3_FUNCTION_SET_LAYER_COMPOSITION_TYPE,
             &m_func_list.m_fp_set_layer_composition_type);
    InitFunc(HWC3_FUNCTION_SET_LAYER_DATASPACE, &m_func_list.m_fp_set_layer_dataspace);
    InitFunc(HWC3_FUNCTION_SET_LAYER_DISPLAY_FRAME, &m_func_list.m_fp_set_layer_display_frame);
    InitFunc(HWC3_FUNCTION_SET_LAYER_PLANE_ALPHA, &m_func_list.m_fp_set_layer_plane_alpha);
    InitFunc(HWC3_FUNCTION_SET_LAYER_SIDEBAND_STREAM, &m_func_list.m_fp_set_layer_sideband_stream);
    InitFunc(HWC3_FUNCTION_SET_LAYER_SOURCE_CROP, &m_func_list.m_fp_set_layer_source_crop);
    InitFunc(HWC3_FUNCTION_SET_LAYER_SURFACE_DAMAGE, &m_func_list.m_fp_set_layer_surface_damage);
    InitFunc(HWC3_FUNCTION_SET_LAYER_TRANSFORM, &m_func_list.m_fp_set_layer_transform);
    InitFunc(HWC3_FUNCTION_SET_LAYER_VISIBLE_REGION, &m_func_list.m_fp_set_layer_visible_region);
    InitFunc(HWC3_FUNCTION_SET_LAYER_Z_ORDER, &m_func_list.m_fp_set_layer_z_order);
#endif
    InitFunc(HWC3_FUNCTION_SET_POWER_MODE, &m_func_list.m_fp_set_power_mode);
    InitFunc(HWC3_FUNCTION_SET_VSYNC_ENABLED, &m_func_list.m_fp_set_vsync_enabled);
    InitFunc(HWC3_FUNCTION_VALIDATE_DISPLAY, &m_func_list.m_fp_validate_display);

    // HWC2.2
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_SET_LAYER_PER_FRAME_METADATA,
             &m_func_list.m_fp_set_layer_per_frame_metadata);
#endif
    InitFunc(HWC3_FUNCTION_GET_PER_FRAME_METADATA_KEYS,
             &m_func_list.m_fp_get_per_frame_metadata_keys);
    InitFunc(HWC3_FUNCTION_SET_READBACK_BUFFER, &m_func_list.m_fp_set_readback_buffer);
    InitFunc(HWC3_FUNCTION_GET_READBACK_BUFFER_ATTRIBUTES,
             &m_func_list.m_fp_get_readback_buffer_attributes);
    InitFunc(HWC3_FUNCTION_GET_READBACK_BUFFER_FENCE, &m_func_list.m_fp_get_readback_buffer_fence);
    InitFunc(HWC3_FUNCTION_GET_RENDER_INTENTS, &m_func_list.m_fp_get_render_intents);
    InitFunc(HWC3_FUNCTION_SET_COLOR_MODE_WITH_RENDER_INTENT,
             &m_func_list.m_fp_set_color_mode_with_render_intent);
    InitFunc(HWC3_FUNCTION_GET_DATASPACE_SATURATION_MATRIX,
             &m_func_list.m_fp_get_dataspace_saturation_matrix);

    // HWC2.3
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_IDENTIFICATION_DATA,
             &m_func_list.m_fp_get_display_identification_data);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_CAPABILITIES, &m_func_list.m_fp_get_display_capabilities);
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_SET_LAYER_COLOR_TRANSFORM, &m_func_list.m_fp_set_layer_color_transform);
#endif
    InitFunc(HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLING_ATTRIBUTES,
             &m_func_list.m_fp_get_displayed_content_sampling_attributes);
    InitFunc(HWC3_FUNCTION_SET_DISPLAYED_CONTENT_SAMPLING_ENABLED,
             &m_func_list.m_fp_set_displayed_content_sampling_enabled);
    InitFunc(HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLE,
             &m_func_list.m_fp_get_displayed_content_sample);
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_SET_LAYER_PER_FRAME_METADATA_BLOBS,
             &m_func_list.m_fp_set_layer_per_frame_metadata_blobs);
#endif
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_BRIGHTNESS_SUPPORT,
             &m_func_list.m_fp_get_display_brightness_support);
    InitFunc(HWC3_FUNCTION_SET_DISPLAY_BRIGHTNESS, &m_func_list.m_fp_set_display_brightness);

    // HWC2.4
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_CONNECTION_TYPE,
             &m_func_list.m_fp_get_display_connection_type);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_VSYNC_PERIOD, &m_func_list.m_fp_get_display_vsync_period);
    InitFunc(HWC3_FUNCTION_SET_ACTIVE_CONFIG_WITH_CONSTRAINTS,
             &m_func_list.m_fp_set_active_config_with_constraints);
    InitFunc(HWC3_FUNCTION_SET_AUTO_LOW_LATENCY_MODE, &m_func_list.m_fp_set_auto_low_latency_mode);
    InitFunc(HWC3_FUNCTION_GET_SUPPORTED_CONTENT_TYPES,
             &m_func_list.m_fp_get_supported_content_types);
    InitFunc(HWC3_FUNCTION_SET_CONTENT_TYPE, &m_func_list.m_fp_set_content_type);
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_SET_LAYER_GENERIC_METADATA,
             &m_func_list.m_fp_set_layer_generic_metadata);
    InitFunc(HWC3_FUNCTION_GET_LAYER_GENERIC_METADATA_KEY,
             &m_func_list.m_fp_get_layer_generic_metadata_key);
#endif

    // HWC3.1
    InitFunc(HWC3_FUNCTION_SET_BOOT_DISPLAY_CONFIG, &m_func_list.m_fp_set_boot_display_config);
    InitFunc(HWC3_FUNCTION_CLEAR_BOOT_DISPLAY_CONFIG, &m_func_list.m_fp_clear_boot_display_config);
    InitFunc(HWC3_FUNCTION_GET_PREFERRED_BOOT_DISPLAY_CONFIG,
             &m_func_list.m_fp_get_preferred_boot_display_config);
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_SET_LAYER_BRIGHTNESS, &m_func_list.m_fp_set_layer_brightness);
    InitFunc(HWC3_FUNCTION_SET_BLOCKING_REGION, &m_func_list.m_fp_set_layer_blocking_region);
#endif
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_DECORATION_SUPPORT,
             &m_func_list.m_fp_get_display_decoration_support);
    InitFunc(HWC3_FUNCTION_SET_IDLE_TIMER_ENABLED, &m_func_list.m_fp_set_idle_timer_enabled);
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_PHYSICAL_ORIENTATION,
             &m_func_list.m_fp_get_display_physical_orientation);
    InitFunc(HWC3_FUNCTION_SET_EXPECTED_PRESENT_TIME, &m_func_list.m_fp_set_expected_present_time);
    InitFunc(HWC3_FUNCTION_GET_CLIENT_TARGET_PROPERTY_WITH_BRIGHTNESS,
             &m_func_list.m_fp_get_client_target_property_with_brightness);
    InitFunc(HWC3_FUNCTION_CREATE_LAYER_WITH_CACHE_SIZE,
             &m_func_list.m_fp_create_layer_with_cache_size);
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_SET_LAYER_BUFFER_WITH_SLOT,
             &m_func_list.m_fp_set_layer_buffer_with_slot);
#endif
    InitFunc(HWC3_FUNCTION_CREATE_VIRTUAL_DISPLAY_WITH_CACHE_SIZE,
             &m_func_list.m_fp_create_virtual_display_with_cache_size);
    InitFunc(HWC3_FUNCTION_SET_OUTPUT_BUFFER_WITH_SLOT,
             &m_func_list.m_fp_set_output_buffer_with_slot);
    InitFunc(HWC3_FUNCTION_SET_CLIENT_TARGET_CACHE_SIZE,
             &m_func_list.m_fp_set_client_target_cache_size);
    InitFunc(HWC3_FUNCTION_SET_CLIENT_TARGET_WITH_SLOT,
             &m_func_list.m_fp_set_client_target_with_slot);
    InitFunc(HWC3_FUNCTION_FLUSH_COMMAND, &m_func_list.m_fp_flush_command);

    // HWC3.2
#if AIDL_VERSION_MINOR >= 2
    InitFunc(HWC3_FUNCTION_GET_OVERLAY_SUPPORT, &m_func_list.m_fp_get_overlay_support);
    InitFunc(HWC3_FUNCTION_GET_HDR_CONVERSION_CAPABILITIES,
             &m_func_list.m_fp_get_hdr_conversion_capabilities);
    InitFunc(HWC3_FUNCTION_SET_HDR_CONVERSION_STRATEGY,
             &m_func_list.m_fp_set_hdr_conversion_strategy);
    InitFunc(HWC3_FUNCTION_SET_REFRESH_RATE_CHANGED_CALLBACK_DEBUG_ENABLED,
             &m_func_list.m_fp_set_refresh_rate_changed_callback_debug_enabled);
#if AIDL_VERSION_MINOR < 4
    InitFunc(HWC3_FUNCTION_CLEAR_LAYER_BUFFER_SLOTS, &m_func_list.m_fp_clear_layer_buffer_slots);
#endif
#endif

#if AIDL_VERSION_MINOR >= 3
    // HWC3.3
    InitFunc(HWC3_FUNCTION_GET_DISPLAY_CONFIGURATIONS,
             &m_func_list.m_fp_get_display_configurations);
    InitFunc(HWC3_FUNCTION_NOTIFY_EXPECTED_PRESENT, &m_func_list.m_fp_notify_expected_present);
    InitFunc(HWC3_FUNCTION_CREATE_LAYER_BATCH_COMMAND,
             &m_func_list.m_fp_create_layer_batch_command);
#endif

#if AIDL_VERSION_MINOR >= 4
    // HWC3.4
    InitFunc(HWC3_FUNCTION_SET_LAYER_COMMAND, &m_func_list.m_fp_set_layer_command);
    InitFunc(HWC3_FUNCTION_UPDATE_ADDITIONAL_PARAMETER,
             &m_func_list.m_fp_update_additional_parameter);
    InitFunc(HWC3_FUNCTION_GET_MAX_LAYER_PICTURE_PROFILES,
             &m_func_list.m_fp_get_max_layer_picture_profiles);
    InitFunc(HWC3_FUNCTION_START_HDCP_NEGOTIATION, &m_func_list.m_fp_start_hdcp_negotiation);
    InitFunc(HWC3_FUNCTION_GET_LUTS, &m_func_list.m_fp_get_luts);
#endif

    size_t total_func = 0;
    size_t total_must_func = 0;
    size_t total_optional_func = 0;
    for (auto iter = m_func_info_map.begin(); iter != m_func_info_map.end(); ++iter) {
        total_func++;
        if (iter->second) {
            total_must_func++;
        } else {
            total_optional_func++;
        }
    }

    ALOGI("%s: total_func(%zu/%zu) must(%zu/%zu, f%zu) optional(%zu/%zu, f%zu)", __func__,
          num_must_func + num_optional_func, total_func, num_must_func, total_must_func,
          num_must_failed_func, num_optional_func, total_optional_func, num_optional_failed_func);
    if (total_must_func != num_must_func || num_must_failed_func) {
        return -ENOSYS;
    }

    return 0;
}

template <typename T>
bool FunctionDispatcher::initFunction(hwc3_function_descriptor_t desc, T* out_fp,
                                      size_t* num_must_func, size_t* num_must_failed_func,
                                      size_t* num_optional_func, size_t* num_optional_failed_func) {
    bool is_must = true;
    auto iter = m_func_info_map.find(desc);
    if (iter != m_func_info_map.end()) {
        is_must = iter->second;
    }

    if (is_must) {
        (*num_must_func)++;
    } else {
        (*num_optional_func)++;
    }

    auto fp = m_hwc_device->getFunction(m_hwc_device, desc);
    if (fp) {
        *out_fp = reinterpret_cast<T>(fp);
    } else {
        if (is_must) {
            (*num_must_failed_func)++;
            ALOGE("failed to get hwcomposer3 function %d", desc);
            return false;
        } else {
            ALOGW("failed to get hwcomposer3 function %d", desc);
            (*num_optional_failed_func)++;
        }
    }
    return true;
}

int32_t FunctionDispatcher::createLayer(int64_t display_id, int32_t buffer_cache_size,
                                        int64_t* layer) {
    return m_func_list.m_fp_create_layer_with_cache_size(m_hwc_device, toHwc3Display(display_id),
                                                         buffer_cache_size,
                                                         reinterpret_cast<hwc3_layer_t*>(layer));
}

int32_t FunctionDispatcher::createVirtualDisplay(int32_t width, int32_t height,
                                                 int32_t buffer_cache_size,
                                                 common::PixelFormat format,
                                                 composer3::VirtualDisplay* virtual_display) {
    int32_t res = 0;
    hwc3_display_t out_display = 0;
    // TODO although composer3::VirtualDisplay need to return the buffer format the hwcomposer
    //      will produce, surfaceflinger does not use it. we can ignore the format first, but
    //      we still need to get this information later.
    res = m_func_list.m_fp_create_virtual_display_with_cache_size(
            m_hwc_device, static_cast<uint32_t>(width), static_cast<uint32_t>(height),
            buffer_cache_size, &format, &out_display);
    virtual_display->display = fromHwc3DisplayToInt64(out_display);
    return res;
}

int32_t FunctionDispatcher::destroyLayer(int64_t display_id, int64_t layer) {
    return m_func_list.m_fp_destroy_layer(m_hwc_device, toHwc3Display(display_id),
                                          toHwc3Layer(layer));
}

int32_t FunctionDispatcher::destroyVirtualDisplay(int64_t display_id) {
    return m_func_list.m_fp_destroy_virtual_display(m_hwc_device, toHwc3Display(display_id));
}

int32_t FunctionDispatcher::getActiveConfig(int64_t display_id, int32_t* config) {
    int32_t res = 0;
    hwc3_config_t out_config = 0;
    res = m_func_list.m_fp_get_active_config(m_hwc_device, toHwc3Display(display_id), &out_config);
    *config = static_cast<int32_t>(out_config);
    return res;
}

int32_t FunctionDispatcher::getColorModes(int64_t display_id,
                                          std::vector<composer3::ColorMode>* color_modes) {
    return m_func_list.m_fp_get_color_modes(m_hwc_device, toHwc3Display(display_id), color_modes);
}

int32_t FunctionDispatcher::getDataspaceSaturationMatrix(common::Dataspace dataspace,
                                                         std::vector<float>* matrix) {
    matrix->resize(16);
    float* array = matrix->data();
    return m_func_list.m_fp_get_dataspace_saturation_matrix(m_hwc_device, dataspace, array);
}

int32_t FunctionDispatcher::getDisplayAttribute(int64_t display_id, int32_t config,
                                                composer3::DisplayAttribute& attribute,
                                                int32_t* value) {
    return m_func_list.m_fp_get_display_attribute(m_hwc_device, toHwc3Display(display_id),
                                                  toHwc3Config(config), attribute, value);
}

int32_t FunctionDispatcher::getDisplayCapabilities(
        int64_t display_id, std::vector<composer3::DisplayCapability>* caps) {
    return m_func_list.m_fp_get_display_capabilities(m_hwc_device, toHwc3Display(display_id), caps);
}

int32_t FunctionDispatcher::getDisplayConfigs(int64_t display_id, std::vector<int32_t>* configs) {
    return m_func_list.m_fp_get_display_configs(m_hwc_device, toHwc3Display(display_id), configs);
}

int32_t FunctionDispatcher::getDisplayConnectionType(int64_t display_id,
                                                     composer3::DisplayConnectionType* type) {
    if (m_func_list.m_fp_get_display_connection_type == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_get_display_connection_type(m_hwc_device, toHwc3Display(display_id),
                                                        reinterpret_cast<uint32_t*>(type));
}

int32_t FunctionDispatcher::getDisplayIdentificationData(int64_t display_id,
                                                         composer3::DisplayIdentification* id) {
    if (m_func_list.m_fp_get_display_identification_data == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }

    return m_func_list.m_fp_get_display_identification_data(m_hwc_device, toHwc3Display(display_id),
                                                            id);
}

int32_t FunctionDispatcher::getDisplayName(int64_t display_id, std::string* name) {
    return m_func_list.m_fp_get_display_name(m_hwc_device, toHwc3Display(display_id), name);
}

int32_t FunctionDispatcher::getDisplayVsyncPeriod(int64_t display_id, int32_t* vsync_period) {
    return m_func_list.m_fp_get_display_vsync_period(
            m_hwc_device, toHwc3Display(display_id),
            reinterpret_cast<hwc3_vsync_period_t*>(vsync_period));
}

int32_t FunctionDispatcher::getDisplayedContentSample(int64_t display_id, int64_t max_frames,
                                                      int64_t timestamp,
                                                      composer3::DisplayContentSample* samples) {
    if (m_func_list.m_fp_get_displayed_content_sample == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_get_displayed_content_sample(m_hwc_device, toHwc3Display(display_id),
                                                         static_cast<uint64_t>(max_frames),
                                                         static_cast<uint64_t>(timestamp), samples);
}

int32_t FunctionDispatcher::getDisplayedContentSamplingAttributes(
        int64_t display_id, composer3::DisplayContentSamplingAttributes* attrs) {
    if (m_func_list.m_fp_get_displayed_content_sampling_attributes == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    int32_t res = 0;
    int32_t* format = reinterpret_cast<int32_t*>(&(attrs->format));
    int32_t* dataspace = reinterpret_cast<int32_t*>(&(attrs->dataspace));
    uint8_t* mask = reinterpret_cast<uint8_t*>(&(attrs->componentMask));
    res = m_func_list.m_fp_get_displayed_content_sampling_attributes(
            m_hwc_device, toHwc3Display(display_id), format, dataspace, mask);
    return res;
}

int32_t FunctionDispatcher::getDisplayPhysicalOrientation(int64_t display_id,
                                                          common::Transform* orientation) {
    if (m_func_list.m_fp_get_display_physical_orientation == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_get_display_physical_orientation(
            m_hwc_device, toHwc3Display(display_id), orientation);
}

int32_t FunctionDispatcher::getHdrCapabilities(int64_t display_id,
                                               composer3::HdrCapabilities* caps) {
    return m_func_list.m_fp_get_hdr_capabilities(m_hwc_device, toHwc3Display(display_id), caps);
}

int32_t FunctionDispatcher::getMaxVirtualDisplayCount(int32_t* count) {
    uint32_t num = m_func_list.m_fp_get_max_virtual_display_count(m_hwc_device);
    *count = static_cast<int32_t>(num);
    return 0;
}

int32_t FunctionDispatcher::getPerFrameMetadataKeys(
        int64_t display_id, std::vector<composer3::PerFrameMetadataKey>* keys) {
    if (m_func_list.m_fp_get_per_frame_metadata_keys == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }

    return m_func_list.m_fp_get_per_frame_metadata_keys(m_hwc_device, toHwc3Display(display_id),
                                                        keys);
}

int32_t FunctionDispatcher::getReadbackBufferAttributes(
        int64_t display_id, composer3::ReadbackBufferAttributes* attrs) {
    if (m_func_list.m_fp_get_readback_buffer_attributes == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    int32_t* format = reinterpret_cast<int32_t*>(&(attrs->format));
    int32_t* dataspace = reinterpret_cast<int32_t*>(&(attrs->dataspace));
    return m_func_list.m_fp_get_readback_buffer_attributes(m_hwc_device, toHwc3Display(display_id),
                                                           format, dataspace);
}

int32_t FunctionDispatcher::getReadbackBufferFence(int64_t display_id,
                                                   ndk::ScopedFileDescriptor* acquire_fence) {
    if (m_func_list.m_fp_get_readback_buffer_fence == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    int out_fence = -1;
    int32_t res = m_func_list.m_fp_get_readback_buffer_fence(m_hwc_device,
                                                             toHwc3Display(display_id), &out_fence);
    // HWComposer transfer the life cycle of acquire fence fd to us, so we do not need to dup it.
    // set this fence fd to ScopedFileDescriptor directly. it will handle the fd automatically.
    *acquire_fence->getR() = out_fence;
    return res;
}

int32_t FunctionDispatcher::getRenderIntents(int64_t display_id, composer3::ColorMode mode,
                                             std::vector<composer3::RenderIntent>* intents) {
    if (m_func_list.m_fp_get_render_intents == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }

    return m_func_list.m_fp_get_render_intents(m_hwc_device, toHwc3Display(display_id), mode,
                                               intents);
}

int32_t FunctionDispatcher::getSupportedContentTypes(int64_t display_id,
                                                     std::vector<composer3::ContentType>* types) {
    if (m_func_list.m_fp_get_supported_content_types == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }

    return m_func_list.m_fp_get_supported_content_types(m_hwc_device, toHwc3Display(display_id),
                                                        types);
}

int32_t FunctionDispatcher::getDisplayDecorationSupport(
        int64_t display_id, std::optional<common::DisplayDecorationSupport>* support) {
    if (m_func_list.m_fp_get_display_decoration_support == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_get_display_decoration_support(m_hwc_device, toHwc3Display(display_id),
                                                           support);
}

int32_t FunctionDispatcher::registerCallback(composer3::IComposerCallback* callback) {
#if AIDL_VERSION_MINOR >= 3
    m_callback = callback;
    return m_func_list.m_fp_register_callback(m_hwc_device, this, &m_vendor_callbacks);
#else
    bool has_fail = false;
    int32_t res = 0;
    m_callback = callback;

    res = m_func_list.m_fp_register_callback(
            m_hwc_device, HWC3_CALLBACK_HOTPLUG, this,
            reinterpret_cast<hwc_function_pointer_t>(onHotplugHook));
    if (res) {
        has_fail = true;
        ALOGW("failed to register onHotplug: %d", res);
    }

    res = m_func_list.m_fp_register_callback(
            m_hwc_device, HWC3_CALLBACK_REFRESH, this,
            reinterpret_cast<hwc_function_pointer_t>(onRefreshHook));
    if (res) {
        has_fail = true;
        ALOGW("failed to register onRefresh: %d", res);
    }

    res = m_func_list.m_fp_register_callback(
            m_hwc_device, HWC3_CALLBACK_VSYNC_2_4, this,
            reinterpret_cast<hwc_function_pointer_t>(onVsync_2_4_Hook));
    if (res) {
        has_fail = true;
        ALOGW("failed to register onVsync_2_4: %d", res);
    }

    res = m_func_list.m_fp_register_callback(
            m_hwc_device, HWC3_CALLBACK_VSYNC_PERIOD_TIMING_CHANGED, this,
            reinterpret_cast<hwc_function_pointer_t>(onVsyncPeriodTimingChangedHook));
    if (res) {
        has_fail = true;
        ALOGW("failed to register onVsyncPeriodTimingChanged: %d", res);
    }

    res = m_func_list.m_fp_register_callback(
            m_hwc_device, HWC3_CALLBACK_SEAMLESS_POSSIBLE, this,
            reinterpret_cast<hwc_function_pointer_t>(onSeamlessPossibleHook));
    if (res) {
        has_fail = true;
        ALOGW("failed to register onSeamlessPossible: %d", res);
    }

#if AIDL_VERSION_MINOR >= 2
    res = m_func_list.m_fp_register_callback(
            m_hwc_device, HWC3_CALLBACK_REFRESH_RATE_CHANGED_DEBUG, this,
            reinterpret_cast<hwc_function_pointer_t>(onRefreshRateChangedDebugHook));
    if (res) {
        has_fail = true;
        ALOGW("failed to register onRefreshRateChangedDebug: %d", res);
    }
#endif

    return has_fail ? -EINVAL : 0;
#endif
}

int32_t FunctionDispatcher::setActiveConfig(int64_t display_id, int32_t config) {
    return m_func_list.m_fp_set_active_config(m_hwc_device, toHwc3Display(display_id),
                                              toHwc3Config(config));
}

int32_t FunctionDispatcher::setActiveConfigWithConstraints(
        int64_t display_id, int32_t config,
        const composer3::VsyncPeriodChangeConstraints& constraints,
        composer3::VsyncPeriodChangeTimeline* timeline) {
    if (m_func_list.m_fp_set_active_config_with_constraints == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_active_config_with_constraints(
            m_hwc_device, toHwc3Display(display_id), toHwc3Config(config), &constraints, timeline);
}

int32_t FunctionDispatcher::setBootDisplayConfig(int64_t display_id, int32_t config) {
    if (m_func_list.m_fp_set_boot_display_config == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_boot_display_config(m_hwc_device, toHwc3Display(display_id),
                                                    toHwc3Config(config));
}

int32_t FunctionDispatcher::clearBootDisplayConfig(int64_t display_id) {
    if (m_func_list.m_fp_clear_boot_display_config == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_clear_boot_display_config(m_hwc_device, toHwc3Display(display_id));
}

int32_t FunctionDispatcher::getPreferredBootDisplayConfig(int64_t display_id, int32_t* config) {
    if (m_func_list.m_fp_get_preferred_boot_display_config == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_get_preferred_boot_display_config(
            m_hwc_device, toHwc3Display(display_id), reinterpret_cast<hwc3_config_t*>(config));
}

int32_t FunctionDispatcher::setAutoLowLatencyMode(int64_t display_id, bool on) {
    if (m_func_list.m_fp_set_auto_low_latency_mode == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_auto_low_latency_mode(m_hwc_device, toHwc3Display(display_id), on);
}

int32_t FunctionDispatcher::setColorMode(int64_t display_id, composer3::ColorMode& mode,
                                         composer3::RenderIntent& intent) {
    if (m_func_list.m_fp_set_color_mode_with_render_intent == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_color_mode_with_render_intent(
            m_hwc_device, toHwc3Display(display_id), mode, intent);
}

int32_t FunctionDispatcher::setContentType(int64_t display_id, composer3::ContentType& type) {
    if (m_func_list.m_fp_set_content_type == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_content_type(m_hwc_device, toHwc3Display(display_id), type);
}

int32_t FunctionDispatcher::setDisplayedContentSamplingEnabled(
        int64_t display_id, bool enable, composer3::FormatColorComponent& component_mask,
        int64_t max_frames) {
    if (m_func_list.m_fp_set_displayed_content_sampling_enabled == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_displayed_content_sampling_enabled(
            m_hwc_device, toHwc3Display(display_id), enable, toComponentMask(component_mask),
            static_cast<uint64_t>(max_frames));
}

int32_t FunctionDispatcher::setPowerMode(int64_t display_id, composer3::PowerMode& mode) {
    return m_func_list.m_fp_set_power_mode(m_hwc_device, toHwc3Display(display_id), mode);
}

int32_t FunctionDispatcher::setReadbackBuffer(int64_t display_id, const native_handle_t* buffer,
                                              const ndk::ScopedFileDescriptor& release_fence) {
    if (m_func_list.m_fp_set_readback_buffer == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    int fence = release_fence.get();
    int32_t res = m_func_list.m_fp_set_readback_buffer(m_hwc_device, toHwc3Display(display_id),
                                                       buffer, fence);
    if (!res) {
        // the setReadbackBuffer() return success, so we have transfer the life cycle of release
        // fence fd to HWComposer. reset the fd of ScopedFileDescriptor to -1 for avoiding double
        // free the fd.
        ndk::ScopedFileDescriptor& release_fence_ref =
                const_cast<ndk::ScopedFileDescriptor&>(release_fence);
        *release_fence_ref.getR() = -1;
    }
    return res;
}

int32_t FunctionDispatcher::setVsyncEnabled(int64_t display_id, bool enabled) {
    return m_func_list.m_fp_set_vsync_enabled(m_hwc_device, toHwc3Display(display_id), enabled);
}

int32_t FunctionDispatcher::setIdleTimerEnabled(int64_t display_id, int32_t timeout) {
    if (m_func_list.m_fp_set_idle_timer_enabled == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_idle_timer_enabled(m_hwc_device, toHwc3Display(display_id),
                                                   timeout);
}

int32_t FunctionDispatcher::acceptDisplayChanges(int64_t display_id) {
    return m_func_list.m_fp_accept_display_changes(m_hwc_device, toHwc3Display(display_id));
}

int32_t FunctionDispatcher::validateDisplay(int64_t display_id, uint32_t* num_types,
                                            uint32_t* num_requests) {
    return m_func_list.m_fp_validate_display(m_hwc_device, toHwc3Display(display_id), num_types,
                                             num_requests);
}

int32_t FunctionDispatcher::getChangedCompositionTypes(
        int64_t display_id, std::vector<int64_t>* changed_layer,
        std::vector<composer3::Composition>* composition_types) {
    return m_func_list.m_fp_get_changed_composition_types(m_hwc_device, toHwc3Display(display_id),
                                                          changed_layer, composition_types);
}

int32_t FunctionDispatcher::getDisplayRequests(int64_t display_id, int32_t* display_request_mask,
                                               std::vector<int64_t>* request_mask_layers,
                                               std::vector<int32_t>* request_masks) {
    return m_func_list.m_fp_get_display_requests(m_hwc_device, toHwc3Display(display_id),
                                                 display_request_mask, request_mask_layers,
                                                 request_masks);
}

int32_t FunctionDispatcher::presentDisplay(int64_t display_id,
                                           ndk::ScopedFileDescriptor* present_fence) {
    int fence = -1;
    int32_t res = m_func_list.m_fp_present_display(m_hwc_device, toHwc3Display(display_id), &fence);
    // HWComposer transfer the life cycle of present fence fd to us, so we do not need to dup it.
    // set this fence fd to ScopedFileDescriptor directly. it will handle the fd automatically.
    *present_fence->getR() = fence;
    return res;
}

int32_t FunctionDispatcher::getReleaseFence(
        int64_t display_id, std::vector<int64_t>* layers,
        std::vector<ndk::ScopedFileDescriptor>* release_fences) {
    return m_func_list.m_fp_get_release_fences(m_hwc_device, toHwc3Display(display_id), layers,
                                               release_fences);
}

int32_t FunctionDispatcher::setColorTransform(int64_t display_id,
                                              const std::vector<float>& matrix) {
    const float* array = matrix.data();
    int32_t hint = getTransformHint(matrix);
    return m_func_list.m_fp_set_color_transform(m_hwc_device, toHwc3Display(display_id), array,
                                                hint);
}

int32_t FunctionDispatcher::setDisplayBrightness(
        int64_t display_id, const composer3::DisplayBrightness& display_brightness) {
    if (m_func_list.m_fp_set_display_brightness == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_display_brightness(m_hwc_device, toHwc3Display(display_id),
                                                   &display_brightness);
}

int32_t FunctionDispatcher::setClientTargetCacheSize(int64_t display_id,
                                                     int32_t buffer_cache_size) {
    return m_func_list.m_fp_set_client_target_cache_size(m_hwc_device, toHwc3Display(display_id),
                                                         buffer_cache_size);
}

int32_t FunctionDispatcher::setClientTarget(int64_t display_id, int32_t slot, bool use_cache,
                                            const native_handle_t* buffer,
                                            const ndk::ScopedFileDescriptor& acquire_fence,
                                            const common::Dataspace& dataspace,
                                            const std::vector<common::Rect>& damage) {
    int fence = acquire_fence.get();
    int32_t res = m_func_list.m_fp_set_client_target_with_slot(
            m_hwc_device, toHwc3Display(display_id), slot, use_cache, buffer, fence, dataspace,
            &damage);
    if (!res) {
        ndk::ScopedFileDescriptor& acquire_fence_ref =
                const_cast<ndk::ScopedFileDescriptor&>(acquire_fence);
        *acquire_fence_ref.getR() = -1;
    }
    return res;
}

int32_t FunctionDispatcher::setOutputBuffer(int64_t display_id, int32_t slot, bool use_cache,
                                            const native_handle_t* buffer,
                                            const ndk::ScopedFileDescriptor& release_fence) {
    int fence = release_fence.get();
    // HWComposer dup the release fence fd by itself, so we use ScopedFileDescriptor to close
    // the fd of release fence
    return m_func_list.m_fp_set_output_buffer_with_slot(m_hwc_device, toHwc3Display(display_id),
                                                        slot, use_cache, buffer, fence);
}

int32_t FunctionDispatcher::setExpectedPresentTime(
        int64_t display_id, const composer3::ClockMonotonicTimestamp& mono_time) {
    return m_func_list.m_fp_set_expected_present_time(m_hwc_device, toHwc3Display(display_id),
                                                      mono_time.timestampNanos);
}

int32_t FunctionDispatcher::getClientTargetPropertyWithBrightness(
        int64_t display_id, composer3::ClientTargetProperty* property, float* brightness,
        composer3::DimmingStage* dimming_stage) {
    return m_func_list.m_fp_get_client_target_property_with_brightness(
            m_hwc_device, toHwc3Display(display_id), property, brightness, dimming_stage);
}

int32_t FunctionDispatcher::flushCommand(int64_t display_id) {
    return m_func_list.m_fp_flush_command(m_hwc_device, toHwc3Display(display_id));
}

int32_t FunctionDispatcher::setCursorPosition(int64_t display_id, int64_t layer,
                                              const common::Point& position) {
    return m_func_list.m_fp_set_cursor_position(m_hwc_device, toHwc3Display(display_id),
                                                toHwc3Layer(layer), position.x, position.y);
}

int32_t FunctionDispatcher::setLayerBuffer(int64_t display_id, int64_t layer, int32_t slot,
                                           bool use_cache, const native_handle_t* buffer,
                                           const ndk::ScopedFileDescriptor& acquire_fence) {
    int fence = acquire_fence.get();
    int res = m_func_list.m_fp_set_layer_buffer_with_slot(m_hwc_device, toHwc3Display(display_id),
                                                          toHwc3Layer(layer), slot, use_cache,
                                                          buffer, fence);
    if (!res) {
        // the setLayerBuffer() return success, so we have transfer the life cycle of acquire
        // fence fd to HWComposer. reset the fd of ScopedFileDescriptor to -1 for avoiding double
        // free the fd.
        ndk::ScopedFileDescriptor& acquire_fence_ref =
                const_cast<ndk::ScopedFileDescriptor&>(acquire_fence);
        *acquire_fence_ref.getR() = -1;
    }
    return res;
}

int32_t FunctionDispatcher::setLayerBlendMode(int64_t display_id, int64_t layer,
                                              const composer3::ParcelableBlendMode& parcel) {
    return m_func_list.m_fp_set_layer_blend_mode(m_hwc_device, toHwc3Display(display_id),
                                                 toHwc3Layer(layer), parcel.blendMode);
}

int32_t FunctionDispatcher::setLayerColor(int64_t display_id, int64_t layer,
                                          const composer3::Color& color) {
    return m_func_list.m_fp_set_layer_color(m_hwc_device, toHwc3Display(display_id),
                                            toHwc3Layer(layer), &color);
}

int32_t FunctionDispatcher::setLayerCompositionType(
        int64_t display_id, int64_t layer, const composer3::ParcelableComposition& parcel) {
    return m_func_list.m_fp_set_layer_composition_type(m_hwc_device, toHwc3Display(display_id),
                                                       toHwc3Layer(layer), parcel.composition);
}

int32_t FunctionDispatcher::setLayerColorDataspace(int64_t display_id, int64_t layer,
                                                   const composer3::ParcelableDataspace& parcel) {
    return m_func_list.m_fp_set_layer_dataspace(m_hwc_device, toHwc3Display(display_id),
                                                toHwc3Layer(layer), parcel.dataspace);
}

int32_t FunctionDispatcher::setLayerDisplayFrame(int64_t display_id, int64_t layer,
                                                 const common::Rect& display_frame) {
    return m_func_list.m_fp_set_layer_display_frame(m_hwc_device, toHwc3Display(display_id),
                                                    toHwc3Layer(layer), &display_frame);
}

int32_t FunctionDispatcher::setLayerPlaneAlpha(int64_t display_id, int64_t layer,
                                               const composer3::PlaneAlpha& plane_alpha) {
    return m_func_list.m_fp_set_layer_plane_alpha(m_hwc_device, toHwc3Display(display_id),
                                                  toHwc3Layer(layer), plane_alpha.alpha);
}

int32_t FunctionDispatcher::setLayerSidebandStream(int64_t display_id, int64_t layer,
                                                   const native_handle_t* sideband) {
    return m_func_list.m_fp_set_layer_sideband_stream(m_hwc_device, toHwc3Display(display_id),
                                                      toHwc3Layer(layer), sideband);
}

int32_t FunctionDispatcher::setLayerSourceCrop(int64_t display_id, int64_t layer,
                                               const common::FRect& source_crop) {
    return m_func_list.m_fp_set_layer_source_crop(m_hwc_device, toHwc3Display(display_id),
                                                  toHwc3Layer(layer), &source_crop);
}

int32_t FunctionDispatcher::setLayerSurfaceDamage(
        int64_t display_id, int64_t layer, const std::vector<std::optional<common::Rect>>& damage) {
    return m_func_list.m_fp_set_layer_surface_damage(m_hwc_device, toHwc3Display(display_id),
                                                     toHwc3Layer(layer), &damage);
}

int32_t FunctionDispatcher::setLayerTransform(int64_t display_id, int64_t layer,
                                              const composer3::ParcelableTransform& parcel) {
    return m_func_list.m_fp_set_layer_transform(m_hwc_device, toHwc3Display(display_id),
                                                toHwc3Layer(layer), parcel.transform);
}

int32_t FunctionDispatcher::setLayerVisibleRegion(
        int64_t display_id, int64_t layer,
        const std::vector<std::optional<common::Rect>>& visible_region) {
    int res = m_func_list.m_fp_set_layer_visible_region(m_hwc_device, toHwc3Display(display_id),
                                                        toHwc3Layer(layer), &visible_region);
    return res;
}

int32_t FunctionDispatcher::setLayerZOrder(int64_t display_id, int64_t layer,
                                           const composer3::ZOrder& z) {
    return m_func_list.m_fp_set_layer_z_order(m_hwc_device, toHwc3Display(display_id),
                                              toHwc3Layer(layer), toHwc2ZOrder(z));
}

int32_t FunctionDispatcher::setLayerColorTransform(int64_t display_id, int64_t layer,
                                                   const std::vector<float>& color_transform) {
    const float* array = color_transform.data();
    return m_func_list.m_fp_set_layer_color_transform(m_hwc_device, toHwc3Display(display_id),
                                                      toHwc3Layer(layer), array);
}

int32_t FunctionDispatcher::setLayerPreFrameMetadataBlobs(
        int64_t display_id, int64_t layer,
        const std::vector<std::optional<composer3::PerFrameMetadataBlob>>& metadata_blob) {
    if (m_func_list.m_fp_set_layer_per_frame_metadata_blobs == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_layer_per_frame_metadata_blobs(
            m_hwc_device, toHwc3Display(display_id), toHwc3Layer(layer), &metadata_blob);
}

int32_t FunctionDispatcher::setLayerPerFrameMetadata(
        int64_t display_id, int64_t layer,
        const std::vector<std::optional<composer3::PerFrameMetadata>>& metadata) {
    if (m_func_list.m_fp_set_layer_per_frame_metadata == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    return m_func_list.m_fp_set_layer_per_frame_metadata(m_hwc_device, toHwc3Display(display_id),
                                                         toHwc3Layer(layer), &metadata);
}

int32_t FunctionDispatcher::setLayerBlockingRegion(
        int64_t display_id, int64_t layer,
        const std::vector<std::optional<common::Rect>>& blocking_region) {
    if (m_func_list.m_fp_set_layer_blocking_region == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }

    return m_func_list.m_fp_set_layer_blocking_region(m_hwc_device, toHwc3Display(display_id),
                                                      toHwc3Layer(layer), &blocking_region);
}

int32_t FunctionDispatcher::setLayerBrightness(int64_t display_id, int64_t layer,
                                               const composer3::LayerBrightness& layer_brightness) {
    if (m_func_list.m_fp_set_layer_brightness == nullptr) {
        return composer3::IComposerClient::EX_UNSUPPORTED;
    }
    int32_t res =
            m_func_list.m_fp_set_layer_brightness(m_hwc_device, toHwc3Display(display_id),
                                                  toHwc3Layer(layer), layer_brightness.brightness);
    return res;
}

void FunctionDispatcher::dump(std::string* str) {
    m_func_list.m_fp_dump(m_hwc_device, str);
}

#if AIDL_VERSION_MINOR >= 2
int32_t FunctionDispatcher::getOverlaySupport(composer3::OverlayProperties* properties) {
    return m_func_list.m_fp_get_overlay_support(m_hwc_device, properties);
}

int32_t FunctionDispatcher::getHdrConversionCapabilities(
        std::vector<common::HdrConversionCapability>* capabilities) {
    return m_func_list.m_fp_get_hdr_conversion_capabilities(m_hwc_device, capabilities);
}

int32_t FunctionDispatcher::setHdrConversionStrategy(const common::HdrConversionStrategy& strategy,
                                                     common::Hdr* chosen_hdr) {
    return m_func_list.m_fp_set_hdr_conversion_strategy(m_hwc_device, &strategy, chosen_hdr);
}

int32_t FunctionDispatcher::setRefreshRateChangedCallbackDebugEnabled(int64_t display_id,
                                                                      bool enabled) {
    return m_func_list.m_fp_set_refresh_rate_changed_callback_debug_enabled(m_hwc_device,
                                                                            display_id, enabled);
}

int32_t FunctionDispatcher::clearLayerBufferSlots(int64_t display_id, int64_t layer,
                                                  const std::vector<int32_t>& slots) {
    return m_func_list.m_fp_clear_layer_buffer_slots(m_hwc_device, toHwc3Display(display_id),
                                                     toHwc3Layer(layer), &slots);
}
#endif

#if AIDL_VERSION_MINOR >= 3
int32_t FunctionDispatcher::getDisplayConfigurations(
        int64_t display_id, int32_t max_frame_interval_ns,
        std::vector<composer3::DisplayConfiguration>* configurations) {
    return m_func_list.m_fp_get_display_configurations(m_hwc_device, toHwc3Display(display_id),
                                                       max_frame_interval_ns, configurations);
}

int32_t FunctionDispatcher::notifyExpectedPresent(
        int64_t display_id, const composer3::ClockMonotonicTimestamp& expected_present_time,
        int32_t frame_interval_ns) {
    return m_func_list.m_fp_notify_expected_present(m_hwc_device, toHwc3Display(display_id),
                                                    &expected_present_time, frame_interval_ns);
}

int32_t FunctionDispatcher::createLayerBatchCommand(int64_t display_id, int64_t layer,
                                                    int32_t buffer_slot_count) {
    return m_func_list.m_fp_create_layer_batch_command(m_hwc_device, toHwc3Display(display_id),
                                                       toHwc3Layer(layer), buffer_slot_count);
}
#endif

#if AIDL_VERSION_MINOR >= 4
int32_t FunctionDispatcher::setLayerCommand(int64_t display_id, int64_t layer,
                                            composer3::LayerCommand* command) {
    return m_func_list.m_fp_set_layer_command(m_hwc_device, toHwc3Display(display_id),
                                              toHwc3Layer(layer), command);
}

void FunctionDispatcher::updateAdditionalParameter(int64_t display_id) {
    m_func_list.m_fp_update_additional_parameter(m_hwc_device, toHwc3Display(display_id));
}

int32_t FunctionDispatcher::getMaxLayerPictureProfiles(int64_t display_id, int32_t* max_profiles) {
    return m_func_list.m_fp_get_max_layer_picture_profiles(m_hwc_device, toHwc3Display(display_id),
                                                           max_profiles);
}

int32_t FunctionDispatcher::startHdcpNegotiation(
        int64_t display_id, const aidl::android::hardware::drm::HdcpLevels& levels) {
    return m_func_list.m_fp_start_hdcp_negotiation(m_hwc_device, toHwc3Display(display_id),
                                                   &levels);
}

int32_t FunctionDispatcher::getLuts(int64_t display_id,
                                    const std::vector<composer3::Buffer>& buffers,
                                    std::vector<composer3::Luts>* luts) {
    return m_func_list.m_fp_get_luts(m_hwc_device, toHwc3Display(display_id), &buffers, luts);
}
#endif
