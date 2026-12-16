/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <map>

#include <aidl/android/hardware/graphics/composer3/BnComposer.h>
#include <aidl/android/hardware/graphics/composer3/BnComposerClient.h>

#include "function_list.h"

using namespace aidl::android::hardware::graphics;

class FunctionDispatcher {
  public:
    FunctionDispatcher(hwc_device_t* device);
    ~FunctionDispatcher();

    // initialize FunctionDispatcher
    int32_t init(uint32_t major, uint32_t minor, uint32_t patch);

    // when client is end, notify HWComposer to clean the callback function
    void unregisterCallback();

#if AIDL_VERSION_MINOR >= 3
    int32_t getDisplayConfigurations(int64_t display_id, int32_t max_frame_interval_ns,
                                     std::vector<composer3::DisplayConfiguration>* configurations);
    int32_t notifyExpectedPresent(int64_t display_id,
                                  const composer3::ClockMonotonicTimestamp& expected_present_time,
                                  int32_t frame_interval_ns);
    int32_t createLayerBatchCommand(int64_t display_id, int64_t layer, int32_t buffer_slot_count);
#endif

#if AIDL_VERSION_MINOR >= 4
    int32_t setLayerCommand(int64_t display_id, int64_t layer, composer3::LayerCommand* command);
    void updateAdditionalParameter(int64_t display_id);
    int32_t getMaxLayerPictureProfiles(int64_t display_id, int32_t* max_profiles);
    int32_t startHdcpNegotiation(int64_t display_id,
                                 const aidl::android::hardware::drm::HdcpLevels& levels);
    int32_t getLuts(int64_t display_id, const std::vector<composer3::Buffer>& buffers,
                    std::vector<composer3::Luts>* luts);
#endif

    // HWComposer function
    int32_t createLayer(int64_t display_id, int32_t buffer_cache_size, int64_t* layer);

    int32_t createVirtualDisplay(int32_t width, int32_t height, int32_t buffer_cache_size,
                                 common::PixelFormat format,
                                 composer3::VirtualDisplay* virtual_display);

    int32_t destroyLayer(int64_t display_id, int64_t layer);

    int32_t destroyVirtualDisplay(int64_t display_id);

    int32_t getActiveConfig(int64_t display_id, int32_t* config);

    int32_t getColorModes(int64_t display_id, std::vector<composer3::ColorMode>* color_modes);

    int32_t getDataspaceSaturationMatrix(common::Dataspace dataspace, std::vector<float>* matrix);

    int32_t getDisplayAttribute(int64_t display_id, int32_t config,
                                composer3::DisplayAttribute& attribute, int32_t* value);

    int32_t getDisplayCapabilities(int64_t display_id,
                                   std::vector<composer3::DisplayCapability>* caps);

    int32_t getDisplayConfigs(int64_t display_id, std::vector<int32_t>* configs);

    int32_t getDisplayConnectionType(int64_t display_id, composer3::DisplayConnectionType* type);

    int32_t getDisplayIdentificationData(int64_t display_id, composer3::DisplayIdentification* id);

    int32_t getDisplayName(int64_t display_id, std::string* name);

    int32_t getDisplayVsyncPeriod(int64_t display_id, int32_t* vsync_period);

    int32_t getDisplayedContentSample(int64_t display_id, int64_t max_frames, int64_t timestamp,
                                      composer3::DisplayContentSample* samples);

    int32_t getDisplayedContentSamplingAttributes(
            int64_t display_id, composer3::DisplayContentSamplingAttributes* attrs);

    int32_t getDisplayPhysicalOrientation(int64_t display_id, common::Transform* orientation);

    int32_t getHdrCapabilities(int64_t display_id, composer3::HdrCapabilities* caps);

    int32_t getMaxVirtualDisplayCount(int32_t* count);

    int32_t getPerFrameMetadataKeys(int64_t display_id,
                                    std::vector<composer3::PerFrameMetadataKey>* keys);

    int32_t getReadbackBufferAttributes(int64_t display_id,
                                        composer3::ReadbackBufferAttributes* attrs);

    int32_t getReadbackBufferFence(int64_t display_id, ndk::ScopedFileDescriptor* acquire_fence);

    int32_t getRenderIntents(int64_t display_id, composer3::ColorMode mode,
                             std::vector<composer3::RenderIntent>* intents);

    int32_t getSupportedContentTypes(int64_t display_id,
                                     std::vector<composer3::ContentType>* types);

    int32_t getDisplayDecorationSupport(int64_t display_id,
                                        std::optional<common::DisplayDecorationSupport>* support);

    int32_t registerCallback(composer3::IComposerCallback* callback);

    int32_t setActiveConfig(int64_t display_id, int32_t config);

    int32_t setActiveConfigWithConstraints(
            int64_t display_id, int32_t config,
            const composer3::VsyncPeriodChangeConstraints& constraints,
            composer3::VsyncPeriodChangeTimeline* timeline);

    int32_t setBootDisplayConfig(int64_t display_id, int32_t config);

    int32_t clearBootDisplayConfig(int64_t display_id);

    int32_t getPreferredBootDisplayConfig(int64_t display_id, int32_t* config);

    int32_t setAutoLowLatencyMode(int64_t display_id, bool on);

    int32_t setColorMode(int64_t display_id, composer3::ColorMode& mode,
                         composer3::RenderIntent& intent);

    int32_t setContentType(int64_t display_id, composer3::ContentType& type);

    int32_t setDisplayedContentSamplingEnabled(int64_t display_id, bool enable,
                                               composer3::FormatColorComponent& component_mask,
                                               int64_t max_frames);

    int32_t setPowerMode(int64_t display_id, composer3::PowerMode& mode);

    int32_t setReadbackBuffer(int64_t display_id, const native_handle_t* buffer,
                              const ndk::ScopedFileDescriptor& release_fence);

    int32_t setVsyncEnabled(int64_t display_id, bool enabled);

    int32_t setIdleTimerEnabled(int64_t display_id, int32_t timeout);

    int32_t acceptDisplayChanges(int64_t display_id);

    int32_t validateDisplay(int64_t display_id, uint32_t* num_types, uint32_t* num_requests);

    int32_t getChangedCompositionTypes(int64_t display_id, std::vector<int64_t>* changed_layer,
                                       std::vector<composer3::Composition>* composition_types);

    int32_t getDisplayRequests(int64_t display_id, int32_t* display_request_mask,
                               std::vector<int64_t>* request_mask_layers,
                               std::vector<int32_t>* request_masks);

    int32_t presentDisplay(int64_t display_id, ndk::ScopedFileDescriptor* present_fence);

    int32_t getReleaseFence(int64_t display_id, std::vector<int64_t>* layers,
                            std::vector<ndk::ScopedFileDescriptor>* release_fences);

    int32_t setColorTransform(int64_t display_id, const std::vector<float>& matrix);

    int32_t setDisplayBrightness(int64_t display_id,
                                 const composer3::DisplayBrightness& display_brightness);

    int32_t setClientTargetCacheSize(int64_t display_id, int32_t buffer_cache_size);

    int32_t setClientTarget(int64_t display_id, int32_t slot, bool use_cache,
                            const native_handle_t* buffer,
                            const ndk::ScopedFileDescriptor& acquire_fence,
                            const common::Dataspace& dataspace,
                            const std::vector<common::Rect>& damage);

    int32_t setOutputBuffer(int64_t display_id, int32_t slot, bool use_cache,
                            const native_handle_t* buffer,
                            const ndk::ScopedFileDescriptor& release_fence);

    int32_t setExpectedPresentTime(int64_t display_id,
                                   const composer3::ClockMonotonicTimestamp& mono_time);

    int32_t getClientTargetPropertyWithBrightness(int64_t display_id,
                                                  composer3::ClientTargetProperty* property,
                                                  float* brightness,
                                                  composer3::DimmingStage* dimming_stage);

    int32_t flushCommand(int64_t display_id);

    int32_t setCursorPosition(int64_t display_id, int64_t layer, const common::Point& position);

    int32_t setLayerBuffer(int64_t display_id, int64_t layer, int32_t slot, bool use_cache,
                           const native_handle_t* buffer,
                           const ndk::ScopedFileDescriptor& acquire_fence);

    int32_t setLayerBlendMode(int64_t display_id, int64_t layer,
                              const composer3::ParcelableBlendMode& parcel);

    int32_t setLayerColor(int64_t display_id, int64_t layer, const composer3::Color& color);

    int32_t setLayerCompositionType(int64_t display_id, int64_t layer,
                                    const composer3::ParcelableComposition& parcel);

    int32_t setLayerColorDataspace(int64_t display_id, int64_t layer,
                                   const composer3::ParcelableDataspace& parcel);

    int32_t setLayerDisplayFrame(int64_t display_id, int64_t layer,
                                 const common::Rect& display_frame);

    int32_t setLayerPlaneAlpha(int64_t display_id, int64_t layer,
                               const composer3::PlaneAlpha& plane_alpha);

    int32_t setLayerSidebandStream(int64_t display_id, int64_t layer,
                                   const native_handle_t* sideband);

    int32_t setLayerSourceCrop(int64_t display_id, int64_t layer, const common::FRect& source_crop);

    int32_t setLayerSurfaceDamage(int64_t display_id, int64_t layer,
                                  const std::vector<std::optional<common::Rect>>& damage);

    int32_t setLayerTransform(int64_t display_id, int64_t layer,
                              const composer3::ParcelableTransform& parcel);

    int32_t setLayerVisibleRegion(int64_t display_id, int64_t layer,
                                  const std::vector<std::optional<common::Rect>>& visible_region);

    int32_t setLayerZOrder(int64_t display_id, int64_t layer, const composer3::ZOrder& z);

    int32_t setLayerColorTransform(int64_t display_id, int64_t layer,
                                   const std::vector<float>& color_transform);

    int32_t setLayerPreFrameMetadataBlobs(
            int64_t display_id, int64_t layer,
            const std::vector<std::optional<composer3::PerFrameMetadataBlob>>& metadata_blob);

    int32_t setLayerPerFrameMetadata(
            int64_t display_id, int64_t layer,
            const std::vector<std::optional<composer3::PerFrameMetadata>>& metadata);

    int32_t setLayerBlockingRegion(int64_t display_id, int64_t layer,
                                   const std::vector<std::optional<common::Rect>>& blocking_region);

    int32_t setLayerBrightness(int64_t display_id, int64_t layer,
                               const composer3::LayerBrightness& layer_brightness);

    void dump(std::string* str);

#if AIDL_VERSION_MINOR >= 2
    int32_t getOverlaySupport(composer3::OverlayProperties* properties);

    int32_t getHdrConversionCapabilities(
            std::vector<common::HdrConversionCapability>* capabilities);

    int32_t setHdrConversionStrategy(const common::HdrConversionStrategy& strategy,
                                     common::Hdr* chosen_hdr);

    int32_t setRefreshRateChangedCallbackDebugEnabled(int64_t display_id, bool enabled);

    int32_t clearLayerBufferSlots(int64_t display_id, int64_t layer,
                                  const std::vector<int32_t>& slots);
#endif

  private:
    // use to initialize all function pointer
    int32_t initFunctionPointer(uint32_t major, uint32_t minor, uint32_t patch);

    // get the function pointer from HWComposer library
    template <typename T>
    bool initFunction(hwc3_function_descriptor_t desc, T* out_fp, size_t* num_must_func,
                      size_t* num_must_failed_func, size_t* num_optional_func,
                      size_t* num_optional_failed_func);

  public:
    // store the callback function from ComposerAdapter
    composer3::IComposerCallback* m_callback;

  private:
    // the pointer of HWComposer
    hwc_device_t* m_hwc_device;

    // list all function of HWComposer. if the boolean value is true, this attribute of the
    // function is MUST.
    std::map<hwc3_function_descriptor_t, bool> m_func_info_map{
            {HWC3_FUNCTION_SET_HWC_VERSION, true},
            // HWC2.1
            {HWC3_FUNCTION_ACCEPT_DISPLAY_CHANGES, true},
            {HWC3_FUNCTION_DESTROY_LAYER, true},
            {HWC3_FUNCTION_DESTROY_VIRTUAL_DISPLAY, true},
            {HWC3_FUNCTION_DUMP, true},
            {HWC3_FUNCTION_GET_ACTIVE_CONFIG, true},
            {HWC3_FUNCTION_GET_CHANGED_COMPOSITION_TYPES, true},
            {HWC3_FUNCTION_GET_CLIENT_TARGET_SUPPORT, true},
            {HWC3_FUNCTION_GET_COLOR_MODES, true},
            {HWC3_FUNCTION_GET_DISPLAY_ATTRIBUTE, true},
            {HWC3_FUNCTION_GET_DISPLAY_CONFIGS, true},
            {HWC3_FUNCTION_GET_DISPLAY_NAME, true},
            {HWC3_FUNCTION_GET_DISPLAY_REQUESTS, true},
            {HWC3_FUNCTION_GET_DISPLAY_TYPE, true},
            {HWC3_FUNCTION_GET_DOZE_SUPPORT, true},
            {HWC3_FUNCTION_GET_HDR_CAPABILITIES, true},
            {HWC3_FUNCTION_GET_MAX_VIRTUAL_DISPLAY_COUNT, true},
            {HWC3_FUNCTION_GET_RELEASE_FENCES, true},
            {HWC3_FUNCTION_PRESENT_DISPLAY, true},
            {HWC3_FUNCTION_REGISTER_CALLBACK, true},
            {HWC3_FUNCTION_SET_ACTIVE_CONFIG, true},
            {HWC3_FUNCTION_SET_COLOR_MODE, true},
            {HWC3_FUNCTION_SET_COLOR_TRANSFORM, true},
#if AIDL_VERSION_MINOR < 4
            {HWC3_FUNCTION_SET_CURSOR_POSITION, true},
            {HWC3_FUNCTION_SET_LAYER_BLEND_MODE, true},
            {HWC3_FUNCTION_SET_LAYER_COLOR, true},
            {HWC3_FUNCTION_SET_LAYER_COMPOSITION_TYPE, true},
            {HWC3_FUNCTION_SET_LAYER_DATASPACE, true},
            {HWC3_FUNCTION_SET_LAYER_DISPLAY_FRAME, true},
            {HWC3_FUNCTION_SET_LAYER_PLANE_ALPHA, true},
            {HWC3_FUNCTION_SET_LAYER_SIDEBAND_STREAM, true},
            {HWC3_FUNCTION_SET_LAYER_SOURCE_CROP, true},
            {HWC3_FUNCTION_SET_LAYER_SURFACE_DAMAGE, true},
            {HWC3_FUNCTION_SET_LAYER_TRANSFORM, true},
            {HWC3_FUNCTION_SET_LAYER_VISIBLE_REGION, true},
            {HWC3_FUNCTION_SET_LAYER_Z_ORDER, true},
#endif
            {HWC3_FUNCTION_SET_POWER_MODE, true},
            {HWC3_FUNCTION_SET_VSYNC_ENABLED, true},
            {HWC3_FUNCTION_VALIDATE_DISPLAY, true},
    // HWC2.2
#if AIDL_VERSION_MINOR < 4
            {HWC3_FUNCTION_SET_LAYER_PER_FRAME_METADATA, true},
#endif
            {HWC3_FUNCTION_GET_PER_FRAME_METADATA_KEYS, true},
            {HWC3_FUNCTION_SET_READBACK_BUFFER, false},
            {HWC3_FUNCTION_GET_READBACK_BUFFER_ATTRIBUTES, false},
            {HWC3_FUNCTION_GET_READBACK_BUFFER_FENCE, false},
            {HWC3_FUNCTION_GET_RENDER_INTENTS, false},
            {HWC3_FUNCTION_SET_COLOR_MODE_WITH_RENDER_INTENT, true},
            {HWC3_FUNCTION_GET_DATASPACE_SATURATION_MATRIX, true},
            // HWC2.3
            {HWC3_FUNCTION_GET_DISPLAY_IDENTIFICATION_DATA, true},
            {HWC3_FUNCTION_GET_DISPLAY_CAPABILITIES, true},
#if AIDL_VERSION_MINOR < 4
            {HWC3_FUNCTION_SET_LAYER_COLOR_TRANSFORM, true},
#endif
            {HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLING_ATTRIBUTES, true},
            {HWC3_FUNCTION_SET_DISPLAYED_CONTENT_SAMPLING_ENABLED, true},
            {HWC3_FUNCTION_GET_DISPLAYED_CONTENT_SAMPLE, true},
#if AIDL_VERSION_MINOR < 4
            {HWC3_FUNCTION_SET_LAYER_PER_FRAME_METADATA_BLOBS, true},
#endif
            {HWC3_FUNCTION_GET_DISPLAY_BRIGHTNESS_SUPPORT, true},
            {HWC3_FUNCTION_SET_DISPLAY_BRIGHTNESS, true},
            // HWC2.4
            {HWC3_FUNCTION_GET_DISPLAY_CONNECTION_TYPE, true},
            {HWC3_FUNCTION_GET_DISPLAY_VSYNC_PERIOD, true},
            {HWC3_FUNCTION_SET_ACTIVE_CONFIG_WITH_CONSTRAINTS, true},
            {HWC3_FUNCTION_SET_AUTO_LOW_LATENCY_MODE, true},
            {HWC3_FUNCTION_GET_SUPPORTED_CONTENT_TYPES, true},
            {HWC3_FUNCTION_SET_CONTENT_TYPE, true},
            {HWC3_FUNCTION_GET_CLIENT_TARGET_PROPERTY, false},
#if AIDL_VERSION_MINOR < 3
            {HWC3_FUNCTION_SET_LAYER_GENERIC_METADATA, true},
            {HWC3_FUNCTION_GET_LAYER_GENERIC_METADATA_KEY, true},
#endif
            // HWC3.1
            {HWC3_FUNCTION_SET_BOOT_DISPLAY_CONFIG, true},
            {HWC3_FUNCTION_CLEAR_BOOT_DISPLAY_CONFIG, true},
            {HWC3_FUNCTION_GET_PREFERRED_BOOT_DISPLAY_CONFIG, true},
#if AIDL_VERSION_MINOR < 4
            {HWC3_FUNCTION_SET_LAYER_BRIGHTNESS, true},
            {HWC3_FUNCTION_SET_BLOCKING_REGION, true},
#endif
            {HWC3_FUNCTION_GET_DISPLAY_DECORATION_SUPPORT, true},
            {HWC3_FUNCTION_SET_IDLE_TIMER_ENABLED, true},
            {HWC3_FUNCTION_GET_DISPLAY_PHYSICAL_ORIENTATION, true},
            {HWC3_FUNCTION_SET_EXPECTED_PRESENT_TIME, true},
            {HWC3_FUNCTION_GET_CLIENT_TARGET_PROPERTY_WITH_BRIGHTNESS, true},
            {HWC3_FUNCTION_CREATE_LAYER_WITH_CACHE_SIZE, true},
#if AIDL_VERSION_MINOR < 4
            {HWC3_FUNCTION_SET_LAYER_BUFFER_WITH_SLOT, true},
#endif
            {HWC3_FUNCTION_CREATE_VIRTUAL_DISPLAY_WITH_CACHE_SIZE, true},
            {HWC3_FUNCTION_SET_OUTPUT_BUFFER_WITH_SLOT, true},
            {HWC3_FUNCTION_SET_CLIENT_TARGET_CACHE_SIZE, true},
            {HWC3_FUNCTION_SET_CLIENT_TARGET_WITH_SLOT, true},
            {HWC3_FUNCTION_FLUSH_COMMAND, true},
    // HWC3.2
#if AIDL_VERSION_MINOR >= 2
            {HWC3_FUNCTION_GET_OVERLAY_SUPPORT, true},
            {HWC3_FUNCTION_GET_HDR_CONVERSION_CAPABILITIES, true},
            {HWC3_FUNCTION_SET_HDR_CONVERSION_STRATEGY, true},
            {HWC3_FUNCTION_SET_REFRESH_RATE_CHANGED_CALLBACK_DEBUG_ENABLED, true},
#if AIDL_VERSION_MINOR < 4
            {HWC3_FUNCTION_CLEAR_LAYER_BUFFER_SLOTS, true},
#endif
#endif
#if AIDL_VERSION_MINOR >= 3
            {HWC3_FUNCTION_GET_DISPLAY_CONFIGURATIONS, true},
            {HWC3_FUNCTION_NOTIFY_EXPECTED_PRESENT, true},
            {HWC3_FUNCTION_CREATE_LAYER_BATCH_COMMAND, true},
#endif
#if AIDL_VERSION_MINOR >= 4
            {HWC3_FUNCTION_SET_LAYER_COMMAND, true},
            {HWC3_FUNCTION_UPDATE_ADDITIONAL_PARAMETER, true},
            {HWC3_FUNCTION_GET_MAX_LAYER_PICTURE_PROFILES, true},
            {HWC3_FUNCTION_START_HDCP_NEGOTIATION, true},
            {HWC3_FUNCTION_GET_LUTS, true},
#endif
    };

    struct HwcFunctionList {
        // HWC2.1
        HWC3_PFN_ACCEPT_DISPLAY_CHANGES m_fp_accept_display_changes;
        HWC3_PFN_DESTROY_LAYER m_fp_destroy_layer;
        HWC3_PFN_DESTROY_VIRTUAL_DISPLAY m_fp_destroy_virtual_display;
        HWC3_PFN_DUMP m_fp_dump;
        HWC3_PFN_GET_ACTIVE_CONFIG m_fp_get_active_config;
        HWC3_PFN_GET_CHANGED_COMPOSITION_TYPES m_fp_get_changed_composition_types;
        HWC3_PFN_GET_CLIENT_TARGET_SUPPORT m_fp_get_client_target_support;
        HWC3_PFN_GET_COLOR_MODES m_fp_get_color_modes;
        HWC3_PFN_GET_DISPLAY_ATTRIBUTE m_fp_get_display_attribute;
        HWC3_PFN_GET_DISPLAY_CONFIGS m_fp_get_display_configs;
        HWC3_PFN_GET_DISPLAY_NAME m_fp_get_display_name;
        HWC3_PFN_GET_DISPLAY_REQUESTS m_fp_get_display_requests;
        HWC3_PFN_GET_DISPLAY_TYPE m_fp_get_display_type;
        HWC3_PFN_GET_DOZE_SUPPORT m_fp_get_doze_support;
        HWC3_PFN_GET_HDR_CAPABILITIES m_fp_get_hdr_capabilities;
        HWC3_PFN_GET_MAX_VIRTUAL_DISPLAY_COUNT m_fp_get_max_virtual_display_count;
        HWC3_PFN_GET_RELEASE_FENCES m_fp_get_release_fences;
        HWC3_PFN_PRESENT_DISPLAY m_fp_present_display;
        HWC3_PFN_REGISTER_CALLBACK m_fp_register_callback;
        HWC3_PFN_SET_ACTIVE_CONFIG m_fp_set_active_config;
        HWC3_PFN_SET_COLOR_MODE m_fp_set_color_mode;
        HWC3_PFN_SET_COLOR_TRANSFORM m_fp_set_color_transform;
        HWC3_PFN_SET_CURSOR_POSITION m_fp_set_cursor_position;
        HWC3_PFN_SET_LAYER_BLEND_MODE m_fp_set_layer_blend_mode;
        HWC3_PFN_SET_LAYER_COLOR m_fp_set_layer_color;
        HWC3_PFN_SET_LAYER_COMPOSITION_TYPE m_fp_set_layer_composition_type;
        HWC3_PFN_SET_LAYER_DATASPACE m_fp_set_layer_dataspace;
        HWC3_PFN_SET_LAYER_DISPLAY_FRAME m_fp_set_layer_display_frame;
        HWC3_PFN_SET_LAYER_PLANE_ALPHA m_fp_set_layer_plane_alpha;
        HWC3_PFN_SET_LAYER_SIDEBAND_STREAM m_fp_set_layer_sideband_stream;
        HWC3_PFN_SET_LAYER_SOURCE_CROP m_fp_set_layer_source_crop;
        HWC3_PFN_SET_LAYER_SURFACE_DAMAGE m_fp_set_layer_surface_damage;
        HWC3_PFN_SET_LAYER_TRANSFORM m_fp_set_layer_transform;
        HWC3_PFN_SET_LAYER_VISIBLE_REGION m_fp_set_layer_visible_region;
        HWC3_PFN_SET_LAYER_Z_ORDER m_fp_set_layer_z_order;
        HWC3_PFN_SET_POWER_MODE m_fp_set_power_mode;
        HWC3_PFN_SET_VSYNC_ENABLED m_fp_set_vsync_enabled;
        HWC3_PFN_VALIDATE_DISPLAY m_fp_validate_display;

        // HWC2.2
        HWC3_PFN_SET_LAYER_PER_FRAME_METADATA m_fp_set_layer_per_frame_metadata;
        HWC3_PFN_GET_PER_FRAME_METADATA_KEYS m_fp_get_per_frame_metadata_keys;
        HWC3_PFN_SET_READBACK_BUFFER m_fp_set_readback_buffer;
        HWC3_PFN_GET_READBACK_BUFFER_ATTRIBUTES m_fp_get_readback_buffer_attributes;
        HWC3_PFN_GET_READBACK_BUFFER_FENCE m_fp_get_readback_buffer_fence;
        HWC3_PFN_GET_RENDER_INTENTS m_fp_get_render_intents;
        HWC3_PFN_SET_COLOR_MODE_WITH_RENDER_INTENT m_fp_set_color_mode_with_render_intent;
        HWC3_PFN_GET_DATASPACE_SATURATION_MATRIX m_fp_get_dataspace_saturation_matrix;

        // HWC2.3
        HWC3_PFN_GET_DISPLAY_IDENTIFICATION_DATA m_fp_get_display_identification_data;
        HWC3_PFN_GET_DISPLAY_CAPABILITIES m_fp_get_display_capabilities;
        HWC3_PFN_SET_LAYER_COLOR_TRANSFORM m_fp_set_layer_color_transform;
        HWC3_PFN_GET_DISPLAYED_CONTENT_SAMPLING_ATTRIBUTES
        m_fp_get_displayed_content_sampling_attributes;
        HWC3_PFN_SET_DISPLAYED_CONTENT_SAMPLING_ENABLED m_fp_set_displayed_content_sampling_enabled;
        HWC3_PFN_GET_DISPLAYED_CONTENT_SAMPLE m_fp_get_displayed_content_sample;
        HWC3_PFN_SET_LAYER_PER_FRAME_METADATA_BLOBS m_fp_set_layer_per_frame_metadata_blobs;
        HWC3_PFN_GET_DISPLAY_BRIGHTNESS_SUPPORT m_fp_get_display_brightness_support;
        HWC3_PFN_SET_DISPLAY_BRIGHTNESS m_fp_set_display_brightness;

        // HWC2.4
        HWC3_PFN_GET_DISPLAY_CONNECTION_TYPE m_fp_get_display_connection_type;
        HWC3_PFN_GET_DISPLAY_VSYNC_PERIOD m_fp_get_display_vsync_period;
        HWC3_PFN_SET_ACTIVE_CONFIG_WITH_CONSTRAINTS m_fp_set_active_config_with_constraints;
        HWC3_PFN_SET_AUTO_LOW_LATENCY_MODE m_fp_set_auto_low_latency_mode;
        HWC3_PFN_GET_SUPPORTED_CONTENT_TYPES m_fp_get_supported_content_types;
        HWC3_PFN_SET_CONTENT_TYPE m_fp_set_content_type;
#if AIDL_VERSION_MINOR < 3
        HWC3_PFN_SET_LAYER_GENERIC_METADATA m_fp_set_layer_generic_metadata;
        HWC3_PFN_GET_LAYER_GENERIC_METADATA_KEY m_fp_get_layer_generic_metadata_key;
#endif

        // HWC3
        HWC3_PFN_SET_HWC_VERSION m_fp_set_hwc_version;

        // HWC3.1
        HWC3_PFN_SET_BOOT_DISPLAY_CONFIG m_fp_set_boot_display_config;
        HWC3_PFN_CLEAR_BOOT_DISPLAY_CONFIG m_fp_clear_boot_display_config;
        HWC3_PFN_GET_PREFERRED_BOOT_DISPLAY_CONFIG m_fp_get_preferred_boot_display_config;
        HWC3_PFN_SET_LAYER_BRIGHTNESS m_fp_set_layer_brightness;
        HWC3_PFN_SET_LAYER_BLOCKING_REGION m_fp_set_layer_blocking_region;
        HWC3_PFN_GET_DISPLAY_DECORATION_SUPPORT m_fp_get_display_decoration_support;
        HWC3_PFN_SET_IDLE_TIMER_ENABLED m_fp_set_idle_timer_enabled;
        HWC3_PFN_GET_DISPLAY_PHYSICAL_ORIENTATION m_fp_get_display_physical_orientation;
        HWC3_PFN_SET_EXPECTED_PRESENT_TIME m_fp_set_expected_present_time;
        HWC3_PFN_GET_CLIENT_TARGET_PROPERTY_WITH_BRIGHTNESS
        m_fp_get_client_target_property_with_brightness;
        HWC3_PFN_CREATE_LAYER_WITH_CACHE_SIZE m_fp_create_layer_with_cache_size;
        HWC3_PFN_SET_LAYER_BUFFER_WITH_SLOT m_fp_set_layer_buffer_with_slot;
        HWC3_PFN_CREATE_VIRTUAL_DISPLAY_WITH_CACHE_SIZE m_fp_create_virtual_display_with_cache_size;
        HWC3_PFN_SET_OUTPUT_BUFFER_WITH_SLOT m_fp_set_output_buffer_with_slot;
        HWC3_PFN_SET_CLIENT_TARGET_CACHE_SIZE m_fp_set_client_target_cache_size;
        HWC3_PFN_SET_CLIENT_TARGET_WITH_SLOT m_fp_set_client_target_with_slot;
        HWC3_PFN_FLUSH_COMMAND m_fp_flush_command;
#if AIDL_VERSION_MINOR >= 2
        HWC3_PFN_GET_OVERLAY_SUPPORT m_fp_get_overlay_support;
        HWC3_PFN_GET_HDR_CONVERSION_CAPABILITIES m_fp_get_hdr_conversion_capabilities;
        HWC3_PFN_SET_HDR_CONVERSION_STRATEGY m_fp_set_hdr_conversion_strategy;
        HWC3_PFN_SET_REFRESH_RATE_CHANGED_CALLBACK_DEBUG_ENABLED
        m_fp_set_refresh_rate_changed_callback_debug_enabled;
        HWC3_PFN_CLEAR_LAYER_BUFFER_SLOTS m_fp_clear_layer_buffer_slots;
#endif
#if AIDL_VERSION_MINOR >= 3
        HWC3_PFN_GET_DISPLAY_CONFIGURATIONS m_fp_get_display_configurations;
        HWC3_PFN_NOTIFY_EXPECTED_PRESENT m_fp_notify_expected_present;
        HWC3_PFN_CREATE_LAYER_BATCH_COMMAND m_fp_create_layer_batch_command;
#endif
#if AIDL_VERSION_MINOR >= 4
        HWC3_PFN_SET_LAYER_COMMAND m_fp_set_layer_command;
        HWC3_PFN_UPDATE_ADDITIONAL_PARAMETER m_fp_update_additional_parameter;
        HWC3_PFN_GET_MAX_LAYER_PICTURE_PROFILES m_fp_get_max_layer_picture_profiles;
        HWC3_PFN_START_HDCP_NEGOTIATION m_fp_start_hdcp_negotiation;
        HWC3_PFN_GET_LUTS m_fp_get_luts;
#endif
    };
    HwcFunctionList m_func_list;
#if AIDL_VERSION_MINOR >= 3
    Hwc3Callbacks m_vendor_callbacks;
#endif
};
