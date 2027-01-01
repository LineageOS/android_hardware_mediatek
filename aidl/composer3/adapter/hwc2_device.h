/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <composer-resources/2.1/ComposerResources.h>
#include <hardware/hwcomposer2.h>

#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "function_list.h"

class Hwc2Device : public hwc_device_t {
  public:
    using ComposerResources = ::android::hardware::graphics::composer::V2_1::hal::ComposerResources;

    static hwc_device_t* create(hw_device_t* device);

  private:
    struct DisplayState {
        std::vector<hwc2_config_t> configs;
        hwc2_config_t preferred_config = 0;
        hwc3_vsync_period_t vsync_period = 0;
    };

    struct Callback {
        hwc_callback_data_t data = nullptr;
        hwc_function_pointer_t function = nullptr;
    };

    explicit Hwc2Device(hwc2_device_t* device);

    static Hwc2Device* from(hwc_device_t* device);

    template <typename PFN>
    PFN get(hwc2_function_descriptor_t descriptor) const;

    template <typename PFN, typename... Args>
    int32_t call(hwc2_function_descriptor_t descriptor, Args... args) const;

    Callback getCallback(int32_t descriptor);
    bool isExternal(hwc3_display_t display);
    void onDisplayConnected(hwc3_display_t display);
    void updateVsyncPeriod(hwc3_display_t display);

    static int close(hw_device_t* device);
    static void getCapabilities(hwc_device_t* device, uint32_t* count, int32_t* capabilities);
    static hwc_function_pointer_t getFunction(hwc_device_t* device, int32_t descriptor);

    static void onHotplug(hwc2_callback_data_t data, hwc2_display_t display, int32_t connection);
    static void onRefresh(hwc2_callback_data_t data, hwc2_display_t display);
    static void onVsync(hwc2_callback_data_t data, hwc2_display_t display, int64_t timestamp);

    // Device
    static int32_t createVirtualDisplay(hwc_device_t* device, uint32_t width, uint32_t height,
                                        int32_t buffer_cache_size, common::PixelFormat* format,
                                        hwc3_display_t* display);
    static int32_t destroyVirtualDisplay(hwc_device_t* device, hwc3_display_t display);
    static void dump(hwc_device_t* device, std::string* str);
    static uint32_t getMaxVirtualDisplayCount(hwc_device_t* device);
    static int32_t registerCallback(hwc_device_t* device, int32_t descriptor,
                                    hwc_callback_data_t data, hwc_function_pointer_t function);
    static int32_t setHwcVersion(uint32_t major, uint32_t minor, uint32_t patch);

    // Display
    static int32_t acceptDisplayChanges(hwc_device_t* device, hwc3_display_t display);
    static int32_t clearBootDisplayConfig(hwc_device_t* device, hwc3_display_t display);
    static int32_t createLayer(hwc_device_t* device, hwc3_display_t display,
                               int32_t buffer_cache_size, hwc3_layer_t* layer);
    static int32_t destroyLayer(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer);
    static int32_t flushCommand(hwc_device_t* device, hwc3_display_t display);
    static int32_t getActiveConfig(hwc_device_t* device, hwc3_display_t display,
                                   hwc3_config_t* config);
    static int32_t getChangedCompositionTypes(hwc_device_t* device, hwc3_display_t display,
                                              std::vector<int64_t>* layers,
                                              std::vector<composer3::Composition>* types);
    static int32_t getClientTargetProperty(hwc_device_t* device, hwc3_display_t display,
                                           composer3::ClientTargetProperty* property,
                                           float* brightness, composer3::DimmingStage* stage);
    static int32_t getClientTargetSupport(hwc_device_t* device, hwc3_display_t display,
                                          uint32_t width, uint32_t height, int32_t format,
                                          int32_t dataspace);
    static int32_t getColorModes(hwc_device_t* device, hwc3_display_t display,
                                 std::vector<composer3::ColorMode>* modes);
    static int32_t getDisplayAttribute(hwc_device_t* device, hwc3_display_t display,
                                       hwc3_config_t config, composer3::DisplayAttribute attribute,
                                       int32_t* value);
    static int32_t getDisplayBrightnessSupport(hwc_device_t* device, hwc3_display_t display,
                                               bool* support);
    static int32_t getDisplayCapabilities(hwc_device_t* device, hwc3_display_t display,
                                          std::vector<composer3::DisplayCapability>* capabilities);
    static int32_t getDisplayConfigs(hwc_device_t* device, hwc3_display_t display,
                                     std::vector<int32_t>* configs);
    static int32_t getDisplayConnectionType(hwc_device_t* device, hwc3_display_t display,
                                            uint32_t* type);
    static int32_t getDisplayIdentificationData(hwc_device_t* device, hwc3_display_t display,
                                                composer3::DisplayIdentification* id);
    static int32_t getDisplayName(hwc_device_t* device, hwc3_display_t display, std::string* name);
    static int32_t getDisplayPhysicalOrientation(hwc_device_t* device, hwc3_display_t display,
                                                 common::Transform* orientation);
    static int32_t getDisplayRequests(hwc_device_t* device, hwc3_display_t display,
                                      int32_t* display_requests, std::vector<int64_t>* layers,
                                      std::vector<int32_t>* layer_requests);
    static int32_t getDisplayType(hwc_device_t* device, hwc3_display_t display, int32_t* type);
    static int32_t getDisplayVsyncPeriod(hwc_device_t* device, hwc3_display_t display,
                                         hwc3_vsync_period_t* period);
    static int32_t getDozeSupport(hwc_device_t* device, hwc3_display_t display, int32_t* support);
    static int32_t getHdrCapabilities(hwc_device_t* device, hwc3_display_t display,
                                      composer3::HdrCapabilities* capabilities);
    static int32_t getPerFrameMetadataKeys(hwc_device_t* device, hwc3_display_t display,
                                           std::vector<composer3::PerFrameMetadataKey>* keys);
    static int32_t getPreferredBootDisplayConfig(hwc_device_t* device, hwc3_display_t display,
                                                 hwc3_config_t* config);
    static int32_t getReleaseFences(hwc_device_t* device, hwc3_display_t display,
                                    std::vector<int64_t>* layers,
                                    std::vector<ndk::ScopedFileDescriptor>* fences);
    static int32_t getRenderIntents(hwc_device_t* device, hwc3_display_t display,
                                    composer3::ColorMode mode,
                                    std::vector<composer3::RenderIntent>* intents);
    static int32_t presentDisplay(hwc_device_t* device, hwc3_display_t display, int32_t* fence);
    static int32_t setActiveConfig(hwc_device_t* device, hwc3_display_t display,
                                   hwc3_config_t config);
    static int32_t setActiveConfigWithConstraints(
            hwc_device_t* device, hwc3_display_t display, hwc3_config_t config,
            const composer3::VsyncPeriodChangeConstraints* constraints,
            composer3::VsyncPeriodChangeTimeline* timeline);
    static int32_t setBootDisplayConfig(hwc_device_t* device, hwc3_display_t display,
                                        hwc3_config_t config);
    static int32_t setClientTarget(hwc_device_t* device, hwc3_display_t display, int32_t slot,
                                   bool use_cache, buffer_handle_t target, int32_t acquire_fence,
                                   common::Dataspace dataspace,
                                   const std::vector<common::Rect>* damage);
    static int32_t setClientTargetCacheSize(hwc_device_t* device, hwc3_display_t display,
                                            int32_t buffer_cache_size);
    static int32_t setColorMode(hwc_device_t* device, hwc3_display_t display, int32_t mode);
    static int32_t setColorModeWithRenderIntent(hwc_device_t* device, hwc3_display_t display,
                                                composer3::ColorMode mode,
                                                composer3::RenderIntent intent);
    static int32_t setColorTransform(hwc_device_t* device, hwc3_display_t display,
                                     const float* matrix, int32_t hint);
    static int32_t setDisplayBrightness(hwc_device_t* device, hwc3_display_t display,
                                        const composer3::DisplayBrightness* brightness);
    static int32_t setExpectedPresentTime(hwc_device_t* device, hwc3_display_t display,
                                          int64_t timestamp);
    static int32_t setOutputBuffer(hwc_device_t* device, hwc3_display_t display, int32_t slot,
                                   bool use_cache, buffer_handle_t buffer, int32_t release_fence);
    static int32_t setPowerMode(hwc_device_t* device, hwc3_display_t display,
                                composer3::PowerMode mode);
    static int32_t setVsyncEnabled(hwc_device_t* device, hwc3_display_t display, bool enabled);
    static int32_t validateDisplay(hwc_device_t* device, hwc3_display_t display,
                                   uint32_t* num_types, uint32_t* num_requests);

    // Layer
    static int32_t setCursorPosition(hwc_device_t* device, hwc3_display_t display,
                                     hwc3_layer_t layer, int32_t x, int32_t y);
    static int32_t setLayerBlendMode(hwc_device_t* device, hwc3_display_t display,
                                     hwc3_layer_t layer, common::BlendMode mode);
    static int32_t setLayerBlockingRegion(hwc_device_t* device, hwc3_display_t display,
                                          hwc3_layer_t layer,
                                          const std::vector<std::optional<common::Rect>>* region);
    static int32_t setLayerBrightness(hwc_device_t* device, hwc3_display_t display,
                                      hwc3_layer_t layer, float brightness);
    static int32_t setLayerBuffer(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
                                  int32_t slot, bool use_cache, buffer_handle_t buffer,
                                  int32_t acquire_fence);
    static int32_t setLayerColor(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
                                 const composer3::Color* color);
    static int32_t setLayerColorTransform(hwc_device_t* device, hwc3_display_t display,
                                          hwc3_layer_t layer, const float* matrix);
    static int32_t setLayerCompositionType(hwc_device_t* device, hwc3_display_t display,
                                           hwc3_layer_t layer, composer3::Composition type);
    static int32_t setLayerDataspace(hwc_device_t* device, hwc3_display_t display,
                                     hwc3_layer_t layer, common::Dataspace dataspace);
    static int32_t setLayerDisplayFrame(hwc_device_t* device, hwc3_display_t display,
                                        hwc3_layer_t layer, const common::Rect* frame);
    static int32_t setLayerPerFrameMetadata(
            hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
            const std::vector<std::optional<composer3::PerFrameMetadata>>* metadata);
    static int32_t setLayerPlaneAlpha(hwc_device_t* device, hwc3_display_t display,
                                      hwc3_layer_t layer, float alpha);
    static int32_t setLayerSidebandStream(hwc_device_t* device, hwc3_display_t display,
                                          hwc3_layer_t layer, const native_handle_t* stream);
    static int32_t setLayerSourceCrop(hwc_device_t* device, hwc3_display_t display,
                                      hwc3_layer_t layer, const common::FRect* crop);
    static int32_t setLayerSurfaceDamage(hwc_device_t* device, hwc3_display_t display,
                                         hwc3_layer_t layer,
                                         const std::vector<std::optional<common::Rect>>* damage);
    static int32_t setLayerTransform(hwc_device_t* device, hwc3_display_t display,
                                     hwc3_layer_t layer, common::Transform transform);
    static int32_t setLayerVisibleRegion(hwc_device_t* device, hwc3_display_t display,
                                         hwc3_layer_t layer,
                                         const std::vector<std::optional<common::Rect>>* visible);
    static int32_t setLayerZOrder(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
                                  uint32_t z);

    hwc2_device_t* m_device;
    std::unique_ptr<ComposerResources> m_resources;

    std::mutex m_mutex;
    std::map<hwc3_display_t, DisplayState> m_displays;
    std::map<int32_t, Callback> m_callbacks;
    std::optional<hwc3_display_t> m_primary_display;
};
