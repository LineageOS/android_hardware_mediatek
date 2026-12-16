/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/graphics/composer3/BnComposer.h>
#include <aidl/android/hardware/graphics/composer3/BnComposerClient.h>
#include <android/hardware/graphics/composer3/ComposerServiceWriter.h>

#include <memory>
#include <mutex>

#include "hwc_loader.h"
#include "resource_manager.h"

using namespace aidl::android::hardware::graphics;

class ComposerAdapter : public composer3::IComposerCallback {
  public:
    ComposerAdapter(HwcLoader* loader);
    ~ComposerAdapter();

    // IComposer API
    int32_t getCapabilities(std::vector<composer3::Capability>* caps);

    // IComposerClient API
    int32_t createLayer(int64_t display_id, int32_t buffer_slot_count, int64_t* layer);

    int32_t createVirtualDisplay(int32_t width, int32_t height, common::PixelFormat format,
                                 int32_t output_buffer_slot_count,
                                 composer3::VirtualDisplay* virtual_display);

    int32_t destroyLayer(int64_t display_id, int64_t layer);

    int32_t destroyVirtualDisplay(int64_t display_id);

    int32_t executeCommands(const std::vector<composer3::DisplayCommand>& commands,
                            std::vector<composer3::CommandResultPayload>* results);

    int32_t getActiveConfig(int64_t display_id, int32_t* config);

    int32_t getColorModes(int64_t display_id, std::vector<composer3::ColorMode>* color_modes);

    int32_t getDataspaceSaturationMatrix(common::Dataspace dataspace, std::vector<float>* matrix);

    int32_t getDisplayAttribute(int64_t display_id, int32_t config,
                                composer3::DisplayAttribute attribute, int32_t* value);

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

    int32_t registerCallback(const std::shared_ptr<composer3::IComposerCallback>& callback);

    int32_t setActiveConfig(int64_t display_id, int32_t config);

    int32_t setActiveConfigWithConstraints(
            int64_t display_id, int32_t config,
            const composer3::VsyncPeriodChangeConstraints& constraints,
            composer3::VsyncPeriodChangeTimeline* timeline);

    int32_t setBootDisplayConfig(int64_t display_id, int32_t config);

    int32_t clearBootDisplayConfig(int64_t display_id);

    int32_t getPreferredBootDisplayConfig(int64_t display_id, int32_t* config);

    int32_t setAutoLowLatencyMode(int64_t display_id, bool on);

    int32_t setClientTargetSlotCount(int64_t display_id, int32_t count);

    int32_t setColorMode(int64_t display_id, composer3::ColorMode mode,
                         composer3::RenderIntent intent);

    int32_t setContentType(int64_t display_id, composer3::ContentType type);

    int32_t setDisplayedContentSamplingEnabled(int64_t display_id, bool enable,
                                               composer3::FormatColorComponent component_mask,
                                               int64_t max_frames);

    int32_t setPowerMode(int64_t display_id, composer3::PowerMode mode);

    int32_t setReadbackBuffer(int64_t display_id,
                              const aidl::android::hardware::common::NativeHandle& buffer,
                              const ndk::ScopedFileDescriptor& release_fence);

    int32_t setVsyncEnabled(int64_t display_id, bool enabled);

    int32_t setIdleTimerEnabled(int64_t display_id, int32_t timeout);

#if AIDL_VERSION_MINOR >= 2
    int32_t getOverlaySupport(composer3::OverlayProperties* properties);

    int32_t getHdrConversionCapabilities(
            std::vector<common::HdrConversionCapability>* capabilities);

    int32_t setHdrConversionStrategy(const common::HdrConversionStrategy& strategy,
                                     common::Hdr* chosen_hdr);

    int32_t setRefreshRateChangedCallbackDebugEnabled(int64_t display_id, bool enabled);
#endif

#if AIDL_VERSION_MINOR >= 3
    int32_t getDisplayConfigurations(int64_t display_id, int32_t max_frame_interval_ns,
                                     std::vector<composer3::DisplayConfiguration>* configurations);
    int32_t notifyExpectedPresent(int64_t display_id,
                                  const composer3::ClockMonotonicTimestamp& expected_present_time,
                                  int32_t frame_interval_ns);
#endif

#if AIDL_VERSION_MINOR >= 4
    int32_t getMaxLayerPictureProfiles(int64_t display_id, int32_t* max_profiles);
    int32_t startHdcpNegotiation(int64_t display_id,
                                 const aidl::android::hardware::drm::HdcpLevels& levels);
    int32_t getLuts(int64_t display_id, const std::vector<composer3::Buffer>& buffers,
                    std::vector<composer3::Luts>* luts);
#endif

    // IComposerCallback API
    ndk::ScopedAStatus onHotplug(int64_t in_display, bool in_connected) override;

    ndk::ScopedAStatus onRefresh(int64_t in_display) override;

    ndk::ScopedAStatus onSeamlessPossible(int64_t in_display) override;

    ndk::ScopedAStatus onVsync(int64_t in_display, int64_t in_timestamp,
                               int32_t in_vsync_period_nanos) override;

    ndk::ScopedAStatus onVsyncPeriodTimingChanged(
            int64_t in_display,
            const composer3::VsyncPeriodChangeTimeline& in_updated_timeline) override;

    ndk::ScopedAStatus onVsyncIdle(int64_t in_display) override;

#if AIDL_VERSION_MINOR >= 2
    ndk::ScopedAStatus onRefreshRateChangedDebug(
            const composer3::RefreshRateChangedDebugData& in_data) override;
#endif

#if AIDL_VERSION_MINOR >= 3
    ndk::ScopedAStatus onHotplugEvent(int64_t in_display,
                                      common::DisplayHotplugEvent event) override;
#endif

#if AIDL_VERSION_MINOR >= 4
    ndk::ScopedAStatus onHdcpLevelsChanged(
            int64_t in_display, const aidl::android::hardware::drm::HdcpLevels& levels) override;
#endif

    ndk::SpAIBinder asBinder() override;

    bool isRemote() override;

    ndk::ScopedAStatus getInterfaceVersion(int32_t* _aidl_return) override;

    ndk::ScopedAStatus getInterfaceHash(std::string* _aidl_return) override;

    void dumpHwcInfo(std::string* str);

  private:
    void updateHotplugResources(int64_t display_id, bool connected);

    // use to release the cache of client target
    void cleanDisplayClientTargetResource(int64_t display_id);

    // use to release the cache of output buffer
    void cleanDisplayOutputBufferResource(int64_t display_id);

    // notify hwc this client is end, so destroy all display, layer. then try to show a frame
    // without any layer.
    void releaseAllResource();

    // process the display command
    void executeDisplayCommand(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                               const composer3::DisplayCommand& display_command);

    // process the layer command
    void executeLayerCommand(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                             int64_t display_id, const composer3::LayerCommand& layer_command);

    // execute the related display command
    void setDisplayColorTransformMatrix(composer3::impl::ComposerServiceWriter& writer,
                                        int32_t index, int64_t display_id,
                                        const composer3::DisplayCommand& display_command);
    void setDisplayBrightness(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                              int64_t display_id, const composer3::DisplayCommand& display_command);
    void setDisplayClientTarget(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                int64_t display_id,
                                const composer3::DisplayCommand& display_command);
    void setDisplayVirtualDisplayOutputBuffer(composer3::impl::ComposerServiceWriter& writer,
                                              int32_t index, int64_t display_id,
                                              const composer3::DisplayCommand& display_command);

    void validateDisplay(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                         int64_t display_id, const composer3::DisplayCommand& display_command);
    void acceptDisplayChanges(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                              int64_t display_id, const composer3::DisplayCommand& dispay_command);
    void presentDisplay(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                        int64_t display_id, const composer3::DisplayCommand& display_command);
    void presentOrValidateDisplay(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                  int64_t display_id,
                                  const composer3::DisplayCommand& display_command);
    void flushCommand(int32_t index, int64_t display_id,
                      const composer3::DisplayCommand& display_command);

    int32_t validateDisplayAndWriteCommand(composer3::impl::ComposerServiceWriter& writer,
                                           int32_t index, int64_t display_id);
    int32_t validateDisplayImpl(int64_t display_id, std::vector<int64_t>* changed_layers,
                                std::vector<composer3::Composition>* changed_types,
                                int32_t* display_request_mask,
                                std::vector<int64_t>* requested_layers,
                                std::vector<int32_t>* requested_masks);
    int32_t presentDisplayAndWriteCommand(composer3::impl::ComposerServiceWriter& writer,
                                          int64_t display_id);
    int32_t presentDisplayImpl(int64_t display_id, ndk::ScopedFileDescriptor* present_fence,
                               std::vector<int64_t>* layers,
                               std::vector<ndk::ScopedFileDescriptor>* release_fences);
    int32_t getClientTargetPropertyAndWriteCommand(composer3::impl::ComposerServiceWriter& writer,
                                                   int64_t display_id);

    // execute the related layer command
    void setLayerCursorPosition(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                int64_t display_id, int64_t layer,
                                const composer3::LayerCommand& layer_command);
    void setLayerBuffer(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                        int64_t display_id, int64_t layer,
                        const composer3::LayerCommand& layer_command);
    void setLayerSurfaceDamage(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                               int64_t display_id, int64_t layer,
                               const composer3::LayerCommand& layer_command);
    void setLayerBlendMode(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                           int64_t display_id, int64_t layer,
                           const composer3::LayerCommand& layer_command);
    void setLayerColor(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                       int64_t display_id, int64_t layer,
                       const composer3::LayerCommand& layer_command);
    void setLayerComposition(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                             int64_t display_id, int64_t layer,
                             const composer3::LayerCommand& layer_command);
    void setLayerDataspace(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                           int64_t display_id, int64_t layer,
                           const composer3::LayerCommand& layer_command);
    void setLayerDisplayFrame(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                              int64_t display_id, int64_t layer,
                              const composer3::LayerCommand& layer_command);
    void setLayerPlaneAlpha(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                            int64_t display_id, int64_t layer,
                            const composer3::LayerCommand& layer_command);
    void setLayerSidebandStream(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                int64_t display_id, int64_t layer,
                                const composer3::LayerCommand& layer_command);
    void setLayerSourceCrop(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                            int64_t display_id, int64_t layer,
                            const composer3::LayerCommand& layer_command);
    void setLayerTransform(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                           int64_t display_id, int64_t layer,
                           const composer3::LayerCommand& layer_command);
    void setLayerVisibleRegion(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                               int64_t display_id, int64_t layer,
                               const composer3::LayerCommand& layer_command);
    void setLayerZOrder(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                        int64_t display_id, int64_t layer,
                        const composer3::LayerCommand& layer_command);
    void setLayerColorTransform(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                int64_t display_id, int64_t layer,
                                const composer3::LayerCommand& layer_command);
    void setLayerBrightness(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                            int64_t display_id, int64_t layer,
                            const composer3::LayerCommand& layer_command);
    void setLayerPerFrameMetadata(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                  int64_t display_id, int64_t layer,
                                  const composer3::LayerCommand& layer_command);
    void setLayerPerFrameMetadataBlob(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                      int64_t display_id, int64_t layer,
                                      const composer3::LayerCommand& layer_command);
    void setLayerBlockingRegion(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                                int64_t display_id, int64_t layer,
                                const composer3::LayerCommand& layer_command);
#if AIDL_VERSION_MINOR >= 2
    void clearLayerBufferSlots(composer3::impl::ComposerServiceWriter& writer, int32_t index,
                               int64_t display_id, int64_t layer,
                               const composer3::LayerCommand& layer_command);
#endif

    // get the Capability of HWComposer
    void initCapability();

    // check the HWComposer whether it is supprt the assigned capability
    bool hasCapability(composer3::Capability request);

  private:
    // the life cycle is controlled by ComposerShell, so do not touch it
    HwcLoader* m_loader;

    // use to manage the HWComposer resource, e.g. display, layer and buffer cache
    std::unique_ptr<ResourceManager> m_resource;

    // store the callback function from SurfaceFlinger
    std::shared_ptr<composer3::IComposerCallback> m_callback;

    // use to record the error number and returned information

    // store the HWComposer's capability
    std::vector<composer3::Capability> m_capability;

    // when the capability has PRESENT_FENCE_IS_NOT_RELIABLE, clear the flag
    // we do not want to send invalid present fence to client
    bool m_reliable_present_fence;
};
