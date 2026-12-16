/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/graphics/composer3/BnComposer.h>
#include <aidl/android/hardware/graphics/composer3/BnComposerClient.h>

#include "composer_adapter.h"
#include "hwc_loader.h"

using namespace aidl::android::hardware::graphics;

class ComposerClientShell : public composer3::BnComposerClient {
  public:
    ComposerClientShell(HwcLoader* loader);
    virtual ~ComposerClientShell();

    // IComposer API
    ndk::ScopedAStatus getCapabilities(std::vector<composer3::Capability>* caps);

    // IComposerClient API
    ndk::ScopedAStatus createLayer(int64_t display_id, int32_t buffer_slot_count,
                                   int64_t* layer) override;

    ndk::ScopedAStatus createVirtualDisplay(int32_t width, int32_t height,
                                            common::PixelFormat format,
                                            int32_t output_buffer_slot_count,
                                            composer3::VirtualDisplay* display) override;

    ndk::ScopedAStatus destroyLayer(int64_t display_id, int64_t layer) override;

    ndk::ScopedAStatus destroyVirtualDisplay(int64_t display_id) override;

    ndk::ScopedAStatus executeCommands(
            const std::vector<composer3::DisplayCommand>& commands,
            std::vector<composer3::CommandResultPayload>* results) override;

    ndk::ScopedAStatus getActiveConfig(int64_t display_id, int32_t* config) override;

    ndk::ScopedAStatus getColorModes(int64_t display_id,
                                     std::vector<composer3::ColorMode>* color_modes) override;

    ndk::ScopedAStatus getDataspaceSaturationMatrix(common::Dataspace dataspace,
                                                    std::vector<float>* matrix) override;

    ndk::ScopedAStatus getDisplayAttribute(int64_t display_id, int32_t config,
                                           composer3::DisplayAttribute attribute,
                                           int32_t* value) override;

    ndk::ScopedAStatus getDisplayCapabilities(
            int64_t display_id, std::vector<composer3::DisplayCapability>* caps) override;

    ndk::ScopedAStatus getDisplayConfigs(int64_t display_id,
                                         std::vector<int32_t>* configs) override;

    ndk::ScopedAStatus getDisplayConnectionType(int64_t display_id,
                                                composer3::DisplayConnectionType* type) override;

    ndk::ScopedAStatus getDisplayIdentificationData(int64_t display_id,
                                                    composer3::DisplayIdentification* id) override;

    ndk::ScopedAStatus getDisplayName(int64_t display_id, std::string* name) override;

    ndk::ScopedAStatus getDisplayVsyncPeriod(int64_t display_id, int32_t* vsync_period) override;

    ndk::ScopedAStatus getDisplayedContentSample(int64_t display_id, int64_t max_frames,
                                                 int64_t timestamp,
                                                 composer3::DisplayContentSample* samples) override;

    ndk::ScopedAStatus getDisplayedContentSamplingAttributes(
            int64_t display_id, composer3::DisplayContentSamplingAttributes* attrs) override;

    ndk::ScopedAStatus getDisplayPhysicalOrientation(int64_t display_id,
                                                     common::Transform* orientation) override;

    ndk::ScopedAStatus getHdrCapabilities(int64_t display_id,
                                          composer3::HdrCapabilities* caps) override;

    ndk::ScopedAStatus getMaxVirtualDisplayCount(int32_t* count) override;

    ndk::ScopedAStatus getPerFrameMetadataKeys(
            int64_t display_id, std::vector<composer3::PerFrameMetadataKey>* keys) override;

    ndk::ScopedAStatus getReadbackBufferAttributes(
            int64_t display_id, composer3::ReadbackBufferAttributes* attrs) override;

    ndk::ScopedAStatus getReadbackBufferFence(int64_t display_id,
                                              ndk::ScopedFileDescriptor* acquire_fence) override;

    ndk::ScopedAStatus getRenderIntents(int64_t display_id, composer3::ColorMode mode,
                                        std::vector<composer3::RenderIntent>* intents) override;

    ndk::ScopedAStatus getSupportedContentTypes(
            int64_t display_id, std::vector<composer3::ContentType>* types) override;

    ndk::ScopedAStatus getDisplayDecorationSupport(
            int64_t display_id, std::optional<common::DisplayDecorationSupport>* support) override;

    ndk::ScopedAStatus registerCallback(
            const std::shared_ptr<composer3::IComposerCallback>& callback) override;

    ndk::ScopedAStatus setActiveConfig(int64_t display_id, int32_t config) override;

    ndk::ScopedAStatus setActiveConfigWithConstraints(
            int64_t display_id, int32_t config,
            const composer3::VsyncPeriodChangeConstraints& constraints,
            composer3::VsyncPeriodChangeTimeline* timeline) override;

    ndk::ScopedAStatus setBootDisplayConfig(int64_t display_id, int32_t config) override;

    ndk::ScopedAStatus clearBootDisplayConfig(int64_t display_id) override;

    ndk::ScopedAStatus getPreferredBootDisplayConfig(int64_t display_id, int32_t* config) override;

    ndk::ScopedAStatus setAutoLowLatencyMode(int64_t display_id, bool on) override;

    ndk::ScopedAStatus setClientTargetSlotCount(int64_t display_id, int32_t count) override;

    ndk::ScopedAStatus setColorMode(int64_t display_id, composer3::ColorMode mode,
                                    composer3::RenderIntent intent) override;

    ndk::ScopedAStatus setContentType(int64_t display_id, composer3::ContentType type) override;

    ndk::ScopedAStatus setDisplayedContentSamplingEnabled(
            int64_t display_id, bool enable, composer3::FormatColorComponent component_mask,
            int64_t max_frames) override;

    ndk::ScopedAStatus setPowerMode(int64_t display_id, composer3::PowerMode mode) override;

    ndk::ScopedAStatus setReadbackBuffer(
            int64_t display_id, const aidl::android::hardware::common::NativeHandle& buffer,
            const ndk::ScopedFileDescriptor& release_fence) override;

    ndk::ScopedAStatus setVsyncEnabled(int64_t display_id, bool enabled) override;

    ndk::ScopedAStatus setIdleTimerEnabled(int64_t display_id, int32_t timeout) override;

#if AIDL_VERSION_MINOR >= 2
    ndk::ScopedAStatus getOverlaySupport(composer3::OverlayProperties* properties) override;

    ndk::ScopedAStatus getHdrConversionCapabilities(
            std::vector<common::HdrConversionCapability>* capabilities) override;

    ndk::ScopedAStatus setHdrConversionStrategy(const common::HdrConversionStrategy& strategy,
                                                common::Hdr* chosen_hdr) override;

    ndk::ScopedAStatus setRefreshRateChangedCallbackDebugEnabled(int64_t display_id,
                                                                 bool enabled) override;
#endif

#if AIDL_VERSION_MINOR >= 3
    ndk::ScopedAStatus getDisplayConfigurations(
            int64_t display_id, int32_t max_frame_interval_ns,
            std::vector<composer3::DisplayConfiguration>* configurations) override;

    ndk::ScopedAStatus notifyExpectedPresent(
            int64_t display_id, const composer3::ClockMonotonicTimestamp& expected_present_time,
            int32_t frame_interval_ns) override;
#endif

#if AIDL_VERSION_MINOR >= 4
    ndk::ScopedAStatus getMaxLayerPictureProfiles(int64_t display_id,
                                                  int32_t* max_profiles) override;

    ndk::ScopedAStatus startHdcpNegotiation(
            int64_t display_id, const aidl::android::hardware::drm::HdcpLevels& levels) override;

    ndk::ScopedAStatus getLuts(int64_t display_id, const std::vector<composer3::Buffer>& buffers,
                               std::vector<composer3::Luts>* luts) override;
#endif

    // common function
    void setCallbackOnDestroyed(std::function<void()> callback_on_destroyed);

    void dumpHwcInfo(std::string* str);

  protected:
    ndk::SpAIBinder createBinder() override;

  private:
    std::function<void()> m_callback_on_destroyed;

    std::shared_ptr<ComposerAdapter> m_adapter;
};
