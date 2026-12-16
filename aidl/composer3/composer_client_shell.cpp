/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_shell"

#include "composer_client_shell.h"

#include <android-base/logging.h>
#include <android/binder_ibinder_platform.h>
#include <log/log.h>

#include "conversion.h"

using namespace aidl::android::hardware::graphics;

ComposerClientShell::ComposerClientShell(HwcLoader* loader) : m_callback_on_destroyed(nullptr) {
    m_adapter = ndk::SharedRefBase::make<ComposerAdapter>(loader);
}

ComposerClientShell::~ComposerClientShell() {
    if (m_callback_on_destroyed) {
        m_callback_on_destroyed();
    }
}

//=============================================================================
// IComposer API

ndk::ScopedAStatus ComposerClientShell::getCapabilities(std::vector<composer3::Capability>* caps) {
#if AIDL_VERSION_MINOR >= 2
    std::vector<composer3::Capability> temp;
    int32_t res = m_adapter->getCapabilities(&temp);
    for (composer3::Capability cap : temp) {
        if (cap != composer3::Capability::SKIP_VALIDATE) {
            caps->push_back(cap);
        }
    }
    return toBinderStatus(res);
#else
    return toBinderStatus(m_adapter->getCapabilities(caps));
#endif
}

//=============================================================================
// IComposerClient API

ndk::ScopedAStatus ComposerClientShell::createLayer(int64_t display_id, int32_t buffer_slot_count,
                                                    int64_t* layer) {
    return toBinderStatus(m_adapter->createLayer(display_id, buffer_slot_count, layer));
}

ndk::ScopedAStatus ComposerClientShell::createVirtualDisplay(int32_t width, int32_t height,
                                                             common::PixelFormat format,
                                                             int32_t output_buffer_slot_count,
                                                             composer3::VirtualDisplay* display) {
    return toBinderStatus(m_adapter->createVirtualDisplay(width, height, format,
                                                          output_buffer_slot_count, display));
}

ndk::ScopedAStatus ComposerClientShell::destroyLayer(int64_t display_id, int64_t layer) {
    return toBinderStatus(m_adapter->destroyLayer(display_id, layer));
}

ndk::ScopedAStatus ComposerClientShell::destroyVirtualDisplay(int64_t display_id) {
    return toBinderStatus(m_adapter->destroyVirtualDisplay(display_id));
}

ndk::ScopedAStatus ComposerClientShell::executeCommands(
        const std::vector<composer3::DisplayCommand>& commands,
        std::vector<composer3::CommandResultPayload>* results) {
    return toBinderStatus(m_adapter->executeCommands(commands, results));
}

ndk::ScopedAStatus ComposerClientShell::getActiveConfig(int64_t display_id, int32_t* config) {
    return toBinderStatus(m_adapter->getActiveConfig(display_id, config));
}

ndk::ScopedAStatus ComposerClientShell::getColorModes(
        int64_t display_id, std::vector<composer3::ColorMode>* color_modes) {
    return toBinderStatus(m_adapter->getColorModes(display_id, color_modes));
}

ndk::ScopedAStatus ComposerClientShell::getDataspaceSaturationMatrix(common::Dataspace dataspace,
                                                                     std::vector<float>* matrix) {
    return toBinderStatus(m_adapter->getDataspaceSaturationMatrix(dataspace, matrix));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayAttribute(int64_t display_id, int32_t config,
                                                            composer3::DisplayAttribute attribute,
                                                            int32_t* value) {
    return toBinderStatus(m_adapter->getDisplayAttribute(display_id, config, attribute, value));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayCapabilities(
        int64_t display_id, std::vector<composer3::DisplayCapability>* caps) {
    return toBinderStatus(m_adapter->getDisplayCapabilities(display_id, caps));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayConfigs(int64_t display_id,
                                                          std::vector<int32_t>* configs) {
    return toBinderStatus(m_adapter->getDisplayConfigs(display_id, configs));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayConnectionType(
        int64_t display_id, composer3::DisplayConnectionType* type) {
    return toBinderStatus(m_adapter->getDisplayConnectionType(display_id, type));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayIdentificationData(
        int64_t display_id, composer3::DisplayIdentification* id) {
    return toBinderStatus(m_adapter->getDisplayIdentificationData(display_id, id));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayName(int64_t display_id, std::string* name) {
    return toBinderStatus(m_adapter->getDisplayName(display_id, name));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayVsyncPeriod(int64_t display_id,
                                                              int32_t* vsync_period) {
    return toBinderStatus(m_adapter->getDisplayVsyncPeriod(display_id, vsync_period));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayedContentSample(
        int64_t display_id, int64_t max_frames, int64_t timestamp,
        composer3::DisplayContentSample* samples) {
    return toBinderStatus(
            m_adapter->getDisplayedContentSample(display_id, max_frames, timestamp, samples));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayedContentSamplingAttributes(
        int64_t display_id, composer3::DisplayContentSamplingAttributes* attrs) {
    return toBinderStatus(m_adapter->getDisplayedContentSamplingAttributes(display_id, attrs));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayPhysicalOrientation(
        int64_t display_id, common::Transform* orientation) {
    return toBinderStatus(m_adapter->getDisplayPhysicalOrientation(display_id, orientation));
}

ndk::ScopedAStatus ComposerClientShell::getHdrCapabilities(int64_t display_id,
                                                           composer3::HdrCapabilities* caps) {
    return toBinderStatus(m_adapter->getHdrCapabilities(display_id, caps));
}

ndk::ScopedAStatus ComposerClientShell::getMaxVirtualDisplayCount(int32_t* count) {
    return toBinderStatus(m_adapter->getMaxVirtualDisplayCount(count));
}

ndk::ScopedAStatus ComposerClientShell::getPerFrameMetadataKeys(
        int64_t display_id, std::vector<composer3::PerFrameMetadataKey>* keys) {
    return toBinderStatus(m_adapter->getPerFrameMetadataKeys(display_id, keys));
}

ndk::ScopedAStatus ComposerClientShell::getReadbackBufferAttributes(
        int64_t display_id, composer3::ReadbackBufferAttributes* attrs) {
    return toBinderStatus(m_adapter->getReadbackBufferAttributes(display_id, attrs));
}

ndk::ScopedAStatus ComposerClientShell::getReadbackBufferFence(
        int64_t display_id, ndk::ScopedFileDescriptor* acquire_fence) {
    return toBinderStatus(m_adapter->getReadbackBufferFence(display_id, acquire_fence));
}

ndk::ScopedAStatus ComposerClientShell::getRenderIntents(
        int64_t display_id, composer3::ColorMode mode,
        std::vector<composer3::RenderIntent>* intents) {
    return toBinderStatus(m_adapter->getRenderIntents(display_id, mode, intents));
}

ndk::ScopedAStatus ComposerClientShell::getSupportedContentTypes(
        int64_t display_id, std::vector<composer3::ContentType>* types) {
    return toBinderStatus(m_adapter->getSupportedContentTypes(display_id, types));
}

ndk::ScopedAStatus ComposerClientShell::getDisplayDecorationSupport(
        int64_t display_id, std::optional<common::DisplayDecorationSupport>* support) {
    return toBinderStatus(m_adapter->getDisplayDecorationSupport(display_id, support));
}

ndk::ScopedAStatus ComposerClientShell::registerCallback(
        const std::shared_ptr<composer3::IComposerCallback>& callback) {
    return toBinderStatus(m_adapter->registerCallback(callback));
}

ndk::ScopedAStatus ComposerClientShell::setActiveConfig(int64_t display_id, int32_t config) {
    return toBinderStatus(m_adapter->setActiveConfig(display_id, config));
}

ndk::ScopedAStatus ComposerClientShell::setActiveConfigWithConstraints(
        int64_t display_id, int32_t config,
        const composer3::VsyncPeriodChangeConstraints& constraints,
        composer3::VsyncPeriodChangeTimeline* timeline) {
    return toBinderStatus(
            m_adapter->setActiveConfigWithConstraints(display_id, config, constraints, timeline));
}

ndk::ScopedAStatus ComposerClientShell::setBootDisplayConfig(int64_t display_id, int32_t config) {
    return toBinderStatus(m_adapter->setBootDisplayConfig(display_id, config));
}

ndk::ScopedAStatus ComposerClientShell::clearBootDisplayConfig(int64_t display_id) {
    return toBinderStatus(m_adapter->clearBootDisplayConfig(display_id));
}

ndk::ScopedAStatus ComposerClientShell::getPreferredBootDisplayConfig(int64_t display_id,
                                                                      int32_t* config) {
    return toBinderStatus(m_adapter->getPreferredBootDisplayConfig(display_id, config));
}

ndk::ScopedAStatus ComposerClientShell::setAutoLowLatencyMode(int64_t display_id, bool on) {
    return toBinderStatus(m_adapter->setAutoLowLatencyMode(display_id, on));
}

ndk::ScopedAStatus ComposerClientShell::setClientTargetSlotCount(int64_t display_id,
                                                                 int32_t count) {
    return toBinderStatus(m_adapter->setClientTargetSlotCount(display_id, count));
}

ndk::ScopedAStatus ComposerClientShell::setColorMode(int64_t display_id, composer3::ColorMode mode,
                                                     composer3::RenderIntent intent) {
    return toBinderStatus(m_adapter->setColorMode(display_id, mode, intent));
}

ndk::ScopedAStatus ComposerClientShell::setContentType(int64_t display_id,
                                                       composer3::ContentType type) {
    return toBinderStatus(m_adapter->setContentType(display_id, type));
}

ndk::ScopedAStatus ComposerClientShell::setDisplayedContentSamplingEnabled(
        int64_t display_id, bool enable, composer3::FormatColorComponent component_mask,
        int64_t max_frames) {
    return toBinderStatus(m_adapter->setDisplayedContentSamplingEnabled(
            display_id, enable, component_mask, max_frames));
}

ndk::ScopedAStatus ComposerClientShell::setPowerMode(int64_t display_id,
                                                     composer3::PowerMode mode) {
    return toBinderStatus(m_adapter->setPowerMode(display_id, mode));
}

ndk::ScopedAStatus ComposerClientShell::setReadbackBuffer(
        int64_t display_id, const aidl::android::hardware::common::NativeHandle& buffer,
        const ndk::ScopedFileDescriptor& release_fence) {
    return toBinderStatus(m_adapter->setReadbackBuffer(display_id, buffer, release_fence));
}

ndk::ScopedAStatus ComposerClientShell::setVsyncEnabled(int64_t display_id, bool enabled) {
    return toBinderStatus(m_adapter->setVsyncEnabled(display_id, enabled));
}

ndk::ScopedAStatus ComposerClientShell::setIdleTimerEnabled(int64_t display_id, int32_t timeout) {
    return toBinderStatus(m_adapter->setIdleTimerEnabled(display_id, timeout));
}

#if AIDL_VERSION_MINOR >= 2
ndk::ScopedAStatus ComposerClientShell::getOverlaySupport(
        composer3::OverlayProperties* properties) {
    return toBinderStatus(m_adapter->getOverlaySupport(properties));
}

ndk::ScopedAStatus ComposerClientShell::getHdrConversionCapabilities(
        std::vector<common::HdrConversionCapability>* capabilities) {
    return toBinderStatus(m_adapter->getHdrConversionCapabilities(capabilities));
}

ndk::ScopedAStatus ComposerClientShell::setHdrConversionStrategy(
        const common::HdrConversionStrategy& strategy, common::Hdr* chosen_hdr) {
    return toBinderStatus(m_adapter->setHdrConversionStrategy(strategy, chosen_hdr));
}

ndk::ScopedAStatus ComposerClientShell::setRefreshRateChangedCallbackDebugEnabled(
        int64_t display_id, bool enabled) {
    return toBinderStatus(
            m_adapter->setRefreshRateChangedCallbackDebugEnabled(display_id, enabled));
}
#endif

#if AIDL_VERSION_MINOR >= 3
ndk::ScopedAStatus ComposerClientShell::getDisplayConfigurations(
        int64_t display_id, int32_t max_frame_interval_ns,
        std::vector<composer3::DisplayConfiguration>* configurations) {
    return toBinderStatus(
            m_adapter->getDisplayConfigurations(display_id, max_frame_interval_ns, configurations));
}

ndk::ScopedAStatus ComposerClientShell::notifyExpectedPresent(
        int64_t display_id, const composer3::ClockMonotonicTimestamp& expected_present_time,
        int32_t frame_interval_ns) {
    return toBinderStatus(
            m_adapter->notifyExpectedPresent(display_id, expected_present_time, frame_interval_ns));
}

#endif

#if AIDL_VERSION_MINOR >= 4
ndk::ScopedAStatus ComposerClientShell::getMaxLayerPictureProfiles(int64_t display_id,
                                                                   int32_t* max_profiles) {
    return toBinderStatus(m_adapter->getMaxLayerPictureProfiles(display_id, max_profiles));
}

ndk::ScopedAStatus ComposerClientShell::startHdcpNegotiation(
        int64_t display_id, const aidl::android::hardware::drm::HdcpLevels& levels) {
    return toBinderStatus(m_adapter->startHdcpNegotiation(display_id, levels));
}

ndk::ScopedAStatus ComposerClientShell::getLuts(int64_t display_id,
                                                const std::vector<composer3::Buffer>& buffers,
                                                std::vector<composer3::Luts>* luts) {
    return toBinderStatus(m_adapter->getLuts(display_id, buffers, luts));
}

#endif

//=============================================================================

void ComposerClientShell::setCallbackOnDestroyed(std::function<void()> callback_on_destroyed) {
    m_callback_on_destroyed = callback_on_destroyed;
}

ndk::SpAIBinder ComposerClientShell::createBinder() {
    auto binder = BnComposerClient::createBinder();
    AIBinder_setInheritRt(binder.get(), true);
    return binder;
}

void ComposerClientShell::dumpHwcInfo(std::string* str) {
    m_adapter->dumpHwcInfo(str);
}
