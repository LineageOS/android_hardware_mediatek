/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_adapter"

#include "composer_adapter.h"

#include <inttypes.h>
#include <log/log.h>
#include <utils/Trace.h>

#include <aidlcommonsupport/NativeHandle.h>

#include "conversion.h"

using namespace aidl::android::hardware::graphics;
using composer3::impl::ComposerServiceWriter;

ComposerAdapter::ComposerAdapter(HwcLoader* loader)
    : m_loader(loader), m_reliable_present_fence(true) {
    m_resource = std::make_unique<ResourceManager>();
    initCapability();
}

ComposerAdapter::~ComposerAdapter() {
    m_loader->m_dispatcher->unregisterCallback();
    releaseAllResource();
}

//=============================================================================
// IComposer API

int32_t ComposerAdapter::getCapabilities(std::vector<composer3::Capability>* caps) {
    *caps = m_capability;
    return 0;
}

//=============================================================================
// IComposerClient API

int32_t ComposerAdapter::createLayer(int64_t display_id, int32_t buffer_slot_count,
                                     int64_t* layer) {
    int32_t res = m_loader->m_dispatcher->createLayer(display_id, buffer_slot_count, layer);
    if (!res) {
        res = m_resource->addLayer(display_id, *layer, buffer_slot_count);
        if (res) {
            ALOGW("(%" PRId64 ")failed to add layer(%" PRId64 ") into resource manager: %d",
                  display_id, *layer, res);
            *layer = 0;
        }
    }
    return res;
}

int32_t ComposerAdapter::createVirtualDisplay(int32_t width, int32_t height,
                                              common::PixelFormat format,
                                              int32_t output_buffer_slot_count,
                                              composer3::VirtualDisplay* virtual_display) {
    int32_t res = m_loader->m_dispatcher->createVirtualDisplay(
            width, height, output_buffer_slot_count, format, virtual_display);
    if (!res) {
        res = m_resource->addVirtualDisplay(virtual_display->display, output_buffer_slot_count);
        if (res) {
            ALOGW("failed to add virtual display(%" PRId64 ") into resource manager: %d",
                  virtual_display->display, res);
        }
    }
    return res;
}

int32_t ComposerAdapter::destroyLayer(int64_t display_id, int64_t layer) {
    int32_t res = m_loader->m_dispatcher->destroyLayer(display_id, layer);
    if (!res) {
        res = m_resource->removeLayer(display_id, layer);
        if (res) {
            ALOGW("(%" PRId64 ")failed to remove layer(%" PRId64 ") from resource manager: %d",
                  display_id, layer, res);
        }
    }
    return res;
}

int32_t ComposerAdapter::destroyVirtualDisplay(int64_t display_id) {
    int32_t res = m_loader->m_dispatcher->destroyVirtualDisplay(display_id);
    if (!res) {
        res = m_resource->removeDisplay(display_id);
        if (res) {
            ALOGW("failed to remove display(%" PRId64 ") from resource manager: %d", display_id,
                  res);
        }
    }
    return res;
}

int32_t ComposerAdapter::executeCommands(const std::vector<composer3::DisplayCommand>& commands,
                                         std::vector<composer3::CommandResultPayload>* results) {
    ATRACE_CALL();
    ComposerServiceWriter writer;

    int32_t index = 0;
    for (const composer3::DisplayCommand& command : commands) {
        executeDisplayCommand(writer, index, command);
        index++;
    }

    *results = writer.getPendingCommandResults();
    return 0;
}

int32_t ComposerAdapter::getActiveConfig(int64_t display_id, int32_t* config) {
    return m_loader->m_dispatcher->getActiveConfig(display_id, config);
}

int32_t ComposerAdapter::getColorModes(int64_t display_id,
                                       std::vector<composer3::ColorMode>* color_modes) {
    return m_loader->m_dispatcher->getColorModes(display_id, color_modes);
}

int32_t ComposerAdapter::getDataspaceSaturationMatrix(common::Dataspace dataspace,
                                                      std::vector<float>* matrix) {
    return m_loader->m_dispatcher->getDataspaceSaturationMatrix(dataspace, matrix);
}

int32_t ComposerAdapter::getDisplayAttribute(int64_t display_id, int32_t config,
                                             composer3::DisplayAttribute attribute,
                                             int32_t* value) {
    return m_loader->m_dispatcher->getDisplayAttribute(display_id, config, attribute, value);
}

int32_t ComposerAdapter::getDisplayCapabilities(int64_t display_id,
                                                std::vector<composer3::DisplayCapability>* caps) {
    return m_loader->m_dispatcher->getDisplayCapabilities(display_id, caps);
}

int32_t ComposerAdapter::getDisplayConfigs(int64_t display_id, std::vector<int32_t>* configs) {
    return m_loader->m_dispatcher->getDisplayConfigs(display_id, configs);
}

int32_t ComposerAdapter::getDisplayConnectionType(int64_t display_id,
                                                  composer3::DisplayConnectionType* type) {
    return m_loader->m_dispatcher->getDisplayConnectionType(display_id, type);
}

int32_t ComposerAdapter::getDisplayIdentificationData(int64_t display_id,
                                                      composer3::DisplayIdentification* id) {
    return m_loader->m_dispatcher->getDisplayIdentificationData(display_id, id);
}

int32_t ComposerAdapter::getDisplayName(int64_t display_id, std::string* name) {
    return m_loader->m_dispatcher->getDisplayName(display_id, name);
}

int32_t ComposerAdapter::getDisplayVsyncPeriod(int64_t display_id, int32_t* vsync_period) {
    return m_loader->m_dispatcher->getDisplayVsyncPeriod(display_id, vsync_period);
}

int32_t ComposerAdapter::getDisplayedContentSample(int64_t display_id, int64_t max_frames,
                                                   int64_t timestamp,
                                                   composer3::DisplayContentSample* samples) {
    return m_loader->m_dispatcher->getDisplayedContentSample(display_id, max_frames, timestamp,
                                                             samples);
}

int32_t ComposerAdapter::getDisplayedContentSamplingAttributes(
        int64_t display_id, composer3::DisplayContentSamplingAttributes* attrs) {
    return m_loader->m_dispatcher->getDisplayedContentSamplingAttributes(display_id, attrs);
}

int32_t ComposerAdapter::getDisplayPhysicalOrientation(int64_t display_id,
                                                       common::Transform* orientation) {
    return m_loader->m_dispatcher->getDisplayPhysicalOrientation(display_id, orientation);
}

int32_t ComposerAdapter::getHdrCapabilities(int64_t display_id, composer3::HdrCapabilities* caps) {
    return m_loader->m_dispatcher->getHdrCapabilities(display_id, caps);
}

int32_t ComposerAdapter::getMaxVirtualDisplayCount(int32_t* count) {
    return m_loader->m_dispatcher->getMaxVirtualDisplayCount(count);
}

int32_t ComposerAdapter::getPerFrameMetadataKeys(
        int64_t display_id, std::vector<composer3::PerFrameMetadataKey>* keys) {
    return m_loader->m_dispatcher->getPerFrameMetadataKeys(display_id, keys);
}

int32_t ComposerAdapter::getReadbackBufferAttributes(int64_t display_id,
                                                     composer3::ReadbackBufferAttributes* attrs) {
    return m_loader->m_dispatcher->getReadbackBufferAttributes(display_id, attrs);
}

int32_t ComposerAdapter::getReadbackBufferFence(int64_t display_id,
                                                ndk::ScopedFileDescriptor* acquire_fence) {
    return m_loader->m_dispatcher->getReadbackBufferFence(display_id, acquire_fence);
}

int32_t ComposerAdapter::getRenderIntents(int64_t display_id, composer3::ColorMode mode,
                                          std::vector<composer3::RenderIntent>* intents) {
    return m_loader->m_dispatcher->getRenderIntents(display_id, mode, intents);
    ;
}

int32_t ComposerAdapter::getSupportedContentTypes(int64_t display_id,
                                                  std::vector<composer3::ContentType>* types) {
    return m_loader->m_dispatcher->getSupportedContentTypes(display_id, types);
}

int32_t ComposerAdapter::getDisplayDecorationSupport(
        int64_t display_id, std::optional<common::DisplayDecorationSupport>* support) {
    return m_loader->m_dispatcher->getDisplayDecorationSupport(display_id, support);
}

int32_t ComposerAdapter::registerCallback(
        const std::shared_ptr<composer3::IComposerCallback>& callback) {
    if (callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
    }
    m_callback = callback;
    return m_loader->m_dispatcher->registerCallback(this);
}

int32_t ComposerAdapter::setActiveConfig(int64_t display_id, int32_t config) {
    return m_loader->m_dispatcher->setActiveConfig(display_id, config);
}

int32_t ComposerAdapter::setActiveConfigWithConstraints(
        int64_t display_id, int32_t config,
        const composer3::VsyncPeriodChangeConstraints& constraints,
        composer3::VsyncPeriodChangeTimeline* timeline) {
    return m_loader->m_dispatcher->setActiveConfigWithConstraints(display_id, config, constraints,
                                                                  timeline);
}

int32_t ComposerAdapter::setBootDisplayConfig(int64_t display_id, int32_t config) {
    return m_loader->m_dispatcher->setBootDisplayConfig(display_id, config);
}

int32_t ComposerAdapter::clearBootDisplayConfig(int64_t display_id) {
    return m_loader->m_dispatcher->clearBootDisplayConfig(display_id);
}

int32_t ComposerAdapter::getPreferredBootDisplayConfig(int64_t display_id, int32_t* config) {
    return m_loader->m_dispatcher->getPreferredBootDisplayConfig(display_id, config);
}

int32_t ComposerAdapter::setAutoLowLatencyMode(int64_t display_id, bool on) {
    return m_loader->m_dispatcher->setAutoLowLatencyMode(display_id, on);
}

int32_t ComposerAdapter::setClientTargetSlotCount(int64_t display_id, int32_t count) {
    m_resource->setDisplayClientTargetCacheSize(display_id, count);
    return m_loader->m_dispatcher->setClientTargetCacheSize(display_id, count);
}

int32_t ComposerAdapter::setColorMode(int64_t display_id, composer3::ColorMode mode,
                                      composer3::RenderIntent intent) {
    return m_loader->m_dispatcher->setColorMode(display_id, mode, intent);
}

int32_t ComposerAdapter::setContentType(int64_t display_id, composer3::ContentType type) {
    return m_loader->m_dispatcher->setContentType(display_id, type);
}

int32_t ComposerAdapter::setDisplayedContentSamplingEnabled(
        int64_t display_id, bool enable, composer3::FormatColorComponent component_mask,
        int64_t max_frames) {
    return m_loader->m_dispatcher->setDisplayedContentSamplingEnabled(display_id, enable,
                                                                      component_mask, max_frames);
}

int32_t ComposerAdapter::setPowerMode(int64_t display_id, composer3::PowerMode mode) {
    return m_loader->m_dispatcher->setPowerMode(display_id, mode);
    ;
}

int32_t ComposerAdapter::setReadbackBuffer(
        int64_t display_id, const aidl::android::hardware::common::NativeHandle& buffer,
        const ndk::ScopedFileDescriptor& release_fence) {
    native_handle_t* out_handle = android::makeFromAidl(buffer);
    int32_t res = m_loader->m_dispatcher->setReadbackBuffer(display_id, out_handle, release_fence);
    if (res) {
        ALOGW("%" PRId64 ": failed to set readback buffer: %d", display_id, res);
    }

    if (out_handle) {
        native_handle_delete(out_handle);
    }
    return res;
}

int32_t ComposerAdapter::setVsyncEnabled(int64_t display_id, bool enabled) {
    return m_loader->m_dispatcher->setVsyncEnabled(display_id, enabled);
    ;
}

int32_t ComposerAdapter::setIdleTimerEnabled(int64_t display_id, int32_t timeout) {
    return m_loader->m_dispatcher->setIdleTimerEnabled(display_id, timeout);
}

//=============================================================================
// IComposerCallback API

void ComposerAdapter::updateHotplugResources(int64_t in_display, bool in_connected) {
    if (in_connected) {
        if (m_resource->hasDisplay(in_display)) {
            cleanDisplayClientTargetResource(in_display);
            cleanDisplayOutputBufferResource(in_display);
            m_resource->removeDisplay(in_display);
        }
        m_resource->addPhysicalDisplay(in_display);
    } else {
        m_resource->removeDisplay(in_display);
    }
}

ndk::ScopedAStatus ComposerAdapter::onHotplug(int64_t in_display, bool in_connected) {
    updateHotplugResources(in_display, in_connected);

    if (m_callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
        return ndk::ScopedAStatus::ok();
    }
    auto res = m_callback->onHotplug(in_display, in_connected);
    if (!res.isOk()) {
        ALOGW("failed to send %s: %s", __func__, res.getMessage());
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus ComposerAdapter::onRefresh(int64_t in_display) {
    m_resource->setDisplayMustValidateState(in_display, true);
    if (m_callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
        return ndk::ScopedAStatus::ok();
    }
    auto res = m_callback->onRefresh(in_display);
    if (!res.isOk()) {
        ALOGW("failed to send %s: %s", __func__, res.getMessage());
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus ComposerAdapter::onSeamlessPossible(int64_t in_display) {
    if (m_callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
        return ndk::ScopedAStatus::ok();
    }
    auto res = m_callback->onSeamlessPossible(in_display);
    if (!res.isOk()) {
        ALOGW("failed to send %s: %s", __func__, res.getMessage());
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus ComposerAdapter::onVsync(int64_t in_display, int64_t in_timestamp,
                                            int32_t in_vsync_period_nanos) {
    if (m_callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
        return ndk::ScopedAStatus::ok();
    }
    auto res = m_callback->onVsync(in_display, in_timestamp, in_vsync_period_nanos);
    if (!res.isOk()) {
        ALOGW("failed to send %s: %s", __func__, res.getMessage());
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus ComposerAdapter::onVsyncPeriodTimingChanged(
        int64_t in_display, const composer3::VsyncPeriodChangeTimeline& in_updated_timeline) {
    if (m_callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
        return ndk::ScopedAStatus::ok();
    }
    auto res = m_callback->onVsyncPeriodTimingChanged(in_display, in_updated_timeline);
    if (!res.isOk()) {
        ALOGW("failed to send %s: %s", __func__, res.getMessage());
    }
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus ComposerAdapter::onVsyncIdle(int64_t in_display) {
    if (m_callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
        return ndk::ScopedAStatus::ok();
    }
    auto res = m_callback->onVsyncIdle(in_display);
    if (!res.isOk()) {
        ALOGW("failed to send %s: %s", __func__, res.getMessage());
    }
    return ndk::ScopedAStatus::ok();
}

#if AIDL_VERSION_MINOR >= 2
ndk::ScopedAStatus ComposerAdapter::onRefreshRateChangedDebug(
        const composer3::RefreshRateChangedDebugData& in_data) {
    if (m_callback == nullptr) {
        ALOGE("%s: composer callback of ComposerAdapter is nullptr", __func__);
        return ndk::ScopedAStatus::ok();
    }
    auto res = m_callback->onRefreshRateChangedDebug(in_data);
    if (!res.isOk()) {
        ALOGW("failed to send %s: %s", __func__, res.getMessage());
    }
    return ndk::ScopedAStatus::ok();
}
#endif

#if AIDL_VERSION_MINOR >= 3
ndk::ScopedAStatus ComposerAdapter::onHotplugEvent(int64_t in_display,
                                                   common::DisplayHotplugEvent event) {
    switch (event) {
        case common::DisplayHotplugEvent::CONNECTED:
            updateHotplugResources(in_display, true);
            break;
        case common::DisplayHotplugEvent::DISCONNECTED:
            updateHotplugResources(in_display, false);
            break;
        default:
            break;
    }

    if (m_callback != nullptr) {
        auto res = m_callback->onHotplugEvent(in_display, event);
        if (!res.isOk()) {
            ALOGW("failed to send %s: %s", __func__, res.getMessage());
        }
    }
    return ndk::ScopedAStatus::ok();
}
#endif

#if AIDL_VERSION_MINOR >= 4
ndk::ScopedAStatus ComposerAdapter::onHdcpLevelsChanged(
        int64_t in_display, const aidl::android::hardware::drm::HdcpLevels& levels) {
    if (m_callback != nullptr) {
        auto res = m_callback->onHdcpLevelsChanged(in_display, levels);
        if (!res.isOk()) {
            ALOGW("failed to send %s: %s", __func__, res.getMessage());
        }
    }
    return ndk::ScopedAStatus::ok();
}
#endif

ndk::SpAIBinder ComposerAdapter::asBinder() {
    return ndk::SpAIBinder();
}

bool ComposerAdapter::isRemote() {
    return false;
}

//=============================================================================
// member function

void ComposerAdapter::cleanDisplayClientTargetResource(int64_t display_id) {
    size_t cache_size = 0;
    int32_t res = 0;

    res = m_resource->getDisplayClientTargetCacheSize(display_id, &cache_size);
    if (res) {
        ALOGE("failed to clean client target cache for display %" PRIu64 ": %d", display_id, res);
    } else {
        for (size_t i = 0; i < cache_size; i++) {
            const native_handle_t* out_handle = nullptr;

            ndk::ScopedFileDescriptor acquire_fence(-1);
            common::Dataspace dataspace(common::Dataspace::UNKNOWN);
            std::vector<common::Rect> damage;
            res = m_loader->m_dispatcher->setClientTarget(display_id, static_cast<int32_t>(i),
                                                          false, out_handle, acquire_fence,
                                                          dataspace, damage);
            if (res) {
                ALOGW("failed to clean client target[%zu] for display %" PRIu64 ": %d", i,
                      display_id, res);
            }
        }
    }
}

void ComposerAdapter::cleanDisplayOutputBufferResource(int64_t display_id) {
    size_t cache_size = 0;
    int32_t res = 0;

    res = m_resource->getDisplayOutputBufferCacheSize(display_id, &cache_size);
    if (res) {
        ALOGE("failed to clean output buffer cache for display %" PRIu64 ": %d", display_id, res);
    } else {
        for (size_t i = 0; i < cache_size; i++) {
            const native_handle_t* out_handle = nullptr;

            ndk::ScopedFileDescriptor release_fence(-1);
            res = m_loader->m_dispatcher->setOutputBuffer(display_id, static_cast<int32_t>(i),
                                                          false, out_handle, release_fence);
            if (res) {
                ALOGW("failed to clean output buffer[%zu] for display %" PRIu64 ": %d", i,
                      display_id, res);
            }
        }
    }
}

void ComposerAdapter::releaseAllResource() {
    m_resource->clear(
            [this](int64_t display_id, bool is_virtual, const std::vector<int64_t> layers) {
                for (auto layer : layers) {
                    m_loader->m_dispatcher->destroyLayer(display_id, layer);
                }

                if (is_virtual) {
                    m_loader->m_dispatcher->destroyVirtualDisplay(display_id);
                } else {
                    std::vector<int64_t> changed_layers;
                    std::vector<composer3::Composition> changed_types;
                    int32_t display_request_mask = 0;
                    std::vector<int64_t> requested_layers;
                    std::vector<int32_t> requested_masks;
                    validateDisplayImpl(display_id, &changed_layers, &changed_types,
                                        &display_request_mask, &requested_layers, &requested_masks);

                    m_loader->m_dispatcher->acceptDisplayChanges(display_id);

                    ndk::ScopedFileDescriptor present_fence(-1);
                    std::vector<int64_t> layers;
                    std::vector<ndk::ScopedFileDescriptor> release_fences;
                    presentDisplayImpl(display_id, &present_fence, &layers, &release_fences);
                }
            });
    m_resource.reset();
}

void ComposerAdapter::executeDisplayCommand(ComposerServiceWriter& writer, int32_t index,
                                            const composer3::DisplayCommand& display_command) {
    int64_t display_id = display_command.display;
    for (const composer3::LayerCommand& layer_command : display_command.layers) {
        executeLayerCommand(writer, index, display_id, layer_command);
    }

    setDisplayColorTransformMatrix(writer, index, display_id, display_command);
    setDisplayBrightness(writer, index, display_id, display_command);
    setDisplayClientTarget(writer, index, display_id, display_command);
    setDisplayVirtualDisplayOutputBuffer(writer, index, display_id, display_command);
#if AIDL_VERSION_MINOR >= 4
    m_loader->m_dispatcher->updateAdditionalParameter(display_id);
#endif

    validateDisplay(writer, index, display_id, display_command);
    acceptDisplayChanges(writer, index, display_id, display_command);
    presentDisplay(writer, index, display_id, display_command);
    presentOrValidateDisplay(writer, index, display_id, display_command);

    flushCommand(index, display_id, display_command);
}

void ComposerAdapter::setDisplayColorTransformMatrix(
        ComposerServiceWriter& writer, int32_t index, int64_t display_id,
        const composer3::DisplayCommand& display_command) {
    if (display_command.colorTransformMatrix.has_value()) {
        int32_t res = m_loader->m_dispatcher->setColorTransform(
                display_id, display_command.colorTransformMatrix.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set color transform matrix: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setDisplayBrightness(ComposerServiceWriter& writer, int32_t index,
                                           int64_t display_id,
                                           const composer3::DisplayCommand& display_command) {
    if (display_command.brightness.has_value()) {
        int32_t res = m_loader->m_dispatcher->setDisplayBrightness(
                display_id, display_command.brightness.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set display brightness: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setDisplayClientTarget(ComposerServiceWriter& writer, int32_t index,
                                             int64_t display_id,
                                             const composer3::DisplayCommand& display_command) {
    if (display_command.clientTarget.has_value()) {
        bool use_cache = !display_command.clientTarget->buffer.handle.has_value();
        native_handle_t* out_handle = nullptr;
        if (!use_cache) {
            out_handle = android::makeFromAidl(display_command.clientTarget->buffer.handle.value());
        }

        int32_t res = m_loader->m_dispatcher->setClientTarget(
                display_id, display_command.clientTarget->buffer.slot, use_cache, out_handle,
                display_command.clientTarget->buffer.fence, display_command.clientTarget->dataspace,
                display_command.clientTarget->damage);
        if (res) {
            ALOGW("%" PRId64 ": failed to set display client target: %d", display_id, res);
            writer.setError(index, res);
        }

        if (out_handle) {
            native_handle_delete(out_handle);
        }
    }
}

void ComposerAdapter::setDisplayVirtualDisplayOutputBuffer(
        ComposerServiceWriter& writer, int32_t index, int64_t display_id,
        const composer3::DisplayCommand& display_command) {
    if (display_command.virtualDisplayOutputBuffer.has_value()) {
        bool use_cache = !display_command.virtualDisplayOutputBuffer.value().handle.has_value();
        native_handle_t* out_handle = nullptr;
        if (!use_cache) {
            out_handle = android::makeFromAidl(
                    display_command.virtualDisplayOutputBuffer.value().handle.value());
        }

        int32_t res = m_loader->m_dispatcher->setOutputBuffer(
                display_id, display_command.virtualDisplayOutputBuffer->slot, use_cache, out_handle,
                display_command.virtualDisplayOutputBuffer->fence);
        if (res) {
            ALOGW("%" PRId64 ": failed to set output buffer: %d", display_id, res);
            writer.setError(index, res);
        }

        if (out_handle) {
            native_handle_delete(out_handle);
        }
    }
}

void ComposerAdapter::validateDisplay(ComposerServiceWriter& writer, int32_t index,
                                      int64_t display_id,
                                      const composer3::DisplayCommand& display_command) {
    if (display_command.validateDisplay) {
        composer3::ClockMonotonicTimestamp expected_time;
        expected_time.timestampNanos = display_command.expectedPresentTime.has_value()
                                               ? display_command.expectedPresentTime->timestampNanos
                                               : 0L;
        int32_t res = m_loader->m_dispatcher->setExpectedPresentTime(display_id, expected_time);
        if (res) {
            ALOGW("%" PRId64 ": failed to set expected present time: %d", display_id, res);
        }
        validateDisplayAndWriteCommand(writer, index, display_id);
    }
}

void ComposerAdapter::acceptDisplayChanges(ComposerServiceWriter& writer, int32_t index,
                                           int64_t display_id,
                                           const composer3::DisplayCommand& display_command) {
    if (display_command.acceptDisplayChanges) {
        int32_t res = m_loader->m_dispatcher->acceptDisplayChanges(display_id);
        if (res) {
            ALOGW("%" PRId64 ": failed to accept display change: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::presentDisplay(ComposerServiceWriter& writer, int32_t index,
                                     int64_t display_id,
                                     const composer3::DisplayCommand& display_command) {
    if (display_command.presentDisplay) {
        int32_t res = presentDisplayAndWriteCommand(writer, display_id);
        if (res) {
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::presentOrValidateDisplay(ComposerServiceWriter& writer, int32_t index,
                                               int64_t display_id,
                                               const composer3::DisplayCommand& display_command) {
    if (display_command.presentOrValidateDisplay) {
        composer3::ClockMonotonicTimestamp expected_time;
        expected_time.timestampNanos = display_command.expectedPresentTime.has_value()
                                               ? display_command.expectedPresentTime->timestampNanos
                                               : 0L;
        int32_t res = m_loader->m_dispatcher->setExpectedPresentTime(display_id, expected_time);
        if (res) {
            ALOGW("%" PRId64 ": failed to set expected present time: %d", display_id, res);
        }

        const bool can_skip_validate = hasCapability(composer3::Capability::SKIP_VALIDATE);
        if (can_skip_validate) {
            res = m_resource->mustValidateDisplay(display_id)
                          ? composer3::IComposerClient::EX_NOT_VALIDATED
                          : presentDisplayAndWriteCommand(writer, display_id);
            if (!res) {
                writer.setPresentOrValidateResult(display_id,
                                                  composer3::PresentOrValidate::Result::Presented);
                return;
            }
        }

        res = validateDisplayAndWriteCommand(writer, index, display_id);
        if (!res) {
            writer.setPresentOrValidateResult(display_id,
                                              composer3::PresentOrValidate::Result::Validated);
        }
    }
}

void ComposerAdapter::flushCommand(int32_t /*index*/, int64_t display_id,
                                   const composer3::DisplayCommand& display_command) {
    bool has_flush_command = display_command.presentOrValidateDisplay ||
                             display_command.validateDisplay || display_command.presentDisplay ||
                             display_command.acceptDisplayChanges;
    bool has_brightness_command = display_command.brightness.has_value();
    if (!has_flush_command && has_brightness_command) {
        int32_t res = m_loader->m_dispatcher->flushCommand(display_id);
        if (res) {
            ALOGW("%s: failed to flush command: %d", __func__, res);
        }
    }
}

int32_t ComposerAdapter::validateDisplayAndWriteCommand(ComposerServiceWriter& writer,
                                                        int32_t index, int64_t display_id) {
    std::vector<int64_t> changed_layers;
    std::vector<composer3::Composition> changed_types;
    int32_t display_request_mask = 0;
    std::vector<int64_t> requested_layers;
    std::vector<int32_t> requested_masks;

    int32_t res = validateDisplayImpl(display_id, &changed_layers, &changed_types,
                                      &display_request_mask, &requested_layers, &requested_masks);
    m_resource->setDisplayMustValidateState(display_id, false);
    if (res) {
        writer.setError(index, res);
    } else {
        writer.setChangedCompositionTypes(display_id, changed_layers, changed_types);
        writer.setDisplayRequests(display_id, display_request_mask, requested_layers,
                                  requested_masks);
        res = getClientTargetPropertyAndWriteCommand(writer, display_id);
    }
    return res;
}

int32_t ComposerAdapter::validateDisplayImpl(int64_t display_id,
                                             std::vector<int64_t>* changed_layers,
                                             std::vector<composer3::Composition>* changed_types,
                                             int32_t* display_request_mask,
                                             std::vector<int64_t>* requested_layers,
                                             std::vector<int32_t>* requested_masks) {
    uint32_t num_type = 0;
    uint32_t num_request = 0;
    int32_t res = m_loader->m_dispatcher->validateDisplay(display_id, &num_type, &num_request);
    if (res) {
        ALOGW("%" PRId64 ": failed to validate display: %d", display_id, res);
        return res;
    }

    res = m_loader->m_dispatcher->getChangedCompositionTypes(display_id, changed_layers,
                                                             changed_types);
    if (res) {
        ALOGW("%" PRId64 ": failed to get changed composition types: %d", display_id, res);
        return res;
    }

    res = m_loader->m_dispatcher->getDisplayRequests(display_id, display_request_mask,
                                                     requested_layers, requested_masks);
    if (res) {
        ALOGW("%" PRId64 ": failed to display requests: %d", display_id, res);
    }
    return res;
}

int32_t ComposerAdapter::presentDisplayAndWriteCommand(ComposerServiceWriter& writer,
                                                       int64_t display_id) {
    ndk::ScopedFileDescriptor present_fence(-1);
    std::vector<int64_t> layers;
    std::vector<ndk::ScopedFileDescriptor> release_fences;

    int32_t res = presentDisplayImpl(display_id, &present_fence, &layers, &release_fences);
    if (!res) {
        if (CC_LIKELY(m_reliable_present_fence) && present_fence.get() >= 0) {
            writer.setPresentFence(display_id, std::move(present_fence));
        }
        writer.setReleaseFences(display_id, layers, std::move(release_fences));
    }
    return res;
}

int32_t ComposerAdapter::presentDisplayImpl(
        int64_t display_id, ndk::ScopedFileDescriptor* present_fence, std::vector<int64_t>* layers,
        std::vector<ndk::ScopedFileDescriptor>* release_fences) {
    int32_t res = m_loader->m_dispatcher->presentDisplay(display_id, present_fence);
    if (res) {
        return res;
    }

    res = m_loader->m_dispatcher->getReleaseFence(display_id, layers, release_fences);
    if (res) {
        ALOGW("%" PRId64 ": failed to get release fence: %d", display_id, res);
        res = 0;
    }
    return res;
}

int32_t ComposerAdapter::getClientTargetPropertyAndWriteCommand(ComposerServiceWriter& writer,
                                                                int64_t display_id) {
    composer3::ClientTargetProperty property;
    float brightness = 0.0f;
    composer3::DimmingStage dimming_stage = composer3::DimmingStage::NONE;
    int32_t res = m_loader->m_dispatcher->getClientTargetPropertyWithBrightness(
            display_id, &property, &brightness, &dimming_stage);
    if (res) {
        ALOGW("%" PRIu64 ": failed to get client target property: %d", display_id, res);
    } else {
        writer.setClientTargetProperty(display_id, property, brightness, dimming_stage);
    }
    return res;
}

void ComposerAdapter::executeLayerCommand(ComposerServiceWriter& writer, int32_t index,
                                          int64_t display_id,
                                          const composer3::LayerCommand& layer_command) {
    const int64_t layer = layer_command.layer;
#if AIDL_VERSION_MINOR >= 3
    using BatchCommand = composer3::LayerLifecycleBatchCommandType;
    if (layer_command.layerLifecycleBatchCommandType == BatchCommand::CREATE) {
        const int32_t count = layer_command.newBufferSlotCount;
        int32_t res = m_loader->m_dispatcher->createLayerBatchCommand(display_id, layer, count);
        if (res == 0) {
            res = m_resource->addLayer(display_id, layer, count);
            if (res != 0) {
                m_loader->m_dispatcher->destroyLayer(display_id, layer);
            }
        }
        if (res != 0) {
            writer.setError(index, res);
            return;
        }
    }
#endif

#if AIDL_VERSION_MINOR >= 4
    // Binder owns the mutable command. The vendor may take ownership of its acquire fence.
    int32_t res = m_loader->m_dispatcher->setLayerCommand(
            display_id, layer, const_cast<composer3::LayerCommand*>(&layer_command));
    if (res != 0) {
        writer.setError(index, res);
    }
#else

    // SurfaceFlinger clear buffer slot in the "parepare" stage and set buffer in the "present"
    // stage. Therefore we should clear buffer slot before set layer buffer.
#if AIDL_VERSION_MINOR >= 2
    clearLayerBufferSlots(writer, index, display_id, layer, layer_command);
#endif

    setLayerCursorPosition(writer, index, display_id, layer, layer_command);
    setLayerBuffer(writer, index, display_id, layer, layer_command);
    setLayerSurfaceDamage(writer, index, display_id, layer, layer_command);
    setLayerBlendMode(writer, index, display_id, layer, layer_command);
    setLayerColor(writer, index, display_id, layer, layer_command);
    setLayerComposition(writer, index, display_id, layer, layer_command);
    setLayerDataspace(writer, index, display_id, layer, layer_command);
    setLayerDisplayFrame(writer, index, display_id, layer, layer_command);
    setLayerPlaneAlpha(writer, index, display_id, layer, layer_command);
    setLayerSidebandStream(writer, index, display_id, layer, layer_command);
    setLayerSourceCrop(writer, index, display_id, layer, layer_command);
    setLayerTransform(writer, index, display_id, layer, layer_command);
    setLayerVisibleRegion(writer, index, display_id, layer, layer_command);
    setLayerZOrder(writer, index, display_id, layer, layer_command);
    setLayerColorTransform(writer, index, display_id, layer, layer_command);
    setLayerBrightness(writer, index, display_id, layer, layer_command);
    setLayerPerFrameMetadata(writer, index, display_id, layer, layer_command);
    setLayerPerFrameMetadataBlob(writer, index, display_id, layer, layer_command);
    setLayerBlockingRegion(writer, index, display_id, layer, layer_command);
#endif

#if AIDL_VERSION_MINOR >= 3
    if (layer_command.layerLifecycleBatchCommandType == BatchCommand::DESTROY) {
        const int32_t destroy_result = destroyLayer(display_id, layer);
        if (destroy_result != 0) {
            writer.setError(index, destroy_result);
        }
    }
#endif
}

void ComposerAdapter::setLayerCursorPosition(ComposerServiceWriter& writer, int32_t index,
                                             int64_t display_id, int64_t layer,
                                             const composer3::LayerCommand& layer_command) {
    if (layer_command.cursorPosition.has_value()) {
        int res = m_loader->m_dispatcher->setCursorPosition(display_id, layer,
                                                            layer_command.cursorPosition.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set cursoe position: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerBuffer(ComposerServiceWriter& writer, int32_t index,
                                     int64_t display_id, int64_t layer,
                                     const composer3::LayerCommand& layer_command) {
    if (layer_command.buffer.has_value()) {
        bool use_cache = !layer_command.buffer->handle.has_value();
        native_handle_t* out_handle = nullptr;
        if (!use_cache) {
            out_handle = android::makeFromAidl(layer_command.buffer->handle.value());
        }

        int32_t res = m_loader->m_dispatcher->setLayerBuffer(
                display_id, layer, layer_command.buffer->slot, use_cache, out_handle,
                layer_command.buffer->fence);
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer buffer: %d", display_id, res);
            writer.setError(index, res);
        }

        if (out_handle) {
            native_handle_delete(out_handle);
        }
    }
}

void ComposerAdapter::setLayerSurfaceDamage(ComposerServiceWriter& writer, int32_t index,
                                            int64_t display_id, int64_t layer,
                                            const composer3::LayerCommand& layer_command) {
    if (layer_command.damage.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerSurfaceDamage(display_id, layer,
                                                                    layer_command.damage.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer surface damage: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerBlendMode(ComposerServiceWriter& writer, int32_t index,
                                        int64_t display_id, int64_t layer,
                                        const composer3::LayerCommand& layer_command) {
    if (layer_command.blendMode.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerBlendMode(display_id, layer,
                                                                layer_command.blendMode.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer blend mode: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerColor(ComposerServiceWriter& writer, int32_t index,
                                    int64_t display_id, int64_t layer,
                                    const composer3::LayerCommand& layer_command) {
    if (layer_command.color.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerColor(display_id, layer,
                                                            layer_command.color.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer color: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerComposition(ComposerServiceWriter& writer, int32_t index,
                                          int64_t display_id, int64_t layer,
                                          const composer3::LayerCommand& layer_command) {
    if (layer_command.composition.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerCompositionType(
                display_id, layer, layer_command.composition.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer composition: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerDataspace(ComposerServiceWriter& writer, int32_t index,
                                        int64_t display_id, int64_t layer,
                                        const composer3::LayerCommand& layer_command) {
    if (layer_command.dataspace.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerColorDataspace(
                display_id, layer, layer_command.dataspace.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer dataspace: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerDisplayFrame(ComposerServiceWriter& writer, int32_t index,
                                           int64_t display_id, int64_t layer,
                                           const composer3::LayerCommand& layer_command) {
    if (layer_command.displayFrame.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerDisplayFrame(
                display_id, layer, layer_command.displayFrame.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer display frame: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerPlaneAlpha(ComposerServiceWriter& writer, int32_t index,
                                         int64_t display_id, int64_t layer,
                                         const composer3::LayerCommand& layer_command) {
    if (layer_command.planeAlpha.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerPlaneAlpha(display_id, layer,
                                                                 layer_command.planeAlpha.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer plane alpha: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerSidebandStream(ComposerServiceWriter& writer, int32_t index,
                                             int64_t display_id, int64_t layer,
                                             const composer3::LayerCommand& layer_command) {
    if (layer_command.sidebandStream.has_value()) {
        native_handle_t* out_handle = android::makeFromAidl(layer_command.sidebandStream.value());
        int32_t res = m_loader->m_dispatcher->setLayerSidebandStream(display_id, layer, out_handle);
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer sideband stream: %d", display_id, res);
            writer.setError(index, res);
        }
        if (out_handle) {
            native_handle_delete(out_handle);
        }
    }
}

void ComposerAdapter::setLayerSourceCrop(ComposerServiceWriter& writer, int32_t index,
                                         int64_t display_id, int64_t layer,
                                         const composer3::LayerCommand& layer_command) {
    if (layer_command.sourceCrop.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerSourceCrop(display_id, layer,
                                                                 layer_command.sourceCrop.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer source crop: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerTransform(ComposerServiceWriter& writer, int32_t index,
                                        int64_t display_id, int64_t layer,
                                        const composer3::LayerCommand& layer_command) {
    if (layer_command.transform.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerTransform(display_id, layer,
                                                                layer_command.transform.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer transform: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerVisibleRegion(ComposerServiceWriter& writer, int32_t index,
                                            int64_t display_id, int64_t layer,
                                            const composer3::LayerCommand& layer_command) {
    if (layer_command.visibleRegion.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerVisibleRegion(
                display_id, layer, layer_command.visibleRegion.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer visible region: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerZOrder(ComposerServiceWriter& writer, int32_t index,
                                     int64_t display_id, int64_t layer,
                                     const composer3::LayerCommand& layer_command) {
    if (layer_command.z.has_value()) {
        int32_t res =
                m_loader->m_dispatcher->setLayerZOrder(display_id, layer, layer_command.z.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer z order: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerColorTransform(ComposerServiceWriter& writer, int32_t index,
                                             int64_t display_id, int64_t layer,
                                             const composer3::LayerCommand& layer_command) {
    if (layer_command.colorTransform.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerColorTransform(
                display_id, layer, layer_command.colorTransform.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer color transform: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerBrightness(ComposerServiceWriter& writer, int32_t index,
                                         int64_t display_id, int64_t layer,
                                         const composer3::LayerCommand& layer_command) {
    if (layer_command.brightness.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerBrightness(display_id, layer,
                                                                 layer_command.brightness.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer birghtness: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerPerFrameMetadata(ComposerServiceWriter& writer, int32_t index,
                                               int64_t display_id, int64_t layer,
                                               const composer3::LayerCommand& layer_command) {
    if (layer_command.perFrameMetadata.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerPerFrameMetadata(
                display_id, layer, layer_command.perFrameMetadata.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer perframe metadata: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerPerFrameMetadataBlob(ComposerServiceWriter& writer, int32_t index,
                                                   int64_t display_id, int64_t layer,
                                                   const composer3::LayerCommand& layer_command) {
    if (layer_command.perFrameMetadataBlob.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerPreFrameMetadataBlobs(
                display_id, layer, layer_command.perFrameMetadataBlob.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer per frame metadata blob: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::setLayerBlockingRegion(ComposerServiceWriter& writer, int32_t index,
                                             int64_t display_id, int64_t layer,
                                             const composer3::LayerCommand& layer_command) {
    if (layer_command.blockingRegion.has_value()) {
        int32_t res = m_loader->m_dispatcher->setLayerBlockingRegion(
                display_id, layer, layer_command.blockingRegion.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to set layer blocking region: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}

void ComposerAdapter::initCapability() {
    m_loader->getCapabilities(&m_capability);
    for (auto cap : m_capability) {
        if (cap == composer3::Capability::PRESENT_FENCE_IS_NOT_RELIABLE) {
            m_reliable_present_fence = false;
            break;
        }
    }
}

bool ComposerAdapter::hasCapability(composer3::Capability request) {
    for (auto cap : m_capability) {
        if (cap == request) {
            return true;
        }
    }
    return false;
}

void ComposerAdapter::dumpHwcInfo(std::string* str) {
    m_loader->m_dispatcher->dump(str);
}

ndk::ScopedAStatus ComposerAdapter::getInterfaceVersion(int32_t* _aidl_return) {
    *_aidl_return = 1;
    return toBinderStatus(0);
}

ndk::ScopedAStatus ComposerAdapter::getInterfaceHash(std::string* _aidl_return) {
    *_aidl_return = "6e0e98f955d0bf3e7502a30fac0465e56cc98e75";
    return toBinderStatus(0);
}

#if AIDL_VERSION_MINOR >= 2
int32_t ComposerAdapter::getOverlaySupport(composer3::OverlayProperties* properties) {
    return m_loader->m_dispatcher->getOverlaySupport(properties);
}

int32_t ComposerAdapter::getHdrConversionCapabilities(
        std::vector<common::HdrConversionCapability>* capabilities) {
    return m_loader->m_dispatcher->getHdrConversionCapabilities(capabilities);
}

int32_t ComposerAdapter::setHdrConversionStrategy(const common::HdrConversionStrategy& strategy,
                                                  common::Hdr* chosen_hdr) {
    return m_loader->m_dispatcher->setHdrConversionStrategy(strategy, chosen_hdr);
}

int32_t ComposerAdapter::setRefreshRateChangedCallbackDebugEnabled(int64_t display_id,
                                                                   bool enabled) {
    return m_loader->m_dispatcher->setRefreshRateChangedCallbackDebugEnabled(display_id, enabled);
}

void ComposerAdapter::clearLayerBufferSlots(ComposerServiceWriter& writer, int32_t index,
                                            int64_t display_id, int64_t layer,
                                            const composer3::LayerCommand& layer_command) {
    if (layer_command.bufferSlotsToClear.has_value()) {
        int32_t res = m_loader->m_dispatcher->clearLayerBufferSlots(
                display_id, layer, layer_command.bufferSlotsToClear.value());
        if (res) {
            ALOGW("%" PRId64 ": failed to clear buffer slots: %d", display_id, res);
            writer.setError(index, res);
        }
    }
}
#endif

#if AIDL_VERSION_MINOR >= 3
int32_t ComposerAdapter::getDisplayConfigurations(
        int64_t display_id, int32_t max_frame_interval_ns,
        std::vector<composer3::DisplayConfiguration>* configurations) {
    return m_loader->m_dispatcher->getDisplayConfigurations(display_id, max_frame_interval_ns,
                                                            configurations);
}

int32_t ComposerAdapter::notifyExpectedPresent(
        int64_t display_id, const composer3::ClockMonotonicTimestamp& expected_present_time,
        int32_t frame_interval_ns) {
    return m_loader->m_dispatcher->notifyExpectedPresent(display_id, expected_present_time,
                                                         frame_interval_ns);
}

#endif

#if AIDL_VERSION_MINOR >= 4
int32_t ComposerAdapter::getMaxLayerPictureProfiles(int64_t display_id, int32_t* max_profiles) {
    return m_loader->m_dispatcher->getMaxLayerPictureProfiles(display_id, max_profiles);
}

int32_t ComposerAdapter::startHdcpNegotiation(
        int64_t display_id, const aidl::android::hardware::drm::HdcpLevels& levels) {
    return m_loader->m_dispatcher->startHdcpNegotiation(display_id, levels);
}

int32_t ComposerAdapter::getLuts(int64_t display_id, const std::vector<composer3::Buffer>& buffers,
                                 std::vector<composer3::Luts>* luts) {
    return m_loader->m_dispatcher->getLuts(display_id, buffers, luts);
}

#endif
