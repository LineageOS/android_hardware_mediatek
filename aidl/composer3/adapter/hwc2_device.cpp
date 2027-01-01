/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "hwc2_device"

#include "hwc2_device.h"

#include <log/log.h>
#include <utils/Timers.h>

#include <algorithm>
#include <cmath>

using composer3::IComposerClient;

namespace {

template <typename... Args>
int32_t unsupported(Args...) {
    return IComposerClient::EX_UNSUPPORTED;
}

void unsupportedMetadataKey(hwc_device_t*, uint32_t, uint32_t* length, char*, bool*) {
    *length = 0;
}

template <typename PFN>
hwc_function_pointer_t toPointer(PFN function) {
    return reinterpret_cast<hwc_function_pointer_t>(function);
}

template <typename T>
int32_t toInt(T value) {
    return static_cast<int32_t>(value);
}

hwc_rect_t toHwc2Rect(const common::Rect& rect) {
    return {rect.left, rect.top, rect.right, rect.bottom};
}

std::vector<hwc_rect_t> toHwc2Rects(const std::vector<std::optional<common::Rect>>& rects) {
    std::vector<hwc_rect_t> out;
    out.reserve(rects.size());
    for (const auto& rect : rects) {
        if (rect) {
            out.push_back(toHwc2Rect(*rect));
        }
    }
    return out;
}

uint8_t toHwc2Color(float value) {
    return static_cast<uint8_t>(std::lround(std::clamp(value, 0.0f, 1.0f) * 255.0f));
}

}  // namespace

Hwc2Device::Hwc2Device(hwc2_device_t* device)
    : hwc_device_t{}, m_device(device), m_resources(ComposerResources::create()) {
    common = device->common;
    common.close = close;
    hwc_device_t::getCapabilities = getCapabilities;
    hwc_device_t::getFunction = getFunction;
}

hwc_device_t* Hwc2Device::create(hw_device_t* device) {
    auto* hwc2_device = new Hwc2Device(reinterpret_cast<hwc2_device_t*>(device));
    if (hwc2_device->m_resources == nullptr) {
        ALOGE("%s: failed to create composer resources", __func__);
        delete hwc2_device;
        return nullptr;
    }
    return hwc2_device;
}

Hwc2Device* Hwc2Device::from(hwc_device_t* device) {
    return static_cast<Hwc2Device*>(device);
}

template <typename PFN>
PFN Hwc2Device::get(hwc2_function_descriptor_t descriptor) const {
    return reinterpret_cast<PFN>(m_device->getFunction(m_device, descriptor));
}

template <typename PFN, typename... Args>
int32_t Hwc2Device::call(hwc2_function_descriptor_t descriptor, Args... args) const {
    PFN function = get<PFN>(descriptor);
    return function ? function(m_device, args...) : IComposerClient::EX_UNSUPPORTED;
}

Hwc2Device::Callback Hwc2Device::getCallback(int32_t descriptor) {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_callbacks[descriptor];
}

bool Hwc2Device::isExternal(hwc3_display_t display) {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_primary_display != display;
}

void Hwc2Device::onDisplayConnected(hwc3_display_t display) {
    if (m_resources->hasDisplay(display)) {
        call<HWC2_PFN_SET_CLIENT_TARGET>(HWC2_FUNCTION_SET_CLIENT_TARGET, display, nullptr, -1, 0,
                                         hwc_region_t{});
        m_resources->removeDisplay(display);
    }
    m_resources->addPhysicalDisplay(display);

    std::vector<int32_t> ids;
    getDisplayConfigs(this, display, &ids);
    std::vector<hwc2_config_t> configs(ids.begin(), ids.end());
    hwc2_config_t active = 0;
    const int32_t res = getActiveConfig(this, display, &active);

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_primary_display) {
            m_primary_display = display;
        }
        DisplayState& state = m_displays[display];
        if (state.configs != configs && !configs.empty()) {
            state.preferred_config = res ? configs.front() : active;
            state.configs = std::move(configs);
        }
    }
    updateVsyncPeriod(display);
}

void Hwc2Device::updateVsyncPeriod(hwc3_display_t display) {
    hwc2_config_t config = 0;
    int32_t period = 0;
    if (getActiveConfig(this, display, &config) ||
        call<HWC2_PFN_GET_DISPLAY_ATTRIBUTE>(HWC2_FUNCTION_GET_DISPLAY_ATTRIBUTE, display, config,
                                             HWC2_ATTRIBUTE_VSYNC_PERIOD, &period)) {
        return;
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    m_displays[display].vsync_period = static_cast<hwc3_vsync_period_t>(period);
}

int Hwc2Device::close(hw_device_t* device) {
    auto* self = from(reinterpret_cast<hwc_device_t*>(device));
    const int res = self->m_device->common.close(&self->m_device->common);
    delete self;
    return res;
}

void Hwc2Device::getCapabilities(hwc_device_t* device, uint32_t* count, int32_t* capabilities) {
    hwc2_device_t* hwc2 = from(device)->m_device;
    uint32_t num = 0;
    hwc2->getCapabilities(hwc2, &num, nullptr);
    std::vector<int32_t> out(num);
    hwc2->getCapabilities(hwc2, &num, out.data());
    out.resize(num);
    std::erase_if(out, [](int32_t capability) {
        return capability <= HWC2_CAPABILITY_INVALID || capability > HWC2_CAPABILITY_SKIP_VALIDATE;
    });
#ifdef HWC2_HDMI_PRIMARY_DISPLAY
    out.push_back(toInt(composer3::Capability::BOOT_DISPLAY_CONFIG));
#endif
    if (capabilities != nullptr) {
        std::copy_n(out.begin(), std::min<size_t>(*count, out.size()), capabilities);
    }
    *count = static_cast<uint32_t>(out.size());
}

hwc_function_pointer_t Hwc2Device::getFunction(hwc_device_t* /*device*/, int32_t descriptor) {
    switch (descriptor) {
#define HOOK(name, function)   \
    case HWC3_FUNCTION_##name: \
        return toPointer<HWC3_PFN_##name>(function)
        HOOK(ACCEPT_DISPLAY_CHANGES, acceptDisplayChanges);
        HOOK(CLEAR_BOOT_DISPLAY_CONFIG, clearBootDisplayConfig);
        HOOK(CREATE_LAYER_WITH_CACHE_SIZE, createLayer);
        HOOK(CREATE_VIRTUAL_DISPLAY_WITH_CACHE_SIZE, createVirtualDisplay);
        HOOK(DESTROY_LAYER, destroyLayer);
        HOOK(DESTROY_VIRTUAL_DISPLAY, destroyVirtualDisplay);
        HOOK(DUMP, dump);
        HOOK(FLUSH_COMMAND, flushCommand);
        HOOK(GET_ACTIVE_CONFIG, getActiveConfig);
        HOOK(GET_CHANGED_COMPOSITION_TYPES, getChangedCompositionTypes);
        HOOK(GET_CLIENT_TARGET_PROPERTY_WITH_BRIGHTNESS, getClientTargetProperty);
        HOOK(GET_CLIENT_TARGET_SUPPORT, getClientTargetSupport);
        HOOK(GET_COLOR_MODES, getColorModes);
        HOOK(GET_DATASPACE_SATURATION_MATRIX, unsupported);
        HOOK(GET_DISPLAYED_CONTENT_SAMPLE, unsupported);
        HOOK(GET_DISPLAYED_CONTENT_SAMPLING_ATTRIBUTES, unsupported);
        HOOK(GET_DISPLAY_ATTRIBUTE, getDisplayAttribute);
        HOOK(GET_DISPLAY_BRIGHTNESS_SUPPORT, getDisplayBrightnessSupport);
        HOOK(GET_DISPLAY_CAPABILITIES, getDisplayCapabilities);
        HOOK(GET_DISPLAY_CONFIGS, getDisplayConfigs);
        HOOK(GET_DISPLAY_CONNECTION_TYPE, getDisplayConnectionType);
        HOOK(GET_DISPLAY_DECORATION_SUPPORT, unsupported);
        HOOK(GET_DISPLAY_IDENTIFICATION_DATA, getDisplayIdentificationData);
        HOOK(GET_DISPLAY_NAME, getDisplayName);
        HOOK(GET_DISPLAY_PHYSICAL_ORIENTATION, getDisplayPhysicalOrientation);
        HOOK(GET_DISPLAY_REQUESTS, getDisplayRequests);
        HOOK(GET_DISPLAY_TYPE, getDisplayType);
        HOOK(GET_DISPLAY_VSYNC_PERIOD, getDisplayVsyncPeriod);
        HOOK(GET_DOZE_SUPPORT, getDozeSupport);
        HOOK(GET_HDR_CAPABILITIES, getHdrCapabilities);
        HOOK(GET_LAYER_GENERIC_METADATA_KEY, unsupportedMetadataKey);
        HOOK(GET_MAX_VIRTUAL_DISPLAY_COUNT, getMaxVirtualDisplayCount);
        HOOK(GET_PER_FRAME_METADATA_KEYS, getPerFrameMetadataKeys);
        HOOK(GET_PREFERRED_BOOT_DISPLAY_CONFIG, getPreferredBootDisplayConfig);
        HOOK(GET_RELEASE_FENCES, getReleaseFences);
        HOOK(GET_RENDER_INTENTS, getRenderIntents);
        HOOK(GET_SUPPORTED_CONTENT_TYPES, unsupported);
        HOOK(PRESENT_DISPLAY, presentDisplay);
        HOOK(REGISTER_CALLBACK, registerCallback);
        HOOK(SET_ACTIVE_CONFIG, setActiveConfig);
        HOOK(SET_ACTIVE_CONFIG_WITH_CONSTRAINTS, setActiveConfigWithConstraints);
        HOOK(SET_AUTO_LOW_LATENCY_MODE, unsupported);
        HOOK(SET_BOOT_DISPLAY_CONFIG, setBootDisplayConfig);
        HOOK(SET_CLIENT_TARGET_CACHE_SIZE, setClientTargetCacheSize);
        HOOK(SET_CLIENT_TARGET_WITH_SLOT, setClientTarget);
        HOOK(SET_COLOR_MODE, setColorMode);
        HOOK(SET_COLOR_MODE_WITH_RENDER_INTENT, setColorModeWithRenderIntent);
        HOOK(SET_COLOR_TRANSFORM, setColorTransform);
        HOOK(SET_CONTENT_TYPE, unsupported);
        HOOK(SET_CURSOR_POSITION, setCursorPosition);
        HOOK(SET_DISPLAYED_CONTENT_SAMPLING_ENABLED, unsupported);
        HOOK(SET_DISPLAY_BRIGHTNESS, setDisplayBrightness);
        HOOK(SET_EXPECTED_PRESENT_TIME, setExpectedPresentTime);
        HOOK(SET_HWC_VERSION, setHwcVersion);
        HOOK(SET_IDLE_TIMER_ENABLED, unsupported);
        HOOK(SET_LAYER_BLEND_MODE, setLayerBlendMode);
        HOOK(SET_LAYER_BRIGHTNESS, setLayerBrightness);
        HOOK(SET_LAYER_BUFFER_WITH_SLOT, setLayerBuffer);
        HOOK(SET_LAYER_COLOR, setLayerColor);
        HOOK(SET_LAYER_COLOR_TRANSFORM, setLayerColorTransform);
        HOOK(SET_LAYER_COMPOSITION_TYPE, setLayerCompositionType);
        HOOK(SET_LAYER_DATASPACE, setLayerDataspace);
        HOOK(SET_LAYER_DISPLAY_FRAME, setLayerDisplayFrame);
        HOOK(SET_LAYER_GENERIC_METADATA, unsupported);
        HOOK(SET_LAYER_PER_FRAME_METADATA, setLayerPerFrameMetadata);
        HOOK(SET_LAYER_PER_FRAME_METADATA_BLOBS, unsupported);
        HOOK(SET_LAYER_PLANE_ALPHA, setLayerPlaneAlpha);
        HOOK(SET_LAYER_SIDEBAND_STREAM, setLayerSidebandStream);
        HOOK(SET_LAYER_SOURCE_CROP, setLayerSourceCrop);
        HOOK(SET_LAYER_SURFACE_DAMAGE, setLayerSurfaceDamage);
        HOOK(SET_LAYER_TRANSFORM, setLayerTransform);
        HOOK(SET_LAYER_VISIBLE_REGION, setLayerVisibleRegion);
        HOOK(SET_LAYER_Z_ORDER, setLayerZOrder);
        HOOK(SET_OUTPUT_BUFFER_WITH_SLOT, setOutputBuffer);
        HOOK(SET_POWER_MODE, setPowerMode);
        HOOK(SET_VSYNC_ENABLED, setVsyncEnabled);
        HOOK(VALIDATE_DISPLAY, validateDisplay);
#undef HOOK
        case HWC3_FUNCTION_SET_BLOCKING_REGION:
            return toPointer<HWC3_PFN_SET_LAYER_BLOCKING_REGION>(setLayerBlockingRegion);
        default:
            return nullptr;
    }
}

//=============================================================================
// Callbacks

void Hwc2Device::onHotplug(hwc2_callback_data_t data, hwc2_display_t display, int32_t connection) {
    auto* self = static_cast<Hwc2Device*>(data);
    const bool connected = connection == HWC2_CONNECTION_CONNECTED;
    if (connected) {
        self->onDisplayConnected(display);
    }
    const Callback callback = self->getCallback(HWC3_CALLBACK_HOTPLUG);
    if (callback.function != nullptr) {
        reinterpret_cast<HWC3_PFN_HOTPLUG>(callback.function)(callback.data, display, connected);
    }
    if (!connected) {
        self->m_resources->removeDisplay(display);
    }
}

void Hwc2Device::onRefresh(hwc2_callback_data_t data, hwc2_display_t display) {
    const Callback callback = static_cast<Hwc2Device*>(data)->getCallback(HWC3_CALLBACK_REFRESH);
    if (callback.function != nullptr) {
        reinterpret_cast<HWC3_PFN_REFRESH>(callback.function)(callback.data, display);
    }
}

void Hwc2Device::onVsync(hwc2_callback_data_t data, hwc2_display_t display, int64_t timestamp) {
    auto* self = static_cast<Hwc2Device*>(data);
    Callback callback;
    hwc3_vsync_period_t period;
    {
        std::lock_guard<std::mutex> lock(self->m_mutex);
        callback = self->m_callbacks[HWC3_CALLBACK_VSYNC_2_4];
        period = self->m_displays[display].vsync_period;
    }
    if (callback.function != nullptr) {
        reinterpret_cast<HWC3_PFN_VSYNC_2_4>(callback.function)(callback.data, display, timestamp,
                                                                period);
    }
}

int32_t Hwc2Device::registerCallback(hwc_device_t* device, int32_t descriptor,
                                     hwc_callback_data_t data, hwc_function_pointer_t function) {
    auto* self = from(device);
    {
        std::lock_guard<std::mutex> lock(self->m_mutex);
        self->m_callbacks[descriptor] = {data, function};
    }

    int32_t hwc2_descriptor;
    hwc2_function_pointer_t hook;
    switch (descriptor) {
        case HWC3_CALLBACK_HOTPLUG:
            hwc2_descriptor = HWC2_CALLBACK_HOTPLUG;
            hook = reinterpret_cast<hwc2_function_pointer_t>(onHotplug);
            break;
        case HWC3_CALLBACK_REFRESH:
            hwc2_descriptor = HWC2_CALLBACK_REFRESH;
            hook = reinterpret_cast<hwc2_function_pointer_t>(onRefresh);
            break;
        case HWC3_CALLBACK_VSYNC_2_4:
            hwc2_descriptor = HWC2_CALLBACK_VSYNC;
            hook = reinterpret_cast<hwc2_function_pointer_t>(onVsync);
            break;
        default:
            return 0;
    }
    return self->call<HWC2_PFN_REGISTER_CALLBACK>(HWC2_FUNCTION_REGISTER_CALLBACK, hwc2_descriptor,
                                                  self, function != nullptr ? hook : nullptr);
}

//=============================================================================
// Device

int32_t Hwc2Device::createVirtualDisplay(hwc_device_t* device, uint32_t width, uint32_t height,
                                         int32_t buffer_cache_size, common::PixelFormat* format,
                                         hwc3_display_t* display) {
    auto* self = from(device);
    int32_t hwc2_format = toInt(*format);
    const int32_t res = self->call<HWC2_PFN_CREATE_VIRTUAL_DISPLAY>(
            HWC2_FUNCTION_CREATE_VIRTUAL_DISPLAY, width, height, &hwc2_format, display);
    if (res) {
        return res;
    }
    *format = static_cast<common::PixelFormat>(hwc2_format);
    return toInt(self->m_resources->addVirtualDisplay(*display,
                                                      static_cast<uint32_t>(buffer_cache_size)));
}

int32_t Hwc2Device::destroyVirtualDisplay(hwc_device_t* device, hwc3_display_t display) {
    auto* self = from(device);
    const int32_t res = self->call<HWC2_PFN_DESTROY_VIRTUAL_DISPLAY>(
            HWC2_FUNCTION_DESTROY_VIRTUAL_DISPLAY, display);
    return res ? res : toInt(self->m_resources->removeDisplay(display));
}

void Hwc2Device::dump(hwc_device_t* device, std::string* str) {
    auto* self = from(device);
    const auto function = self->get<HWC2_PFN_DUMP>(HWC2_FUNCTION_DUMP);
    uint32_t size = 0;
    function(self->m_device, &size, nullptr);
    str->resize(size);
    function(self->m_device, &size, str->data());
    str->resize(size);
}

uint32_t Hwc2Device::getMaxVirtualDisplayCount(hwc_device_t* device) {
    auto* self = from(device);
    return self->get<HWC2_PFN_GET_MAX_VIRTUAL_DISPLAY_COUNT>(
            HWC2_FUNCTION_GET_MAX_VIRTUAL_DISPLAY_COUNT)(self->m_device);
}

int32_t Hwc2Device::setHwcVersion(uint32_t, uint32_t, uint32_t) {
    return 0;
}

//=============================================================================
// Display

int32_t Hwc2Device::acceptDisplayChanges(hwc_device_t* device, hwc3_display_t display) {
    return from(device)->call<HWC2_PFN_ACCEPT_DISPLAY_CHANGES>(HWC2_FUNCTION_ACCEPT_DISPLAY_CHANGES,
                                                               display);
}

int32_t Hwc2Device::createLayer(hwc_device_t* device, hwc3_display_t display,
                                int32_t buffer_cache_size, hwc3_layer_t* layer) {
    auto* self = from(device);
    int32_t res = self->call<HWC2_PFN_CREATE_LAYER>(HWC2_FUNCTION_CREATE_LAYER, display, layer);
    if (res) {
        return res;
    }
    res = toInt(
            self->m_resources->addLayer(display, *layer, static_cast<uint32_t>(buffer_cache_size)));
    if (res) {
        self->call<HWC2_PFN_DESTROY_LAYER>(HWC2_FUNCTION_DESTROY_LAYER, display, *layer);
    }
    return res;
}

int32_t Hwc2Device::destroyLayer(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer) {
    auto* self = from(device);
    const int32_t res =
            self->call<HWC2_PFN_DESTROY_LAYER>(HWC2_FUNCTION_DESTROY_LAYER, display, layer);
    self->m_resources->removeLayer(display, layer);
    return res;
}

int32_t Hwc2Device::flushCommand(hwc_device_t*, hwc3_display_t) {
    return 0;
}

int32_t Hwc2Device::getActiveConfig(hwc_device_t* device, hwc3_display_t display,
                                    hwc3_config_t* config) {
    return from(device)->call<HWC2_PFN_GET_ACTIVE_CONFIG>(HWC2_FUNCTION_GET_ACTIVE_CONFIG, display,
                                                          config);
}

int32_t Hwc2Device::getChangedCompositionTypes(hwc_device_t* device, hwc3_display_t display,
                                               std::vector<int64_t>* layers,
                                               std::vector<composer3::Composition>* types) {
    auto* self = from(device);
    uint32_t count = 0;
    int32_t res = self->call<HWC2_PFN_GET_CHANGED_COMPOSITION_TYPES>(
            HWC2_FUNCTION_GET_CHANGED_COMPOSITION_TYPES, display, &count, nullptr, nullptr);
    if (res) {
        return res;
    }
    std::vector<hwc2_layer_t> hwc2_layers(count);
    std::vector<int32_t> hwc2_types(count);
    res = self->call<HWC2_PFN_GET_CHANGED_COMPOSITION_TYPES>(
            HWC2_FUNCTION_GET_CHANGED_COMPOSITION_TYPES, display, &count, hwc2_layers.data(),
            hwc2_types.data());
    for (size_t i = 0; !res && i < count; i++) {
        layers->push_back(static_cast<int64_t>(hwc2_layers[i]));
        types->push_back(static_cast<composer3::Composition>(hwc2_types[i]));
    }
    return res;
}

int32_t Hwc2Device::getClientTargetProperty(hwc_device_t*, hwc3_display_t,
                                            composer3::ClientTargetProperty* property,
                                            float* brightness, composer3::DimmingStage* stage) {
    property->pixelFormat = common::PixelFormat::RGBA_8888;
    property->dataspace = common::Dataspace::UNKNOWN;
    *brightness = 1.0f;
    *stage = composer3::DimmingStage::NONE;
    return 0;
}

int32_t Hwc2Device::getClientTargetSupport(hwc_device_t* device, hwc3_display_t display,
                                           uint32_t width, uint32_t height, int32_t format,
                                           int32_t dataspace) {
    return from(device)->call<HWC2_PFN_GET_CLIENT_TARGET_SUPPORT>(
            HWC2_FUNCTION_GET_CLIENT_TARGET_SUPPORT, display, width, height, format, dataspace);
}

int32_t Hwc2Device::getColorModes(hwc_device_t* device, hwc3_display_t display,
                                  std::vector<composer3::ColorMode>* modes) {
    auto* self = from(device);
    uint32_t count = 0;
    int32_t res = self->call<HWC2_PFN_GET_COLOR_MODES>(HWC2_FUNCTION_GET_COLOR_MODES, display,
                                                       &count, nullptr);
    if (res) {
        return res;
    }
    std::vector<int32_t> hwc2_modes(count);
    res = self->call<HWC2_PFN_GET_COLOR_MODES>(HWC2_FUNCTION_GET_COLOR_MODES, display, &count,
                                               hwc2_modes.data());
    for (size_t i = 0; !res && i < count; i++) {
        modes->push_back(static_cast<composer3::ColorMode>(hwc2_modes[i]));
    }
    return res;
}

int32_t Hwc2Device::getDisplayAttribute(hwc_device_t* device, hwc3_display_t display,
                                        hwc3_config_t config, composer3::DisplayAttribute attribute,
                                        int32_t* value) {
    auto* self = from(device);
    *value = -1;
    const int32_t res = self->call<HWC2_PFN_GET_DISPLAY_ATTRIBUTE>(
            HWC2_FUNCTION_GET_DISPLAY_ATTRIBUTE, display, config, toInt(attribute), value);
#ifdef HWC2_HDMI_PRIMARY_DISPLAY
    if (attribute == composer3::DisplayAttribute::CONFIG_GROUP && (res || *value == -1)) {
        *value = toInt(config);
        return 0;
    }
#endif
    return res;
}

int32_t Hwc2Device::getDisplayBrightnessSupport(hwc_device_t* device, hwc3_display_t display,
                                                bool* support) {
    *support = false;
    return from(device)->call<HWC2_PFN_GET_DISPLAY_BRIGHTNESS_SUPPORT>(
            HWC2_FUNCTION_GET_DISPLAY_BRIGHTNESS_SUPPORT, display, support);
}

int32_t Hwc2Device::getDisplayCapabilities(
        hwc_device_t* device, hwc3_display_t display,
        std::vector<composer3::DisplayCapability>* capabilities) {
    auto* self = from(device);
    const auto function =
            self->get<HWC2_PFN_GET_DISPLAY_CAPABILITIES>(HWC2_FUNCTION_GET_DISPLAY_CAPABILITIES);
    if (function == nullptr) {
        int32_t doze = 0;
        const int32_t res = getDozeSupport(device, display, &doze);
        if (!res && doze) {
            capabilities->push_back(composer3::DisplayCapability::DOZE);
        }
        return res;
    }

    uint32_t count = 0;
    int32_t res = function(self->m_device, display, &count, nullptr);
    if (res) {
        return res;
    }
    std::vector<uint32_t> hwc2_capabilities(count);
    res = function(self->m_device, display, &count, hwc2_capabilities.data());
    for (size_t i = 0; !res && i < count; i++) {
        capabilities->push_back(static_cast<composer3::DisplayCapability>(hwc2_capabilities[i]));
    }
    return res;
}

int32_t Hwc2Device::getDisplayConfigs(hwc_device_t* device, hwc3_display_t display,
                                      std::vector<int32_t>* configs) {
    auto* self = from(device);
    uint32_t count = 0;
    int32_t res = self->call<HWC2_PFN_GET_DISPLAY_CONFIGS>(HWC2_FUNCTION_GET_DISPLAY_CONFIGS,
                                                           display, &count, nullptr);
    if (res) {
        return res;
    }
    std::vector<hwc2_config_t> hwc2_configs(count);
    res = self->call<HWC2_PFN_GET_DISPLAY_CONFIGS>(HWC2_FUNCTION_GET_DISPLAY_CONFIGS, display,
                                                   &count, hwc2_configs.data());
    if (!res) {
        hwc2_configs.resize(count);
        configs->assign(hwc2_configs.begin(), hwc2_configs.end());
    }
    return res;
}

int32_t Hwc2Device::getDisplayConnectionType(hwc_device_t* device, hwc3_display_t display,
                                             uint32_t* type) {
    *type = static_cast<uint32_t>(from(device)->isExternal(display)
                                          ? composer3::DisplayConnectionType::EXTERNAL
                                          : composer3::DisplayConnectionType::INTERNAL);
    return 0;
}

int32_t Hwc2Device::getDisplayIdentificationData(hwc_device_t* device, hwc3_display_t display,
                                                 composer3::DisplayIdentification* id) {
    auto* self = from(device);
    uint8_t port = 0;
    uint32_t size = 0;
    int32_t res = self->call<HWC2_PFN_GET_DISPLAY_IDENTIFICATION_DATA>(
            HWC2_FUNCTION_GET_DISPLAY_IDENTIFICATION_DATA, display, &port, &size, nullptr);
    if (res) {
        return res;
    }
    id->data.resize(size);
    res = self->call<HWC2_PFN_GET_DISPLAY_IDENTIFICATION_DATA>(
            HWC2_FUNCTION_GET_DISPLAY_IDENTIFICATION_DATA, display, &port, &size, id->data.data());
    id->port = static_cast<int8_t>(port);
    return res;
}

int32_t Hwc2Device::getDisplayName(hwc_device_t* device, hwc3_display_t display,
                                   std::string* name) {
    auto* self = from(device);
    uint32_t size = 0;
    int32_t res = self->call<HWC2_PFN_GET_DISPLAY_NAME>(HWC2_FUNCTION_GET_DISPLAY_NAME, display,
                                                        &size, nullptr);
    if (res) {
        return res;
    }
    name->resize(size);
    res = self->call<HWC2_PFN_GET_DISPLAY_NAME>(HWC2_FUNCTION_GET_DISPLAY_NAME, display, &size,
                                                name->data());
    name->resize(size);
    return res;
}

int32_t Hwc2Device::getDisplayPhysicalOrientation(hwc_device_t*, hwc3_display_t,
                                                  common::Transform* orientation) {
    *orientation = common::Transform::NONE;
    return 0;
}

int32_t Hwc2Device::getDisplayRequests(hwc_device_t* device, hwc3_display_t display,
                                       int32_t* display_requests, std::vector<int64_t>* layers,
                                       std::vector<int32_t>* layer_requests) {
    auto* self = from(device);
    uint32_t count = 0;
    int32_t res =
            self->call<HWC2_PFN_GET_DISPLAY_REQUESTS>(HWC2_FUNCTION_GET_DISPLAY_REQUESTS, display,
                                                      display_requests, &count, nullptr, nullptr);
    if (res) {
        return res;
    }
    std::vector<hwc2_layer_t> hwc2_layers(count);
    layer_requests->resize(count);
    res = self->call<HWC2_PFN_GET_DISPLAY_REQUESTS>(HWC2_FUNCTION_GET_DISPLAY_REQUESTS, display,
                                                    display_requests, &count, hwc2_layers.data(),
                                                    layer_requests->data());
    layer_requests->resize(count);
    hwc2_layers.resize(count);
    layers->assign(hwc2_layers.begin(), hwc2_layers.end());
    return res;
}

int32_t Hwc2Device::getDisplayType(hwc_device_t* device, hwc3_display_t display, int32_t* type) {
    return from(device)->call<HWC2_PFN_GET_DISPLAY_TYPE>(HWC2_FUNCTION_GET_DISPLAY_TYPE, display,
                                                         type);
}

int32_t Hwc2Device::getDisplayVsyncPeriod(hwc_device_t* device, hwc3_display_t display,
                                          hwc3_vsync_period_t* period) {
    auto* self = from(device);
    std::lock_guard<std::mutex> lock(self->m_mutex);
    const auto state = self->m_displays.find(display);
    if (state == self->m_displays.end()) {
        return IComposerClient::EX_BAD_DISPLAY;
    }
    *period = state->second.vsync_period;
    return 0;
}

int32_t Hwc2Device::getDozeSupport(hwc_device_t* device, hwc3_display_t display, int32_t* support) {
    return from(device)->call<HWC2_PFN_GET_DOZE_SUPPORT>(HWC2_FUNCTION_GET_DOZE_SUPPORT, display,
                                                         support);
}

int32_t Hwc2Device::getHdrCapabilities(hwc_device_t* device, hwc3_display_t display,
                                       composer3::HdrCapabilities* capabilities) {
    auto* self = from(device);
    uint32_t count = 0;
    int32_t res = self->call<HWC2_PFN_GET_HDR_CAPABILITIES>(
            HWC2_FUNCTION_GET_HDR_CAPABILITIES, display, &count, nullptr,
            &capabilities->maxLuminance, &capabilities->maxAverageLuminance,
            &capabilities->minLuminance);
    if (res) {
        return res;
    }
    std::vector<int32_t> types(count);
    res = self->call<HWC2_PFN_GET_HDR_CAPABILITIES>(
            HWC2_FUNCTION_GET_HDR_CAPABILITIES, display, &count, types.data(),
            &capabilities->maxLuminance, &capabilities->maxAverageLuminance,
            &capabilities->minLuminance);
    for (size_t i = 0; !res && i < count; i++) {
        capabilities->types.push_back(static_cast<common::Hdr>(types[i]));
    }
    return res;
}

int32_t Hwc2Device::getPerFrameMetadataKeys(hwc_device_t* device, hwc3_display_t display,
                                            std::vector<composer3::PerFrameMetadataKey>* keys) {
    auto* self = from(device);
    uint32_t count = 0;
    int32_t res = self->call<HWC2_PFN_GET_PER_FRAME_METADATA_KEYS>(
            HWC2_FUNCTION_GET_PER_FRAME_METADATA_KEYS, display, &count, nullptr);
    if (res) {
        return res;
    }
    std::vector<int32_t> hwc2_keys(count);
    res = self->call<HWC2_PFN_GET_PER_FRAME_METADATA_KEYS>(
            HWC2_FUNCTION_GET_PER_FRAME_METADATA_KEYS, display, &count, hwc2_keys.data());
    for (size_t i = 0; !res && i < count; i++) {
        if (hwc2_keys[i] <= toInt(composer3::PerFrameMetadataKey::MAX_FRAME_AVERAGE_LIGHT_LEVEL)) {
            keys->push_back(static_cast<composer3::PerFrameMetadataKey>(hwc2_keys[i]));
        }
    }
    return res;
}

int32_t Hwc2Device::getReleaseFences(hwc_device_t* device, hwc3_display_t display,
                                     std::vector<int64_t>* layers,
                                     std::vector<ndk::ScopedFileDescriptor>* fences) {
    auto* self = from(device);
    uint32_t count = 0;
    int32_t res = self->call<HWC2_PFN_GET_RELEASE_FENCES>(HWC2_FUNCTION_GET_RELEASE_FENCES, display,
                                                          &count, nullptr, nullptr);
    if (res) {
        return res;
    }
    std::vector<hwc2_layer_t> hwc2_layers(count);
    std::vector<int32_t> hwc2_fences(count, -1);
    res = self->call<HWC2_PFN_GET_RELEASE_FENCES>(HWC2_FUNCTION_GET_RELEASE_FENCES, display, &count,
                                                  hwc2_layers.data(), hwc2_fences.data());
    for (size_t i = 0; !res && i < count; i++) {
        if (hwc2_fences[i] >= 0) {
            layers->push_back(static_cast<int64_t>(hwc2_layers[i]));
            fences->emplace_back(hwc2_fences[i]);
        }
    }
    return res;
}

int32_t Hwc2Device::getRenderIntents(hwc_device_t* device, hwc3_display_t display,
                                     composer3::ColorMode mode,
                                     std::vector<composer3::RenderIntent>* intents) {
    auto* self = from(device);
    const auto function = self->get<HWC2_PFN_GET_RENDER_INTENTS>(HWC2_FUNCTION_GET_RENDER_INTENTS);
    if (function == nullptr) {
        intents->push_back(composer3::RenderIntent::COLORIMETRIC);
        return 0;
    }
    uint32_t count = 0;
    int32_t res = function(self->m_device, display, toInt(mode), &count, nullptr);
    if (res) {
        return res;
    }
    std::vector<int32_t> hwc2_intents(count);
    res = function(self->m_device, display, toInt(mode), &count, hwc2_intents.data());
    for (size_t i = 0; !res && i < count; i++) {
        intents->push_back(static_cast<composer3::RenderIntent>(hwc2_intents[i]));
    }
    return res;
}

int32_t Hwc2Device::presentDisplay(hwc_device_t* device, hwc3_display_t display, int32_t* fence) {
    return from(device)->call<HWC2_PFN_PRESENT_DISPLAY>(HWC2_FUNCTION_PRESENT_DISPLAY, display,
                                                        fence);
}

int32_t Hwc2Device::setActiveConfig(hwc_device_t* device, hwc3_display_t display,
                                    hwc3_config_t config) {
    auto* self = from(device);
    const int32_t res = self->call<HWC2_PFN_SET_ACTIVE_CONFIG>(HWC2_FUNCTION_SET_ACTIVE_CONFIG,
                                                               display, config);
    if (!res) {
        self->updateVsyncPeriod(display);
    }
    return res;
}

int32_t Hwc2Device::setActiveConfigWithConstraints(
        hwc_device_t* device, hwc3_display_t display, hwc3_config_t config,
        const composer3::VsyncPeriodChangeConstraints* constraints,
        composer3::VsyncPeriodChangeTimeline* timeline) {
    hwc3_config_t active = 0;
    const int32_t res = getActiveConfig(device, display, &active);
    if (res) {
        return res;
    }
    if (constraints->seamlessRequired && config != active) {
        return IComposerClient::EX_SEAMLESS_NOT_ALLOWED;
    }
    const int64_t now = systemTime(SYSTEM_TIME_MONOTONIC);
    timeline->newVsyncAppliedTimeNanos = std::max(now, constraints->desiredTimeNanos);
    timeline->refreshRequired = true;
    timeline->refreshTimeNanos = now;
    return config == active ? 0 : setActiveConfig(device, display, config);
}

int32_t Hwc2Device::setBootDisplayConfig(hwc_device_t* device, hwc3_display_t display,
                                         hwc3_config_t config) {
    auto* self = from(device);
    std::lock_guard<std::mutex> lock(self->m_mutex);
    const auto state = self->m_displays.find(display);
    if (state == self->m_displays.end()) {
        return IComposerClient::EX_BAD_DISPLAY;
    }
    const auto& configs = state->second.configs;
    return std::find(configs.begin(), configs.end(), config) != configs.end()
                   ? 0
                   : IComposerClient::EX_BAD_CONFIG;
}

int32_t Hwc2Device::clearBootDisplayConfig(hwc_device_t* device, hwc3_display_t display) {
    auto* self = from(device);
    std::lock_guard<std::mutex> lock(self->m_mutex);
    return self->m_displays.count(display) ? 0 : IComposerClient::EX_BAD_DISPLAY;
}

int32_t Hwc2Device::getPreferredBootDisplayConfig(hwc_device_t* device, hwc3_display_t display,
                                                  hwc3_config_t* config) {
    auto* self = from(device);
    std::lock_guard<std::mutex> lock(self->m_mutex);
    const auto state = self->m_displays.find(display);
    if (state == self->m_displays.end()) {
        return IComposerClient::EX_BAD_DISPLAY;
    }
    *config = state->second.preferred_config;
    return 0;
}

int32_t Hwc2Device::setClientTarget(hwc_device_t* device, hwc3_display_t display, int32_t slot,
                                    bool use_cache, buffer_handle_t target, int32_t acquire_fence,
                                    common::Dataspace dataspace,
                                    const std::vector<common::Rect>* damage) {
    auto* self = from(device);
    const native_handle_t* buffer = nullptr;
    ComposerResources::ReplacedHandle replaced(true);
    const int32_t res = toInt(self->m_resources->getDisplayClientTarget(
            display, static_cast<uint32_t>(slot), use_cache, target, &buffer, &replaced));
    if (res && (use_cache || target != nullptr)) {
        return res;
    }
    std::vector<hwc_rect_t> rects;
    rects.reserve(damage->size());
    for (const auto& rect : *damage) {
        rects.push_back(toHwc2Rect(rect));
    }
    return self->call<HWC2_PFN_SET_CLIENT_TARGET>(HWC2_FUNCTION_SET_CLIENT_TARGET, display, buffer,
                                                  acquire_fence, toInt(dataspace),
                                                  hwc_region_t{rects.size(), rects.data()});
}

int32_t Hwc2Device::setClientTargetCacheSize(hwc_device_t* device, hwc3_display_t display,
                                             int32_t buffer_cache_size) {
    return toInt(from(device)->m_resources->setDisplayClientTargetCacheSize(
            display, static_cast<uint32_t>(buffer_cache_size)));
}

int32_t Hwc2Device::setColorMode(hwc_device_t* device, hwc3_display_t display, int32_t mode) {
    return from(device)->call<HWC2_PFN_SET_COLOR_MODE>(HWC2_FUNCTION_SET_COLOR_MODE, display, mode);
}

int32_t Hwc2Device::setColorModeWithRenderIntent(hwc_device_t* device, hwc3_display_t display,
                                                 composer3::ColorMode mode,
                                                 composer3::RenderIntent intent) {
    auto* self = from(device);
    const auto function = self->get<HWC2_PFN_SET_COLOR_MODE_WITH_RENDER_INTENT>(
            HWC2_FUNCTION_SET_COLOR_MODE_WITH_RENDER_INTENT);
    if (function != nullptr) {
        return function(self->m_device, display, toInt(mode), toInt(intent));
    }
    return intent == composer3::RenderIntent::COLORIMETRIC
                   ? setColorMode(device, display, toInt(mode))
                   : IComposerClient::EX_UNSUPPORTED;
}

int32_t Hwc2Device::setColorTransform(hwc_device_t* device, hwc3_display_t display,
                                      const float* matrix, int32_t hint) {
    return from(device)->call<HWC2_PFN_SET_COLOR_TRANSFORM>(HWC2_FUNCTION_SET_COLOR_TRANSFORM,
                                                            display, matrix, hint);
}

int32_t Hwc2Device::setDisplayBrightness(hwc_device_t* device, hwc3_display_t display,
                                         const composer3::DisplayBrightness* brightness) {
    return from(device)->call<HWC2_PFN_SET_DISPLAY_BRIGHTNESS>(HWC2_FUNCTION_SET_DISPLAY_BRIGHTNESS,
                                                               display, brightness->brightness);
}

int32_t Hwc2Device::setExpectedPresentTime(hwc_device_t*, hwc3_display_t, int64_t) {
    return 0;
}

int32_t Hwc2Device::setOutputBuffer(hwc_device_t* device, hwc3_display_t display, int32_t slot,
                                    bool use_cache, buffer_handle_t buffer, int32_t release_fence) {
    auto* self = from(device);
    const native_handle_t* output = nullptr;
    ComposerResources::ReplacedHandle replaced(true);
    const int32_t res = toInt(self->m_resources->getDisplayOutputBuffer(
            display, static_cast<uint32_t>(slot), use_cache, buffer, &output, &replaced));
    return res ? res
               : self->call<HWC2_PFN_SET_OUTPUT_BUFFER>(HWC2_FUNCTION_SET_OUTPUT_BUFFER, display,
                                                        output, release_fence);
}

int32_t Hwc2Device::setPowerMode(hwc_device_t* device, hwc3_display_t display,
                                 composer3::PowerMode mode) {
    if (mode == composer3::PowerMode::ON_SUSPEND) {
        return IComposerClient::EX_UNSUPPORTED;
    }
    return from(device)->call<HWC2_PFN_SET_POWER_MODE>(HWC2_FUNCTION_SET_POWER_MODE, display,
                                                       toInt(mode));
}

int32_t Hwc2Device::setVsyncEnabled(hwc_device_t* device, hwc3_display_t display, bool enabled) {
    return from(device)->call<HWC2_PFN_SET_VSYNC_ENABLED>(
            HWC2_FUNCTION_SET_VSYNC_ENABLED, display,
            toInt(enabled ? HWC2_VSYNC_ENABLE : HWC2_VSYNC_DISABLE));
}

int32_t Hwc2Device::validateDisplay(hwc_device_t* device, hwc3_display_t display,
                                    uint32_t* num_types, uint32_t* num_requests) {
    const int32_t res = from(device)->call<HWC2_PFN_VALIDATE_DISPLAY>(
            HWC2_FUNCTION_VALIDATE_DISPLAY, display, num_types, num_requests);
    return res == HWC2_ERROR_HAS_CHANGES ? 0 : res;
}

//=============================================================================
// Layer

int32_t Hwc2Device::setCursorPosition(hwc_device_t* device, hwc3_display_t display,
                                      hwc3_layer_t layer, int32_t x, int32_t y) {
    return from(device)->call<HWC2_PFN_SET_CURSOR_POSITION>(HWC2_FUNCTION_SET_CURSOR_POSITION,
                                                            display, layer, x, y);
}

int32_t Hwc2Device::setLayerBlendMode(hwc_device_t* device, hwc3_display_t display,
                                      hwc3_layer_t layer, common::BlendMode mode) {
    return from(device)->call<HWC2_PFN_SET_LAYER_BLEND_MODE>(HWC2_FUNCTION_SET_LAYER_BLEND_MODE,
                                                             display, layer, toInt(mode));
}

int32_t Hwc2Device::setLayerBlockingRegion(hwc_device_t*, hwc3_display_t, hwc3_layer_t,
                                           const std::vector<std::optional<common::Rect>>*) {
    return 0;
}

int32_t Hwc2Device::setLayerBrightness(hwc_device_t*, hwc3_display_t, hwc3_layer_t, float) {
    return 0;
}

int32_t Hwc2Device::setLayerBuffer(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
                                   int32_t slot, bool use_cache, buffer_handle_t buffer,
                                   int32_t acquire_fence) {
    auto* self = from(device);
    const native_handle_t* layer_buffer = nullptr;
    ComposerResources::ReplacedHandle replaced(true);
    const int32_t res =
            toInt(self->m_resources->getLayerBuffer(display, layer, static_cast<uint32_t>(slot),
                                                    use_cache, buffer, &layer_buffer, &replaced));
    return res ? res
               : self->call<HWC2_PFN_SET_LAYER_BUFFER>(HWC2_FUNCTION_SET_LAYER_BUFFER, display,
                                                       layer, layer_buffer, acquire_fence);
}

int32_t Hwc2Device::setLayerColor(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
                                  const composer3::Color* color) {
    return from(device)->call<HWC2_PFN_SET_LAYER_COLOR>(
            HWC2_FUNCTION_SET_LAYER_COLOR, display, layer,
            hwc_color_t{toHwc2Color(color->r), toHwc2Color(color->g), toHwc2Color(color->b),
                        toHwc2Color(color->a)});
}

int32_t Hwc2Device::setLayerColorTransform(hwc_device_t* device, hwc3_display_t display,
                                           hwc3_layer_t layer, const float* matrix) {
    return from(device)->call<HWC2_PFN_SET_LAYER_COLOR_TRANSFORM>(
            HWC2_FUNCTION_SET_LAYER_COLOR_TRANSFORM, display, layer, matrix);
}

int32_t Hwc2Device::setLayerCompositionType(hwc_device_t* device, hwc3_display_t display,
                                            hwc3_layer_t layer, composer3::Composition type) {
    if (type > composer3::Composition::SIDEBAND) {
        return IComposerClient::EX_UNSUPPORTED;
    }
    return from(device)->call<HWC2_PFN_SET_LAYER_COMPOSITION_TYPE>(
            HWC2_FUNCTION_SET_LAYER_COMPOSITION_TYPE, display, layer, toInt(type));
}

int32_t Hwc2Device::setLayerDataspace(hwc_device_t* device, hwc3_display_t display,
                                      hwc3_layer_t layer, common::Dataspace dataspace) {
    return from(device)->call<HWC2_PFN_SET_LAYER_DATASPACE>(HWC2_FUNCTION_SET_LAYER_DATASPACE,
                                                            display, layer, toInt(dataspace));
}

int32_t Hwc2Device::setLayerDisplayFrame(hwc_device_t* device, hwc3_display_t display,
                                         hwc3_layer_t layer, const common::Rect* frame) {
    return from(device)->call<HWC2_PFN_SET_LAYER_DISPLAY_FRAME>(
            HWC2_FUNCTION_SET_LAYER_DISPLAY_FRAME, display, layer, toHwc2Rect(*frame));
}

int32_t Hwc2Device::setLayerPerFrameMetadata(
        hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
        const std::vector<std::optional<composer3::PerFrameMetadata>>* metadata) {
    std::vector<int32_t> keys;
    std::vector<float> values;
    for (const auto& entry : *metadata) {
        if (entry) {
            keys.push_back(toInt(entry->key));
            values.push_back(entry->value);
        }
    }
    return from(device)->call<HWC2_PFN_SET_LAYER_PER_FRAME_METADATA>(
            HWC2_FUNCTION_SET_LAYER_PER_FRAME_METADATA, display, layer,
            static_cast<uint32_t>(keys.size()), keys.data(), values.data());
}

int32_t Hwc2Device::setLayerPlaneAlpha(hwc_device_t* device, hwc3_display_t display,
                                       hwc3_layer_t layer, float alpha) {
    return from(device)->call<HWC2_PFN_SET_LAYER_PLANE_ALPHA>(HWC2_FUNCTION_SET_LAYER_PLANE_ALPHA,
                                                              display, layer, alpha);
}

int32_t Hwc2Device::setLayerSidebandStream(hwc_device_t* device, hwc3_display_t display,
                                           hwc3_layer_t layer, const native_handle_t* stream) {
    auto* self = from(device);
    const native_handle_t* layer_stream = nullptr;
    ComposerResources::ReplacedHandle replaced(false);
    const int32_t res = toInt(self->m_resources->getLayerSidebandStream(display, layer, stream,
                                                                        &layer_stream, &replaced));
    return res ? res
               : self->call<HWC2_PFN_SET_LAYER_SIDEBAND_STREAM>(
                         HWC2_FUNCTION_SET_LAYER_SIDEBAND_STREAM, display, layer, layer_stream);
}

int32_t Hwc2Device::setLayerSourceCrop(hwc_device_t* device, hwc3_display_t display,
                                       hwc3_layer_t layer, const common::FRect* crop) {
    return from(device)->call<HWC2_PFN_SET_LAYER_SOURCE_CROP>(
            HWC2_FUNCTION_SET_LAYER_SOURCE_CROP, display, layer,
            hwc_frect_t{crop->left, crop->top, crop->right, crop->bottom});
}

int32_t Hwc2Device::setLayerSurfaceDamage(hwc_device_t* device, hwc3_display_t display,
                                          hwc3_layer_t layer,
                                          const std::vector<std::optional<common::Rect>>* damage) {
    const auto rects = toHwc2Rects(*damage);
    return from(device)->call<HWC2_PFN_SET_LAYER_SURFACE_DAMAGE>(
            HWC2_FUNCTION_SET_LAYER_SURFACE_DAMAGE, display, layer,
            hwc_region_t{rects.size(), rects.data()});
}

int32_t Hwc2Device::setLayerTransform(hwc_device_t* device, hwc3_display_t display,
                                      hwc3_layer_t layer, common::Transform transform) {
    return from(device)->call<HWC2_PFN_SET_LAYER_TRANSFORM>(HWC2_FUNCTION_SET_LAYER_TRANSFORM,
                                                            display, layer, toInt(transform));
}

int32_t Hwc2Device::setLayerVisibleRegion(hwc_device_t* device, hwc3_display_t display,
                                          hwc3_layer_t layer,
                                          const std::vector<std::optional<common::Rect>>* visible) {
    const auto rects = toHwc2Rects(*visible);
    return from(device)->call<HWC2_PFN_SET_LAYER_VISIBLE_REGION>(
            HWC2_FUNCTION_SET_LAYER_VISIBLE_REGION, display, layer,
            hwc_region_t{rects.size(), rects.data()});
}

int32_t Hwc2Device::setLayerZOrder(hwc_device_t* device, hwc3_display_t display, hwc3_layer_t layer,
                                   uint32_t z) {
    return from(device)->call<HWC2_PFN_SET_LAYER_Z_ORDER>(HWC2_FUNCTION_SET_LAYER_Z_ORDER, display,
                                                          layer, z);
}
