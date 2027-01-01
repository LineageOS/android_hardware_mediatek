/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_adapter"

#include "hwc_loader.h"
#include "hwc_module_def.h"
#ifdef HWC2_DEVICE
#include "hwc2_device.h"
#endif

#include <log/log.h>

HwcLoader::HwcLoader() : m_hw_module(nullptr), m_hwc_device(nullptr), m_dispatcher(nullptr) {}

HwcLoader::~HwcLoader() {
    m_dispatcher.reset();
    closeHwcDevice();
}

int32_t HwcLoader::init(uint32_t major, uint32_t minor, uint32_t patch) {
    int32_t res = 0;
    ALOGI("%s: start loading hwc module...", __func__);
    res = loadHwModule();
    if (res) {
        ALOGE("%s: failed to load hwc module: %d", __func__, res);
        return res;
    }

    ALOGI("%s: start open hwc device...", __func__);
    res = openHwcDevice();
    if (res) {
        ALOGE("%s: failed to open hwc device: %d", __func__, res);
        return res;
    }

    ALOGI("%s: start initializing hwc module...", __func__);
    res = initDispatcher(major, minor, patch);
    if (res) {
        ALOGE("%s: failed to init functaion dispatcher", __func__);
        return res;
    }

    return res;
}

void HwcLoader::getCapabilities(std::vector<composer3::Capability>* caps) {
    uint32_t count = 0;
    m_hwc_device->getCapabilities(m_hwc_device, &count, nullptr);
    caps->resize(count);
    m_hwc_device->getCapabilities(m_hwc_device, &count, reinterpret_cast<int32_t*>(caps->data()));
}

int32_t HwcLoader::loadHwModule() {
    int32_t res = 0;

    res = hw_get_module(HWC_HARDWARE_MODULE_ID, &m_hw_module);
    return res;
}

int32_t HwcLoader::openHwcDevice() {
    int32_t res = -ENODEV;

    if (m_hw_module) {
        hw_device_t* device;
        res = m_hw_module->methods->open(m_hw_module, HWC_HARDWARE_COMPOSER, &device);
        if (!res) {
#ifdef HWC2_DEVICE
            m_hwc_device = Hwc2Device::create(device);
            if (m_hwc_device == nullptr) {
                device->close(device);
                return -ENOMEM;
            }
#else
            m_hwc_device = reinterpret_cast<hwc_device_t*>(device);
#endif
        }
    }
    return res;
}

int32_t HwcLoader::closeHwcDevice() {
    int32_t res = -ENODEV;
    if (m_hwc_device) {
        hw_device_t* device = reinterpret_cast<hw_device_t*>(m_hwc_device);
        res = device->close(device);
        if (!res) {
            m_hwc_device = nullptr;
        }
    }
    return res;
}

int32_t HwcLoader::initDispatcher(uint32_t major, uint32_t minor, uint32_t patch) {
    int32_t res = -ENOMEM;

    m_dispatcher = std::make_shared<FunctionDispatcher>(m_hwc_device);
    if (m_dispatcher) {
        res = m_dispatcher->init(major, minor, patch);
    }

    return res;
}
