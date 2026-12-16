/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <aidl/android/hardware/graphics/composer3/BnComposer.h>
#include <aidl/android/hardware/graphics/composer3/BnComposerClient.h>

#include "function_dispatcher.h"
#include "hwcomposer3.h"

class HwcLoader {
  public:
    HwcLoader();
    ~HwcLoader();

    int32_t init(uint32_t major, uint32_t minor, uint32_t patch);
    void getCapabilities(std::vector<composer3::Capability>* caps);

  private:
    int32_t loadHwModule();
    int32_t openHwcDevice();
    int32_t closeHwcDevice();
    int32_t initDispatcher(uint32_t major, uint32_t minor, uint32_t patch);

  private:
    const hw_module_t* m_hw_module;
    hwc_device_t* m_hwc_device;

  public:
    std::shared_ptr<FunctionDispatcher> m_dispatcher;
};
