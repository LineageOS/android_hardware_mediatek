/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define ATRACE_TAG ATRACE_TAG_GRAPHICS
#define LOG_TAG "hwc_adapter"

#include "resource_manager.h"

#include <aidlcommonsupport/NativeHandle.h>
#include <inttypes.h>
#include <log/log.h>

#include <aidl/android/hardware/graphics/composer3/IComposer.h>

#include "conversion.h"

using namespace aidl::android::hardware::graphics;

//=============================================================================

DisplayResource::DisplayResource(DisplayType type, size_t out_buffer_cache_size)
    : m_type(type),
      m_output_buffer_cache_size(out_buffer_cache_size),
      m_client_target_cache_size(0),
      m_must_validate(true) {}

bool DisplayResource::initClientTargetCache(size_t cache_size) {
    m_client_target_cache_size = cache_size;
    return true;
}

bool DisplayResource::addLayer(int64_t layer) {
    m_layer_list.push_back(layer);
    return true;
}

bool DisplayResource::removeLayer(int64_t layer) {
    bool res = false;
    for (auto iter = m_layer_list.begin(); iter != m_layer_list.end(); ++iter) {
        if (*iter == layer) {
            m_layer_list.erase(iter);
            res = true;
            break;
        }
    }
    return res;
}

const std::vector<int64_t>& DisplayResource::getLayers() const {
    return m_layer_list;
}

//=============================================================================

ResourceManager::ResourceManager() {}

ResourceManager::~ResourceManager() {}

int32_t ResourceManager::addPhysicalDisplay(int64_t display_id) {
    auto display = std::make_unique<DisplayResource>(DISPLAY_TYPE_PHYSICAL, 0);

    std::lock_guard<std::mutex> lock(m_mutex);
    auto result = m_display_resource.emplace(display_id, std::move(display));
    return result.second ? 0 : composer3::IComposerClient::EX_BAD_DISPLAY;
}

int32_t ResourceManager::addVirtualDisplay(int64_t display_id, int32_t cache_size) {
    auto display = std::make_unique<DisplayResource>(DISPLAY_TYPE_VIRTUAL, cache_size);

    std::lock_guard<std::mutex> lock(m_mutex);
    auto result = m_display_resource.emplace(display_id, std::move(display));
    return result.second ? 0 : composer3::IComposerClient::EX_BAD_DISPLAY;
}

int32_t ResourceManager::removeDisplay(int64_t display_id) {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_display_resource.erase(display_id) > 0 ? 0
                                                    : composer3::IComposerClient::EX_BAD_DISPLAY;
}

int32_t ResourceManager::setDisplayClientTargetCacheSize(int64_t display_id, int32_t cache_size) {
    std::lock_guard<std::mutex> lock(m_mutex);
    DisplayResource* display = findDisplayResourceLocked(display_id);
    if (!display) {
        return composer3::IComposerClient::EX_BAD_DISPLAY;
    }
    return display->initClientTargetCache(static_cast<size_t>(cache_size))
                   ? 0
                   : composer3::IComposerClient::EX_BAD_PARAMETER;
}

int32_t ResourceManager::getDisplayClientTargetCacheSize(int64_t display_id, size_t* cache_size) {
    std::lock_guard<std::mutex> lock(m_mutex);
    DisplayResource* display = findDisplayResourceLocked(display_id);
    if (!display) {
        return composer3::IComposerClient::EX_BAD_DISPLAY;
    }
    *cache_size = display->getClientTargetCacheSize();
    return 0;
}

int32_t ResourceManager::getDisplayOutputBufferCacheSize(int64_t display_id, size_t* cache_size) {
    std::lock_guard<std::mutex> lock(m_mutex);
    DisplayResource* display = findDisplayResourceLocked(display_id);
    if (!display) {
        return composer3::IComposerClient::EX_BAD_DISPLAY;
    }
    *cache_size = display->getOutputBufferCacheSize();
    return 0;
}

int32_t ResourceManager::addLayer(int64_t display_id, int64_t layer_id, int32_t /*cache_size*/) {
    std::lock_guard<std::mutex> lock(m_mutex);
    DisplayResource* display = findDisplayResourceLocked(display_id);
    if (!display) {
        return composer3::IComposerClient::EX_BAD_DISPLAY;
    }
    return display->addLayer(layer_id) ? 0 : composer3::IComposerClient::EX_BAD_LAYER;
}

int32_t ResourceManager::removeLayer(int64_t display_id, int64_t layer_id) {
    std::lock_guard<std::mutex> lock(m_mutex);
    DisplayResource* display = findDisplayResourceLocked(display_id);
    if (!display) {
        return composer3::IComposerClient::EX_BAD_DISPLAY;
    }
    return display->removeLayer(layer_id) ? 0 : composer3::IComposerClient::EX_BAD_LAYER;
}

void ResourceManager::setDisplayMustValidateState(int64_t display_id, bool must_validate) {
    std::lock_guard<std::mutex> lock(m_mutex);
    DisplayResource* display = findDisplayResourceLocked(display_id);
    if (display) {
        display->setMustValidateState(must_validate);
    }
}

bool ResourceManager::mustValidateDisplay(int64_t display_id) {
    std::lock_guard<std::mutex> lock(m_mutex);
    DisplayResource* display = findDisplayResourceLocked(display_id);
    if (display) {
        return display->mustValidate();
    }
    return false;
}

void ResourceManager::clear(RemoveDisplayFunc remove_display_func) {
    std::lock_guard<std::mutex> lock(m_mutex);
    for (const auto& display_pair : m_display_resource) {
        int64_t display_id = display_pair.first;
        const DisplayResource& display = *display_pair.second;
        bool is_virtual = display.getDisplayType() == DISPLAY_TYPE_VIRTUAL;
        remove_display_func(display_id, is_virtual, display.getLayers());
    }
    m_display_resource.clear();
}

DisplayResource* ResourceManager::findDisplayResourceLocked(int64_t display_id) {
    auto iter = m_display_resource.find(display_id);
    if (iter == m_display_resource.end()) {
        return nullptr;
    }
    return iter->second.get();
}
