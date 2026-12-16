/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <mutex>
#include <unordered_map>

// #include <composer-resources/2.2/ComposerResources.h>
#include <aidl/android/hardware/graphics/composer3/BnComposer.h>
#include <aidl/android/hardware/graphics/composer3/BnComposerClient.h>

using namespace aidl::android::hardware::graphics;

enum DisplayType {
    DISPLAY_TYPE_UNKNOWN,
    DISPLAY_TYPE_PHYSICAL,
    DISPLAY_TYPE_VIRTUAL,
};

class DisplayResource {
  public:
    DisplayResource(DisplayType type, size_t out_buffer_cache_size);
    virtual ~DisplayResource() = default;

    bool initClientTargetCache(size_t cache_size);

    DisplayType getDisplayType() const { return m_type; }

    bool addLayer(int64_t layer);
    bool removeLayer(int64_t layer);
    const std::vector<int64_t>& getLayers() const;

    size_t getOutputBufferCacheSize() const { return m_output_buffer_cache_size; }
    size_t getClientTargetCacheSize() const { return m_client_target_cache_size; }

    void setMustValidateState(bool must_validate) { m_must_validate = must_validate; }
    bool mustValidate() const { return m_must_validate; }

  private:
    DisplayType m_type;
    size_t m_output_buffer_cache_size;
    size_t m_client_target_cache_size;
    bool m_must_validate;
    std::vector<int64_t> m_layer_list;
};

class ResourceManager {
  public:
    using RemoveDisplayFunc = std::function<void(int64_t display, bool isVirtual,
                                                 const std::vector<int64_t>& layers)>;

  public:
    ResourceManager();
    ~ResourceManager();

    bool hasDisplay(int64_t display_id) {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_display_resource.count(display_id) > 0;
    }

    int32_t addPhysicalDisplay(int64_t display_id);

    int32_t addVirtualDisplay(int64_t display_id, int32_t cache_size);

    int32_t removeDisplay(int64_t display_id);

    int32_t setDisplayClientTargetCacheSize(int64_t display_id, int32_t cache_size);

    int32_t getDisplayClientTargetCacheSize(int64_t display_id, size_t* cache_size);

    int32_t getDisplayOutputBufferCacheSize(int64_t display_id, size_t* cache_size);

    int32_t addLayer(int64_t display_id, int64_t layer_id, int32_t cache_size);

    int32_t removeLayer(int64_t display_id, int64_t layer_id);

    void setDisplayMustValidateState(int64_t display_id, bool must_validate);

    bool mustValidateDisplay(int64_t display_id);

    void clear(RemoveDisplayFunc remove_display_func);

  private:
    DisplayResource* findDisplayResourceLocked(int64_t display);

  private:
    std::mutex m_mutex;
    std::unordered_map<int64_t, std::unique_ptr<DisplayResource>> m_display_resource;
};
