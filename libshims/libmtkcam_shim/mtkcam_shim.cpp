/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdint.h>
#include <system/camera_metadata.h>

namespace NSCam {

template <typename T>
struct Type2Type {};

class IMetadata {
  public:
    class IEntry {
      public:
        explicit IEntry(uint32_t tag);
        ~IEntry();

        template <typename T, typename U>
        void push_back(const T& item, Type2Type<U>);

      private:
        alignas(8) uint8_t mData[0x40];
    };

    int update(const IEntry& entry);
};

extern template void IMetadata::IEntry::push_back<int, int>(const int&, Type2Type<int>);

}  // namespace NSCam

namespace mcam {

struct StreamConfiguration {
    uint8_t reserved[0x20];
    NSCam::IMetadata sessionParams;
};

namespace android {

struct StreamConfiguration {
    uint8_t reserved[0x20];
    const camera_metadata* sessionParams;
};

int convertMetadata(const camera_metadata* const& src, NSCam::IMetadata& dst);
int convertStreamConfiguration(const StreamConfiguration& src, mcam::StreamConfiguration& dst);

static void setHfpsMode(const camera_metadata* src, NSCam::IMetadata& dst) {
    constexpr uint32_t kHfpsMode = 0x80080002;
    camera_metadata_ro_entry_t entry;

    if (find_camera_metadata_ro_entry(src, ANDROID_CONTROL_AE_TARGET_FPS_RANGE, &entry) != 0 ||
        entry.count != 2 || entry.data.i32[0] != 60 || entry.data.i32[1] != 60) {
        return;
    }

    NSCam::IMetadata::IEntry hfpsMode(kHfpsMode);
    hfpsMode.push_back(1, NSCam::Type2Type<int>());
    dst.update(hfpsMode);
}

int shimmedMetadata(const camera_metadata* const& src, NSCam::IMetadata& dst) {
    int ret = convertMetadata(src, dst);
    if (ret == 0) {
        setHfpsMode(src, dst);
    }
    return ret;
}

int shimmedStreamConfiguration(const StreamConfiguration& src, mcam::StreamConfiguration& dst) {
    int ret = convertStreamConfiguration(src, dst);
    if (ret == 0) {
        setHfpsMode(src.sessionParams, dst.sessionParams);
    }
    return ret;
}

}  // namespace android
}  // namespace mcam
