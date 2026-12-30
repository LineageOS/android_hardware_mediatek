/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "HdmiMode.h"

namespace aidl {
namespace vendor {
namespace mediatek {
namespace hardware {
namespace hdmi_aidl {

namespace {

struct Mode {
    int32_t resolution;
    uint32_t sinkMode;
    bool isUhd;
    bool isAutoSelectable;
    const char* displaySize;
};

struct DeepColor {
    uint32_t depth;
    uint8_t sinkDepth;
};

constexpr uint32_t kSink2160p60 = SINK_2160P_60HZ | SINK_2160P_50HZ;
constexpr uint32_t kSinkYcbcr420 = SINK_YCBCR_420 | SINK_YCBCR_420_CAPABILITY;

constexpr Mode kModes[] = {
        {HDMI_VIDEO_3840x2160P_60HZ, SINK_2160P_60HZ, true, true, "3840x2160"},
        {HDMI_VIDEO_3840x2160P_50HZ, SINK_2160P_50HZ, true, true, "3840x2160"},
        {HDMI_VIDEO_1920x1080p_60Hz, SINK_1080P60, false, true, "1920x1080"},
        {HDMI_VIDEO_1920x1080p_50Hz, SINK_1080P50, false, true, "1920x1080"},
        {HDMI_VIDEO_1280x720p_60Hz, SINK_720P60, false, true, "1280x720"},
        {HDMI_VIDEO_1280x720p_50Hz, SINK_720P50, false, true, "1280x720"},
        {HDMI_VIDEO_3840x2160P_29_97HZ, SINK_2160P_29_97HZ, true, true, "3840x2160"},
        {HDMI_VIDEO_3840x2160P_30HZ, SINK_2160P_30HZ, true, true, "3840x2160"},
        {HDMI_VIDEO_3840x2160P_25HZ, SINK_2160P_25HZ, true, true, "3840x2160"},
        {HDMI_VIDEO_3840x2160P_23_976HZ, SINK_2160P_23_976HZ, true, true, "3840x2160"},
        {HDMI_VIDEO_3840x2160P_24HZ, SINK_2160P_24HZ, true, true, "3840x2160"},
        {HDMI_VIDEO_1920x1080p_30Hz, SINK_1080P30, false, true, "1920x1080"},
        {HDMI_VIDEO_1920x1080p_25Hz, SINK_1080P25, false, true, "1920x1080"},
        {HDMI_VIDEO_1920x1080p_23Hz, SINK_1080P23976, false, true, "1920x1080"},
        {HDMI_VIDEO_1920x1080p_24Hz, SINK_1080P24, false, true, "1920x1080"},
        {HDMI_VIDEO_720x480p_60Hz, SINK_480P, false, true, "720x480"},
        {HDMI_VIDEO_720x576p_50Hz, SINK_576P, false, true, "720x576"},
        {HDMI_VIDEO_3840x2160P_59_94HZ, SINK_2160P_60HZ, true, false, "3840x2160"},
        {HDMI_VIDEO_1920x1080p_59_94Hz, SINK_1080P60, false, false, "1920x1080"},
        {HDMI_VIDEO_1920x1080p_29Hz, SINK_1080P2997, false, false, "1920x1080"},
        {HDMI_VIDEO_1280x720p_59_94Hz, SINK_720P60, false, false, "1280x720"},
};

constexpr DeepColor kDeepColors[] = {
        {HDMI_DEEP_COLOR_12_BIT, HDMI_SINK_DEEP_COLOR_12_BIT},
        {HDMI_DEEP_COLOR_10_BIT, HDMI_SINK_DEEP_COLOR_10_BIT},
};

const Mode* findMode(int32_t resolution) {
    for (const Mode& mode : kModes) {
        if (mode.resolution == resolution) {
            return &mode;
        }
    }
    return nullptr;
}

bool isSupported(const HDMI_EDID_T& edid, const Mode& mode) {
    const uint32_t sinkModes = mode.isUhd ? edid.ui4_sink_hdmi_4k2kvic
                                          : edid.ui4_ntsc_resolution | edid.ui4_pal_resolution;
    return sinkModes & mode.sinkMode;
}

bool is2160p60(const Mode& mode) {
    return mode.isUhd && (mode.sinkMode & kSink2160p60);
}

int32_t toFractional(int32_t resolution) {
    switch (resolution) {
        case HDMI_VIDEO_1280x720p_60Hz:
            return HDMI_VIDEO_1280x720p_59_94Hz;
        case HDMI_VIDEO_1920x1080p_24Hz:
            return HDMI_VIDEO_1920x1080p_23Hz;
        case HDMI_VIDEO_1920x1080p_30Hz:
            return HDMI_VIDEO_1920x1080p_29Hz;
        case HDMI_VIDEO_1920x1080p_60Hz:
            return HDMI_VIDEO_1920x1080p_59_94Hz;
        case HDMI_VIDEO_3840x2160P_24HZ:
            return HDMI_VIDEO_3840x2160P_23_976HZ;
        case HDMI_VIDEO_3840x2160P_30HZ:
            return HDMI_VIDEO_3840x2160P_29_97HZ;
        case HDMI_VIDEO_3840x2160P_60HZ:
            return HDMI_VIDEO_3840x2160P_59_94HZ;
        default:
            return resolution;
    }
}

uint32_t getTmdsRate(const HDMI_EDID_T& edid) {
    return edid.ui2_sink_max_tmds_character_rate ? edid.ui2_sink_max_tmds_character_rate
                                                 : edid.ui1_sink_max_tmds_clock;
}

bool isDolbyVisionLimitedTo2160p30(const HDMI_EDID_T& edid) {
    if (!(edid.ui1_sink_support_dynamic_hdr & EDID_SUPPORT_DOVI_HDR)) {
        return false;
    }
    if (getTmdsRate(edid) < kTmdsRate2160p60) {
        return true;
    }
    if ((edid.ui1_sink_support_dynamic_hdr & EDID_SUPPORT_DOVI_HDR_2160P60) &&
        edid.ui4_sink_dovi_vsvdb_version < 2) {
        return false;
    }
    const bool hasLowLatency =
            edid.ui4_sink_dovi_vsvdb_version == 2 ||
            (edid.ui4_sink_dovi_vsvdb_version == 1 && edid.ui4_sink_dovi_vsvdb_v1_low_latency);
    return !(hasLowLatency && (edid.ui4_sink_hdmi_4k2kvic & kSink2160p60));
}

bool isYcbcrPreferred(const HDMI_EDID_T& edid) {
    const uint32_t rate = getTmdsRate(edid);
    const bool has420 = edid.ui2_sink_colorimetry & kSinkYcbcr420;
    const bool has444 = edid.ui2_sink_colorimetry & SINK_YCBCR_444;

    if ((edid.ui4_sink_hdmi_4k2kvic & kSink2160p60) && (has420 || has444)) {
        return true;
    }
    return (rate >= kTmdsRate2160p30 && has420) || (rate >= kTmdsRate2160p60 && has444);
}

OutputColor select2160p60Color(const HDMI_EDID_T& edid, uint32_t depth) {
    const uint32_t rate = getTmdsRate(edid);
    const bool useDolbyVision =
            (edid.ui1_sink_support_dynamic_hdr & EDID_SUPPORT_DOVI_HDR) &&
            rate >= kTmdsRate2160p60 &&
            ((edid.ui1_sink_support_dynamic_hdr & EDID_SUPPORT_DOVI_HDR_2160P60) ||
             !isDolbyVisionLimitedTo2160p30(edid));

    if (useDolbyVision || !(edid.ui2_sink_colorimetry & kSinkYcbcr420)) {
        return {HDMI_YCBCR_422, HDMI_NO_DEEP_COLOR};
    }
    if (depth >= HDMI_DEEP_COLOR_12_BIT && rate >= kTmdsRate12Bit &&
        (edid.ui1_sink_dc420_color_bit & HDMI_SINK_DEEP_COLOR_12_BIT)) {
        return {HDMI_YCBCR_420, HDMI_DEEP_COLOR_12_BIT};
    }
    if (depth >= HDMI_DEEP_COLOR_10_BIT && rate >= kTmdsRate10Bit &&
        (edid.ui1_sink_dc420_color_bit & HDMI_SINK_DEEP_COLOR_10_BIT)) {
        return {HDMI_YCBCR_420, HDMI_DEEP_COLOR_10_BIT};
    }
    return {HDMI_YCBCR_420, HDMI_NO_DEEP_COLOR};
}

OutputColor selectSinkColor(const HDMI_EDID_T& edid, uint32_t depth) {
    if (edid.ui1_sink_support_dynamic_hdr & EDID_SUPPORT_DOVI_HDR) {
        return {HDMI_YCBCR_422, HDMI_NO_DEEP_COLOR};
    }
    for (const DeepColor& deepColor : kDeepColors) {
        if (depth < deepColor.depth) {
            continue;
        }
        if (edid.ui1_sink_ycbcr_color_bit & deepColor.sinkDepth) {
            return {HDMI_YCBCR_444, deepColor.depth};
        }
        if (edid.ui1_sink_rgb_color_bit & deepColor.sinkDepth) {
            return {HDMI_RGB, deepColor.depth};
        }
        if (edid.ui1_sink_dc420_color_bit & deepColor.sinkDepth) {
            return {HDMI_YCBCR_420, deepColor.depth};
        }
    }
    if (edid.ui2_sink_colorimetry & SINK_YCBCR_444) {
        return {HDMI_YCBCR_444, HDMI_NO_DEEP_COLOR};
    }
    if (!(edid.ui2_sink_colorimetry & SINK_RGB) && (edid.ui2_sink_colorimetry & SINK_YCBCR_422)) {
        return {HDMI_YCBCR_422, HDMI_NO_DEEP_COLOR};
    }
    return {HDMI_RGB, HDMI_NO_DEEP_COLOR};
}

}  // namespace

int32_t selectResolution(const HDMI_EDID_T& edid, int32_t requested) {
    const Mode* const requestedMode = findMode(requested);
    if (requestedMode != nullptr && isSupported(edid, *requestedMode)) {
        return requested;
    }

    const bool skip2160p60 = isDolbyVisionLimitedTo2160p30(edid);
    for (const Mode& mode : kModes) {
        if (!mode.isAutoSelectable || (skip2160p60 && is2160p60(mode))) {
            continue;
        }
        if (isSupported(edid, mode)) {
            return requested == kResolutionAuto ? toFractional(mode.resolution) : mode.resolution;
        }
    }
    return kResolutionFallback;
}

OutputColor selectColor(const HDMI_EDID_T& edid, int32_t resolution, uint32_t format,
                        uint32_t depth) {
    const Mode* const mode = findMode(resolution);
    if (mode != nullptr && is2160p60(*mode)) {
        return select2160p60Color(edid, depth);
    }

    if (format == kColorFormatAuto) {
        format = isYcbcrPreferred(edid) ? HDMI_YCBCR_444 : HDMI_RGB;
    }

    OutputColor color = selectSinkColor(edid, depth);
    if (format == HDMI_RGB && color.space == HDMI_YCBCR_444) {
        color.space = HDMI_RGB;
    }

    const uint32_t rate = getTmdsRate(edid);
    if (mode != nullptr && mode->isUhd && rate != 0 && color.space != HDMI_YCBCR_420) {
        if (color.depth == HDMI_DEEP_COLOR_12_BIT && rate < kTmdsRate12Bit) {
            color.depth = HDMI_DEEP_COLOR_10_BIT;
        }
        if (color.depth == HDMI_DEEP_COLOR_10_BIT && rate < kTmdsRate10Bit) {
            color.depth = HDMI_NO_DEEP_COLOR;
        }
    }
    return color;
}

const char* getDisplaySize(int32_t resolution) {
    const Mode* const mode = findMode(resolution);
    return mode != nullptr ? mode->displaySize : "1280x720";
}

}  // namespace hdmi_aidl
}  // namespace hardware
}  // namespace mediatek
}  // namespace vendor
}  // namespace aidl
