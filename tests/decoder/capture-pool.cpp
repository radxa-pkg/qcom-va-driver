// SPDX-License-Identifier: MIT
#include "../../src/internal.hpp"
#include <cassert>

int main() {
    using irisva::capture_pool_size;
    using irisva::downstream_capture_pool_pref;
    constexpr size_t mib = 1024 * 1024;
    // Small frames preserve renderer hints; large frames are byte-budgeted.
    assert(capture_pool_size(32, 6, 1920 * 1088 * 3 / 2) == 32);
    assert(capture_pool_size(52, 6, 3840 * 2176 * 3 / 2) == 52);
    assert(capture_pool_size(32, 6, 7680 * 4320 * 3 / 2) == 16);
    assert(capture_pool_size(52, 6, 7680 * 4320 * 3 / 2) == 16);
    assert(capture_pool_size(32, 6, 7680 * 4320 * 3) == 8);
    // The negotiated allocation size includes padding, regardless of format.
    assert(capture_pool_size(32, 6, 48 * mib) == 16);
    assert(capture_pool_size(32, 6, 48 * mib + 1) == 15);
    assert(capture_pool_size(4, 6, mib) == 6);
    assert(capture_pool_size(100, 6, mib) == 64);
    assert(capture_pool_size(32, 16, 48 * mib) == 16);
    try {
        capture_pool_size(32, 17, 48 * mib);
        assert(false);
    } catch (const irisva::Error &e) {
        assert(e.status == VA_STATUS_ERROR_ALLOCATION_FAILED);
    }
    for (auto minimum : {0u, 65u}) {
        try {
            capture_pool_size(32, minimum, mib);
            assert(false);
        } catch (const irisva::Error &) {
        }
    }
    try {
        capture_pool_size(32, 6, 0);
        assert(false);
    } catch (const irisva::Error &) {
    }
    // Downstream pool sizing: keep low-ref 32ch streams (dpb <= 5) at 12
    // buffers, while scaling up to 2*dpb+2 (capped at 32) for high-ref streams
    // so FIFO client surface pools do not starve even when surfaces==0.
    assert(downstream_capture_pool_pref(12, 7, 5) == 12);
    assert(downstream_capture_pool_pref(12, 4, 5) == 12);
    assert(downstream_capture_pool_pref(12, 11, 9) == 20);
    assert(downstream_capture_pool_pref(12, 4, 16) == 32);
    assert(downstream_capture_pool_pref(12, 16, 16) == 32);
    assert(downstream_capture_pool_pref(26, 4, 9) == 26);
    assert(downstream_capture_pool_pref(40, 4, 16) == 32);
    // H.264 VUI max_dec_frame_buffering helper: Level 5.1 clamp + >= num_ref_frames.
    VAPictureParameterBufferH264 h264{};
    h264.picture_width_in_mbs_minus1 = 119; // 1920
    h264.picture_height_in_mbs_minus1 = 67; // 1088
    h264.num_ref_frames = 4;
    assert(irisva::h264_wanted_dpb(h264) == 5);
    h264.num_ref_frames = 16;
    assert(irisva::h264_wanted_dpb(h264) == 16);
    h264.picture_width_in_mbs_minus1 = 239;  // 3840 (4K: Level 5.1 MaxDpbFrames = 5)
    h264.picture_height_in_mbs_minus1 = 134; // 2160
    h264.num_ref_frames = 4;
    assert(irisva::h264_wanted_dpb(h264) == 5);
    h264.num_ref_frames = 8;
    assert(irisva::h264_wanted_dpb(h264) == 8);
}
