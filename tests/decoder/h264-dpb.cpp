// SPDX-License-Identifier: MIT
#include "../../src/internal.hpp"
#include <cassert>

namespace {
bool has_nal_type(const std::vector<uint8_t> &bytes, uint8_t nal_type) {
    for (size_t i = 0; i + 4 < bytes.size(); ++i) {
        if (bytes[i] == 0 && bytes[i + 1] == 0 && bytes[i + 2] == 0 && bytes[i + 3] == 1 &&
            (bytes[i + 4] & 31u) == nal_type)
            return true;
    }
    return false;
}

irisva::Picture make_idr_picture(unsigned width_mbs, unsigned height_mbs, unsigned num_ref_frames) {
    irisva::Picture pic{};
    pic.has_params = true;
    pic.params.picture_width_in_mbs_minus1 = width_mbs - 1;
    pic.params.picture_height_in_mbs_minus1 = height_mbs - 1;
    pic.params.num_ref_frames = num_ref_frames;
    pic.params.seq_fields.bits.chroma_format_idc = 1;
    pic.params.seq_fields.bits.frame_mbs_only_flag = 1;
    pic.params.seq_fields.bits.pic_order_cnt_type = 0;
    pic.params.seq_fields.bits.log2_max_frame_num_minus4 = 0;
    pic.params.seq_fields.bits.log2_max_pic_order_cnt_lsb_minus4 = 0;
    pic.params.pic_fields.bits.reference_pic_flag = 1;
    pic.params.CurrPic.picture_id = 1;
    for (auto &ref : pic.params.ReferenceFrames)
        ref.flags = VA_PICTURE_H264_INVALID;

    // Minimal valid IDR I-slice NAL (type=5):
    // first_mb_in_slice=0 (1), slice_type=2 (011), pic_parameter_set_id=0 (1),
    // frame_num=0 (0000), idr_pic_id=0 (1), pic_order_cnt_lsb=0 (0000) ...
    irisva::Slice slice{};
    slice.params.slice_type = 2;
    slice.bytes = {0x65, 0xb8, 0x04, 0x00, 0x80};
    pic.slices.push_back(std::move(slice));
    return pic;
}
} // namespace

int main() {
    using irisva::h264_level_and_dpb;
    using irisva::H264State;
    using irisva::submit_h264_picture;

    // 1. ITU-T H.264 Table A-1 level and DPB sizing.
    VAPictureParameterBufferH264 p{};
    // 1080p: Level 5.1 MaxDpbFrames = 16.
    p.picture_width_in_mbs_minus1 = 119;
    p.picture_height_in_mbs_minus1 = 67;
    p.num_ref_frames = 4;
    auto ld = h264_level_and_dpb(p);
    assert(ld.level_idc == 51 && ld.max_dpb == 5);
    p.num_ref_frames = 16;
    ld = h264_level_and_dpb(p);
    assert(ld.level_idc == 51 && ld.max_dpb == 16);

    // 4K (3840x2160): Level 5.1 allows up to 5; >5 promotes to Level 6.0.
    p.picture_width_in_mbs_minus1 = 239;
    p.picture_height_in_mbs_minus1 = 134;
    p.num_ref_frames = 4;
    ld = h264_level_and_dpb(p);
    assert(ld.level_idc == 51 && ld.max_dpb == 5);
    p.num_ref_frames = 5;
    ld = h264_level_and_dpb(p);
    assert(ld.level_idc == 51 && ld.max_dpb == 5);
    p.num_ref_frames = 8;
    ld = h264_level_and_dpb(p);
    assert(ld.level_idc == 60 && ld.max_dpb == 9);
    p.num_ref_frames = 16;
    ld = h264_level_and_dpb(p);
    assert(ld.level_idc == 60 && ld.max_dpb == 16);

    // 8K (7680x4320): Level 6.0 MaxDpbFrames = 5; >5 rejected.
    p.picture_width_in_mbs_minus1 = 479;
    p.picture_height_in_mbs_minus1 = 269;
    p.num_ref_frames = 4;
    ld = h264_level_and_dpb(p);
    assert(ld.level_idc == 60 && ld.max_dpb == 5);
    p.num_ref_frames = 8;
    try {
        h264_level_and_dpb(p);
        assert(false);
    } catch (const irisva::Error &e) {
        assert(e.status == VA_STATUS_ERROR_INVALID_BUFFER);
    }

    // 2. Regression test: ref=4 -> ref=8 (reopen succeeds, submit fails) -> ref=4.
    // State must be invalidated after reopen() so the next IDR re-emits SPS/PPS.
    H264State state{};
    unsigned reopens = 0;
    std::vector<uint8_t> last_bytes;

    auto pic4 = make_idr_picture(120, 68, 4);
    auto pic8 = make_idr_picture(120, 68, 8);

    submit_h264_picture(
        VAProfileH264High, pic4, state, [&] { ++reopens; },
        [&](const std::vector<uint8_t> &b) { last_bytes = b; });
    assert(reopens == 0);
    assert(state.started && state.level_idc == 51 && state.max_dpb == 5);
    assert(has_nal_type(last_bytes, 7) && has_nal_type(last_bytes, 8));

    // Inject submit failure immediately after reopen() succeeds.
    bool threw = false;
    try {
        submit_h264_picture(
            VAProfileH264High, pic8, state, [&] { ++reopens; },
            [&](const std::vector<uint8_t> &) {
                throw irisva::Error(VA_STATUS_ERROR_OPERATION_FAILED, "injected QBUF failure");
            });
    } catch (const irisva::Error &) {
        threw = true;
    }
    assert(threw);
    assert(reopens == 1);
    assert(!state.started && state.sps.empty() && state.pps.empty() && state.max_dpb == 0);

    // Subsequent ref=4 IDR must re-emit SPS and PPS to the fresh reopened session.
    last_bytes.clear();
    submit_h264_picture(
        VAProfileH264High, pic4, state, [&] { ++reopens; },
        [&](const std::vector<uint8_t> &b) { last_bytes = b; });
    assert(reopens == 1);
    assert(state.started && state.level_idc == 51 && state.max_dpb == 5);
    assert(has_nal_type(last_bytes, 7) && has_nal_type(last_bytes, 8));
}
