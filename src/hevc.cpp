// SPDX-License-Identifier: MIT
#include "internal.hpp"

namespace irisva {
namespace {
constexpr VAStatus invalid = VA_STATUS_ERROR_INVALID_BUFFER;
unsigned ceil_log2(unsigned n) {
    unsigned bits = 0;
    for (unsigned v = n ? n - 1 : 0; v; v >>= 1)
        ++bits;
    return bits;
}
class Bits {
    std::vector<uint8_t> bytes_;
    size_t pos_ = 0;

  public:
    bool aligned() const {
        return !(pos_ & 7);
    }
    void append(const uint8_t *data, size_t size) {
        check(aligned(), "HEVC byte append not aligned", invalid);
        bytes_.insert(bytes_.end(), data, data + size);
        pos_ += size * 8;
    }
    void bit(unsigned value) {
        if (!(pos_ & 7))
            bytes_.push_back(0);
        bytes_.back() |= (value & 1) << (7 - (pos_++ & 7));
    }
    void bits(uint32_t value, unsigned count) {
        check(count <= 32, "HEVC bit field too wide", invalid);
        for (unsigned i = count; i; --i)
            bit(value >> (i - 1));
    }
    void ue(uint32_t value) {
        check(value < UINT32_MAX, "HEVC Exp-Golomb overflow", invalid);
        unsigned n = 0;
        for (uint32_t v = value + 1; v >>= 1;)
            ++n;
        for (unsigned i = 0; i < n; ++i)
            bit(0);
        bits(value + 1, n + 1);
    }
    void se(int value) {
        int64_t code = value <= 0 ? -2ll * value : 2ll * value - 1;
        check(code < UINT32_MAX, "HEVC signed Exp-Golomb overflow", invalid);
        ue(unsigned(code));
    }
    void align() {
        bit(1);
        while (pos_ & 7)
            bit(0);
    }
    unsigned nal(std::vector<uint8_t> &out, unsigned header, bool trailing = true) {
        if (trailing)
            align();
        check(!(pos_ & 7), "HEVC NAL not byte aligned", invalid);
        out.insert(out.end(), {0, 0, 0, 1, uint8_t(header >> 8), uint8_t(header)});
        unsigned zeros = 0;
        for (uint8_t v : bytes_) {
            if (zeros == 2 && v <= 3) {
                out.push_back(3);
                zeros = 0;
            }
            out.push_back(v);
            zeros = v == 0 ? zeros + 1 : 0;
        }
        return zeros;
    }
};
class Reader {
    std::vector<uint8_t> bytes_;
    size_t pos_ = 0;
    size_t raw_end_ = 2;

  public:
    explicit Reader(const std::vector<uint8_t> &nal, size_t max_rbsp = SIZE_MAX) {
        check(nal.size() >= 3, "truncated HEVC NAL", invalid);
        bytes_.reserve(std::min(nal.size() - 2, max_rbsp));
        unsigned zeros = 0;
        size_t i = 2;
        for (; i < nal.size() && bytes_.size() < max_rbsp; ++i) {
            uint8_t v = nal[i];
            if (zeros == 2 && v == 3) {
                zeros = 0;
                continue;
            }
            bytes_.push_back(v);
            zeros = v == 0 ? zeros + 1 : 0;
        }
        raw_end_ = i;
    }
    size_t raw_end() const {
        return raw_end_;
    }
    size_t position() const {
        return pos_;
    }
    size_t size_bits() const {
        return bytes_.size() * 8;
    }
    void seek(size_t p) {
        check(p <= size_bits(), "HEVC header offset out of range", invalid);
        pos_ = p;
    }
    void skip(size_t n) {
        check(n <= size_bits() - pos_, "truncated HEVC header", invalid);
        pos_ += n;
    }
    unsigned bit() {
        check(pos_ < size_bits(), "truncated HEVC slice header", invalid);
        size_t p = pos_++;
        return (bytes_[p / 8] >> (7 - p % 8)) & 1;
    }
    uint32_t bits(unsigned n) {
        check(n <= 32, "HEVC read field too wide", invalid);
        uint32_t v = 0;
        while (n--)
            v = (v << 1) | bit();
        return v;
    }
    uint32_t ue() {
        unsigned n = 0;
        while (!bit())
            check(++n < 31, "invalid HEVC Exp-Golomb", invalid);
        return ((1u << n) - 1) + bits(n);
    }
    void copy(Bits &out, size_t end) {
        check(end >= pos_ && end <= size_bits(), "invalid HEVC copy range", invalid);
        // CABAC payload is already byte aligned. Preserve it in bulk rather
        // than spending CPU time rewriting each compressed-data bit.
        if (!(pos_ & 7) && out.aligned()) {
            size_t n = (end - pos_) / 8;
            if (n) {
                out.append(bytes_.data() + pos_ / 8, n);
                pos_ += n * 8;
            }
        }
        while (pos_ < end)
            out.bit(bit());
    }
};
void ptl(Bits &b, unsigned profile) {
    b.bits(0, 3);
    b.bits(profile, 5);
    b.bits(1u << (31 - profile), 32);
    b.bits(0xb, 4); // progressive, non-packed, frame-only
    b.bits(0, 32);
    b.bits(0, 12);
    b.bits(186, 8); // level 6.2
    // VA omits temporal-layer PTL; allow every legal temporal_id (1..7).
    b.bits(0, 16); // six absent sub-layer PTLs + two reserved 2-bit fields
}
void ordering(Bits &b, const VAPictureParameterBufferHEVC &p) {
    b.bit(0);
    b.ue(p.sps_max_dec_pic_buffering_minus1);
    b.ue(p.sps_max_dec_pic_buffering_minus1);
    b.ue(0);
}
void scaling_list(Bits &b, const uint8_t *values, unsigned side, unsigned dc, bool large) {
    b.bit(1); // explicit coefficients
    int last = 8;
    if (large) {
        check(dc, "zero HEVC scaling DC", invalid);
        b.se(int(dc) - 8);
        last = dc;
    }
    // HEVC diagonal scan, beginning (0,0), (0,1), (1,0).
    for (unsigned sum = 0; sum <= 2 * (side - 1); ++sum) {
        for (unsigned x = 0; x < side; ++x) {
            if (sum < x || sum - x >= side)
                continue;
            unsigned y = sum - x;
            int value = values[y * side + x];
            check(value, "zero HEVC scaling coefficient", invalid);
            b.se(((value - last + 128) & 255) - 128);
            last = value;
        }
    }
}
void matrices(Bits &b, const VAIQMatrixBufferHEVC &iq) {
    for (unsigned i = 0; i < 6; ++i)
        scaling_list(b, iq.ScalingList4x4[i], 4, 0, false);
    for (unsigned i = 0; i < 6; ++i)
        scaling_list(b, iq.ScalingList8x8[i], 8, 0, false);
    for (unsigned i = 0; i < 6; ++i)
        scaling_list(b, iq.ScalingList16x16[i], 8, iq.ScalingListDC16x16[i], true);
    for (unsigned i = 0; i < 2; ++i)
        scaling_list(b, iq.ScalingList32x32[i], 8, iq.ScalingListDC32x32[i], true);
}
struct Reference {
    unsigned index;
    int poc;
    bool used;
};
struct References {
    std::array<Reference, 15> before{}, after{}, long_term{};
    unsigned before_n = 0, after_n = 0, long_term_n = 0;
    std::array<unsigned, 15> list[2]{};
    unsigned list_n[2] = {0, 0};
};
References references(const VAPictureParameterBufferHEVC &p) {
    References result;
    int pocs[15];
    unsigned poc_n = 0;
    for (unsigned i = 0; i < 15; ++i) {
        const auto &r = p.ReferenceFrames[i];
        if (r.picture_id == VA_INVALID_SURFACE || (r.flags & VA_PICTURE_HEVC_INVALID))
            continue;
        bool dup = r.pic_order_cnt == p.CurrPic.pic_order_cnt;
        for (unsigned k = 0; !dup && k < poc_n; ++k)
            dup = (pocs[k] == r.pic_order_cnt);
        check(!dup, "invalid HEVC reference POC", invalid);
        pocs[poc_n++] = r.pic_order_cnt;
        bool lt = r.flags & VA_PICTURE_HEVC_LONG_TERM_REFERENCE;
        bool used = r.flags & (VA_PICTURE_HEVC_RPS_ST_CURR_BEFORE |
                               VA_PICTURE_HEVC_RPS_ST_CURR_AFTER | VA_PICTURE_HEVC_RPS_LT_CURR);
        if (lt)
            result.long_term[result.long_term_n++] = {i, r.pic_order_cnt, used};
        else if (r.pic_order_cnt < p.CurrPic.pic_order_cnt)
            result.before[result.before_n++] = {i, r.pic_order_cnt, used};
        else
            result.after[result.after_n++] = {i, r.pic_order_cnt, used};
    }
    std::sort(result.before.begin(), result.before.begin() + result.before_n,
              [](auto a, auto b) { return a.poc > b.poc; });
    std::sort(result.after.begin(), result.after.begin() + result.after_n,
              [](auto a, auto b) { return a.poc < b.poc; });
    std::sort(result.long_term.begin(), result.long_term.begin() + result.long_term_n,
              [](auto a, auto b) { return a.poc > b.poc; });
    for (unsigned l = 0; l < 2; ++l) {
        const auto &first = l ? result.after : result.before;
        unsigned first_n = l ? result.after_n : result.before_n;
        const auto &second = l ? result.before : result.after;
        unsigned second_n = l ? result.before_n : result.after_n;
        for (unsigned i = 0; i < first_n; ++i)
            if (first[i].used)
                result.list[l][result.list_n[l]++] = first[i].index;
        for (unsigned i = 0; i < second_n; ++i)
            if (second[i].used)
                result.list[l][result.list_n[l]++] = second[i].index;
        for (unsigned i = 0; i < result.long_term_n; ++i)
            if (result.long_term[i].used)
                result.list[l][result.list_n[l]++] = result.long_term[i].index;
    }
    return result;
}
void rps(Bits &b, const References &refs, const VAPictureParameterBufferHEVC &p) {
    b.bit(0); // short_term_ref_pic_set_sps_flag; SPS has zero RPS entries
    b.ue(refs.before_n);
    b.ue(refs.after_n);
    for (unsigned l = 0; l < 2; ++l) {
        int64_t previous = p.CurrPic.pic_order_cnt;
        const auto &arr = l ? refs.after : refs.before;
        unsigned n = l ? refs.after_n : refs.before_n;
        for (unsigned i = 0; i < n; ++i) {
            const auto &r = arr[i];
            int64_t delta = l ? int64_t(r.poc) - previous : previous - r.poc;
            check(delta > 0 && delta <= 32768, "HEVC short-term POC delta out of range", invalid);
            b.ue(unsigned(delta - 1));
            b.bit(r.used);
            previous = r.poc;
        }
    }
    if (p.slice_parsing_fields.bits.long_term_ref_pics_present_flag) {
        b.ue(refs.long_term_n); // no SPS long-term entries
        unsigned n = p.log2_max_pic_order_cnt_lsb_minus4 + 4, mask = (1u << n) - 1;
        int64_t current_msb =
            int64_t(p.CurrPic.pic_order_cnt) - (unsigned(p.CurrPic.pic_order_cnt) & mask);
        int64_t previous_cycle = 0;
        for (unsigned i = 0; i < refs.long_term_n; ++i) {
            const auto &r = refs.long_term[i];
            unsigned lsb = unsigned(r.poc) & mask;
            int64_t cycle = (current_msb - (int64_t(r.poc) - lsb)) / (1u << n);
            check(cycle >= previous_cycle && cycle < UINT32_MAX,
                  "HEVC long-term MSB cycle unsupported", VA_STATUS_ERROR_UNIMPLEMENTED);
            b.bits(lsb, n);
            b.bit(r.used);
            b.bit(1);
            b.ue(unsigned(cycle - previous_cycle));
            previous_cycle = cycle;
        }
    } else
        check(refs.long_term_n == 0, "HEVC long-term references without SPS flag", invalid);
}
// Preserve the original header except its RPS and reference-list mapping. The
// original SPS RPS definitions are absent from VA; explicit picture-local RPS
// and list modifications express the same VA reference graph to the firmware.
unsigned rewrite_slice(const HevcSlice &slice, const VAPictureParameterBufferHEVC &p,
                       const References &refs, std::vector<uint8_t> &out) {
    // VA's data offset includes the two-byte NAL header, excludes EPBs.
    // Only strip EPBs from the slice header; copy the already-escaped CABAC
    // payload verbatim in bulk to avoid per-byte rescanning tens of KB/frame.
    check(slice.params.slice_data_byte_offset >= 3, "missing HEVC slice data offset", invalid);
    size_t header_rbsp_bytes = size_t(slice.params.slice_data_byte_offset - 2);
    Reader r(slice.bytes, header_rbsp_bytes);
    Bits b;
    unsigned header = unsigned(slice.bytes[0]) << 8 | slice.bytes[1];
    unsigned type = (header >> 9) & 63;
    check(!(header & 0x8000) && !(header & 0x1f8) && (header & 7) && type <= 31,
          "invalid or multilayer HEVC slice NAL", invalid);
    const auto &f = p.slice_parsing_fields.bits;
    unsigned first = r.bit();
    b.bit(first);
    // VA owns presentation/bumping. Every submitted VA picture needs a
    // completed surface, even when the original bitstream suppresses output.
    if (type >= 16 && type <= 23) {
        r.bit();
        b.bit(0);
    }
    size_t copied = r.position();
    unsigned pps_id = r.ue();
    check(pps_id <= 63, "invalid HEVC PPS ID", invalid);
    bool dependent = false;
    if (!first) {
        if (f.dependent_slice_segments_enabled_flag)
            dependent = r.bit();
        unsigned ctb = 1u << (p.log2_min_luma_coding_block_size_minus3 + 3 +
                              p.log2_diff_max_min_luma_coding_block_size);
        unsigned count = ((p.pic_width_in_luma_samples + ctb - 1) / ctb) *
                         ((p.pic_height_in_luma_samples + ctb - 1) / ctb);
        check(r.bits(ceil_log2(count)) == slice.params.slice_segment_address,
              "HEVC slice address mismatch", invalid);
    }
    auto copy_to = [&](size_t end) {
        size_t old = r.position();
        r.seek(copied);
        r.copy(b, end);
        copied = end;
        r.seek(old);
    };
    if (!dependent) {
        r.skip(p.num_extra_slice_header_bits);
        unsigned slice_type = r.ue();
        check(slice_type <= 2 && slice_type == slice.params.LongSliceFlags.fields.slice_type,
              "HEVC slice type mismatch", invalid);
        if (f.output_flag_present_flag) {
            copy_to(r.position());
            r.bit();
            b.bit(1);
            copied = r.position();
        }
        if (type != 19 && type != 20) {
            r.bits(p.log2_max_pic_order_cnt_lsb_minus4 + 4);
            copy_to(r.position());
            bool from_sps = r.bit();
            if (from_sps) {
                check(p.num_short_term_ref_pic_sets > 0, "HEVC missing SPS RPS", invalid);
                r.bits(ceil_log2(p.num_short_term_ref_pic_sets));
            } else {
                size_t start = r.position();
                bool predicted = p.num_short_term_ref_pic_sets && r.bit();
                if (predicted) {
                    check(p.st_rps_bits > 0, "HEVC predicted RPS bit count missing", invalid);
                    r.seek(start);
                    r.skip(p.st_rps_bits);
                } else {
                    unsigned neg = r.ue(), pos = r.ue();
                    check(neg + pos <= 15, "invalid HEVC RPS size", invalid);
                    for (unsigned i = 0; i < neg + pos; ++i) {
                        r.ue();
                        r.bit();
                    }
                }
            }
            if (f.long_term_ref_pics_present_flag) {
                unsigned ns = p.num_long_term_ref_pic_sps ? r.ue() : 0;
                unsigned np = r.ue();
                check(ns <= p.num_long_term_ref_pic_sps && ns + np <= 15,
                      "invalid HEVC long-term RPS", invalid);
                for (unsigned i = 0; i < ns + np; ++i) {
                    if (i < ns)
                        r.bits(ceil_log2(p.num_long_term_ref_pic_sps));
                    else {
                        r.bits(p.log2_max_pic_order_cnt_lsb_minus4 + 4);
                        r.bit();
                    }
                    if (r.bit())
                        r.ue();
                }
            }
            copied = r.position();
            rps(b, refs, p);
            if (f.sps_temporal_mvp_enabled_flag)
                r.bit();
        }
        if (f.sample_adaptive_offset_enabled_flag) {
            r.bit();
            r.bit();
        }
        if (slice_type != 2) {
            unsigned counts[2] = {p.num_ref_idx_l0_default_active_minus1 + 1u,
                                  p.num_ref_idx_l1_default_active_minus1 + 1u};
            if (r.bit()) {
                counts[0] = r.ue() + 1;
                if (slice_type == 0)
                    counts[1] = r.ue() + 1;
            }
            unsigned lists = slice_type == 0 ? 2 : 1, total = refs.list_n[0];
            check(total > 0 && total <= 15, "HEVC inter slice without reference pictures", invalid);
            copy_to(r.position());
            for (unsigned l = 0; l < lists; ++l) {
                check(counts[l] <= 15, "invalid HEVC active reference count", invalid);
                if (f.lists_modification_present_flag && total > 1 && r.bit())
                    r.skip(counts[l] * ceil_log2(total));
                if (total > 1)
                    b.bit(1); // PPS always enables list modifications
                for (unsigned j = 0; j < counts[l]; ++j) {
                    unsigned index = slice.params.RefPicList[l][j];
                    unsigned pos = 0;
                    while (pos < refs.list_n[l] && refs.list[l][pos] != index)
                        ++pos;
                    check(pos < refs.list_n[l], "HEVC active reference missing from RPS", invalid);
                    if (total > 1)
                        b.bits(pos, ceil_log2(total));
                }
            }
            copied = r.position();
        }
    }
    size_t data = header_rbsp_bytes * 8;
    check(data <= r.size_bits() && data >= r.position(), "invalid HEVC slice data offset", invalid);
    size_t alignment = data, parsed = r.position();
    do {
        check(alignment > parsed && data - alignment < 8, "invalid HEVC byte alignment", invalid);
        r.seek(--alignment);
    } while (!r.bit());
    r.seek(copied);
    r.copy(b, alignment);
    b.align();
    unsigned zeros = b.nal(out, header, false);
    // b.align() terminates the slice header with a 1-bit before zero padding,
    // so the final header byte is always non-zero.
    check(zeros == 0, "HEVC slice header ended on zero byte", invalid);
    size_t raw_pos = r.raw_end();
    if (raw_pos < slice.bytes.size()) {
        const uint8_t *p_raw = slice.bytes.data() + raw_pos;
        size_t len = slice.bytes.size() - raw_pos;
        // Fast-scan for illegal unescaped 00 00 00/01/02 in corrupt bitstreams
        // so verbatim copying cannot inject fake NAL start codes into firmware.
        bool has_illegal = false;
        const uint8_t *cur = p_raw;
        const uint8_t *end = p_raw + len;
        while (cur + 2 < end) {
            const void *z = std::memchr(cur, 0, size_t(end - 2 - cur));
            if (!z)
                break;
            cur = static_cast<const uint8_t *>(z);
            if (cur[1] == 0 && cur[2] <= 2) {
                has_illegal = true;
                break;
            }
            ++cur;
        }
        if (!has_illegal) {
            out.insert(out.end(), p_raw, end);
        } else {
            // Escape illegal start codes in damaged payload
            unsigned zc = 0;
            for (size_t i = 0; i < len; ++i) {
                uint8_t v = p_raw[i];
                if (zc == 2 && v <= 2) {
                    out.push_back(3);
                    zc = 0;
                }
                out.push_back(v);
                zc = v == 0 ? zc + 1 : 0;
            }
        }
    }
    return pps_id;
}
void cache(std::vector<uint8_t> &out, std::shared_ptr<const std::vector<uint8_t>> &previous,
           Bits &b, unsigned type) {
    auto nal = std::make_shared<std::vector<uint8_t>>();
    b.nal(*nal, (type << 9) | 1);
    if (!previous || *previous != *nal) {
        out.insert(out.end(), nal->begin(), nal->end());
        previous = std::move(nal);
    }
}
} // namespace

std::vector<uint8_t> hevc_bitstream(VAProfile profile, const HevcPicture &pic, HevcState &state) {
    check(pic.has_params && !pic.slices.empty() && pic.pending_slices.empty(),
          "HEVC picture missing parameters or slices", invalid);
    check(pic.slices.front().bytes.size() >= 2, "truncated HEVC NAL", invalid);
    unsigned type = (pic.slices.front().bytes[0] >> 1) & 63;
    if (!state.started) {
        // Kodi can recreate the VA context mid-GOP when switching/refreshing a
        // stream. Iris consumes dependent pictures before the first IRAP without
        // producing CAPTURE buffers. Reject them before queuing anything, so the
        // caller can discard the pictures and advance to BLA/IDR/CRA instead of
        // filling its surface pool with requests which will never complete.
        check(type >= 16 && type <= 21, "HEVC context requires an initial random-access picture",
              VA_STATUS_ERROR_DECODING_ERROR);
    }
    // A first CRA/BLA has NoRaslOutputFlag set in the stateful decoder. Its
    // RASL pictures can still reference the preceding GOP and produce no output.
    // RADL pictures are independently decodable and must remain accepted.
    check(!(state.no_rasl_output && (type == 8 || type == 9)),
          "HEVC RASL picture unavailable after random access", VA_STATUS_ERROR_DECODING_ERROR);
    const auto &p = pic.params;
    const auto &f = p.pic_fields.bits;
    const auto &s = p.slice_parsing_fields.bits;
    unsigned depth = profile == VAProfileHEVCMain10 ? 2 : 0;
    check(f.chroma_format_idc == 1 && !f.separate_colour_plane_flag &&
              p.bit_depth_luma_minus8 == depth && p.bit_depth_chroma_minus8 == depth,
          "HEVC requires matching Main NV12 or Main10 P010", VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT);
    check(!(p.CurrPic.flags & VA_PICTURE_HEVC_FIELD_PIC), "interlaced HEVC unsupported",
          VA_STATUS_ERROR_UNIMPLEMENTED);
    check(p.pic_width_in_luma_samples && p.pic_height_in_luma_samples &&
              p.sps_max_dec_pic_buffering_minus1 <= 15 &&
              p.log2_max_pic_order_cnt_lsb_minus4 <= 12 && p.num_short_term_ref_pic_sets <= 64 &&
              p.num_long_term_ref_pic_sps <= 32 && p.log2_min_luma_coding_block_size_minus3 <= 3 &&
              p.log2_diff_max_min_luma_coding_block_size <= 3 &&
              p.log2_min_luma_coding_block_size_minus3 +
                      p.log2_diff_max_min_luma_coding_block_size <=
                  3 &&
              p.num_tile_columns_minus1 <= 19 && p.num_tile_rows_minus1 <= 21 &&
              p.num_extra_slice_header_bits <= 7,
          "invalid HEVC sequence parameters", invalid);
    check(!f.scaling_list_enabled_flag || pic.has_iq, "HEVC scaling matrices missing", invalid);
    unsigned profile_id = depth ? 2 : 1;
    std::vector<uint8_t> out;
    size_t est_bytes = 256;
    for (const auto &slice : pic.slices)
        est_bytes += slice.bytes.size() + 32;
    auto refs = references(p);

    // Rewrite slices first to collect active PPS IDs; move directly when param sets are cached.
    std::vector<uint8_t> slices;
    slices.reserve(est_bytes);
    uint64_t pps_mask = 0;
    for (const auto &slice : pic.slices)
        pps_mask |= uint64_t{1} << rewrite_slice(slice, p, refs, slices);

    bool sps_same = false;
    if (state.has_sps && state.sps_profile == profile) {
        const auto &op = state.sps_params;
        const auto &of = op.pic_fields.bits;
        const auto &os = op.slice_parsing_fields.bits;
        sps_same =
            op.pic_width_in_luma_samples == p.pic_width_in_luma_samples &&
            op.pic_height_in_luma_samples == p.pic_height_in_luma_samples &&
            op.sps_max_dec_pic_buffering_minus1 == p.sps_max_dec_pic_buffering_minus1 &&
            op.log2_max_pic_order_cnt_lsb_minus4 == p.log2_max_pic_order_cnt_lsb_minus4 &&
            op.log2_min_luma_coding_block_size_minus3 == p.log2_min_luma_coding_block_size_minus3 &&
            op.log2_diff_max_min_luma_coding_block_size ==
                p.log2_diff_max_min_luma_coding_block_size &&
            op.log2_min_transform_block_size_minus2 == p.log2_min_transform_block_size_minus2 &&
            op.log2_diff_max_min_transform_block_size == p.log2_diff_max_min_transform_block_size &&
            op.max_transform_hierarchy_depth_inter == p.max_transform_hierarchy_depth_inter &&
            op.max_transform_hierarchy_depth_intra == p.max_transform_hierarchy_depth_intra &&
            of.scaling_list_enabled_flag == f.scaling_list_enabled_flag &&
            of.amp_enabled_flag == f.amp_enabled_flag &&
            os.sample_adaptive_offset_enabled_flag == s.sample_adaptive_offset_enabled_flag &&
            of.pcm_enabled_flag == f.pcm_enabled_flag &&
            (!f.pcm_enabled_flag ||
             (op.pcm_sample_bit_depth_luma_minus1 == p.pcm_sample_bit_depth_luma_minus1 &&
              op.pcm_sample_bit_depth_chroma_minus1 == p.pcm_sample_bit_depth_chroma_minus1 &&
              op.log2_min_pcm_luma_coding_block_size_minus3 ==
                  p.log2_min_pcm_luma_coding_block_size_minus3 &&
              op.log2_diff_max_min_pcm_luma_coding_block_size ==
                  p.log2_diff_max_min_pcm_luma_coding_block_size &&
              of.pcm_loop_filter_disabled_flag == f.pcm_loop_filter_disabled_flag)) &&
            os.long_term_ref_pics_present_flag == s.long_term_ref_pics_present_flag &&
            os.sps_temporal_mvp_enabled_flag == s.sps_temporal_mvp_enabled_flag &&
            of.strong_intra_smoothing_enabled_flag == f.strong_intra_smoothing_enabled_flag;
    }
    if (!sps_same) {
        Bits vps;
        vps.bits(0, 4);
        vps.bits(3, 2);
        vps.bits(0, 6);
        vps.bits(6, 3);
        vps.bit(1);
        vps.bits(65535, 16);
        ptl(vps, profile_id);
        ordering(vps, p);
        vps.bits(0, 6);
        vps.ue(0);
        vps.bit(0);
        vps.bit(0);
        cache(out, state.vps, vps, 32);
        Bits sps;
        sps.bits(0, 4);
        sps.bits(6, 3);
        sps.bit(1);
        ptl(sps, profile_id);
        sps.ue(0);
        sps.ue(1);
        sps.ue(p.pic_width_in_luma_samples);
        sps.ue(p.pic_height_in_luma_samples);
        sps.bit(0);
        sps.ue(depth);
        sps.ue(depth);
        sps.ue(p.log2_max_pic_order_cnt_lsb_minus4);
        ordering(sps, p);
        sps.ue(p.log2_min_luma_coding_block_size_minus3);
        sps.ue(p.log2_diff_max_min_luma_coding_block_size);
        sps.ue(p.log2_min_transform_block_size_minus2);
        sps.ue(p.log2_diff_max_min_transform_block_size);
        sps.ue(p.max_transform_hierarchy_depth_inter);
        sps.ue(p.max_transform_hierarchy_depth_intra);
        sps.bit(f.scaling_list_enabled_flag);
        if (f.scaling_list_enabled_flag)
            sps.bit(0);
        sps.bit(f.amp_enabled_flag);
        sps.bit(s.sample_adaptive_offset_enabled_flag);
        sps.bit(f.pcm_enabled_flag);
        if (f.pcm_enabled_flag) {
            sps.bits(p.pcm_sample_bit_depth_luma_minus1, 4);
            sps.bits(p.pcm_sample_bit_depth_chroma_minus1, 4);
            sps.ue(p.log2_min_pcm_luma_coding_block_size_minus3);
            sps.ue(p.log2_diff_max_min_pcm_luma_coding_block_size);
            sps.bit(f.pcm_loop_filter_disabled_flag);
        }
        sps.ue(0);
        sps.bit(s.long_term_ref_pics_present_flag);
        if (s.long_term_ref_pics_present_flag)
            sps.ue(0);
        sps.bit(s.sps_temporal_mvp_enabled_flag);
        sps.bit(f.strong_intra_smoothing_enabled_flag);
        sps.bit(0);
        sps.bit(0); // presentation metadata belongs to the VA application
        cache(out, state.sps, sps, 33);
        state.has_sps = true;
        state.sps_profile = profile;
        state.sps_params = p;
    }
    for (unsigned id = 0; pps_mask; ++id, pps_mask >>= 1) {
        if (!(pps_mask & 1))
            continue;
        Bits pps;
        pps.ue(id);
        pps.ue(0);
        pps.bit(s.dependent_slice_segments_enabled_flag);
        pps.bit(s.output_flag_present_flag);
        pps.bits(p.num_extra_slice_header_bits, 3);
        pps.bit(f.sign_data_hiding_enabled_flag);
        pps.bit(s.cabac_init_present_flag);
        pps.ue(p.num_ref_idx_l0_default_active_minus1);
        pps.ue(p.num_ref_idx_l1_default_active_minus1);
        pps.se(p.init_qp_minus26);
        pps.bit(f.constrained_intra_pred_flag);
        pps.bit(f.transform_skip_enabled_flag);
        pps.bit(f.cu_qp_delta_enabled_flag);
        if (f.cu_qp_delta_enabled_flag)
            pps.ue(p.diff_cu_qp_delta_depth);
        pps.se(p.pps_cb_qp_offset);
        pps.se(p.pps_cr_qp_offset);
        pps.bit(s.pps_slice_chroma_qp_offsets_present_flag);
        pps.bit(f.weighted_pred_flag);
        pps.bit(f.weighted_bipred_flag);
        pps.bit(f.transquant_bypass_enabled_flag);
        pps.bit(f.tiles_enabled_flag);
        pps.bit(f.entropy_coding_sync_enabled_flag);
        if (f.tiles_enabled_flag) {
            pps.ue(p.num_tile_columns_minus1);
            pps.ue(p.num_tile_rows_minus1);
            pps.bit(0);
            for (unsigned i = 0; i < p.num_tile_columns_minus1; ++i)
                pps.ue(p.column_width_minus1[i]);
            for (unsigned i = 0; i < p.num_tile_rows_minus1; ++i)
                pps.ue(p.row_height_minus1[i]);
            pps.bit(f.loop_filter_across_tiles_enabled_flag);
        }
        pps.bit(f.pps_loop_filter_across_slices_enabled_flag);
        pps.bit(1);
        pps.bit(s.deblocking_filter_override_enabled_flag);
        pps.bit(s.pps_disable_deblocking_filter_flag);
        if (!s.pps_disable_deblocking_filter_flag) {
            pps.se(p.pps_beta_offset_div2);
            pps.se(p.pps_tc_offset_div2);
        }
        pps.bit(f.scaling_list_enabled_flag);
        if (f.scaling_list_enabled_flag)
            matrices(pps, pic.iq);
        pps.bit(1);
        pps.ue(p.log2_parallel_merge_level_minus2);
        pps.bit(s.slice_segment_header_extension_present_flag);
        pps.bit(0);
        cache(out, state.pps[id], pps, 34);
    }
    if (out.empty())
        out = std::move(slices);
    else {
        out.reserve(out.size() + slices.size());
        out.insert(out.end(), slices.begin(), slices.end());
    }
    // end_picture commits this candidate state only after Decoder::submit succeeds.
    if (type >= 16 && type <= 21)
        state.no_rasl_output = !state.started || type <= 20;
    state.started = true;
    return out;
}
} // namespace irisva
