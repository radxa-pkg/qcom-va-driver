// SPDX-License-Identifier: MIT
#include "internal.hpp"
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <glob.h>
#include <cerrno>

#ifndef V4L2_PIX_FMT_AV1
#define V4L2_PIX_FMT_AV1 v4l2_fourcc('A', 'V', '0', '1')
#endif

namespace irisva {
namespace {
constexpr unsigned OUTPUT = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
constexpr unsigned CAPTURE = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
int call(int fd, unsigned long command, void *p) {
    int r;
    do {
        r = ioctl(fd, command, p);
    } while (r < 0 && errno == EINTR);
    return r;
}
void checked(int fd, unsigned long command, void *p, const char *name) {
    if (call(fd, command, p) < 0)
        throw Error(VA_STATUS_ERROR_OPERATION_FAILED, std::string(name) + ": " + strerror(errno));
}
struct QueueBuffer {
    v4l2_plane plane{};
    v4l2_buffer buffer{};
    explicit QueueBuffer(unsigned type, unsigned index = 0) {
        buffer.type = type;
        buffer.index = index;
        buffer.memory = V4L2_MEMORY_MMAP;
        buffer.length = 1;
        buffer.m.planes = &plane;
    }
};
bool expired(std::chrono::steady_clock::time_point start) {
    return std::chrono::steady_clock::now() - start > std::chrono::seconds(5);
}
bool parse_env_u32(const char *name, unsigned &out) {
    const char *env = std::getenv(name);
    if (!env || !*env)
        return false;
    errno = 0;
    char *end = nullptr;
    unsigned long v = std::strtoul(env, &end, 10);
    if (errno || end == env || *end != '\0' || v > 64ul) {
        std::fprintf(stderr, "iris-vaapi: ignoring invalid %s=%s\n", name, env);
        return false;
    }
    out = static_cast<unsigned>(v);
    return true;
}
} // namespace
Memory::~Memory() {
    // Release device imports while their backing storage is still alive.
    vpp_registration.reset();
    vulkan_registration.reset();
    if (mapping)
        munmap(mapping, size);
    if (fd >= 0)
        close(fd);
}
uint8_t *Memory::map() {
    if (!mapping) {
        void *p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        check(p != MAP_FAILED, "mmap DMA-BUF failed");
        mapping = p;
    }
    return static_cast<uint8_t *>(mapping);
}
std::string find_device(bool &av1) {
    std::vector<std::string> paths;
    if (const char *p = std::getenv("IRIS_VAAPI_DEVICE"))
        paths.push_back(p);
    else {
        glob_t g{};
        if (!glob("/dev/video*", 0, nullptr, &g))
            for (size_t i = 0; i < g.gl_pathc; ++i)
                paths.emplace_back(g.gl_pathv[i]);
        globfree(&g);
    }
    for (const auto &path : paths) {
        int fd = open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
            continue;
        v4l2_capability cap{};
        bool match = false, has_av1 = false;
        const char *drv = reinterpret_cast<char *>(cap.driver);
        if (!call(fd, VIDIOC_QUERYCAP, &cap) &&
            (!strcmp(drv, "iris_driver") || !strcmp(drv, "msm_vidc_driver"))) {
            unsigned caps =
                cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
            if (caps & V4L2_CAP_VIDEO_M2M_MPLANE) {
                v4l2_fmtdesc fmt{};
                fmt.type = OUTPUT;
                while (!call(fd, VIDIOC_ENUM_FMT, &fmt)) {
                    if (fmt.pixelformat == V4L2_PIX_FMT_H264)
                        match = true;
                    if (fmt.pixelformat == V4L2_PIX_FMT_AV1)
                        has_av1 = true;
                    ++fmt.index;
                }
            }
        }
        close(fd);
        if (match) {
            av1 = has_av1;
            return path;
        }
    }
    throw Error(VA_STATUS_ERROR_OPERATION_FAILED, "no Iris stateful H264 decoder found");
}
void Decoder::open_session() {
    fd_ = open(device_.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    check(fd_ >= 0, "open Iris decoder");
    try {
        v4l2_capability cap{};
        if (!call(fd_, VIDIOC_QUERYCAP, &cap) &&
            !strcmp(reinterpret_cast<char *>(cap.driver), "msm_vidc_driver"))
            downstream_vidc_ = true;
        v4l2_event_subscription sub{};
        sub.type = V4L2_EVENT_SOURCE_CHANGE;
        checked(fd_, VIDIOC_SUBSCRIBE_EVENT, &sub, "SUBSCRIBE SOURCE_CHANGE");
        v4l2_format fmt{};
        fmt.type = OUTPUT;
        fmt.fmt.pix_mp.width = width_;
        fmt.fmt.pix_mp.height = height_;
        fmt.fmt.pix_mp.pixelformat = is_av1(profile_)    ? V4L2_PIX_FMT_AV1
                                     : is_vp9(profile_)  ? V4L2_PIX_FMT_VP9
                                     : is_hevc(profile_) ? V4L2_PIX_FMT_HEVC
                                                         : V4L2_PIX_FMT_H264;
        unsigned codec = fmt.fmt.pix_mp.pixelformat;
        fmt.fmt.pix_mp.num_planes = 1;
        checked(fd_, VIDIOC_S_FMT, &fmt, "S_FMT OUTPUT");
        check(fmt.fmt.pix_mp.pixelformat == codec, "Iris does not support the requested codec");
        v4l2_control delay{};
        delay.id = V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY;
        delay.value = 0;
        checked(fd_, VIDIOC_S_CTRL, &delay,
                "S_CTRL DISPLAY_DELAY (Iris decode-order patch required)");
        delay.id = V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE;
        delay.value = 1;
        checked(fd_, VIDIOC_S_CTRL, &delay, "S_CTRL DISPLAY_DELAY_ENABLE");
        allocate(OUTPUT, 4, output_);
        unsigned type = OUTPUT;
        checked(fd_, VIDIOC_STREAMON, &type, "STREAMON OUTPUT");
        output_on_ = true;
        trace("Iris session %s %ux%u output-buffers=%zu", device_.c_str(), width_, height_,
              output_.size());
    } catch (...) {
        output_.clear();
        output_on_ = false;
        close(fd_);
        fd_ = -1;
        throw;
    }
}
Decoder::Decoder(const std::string &device, unsigned width, unsigned height, unsigned surfaces,
                 VAProfile profile, unsigned rt_format, int render_fd)
    : device_(device), profile_(profile), render_fd_(render_fd), width_(width), height_(height),
      preferred_pool_size_(std::min(64u, std::max(32u, surfaces + 4))),
      fourcc_(rt_format == VA_RT_FORMAT_YUV420_10 ? VA_FOURCC_P010 : VA_FOURCC_NV12),
      copier_(render_fd) {
    open_session();
    if (downstream_vidc_) {
        // Downstream msm_vidc_driver caps VB2_MAX_FRAME at 32 and shares a
        // 3.5 GiB pixel IOVA bank across all sessions; avoid forcing a 32-
        // buffer floor per stream so multi-stream (e.g. 32ch) fits in IOVA.
        unsigned min_pool = 12u;
        unsigned env_min = 0;
        if (parse_env_u32("IRIS_VAAPI_CAPTURE_POOL_MIN", env_min)) {
            if (env_min >= 4u && env_min <= 32u)
                min_pool = env_min;
            else
                std::fprintf(stderr,
                             "iris-vaapi: IRIS_VAAPI_CAPTURE_POOL_MIN=%u out of range [4..32]\n",
                             env_min);
        }
        if (surfaces > 32u)
            std::fprintf(stderr,
                         "iris-vaapi: client requested %u surfaces, exceeds downstream 32-buffer "
                         "VB2 limit\n",
                         surfaces);
        preferred_pool_size_ = std::min(32u, std::max(min_pool, surfaces + 2u));
    }
    if (const char *path = std::getenv("IRIS_VAAPI_DUMP"))
        dump_ = fopen(path, "wb");
}
void Decoder::reopen() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failure_ == VA_STATUS_SUCCESS) {
        try {
            auto start = std::chrono::steady_clock::now();
            while (!pending_.empty()) {
                check(!expired(start), "pending pictures before decoder reopen",
                      VA_STATUS_ERROR_TIMEDOUT);
                pump(20);
            }
        } catch (const Error &e) {
            trace("reopen: abandoning %zu pending pictures: %s", pending_.size(), e.what());
            fail(e.status);
        }
    }
    if (fd_ >= 0) {
        unsigned type = OUTPUT;
        if (output_on_)
            call(fd_, VIDIOC_STREAMOFF, &type);
        type = CAPTURE;
        if (capture_on_)
            call(fd_, VIDIOC_STREAMOFF, &type);
        close(fd_);
        fd_ = -1;
    }
    output_on_ = capture_on_ = source_change_ = last_ = false;
    failure_ = VA_STATUS_SUCCESS;
    dpb_hint_ = 0;
    capture_.clear();
    output_.clear();
    try {
        open_session();
    } catch (const Error &e) {
        fail(e.status);
        throw;
    } catch (...) {
        fail(VA_STATUS_ERROR_OPERATION_FAILED);
        throw;
    }
}
Decoder::~Decoder() {
    if (dump_)
        fclose(dump_);
    fail(VA_STATUS_ERROR_DECODING_ERROR);
}
void Decoder::fail(VAStatus status) {
    failure_ = status;
    if (fd_ >= 0) {
        unsigned type = OUTPUT;
        if (output_on_)
            call(fd_, VIDIOC_STREAMOFF, &type);
        type = CAPTURE;
        if (capture_on_)
            call(fd_, VIDIOC_STREAMOFF, &type);
        close(fd_);
        fd_ = -1;
    }
    output_on_ = capture_on_ = source_change_ = false;
    for (auto &[token, surface] : pending_) {
        surface->status = status;
        surface->pending = false;
    }
    pending_.clear();
    capture_.clear();
    output_.clear();
}
void Decoder::allocate(unsigned type, unsigned count, std::vector<std::shared_ptr<Memory>> &pool) {
    v4l2_requestbuffers req{};
    req.type = type;
    req.memory = V4L2_MEMORY_MMAP;
    req.count = count;
    checked(fd_, VIDIOC_REQBUFS, &req, "REQBUFS");
    check(req.count > 0 && req.count <= 64, "invalid allocated buffer count");
    for (unsigned i = 0; i < req.count; ++i) {
        QueueBuffer q(type, i);
        checked(fd_, VIDIOC_QUERYBUF, &q.buffer, "QUERYBUF");
        auto m = std::make_shared<Memory>();
        m->origin = MemoryOrigin::Iris;
        m->index = i;
        m->size = q.plane.length;
        if (type == OUTPUT) {
            void *p = mmap(nullptr, m->size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_,
                           q.plane.m.mem_offset);
            check(p != MAP_FAILED, "mmap OUTPUT");
            m->mapping = p;
        } else {
            v4l2_exportbuffer exp{};
            exp.type = type;
            exp.index = i;
            exp.flags = O_CLOEXEC | O_RDWR;
            checked(fd_, VIDIOC_EXPBUF, &exp, "EXPBUF");
            m->fd = exp.fd;
        }
        pool.push_back(m);
    }
}
void Decoder::configure_capture() {
    check(!capture_on_, "in-context dynamic resolution change not yet implemented",
          VA_STATUS_ERROR_UNIMPLEMENTED);
    v4l2_format fmt{};
    fmt.type = CAPTURE;
    checked(fd_, VIDIOC_G_FMT, &fmt, "G_FMT CAPTURE");
    unsigned pixel_format = fourcc_ == VA_FOURCC_P010 ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
    fmt.fmt.pix_mp.pixelformat = pixel_format;
    checked(fd_, VIDIOC_S_FMT, &fmt, "S_FMT CAPTURE");
    check(fmt.fmt.pix_mp.pixelformat == pixel_format && fmt.fmt.pix_mp.num_planes == 1,
          "unsupported CAPTURE layout");
    v4l2_control minimum{};
    minimum.id = V4L2_CID_MIN_BUFFERS_FOR_CAPTURE;
    checked(fd_, VIDIOC_G_CTRL, &minimum, "G_CTRL minimum capture buffers");
    // VA clients can retain output in reference/reorder/renderer queues. Treat
    // their pool sizes as hints: at 8K, blindly reserving 32+ buffers can exhaust
    // Iris's IOVA space before STREAMON allocates the internal buffers.
    unsigned effective_pref = preferred_pool_size_;
    if (downstream_vidc_)
        effective_pref = downstream_capture_pool_pref(
            preferred_pool_size_, static_cast<unsigned>(minimum.value), dpb_hint_);
    unsigned count =
        capture_pool_size(effective_pref, minimum.value, fmt.fmt.pix_mp.plane_fmt[0].sizeimage);
    if (downstream_vidc_) {
        unsigned max_pool = 32u;
        unsigned env_max = 0;
        unsigned min_allowed = std::min(32u, static_cast<unsigned>(minimum.value) + 4u);
        if (parse_env_u32("IRIS_VAAPI_CAPTURE_POOL_MAX", env_max)) {
            if (env_max < min_allowed || env_max > 32u) {
                std::fprintf(
                    stderr,
                    "iris-vaapi: ignoring IRIS_VAAPI_CAPTURE_POOL_MAX=%u (valid [%u..32])\n",
                    env_max, min_allowed);
            } else {
                max_pool = env_max;
            }
        }
        count = std::min(count, max_pool);
    }
    trace("CAPTURE pool preferred=%u target=%u firmware-min=%d bytes-per-buffer=%u", effective_pref,
          count, minimum.value, fmt.fmt.pix_mp.plane_fmt[0].sizeimage);
    allocate(CAPTURE, count, capture_);
    check(capture_.size() >= count,
          "CAPTURE pool too small; apply the Iris gen2 capture-pool kernel patch",
          VA_STATUS_ERROR_ALLOCATION_FAILED);
    for (auto &m : capture_) {
        m->stride = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
        m->storage_height = fmt.fmt.pix_mp.height;
        m->width = fmt.fmt.pix_mp.width;
        m->height = fmt.fmt.pix_mp.height;
        m->fourcc = fourcc_;
    }
    requeue();
    unsigned type = CAPTURE;
    checked(fd_, VIDIOC_STREAMON, &type, "STREAMON CAPTURE");
    capture_on_ = true;
    source_change_ = false;
    trace("CAPTURE %ux%u pitch=%u count=%zu", fmt.fmt.pix_mp.width, fmt.fmt.pix_mp.height,
          fmt.fmt.pix_mp.plane_fmt[0].bytesperline, capture_.size());
}
void Decoder::requeue() {
    if (last_)
        return;
    for (auto &m : capture_) {
        if (!m->queued && m.use_count() == 1) {
            QueueBuffer q(CAPTURE, m->index);
            q.plane.length = m->size;
            checked(fd_, VIDIOC_QBUF, &q.buffer, "QBUF CAPTURE");
            m->queued = true;
        }
    }
}
void Decoder::recover_picture(uint64_t token) {
    auto it = pending_.find(token);
    if (it == pending_.end())
        return; // The other queue may already have completed this picture.
    auto surface = it->second;
    surface->status = VA_STATUS_ERROR_DECODING_ERROR;
    try {
        // CAPTURE storage can still be a firmware reference. Replace only the
        // client-visible image, keeping previously exported/imported storage.
        auto memory = surface->persistent_export
                          ? surface->memory
                          : allocate_surface(render_fd_, surface->width, surface->height, fourcc_);
        check(bool(memory), "persistent surface lost its storage");
        fill_neutral_surface(*memory, surface->width, surface->height);
        surface->memory = memory;
        surface->status = VA_STATUS_SUCCESS;
        std::fprintf(stderr, "iris-vaapi: replaced damaged picture token=%llu with neutral gray\n",
                     (unsigned long long)token);
    } catch (const Error &e) {
        surface->status = e.status;
    } catch (const std::bad_alloc &) {
        surface->status = VA_STATUS_ERROR_ALLOCATION_FAILED;
    }
    surface->pending = false;
    pending_.erase(it);
    trace("completed damaged token=%llu status=%#x", (unsigned long long)token,
          unsigned(surface->status));
}
void Decoder::pump(int timeout_ms, bool check_events) {
    check(failure_ == VA_STATUS_SUCCESS, "decoder session has failed", failure_);
    requeue();
    auto drain_events = [&]() {
        for (;;) {
            v4l2_event event{};
            if (call(fd_, VIDIOC_DQEVENT, &event) < 0) {
                check(errno == EAGAIN || errno == ENOENT, "DQEVENT failed");
                break;
            }
            if (event.type == V4L2_EVENT_SOURCE_CHANGE)
                source_change_ = true;
        }
    };
    bool has_pri = check_events || !capture_on_;
    if (timeout_ms) {
        pollfd p{fd_, POLLIN | POLLPRI | POLLOUT, 0};
        int ret;
        do {
            ret = poll(&p, 1, timeout_ms);
        } while (ret < 0 && errno == EINTR);
        check(ret >= 0 && !(p.revents & POLLNVAL), "poll Iris failed");
        if (p.revents & POLLPRI)
            has_pri = true;
    }
    if (has_pri)
        drain_events();
    if (source_change_ && !capture_on_) {
        try {
            configure_capture();
        } catch (const Error &e) {
            // STREAMON failure can leave the kernel session unusable. Close it
            // and complete pending surfaces instead of retrying S_FMT forever.
            fail(e.status);
            throw;
        } catch (...) {
            fail(VA_STATUS_ERROR_ALLOCATION_FAILED);
            throw;
        }
    }
    for (;;) {
        QueueBuffer q(OUTPUT);
        if (call(fd_, VIDIOC_DQBUF, &q.buffer) < 0) {
            check(errno == EAGAIN, "DQBUF OUTPUT failed");
            break;
        }
        check(q.buffer.index < output_.size(), "invalid OUTPUT index");
        output_[q.buffer.index]->queued = false;
        if (q.buffer.flags & V4L2_BUF_FLAG_ERROR) {
            uint64_t token =
                uint64_t(q.buffer.timestamp.tv_sec) * 1000000 + q.buffer.timestamp.tv_usec;
            recover_picture(token);
        }
    }
    if (!capture_on_ || last_)
        return;
    for (;;) {
        QueueBuffer q(CAPTURE);
        if (call(fd_, VIDIOC_DQBUF, &q.buffer) < 0) {
            int err = errno;
            if (err == EPIPE)
                drain_events();
            errno = err;
            check(err == EAGAIN || err == EPIPE, "DQBUF CAPTURE failed");
            break;
        }
        check(q.buffer.index < capture_.size(), "invalid CAPTURE index");
        auto &m = capture_[q.buffer.index];
        m->queued = false;
        trace("CAPTURE index=%u used=%u offset=%u ts=%lld:%lld flags=%x", q.buffer.index,
              q.plane.bytesused, q.plane.data_offset, (long long)q.buffer.timestamp.tv_sec,
              (long long)q.buffer.timestamp.tv_usec, q.buffer.flags);
        uint64_t token = uint64_t(q.buffer.timestamp.tv_sec) * 1000000 + q.buffer.timestamp.tv_usec;
        if (q.buffer.flags & V4L2_BUF_FLAG_ERROR) {
            // An empty error buffer still completes the picture identified by
            // its timestamp. Older kernels clear it; do not guess that frame.
            recover_picture(token);
        } else if (q.plane.bytesused > q.plane.data_offset) {
            auto it = pending_.find(token);
            check(token && token < next_token_, "unmatched CAPTURE timestamp",
                  VA_STATUS_ERROR_DECODING_ERROR);
            if (it == pending_.end()) {
                // OUTPUT may have reported an error before CAPTURE returned.
                trace("discarding completed token=%llu", (unsigned long long)token);
            } else {
                auto surface = it->second;
                m->data_offset = q.plane.data_offset;
                surface->status = VA_STATUS_SUCCESS;
                if (surface->persistent_export) {
                    // Keep the fd/offset/pitch which the client already imported.
                    // CAPTURE selection is owned by the stateful decoder, not VA.
                    try {
                        check(bool(surface->memory), "persistent export lost its storage");
                        copier_.copy(surface->memory, m, surface->width, surface->height);
                    } catch (const Error &e) {
                        surface->status = e.status;
                        surface->pending = false;
                        pending_.erase(it);
                        throw;
                    }
                } else {
                    surface->memory = m;
                }
                surface->pending = false;
                trace("decoded token=%llu capture=%u flags=%x", (unsigned long long)token,
                      q.buffer.index, q.buffer.flags);
                pending_.erase(it);
            }
        }
        if (q.buffer.flags & V4L2_BUF_FLAG_LAST) {
            last_ = true;
            drain_events();
            break;
        }
    }
    check(!source_change_, "in-context dynamic resolution change not yet implemented",
          VA_STATUS_ERROR_UNIMPLEMENTED);
}
void Decoder::submit(const std::vector<uint8_t> &bytes, const std::shared_ptr<Surface> &surface,
                     unsigned dpb_hint) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!capture_on_ && dpb_hint)
        dpb_hint_ = std::max(dpb_hint_, dpb_hint);
    // VLC allocates its renderer pool before creating the FFmpeg context,
    // which can pass zero render targets to VA. Preserve the allocation hint
    // on each surface as a preference, subject to the CAPTURE memory budget.
    if (!capture_on_) {
        unsigned cap_limit = downstream_vidc_ ? 32u : 64u;
        unsigned extra = downstream_vidc_ ? 2u : 4u;
        if (downstream_vidc_ && surface->allocation_count > cap_limit)
            std::fprintf(
                stderr,
                "iris-vaapi: client surface pool %u exceeds downstream 32-buffer VB2 limit\n",
                surface->allocation_count);
        preferred_pool_size_ =
            std::min(cap_limit, std::max(preferred_pool_size_, surface->allocation_count + extra));
    }
    pump(0);
    auto start = std::chrono::steady_clock::now();
    std::shared_ptr<Memory> slot;
    while (!slot) {
        for (auto &m : output_)
            if (!m->queued) {
                slot = m;
                break;
            }
        if (slot)
            break;
        check(!expired(start), "OUTPUT queue timeout", VA_STATUS_ERROR_TIMEDOUT);
        pump(20);
    }
    check(!bytes.empty() && bytes.size() <= slot->size, "compressed picture too large",
          VA_STATUS_ERROR_INVALID_BUFFER);
    std::memcpy(slot->mapping, bytes.data(), bytes.size());
    if (dump_) {
        fwrite(bytes.data(), 1, bytes.size(), dump_);
        fflush(dump_);
    }
    uint64_t token = next_token_;
    QueueBuffer q(OUTPUT, slot->index);
    q.plane.bytesused = bytes.size();
    q.plane.length = slot->size;
    q.buffer.timestamp.tv_sec = token / 1000000;
    q.buffer.timestamp.tv_usec = token % 1000000;
    checked(fd_, VIDIOC_QBUF, &q.buffer, "QBUF OUTPUT");
    ++next_token_;
    slot->queued = true;
    surface->pending = true;
    surface->token = token;
    surface->status = VA_STATUS_SUCCESS;
    pending_[token] = surface;
    trace("submit token=%llu bytes=%zu", (unsigned long long)token, bytes.size());
    if (!capture_on_) {
        try {
            while (!capture_on_) {
                check(!expired(start), "initial SOURCE_CHANGE timeout", VA_STATUS_ERROR_TIMEDOUT);
                pump(20);
            }
        } catch (const Error &e) {
            fail(e.status);
            throw;
        }
    }
}
void Decoder::refresh() {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (lock.owns_lock() && failure_ == VA_STATUS_SUCCESS)
        pump(0, true);
}
void Decoder::finish() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failure_ != VA_STATUS_SUCCESS)
        return;
    auto start = std::chrono::steady_clock::now();
    while (!pending_.empty()) {
        check(!expired(start), "pending pictures at context destruction", VA_STATUS_ERROR_TIMEDOUT);
        pump(20);
    }
}
void Decoder::sync(const std::shared_ptr<Surface> &surface) {
    std::unique_lock<std::mutex> lock(mutex_);
    pump(0);
    auto start = std::chrono::steady_clock::now();
    while (surface->pending) {
        if (expired(start)) {
            unsigned queued = 0, retained = 0;
            for (auto &m : capture_) {
                queued += m->queued;
                retained += m.use_count() > 1;
            }
            trace("sync timeout token=%llu pending=%zu capture=%zu queued=%u retained=%u",
                  (unsigned long long)surface->token, pending_.size(), capture_.size(), queued,
                  retained);
            throw Error(VA_STATUS_ERROR_TIMEDOUT, "surface sync timeout");
        }
        // Decode-order output makes each submitted picture independently
        // synchronizable. Never issue STOP based on an idle-time heuristic:
        // vaSyncSurface is not an end-of-stream notification.
        pollfd p{fd_, POLLIN | POLLPRI, 0};
        lock.unlock();
        poll(&p, 1, 10);
        lock.lock();
        pump(0, (p.revents & POLLPRI) != 0);
        check(!last_ || !surface->pending, "surface missing at LAST",
              VA_STATUS_ERROR_DECODING_ERROR);
    }
    if (surface->status != VA_STATUS_SUCCESS)
        throw Error(surface->status, "surface decode failed");
}
} // namespace irisva
