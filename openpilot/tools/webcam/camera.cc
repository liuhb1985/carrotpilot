#include "camera.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
}

#include <libavutil/dict.h>
#include <immintrin.h>
#include <cstdlib>

#include "common/params.h"

#define COUNT_VIDEOS (60*7)


namespace {

bool decode_mjpeg_to_nv12(const void* mjpeg_data, size_t mjpeg_size,
                          std::vector<uint8_t>& nv12, int width, int height) {
  if (mjpeg_data == nullptr || mjpeg_size == 0 || width <= 0 || height <= 0) {
    return false;
  }

  const size_t y_size = static_cast<size_t>(width) * height;
  nv12.resize(y_size * 3 / 2);

  int ret = libyuv::MJPGToNV12((const uint8_t*)mjpeg_data, mjpeg_size,
                               nv12.data(), width,
                               nv12.data() + y_size, width,
                               width, height, width, height);
  if (ret != 0) {
    std::cerr << "[READING-LOOP] MJPGToNV12 failed (ret=" << ret << ")" << std::endl;
    return false;
  }
  return true;
}

}  // namespace

CameraConfig::~CameraConfig() = default;

uint64_t camera::get_latest_sof() {
  std::lock_guard<std::mutex> lk(m_mutex);
  if (!m_slots.empty()) {
    const size_t latest = (m_producer_idx + m_slots.size() - 1) % m_slots.size();
    if (m_slots[latest].sof != 0) {
      return m_slots[latest].sof;
    }
  }
  return m_frame_sof;
}

bool camera::consume_frame(FrameSlot& out) {
  std::lock_guard<std::mutex> lk(m_mutex);
  if (m_slots.empty()) {
    return false;
  }
  if (m_producer_idx != m_consumer_idx) {
    out = m_slots[m_consumer_idx];
    m_last_frame = out;
    m_consumer_idx = (m_consumer_idx + 1) % m_slots.size();
    return true;
  }
  // Runner and capture run at the same nominal rate. When no new capture has
  // landed yet, republish the last frame with its original SOF/EOF instead of
  // leaving a frame_id gap (a gap would mark cameraOdometry invalid).
  if (m_last_frame.yuv.empty()) {
    return false;
  }
  out = m_last_frame;
  return true;
}

camera::camera(const char* device, const char* type, int width, int height, int fps, const std::string& output_prefix)
      : m_device(device), m_type(type), m_width(width), m_height(height),
      m_actual_width(width), m_actual_height(height),
      m_fps(fps), m_output_prefix(output_prefix), m_frame_sof(0), m_frame_eof(0),
      m_current_exposure(0) {

    // Binary keeps the mmap buffer count in CameraUSB::m_buf_count; expose it
    // here as CAMERA_BUFFER_COUNT (2..16) for USB camera tuning.
    const char* buf_env = std::getenv("CAMERA_BUFFER_COUNT");
    if (buf_env != nullptr && buf_env[0] != '\0') {
      const int requested = std::atoi(buf_env);
      if (requested >= 2 && requested <= 16) {
        m_buf_count = requested;
      }
    }

    if (m_type == "roadCameraState") {
        m_type_vision = VISION_STREAM_ROAD;
    } else if (m_type == "driverCameraState") {
        m_type_vision = VISION_STREAM_DRIVER;
    } else {
        m_type_vision = VISION_STREAM_WIDE_ROAD;
    }
}

camera::~camera() {
}

// open camera
int camera::open_camera(const char* device) {
    m_fd = open(device, O_RDWR);

    if (m_fd == -1) {
        std::cerr << "[CAMERA] Failed to open device: " << device
                  << " (errno=" << errno << ": " << strerror(errno) << ")" << std::endl;
        std::cerr << "[WARN] Camera device not found, skipping: " << device << std::endl;
        return -1;
    }
    std::cout << "[CAMERA] Device: " << device << std::endl;

    v4l2_capability cap = {};
    if (ioctl(m_fd, VIDIOC_QUERYCAP, &cap) == -1) {
        std::cerr << "[CAMERA] VIDIOC_QUERYCAP failed: " << strerror(errno) << std::endl;
        close_camera();
        return -1;
    }
    if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) &&
        !(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE)) {
        std::cerr << "[CAMERA] Device does not support video capture" << std::endl;
        close_camera();
        return -1;
    }
    if (!(cap.capabilities & V4L2_CAP_STREAMING)) {
        std::cerr << "[CAMERA] Device does not support streaming I/O" << std::endl;
        close_camera();
        return -1;
    }

    m_v4l2_buf_type = (cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE)
      ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_CAPTURE;

    return m_fd;
}

// set camera format
bool camera::set_camera_format(int fd, int width, int height, uint32_t pixel_format) {
    v4l2_format format = {};
    format.type = m_v4l2_buf_type;

    if (is_mplane()) {
        format.fmt.pix_mp.width = width;
        format.fmt.pix_mp.height = height;
        format.fmt.pix_mp.pixelformat = pixel_format;
        format.fmt.pix_mp.field = V4L2_FIELD_ANY;
        format.fmt.pix_mp.num_planes = 1;
    } else {
        format.fmt.pix.width = width;
        format.fmt.pix.height = height;
        format.fmt.pix.pixelformat = pixel_format;
        format.fmt.pix.field = V4L2_FIELD_ANY;
    }

    if (ioctl(fd, VIDIOC_S_FMT, &format) == -1) {
        std::cerr << "[CAMERA] VIDIOC_S_FMT failed: " << strerror(errno) << std::endl;
        return false;
    }

    uint32_t actual_pixelformat = pixel_format;
    if (is_mplane()) {
        actual_pixelformat = format.fmt.pix_mp.pixelformat;
        m_actual_width = format.fmt.pix_mp.width;
        m_actual_height = format.fmt.pix_mp.height;
        m_plane_sizes.resize(format.fmt.pix_mp.num_planes);
        for (uint32_t i = 0; i < format.fmt.pix_mp.num_planes; ++i) {
            m_plane_sizes[i] = format.fmt.pix_mp.plane_fmt[i].sizeimage;
        }
    } else {
        actual_pixelformat = format.fmt.pix.pixelformat;
        m_actual_width = format.fmt.pix.width;
        m_actual_height = format.fmt.pix.height;
    }

    if (actual_pixelformat != pixel_format) {
        char fourcc[5] = {};
        memcpy(fourcc, &actual_pixelformat, 4);
        std::cerr << "[CAMERA] Device does not support MJPEG! Got: " << fourcc << std::endl;
        return false;
    }
    if (m_actual_width != static_cast<uint32_t>(width) ||
        m_actual_height != static_cast<uint32_t>(height)) {
        std::cout << "[CAMERA] Resolution adjusted: " << m_actual_width
                  << "x" << m_actual_height << std::endl;
        // decode 使用 m_width/m_height，必须与 V4L2 协商结果一致
        m_width = m_actual_width;
        m_height = m_actual_height;
    }
    return true;
}

// set fps
bool camera::set_frame_rate(int fd, int fps) {
    v4l2_streamparm parm = {};
    parm.type = m_v4l2_buf_type;
    if (ioctl(fd, VIDIOC_G_PARM, &parm) == -1) {
        std::cerr << "Failed to get param" << std::endl;
        return false;
    }
    if (!(parm.parm.capture.capability & V4L2_CAP_TIMEPERFRAME)) {
        std::cerr << "Failed to set fps" << std::endl;
        return false;
    }
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = fps;
    if (ioctl(fd, VIDIOC_S_PARM, &parm) == -1) {
        std::cerr << "[CAMERA] VIDIOC_S_PARM failed: " << strerror(errno) << std::endl;
        return false;
    }
    if (ioctl(fd, VIDIOC_G_PARM, &parm) != -1) {
        int set_fps = parm.parm.capture.timeperframe.denominator / parm.parm.capture.timeperframe.numerator;
        std::cout << "[CAMERA] Framerate: " << set_fps << std::endl;
    }

    return true;
}

static int read_param_int_or(const char* key, int fallback) {
  const std::string v = Params().get(key);
  if (v.empty()) return fallback;
  char* end = nullptr;
  long parsed = std::strtol(v.c_str(), &end, 10);
  return (end && *end == '\0') ? static_cast<int>(parsed) : fallback;
}

bool camera::set_exposure(int fd, int value) {
    // CameraDebugExpTime / CameraDebugExpGain: 0 (or unset) keeps the defaults.
    const int exp_time = read_param_int_or("CameraDebugExpTime", value);
    const int gain = read_param_int_or("CameraDebugExpGain", 64);

    v4l2_control ctrl = {};
    ctrl.id = V4L2_EXPOSURE_AUTO;
    ctrl.value = V4L2_EXPOSURE_MANUAL;
    if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) == -1) {
        std::cerr << "[CAMERA] Failed to set exposure" << std::endl;
    }

    ctrl.id = V4L2_CID_EXPOSURE_ABSOLUTE;
    ctrl.value = exp_time;
    if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) == -1){
        std::cerr << "[CAMERA] Failed to set exposure time" << std::endl;
        return false;
    }

    ctrl.id = V4L2_CID_GAIN;
    ctrl.value = gain;
    if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) == -1){
        std::cerr << "[CAMERA] Failed to set gain" << std::endl;
        return false;
    }

    return true;
}

// init buffer
bool camera::init_buffer(int fd) {
    if (!request_buffers(fd) || !map_and_queue_buffers(fd)) {
        close(fd);
        return false;
    }
    return true;
}

bool camera::request_buffers(int fd) {
    v4l2_requestbuffers req = {};
    req.type = m_v4l2_buf_type;
    req.memory = V4L2_MEMORY_MMAP;
    req.count = static_cast<uint32_t>(m_buf_count);

    if (ioctl(fd, VIDIOC_REQBUFS, &req) == -1) {
        std::cerr << "[CAMERA] VIDIOC_REQBUFS failed: " << strerror(errno) << std::endl;
        return false;
    }
    m_buf_count = static_cast<int>(req.count);
    std::cout << "[CAMERA] V4L2 buffers allocated: " << m_buf_count << std::endl;
    return true;
}

bool camera::map_and_queue_buffers(int fd) {
    m_buffers.clear();
    m_buffer_sizes.clear();
    m_plane_sizes.clear();
    m_mmap_plane_lengths.clear();

    for (int i = 0; i < m_buf_count; ++i) {
        v4l2_buffer buf = {};
        buf.type = m_v4l2_buf_type;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = static_cast<uint32_t>(i);

        std::vector<v4l2_plane> planes;
        if (is_mplane()) {
            planes.resize(VIDEO_MAX_PLANES);
            buf.m.planes = planes.data();
            buf.length = VIDEO_MAX_PLANES;
        }

        if (ioctl(fd, VIDIOC_QUERYBUF, &buf) == -1) {
            std::cerr << "[CAMERA] VIDIOC_QUERYBUF failed for buf " << i << std::endl;
            return false;
        }

        if (is_mplane()) {
            for (uint32_t plane = 0; plane < buf.length; ++plane) {
                if (planes[plane].length == 0) {
                    continue;
                }
                void* addr = mmap(nullptr, planes[plane].length, PROT_READ | PROT_WRITE,
                                  MAP_SHARED, fd, planes[plane].m.mem_offset);
                if (addr == MAP_FAILED) {
                    std::cerr << "[CAMERA] mmap failed for buf " << i << " plane " << plane << std::endl;
                    return false;
                }
                m_buffers.push_back(addr);
                m_mmap_plane_lengths.push_back(planes[plane].length);
                m_plane_sizes.push_back(planes[plane].length);
            }
        } else {
            void* addr = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, buf.m.offset);
            if (addr == MAP_FAILED) {
                std::cerr << "[CAMERA] mmap failed for buf " << i << std::endl;
                return false;
            }
            m_buffers.push_back(addr);
            m_buffer_sizes.push_back(buf.length);
        }

        if (ioctl(fd, VIDIOC_QBUF, &buf) == -1) {
            std::cerr << "[CAMERA] VIDIOC_QBUF failed for buf " << i << std::endl;
            return false;
        }
    }
    return true;
}

// init mmap kept for source compatibility; delegates to the binary-style path.
bool camera::init_mmap(int fd, std::vector<void*>& buffers, std::vector<size_t>& buffer_sizes) {
    if (!request_buffers(fd) || !map_and_queue_buffers(fd)) {
        return false;
    }
    buffers = m_buffers;
    buffer_sizes = m_buffer_sizes;
    return true;
}

// start capture
bool camera::start_capture(int fd) {
    v4l2_buf_type type = m_v4l2_buf_type;
    if (ioctl(fd, VIDIOC_STREAMON, &type) == -1) {
        std::cerr << "[CAMERA] VIDIOC_STREAMON failed: " << strerror(errno) << std::endl;
        return false;
    }
    std::cout << "[CAMERA] Stream ON" << std::endl;
    return true;
}

bool camera::read_frame(std::vector<void*>& buffers, std::vector<size_t>& buffer_sizes, void*& out_data, size_t& out_size) {
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(m_fd, &fds);
    timeval tv = {0, 200000};
    int ready = select(m_fd + 1, &fds, nullptr, nullptr, &tv);
    if (ready < 0) {
        if (errno != EINTR) {
            std::cerr << "[READING-LOOP] select failed: " << strerror(errno) << std::endl;
        }
        return false;
    }
    if (ready == 0) {
        return false;
    }

    v4l2_buffer buf = {};
    buf.type = m_v4l2_buf_type;
    buf.memory = V4L2_MEMORY_MMAP;
    std::vector<v4l2_plane> planes;
    if (is_mplane()) {
        planes.resize(VIDEO_MAX_PLANES);
        buf.m.planes = planes.data();
        buf.length = VIDEO_MAX_PLANES;
    }

    if (ioctl(m_fd, VIDIOC_DQBUF, &buf) == -1) {
        static int err_count = 0;
        if (err_count++ % 60 == 0) {
            std::cerr << "[READING-LOOP] VIDIOC_DQBUF failed: " << strerror(errno) << std::endl;
        }
        usleep(10000);
        return false;
    }

    const uint32_t index = buf.index;
    if (is_mplane()) {
        // MJPEG multi-plane devices keep the compressed frame in plane 0.
        // The mmap list is flat across buffers/planes; use the same plane
        // layout that map_and_queue_buffers recorded.
        const size_t planes_per_buf = m_buf_count > 0 ? m_buffers.size() / m_buf_count : 1;
        const size_t slot = static_cast<size_t>(index) * planes_per_buf;
        if (slot >= m_buffers.size() || planes[0].bytesused == 0) {
            if (ioctl(m_fd, VIDIOC_QBUF, &buf) == -1) {
                std::cerr << "[READING-LOOP] VIDIOC_QBUF failed: " << strerror(errno) << std::endl;
            }
            return false;
        }
        out_data = m_buffers[slot];
        out_size = planes[0].bytesused;
    } else {
        if (index >= buffers.size()) {
            if (ioctl(m_fd, VIDIOC_QBUF, &buf) == -1) {
                std::cerr << "[READING-LOOP] VIDIOC_QBUF failed: " << strerror(errno) << std::endl;
            }
            return false;
        }
        out_data = buffers[index];
        out_size = buf.bytesused;
    }

    if (ioctl(m_fd, VIDIOC_QBUF, &buf) == -1) {
        std::cerr << "[READING-LOOP] VIDIOC_QBUF failed: " << strerror(errno) << std::endl;
        return false;
    }

    return true;
}

// reading loop from camera
void camera::reading_loop(int fd) {
    (void)fd;
    auto start = nanos_since_boot();
    int count_empty = 0;
    int consecutive_failures = 0;
    std::cout << "[INFO] Starting reading_loop for " << m_type << std::endl;

    m_yuv_data.resize(static_cast<size_t>(m_width) * m_height * 3 / 2);
    std::vector<uint8_t> nv12_data;
    nv12_data.resize(static_cast<size_t>(m_width) * m_height * 3 / 2);

    auto reinitialize = [&]() -> bool {
        std::cerr << "[READING-LOOP] Too many failures, reinitializing " << m_type << std::endl;
        close_camera();
        if (!init_cam()) {
            std::cerr << "[READING-LOOP] Reinitialization failed for " << m_type << std::endl;
            return false;
        }
        std::cout << "[READING-LOOP] Reinitialized successfully " << m_type << std::endl;
        return true;
    };

    while (!m_do_exit) {
        void* mjpeg_data = nullptr;
        size_t mjpeg_size = 0;

        if (!read_frame(m_buffers, m_buffer_sizes, mjpeg_data, mjpeg_size)) {
            if (++consecutive_failures > 30 && !reinitialize()) {
                exit(-2);
            }
            continue;
        }

        auto frame_sof = nanos_since_boot();
        if (!decode_mjpeg_to_nv12(mjpeg_data, mjpeg_size, nv12_data, m_width, m_height)) {
            std::cerr << "[READING-LOOP] Decode failed for " << m_type
                      << " count_empty=" << ++count_empty
                      << " mjpeg_size=" << mjpeg_size << std::endl;
            if (++consecutive_failures > 30 && !reinitialize()) {
                exit(-2);
            }
            continue;
        }
        count_empty = 0;
        consecutive_failures = 0;
        auto frame_eof = nanos_since_boot();

        {
            std::lock_guard<std::mutex> lk(m_mutex);
            m_frame_sof = frame_sof;
            m_frame_eof = frame_eof;
            if (nv12_data.size() != m_yuv_data.size()) {
                m_yuv_data.resize(nv12_data.size());
            }
            memcpy(m_yuv_data.data(), nv12_data.data(), nv12_data.size());
            m_mjpeg_data.assign(static_cast<const uint8_t*>(mjpeg_data),
                                static_cast<const uint8_t*>(mjpeg_data) + mjpeg_size);

            // Store yuv + mjpeg + sof + eof as one frame, matching the
            // shipped binary's FrameSlot ring. If the consumer has not read
            // the oldest slot, drop it and reuse it rather than blocking.
            if (m_slots.empty()) {
                continue;
            }
            FrameSlot& slot = m_slots[m_producer_idx];
            slot.yuv = nv12_data;
            slot.mjpeg.assign(static_cast<const uint8_t*>(mjpeg_data),
                              static_cast<const uint8_t*>(mjpeg_data) + mjpeg_size);
            slot.sof = frame_sof;
            slot.eof = frame_eof;
            m_producer_idx = (m_producer_idx + 1) % m_slots.size();
            if (m_producer_idx == m_consumer_idx) {
                m_consumer_idx = (m_consumer_idx + 1) % m_slots.size();
            }
        }
        // FPS (requested/actual) accounting, matching the shipped binary.
        m_fps_frame_count++;
        const uint64_t fps_now = nanos_since_boot();
        if (m_fps_last_time == 0) {
            m_fps_last_time = fps_now;
        }
        const uint64_t fps_elapsed = fps_now - m_fps_last_time;
        if (fps_elapsed >= 1000000000ULL) {
            m_actual_fps = static_cast<uint32_t>(
                (m_fps_frame_count * 1000000000ULL + fps_elapsed / 2) / fps_elapsed);
            std::cout << "[FPS] " << m_type << " FPS (requested:" << m_fps
                      << ", actual:" << m_actual_fps << ")" << std::endl;
            m_fps_frame_count = 0;
            m_fps_last_time = fps_now;
        }

        auto tm = nanos_since_boot() - start;
        if (tm / (1000 * 1000) >= 1000) {
            start = nanos_since_boot();
        }

        if (m_output_prefix != "") {
            std::vector<uint8_t> mjpeg_data_copy(mjpeg_size);
            memcpy(mjpeg_data_copy.data(), mjpeg_data, mjpeg_size);
            m_frame_queue.push(std::move(mjpeg_data_copy));
        }

        // No extra sleep: read_frame() blocks on select(), so both camera
        // threads publish SOF at the actual V4L2 frame arrival without
        // accumulating an artificial phase offset between road and wide.
    }
    std::cout << "[READING-LOOP] Exiting for " << m_type << std::endl;
}

// Send yuv
void camera::send_yuv(uint32_t frame_id, VisionIpcServer &vipc_server, PubMaster &pm,
                      DashcamRecorder *dashcam, const DashcamOverlayInfo &overlay,
                      bool use_wide_cam, unsigned long timestamp) {
  FrameSlot frame;
  if (!consume_frame(frame) || frame.yuv.empty()) {
    // No capture has completed yet; nothing can be published with a valid
    // SOF/EOF pair.
    static int count_err = 0;
    if (++count_err <= 30) {
      std::cerr << "[SEND-YUV] No new frame for " << m_type << std::endl;
    }
    return;
  }

  auto cur_yuv_buf = vipc_server.get_buffer(m_type_vision);
  if (cur_yuv_buf == nullptr) {
    std::cerr << "[SEND-YUV] Failed to get VIPC buffer for " << m_type << std::endl;
    return;
  }
  cur_yuv_buf->set_frame_id(frame_id);

  // Shipped binary semantics: fall back to the camera's latest SOF so both
  // streams always publish a non-zero, same-clock timestamp pair.
  const uint64_t timestamp_sof = frame.sof ? frame.sof : static_cast<uint64_t>(timestamp);
  const uint64_t timestamp_eof = frame.eof ? frame.eof : timestamp_sof;
  memcpy(cur_yuv_buf->addr, frame.yuv.data(), frame.yuv.size());

  const bool dashcam_source = use_wide_cam
    ? (m_type_vision == VISION_STREAM_WIDE_ROAD)
    : (m_type_vision == VISION_STREAM_ROAD);
  if (dashcam != nullptr && dashcam_source && !frame.mjpeg.empty()) {
    dashcam->write_frame(frame.mjpeg.data(), frame.mjpeg.size(), timestamp_sof, overlay);
  }

  VisionIpcBufExtra extra = {frame_id, timestamp_sof, timestamp_eof};
  vipc_server.send(cur_yuv_buf, &extra, false);

  const float processing_time = (timestamp_eof > timestamp_sof)
    ? static_cast<float>(timestamp_eof - timestamp_sof) / 1000000.0f : 0.0f;
  MessageBuilder msg;
  if (VISION_STREAM_ROAD == m_type_vision) {
    auto cam_s = msg.initEvent().initRoadCameraState();
    cam_s.setFrameId(frame_id);
    cam_s.setTimestampSof(timestamp_sof);
    cam_s.setTimestampEof(timestamp_eof);
    cam_s.setProcessingTime(processing_time);
    std::vector<float> data = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    cam_s.setTransform(kj::ArrayPtr<const float>(data.data(), data.size()));
  } else if (VISION_STREAM_WIDE_ROAD == m_type_vision) {
    auto cam_s = msg.initEvent().initWideRoadCameraState();
    cam_s.setFrameId(frame_id);
    cam_s.setTimestampSof(timestamp_sof);
    cam_s.setTimestampEof(timestamp_eof);
    cam_s.setProcessingTime(processing_time);
    std::vector<float> data = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    cam_s.setTransform(kj::ArrayPtr<const float>(data.data(), data.size()));
  }else {
    auto cam_s = msg.initEvent().initDriverCameraState();
    cam_s.setFrameId(frame_id);
    cam_s.setTimestampSof(timestamp_sof);
    cam_s.setTimestampEof(timestamp_eof);
    cam_s.setProcessingTime(processing_time);
    std::vector<float> data = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    cam_s.setTransform(kj::ArrayPtr<const float>(data.data(), data.size()));
  }

  pm.send(m_type.c_str(), msg);
}

void camera::saving_loop() {
    if (m_output_prefix == "") {
        return;
    }

    auto last_switch_time = std::chrono::steady_clock::now();
    int frame_count = 0;

    AVFormatContext* fmt_ctx = nullptr;
    AVPacket* pkt = nullptr;
    AVStream* stream = nullptr;
    AVCodecContext* codec_ctx = nullptr;

    // Initialize FFmpeg
    auto init_ffmpeg = [&](const std::string& filename) {
        // Clean up existing context
        if (fmt_ctx) {
            av_write_trailer(fmt_ctx);
            avio_closep(&fmt_ctx->pb);
            avformat_free_context(fmt_ctx);
            fmt_ctx = nullptr;
        }
        if (codec_ctx) {
            avcodec_free_context(&codec_ctx);
        }

        // Create output format context (using MP4 container)
        if (avformat_alloc_output_context2(&fmt_ctx, nullptr, "mp4", filename.c_str()) < 0) {
            std::cerr << "Failed to create " << filename << " file" << std::endl;
            return false;
        }

        // Find MJPEG encoder
        const AVCodec* codec = avcodec_find_encoder(AV_CODEC_ID_MJPEG);
        if (!codec) {
            std::cerr << "MJPEG encoder not found" << std::endl;
            return false;
        }

        // Create stream
        stream = avformat_new_stream(fmt_ctx, nullptr);
        if (!stream) {
            std::cerr << "Failed to create stream" << std::endl;
            return false;
        }

        // Create codec context
        codec_ctx = avcodec_alloc_context3(codec);
        if (!codec_ctx) {
            std::cerr << "Failed to allocate codec context" << std::endl;
            return false;
        }

        // Configure codec parameters
        codec_ctx->width = m_width;
        codec_ctx->height = m_height;
        codec_ctx->time_base = {1, 30}; // 30 FPS
        codec_ctx->pix_fmt = AV_PIX_FMT_YUVJ420P; // MJPEG uses YUVJ420P
        codec_ctx->framerate = {30, 1}; // Explicitly set framerate

        // Set JPEG quality
        AVDictionary* opts = nullptr;
        av_dict_set(&opts, "q:v", "1", 0); // JPEG quality (1-31, 5 is high compression with good quality)

        // Open encoder
        if (avcodec_open2(codec_ctx, codec, &opts) < 0) {
            std::cerr << "Failed to open MJPEG encoder" << std::endl;
            av_dict_free(&opts);
            avcodec_free_context(&codec_ctx);
            return false;
        }
        av_dict_free(&opts);

        // Set stream parameters
        stream->codecpar->codec_id = AV_CODEC_ID_MJPEG;
        stream->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
        stream->codecpar->width = m_width;
        stream->codecpar->height = m_height;
        stream->time_base = {1, 30};
        stream->r_frame_rate = {30, 1}; // Explicitly set stream framerate

        // Open output file
        if (avio_open(&fmt_ctx->pb, filename.c_str(), AVIO_FLAG_WRITE) < 0) {
            std::cerr << "Failed to create file " << filename << std::endl;
            avcodec_free_context(&codec_ctx);
            return false;
        }

        // Write file header
        if (avformat_write_header(fmt_ctx, nullptr) < 0) {
            std::cerr << "Failed to write header for " << filename << std::endl;
            avcodec_free_context(&codec_ctx);
            return false;
        }

        std::cout << "Successfully initialized FFmpeg for " << filename << std::endl;
        return true;
    };

    // Delete old video files
    auto manage_video_files = [&]() {
        const char* folder = m_output_prefix.c_str();
        DIR* dir = opendir(folder);
        if (!dir) {
            std::cerr << "Failed to open directory" << std::endl;
            return;
        }

        std::vector<std::pair<std::string, time_t>> files;
        struct dirent* entry;
        while ((entry = readdir(dir)) != nullptr) {
            std::string fname = entry->d_name;
            if (fname != "." && fname != "..") {
                std::string full_path = folder + fname;
                struct stat file_stat;
                if (stat(full_path.c_str(), &file_stat) != 0) {
                    std::cerr << "Failed to stat " << full_path << ": " << strerror(errno) << std::endl;
                    continue;
                }
                files.emplace_back(full_path, file_stat.st_mtime);
            }
        }
        closedir(dir);

        if (files.size() > COUNT_VIDEOS) {
            std::sort(files.begin(), files.end(),
              [](const auto& a, const auto& b) {
                  return a.second < b.second;
              });

            while (files.size() > COUNT_VIDEOS) {
                const std::string& oldest_file = files.front().first;
                if (remove(oldest_file.c_str()) == 0) {
                    std::cout << "Deleted old video file: " << oldest_file << std::endl;
                } else {
                    std::cerr << "Failed to delete " << oldest_file << ": " << strerror(errno) << std::endl;
                    auto ite = files.begin()+1;
                    if (files.end() != ite) {
                       remove(ite->first.c_str());
                       break;
                    }
                }
                files.erase(files.begin());
            }
        }
    };

    // Initialize packet
    pkt = av_packet_alloc();
    if (!pkt) {
        std::cerr << "Failed to allocate packet" << std::endl;
        return;
    }

    // Initialize video file
    auto now = std::chrono::system_clock::now();
    std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm* tm = std::localtime(&tt);
    char filename[50];
    snprintf(filename, sizeof(filename), "%s%s_%04d%02d%02d_%02d%02d.mp4",
             m_output_prefix.c_str(), m_type.c_str(), tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
             tm->tm_hour, tm->tm_min);
    if (!init_ffmpeg(filename)) {
        av_packet_free(&pkt);
        return;
    }

    // Start file management thread
    std::thread file_manager([&]() {
        while (!m_do_exit) {
            manage_video_files();
            std::this_thread::sleep_for(std::chrono::seconds(10)); // Run every 10 seconds
        }
    });
    file_manager.detach();

    const std::chrono::milliseconds frame_duration(1000 / 30); // 30 FPS
    auto next_frame_time = std::chrono::steady_clock::now();

    while (!m_do_exit) {
        // Fetch MJPEG data
        std::vector<uint8_t> mjpeg_data_copy;
        if (!m_frame_queue.pop(mjpeg_data_copy)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        auto current_time = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(current_time - last_switch_time).count();
        if (elapsed >= 60) {
            if (frame_count % 30 == 0) { // Log every second
                std::cout << "After " << frame_count << " frames, creating new video" << std::endl;
            }
            now = std::chrono::system_clock::now();
            tt = std::chrono::system_clock::to_time_t(now);
            tm = std::localtime(&tt);
            snprintf(filename, sizeof(filename), "%s%s_%04d%02d%02d_%02d%02d.mp4",
                     m_output_prefix.c_str(), m_type.c_str(), tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
                     tm->tm_hour, tm->tm_min);
            if (!init_ffmpeg(filename)) {
                break;
            }
            last_switch_time = current_time;
            frame_count = 0;
        }

        // Write MJPEG frame
        av_packet_unref(pkt);
        pkt->data = mjpeg_data_copy.data();
        pkt->size = mjpeg_data_copy.size();
        pkt->stream_index = stream->index;
        pkt->pts = av_rescale_q(frame_count, {1, 30}, stream->time_base);
        pkt->dts = pkt->pts;

        if (av_interleaved_write_frame(fmt_ctx, pkt) < 0) {
            std::cerr << "Failed to write frame" << std::endl;
            break;
        }
        frame_count++;

        next_frame_time += frame_duration;
        std::this_thread::sleep_until(next_frame_time);
    }

    // Clean up resources
    av_write_trailer(fmt_ctx);
    av_packet_free(&pkt);
    avio_closep(&fmt_ctx->pb);
    avcodec_free_context(&codec_ctx);
    avformat_free_context(fmt_ctx);
}

// close camera
void camera::close_camera() {
    if (m_fd < 0) return;

    v4l2_buf_type type = m_v4l2_buf_type;
    if (ioctl(m_fd, VIDIOC_STREAMOFF, &type) == -1) {
        std::cerr << "[CAMERA] VIDIOC_STREAMOFF failed: " << strerror(errno) << std::endl;
    } else {
        std::cout << "[CAMERA] Stream OFF" << std::endl;
    }
    for (size_t i = 0; i < m_buffers.size(); ++i) {
        const size_t length = i < m_mmap_plane_lengths.size()
          ? m_mmap_plane_lengths[i] : m_buffer_sizes[i];
        munmap(m_buffers[i], length);
    }
    m_buffers.clear();
    m_buffer_sizes.clear();
    m_mmap_plane_lengths.clear();
    m_plane_sizes.clear();

    close(m_fd);
    m_fd = -1;
}

bool camera::init_cam() {
  // Delegate to the binary-style lifecycle so the source path and the
  // CameraUSB-compatible API share one initialization sequence.
  return init(m_device, m_width, m_height, m_fps);
}

bool camera::run() {
    if (!init_cam()) {
        std::cerr << "[WARN] Failed to initialize camera: " << m_device << std::endl;
        std::cerr << "[WARN] Failed to start camera: " << m_device << std::endl;
        std::cerr << "No camera threads started, aborting" << std::endl;
        return false;
    }
    std::cout << "CameraUSB initialized: " << m_device << " (" << m_type << ") "
              << m_width << "x" << m_height << " @" << m_fps << "fps" << std::endl;

    // reading_loop
    std::cout << "[READING-LOOP] Started for " << m_type << std::endl;
    std::vector<std::thread> threads;
    threads.emplace_back(&camera::reading_loop, this, std::ref(m_fd));
    if (!m_output_prefix.empty()) {
      threads.emplace_back(&camera::saving_loop, this);
    }
    for (auto& t : threads) {
      t.detach();
    }

    std::cout << "[OK] Camera ready: " << m_type << std::endl;
    return true;
}

// ---- Binary CameraUSB-style lifecycle wrappers ----
bool camera::open_device(const char* device) {
  // open_camera() sets m_fd on success and closes/resets it on failure.
  return open_camera(device) >= 0;
}

bool camera::set_format(int width, int height) {
  return set_camera_format(m_fd, width, height, V4L2_PIX_FMT_MJPEG);
}

bool camera::set_framerate(int fps) {
  return set_frame_rate(m_fd, fps);
}

bool camera::request_buffers() {
  return request_buffers(m_fd);
}

bool camera::map_and_queue_buffers() {
  return map_and_queue_buffers(m_fd);
}

bool camera::stream_on() {
  return start_capture(m_fd);
}

bool camera::stream_off() {
  if (m_fd < 0) {
    return true;
  }
  v4l2_buf_type type = m_v4l2_buf_type;
  if (ioctl(m_fd, VIDIOC_STREAMOFF, &type) == -1) {
    std::cerr << "[CAMERA] VIDIOC_STREAMOFF failed: " << strerror(errno) << std::endl;
    return false;
  }
  return true;
}

bool camera::start() {
  return run();
}

void camera::stop() {
  m_do_exit = true;
  stream_off();
}

bool camera::init(const char* device, int width, int height, int fps) {
  // Mirrors CameraUSB::init(device, w, h, fps): full V4L2 setup without
  // spawning the reader thread, then let start()/run() launch it.
  if (!open_device(device)) {
    return false;
  }
  if (!set_format(width, height)) {
    close_camera();
    return false;
  }
  if (!set_framerate(fps)) {
    close_camera();
    return false;
  }
  if (!request_buffers() || !map_and_queue_buffers()) {
    close_camera();
    return false;
  }
  if (!stream_on()) {
    close_camera();
    return false;
  }
  {
    std::lock_guard<std::mutex> lk(m_mutex);
    m_slots.assign(m_buf_count, FrameSlot());
    m_last_frame = FrameSlot();
    m_producer_idx = 0;
    m_consumer_idx = 0;
  }

  // 仅在显式配置 CameraDebugExpTime / CameraDebugExpGain 时覆盖曝光，
  // 否则保留摄像头自动曝光，避免把曝光强制为 0。
  if (!Params().get("CameraDebugExpTime").empty() ||
      !Params().get("CameraDebugExpGain").empty()) {
    set_exposure(m_fd, read_param_int_or("CameraDebugExpTime", 100));
  }

  return true;
}

double camera::calculate_y_average (std::vector<uint8_t> &yuv_data, int width, int height) {
    const uint8_t * y_ptr = yuv_data.data();
    int y_size = width*height;
    double sum = 0.0;
    for (int i=0; i < y_size; i+=5) {
        sum += y_ptr[i];
        sum += y_ptr[i+1];
        sum += y_ptr[i+2];
        sum += y_ptr[i+3];
        sum += y_ptr[i+4];
    }

    return sum/y_size;
}

void camera::adjust_exposure(int fd, int min, int max) {
    return;
    double y_avg = calculate_y_average(m_yuv_data, m_width, m_height);
    int step = 1;

    if (y_avg < 85.0) {
        m_current_exposure += step;
        if (m_current_exposure > max) {
            m_current_exposure -= step;
        }
        set_exposure(fd, m_current_exposure);
    } else if (y_avg > 150.0) {
        m_current_exposure -= step;
        if (m_current_exposure < min) {
            m_current_exposure += step;
        }
        set_exposure(fd, m_current_exposure);
    }
}
