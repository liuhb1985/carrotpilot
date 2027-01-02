#include "camera.h"

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <ctime>

namespace {

// Binary samples timestamps with clock_gettime(CLOCK_BOOTTIME). nanos_since_boot()
// uses the same clock; this helper keeps the exact sec*1e9+nsec arithmetic.
inline uint64_t monotonic_ns() {
  struct timespec t = {};
  clock_gettime(CLOCK_BOOTTIME, &t);
  return static_cast<uint64_t>(t.tv_sec) * 1000000000ULL + static_cast<uint64_t>(t.tv_nsec);
}

}  // namespace

CameraConfig::~CameraConfig() = default;

camera::camera(const char* device, const char* type, int width, int height, int fps)
    : m_type(type ? type : ""), m_width(width), m_height(height),
      m_actual_width(width), m_actual_height(height), m_fps(fps), m_fd(-1),
      m_framerate(fps) {
  if (m_type == "roadCameraState") {
    m_type_vision = VISION_STREAM_ROAD;
  } else if (m_type == "driverCameraState") {
    m_type_vision = VISION_STREAM_DRIVER;
  } else {
    m_type_vision = VISION_STREAM_WIDE_ROAD;
  }
  (void)device;
}

camera::~camera() {
  m_do_exit = true;
  stop();
  close_camera();
}

uint64_t camera::get_latest_sof() {
  std::lock_guard<std::mutex> lk(m_frame_mutex);
  return m_slots[m_consumer_idx].sof;
}

bool camera::open_device(const char* device) {
  const char* dev = device ? device : "/dev/video0";
  m_fd = open(dev, O_RDWR | O_CLOEXEC);
  if (m_fd < 0) {
    std::cerr << "[CAMERA] Failed to open device: " << dev
              << ": " << strerror(errno) << std::endl;
    return false;
  }

  v4l2_capability cap = {};
  if (ioctl(m_fd, VIDIOC_QUERYCAP, &cap) == -1) {
    std::cerr << "[CAMERA] VIDIOC_QUERYCAP failed: " << strerror(errno) << std::endl;
    close(m_fd);
    m_fd = -1;
    return false;
  }
  std::cout << "[CAMERA] Device: " << reinterpret_cast<const char*>(cap.driver)
            << " " << reinterpret_cast<const char*>(cap.card)
            << " " << reinterpret_cast<const char*>(cap.bus_info) << std::endl;

  // Binary: single-plane VIDEO_CAPTURE capability is preferred; only fall back
  // to MPLANE when VIDEO_CAPTURE is absent.
  m_is_capture = (cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) != 0;
  if (m_is_capture) {
    if (!(cap.capabilities & V4L2_CAP_STREAMING)) {
      std::cerr << "[CAMERA] Device does not support streaming I/O" << std::endl;
      close(m_fd);
      m_fd = -1;
      return false;
    }
    m_v4l2_buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  } else {
    if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE)) {
      std::cerr << "[CAMERA] Device does not support video capture" << std::endl;
      close(m_fd);
      m_fd = -1;
      return false;
    }
    if (!(cap.capabilities & V4L2_CAP_STREAMING)) {
      std::cerr << "[CAMERA] Device does not support streaming I/O" << std::endl;
      close(m_fd);
      m_fd = -1;
      return false;
    }
    m_v4l2_buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  }
  return true;
}

bool camera::set_camera_format(int fd, int width, int height, uint32_t pixel_format) {
  m_width = width;
  m_height = height;
  v4l2_format format = {};
  format.type = m_v4l2_buf_type;

  if (is_mplane()) {
    format.fmt.pix_mp.width = width;
    format.fmt.pix_mp.height = height;
    format.fmt.pix_mp.pixelformat = pixel_format;
    format.fmt.pix_mp.field = V4L2_FIELD_NONE;
    // Binary leaves num_planes untouched (0), matching the raw v4l2_format memset.
  } else {
    format.fmt.pix.width = width;
    format.fmt.pix.height = height;
    format.fmt.pix.pixelformat = pixel_format;
    format.fmt.pix.field = V4L2_FIELD_NONE;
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
  } else {
    actual_pixelformat = format.fmt.pix.pixelformat;
    m_actual_width = format.fmt.pix.width;
    m_actual_height = format.fmt.pix.height;
  }

  if (actual_pixelformat != pixel_format) {
    char fourcc[5] = {};
    memcpy(fourcc, &actual_pixelformat, 4);
    std::cerr << "[CAMERA] Device does not support MJPEG! Got: " << fourcc
              << " (requested MJPEG). MJPGToNV12 decode will fail." << std::endl;
    return false;
  }
  if (m_actual_width != width || m_actual_height != height) {
    std::cout << "[CAMERA] Resolution adjusted: " << width << "x" << height
              << " -> " << m_actual_width << "x" << m_actual_height << std::endl;
  }
  return true;
}

bool camera::set_frame_rate(int fd, int fps) {
  v4l2_streamparm parm = {};
  parm.type = m_v4l2_buf_type;
  parm.parm.capture.timeperframe.numerator = 1;
  parm.parm.capture.timeperframe.denominator = static_cast<uint32_t>(fps);
  if (ioctl(fd, VIDIOC_S_PARM, &parm) == -1) {
    std::cerr << "[CAMERA] VIDIOC_S_PARM failed: " << strerror(errno)
              << ", using default framerate" << std::endl;
    return false;
  }
  if (ioctl(fd, VIDIOC_G_PARM, &parm) == 0) {
    const int numerator = static_cast<int>(parm.parm.capture.timeperframe.numerator);
    const int denominator = static_cast<int>(parm.parm.capture.timeperframe.denominator);
    const int set_fps = numerator > 0 ? denominator / numerator : fps;
    std::cout << "[CAMERA] Framerate: " << set_fps
              << " FPS (requested: " << fps << ")" << std::endl;
  }
  return true;
}

bool camera::request_buffers() {
  v4l2_requestbuffers req = {};
  req.type = m_v4l2_buf_type;
  req.memory = V4L2_MEMORY_MMAP;
  req.count = 8;
  if (ioctl(m_fd, VIDIOC_REQBUFS, &req) == -1) {
    std::cerr << "[CAMERA] VIDIOC_REQBUFS failed: " << strerror(errno) << std::endl;
    return false;
  }
  m_buf_count = static_cast<int>(req.count);
  std::cout << "[CAMERA] V4L2 buffers allocated: " << m_buf_count << std::endl;
  return true;
}

bool camera::map_and_queue_buffers() {
  m_plane_sizes[0] = static_cast<size_t>(m_actual_width) * static_cast<size_t>(m_actual_height);
  m_plane_sizes[1] = m_plane_sizes[0] / 2;

  m_buffers.resize(m_buf_count);
  m_mmap_buffers.resize(m_buf_count);
  m_mmap_lengths.resize(m_buf_count);
  m_mmap_plane_lengths.resize(m_buf_count);

  for (int i = 0; i < m_buf_count; ++i) {
    v4l2_buffer buf = {};
    buf.type = m_v4l2_buf_type;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = static_cast<uint32_t>(i);

    std::vector<v4l2_plane> planes;
    if (is_mplane()) {
      planes.resize(1);
      buf.m.planes = planes.data();
      buf.length = 1;
    }

    if (ioctl(m_fd, VIDIOC_QUERYBUF, &buf) == -1) {
      std::cerr << "[CAMERA] VIDIOC_QUERYBUF failed for buf " << i
                << ": " << strerror(errno) << std::endl;
      return false;
    }

    if (is_mplane()) {
      const uint32_t nplanes = buf.length;
      m_mmap_buffers[i].resize(nplanes);
      m_mmap_plane_lengths[i].resize(nplanes);
      if (nplanes > 0) {
        const size_t len = planes[0].length;
        void* addr = mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_SHARED, m_fd,
                          planes[0].m.mem_offset);
        if (addr == MAP_FAILED) {
          std::cerr << "[CAMERA] mmap failed for buf " << i << " plane 0: "
                    << strerror(errno) << std::endl;
          return false;
        }
        m_mmap_buffers[i][0] = addr;
        m_mmap_plane_lengths[i][0] = len;
        m_mmap_lengths[i] = len;
      }
      m_buffers[i] = buf;
    } else {
      m_mmap_buffers[i].resize(1);
      m_mmap_plane_lengths[i].resize(1);
      const size_t len = buf.length;
      void* addr = mmap(nullptr, len, PROT_READ | PROT_WRITE, MAP_SHARED, m_fd, buf.m.offset);
      if (addr == MAP_FAILED) {
        std::cerr << "[CAMERA] mmap failed for buf " << i << ": "
                  << strerror(errno) << std::endl;
        return false;
      }
      m_mmap_buffers[i][0] = addr;
      m_mmap_plane_lengths[i][0] = len;
      m_mmap_lengths[i] = len;
      m_buffers[i] = buf;
    }

    if (ioctl(m_fd, VIDIOC_QBUF, &buf) == -1) {
      std::cerr << "[CAMERA] VIDIOC_QBUF failed for buf " << i << ": "
                << strerror(errno) << std::endl;
      return false;
    }
  }
  return true;
}

bool camera::start_capture(int fd) {
  v4l2_buf_type type = m_v4l2_buf_type;
  if (ioctl(fd, VIDIOC_STREAMON, &type) == -1) {
    std::cerr << "[CAMERA] VIDIOC_STREAMON failed: " << strerror(errno) << std::endl;
    return false;
  }
  std::cout << "[CAMERA] Stream ON" << std::endl;
  return true;
}

bool camera::stream_on() {
  if (m_fd < 0) return false;
  return start_capture(m_fd);
}

bool camera::stream_off() {
  if (m_fd < 0) return true;
  v4l2_buf_type type = m_v4l2_buf_type;
  if (ioctl(m_fd, VIDIOC_STREAMOFF, &type) == -1) {
    std::cerr << "[CAMERA] VIDIOC_STREAMOFF failed: " << strerror(errno) << std::endl;
    return false;
  }
  std::cout << "[CAMERA] Stream OFF" << std::endl;
  return true;
}

bool camera::start() {
  if (m_fd < 0) return false;
  return stream_on();
}

void camera::stop() {
  if (m_fd < 0) return;
  stream_off();
}

void camera::reading_loop(int fd) {
  (void)fd;
  int consecutive_failures = 0;
  std::cout << "[READING-LOOP] Started for " << m_actual_width << "x" << m_actual_height
            << " (" << m_device_path << ")" << std::endl;

  while (!m_do_exit) {
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(m_fd, &fds);
    timeval tv = {0, 500000};
    int ready = select(m_fd + 1, &fds, nullptr, nullptr, &tv);
    if (ready < 0) {
      if (errno == EINTR) continue;
      std::cerr << "[READING-LOOP] select failed: " << strerror(errno) << std::endl;
      continue;
    }
    if (ready == 0) continue;

    v4l2_buffer buf = {};
    buf.type = m_v4l2_buf_type;
    buf.memory = V4L2_MEMORY_MMAP;
    std::vector<v4l2_plane> planes;
    if (is_mplane()) {
      planes.resize(1);
      buf.m.planes = planes.data();
      buf.length = 1;
    }
    if (ioctl(m_fd, VIDIOC_DQBUF, &buf) == -1) {
      std::cerr << "[READING-LOOP] VIDIOC_DQBUF failed: " << strerror(errno) << std::endl;
      continue;
    }

    // SOF is sampled right after dequeue (before decode), matching the binary.
    uint64_t sof = monotonic_ns();

    bool ok = true;
    const uint8_t* mjpeg_ptr = nullptr;
    size_t mjpeg_size = 0;
    const int idx = static_cast<int>(buf.index);
    if (idx >= 0 && idx < static_cast<int>(m_mmap_buffers.size()) &&
        !m_mmap_buffers[idx].empty() && m_mmap_buffers[idx][0] != nullptr) {
      mjpeg_ptr = static_cast<const uint8_t*>(m_mmap_buffers[idx][0]);
      if (is_mplane()) {
        mjpeg_size = planes.empty() ? 0 : planes[0].bytesused;
      } else {
        mjpeg_size = buf.bytesused;
      }
    } else {
      ok = false;
    }
    if (mjpeg_size == 0) ok = false;

    FrameSlot& slot = m_slots[m_producer_idx];
    if (slot.yuv.empty()) {
      ok = false;
    }

    bool decoded = false;
    if (ok) {
      int ret = libyuv::MJPGToNV12(
          mjpeg_ptr, mjpeg_size,
          slot.yuv.data(), m_actual_width,
          slot.yuv.data() + static_cast<size_t>(m_actual_width) * m_actual_height,
          m_actual_width,
          m_actual_width, m_actual_height, m_actual_width, m_actual_height);
      if (ret == 0) {
        decoded = true;
      } else {
        m_decode_fail_count++;
        if (m_decode_fail_count <= 5) {
          std::cerr << "[READING-LOOP] MJPGToNV12 failed (ret=" << ret
                    << ", size=" << mjpeg_size << ")" << std::endl;
        }
      }
    }

    if (decoded) {
      slot.mjpeg.assign(mjpeg_ptr, mjpeg_ptr + mjpeg_size);
      slot.sof = sof;
      slot.eof = monotonic_ns();
    }

    v4l2_buffer qbuf = {};
    qbuf.index = buf.index;
    qbuf.type = m_v4l2_buf_type;
    qbuf.memory = V4L2_MEMORY_MMAP;
    std::vector<v4l2_plane> qplanes;
    if (is_mplane()) {
      qplanes.resize(1);
      qbuf.m.planes = qplanes.data();
      qbuf.length = 1;
    }
    if (ioctl(m_fd, VIDIOC_QBUF, &qbuf) == -1) {
      std::cerr << "[READING-LOOP] VIDIOC_QBUF failed: " << strerror(errno) << std::endl;
    }

    if (decoded) {
      std::lock_guard<std::mutex> lk(m_frame_mutex);
      std::swap(m_producer_idx, m_consumer_idx);
    } else {
      consecutive_failures++;
      if (consecutive_failures % 10 == 1) {
        std::cerr << "[READING-LOOP] Decode failed for " << m_device_path
                  << " (consecutive=" << consecutive_failures << ")" << std::endl;
      }
      if (consecutive_failures > 9) {
        std::cerr << "[READING-LOOP] Too many failures, reinitializing "
                  << m_device_path << std::endl;
        stop();
        usleep(100000);
        if (!init(m_device_path.c_str(), m_width, m_height, m_framerate) || !start()) {
          std::cerr << "[READING-LOOP] Reinitialization failed for "
                    << m_device_path << std::endl;
          usleep(500000);
        } else {
          std::cout << "[READING-LOOP] Reinitialized " << m_device_path
                    << " successfully" << std::endl;
        }
      }
    }
  }
  std::cout << "[READING-LOOP] Exiting for " << m_device_path << std::endl;
}

void camera::send_yuv(uint32_t frame_id,
                      VisionIpcServer &vipc_server,
                      PubMaster &pm,
                      const char *msg_name,
                      VisionStreamType stream_type,
                      DashcamRecorder *dashcam,
                      const DashcamOverlayInfo &overlay,
                      uint64_t timestamp) {
  VisionBuf *cur_yuv_buf = vipc_server.get_buffer(stream_type, -1);
  if (cur_yuv_buf == nullptr) {
    std::cerr << "[SEND-YUV] Failed to get VIPC buffer for "
              << (msg_name ? msg_name : "") << std::endl;
    return;
  }
  cur_yuv_buf->set_frame_id(frame_id);

  uint64_t slot_sof = 0;
  uint64_t slot_eof = 0;
  {
    std::lock_guard<std::mutex> lk(m_frame_mutex);
    const FrameSlot &slot = m_slots[m_consumer_idx];
    if (!slot.yuv.empty()) {
      memcpy(cur_yuv_buf->addr, slot.yuv.data(), slot.yuv.size());
      slot_sof = slot.sof;
      slot_eof = slot.eof;
    }
  }

  // Binary timestamp precedence: explicit shared timestamp -> slot SOF/EOF ->
  // monotonic now. Empty slots still publish (stale buffer) with fallback time.
  uint64_t ts_sof = 0;
  uint64_t ts_eof = 0;
  if (timestamp != 0) {
    ts_sof = timestamp;
    ts_eof = timestamp;
  } else if (slot_sof != 0) {
    ts_sof = slot_sof;
    ts_eof = slot_eof;
  } else {
    ts_sof = monotonic_ns();
    ts_eof = ts_sof;
  }

  VisionIpcBufExtra extra = {frame_id, ts_sof, ts_eof};
  vipc_server.send(cur_yuv_buf, &extra, false);

  if (dashcam != nullptr) {
    std::lock_guard<std::mutex> lk(m_frame_mutex);
    const FrameSlot &slot = m_slots[m_consumer_idx];
    if (!slot.mjpeg.empty()) {
      struct timespec wall = {};
      clock_gettime(CLOCK_REALTIME, &wall);
      const uint64_t wall_ns = static_cast<uint64_t>(wall.tv_sec) * 1000000000ULL +
                               static_cast<uint64_t>(wall.tv_nsec);
      dashcam->write_frame(slot.mjpeg.data(), slot.mjpeg.size(), wall_ns, overlay);
    }
  }

  MessageBuilder msg;
  const char* name = msg_name ? msg_name : "";
  if (strcmp(name, "roadCameraState") == 0) {
    auto cam_s = msg.initEvent().initRoadCameraState();
    cam_s.setFrameId(frame_id);
    cam_s.setTimestampSof(ts_sof);
    cam_s.setTimestampEof(ts_eof);
    cam_s.setRequestId(frame_id);
    std::vector<float> data = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    cam_s.setTransform(kj::ArrayPtr<const float>(data.data(), data.size()));
  } else if (strcmp(name, "wideRoadCameraState") == 0) {
    auto cam_s = msg.initEvent().initWideRoadCameraState();
    cam_s.setFrameId(frame_id);
    cam_s.setTimestampSof(ts_sof);
    cam_s.setTimestampEof(ts_eof);
    cam_s.setRequestId(frame_id);
    std::vector<float> data = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    cam_s.setTransform(kj::ArrayPtr<const float>(data.data(), data.size()));
  } else if (strcmp(name, "driverCameraState") == 0) {
    auto cam_s = msg.initEvent().initDriverCameraState();
    cam_s.setFrameId(frame_id);
    cam_s.setTimestampSof(ts_sof);
    cam_s.setTimestampEof(ts_eof);
    cam_s.setRequestId(frame_id);
    std::vector<float> data = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    cam_s.setTransform(kj::ArrayPtr<const float>(data.data(), data.size()));
  }
  pm.send(name, msg);
}

void camera::close_camera() {
  for (size_t i = 0; i < m_mmap_buffers.size(); ++i) {
    for (size_t j = 0; j < m_mmap_buffers[i].size(); ++j) {
      void* p = m_mmap_buffers[i][j];
      if (p == nullptr) continue;
      size_t len = 0;
      if (i < m_mmap_plane_lengths.size() && j < m_mmap_plane_lengths[i].size()) {
        len = m_mmap_plane_lengths[i][j];
      } else if (j == 0 && i < m_mmap_lengths.size()) {
        len = m_mmap_lengths[i];
      } else if (j < m_plane_sizes.size()) {
        len = m_plane_sizes[j];
      }
      if (len > 0) munmap(p, len);
      m_mmap_buffers[i][j] = nullptr;
    }
  }
  m_mmap_buffers.clear();
  m_mmap_lengths.clear();
  m_mmap_plane_lengths.clear();
  m_buffers.clear();

  if (m_fd >= 0) {
    close(m_fd);
    m_fd = -1;
  }
}

bool camera::init_cam() {
  return init(m_device_path.empty() ? "/dev/video0" : m_device_path.c_str(),
              m_width, m_height, m_fps);
}

bool camera::run() {
  if (!init_cam()) {
    return false;
  }
  return stream_on();
}

// ---- Binary CameraUSB-style lifecycle wrappers ----
bool camera::open_camera(const char* device) {
  return open_device(device);
}

bool camera::set_format(int width, int height) {
  return set_camera_format(m_fd, width, height, V4L2_PIX_FMT_MJPEG);
}

bool camera::set_framerate(int fps) {
  return set_frame_rate(m_fd, fps);
}

bool camera::init(const char* device, int width, int height, int fps) {
  m_device_path = device ? device : "/dev/video0";
  m_fps = fps;
  m_framerate = fps;
  stop();
  close_camera();

  if (!open_device(m_device_path.c_str())) return false;
  if (!set_format(width, height)) return false;
  set_framerate(fps);  // Binary ignores S_PARM failure and keeps default framerate.
  if (!request_buffers()) return false;
  if (!map_and_queue_buffers()) return false;

  std::cout << "CameraUSB initialized: " << m_device_path << " ("
            << m_actual_width << "x" << m_actual_height << "@" << fps
            << "fps)" << std::endl;

  {
    std::lock_guard<std::mutex> lk(m_frame_mutex);
    const size_t yuv_size = static_cast<size_t>(m_actual_width) *
                            static_cast<size_t>(m_actual_height) * 3 / 2;
    m_slots[0].yuv.resize(yuv_size);
    m_slots[1].yuv.resize(yuv_size);
  }
  return true;
}
