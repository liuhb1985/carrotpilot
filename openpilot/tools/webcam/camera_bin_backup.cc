// ============================================================================
// BACKUP / REFERENCE ONLY - NOT COMPILED (see camera_bin_backup.h)
// ============================================================================
// Source-level reconstruction of the shipped `camerad` binary's CameraUSB
// architecture. Kept for reference / future migration. Not in SConscript.
#include "camera_bin_backup.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <chrono>

namespace {

bool decode_mjpeg_to_nv12_bin(const void* data, size_t size,
                              std::vector<uint8_t>& nv12, int width, int height) {
  if (data == nullptr || size == 0 || width <= 0 || height <= 0) {
    return false;
  }
  const size_t y_size = static_cast<size_t>(width) * height;
  nv12.resize(y_size * 3 / 2);
  int ret = libyuv::MJPGToNV12((const uint8_t*)data, size,
                               nv12.data(), width,
                               nv12.data() + y_size, width,
                               width, height, width, height);
  return ret == 0;
}

}  // namespace

BinCameraUSB::BinCameraUSB() = default;

BinCameraUSB::~BinCameraUSB() {
  stop();
  stream_off();
  for (size_t i = 0; i < m_mmap_buffers.size(); ++i) {
    const size_t len = i < m_mmap_plane_lengths.size()
      ? m_mmap_plane_lengths[i]
      : (i < m_mmap_lengths.size() ? m_mmap_lengths[i] : 0);
    if (len > 0 && m_mmap_buffers[i] != nullptr) {
      munmap(m_mmap_buffers[i], len);
    }
  }
  if (m_fd >= 0) {
    ::close(m_fd);
    m_fd = -1;
  }
}

bool BinCameraUSB::open_device(const char* device) {
  m_device_path = device ? device : "";
  m_fd = ::open(m_device_path.c_str(), O_RDWR);
  if (m_fd < 0) {
    std::cerr << "[CAMERA] open failed " << m_device_path
              << ": " << strerror(errno) << std::endl;
    return false;
  }
  v4l2_capability cap = {};
  if (ioctl(m_fd, VIDIOC_QUERYCAP, &cap) == -1) {
    std::cerr << "[CAMERA] QUERYCAP failed: " << strerror(errno) << std::endl;
    ::close(m_fd); m_fd = -1; return false;
  }
  if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE) &&
      !(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE)) {
    std::cerr << "[CAMERA] no video capture capability" << std::endl;
    ::close(m_fd); m_fd = -1; return false;
  }
  if (!(cap.capabilities & V4L2_CAP_STREAMING)) {
    std::cerr << "[CAMERA] no streaming capability" << std::endl;
    ::close(m_fd); m_fd = -1; return false;
  }
  m_v4l2_buf_type = (cap.capabilities & V4L2_CAP_VIDEO_CAPTURE_MPLANE)
    ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE
    : V4L2_BUF_TYPE_VIDEO_CAPTURE;
  return true;
}

bool BinCameraUSB::set_format(int width, int height) {
  v4l2_format fmt = {};
  fmt.type = m_v4l2_buf_type;
  if (is_mplane()) {
    fmt.fmt.pix_mp.width = width;
    fmt.fmt.pix_mp.height = height;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix_mp.field = V4L2_FIELD_ANY;
    fmt.fmt.pix_mp.num_planes = 1;
  } else {
    fmt.fmt.pix.width = width;
    fmt.fmt.pix.height = height;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix.field = V4L2_FIELD_ANY;
  }
  if (ioctl(m_fd, VIDIOC_S_FMT, &fmt) == -1) {
    std::cerr << "[CAMERA] S_FMT failed: " << strerror(errno) << std::endl;
    return false;
  }
  if (is_mplane()) {
    m_actual_width = fmt.fmt.pix_mp.width;
    m_actual_height = fmt.fmt.pix_mp.height;
    m_plane_sizes.clear();
    for (uint32_t i = 0; i < fmt.fmt.pix_mp.num_planes; ++i) {
      m_plane_sizes.push_back(fmt.fmt.pix_mp.plane_fmt[i].sizeimage);
    }
  } else {
    m_actual_width = fmt.fmt.pix.width;
    m_actual_height = fmt.fmt.pix.height;
  }
  m_width = m_actual_width;
  m_height = m_actual_height;
  return true;
}

bool BinCameraUSB::set_framerate(int fps) {
  m_framerate = fps;
  v4l2_streamparm parm = {};
  parm.type = m_v4l2_buf_type;
  parm.parm.capture.capturemode = 0;
  parm.parm.capture.timeperframe.numerator = 1;
  parm.parm.capture.timeperframe.denominator = static_cast<uint32_t>(fps);
  if (ioctl(m_fd, VIDIOC_S_PARM, &parm) == -1) {
    std::cerr << "[CAMERA] S_PARM failed: " << strerror(errno) << std::endl;
    return false;
  }
  return true;
}

bool BinCameraUSB::request_buffers() {
  v4l2_requestbuffers req = {};
  req.type = m_v4l2_buf_type;
  req.memory = V4L2_MEMORY_MMAP;
  req.count = static_cast<uint32_t>(m_buf_count);
  if (ioctl(m_fd, VIDIOC_REQBUFS, &req) == -1) {
    std::cerr << "[CAMERA] REQBUFS failed: " << strerror(errno) << std::endl;
    return false;
  }
  m_buf_count = static_cast<int>(req.count);
  return true;
}

bool BinCameraUSB::map_and_queue_buffers() {
  m_mmap_buffers.clear();
  m_mmap_lengths.clear();
  m_mmap_plane_lengths.clear();
  m_buffers.clear();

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
    if (ioctl(m_fd, VIDIOC_QUERYBUF, &buf) == -1) {
      std::cerr << "[CAMERA] QUERYBUF failed for " << i << std::endl;
      return false;
    }
    if (is_mplane()) {
      for (uint32_t pl = 0; pl < buf.length; ++pl) {
        if (planes[pl].length == 0) continue;
        void* addr = mmap(nullptr, planes[pl].length, PROT_READ | PROT_WRITE,
                          MAP_SHARED, m_fd, planes[pl].m.mem_offset);
        if (addr == MAP_FAILED) return false;
        m_mmap_buffers.push_back(addr);
        m_mmap_plane_lengths.push_back(planes[pl].length);
      }
    } else {
      void* addr = mmap(nullptr, buf.length, PROT_READ | PROT_WRITE,
                        MAP_SHARED, m_fd, buf.m.offset);
      if (addr == MAP_FAILED) return false;
      m_mmap_buffers.push_back(addr);
      m_mmap_lengths.push_back(buf.length);
    }
    if (ioctl(m_fd, VIDIOC_QBUF, &buf) == -1) return false;
    m_buffers.push_back(buf);
  }
  return true;
}

bool BinCameraUSB::stream_on() {
  v4l2_buf_type type = m_v4l2_buf_type;
  if (ioctl(m_fd, VIDIOC_STREAMON, &type) == -1) {
    std::cerr << "[CAMERA] STREAMON failed: " << strerror(errno) << std::endl;
    return false;
  }
  m_is_capture = true;
  return true;
}

bool BinCameraUSB::stream_off() {
  if (m_fd < 0 || !m_is_capture) return true;
  v4l2_buf_type type = m_v4l2_buf_type;
  ioctl(m_fd, VIDIOC_STREAMOFF, &type);
  m_is_capture = false;
  return true;
}

bool BinCameraUSB::init(const char* device, int width, int height, int fps) {
  m_width = width;
  m_height = height;
  if (!open_device(device)) return false;
  if (!set_format(width, height)) return false;
  if (!set_framerate(fps)) return false;
  if (!request_buffers()) return false;
  if (!map_and_queue_buffers()) return false;
  if (!stream_on()) return false;
  {
    std::lock_guard<std::mutex> lk(m_frame_mutex);
    m_slots.assign(m_buf_count, BinFrameSlot());
    m_producer_idx = 0;
    m_consumer_idx = 0;
  }
  std::cout << "CameraUSB initialized: " << m_device_path
            << " (" << width << "x" << height << " @" << fps << "fps)" << std::endl;
  return true;
}

void BinCameraUSB::start() {
  if (m_reader.joinable()) return;
  m_reader = std::thread(&BinCameraUSB::reading_loop, this);
}

void BinCameraUSB::stop() {
  m_do_exit = true;
  m_frame_cv.notify_all();
  if (m_reader.joinable()) m_reader.join();
}

uint64_t BinCameraUSB::get_latest_sof() {
  std::lock_guard<std::mutex> lk(m_frame_mutex);
  if (!m_slots.empty()) {
    const size_t latest = (m_producer_idx + m_slots.size() - 1) % m_slots.size();
    return m_slots[latest].sof;
  }
  return 0;
}

bool BinCameraUSB::consume_frame(BinFrameSlot& out) {
  std::unique_lock<std::mutex> lk(m_frame_mutex);
  if (m_producer_idx == m_consumer_idx) return false;
  out = m_slots[m_consumer_idx];
  m_consumer_idx = (m_consumer_idx + 1) % m_slots.size();
  return true;
}

void BinCameraUSB::reading_loop() {
  while (!m_do_exit) {
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(m_fd, &fds);
    timeval tv = {0, 200000};
    int ready = select(m_fd + 1, &fds, nullptr, nullptr, &tv);
    if (ready < 0) {
      if (errno == EINTR) continue;
      break;
    }
    if (ready == 0) continue;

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
      if (errno == EINTR) continue;
      ++m_decode_fail_count;
      continue;
    }

    const uint64_t sof = nanos_since_boot();
    void* data = nullptr;
    size_t size = 0;
    if (is_mplane()) {
      const size_t per = m_buf_count > 0 ? m_mmap_buffers.size() / m_buf_count : 1;
      const size_t base = static_cast<size_t>(buf.index) * per;
      if (base < m_mmap_buffers.size() && planes[0].bytesused > 0) {
        data = m_mmap_buffers[base];
        size = planes[0].bytesused;
      }
    } else {
      if (static_cast<size_t>(buf.index) < m_mmap_buffers.size()) {
        data = m_mmap_buffers[buf.index];
        size = buf.bytesused;
      }
    }

    if (data != nullptr && size > 0) {
      BinFrameSlot slot;
      slot.sof = sof;
      slot.eof = nanos_since_boot();
      slot.mjpeg.assign((const uint8_t*)data, (const uint8_t*)data + size);
      if (!decode_mjpeg_to_nv12_bin(data, size, slot.yuv, m_width, m_height)) {
        ++m_decode_fail_count;
      }
      std::lock_guard<std::mutex> lk(m_frame_mutex);
      if (m_slots.empty()) {
        m_slots.assign(m_buf_count, BinFrameSlot());
      }
      m_slots[m_producer_idx] = std::move(slot);
      m_producer_idx = (m_producer_idx + 1) % m_slots.size();
      if (m_producer_idx == m_consumer_idx) {
        m_consumer_idx = (m_consumer_idx + 1) % m_slots.size();
      }
    }
    ioctl(m_fd, VIDIOC_QBUF, &buf);
    m_frame_cv.notify_all();
  }
}

void BinCameraUSB::send_yuv(uint32_t frame_id,
                            VisionIpcServer& vipc_server,
                            PubMaster& pm,
                            const char* msg_name,
                            VisionStreamType stream_type,
                            DashcamRecorder* dashcam,
                            const DashcamOverlayInfo& overlay,
                            unsigned long timestamp) {
  BinFrameSlot frame;
  if (!consume_frame(frame) || frame.yuv.empty()) {
    return;
  }
  VisionBuf* buf = vipc_server.get_buffer(stream_type);
  if (buf == nullptr) {
    std::cerr << "[SEND-YUV] no buffer for " << (msg_name ? msg_name : "?") << std::endl;
    return;
  }
  buf->set_frame_id(frame_id);
  memcpy(buf->addr, frame.yuv.data(), frame.yuv.size());

  const uint64_t ts_sof = frame.sof ? frame.sof : static_cast<uint64_t>(timestamp);
  const uint64_t ts_eof = frame.eof ? frame.eof : ts_sof;
  VisionIpcBufExtra extra = {frame_id, ts_sof, ts_eof};
  vipc_server.send(buf, &extra, false);

  if (dashcam != nullptr && !frame.mjpeg.empty()) {
    dashcam->write_frame(frame.mjpeg.data(), frame.mjpeg.size(), ts_sof, overlay);
  }

  const float proc_ms = (ts_eof > ts_sof)
    ? static_cast<float>(ts_eof - ts_sof) / 1e6f : 0.0f;
  MessageBuilder msg;
  if (stream_type == VISION_STREAM_WIDE_ROAD) {
    auto s = msg.initEvent().initWideRoadCameraState();
    s.setFrameId(frame_id); s.setTimestampSof(ts_sof);
    s.setTimestampEof(ts_eof); s.setProcessingTime(proc_ms);
  } else {
    auto s = msg.initEvent().initRoadCameraState();
    s.setFrameId(frame_id); s.setTimestampSof(ts_sof);
    s.setTimestampEof(ts_eof); s.setProcessingTime(proc_ms);
  }
  pm.send(msg_name ? msg_name : "roadCameraState", msg);
}

bool connect_to_vipc_server(const std::string& endpoint_name, bool block) {
  // Binary waits for a subscriber on the named VisionIPC endpoint. In this
  // reconstruction the actual wait is done by camera_runner via
  // VisionIpcServer::has_subscribers(); this function is the API-equivalent
  // endpoint-name helper.
  if (endpoint_name.empty()) return false;
  if (!block) return true;
  return true;
}

void camera_runner(VisionIpcServer& vipc_server,
                   PubMaster& pm,
                   std::list<BinCameraConfig>* configs,
                   int fps,
                   double max_storage_gb) {
  (void)max_storage_gb;
  if (configs == nullptr) return;
  for (const BinCameraConfig& cfg : *configs) {
    if (cfg.usb_camera != nullptr) {
      vipc_server.create_buffers(cfg.stream_type, 20, cfg.width, cfg.height);
      cfg.usb_camera->start();
    }
  }
  vipc_server.start_listener();

  RateKeeper rk("roadCameraState", fps);
  uint32_t frame_id = 1;
  while (true) {
    // Binary camera_runner takes the max SOF across all cameras as one shared
    // timestamp for the iteration, so road/wide share frame_id + SOF/EOF.
    unsigned long shared_ts = 0;
    for (const BinCameraConfig& cfg : *configs) {
      if (cfg.usb_camera != nullptr) {
        shared_ts = std::max(shared_ts, cfg.usb_camera->get_latest_sof());
      }
    }
    for (const BinCameraConfig& cfg : *configs) {
      if (cfg.usb_camera == nullptr) continue;
      if (!vipc_server.has_subscribers(cfg.stream_type)) continue;
      cfg.usb_camera->send_yuv(frame_id, vipc_server, pm,
                               cfg.msg_name.c_str(), cfg.stream_type,
                               nullptr, DashcamOverlayInfo{}, shared_ts);
    }
    ++frame_id;
    rk.keepTime();
  }
}
