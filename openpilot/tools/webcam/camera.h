#ifndef CAMERA_HHH_
#define CAMERA_HHH_

#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <fcntl.h>
#include <unistd.h>
#include <array>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#include <dirent.h>
#include <algorithm>
#include <mutex>
#include <memory>

#include <assert.h>
#include "libyuv.h"
#include "common/timing.h"
#include "common/util.h"
#include "cereal/services.h"
#include "cereal/messaging/messaging.h"
#include "msgq/visionipc/visionipc_server.h"
#include "common/ratekeeper.h"
#include "dashcam_recorder.h"


// Mirrors the shipped binary's CameraUSB::FrameSlot: decoded YUV, original
// MJPEG and both timestamps are stored together so send_yuv never pairs a
// frame id with timestamps from a different capture.
struct FrameSlot {
    std::vector<uint8_t> yuv;
    std::vector<uint8_t> mjpeg;
    uint64_t sof = 0;
    uint64_t eof = 0;
};

class camera;

struct CameraConfig {
    std::string msg_name;
    VisionStreamType stream_type = VISION_STREAM_ROAD;
    std::string cam_id;
    std::string device_path;
    int width = 0;
    int height = 0;
    int framerate = 0;
    int actual_width = 0;
    int actual_height = 0;
    std::unique_ptr<camera> usb_camera;
    CameraConfig() = default;
    CameraConfig(CameraConfig&&) = default;
    CameraConfig& operator=(CameraConfig&&) = default;
    ~CameraConfig();
};

class camera {
public:
  camera(const char* device, const char* type, int width, int height, int fps);

  ~camera();

  // Binary CameraUSB lifecycle: init() only configures V4L2 (no STREAMON),
  // start() issues STREAMON; reading_loop() is run on its own pinned thread.
  bool init(const char* device, int width, int height, int fps);
  bool open_device(const char* device);
  bool set_format(int width, int height);
  bool set_framerate(int fps);
  bool request_buffers();
  bool map_and_queue_buffers();
  bool stream_on();
  bool stream_off();
  bool start();
  void stop();

  void reading_loop(int fd = -1);
  uint64_t get_latest_sof();

  // Binary CameraUSB::send_yuv signature: the stream/msg/timestamp are explicit
  // parameters and the latest slot is always published (even when no new frame
  // arrived) so timestamps never stall.
  void send_yuv(uint32_t frame_id,
                VisionIpcServer &vipc_server,
                PubMaster &pm,
                const char *msg_name,
                VisionStreamType stream_type,
                DashcamRecorder *dashcam,
                const DashcamOverlayInfo &overlay,
                uint64_t timestamp);

  std::string get_vision_type () { return m_type; }
  VisionStreamType get_stream_type() { return m_type_vision; }
  const char* get_msg_name() const { return m_type.c_str(); }
  int width() { return m_width; }
  int height() { return m_height; }
  int get_actual_width() const { return m_actual_width; }
  int get_actual_height() const { return m_actual_height; }
  int get_framerate() const { return m_framerate; }

  // Legacy helper kept for callers that want init+start in one call.
  bool init_cam();
  bool run();

protected:
  bool open_camera(const char* device);
  bool set_camera_format(int fd, int width, int height, uint32_t pixel_format);
  bool set_frame_rate(int fd, int fps);
  bool is_mplane() const { return m_v4l2_buf_type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; }
  bool start_capture(int fd);
  void close_camera();

private:
  const std::string m_type;        // "roadCameraState"
  VisionStreamType m_type_vision;  // VISION_STREAM_ROAD
  int m_width;
  int m_height;
  int m_actual_width;
  int m_actual_height;
  int m_fps;
  int m_fd;
  int m_framerate;

  int m_buf_count = 8;
  // Binary CameraUSB::m_is_capture is really the single-plane capability flag:
  // true => V4L2_BUF_TYPE_VIDEO_CAPTURE, false => V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE.
  bool m_is_capture = true;
  int m_decode_fail_count = 0;
  v4l2_buf_type m_v4l2_buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  std::vector<v4l2_buffer> m_buffers;
  std::vector<std::vector<void*>> m_mmap_buffers;
  std::vector<size_t> m_mmap_lengths;
  std::array<size_t, 2> m_plane_sizes{};
  std::vector<std::vector<size_t>> m_mmap_plane_lengths;

  // Binary double buffer: m_slots[2] with producer/consumer indices swapped
  // after every successful capture; m_consumer_idx always points at the newest
  // published slot.
  FrameSlot m_slots[2];
  int m_producer_idx = 0;
  int m_consumer_idx = 1;

  std::mutex m_frame_mutex;
  ExitHandler m_do_exit;
  std::string m_device_path;
};

#endif
