#ifndef CAMERA_HHH_
#define CAMERA_HHH_

#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <vector>
#include <thread>
#include <chrono>
#include <dirent.h>
#include <algorithm>
#include <queue>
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


class FrameQueue {
public:
    void push(const std::vector<uint8_t>& frame) {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.push(frame);
        if (queue_.size() > 100) {
            queue_.pop();
        }
    }

    bool pop(std::vector<uint8_t>& frame) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) {
            return false;
        }
        frame = std::move(queue_.front());
        queue_.pop();
        return true;
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.empty();
    }

private:
    std::queue<std::vector<uint8_t>> queue_;
    mutable std::mutex mutex_;
};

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

// Mirrors the shipped binary's CameraConfig DWARF layout.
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
  camera(const char* device, const char* type, int width, int height, int fps, const std::string& output_prefix);

  ~camera();

protected:
  // Open camera
  int open_camera(const char* device);

  bool set_camera_format(int fd, int width, int height, uint32_t pixel_format);

  bool set_frame_rate(int fd, int fps);

  bool set_exposure(int fd, int value);

  bool init_buffer(int fd);

  bool init_mmap(int fd, std::vector<void*>& buffers, std::vector<size_t>& buffer_sizes);
  bool request_buffers(int fd);
  bool map_and_queue_buffers(int fd);
  bool is_mplane() const { return m_v4l2_buf_type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE; }

  bool start_capture(int fd);

  void reading_loop(int fd);

  // Save videos.
  void saving_loop();

  void close_camera();

private:
  double calculate_y_average (std::vector<uint8_t> &yuv_data, int width, int height);

  void adjust_exposure(int fd, int min, int max);

  // Consume the oldest captured frame (yuv + mjpeg + sof + eof as one unit).
  // Returns false when no new capture has landed; never republishes stale timestamps.
  bool consume_frame(FrameSlot& out);

public:
  std::string get_vision_type () { return m_type; }
  VisionStreamType get_stream_type() { return m_type_vision; }
  const char* get_msg_name() const { return m_type.c_str(); }
  int width() {return m_width;}
  int height() {return m_height;}
  int get_actual_width() const { return m_actual_width; }
  int get_actual_height() const { return m_actual_height; }
  int get_framerate() const { return m_fps; }

  bool init_cam();

  bool run();

  // Binary CameraUSB-style lifecycle wrappers. These delegate to the existing
  // source-path methods so behaviour is unchanged while exposing the same
  // operations as the shipped binary (open/set_format/.../start/stop).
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

  uint64_t get_latest_sof();

  bool read_frame(std::vector<void*>& buffers, std::vector<size_t>& buffer_sizes, void*& out_data, size_t& out_size);

  // Existing source-path entry point. `timestamp` mirrors the shipped binary's
  // CameraUSB::send_yuv 8th argument: a shared SOF/EOF across all cameras in
  // the same runner iteration, keeping road/wide paired with zero skew.
  void send_yuv(uint32_t frame_id, VisionIpcServer &vipc_server, PubMaster &pm,
                DashcamRecorder *dashcam, const DashcamOverlayInfo &overlay,
                bool use_wide_cam, uint64_t timestamp = 0);

private:
  const char* m_device;            // device . /dev/video0
  const std::string m_type;        // "roadCameraState"
  VisionStreamType m_type_vision;  // VISION_STREAM_ROAD
  int m_width;
  int m_height;
  int m_actual_width;
  int m_actual_height;
  int m_fps;
  int m_fd;
  std::string m_output_prefix;    // Path for recording videos.

  // FPS accounting (matches the shipped binary's requested/actual reporting).
  uint32_t m_fps_frame_count = 0;
  uint64_t m_fps_last_time = 0;
  uint32_t m_actual_fps = 0;

  // V4L2 buffer bookkeeping. The shipped binary keeps the same members and
  // switches between single-plane and multi-plane capture at runtime.
  int m_buf_count = 4;
  v4l2_buf_type m_v4l2_buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  std::vector<void*> m_buffers;
  std::vector<size_t> m_buffer_sizes;
  std::vector<size_t> m_plane_sizes;
  std::vector<size_t> m_mmap_plane_lengths;

  // Atomic capture slots (binary: CameraUSB::m_slots/producer/consumer).
  std::vector<FrameSlot> m_slots;
  size_t m_producer_idx = 0;
  size_t m_consumer_idx = 0;

  std::vector<uint8_t> m_yuv_data;
  std::vector<uint8_t> m_mjpeg_data;
  uint64_t m_frame_sof;
  uint64_t m_frame_eof;

  FrameQueue m_frame_queue;       // queue for recording.
  std::mutex m_mutex;
  ExitHandler m_do_exit;

  int m_current_exposure;
};

#endif
