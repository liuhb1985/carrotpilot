#ifndef CAMERA_BIN_BACKUP_HHH_
#define CAMERA_BIN_BACKUP_HHH_

// ============================================================================
// BACKUP / REFERENCE ONLY - NOT COMPILED
// ============================================================================
// This file is a source-level reconstruction of the CameraUSB architecture
// found in the shipped `camerad` binary (ELF .symtab + DWARF). It is kept as a
// backup/reference for a future full binary-architecture migration and is
// intentionally NOT added to SConscript. The active source path remains
// camera.cc / camera.h / camerad.cc.
//
// Reconstructed from binary symbols:
//   CameraUSB::init(const char*, int, int, int)
//   CameraUSB::set_format(int,int) / set_framerate(int)
//   CameraUSB::open_device(const char*)
//   CameraUSB::request_buffers() / map_and_queue_buffers()
//   CameraUSB::stream_on() / stream_off() / start() / stop()
//   CameraUSB::reading_loop() / get_latest_sof()
//   CameraUSB::send_yuv(uint32, VisionIpcServer&, PubMaster&, const char*,
//                       VisionStreamType, DashcamRecorder*,
//                       const DashcamOverlayInfo&, unsigned long)
//   camera_runner(VisionIpcServer&, PubMaster&, std::list<CameraConfig>*, int, double)
//   connect_to_vipc_server(const std::string&, bool)
//
// DWARF members of CameraUSB (recovered in earlier analysis):
//   m_fd, m_width, m_height, m_actual_width, m_actual_height, m_buf_count,
//   m_is_capture, m_v4l2_buf_type, m_buffers, m_mmap_buffers, m_mmap_lengths,
//   m_plane_sizes, m_mmap_plane_lengths, m_decode_fail_count, m_slots,
//   m_producer_idx, m_consumer_idx, m_frame_mutex, m_do_exit, m_device_path,
//   m_framerate
// ============================================================================

#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "libyuv.h"
#include "common/timing.h"
#include "common/util.h"
#include "cereal/services.h"
#include "cereal/messaging/messaging.h"
#include "common/ratekeeper.h"
#include "msgq/visionipc/visionipc_server.h"
#include "dashcam_recorder.h"

// Binary CameraUSB::FrameSlot: decoded YUV, original MJPEG and both timestamps
// are stored together, consumed through a single-producer/single-consumer ring.
struct BinFrameSlot {
  std::vector<uint8_t> yuv;
  std::vector<uint8_t> mjpeg;
  uint64_t sof = 0;
  uint64_t eof = 0;
};

// Binary CameraConfig (DWARF-recovered layout).
struct BinCameraConfig {
  std::string msg_name;
  VisionStreamType stream_type = VISION_STREAM_ROAD;
  std::string cam_id;
  std::string device_path;
  int width = 0;
  int height = 0;
  int framerate = 0;
  int actual_width = 0;
  int actual_height = 0;
  class BinCameraUSB* usb_camera = nullptr;
};

// Binary CameraUSB: a self-contained V4L2 capture object that does not know
// which VisionIPC stream/capsule it publishes to; those are passed to send_yuv.
class BinCameraUSB {
public:
  BinCameraUSB();
  ~BinCameraUSB();

  // Binary lifecycle signature.
  bool init(const char* device, int width, int height, int fps);
  bool open_device(const char* device);
  bool set_format(int width, int height);
  bool set_framerate(int fps);
  bool request_buffers();
  bool map_and_queue_buffers();
  bool stream_on();
  bool stream_off();
  void start();
  void stop();

  void reading_loop();
  uint64_t get_latest_sof();

  // Binary send_yuv signature: msg/stream/timestamp are explicit parameters.
  void send_yuv(uint32_t frame_id,
                VisionIpcServer& vipc_server,
                PubMaster& pm,
                const char* msg_name,
                VisionStreamType stream_type,
                DashcamRecorder* dashcam,
                const DashcamOverlayInfo& overlay,
                unsigned long timestamp);

  int get_width() const { return m_width; }
  int get_height() const { return m_height; }
  int get_actual_width() const { return m_actual_width; }
  int get_actual_height() const { return m_actual_height; }
  bool get_is_capture() const { return m_is_capture; }

private:
  bool decode_and_store(const uint8_t* mjpeg, size_t size, BinFrameSlot& slot);
  bool consume_frame(BinFrameSlot& out);
  bool is_mplane() const {
    return m_v4l2_buf_type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
  }

  int m_fd = -1;
  int m_width = 0;
  int m_height = 0;
  int m_actual_width = 0;
  int m_actual_height = 0;
  int m_buf_count = 4;
  bool m_is_capture = false;
  v4l2_buf_type m_v4l2_buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

  std::vector<v4l2_buffer> m_buffers;
  std::vector<void*> m_mmap_buffers;
  std::vector<size_t> m_mmap_lengths;
  std::vector<size_t> m_plane_sizes;
  std::vector<size_t> m_mmap_plane_lengths;

  int m_decode_fail_count = 0;
  std::vector<BinFrameSlot> m_slots;
  size_t m_producer_idx = 0;
  size_t m_consumer_idx = 0;
  std::mutex m_frame_mutex;
  std::condition_variable m_frame_cv;

  std::atomic<bool> m_do_exit{false};
  std::string m_device_path;
  int m_framerate = 0;
  std::thread m_reader;
};

// Binary free functions.
bool connect_to_vipc_server(const std::string& endpoint_name, bool block);
void camera_runner(VisionIpcServer& vipc_server,
                   PubMaster& pm,
                   std::list<BinCameraConfig>* configs,
                   int fps,
                   double max_storage_gb);

#endif
