#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct AVFrame;

// Field order/semantics mirror the shipped binary's DashcamOverlayInfo (48 B).
struct DashcamOverlayInfo {
  bool valid = false;
  float v_ego = 0.0f;
  float a_ego = 0.0f;
  int gear = 0;
  float gas = 0.0f;
  float brake = 0.0f;
  bool gas_pressed = false;
  bool brake_pressed = false;
  float steer_angle = 0.0f;
  bool left_blinker = false;
  bool right_blinker = false;
  bool cruise_enabled = false;
  float cruise_speed = 0.0f;
  bool lead_valid = false;
  float lead_d_rel = 0.0f;
};

class DashcamRecorder {
public:
  DashcamRecorder();
  ~DashcamRecorder();

  bool init(int width, int height, int fps, int segment_sec, double max_storage_gb = 100.0);
  void close();

  void write_frame(const uint8_t* mjpeg, size_t mjpeg_size,
                   uint64_t timestamp, const DashcamOverlayInfo& info);

private:
  struct FrameData {
    std::vector<uint8_t> mjpeg;
    uint64_t timestamp = 0;
    DashcamOverlayInfo info;
  };

  static constexpr size_t MAX_QUEUE_SIZE = 60;

  bool initialized = false;
  std::atomic<bool> running{false};
  int width = 0;
  int height = 0;
  int fps = 20;
  int segment_sec = 180;
  uint64_t max_storage_bytes = 100ULL * 1024ULL * 1024ULL * 1024ULL;
  std::string output_dir;

  std::thread record_thread;
  std::mutex queue_mutex;
  std::condition_variable queue_cv;
  std::deque<FrameData> frame_queue;

  void* fmt_ctx = nullptr;
  void* codec_ctx = nullptr;
  void* stream = nullptr;
  void* pkt = nullptr;
  void* frame = nullptr;

  void* decode_ctx = nullptr;
  void* decode_pkt = nullptr;
  void* decode_frame = nullptr;
  void* overlay_frame = nullptr;
  void* sws_to_yuvj = nullptr;

  std::string current_file;
  int64_t segment_start_time_ns = 0;
  int64_t encode_pts = 0;
  bool first_frame_written = false;

  int write_err_count = 0;
  int decode_send_err_count = 0;
  int decode_recv_err_count = 0;
  int encode_send_err_count = 0;
  int encode_recv_err_count = 0;

  void record_thread_func();
  void process_frame(const FrameData& frame);
  bool init_decoder();
  bool init_encoder();
  bool open_new_segment(uint64_t timestamp);
  void close_current_segment(bool final);
  std::string generate_filename(uint64_t timestamp) const;
  void cleanup_old_files();
  void remove_empty_dirs();

  void overlay_timestamp(AVFrame* avframe, uint64_t timestamp);
  void overlay_vehicle_state(AVFrame* avframe, const DashcamOverlayInfo& info);
  void draw_rect(uint8_t* y, int stride, int x0, int y0, int x1, int y1, uint8_t value);
  void draw_line(uint8_t* y, int stride, int x0, int y0, int x1, int y1, uint8_t value);
  void draw_circle(uint8_t* y, int stride, int cx, int cy, int radius, uint8_t value);
  void draw_disc(uint8_t* y, int stride, int cx, int cy, int radius, uint8_t value);
  void draw_bar(uint8_t* y, int stride, int x0, int y0, int width_px, int height_px,
                float ratio, uint8_t fg, uint8_t bg);
  void draw_char_yuv(uint8_t* y, int stride, int x, int y0, char c, uint8_t value);
  void draw_string(uint8_t* y, int stride, int x, int y0, const std::string& text, uint8_t value);
  void draw_string_cn(uint8_t* y, int stride, int x, int y0, const std::string& text, uint8_t value);
  void draw_icon_bg(uint8_t* y, int stride, int x0, int y0, int w, int h, uint8_t value);
  int icon_lead(AVFrame* avframe, int x, int y, bool present, float distance);
  int icon_brake(AVFrame* avframe, int x, int y, float value);
  int icon_throttle(AVFrame* avframe, int x, int y, float value);
  int icon_steering(AVFrame* avframe, int x, int y, float value, bool active);
  int icon_blinker_l(AVFrame* avframe, int x, int y, bool on);
  int icon_blinker_r(AVFrame* avframe, int x, int y, bool on);
  int icon_high_beam(AVFrame* avframe, int x, int y, bool on);
  int icon_low_beam(AVFrame* avframe, int x, int y, bool on);
  int icon_fog(AVFrame* avframe, int x, int y, bool on);
  int icon_park(AVFrame* avframe, int x, int y, bool on);
  int icon_speed_limit(AVFrame* avframe, int x, int y, bool on);
  int icon_ap(AVFrame* avframe, int x, int y, bool on);
};
