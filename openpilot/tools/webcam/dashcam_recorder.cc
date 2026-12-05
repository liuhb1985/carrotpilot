#include "dashcam_recorder.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/dict.h>
#include <libavutil/frame.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
}

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sys/stat.h>

namespace {

const uint8_t FONT_5X7[][7] = {
  {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}, // 0
  {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}, // 1
  {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}, // 2
  {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E}, // 3
  {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}, // 4
  {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}, // 5
  {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}, // 6
  {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}, // 7
  {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}, // 8
  {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}, // 9
  {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}, // A
  {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}, // B
  {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}, // C
  {0x1E,0x11,0x11,0x11,0x11,0x11,0x1E}, // D
  {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}, // E
  {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}, // F
  {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}, // G
  {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}, // H
  {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}, // I
  {0x07,0x02,0x02,0x02,0x02,0x12,0x0C}, // J
  {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, // K
  {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}, // L
  {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}, // M
  {0x11,0x19,0x15,0x13,0x11,0x11,0x11}, // N
  {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}, // O
  {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}, // P
  {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}, // Q
  {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}, // R
  {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}, // S
  {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}, // T
  {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}, // U
  {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}, // V
  {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}, // W
  {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}, // X
  {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}, // Y
  {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}, // Z
  {0x00,0x00,0x04,0x00,0x04,0x00,0x00}, // :
  {0x00,0x00,0x00,0x0F,0x00,0x00,0x00}, // -
  {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}, // .
  {0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // space
};

const uint8_t* glyph(char c) {
  if (c >= '0' && c <= '9') return FONT_5X7[c - '0'];
  if (c >= 'A' && c <= 'Z') return FONT_5X7[10 + (c - 'A')];
  if (c >= 'a' && c <= 'z') return FONT_5X7[10 + (c - 'a')];
  switch (c) {
    case ':': return FONT_5X7[36];
    case '-': return FONT_5X7[37];
    case '.': return FONT_5X7[38];
    case ' ': return FONT_5X7[39];
    default: return nullptr;
  }
}

bool ends_with_slash(const std::string& s) {
  return !s.empty() && (s.back() == '/' || s.back() == '\\');
}

}  // namespace

DashcamRecorder::DashcamRecorder() = default;

DashcamRecorder::~DashcamRecorder() {
  close();
}

bool DashcamRecorder::init(int width_, int height_, int fps_, double max_storage_gb) {
  if (initialized) return true;
  width = width_;
  height = height_;
  fps = fps_ > 0 ? fps_ : 20;
  first_frame_written = false;

  const char* path_env = std::getenv("PATH_VIDEOS");
  output_dir = (path_env && path_env[0] != '\0') ? path_env : "/dashcam/";
  if (!ends_with_slash(output_dir)) output_dir += "/";

  const char* segment_env = std::getenv("DASHCAM_SEGMENT_SEC");
  segment_sec = segment_env ? std::atoi(segment_env) : 60;
  if (segment_sec <= 0) segment_sec = 60;

  const char* storage_env = std::getenv("DASHCAM_MAX_STORAGE_GB");
  double storage_gb = storage_env ? std::atof(storage_env) : max_storage_gb;
  if (storage_gb <= 0.0) storage_gb = 16.0;
  max_storage_bytes = static_cast<uint64_t>(storage_gb * 1024.0 * 1024.0 * 1024.0);

  try {
    std::filesystem::create_directories(output_dir);
  } catch (const std::exception&) {
    output_dir = "./videos/";
    try {
      std::filesystem::create_directories(output_dir);
    } catch (const std::exception& e) {
      std::cerr << "[DASHCAM] Failed to create output dir: " << e.what() << std::endl;
      return false;
    }
  }

  running = true;
  record_thread = std::thread(&DashcamRecorder::record_thread_func, this);
  initialized = true;
  std::cout << "[DASHCAM] Initialized: " << output_dir
            << " fps=" << fps << " segment=" << segment_sec << "s" << std::endl;
  return true;
}

void DashcamRecorder::close() {
  if (!initialized) return;
  running = false;
  queue_cv.notify_all();
  if (record_thread.joinable()) record_thread.join();
  close_current_segment(true);
  initialized = false;
}

void DashcamRecorder::write_frame(const uint8_t* nv12, uint64_t timestamp_sof,
                                  uint64_t timestamp_eof, const DashcamOverlayInfo& info) {
  if (!initialized || !running || nv12 == nullptr) return;
  const size_t expected = static_cast<size_t>(width) * height * 3 / 2;
  FrameData data;
  data.nv12.assign(nv12, nv12 + expected);
  data.timestamp_sof = timestamp_sof;
  data.timestamp_eof = timestamp_eof;
  data.info = info;
  {
    std::lock_guard<std::mutex> lock(queue_mutex);
    if (frame_queue.size() >= MAX_QUEUE_SIZE) frame_queue.pop_front();
    frame_queue.push_back(std::move(data));
  }
  queue_cv.notify_one();
}

std::string DashcamRecorder::generate_filename(uint64_t timestamp) const {
  (void)timestamp;
  auto now = std::chrono::system_clock::now();
  std::time_t tt = std::chrono::system_clock::to_time_t(now);
  std::tm* tm = std::localtime(&tt);
  char name[96];
  std::snprintf(name, sizeof(name), "dashcam_%02d-%02d-%02d.mp4",
                tm->tm_hour, tm->tm_min, tm->tm_sec);
  std::string path = output_dir + name;
  std::ifstream f(path);
  if (f.good()) {
    std::snprintf(name, sizeof(name), "dashcam_%02d-%02d-%02d_%06llu.mp4",
                  tm->tm_hour, tm->tm_min, tm->tm_sec,
                  static_cast<unsigned long long>(timestamp % 1000000ULL));
    path = output_dir + name;
  }
  return path;
}

bool DashcamRecorder::init_encoder() {
  AVFormatContext* fmt = nullptr;
  if (avformat_alloc_output_context2(&fmt, nullptr, "mp4", current_file.c_str()) < 0) {
    std::cerr << "[DASHCAM] Failed to alloc output context" << std::endl;
    return false;
  }

  const AVCodec* codec = avcodec_find_encoder(AV_CODEC_ID_MJPEG);
  if (!codec) {
    std::cerr << "[DASHCAM] MJPEG encoder not found" << std::endl;
    avformat_free_context(fmt);
    return false;
  }

  AVStream* st = avformat_new_stream(fmt, nullptr);
  if (!st) {
    std::cerr << "[DASHCAM] Failed to create video stream" << std::endl;
    avformat_free_context(fmt);
    return false;
  }

  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  if (!ctx) {
    std::cerr << "[DASHCAM] Failed to allocate MJPEG encoder" << std::endl;
    avformat_free_context(fmt);
    return false;
  }

  ctx->width = width;
  ctx->height = height;
  ctx->time_base = AVRational{1, fps};
  ctx->framerate = AVRational{fps, 1};
  ctx->pix_fmt = AV_PIX_FMT_YUVJ420P;
  ctx->gop_size = fps;

  AVDictionary* opts = nullptr;
  av_dict_set(&opts, "q:v", "3", 0);
  int rc = avcodec_open2(ctx, codec, &opts);
  av_dict_free(&opts);
  if (rc < 0) {
    std::cerr << "[DASHCAM] Failed to open MJPEG encoder" << std::endl;
    avcodec_free_context(&ctx);
    avformat_free_context(fmt);
    return false;
  }

  st->codecpar->codec_id = AV_CODEC_ID_MJPEG;
  st->codecpar->codec_type = AVMEDIA_TYPE_VIDEO;
  st->codecpar->width = width;
  st->codecpar->height = height;
  st->time_base = ctx->time_base;
  st->r_frame_rate = ctx->framerate;
  st->codec_tag = 0;

  if (avio_open(&fmt->pb, current_file.c_str(), AVIO_FLAG_WRITE) < 0) {
    std::cerr << "[DASHCAM] Failed to open file: " << current_file << std::endl;
    avcodec_free_context(&ctx);
    avformat_free_context(fmt);
    return false;
  }

  if (avformat_write_header(fmt, nullptr) < 0) {
    std::cerr << "[DASHCAM] Failed to write header" << std::endl;
    avio_closep(&fmt->pb);
    avcodec_free_context(&ctx);
    avformat_free_context(fmt);
    return false;
  }

  fmt_ctx = fmt;
  codec_ctx = ctx;
  stream = st;
  pkt = av_packet_alloc();
  frame = av_frame_alloc();
  frame_count = 0;
  segment_frames = 0;
  return true;
}

bool DashcamRecorder::open_new_segment(uint64_t timestamp) {
  close_current_segment(false);
  current_file = generate_filename(timestamp);
  if (!init_encoder()) return false;

  std::cout << "[DASHCAM] New segment: " << current_file << std::endl;
  cleanup_old_files();
  return true;
}

void DashcamRecorder::close_current_segment(bool final) {
  if (fmt_ctx) {
    AVFormatContext* fmt = reinterpret_cast<AVFormatContext*>(fmt_ctx);
    av_write_trailer(fmt);
    if (fmt->pb) avio_closep(&fmt->pb);
    avformat_free_context(fmt);
    fmt_ctx = nullptr;
    stream = nullptr;
    if (!final && !current_file.empty()) {
      std::cout << "[DASHCAM] Segment closed: " << current_file << std::endl;
    }
  }
  if (codec_ctx) {
    avcodec_free_context(reinterpret_cast<AVCodecContext**>(&codec_ctx));
  }
  if (pkt) {
    av_packet_free(reinterpret_cast<AVPacket**>(&pkt));
  }
  if (frame) {
    av_frame_free(reinterpret_cast<AVFrame**>(&frame));
  }
  if (final) current_file.clear();
}

void DashcamRecorder::record_thread_func() {
  while (running) {
    FrameData data;
    {
      std::unique_lock<std::mutex> lock(queue_mutex);
      queue_cv.wait(lock, [&] { return !running || !frame_queue.empty(); });
      if (!running && frame_queue.empty()) break;
      data = std::move(frame_queue.front());
      frame_queue.pop_front();
    }
    process_frame(data);
  }
  std::cout << "[DASHCAM] Record thread exited" << std::endl;
}

void DashcamRecorder::process_frame(const FrameData& data) {
  if (width <= 0 || height <= 0) return;
  if (!fmt_ctx && !open_new_segment(data.timestamp_sof)) return;

  const size_t y_size = static_cast<size_t>(width) * height;
  if (data.nv12.size() < y_size * 3 / 2) return;

  AVFrame* avframe = reinterpret_cast<AVFrame*>(frame);
  AVCodecContext* ctx = reinterpret_cast<AVCodecContext*>(codec_ctx);
  AVStream* st = reinterpret_cast<AVStream*>(stream);
  AVPacket* packet = reinterpret_cast<AVPacket*>(pkt);
  if (!avframe || !ctx || !st || !packet) return;

  avframe->format = AV_PIX_FMT_YUVJ420P;
  avframe->width = width;
  avframe->height = height;
  if (avframe->data[0] == nullptr) {
    if (av_frame_get_buffer(avframe, 32) < 0) return;
  } else if (av_frame_make_writable(avframe) < 0) {
    return;
  }

  std::memcpy(avframe->data[0], data.nv12.data(), y_size);
  for (int row = 0; row < height / 2; ++row) {
    const uint8_t* src = data.nv12.data() + y_size + row * width * 2;
    std::memcpy(avframe->data[1] + row * avframe->linesize[1], src, width / 2);
    std::memcpy(avframe->data[2] + row * avframe->linesize[2], src + width / 2, width / 2);
  }

  overlay_timestamp(avframe, data.timestamp_sof);
  overlay_vehicle_state(avframe, data.info);

  avframe->pts = frame_count++;

  if (avcodec_send_frame(ctx, avframe) < 0) {
    encode_send_err_count++;
    return;
  }

  while (true) {
    av_packet_unref(packet);
    int ret = avcodec_receive_packet(ctx, packet);
    if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) break;
    if (ret < 0) {
      encode_recv_err_count++;
      break;
    }
    av_packet_rescale_ts(packet, ctx->time_base, st->time_base);
    packet->stream_index = st->index;
    int wr = av_interleaved_write_frame(reinterpret_cast<AVFormatContext*>(fmt_ctx), packet);
    if (wr < 0) {
      write_err_count++;
      std::cerr << "[DASHCAM] av_write_frame failed: " << wr << std::endl;
    }
  }

  if (!first_frame_written) {
    first_frame_written = true;
    std::cout << "[DASHCAM] First frame written OK (" << current_file << ")" << std::endl;
  }

  if (++segment_frames >= fps * segment_sec) {
    close_current_segment(false);
    open_new_segment(data.timestamp_eof);
  }
}

void DashcamRecorder::cleanup_old_files() {
  DIR* dir = opendir(output_dir.c_str());
  if (!dir) return;

  struct FileInfo {
    std::string path;
    uint64_t size;
    time_t mtime;
  };
  std::vector<FileInfo> files;
  uint64_t total = 0;

  while (dirent* entry = readdir(dir)) {
    std::string name = entry->d_name;
    if (name.rfind("dashcam_", 0) != 0 || name.size() < 9 ||
        name.substr(name.size() - 4) != ".mp4") {
      continue;
    }
    std::string path = output_dir + name;
    if (path == current_file) continue;
    struct stat st;
    if (stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) continue;
    FileInfo info{path, static_cast<uint64_t>(st.st_size), st.st_mtime};
    files.push_back(info);
    total += info.size;
  }
  closedir(dir);

  std::cout << "[DASHCAM] Storage: " << total << " / " << max_storage_bytes << std::endl;
  if (total <= max_storage_bytes) return;

  std::sort(files.begin(), files.end(), [](const FileInfo& a, const FileInfo& b) {
    return a.mtime < b.mtime;
  });

  for (const auto& f : files) {
    if (total <= max_storage_bytes) break;
    if (std::remove(f.path.c_str()) == 0) {
      total -= f.size;
      std::cout << "[DASHCAM] Deleted old file: " << f.path << std::endl;
    }
  }
  std::cout << "[DASHCAM] Cleanup done, storage now: " << total << std::endl;
}

void DashcamRecorder::draw_rect(uint8_t* y, int stride, int x0, int y0, int x1, int y1, uint8_t value) {
  x0 = std::max(0, std::min(width - 1, x0));
  x1 = std::max(0, std::min(width - 1, x1));
  y0 = std::max(0, std::min(height - 1, y0));
  y1 = std::max(0, std::min(height - 1, y1));
  for (int yy = y0; yy <= y1; ++yy) {
    std::memset(y + yy * stride + x0, value, x1 - x0 + 1);
  }
}

void DashcamRecorder::draw_line(uint8_t* y, int stride, int x0, int y0, int x1, int y1, uint8_t value) {
  int dx = std::abs(x1 - x0);
  int dy = -std::abs(y1 - y0);
  int sx = x0 < x1 ? 1 : -1;
  int sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  while (true) {
    draw_rect(y, stride, x0, y0, x0, y0, value);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

void DashcamRecorder::draw_circle(uint8_t* y, int stride, int cx, int cy, int radius, uint8_t value) {
  int x = radius, yy = 0, err = 0;
  while (x >= yy) {
    draw_rect(y, stride, cx + x, cy + yy, cx + x, cy + yy, value);
    draw_rect(y, stride, cx + yy, cy + x, cx + yy, cy + x, value);
    draw_rect(y, stride, cx - yy, cy + x, cx - yy, cy + x, value);
    draw_rect(y, stride, cx - x, cy + yy, cx - x, cy + yy, value);
    draw_rect(y, stride, cx - x, cy - yy, cx - x, cy - yy, value);
    draw_rect(y, stride, cx - yy, cy - x, cx - yy, cy - x, value);
    draw_rect(y, stride, cx + yy, cy - x, cx + yy, cy - x, value);
    draw_rect(y, stride, cx + x, cy - yy, cx + x, cy - yy, value);
    yy++;
    if (err <= 0) { err += 2 * yy + 1; }
    if (err > 2 * (yy - x)) { x--; err -= 2 * x + 1; }
  }
}

void DashcamRecorder::draw_disc(uint8_t* y, int stride, int cx, int cy, int radius, uint8_t value) {
  for (int r = 0; r <= radius; ++r) draw_circle(y, stride, cx, cy, r, value);
}

void DashcamRecorder::draw_bar(uint8_t* y, int stride, int x0, int y0, int w, int h,
                               float ratio, uint8_t fg, uint8_t bg) {
  draw_rect(y, stride, x0, y0, x0 + w, y0 + h, bg);
  int fill = static_cast<int>(std::max(0.0f, std::min(1.0f, ratio)) * w);
  if (fill > 0) draw_rect(y, stride, x0, y0, x0 + fill, y0 + h, fg);
}

void DashcamRecorder::draw_char_yuv(uint8_t* y, int stride, int x, int y0, char c, uint8_t value) {
  const uint8_t* g = glyph(c);
  if (!g) {
    draw_rect(y, stride, x, y0, x + 4, y0 + 6, value);
    return;
  }
  for (int row = 0; row < 7; ++row) {
    for (int col = 0; col < 5; ++col) {
      if (g[row] & (1 << (4 - col))) {
        draw_rect(y, stride, x + col, y0 + row, x + col, y0 + row, value);
      }
    }
  }
}

void DashcamRecorder::draw_string(uint8_t* y, int stride, int x, int y0, const std::string& text, uint8_t value) {
  for (char c : text) {
    draw_char_yuv(y, stride, x, y0, c, value);
    x += 6;
  }
}

void DashcamRecorder::draw_string_cn(uint8_t* y, int stride, int x, int y0, const std::string& text, uint8_t value) {
  draw_string(y, stride, x, y0, text, value);
}

void DashcamRecorder::draw_icon_bg(uint8_t* y, int stride, int x0, int y0, int w, int h, uint8_t value) {
  draw_rect(y, stride, x0, y0, x0 + w, y0, value);
  draw_rect(y, stride, x0, y0 + h, x0 + w, y0 + h, value);
  draw_rect(y, stride, x0, y0, x0, y0 + h, value);
  draw_rect(y, stride, x0 + w, y0, x0 + w, y0 + h, value);
}

void DashcamRecorder::overlay_timestamp(AVFrame* avframe, uint64_t timestamp) {
  uint8_t* y = avframe->data[0];
  int stride = avframe->linesize[0];
  auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm* tm = std::localtime(&now);
  char text[48];
  std::snprintf(text, sizeof(text), "%02d:%02d:%02d.%03llu",
                tm->tm_hour, tm->tm_min, tm->tm_sec,
                static_cast<unsigned long long>((timestamp / 1000000ULL) % 1000ULL));
  draw_rect(y, stride, 4, 4, 8 + std::strlen(text) * 6, 14, 16);
  draw_string(y, stride, 6, 6, text, 235);
}

void DashcamRecorder::icon_lead(AVFrame* f, int x, int y, bool present, float distance) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 20, 20, 80);
  if (present) draw_circle(p, s, x + 10, y + 10, 6, 235);
  draw_string(p, s, x + 24, y + 6, "LD", 235);
  (void)distance;
}

void DashcamRecorder::icon_brake(AVFrame* f, int x, int y, float value) {
  draw_bar(f->data[0], f->linesize[0], x, y, 28, 6, value, 235, 60);
}

void DashcamRecorder::icon_throttle(AVFrame* f, int x, int y, float value) {
  draw_bar(f->data[0], f->linesize[0], x, y, 28, 6, value, 200, 60);
}

void DashcamRecorder::icon_steering(AVFrame* f, int x, int y, float value, bool active) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 22, 22, active ? 235 : 80);
  draw_circle(p, s, x + 11, y + 11, 7, active ? 235 : 100);
  draw_line(p, s, x + 11, y + 4, x + 11 + static_cast<int>(value * 8), y + 18, 235);
}

void DashcamRecorder::icon_blinker_l(AVFrame* f, int x, int y, bool on) {
  if (on) draw_rect(f->data[0], f->linesize[0], x, y, x + 12, y + 8, 235);
}

void DashcamRecorder::icon_blinker_r(AVFrame* f, int x, int y, bool on) {
  if (on) draw_rect(f->data[0], f->linesize[0], x, y, x + 12, y + 8, 235);
}

void DashcamRecorder::icon_high_beam(AVFrame* f, int x, int y, bool on) {
  if (on) draw_circle(f->data[0], f->linesize[0], x + 6, y + 6, 5, 235);
}

void DashcamRecorder::icon_low_beam(AVFrame* f, int x, int y, bool on) {
  if (on) draw_rect(f->data[0], f->linesize[0], x, y + 4, x + 14, y + 8, 200);
}

void DashcamRecorder::icon_fog(AVFrame* f, int x, int y, bool on) {
  if (on) draw_line(f->data[0], f->linesize[0], x, y + 6, x + 16, y + 6, 200);
}

void DashcamRecorder::icon_park(AVFrame* f, int x, int y, bool on) {
  if (on) draw_string(f->data[0], f->linesize[0], x, y, "P", 235);
}

void DashcamRecorder::icon_speed_limit(AVFrame* f, int x, int y, bool on) {
  if (on) {
    draw_circle(f->data[0], f->linesize[0], x + 9, y + 9, 8, 235);
    draw_string(f->data[0], f->linesize[0], x + 4, y + 5, "SL", 16);
  }
}

void DashcamRecorder::icon_ap(AVFrame* f, int x, int y, bool on) {
  if (on) draw_string(f->data[0], f->linesize[0], x, y, "AP", 235);
}

void DashcamRecorder::overlay_vehicle_state(AVFrame* f, const DashcamOverlayInfo& info) {
  const int y0 = height - 46;
  icon_lead(f, 8, y0, info.lead_valid, info.lead_d_rel);
  icon_brake(f, 60, y0 + 4, info.brake ? 1.0f : 0.0f);
  icon_throttle(f, 60, y0 + 14, info.throttle ? 1.0f : 0.0f);
  icon_steering(f, 104, y0, info.steer_angle, std::fabs(info.steer_angle) > 0.01f);
  icon_blinker_l(f, 142, y0, info.left_blinker);
  icon_blinker_r(f, 158, y0, info.right_blinker);
  icon_high_beam(f, 180, y0, info.high_beam);
  icon_low_beam(f, 200, y0, info.low_beam);
  icon_fog(f, 224, y0, info.fog);
  icon_park(f, 248, y0, info.park);
  icon_speed_limit(f, 266, y0, info.speed_limit > 0.0f);
  icon_ap(f, 296, y0, info.ap);
}
