#include "dashcam_recorder.h"
#include "dashcam_fonts.h"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/dict.h>
#include <libavutil/error.h>
#include <libavutil/frame.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dirent.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sys/stat.h>

namespace {

const uint8_t* glyph(char c) {
  static constexpr size_t FONT_COUNT = sizeof(dashcam_fonts::FONT_5X7) / 7;
  size_t index = FONT_COUNT - 1;
  if (c >= '0' && c <= '9') index = static_cast<size_t>(c - '0');
  else if (c >= 'A' && c <= 'Z') index = 15 + static_cast<size_t>(c - 'A');
  else if (c >= 'a' && c <= 'z') index = 15 + static_cast<size_t>(c - 'a');
  else if (c == ':') index = 10;
  else if (c == '-') index = 11;
  else if (c == '.') index = 13;
  else if (c == ' ') index = 14;
  else if (c == '/') index = 35;
  else if (c == 'k') index = 36;
  else if (c == 'm') index = 37;
  else if (c == 'h') index = 38;
  if (index >= FONT_COUNT) return nullptr;
  return dashcam_fonts::FONT_5X7 + index * 7;
}

bool ends_with_slash(const std::string& s) {
  return !s.empty() && (s.back() == '/' || s.back() == '\\');
}

std::string av_err_str(int err) {
  char buf[AV_ERROR_MAX_STRING_SIZE] = {};
  av_strerror(err, buf, sizeof(buf));
  return std::string(buf);
}

}  // namespace

DashcamRecorder::DashcamRecorder() = default;

DashcamRecorder::~DashcamRecorder() {
  close();
}

bool DashcamRecorder::init(int width_, int height_, int fps_, int segment_sec_, double max_storage_gb) {
  if (initialized) return true;
  width = width_;
  height = height_;
  fps = fps_ > 0 ? fps_ : 20;
  segment_sec = segment_sec_ > 0 ? segment_sec_ : 180;
  first_frame_written = false;
  encode_pts = 0;
  segment_start_time_ns = 0;

  // Binary default output root is $HOME/视频/dashcam/ with /tmp as fallback.
  const char* home = std::getenv("HOME");
  output_dir = std::string(home && home[0] != '\0' ? home : "/tmp") + "/视频/dashcam/";
  if (!ends_with_slash(output_dir)) output_dir += "/";

  double storage_gb = max_storage_gb > 0.0 ? max_storage_gb : 100.0;
  max_storage_bytes = static_cast<uint64_t>(storage_gb * 1024.0 * 1024.0 * 1024.0);

  if (system(("mkdir -p '" + output_dir + "'").c_str()) != 0) {
    output_dir = "/tmp/dashcam/";
    if (system("mkdir -p '/tmp/dashcam/'") != 0) {
      std::cerr << "[DASHCAM] Failed to create output dir: " << output_dir << std::endl;
      return false;
    }
  }

  if (!init_decoder()) return false;
  if (!init_encoder()) return false;

  AVFrame* ov = av_frame_alloc();
  if (!ov) {
    std::cerr << "[DASHCAM] Failed to allocate overlay frame buffer" << std::endl;
    return false;
  }
  ov->format = AV_PIX_FMT_YUV420P;
  ov->width = width;
  ov->height = height;
  if (av_frame_get_buffer(ov, 32) < 0) {
    std::cerr << "[DASHCAM] Failed to allocate overlay frame buffer" << std::endl;
    av_frame_free(&ov);
    return false;
  }
  overlay_frame = ov;

  cleanup_old_files();

  running = true;
  record_thread = std::thread(&DashcamRecorder::record_thread_func, this);
  initialized = true;
  std::cout << "[DASHCAM] Initialized: " << width << "x" << height << "@" << fps
            << "fps, segment=" << segment_sec << "s, max_storage=" << storage_gb
            << "GB (async mode)" << std::endl;
  return true;
}

void DashcamRecorder::close() {
  if (!initialized) return;
  running = false;
  queue_cv.notify_all();
  if (record_thread.joinable()) record_thread.join();
  close_current_segment(true);
  if (sws_to_yuvj) {
    sws_freeContext(reinterpret_cast<SwsContext*>(sws_to_yuvj));
    sws_to_yuvj = nullptr;
  }
  if (decode_ctx) avcodec_free_context(reinterpret_cast<AVCodecContext**>(&decode_ctx));
  if (decode_pkt) av_packet_free(reinterpret_cast<AVPacket**>(&decode_pkt));
  if (decode_frame) av_frame_free(reinterpret_cast<AVFrame**>(&decode_frame));
  if (overlay_frame) av_frame_free(reinterpret_cast<AVFrame**>(&overlay_frame));
  if (codec_ctx) avcodec_free_context(reinterpret_cast<AVCodecContext**>(&codec_ctx));
  if (pkt) av_packet_free(reinterpret_cast<AVPacket**>(&pkt));
  if (frame) av_frame_free(reinterpret_cast<AVFrame**>(&frame));
  initialized = false;
}

void DashcamRecorder::write_frame(const uint8_t* mjpeg, size_t mjpeg_size,
                                  uint64_t timestamp, const DashcamOverlayInfo& info) {
  if (!initialized || !running || mjpeg == nullptr || mjpeg_size == 0) return;
  FrameData data;
  data.mjpeg.assign(mjpeg, mjpeg + mjpeg_size);
  data.timestamp = timestamp;
  data.info = info;
  {
    std::lock_guard<std::mutex> lock(queue_mutex);
    if (frame_queue.size() >= MAX_QUEUE_SIZE) frame_queue.pop_front();
    frame_queue.push_back(std::move(data));
  }
  queue_cv.notify_one();
}

std::string DashcamRecorder::generate_filename(uint64_t timestamp) const {
  // Binary derives the directory/file name from the frame's wall-clock
  // timestamp, not from the moment the encoder happens to open the segment.
  std::time_t tt = static_cast<std::time_t>(timestamp / 1000000000ULL);
  std::tm tm_buf = {};
  localtime_r(&tt, &tm_buf);
  std::tm* tm = &tm_buf;

  char day[32];
  std::strftime(day, sizeof(day), "%Y-%m-%d", tm);
  std::filesystem::path dir = std::filesystem::path(output_dir) / day;
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);

  char name[96];
  std::strftime(name, sizeof(name), "dashcam_%H-%M-%S.mp4", tm);
  std::filesystem::path path = dir / name;
  if (std::filesystem::exists(path, ec)) {
    std::snprintf(name, sizeof(name), "dashcam_%02d-%02d-%02d_%06llu.mp4",
                  tm->tm_hour, tm->tm_min, tm->tm_sec,
                  static_cast<unsigned long long>(timestamp % 1000000ULL));
    path = dir / name;
  }
  return path.string();
}

bool DashcamRecorder::init_decoder() {
  if (decode_ctx != nullptr) return true;

  const AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_MJPEG);
  if (!codec) {
    std::cerr << "[DASHCAM] MJPEG decoder not found" << std::endl;
    return false;
  }

  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  if (!ctx) {
    std::cerr << "[DASHCAM] Failed to open MJPEG decoder" << std::endl;
    return false;
  }
  ctx->width = width;
  ctx->height = height;
  if (avcodec_open2(ctx, codec, nullptr) < 0) {
    std::cerr << "[DASHCAM] Failed to open MJPEG decoder" << std::endl;
    avcodec_free_context(&ctx);
    return false;
  }

  decode_ctx = ctx;
  decode_pkt = av_packet_alloc();
  decode_frame = av_frame_alloc();
  return true;
}

bool DashcamRecorder::init_encoder() {
  if (codec_ctx != nullptr) return true;

  const AVCodec* codec = avcodec_find_encoder(AV_CODEC_ID_MJPEG);
  if (!codec) {
    std::cerr << "[DASHCAM] MJPEG encoder not found" << std::endl;
    return false;
  }

  AVCodecContext* ctx = avcodec_alloc_context3(codec);
  if (!ctx) {
    std::cerr << "[DASHCAM] Failed to allocate MJPEG encoder" << std::endl;
    return false;
  }

  ctx->width = width;
  ctx->height = height;
  ctx->time_base = AVRational{1, fps};
  ctx->framerate = AVRational{fps, 1};
  ctx->pix_fmt = AV_PIX_FMT_YUV420P;
  ctx->color_range = AVCOL_RANGE_JPEG;
  ctx->gop_size = fps;

  AVDictionary* opts = nullptr;
  av_dict_set(&opts, "q:v", "3", 0);
  int rc = avcodec_open2(ctx, codec, &opts);
  av_dict_free(&opts);
  if (rc < 0) {
    std::cerr << "[DASHCAM] Failed to open MJPEG encoder" << std::endl;
    avcodec_free_context(&ctx);
    return false;
  }

  codec_ctx = ctx;
  pkt = av_packet_alloc();
  frame = av_frame_alloc();
  return true;
}

bool DashcamRecorder::open_new_segment(uint64_t timestamp) {
  close_current_segment(false);
  current_file = generate_filename(timestamp);
  if (!init_encoder()) return false;

  AVFormatContext* fmt = nullptr;
  AVCodecContext* ctx = reinterpret_cast<AVCodecContext*>(codec_ctx);
  if (avformat_alloc_output_context2(&fmt, nullptr, "mp4", current_file.c_str()) < 0) {
    std::cerr << "[DASHCAM] Failed to alloc output context" << std::endl;
    return false;
  }

  AVStream* st = avformat_new_stream(fmt, nullptr);
  if (!st) {
    std::cerr << "[DASHCAM] Failed to create video stream" << std::endl;
    avformat_free_context(fmt);
    return false;
  }

  if (avcodec_parameters_from_context(st->codecpar, ctx) < 0) {
    std::cerr << "[DASHCAM] Failed to copy codec parameters" << std::endl;
    avformat_free_context(fmt);
    return false;
  }
  st->time_base = ctx->time_base;
  st->r_frame_rate = ctx->framerate;
  st->codecpar->codec_tag = 0;

  if (avio_open(&fmt->pb, current_file.c_str(), AVIO_FLAG_WRITE) < 0) {
    std::cerr << "[DASHCAM] Failed to open file: " << current_file << std::endl;
    avformat_free_context(fmt);
    return false;
  }

  // Fragmented MP4 so a recording cut off by power loss or a crash is still
  // playable (matches the shipped binary's muxer flags).
  AVDictionary* mux_opts = nullptr;
  av_dict_set(&mux_opts, "movflags", "frag_keyframe+empty_moov+default_base_moof", 0);
  int wr = avformat_write_header(fmt, &mux_opts);
  av_dict_free(&mux_opts);
  if (wr < 0) {
    std::cerr << "[DASHCAM] Failed to write header" << std::endl;
    avio_closep(&fmt->pb);
    avformat_free_context(fmt);
    return false;
  }

  fmt_ctx = fmt;
  stream = st;
  encode_pts = 0;
  segment_start_time_ns = static_cast<int64_t>(timestamp);
  std::cout << "[DASHCAM] New segment: " << current_file << std::endl;
  return true;
}

void DashcamRecorder::close_current_segment(bool final) {
  if (fmt_ctx) {
    AVFormatContext* fmt = reinterpret_cast<AVFormatContext*>(fmt_ctx);
    AVCodecContext* ctx = reinterpret_cast<AVCodecContext*>(codec_ctx);
    AVStream* st = reinterpret_cast<AVStream*>(stream);
    AVPacket* packet = reinterpret_cast<AVPacket*>(pkt);
    // Drain buffered encoder packets before writing the trailer, otherwise the
    // last few frames of every segment are lost.
    if (ctx && st && packet) {
      if (avcodec_send_frame(ctx, nullptr) == 0) {
        while (avcodec_receive_packet(ctx, packet) == 0) {
          av_packet_rescale_ts(packet, ctx->time_base, st->time_base);
          packet->stream_index = st->index;
          av_write_frame(fmt, packet);
          av_packet_unref(packet);
        }
      }
    }
    if (fmt->pb) avio_flush(fmt->pb);
    av_write_trailer(fmt);
    if (fmt->pb) avio_closep(&fmt->pb);
    avformat_free_context(fmt);
    fmt_ctx = nullptr;
    stream = nullptr;
  }
  if (final) current_file.clear();
}

void DashcamRecorder::record_thread_func() {
  std::cout << "[DASHCAM] Record thread started" << std::endl;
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
  const uint64_t seg_ns = static_cast<uint64_t>(segment_sec) * 1000000000ULL;
  if (fmt_ctx == nullptr || data.timestamp - static_cast<uint64_t>(segment_start_time_ns) >= seg_ns) {
    close_current_segment(false);
    cleanup_old_files();
    if (!open_new_segment(data.timestamp)) return;
  }
  if (!init_decoder()) return;

  AVCodecContext* ctx = reinterpret_cast<AVCodecContext*>(codec_ctx);
  AVStream* st = reinterpret_cast<AVStream*>(stream);
  AVPacket* packet = reinterpret_cast<AVPacket*>(pkt);
  AVCodecContext* dctx = reinterpret_cast<AVCodecContext*>(decode_ctx);
  AVPacket* dpkt = reinterpret_cast<AVPacket*>(decode_pkt);
  AVFrame* decoded = reinterpret_cast<AVFrame*>(decode_frame);
  AVFrame* overlay = reinterpret_cast<AVFrame*>(overlay_frame);
  if (!ctx || !st || !packet || !dctx || !dpkt || !decoded || !overlay) return;

  av_packet_unref(dpkt);
  if (av_new_packet(dpkt, static_cast<int>(data.mjpeg.size())) < 0) return;
  std::memcpy(dpkt->data, data.mjpeg.data(), data.mjpeg.size());

  int ret = avcodec_send_packet(dctx, dpkt);
  av_packet_unref(dpkt);
  if (ret < 0) {
    decode_send_err_count++;
    if (decode_send_err_count <= 3) {
      std::cerr << "[DASHCAM] avcodec_send_packet failed: " << ret
                << " (size=" << data.mjpeg.size() << ")" << std::endl;
    }
    return;
  }

  ret = avcodec_receive_frame(dctx, decoded);
  if (ret < 0) {
    if (ret != AVERROR(EAGAIN)) {
      decode_recv_err_count++;
      if (decode_recv_err_count <= 3) {
        std::cerr << "[DASHCAM] avcodec_receive_frame failed: " << ret << std::endl;
      }
    }
    return;
  }

  // sws_scale YUVJ420P/YUV420P -> full-range YUV420P overlay frame, matching
  // the shipped binary (critical when the camera negotiates a different
  // resolution or full-range MJPEG).
  if (sws_to_yuvj == nullptr) {
    AVPixelFormat src_fmt = (decoded->format == AV_PIX_FMT_YUVJ420P)
      ? AV_PIX_FMT_YUV420P : static_cast<AVPixelFormat>(decoded->format);
    SwsContext* sws = sws_getContext(decoded->width, decoded->height, src_fmt,
                                     width, height, AV_PIX_FMT_YUV420P,
                                     SWS_BILINEAR, nullptr, nullptr, nullptr);
    if (sws == nullptr) {
      std::cerr << "[DASHCAM] Failed to allocate sws context" << std::endl;
      return;
    }
    int src_range = (decoded->format == AV_PIX_FMT_YUVJ420P) ? 1 : 0;
    sws_setColorspaceDetails(sws, sws_getCoefficients(SWS_CS_DEFAULT), src_range,
                             sws_getCoefficients(SWS_CS_DEFAULT), 1,
                             0, 1 << 16, 1 << 16);
    sws_to_yuvj = sws;
  }

  sws_scale(reinterpret_cast<SwsContext*>(sws_to_yuvj),
            decoded->data, decoded->linesize, 0, decoded->height,
            overlay->data, overlay->linesize);

  overlay_timestamp(overlay, data.timestamp);
  if (data.info.valid) {
    overlay_vehicle_state(overlay, data.info);
  }

  overlay->pts = encode_pts;
  ret = avcodec_send_frame(ctx, overlay);
  if (ret < 0) {
    encode_send_err_count++;
    if (encode_send_err_count <= 20) {
      std::cerr << "[DASHCAM] avcodec_send_frame failed: " << ret
                << " (" << av_err_str(ret) << ") pts=" << encode_pts << std::endl;
    }
    return;
  }

  while (true) {
    av_packet_unref(packet);
    ret = avcodec_receive_packet(ctx, packet);
    if (ret == AVERROR(EAGAIN) || ret == AVERROR_EOF) break;
    if (ret < 0) {
      encode_recv_err_count++;
      if (encode_recv_err_count <= 3) {
        std::cerr << "[DASHCAM] avcodec_receive_packet failed: " << ret << std::endl;
      }
      break;
    }
    av_packet_rescale_ts(packet, ctx->time_base, st->time_base);
    packet->stream_index = st->index;
    int wr = av_write_frame(reinterpret_cast<AVFormatContext*>(fmt_ctx), packet);
    av_packet_unref(packet);
    if (wr < 0) {
      write_err_count++;
      if (write_err_count <= 3) {
        std::cerr << "[DASHCAM] av_write_frame failed: " << wr << std::endl;
      }
    }
  }
  AVFormatContext* fmt = reinterpret_cast<AVFormatContext*>(fmt_ctx);
  if (fmt && fmt->pb) {
    avio_flush(fmt->pb);
  }

  encode_pts++;
  if (encode_pts == 1 && !first_frame_written) {
    first_frame_written = true;
    std::cout << "[DASHCAM] First frame written OK (" << width << "x" << height << ")" << std::endl;
  }
}

void DashcamRecorder::cleanup_old_files() {
  struct FileInfo {
    std::string path;
    uint64_t size;
    time_t mtime;
  };
  std::vector<FileInfo> files;
  uint64_t total = 0;

  // Segments live in per-day subdirectories (matches the shipped binary), so
  // walk the whole tree instead of only the top-level directory.
  std::error_code dir_ec;
  for (std::filesystem::recursive_directory_iterator it(
           output_dir, std::filesystem::directory_options::skip_permission_denied, dir_ec), end;
       !dir_ec && it != end; it.increment(dir_ec)) {
    std::error_code type_ec;
    if (!it->is_regular_file(type_ec)) continue;
    const std::string name = it->path().filename().string();
    if (name.rfind("dashcam_", 0) != 0 || name.size() < 9 ||
        name.substr(name.size() - 4) != ".mp4") {
      continue;
    }
    const std::string path = it->path().string();
    if (path == current_file) continue;
    struct stat st;
    if (stat(path.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) continue;
    files.push_back(FileInfo{path, static_cast<uint64_t>(st.st_size), st.st_mtime});
    total += files.back().size;
  }

  std::cout << "[DASHCAM] Storage: " << (total / (1024ULL * 1024ULL)) << " MB / "
            << (max_storage_bytes / (1024ULL * 1024ULL * 1024ULL)) << " GB" << std::endl;
  if (total <= max_storage_bytes) return;

  std::sort(files.begin(), files.end(), [](const FileInfo& a, const FileInfo& b) {
    return a.mtime < b.mtime;
  });

  for (const auto& f : files) {
    if (total <= max_storage_bytes) break;
    if (unlink(f.path.c_str()) == 0) {
      total -= f.size;
      std::cout << "[DASHCAM] Deleted old file: " << f.path
                << " (" << (f.size / (1024ULL * 1024ULL)) << "MB)" << std::endl;
    }
  }
  std::cout << "[DASHCAM] Cleanup done, storage now: "
            << (total / (1024ULL * 1024ULL)) << " MB" << std::endl;
  remove_empty_dirs();
}

void DashcamRecorder::remove_empty_dirs() {
  std::string cmd = "find '" + output_dir + "' -type d -empty -not -path '" + output_dir + "' -delete 2>/dev/null";
  if (std::system(cmd.c_str()) != 0) {
    std::cerr << "[DASHCAM] Failed to remove empty dirs under " << output_dir << std::endl;
  }
}

void DashcamRecorder::draw_rect(uint8_t* y, int stride, int x0, int y0, int x1, int y1, uint8_t value) {
  x0 = std::max(0, std::min(width - 1, x0));
  x1 = std::max(0, std::min(width - 1, x1));
  y0 = std::max(0, std::min(height - 1, y0));
  y1 = std::max(0, std::min(height - 1, y1));
  if (x0 > x1 || y0 > y1) return;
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
  const std::string charset(dashcam_fonts::CN_CHARSET);
  constexpr size_t CN_CHAR_BYTES = 3;
  constexpr size_t CN_FONT_BYTES = 32;
  constexpr size_t CN_COUNT = sizeof(dashcam_fonts::FONT_CN_16X16) / CN_FONT_BYTES;

  for (size_t i = 0; i < text.size();) {
    const unsigned char c = static_cast<unsigned char>(text[i]);
    if (c < 0x80 || i + CN_CHAR_BYTES > text.size()) {
      draw_char_yuv(y, stride, x, y0, static_cast<char>(c), value);
      x += 6;
      ++i;
      continue;
    }

    const std::string ch = text.substr(i, CN_CHAR_BYTES);
    const size_t pos = charset.find(ch);
    if (pos == std::string::npos || pos / CN_CHAR_BYTES >= CN_COUNT) {
      draw_rect(y, stride, x, y0, x + 15, y0 + 15, value);
    } else {
      const uint8_t* font = dashcam_fonts::FONT_CN_16X16 + (pos / CN_CHAR_BYTES) * CN_FONT_BYTES;
      for (int row = 0; row < 16; ++row) {
        const uint16_t bits = static_cast<uint16_t>((font[row * 2] << 8) | font[row * 2 + 1]);
        for (int col = 0; col < 16; ++col) {
          if (bits & (1u << (15 - col))) {
            draw_rect(y, stride, x + col, y0 + row, x + col, y0 + row, value);
          }
        }
      }
    }
    x += 16;
    i += CN_CHAR_BYTES;
  }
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
  std::time_t tt = static_cast<std::time_t>(timestamp / 1000000000ULL);
  std::tm tm_buf = {};
  localtime_r(&tt, &tm_buf);
  char base[32];
  std::strftime(base, sizeof(base), "%Y-%m-%d %H:%M:%S", &tm_buf);
  char text[48];
  std::snprintf(text, sizeof(text), "%s.%03llu", base,
                static_cast<unsigned long long>((timestamp / 1000000ULL) % 1000ULL));
  const int len = static_cast<int>(std::strlen(text));
  draw_rect(y, stride, 4, 4, 10 + len * 6, 14, 16);
  draw_string(y, stride, 6, 6, text, 235);
}

int DashcamRecorder::icon_lead(AVFrame* f, int x, int y, bool present, float distance) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (present) {
    draw_circle(p, s, x + 16, y + 16, 8, 235);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "%.0f", distance);
    draw_string(p, s, x + 6, y + 30, buf, 235);
  }
  draw_string(p, s, x + 28, y + 6, "LD", 235);
  return x + 48;
}

int DashcamRecorder::icon_brake(AVFrame* f, int x, int y, float value) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  draw_bar(p, s, x + 8, y + 18, 32, 12,
           std::max(0.0f, std::min(1.0f, value)), 235, 80);
  return x + 48;
}

int DashcamRecorder::icon_throttle(AVFrame* f, int x, int y, float value) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  draw_bar(p, s, x + 8, y + 18, 32, 12,
           std::max(0.0f, std::min(1.0f, value)), 200, 80);
  return x + 48;
}

int DashcamRecorder::icon_steering(AVFrame* f, int x, int y, float value, bool active) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, active ? 235 : 30);
  draw_circle(p, s, x + 24, y + 24, 14, active ? 235 : 100);
  const float norm = std::max(-1.0f, std::min(1.0f, value / 300.0f));
  draw_line(p, s, x + 24, y + 12, x + 24 + static_cast<int>(norm * 18), y + 36, 235);
  return x + 48;
}

int DashcamRecorder::icon_blinker_l(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (on) draw_line(p, s, x + 28, y + 12, x + 16, y + 24, 235), draw_line(p, s, x + 16, y + 24, x + 28, y + 36, 235);
  return x + 48;
}

int DashcamRecorder::icon_blinker_r(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (on) draw_line(p, s, x + 20, y + 12, x + 32, y + 24, 235), draw_line(p, s, x + 32, y + 24, x + 20, y + 36, 235);
  return x + 48;
}

int DashcamRecorder::icon_high_beam(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (on) draw_disc(p, s, x + 24, y + 24, 8, 235);
  return x + 48;
}

int DashcamRecorder::icon_low_beam(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (on) draw_rect(p, s, x + 14, y + 20, x + 34, y + 28, 200);
  return x + 48;
}

int DashcamRecorder::icon_fog(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (on) draw_line(p, s, x + 12, y + 24, x + 36, y + 24, 200);
  return x + 48;
}

int DashcamRecorder::icon_park(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (on) draw_string(p, s, x + 21, y + 20, "P", 235);
  return x + 48;
}

int DashcamRecorder::icon_speed_limit(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  if (on) {
    draw_circle(p, s, x + 24, y + 24, 16, 235);
    draw_string(p, s, x + 12, y + 21, "LIM", 16);
  }
  return x + 48;
}

int DashcamRecorder::icon_ap(AVFrame* f, int x, int y, bool on) {
  uint8_t* p = f->data[0];
  int s = f->linesize[0];
  draw_icon_bg(p, s, x, y, 48, 48, 30);
  draw_string(p, s, x + 12, y + 20, "AP", on ? 235 : 80);
  return x + 48;
}

void DashcamRecorder::overlay_vehicle_state(AVFrame* f, const DashcamOverlayInfo& info) {
  uint8_t* p = f->data[0];
  const int stride = f->linesize[0];
  const int speed_kmh = static_cast<int>(3.6f * info.v_ego + 0.5f);

  // Speed (right aligned) + KM/H label
  char speed_text[16];
  std::snprintf(speed_text, sizeof(speed_text), "%d", speed_kmh);
  const int speed_len = static_cast<int>(std::strlen(speed_text));
  const int speed_x = width - 16 - speed_len * 6;
  draw_rect(p, stride, speed_x - 4, 4, width - 4, 18, 32);
  draw_string(p, stride, speed_x, 8, speed_text, 235);
  draw_string(p, stride, width - 70, 64, "KM/H", 235);

  // Cruise SET speed or speed-limit warning icon
  if (info.cruise_enabled) {
    char set_text[24];
    std::snprintf(set_text, sizeof(set_text), "SET %d",
                  static_cast<int>(3.6f * info.cruise_speed + 0.5f));
    const int set_len = static_cast<int>(std::strlen(set_text));
    const int set_x = width - 16 - set_len * 6;
    draw_rect(p, stride, set_x - 4, 84, width - 4, 96, 32);
    draw_string(p, stride, set_x, 88, set_text, 235);
  } else {
    icon_speed_limit(f, width - 64, 104, speed_kmh > 100);
  }

  // Gear box
  const int y0 = height - 80;
  draw_icon_bg(p, stride, 32, y0, 64, 64, 24);
  char gear_char = '-';
  if (info.gear >= 1 && info.gear <= 9) {
    static const char kGears[] = "PDNRSLBEM";
    gear_char = kGears[info.gear - 1];
  }
  draw_string(p, stride, 60, y0 + 26, std::string(1, gear_char), 235);

  // Status icon row
  int x = 112;
  x = icon_ap(f, x, y0, info.cruise_enabled);
  x = icon_throttle(f, x, y0, info.gas);
  x = icon_brake(f, x, y0, info.brake);
  x = icon_steering(f, x, y0, info.steer_angle, std::fabs(info.steer_angle) > 0.01f);
  x = icon_lead(f, x, y0, info.lead_valid, info.lead_d_rel);
  x = icon_park(f, x, y0, speed_kmh == 0 && info.brake_pressed);
  x = icon_high_beam(f, x, y0, false);
  x = icon_low_beam(f, x, y0, true);
  x = icon_fog(f, x, y0, false);
  x = icon_blinker_l(f, x, y0, info.left_blinker);
  x = icon_blinker_r(f, x, y0, info.right_blinker);
  (void)x;
}
