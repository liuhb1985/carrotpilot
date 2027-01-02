#include "camera.h"
#include "camerad.h"
#include "common/util.h"
#include "common/params.h"
#include "cereal/messaging/messaging.h"
#include "msgq/visionipc/visionipc_client.h"
#include "msgq/visionipc/visionipc_server.h"
#include "dashcam_recorder.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <pthread.h>
#include <sched.h>
#include <unistd.h>

static constexpr int CAM_WIDTH = 1920;
static constexpr int CAM_HEIGHT = 1080;
static constexpr int CAM_FPS = 20;
static constexpr const char *ROAD_PCI_PATH = "pci-0000:c4:00.3-usb-0:1.1.1:1.0-video-index0";
static constexpr const char *WIDE_PCI_PATH = "pci-0000:c6:00.4-usb-0:1.2:1.0-video-index0";

// 行车记录仪模式：0=关闭，1=广角，2=长焦(road)。
// 与分发二进制一致：DashcamCamera 参数（UI 写入 0/1/2）> DashcamEnabled=="1"
// > ENABLE_DASHCAM=="1"/"true"。不再读取旧版 DASHCAM_MODE / SAVE_VIDEO。
static int dashcam_camera_mode() {
  const std::string dashcam_cam = Params().get("DashcamCamera");
  if (!dashcam_cam.empty()) {
    const long v = std::strtol(dashcam_cam.c_str(), nullptr, 10);
    if (v == 1 || v == 2) return static_cast<int>(v);
    return 0;
  }
  const std::string enabled = Params().get("DashcamEnabled");
  if (enabled == "1") return 1;
  const char* env = std::getenv("ENABLE_DASHCAM");
  if (env != nullptr && (std::strcmp(env, "1") == 0 || std::strcmp(env, "true") == 0)) {
    return 1;
  }
  return 0;
}

static DashcamOverlayInfo read_dashcam_overlay(SubMaster& sm) {
  sm.update(0);
  DashcamOverlayInfo info;
  if (sm.updated("carState") && sm.valid("carState")) {
    const auto cs = sm["carState"].getCarState();
    info.valid = true;
    info.v_ego = cs.getVEgo();
    info.a_ego = cs.getAEgo();
    info.gear = static_cast<int>(cs.getGearShifter());
    info.gas = cs.getGas();
    info.brake = cs.getBrake();
    info.gas_pressed = cs.getGasPressed();
    info.brake_pressed = cs.getBrakePressed();
    info.steer_angle = cs.getSteeringAngleDeg();
    info.left_blinker = cs.getLeftBlinker();
    info.right_blinker = cs.getRightBlinker();
    const auto cruise = cs.getCruiseState();
    info.cruise_enabled = cruise.getEnabled();
    info.cruise_speed = cruise.getSpeed();
  }
  if (sm.updated("radarState") && sm.valid("radarState")) {
    const auto lead = sm["radarState"].getRadarState().getLeadOne();
    info.lead_valid = lead.getStatus();
    info.lead_d_rel = lead.getDRel();
  }
  return info;
}

// 二进制路径解析：
//   1) 显式 *_PATH 环境变量（ROAD_CAM_PATH / WIDE_ROAD_CAM_PATH）优先，原样使用；
//   2) SUN 环境变量 USE_CAMPATH 存在（即使为空串/0）时：
//        primary 非空 -> /dev/v4l/by-path/<primary>，否则 -> /dev/v4l/by-path/<PCI 固定路径>；
//   3) 未设置 USE_CAMPATH 时：
//        primary 非空 -> /dev/video<primary>，否则 -> /dev/video<default_index>。
static std::string build_camera_path(const char* primary, const char* path_env,
                                     const char* default_index, const char* pci_default) {
  if (path_env != nullptr && path_env[0] != '\0') {
    return std::string(path_env);
  }
  const char* use_campath = std::getenv("USE_CAMPATH");
  if (use_campath != nullptr) {
    const char* id = (primary != nullptr && primary[0] != '\0') ? primary : pci_default;
    return std::string("/dev/v4l/by-path/") + id;
  }
  const char* id = (primary != nullptr && primary[0] != '\0') ? primary : default_index;
  return std::string("/dev/video") + id;
}

void camerad::camera_runner(VisionIpcServer &vipc_server, PubMaster &pm,
                            int segment_sec, double max_storage_gb) {
  // 与二进制一致：等待 modeld 通过 VisionIpcClient 连接首路相机流（阻塞），
  // 不再使用 has_subscribers 超时轮询。
  VisionStreamType wait_stream = VISION_STREAM_ROAD;
  bool have_camera = false;
  for (const CameraConfig& cfg : m_camera_configs) {
    if (cfg.usb_camera != nullptr) {
      wait_stream = cfg.stream_type;
      have_camera = true;
      break;
    }
  }
  if (have_camera) {
    std::cout << "[CAMERA-RUNNER] Waiting for modeld to connect (stream="
              << static_cast<int>(wait_stream) << ")..." << std::endl;
    VisionIpcClient client("camerad", wait_stream, false);
    client.connect(true);
    std::cout << "[CAMERA-RUNNER] modeld connected, starting frames" << std::endl;
  }

  RateKeeper rk("camera_runner", 20.0f, 0.0f);
  SubMaster sm({"carState", "radarState"});

  DashcamRecorder* dashcam = nullptr;
  int dashcam_mode = 0;

  uint32_t frame_id = 1;
  uint64_t last_footprint_ns = 0;
  uint64_t last_fps_log_ns = 0;
  uint64_t frames_logged = 0;

  std::cout << "[CAMERA-RUNNER] Started, controlling " << m_camera_configs.size()
            << " camera(s)" << std::endl;

  while (!m_do_exit) {
    const uint64_t now = nanos_since_boot();

    // 每秒读取一次 DashcamCamera 参数实现热切换（模式 1=广角，2=road）。
    if (now - last_footprint_ns >= 1000000000ULL) {
      const int mode = dashcam_camera_mode();
      if (mode != dashcam_mode) {
        CameraConfig* target = nullptr;
        if (mode == 1) {
          for (CameraConfig& cfg : m_camera_configs) {
            if (cfg.stream_type == VISION_STREAM_WIDE_ROAD && cfg.usb_camera != nullptr) { target = &cfg; break; }
          }
        } else if (mode == 2) {
          for (CameraConfig& cfg : m_camera_configs) {
            if (cfg.stream_type == VISION_STREAM_ROAD && cfg.usb_camera != nullptr) { target = &cfg; break; }
          }
        }
        if (mode == 0) {
          if (dashcam != nullptr) {
            delete dashcam;
            dashcam = nullptr;
          }
          dashcam_mode = 0;
          std::cout << "[DASHCAM] Recording stopped (hot toggle OFF)" << std::endl;
        } else if (target != nullptr) {
          if (dashcam != nullptr) {
            delete dashcam;
            dashcam = nullptr;
          }
          dashcam = new DashcamRecorder();
          if (dashcam->init(target->actual_width, target->actual_height,
                            target->framerate, segment_sec, max_storage_gb)) {
            dashcam_mode = mode;
            std::cout << "[DASHCAM] Recording started ("
                      << (mode == 1 ? "wide" : "road") << " cam, hot toggle)" << std::endl;
          } else {
            std::cerr << "[DASHCAM] Init failed" << std::endl;
            delete dashcam;
            dashcam = nullptr;
            dashcam_mode = 0;
          }
        }
      }
      last_footprint_ns = now;
    }

    const DashcamOverlayInfo overlay = read_dashcam_overlay(sm);

    // 共享时间戳：取所有相机 get_latest_sof() 的最大值；为 0 时用 monotonic
    // 当前时间，保证 VIPC extra 中 road/wide 的 SOF/EOF 完全一致。
    uint64_t shared_ts = 0;
    for (const CameraConfig& cfg : m_camera_configs) {
      if (cfg.usb_camera != nullptr) {
        shared_ts = std::max(shared_ts, cfg.usb_camera->get_latest_sof());
      }
    }
    if (shared_ts == 0) {
      shared_ts = nanos_since_boot();
    }

    for (const CameraConfig& cfg : m_camera_configs) {
      if (cfg.usb_camera == nullptr) continue;
      DashcamRecorder* cam_dashcam = nullptr;
      if (dashcam != nullptr) {
        if (dashcam_mode == 2 && cfg.stream_type == VISION_STREAM_ROAD) cam_dashcam = dashcam;
        if (dashcam_mode == 1 && cfg.stream_type == VISION_STREAM_WIDE_ROAD) cam_dashcam = dashcam;
      }
      cfg.usb_camera->send_yuv(frame_id, vipc_server, pm, cfg.msg_name.c_str(),
                               cfg.stream_type, cam_dashcam, overlay, shared_ts);
    }

    frame_id++;
    frames_logged++;
    rk.keepTime();

    const uint64_t after = nanos_since_boot();
    if (after - last_fps_log_ns >= 1000000000ULL) {
      const double elapsed = last_fps_log_ns != 0
        ? static_cast<double>(after - last_fps_log_ns) / 1e9 : 1.0;
      const double actual_fps = elapsed > 0.0
        ? static_cast<double>(frames_logged) / elapsed : 0.0;
      std::cout << "[FPS] " << actual_fps << " frame_id=" << frame_id;
      for (const CameraConfig& cfg : m_camera_configs) {
        std::cout << " " << cfg.msg_name;
      }
      std::cout << std::endl;
      last_fps_log_ns = after;
      frames_logged = 0;
    }
  }

  std::cout << "[CAMERA-RUNNER] Exiting" << std::endl;
  if (dashcam != nullptr) {
    delete dashcam;
    dashcam = nullptr;
  }
}

void camerad::run() {
  const char* debug_env = std::getenv("CAMERAD_DEBUG");
  const bool debug_enabled = debug_env != nullptr &&
    (std::strcmp(debug_env, "1") == 0 || std::strcmp(debug_env, "true") == 0);
  if (debug_enabled) {
    std::cout << "[DEBUG] Camerad debug mode enabled" << std::endl;
  }

  const bool disable_road = std::getenv("DISABLE_ROAD") != nullptr;
  const bool disable_wide = std::getenv("DISABLE_WIDE_ROAD") != nullptr;

  const char* segment_env = std::getenv("DASHCAM_SEGMENT_SEC");
  int segment_sec = 180;
  if (segment_env != nullptr) {
    segment_sec = static_cast<int>(std::strtol(segment_env, nullptr, 10));
  }
  const char* storage_env = std::getenv("DASHCAM_MAX_STORAGE_GB");
  double max_storage_gb = 100.0;
  if (storage_env != nullptr) {
    max_storage_gb = std::strtod(storage_env, nullptr);
  }
  const char* fps_env = std::getenv("ROAD_CAM_FRAMERATE");
  int fps = CAM_FPS;
  if (fps_env != nullptr) {
    fps = static_cast<int>(std::strtol(fps_env, nullptr, 10));
  }

  const char* road_cam = std::getenv("ROAD_CAM");
  const char* road_cam_path = std::getenv("ROAD_CAM_PATH");
  const char* wide_cam = std::getenv("WIDE_CAM");
  const char* wide_cam_path = std::getenv("WIDE_ROAD_CAM_PATH");

  const bool use_campath = std::getenv("USE_CAMPATH") != nullptr;
  if (debug_enabled) {
    std::cout << "[INFO] Camera path mode: "
              << (use_campath ? "PCI_PATH" : "VIDEO_NUMBER") << std::endl;
  }

  m_width = CAM_WIDTH;
  m_height = CAM_HEIGHT;
  m_fps = fps > 0 ? fps : CAM_FPS;

  std::string road_device = build_camera_path(road_cam, road_cam_path, "0", ROAD_PCI_PATH);
  std::string wide_device = build_camera_path(wide_cam, wide_cam_path, "2", WIDE_PCI_PATH);

  VisionIpcServer vipc_server("camerad");

  if (!disable_road) {
    CameraConfig cfg;
    cfg.msg_name = "roadCameraState";
    cfg.stream_type = VISION_STREAM_ROAD;
    cfg.cam_id = road_cam ? road_cam : "";
    cfg.device_path = road_device;
    cfg.width = m_width;
    cfg.height = m_height;
    cfg.framerate = m_fps;
    cfg.actual_width = m_width;
    cfg.actual_height = m_height;
    m_camera_configs.push_back(std::move(cfg));
  }
  if (!disable_wide) {
    CameraConfig cfg;
    cfg.msg_name = "wideRoadCameraState";
    cfg.stream_type = VISION_STREAM_WIDE_ROAD;
    cfg.cam_id = wide_cam ? wide_cam : "";
    cfg.device_path = wide_device;
    cfg.width = m_width;
    cfg.height = m_height;
    cfg.framerate = m_fps;
    cfg.actual_width = m_width;
    cfg.actual_height = m_height;
    m_camera_configs.push_back(std::move(cfg));
  }

  if (m_camera_configs.empty()) {
    std::cout << "WARNING: No cameras enabled!" << std::endl;
    std::cerr << "No camera threads started, aborting" << std::endl;
    return;
  }

  // 逐路检查设备存在、初始化并 stream_on，与二进制一致先 access() 跳过不存在的设备。
  for (auto it = m_camera_configs.begin(); it != m_camera_configs.end();) {
    CameraConfig& cfg = *it;
    if (access(cfg.device_path.c_str(), F_OK) != 0) {
      std::cout << "[WARN] Camera device not found, skipping: " << cfg.device_path << std::endl;
      it = m_camera_configs.erase(it);
      continue;
    }
    cfg.usb_camera = std::make_unique<camera>(cfg.device_path.c_str(), cfg.msg_name.c_str(),
                                              cfg.width, cfg.height, cfg.framerate);
    if (!cfg.usb_camera->init(cfg.device_path.c_str(), cfg.width, cfg.height, cfg.framerate)) {
      std::cerr << "[WARN] Failed to initialize camera: " << cfg.device_path << std::endl;
      cfg.usb_camera.reset();
      it = m_camera_configs.erase(it);
      continue;
    }
    cfg.actual_width = cfg.usb_camera->get_actual_width();
    cfg.actual_height = cfg.usb_camera->get_actual_height();
    if (!cfg.usb_camera->start()) {
      std::cerr << "[WARN] Failed to start camera: " << cfg.device_path << std::endl;
      cfg.usb_camera.reset();
      it = m_camera_configs.erase(it);
      continue;
    }
    std::cout << "[OK] Camera ready: " << cfg.msg_name << " (" << cfg.actual_width << "x"
              << cfg.actual_height << "@" << cfg.framerate << "fps)" << std::endl;
    ++it;
  }

  if (m_camera_configs.empty()) {
    std::cout << "WARNING: No cameras enabled!" << std::endl;
    std::cerr << "No camera threads started, aborting" << std::endl;
    return;
  }

  std::vector<const char*> msg_names;
  for (const CameraConfig& cfg : m_camera_configs) {
    msg_names.push_back(cfg.msg_name.c_str());
    vipc_server.create_buffers(cfg.stream_type, 18, cfg.actual_width, cfg.actual_height);
  }
  PubMaster pm(msg_names);
  vipc_server.start_listener();

  // 每路相机一个读线程，绑定到 CPU core 2,3,... 并打印启动日志。
  std::vector<std::thread> readers;
  int core = 2;
  for (const CameraConfig& cfg : m_camera_configs) {
    if (cfg.usb_camera == nullptr) continue;
    const int this_core = core++;
    std::cout << "[INFO] Starting reading_loop for " << cfg.msg_name
              << " → CPU core " << this_core << std::endl;
    camera* cam = cfg.usb_camera.get();
    readers.emplace_back([cam, this_core]() {
      cpu_set_t set;
      CPU_ZERO(&set);
      CPU_SET(this_core, &set);
      pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
      cam->reading_loop();
    });
  }
  usleep(500000);
  std::cout << "[INFO] Camerad started with " << readers.size() << " reading thread(s)"
            << std::endl;

  camera_runner(vipc_server, pm, segment_sec, max_storage_gb);

  for (auto& t : readers) {
    if (t.joinable()) t.join();
  }
  for (const CameraConfig& cfg : m_camera_configs) {
    if (cfg.usb_camera != nullptr) cfg.usb_camera->stop();
  }
  std::cout << "[INFO] All threads exited" << std::endl;
}
