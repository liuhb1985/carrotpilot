#include "camera.h"
#include "camerad.h"
#include "common/util.h"
#include "common/params.h"
#include "cereal/messaging/messaging.h"
#include "dashcam_recorder.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <utility>

#include <sys/stat.h>

#define USE_ROADCAMERASTATE
#define USE_WIDEROADCAMERASTATE
#define CAM_WIDTH 1920//2592//1920
#define CAM_HEIGHT 1080//1944//1080
#define CAM_FPS 20

bool __dashcam_active = false;
double __dashcam_max_storage = 100.0;
DashcamRecorder* __dashcam_recorder = nullptr;
int __dashcam_segment_sec = 180;
uint64_t __last_dashcam_check_ns = 0;
bool __use_wide_cam = false;
static bool __wide_cam_available = false;

static bool parse_bool_value(const std::string& value) {
  return value == "1" || value == "true" || value == "True" || value == "TRUE" || value == "yes";
}

// 行车记录仪摄像头选择：0=关闭，1=广角，2=长焦(road)。
// 优先级与分发二进制一致：DashcamCamera 参数（UI 写入 0/1/2）> DashcamEnabled 参数
// > ENABLE_DASHCAM 环境变量 > 旧版 DASHCAM_MODE（环境变量/参数）。
static int dashcam_camera_mode() {
  const std::string dashcam_cam = Params().get("DashcamCamera");
  if (!dashcam_cam.empty()) {
    const long v = std::strtol(dashcam_cam.c_str(), nullptr, 10);
    if (v == 1) return 1;
    if (v == 2) return 2;
    return 0;
  }
  const std::string enabled = Params().get("DashcamEnabled");
  if (parse_bool_value(enabled)) {
    return 1;
  }
  const char* env = std::getenv("ENABLE_DASHCAM");
  if (env != nullptr && env[0] != '\0') {
    return (std::string(env) == "1" || std::string(env) == "true") ? 1 : 0;
  }
  const char* mode_env = std::getenv("DASHCAM_MODE");
  if (mode_env != nullptr && mode_env[0] != '\0') {
    return (parse_bool_value(mode_env) || std::string(mode_env) != "0") ? 1 : 0;
  }
  const std::string mode_param = Params().get("DASHCAM_MODE");
  if (!mode_param.empty()) {
    return (parse_bool_value(mode_param) || mode_param != "0") ? 1 : 0;
  }
  return 0;
}

static bool legacy_saving_enabled() {
  const char* env = std::getenv("SAVE_VIDEO");
  return env != nullptr && env[0] != '\0' && parse_bool_value(env);
}

static DashcamOverlayInfo read_dashcam_overlay(SubMaster& sm) {
  sm.update(0);
  DashcamOverlayInfo info;
  if (sm.valid("carState")) {
    const auto cs = sm["carState"].getCarState();
    info.v_ego = cs.getVEgo();
    info.a_ego = cs.getAEgo();
    info.steer_angle = std::max(-1.0f, std::min(1.0f, cs.getSteeringAngleDeg() / 300.0f));
    info.brake = cs.getBrake() > 0.05f || cs.getBrakeLights();
    info.throttle = cs.getGas() > 0.05f;
    info.left_blinker = cs.getLeftBlinker();
    info.right_blinker = cs.getRightBlinker();
    info.park = cs.getGearShifter() == cereal::CarState::GearShifter::PARK;
  }
  if (sm.valid("radarState")) {
    const auto lead = sm["radarState"].getRadarState().getLeadOne();
    info.lead_valid = lead.getStatus();
    info.lead_d_rel = lead.getDRel();
  }
  if (sm.valid("controlsState")) {
    info.ap = sm["controlsState"].getControlsState().getActiveLaneLine();
  }
  return info;
}

static std::string detect_videos_path() {
  const char* candidates[] = {"./videos/", "../videos/", "../../videos/"};
  for (const char* path : candidates) {
    struct stat st;
    if (stat(path, &st) == 0 && S_ISDIR(st.st_mode)) {
      return path;
    }
  }
  // 如果所有候选目录都不存在，显式检查并创建 ./videos/
  if (!util::file_exists("./videos/")) {
    util::create_directories("./videos/", 0777);
  }
  return "./videos/"; 
}

std::string PATH_VIDEOS = detect_videos_path(); // Save record videos.

// 等待 modeld 订阅指定 VisionIPC 流；返回首次连上的时刻（ns），超时返回 0。
// 对齐二进制的 connect_to_vipc_server(const std::string&, bool) 语义。
static uint64_t connect_to_vipc_server(VisionIpcServer &server, VisionStreamType stream,
                                       uint64_t wait_start_ns, uint64_t timeout_ns) {
  if (server.has_subscribers(stream)) {
    return wait_start_ns;
  }
  while (!server.has_subscribers(stream)) {
    const uint64_t now = nanos_since_boot();
    if (timeout_ns > 0 && now - wait_start_ns >= timeout_ns) {
      return 0;
    }
    usleep(50000);
  }
  return nanos_since_boot();
}

// 检查是否为视频设备文件
int is_video_device(const char *name) {
    return strncmp(name, "video", 5) == 0;
}

static std::string resolve_camera_path(const char* cam_id) {
  if (!cam_id || strlen(cam_id) == 0) return "";
  std::string id = cam_id;

  // 如果已经是绝对路径，直接返回
  if (id[0] == '/') return id;
  
  // 如果是 pci- 开头的总线路径
  if (id.find("pci-") == 0) {
    return "/dev/v4l/by-path/" + id;
  }

  // 如果设置了 USE_CAMPATH
  const char* use_campath = getenv("USE_CAMPATH");
  if (use_campath && strlen(use_campath) > 0) {
    return "/dev/v4l/by-path/" + id;
  }

  // 默认视为数字索引
  return "/dev/video" + id;
}

// 获取视频设备信息
const char * query_device(const char *device_path, char *result) {
    int fd = open(device_path, O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "无法打开设备 %s: %s\n", device_path, strerror(errno));
        return "";
    }

    struct v4l2_capability cap;
    if (ioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) {
        fprintf(stderr, "无法查询设备 %s 的能力: %s\n", device_path, strerror(errno));
        close(fd);
        return "";
    }
    close(fd);

    snprintf(result, 255, "%s", cap.bus_info);
    return (const char*)result;
}
/*
const char *get_device(const char *addr, char *device)
{
     DIR *dir;
    struct dirent *entry;
    char device_path[500] = {0};

    dir = opendir("/dev");
    if (!dir) {
        fprintf(stderr, "无法打开 /dev 目录: %s\n", strerror(errno));
        return "";
    }

    while ((entry = readdir(dir)) != NULL) {
        if (is_video_device(entry->d_name)) {
            if (strlen(entry->d_name) > (255 - 5)) {
                fprintf(stderr, "警告: 设备名 %s 过长，跳过\n", entry->d_name);
                continue;
            }

            static int falg = strlen("video");
            int n = atoi(&entry->d_name[falg]);
            // printf("device name:%s %d\n", entry->d_name, n);
            snprintf(device_path, sizeof(device_path), "/dev/%s", entry->d_name);
            char buf[256] = {0};
            query_device(device_path, buf);
            printf("%s\n", buf);

            if (0==strcmp(addr, buf) && n%2==0)
            {
                printf("ok\n");
                snprintf(device, 510, "%s", device_path);
                return (const char*)device;
            }

        }
    }

    closedir(dir);
    return "";
}
*/
void camerad::camera_runner() {
  VisionIpcServer vipc_server("camerad");
  for (const CameraConfig& cfg : m_camera_configs) {
    camera *cam = cfg.usb_camera.get();
    if (cam != nullptr) {
      vipc_server.create_buffers(cfg.stream_type, 20, cfg.width, cfg.height);
    }
  }
  vipc_server.start_listener();

  // 有界等待首帧订阅者（二进制 connect_to_vipc_server 行为），10s 超时后继续空转等待。
  if (!m_camera_configs.empty() && m_camera_configs.front().usb_camera != nullptr) {
    connect_to_vipc_server(vipc_server, m_camera_configs.front().stream_type,
                           nanos_since_boot(), 10000000000ULL);
  }

  PubMaster pm({"roadCameraState", "wideRoadCameraState", "driverCameraState"});
  SubMaster sm({"carState", "radarState", "controlsState"});
  RateKeeper rk("camera_runner", m_fps);

  uint32_t frame_id = 1;
  uint64_t last_wait_log_ns = 0;
  uint64_t last_fps_log_ns = 0;
  uint32_t frames_logged = 0;
  bool modeld_connected = false;
  std::cout << "[CAMERA-RUNNER] Started, controlling " << m_camera_configs.size() << " camera(s)" << std::endl;

  uint64_t last_loop_ns = 0;
  while (!m_do_exit) {
    const uint64_t now = nanos_since_boot();
    if (last_loop_ns != 0) {
      const double loop_ms = static_cast<double>(now - last_loop_ns) / 1e6;
      if (loop_ms > 100.0) {
        std::cout << "camerad lagging by " << loop_ms << " ms" << std::endl;
      }
    }
    last_loop_ns = now;
    if (now - __last_dashcam_check_ns >= 1000000000ULL) {
      const int mode = dashcam_camera_mode();
      const bool desired = mode != 0;
      const bool desired_wide = (mode == 1) && __wide_cam_available;
      if (__dashcam_recorder != nullptr &&
          (desired != __dashcam_active || (desired && desired_wide != __use_wide_cam))) {
        if (desired) {
          __dashcam_recorder->close();
          if (__dashcam_recorder->init(m_width, m_height, m_fps,
                                       __dashcam_segment_sec, __dashcam_max_storage)) {
            __dashcam_active = true;
            __use_wide_cam = desired_wide;
            std::cout << "[DASHCAM] Recording started ("
                      << (desired_wide ? "wide" : "road") << " cam, hot toggle)" << std::endl;
          } else {
            __dashcam_active = false;
            __use_wide_cam = false;
            std::cerr << "[DASHCAM] Init failed" << std::endl;
          }
        } else {
          __dashcam_recorder->close();
          __dashcam_active = false;
          __use_wide_cam = false;
          std::cout << "[DASHCAM] Recording stopped (hot toggle OFF)" << std::endl;
        }
      }
      __last_dashcam_check_ns = now;
    }

    const DashcamOverlayInfo overlay = read_dashcam_overlay(sm);

    // 与分发二进制 CameraUSB 的 camera_runner 对齐：每轮先遍历所有相机，取
    // get_latest_sof() 的最大值作为唯一共享时间戳，再用同一个 frame_id 与
    // 同一个 SOF/EOF 发布 road 与 wide 两路流，保证 modeld 的
    // receive_camera_pair 零偏斜配对（|ΔSOF| <= 20ms），不会丢帧。
    uint64_t shared_ts = 0;
    for (const CameraConfig& cfg : m_camera_configs) {
      if (cfg.usb_camera != nullptr) {
        shared_ts = std::max(shared_ts, cfg.usb_camera->get_latest_sof());
      }
    }

    bool all_connected = !m_camera_configs.empty();
    for (const CameraConfig& cfg : m_camera_configs) {
      camera *cam = cfg.usb_camera.get();
      if (cam == nullptr) {
        all_connected = false;
        continue;
      }
      const VisionStreamType stream = cfg.stream_type;
      if (!vipc_server.has_subscribers(stream)) {
        all_connected = false;
        if (now - last_wait_log_ns >= 1000000000ULL) {
          std::cout << "[CAMERA-RUNNER] Waiting for modeld to connect (stream=" << stream << ")" << std::endl;
          last_wait_log_ns = now;
        }
        continue;
      }
      cam->send_yuv(frame_id, vipc_server, pm,
                    __dashcam_active ? __dashcam_recorder : nullptr,
                    overlay, __use_wide_cam, shared_ts);
    }
    if (all_connected && !modeld_connected) {
      modeld_connected = true;
      std::cout << "[CAMERA-RUNNER] modeld connected, starting frames" << std::endl;
    }

    frame_id++;
    frames_logged++;
    if (now - last_fps_log_ns >= 1000000000ULL) {
      const double elapsed = last_fps_log_ns != 0
        ? static_cast<double>(now - last_fps_log_ns) / 1e9 : 1.0;
      const double actual_fps = elapsed > 0.0 ? static_cast<double>(frames_logged) / elapsed : 0.0;
      std::cout << "[FPS] " << actual_fps << " frame_id=" << frame_id;
      for (const CameraConfig& cfg : m_camera_configs) {
        std::cout << " " << cfg.msg_name;
      }
      std::cout << std::endl;
      last_fps_log_ns = now;
      frames_logged = 0;
    }
    rk.keepTime();
  }
  if (__dashcam_recorder != nullptr && __dashcam_active) {
    __dashcam_recorder->close();
    __dashcam_active = false;
  }
  std::cout << "[CAMERA-RUNNER] Exiting" << std::endl;
}

void camerad::run() {
  std::cout << "[INFO] Camerad started with "
            << "road_camera=" << (getenv("ROAD_CAM") ? getenv("ROAD_CAM") : "")
            << " wide_camera=" << (getenv("WIDE_CAM") ? getenv("WIDE_CAM") : "")
            << std::endl;
  const char* road_cam = getenv("ROAD_CAM");
  const char* road_cam_path = getenv("ROAD_CAM_PATH");
  const char* wide_cam = getenv("WIDE_CAM");
  const char* wide_path_env = getenv("WIDE_ROAD_CAM_PATH");
  const char* cam_width_env = getenv("CAM_WIDTH");
  const char* cam_height_env = getenv("CAM_HEIGHT");
  // 源码扩展：CAMERA_FRAME_RATE 优先，其次兼容二进制的 ROAD_CAM_FRAMERATE。
  const char* fps_env = getenv("CAMERA_FRAME_RATE");
  if (!fps_env || fps_env[0] == '\0') fps_env = getenv("ROAD_CAM_FRAMERATE");
  const char* storage_env = getenv("DASHCAM_MAX_STORAGE_GB");
  const char* segment_env = getenv("DASHCAM_SEGMENT_SEC");
  const char* pci_path = getenv("PCI_PATH");
  const char* video_number = getenv("VIDEO_NUMBER");
  const char* debug_env = getenv("CAMERAD_DEBUG");
  // 与二进制一致：设置 DISABLE_ROAD / DISABLE_WIDE_ROAD 即禁用对应相机（不依赖取值）。
  const bool disable_road = getenv("DISABLE_ROAD") != nullptr;
  const bool disable_wide = getenv("DISABLE_WIDE_ROAD") != nullptr;
  const bool debug_enabled = debug_env != nullptr &&
    (std::strcmp(debug_env, "1") == 0 || std::strcmp(debug_env, "true") == 0);

  // Diagnostic only: modeld/calibrationd apply CameraYawTrimDeg as param * 0.01.
  // Keep this log in degrees so it matches the value actually used downstream.
  // atof keeps malformed params harmless for a non-critical log field.
  const std::string yaw_trim_str = Params().get("CameraYawTrimDeg");
  const float yaw_trim_param = yaw_trim_str.empty() ? 0.0f : static_cast<float>(atof(yaw_trim_str.c_str()));
  const float camera_yaw_trim_deg = yaw_trim_param * 0.01f;

  m_width = cam_width_env ? atoi(cam_width_env) : CAM_WIDTH;
  m_height = cam_height_env ? atoi(cam_height_env) : CAM_HEIGHT;
  m_fps = fps_env ? atoi(fps_env) : CAM_FPS;
  if (m_width <= 0) m_width = CAM_WIDTH;
  if (m_height <= 0) m_height = CAM_HEIGHT;
  if (m_fps <= 0) m_fps = CAM_FPS;

  __dashcam_max_storage = storage_env ? atof(storage_env) : 100.0;
  __dashcam_segment_sec = segment_env ? atoi(segment_env) : 180;
  if (__dashcam_max_storage <= 0.0) __dashcam_max_storage = 100.0;
  if (__dashcam_segment_sec <= 0) __dashcam_segment_sec = 180;

  std::string road_source = (road_cam && road_cam[0] != '\0') ? road_cam
    : ((road_cam_path && road_cam_path[0] != '\0') ? road_cam_path
    : ((video_number && video_number[0] != '\0') ? video_number
    : ((pci_path && pci_path[0] != '\0') ? pci_path : "0")));
  std::string device_path0 = resolve_camera_path(road_source.c_str());
  if (device_path0.empty()) device_path0 = "/dev/video0";

  const char* wide_source = (wide_path_env && wide_path_env[0] != '\0') ? wide_path_env : wide_cam;
  std::string device_path1 = resolve_camera_path(wide_source);
  const bool wide_enabled = !disable_wide && wide_source && wide_source[0] != '\0' && !device_path1.empty();
  __wide_cam_available = wide_enabled;
  __use_wide_cam = false;

  if (debug_enabled) {
    std::cout << "[DEBUG] Camerad debug mode enabled" << std::endl;
    std::cout << "[INFO] Camera path mode: road_source=" << road_source
              << " road_device=" << device_path0
              << " wide_device=" << (wide_enabled ? device_path1 : std::string("disabled"))
              << " fps=" << m_fps
              << " yaw_trim_deg=" << camera_yaw_trim_deg << std::endl;
  }

  // 记录仪在 camera_runner 中每秒按 DashcamCamera 参数热切换（与二进制一致）。
  DashcamRecorder dashcam;
  __dashcam_recorder = &dashcam;
  __dashcam_active = false;
  __use_wide_cam = false;
  __last_dashcam_check_ns = 0;

#ifdef USE_ROADCAMERASTATE
  const char* videos_path = getenv("PATH_VIDEOS");
  std::string output_prefix = (dashcam_camera_mode() == 0 && legacy_saving_enabled())
    ? (videos_path ? videos_path : PATH_VIDEOS) : "";
  if (!disable_road) {
    CameraConfig cfg;
    cfg.msg_name = "roadCameraState";
    cfg.stream_type = VISION_STREAM_ROAD;
    cfg.cam_id = road_source;
    cfg.device_path = device_path0;
    cfg.width = m_width;
    cfg.height = m_height;
    cfg.framerate = m_fps;
    cfg.usb_camera = std::make_unique<camera>(device_path0.c_str(), cfg.msg_name.c_str(),
                                              m_width, m_height, m_fps, output_prefix);
    m_camera_configs.push_back(std::move(cfg));
  }
#endif

#ifdef USE_WIDEROADCAMERASTATE
  // 只有在明确指定了 WIDE_CAM / WIDE_ROAD_CAM_PATH 时才启用广角相机，避免冲突和 ENOTTY 错误
  if (wide_enabled) {
    CameraConfig cfg;
    cfg.msg_name = "wideRoadCameraState";
    cfg.stream_type = VISION_STREAM_WIDE_ROAD;
    cfg.cam_id = wide_source ? wide_source : "";
    cfg.device_path = device_path1;
    cfg.width = m_width;
    cfg.height = m_height;
    cfg.framerate = m_fps;
    cfg.usb_camera = std::make_unique<camera>(device_path1.c_str(), cfg.msg_name.c_str(),
                                              m_width, m_height, m_fps, "");
    m_camera_configs.push_back(std::move(cfg));
  }
#endif

  int cameras_started = 0;
  for (const CameraConfig& cfg : m_camera_configs) {
      if (cfg.usb_camera != nullptr && cfg.usb_camera->run()) {
        ++cameras_started;
      }
  }
  if (cameras_started == 0) {
    std::cout << "WARNING: No cameras enabled!" << std::endl;
    std::cerr << "No camera threads started, aborting" << std::endl;
    __dashcam_recorder = nullptr;
    return;
  }

  std::thread th_cam(&camerad::camera_runner, this);
  th_cam.join();
  __dashcam_recorder = nullptr;
  std::cout << "[INFO] All threads exited" << std::endl;
}
