#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/videodev2.h>
#include <opencv2/opencv.hpp>
#include <fstream>
#include <thread>
#include <vector>
#include <mutex>
#include <atomic>
#ifdef BLINDSPOT_HAVE_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif
#include <cmath>
#include <chrono>
#include <queue>
#include <condition_variable>
#include <algorithm>
#include <memory>
#include <fstream>
#include <iostream>
#include <string>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <netinet/in.h>
#include <sys/stat.h>
#include <dirent.h>
#include <cstdlib>
#include <ctime>
#include <iomanip>
#include "json11/json11.hpp"
#include <cstring>
#include <cerrno>
#include <sstream>
// messaging / pubsub
#include "cereal/messaging/messaging.h"
// VisionIPC server for pushing camera frames to UI
#include "msgq/visionipc/visionipc_server.h"
#include "msgq/visionipc/visionipc_client.h"
#include "msgq/visionipc/visionbuf.h"

using namespace std;
using namespace json11;
using namespace chrono;

static bool use_vision_ipc_wide() {
  const char* value = getenv("USE_VISION_IPC");
  return value != nullptr && value[0] != '\0' && string(value) != "0";
}

// 盲区画面水平镜像开关：默认关闭，画面方向与真实左右一致；
// 设置 BLINDSPOT_MIRROR=1 可恢复电子后视镜镜像效果。
static bool blindspot_mirror_enabled() {
  const char* value = getenv("BLINDSPOT_MIRROR");
  return value != nullptr && value[0] != '\0' && string(value) != "0";
}

#define FW_VERSION "1.0.02"

std::vector<std::string> devices;
std::vector<int> camera_sign;
std::vector<int> car_detect;

// 分别跟踪左右盲区的车辆状态
std::vector<int> camera_car_left;
std::vector<int> camera_car_right;

struct FrameData {
    cv::Mat frame;
    int cam_id;
};

bool left_cam_valid = false;
bool right_cam_valid = false;

bool debug_mode = false;
bool show_video = true;
bool single_window = true;
float raw_conf_threshold = 0.1f;   // 宽松阈值 → 保证画框尽量多
float nms_conf_threshold = 0.1f;   // 严格阈值 → 用于NMS
float nms_threshold      = 0.5f;

// ====== 推理后端配置 ======
// 优先 NPU(Vitis AI EP)，其次 ROCm / CUDA，失败则 fallback CPU
enum class InferenceBackend { CPU, NPU, ROCM, CUDA };
InferenceBackend g_backend = InferenceBackend::CPU;
std::string g_backend_name = "CPU";

// ====== 采集/推流配置 ======
// 采集分辨率与帧率；VIPC 流默认跟随采集尺寸，可在 camera.json 覆盖
int capture_width  = 640;
int capture_height = 480;
int capture_fps    = 20;

// ====== VisionIPC 推流配置 ======
// 把摄像头画面通过 VisionIPC 推送给 UI 显示（电子后视镜）
bool vipc_enabled = true;
int  vipc_width   = 0;   // 0 = 跟随 capture_width
int  vipc_height  = 0;   // 0 = 跟随 capture_height
VisionIpcServer* g_vipc_server = nullptr;
std::mutex g_vipc_mutex;
// frame_id 用于 VisionIpcBufExtra
std::atomic<uint32_t> g_vipc_frame_id_left{0};
std::atomic<uint32_t> g_vipc_frame_id_right{0};
// 最近一次成功推流的时间（毫秒，steady clock），用于 blindSpot 的 valid 标志
std::atomic<uint64_t> g_last_frame_ms_left{0};
std::atomic<uint64_t> g_last_frame_ms_right{0};

// ====== 检测/自测配置 ======
// fake_mode: 无硬件自测，用合成画面代替 USB 摄像头
bool fake_mode = false;
// 推理降频：检测不需要 20fps，降低 CPU 占用，避免拖慢采集/推流
int infer_fps = 5;
// 视觉 BSD 保持时间（毫秒）：检测到后短暂漏检不撤销告警，避免围栏/变道阻挡闪烁
int detect_hold_ms = 1000;
// CPU 推理线程数（每个 cam 一个 session，总线程数 = cam 数 * infer_threads）
int infer_threads = 1;
// 模型路径可在 camera.json 里覆盖（默认与可执行文件同目录）
std::string g_model_path = "yolov5s.onnx";
// Vitis AI EP 的配置文件（AMD XDNA NPU / Ryzen AI），可在 camera.json 里覆盖
std::string g_vaip_config = "vaip_config.json";
// 模型是否真的可用；纯后视镜模式为 false
std::atomic<bool> g_detection_enabled{false};

// cpv9-pc-dst 的 rois.txt 使用 640x384 坐标系；运行时映射到本项目画面，
// 源文件保持原样，界面上编辑后也会反算回该坐标系保存。
static const int ROI_SOURCE_WIDTH = 640;
static const int ROI_SOURCE_HEIGHT = 384;

static int roi_active_height() {
  // wide 流为 16:9，letterbox 到 capture_width x capture_height 后只占中间区域
  return std::min(capture_height, capture_width * 9 / 16);
}

static int roi_active_width() {
  return std::min(capture_width, roi_active_height() * 16 / 9);
}

static cv::Point roi_source_to_frame(cv::Point p) {
  if (use_vision_ipc_wide()) {
    const int active_w = roi_active_width();
    const int active_h = roi_active_height();
    const int offset_x = (capture_width - active_w) / 2;
    const int offset_y = (capture_height - active_h) / 2;
    return cv::Point(
      offset_x + static_cast<int>(std::lround(p.x * static_cast<double>(active_w) / ROI_SOURCE_WIDTH)),
      offset_y + static_cast<int>(std::lround(p.y * static_cast<double>(active_h) / ROI_SOURCE_HEIGHT)));
  }
  return cv::Point(
    static_cast<int>(std::lround(p.x * static_cast<double>(capture_width) / ROI_SOURCE_WIDTH)),
    static_cast<int>(std::lround(p.y * static_cast<double>(capture_height) / ROI_SOURCE_HEIGHT)));
}

static cv::Point roi_frame_to_source(cv::Point p) {
  int sx = 0;
  int sy = 0;
  if (use_vision_ipc_wide()) {
    const int active_w = roi_active_width();
    const int active_h = roi_active_height();
    const int offset_x = (capture_width - active_w) / 2;
    const int offset_y = (capture_height - active_h) / 2;
    const int x = std::max(0, p.x - offset_x);
    const int y = std::max(0, p.y - offset_y);
    sx = static_cast<int>(std::lround(x * static_cast<double>(ROI_SOURCE_WIDTH) / active_w));
    sy = static_cast<int>(std::lround(y * static_cast<double>(ROI_SOURCE_HEIGHT) / active_h));
  } else {
    sx = static_cast<int>(std::lround(p.x * static_cast<double>(ROI_SOURCE_WIDTH) / capture_width));
    sy = static_cast<int>(std::lround(p.y * static_cast<double>(ROI_SOURCE_HEIGHT) / capture_height));
  }
  return cv::Point(std::min(ROI_SOURCE_WIDTH, std::max(0, sx)),
                   std::min(ROI_SOURCE_HEIGHT, std::max(0, sy)));
}

std::mutex frame_mutex;
std::mutex lane_mutex;
std::vector<cv::Mat> shared_images;
std::atomic<bool> running(true);

// 每个摄像头一个队列
int cam_max_num = 2;
constexpr int MAX_CAM = 8;
std::vector<std::queue<FrameData>> frame_queues(MAX_CAM);
// mutex 和 condition_variable 用 unique_ptr 包裹
std::vector<std::unique_ptr<std::mutex>> queue_mutexes(MAX_CAM);
std::vector<std::unique_ptr<std::condition_variable>> queue_conds(MAX_CAM);

// 配置端口
const int LOCAL_SEND_PORT = 4120;
const int LOCAL_RECV_PORT = 4210;
const int REMOTE_PORT = 4211;

struct UDPComm {
    int recv_sock = -1;
    int send_sock = -1;
    sockaddr_in remote_addr{};
    string last_ip;
    int last_port = 0;
    steady_clock::time_point last_recv_time;
    steady_clock::time_point last_send_time;
    bool running = true;
};

class DebugStream {
public:
    DebugStream(bool enabled = false) : enabled_(enabled) {}
    void set_enabled(bool e) { enabled_ = e; }

    template<typename T>
    DebugStream& operator<<(const T& value) {
        if (enabled_) std::cout << value;
        return *this;
    }

    DebugStream& operator<<(std::ostream& (*manip)(std::ostream&)) {
        if (enabled_) std::cout << manip;
        return *this;
    }

private:
    bool enabled_;
};

DebugStream dcout;

#define YOLO_PIX 416

// ---------------- 行车记录仪配置 ----------------
struct DashcamConfig {
    bool enabled = false;
    int record_fps = 20;
    std::string save_dir = "/tmp/dashcam_videos";
    int segment_duration = 300;  // 每段视频时长(秒)
    std::string codec = "MJPG";
    double max_disk_usage_gb = 50.0;
} dashcam_config;

// 行车记录仪状态结构
struct DashcamRecorder {
    std::unique_ptr<cv::VideoWriter> writer;
    std::string current_file;
    steady_clock::time_point segment_start;
    int frame_count = 0;
    int target_fps = 20;
    steady_clock::time_point last_write_time;
    bool is_recording = false;
};

std::vector<DashcamRecorder> dashcam_recorders;
std::mutex dashcam_mutex;
std::atomic<bool> dashcam_running(true);

// ---------------- ROI ----------------
struct CameraROI {
    std::vector<cv::Point> polygon;
    int selected_idx = -1; // 拖动顶点索引
    std::vector<CameraROI> sub_rois; // 支持两个子ROI：左盲区和右盲区
};
std::vector<CameraROI> camera_rois;
std::vector<int> camera_car;
std::vector<int> lane_safe(2,-1);
// 实际加载/保存的 ROI 文件路径（允许从仓库根目录启动）
std::string g_rois_path = "rois.txt";

// global PubMaster pointer (initialized in main)
PubMaster *g_pm = nullptr;

// ---------------- YOLO 检测 ----------------
struct DetectionResult {
    std::vector<cv::Rect> raw_boxes;   // 原始候选框（只经过 score 阈值过滤）
    std::vector<cv::Rect> final_boxes; // NMS 过滤后的框（更严格，用于判断）
};

#ifdef BLINDSPOT_HAVE_ONNXRUNTIME
using DetSession = Ort::Session*;

// ---------------- ONNX Runtime ----------------
Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "YOLO");
// 每个 cam 一个独立 session，避免多线程并发访问同一 session 导致的死锁/性能下降
std::vector<std::unique_ptr<Ort::Session>> g_sessions;
std::mutex g_session_init_mutex;

// 检测可用的执行提供者并配置 session_options
// 优先 NPU(Vitis AI EP) > ROCm > CUDA > CPU
static void configure_execution_provider(Ort::SessionOptions& opts) {
    // 0. 尝试 Vitis AI EP（AMD XDNA NPU，需 Ryzen AI 运行时 + 量化后的模型）
    try {
        opts.AppendExecutionProvider_VitisAI({{"config_file", g_vaip_config}});
        g_backend = InferenceBackend::NPU;
        g_backend_name = "NPU(VitisAI)";
        std::cout << "[ORT] Using Vitis AI execution provider (AMD NPU), config="
                  << g_vaip_config << std::endl;
        return;
    } catch (const Ort::Exception& e) {
        std::cerr << "[ORT] Vitis AI EP not available: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "[ORT] Vitis AI EP init failed (unknown)" << std::endl;
    }

    // 1. 尝试 ROCm (AMD GPU)
    try {
        OrtROCMProviderOptions rocm_opts;  // 默认构造，device_id=0
        opts.AppendExecutionProvider_ROCM(rocm_opts);
        g_backend = InferenceBackend::ROCM;
        g_backend_name = "ROCm";
        std::cout << "[ORT] Using ROCm execution provider (AMD GPU)" << std::endl;
        return;
    } catch (const Ort::Exception& e) {
        std::cerr << "[ORT] ROCm EP not available: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "[ORT] ROCm EP init failed (unknown)" << std::endl;
    }

    // 2. 尝试 CUDA (NVIDIA GPU)
    try {
        OrtCUDAProviderOptions cuda_opts;  // 默认构造，device_id=0
        opts.AppendExecutionProvider_CUDA(cuda_opts);
        g_backend = InferenceBackend::CUDA;
        g_backend_name = "CUDA";
        std::cout << "[ORT] Using CUDA execution provider (NVIDIA GPU)" << std::endl;
        return;
    } catch (const Ort::Exception& e) {
        std::cerr << "[ORT] CUDA EP not available: " << e.what() << std::endl;
    } catch (...) {
        std::cerr << "[ORT] CUDA EP init failed (unknown)" << std::endl;
    }

    // 3. Fallback CPU
    g_backend = InferenceBackend::CPU;
    g_backend_name = "CPU";
    opts.SetIntraOpNumThreads(std::max(1, infer_threads));
    std::cout << "[ORT] Using CPU execution provider" << std::endl;
}

// 为指定 cam_id 创建独立的 session（线程安全）
DetSession get_session_for_cam(int cam_id) {
    if (cam_id < (int)g_sessions.size() && g_sessions[cam_id]) {
        return g_sessions[cam_id].get();
    }
    std::lock_guard<std::mutex> lock(g_session_init_mutex);
    if (cam_id < (int)g_sessions.size() && g_sessions[cam_id]) {
        return g_sessions[cam_id].get();
    }
    if (cam_id >= (int)g_sessions.size()) {
        g_sessions.resize(cam_id + 1);
    }
    try {
        Ort::SessionOptions opts;
        opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        configure_execution_provider(opts);
        g_sessions[cam_id] = std::make_unique<Ort::Session>(env, g_model_path.c_str(), opts);
        std::cout << "[ORT] Created session for cam_id=" << cam_id
                  << " backend=" << g_backend_name << std::endl;
    } catch (const Ort::Exception& e) {
        std::cerr << "[ORT] Failed to create session for cam " << cam_id
                  << ": " << e.what() << std::endl;
    }
    return g_sessions[cam_id].get();
}

void initialize_yolo() {
    // 预热：提前创建第一个 session，触发 GPU EP 检测和模型加载
    DetSession s = get_session_for_cam(0);
    if (s) {
        g_detection_enabled = true;
        std::cout << "YOLO model loaded successfully on " << g_backend_name << "!" << std::endl;
    } else {
        // 模型不可用时退化为纯电子后视镜，不退出进程
        g_detection_enabled = false;
        std::cerr << "Failed to load YOLO model, running mirror-only" << std::endl;
    }
}

#else  // BLINDSPOT_HAVE_ONNXRUNTIME

// 没有 ONNX Runtime 时不推理，只做电子后视镜推流
struct DetSessionDummy {};
using DetSession = DetSessionDummy*;

static DetSession get_session_for_cam(int) { return nullptr; }

static void initialize_yolo() {
    g_detection_enabled = false;
    std::cerr << "[ORT] Built without ONNX Runtime, running mirror-only" << std::endl;
}

#endif  // BLINDSPOT_HAVE_ONNXRUNTIME

// ================ 视觉 BSD 时间保持 ================
// 纯视觉检测会偶发漏帧（遮挡、逆光、模型丢目标）。检测到车辆后保持 blind
// 一段时间，避免道路围栏和变道阻挡因单帧漏检而闪烁；超过保持时间没有新的
// 检测才撤销告警。保持时间由 camera.json 的 detect_hold_ms 控制。
class BlindSpotHold {
public:
    void set_hold_ms(int hold_ms) {
        hold_ns = static_cast<int64_t>(std::max(0, std::min(hold_ms, 3000))) * 1000000LL;
    }

    // detected: 本次采样是否检测到车辆；返回 true 表示当前仍应保持盲区告警
    bool update(bool detected, int64_t now_ns) {
        if (detected) {
            last_detect_ns = now_ns;
            active = true;
        } else if (active && now_ns - last_detect_ns > hold_ns) {
            active = false;
        }
        return active;
    }

private:
    int64_t hold_ns = 1000000000LL;
    int64_t last_detect_ns = 0;
    bool active = false;
};

BlindSpotHold left_hold;
BlindSpotHold right_hold;

// ================== 行车记录仪函数前置声明 ==================
std::string generate_video_filename(int cam_id);
double get_directory_size_gb(const std::string& path);
void cleanup_old_videos();
bool init_recorder(DashcamRecorder& recorder, int cam_id, const cv::Mat& frame);
void write_video_frame(DashcamRecorder& recorder, const cv::Mat& frame);
void dashcam_management_thread();

// 全局变量用于ROI编辑状态
int g_current_roi_idx = 0; // 0=左盲区, 1=右盲区
int g_current_cam_id = 0;  // 当前摄像头ID

// ---------------- YOLO 检测 ----------------
#ifdef BLINDSPOT_HAVE_ONNXRUNTIME
// detect_cars 返回两个结果
// 注意：sess 必须由调用方提供（每个 cam 独立 session），避免多线程并发访问全局 session
static DetectionResult detect_cars(cv::Mat& frame, DetSession sess) {
    DetectionResult result;

    if (frame.empty() || frame.channels() != 3) {
        std::cerr << "[WARN] detect_cars: invalid or empty frame, skip" << std::endl;
        return result;
    }

    if (!sess) {
        std::cerr << "[WARN] detect_cars: null session" << std::endl;
        return result;
    }

    int orig_w = frame.cols;
    int orig_h = frame.rows;

    // ---------------- Resize + letterbox + normalize ----------------
    float scale = std::min(float(YOLO_PIX) / orig_w, float(YOLO_PIX) / orig_h);
    int new_w = int(orig_w * scale);
    int new_h = int(orig_h * scale);
    int pad_x = (YOLO_PIX - new_w) / 2;
    int pad_y = (YOLO_PIX - new_h) / 2;

    cv::Mat resized_image;
    cv::resize(frame, resized_image, cv::Size(new_w, new_h));
    cv::Mat input_blob = cv::Mat::zeros(YOLO_PIX, YOLO_PIX, frame.type());
    resized_image.copyTo(input_blob(cv::Rect(pad_x, pad_y, new_w, new_h)));
    cv::cvtColor(input_blob, input_blob, cv::COLOR_BGR2RGB);
    input_blob.convertTo(input_blob, CV_32F, 1.0 / 255.0);

    // ---------------- ONNX Runtime ----------------
    std::vector<int64_t> input_shape = {1, 3, YOLO_PIX, YOLO_PIX}; // NCHW
    Ort::MemoryInfo memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

    std::vector<float> blob_data(1*3*YOLO_PIX*YOLO_PIX);
    for(int c = 0; c < 3; c++)
        for(int y = 0; y < YOLO_PIX; y++)
            for(int x = 0; x < YOLO_PIX; x++)
                blob_data[c*YOLO_PIX*YOLO_PIX + y*YOLO_PIX + x] = input_blob.at<cv::Vec3f>(y, x)[c];

    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
        memory_info,
        blob_data.data(),
        blob_data.size(),
        input_shape.data(),
        input_shape.size()
    );

    static std::mutex io_name_mutex;
    static std::vector<Ort::AllocatedStringPtr> input_names_ptrs;
    static std::vector<const char*> input_names;
    static std::vector<Ort::AllocatedStringPtr> output_names_ptrs;
    static std::vector<const char*> output_names;

    {
        // 输入输出名字只需查询一次，但多线程首次访问需同步
        std::lock_guard<std::mutex> lk(io_name_mutex);
        if(input_names.empty()) {
            size_t num_input_nodes = sess->GetInputCount();
            for(size_t i=0;i<num_input_nodes;i++){
                auto name_ptr = sess->GetInputNameAllocated(i, Ort::AllocatorWithDefaultOptions());
                input_names_ptrs.push_back(std::move(name_ptr));
                input_names.push_back(input_names_ptrs.back().get());
            }
        }

        if(output_names.empty()){
            size_t num_output_nodes = sess->GetOutputCount();
            for(size_t i=0;i<num_output_nodes;i++){
                auto name_ptr = sess->GetOutputNameAllocated(i, Ort::AllocatorWithDefaultOptions());
                output_names_ptrs.push_back(std::move(name_ptr));
                output_names.push_back(output_names_ptrs.back().get());
            }
        }
    }

    auto output_tensors = sess->Run(Ort::RunOptions{nullptr},
                                       input_names.data(), &input_tensor, 1,
                                       output_names.data(), output_names.size());

    float* output_data = output_tensors[0].GetTensorMutableData<float>();
    auto shape = output_tensors[0].GetTensorTypeAndShapeInfo().GetShape();
    int num_boxes = shape[1];

    std::vector<cv::Rect> all_boxes;
    std::vector<float> scores;

    for(int i=0;i<num_boxes;i++){
        float x = output_data[i*85 + 0];
        float y = output_data[i*85 + 1];
        float w = output_data[i*85 + 2];
        float h = output_data[i*85 + 3];
        float conf = output_data[i*85 + 4];

        int best_class = -1;
        float best_prob = 0.0f;
        for(int c=0;c<80;c++){
            float prob = output_data[i*85 + 5 + c];
            if(prob > best_prob){
                best_prob = prob;
                best_class = c;
            }
        }

        float score = conf * best_prob;
        if(score > raw_conf_threshold){  // 用宽松阈值
            if(best_class==0 || best_class==1 || best_class==2 || best_class==3 || best_class==5 || best_class==7){
                int left   = std::max(0, int((x - w/2 - pad_x)/scale));
                int top    = std::max(0, int((y - h/2 - pad_y)/scale));
                int right  = std::min(orig_w, int((x + w/2 - pad_x)/scale));
                int bottom = std::min(orig_h, int((y + h/2 - pad_y)/scale));

                cv::Rect box(left, top, right-left, bottom-top);
                all_boxes.push_back(box);
                scores.push_back(score);
            }
        }
    }

    // 保存宽松的检测结果（仅用于画框）
    result.raw_boxes = all_boxes;

    // ---------------- NMS ----------------
    std::vector<int> indices;
    cv::dnn::NMSBoxes(all_boxes, scores, nms_conf_threshold, nms_threshold, indices);

    for(auto idx : indices)
        result.final_boxes.push_back(all_boxes[idx]);

    return result;
}

#else  // BLINDSPOT_HAVE_ONNXRUNTIME

static DetectionResult detect_cars(cv::Mat&, DetSession) {
    return DetectionResult{};
}

#endif  // BLINDSPOT_HAVE_ONNXRUNTIME

// ---------------- VisionIPC 推流 ----------------
// 把 BGR 画面转换为 YUV NV12 格式并推送到 VisionIPC buffer
// 这是 CameraWidget 期望的格式（Y 平面 + UV 交织平面）
static void publish_vipc_side(VisionStreamType stream_type, const cv::Mat& bgr_frame) {
    if (!g_vipc_server || !vipc_enabled || bgr_frame.empty()) return;

    const bool is_left = stream_type == VisionStreamType::VISION_STREAM_BLIND_LEFT;
    const uint32_t frame_id = is_left ? g_vipc_frame_id_left.fetch_add(1) + 1
                                      : g_vipc_frame_id_right.fetch_add(1) + 1;
    const uint64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();

    std::lock_guard<std::mutex> lock(g_vipc_mutex);

    VisionBuf* buf = g_vipc_server->get_buffer(stream_type);
    if (!buf || !buf->addr) return;

    cv::Mat resized;
    if (bgr_frame.cols != (int)buf->width || bgr_frame.rows != (int)buf->height) {
        cv::resize(bgr_frame, resized, cv::Size(buf->width, buf->height));
    } else {
        resized = bgr_frame;
    }

    // 盲区画面默认保持真实左右方向；仅在 BLINDSPOT_MIRROR=1 时做电子后视镜水平镜像
    if (blindspot_mirror_enabled()) {
      cv::flip(resized, resized, 1);
    }

    cv::Mat yuv_i420;
    cv::cvtColor(resized, yuv_i420, cv::COLOR_BGR2YUV_I420);

    uint8_t* dst = (uint8_t*)buf->addr;
    const int y_size = static_cast<int>(buf->width) * static_cast<int>(buf->height);
    memcpy(dst, yuv_i420.data, y_size);

    const uint8_t* u_plane = yuv_i420.data + y_size;
    const uint8_t* v_plane = u_plane + y_size / 4;
    uint8_t* uv_dst = dst + buf->uv_offset;
    const int uv_pixels = y_size / 4;
    for (int i = 0; i < uv_pixels; i++) {
        uv_dst[2*i]     = u_plane[i];
        uv_dst[2*i + 1] = v_plane[i];
    }

    VisionIpcBufExtra extra = {
        .frame_id = frame_id,
        .timestamp_sof = nanos_since_boot(),
        .timestamp_eof = nanos_since_boot(),
        .valid = true,
    };
    g_vipc_server->send(buf, &extra, false);  // false: 不需要 OpenCL sync

    // 只有真正推流成功才刷新活跃时间：画面不可用时 blindSpot.valid 必须过期
    if (is_left) {
        g_last_frame_ms_left = now_ms;
    } else {
        g_last_frame_ms_right = now_ms;
    }
}

void publish_to_vipc(int cam_id, const cv::Mat& bgr_frame) {
    if (cam_id < 0 || cam_id >= static_cast<int>(camera_sign.size())) return;
    if (camera_sign[cam_id] == 0) {
        publish_vipc_side(VisionStreamType::VISION_STREAM_BLIND_LEFT, bgr_frame);
    } else if (camera_sign[cam_id] == 1) {
        publish_vipc_side(VisionStreamType::VISION_STREAM_BLIND_RIGHT, bgr_frame);
    }
}

// 单路前摄广角同时承担左右盲区：按 dst ROI 的包络裁出左右画面分别推送，
// 这样 UI 的左右后视镜都有画面，blindSpot 的 leftValid/rightValid 也都会刷新。
static cv::Rect side_crop_rect(const CameraROI& roi, const cv::Mat& frame, bool left) {
    const size_t idx = left ? 0 : 1;
    cv::Rect rect = cv::Rect(0, 0, frame.cols, frame.rows);
    if (roi.sub_rois.size() > idx && !roi.sub_rois[idx].polygon.empty()) {
        rect = cv::boundingRect(roi.sub_rois[idx].polygon);
    } else {
        const int half = frame.cols / 2;
        rect = left ? cv::Rect(0, 0, half, frame.rows)
                    : cv::Rect(half, 0, frame.cols - half, frame.rows);
    }
    rect &= cv::Rect(0, 0, frame.cols, frame.rows);

    const int margin_x = std::max(4, rect.width / 10);
    const int margin_y = std::max(4, rect.height / 10);
    const int wanted_w = rect.width + 2 * margin_x;
    const int wanted_h = rect.height + 2 * margin_y;
    const double aspect = (vipc_width > 0 && vipc_height > 0)
                              ? static_cast<double>(vipc_width) / vipc_height
                              : 4.0 / 3.0;

    // 后视镜 UI 是 4:3：裁出与显示比例一致的窗口，避免把窄 ROI 拉变形
    int crop_w = std::max(wanted_w, static_cast<int>(std::lround(wanted_h * aspect)));
    int crop_h = static_cast<int>(std::lround(crop_w / aspect));
    if (crop_h < wanted_h) {
        crop_h = wanted_h;
        crop_w = static_cast<int>(std::lround(crop_h * aspect));
    }
    crop_w = std::max(1, std::min(crop_w, frame.cols));
    crop_h = std::max(1, std::min(crop_h, frame.rows));

    const int cx = rect.x + rect.width / 2;
    const int cy = rect.y + rect.height / 2;
    const int x0 = std::max(0, std::min(cx - crop_w / 2, frame.cols - crop_w));
    const int y0 = std::max(0, std::min(cy - crop_h / 2, frame.rows - crop_h));
    return cv::Rect(x0, y0, crop_w, crop_h);
}

void publish_wide_side_streams(int cam_id, const cv::Mat& bgr_frame) {
    if (cam_id < 0 || cam_id >= static_cast<int>(camera_rois.size())) return;
    publish_vipc_side(VisionStreamType::VISION_STREAM_BLIND_LEFT,
                      bgr_frame(side_crop_rect(camera_rois[cam_id], bgr_frame, true)));
    publish_vipc_side(VisionStreamType::VISION_STREAM_BLIND_RIGHT,
                      bgr_frame(side_crop_rect(camera_rois[cam_id], bgr_frame, false)));
}


// ---------------- ROI 判断 ----------------
bool is_in_roi(const cv::Rect& box, const std::vector<cv::Point>& polygon) {
    if (polygon.empty()) return false;
    int cx = box.x + box.width / 2;
    int cy = box.y + box.height;
    return cv::pointPolygonTest(polygon, cv::Point(cx, cy), false) >= 0;
}

// 重载函数，用于检查点是否在任何子ROI区域内
bool is_in_any_roi(const cv::Rect& box, const std::vector<CameraROI>& sub_rois) {
    for (const auto& sub_roi : sub_rois) {
        if (is_in_roi(box, sub_roi.polygon)) {
            return true;
        }
    }
    return false;
}

// ---------------- 配置文件路径解析 ----------------
// 优先当前目录，其次可执行文件目录，最后 BLINDSPOT_DIR；便于 manager 从仓库根目录启动
static std::string exe_dir() {
    char buf[4096] = {0};
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n <= 0) return ".";
    std::string p(buf);
    size_t pos = p.find_last_of('/');
    return pos == std::string::npos ? "." : p.substr(0, pos);
}

std::string resolve_data_path(const std::string& name) {
    if (name.empty() || name[0] == '/') return name;
    const char* dir = std::getenv("BLINDSPOT_DIR");
    if (dir != nullptr && dir[0] != '\0') {
        std::string p = std::string(dir) + "/" + name;
        if (access(p.c_str(), R_OK) == 0) return p;
    }
    if (access(name.c_str(), R_OK) == 0) return name;
    std::string p = exe_dir() + "/" + name;
    if (access(p.c_str(), R_OK) == 0) return p;
    return name;
}

// ---------------- 摄像头捕获线程 ----------------
static void push_frame(int cam_id, const cv::Mat& img) {
    {
        std::lock_guard<std::mutex> lock(*queue_mutexes[cam_id]);
        frame_queues[cam_id].push({img, cam_id});
    }
    queue_conds[cam_id]->notify_one();
}

// 从视频文件循环读取，用于无摄像头时的端到端自测
void capture_from_file(const std::string& path, int cam_id) {
    cv::VideoCapture cap(path);
    if (!cap.isOpened()) {
        std::cerr << "[FAKE] Failed to open video: " << path << std::endl;
        return;
    }
    std::cout << "[FAKE] cam" << cam_id << " video source: " << path << std::endl;

    const auto interval = std::chrono::milliseconds(50);  // 20fps
    cv::Mat img;
    while (running) {
        auto start = std::chrono::steady_clock::now();
        if (!cap.read(img) || img.empty()) {
            cap.set(cv::CAP_PROP_POS_FRAMES, 0);
            if (!cap.read(img) || img.empty()) break;
        }
        push_frame(cam_id, img.clone());
        auto rest = interval - (std::chrono::steady_clock::now() - start);
        if (rest > std::chrono::milliseconds(0)) std::this_thread::sleep_for(rest);
    }
}

// 合成画面：无硬件时验证 VisionIPC 推流与 UI 画中画
void capture_fake(int cam_id) {
    const auto interval = std::chrono::milliseconds(1000 / std::max(1, capture_fps));
    const int w = capture_width, h = capture_height;
    const int sign = cam_id < (int)camera_sign.size() ? camera_sign[cam_id] : -1;
    int tick = 0;

    std::cout << "[FAKE] cam" << cam_id << " synthetic source (sign=" << sign << ")" << std::endl;
    while (running) {
        auto start = std::chrono::steady_clock::now();

        cv::Mat img(h, w, CV_8UC3, cv::Scalar(30, 30, 30));
        for (int y = 0; y < h; y++) {
            const int v = y * 255 / h;
            img.row(y).setTo(cv::Scalar(v / 4, v / 2, v));
        }
        for (int x = 0; x < w; x += 40) {
            cv::line(img, cv::Point(x, 0), cv::Point(x, h), cv::Scalar(80, 80, 80), 1);
        }
        for (int y = 0; y < h; y += 40) {
            cv::line(img, cv::Point(0, y), cv::Point(w, y), cv::Scalar(80, 80, 80), 1);
        }

        // 一个移动的“车辆”色块，方便肉眼确认画面在动且镜像方向正确
        const int cx = (tick * 8) % w;
        cv::rectangle(img, cv::Rect(cx - 60, 220, 120, 110), cv::Scalar(0, 140, 255), -1);

        cv::putText(img, cv::format("FAKE cam%d sign=%d t=%d", cam_id, sign, tick),
                    cv::Point(16, 36), cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    cv::Scalar(255, 255, 255), 2);
        cv::putText(img, "electronic rear view", cv::Point(16, h - 20),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(200, 200, 200), 1);

        push_frame(cam_id, img);
        tick++;

        auto rest = interval - (std::chrono::steady_clock::now() - start);
        if (rest > std::chrono::milliseconds(0)) std::this_thread::sleep_for(rest);
    }
}

// 行车记录仪：采集线程直接录制原始画面（不受推理降频影响）
static void record_dashcam_frame(int cam_id, const cv::Mat& img) {
    if (!dashcam_config.enabled || cam_id >= (int)dashcam_recorders.size()) return;
    std::lock_guard<std::mutex> lock(dashcam_mutex);
    auto& recorder = dashcam_recorders[cam_id];
    if (!recorder.is_recording) {
        init_recorder(recorder, cam_id, img);
    } else {
        write_video_frame(recorder, img);
        if (!recorder.is_recording) {
            init_recorder(recorder, cam_id, img);
        }
    }
}

// 单次 V4L2 采集会话；返回 false 表示设备出错/掉线，由外层重连
static bool capture_v4l2_device(const std::string& device, int cam_id) {
    int fd = open(device.c_str(), O_RDWR);
    if (fd == -1) {
        std::cerr << "[CAP] cam" << cam_id << " failed to open " << device
                  << ": " << strerror(errno) << std::endl;
        return false;
    }

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = capture_width;
    fmt.fmt.pix.height = capture_height;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    // UVC 摄像头是逐行扫描，用 FIELD_INTERLACED 会让部分驱动产生撕裂/花屏
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (ioctl(fd, VIDIOC_S_FMT, &fmt) == -1) {
        std::cerr << "[CAP] cam" << cam_id << " set fmt failed: " << strerror(errno) << std::endl;
        close(fd);
        return false;
    }
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
        std::cerr << "[CAP] cam" << cam_id << " does not accept MJPEG (got fourcc "
                  << fmt.fmt.pix.pixelformat << ")" << std::endl;
    }
    if ((int)fmt.fmt.pix.width != capture_width || (int)fmt.fmt.pix.height != capture_height) {
        std::cerr << "[CAP] cam" << cam_id << " requested " << capture_width << "x" << capture_height
                  << " but driver uses " << fmt.fmt.pix.width << "x" << fmt.fmt.pix.height << std::endl;
    }

    // 直接在驱动里限帧，避免满帧率占用 USB 带宽
    struct v4l2_streamparm parm;
    memset(&parm, 0, sizeof(parm));
    parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    parm.parm.capture.timeperframe.numerator = 1;
    parm.parm.capture.timeperframe.denominator = capture_fps;
    const bool hw_fps_ok = ioctl(fd, VIDIOC_S_PARM, &parm) == 0;
    if (!hw_fps_ok) {
        std::cerr << "[CAP] cam" << cam_id << " set fps failed, will rate-limit in software" << std::endl;
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd, VIDIOC_REQBUFS, &req) == -1 || req.count == 0) {
        std::cerr << "[CAP] cam" << cam_id << " reqbuf failed: " << strerror(errno) << std::endl;
        close(fd);
        return false;
    }

    // 多缓冲：只映射一个 buffer 反复复用会在解码期间丢帧，表现为卡顿/花屏
    std::vector<void*> buffers(req.count, nullptr);
    std::vector<size_t> buffer_lens(req.count, 0);
    for (uint32_t i = 0; i < req.count; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (ioctl(fd, VIDIOC_QUERYBUF, &buf) == -1) {
            std::cerr << "[CAP] cam" << cam_id << " querybuf failed index " << i << std::endl;
            close(fd);
            return false;
        }
        buffer_lens[i] = buf.length;
        buffers[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, buf.m.offset);
        if (buffers[i] == MAP_FAILED) {
            std::cerr << "[CAP] cam" << cam_id << " mmap failed index " << i << std::endl;
            buffers[i] = nullptr;
            close(fd);
            return false;
        }
        if (ioctl(fd, VIDIOC_QBUF, &buf) == -1) {
            std::cerr << "[CAP] cam" << cam_id << " initial qbuf failed" << std::endl;
            close(fd);
            return false;
        }
    }

    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd, VIDIOC_STREAMON, &type) == -1) {
        std::cerr << "[CAP] cam" << cam_id << " streamon failed: " << strerror(errno) << std::endl;
        close(fd);
        return false;
    }

    std::cout << "[CAP] cam" << cam_id << " " << device << " "
              << fmt.fmt.pix.width << "x" << fmt.fmt.pix.height
              << " MJPEG@" << capture_fps << "fps, buffers=" << req.count << std::endl;

    // 驱动已经按 capture_fps 限帧时不要再软件丢帧，否则 jitter 会把 20fps 压到 17fps
    const auto min_interval = hw_fps_ok
        ? std::chrono::microseconds(0)
        : (std::chrono::microseconds(1000000 / std::max(1, capture_fps)) -
           std::chrono::milliseconds(2));
    auto last_accept = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    auto last_stats = std::chrono::steady_clock::now();
    uint64_t ok = 0, dropped = 0, invalid = 0, errors = 0;
    int consecutive_fail = 0;

    bool healthy = true;
    while (running && healthy) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;

        if (ioctl(fd, VIDIOC_DQBUF, &buf) == -1) {
            if (errno == EINTR) continue;
            errors++;
            if (++consecutive_fail > 50) {
                std::cerr << "[CAP] cam" << cam_id << " too many DQBUF errors ("
                          << strerror(errno) << "), reopening" << std::endl;
                healthy = false;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            continue;
        }
        consecutive_fail = 0;

        if (buf.index >= buffers.size() || buffers[buf.index] == nullptr) {
            errors++;
            continue;
        }

        const auto now = std::chrono::steady_clock::now();
        // 软件限帧（驱动不支持 S_PARM 时兜底）
        if (now - last_accept < min_interval) {
            dropped++;
            ioctl(fd, VIDIOC_QBUF, &buf);
            continue;
        }
        last_accept = now;

        const unsigned char* data = (const unsigned char*)buffers[buf.index];
        const size_t n = buf.bytesused;
        // 完整 JPEG 必须有 SOI/EOI；USB 链路异常时会收到截断帧，直接丢，避免花屏
        const bool valid = n >= 4 && n <= buffer_lens[buf.index] &&
                           data[0] == 0xFF && data[1] == 0xD8 &&
                           data[n - 2] == 0xFF && data[n - 1] == 0xD9;
        std::vector<uchar> jpeg_data;
        if (valid) jpeg_data.assign(data, data + n);
        ioctl(fd, VIDIOC_QBUF, &buf);  // 尽快把 buffer 还给驱动

        if (!valid) {
            invalid++;
            if (invalid <= 5) {
                std::cerr << "[CAP] cam" << cam_id << " dropped truncated/invalid JPEG ("
                          << n << " bytes)" << std::endl;
            }
            if (++consecutive_fail > 100) {
                std::cerr << "[CAP] cam" << cam_id << " stream unusable, reopening" << std::endl;
                healthy = false;
            }
            continue;
        }
        consecutive_fail = 0;

        cv::Mat img = cv::imdecode(jpeg_data, cv::IMREAD_COLOR);
        if (img.empty()) {
            invalid++;
            continue;
        }
        ok++;

        // 电子后视镜直接在这里推流：检测慢不会拖慢画面
        try {
            publish_to_vipc(cam_id, img);
        } catch (...) {
            // 推流失败不影响采集
        }
        record_dashcam_frame(cam_id, img);

        if (car_detect[cam_id] > 0) {
            push_frame(cam_id, img);
        }

        if (now - last_stats >= std::chrono::seconds(5)) {
            const double secs = std::chrono::duration<double>(now - last_stats).count();
            std::cout << "[CAP] cam" << cam_id << " fps=" << (ok / secs)
                      << " ok=" << ok << " drop=" << dropped
                      << " invalid=" << invalid << " err=" << errors << std::endl;
            last_stats = now;
            ok = dropped = invalid = errors = 0;
        }
    }

    ioctl(fd, VIDIOC_STREAMOFF, &type);
    for (size_t i = 0; i < buffers.size(); i++) {
        if (buffers[i] != nullptr) munmap(buffers[i], buffer_lens[i]);
    }
    close(fd);
    return healthy;
}

// 共享 usbcamerad 的 wide 流：避免盲区和 wide 摄像头抢占同一 V4L2 设备
void capture_from_vision_ipc_wide(int cam_id) {
    VisionIpcClient client("camerad", VISION_STREAM_WIDE_ROAD, false);
    cout << "[CAP] cam" << cam_id << " using VisionIPC wide stream" << endl;

    while (running) {
        if (!client.connect(false)) {
            this_thread::sleep_for(chrono::milliseconds(100));
            continue;
        }

        auto last_frame_time = chrono::steady_clock::now();
        while (running) {
            VisionBuf *buf = client.recv();
            const auto now = chrono::steady_clock::now();
            if (buf == nullptr) {
                if (chrono::duration_cast<chrono::milliseconds>(now - last_frame_time).count() > 2000) {
                    cerr << "[CAP] cam" << cam_id << " VisionIPC wide recv timeout, reconnecting" << endl;
                    break;
                }
                this_thread::sleep_for(chrono::milliseconds(10));
                continue;
            }
            last_frame_time = now;

            if (buf->len < (size_t)buf->width * buf->height * 3 / 2) continue;
            cv::Mat yuv(static_cast<int>(buf->height) * 3 / 2, static_cast<int>(buf->width),
                        CV_8UC1, buf->addr);
            cv::Mat source;
            cv::cvtColor(yuv, source, cv::COLOR_YUV2BGR_NV12);
            if (source.empty()) continue;

            // 保留本项目 640x480 内部画面和主界面 4:3 后视镜：
            // 16:9 广角帧等比缩放后上下补黑边，不拉伸、不裁掉左右视野。
            static bool logged_wide_size = false;
            if (!logged_wide_size) {
                cout << "[CAP] wide input " << source.cols << "x" << source.rows
                     << " -> " << capture_width << "x" << capture_height << " (letterbox)" << endl;
                logged_wide_size = true;
            }
            // 先强制成 16:9，再缩放到 ROI 映射使用的活动区域，保证左右 ROI 始终对齐
            cv::Mat aspect_src = source;
            const double src_aspect = static_cast<double>(source.cols) / source.rows;
            constexpr double kWideAspect = 16.0 / 9.0;
            if (src_aspect > kWideAspect) {
                const int crop_w = static_cast<int>(std::lround(source.rows * kWideAspect));
                const int x0 = (source.cols - crop_w) / 2;
                aspect_src = source(cv::Rect(x0, 0, crop_w, source.rows));
            } else if (src_aspect < kWideAspect) {
                const int crop_h = static_cast<int>(std::lround(source.cols / kWideAspect));
                const int y0 = (source.rows - crop_h) / 2;
                aspect_src = source(cv::Rect(0, y0, source.cols, crop_h));
            }
            const int active_w = roi_active_width();
            const int active_h = roi_active_height();
            cv::Mat scaled;
            cv::resize(aspect_src, scaled, cv::Size(active_w, active_h));
            cv::Mat img = cv::Mat::zeros(capture_height, capture_width, CV_8UC3);
            const int offset_x = (capture_width - active_w) / 2;
            const int offset_y = (capture_height - active_h) / 2;
            scaled.copyTo(img(cv::Rect(offset_x, offset_y, active_w, active_h)));

            try {
                publish_wide_side_streams(cam_id, img);
            } catch (...) {
                // 推流失败不影响采集
            }
            record_dashcam_frame(cam_id, img);
            if (car_detect[cam_id] > 0) {
                push_frame(cam_id, img);
            }
        }
    }
}

// 采集线程入口：设备掉线/复位后自动重连（USB 链路异常时不用重启整个进程）
void capture_from_camera(const std::string& device, int cam_id) {
    if (fake_mode) {
        capture_fake(cam_id);
        return;
    }
    if (use_vision_ipc_wide()) {
        capture_from_vision_ipc_wide(cam_id);
        return;
    }

    struct stat st;
    if (stat(device.c_str(), &st) == 0 && S_ISREG(st.st_mode)) {
        capture_from_file(device, cam_id);
        return;
    }

    while (running) {
        const bool normal_exit = capture_v4l2_device(device, cam_id);
        if (!running) break;

        std::cerr << "[CAP] cam" << cam_id << " capture "
                  << (normal_exit ? "stopped" : "failed") << ", reconnecting in 2s: "
                  << device << std::endl;
        for (int i = 0; i < 20 && running; i++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}

// 推理线程函数
void inference_thread(int cam_id) {
    auto last_infer = std::chrono::steady_clock::now() - std::chrono::seconds(1);
    const auto infer_interval = std::chrono::microseconds(1000000 / std::max(1, infer_fps));

    while (running) {
        FrameData data;
        {
            std::unique_lock<std::mutex> lock(*queue_mutexes[cam_id]);
            queue_conds[cam_id]->wait(lock, [&] { return !frame_queues[cam_id].empty() || !running; });
            if (!running) break;
            data = frame_queues[cam_id].back();   // 只取最新帧
            while (!frame_queues[cam_id].empty()) frame_queues[cam_id].pop();
        }

        // 检测降频：推理只吃最新帧，降低 CPU 占用，避免拖慢采集/推流
        const auto now = std::chrono::steady_clock::now();
        if (now - last_infer < infer_interval) {
            continue;
        }
        last_infer = now;

        cv::Mat img = data.frame;

        // 空帧防护
        if (img.empty() || img.cols < 10 || img.rows < 10) {
            std::cerr << "[WARN] Camera " << cam_id << ": empty or invalid frame, skip inference" << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }

        if (car_detect[cam_id] > 0) {
            try {
                // ---------------- YOLO 推理 + ROI ----------------
                // 使用当前 cam 独立的 session，避免多线程并发访问全局 session
                auto result = detect_cars(img, get_session_for_cam(cam_id));
                std::vector<cv::Rect> cars = result.raw_boxes;
                std::vector<cv::Rect> cars_box = result.final_boxes;
                std::vector<cv::Rect> cars_in_roi;
                std::vector<cv::Rect> cars_box_in_roi;

                if (cam_id < camera_rois.size()) {
                    // 初始化左右盲区检测标志
                    int car_in_left = 0;
                    int car_in_right = 0;

                    for (auto &car : cars) {
                        // 检查车辆是否在任何子ROI区域内，并标记对应的状态
                        for (size_t roi_idx = 0; roi_idx < camera_rois[cam_id].sub_rois.size(); roi_idx++) {
                            const auto& sub_roi = camera_rois[cam_id].sub_rois[roi_idx];

                            if (is_in_roi(car, sub_roi.polygon)) {
                                cars_in_roi.push_back(car); // 只要在一个ROI内就加入显示列表
                                if (roi_idx == 0) { // 左盲区
                                    car_in_left = 1;
                                } else if (roi_idx == 1) { // 右盲区
                                    car_in_right = 1;
                                }
                            }
                        }
                    }

                    {
                        std::lock_guard<std::mutex> lock(lane_mutex);
                        camera_car_left[cam_id] = car_in_left;
                        camera_car_right[cam_id] = car_in_right;
                    }
                } else {
                    cars_in_roi = cars;
                }

                if (cam_id < camera_rois.size()) {
                    for (auto &car : cars_box) {
                        if (is_in_any_roi(car, camera_rois[cam_id].sub_rois)) {
                            cars_box_in_roi.push_back(car);
                        }
                    }
                }

                // 绘制所有子ROI区域
                if (cam_id < camera_rois.size() && !camera_rois[cam_id].sub_rois.empty()) {
                    for (size_t roi_idx = 0; roi_idx < camera_rois[cam_id].sub_rois.size(); roi_idx++) {
                        const auto& sub_roi = camera_rois[cam_id].sub_rois[roi_idx];
                        if (!sub_roi.polygon.empty()) {
                            if (roi_idx == 0) {
                                // 左盲区用绿色
                                cv::polylines(img, std::vector<std::vector<cv::Point>>{sub_roi.polygon}, true, cv::Scalar(0,255,0), 2);
                            } else if (roi_idx == 1) {
                                // 右盲区用蓝色
                                cv::polylines(img, std::vector<std::vector<cv::Point>>{sub_roi.polygon}, true, cv::Scalar(255,0,0), 2);
                            } else {
                                // 其他区域用黄色
                                cv::polylines(img, std::vector<std::vector<cv::Point>>{sub_roi.polygon}, true, cv::Scalar(0,255,255), 2);
                            }
                        }
                    }
                }

                for (auto &car : cars_box_in_roi) {
                    // 防止超出边界的矩形崩溃
                    cv::Rect safe_rect = car & cv::Rect(0, 0, img.cols, img.rows);
                    if (safe_rect.width > 0 && safe_rect.height > 0)
                        cv::rectangle(img, safe_rect, cv::Scalar(0,0,255), 2);
                }

            } catch (const cv::Exception &e) {
                std::cerr << "[ERROR] Camera " << cam_id << ": OpenCV exception during inference: " << e.what() << std::endl;
                continue;
            } catch (const std::exception &e) {
                std::cerr << "[ERROR] Camera " << cam_id << ": Exception during inference: " << e.what() << std::endl;
                continue;
            } catch (...) {
                std::cerr << "[ERROR] Camera " << cam_id << ": Unknown error during inference" << std::endl;
                continue;
            }
        }

        // ---------------- 更新共享图像 ----------------
        {
            std::lock_guard<std::mutex> lock(frame_mutex);
            if (cam_id >= shared_images.size()) shared_images.resize(cam_id + 1);
            //shared_images[cam_id] = img.clone();
            // 修复：必须 clone，否则 display 线程读取时 inference 线程覆盖同一块 Mat 内存，
            // 导致花屏/崩溃。clone 是浅拷贝 + 引用计数，开销可控。
            shared_images[cam_id] = img.clone();
        }
    }
}

// ---------------- 保存/加载 ROI ----------------
std::mutex roi_file_mutex;

// ================== 行车记录仪功能 ==================

// 替换路径中的环境变量（如 $LOGNAME）
std::string expand_env_vars(const std::string& path) {
    std::string result = path;
    size_t pos = 0;
    while ((pos = result.find("$", pos)) != std::string::npos) {
        size_t end = result.find_first_of("/\\", pos + 1);
        if (end == std::string::npos) {
            end = result.length();
        }
        std::string var_name = result.substr(pos + 1, end - pos - 1);
        char* var_value = getenv(var_name.c_str());
        if (var_value) {
            result.replace(pos, end - pos, var_value);
            pos += strlen(var_value);
        } else {
            pos = end;
        }
    }
    return result;
}

// 创建目录（递归）
bool create_directory(const std::string& path) {
    std::string expanded_path = expand_env_vars(path);
    struct stat info;
    if (stat(expanded_path.c_str(), &info) == 0) {
        if (info.st_mode & S_IFDIR) {
            return true;
        }
    }
    return mkdir(expanded_path.c_str(), 0755) == 0 || errno == EEXIST;
}

// 生成视频文件名：cam0_20240218_143025.mp4
std::string generate_video_filename(int cam_id) {
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;

    std::string expanded_dir = expand_env_vars(dashcam_config.save_dir);
    std::stringstream ss;
    ss << expanded_dir << "/cam" << cam_id << "_"
       << std::put_time(std::localtime(&time_t_now), "%Y%m%d_%H%M%S")
       << ".avi";
    return ss.str();
}

// 获取目录总大小（GB）
double get_directory_size_gb(const std::string& path) {
    double total_size = 0.0;
    std::string expanded_path = expand_env_vars(path);
    DIR* dir = opendir(expanded_path.c_str());
    if (!dir) return 0.0;

    struct dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
        if (entry->d_type == DT_REG) {
            std::string filepath = path + "/" + entry->d_name;
            struct stat st;
            if (stat(filepath.c_str(), &st) == 0) {
                total_size += st.st_size;
            }
        }
    }
    closedir(dir);
    return total_size / (1024.0 * 1024.0 * 1024.0);
}

// 删除旧视频文件以释放磁盘空间
void cleanup_old_videos() {
    if (dashcam_config.max_disk_usage_gb <= 0) return;

    std::string expanded_dir = expand_env_vars(dashcam_config.save_dir);
    double current_size = get_directory_size_gb(dashcam_config.save_dir);
    if (current_size <= dashcam_config.max_disk_usage_gb) return;

    std::vector<std::pair<std::string, time_t>> files;
    DIR* dir = opendir(expanded_dir.c_str());
    if (!dir) return;

    struct dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
        if (entry->d_type == DT_REG) {
            std::string filepath = expanded_dir + "/" + entry->d_name;
            struct stat st;
            if (stat(filepath.c_str(), &st) == 0) {
                files.emplace_back(filepath, st.st_mtime);
            }
        }
    }
    closedir(dir);

    // 按修改时间排序（旧文件在前）
    std::sort(files.begin(), files.end(),
        [](const auto& a, const auto& b) { return a.second < b.second; });

    // 删除旧文件直到满足空间限制
    for (const auto& file : files) {
        if (current_size <= dashcam_config.max_disk_usage_gb * 0.9) {
            break;
        }
        struct stat st;
        if (stat(file.first.c_str(), &st) == 0) {
            if (unlink(file.first.c_str()) == 0) {
                current_size -= st.st_size / (1024.0 * 1024.0 * 1024.0);
                std::cout << "[Dashcam] Deleted old video: " << file.first << std::endl;
            }
        }
    }
}

// 初始化录制器
bool init_recorder(DashcamRecorder& recorder, int cam_id, const cv::Mat& frame) {
    if (frame.empty()) return false;

    std::string filename = generate_video_filename(cam_id);
    int fourcc = cv::VideoWriter::fourcc(dashcam_config.codec[0],
                                          dashcam_config.codec[1],
                                          dashcam_config.codec[2],
                                          dashcam_config.codec[3]);

    recorder.writer = std::make_unique<cv::VideoWriter>(
        filename, fourcc, dashcam_config.record_fps, frame.size());

    if (!recorder.writer->isOpened()) {
        std::cerr << "[Dashcam] Failed to open video writer for cam" << cam_id << std::endl;
        return false;
    }

    recorder.current_file = filename;
    recorder.segment_start = steady_clock::now();
    recorder.frame_count = 0;
    recorder.last_write_time = steady_clock::now();
    recorder.is_recording = true;

    std::cout << "[Dashcam] Started recording: " << filename << std::endl;
    return true;
}

// 写入视频帧
void write_video_frame(DashcamRecorder& recorder, const cv::Mat& frame) {
    if (!recorder.writer || !recorder.writer->isOpened() || frame.empty()) {
        return;
    }

    // 帧率控制
    auto now = steady_clock::now();
    double elapsed_ms = std::chrono::duration<double, std::milli>(
        now - recorder.last_write_time).count();
    double frame_interval_ms = 1000.0 / recorder.target_fps;

    if (elapsed_ms < frame_interval_ms) {
        return;
    }

    recorder.writer->write(frame);
    recorder.frame_count++;
    recorder.last_write_time = now;

    // 检查是否需要分段（时间限制）
    auto segment_elapsed = std::chrono::duration_cast<std::chrono::seconds>(
        now - recorder.segment_start).count();

    if (segment_elapsed >= dashcam_config.segment_duration) {
        std::cout << "[Dashcam] Segment completed: " << recorder.current_file
                  << " (" << recorder.frame_count << " frames)" << std::endl;
        recorder.writer.release();
        recorder.is_recording = false;
    }
}

// 行车记录仪线程（定期清理和检查）
void dashcam_management_thread() {
    while (dashcam_running) {
        std::this_thread::sleep_for(std::chrono::seconds(60));

        if (dashcam_config.enabled) {
            cleanup_old_videos();
        }
    }
}

void save_rois_threadsafe(const std::string& filename){
    std::lock_guard<std::mutex> lock(roi_file_mutex);
    std::ofstream ofs(filename);
    for(const auto& cam_roi : camera_rois){
        for(const auto& sub_roi : cam_roi.sub_rois){
            for(const auto& pt : sub_roi.polygon){
                const cv::Point src = roi_frame_to_source(pt);
                ofs << src.x << " " << src.y << " ";
            }
            ofs << "\n";
        }
    }
}

void save_rois(const std::string& filename){
    std::ofstream ofs(filename);
    // 保存回 dst 的 640x384 坐标系，避免重启后重复缩放
    for(const auto& cam_roi : camera_rois){
        for (const auto& sub_roi : cam_roi.sub_rois) {
            if (!sub_roi.polygon.empty()) {
                for(const auto& pt : sub_roi.polygon){
                    const cv::Point src = roi_frame_to_source(pt);
                    ofs << src.x << " " << src.y << " ";
                }
            }
            ofs<<"\n";
        }
    }
}
void load_rois(const std::string& filename){
    std::ifstream ifs(filename);
    if(!ifs.is_open()) return;

    std::string line;

    // 按行读取，假定是为每个摄像头定义的ROI区域交替出现
    // 第一行是摄像头0的左盲区，第二行是摄像头0的右盲区
    // 第三行是摄像头1的左盲区，第四行是摄像头1的右盲区，以此类推
    std::vector<std::vector<cv::Point>> temp_polygons;
    while(std::getline(ifs,line)){
        // 跳过空行
        if(line.find_first_not_of(" \t\r\n") == std::string::npos) continue;

        std::vector<cv::Point> polygon;
        std::istringstream iss(line);
        int x,y;
        while(iss>>x>>y) polygon.push_back(roi_source_to_frame(cv::Point(x,y)));
        if (!polygon.empty()) {
            temp_polygons.push_back(polygon);
        }
    }

    // 确保至少有 cam_max_num 个摄像头
    if(camera_rois.size() < cam_max_num) {
        camera_rois.resize(cam_max_num);
    }

    // 每两个ROI组成一个摄像头的左右盲区
    for (size_t cam_idx = 0; cam_idx < temp_polygons.size() / 2; cam_idx++) {
        if(cam_idx >= camera_rois.size()) {
            camera_rois.resize(cam_idx + 1);
        }

        // 确保该摄像头有至少2个子ROI
        if(camera_rois[cam_idx].sub_rois.size() < 2) {
            camera_rois[cam_idx].sub_rois.resize(2);
        }

        // 更新左盲区 (索引0)
        size_t poly_idx = cam_idx * 2;
        if(poly_idx < temp_polygons.size()) {
            camera_rois[cam_idx].sub_rois[0].polygon = temp_polygons[poly_idx];
        }

        // 更新右盲区 (索引1)
        poly_idx = cam_idx * 2 + 1;
        if(poly_idx < temp_polygons.size()) {
            camera_rois[cam_idx].sub_rois[1].polygon = temp_polygons[poly_idx];
        }
    }

    std::cout << "[ROI] Loaded " << temp_polygons.size() / 2 << " cameras from rois.txt" << std::endl;
}

// ---------------- 单窗口拼接网格 ----------------
// 按实际有效画面数选择列/行（参考 cpv9-pc-dst）：单摄像头 1x1，不拼接也不留空白黑格。
static void single_window_grid(int valid_count, int& cols, int& rows) {
    if (valid_count <= 1) {
        cols = 1;
        rows = 1;
    } else if (valid_count <= 2) {
        cols = 2;
        rows = 1;
    } else if (valid_count <= 4) {
        cols = 2;
        rows = 2;
    } else {
        cols = 3;
        rows = (valid_count + 2) / 3;
    }
}

// 单摄 wide 流经 letterbox 后上下存在黑边，显示窗口里裁掉只保留 16:9 有效区。
static int single_window_crop_y(int frame_w, int frame_h) {
    if (!use_vision_ipc_wide() || frame_w <= 0 || frame_h <= 0) return 0;
    const int active_h = std::min(frame_h, frame_w * 9 / 16);
    if (active_h <= 0 || active_h >= frame_h) return 0;
    return (frame_h - active_h) / 2;
}

// ---------------- ROI 鼠标回调 ----------------
void mouse_callback(int event, int x, int y, int flags, void* userdata) {
    // userdata包含摄像头ID
    int* data = reinterpret_cast<int*>(userdata);
    int cam_id = data[0];  // 摄像头ID

    // 在多窗口模式下，使用全局变量 g_current_roi_idx 来决定编辑哪个盲区
    // 首先检查当前窗口是否是正在编辑的摄像头
    int roi_idx;
    if (single_window) {
        // 单窗口模式：从userdata获取roi_idx
        roi_idx = data[1];
    } else {
        // 多窗口模式：检查是否是当前编辑的摄像头
        if (cam_id != g_current_cam_id) {
            return; // 不是当前编辑的摄像头，忽略鼠标事件
        }
        roi_idx = g_current_roi_idx; // 使用当前编辑的ROI索引
    }

    // 确保有足够的ROI容器
    if (cam_id < 0) return;
    while (camera_rois.size() <= cam_id) {
        camera_rois.emplace_back();
    }

    // 确保该摄像头有足够的ROI区域（至少2个用于左右盲区）
    while (camera_rois[cam_id].sub_rois.size() <= roi_idx) {
        camera_rois[cam_id].sub_rois.emplace_back();
    }

    auto& roi = camera_rois[cam_id].sub_rois[roi_idx];

    // Convert display coordinates (which are mirrored) to underlying image coordinates.
    // For single_window (combined) mode, x/y are relative to the combined image; need to map to per-camera local coords.
    int local_x = x;
    int local_y = y;
    int img_w = 0, img_h = 0;
    {
        // read shared_images safely to get dimensions
        std::lock_guard<std::mutex> lock(frame_mutex);
        if (cam_id >= 0 && cam_id < shared_images.size() && !shared_images[cam_id].empty()) {
            img_w = shared_images[cam_id].cols;
            img_h = shared_images[cam_id].rows;
        }
        if (img_w > 0) {
            if (single_window) {
                // compute grid layout same as display_loop
                int valid_count = 0;
                int cell_index = 0;
                for (size_t i = 0; i < shared_images.size(); ++i) {
                    const cv::Mat& m = shared_images[i];
                    if (m.empty() || m.cols <= 10 || m.rows <= 10) continue;
                    if ((int)i < cam_id) cell_index++;
                    valid_count++;
                }
                int cols = 1, rows = 1;
                single_window_grid(std::max(valid_count, 1), cols, rows);
                const int cell_w = img_w;
                const int cell_h = (valid_count <= 1) ? (img_h - 2 * single_window_crop_y(img_w, img_h)) : img_h;
                const int col = cell_index % cols;
                const int row = cell_index / cols;
                local_x = x - col * cell_w;
                local_y = y - row * cell_h;
                // 单摄 wide 裁剪显示时，显示坐标需加回被裁掉的上下黑边
                if (valid_count <= 1) {
                    local_y += single_window_crop_y(img_w, img_h);
                }
            } else {
                // multi-window: x,y already local to the window
                local_x = x;
                local_y = y;
            }

            // clamp
            if (local_x < 0) local_x = 0;
            if (local_x >= img_w) local_x = img_w - 1;
            if (local_y < 0) local_y = 0;
            if (local_y >= img_h) local_y = img_h - 1;

            // display mirrors horizontally only when BLINDSPOT_MIRROR=1, so convert then
            if (blindspot_mirror_enabled()) {
              local_x = img_w - 1 - local_x;
            }
        }
    }

    auto distance = [](cv::Point a, cv::Point b) { return std::sqrt((a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y)); };
    const int select_radius = 10;

    static std::chrono::steady_clock::time_point last_save_time = std::chrono::steady_clock::now();
    bool changed = false;

    if (event == cv::EVENT_LBUTTONDOWN) {
        // 选择最近顶点拖动
        roi.selected_idx = -1;
        for (int i = 0; i < roi.polygon.size(); i++) {
            if (distance(roi.polygon[i], cv::Point(local_x, local_y)) < select_radius) {
                roi.selected_idx = i;
                return;
            }
        }
        // 没有选中顶点，新增顶点
        roi.polygon.push_back(cv::Point(local_x, local_y));
        changed = true;
    }
    else if (event == cv::EVENT_MOUSEMOVE) {
        if (roi.selected_idx != -1 && (flags & cv::EVENT_FLAG_LBUTTON)) {
            roi.polygon[roi.selected_idx] = cv::Point(local_x, local_y);
            changed = true;
        }
    }
    else if (event == cv::EVENT_LBUTTONUP) {
        roi.selected_idx = -1;
    }
    else if (event == cv::EVENT_RBUTTONDOWN) {
        // 删除最近顶点
        int idx = -1;
        float min_dist = select_radius;
        for (int i = 0; i < roi.polygon.size(); i++) {
            float d = distance(roi.polygon[i], cv::Point(local_x, local_y));
            if (d < min_dist) { min_dist = d; idx = i; }
        }
        if (idx != -1) {
            roi.polygon.erase(roi.polygon.begin() + idx);
            changed = true;
        }
    }

    // 如果有修改，实时保存
    //if (changed) save_rois_threadsafe("rois.txt");
    // 只每 0.5 秒保存一次
    if (changed) {
        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_save_time).count() > 500) {
            save_rois(g_rois_path);
            last_save_time = now;
            // // debug log
            // std::ofstream logf("/tmp/rois_debug.log", std::ios::app);
            // logf << "[ROILog] cam=" << cam_id << " roi=" << roi_idx << "\n";
            // for (const auto &pt : roi.polygon) logf << pt.x << "," << pt.y << " ";
            // logf << "\n";
            // logf.close();
        }
    }
}

// ---------------- 显示线程 ----------------
void display_loop() {
    const int interval_ms = 50;  // 刷新间隔 50ms (20fps)
    int key = 0;
    // 使用全局变量 g_current_roi_idx 和 g_current_cam_id

    while (running) {
        auto start_time = std::chrono::steady_clock::now();

        if(show_video)
        {
            std::lock_guard<std::mutex> lock(frame_mutex);

            if (single_window) {
                int cam_count = shared_images.size();
                if (cam_count == 0) goto wait_next;

                // 找到第一个有效帧
                int valid_index = -1;
                for (int i = 0; i < cam_count; ++i) {
                    if (!shared_images[i].empty() && shared_images[i].cols > 0 && shared_images[i].rows > 0) {
                        valid_index = i;
                        break;
                    }
                }

                // 没有有效帧，跳过
                if (valid_index == -1) goto wait_next;

                int width = shared_images[valid_index].cols;
                int height = shared_images[valid_index].rows;
                int type = shared_images[valid_index].type();

                // 统计实际有效画面数（cam_max_num 可能大于实际在线的摄像头数）
                int valid_count = 0;
                for (int i = 0; i < cam_count; ++i) {
                    if (!shared_images[i].empty() && shared_images[i].cols > 10 && shared_images[i].rows > 10)
                        valid_count++;
                }
                if (valid_count == 0) goto wait_next;

                // 按有效画面数决定网格：单摄 1x1，不留右侧空白黑格
                int cols = 1, rows = 1;
                single_window_grid(valid_count, cols, rows);

                // 单摄 wide 流去 letterbox：窗口内容保持 16:9，无上下黑边
                const int crop_y = (valid_count <= 1) ? single_window_crop_y(width, height) : 0;
                const int cell_w = width;
                const int cell_h = height - 2 * crop_y;

                cv::Mat combined = cv::Mat::zeros(rows * cell_h, cols * cell_w, type);

                bool has_any_frame = false;
                int frame_idx = 0;

                for (int i = 0; i < cam_count; ++i) {
                    if (shared_images[i].empty() || shared_images[i].cols < 10 || shared_images[i].rows < 10)
                        continue;

                    cv::Mat img = shared_images[i];
                    if (img.channels() == 1) {
                        cv::cvtColor(img, img, cv::COLOR_GRAY2BGR);
                    }
                    if (img.cols != width || img.rows != height) {
                        cv::resize(img, img, cv::Size(width, height));
                    }
                    if (crop_y > 0) {
                        img = img(cv::Rect(0, crop_y, cell_w, cell_h));
                    } else if (img.cols != cell_w || img.rows != cell_h) {
                        cv::resize(img, img, cv::Size(cell_w, cell_h));
                    }

                    // 默认保持真实左右方向；仅在 BLINDSPOT_MIRROR=1 时做水平镜像
                    if (blindspot_mirror_enabled()) {
                      cv::Mat flipped_img;
                      cv::flip(img, flipped_img, 1);
                      img = flipped_img;
                    }

                    int col = frame_idx % cols;
                    int row = frame_idx / cols;
                    cv::Rect roi(col * cell_w, row * cell_h, cell_w, cell_h);
                    img.copyTo(combined(roi));
                    frame_idx++;

                    has_any_frame = true;
                }

                if (has_any_frame && combined.cols > 0 && combined.rows > 0) {
                    // 窗口需为 WINDOW_NORMAL 才能被窗口管理器（wmctrl）自由平铺；
                    // 默认 WINDOW_AUTOSIZE 下 imshow 每帧按图像尺寸重置窗口，外部设置会失效。
                    static bool window_init = false;
                    static int last_cols = 0;
                    static int last_rows = 0;
                    if (!window_init) {
                        cv::namedWindow("All Cameras", cv::WINDOW_NORMAL);
                        cv::setWindowProperty("All Cameras", cv::WND_PROP_ASPECT_RATIO, cv::WINDOW_KEEPRATIO);
                        window_init = true;
                    }
                    if (combined.cols != last_cols || combined.rows != last_rows) {
                        cv::resizeWindow("All Cameras", combined.cols, combined.rows);
                        last_cols = combined.cols;
                        last_rows = combined.rows;
                    }
                    cv::imshow("All Cameras", combined);

                    // 为单窗口模式注册鼠标回调
                    static std::array<int, 2> single_window_roi_ids;
                    single_window_roi_ids[0] = g_current_cam_id;
                    single_window_roi_ids[1] = g_current_roi_idx;
                    cv::setMouseCallback("All Cameras", mouse_callback, single_window_roi_ids.data());
                }
            }
            else {
                for (int i = 0; i < shared_images.size(); ++i) {
                    if (shared_images[i].empty()) continue;
                    std::string window_name = "Camera " + std::to_string(i);
                    cv::Mat img = shared_images[i];
                    // 默认保持真实左右方向；仅在 BLINDSPOT_MIRROR=1 时做水平镜像
                    if (blindspot_mirror_enabled()) {
                      cv::Mat flipped; cv::flip(img, flipped, 1); img = flipped;
                    }
                    cv::imshow(window_name, img);

                    // 为每个摄像头创建ROI区域数据（用于多窗口模式切换编辑）
                    static std::vector<std::array<int, 2>> cam_roi_ids;
                    if(cam_roi_ids.size() <= i) cam_roi_ids.resize(i + 1);

                    // 存储当前摄像头的ID和当前编辑的ROI索引
                    cam_roi_ids[i][0] = i;  // cam_id
                    cam_roi_ids[i][1] = (g_current_cam_id == i) ? g_current_roi_idx : 0;  // roi_idx

                    cv::setMouseCallback(window_name, mouse_callback, cam_roi_ids[i].data());
                }
            }
        }

        // 无 GUI 调试窗口时不要调用 waitKey，避免无显示环境下报错
        key = show_video ? cv::waitKey(1) : 0;
        if (key == 27) { // ESC
            dcout << "display_loop end" << std::endl;
            running = false;
        }

        // 键盘快捷键切换编辑状态
        if (key == 'l' || key == 'L') {
            g_current_roi_idx = 0; // 切换到左盲区
            std::cout << "[Edit] Camera " << g_current_cam_id << ": Switched to LEFT BLIND SPOT" << std::endl;
        } else if (key == 'r' || key == 'R') {
            g_current_roi_idx = 1; // 切换到右盲区
            std::cout << "[Edit] Camera " << g_current_cam_id << ": Switched to RIGHT BLIND SPOT" << std::endl;
        } else if (key == 'n' || key == 'N') {
            // 切换摄像头
            g_current_cam_id = (g_current_cam_id + 1) % shared_images.size();
            g_current_roi_idx = 0; // 切换摄像头时重置为左盲区
            std::cout << "[Edit] Switched to Camera " << g_current_cam_id << " [LEFT BLIND]" << std::endl;
            std::cout << "[Edit] Tip: Press 'L' to edit LEFT blind, 'R' to edit RIGHT blind" << std::endl;
        }

    wait_next:
        // 计算剩余时间等待
        auto elapsed = std::chrono::steady_clock::now() - start_time;
        auto sleep_time = std::chrono::milliseconds(interval_ms) - elapsed;
        if (sleep_time > std::chrono::milliseconds(0))
            std::this_thread::sleep_for(sleep_time);
    }

    cv::destroyAllWindows();
}

// 线程函数
void lane_check_thread() {
    // 初始化摄像头盲区状态
    // camera_blind_spots.resize(devices.size());

    while (running) {
        // 为每个盲区分别统计检测结果
        std::vector<int> left_blind_detected(devices.size(), 0);   // 每个摄像头在左盲区的检测结果
        std::vector<int> right_blind_detected(devices.size(), 0);  // 每个摄像头在右盲区的检测结果

        // 上锁保护共享数据
        {
            std::lock_guard<std::mutex> lock(lane_mutex);

            for(int cam_id = 0; cam_id < camera_car_left.size(); cam_id++){
                if (cam_id >= camera_rois.size()) {
                    continue;
                }

                // 检查该摄像头的左盲区状态
                if(camera_car_left[cam_id] > 0){
                    left_blind_detected[camera_sign[cam_id]] |= 1 << cam_id;
                }

                // 检查该摄像头的右盲区状态
                if(camera_car_right[cam_id] > 0){
                    right_blind_detected[camera_sign[cam_id]] |= 1 << cam_id;
                }
            }
        }

        // 分别计算所有摄像头的整体左右盲区的安全状态
        bool any_left_unsafe = false;
        bool any_right_unsafe = false;

        for(size_t i = 0; i < left_blind_detected.size(); i++){
            if(left_blind_detected[i] > 0){
                any_left_unsafe = true;
            }
            if(right_blind_detected[i] > 0){
                any_right_unsafe = true;
            }
        }

        // 时间保持：检测到后短暂漏检继续维持告警，真正消失才撤销
        const int64_t hold_now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const bool left_blind = left_hold.update(any_left_unsafe, hold_now_ns);
        const bool right_blind = right_hold.update(any_right_unsafe, hold_now_ns);

        const int left_status = left_blind ? 0 : 1;
        const int right_status = right_blind ? 0 : 1;

        // 更新 lane_safe 并打印
        {
            std::lock_guard<std::mutex> lock(lane_mutex);

            if(lane_safe[0] != left_status){
                lane_safe[0] = left_status;
                std::cout << (lane_safe[0] ? "left lane safe!" : "left lane unsafe!") << std::endl;
            }

            if(lane_safe[1] != right_status){
                lane_safe[1] = right_status;
                std::cout << (lane_safe[1] ? "right lane safe!" : "right lane unsafe!") << std::endl;
            }
        }

        // Publish blindSpot message to cereal bus if PubMaster is available
        if (g_pm) {
            MessageBuilder msg;
            auto bs = msg.initEvent().initBlindSpot();
            // blind_flag: lane_safe == 0 表示该侧盲区检测到车辆
            const uint64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            const bool left_fresh = g_last_frame_ms_left.load() > 0 &&
                                    now_ms - g_last_frame_ms_left.load() < 1000;
            const bool right_fresh = g_last_frame_ms_right.load() > 0 &&
                                     now_ms - g_last_frame_ms_right.load() < 1000;

            bs.setLeftBlind(lane_safe[0] == 0);
            bs.setRightBlind(lane_safe[1] == 0);
            bs.setLeftValid(left_fresh && left_cam_valid);
            bs.setRightValid(right_fresh && right_cam_valid);
            bs.setDetectionEnabled(g_detection_enabled.load());
            bs.setSource("cam_blindspot");

            try {
                g_pm->send("blindSpot", msg);
            } catch (...) {
                std::cerr << "[PUB] Failed to send blindSpot message" << std::endl;
            }
        }

        // 控制线程循环频率，例如 100ms 一次
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

bool load_camera_config(const std::string &filename) {
    dcout.set_enabled(debug_mode);

    std::ifstream file(filename);
    if (!file.is_open()) {
        std::cerr << "Failed to open config file: " << filename << std::endl;
        return false;
    }

    std::string content((std::istreambuf_iterator<char>(file)),
                         std::istreambuf_iterator<char>());

    std::string err;
    auto json = json11::Json::parse(content, err);
    if (!err.empty()) {
        std::cerr << "JSON parse error: " << err << std::endl;
        return false;
    }

    // -------------------------------
    // 新增: 通用配置字段
    // -------------------------------
    if (json["debug"].is_bool()) {
        debug_mode = json["debug"].bool_value();
        std::cout << "[CFG] debug_mode = " << (debug_mode ? "true" : "false") << std::endl;
    }

    dcout.set_enabled(debug_mode);

    if (json["show_video"].is_bool()) {
        show_video = json["show_video"].bool_value();
        std::cout << "[CFG] show_video = " << (show_video ? "true" : "false") << std::endl;
    }

    if (json["single_window"].is_bool()) {
        single_window = json["single_window"].bool_value();
        std::cout << "[CFG] single_window = " << (single_window ? "true" : "false") << std::endl;
    }

    if (json["fake"].is_bool()) {
        fake_mode = json["fake"].bool_value();
        std::cout << "[CFG] fake mode = " << (fake_mode ? "true" : "false")
                  << " (synthetic frames, no USB camera)" << std::endl;
    }

    if (json["model_path"].is_string()) {
        g_model_path = resolve_data_path(json["model_path"].string_value());
        std::cout << "[CFG] model_path = " << g_model_path << std::endl;
    }

    if (json["vitisai_config"].is_string()) {
        g_vaip_config = resolve_data_path(json["vitisai_config"].string_value());
        std::cout << "[CFG] vitisai_config = " << g_vaip_config << std::endl;
    }

    // -------------------------------
    // 采集 / 推理负载配置
    // -------------------------------
    if (json["capture_width"].is_number())
        capture_width = std::max(160, std::min(1920, json["capture_width"].int_value()));
    if (json["capture_height"].is_number())
        capture_height = std::max(120, std::min(1080, json["capture_height"].int_value()));
    if (json["capture_fps"].is_number())
        capture_fps = std::max(1, std::min(30, json["capture_fps"].int_value()));
    if (json["vipc_width"].is_number())
        vipc_width = std::max(0, std::min(1920, json["vipc_width"].int_value()));
    if (json["vipc_height"].is_number())
        vipc_height = std::max(0, std::min(1080, json["vipc_height"].int_value()));
    if (json["infer_fps"].is_number())
        infer_fps = std::max(1, std::min(20, json["infer_fps"].int_value()));
    if (json["infer_threads"].is_number())
        infer_threads = std::max(1, std::min(8, json["infer_threads"].int_value()));
    if (json["detect_hold_ms"].is_number())
        detect_hold_ms = std::max(0, std::min(3000, json["detect_hold_ms"].int_value()));

    std::cout << "[CFG] capture " << capture_width << "x" << capture_height
              << "@" << capture_fps << "fps, infer_fps=" << infer_fps
              << ", infer_threads=" << infer_threads
              << ", detect_hold_ms=" << detect_hold_ms << std::endl;

    auto limit01 = [](float v) {
        return std::max(0.0f, std::min(1.0f, v));
    };

    if (json["raw_conf_threshold"].is_number())
        raw_conf_threshold = limit01(json["raw_conf_threshold"].number_value());
    if (json["nms_conf_threshold"].is_number())
        nms_conf_threshold = limit01(json["nms_conf_threshold"].number_value());
    if (json["nms_threshold"].is_number())
        nms_threshold = limit01(json["nms_threshold"].number_value());

    std::cout << "[CFG] raw_conf_threshold = " << raw_conf_threshold
              << ", nms_conf_threshold = " << nms_conf_threshold
              << ", nms_threshold = " << nms_threshold << std::endl;

    // -------------------------------
    // 行车记录仪配置
    // -------------------------------
    if (json["dashcam"].is_object()) {
        auto dashcam = json["dashcam"].object_items();
        if (dashcam.count("enabled") && dashcam["enabled"].is_bool()) {
            dashcam_config.enabled = dashcam["enabled"].bool_value();
            std::cout << "[CFG] dashcam enabled = " << (dashcam_config.enabled ? "true" : "false") << std::endl;
        }
        if (dashcam.count("record_fps") && dashcam["record_fps"].is_number()) {
            dashcam_config.record_fps = dashcam["record_fps"].int_value();
            std::cout << "[CFG] dashcam record_fps = " << dashcam_config.record_fps << std::endl;
        }
        if (dashcam.count("save_dir") && dashcam["save_dir"].is_string()) {
            dashcam_config.save_dir = dashcam["save_dir"].string_value();
            std::cout << "[CFG] dashcam save_dir = " << dashcam_config.save_dir << std::endl;
        }
        if (dashcam.count("segment_duration") && dashcam["segment_duration"].is_number()) {
            dashcam_config.segment_duration = dashcam["segment_duration"].int_value();
            std::cout << "[CFG] dashcam segment_duration = " << dashcam_config.segment_duration << "s" << std::endl;
        }
        if (dashcam.count("codec") && dashcam["codec"].is_string()) {
            dashcam_config.codec = dashcam["codec"].string_value();
            std::cout << "[CFG] dashcam codec = " << dashcam_config.codec << std::endl;
        }
        if (dashcam.count("max_disk_usage_gb") && dashcam["max_disk_usage_gb"].is_number()) {
            dashcam_config.max_disk_usage_gb = dashcam["max_disk_usage_gb"].number_value();
            std::cout << "[CFG] dashcam max_disk_usage_gb = " << dashcam_config.max_disk_usage_gb << std::endl;
        }
    }

    // -------------------------------
    // 摄像头配置
    // -------------------------------
    if (!json["cameras"].is_array()) {
        std::cerr << "Invalid config: 'cameras' must be an array" << std::endl;
        return false;
    }

    devices.clear();
    camera_sign.clear();

    for (const auto &cam : json["cameras"].array_items()) {
        devices.push_back(cam["device"].string_value());
        camera_sign.push_back(cam["sign"].int_value());
        car_detect.push_back(cam["car_detect"].int_value());

        // valid 表示“该侧摄像头已配置”，纯后视镜模式（car_detect=0）也算
        if (0 == cam["sign"].int_value()) {
          left_cam_valid = true;
        }
        if (1 == cam["sign"].int_value()) {
          right_cam_valid = true;
        }
    }

    std::cout << "[CFG] Loaded " << devices.size() << " cameras" << std::endl;
    for (size_t i = 0; i < devices.size(); ++i) {
        std::cout << "  Camera[" << i << "]: " << devices[i]
                  << ", sign=" << camera_sign[i]
                  << ", car_detect=" << car_detect[i] << std::endl;
    }

    return true;
}

// 获取本机真实 IP
inline string get_local_ip() {
    string local_ip = "0.0.0.0";
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock >= 0) {
        sockaddr_in serv{};
        serv.sin_family = AF_INET;
        serv.sin_addr.s_addr = inet_addr("8.8.8.8"); // 任意公网IP
        serv.sin_port = htons(53);
        if (connect(sock, (sockaddr*)&serv, sizeof(serv)) == 0) {
            sockaddr_in name{};
            socklen_t namelen = sizeof(name);
            if (getsockname(sock, (sockaddr*)&name, &namelen) == 0) {
                local_ip = inet_ntoa(name.sin_addr);
            }
        }
        close(sock);
    }
    return local_ip;
}

bool udp_comm_init(UDPComm &comm) {
    // 创建接收 socket
    comm.recv_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (comm.recv_sock < 0) { perror("recv socket"); return false; }

    int opt = 1;
    if (setsockopt(comm.recv_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0) {
        perror("setsockopt SO_REUSEADDR");
    }

    if (setsockopt(comm.recv_sock, SOL_SOCKET, SO_BROADCAST, &opt, sizeof(opt)) < 0) {
        perror("setsockopt SO_BROADCAST");
    }

    sockaddr_in recv_addr{};
    recv_addr.sin_family = AF_INET;
    recv_addr.sin_port = htons(LOCAL_RECV_PORT);
    recv_addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(comm.recv_sock, (sockaddr*)&recv_addr, sizeof(recv_addr)) < 0) {
        perror("bind"); return false;
    }

    // 创建发送 socket
    comm.send_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (comm.send_sock < 0) { perror("send socket"); return false; }

    opt = 1;
    if (setsockopt(comm.send_sock, SOL_SOCKET, SO_BROADCAST, &opt, sizeof(opt)) < 0) {
        perror("setsockopt send SO_BROADCAST");
    }

    comm.last_recv_time = steady_clock::now();
    return true;
}

void udp_comm_thread(UDPComm &comm) {
    std::cout << "[UDP] Thread started" << endl;

    string local_ip = get_local_ip();
    std::cout << "[UDP] local IP: " << local_ip << endl;

    comm.last_recv_time = chrono::steady_clock::now();
    comm.last_send_time = chrono::steady_clock::now();

    while (comm.running) {
        char buffer[4096] = {0};
        sockaddr_in sender_addr{};
        socklen_t sender_len = sizeof(sender_addr);

        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(comm.recv_sock, &readfds);

        timeval tv{};
        tv.tv_sec = 0;
        tv.tv_usec = 50 * 1000; // 50ms tick

        int ret = select(comm.recv_sock + 1, &readfds, nullptr, nullptr, &tv);
        if (ret < 0) {
            perror("[UDP] select error");
            continue;
        }

        /* ================= 接收数据 ================= */
        if (ret > 0 && FD_ISSET(comm.recv_sock, &readfds)) {
            int n = recvfrom(comm.recv_sock, buffer, sizeof(buffer) - 1, 0,
                             (sockaddr *)&sender_addr, &sender_len);
            if (n > 0) {
                buffer[n] = '\0';
                comm.last_recv_time = chrono::steady_clock::now();

                dcout << "[UDP] Received from "
                      << inet_ntoa(sender_addr.sin_addr) << ":"
                      << ntohs(sender_addr.sin_port)
                      << " -> " << buffer << endl;

                string err;
                Json j = Json::parse(buffer, err);
                if (!err.empty()) {
                    cerr << "[UDP] JSON parse error: " << err << endl;
                } else if (j["ip"].is_string() && j["port"].is_number() && j["device"].is_string() && j["device"].string_value() == "op" ) {

                    comm.last_ip = j["ip"].string_value();
                    comm.last_port = j["port"].int_value();

                    comm.remote_addr.sin_family = AF_INET;
                    comm.remote_addr.sin_addr.s_addr =
                        inet_addr(comm.last_ip.c_str());
                    comm.remote_addr.sin_port =
                        htons(comm.last_port);

                    dcout << "[UDP] Update remote -> " << comm.last_ip << ":" << comm.last_port << endl;
                }
            }
        }

        auto now = chrono::steady_clock::now();

        /* ================= 周期性 0.1s 主动发送 ================= */
        if (!comm.last_ip.empty() &&
            chrono::duration_cast<chrono::milliseconds>(
                now - comm.last_send_time).count() >= 100) {

            bool timeout =
                chrono::duration_cast<chrono::seconds>(
                    now - comm.last_recv_time).count() > 5;

            Json::object resp_obj = {
                {"resp", "cam_blind"},
                {"device", "camera"},
                {"timeout", timeout},
                {"ip", local_ip},
                {"port", LOCAL_RECV_PORT},
                {"version", FW_VERSION},
            };

            int detect_side = 0;
            if (left_cam_valid) {
                resp_obj["left_blind"] = !lane_safe[0];
                detect_side |= 1;
            }
            if (right_cam_valid) {
                resp_obj["right_blind"] = !lane_safe[1];
                detect_side |= 2;
            }
            resp_obj["detect_side"] = detect_side;

            Json resp(resp_obj);
            string out = resp.dump();

            sendto(comm.send_sock, out.c_str(), out.size(), 0,
                   (sockaddr *)&comm.remote_addr,
                   sizeof(comm.remote_addr));

            dcout << "[UDP] Periodic send -> " << out << endl;

            comm.last_send_time = now;
        }

        /* ================= 5 秒无接收 → 广播 timeout ================= */
        if (chrono::duration_cast<chrono::seconds>(
                now - comm.last_recv_time).count() > 5) {

            sockaddr_in bcast_addr{};
            bcast_addr.sin_family = AF_INET;
            bcast_addr.sin_port = htons(REMOTE_PORT);
            bcast_addr.sin_addr.s_addr = INADDR_BROADCAST;

            Json timeout_resp = Json::object{
                {"resp", "cam_blind"},
                {"device", "camera"},
                {"timeout", true},
                {"ip", local_ip},
                {"port", LOCAL_RECV_PORT},
                {"version", FW_VERSION},
                {"left_blind", left_cam_valid ? !lane_safe[0] : false},
                {"right_blind", right_cam_valid ? !lane_safe[1] : false},
            };

            string out = timeout_resp.dump();

            sendto(comm.send_sock, out.c_str(), out.size(), 0,
                   (sockaddr *)&bcast_addr,
                   sizeof(bcast_addr));

            dcout << "[UDP] Broadcast timeout -> " << out << endl;

            // 防止每 50ms 重复广播
            comm.last_recv_time = now;
        }
    }

    std::cout << "[UDP] Thread exiting" << endl;
    shutdown(comm.recv_sock, SHUT_RD);
    close(comm.recv_sock);
    close(comm.send_sock);
}

/*
void udp_comm_thread(UDPComm &comm) {
    std::cout << "[UDP] Thread started" << endl;
    string local_ip = get_local_ip();
    std::cout << "[UDP] local IP: " << local_ip << endl;

    while (comm.running) {
        char buffer[4096] = {0};
        sockaddr_in sender_addr{};
        socklen_t sender_len = sizeof(sender_addr);

        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(comm.recv_sock, &readfds);
        timeval tv{};
        tv.tv_sec = 1; // 1秒超时检查
        tv.tv_usec = 0;

        int ret = select(comm.recv_sock + 1, &readfds, nullptr, nullptr, &tv);
        if (ret < 0) {
            perror("[UDP] select error");
            continue;
        }

        if (ret > 0 && FD_ISSET(comm.recv_sock, &readfds)) {
            int n = recvfrom(comm.recv_sock, buffer, sizeof(buffer)-1, 0,
                             (sockaddr*)&sender_addr, &sender_len);
            if (n > 0) {
                buffer[n] = '\0';
                comm.last_recv_time = chrono::steady_clock::now();

                dcout << "[UDP] Received packet from "
                     << inet_ntoa(sender_addr.sin_addr) << ":"
                     << ntohs(sender_addr.sin_port)
                     << " -> " << buffer << endl;

                string err;
                Json j = Json::parse(buffer, err);
                if (!err.empty()) {
                    cerr << "[UDP] JSON parse error: " << err << endl;
                    continue;
                }

                if (j["ip"].is_string() && j["port"].is_number()) {
                    comm.last_ip = j["ip"].string_value();
                    comm.last_port = j["port"].int_value();

                    comm.remote_addr.sin_family = AF_INET;
                    comm.remote_addr.sin_addr.s_addr = inet_addr(comm.last_ip.c_str());
                    comm.remote_addr.sin_port = htons(comm.last_port);

                    Json::object resp_obj = {
                        {"resp", "cam_blind"},
                        {"device", "camera"},
                        {"timeout", false},
                        {"ip", local_ip},
                        {"port", LOCAL_RECV_PORT},
                        {"version", FW_VERSION},
                    };

                    int detect_side = 0;
                    if (left_cam_valid) {
                        resp_obj["left_blind"] = !lane_safe[0];
                        detect_side += 1;
                    }
                    if (right_cam_valid) {
                        resp_obj["right_blind"] = !lane_safe[1];
                        detect_side += 2;
                    }

                    resp_obj["detect_side"] = detect_side;

                    Json resp(resp_obj);

                    string out = resp.dump();
                    sendto(comm.send_sock, out.c_str(), out.size(), 0,
                           (sockaddr*)&comm.remote_addr, sizeof(comm.remote_addr));

                    dcout << "[UDP] Sent response to " << comm.last_ip
                         << ":" << comm.last_port
                         << " -> " << out << endl;
                }
            }
        }

        // 超过5秒没有收到数据，广播 timeout
        auto now = chrono::steady_clock::now();
        if (chrono::duration_cast<chrono::seconds>(now - comm.last_recv_time).count() > 5) {

            sockaddr_in bcast_addr{};
            bcast_addr.sin_family = AF_INET;
            bcast_addr.sin_port = htons(REMOTE_PORT);
            bcast_addr.sin_addr.s_addr = INADDR_BROADCAST;

            Json timeout_resp = Json::object{
                {"resp", "cam_blind"},
                {"device", "camera"},
                {"timeout", true},
                {"ip", local_ip},
                {"port", LOCAL_RECV_PORT},
                {"version", FW_VERSION},
                {"left_blind", lane_safe[0]?false:true},
                {"right_blind", lane_safe[1]?false:true}
            };
            string out = timeout_resp.dump();
            sendto(comm.send_sock, out.c_str(), out.size(), 0,
                   (sockaddr*)&bcast_addr, sizeof(bcast_addr));

            dcout << "[UDP] Broadcast timeout -> " << out << endl;

            comm.last_recv_time = now; // 避免重复广播
        }
    }

    std::cout << "[UDP] Thread exiting" << endl;
    shutdown(comm.recv_sock, SHUT_RD);
    close(comm.recv_sock);
    close(comm.send_sock);
}
*/

// === 新增：检测摄像头可用性，并移除无效项 ===
int filter_unusable_cameras(std::vector<std::string> &devices,
                            std::vector<int> &camera_sign,
                            std::vector<int> &car_detect) {
    auto probe_device = [&](const std::string &dev)->bool {
        // 0. 普通文件（视频）直接视为可用，用于离线自测
        struct stat st;
        if (stat(dev.c_str(), &st) == 0 && S_ISREG(st.st_mode)) {
            return true;
        }

        // 1. v4l2 ioctl 查询（最快最可靠）
        int fd = open(dev.c_str(), O_RDWR | O_NONBLOCK);
        if (fd >= 0) {
            struct v4l2_capability cap_info;
            if (ioctl(fd, VIDIOC_QUERYCAP, &cap_info) != -1) {
                close(fd);
                return true;
            }
            close(fd);
        }

        // 2. 再尝试用 OpenCV 打开
        cv::VideoCapture cap(dev, cv::CAP_V4L2);
        if (cap.isOpened()) {
            cap.release();
            return true;
        }

        return false;
    };

    const int timeout_sec = 60;
    const int interval_ms = 3000;

    auto start = std::chrono::steady_clock::now();

    // ---------------------------------------------------
    // 尝试等待直到所有摄像头都可用或超时
    // ---------------------------------------------------
    while (true) {
        bool all_ok = true;

        for (size_t i = 0; i < devices.size(); i++) {
            bool ok = probe_device(devices[i]);
            std::cout << "[CHECK] Camera " << devices[i]
                      << " => " << (ok ? "OK" : "FAIL") << std::endl;
            if (!ok) all_ok = false;
        }

        if (all_ok) break;

        // 检查是否超时
        auto now = std::chrono::steady_clock::now();
        int elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - start).count();
        if (elapsed >= timeout_sec) {
            std::cerr << "[ERROR] Not all cameras detected within "
                      << timeout_sec << " seconds.\n";
            break;  // 跳出循环，开始 erase 不可用设备
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(interval_ms));
        std::cout << "[INFO] Retrying camera detection..." << std::endl;
    }

    // ---------------------------------------------------
    // 最终删除检测失败的摄像头
    // ---------------------------------------------------
    int removed = 0;
    for (size_t i = 0; i < devices.size();) {
        if (!probe_device(devices[i])) {
            std::cerr << "[WARN] Camera not available after timeout: "
                      << devices[i] << " — removing\n";

            devices.erase(devices.begin() + i);
            if (i < camera_sign.size()) camera_sign.erase(camera_sign.begin() + i);
            if (i < car_detect.size()) car_detect.erase(car_detect.begin() + i);
            removed++;
        } else {
            i++;
        }
    }

    if (devices.empty()) {
        std::cerr << "[ERROR] No usable camera devices.\n";
        return 0;
    }

    std::cout << "[INFO] " << devices.size() << " usable cameras detected." << std::endl;

    return devices.size();
}

// === 新增：捕获 Ctrl+C / 系统关闭信号 ===
#include <csignal>
void signal_handler(int signo) {
    if (signo == SIGINT || signo == SIGTERM) {
        std::cout << "\n[Signal] Caught termination signal, stopping gracefully..." << std::endl;
        running = false;
    }
}

// ---------------- main ----------------
int main() {
    // 注册信号处理函数
    signal(SIGINT, signal_handler);
    signal(SIGTERM, signal_handler);

    // 先加载配置（model_path / fake 等），再初始化推理
    // BLINDSPOT_CONFIG 可指向 camera.fake.json 等替代配置，便于无硬件自测
    const char* cfg_env = std::getenv("BLINDSPOT_CONFIG");
    const std::string cfg_path = (cfg_env != nullptr && cfg_env[0] != '\0')
                                     ? std::string(cfg_env)
                                     : resolve_data_path("camera.json");
    if (!load_camera_config(cfg_path)) {
        return -1;
    }

    left_hold.set_hold_ms(detect_hold_ms);
    right_hold.set_hold_ms(detect_hold_ms);

    initialize_yolo();

    // UDP 联动是可选的：cp-pc 侧没有对应服务时不应阻塞后视镜
    UDPComm comm;
    if (!udp_comm_init(comm)) {
        std::cerr << "[UDP] init failed, continuing without UDP" << std::endl;
    }

    // Initialize PubMaster for publishing blind info
    try {
        g_pm = new PubMaster({"blindSpot"});
    } catch (...) {
        std::cerr << "[PUB] Failed to create PubMaster for blindSpot" << std::endl;
        g_pm = nullptr;
    }

    // VisionIPC 模式共享 usbcamerad 的 wide 流，绕过物理摄像头探测；
    // 未启用时保留原有 V4L2 直采与 fake/file 自测路径。
    if (use_vision_ipc_wide()) {
        devices.clear();
        devices.push_back("vision_ipc_wide");
        camera_sign.clear();
        camera_sign.push_back(0);
        car_detect.clear();
        car_detect.push_back(1);
        // 单路广角同时承担左右盲区，两侧都视为已配置有效相机
        left_cam_valid = true;
        right_cam_valid = true;
        cout << "[CFG] VisionIPC wide input enabled, left+right BSD from one stream" << endl;
    } else if (!fake_mode && filter_unusable_cameras(devices, camera_sign, car_detect) == 0) {
        return -1;  // 没有可用摄像头则退出
    }

    std::cout << "Loaded " << devices.size() << " cameras" << std::endl;
    cam_max_num = devices.size();

    // 初始化 mutex / condition_variable
    for (size_t i = 0; i < cam_max_num; i++) {
        queue_mutexes[i] = std::make_unique<std::mutex>();
        queue_conds[i] = std::make_unique<std::condition_variable>();
    }

    shared_images.resize(cam_max_num);
    camera_car_left.resize(cam_max_num, 0);
    camera_car_right.resize(cam_max_num, 0);
    lane_safe[0] = lane_safe[1] = -1;

    camera_rois.resize(cam_max_num);
    for (int i = 0; i < cam_max_num; i++) {
        // 为每个摄像头初始化两个子ROI（左盲区和右盲区）
        CameraROI left_roi;
        left_roi.polygon = {};  // 默认为空，加载文件时会填充

        CameraROI right_roi;
        right_roi.polygon = {};  // 默认为空，加载文件时会填充

        camera_rois[i].sub_rois.push_back(left_roi);
        camera_rois[i].sub_rois.push_back(right_roi);
    }

    g_rois_path = resolve_data_path("rois.txt");
    load_rois(g_rois_path);

    // ================== 初始化 VisionIPC Server（电子后视镜推流）==================
    // 把 USB 摄像头画面通过 VisionIPC 推送给 UI 显示，参考 navd/map_renderer 实现
    if (vipc_enabled) {
        try {
            if (vipc_width <= 0) vipc_width = capture_width;
            if (vipc_height <= 0) vipc_height = capture_height;
            g_vipc_server = new VisionIpcServer("cam_blindspot");
            // 为每个流创建 4 个缓冲区（轮换使用，避免读写冲突）
            const int NUM_VIPC_BUFFERS = 4;
            bool has_left = false, has_right = false;
            if (use_vision_ipc_wide()) {
                // 单路广角要同时给 UI 左右后视镜供流
                has_left = has_right = true;
            } else {
                for (int i = 0; i < cam_max_num; i++) {
                    if (i < (int)camera_sign.size()) {
                        if (camera_sign[i] == 0) has_left = true;
                        if (camera_sign[i] == 1) has_right = true;
                    }
                }
            }
            if (has_left) {
                g_vipc_server->create_buffers(VisionStreamType::VISION_STREAM_BLIND_LEFT,
                                              NUM_VIPC_BUFFERS, vipc_width, vipc_height);
                std::cout << "[VIPC] Created VISION_STREAM_BLIND_LEFT "
                          << vipc_width << "x" << vipc_height << std::endl;
            }
            if (has_right) {
                g_vipc_server->create_buffers(VisionStreamType::VISION_STREAM_BLIND_RIGHT,
                                              NUM_VIPC_BUFFERS, vipc_width, vipc_height);
                std::cout << "[VIPC] Created VISION_STREAM_BLIND_RIGHT "
                          << vipc_width << "x" << vipc_height << std::endl;
            }
            g_vipc_server->start_listener();
            std::cout << "[VIPC] Server 'cam_blindspot' started, waiting for UI to connect..."
                      << std::endl;
        } catch (const std::exception& e) {
            std::cerr << "[VIPC] Failed to init VisionIpcServer: " << e.what() << std::endl;
            delete g_vipc_server;
            g_vipc_server = nullptr;
            vipc_enabled = false;
        }
    }

    // ================== 初始化行车记录仪 ==================
    if (dashcam_config.enabled) {
        // 创建保存目录
        if (!create_directory(dashcam_config.save_dir)) {
            std::cerr << "[Dashcam] Failed to create directory: " << dashcam_config.save_dir << std::endl;
            dashcam_config.enabled = false;
        } else {
            std::cout << "[Dashcam] Initializing for " << cam_max_num << " cameras" << std::endl;
            std::cout << "[Dashcam] Save directory: " << dashcam_config.save_dir << std::endl;
            std::cout << "[Dashcam] Record FPS: " << dashcam_config.record_fps << std::endl;
            std::cout << "[Dashcam] Segment duration: " << dashcam_config.segment_duration << "s" << std::endl;
            std::cout << "[Dashcam] Max disk usage: " << dashcam_config.max_disk_usage_gb << " GB" << std::endl;

            // 初始化每个摄像头的录制器
            dashcam_recorders.resize(cam_max_num);
            for (int i = 0; i < cam_max_num; i++) {
                dashcam_recorders[i].target_fps = dashcam_config.record_fps;
                dashcam_recorders[i].is_recording = false;
            }

            // 清理旧视频
            cleanup_old_videos();
        }
    }

    // 创建摄像头采集和推理线程
    std::vector<std::thread> threads;
    for (int i = 0; i < cam_max_num; i++) {
        threads.emplace_back(capture_from_camera, devices[i], i);
        threads.emplace_back(inference_thread, i);
    }

    std::thread lane_thread(lane_check_thread);
    std::thread display_thread(display_loop);
    std::thread udp_thread;
    if (comm.recv_sock >= 0 && comm.send_sock >= 0) {
        udp_thread = std::thread(udp_comm_thread, std::ref(comm));
    }
    std::thread dashcam_thread;
    if (dashcam_config.enabled) {
        dashcam_thread = std::thread(dashcam_management_thread);
    }

    // 等待显示线程结束
    display_thread.join();
    std::cout << "display_loop exit" << std::endl;

    // 通知所有线程退出
    running = false;
    comm.running = false;
    dashcam_running = false;

    // 通知所有等待条件变量的推理线程
    for (int i = 0; i < cam_max_num; i++)
        queue_conds[i]->notify_all();

    // 等待摄像头采集 + 推理线程退出
    for (auto &t : threads)
        if (t.joinable())
            t.join();
    std::cout << "camera threads exit" << std::endl;

    // 等待车道检测线程退出
    if (lane_thread.joinable())
        lane_thread.join();
    std::cout << "lane_thread exit" << std::endl;

    // 等待 UDP 线程退出
    if (udp_thread.joinable())
        udp_thread.join();
    std::cout << "udp thread exit" << std::endl;

    // 等待行车记录仪线程退出
    if (dashcam_thread.joinable())
        dashcam_thread.join();
    std::cout << "dashcam thread exit" << std::endl;

    // 保存行车记录仪文件
    if (dashcam_config.enabled) {
        std::lock_guard<std::mutex> lock(dashcam_mutex);
        for (int i = 0; i < dashcam_recorders.size(); i++) {
            if (dashcam_recorders[i].writer && dashcam_recorders[i].writer->isOpened()) {
                std::cout << "[Dashcam] Closing recorder for cam" << i
                          << " - " << dashcam_recorders[i].current_file << std::endl;
                dashcam_recorders[i].writer.release();
            }
        }
        std::cout << "[Dashcam] All recordings saved" << std::endl;
    }

    // cleanup PubMaster
    if (g_pm) {
        delete g_pm;
        g_pm = nullptr;
    }

    // cleanup VisionIpcServer
    if (g_vipc_server) {
        delete g_vipc_server;
        g_vipc_server = nullptr;
        std::cout << "[VIPC] Server stopped" << std::endl;
    }

    return 0;
}

