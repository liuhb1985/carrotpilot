// =============================================================================
// ch347t.cc - LSM6DS3 IMU reader with CH347 USB-I2C and native I2C backends
//
// The backend state machine, bounded reinitialization and CH347 wait/recheck
// behavior are ported from the deployed ELF. Machine-license policy is
// intentionally not included.
// =============================================================================

#define _USE_MATH_DEFINES
#include <cmath>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <dlfcn.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <glob.h>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <system_error>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <sys/ioctl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>

#include "cereal/messaging/messaging.h"
#include "common/ratekeeper.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"

#ifndef INFO
#define INFO CLOUDLOG_INFO
#endif
#ifndef WARNING
#define WARNING CLOUDLOG_WARNING
#endif
#ifndef ERROR
#define ERROR CLOUDLOG_ERROR
#endif
#ifndef DEBUG
#define DEBUG CLOUDLOG_DEBUG
#endif

ExitHandler do_exit;

// -----------------------------------------------------------------------------
// Constants recovered from the ELF
// -----------------------------------------------------------------------------

static constexpr uint8_t WHO_AM_I_REG = 0x0F;
static constexpr uint8_t LSM6_ADDR_A = 0x6B;
static constexpr uint8_t LSM6_ADDR_B = 0x6A;
static constexpr uint8_t LSM6_WHO_AM_I = 0x69;
static constexpr uint8_t LSM6TRC_WHO_AM_I = 0x6A;

static constexpr float ACCEL_SCALE = 0.0005987549084238708f;
static constexpr float GYRO_SCALE  = 0.00015271631127689034f;
static constexpr float TEMP_OFFSET = 25.0f;

static constexpr int DEFAULT_I2C_BUS = 19;

static constexpr int REINIT_ERROR_THRESHOLD = 4;
static constexpr int MAX_REINIT_ATTEMPTS = 2;
static constexpr int MAX_STALE_FRAMES = 8;
static constexpr int CH347_WAIT_SECONDS = 50;
static constexpr int CH347_RECHECK_INTERVAL_MS = 2000;
static constexpr int YAW_SAMPLE_TARGET = 150;
static constexpr float YAW_MAX_ABS = 3.14159265358979323846f;

// -----------------------------------------------------------------------------
// Abstract LSM6DS3 interface
//
// DWARF confirms this class exists in the original translation unit at about
// line 231, with these pure virtual methods.
// -----------------------------------------------------------------------------

class LSM6DS3 {
public:
  virtual ~LSM6DS3() = default;

  virtual bool open() = 0;
  virtual bool init_sensor() = 0;
  virtual bool shutdown() = 0;
  virtual uint8_t read_u8(uint8_t reg) = 0;
  virtual void write_u8(uint8_t reg, uint8_t value) = 0;

  // Original ABI returns a vector-like object for block reads.
  virtual std::vector<uint8_t> read_block(uint8_t reg, int len) = 0;

  virtual cereal::SensorEventData::SensorSource source() const = 0;
};

// -----------------------------------------------------------------------------
// CH347 dynamic API typedefs
//
// These signatures are recovered from DWARF function types and call sites.
// -----------------------------------------------------------------------------

using CH347OpenDevice_t =
    int (*)(const char *dev_path);

using CH347CloseDevice_t =
    bool (*)(int fd);

using CH34xSetTimeout_t =
    bool (*)(int fd, int read_timeout_ms, int write_timeout_ms);

using CH347I2C_Set_t =
    bool (*)(int fd, int kbps);

using CH347I2C_SetIgnoreNack_t =
    bool (*)(int fd, uint8_t enable);

using CH347I2C_SetStretch_t =
    bool (*)(int fd, bool enable);

using CH347StreamI2C_t =
    bool (*)(int fd, int write_len, const uint8_t *write_buf,
             int read_len, uint8_t *read_buf);

using CH347StreamI2C_RetAck_t =
    bool (*)(int fd, int write_len, const uint8_t *write_buf,
             int read_len, uint8_t *read_buf, int *ret_len);

// -----------------------------------------------------------------------------
// CH347LSM6
//
// DWARF layout recovered exactly:
//
//   sizeof(CH347LSM6) = 120
//   dev_path_              @ +8
//   lib_handle_            @ +40
//   fd_                    @ +48
//   addr_                  @ +52
//   source_                @ +54
//   open_dev_              @ +56
//   close_dev_             @ +64
//   set_timeout_           @ +72
//   i2c_set_               @ +80
//   i2c_set_ignore_nack_   @ +88
//   i2c_set_stretch_       @ +96
//   stream_i2c_            @ +104
//   stream_i2c_ret_ack_    @ +112
// -----------------------------------------------------------------------------

class CH347LSM6 final : public LSM6DS3 {
public:
  CH347LSM6(const std::string &dev_path, void *lib_handle)
      : dev_path_(dev_path),
        lib_handle_(lib_handle),
        fd_(-1),
        addr_(0),
        source_(cereal::SensorEventData::SensorSource::LSM6DS3) {

    open_dev_ = reinterpret_cast<CH347OpenDevice_t>(
        dlsym(lib_handle_, "CH347OpenDevice"));
    close_dev_ = reinterpret_cast<CH347CloseDevice_t>(
        dlsym(lib_handle_, "CH347CloseDevice"));
    set_timeout_ = reinterpret_cast<CH34xSetTimeout_t>(
        dlsym(lib_handle_, "CH34xSetTimeout"));
    i2c_set_ = reinterpret_cast<CH347I2C_Set_t>(
        dlsym(lib_handle_, "CH347I2C_Set"));
    i2c_set_ignore_nack_ = reinterpret_cast<CH347I2C_SetIgnoreNack_t>(
        dlsym(lib_handle_, "CH347I2C_SetIgnoreNack"));
    i2c_set_stretch_ = reinterpret_cast<CH347I2C_SetStretch_t>(
        dlsym(lib_handle_, "CH347I2C_SetStretch"));
    stream_i2c_ = reinterpret_cast<CH347StreamI2C_t>(
        dlsym(lib_handle_, "CH347StreamI2C"));
    stream_i2c_ret_ack_ = reinterpret_cast<CH347StreamI2C_RetAck_t>(
        dlsym(lib_handle_, "CH347StreamI2C_RetAck"));
  }

  ~CH347LSM6() override = default;

  bool open() override;
  bool init_sensor() override;
  bool shutdown() override;

  uint8_t read_u8(uint8_t reg) override;
  void write_u8(uint8_t reg, uint8_t value) override;

  std::vector<uint8_t> read_block(uint8_t reg, int len) override;

  cereal::SensorEventData::SensorSource source() const override {
    return source_;
  }

  // The original binary has this helper as a separate non-virtual method.
  std::vector<uint8_t> stream_read(const uint8_t *write_buf,
                                   int write_len,
                                   int read_len);

private:
  std::string dev_path_;
  void *lib_handle_;
  int fd_;
  uint8_t addr_;
  cereal::SensorEventData::SensorSource source_;

  CH347OpenDevice_t open_dev_;
  CH347CloseDevice_t close_dev_;
  CH34xSetTimeout_t set_timeout_;
  CH347I2C_Set_t i2c_set_;
  CH347I2C_SetIgnoreNack_t i2c_set_ignore_nack_;
  CH347I2C_SetStretch_t i2c_set_stretch_;
  CH347StreamI2C_t stream_i2c_;
  CH347StreamI2C_RetAck_t stream_i2c_ret_ack_;
};

// -----------------------------------------------------------------------------
// CH347 open()
//
// Recovered behavior:
//   CH347OpenDevice(dev_path)
//   CH34xSetTimeout(fd, 2000, 2000)
//   CH347I2C_Set(fd, 1)
//   CH347I2C_SetIgnoreNack(fd, 1)
//   CH347I2C_SetStretch(fd, 1)
//   probe 0x6B then 0x6A, retry 8 times, sleep 20 ms
// -----------------------------------------------------------------------------

bool CH347LSM6::open() {
  fd_ = open_dev_(dev_path_.c_str());
  if (fd_ < 0) {
    throw std::runtime_error("failed to open " + dev_path_);
  }

  if (!set_timeout_(fd_, 2000, 2000)) {
    throw std::runtime_error("CH34xSetTimeout failed");
  }

  if (!i2c_set_(fd_, 1)) {
    throw std::runtime_error("CH347I2C_Set failed");
  }

  (void)i2c_set_ignore_nack_(fd_, 1);
  (void)i2c_set_stretch_(fd_, true);

  struct timespec ts{0, 0x01312d00}; // 20 ms

  for (int attempt = 0; attempt < 8; ++attempt) {
    for (uint8_t addr : {LSM6_ADDR_A, LSM6_ADDR_B}) {
      uint8_t write_buf[2] = {
        static_cast<uint8_t>(addr << 1),
        WHO_AM_I_REG
      };
      auto b = stream_read(write_buf, 2, 1);
      if (b.empty()) continue;

      uint8_t who = b[0];
      if (who == LSM6_WHO_AM_I || who == LSM6TRC_WHO_AM_I) {
        addr_ = addr;

        if (who == LSM6TRC_WHO_AM_I) {
          source_ = cereal::SensorEventData::SensorSource::LSM6DS3TRC;
        } else {
          source_ = cereal::SensorEventData::SensorSource::LSM6DS3;
        }

        cloudlog_e(
            INFO,
            "system/sensord/ch347t.cc",
            0x11f,
            "open",
            "CH347 LSM6DS3 detected at addr=0x%02X, who=0x%02X",
            addr_, who);
        return true;
      }
    }

    while (nanosleep(&ts, &ts) < 0 && errno == EINTR) {}
  }

  throw std::runtime_error("CH347 LSM6DS3 not detected on 0x6A/0x6B");
}

// -----------------------------------------------------------------------------
// init_sensor()
//
// The binary writes:
//   0x12 <- 0x01
//   sleep 100 ms
//   0x12 <- 0x04
//   0x10 <- 0x40
//   0x11 <- 0x40
// -----------------------------------------------------------------------------

bool CH347LSM6::init_sensor() {
  write_u8(0x12, 0x01);

  struct timespec ts{0, 0x05f5e100}; // 100 ms
  while (nanosleep(&ts, &ts) < 0 && errno == EINTR) {}

  write_u8(0x12, 0x04);
  write_u8(0x10, 0x40);
  write_u8(0x11, 0x40);
  return true;
}

bool CH347LSM6::shutdown() {
  if (fd_ >= 0) {
    try { write_u8(0x10, 0); } catch (...) {}
    try { write_u8(0x11, 0); } catch (...) {}

    try {
      close_dev_(fd_);
    } catch (...) {}

    fd_ = -1;
  }
  return true;
}

uint8_t CH347LSM6::read_u8(uint8_t reg) {
  uint8_t write_buf[2] = {
    static_cast<uint8_t>(addr_ << 1),
    reg
  };
  uint8_t val = 0;
  int ret_len = 0;
  if (!stream_i2c_ret_ack_(fd_, 2, write_buf, 1, &val, &ret_len)) {
    throw std::runtime_error("CH347 I2C read_u8 failed");
  }
  return val;
}

void CH347LSM6::write_u8(uint8_t reg, uint8_t value) {
  uint8_t buf[3] = {
    static_cast<uint8_t>(addr_ << 1),
    reg,
    value
  };

  if (!stream_i2c_(fd_, 3, buf, 0, nullptr)) {
    throw std::runtime_error("CH347 I2C block write address failed");
  }
}

std::vector<uint8_t> CH347LSM6::read_block(uint8_t reg, int len) {
  if (len < 0) throw std::length_error("CH347 I2C read length");

  uint8_t write_buf[2] = {
    static_cast<uint8_t>(addr_ << 1),
    reg
  };
  std::vector<uint8_t> out(static_cast<size_t>(len));
  int ret_len = 0;
  if (!stream_i2c_ret_ack_(fd_, 2, write_buf, len, out.data(), &ret_len)) {
    throw std::runtime_error("CH347 I2C block read data failed");
  }
  return out;
}

std::vector<uint8_t> CH347LSM6::stream_read(const uint8_t *write_buf,
                                            int write_len,
                                            int read_len) {
  if (read_len < 0) throw std::length_error("CH347 I2C read length");

  std::vector<uint8_t> out(static_cast<size_t>(read_len));
  int ret_len = 0;

  if (!stream_i2c_ret_ack_(fd_, write_len, write_buf,
                           read_len, out.data(), &ret_len)) {
    throw std::runtime_error("CH347 I2C read failed");
  }

  return out;
}

// -----------------------------------------------------------------------------
// Direct Linux I2C backend
//
// DWARF:
//   class I2CLSM6 starts around line 393
//   members bus_ @ 475, addr_ @ 476, fd_ @ 477, source_ @ 478
// -----------------------------------------------------------------------------

class I2CLSM6 final : public LSM6DS3 {
public:
  I2CLSM6(int bus, uint8_t addr)
      : bus_(bus), addr_(addr), fd_(-1),
        source_(cereal::SensorEventData::SensorSource::LSM6DS3) {}

  ~I2CLSM6() override = default;

  bool open() override;
  bool init_sensor() override;
  bool shutdown() override;

  uint8_t read_u8(uint8_t reg) override;
  void write_u8(uint8_t reg, uint8_t value) override;
  std::vector<uint8_t> read_block(uint8_t reg, int len) override;

  cereal::SensorEventData::SensorSource source() const override {
    return source_;
  }

private:
  int bus_;
  uint8_t addr_;
  int fd_;
  cereal::SensorEventData::SensorSource source_;
};

bool I2CLSM6::open() {
  char dev_path[32];
  snprintf(dev_path, sizeof(dev_path), "/dev/i2c-%d", bus_);

  fd_ = ::open(dev_path, O_RDWR);
  if (fd_ < 0) {
    throw std::runtime_error(
        std::string("failed to open ") + dev_path);
  }

  if (ioctl(fd_, I2C_SLAVE_FORCE, addr_) < 0) {
    ::close(fd_);
    fd_ = -1;
    throw std::runtime_error("I2C_SLAVE failed");
  }

  return true;
}

bool I2CLSM6::init_sensor() {
  write_u8(0x12, 0x01);

  struct timespec ts{0, 0x05f5e100};
  while (nanosleep(&ts, &ts) < 0 && errno == EINTR) {}

  write_u8(0x12, 0x04);
  write_u8(0x10, 0x40);
  write_u8(0x11, 0x40);
  return true;
}

bool I2CLSM6::shutdown() {
  if (fd_ >= 0) {
    try { write_u8(0x10, 0); } catch (...) {}
    try { write_u8(0x11, 0); } catch (...) {}
    ::close(fd_);
    fd_ = -1;
  }
  return true;
}

uint8_t I2CLSM6::read_u8(uint8_t reg) {
  if (::write(fd_, &reg, 1) != 1) {
    throw std::runtime_error("I2C write reg failed");
  }

  uint8_t val = 0;
  if (::read(fd_, &val, 1) != 1) {
    throw std::runtime_error("I2C_RDWR failed");
  }
  return val;
}

void I2CLSM6::write_u8(uint8_t reg, uint8_t value) {
  uint8_t b[2] = {reg, value};
  if (::write(fd_, b, 2) != 2) {
    throw std::runtime_error("I2C write reg failed");
  }
}

std::vector<uint8_t> I2CLSM6::read_block(uint8_t reg, int len) {
  if (len < 0) throw std::length_error("I2C read length");

  if (::write(fd_, &reg, 1) != 1) {
    throw std::runtime_error("I2C write reg failed");
  }

  std::vector<uint8_t> out(static_cast<size_t>(len));
  if (::read(fd_, out.data(), len) != len) {
    throw std::runtime_error("I2C_RDWR failed");
  }

  return out;
}

// -----------------------------------------------------------------------------
// CH347 library path
//
// The ELF contains:
//   /proc/self/exe
//   x86_64
//   amd64
//   arm-gnueabihf
//   arm-gnueabi
//   aarch64
//   /third_party/ch347/lib/
//   /third_party/ch347/lib/x64/dynamic/libch347.so
// -----------------------------------------------------------------------------

static std::vector<std::string> get_ch347_lib_candidates() {
  std::vector<std::string> cands;

  std::filesystem::path project_root;
  char exe_buf[4096] = {};
  ssize_t n = ::readlink("/proc/self/exe", exe_buf, sizeof(exe_buf) - 1);
  if (n > 0) {
    exe_buf[n] = '\0';
    project_root = std::filesystem::path(exe_buf).parent_path();

    // sensord/ch347t -> project root
    for (int i = 0; i < 2 && !project_root.empty(); ++i) {
      project_root = project_root.parent_path();
    }
  }

#if defined(__x86_64__)
  const char *arch_dir = "x64";
#elif defined(__aarch64__)
  const char *arch_dir = "aarch64";
#elif defined(__arm__)
  const char *arch_dir = "arm";
#else
  const char *arch_dir = "x64";
#endif

  if (!project_root.empty()) {
    cands.push_back((project_root / "third_party" / "ch347" / "lib" /
                     arch_dir / "dynamic" / "libch347.so").string());

    // Original binary also contains the x86_64 path literally.
    cands.push_back((project_root / "third_party" / "ch347" / "lib" /
                     "x64" / "dynamic" / "libch347.so").string());
  }

  // 系统安装位置：install_ch347.sh 会把库装到 /usr/local/lib
  cands.push_back("/usr/local/lib/libch347.so");
  cands.push_back("/usr/lib/libch347.so");
  cands.push_back("/usr/lib/x86_64-linux-gnu/libch347.so");

  // 裸库名交由 dlopen/ldconfig 解析（无路径时不做存在性检查）
  cands.push_back("libch347.so");

  return cands;
}

static std::string get_ch347_lib_path() {
  std::vector<std::string> cands = get_ch347_lib_candidates();

  for (const std::string &p : cands) {
    // 裸库名无法用文件系统判断，直接交给 dlopen 搜索 ldconfig 缓存
    if (p.find('/') == std::string::npos) return p;
    if (std::filesystem::exists(p)) return p;
  }

  // 全部缺失时返回首选路径，仅用于生成可读的错误日志
  return cands.empty() ? std::string("libch347.so") : cands.front();
}

// -----------------------------------------------------------------------------
// CH347 backend detection
// -----------------------------------------------------------------------------

static bool detect_ch347_backend(std::string &dev_path,
                                 std::string &lib_path) {
  // 后台检查线程与主线程都会调用，保护内部告警节流状态。
  static std::mutex detect_mutex;
  std::lock_guard<std::mutex> lock(detect_mutex);

  // 内核 AYSTARIK 驱动 (mfd-ch347 + i2c-ch347) 绑定 CH347 的 I2C 接口时，
  // 用户态 libch347 无法再访问该 USB 接口；禁用 CH347 用户态后端，
  // 让 main() 改用内核 /dev/i2c-* 后端（detect_imu_i2c_bus）。
  {
    DIR *d = opendir("/sys/bus/usb/drivers/ch347");
    if (d != nullptr) {
      bool kernel_bound = false;
      struct dirent *ent = nullptr;
      while ((ent = readdir(d)) != nullptr) {
        const std::string n = ent->d_name;
        if (n == "." || n == ".." || n == "bind" || n == "unbind" ||
            n == "module" || n == "uevent") {
          continue;
        }
        kernel_bound = true;
        break;
      }
      closedir(d);
      if (kernel_bound) {
        static time_t last_warn = 0;
        const time_t now = time(nullptr);
        if (now - last_warn > 60) {
          cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                     "detect_ch347_backend",
                     "Kernel ch347 I2C driver bound; using native I2C backend");
          last_warn = now;
        }
        return false;
      }
    }
  }

  const char *env_dev = std::getenv("SENSORD_CH347_DEV");
  const char *env_lib = std::getenv("SENSORD_CH347_LIB");

  if (env_dev && *env_dev) {
    dev_path = env_dev;
  } else {
    glob_t g{};
    if (glob("/dev/ch34x_pis*", 0, nullptr, &g) == 0 && g.gl_pathc > 0) {
      dev_path = g.gl_pathv[0];
    }
    globfree(&g);

    if (dev_path.empty() &&
        glob("/dev/ttyACM*", 0, nullptr, &g) == 0 && g.gl_pathc > 0) {
      dev_path = g.gl_pathv[0];
    }
    globfree(&g);
  }

  if (env_lib && *env_lib) {
    lib_path = env_lib;
  } else {
    lib_path = get_ch347_lib_path();
  }

  if (dev_path.empty()) {
    cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
               "detect_ch347_backend",
               "CH347 dev does not exist: %s", "/dev/ch34x_pis*");
    return false;
  }

  // 裸库名由动态链接器解析，无需文件系统存在性检查
  if (lib_path.find('/') != std::string::npos &&
      !std::filesystem::exists(lib_path)) {
    // 检测每 2s 重试一次，这里做节流，避免日志被同一条告警刷屏
    static std::string last_missing;
    static time_t last_warn = 0;
    time_t now = time(nullptr);
    if (lib_path != last_missing || now - last_warn > 60) {
      last_missing = lib_path;
      last_warn = now;
      cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                 "detect_ch347_backend",
                 "CH347 lib does not exist: %s (install via install_ch347.sh "
                 "or set SENSORD_CH347_LIB)", lib_path.c_str());
    }
    return false;
  }

  return true;
}

// -----------------------------------------------------------------------------
// I2C bus detection
//
// The ELF confirms the exact function name, uint8_t& address parameter and
// strings for SENSORD_I2C_BUS, /dev/i2c-*, WHO_AM_I probing and fallback.
// -----------------------------------------------------------------------------

static int detect_imu_i2c_bus(uint8_t &addr, bool *found = nullptr) {
  if (found) *found = false;

  const char *env = std::getenv("SENSORD_I2C_BUS");

  std::vector<int> buses;

  if (env && *env) {
    try {
      buses.push_back(std::stoi(env));
    } catch (...) {
      // Ignore malformed environment value and continue scanning.
    }
  } else {
    glob_t g{};
    if (glob("/dev/i2c-*", 0, nullptr, &g) == 0) {
      for (size_t i = 0; i < g.gl_pathc; ++i) {
        const char *p = g.gl_pathv[i];
        const char *dash = std::strrchr(p, '-');
        if (!dash) continue;
        try {
          buses.push_back(std::stoi(dash + 1));
        } catch (...) {}
      }
    }
    globfree(&g);
  }

  if (buses.empty()) buses.push_back(DEFAULT_I2C_BUS);

  std::sort(buses.begin(), buses.end());
  buses.erase(std::unique(buses.begin(), buses.end()), buses.end());

  for (int bus : buses) {
    cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
               "detect_imu_i2c_bus",
               "Probing IMU on env bus %d", bus);

    char path[32];
    snprintf(path, sizeof(path), "/dev/i2c-%d", bus);

    int fd = ::open(path, O_RDWR);
    if (fd < 0) continue;

    for (uint8_t a : {LSM6_ADDR_A, LSM6_ADDR_B}) {
      if (ioctl(fd, I2C_SLAVE_FORCE, a) < 0) continue;

      uint8_t reg = WHO_AM_I_REG;
      uint8_t who = 0;

      i2c_msg msgs[2]{};
      msgs[0].addr = a;
      msgs[0].flags = 0;
      msgs[0].len = 1;
      msgs[0].buf = &reg;

      msgs[1].addr = a;
      msgs[1].flags = I2C_M_RD;
      msgs[1].len = 1;
      msgs[1].buf = &who;

      i2c_rdwr_ioctl_data data{};
      data.msgs = msgs;
      data.nmsgs = 2;

      if (ioctl(fd, I2C_RDWR, &data) > 0 &&
          (who == LSM6_WHO_AM_I || who == LSM6TRC_WHO_AM_I)) {
        addr = a;
        ::close(fd);
        if (found) *found = true;

        cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                   "detect_imu_i2c_bus",
                   "LSM6DS3 on /dev/i2c-%d, addr=0x%02X",
                   bus, addr);
        return bus;
      }
    }

    ::close(fd);
    cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
               "detect_imu_i2c_bus",
               "LSM6DS3 not found on bus %d", bus);
  }

  addr = LSM6_ADDR_A;
  cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
             "detect_imu_i2c_bus",
             "LSM6DS3 not found, defaulting to bus %d addr 0x%02X",
             DEFAULT_I2C_BUS, addr);
  return DEFAULT_I2C_BUS;
}

// -----------------------------------------------------------------------------
struct Ch347UsbDevice {
  std::string sysfs_name;
  std::string driver;
};

static std::string read_sysfs_trimmed(const std::string &path) {
  std::ifstream f(path);
  std::string value;
  if (!std::getline(f, value)) return "";
  while (!value.empty() &&
         (value.back() == '\n' || value.back() == '\r' || value.back() == ' ')) {
    value.pop_back();
  }
  return value;
}

// Scan all USB devices, not only those currently bound to the generic "usb"
// driver: in native-I2C mode the CH347 is usually bound to ch34x_pis instead.
static bool find_ch347_usb_device(Ch347UsbDevice &out) {
  glob_t g{};
  if (glob("/sys/bus/usb/devices/*", 0, nullptr, &g) != 0) return false;

  bool found = false;
  for (size_t i = 0; i < g.gl_pathc && !found; ++i) {
    const std::string dir = g.gl_pathv[i];
    const size_t slash = dir.find_last_of('/');
    const std::string name = dir.substr(slash == std::string::npos ? 0 : slash + 1);

    std::string vid = read_sysfs_trimmed(dir + "/idVendor");
    std::string pid = read_sysfs_trimmed(dir + "/idProduct");
    if (vid.empty() || pid.empty()) {
      // 接口设备（如 1-2:1.0）可能没有自己的 idVendor，回退到父 USB 设备。
      const std::string base = name.substr(0, name.find(':'));
      const std::string parent = dir.substr(0, slash + 1) + base;
      vid = read_sysfs_trimmed(parent + "/idVendor");
      pid = read_sysfs_trimmed(parent + "/idProduct");
    }
    if (vid != "1a86" || (pid != "55db" && pid != "55dd")) continue;

    char link[512] = {};
    ssize_t n = ::readlink((dir + "/driver").c_str(), link, sizeof(link) - 1);
    if (n <= 0) continue;
    link[n] = '\0';
    const std::string driver = std::filesystem::path(link).filename().string();
    if (driver.empty() ||
        driver.find_first_not_of(
            "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") !=
            std::string::npos) {
      continue;
    }

    out.sysfs_name = name;
    out.driver = driver;
    found = true;
  }
  globfree(&g);
  return found;
}

static bool usb_rebind_ch347(const Ch347UsbDevice &dev) {
  const std::string unbind = "/sys/bus/usb/drivers/" + dev.driver + "/unbind";
  const std::string bind = "/sys/bus/usb/drivers/" + dev.driver + "/bind";
  const std::string present = "/sys/bus/usb/devices/" + dev.sysfs_name;

  bool unbind_ok = false;
  bool bind_ok = false;
  {
    std::ofstream f(unbind);
    if (f.is_open()) {
      f << dev.sysfs_name;
      f.flush();
      unbind_ok = f.good();
    }
  }
  usleep(100000);
  {
    std::ofstream f(bind);
    if (f.is_open()) {
      f << dev.sysfs_name;
      f.flush();
      bind_ok = f.good();
    }
  }
  usleep(1000000);

  // 真正的硬件健康由紧随其后的 sensor.open() 验证；这里只确认 sysfs 操作成功且设备节点仍在。
  return unbind_ok && bind_ok && std::filesystem::exists(present);
}

static bool reinit_sensor(LSM6DS3 &sensor, const std::string &name) {
  cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
             "reinit_sensor", "%s: reinitializing sensor...", name.c_str());

  try {
    sensor.shutdown();

    // Perform USB rebind if we are using the I2C backend to recover from frozen hardware
    if (name == "I2C") {
      Ch347UsbDevice usb_dev;
      if (find_ch347_usb_device(usb_dev)) {
        cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                   "reinit_sensor", "%s: Attempting USB rebind for dev=%s driver=%s",
                   name.c_str(), usb_dev.sysfs_name.c_str(), usb_dev.driver.c_str());
        if (!usb_rebind_ch347(usb_dev)) {
          cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                     "reinit_sensor", "%s: USB rebind failed, continuing with open()", name.c_str());
        }
      } else {
        cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                   "reinit_sensor", "%s: CH347 USB device not found, skipping rebind", name.c_str());
      }
    }

    sensor.open();
    sensor.init_sensor();

    cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
               "reinit_sensor",
               "%s: sensor reinitialized successfully", name.c_str());
    return true;
  } catch (const std::exception &e) {
    cloudlog_e(ERROR, "system/sensord/ch347t.cc", 0,
               "reinit_sensor",
               "%s: reinitialization failed: %s",
               name.c_str(), e.what());
    return false;
  }
}

// -----------------------------------------------------------------------------
// Publishing helpers
//
// These match the binary's function names and line ordering.
// -----------------------------------------------------------------------------

static void publish_accelerometer(
    PubMaster &pm,
    cereal::SensorEventData::SensorSource source,
    float x, float y, float z) {

  MessageBuilder msg;
  auto evt = msg.initEvent();
  auto data = evt.initAccelerometer();

  data.setSource(source);
  data.setTimestamp(evt.getLogMonoTime());

  auto acc = data.initAcceleration();
  auto v = acc.initV(3);
  v.set(0, x);
  v.set(1, y);
  v.set(2, z);

  pm.send("accelerometer", msg);
}

static void publish_gyroscope(
    PubMaster &pm,
    cereal::SensorEventData::SensorSource source,
    float x, float y, float z) {

  MessageBuilder msg;
  auto evt = msg.initEvent();
  auto data = evt.initGyroscope();

  data.setSource(source);
  data.setTimestamp(evt.getLogMonoTime());

  auto gyro = data.initGyroUncalibrated();
  auto v = gyro.initV(3);
  v.set(0, x);
  v.set(1, y);
  v.set(2, z);

  pm.send("gyroscope", msg);
}

static void publish_temperature(
    PubMaster &pm,
    cereal::SensorEventData::SensorSource source,
    float temp) {

  MessageBuilder msg;
  auto evt = msg.initEvent();
  auto data = evt.initTemperatureSensor();

  data.setSource(source);
  data.setTemperature(temp);

  pm.send("temperatureSensor", msg);
}

// -----------------------------------------------------------------------------
// Sensor cache
//
// The exact original type is compiler-generated in the binary. The decoded
// DWARF shows a local "cache" object and raw float fields. This structure
// represents the same information.
// -----------------------------------------------------------------------------

struct SensorCache {
  float acc[3] = {};
  float gyro[3] = {};
  float temperature = 0.0f;
  bool have_acc = false;
  bool have_gyro = false;
  bool have_temperature = false;
};

// -----------------------------------------------------------------------------
// Main sensor loop
//
// Recovered high-confidence behavior:
//
//   status = sensor.read_u8(0x1E)
//   bit 0 -> accelerometer block at 0x28, 6 bytes
//   bit 1 -> gyroscope block at 0x22, 6 bytes
//   signed little-endian int16 conversion
//   accel scale ~= 0.000598755
//   gyro scale  ~= 0.000152716
//   stale-data retry/reinit messages and backend switching
// -----------------------------------------------------------------------------

static void sensor_read_loop(
    LSM6DS3 &sensor,
    PubMaster &pm,
    RateKeeper &rk,
    const std::string &backend_name,
    std::atomic<bool> &switch_backend) {

  sensor.open();
  sensor.init_sensor();

  cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
             "sensor_read_loop", "Using %s backend",
             backend_name.c_str());

  SensorCache cache;
  int temp_ticks = 0;
  int consecutive_errors = 0;
  int reinit_attempts = 0;
  int stale_frames = 0;
  bool send_stale = false;
  bool fresh_temperature = false;
  uint64_t last_log_t = 0;
  uint64_t last_stale_log_t = 0;
  uint64_t last_loop_t = 0;
  uint64_t last_wait_log_t = 0;
  float last_printed_acc[3] = {0};
  float last_printed_gyro[3] = {0};

  float yaw_offset = 0.0f;
  bool yaw_calibrated = false;
  int yaw_sample_ticks = 0;
  std::vector<std::pair<float, float>> yaw_samples;

  std::string load_path = "/data/params/d/ImuYawOffset";
  std::ifstream yaw_file(load_path);
  if (!yaw_file.is_open()) {
    load_path = "/tmp/imu_yaw_offset";
    yaw_file.open(load_path);
  }
  if (yaw_file.is_open()) {
    float loaded_yaw = 0.0f;
    if ((yaw_file >> loaded_yaw) && std::isfinite(loaded_yaw) &&
        std::fabs(loaded_yaw) <= YAW_MAX_ABS) {
      yaw_offset = loaded_yaw;
      yaw_calibrated = true;
      cloudlog_e(INFO, "system/sensord/ch347t.cc", 0, "sensor_read_loop",
                 "Loaded saved ImuYawOffset: %.4f rad", yaw_offset);
    } else {
      cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0, "sensor_read_loop",
                 "Ignoring invalid saved ImuYawOffset in %s", load_path.c_str());
    }
    yaw_file.close();
  }

  while (!do_exit && !switch_backend.load()) {
    rk.keepTime();

    // 检测循环滞后（对齐二进制 "%s lagging by %.2f ms"）。
    const uint64_t loop_now = nanos_since_boot();
    if (last_loop_t != 0) {
      const double interval_ms = static_cast<double>(loop_now - last_loop_t) / 1e6;
      if (interval_ms > 20.0) {  // 期望 ~104Hz (~9.6ms)，超过 20ms 记为滞后
        cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0, "sensor_read_loop",
                   "%s lagging by %.2f ms", backend_name.c_str(), interval_ms - 9.6);
      }
    }
    last_loop_t = loop_now;

    bool fresh_acc = false;
    bool fresh_gyro = false;

    try {
      // 一次性读取 12 字节连续寄存器（0x22 OUTX_L_G 到 0x2D OUTZ_H_XL）
      auto b = sensor.read_block(0x22, 12);
      if (b.size() < 12 && loop_now - last_wait_log_t > 1e9) {
        cloudlog_e(INFO, "system/sensord/ch347t.cc", 0, "sensor_read_loop",
                   "[%s] Waiting for sensor data...", backend_name.c_str());
        last_wait_log_t = loop_now;
      }
      if (b.size() >= 12) {
        // 真正的新帧到达后清零 stale 历史，reinit 成功本身不算恢复。
        stale_frames = 0;

        // 陀螺仪 (0x22 - 0x27)
        int16_t gx = static_cast<int16_t>(
            static_cast<uint16_t>(b[0]) |
            (static_cast<uint16_t>(b[1]) << 8));
        int16_t gy = static_cast<int16_t>(
            static_cast<uint16_t>(b[2]) |
            (static_cast<uint16_t>(b[3]) << 8));
        int16_t gz = static_cast<int16_t>(
            static_cast<uint16_t>(b[4]) |
            (static_cast<uint16_t>(b[5]) << 8));

        cache.gyro[0] = -gy * GYRO_SCALE;
        cache.gyro[1] = gx * GYRO_SCALE;
        cache.gyro[2] = gz * GYRO_SCALE;
        cache.have_gyro = true;
        fresh_gyro = true;

        // 加速度计 (0x28 - 0x2D)
        int16_t ax = static_cast<int16_t>(
            static_cast<uint16_t>(b[6]) |
            (static_cast<uint16_t>(b[7]) << 8));
        int16_t ay = static_cast<int16_t>(
            static_cast<uint16_t>(b[8]) |
            (static_cast<uint16_t>(b[9]) << 8));
        int16_t az = static_cast<int16_t>(
            static_cast<uint16_t>(b[10]) |
            (static_cast<uint16_t>(b[11]) << 8));

        cache.acc[0] = -ay * ACCEL_SCALE;
        cache.acc[1] = ax * ACCEL_SCALE;
        cache.acc[2] = az * ACCEL_SCALE;
        cache.have_acc = true;
        fresh_acc = true;
      }

      // 温度传感器读取：降频为每 100 帧（约 1 秒）读取一次
      temp_ticks++;
      if (temp_ticks >= 100) {
        temp_ticks = 0;
        try {
          auto tb = sensor.read_block(0x20, 2);
          if (tb.size() >= 2) {
            int16_t raw_temp = static_cast<int16_t>(
                static_cast<uint16_t>(tb[0]) |
                (static_cast<uint16_t>(tb[1]) << 8));
            float t_scale = (sensor.source() == cereal::SensorEventData::SensorSource::LSM6DS3) ? 16.0f : 256.0f;
            float temp = TEMP_OFFSET + raw_temp / t_scale;
            if (std::isfinite(temp)) {
              cache.temperature = temp;
              cache.have_temperature = true;
              fresh_temperature = true;
            }
          }
        } catch (...) {
          // Temperature is non-critical.
        }
      }

      if (consecutive_errors > 0) {
        cloudlog_e(INFO, "system/sensord/ch347t.cc", 0, "sensor_read_loop",
                   "%s: I2C recovered after %d errors",
                   backend_name.c_str(), consecutive_errors);
      }

      consecutive_errors = 0;
      reinit_attempts = 0;

    } catch (const std::exception &e) {
      ++consecutive_errors;

      if (cache.have_acc || cache.have_gyro) {
        const bool stale_limit_reached = stale_frames >= MAX_STALE_FRAMES;
        if (!stale_limit_reached) {
          ++stale_frames;
          send_stale = true;
        }

        uint64_t stale_log_t = nanos_since_boot();
        if (stale_log_t - last_stale_log_t > 1e9) {
          cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                     "sensor_read_loop",
                     "%s: I2C error, sending stale data (%d/%d)%s",
                     backend_name.c_str(),
                     stale_frames,
                     MAX_STALE_FRAMES,
                     stale_limit_reached ? ", publishing suppressed" : "");
          last_stale_log_t = stale_log_t;
        }
      }

      if (consecutive_errors >= REINIT_ERROR_THRESHOLD) {
        if (reinit_attempts >= MAX_REINIT_ATTEMPTS) {
          cloudlog_e(ERROR, "system/sensord/ch347t.cc", 0,
                     "sensor_read_loop",
                     "%s: reinit failed after %d attempts, giving up",
                     backend_name.c_str(), reinit_attempts);
          switch_backend.store(true);
          break;
        }

        ++reinit_attempts;
        cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                   "sensor_read_loop",
                   "%s: %d consecutive errors, reinit (%d/%d)",
                   backend_name.c_str(),
                   consecutive_errors,
                   reinit_attempts,
                   MAX_REINIT_ATTEMPTS);

        // Mounting yaw is installation-specific and survives sensor reinit.
        // Discard only in-flight samples so an unfinished calibration does not
        // mix data from before and after the reinit.
        yaw_samples.clear();
        yaw_sample_ticks = 0;

        if (reinit_sensor(sensor, backend_name)) {
          consecutive_errors = 0;
          cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                     "sensor_read_loop", "%s: sensor reinitialized successfully",
                     backend_name.c_str());
          continue;
        }
        // 设备断开状态下避免高频 CPU 占用，暂停 1 秒后继续重试。
        usleep(1000000);
        continue;
      }

      usleep(2000);
    }

    // 自动 XY 偏航角自适应标定：只在低角速度、合理加速度下按时间跨度采样，并剔除离群样本
    if (!yaw_calibrated && cache.have_acc && cache.have_gyro && fresh_acc && fresh_gyro) {
      const float gz = cache.gyro[2];
      const float ax = cache.acc[0];
      const float ay = cache.acc[1];
      const float norm = std::sqrt(ax * ax + ay * ay);

      if (std::fabs(gz) < 0.02f && norm > 1.0f && norm < 4.0f &&
          ++yaw_sample_ticks >= 10) {
        yaw_sample_ticks = 0;

        // 解决加速与减速方向混淆Bug：通过投影将所有向量对齐到同一正半平面（ax >= 0）
        const float sign = (ax >= 0.0f) ? 1.0f : -1.0f;
        const float sx = ax * sign;
        const float sy = ay * sign;

        bool consistent = true;
        if (!yaw_samples.empty()) {
          float mx = 0.0f, my = 0.0f;
          for (const auto &s : yaw_samples) {
            mx += s.first;
            my += s.second;
          }
          mx /= yaw_samples.size();
          my /= yaw_samples.size();
          const float mean_norm = std::sqrt(mx * mx + my * my);
          if (mean_norm > 0.1f && (sx * mx + sy * my) < 0.5f * norm * mean_norm) {
            consistent = false;
          }
        }

        if (consistent) {
          yaw_samples.push_back({sx, sy});
        }

        if (yaw_samples.size() >= static_cast<size_t>(YAW_SAMPLE_TARGET)) {
          float sum_x = 0.0f, sum_y = 0.0f;
          for (const auto &s : yaw_samples) {
            sum_x += s.first;
            sum_y += s.second;
          }
          const float avg_x = sum_x / yaw_samples.size();
          const float avg_y = sum_y / yaw_samples.size();
          // avg_x对应的是减速方向，取相反方向计算车辆正向的偏航角
          const float candidate = std::atan2(-avg_y, -avg_x);

          if (!std::isfinite(candidate) || std::fabs(candidate) > YAW_MAX_ABS) {
            yaw_samples.clear();
            cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                       "sensor_read_loop", "Invalid yaw calibration, discarding samples");
          } else {
            yaw_offset = candidate;
            yaw_calibrated = true;

            std::string save_path = "/data/params/d/ImuYawOffset";
            std::string tmp_path = save_path + ".tmp";
            std::ofstream out_file(tmp_path);
            if (!out_file.is_open()) {
              save_path = "/tmp/imu_yaw_offset";
              tmp_path = save_path + ".tmp";
              out_file.open(tmp_path);
            }
            if (out_file.is_open()) {
              out_file << yaw_offset;
              out_file.close();
              std::error_code ec;
              std::filesystem::rename(tmp_path, save_path, ec);
              if (ec) {
                cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                           "sensor_read_loop", "Failed to save ImuYawOffset: %s",
                           ec.message().c_str());
              }
            }
            cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0, "sensor_read_loop",
                       "IMU Yaw auto-calibrated: %.4f rad (%.2f deg)",
                       yaw_offset, yaw_offset * 180.0f / M_PI);
          }
        }
      }
    }

    // 旋转只作用于发布副本；cache 保留原始值，避免 stale 帧被反复旋转
    float out_acc[3] = {cache.acc[0], cache.acc[1], cache.acc[2]};
    float out_gyro[3] = {cache.gyro[0], cache.gyro[1], cache.gyro[2]};
    if (yaw_calibrated) {
      const float cos_y = std::cos(yaw_offset);
      const float sin_y = std::sin(yaw_offset);
      const float rx = out_acc[0], ry = out_acc[1];
      out_acc[0] = rx * cos_y + ry * sin_y;
      out_acc[1] = -rx * sin_y + ry * cos_y;
      const float gx = out_gyro[0], gy = out_gyro[1];
      out_gyro[0] = gx * cos_y + gy * sin_y;
      out_gyro[1] = -gx * sin_y + gy * cos_y;
    }

    const auto source = sensor.source();

    if (cache.have_acc && (fresh_acc || send_stale)) {
      publish_accelerometer(pm, source, out_acc[0], out_acc[1], out_acc[2]);
    }

    if (cache.have_gyro && (fresh_gyro || send_stale)) {
      publish_gyroscope(pm, source, out_gyro[0], out_gyro[1], out_gyro[2]);
    }

    if (fresh_temperature && cache.have_temperature) {
      publish_temperature(pm, source, cache.temperature);
    }

    send_stale = false;
    fresh_temperature = false;

    uint64_t now = nanos_since_boot();
    float diff_acc = 0.0f;
    float diff_gyro = 0.0f;
    if (cache.have_acc) {
      diff_acc = std::max({std::fabs(out_acc[0] - last_printed_acc[0]),
                           std::fabs(out_acc[1] - last_printed_acc[1]),
                           std::fabs(out_acc[2] - last_printed_acc[2])});
    }
    if (cache.have_gyro) {
      diff_gyro = std::max({std::fabs(out_gyro[0] - last_printed_gyro[0]),
                            std::fabs(out_gyro[1] - last_printed_gyro[1]),
                            std::fabs(out_gyro[2] - last_printed_gyro[2])});
    }

    bool big_change = (diff_acc > 0.5f) || (diff_gyro > 0.05f);
    uint64_t print_interval = big_change ? 1e9 : 10e9; // 变化大时1s，变化小时10s

    if (now - last_log_t > print_interval) {
      if (cache.have_acc && cache.have_gyro) {
        fprintf(stderr, "[%s] ACC: [%7.2f, %7.2f, %7.2f] m/s^2  GYRO: [%7.3f, %7.3f, %7.3f] rad/s\n",
                backend_name.c_str(),
                out_acc[0], out_acc[1], out_acc[2],
                out_gyro[0], out_gyro[1], out_gyro[2]);
        fflush(stderr);
      }
      last_log_t = now;
      if (cache.have_acc) {
        memcpy(last_printed_acc, out_acc, sizeof(last_printed_acc));
      }
      if (cache.have_gyro) {
        memcpy(last_printed_gyro, out_gyro, sizeof(last_printed_gyro));
      }
    }
  }

  try {
    sensor.shutdown();
  } catch (...) {}
}

// -----------------------------------------------------------------------------
// CH347 waiting helper
// -----------------------------------------------------------------------------

static bool wait_for_ch347(std::string &dev_path, std::string &lib_path) {
  cloudlog_e(INFO, "system/sensord/ch347t.cc", 0, "wait_for_ch347",
             "Waiting up to %ds for CH347 device...", CH347_WAIT_SECONDS);

  for (int sec = 0; sec < CH347_WAIT_SECONDS && !do_exit; ++sec) {
    if (detect_ch347_backend(dev_path, lib_path)) {
      cloudlog_e(INFO, "system/sensord/ch347t.cc", 0, "wait_for_ch347",
                 "CH347 device detected after %ds", sec);
      return true;
    }
    cloudlog_e(INFO, "system/sensord/ch347t.cc", 0, "wait_for_ch347",
               "CH347 not responding, retry in %dms...", 1000);
    sleep(1);
  }
  return false;
}

// -----------------------------------------------------------------------------
// main
//
// Backend state machine: CH347 first, native I2C fallback, with a background
// checker for CH347 hotplug. Machine-license policy is intentionally excluded.
// -----------------------------------------------------------------------------

int main(int argc, char **argv) {
  (void)argc;
  (void)argv;

  PubMaster pm({"accelerometer", "gyroscope", "temperatureSensor"});
  RateKeeper rk("sensord_ch347", 104.0f);

  std::string ch347_dev;
  std::string ch347_lib;
  std::atomic<bool> switch_backend{false};
  bool waited_for_ch347 = false;

  while (!do_exit) {
    bool have_ch347 = detect_ch347_backend(ch347_dev, ch347_lib);

    uint8_t addr = LSM6_ADDR_A;
    bool have_i2c = false;
    const int bus = detect_imu_i2c_bus(addr, &have_i2c);

    // 只有两个后端都不可用时才做一次有界等待；正常 I2C 运行时由后台检查线程负责热切换。
    if (!have_ch347 && !have_i2c && !waited_for_ch347) {
      waited_for_ch347 = true;
      have_ch347 = wait_for_ch347(ch347_dev, ch347_lib);
      if (!have_ch347) {
        cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                   "main", "CH347 not available after waiting");
      }
    }

    if (have_ch347) {
      waited_for_ch347 = false;
      switch_backend.store(false);
      cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                 "main", "CH347 backend available, starting...");

      bool loop_completed = false;
      void *handle = dlopen(ch347_lib.c_str(), RTLD_NOW | RTLD_LOCAL);
      if (!handle) {
        cloudlog_e(ERROR, "system/sensord/ch347t.cc", 0,
                   "main", "Failed to load CH347 library: %s", dlerror());
      } else {
        try {
          CH347LSM6 sensor(ch347_dev, handle);
          sensor_read_loop(sensor, pm, rk, "CH347", switch_backend);
          loop_completed = true;
        } catch (const std::exception &e) {
          cloudlog_e(ERROR, "system/sensord/ch347t.cc", 0,
                     "main", "%s: open/init failed: %s", "CH347", e.what());
        }
        dlclose(handle);
      }

      if (do_exit) break;
      if (loop_completed && !switch_backend.load()) {
        cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                   "main", "CH347: clean exit");
        break;
      }
      cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                 "main", "CH347 backend failed, falling back to direct I2C");
      sleep(1);
      continue;
    }

    if (!have_i2c) {
      cloudlog_e(WARNING, "system/sensord/ch347t.cc", 0,
                 "main", "I2C backend failed, retrying in 2s...");
      sleep(2);
      continue;
    }

    switch_backend.store(false);
    std::atomic<bool> checker_stop{false};
    std::thread ch347_checker([&switch_backend, &checker_stop]() {
      while (!do_exit && !checker_stop.load()) {
        std::string dev, lib;
        if (detect_ch347_backend(dev, lib)) {
          cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                     "ch347_checker",
                     "CH347 detected during I2C fallback, preparing switch...");
          switch_backend.store(true);
          return;
        }
        std::this_thread::sleep_for(
            std::chrono::milliseconds(CH347_RECHECK_INTERVAL_MS));
      }
    });

    bool loop_completed = false;
    try {
      I2CLSM6 sensor(bus, addr);
      cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                 "main",
                 "Starting direct I2C backend (bus=%d, addr=0x%02X)",
                 bus, addr);

      sensor_read_loop(sensor, pm, rk, "I2C", switch_backend);
      loop_completed = true;
    } catch (const std::exception &e) {
      cloudlog_e(ERROR, "system/sensord/ch347t.cc", 0,
                 "main", "%s: open/init failed: %s", "I2C", e.what());
    }

    checker_stop.store(true);
    if (ch347_checker.joinable()) ch347_checker.join();

    if (do_exit) break;
    if (!loop_completed) {
      sleep(2);
      continue;
    }
    if (!switch_backend.load()) {
      cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
                 "main", "I2C: clean exit");
      break;
    }
    cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
               "main", "Switching from I2C to CH347...");
  }

  cloudlog_e(INFO, "system/sensord/ch347t.cc", 0,
             "main", "sensord_ch347 exiting");

  return 0;
}
