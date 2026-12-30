#!/usr/bin/env python3
"""离线行驶日志智能分析。

读取 logs/drive_logs/ 下的 JSONL（由 drive_logger.py 生成），自动判断
行驶过程中是否存在异常，输出可读报告 + JSON 报告。

复核范围：
  - 服务健康：invalid / not_alive / freq_bad / 消息年龄（stale）
  - 控制闭环：carControl -> carOutput 一致性、controlsState/plan 目标一致性
  - 帧链：各相机/模型/里程计 frameId 连续性、跨流对齐
  - IMU/姿态：roll/pitch、重力方向、加速度模长、角速度一致性
  - 车辆/导航：CAN、GPS、限速、雷达、热/电压、驾驶员监控

用法:
    python3 scripts/analyze_drive_logs.py [日志目录或单个 jsonl 文件]

默认目录与记录器一致: <BASEDIR>/logs/drive_logs/，可用 DRIVE_LOG_DIR 覆盖。
"""

import json
import math
import os
import sys
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path

from openpilot.common.basedir import BASEDIR

SEVERITY_ORDER = ["info", "warn", "critical"]

# 消息年龄告警阈值（ms）。超过阈值的采样计入 age_high。
AGE_LIMITS_MS = {
  "road_sof": 300, "wide_sof": 300, "model_eof": 300, "camodo_eof": 300,
  "pose_ts": 300, "lat_model": 500, "long_model": 500, "radar_cs": 500,
  "map_render": 1500, "carrot_pos": 1500, "carrot_navi": 1500,
}

# 服务陈旧阈值（ms），按 svc_mono 与行 mono 计算。
STALE_LIMITS_MS = {
  "carState": 150, "carControl": 150, "carOutput": 150, "controlsState": 150,
  "selfdriveState": 150, "modelV2": 250, "drivingModelData": 250,
  "cameraOdometry": 250, "roadCameraState": 250, "wideRoadCameraState": 250,
  "driverCameraState": 250, "livePose": 250, "radarState": 250,
  "lateralPlan": 250, "longitudinalPlan": 250, "liveTracks": 250,
  "deviceState": 1500, "managerState": 1500, "peripheralState": 1500,
  "procLog": 3500, "clocks": 25000, "carParams": 65000,
}

# 执行器输出一致性容差。carOutput 是最终发到 CAN 的值，允许与 carControl 有小差异。
ACT_TOL = {
  "torque": 0.08, "accel": 0.35, "gas": 0.08, "brake": 0.08,
  "steeringAngleDeg": 2.5, "curvature": 0.02,
}


def default_dir() -> Path:
  override = os.getenv("DRIVE_LOG_DIR")
  return Path(override) if override else Path(BASEDIR) / "logs/drive_logs"


def collect_files(arg: str | None) -> list[Path]:
  if arg:
    p = Path(arg)
    if p.is_file():
      return [p]
    if p.is_dir():
      return sorted(p.glob("*.jsonl"))
    return []
  return sorted(default_dir().glob("*.jsonl"))


def finite(v):
  if v is None or isinstance(v, bool):
    return None
  try:
    x = float(v)
  except (TypeError, ValueError, OverflowError):
    return None
  return x if math.isfinite(x) else None


def num(v):
  return finite(v) is not None


def vec(v):
  if not isinstance(v, (list, tuple)) or len(v) < 3:
    return None
  out = [finite(x) for x in v[:3]]
  return out if all(x is not None for x in out) else None


def dv(d, key, default=None):
  if not isinstance(d, dict):
    return default
  return d.get(key, default)


def load_rows(files: list[Path]):
  for path in files:
    with open(path, encoding="utf-8") as f:
      for line in f:
        line = line.strip()
        if not line:
          continue
        try:
          yield path, json.loads(line)
        except json.JSONDecodeError:
          continue


class Analyzer:
  def __init__(self):
    self.findings: list[dict] = []
    self.rows = 0
    self.files: set[str] = set()
    self.first_t = None
    self.last_t = None
    self.duration = 0.0
    self.flag_counts = Counter()
    self.event_counts = Counter()
    self.frame_gaps = defaultdict(int)
    self.frame_regressions = Counter()
    self.frame_misaligned = Counter()
    self.last_frame = {}
    self.actuator_mismatch = Counter()
    self.control_enable_mismatch = 0
    self.curvature_mismatch = 0
    self.long_target_mismatch = 0
    self.standstill_accel = 0
    self.age_max = defaultdict(float)
    self.age_high = Counter()
    self.age_negative = Counter()
    self.stale_services = Counter()
    self.imu_pose_abnormal = 0
    self.acc_norm_bad = 0
    self.gravity_bad = 0
    self.imu_rot_mismatch = 0
    self.yaw_mismatch = 0
    self.gps_samples = 0
    self.gps_no_fix = 0
    self.gps_speed_mismatch = 0
    self.nav_samples = 0
    self.nav_speed_violation = 0
    self.high_temp = 0
    self.low_voltage = 0
    self.lane_missing = 0
    self.active_samples = 0
    self.freq_bad_counts = Counter()

  def add(self, severity, code, message, **extra):
    self.findings.append({"severity": severity, "code": code, "message": message, **extra})

  # ---- 帧链 -------------------------------------------------------------
  def track_frame(self, name, value):
    fid = finite(value)
    if fid is None:
      return
    fid = int(fid)
    last = self.last_frame.get(name)
    if last is not None:
      if fid < last:
        self.frame_regressions[name] += 1
      elif fid > last + 1:
        self.frame_gaps[name] += fid - last - 1
    self.last_frame[name] = fid

  def align_frames(self, a_name, b_name, a_val, b_val, tol=2):
    a, b = finite(a_val), finite(b_val)
    if a is None or b is None:
      return
    if abs(int(a) - int(b)) > tol:
      self.frame_misaligned[f"{a_name}/{b_name}"] += 1

  # ---- 单行分析 ---------------------------------------------------------
  def analyze_row(self, path, r):
    self.files.add(str(path))
    self.rows += 1
    t = finite(r.get("t"))
    if t is not None:
      self.first_t = t if self.first_t is None else min(self.first_t, t)
      self.last_t = t if self.last_t is None else max(self.last_t, t)

    for fl in r.get("flags", []) or []:
      self.flag_counts[fl] += 1
    for ev in r.get("onroadEvents", []) or []:
      if isinstance(ev, dict):
        name = ev.get("name")
        if name:
          self.event_counts[str(name)] += 1
        for key in ("warning", "softDisable", "immediateDisable",
                    "overrideLateral", "overrideLongitudinal"):
          if dv(ev, key, False):
            self.flag_counts[f"event_{key}"] += 1
      elif ev:
        self.event_counts[str(ev)] += 1

    h = r.get("health", {}) or {}
    for s in h.get("not_alive", []) or []:
      self.flag_counts[f"not_alive:{s}"] += 1
    for s in h.get("invalid", []) or []:
      self.flag_counts[f"invalid:{s}"] += 1
    for s in h.get("freq_bad", []) or []:
      self.freq_bad_counts[s] += 1

    # 服务新鲜度：stale 比 freq_bad 更直接反映离线数据链是否可用
    mono = finite(r.get("mono"))
    if mono is not None:
      for svc, ts in (r.get("svc_mono", {}) or {}).items():
        ts_ms = finite(ts)
        age = (mono - (ts_ms if ts_ms is not None else 0.0)) / 1e6
        limit = STALE_LIMITS_MS.get(svc, 1000)
        if age > limit:
          self.stale_services[svc] += 1

    cs = r.get("carState", {}) or {}
    cc = r.get("controlsState", {}) or {}
    ctl = r.get("carControl", {}) or {}
    out = r.get("carOutput", {}) or {}
    ss = r.get("selfdriveState", {}) or {}
    mv = r.get("modelV2", {}) or {}
    pose = r.get("livePose", {}) or {}
    lp = r.get("lateralPlan", {}) or {}
    lg = r.get("longitudinalPlan", {}) or {}

    active = bool(dv(ctl, "enabled", False) or dv(ss, "enabled", False)
                  or dv(cs, "cruiseEnabled", False) or dv(cc, "active", False))
    if active:
      self.active_samples += 1

    # CAN
    if cs.get("canValid") is False:
      self.flag_counts["can_invalid"] += 1
    if cs.get("canTimeout") is True:
      self.flag_counts["can_timeout"] += 1

    # 帧链连续性 / 跨流对齐
    frames = {
      "road": dv(r.get("roadCameraState"), "frameId"),
      "wide": dv(r.get("wideRoadCameraState"), "frameId"),
      "driver": dv(r.get("driverCameraState"), "frameId"),
      "model": mv.get("frameId"),
      "driving_model": dv(r.get("drivingModelData"), "frameId"),
      "camodo": dv(r.get("cameraOdometry"), "frameId"),
      "driver_state": dv(r.get("driverStateV2"), "frameId"),
      "map_render": dv(r.get("mapRenderState"), "frameId"),
    }
    for name, fid in frames.items():
      self.track_frame(name, fid)
    self.align_frames("road", "wide", frames["road"], frames["wide"], 1)
    self.align_frames("road", "model", frames["road"], frames["model"], 2)
    self.align_frames("wide", "camodo", frames["wide"], frames["camodo"], 2)
    self.align_frames("model", "driving_model", frames["model"], frames["driving_model"], 1)
    self.align_frames("model", "camodo", frames["model"], frames["camodo"], 3)

    # livePose 健康与 IMU 姿态
    if pose:
      if not pose.get("inputsOK"):
        self.flag_counts["pose_inputs_invalid"] += 1
      if not pose.get("sensorsOK"):
        self.flag_counts["pose_sensors_invalid"] += 1
      if not pose.get("posenetOK"):
        self.flag_counts["pose_posenet_invalid"] += 1
      oned = vec(pose.get("orientationNED"))
      ang_vel = vec(pose.get("angularVelocityDevice"))
      if oned:
        roll, pitch = abs(oned[0]) * 180 / math.pi, abs(oned[1]) * 180 / math.pi
        if roll > 30 or pitch > 30:
          self.imu_pose_abnormal += 1
          if self.imu_pose_abnormal in (1, 50, 500):
            self.add("critical", "IMU_POSE_ABNORMAL",
                     f"livePose roll={roll:.1f}° pitch={pitch:.1f}°，疑似 IMU 安装方向错误或标定失效",
                     t=t)
        # SensorEventData 为传感器坐标系：locationd 会做 [-v[2], -v[1], -v[0]]
        # 的轴变换，因此水平静止时重力落在原始 v[0] (+X, ~+9.81)，而非 v[2]。
        acc = r.get("accelerometer", {}) or {}
        if acc.get("which") == "acceleration":
          avec = vec(acc.get("v"))
          if avec:
            norm = math.sqrt(sum(x * x for x in avec))
            if not (8.5 <= norm <= 11.0):
              self.acc_norm_bad += 1
            if roll < 15 and pitch < 15 and avec[0] < 5.0:
              self.gravity_bad += 1
      cam_rot = vec(dv(r.get("cameraOdometry"), "rot"))
      if ang_vel and cam_rot:
        na = math.sqrt(sum(x * x for x in ang_vel))
        nb = math.sqrt(sum(x * x for x in cam_rot))
        if na > 0.05 and nb > 0.05:
          cosang = sum(a * b for a, b in zip(ang_vel, cam_rot)) / (na * nb)
          angle = math.degrees(math.acos(max(-1.0, min(1.0, cosang))))
          if angle > 45:
            self.imu_rot_mismatch += 1

    gyro = r.get("gyroscope", {}) or {}
    if gyro.get("which") == "gyroUncalibrated":
      gvec = vec(gyro.get("v"))
      yaw_rate = finite(cs.get("yawRate"))
      if gvec and yaw_rate is not None and abs(yaw_rate) > 0.2 and abs(gvec[2]) > 0.2:
        if abs(abs(gvec[2]) - abs(yaw_rate)) > 0.6:
          self.yaw_mismatch += 1

    # 控制闭环：carControl 指令 vs carOutput 最终输出
    ctl_act = dv(ctl, "actuators", ctl) or {}
    out_act = dv(out, "actuatorsOutput", out) or {}
    for field, tol in ACT_TOL.items():
      a, b = finite(dv(ctl_act, field)), finite(dv(out_act, field))
      if a is not None and b is not None and abs(a - b) > tol:
        self.actuator_mismatch[field] += 1
    if dv(ctl, "enabled", None) is not None and dv(ss, "enabled", None) is not None:
      if bool(ctl["enabled"]) != bool(ss["enabled"]):
        self.control_enable_mismatch += 1

    # 控制目标一致性（仅在启用时统计，避免禁用时零值误判）
    if active:
      ctrl_curv = finite(dv(ctl_act, "curvature"))
      model_curv = finite(cc.get("curvature"))
      desired_curv = finite(cc.get("desiredCurvature"))
      if ctrl_curv is not None and model_curv is not None and abs(ctrl_curv - model_curv) > 0.03:
        self.curvature_mismatch += 1
      if ctrl_curv is not None and desired_curv is not None and abs(ctrl_curv - desired_curv) > 0.03:
        self.curvature_mismatch += 1
      a_target = finite(lg.get("aTarget"))
      accel_cmd = finite(dv(ctl_act, "accel"))
      if a_target is not None and accel_cmd is not None and abs(a_target - accel_cmd) > 3.0:
        self.long_target_mismatch += 1
      speed = finite(cs.get("vEgo"))
      if speed is not None and speed < 0.5 and accel_cmd is not None and accel_cmd > 1.0:
        self.standstill_accel += 1
      if mv.get("laneLineCount") == 0:
        self.lane_missing += 1

    # 时间链年龄
    for key, value in (r.get("ages_ms", {}) or {}).items():
      age = finite(value)
      if age is None:
        continue
      limit = AGE_LIMITS_MS.get(key, 500)
      self.age_max[key] = max(self.age_max.get(key, 0.0), age)
      if age > limit:
        self.age_high[key] += 1
      if age < -5:
        self.age_negative[key] += 1

    # GPS
    gps = r.get("gpsLocationExternal") or r.get("gpsLocation")
    if gps:
      self.gps_samples += 1
      if gps.get("hasFix") is False:
        self.gps_no_fix += 1
      gs, vs = finite(gps.get("speed")), finite(cs.get("vEgo"))
      if gs is not None and vs is not None and abs(gs - vs) > 5.0:
        self.gps_speed_mismatch += 1

    # 导航限速 vs 巡航目标
    speed_limit = None
    cn = r.get("carrotNavi", {}) or {}
    if cn.get("roadLimitValid"):
      kph = finite(cn.get("roadLimitKph"))
      if kph is not None:
        speed_limit = kph / 3.6
    if speed_limit is None:
      speed_limit = finite(dv(r.get("navInstructionCarrot"), "speedLimit"))
    if speed_limit is None:
      speed_limit = finite(dv(r.get("navInstruction"), "speedLimit"))
    cruise = finite(lg.get("cruiseTarget"))
    if speed_limit is not None and cruise is not None:
      self.nav_samples += 1
      if cruise > speed_limit + 3.0:
        self.nav_speed_violation += 1

    # 车辆硬件 / 热 / 电压
    dev = r.get("deviceState", {}) or {}
    if dev.get("thermalStatus") in ("red", "danger"):
      self.high_temp += 1
    maxt = finite(dev.get("maxTempC"))
    if maxt is not None and maxt > 85:
      self.high_temp += 1
    volts = [finite(dv(p, "voltage")) for p in (r.get("pandaStates", []) or [])]
    volts.append(finite(dv(r.get("peripheralState"), "voltage")))
    for v in volts:
      if v is not None and v / 1000.0 < 11.5:
        self.low_voltage += 1

    if mv and num(mv.get("frameDropPerc")) and mv["frameDropPerc"] > 20:
      self.flag_counts["model_frame_drop_high"] += 1

  # ---- 汇总判定 ---------------------------------------------------------
  def finalize(self):
    if self.first_t is not None and self.last_t is not None:
      self.duration = self.last_t - self.first_t
    total = max(self.rows, 1)
    def rate(count):
      return count / total
    def add_threshold(code, sev, count, threshold, msg, denom=None):
      base = denom if denom else total
      if base and count / max(base, 1) > threshold:
        self.add(sev, code, msg.format(rate=count / base, count=count))

    # 服务健康
    add_threshold("IMU_MOUNT_OR_CALIB", "critical", self.imu_pose_abnormal, 0.05,
                  "IMU 姿态异常占比 {rate:.1%}（roll/pitch 长期 >30°），优先检查安装方向与 ImuYawOffset")
    add_threshold("LOCATIOND_INPUTS_INVALID", "critical", self.flag_counts["pose_inputs_invalid"], 0.02,
                  "livePose.inputsOK=false 占比 {rate:.1%}，locationd 观测持续无效")
    add_threshold("IMU_SENSOR_INVALID", "critical", self.flag_counts["pose_sensors_invalid"], 0.02,
                  "livePose.sensorsOK=false 占比 {rate:.1%}，检查 CH347/I2C 数据链路")
    add_threshold("POSENET_INVALID", "warn", self.flag_counts["pose_posenet_invalid"], 0.02,
                  "posenetOK=false 占比 {rate:.1%}，检查 cameraOdometry 与双摄同步")
    add_threshold("CAN_INVALID", "critical", self.flag_counts["can_invalid"], 0.02,
                  "carState.canValid=false 占比 {rate:.1%}，车辆 CAN 链路异常")
    add_threshold("CAN_TIMEOUT", "critical", self.flag_counts["can_timeout"], 0.02,
                  "carState.canTimeout=true 占比 {rate:.1%}，CAN 总线曾掉线")
    for svc, count in self.freq_bad_counts.most_common():
      add_threshold(f"SERVICE_FREQ_BAD:{svc}", "warn", count, 0.05,
                    f"服务 {svc} freq_bad 占比 {{rate:.1%}}")
    for svc, count in self.stale_services.most_common():
      add_threshold(f"SERVICE_STALE:{svc}", "warn", count, 0.05,
                    f"服务 {svc} 消息陈旧占比 {{rate:.1%}}")
    for flag, count in self.flag_counts.items():
      if flag.startswith("not_alive:"):
        add_threshold("SERVICE_NOT_ALIVE", "warn", count, 0.05,
                      f"服务 {flag.split(':', 1)[1]} 不存活占比 {{rate:.1%}}")

    # 帧链
    for name in ("road", "wide", "driver", "model", "driving_model", "camodo", "driver_state"):
      if self.frame_gaps.get(name, 0) > 10:
        self.add("warn", "CAMERA_FRAME_GAP",
                 f"{name} frameId 累计跳号 {self.frame_gaps[name]}，检查相机/推理采样链路")
    for name, count in self.frame_regressions.items():
      if count:
        self.add("warn", "FRAME_ID_REGRESSION", f"{name} frameId 回退 {count} 次，可能存在进程重启或时间戳错乱")
    for pair, count in self.frame_misaligned.items():
      add_threshold("FRAME_STREAM_MISALIGNED", "warn", count, 0.05,
                    f"帧流 {pair} 不一致占比 {{rate:.1%}}")
    add_threshold("DUAL_CAMERA_DESYNC", "warn", self.flag_counts["camera_frame_id_mismatch"], 0.05,
                  "双摄 frameId 不一致占比 {rate:.1%}，检查双摄同步")
    add_threshold("MODEL_FRAME_DROP", "warn", self.flag_counts["model_frame_drop_high"], 0.02,
                  "modelV2.frameDropPerc>20 占比 {rate:.1%}，检查 PC 推理性能")

    # 控制闭环
    for field, count in self.actuator_mismatch.items():
      add_threshold(f"ACTUATOR_MISMATCH:{field}", "warn", count, 0.05,
                    f"carControl.{field} 与 carOutput 不一致占比 {{rate:.1%}}")
    add_threshold("CONTROL_ENABLE_MISMATCH", "warn", self.control_enable_mismatch, 0.05,
                  "carControl.enabled 与 selfdriveState.enabled 不一致占比 {rate:.1%}")
    add_threshold("CURVATURE_MISMATCH", "warn", self.curvature_mismatch, 0.05,
                  "控制曲率与 controlsState 目标不一致占比 {rate:.1%}")
    add_threshold("LONG_TARGET_MISMATCH", "warn", self.long_target_mismatch, 0.10,
                  "纵向 aTarget 与执行加速度长期偏差>3m/s² 占比 {rate:.1%}")
    if self.standstill_accel:
      add_threshold("ACCEL_AT_STANDSTILL", "warn", self.standstill_accel, 0.01,
                    "停车状态仍请求 >1m/s² 加速占比 {rate:.1%}")
    if self.lane_missing:
      add_threshold("MODEL_LANE_MISSING", "warn", self.lane_missing, 0.20,
                    "启用状态下车道线缺失占比 {rate:.1%}")

    # 时间链
    for key, count in self.age_high.items():
      add_threshold(f"DATA_AGE_HIGH:{key}", "warn", count, 0.05,
                    f"{key} 时间戳年龄超 {AGE_LIMITS_MS.get(key, 500)}ms 占比 {{rate:.1%}}")
    for key, count in self.age_negative.items():
      if count:
        self.add("warn", "TIMESTAMP_IN_FUTURE", f"{key} 出现 {count} 次未来时间戳（age<-5ms）")

    # IMU / 姿态 / 传感器
    add_threshold("ACCEL_NORM_ABNORMAL", "critical", self.acc_norm_bad, 0.05,
                  "加速度计模长不在 8.5~11m/s² 占比 {rate:.1%}，检查 IMU 量程/单位")
    add_threshold("GRAVITY_DIRECTION_WRONG", "critical", self.gravity_bad, 0.05,
                  "车辆水平时重力未落在设备 z 轴占比 {rate:.1%}，疑似 IMU 安装倒置")
    add_threshold("IMU_ROTATION_MISMATCH", "warn", self.imu_rot_mismatch, 0.05,
                  "livePose.angularVelocityDevice 与 cameraOdometry.rot 夹角>45° 占比 {rate:.1%}")
    add_threshold("YAW_RATE_MISMATCH", "warn", self.yaw_mismatch, 0.10,
                  "carState.yawRate 与 gyroscope.z 幅值偏差>0.6rad/s 占比 {rate:.1%}")

    # GPS / 导航 / 硬件
    add_threshold("GPS_NO_FIX", "warn", self.gps_no_fix, 0.20,
                  "GPS hasFix=false 占比 {rate:.1%}", denom=self.gps_samples)
    add_threshold("GPS_SPEED_MISMATCH", "warn", self.gps_speed_mismatch, 0.10,
                  "GPS 速度与 carState.vEgo 偏差>5m/s 占比 {rate:.1%}", denom=self.gps_samples)
    add_threshold("NAV_SPEED_LIMIT_EXCEEDED", "warn", self.nav_speed_violation, 0.10,
                  "cruiseTarget 超导航限速>3m/s 占比 {rate:.1%}", denom=self.nav_samples)
    add_threshold("DEVICE_THERMAL", "critical", self.high_temp, 0.05,
                  "设备 thermalStatus=red/danger 或 maxTemp>85℃ 占比 {rate:.1%}")
    add_threshold("PANDA_LOW_VOLTAGE", "warn", self.low_voltage, 0.05,
                  "Panda/外设电压 <11.5V 占比 {rate:.1%}")

    for ev, count in self.event_counts.most_common(10):
      self.add("info", "EVENT", f"事件 {ev}: {count} 次", event=ev, count=count)

  # ---- 输出 -------------------------------------------------------------
  def report(self) -> str:
    lines = []
    lines.append("=" * 64)
    lines.append("行驶日志离线分析报告")
    lines.append("=" * 64)
    lines.append(f"文件数: {len(self.files)}")
    lines.append(f"采样行数: {self.rows}")
    if self.duration:
      lines.append(f"时长: {self.duration:.1f}s")
    lines.append(f"启用采样: {self.active_samples}")
    lines.append("")
    if not self.findings:
      lines.append("未发现异常。")
    else:
      for sev in SEVERITY_ORDER:
        items = [f for f in self.findings if f["severity"] == sev]
        if not items:
          continue
        lines.append(f"--- {sev.upper()} ({len(items)}) ---")
        for it in items:
          t = it.get("t")
          prefix = f"[{t:.1f}s] " if num(t) else ""
          lines.append(f"  {prefix}{it['code']}: {it['message']}")
        lines.append("")
    lines.append("--- 关键指标 ---")
    if self.age_max:
      for key, value in sorted(self.age_max.items(), key=lambda kv: -kv[1]):
        lines.append(f"  age_max {key}: {value:.1f}ms (超限 {self.age_high.get(key, 0)} 行)")
    for name in ("road", "wide", "driver", "model", "camodo"):
      if self.frame_gaps.get(name) or self.frame_regressions.get(name):
        lines.append(f"  frame {name}: gap={self.frame_gaps.get(name, 0)} regress={self.frame_regressions.get(name, 0)}")
    if self.actuator_mismatch:
      lines.append("  actuator_mismatch: " + ", ".join(f"{k}={v}" for k, v in self.actuator_mismatch.most_common()))
    lines.append("")
    lines.append("--- flags 统计 ---")
    for flag, count in self.flag_counts.most_common():
      lines.append(f"  {flag}: {count}")
    return "\n".join(lines)

  def metrics(self) -> dict:
    return {
      "age_max_ms": dict(self.age_max),
      "age_high": dict(self.age_high),
      "age_negative": dict(self.age_negative),
      "stale_services": dict(self.stale_services),
      "frame_gaps": dict(self.frame_gaps),
      "frame_regressions": dict(self.frame_regressions),
      "frame_misaligned": dict(self.frame_misaligned),
      "actuator_mismatch": dict(self.actuator_mismatch),
      "control_enable_mismatch": self.control_enable_mismatch,
      "curvature_mismatch": self.curvature_mismatch,
      "long_target_mismatch": self.long_target_mismatch,
      "imu_pose_abnormal": self.imu_pose_abnormal,
      "acc_norm_bad": self.acc_norm_bad,
      "gravity_bad": self.gravity_bad,
      "imu_rot_mismatch": self.imu_rot_mismatch,
      "yaw_mismatch": self.yaw_mismatch,
      "gps_samples": self.gps_samples,
      "gps_no_fix": self.gps_no_fix,
      "gps_speed_mismatch": self.gps_speed_mismatch,
      "nav_samples": self.nav_samples,
      "nav_speed_violation": self.nav_speed_violation,
      "high_temp": self.high_temp,
      "low_voltage": self.low_voltage,
      "lane_missing": self.lane_missing,
      "active_samples": self.active_samples,
      "freq_bad_counts": dict(self.freq_bad_counts),
    }


def main():
  arg = sys.argv[1] if len(sys.argv) > 1 else None
  files = collect_files(arg)
  if not files:
    print(f"未找到日志文件。目录: {default_dir()}")
    sys.exit(1)

  a = Analyzer()
  for path, row in load_rows(files):
    a.analyze_row(path, row)
  a.finalize()

  report = a.report()
  print(report)

  # 同时写 JSON 报告到目录，便于程序化消费
  out_dir = files[0].parent
  report_path = out_dir / "analysis_report.json"
  payload = {
    "generated_at": datetime.now().isoformat(timespec="seconds"),
    "files": sorted(a.files),
    "rows": a.rows,
    "duration_s": a.duration,
    "findings": a.findings,
    "flag_counts": dict(a.flag_counts),
    "event_counts": dict(a.event_counts),
    "metrics": a.metrics(),
  }
  with open(report_path, "w", encoding="utf-8") as f:
    json.dump(payload, f, ensure_ascii=False, indent=2)
  print(f"\nJSON 报告: {report_path}")


if __name__ == "__main__":
  main()
