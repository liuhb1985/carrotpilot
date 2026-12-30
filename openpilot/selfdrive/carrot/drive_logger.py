#!/usr/bin/env python3
"""行驶关键参数记录器（PC/车机通用）。

订阅关键 cereal 服务，按固定频率采样为结构化 JSONL，写入独立日志目录，
便于离车离线后用 scripts/analyze_drive_logs.py 做智能异常判断。

设计要点：
  - 只记录标量/小数组字段，不记录原始摄像头帧或大模型张量，体积可控。
  - 环形缓冲：单一文件固定保留最新 MAX_ROWS 条，超出后自动覆盖最旧记录，
    文件体积恒定，不会无限增长；原子写（临时文件 + rename）保证离线读取
    永远拿到完整文件。默认开启，无需额外参数。
  - 每行自带时间（logMonoTime 与相对秒）、各服务的 valid/alive/freq_ok 摘要，
    以及在线检测到的即时异常标记（flags），离线脚本可直接汇总。
  - 所有 capnp 字段都通过安全 getter 读取：当前 schema 不存在的字段降级为
    null/默认值，不会让整条采样失败。
  - 由 openpilot/system/manager/process_config.py 作为独立 Python 进程管理。
"""

import json
import os
from collections import deque
from pathlib import Path

from openpilot.cereal import messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.realtime import config_realtime_process, Ratekeeper
from openpilot.common.swaglog import cloudlog

SAMPLE_HZ = 10.0
LOG_SUBDIR = "logs/drive_logs"
MAX_ROWS = 1000          # 环形缓冲保留的最新记录条数
LOG_FILENAME = "drive_latest.jsonl"

# 订阅的全部行驶相关服务（控制闭环 + 感知 + 定位 + IMU + 规划 + 车辆 + 事件 + 导航）
SERVICES = [
  # 车辆与控制闭环
  "carState", "carControl", "carOutput", "controlsState", "selfdriveState", "sendcan",
  # 感知与模型
  "modelV2", "drivingModelData", "cameraOdometry", "driverStateV2", "driverMonitoringState",
  # 定位/标定/参数
  "livePose", "liveCalibration", "liveParameters", "liveDelay", "liveTorqueParameters",
  # 规划
  "lateralPlan", "longitudinalPlan", "driverAssistance", "lateralManeuverPlan",
  # 摄像头
  "roadCameraState", "wideRoadCameraState", "driverCameraState",
  # 雷达/目标
  "radarState", "liveTracks",
  # 车辆硬件
  "pandaStates", "deviceState", "managerState", "peripheralState", "carParams",
  # 事件与日志
  "onroadEvents", "logMessage", "errorLogMessage", "procLog",
  # 传感器
  "accelerometer", "gyroscope", "magnetometer", "lightSensor", "temperatureSensor",
  "gpsLocationExternal", "gpsLocation", "gpsNMEA", "gnssMeasurements", "clocks",
  # Carrot / 导航
  "carrotMan", "carrotNavi", "navInstructionCarrot", "navInstruction", "navRoute",
  "mapRenderState", "blindSpot", "uiDebug", "alertDebug", "testJoystick",
]


def log_dir() -> Path:
  override = os.getenv("DRIVE_LOG_DIR")
  if override:
    p = Path(override)
  else:
    p = Path(BASEDIR) / LOG_SUBDIR
  p.mkdir(parents=True, exist_ok=True)
  return p


# ---------------------------------------------------------------------------
# 安全访问：capnp 不同版本缺字段时返回默认值，绝不让单行采样整体失败
# ---------------------------------------------------------------------------
def gv(obj, name, default=None):
  if obj is None:
    return default
  if isinstance(obj, dict):
    try:
      return obj.get(name, default)
    except Exception:
      return default
  try:
    return getattr(obj, name)
  except Exception:
    return default


def gi(v, default=0):
  if v is None:
    return default
  try:
    return int(v)
  except (TypeError, ValueError, OverflowError):
    return default


def gb(v, default=False):
  if v is None:
    return default
  try:
    return bool(v)
  except Exception:
    return default


def gs(v, default=""):
  if v is None:
    return default
  try:
    return str(v)
  except Exception:
    return default


def f(v, default=None):
  if v is None:
    return default
  try:
    x = float(v)
    if x != x or x in (float("inf"), float("-inf")):
      return default
    return round(x, 6)
  except (TypeError, ValueError, OverflowError):
    return default


def lst(v, limit=None):
  if v is None:
    return []
  try:
    out = list(v)
  except Exception:
    return []
  return out[:limit] if limit else out


def nums(v, limit=None):
  return [f(x) for x in lst(v, limit)]


def vec3(v):
  """兼容 List(Float32)（可索引）和 XYZMeasurement（.x/.y/.z）。"""
  if v is None:
    return None
  try:
    return [f(v[0]), f(v[1]), f(v[2])]
  except Exception:
    pass
  try:
    return [f(gv(v, "x")), f(gv(v, "y")), f(gv(v, "z"))]
  except Exception:
    return None


def which(obj):
  try:
    return gs(obj.which())
  except Exception:
    return ""


def seen(sm, service):
  try:
    return bool((getattr(sm, "seen", None) or {}).get(service))
  except Exception:
    return False


def msg(sm, service):
  try:
    return sm[service]
  except Exception:
    return None


def act_summary(a):
  if a is None:
    return None
  return {
    "torque": f(gv(a, "torque")),
    "steeringAngleDeg": f(gv(a, "steeringAngleDeg")),
    "curvature": f(gv(a, "curvature")),
    "accel": f(gv(a, "accel")),
    "longControlState": gs(gv(a, "longControlState")),
    "gas": f(gv(a, "gas")),
    "brake": f(gv(a, "brake")),
    "torqueOutputCan": f(gv(a, "torqueOutputCan")),
    "speed": f(gv(a, "speed")),
    "jerk": f(gv(a, "jerk")),
    "aTarget": f(gv(a, "aTarget")),
  }


def lead_summary(ld):
  if ld is None:
    return None
  return {
    "dRel": f(gv(ld, "dRel")), "yRel": f(gv(ld, "yRel")), "vRel": f(gv(ld, "vRel")),
    "aRel": f(gv(ld, "aRel")), "vLead": f(gv(ld, "vLead")), "dPath": f(gv(ld, "dPath")),
    "aLeadK": f(gv(ld, "aLeadK")), "aLeadTau": f(gv(ld, "aLeadTau")),
    "modelProb": f(gv(ld, "modelProb")), "score": f(gv(ld, "score")),
    "status": gb(gv(ld, "status", None)), "radar": gb(gv(ld, "radar", None)),
    "radarTrackId": gi(gv(ld, "radarTrackId", 0), -1),
    "fcw": gb(gv(ld, "fcw", None)),
    "cutOutTime": f(gv(ld, "cutOutTime")), "cutOutConfidence": f(gv(ld, "cutOutConfidence")),
  }


def track_summary(t):
  if t is None:
    return None
  return {
    "trackId": gi(gv(t, "trackId", 0), -1),
    "radarTrackId": gi(gv(t, "radarTrackId", 0), -1),
    "dRel": f(gv(t, "dRel")), "yRel": f(gv(t, "yRel")), "vRel": f(gv(t, "vRel")),
    "aRel": f(gv(t, "aRel")), "vLead": f(gv(t, "vLead")),
    "status": gb(gv(t, "status", None)), "observed": gb(gv(t, "observed", None)),
  }


def event_summary(e):
  if e is None:
    return None
  return {
    "name": gs(gv(e, "name")),
    "enable": gb(gv(e, "enable", None)),
    "warning": gb(gv(e, "warning", None)),
    "userDisable": gb(gv(e, "userDisable", None)),
    "softDisable": gb(gv(e, "softDisable", None)),
    "immediateDisable": gb(gv(e, "immediateDisable", None)),
    "overrideLateral": gb(gv(e, "overrideLateral", None)),
    "overrideLongitudinal": gb(gv(e, "overrideLongitudinal", None)),
  }


def sensor_summary(s):
  if s is None:
    return None
  w = which(s)
  out = {"which": w, "timestamp": gi(gv(s, "timestamp", 0)), "source": gs(gv(s, "source"))}
  if w and w != "which":
    payload = gv(s, w)
    if w in ("acceleration", "magnetic", "gyro", "gyroUncalibrated",
             "magneticUncalibrated", "orientation", "pressure"):
      out["v"] = vec3(gv(payload, "v")) if payload is not None else None
    elif w in ("light", "temperature", "proximity"):
      out["value"] = f(payload)
  return out


def nav_summary(n):
  if n is None:
    return None
  return {
    "maneuverPrimaryText": gs(gv(n, "maneuverPrimaryText")),
    "maneuverSecondaryText": gs(gv(n, "maneuverSecondaryText")),
    "maneuverDistance": f(gv(n, "maneuverDistance")),
    "maneuverType": gs(gv(n, "maneuverType")),
    "maneuverModifier": gs(gv(n, "maneuverModifier")),
    "distanceRemaining": f(gv(n, "distanceRemaining")),
    "timeRemaining": f(gv(n, "timeRemaining")),
    "timeRemainingTypical": f(gv(n, "timeRemainingTypical")),
    "speedLimit": f(gv(n, "speedLimit")),
    "speedLimitSign": gs(gv(n, "speedLimitSign")),
    "lanes": len(lst(gv(n, "lanes", []))),
    "allManeuvers": len(lst(gv(n, "allManeuvers", []))),
    "showFull": gb(gv(n, "showFull", None)),
  }


def state_summary(sm) -> dict:
  """订阅服务的健康摘要：哪些 invalid / not alive / freq 异常。"""
  seen_map = getattr(sm, "seen", None) or {}
  valid = getattr(sm, "valid", None) or {}
  alive = getattr(sm, "alive", None) or {}
  freq_ok = getattr(sm, "freq_ok", None) or {}
  active = [s for s in SERVICES if seen_map.get(s)]
  return {
    "invalid": [s for s in active if not valid.get(s, False)],
    "not_alive": [s for s in active if not alive.get(s, False)],
    "freq_bad": [s for s in active if not freq_ok.get(s, False)],
  }


def add_age(ages, row_mono, key, value):
  ts = gi(value, 0)
  if row_mono and ts > 0:
    ages[key] = round((row_mono - ts) / 1e6, 3)


def sample(sm, t0_ns: int) -> dict:
  mono_map = {}
  try:
    for s, v in (getattr(sm, "logMonoTime", None) or {}).items():
      if s in SERVICES and v:
        mono_map[s] = int(v)
  except Exception:
    pass
  latest = max(mono_map.values()) if mono_map else 0

  row = {
    "t": round((latest - t0_ns) / 1e9, 6) if (t0_ns and latest) else 0.0,
    "mono": int(latest),
    "svc_mono": mono_map,
  }
  valid = getattr(sm, "valid", None) or {}

  if seen(sm, "carState"):
    cs = msg(sm, "carState")
    cruise = gv(cs, "cruiseState")
    wheel = gv(cs, "wheelSpeeds")
    row["carState"] = {
      "vEgo": f(gv(cs, "vEgo")), "vEgoRaw": f(gv(cs, "vEgoRaw")),
      "vEgoCluster": f(gv(cs, "vEgoCluster")),
      "aEgo": f(gv(cs, "aEgo")), "yawRate": f(gv(cs, "yawRate")),
      "vCruise": f(gv(cs, "vCruise")), "vCruiseCluster": f(gv(cs, "vCruiseCluster")),
      "engineRpm": f(gv(cs, "engineRpm")),
      "steeringAngleDeg": f(gv(cs, "steeringAngleDeg")),
      "steeringAngleOffsetDeg": f(gv(cs, "steeringAngleOffsetDeg")),
      "steeringRateDeg": f(gv(cs, "steeringRateDeg")),
      "steeringTorque": f(gv(cs, "steeringTorque")),
      "steeringTorqueEps": f(gv(cs, "steeringTorqueEps")),
      "steeringPressed": gb(gv(cs, "steeringPressed", None)),
      "steerFaultTemporary": gb(gv(cs, "steerFaultTemporary", None)),
      "steerFaultPermanent": gb(gv(cs, "steerFaultPermanent", None)),
      "gear": gs(gv(cs, "gearShifter")),
      "cruiseEnabled": gb(gv(cruise, "enabled", None)),
      "cruiseAvailable": gb(gv(cruise, "available", None)),
      "cruiseSpeed": f(gv(cruise, "speed")),
      "canValid": gb(gv(cs, "canValid", None)),
      "canTimeout": gb(gv(cs, "canTimeout", None)),
      "canErrorCounter": gi(gv(cs, "canErrorCounter", 0)),
      "standstill": gb(gv(cs, "standstill", None)),
      "gas": f(gv(cs, "gas")), "brake": f(gv(cs, "brake")),
      "gasPressed": gb(gv(cs, "gasPressed", None)),
      "brakePressed": gb(gv(cs, "brakePressed", None)),
      "regenBraking": gb(gv(cs, "regenBraking", None)),
      "parkingBrake": gb(gv(cs, "parkingBrake", None)),
      "brakeHoldActive": gb(gv(cs, "brakeHoldActive", None)),
      "espDisabled": gb(gv(cs, "espDisabled", None)),
      "accFaulted": gb(gv(cs, "accFaulted", None)),
      "wheelSpeeds": {
        "fl": f(gv(wheel, "fl")), "fr": f(gv(wheel, "fr")),
        "rl": f(gv(wheel, "rl")), "rr": f(gv(wheel, "rr")),
      } if wheel is not None else None,
    }

  if seen(sm, "controlsState"):
    cc = msg(sm, "controlsState")
    lcs_name = ""
    try:
      lcs_name = gs(cc.which_lateralControlState())
    except Exception:
      pass
    lcs = gv(cc, lcs_name) if lcs_name else None
    row["controlsState"] = {
      "enabled": gv(cc, "enabled", None),  # 当前 schema 无此字段时保留 null
      "active": gv(cc, "active", None),
      "latActive": gv(cc, "latActive", None),
      "longActive": gv(cc, "longActive", None),
      "curvature": f(gv(cc, "curvature")),
      "desiredCurvature": f(gv(cc, "desiredCurvature")),
      "upAccelCmd": f(gv(cc, "upAccelCmd")),
      "uiAccelCmd": f(gv(cc, "uiAccelCmd")),
      "ufAccelCmd": f(gv(cc, "ufAccelCmd")),
      "longControlState": gs(gv(cc, "longControlState")),
      "activeLaneLine": gb(gv(cc, "activeLaneLine", None)),
      "forceDecel": gb(gv(cc, "forceDecel", None)),
      "lateralPlanMonoTime": gi(gv(cc, "lateralPlanMonoTime", 0)),
      "longitudinalPlanMonoTime": gi(gv(cc, "longitudinalPlanMonoTime", 0)),
      "latControlState": lcs_name,
    }
    if lcs is not None:
      row["controlsState"]["latCtl"] = {
        "active": gb(gv(lcs, "active", None)),
        "steeringAngleDeg": f(gv(lcs, "steeringAngleDeg")),
        "steeringRateDeg": f(gv(lcs, "steeringRateDeg")),
        "steeringAngleDesiredDeg": f(gv(lcs, "steeringAngleDesiredDeg")),
        "angleError": f(gv(lcs, "angleError")),
        "error": f(gv(lcs, "error")), "errorRate": f(gv(lcs, "errorRate")),
        "p": f(gv(lcs, "p")), "i": f(gv(lcs, "i")), "d": f(gv(lcs, "d")),
        "f": f(gv(lcs, "f")), "output": f(gv(lcs, "output")),
        "saturated": gb(gv(lcs, "saturated", None)),
        "actualLateralAccel": f(gv(lcs, "actualLateralAccel")),
        "desiredLateralAccel": f(gv(lcs, "desiredLateralAccel")),
        "desiredLateralJerk": f(gv(lcs, "desiredLateralJerk")),
        "version": gi(gv(lcs, "version", 0)),
      }

  if seen(sm, "selfdriveState"):
    ss = msg(sm, "selfdriveState")
    row["selfdriveState"] = {
      "state": gs(gv(ss, "state")), "enabled": gb(gv(ss, "enabled", None)),
      "active": gb(gv(ss, "active", None)), "engageable": gb(gv(ss, "engageable", None)),
      "alertText1": gs(gv(ss, "alertText1")), "alertText2": gs(gv(ss, "alertText2")),
      "alertStatus": gs(gv(ss, "alertStatus")), "alertSize": gs(gv(ss, "alertSize")),
      "alertType": gs(gv(ss, "alertType")), "alertSound": gs(gv(ss, "alertSound")),
      "alertHudVisual": gs(gv(ss, "alertHudVisual")),
      "experimentalMode": gb(gv(ss, "experimentalMode", None)),
      "personality": gs(gv(ss, "personality")),
      "distanceTraveled": f(gv(ss, "distanceTraveled")),
    }

  if seen(sm, "carControl"):
    ctl = msg(sm, "carControl")
    cruise = gv(ctl, "cruiseControl")
    hud = gv(ctl, "hudControl")
    row["carControl"] = {
      "enabled": gb(gv(ctl, "enabled", None)),
      "latActive": gb(gv(ctl, "latActive", None)), "longActive": gb(gv(ctl, "longActive", None)),
      "actuators": act_summary(gv(ctl, "actuators")),
      "leftBlinker": gb(gv(ctl, "leftBlinker", None)),
      "rightBlinker": gb(gv(ctl, "rightBlinker", None)),
      "orientationNED": vec3(gv(ctl, "orientationNED")),
      "angularVelocity": vec3(gv(ctl, "angularVelocity")),
      "currentCurvature": f(gv(ctl, "currentCurvature")),
      "cruiseCancel": gb(gv(cruise, "cancel", None)),
      "cruiseResume": gb(gv(cruise, "resume", None)),
      "cruiseOverride": gb(gv(cruise, "override", None)),
      "hudSetSpeed": f(gv(hud, "setSpeed")),
      "hudLeadDistance": f(gv(hud, "leadDistance")),
      "hudActiveCarrot": gi(gv(hud, "activeCarrot", 0)),
    }

  if seen(sm, "carOutput"):
    ao = msg(sm, "carOutput")
    row["carOutput"] = {"actuatorsOutput": act_summary(gv(ao, "actuatorsOutput"))}

  if seen(sm, "modelV2"):
    m = msg(sm, "modelV2")
    meta = gv(m, "meta")
    pos = gv(m, "position")
    row["modelV2"] = {
      "frameId": gi(gv(m, "frameId", 0)),
      "frameIdExtra": gi(gv(m, "frameIdExtra", 0)),
      "frameAge": gi(gv(m, "frameAge", 0)),
      "frameDropPerc": f(gv(m, "frameDropPerc")),
      "timestampEof": gi(gv(m, "timestampEof", 0)),
      "modelExecutionTime": f(gv(m, "modelExecutionTime")),
      "confidence": gs(gv(m, "confidence")),
      "desiredCurvature": f(gv(gv(m, "action"), "desiredCurvature")),
      "engagedProb": f(gv(meta, "engagedProb")),
      "hardBrakePredicted": gb(gv(meta, "hardBrakePredicted", None)),
      "laneChangeState": gs(gv(meta, "laneChangeState")),
      "laneWidthLeft": f(gv(meta, "laneWidthLeft")),
      "laneWidthRight": f(gv(meta, "laneWidthRight")),
      "distanceToRoadEdgeLeft": f(gv(meta, "distanceToRoadEdgeLeft")),
      "distanceToRoadEdgeRight": f(gv(meta, "distanceToRoadEdgeRight")),
      "laneLineCount": len(lst(gv(m, "laneLines", []))),
      "roadEdgeCount": len(lst(gv(m, "roadEdges", []))),
      "leadCount": len(lst(gv(m, "leadsV3", []))),
      "positionX": nums(gv(pos, "x"), 5) if pos is not None else None,
      "positionY": nums(gv(pos, "y"), 5) if pos is not None else None,
    }

  if seen(sm, "drivingModelData"):
    dm = msg(sm, "drivingModelData")
    lane = gv(dm, "laneLineMeta")
    path = gv(dm, "path")
    row["drivingModelData"] = {
      "frameId": gi(gv(dm, "frameId", 0)),
      "frameIdExtra": gi(gv(dm, "frameIdExtra", 0)),
      "frameDropPerc": f(gv(dm, "frameDropPerc")),
      "modelExecutionTime": f(gv(dm, "modelExecutionTime")),
      "desiredCurvature": f(gv(gv(dm, "action"), "desiredCurvature")),
      "laneLeftY": f(gv(lane, "leftY")), "laneRightY": f(gv(lane, "rightY")),
      "laneLeftProb": f(gv(lane, "leftProb")), "laneRightProb": f(gv(lane, "rightProb")),
      "laneChangeState": gs(gv(gv(dm, "meta"), "laneChangeState")),
      "pathX": nums(gv(path, "xCoefficients"), 5) if path is not None else None,
      "laneLines": len(lst(gv(dm, "laneLines", []))),
    }

  if seen(sm, "cameraOdometry"):
    c = msg(sm, "cameraOdometry")
    row["cameraOdometry"] = {
      "frameId": gi(gv(c, "frameId", 0)), "timestampEof": gi(gv(c, "timestampEof", 0)),
      "rot": vec3(gv(c, "rot")), "trans": vec3(gv(c, "trans")),
      "rotStd": vec3(gv(c, "rotStd")), "transStd": vec3(gv(c, "transStd")),
      "wideFromDeviceEuler": vec3(gv(c, "wideFromDeviceEuler")),
      "roadTransformTrans": vec3(gv(c, "roadTransformTrans")),
    }

  if seen(sm, "livePose"):
    p = msg(sm, "livePose")
    acc = gv(p, "accelerationDevice")
    row["livePose"] = {
      "valid": gb(valid.get("livePose", False)),
      "inputsOK": gb(gv(p, "inputsOK", None)),
      "sensorsOK": gb(gv(p, "sensorsOK", None)),
      "posenetOK": gb(gv(p, "posenetOK", None)),
      "timestamp": gi(gv(p, "timestamp", 0)),
      "orientationNED": vec3(gv(p, "orientationNED")),
      "orientationStd": [f(gv(gv(p, "orientationNED"), k)) for k in ("xStd", "yStd", "zStd")],
      "velocityDevice": vec3(gv(p, "velocityDevice")),
      "accelerationDevice": vec3(acc),
      "angularVelocityDevice": vec3(gv(p, "angularVelocityDevice")),
      "debugFilterValid": gb(gv(gv(p, "debugFilterState"), "valid", None)),
    }

  if seen(sm, "liveCalibration"):
    lc = msg(sm, "liveCalibration")
    row["liveCalibration"] = {
      "status": gs(gv(lc, "calStatus")),
      "calCycle": gi(gv(lc, "calCycle", 0)), "calPerc": gi(gv(lc, "calPerc", 0)),
      "validBlocks": gi(gv(lc, "validBlocks", 0)),
      "rpyCalib": nums(gv(lc, "rpyCalib"), 3),
      "rpyCalibSpread": nums(gv(lc, "rpyCalibSpread"), 3),
      "wideFromDeviceEuler": nums(gv(lc, "wideFromDeviceEuler"), 3),
      "height": nums(gv(lc, "height"), 3),
    }

  if seen(sm, "liveParameters"):
    lp = msg(sm, "liveParameters")
    row["liveParameters"] = {
      "valid": gb(gv(lp, "valid", None)), "sensorValid": gb(gv(lp, "sensorValid", None)),
      "posenetValid": gb(gv(lp, "posenetValid", None)),
      "gyroBias": f(gv(lp, "gyroBias")),
      "stiffnessFactor": f(gv(lp, "stiffnessFactor")),
      "steerRatio": f(gv(lp, "steerRatio")),
      "angleOffsetDeg": f(gv(lp, "angleOffsetDeg")),
      "angleOffsetAverageDeg": f(gv(lp, "angleOffsetAverageDeg")),
      "angleOffsetFastStd": f(gv(lp, "angleOffsetFastStd")),
      "angleOffsetAverageStd": f(gv(lp, "angleOffsetAverageStd")),
      "stiffnessFactorStd": f(gv(lp, "stiffnessFactorStd")),
      "steerRatioStd": f(gv(lp, "steerRatioStd")),
      "posenetSpeed": f(gv(lp, "posenetSpeed")),
      "roll": f(gv(lp, "roll")),
      "angleOffsetValid": gb(gv(lp, "angleOffsetValid", None)),
      "steerRatioValid": gb(gv(lp, "steerRatioValid", None)),
      "stiffnessFactorValid": gb(gv(lp, "stiffnessFactorValid", None)),
    }

  if seen(sm, "liveDelay"):
    ld = msg(sm, "liveDelay")
    row["liveDelay"] = {
      "status": gs(gv(ld, "status")), "validBlocks": gi(gv(ld, "validBlocks", 0)),
      "lateralDelay": f(gv(ld, "lateralDelay")),
      "lateralDelayEstimate": f(gv(ld, "lateralDelayEstimate")),
      "lateralDelayEstimateStd": f(gv(ld, "lateralDelayEstimateStd")),
      "calPerc": gi(gv(ld, "calPerc", 0)),
    }

  if seen(sm, "liveTorqueParameters"):
    lt = msg(sm, "liveTorqueParameters")
    row["liveTorqueParameters"] = {
      "liveValid": gb(gv(lt, "liveValid", None)),
      "latAccelFactorRaw": f(gv(lt, "latAccelFactorRaw")),
      "latAccelOffsetRaw": f(gv(lt, "latAccelOffsetRaw")),
      "frictionCoefficientRaw": f(gv(lt, "frictionCoefficientRaw")),
      "latAccelFactorFiltered": f(gv(lt, "latAccelFactorFiltered")),
      "latAccelOffsetFiltered": f(gv(lt, "latAccelOffsetFiltered")),
      "frictionCoefficientFiltered": f(gv(lt, "frictionCoefficientFiltered")),
      "totalBucketPoints": f(gv(lt, "totalBucketPoints")),
      "decay": f(gv(lt, "decay")), "maxResets": f(gv(lt, "maxResets")),
      "version": gi(gv(lt, "version", 0)), "useParams": gb(gv(lt, "useParams", None)),
      "calPerc": gi(gv(lt, "calPerc", 0)),
    }

  if seen(sm, "lateralPlan"):
    lp = msg(sm, "lateralPlan")
    solver = gv(lp, "solverState")
    row["lateralPlan"] = {
      "laneWidth": f(gv(lp, "laneWidth")),
      "mpcSolutionValid": gb(gv(lp, "mpcSolutionValid", None)),
      "useLaneLines": gb(gv(lp, "useLaneLines", None)),
      "desire": gs(gv(lp, "desire")), "laneChangeState": gs(gv(lp, "laneChangeState")),
      "laneChangeDirection": gs(gv(lp, "laneChangeDirection")),
      "modelMonoTime": gi(gv(lp, "modelMonoTime", 0)),
      "solverExecutionTime": f(gv(lp, "solverExecutionTime")),
      "solverCost": f(gv(lp, "solverCost")),
      "solverState": {
        "xRows": len(lst(gv(solver, "x", []))),
        "u": nums(gv(solver, "u"), 8),
      } if solver is not None else None,
      "latDebugText": gs(gv(lp, "latDebugText"))[:200],
      "dPathPoints": nums(gv(lp, "dPathPoints"), 8),
      "curvatures": nums(gv(lp, "curvatures"), 8),
      "curvatureRates": nums(gv(lp, "curvatureRates"), 8),
      "psis": nums(gv(lp, "psis"), 8),
      "distances": nums(gv(lp, "distances"), 8),
    }

  if seen(sm, "longitudinalPlan"):
    lg = msg(sm, "longitudinalPlan")
    row["longitudinalPlan"] = {
      "hasLead": gb(gv(lg, "hasLead", None)), "fcw": gb(gv(lg, "fcw", None)),
      "aTarget": f(gv(lg, "aTarget")), "vTargetNow": f(gv(lg, "vTargetNow", None)),
      "jTargetNow": f(gv(lg, "jTargetNow")), "cruiseTarget": f(gv(lg, "cruiseTarget")),
      "tFollow": f(gv(lg, "tFollow")), "desiredDistance": f(gv(lg, "desiredDistance")),
      "shouldStop": gb(gv(lg, "shouldStop", None)),
      "allowThrottle": gb(gv(lg, "allowThrottle", None)),
      "allowBrake": gb(gv(lg, "allowBrake", None)),
      "source": gs(gv(lg, "longitudinalPlanSource")),
      "processingDelay": f(gv(lg, "processingDelay")),
      "modelMonoTime": gi(gv(lg, "modelMonoTime", 0)),
      "xState": gi(gv(lg, "xState", 0)), "trafficState": gi(gv(lg, "trafficState", 0)),
      "myDrivingMode": gi(gv(lg, "myDrivingMode", 0)),
      "accels": nums(gv(lg, "accels"), 8), "speeds": nums(gv(lg, "speeds"), 8),
      "jerks": nums(gv(lg, "jerks"), 8),
      "plannerExecutionTime": f(gv(lg, "plannerExecutionTime")),
      "liveTracksMonoTime": gi(gv(lg, "liveTracksMonoTime", 0)),
      "fastLeadTrackId": gi(gv(lg, "fastLeadTrackId", 0), -1),
      "fastLeadMask": gi(gv(lg, "fastLeadMask", 0)),
      "planningTrigger": gs(gv(lg, "planningTrigger")),
      "fastRadarExecutionTime": f(gv(lg, "fastRadarExecutionTime")),
      "fastLeadReason": gs(gv(lg, "fastLeadReason")),
      "aTargetBase": f(gv(lg, "aTargetBase")),
      "leadPreviewSeconds": f(gv(lg, "leadPreviewSeconds")),
      "leadPreviewAccel": f(gv(lg, "leadPreviewAccel")),
      "aChangeCost": f(gv(lg, "aChangeCost")),
      "trafficStopModelLeadOffset": f(gv(lg, "trafficStopModelLeadOffset")),
      "cruiseCoastingTarget": f(gv(lg, "cruiseCoastingTarget")),
      "cruiseCoastingPercent": gi(gv(lg, "cruiseCoastingPercent", 0)),
      "signalDetectionSuspended": gb(gv(lg, "signalDetectionSuspended", None)),
      "signalObservationColor": gi(gv(lg, "signalObservationColor", 0)),
      "signalAssistAction": gi(gv(lg, "signalAssistAction", 0)),
      "solverExecutionTime": f(gv(lg, "solverExecutionTime")),
    }

  if seen(sm, "driverAssistance"):
    da = msg(sm, "driverAssistance")
    row["driverAssistance"] = {
      "leftLaneDeparture": gb(gv(da, "leftLaneDeparture", None)),
      "rightLaneDeparture": gb(gv(da, "rightLaneDeparture", None)),
    }

  if seen(sm, "lateralManeuverPlan"):
    lm = msg(sm, "lateralManeuverPlan")
    row["lateralManeuverPlan"] = {"desiredCurvature": f(gv(lm, "desiredCurvature"))}

  if seen(sm, "radarState"):
    rs = msg(sm, "radarState")
    row["radarState"] = {
      "mdMonoTime": gi(gv(rs, "mdMonoTime", 0)),
      "carStateMonoTime": gi(gv(rs, "carStateMonoTime", 0)),
      "radarErrors": gs(gv(rs, "radarErrors")),
      "leadOne": lead_summary(gv(rs, "leadOne")),
      "leadTwo": lead_summary(gv(rs, "leadTwo")),
      "leadLeft": lead_summary(gv(rs, "leadLeft")),
      "leadRight": lead_summary(gv(rs, "leadRight")),
      "leadCutInRisk": lead_summary(gv(rs, "leadCutInRisk")),
      "leadsCenterCount": len(lst(gv(rs, "leadsCenter", []))),
      "leadsLeftCount": len(lst(gv(rs, "leadsLeft", []))),
      "leadsRightCount": len(lst(gv(rs, "leadsRight", []))),
    }

  if seen(sm, "liveTracks"):
    tracks = msg(sm, "liveTracks")
    row["liveTracks"] = {
      "count": len(lst(tracks)),
      "tracks": [track_summary(t) for t in lst(tracks, 8)],
    }

  if seen(sm, "sendcan"):
    can = msg(sm, "sendcan")
    row["sendcan"] = {
      "count": len(lst(can)),
      "addrs": [gi(gv(c, "address", 0)) for c in lst(can, 8)],
    }

  for cam in ("roadCameraState", "wideRoadCameraState", "driverCameraState"):
    if seen(sm, cam):
      c = msg(sm, cam)
      row[cam] = {
        "frameId": gi(gv(c, "frameId", 0)),
        "timestampSof": gi(gv(c, "timestampSof", 0)),
        "timestampEof": gi(gv(c, "timestampEof", 0)),
        "sensor": gs(gv(c, "sensor")),
        "exposureTime": f(gv(c, "exposureTime")),
        "gain": f(gv(c, "gain")),
        "brightness": f(gv(c, "brightness")),
        "focusVal": f(gv(c, "focusVal")),
        "focusConf": f(gv(c, "focusConf")),
        "sharpness": f(gv(c, "sharpness")),
        "recovered": gb(gv(c, "recovered", None)),
      }

  if seen(sm, "driverStateV2"):
    ds = msg(sm, "driverStateV2")
    def driver_data(d):
      if d is None:
        return None
      return {
        "faceProb": f(gv(d, "faceProb")), "facePosition": nums(gv(d, "facePosition"), 3),
        "faceOrientation": nums(gv(d, "faceOrientation"), 3),
        "leftEyeProb": f(gv(d, "leftEyeProb")), "rightEyeProb": f(gv(d, "rightEyeProb")),
        "leftBlinkProb": f(gv(d, "leftBlinkProb")), "rightBlinkProb": f(gv(d, "rightBlinkProb")),
        "sunglassesProb": f(gv(d, "sunglassesProb")), "phoneProb": f(gv(d, "phoneProb")),
        "sleepProb": f(gv(d, "sleepProb")),
      }
    row["driverStateV2"] = {
      "frameId": gi(gv(ds, "frameId", 0)),
      "modelExecutionTime": f(gv(ds, "modelExecutionTime")),
      "gpuExecutionTime": f(gv(ds, "gpuExecutionTime")),
      "wheelOnRightProb": f(gv(ds, "wheelOnRightProb")),
      "leftDriverData": driver_data(gv(ds, "leftDriverData")),
      "rightDriverData": driver_data(gv(ds, "rightDriverData")),
    }

  if seen(sm, "driverMonitoringState"):
    dms = msg(sm, "driverMonitoringState")
    vis = gv(dms, "visionPolicyState")
    wheel = gv(dms, "wheeltouchPolicyState")
    row["driverMonitoringState"] = {
      "lockout": gb(gv(dms, "lockout", None)),
      "alertLevel": gs(gv(dms, "alertLevel")),
      "activePolicy": gs(gv(dms, "activePolicy")),
      "alwaysOn": gb(gv(dms, "alwaysOn", None)),
      "isRHD": gb(gv(dms, "isRHD", None)),
      "cameraUnavailable": gb(gv(dms, "cameraUnavailable", None)),
      "noResponseCount": gi(gv(dms, "noResponseCount", 0)),
      "noResponseForceDecel": gb(gv(dms, "noResponseForceDecel", None)),
      "dm2ForwardAttentionScore": f(gv(dms, "dm2ForwardAttentionScore")),
      "dm2Disabled": gb(gv(dms, "dm2Disabled", None)),
      "visionAwarenessPercent": gi(gv(vis, "awarenessPercent", 0)),
      "visionIsDistracted": gb(gv(vis, "isDistracted", None)),
      "visionFaceDetected": gb(gv(vis, "faceDetected", None)),
      "wheeltouchAwarenessPercent": gi(gv(wheel, "awarenessPercent", 0)),
      "driverInteracting": gb(gv(wheel, "driverInteracting", None)),
    }

  if seen(sm, "pandaStates"):
    pandas = lst(msg(sm, "pandaStates"), 4)
    row["pandaStates"] = [{
      "safetyModel": gs(gv(p, "safetyModel")), "pandaType": gs(gv(p, "pandaType")),
      "ignitionLine": gb(gv(p, "ignitionLine", None)),
      "ignitionCan": gb(gv(p, "ignitionCan", None)),
      "harnessStatus": gs(gv(p, "harnessStatus")),
      "controlsAllowed": gb(gv(p, "controlsAllowed", None)),
      "safetyRxInvalid": gi(gv(p, "safetyRxInvalid", 0)),
      "safetyTxBlocked": gi(gv(p, "safetyTxBlocked", 0)),
      "faultStatus": gs(gv(p, "faultStatus")),
      "faults": [gs(x) for x in lst(gv(p, "faults", []), 8)],
      "rxBufferOverflow": gi(gv(p, "rxBufferOverflow", 0)),
      "txBufferOverflow": gi(gv(p, "txBufferOverflow", 0)),
      "heartbeatLost": gb(gv(p, "heartbeatLost", None)),
      "voltage": f(gv(p, "voltage")), "current": f(gv(p, "current")),
      "uptime": gi(gv(p, "uptime", 0)),
    } for p in pandas if p is not None]

  if seen(sm, "deviceState"):
    d = msg(sm, "deviceState")
    row["deviceState"] = {
      "started": gb(gv(d, "started", None)),
      "thermalStatus": gs(gv(d, "thermalStatus")),
      "maxTempC": f(gv(d, "maxTempC")),
      "cpuTempC": nums(gv(d, "cpuTempC"), 8),
      "gpuUsagePercent": gi(gv(d, "gpuUsagePercent", 0)),
      "memoryUsagePercent": gi(gv(d, "memoryUsagePercent", 0)),
      "cpuUsagePercent": [gi(x, 0) for x in lst(gv(d, "cpuUsagePercent", []), 8)],
      "powerDrawW": f(gv(d, "powerDrawW")),
      "somPowerDrawW": f(gv(d, "somPowerDrawW")),
      "freeSpacePercent": f(gv(d, "freeSpacePercent")),
      "networkType": gs(gv(d, "networkType")),
      "networkStrength": gs(gv(d, "networkStrength")),
      "fanSpeedPercentDesired": gi(gv(d, "fanSpeedPercentDesired", 0)),
    }

  if seen(sm, "managerState"):
    m = msg(sm, "managerState")
    procs = lst(gv(m, "processes", []), 60)
    row["managerState"] = {
      "rebootRequired": gb(gv(m, "rebootRequired", None)),
      "processes": [{
        "name": gs(gv(p, "name")), "pid": gi(gv(p, "pid", 0)),
        "running": gb(gv(p, "running", None)),
        "shouldBeRunning": gb(gv(p, "shouldBeRunning", None)),
        "exitCode": gi(gv(p, "exitCode", 0)),
      } for p in procs if p is not None],
    }

  if seen(sm, "peripheralState"):
    ps = msg(sm, "peripheralState")
    row["peripheralState"] = {
      "pandaType": gs(gv(ps, "pandaType")),
      "voltage": gi(gv(ps, "voltage", 0)), "current": gi(gv(ps, "current", 0)),
      "fanSpeedRpm": gi(gv(ps, "fanSpeedRpm", 0)),
    }

  if seen(sm, "carParams"):
    cp = msg(sm, "carParams")
    row["carParams"] = {
      "brand": gs(gv(cp, "brand")), "carFingerprint": gs(gv(cp, "carFingerprint")),
      "notCar": gb(gv(cp, "notCar", None)), "pcmCruise": gb(gv(cp, "pcmCruise", None)),
      "minEnableSpeed": f(gv(cp, "minEnableSpeed")),
      "minSteerSpeed": f(gv(cp, "minSteerSpeed")),
      "steerAtStandstill": gb(gv(cp, "steerAtStandstill", None)),
      "wheelbase": f(gv(cp, "wheelbase")), "steerRatio": f(gv(cp, "steerRatio")),
      "mass": f(gv(cp, "mass")), "flags": gi(gv(cp, "flags", 0)),
      "extFlags": gi(gv(cp, "extFlags", 0)),
      "safetyConfigs": len(lst(gv(cp, "safetyConfigs", []))),
    }

  if seen(sm, "procLog"):
    pl = msg(sm, "procLog")
    mem = gv(pl, "mem")
    procs = [p for p in lst(gv(pl, "procs", [])) if p is not None]
    top = sorted(procs, key=lambda p: gi(gv(p, "memRss", 0)), reverse=True)[:8]
    row["procLog"] = {
      "memTotal": gi(gv(mem, "total", 0)), "memAvailable": gi(gv(mem, "available", 0)),
      "cpuTimesCount": len(lst(gv(pl, "cpuTimes", []))),
      "processCount": len(procs),
      "top": [{
        "name": gs(gv(p, "name")), "pid": gi(gv(p, "pid", 0)),
        "memRss": gi(gv(p, "memRss", 0)),
        "cpu": f(gv(p, "cpuUser")) or 0.0,
      } for p in top],
    }

  if seen(sm, "logMessage"):
    lm = msg(sm, "logMessage")
    row["logMessage"] = gs(gv(lm, "msg"))[:200]
  if seen(sm, "errorLogMessage"):
    em = msg(sm, "errorLogMessage")
    row["errorLogMessage"] = gs(gv(em, "msg"))[:200]

  if seen(sm, "onroadEvents"):
    evs = [event_summary(e) for e in lst(msg(sm, "onroadEvents"), 16)]
    evs = [e for e in evs if e]
    if evs:
      row["onroadEvents"] = evs

  for svc in ("accelerometer", "gyroscope", "magnetometer", "lightSensor", "temperatureSensor"):
    if seen(sm, svc):
      row[svc] = sensor_summary(msg(sm, svc))

  for svc in ("gpsLocationExternal", "gpsLocation"):
    if seen(sm, svc):
      gps = msg(sm, svc)
      row[svc] = {
        "flags": gi(gv(gps, "flags", 0)),
        "latitude": f(gv(gps, "latitude")), "longitude": f(gv(gps, "longitude")),
        "altitude": f(gv(gps, "altitude")), "speed": f(gv(gps, "speed")),
        "bearingDeg": f(gv(gps, "bearingDeg")),
        "horizontalAccuracy": f(gv(gps, "horizontalAccuracy")),
        "verticalAccuracy": f(gv(gps, "verticalAccuracy")),
        "speedAccuracy": f(gv(gps, "speedAccuracy")),
        "unixTimestampMillis": gi(gv(gps, "unixTimestampMillis", 0)),
        "source": gs(gv(gps, "source")),
        "vNED": vec3(gv(gps, "vNED")),
        "hasFix": gb(gv(gps, "hasFix", None)),
        "satelliteCount": gi(gv(gps, "satelliteCount", 0)),
      }

  if seen(sm, "gpsNMEA"):
    nmea = msg(sm, "gpsNMEA")
    row["gpsNMEA"] = gs(gv(nmea, "nmea") if gv(nmea, "nmea", None) is not None else nmea)[:200]

  if seen(sm, "gnssMeasurements"):
    gm = msg(sm, "gnssMeasurements")
    def measurement(name):
      m = gv(gm, name)
      if m is None:
        return None
      return {"v": nums(gv(m, "value"), 3), "valid": gb(gv(m, "valid", None))}
    row["gnssMeasurements"] = {
      "measTime": gi(gv(gm, "measTime", 0)),
      "gpsWeek": gi(gv(gm, "gpsWeek", 0)),
      "gpsTimeOfWeek": f(gv(gm, "gpsTimeOfWeek")),
      "correctedCount": len(lst(gv(gm, "correctedMeasurements", []))),
      "ephemerisCount": len(lst(gv(gm, "ephemerisStatuses", []))),
      "timeToFirstFix": f(gv(gm, "timeToFirstFix")),
      "kalmanPositionECEF": measurement("kalmanPositionECEF"),
      "kalmanVelocityECEF": measurement("kalmanVelocityECEF"),
      "positionECEF": measurement("positionECEF"),
      "velocityECEF": measurement("velocityECEF"),
    }

  if seen(sm, "clocks"):
    row["clocks"] = {"wallTimeNanos": gi(gv(msg(sm, "clocks"), "wallTimeNanos", 0))}

  if seen(sm, "carrotMan"):
    cm = msg(sm, "carrotMan")
    row["carrotMan"] = {
      "activeCarrot": gi(gv(cm, "activeCarrot", 0)),
      "nRoadLimitSpeed": gi(gv(cm, "nRoadLimitSpeed", 0)),
      "xSpdType": gi(gv(cm, "xSpdType", 0)), "xSpdLimit": gi(gv(cm, "xSpdLimit", 0)),
      "xSpdDist": gi(gv(cm, "xSpdDist", 0)), "xSpdCountDown": gi(gv(cm, "xSpdCountDown", 0)),
      "xTurnInfo": gi(gv(cm, "xTurnInfo", 0)), "xDistToTurn": gi(gv(cm, "xDistToTurn", 0)),
      "vTurnSpeed": gi(gv(cm, "vTurnSpeed", 0)),
      "desiredSpeed": gi(gv(cm, "desiredSpeed", 0)),
      "desiredSource": gs(gv(cm, "desiredSource")),
      "carrotCmdIndex": gi(gv(cm, "carrotCmdIndex", 0)),
      "carrotCmd": gs(gv(cm, "carrotCmd")), "carrotArg": gs(gv(cm, "carrotArg")),
      "xPosLat": f(gv(cm, "xPosLat")), "xPosLon": f(gv(cm, "xPosLon")),
      "xPosAngle": f(gv(cm, "xPosAngle")), "xPosSpeed": f(gv(cm, "xPosSpeed")),
      "trafficState": gi(gv(cm, "trafficState", 0)),
      "nGoPosDist": gi(gv(cm, "nGoPosDist", 0)),
      "nGoPosTime": gi(gv(cm, "nGoPosTime", 0)),
      "leftSec": gi(gv(cm, "leftSec", 0)),
      "vehicleNaviActive": gb(gv(cm, "vehicleNaviActive", None)),
      "vehicleNaviSpeed": gi(gv(cm, "vehicleNaviSpeed", 0)),
      "vehicleNaviSectionActive": gb(gv(cm, "vehicleNaviSectionActive", None)),
      "vehicleNaviAvailable": gb(gv(cm, "vehicleNaviAvailable", None)),
      "positionFixMonoTime": gi(gv(cm, "positionFixMonoTime", 0)),
      "positionMonoTime": gi(gv(cm, "positionMonoTime", 0)),
      "positionSource": gs(gv(cm, "positionSource")),
      "positionHeadingValid": gb(gv(cm, "positionHeadingValid", None)),
      "szPosRoadName": gs(gv(cm, "szPosRoadName"))[:120],
      "szTBTMainText": gs(gv(cm, "szTBTMainText"))[:120],
    }

  if seen(sm, "carrotNavi"):
    cn = msg(sm, "carrotNavi")
    veh = gv(cn, "vehicle")
    gc = gv(cn, "guidanceCurrent")
    speed = gv(cn, "speed")
    ts = gv(cn, "trafficSignal")
    route = gv(cn, "route")
    navstatus = gv(cn, "navigationStatus")
    row["carrotNavi"] = {
      "connected": gb(gv(cn, "connected", None)),
      "generation": gi(gv(cn, "generation", 0)),
      "publishMonoTimeNanos": gi(gv(cn, "publishMonoTimeNanos", 0)),
      "vehicleLatitude": f(gv(veh, "latitude")), "vehicleLongitude": f(gv(veh, "longitude")),
      "vehicleHeadingDeg": f(gv(veh, "headingDeg")), "vehicleSpeedKph": f(gv(veh, "speedKph")),
      "vehicleRoadName": gs(gv(veh, "roadName"))[:120],
      "virtualGps": gb(gv(veh, "virtualGps", None)),
      "guidanceDistanceM": gi(gv(gc, "distanceM", 0)),
      "guidanceTurnType": gi(gv(gc, "turnType", 0)),
      "guidanceMainText": gs(gv(gc, "mainText"))[:120],
      "speedCurrentKph": f(gv(speed, "currentKph")),
      "roadLimitValid": gb(gv(speed, "roadLimitValid", None)),
      "roadLimitKph": gi(gv(speed, "roadLimitKph", 0)),
      "sdiPresent": gb(gv(speed, "sdiPresent", None)),
      "sdiSpeedLimitKph": gi(gv(speed, "sdiSpeedLimitKph", 0)),
      "sectionActive": gb(gv(speed, "sectionActive", None)),
      "sectionSpeedLimitKph": gi(gv(speed, "sectionSpeedLimitKph", 0)),
      "trafficSignalVisible": gb(gv(ts, "visible", None)),
      "trafficSignalDistanceM": gi(gv(ts, "distanceM", 0)),
      "redOn": gb(gv(ts, "redOn", None)), "greenOn": gb(gv(ts, "greenOn", None)),
      "routeRemainingDistanceM": gi(gv(route, "remainingDistanceM", 0)),
      "routeRemainingTimeSec": gi(gv(route, "remainingTimeSec", 0)),
      "navigationMode": gs(gv(navstatus, "mode")),
      "guidanceActive": gb(gv(navstatus, "guidanceActive", None)),
      "offRoute": gb(gv(navstatus, "offRoute", None)),
      "routePresent": gb(gv(navstatus, "routePresent", None)),
    }

  for svc in ("navInstructionCarrot", "navInstruction"):
    if seen(sm, svc):
      row[svc] = nav_summary(msg(sm, svc))

  if seen(sm, "navRoute"):
    nr = msg(sm, "navRoute")
    coords = lst(gv(nr, "coordinates", []), 8)
    row["navRoute"] = {
      "count": len(lst(gv(nr, "coordinates", []))),
      "first": [{"lat": f(gv(c, "latitude")), "lon": f(gv(c, "longitude"))} for c in coords],
    }

  if seen(sm, "mapRenderState"):
    mr = msg(sm, "mapRenderState")
    row["mapRenderState"] = {
      "locationMonoTime": gi(gv(mr, "locationMonoTime", 0)),
      "renderTime": f(gv(mr, "renderTime")), "frameId": gi(gv(mr, "frameId", 0)),
    }

  if seen(sm, "blindSpot"):
    bs = msg(sm, "blindSpot")
    row["blindSpot"] = {
      "leftBlind": gb(gv(bs, "leftBlind", None)), "rightBlind": gb(gv(bs, "rightBlind", None)),
      "leftValid": gb(gv(bs, "leftValid", None)), "rightValid": gb(gv(bs, "rightValid", None)),
      "detectionEnabled": gb(gv(bs, "detectionEnabled", None)),
      "source": gs(gv(bs, "source")),
    }

  if seen(sm, "uiDebug"):
    u = msg(sm, "uiDebug")
    row["uiDebug"] = {
      "drawTimeMillis": f(gv(u, "drawTimeMillis")),
      "cameraTimeMillis": f(gv(u, "cameraTimeMillis")),
      "modelTimeMillis": f(gv(u, "modelTimeMillis")),
      "driverStateTimeMillis": f(gv(u, "driverStateTimeMillis")),
      "hudTimeMillis": f(gv(u, "hudTimeMillis")),
      "alertTimeMillis": f(gv(u, "alertTimeMillis")),
      "extrasTimeMillis": f(gv(u, "extrasTimeMillis")),
      "plotMode": gi(gv(u, "plotMode", 0)),
      "recording": gb(gv(u, "recording", None)),
    }

  if seen(sm, "alertDebug"):
    a = msg(sm, "alertDebug")
    row["alertDebug"] = {
      "alertText1": gs(gv(a, "alertText1"))[:200],
      "alertText2": gs(gv(a, "alertText2"))[:200],
    }

  if seen(sm, "testJoystick"):
    j = msg(sm, "testJoystick")
    row["testJoystick"] = {
      "axes": nums(gv(j, "axes"), 8),
      "buttons": [gb(x) for x in lst(gv(j, "buttons"), 16)],
    }

  row["health"] = state_summary(sm)

  # 时间戳链：关键异步链路的 age（ms），离线复核数据流正确性用
  ages = {}
  if row["mono"]:
    add_age(ages, row["mono"], "road_sof", gv(row.get("roadCameraState"), "timestampSof"))
    add_age(ages, row["mono"], "wide_sof", gv(row.get("wideRoadCameraState"), "timestampSof"))
    add_age(ages, row["mono"], "model_eof", gv(row.get("modelV2"), "timestampEof"))
    add_age(ages, row["mono"], "camodo_eof", gv(row.get("cameraOdometry"), "timestampEof"))
    add_age(ages, row["mono"], "pose_ts", gv(row.get("livePose"), "timestamp"))
    add_age(ages, row["mono"], "lat_model", gv(row.get("lateralPlan"), "modelMonoTime"))
    add_age(ages, row["mono"], "long_model", gv(row.get("longitudinalPlan"), "modelMonoTime"))
    add_age(ages, row["mono"], "radar_cs", gv(row.get("radarState"), "carStateMonoTime"))
    add_age(ages, row["mono"], "map_render", gv(row.get("mapRenderState"), "locationMonoTime"))
    add_age(ages, row["mono"], "carrot_pos", gv(row.get("carrotMan"), "positionMonoTime"))
    add_age(ages, row["mono"], "carrot_navi", gv(row.get("carrotNavi"), "publishMonoTimeNanos"))
  row["ages_ms"] = ages

  # 在线即时异常标记（离线脚本可直接 count）
  flags = []
  lp = row.get("livePose", {})
  if lp and not (lp.get("inputsOK") and lp.get("sensorsOK") and lp.get("posenetOK")):
    flags.append("pose_unhealthy")
  h = row["health"]
  if h["not_alive"]:
    flags.append("service_not_alive")
  if h["invalid"]:
    flags.append("service_invalid")
  cs = row.get("carState", {})
  if cs.get("canValid") is False:
    flags.append("can_invalid")
  mv = row.get("modelV2", {})
  if mv and f(mv.get("frameDropPerc"), 0) and mv["frameDropPerc"] > 20:
    flags.append("model_frame_drop")
  rc = row.get("roadCameraState", {}).get("frameId")
  wc = row.get("wideRoadCameraState", {}).get("frameId")
  if rc is not None and wc is not None and rc != wc:
    flags.append("camera_frame_id_mismatch")
  row["flags"] = flags
  return row


def write_ring(path: Path, rows: deque) -> None:
  """原子写：先写临时文件再 rename，离线读取永远拿到完整文件。"""
  tmp = path.with_suffix(path.suffix + ".tmp")
  with open(tmp, "w", encoding="utf-8") as fp:
    for row in rows:
      fp.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")
    fp.flush()
    os.fsync(fp.fileno())
  os.replace(tmp, path)


def main():
  config_realtime_process([0], 0)
  directory = log_dir()
  path = directory / LOG_FILENAME
  sm = messaging.SubMaster(SERVICES, poll=["carState"])
  rk = Ratekeeper(SAMPLE_HZ, print_delay_threshold=None)

  rows = deque(maxlen=MAX_ROWS)  # 环形缓冲：超出自动丢弃最旧一条
  t0_ns = 0
  # 启动时若已有旧日志，载入最近 MAX_ROWS 行，做到跨重启连续覆盖
  if path.exists():
    try:
      with open(path, encoding="utf-8") as fp:
        for line in fp:
          line = line.strip()
          if not line:
            continue
          try:
            rows.append(json.loads(line))
          except json.JSONDecodeError:
            continue
      if rows:
        t0_ns = int(rows[0].get("mono", 0) or 0)
    except OSError:
      pass

  print(f"[drive_logger] ring log: {path} (max {MAX_ROWS} rows)", flush=True)
  cloudlog.event("drive_log_started", path=str(path), max_rows=MAX_ROWS)

  try:
    while True:
      sm.update(100)
      try:
        row = sample(sm, t0_ns)
      except Exception:
        cloudlog.exception("drive_logger.sample_failed")
        continue
      if t0_ns == 0 and row["mono"]:
        t0_ns = row["mono"]
        row["t"] = 0.0
      rows.append(row)
      write_ring(path, rows)
      rk.keep_time()
  except KeyboardInterrupt:
    pass
  finally:
    write_ring(path, rows)
    cloudlog.event("drive_log_stopped", path=str(path), rows=len(rows))


if __name__ == "__main__":
  main()
