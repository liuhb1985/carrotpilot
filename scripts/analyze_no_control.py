#!/usr/bin/env python3
"""深挖：为什么 selfdriveState 一直 disabled。"""
import sys
from collections import Counter
from pathlib import Path

from openpilot.tools.lib.logreader import LogReader

# 默认日志目录按当前用户的家目录推导，避免写死某台机器的用户名和路径
default_path = Path.home() / ".comma/media/0/realdata/00000002--a1f0ff1300--5/rlog.zst"
path = str(sys.argv[1]) if len(sys.argv) > 1 else str(default_path)
lr = LogReader(path)

first_ts, last_ts = None, None
cam_frames = 0
cam_gaps = []
last_cam_ts = None
cam_sof_vs_log = []
panda = Counter()
errors = Counter()
logmsgs = Counter()
pose_flags = Counter()
cruise = Counter()
cs_gear = Counter()
cam_src = Counter()

for m in lr:
  if first_ts is None:
    first_ts = m.logMonoTime
  last_ts = m.logMonoTime
  t = m.which()

  if t == "roadCameraState":
    cam_frames += 1
    c = m.roadCameraState
    if last_cam_ts is not None:
      gap = (c.timestampSof - last_cam_ts) / 1e9
      if gap > 0.2:
        cam_gaps.append(round(gap, 3))
    last_cam_ts = c.timestampSof
    cam_sof_vs_log.append((m.logMonoTime - c.timestampSof) / 1e6)  # ms
  elif t == "pandaStates":
    p = m.pandaStates[0]
    panda[(str(p.safetyModel), str(p.harnessStatus), p.ignitionLine, str(p.pandaType))] += 1
  elif t == "errorLogMessage":
    msg = m.errorLogMessage
    msg = msg if isinstance(msg, str) else str(msg.msg if hasattr(msg, 'msg') else msg)[:120]
    errors[msg[:120]] += 1
  elif t == "logMessage":
    msg = m.logMessage
    msg = msg if isinstance(msg, str) else str(msg.msg if hasattr(msg, 'msg') else msg)[:120]
    logmsgs[msg[:120]] += 1
  elif t == "livePose":
    d = m.livePose
    try:
      pose_flags[(d.orientationNED.valid, d.velocityNED.valid, d.angularVelocity.valid, d.inputsOK, d.cameraOdometry.valid)] += 1
    except Exception:
      pose_flags[str(d.to_dict())[:200]] += 1
  elif t == "carState":
    d = m.carState
    try:
      cruise[(d.cruiseState.enabled, d.cruiseState.available, round(d.vEgo, 1), str(d.gearShifter))] += 1
    except Exception:
      cruise[str(d.to_dict())[:150]] += 1

dur = (last_ts - first_ts) / 1e9
print(f"时长 {dur:.1f}s")
print(f"\n== roadCameraState: {cam_frames} 帧, 平均 {cam_frames/dur:.2f} Hz")
print(f"   timestampSof 相邻间隔 >0.2s 的次数: {len(cam_gaps)}, 最大 {max(cam_gaps) if cam_gaps else 0}s")
import statistics
if cam_sof_vs_log:
  print(f"   logMonoTime - timestampSof: mean {statistics.mean(cam_sof_vs_log):.1f}ms, max {max(cam_sof_vs_log):.1f}ms")

print("\n== pandaStates (safetyModel, harness, ignition, type) ==")
for k, c in panda.most_common():
  print(f"  {c:5d}  {k}")

print("\n== livePose flags (oriV, velV, angV, inputsOK, camOdo) ==")
for k, c in pose_flags.most_common():
  print(f"  {c:5d}  {k}")

print("\n== carState (cruiseOn, cruiseAvail, vEgo, gear) ==")
for k, c in cruise.most_common(10):
  print(f"  {c:5d}  {k}")

print("\n== errorLogMessage (top 15) ==")
for k, c in errors.most_common(15):
  print(f"  {c:5d}  {k}")

print("\n== logMessage (top 15) ==")
for k, c in logmsgs.most_common(15):
  print(f"  {c:5d}  {k}")
