#!/usr/bin/env python3
"""补充确认：相机 SOF 间隔分布、livePose 完整标志、sensorEvents。"""
import statistics
import sys
from collections import Counter
from pathlib import Path

from openpilot.tools.lib.logreader import LogReader

# 默认日志目录按当前用户的家目录推导，避免写死某台机器的用户名和路径
default_path = Path.home() / ".comma/media/0/realdata/00000002--a1f0ff1300--5/rlog.zst"
path = str(sys.argv[1]) if len(sys.argv) > 1 else str(default_path)

gaps = Counter()
last_sof = None
pose_full = None
se_count = 0
frame_ids = []
log_dt = []
last_log = None

for m in LogReader(path):
  t = m.which()
  if t == "roadCameraState":
    c = m.roadCameraState
    frame_ids.append(c.frameId)
    if last_sof is not None:
      g = (c.timestampSof - last_sof) / 1e9
      gaps[round(g, 1)] += 1
    last_sof = c.timestampSof
    if last_log is not None:
      log_dt.append((m.logMonoTime - last_log) / 1e3)  # ms
    last_log = m.logMonoTime
  elif t == "livePose" and pose_full is None:
    pose_full = dict(m.livePose.to_dict())
  elif t == "sensorEvents":
    se_count += 1

print("roadCameraState 相邻帧 SOF 间隔分布 (秒: 次数):")
for g in sorted(gaps):
  print(f"  {g:>5}s: {gaps[g]}")
if frame_ids:
  print(f"frameId: {frame_ids[0]}..{frame_ids[-1]}, 个数 {len(frame_ids)}, 连续性缺口: {sum(1 for a,b in zip(frame_ids, frame_ids[1:]) if b-a>1)}")
if log_dt:
  print(f"消息到达间隔: mean {statistics.mean(log_dt):.0f}ms, median {statistics.median(log_dt):.0f}ms, max {max(log_dt):.0f}ms")
print(f"\nsensorEvents 消息数: {se_count}")
print("\nlivePose 完整字段:")
import json
print(json.dumps(pose_full, indent=1)[:1500])
