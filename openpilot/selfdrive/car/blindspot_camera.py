"""cam_blindspot 侧向相机 BSD 结果并入 carState 的门控。

cam_blindspot 通过 `blindSpot` 消息发布左右盲区的检测结果。把有效结果并入
`CarState.leftBlindspot/rightBlindspot` 后，现有的道路视图围栏、变道阻挡和
告警提示都会和原车 BSD 一样工作。

只有同时满足以下条件的一侧才会被并入：
- 消息仍在有效期内（进程掉线后旧消息不能继续触发 BSD）；
- 模型确实在检测（纯电子后视镜模式没有检测结果）；
- 该侧相机画面新鲜（leftValid/rightValid）。
"""

CAMERA_BLINDSPOT_TIMEOUT_S = 1.0


def camera_blindspot_state(message, received_time: float, now: float,
                           timeout_s: float = CAMERA_BLINDSPOT_TIMEOUT_S) -> tuple[bool, bool]:
  """返回可并入 carState 的 (left, right) 相机盲区检测结果。"""
  if message is None:
    return False, False
  age = now - received_time
  if received_time <= 0.0 or age < 0.0 or age > timeout_s:
    return False, False
  if not bool(getattr(message, "detectionEnabled", False)):
    return False, False
  return (
    bool(message.leftBlind) and bool(getattr(message, "leftValid", False)),
    bool(message.rightBlind) and bool(getattr(message, "rightValid", False)),
  )
