"""盲区电子后视镜画中画（raylib）。

画面来自 cam_blindspot 进程通过 VisionIPC 推送的
VISION_STREAM_BLIND_LEFT / VISION_STREAM_BLIND_RIGHT：
usb 摄像头 -> YOLO 检测（可选）-> 水平镜像 -> NV12 推流。
"""
from __future__ import annotations

import pyray as rl

from msgq.visionipc import VisionStreamType
from openpilot.selfdrive.ui.onroad.blindspot_logic import BlinkerHold, mirror_request, read_blind_flags

SERVER_NAME = "cam_blindspot"
# 对齐 111：width() / 6 * 1.8，4:3
MIRROR_WIDTH_FRACTION = 1.8 / 6.0
MIRROR_ASPECT = 4.0 / 3.0
PIP_MARGIN = 10
# 无边框 + 圆角
PIP_CORNER_RADIUS = 42


class BlindSpotMirror:
  def __init__(self, camera_view_cls=None):
    # 大屏/小屏 UI 各自有 CameraView 实现，默认用大屏那份
    if camera_view_cls is None:
      from openpilot.selfdrive.ui.onroad.cameraview import CameraView as camera_view_cls

    self.left = camera_view_cls(SERVER_NAME, VisionStreamType.VISION_STREAM_BLIND_LEFT)
    self.right = camera_view_cls(SERVER_NAME, VisionStreamType.VISION_STREAM_BLIND_RIGHT)
    # 没有推流时也画一个半透明底，便于区分“没画面”和“没显示”
    for view in (self.left, self.right):
      set_placeholder = getattr(view, "_set_placeholder_color", None)
      if set_placeholder is not None:
        set_placeholder(rl.Color(0, 0, 0, 160))
      set_corner_radius = getattr(view, "set_corner_radius", None)
      if set_corner_radius is not None:
        set_corner_radius(PIP_CORNER_RADIUS)

    self._hold = BlinkerHold()
    self._last_visible = (False, False)
    self._last_wait_log = 0.0

    self.left_visible = False
    self.right_visible = False
    self.left_blind = False
    self.right_blind = False

  def update(self, sm, now: float) -> None:
    left_req, right_req = mirror_request(sm)
    self.left_visible, self.right_visible = self._hold.update(left_req, right_req, now)
    self.left_blind, self.right_blind = read_blind_flags(sm)

    visible = (self.left_visible, self.right_visible)
    if visible != self._last_visible:
      self._last_visible = visible
      print(f"[blindspot] mirror visible left={visible[0]} right={visible[1]} "
            f"blind left={self.left_blind} right={self.right_blind}")
      self._last_wait_log = 0.0

    # 需要显示但连不上推流时，限频提示，方便区分“进程没起”和“显隐没触发”
    if any(visible):
      clients = [view.client for view in (self.left, self.right) if getattr(view, "client", None) is not None]
      if clients and not all(c.is_connected() for c in clients) and now - self._last_wait_log > 2.0:
        self._last_wait_log = now
        print("[blindspot] waiting for cam_blindspot stream "
              "(check manager 的 cam_blindspot 进程 / camera/cam_blindspot 是否在运行)")

  def _pip_rects(self, rect: rl.Rectangle) -> tuple[rl.Rectangle, rl.Rectangle | None]:
    """返回 (主槽位, 副槽位)。主槽位永远在左侧；只有倒挡双路时才用副槽位并排。"""
    base_w = rect.width * MIRROR_WIDTH_FRACTION
    # 小屏时不要把画面撑满，同时保证 4:3 不超高度
    base_w = min(base_w, rect.width * 0.5, rect.height * 0.5 * MIRROR_ASPECT)

    if self.left_visible and self.right_visible:
      # 两路并排在左侧，留出中间间隙
      w = min(base_w, (rect.width - 3 * PIP_MARGIN) * 0.5)
      h = w / MIRROR_ASPECT
      first = rl.Rectangle(rect.x + PIP_MARGIN, rect.y + PIP_MARGIN, w, h)
      second = rl.Rectangle(rect.x + PIP_MARGIN + w + PIP_MARGIN, rect.y + PIP_MARGIN, w, h)
      return first, second

    h = base_w / MIRROR_ASPECT
    return rl.Rectangle(rect.x + PIP_MARGIN, rect.y + PIP_MARGIN, base_w, h), None

  def render(self, rect: rl.Rectangle) -> None:
    primary, secondary = self._pip_rects(rect)

    if self.left_visible and self.right_visible and secondary is not None:
      # 倒挡：左侧并排，左相机在左、右相机在右
      self.left.render(primary)
      self.right.render(secondary)
    elif self.left_visible:
      self.left.render(primary)
    elif self.right_visible:
      # 打右灯也固定放在左侧，方便驾驶员查看
      self.right.render(primary)

  def close(self) -> None:
    self.left.close()
    self.right.close()
