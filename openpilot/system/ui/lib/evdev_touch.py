"""evdev 触摸输入后端：直接读内核 input 子系统，绕过 raylib/GLFW。

raylib 在 PC 上的"触摸"其实是 GLFW 的鼠标接口：只有当窗口系统把触摸设备
仿真成指针时（部分 X11 配置）才能收到事件；Wayland、未做指针仿真的 X11、
纯多点触控设备上界面完全点不动。这里改读 /dev/input 的绝对坐标事件，只要
内核识别出触摸设备（USB HID、I2C、笔记本触摸屏……）就能工作，与窗口系统
无关，并且能拿到真实的多点触控和内核时间戳。

用法：
  - 默认自动扫描 /dev/input/event*，找带 BTN_TOUCH + 绝对坐标的设备；
  - TOUCH_DEVICE=/dev/input/event3 可强制指定设备节点；
  - TOUCH_EVDEV=0 可整体关闭该后端，退回 raylib 鼠标；
  - TOUCH_DEBUG=1 打印原始内核事件和合成后的事件。

注意：/dev/input/event* 通常只有 root 可读，普通用户需要把账号加入 input 组
（或加一条 udev 规则）；读不到设备时会自动退回鼠标，不会影响界面启动。
"""

import errno
import fcntl
import glob
import os
import select
import struct
import threading
import time
from collections.abc import Callable

from openpilot.common.swaglog import cloudlog

# linux/input.h 事件类型
EV_SYN = 0x00
EV_KEY = 0x01
EV_ABS = 0x03

# linux/input.h 事件码
BTN_TOUCH = 0x14A
ABS_X = 0x00
ABS_Y = 0x01
ABS_MT_SLOT = 0x2F
ABS_MT_POSITION_X = 0x35
ABS_MT_POSITION_Y = 0x36
ABS_MT_TRACKING_ID = 0x39

# struct input_event（LP64: timeval 两个 8 字节 + 2 + 2 + 4）
INPUT_EVENT = struct.Struct("QQHHi")
# struct input_absinfo
ABSINFO = struct.Struct("6i")

DEBUG = os.getenv("TOUCH_DEBUG") == "1"
# TOUCH_EVDEV=0 时不起用该后端（退回 raylib 鼠标），方便排查设备选错的问题
ENABLED = os.getenv("TOUCH_EVDEV", "1") != "0"

# 触摸回调签名：(x, y, slot, pressed, released, down, t)
TouchPush = Callable[[float, float, int, bool, bool, bool, float], None]


def _dbg(fmt: str, *args) -> None:
  if not DEBUG:
    return
  try:
    print(f"[evdev-touch] {fmt % args if args else fmt}", flush=True)
  except Exception:
    pass


def _eviocgbit(ev: int, size: int) -> int:
  """_IOC(_IOC_READ, 'E', 0x20 + ev, size)"""
  return (2 << 30) | (0x45 << 8) | (0x20 + ev) | (size << 16)


def _eviocgabs(axis: int) -> int:
  """EVIOCGABS(axis) = _IOR('E', 0x40 + axis, struct input_absinfo)"""
  return (2 << 30) | (0x45 << 8) | (0x40 + axis) | (ABSINFO.size << 16)


def _query_bits(fd: int, ev: int, size: int) -> list[int]:
  data = fcntl.ioctl(fd, _eviocgbit(ev, size), b"\0" * size)
  return [i * 8 + k for i, byte in enumerate(data) for k in range(8) if byte & (1 << k)]


def _query_range(fd: int, axis: int) -> tuple[int, int, int]:
  data = fcntl.ioctl(fd, _eviocgabs(axis), b"\0" * ABSINFO.size)
  value, minimum, maximum, _fuzz, _flat, _resolution = ABSINFO.unpack(data)
  return value, minimum, maximum


class EvdevTouch:
  """把内核触摸事件换算成 UI 逻辑坐标并回调。

  坐标换算顺序与 raylib 的鼠标一致：原始轴值 -> 显示器像素 -> 减去窗口位置
  与居中黑边偏移 -> 除以缩放比例，因此 evdev 触摸和物理鼠标落在同一坐标系。
  """

  def __init__(self, scale: float = 1.0, offset: tuple[float, float] = (0.0, 0.0),
               max_slots: int = 2, push: TouchPush | None = None):
    self._init_state(scale, offset, max_slots, push)
    device = self._discover_device()
    if device is None:
      raise RuntimeError("no touchscreen device found")
    self._open(device)

  def _init_state(self, scale: float, offset: tuple[float, float], max_slots: int, push: TouchPush | None) -> None:
    # 单独抽出来，方便测试在不打开设备的情况下构造实例
    self._scale = scale
    self._offset = offset
    self._max_slots = max_slots
    self._push = push

    # 显示器/窗口几何：触摸屏覆盖整个显示器，UI 窗口只占其中一部分，
    # 渲染循环持续调用 set_geometry() 更新窗口位置。
    self._display_w = 0.0
    self._display_h = 0.0
    self._win_x = 0.0
    self._win_y = 0.0

    self._fd: int | None = None
    self._thread: threading.Thread | None = None
    self._exit_event = threading.Event()

    # 内核事件时间是 CLOCK_REALTIME，这里换算成 time.monotonic() 尺度，
    # 否则同一批读出的事件会共享同一个时间戳，滑动速度算成天文数字。
    self._clock_offset: float | None = None

    # 绝对轴量程（原始单位），拿不到时按 0..65535 处理
    self._x_min = 0
    self._y_min = 0
    self._x_max = 65535
    self._y_max = 65535

    self._mt = False                  # 是否多点触控协议
    self._saw_tracking_id = False     # 是否出现过 ABS_MT_TRACKING_ID
    self._slot = 0
    self._mt_x = [0.0] * max_slots
    self._mt_y = [0.0] * max_slots
    self._down = [False] * max_slots
    self._sent_press = [False] * max_slots
    self._pending_release = [False] * max_slots
    self._single_x = 0.0
    self._single_y = 0.0
    self._last_payload: list[tuple | None] = [None] * max_slots

  # --- 设备发现与打开 -----------------------------------------------------

  @staticmethod
  def _discover_device() -> str | None:
    override = os.getenv("TOUCH_DEVICE")
    if override:
      if os.path.exists(override):
        return override
      cloudlog.warning(f"TOUCH_DEVICE={override} 不存在，改为自动搜索触摸设备")
    denied: list[str] = []
    errors: list[str] = []
    for path in sorted(glob.glob("/dev/input/event*")):
      matched, problem, denied_flag = EvdevTouch._probe_touch(path)
      if matched:
        return path
      if problem:
        (denied if denied_flag else errors).append(problem)
    # 权限问题最容易被误认为"没有触摸设备"，单独说清楚，否则界面只是静默退回鼠标
    detail = list(errors)
    if denied:
      hint = f"{len(denied)} 个输入设备无读权限(首个 {denied[0]})，当前用户需加入 input 组或安装 udev uaccess 规则"
      detail.insert(0, hint)
    if detail:
      raise RuntimeError("no touchscreen device found（" + "；".join(detail) + "）")
    return None

  @staticmethod
  def _probe_touch(path: str) -> tuple[bool, str | None, bool]:
    """探测一个 /dev/input/event* 是否是触摸屏。

    返回 (是否匹配, 问题描述, 问题是否为权限)。
    """
    try:
      fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    except OSError as e:
      if e.errno in (errno.EACCES, errno.EPERM):
        return False, path, True
      return False, None, False
    try:
      key_bits = _query_bits(fd, EV_KEY, 128)
      if BTN_TOUCH not in key_bits:
        return False, None, False
      abs_bits = _query_bits(fd, EV_ABS, 64)
      matched = ABS_MT_POSITION_X in abs_bits or (ABS_X in abs_bits and ABS_Y in abs_bits)
      return matched, None, False
    except OSError as e:
      return False, f"{path} ioctl 失败({e})", False
    finally:
      os.close(fd)

  def _open(self, device: str) -> None:
    fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
    self._fd = fd
    abs_bits = _query_bits(fd, EV_ABS, 64)
    self._mt = ABS_MT_POSITION_X in abs_bits
    x_axis = ABS_MT_POSITION_X if self._mt else ABS_X
    y_axis = ABS_MT_POSITION_Y if self._mt else ABS_Y
    x_val, self._x_min, self._x_max = _query_range(fd, x_axis)
    y_val, self._y_min, self._y_max = _query_range(fd, y_axis)
    # 内核里的当前坐标：按下时如果坐标与上次相同，内核不会再上报一次坐标事件，
    # 用这里的初值作为"还没收到过坐标"时的兜底
    self._mt_x[0] = self._single_x = float(x_val)
    self._mt_y[0] = self._single_y = float(y_val)
    if self._x_max <= self._x_min:
      self._x_max = self._x_min + 65536
    if self._y_max <= self._y_min:
      self._y_max = self._y_min + 65536
    cloudlog.info(f"evdev touch: {device} mt={self._mt} x=[{self._x_min},{self._x_max}] y=[{self._y_min},{self._y_max}]")

  # --- 生命周期 -----------------------------------------------------------

  def set_geometry(self, display_w: int, display_h: int, win_x: int, win_y: int) -> None:
    self._display_w = max(1.0, float(display_w))
    self._display_h = max(1.0, float(display_h))
    self._win_x = float(win_x)
    self._win_y = float(win_y)

  def set_transform(self, scale: float, offset: tuple[float, float]) -> None:
    # 全屏切换后缩放和黑边偏移会变，触摸需要跟着更新
    self._scale = scale
    self._offset = offset

  @property
  def touch_active(self) -> bool:
    """当前是否有手指按在屏幕上（用于屏蔽触摸仿真出来的重复鼠标事件）。"""
    return any(self._down)

  def start(self) -> None:
    if self._fd is None:
      return
    if self._thread is not None and self._thread.is_alive():
      return
    self._exit_event.clear()
    self._thread = threading.Thread(target=self._run, daemon=True, name="evdev-touch")
    self._thread.start()

  def stop(self) -> None:
    self._exit_event.set()
    if self._thread is not None and self._thread.is_alive():
      self._thread.join(timeout=1.0)
    self._thread = None
    if self._fd is not None:
      try:
        os.close(self._fd)
      except OSError:
        pass
      self._fd = None

  def _run(self) -> None:
    try:
      while not self._exit_event.is_set() and self._fd is not None:
        try:
          ready, _, _ = select.select([self._fd], [], [], 0.2)
        except (OSError, ValueError):
          break
        if not ready:
          continue
        try:
          data = os.read(self._fd, INPUT_EVENT.size * 128)
        except BlockingIOError:
          continue
        except OSError:
          break
        self.feed(data)
    finally:
      self._exit_event.set()

  # --- 事件解析 -----------------------------------------------------------

  def feed(self, data: bytes) -> None:
    """解析一段内核实事件缓冲区（测试也走这里）。"""
    for offset in range(0, len(data) - INPUT_EVENT.size + 1, INPUT_EVENT.size):
      sec, usec, etype, code, value = INPUT_EVENT.unpack_from(data, offset)
      self._handle_event(etype, code, value, sec, usec)

  def _handle_event(self, etype: int, code: int, value: int, sec: int, usec: int) -> None:
    t = self._kernel_to_monotonic(sec, usec)
    _dbg("raw t=%s sec=%d usec=%d type=%d code=%d value=%d", f"{t:.6f}", sec, usec, etype, code, value)
    if etype == EV_SYN:
      # 一次协议帧以 SYN_REPORT 结束：整帧合成一个事件再回调。
      # 否则 X/Y 分开上报会让滑动面板算出 dt=0 的第二个轴，速度爆表。
      self._flush(t)
      return
    if self._mt:
      self._handle_mt(etype, code, value)
    else:
      self._handle_single(etype, code, value)

  def _kernel_to_monotonic(self, sec: int, usec: int) -> float:
    kernel = sec + usec / 1e6
    if self._clock_offset is None:
      self._clock_offset = kernel - time.monotonic()
    return kernel - self._clock_offset

  def _handle_mt(self, etype: int, code: int, value: int) -> None:
    if etype == EV_KEY and code == BTN_TOUCH and not self._saw_tracking_id:
      # 少数设备只上报 BTN_TOUCH + ABS_MT_POSITION，没有 TRACKING_ID
      self._set_slot_down(0, value != 0)
      return
    if etype != EV_ABS:
      return
    if code == ABS_MT_SLOT:
      self._slot = max(0, min(value, self._max_slots - 1))
    elif code == ABS_MT_TRACKING_ID:
      self._saw_tracking_id = True
      # 按下要等到该触点第一个坐标，否则会先报上一个触点的旧坐标
      self._set_slot_down(self._slot, value >= 0)
    elif code == ABS_MT_POSITION_X:
      self._mt_x[self._slot] = value
    elif code == ABS_MT_POSITION_Y:
      self._mt_y[self._slot] = value

  def _handle_single(self, etype: int, code: int, value: int) -> None:
    if etype == EV_ABS:
      if code == ABS_X:
        self._single_x = value
      elif code == ABS_Y:
        self._single_y = value
    elif etype == EV_KEY and code == BTN_TOUCH:
      self._set_slot_down(0, value != 0)

  def _set_slot_down(self, slot: int, down: bool) -> None:
    if down:
      self._down[slot] = True
      self._sent_press[slot] = False
      self._pending_release[slot] = False
    else:
      self._pending_release[slot] = True

  def _flush(self, t: float) -> None:
    """每个槽位每帧最多回调一个合成事件。"""
    for slot in range(self._max_slots):
      if self._pending_release[slot]:
        self._pending_release[slot] = False
        self._release_slot(slot, t)
      elif self._down[slot]:
        # 内核只上报"变化了"的轴值：在同一行左右点不同按钮时 Y 不变，那一帧
        # 就只有 X 事件；按下帧也可能一个坐标事件都没有。这里用上一帧已知的
        # 坐标兜底，否则这类点击会被整帧丢掉。
        x = self._mt_x[slot] if self._mt else self._single_x
        y = self._mt_y[slot] if self._mt else self._single_y
        if not self._sent_press[slot]:
          self._sent_press[slot] = True
          self._push_payload(slot, x, y, True, False, True, t)
        else:
          self._push_payload(slot, x, y, False, False, True, t)

  def _release_slot(self, slot: int, t: float) -> None:
    if not self._down[slot]:
      return
    self._down[slot] = False
    self._sent_press[slot] = False
    x = self._mt_x[slot] if self._mt else self._single_x
    y = self._mt_y[slot] if self._mt else self._single_y
    self._push_payload(slot, x, y, False, True, False, t)

  def _push_payload(self, slot: int, raw_x: float, raw_y: float,
                    pressed: bool, released: bool, down: bool, t: float) -> None:
    payload = (raw_x, raw_y, slot, pressed, released, down)
    if self._last_payload[slot] == payload:
      return
    self._last_payload[slot] = payload
    x, y = self._to_logical(raw_x, raw_y)
    _dbg("emit slot=%d raw=(%d,%d) logical=(%.0f,%.0f) pressed=%s released=%s down=%s",
         slot, raw_x, raw_y, x, y, pressed, released, down)
    if self._push is not None:
      self._push(x, y, slot, pressed, released, down, t)

  def _to_logical(self, raw_x: float, raw_y: float) -> tuple[float, float]:
    if self._display_w <= 0 or self._display_h <= 0:
      return 0.0, 0.0
    dx = (raw_x - self._x_min) / max(1.0, self._x_max - self._x_min) * self._display_w
    dy = (raw_y - self._y_min) / max(1.0, self._y_max - self._y_min) * self._display_h
    # 显示器像素 -> 窗口像素 -> 逻辑坐标
    dx -= self._win_x + self._offset[0]
    dy -= self._win_y + self._offset[1]
    if self._scale != 1.0:
      dx /= self._scale
      dy /= self._scale
    return dx, dy
