import pyray as rl
import pytest

from openpilot.system.hardware import PC
from openpilot.system.ui.lib.application import MouseState

pytestmark = pytest.mark.skipif(not PC, reason="PC 端鼠标/evdev 代理逻辑")


@pytest.fixture(autouse=True)
def _no_real_evdev(monkeypatch):
  """测试不碰真实 /dev/input：是否探测到触摸屏取决于跑测试的机器和权限。"""

  class _Missing:
    def __init__(self, *_args, **_kwargs):
      raise RuntimeError("no touchscreen device found")

  monkeypatch.setattr("openpilot.system.ui.lib.application.EvdevTouch", _Missing)


class _FakeEvdev:
  """假的 evdev 后端，只记录调用并模拟手指按下状态。"""

  def __init__(self):
    self.touch_active = False
    self.started = False
    self.stopped = False
    self.geometry: tuple[int, int, int, int] | None = None
    self.transform: tuple[float, tuple[float, float]] | None = None

  def start(self):
    self.started = True

  def stop(self):
    self.stopped = True

  def set_geometry(self, w, h, x, y):
    self.geometry = (w, h, x, y)

  def set_transform(self, scale, offset):
    self.transform = (scale, offset)


def _patch_mouse(monkeypatch, state: dict):
  monkeypatch.setattr(rl, "is_mouse_button_down", lambda button: bool(state["down"]) if button == 0 else False)
  monkeypatch.setattr(rl, "get_mouse_position", lambda: rl.Vector2(state["x"], state["y"]))
  monkeypatch.setattr(rl, "get_touch_position", lambda _slot: rl.Vector2(state["x"], state["y"]))
  monkeypatch.setattr(rl, "get_monitor_width", lambda _monitor: 1920)
  monkeypatch.setattr(rl, "get_monitor_height", lambda _monitor: 1080)
  monkeypatch.setattr(rl, "is_window_fullscreen", lambda: False)
  monkeypatch.setattr(rl, "get_window_position", lambda: rl.Vector2(100, 50))


def _new_state() -> MouseState:
  state = MouseState(2.0, (0.0, 0.0))
  state._evdev = _FakeEvdev()
  return state


def test_mouse_proxy_emits_press_drag_and_release(monkeypatch):
  state = {"down": False, "x": 10.0, "y": 20.0}
  _patch_mouse(monkeypatch, state)
  mouse = _new_state()

  state["down"] = True
  mouse._handle_mouse_event()
  events = mouse.get_events()
  assert len(events) == 1
  assert events[0].slot == 0
  assert events[0].left_pressed and events[0].left_down
  # get_mouse_position() 已经是逻辑坐标，不能再除一次缩放
  assert (events[0].pos.x, events[0].pos.y) == (10.0, 20.0)

  state["x"] = 40.0
  mouse._handle_mouse_event()
  events = mouse.get_events()
  assert len(events) == 1
  assert (events[0].left_pressed, events[0].left_released, events[0].left_down) == (False, False, True)
  assert events[0].pos.x == 40.0

  state["down"] = False
  mouse._handle_mouse_event()
  events = mouse.get_events()
  assert len(events) == 1
  assert (events[0].left_pressed, events[0].left_released, events[0].left_down) == (False, True, False)


def test_mouse_proxy_is_silent_while_idle(monkeypatch):
  state = {"down": False, "x": 10.0, "y": 20.0}
  _patch_mouse(monkeypatch, state)
  mouse = _new_state()

  for _ in range(3):
    mouse._handle_mouse_event()
  assert mouse.get_events() == []


def test_emulated_pointer_events_are_dropped_during_touch(monkeypatch):
  """X11/Wayland 常把触摸仿真成指针，手指按下期间的鼠标事件必须丢弃。"""
  state = {"down": False, "x": 5.0, "y": 5.0}
  _patch_mouse(monkeypatch, state)
  mouse = _new_state()
  assert mouse._evdev is not None

  # 手指按下 + 系统同时上报鼠标按下/移动
  mouse._evdev.touch_active = True
  state["down"] = True
  mouse._handle_mouse_event()
  state["x"] = 30.0
  mouse._handle_mouse_event()
  assert mouse.get_events() == []

  # 手指抬起、仿真出来的鼠标释放随后到达：同样丢弃
  mouse._evdev.touch_active = False
  state["down"] = False
  mouse._handle_mouse_event()
  assert mouse.get_events() == []

  # 之后物理鼠标恢复正常
  state["down"] = True
  mouse._handle_mouse_event()
  events = mouse.get_events()
  assert len(events) == 1
  assert events[0].left_pressed
  assert events[0].pos.x == 30.0


def test_evdev_geometry_follows_window_placement(monkeypatch):
  state = {"down": False, "x": 0.0, "y": 0.0}
  _patch_mouse(monkeypatch, state)
  mouse = _new_state()

  mouse._handle_mouse_event()
  assert mouse._evdev is not None
  assert mouse._evdev.geometry == (1920, 1080, 100, 50)

  # 全屏时窗口铺满显示器，只剩居中黑边偏移
  monkeypatch.setattr(rl, "is_window_fullscreen", lambda: True)
  mouse._handle_mouse_event()
  assert mouse._evdev.geometry == (1920, 1080, 0, 0)


def test_start_and_stop_drive_the_evdev_backend(monkeypatch):
  state = {"down": False, "x": 0.0, "y": 0.0}
  _patch_mouse(monkeypatch, state)
  mouse = _new_state()

  mouse.start()
  assert mouse._evdev is not None
  assert mouse._evdev.started
  assert mouse._evdev.geometry == (1920, 1080, 100, 50)

  mouse.stop()
  assert mouse._evdev is not None
  assert mouse._evdev.stopped


def test_raylib_fallback_ignores_right_button(monkeypatch):
  """没有 evdev 时退回 raylib 鼠标：slot 1 实际是右键，不能当成第二根手指。"""
  state = {"down": False, "x": 10.0, "y": 20.0}
  _patch_mouse(monkeypatch, state)
  mouse = MouseState(1.0, (0.0, 0.0))
  assert mouse._evdev is None

  # 只有右键按下：不应产生任何事件（之前会往 (0,0) 注入 slot 1 的假触摸）
  monkeypatch.setattr(rl, "is_mouse_button_down", lambda button: button == 1)
  mouse._handle_mouse_event()
  assert mouse.get_events() == []

  monkeypatch.setattr(rl, "is_mouse_button_down", lambda button: button == 0)
  mouse._handle_mouse_event()
  events = mouse.get_events()
  assert [e.slot for e in events] == [0]
  assert events[0].left_pressed


def test_raylib_fallback_uses_scaled_mouse_position(monkeypatch):
  """桌面兜底直接用 get_mouse_position()（已按缩放换算），不能再除一次 _scale。"""
  state = {"down": True, "x": 120.0, "y": 60.0}
  _patch_mouse(monkeypatch, state)
  mouse = MouseState(2.0, (0.0, 0.0))
  assert mouse._evdev is None

  monkeypatch.setattr(rl, "get_touch_position", lambda _slot: rl.Vector2(9999, 9999))
  mouse._handle_mouse_event()
  events = mouse.get_events()
  assert len(events) == 1
  assert (events[0].pos.x, events[0].pos.y) == (120.0, 60.0)
