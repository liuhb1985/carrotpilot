import errno
import glob
import os

import pytest

from openpilot.system.ui.lib.evdev_touch import (
  ABS_MT_POSITION_X,
  ABS_MT_POSITION_Y,
  ABS_MT_SLOT,
  ABS_MT_TRACKING_ID,
  ABS_X,
  ABS_Y,
  BTN_TOUCH,
  EV_ABS,
  EV_KEY,
  EV_SYN,
  INPUT_EVENT,
  EvdevTouch,
)


def _event(etype: int, code: int, value: int, t: float = 0.0) -> bytes:
  sec = int(t)
  usec = int(round((t - sec) * 1e6))
  return INPUT_EVENT.pack(sec, usec, etype, code, value)


def _syn(t: float) -> bytes:
  return _event(EV_SYN, 0, 0, t)


def _new_device(mt: bool, scale: float = 1.0, offset: tuple[float, float] = (0.0, 0.0),
                display: tuple[int, int] = (1920, 1080), win: tuple[int, int] = (0, 0),
                axis_max: tuple[int, int] = (4095, 4095)):
  events: list[tuple] = []
  dev = EvdevTouch.__new__(EvdevTouch)
  dev._init_state(scale, offset, 2, lambda *args: events.append(args))
  dev._x_min, dev._x_max = 0, axis_max[0]
  dev._y_min, dev._y_max = 0, axis_max[1]
  dev._mt = mt
  dev.set_geometry(display[0], display[1], win[0], win[1])
  return dev, events


def test_mt_press_drag_release_emits_one_event_per_frame():
  dev, events = _new_device(mt=True)

  # 按下：TRACKING_ID 后跟坐标，SYN_REPORT 时才回调
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 7) +
           _event(EV_ABS, ABS_MT_POSITION_X, 0) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 0) + _syn(0.0))
  assert len(events) == 1
  x, y, slot, pressed, released, down, _t = events[0]
  assert (slot, pressed, released, down) == (0, True, False, True)
  assert (x, y) == pytest.approx((0.0, 0.0))

  dev.feed(_event(EV_ABS, ABS_MT_POSITION_X, 2048) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 1080) + _syn(0.01))
  assert len(events) == 2
  x, y, _slot, pressed, released, down, _t = events[1]
  assert (pressed, released, down) == (False, False, True)
  assert x == pytest.approx(1920 * 2048 / 4095)
  assert y == pytest.approx(1080 * 1080 / 4095)

  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, -1) + _syn(0.02))
  assert len(events) == 3
  _x, _y, _slot, pressed, released, down, _t = events[2]
  assert (pressed, released, down) == (False, True, False)
  assert not dev.touch_active


def test_motion_is_coalesced_per_syn_frame():
  dev, events = _new_device(mt=True)
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 100) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 100) + _syn(0.0))
  events.clear()

  # 一帧内的多次坐标更新只在 SYN_REPORT 之后产生一个事件
  dev.feed(_event(EV_ABS, ABS_MT_POSITION_X, 200) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 200) +
           _event(EV_ABS, ABS_MT_POSITION_X, 300) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 300) + _syn(0.01))
  assert len(events) == 1
  assert events[0][0] == pytest.approx(1920 * 300 / 4095)


def test_repeated_identical_payload_is_deduped():
  dev, events = _new_device(mt=True)
  press = (_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 500) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 500) + _syn(0.0))
  dev.feed(press)
  assert len(events) == 1

  # 按下后的第一个空 SYN 帧补一条移动事件，之后坐标状态都没变就不再重复回调
  dev.feed(_syn(0.01))
  assert len(events) == 2
  assert events[1][3] is False and events[1][5] is True
  dev.feed(_syn(0.02))
  dev.feed(_syn(0.03))
  assert len(events) == 2


def test_second_slot_is_reported_separately():
  dev, events = _new_device(mt=True)
  dev.feed(_event(EV_ABS, ABS_MT_SLOT, 1) +
           _event(EV_ABS, ABS_MT_TRACKING_ID, 9) +
           _event(EV_ABS, ABS_MT_POSITION_X, 4095) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 4095) + _syn(0.0))
  assert len(events) == 1
  x, y, slot, _pressed, _released, down, _t = events[0]
  assert slot == 1
  assert down
  assert (x, y) == pytest.approx((1920.0, 1080.0))
  assert dev.touch_active


def test_single_touch_protocol_uses_btn_touch():
  dev, events = _new_device(mt=False)
  dev.feed(_event(EV_KEY, BTN_TOUCH, 1) +
           _event(EV_ABS, ABS_X, 2048) +
           _event(EV_ABS, ABS_Y, 2048) + _syn(0.0))
  assert len(events) == 1
  x, y, _slot, pressed, _released, down, _t = events[0]
  assert pressed and down
  assert (x, y) == pytest.approx((1920 * 2048 / 4095, 1080 * 2048 / 4095))

  dev.feed(_event(EV_KEY, BTN_TOUCH, 0) + _syn(0.01))
  assert len(events) == 2
  assert events[1][4]  # released
  assert not dev.touch_active


def test_mt_without_tracking_id_falls_back_to_btn_touch():
  dev, events = _new_device(mt=True)
  dev.feed(_event(EV_KEY, BTN_TOUCH, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 4095) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 0) + _syn(0.0))
  assert len(events) == 1
  assert events[0][3]  # pressed
  assert events[0][0] == pytest.approx(1920.0)


def test_window_offset_and_scale_are_applied():
  # 窗口模式：窗口位于 (100, 50)，逻辑坐标 = (显示器像素 - 窗口位置) / 缩放
  dev, events = _new_device(mt=True, scale=2.0, win=(100, 50))
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 4095) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 4095) + _syn(0.0))
  x, y = events[0][0], events[0][1]
  assert x == pytest.approx((1920 - 100) / 2.0)
  assert y == pytest.approx((1080 - 50) / 2.0)


def test_letterbox_offset_is_applied():
  # 全屏黑边：显示器 1920x1080，画布缩放后居中，偏移 (120, 0)
  dev, events = _new_device(mt=True, scale=0.5, offset=(120.0, 0.0))
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 4095) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 0) + _syn(0.0))
  x, y = events[0][0], events[0][1]
  assert x == pytest.approx((1920 - 120) / 0.5)
  assert y == pytest.approx(0.0)


def test_axis_minimum_is_subtracted():
  dev, events = _new_device(mt=True)
  dev._x_min = 1000
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 4095) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 4095) + _syn(0.0))
  assert events[0][0] == pytest.approx(1920.0)


def test_no_geometry_yields_origin_instead_of_garbage():
  dev, events = _new_device(mt=True)
  dev._display_w = 0.0
  dev._display_h = 0.0
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 1234) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 5678) + _syn(0.0))
  assert (events[0][0], events[0][1]) == (0.0, 0.0)


def test_kernel_timestamps_keep_relative_spacing():
  dev, events = _new_device(mt=True)
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 0) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 0) + _syn(100.0))
  dev.feed(_event(EV_ABS, ABS_MT_POSITION_X, 100) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 100) + _syn(100.025))

  # 同一批读出的事件必须保留内核的 25ms 间隔，否则滑动速度会算成天文数字
  assert events[1][6] - events[0][6] == pytest.approx(0.025, abs=1e-6)


def test_release_without_press_is_ignored():
  dev, events = _new_device(mt=True)
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, -1) + _syn(0.0))
  assert events == []


def test_press_without_position_events_reuses_last_coords():
  """内核只上报变化的轴：同一行换个按钮点击时 Y 不变，按下帧可能没有坐标事件。"""
  dev, events = _new_device(mt=True)
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 4095) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 2047) + _syn(0.0))
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, -1) + _syn(0.01))

  # 第二次点击：只有 X 变化，Y 与上次相同
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 2) +
           _event(EV_ABS, ABS_MT_POSITION_X, 1000) + _syn(0.02))
  press = events[-1]
  assert (press[3], press[4], press[5]) == (True, False, True)
  assert press[0] == pytest.approx(1920 * 1000 / 4095)
  assert press[1] == pytest.approx(1080 * 2047 / 4095)


def test_repeat_tap_at_same_spot_is_not_lost():
  dev, events = _new_device(mt=True)
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 1) +
           _event(EV_ABS, ABS_MT_POSITION_X, 2048) +
           _event(EV_ABS, ABS_MT_POSITION_Y, 2048) + _syn(0.0))
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, -1) + _syn(0.01))
  assert (events[-1][3], events[-1][4]) == (False, True)

  # 同一位置再点一次：内核不会再报坐标，按下必须照样产生
  dev.feed(_event(EV_ABS, ABS_MT_TRACKING_ID, 2) + _syn(0.02))
  assert len(events) == 3
  press = events[-1]
  assert (press[3], press[4], press[5]) == (True, False, True)
  assert (press[0], press[1]) == pytest.approx((2048 / 4095 * 1920, 2048 / 4095 * 1080))


def test_probe_reports_permission_denied(monkeypatch):
  # 普通用户读不到 /dev/input/event* 时必须能被识别成"权限不足"，
  # 否则现场只会看到"没有触摸设备"，误以为设备不存在
  def deny(*_args, **_kwargs):
    raise PermissionError(errno.EACCES, "Permission denied")

  monkeypatch.setattr(os, "open", deny)
  matched, problem, denied = EvdevTouch._probe_touch("/dev/input/event13")
  assert matched is False
  assert denied is True
  assert problem == "/dev/input/event13"


def test_discover_device_surfaces_permission_hint(monkeypatch):
  def deny(*_args, **_kwargs):
    raise PermissionError(errno.EACCES, "Permission denied")

  monkeypatch.delenv("TOUCH_DEVICE", raising=False)
  monkeypatch.setattr(glob, "glob", lambda _pattern: ["/dev/input/event13", "/dev/input/event14"])
  monkeypatch.setattr(os, "open", deny)

  with pytest.raises(RuntimeError) as err:
    EvdevTouch._discover_device()
  msg = str(err.value)
  assert "2 个输入设备无读权限" in msg
  assert "udev" in msg
