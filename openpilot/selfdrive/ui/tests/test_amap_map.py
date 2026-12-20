"""Tests for the phone-cast navigation window (pure logic only, no raylib)."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ui.onroad.amap_map import (
  CAST_FORMAT_JPEG,
  CAST_FORMAT_PNG,
  MIN_WINDOW_SIZE,
  AmapMapSettings,
  auto_window_size,
  clamp_position,
  corner_window,
  effective_offset,
  fit_rect,
  read_amap_settings,
  read_cast_frame,
)


class _FakeParams:
  def __init__(self, values=None):
    self.values = dict(values or {})

  def get(self, key):
    return self.values.get(key)


class _BrokenParams:
  def get(self, key):
    raise RuntimeError("params unavailable")


class _FakeSubMaster:
  def __init__(self, services=None):
    self._services = dict(services or {})
    self.updated = {name: True for name in self._services}

  def __getitem__(self, key):
    return self._services[key]


def _media(kind="render", name="map_main", fmt=CAST_FORMAT_JPEG, present=True,
           seq=7, payload=b"\xff\xd8jpegdata\xff\xd9" * 8):
  return SimpleNamespace(kind=kind, name=name, formatOrReason=fmt, present=present,
                          sequence=seq, payload=payload)


# -- settings ---------------------------------------------------------------

def test_read_amap_settings_defaults():
  settings = read_amap_settings(_FakeParams())
  assert settings == AmapMapSettings()
  assert settings.enabled is True
  assert settings.size == 0
  assert settings.corner == 1          # 默认右下角
  assert settings.opacity == 100   # 默认不透明
  assert settings.margin == 18
  assert settings.bottom_reserve == -1


def test_read_amap_settings_overrides_and_clamps():
  settings = read_amap_settings(_FakeParams({
    "AmapMapEnabled": False,
    "AmapMapSize": 900,
    "AmapMapCorner": 9,
    "AmapMapOpacity": 0,
    "AmapMapMargin": -5,
    "AmapMapBottomReserve": 5000,
  }))
  assert settings.enabled is False
  assert settings.size == 480
  assert settings.corner == 3
  assert settings.opacity == 10        # 不允许全透明
  assert settings.margin == 0
  assert settings.bottom_reserve == 2000


def test_read_amap_settings_survives_broken_params():
  settings = read_amap_settings(_BrokenParams())
  assert settings == AmapMapSettings()


def test_read_amap_settings_keeps_drag_offset():
  settings = read_amap_settings(_FakeParams({"AmapMapOffsetX": 120, "AmapMapOffsetY": -40}))
  assert (settings.offset_x, settings.offset_y) == (120, -40)
  # 失效/越界的偏移量会被钳制，不会把窗口拖出屏幕
  broken = read_amap_settings(_FakeParams({"AmapMapOffsetX": 99999}))
  assert broken.offset_x == 4000


# -- dragging ---------------------------------------------------------------

def test_effective_offset_is_dropped_when_corner_changed():
  # 老版本在左下角(0)拖出的偏移，切换默认到右下角(1)后应作废
  assert effective_offset(900, -500, offset_corner=0, corner=1) == (0, 0)
  assert effective_offset(900, -500, offset_corner=1, corner=1) == (900, -500)
  # -1 = 老版本没记录角落（默认左下角 0），换到右下角(1)后同样作废
  assert effective_offset(900, -500, offset_corner=-1, corner=1) == (0, 0)
  assert effective_offset(30, -10, offset_corner=-1, corner=0) == (30, -10)


def test_clamp_position_keeps_window_inside():
  x, y = clamp_position(-50, 2000, 300, 200, 0, 0, 2160, 1080)
  assert (x, y) == (0.0, 880.0)
  x, y = clamp_position(100, 100, 300, 200, 0, 0, 2160, 1080)
  assert (x, y) == (100.0, 100.0)


def test_clamp_position_tiny_outer_rect():
  # outer smaller than the window: pinned to the top-left, never negative
  x, y = clamp_position(50, 50, 300, 200, 0, 0, 100, 60)
  assert (x, y) == (0.0, 0.0)


# -- window placement -------------------------------------------------------

def test_auto_window_size_uses_short_side_and_clamps():
  assert auto_window_size(2160, 1080) == 324
  assert auto_window_size(536, 240) == 72
  assert auto_window_size(200, 100) == MIN_WINDOW_SIZE
  assert auto_window_size(4000, 4000) == 480


@pytest.mark.parametrize("corner,expected", [
  (0, (18.0, 738.0)),
  (1, (1818.0, 738.0)),
  (2, (18.0, 18.0)),
  (3, (1818.0, 18.0)),
])
def test_corner_window_positions(corner, expected):
  x, y, width, height = corner_window(0, 0, 2160, 1080, corner, 18, 324)
  assert (x, y) == pytest.approx(expected)
  assert (width, height) == pytest.approx((324.0, 324.0))


def test_corner_window_respects_bottom_reserve():
  x, y, _, _ = corner_window(0, 0, 2160, 1080, 0, 18, 324, bottom_reserve=500)
  assert (x, y) == pytest.approx((18.0, 238.0))


def test_corner_window_never_leaves_outer_rect():
  x, y, width, height = corner_window(0, 0, 100, 60, 0, 18, 300)
  assert width <= 100 and height <= 60
  assert x >= 0 and y >= 0
  assert x + width <= 100 and y + height <= 60


def test_corner_window_matches_cast_aspect():
  x, y, width, height = corner_window(0, 0, 2160, 1080, 0, 18, 324, aspect=720.0 / 324.0)
  assert width == pytest.approx(324.0)
  assert height == pytest.approx(324.0 * 324.0 / 720.0)
  assert y == pytest.approx(1080 - 18 - height)


def test_corner_window_clamps_tall_aspect_to_available_height():
  _, _, width, height = corner_window(0, 0, 1080, 200, 2, 10, 300, aspect=0.5)
  assert height <= 180.0 + 1e-6
  assert width == pytest.approx(height * 0.5)


def test_corner_window_does_not_escape_on_huge_reserve():
  x, y, width, height = corner_window(0, 0, 2160, 1080, 0, 18, 324, bottom_reserve=5000)
  assert y >= 18
  assert y + height <= 1080


# -- cast frame -------------------------------------------------------------

def test_read_cast_frame_accepts_map_main_jpeg():
  frame = read_cast_frame(_FakeSubMaster({"carrotNaviMedia": _media()}))
  assert frame is not None
  payload, fmt, seq = frame
  assert payload.startswith(b"\xff\xd8")
  assert fmt == CAST_FORMAT_JPEG
  assert seq == 7


def test_read_cast_frame_accepts_png():
  frame = read_cast_frame(_FakeSubMaster({"carrotNaviMedia": _media(fmt=CAST_FORMAT_PNG)}))
  assert frame is not None and frame[1] == CAST_FORMAT_PNG


def test_read_cast_frame_rejects_unusable_frames():
  assert read_cast_frame(_FakeSubMaster({"carrotNaviMedia": _media(present=False)})) is None
  assert read_cast_frame(_FakeSubMaster({"carrotNaviMedia": _media(name="tbt_next")})) is None
  # 3 = Annex-B H264: raylib cannot decode it
  assert read_cast_frame(_FakeSubMaster({"carrotNaviMedia": _media(fmt=3)})) is None
  assert read_cast_frame(_FakeSubMaster({"carrotNaviMedia": _media(payload=b"\xff\xd8tiny")})) is None
  assert read_cast_frame(_FakeSubMaster({})) is None


# -- aspect fit -------------------------------------------------------------

def test_fit_rect_letterboxes_portrait_into_square():
  x, y, width, height = fit_rect(0.0, 0.0, 324.0, 324.0, 540.0, 1200.0)
  assert height == pytest.approx(324.0)
  assert width == pytest.approx(540.0 * 324.0 / 1200.0)
  assert x == pytest.approx((324.0 - width) * 0.5)
  assert y == pytest.approx(0.0)


def test_fit_rect_letterboxes_landscape_into_square():
  x, y, width, height = fit_rect(10.0, 20.0, 324.0, 324.0, 1200.0, 540.0)
  assert width == pytest.approx(324.0)
  assert height == pytest.approx(540.0 * 324.0 / 1200.0)
  assert (x, y) == pytest.approx((10.0, 20.0 + (324.0 - height) * 0.5))


def test_fit_rect_degenerate_inputs_fall_back_to_outer():
  assert fit_rect(1.0, 2.0, 30.0, 40.0, 0.0, 0.0) == (1.0, 2.0, 30.0, 40.0)
