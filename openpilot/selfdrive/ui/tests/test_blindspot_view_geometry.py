"""盲区画中画布局/绘制单测（stub 掉 raylib 与 CameraView）。"""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest


class FakeCameraView:
  instances = []

  def __init__(self, name, stream_type):
    self.name = name
    self.stream_type = stream_type
    self.render_calls = []
    self.closed = False
    self.corner_radius = 0.0
    FakeCameraView.instances.append(self)

  def set_corner_radius(self, radius):
    self.corner_radius = radius

  def render(self, rect):
    self.render_calls.append(rect)

  def close(self):
    self.closed = True


class FakeRaylib(SimpleNamespace):
  def __init__(self):
    super().__init__()
    self.rects_drawn = []
    self.Rectangle = lambda x, y, w, h: SimpleNamespace(x=x, y=y, width=w, height=h)
    self.Color = lambda r, g, b, a=255: (r, g, b, a)
    self.draw_rectangle_lines_ex = lambda rect, thick, color: self.rects_drawn.append((rect, thick, color))


@pytest.fixture
def view_env(monkeypatch):
  FakeCameraView.instances = []
  fake_rl = FakeRaylib()
  fake_text = SimpleNamespace(draw_text_ui_style=lambda *a, **k: None)

  monkeypatch.setitem(sys.modules, 'pyray', fake_rl)
  monkeypatch.setitem(sys.modules, 'openpilot.selfdrive.ui.onroad.cameraview',
                      SimpleNamespace(CameraView=FakeCameraView))
  monkeypatch.setitem(sys.modules, 'openpilot.system.ui.lib.text_draw', fake_text)

  source = Path(__file__).parents[1] / 'onroad' / 'blindspot_view.py'
  spec = importlib.util.spec_from_file_location('_blindspot_view_under_test', source)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module, fake_rl


def test_single_pip_is_always_top_left(view_env):
  module, _ = view_env
  mirror = module.BlindSpotMirror(FakeCameraView)
  rect = SimpleNamespace(x=30, y=30, width=1920, height=1080)

  for left_visible, right_visible in ((True, False), (False, True)):
    mirror.left_visible = left_visible
    mirror.right_visible = right_visible
    primary, secondary = mirror._pip_rects(rect)

    assert primary.x == pytest.approx(rect.x + module.PIP_MARGIN)
    assert primary.y == pytest.approx(rect.y + module.PIP_MARGIN)
    assert secondary is None


def test_dual_pip_is_side_by_side_on_left(view_env):
  module, _ = view_env
  mirror = module.BlindSpotMirror(FakeCameraView)
  rect = SimpleNamespace(x=30, y=30, width=1920, height=1080)

  mirror.left_visible = True
  mirror.right_visible = True
  primary, secondary = mirror._pip_rects(rect)

  assert primary.x == pytest.approx(rect.x + module.PIP_MARGIN)
  assert secondary.x == pytest.approx(primary.x + primary.width + module.PIP_MARGIN)
  assert primary.y == secondary.y == pytest.approx(rect.y + module.PIP_MARGIN)
  assert primary.width == pytest.approx(secondary.width)


def test_right_blinker_renders_on_left(view_env):
  module, _ = view_env
  mirror = module.BlindSpotMirror(FakeCameraView)
  rect = SimpleNamespace(x=0, y=0, width=1920, height=1080)

  mirror.left_visible = False
  mirror.right_visible = True
  mirror.render(rect)

  left, right = FakeCameraView.instances
  assert len(left.render_calls) == 0
  assert len(right.render_calls) == 1
  assert right.render_calls[0].x == pytest.approx(module.PIP_MARGIN)


def test_reverse_renders_both_side_by_side(view_env):
  module, _ = view_env
  mirror = module.BlindSpotMirror(FakeCameraView)
  rect = SimpleNamespace(x=0, y=0, width=1920, height=1080)

  mirror.left_visible = True
  mirror.right_visible = True
  mirror.render(rect)

  left, right = FakeCameraView.instances
  assert len(left.render_calls) == 1
  assert len(right.render_calls) == 1
  assert right.render_calls[0].x > left.render_calls[0].x
  assert right.render_calls[0].y == pytest.approx(left.render_calls[0].y)


def test_no_border_or_bsd_label_is_drawn(view_env):
  module, fake_rl = view_env
  mirror = module.BlindSpotMirror(FakeCameraView)
  rect = SimpleNamespace(x=0, y=0, width=1000, height=600)

  mirror.right_visible = True
  mirror.right_blind = True
  mirror.render(rect)

  # 无边框、无 BSD 文字
  assert fake_rl.rects_drawn == []


def test_corner_radius_is_applied_to_both_views(view_env):
  module, _ = view_env
  mirror = module.BlindSpotMirror(FakeCameraView)

  for view in (mirror.left, mirror.right):
    assert view.corner_radius == module.PIP_CORNER_RADIUS


def test_close_releases_both_views(view_env):
  module, _ = view_env
  mirror = module.BlindSpotMirror(FakeCameraView)
  mirror.close()

  assert all(v.closed for v in FakeCameraView.instances)
