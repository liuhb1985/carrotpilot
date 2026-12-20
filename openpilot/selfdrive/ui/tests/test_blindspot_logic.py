"""盲区后视镜显隐逻辑单测（无需 raylib / 摄像头）。"""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.cereal import car

REVERSE = car.CarState.GearShifter.reverse


def _load_logic_module():
  source = Path(__file__).parents[1] / 'onroad' / 'blindspot_logic.py'
  spec = importlib.util.spec_from_file_location('_blindspot_logic_under_test', source)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


@pytest.fixture
def logic():
  return _load_logic_module()


class FakeSM:
  def __init__(self, car_state=None, carrot=None, blind=None):
    self._messages = {}
    self.alive = {'carState': car_state is not None,
                  'carrotMan': carrot is not None,
                  'blindSpot': blind is not None}
    if car_state is not None:
      self._messages['carState'] = car_state
    if carrot is not None:
      self._messages['carrotMan'] = carrot
    if blind is not None:
      self._messages['blindSpot'] = blind

  def __getitem__(self, key):
    return self._messages[key]


def _cs(left=False, right=False, gear=None):
  return SimpleNamespace(leftBlinker=left, rightBlinker=right,
                         gearShifter=gear if gear is not None else car.CarState.GearShifter.drive)


def test_mirror_request_follows_blinkers(logic):
  assert logic.mirror_request(FakeSM(_cs(left=True))) == (True, False)
  assert logic.mirror_request(FakeSM(_cs(right=True))) == (False, True)
  assert logic.mirror_request(FakeSM(_cs())) == (False, False)


def test_mirror_request_shows_both_in_reverse(logic):
  sm = FakeSM(_cs(gear=REVERSE))
  assert logic.mirror_request(sm) == (True, True)


def test_mirror_request_accepts_carrot_turn_hints(logic):
  sm = FakeSM(_cs(), carrot=SimpleNamespace(atcType='turn left'))
  assert logic.mirror_request(sm) == (True, False)
  sm = FakeSM(_cs(), carrot=SimpleNamespace(atcType='fork right'))
  assert logic.mirror_request(sm) == (False, True)


def test_mirror_hidden_without_car_state(logic):
  assert logic.mirror_request(FakeSM()) == (False, False)


def test_blinker_hold_keeps_mirror_after_blinker_released(logic):
  hold = logic.BlinkerHold(hold_s=0.5)
  assert hold.update(True, False, 10.0) == (True, False)
  # 转向灯已熄灭，但仍在保持窗口内
  assert hold.update(False, False, 10.2) == (True, False)
  # 超出保持窗口后隐藏
  assert hold.update(False, False, 10.6) == (False, False)


def test_blinker_hold_does_not_keep_other_side(logic):
  hold = logic.BlinkerHold(hold_s=0.5)
  hold.update(True, False, 0.0)
  assert hold.update(False, True, 0.1) == (True, True)
  assert hold.update(False, False, 1.0) == (False, False)


def test_read_blind_flags(logic):
  sm = FakeSM(_cs(), blind=SimpleNamespace(leftBlind=True, rightBlind=False))
  assert logic.read_blind_flags(sm) == (True, False)
  assert logic.read_blind_flags(FakeSM(_cs())) == (False, False)
