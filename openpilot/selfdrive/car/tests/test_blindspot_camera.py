from types import SimpleNamespace

import pytest

from openpilot.selfdrive.car.blindspot_camera import (
  CAMERA_BLINDSPOT_TIMEOUT_S,
  camera_blindspot_state,
)


def blind_spot(left_blind=False, right_blind=False, left_valid=True, right_valid=True, detection=True):
  return SimpleNamespace(leftBlind=left_blind, rightBlind=right_blind,
                         leftValid=left_valid, rightValid=right_valid, detectionEnabled=detection)


def test_fresh_valid_detection_is_merged():
  message = blind_spot(left_blind=True, right_blind=True)
  assert camera_blindspot_state(message, 100.0, 100.1) == (True, True)


def test_sides_are_independent():
  assert camera_blindspot_state(blind_spot(left_blind=True), 100.0, 100.1) == (True, False)
  assert camera_blindspot_state(blind_spot(right_blind=True), 100.0, 100.1) == (False, True)


@pytest.mark.parametrize("side", ["left", "right"])
def test_invalid_side_is_not_merged(side):
  # 相机掉线后该侧保留的旧检测不能被当作 BSD
  message = blind_spot(**{f"{side}_blind": True, f"{side}_valid": False})
  assert camera_blindspot_state(message, 100.0, 100.1) == (False, False)


def test_mirror_only_mode_is_not_merged():
  # 未加载模型（纯电子后视镜）时 lane_safe 的初始状态不能触发 BSD
  message = blind_spot(left_blind=True, right_blind=True, detection=False)
  assert camera_blindspot_state(message, 100.0, 100.1) == (False, False)


def test_stale_message_is_not_merged():
  message = blind_spot(left_blind=True)
  assert camera_blindspot_state(message, 100.0, 100.0 + CAMERA_BLINDSPOT_TIMEOUT_S) == (True, False)
  assert camera_blindspot_state(message, 100.0, 100.0 + CAMERA_BLINDSPOT_TIMEOUT_S + 1e-3) == (False, False)


def test_missing_message_is_ignored():
  assert camera_blindspot_state(None, 0.0, 100.0) == (False, False)
  assert camera_blindspot_state(blind_spot(left_blind=True), 0.0, 100.0) == (False, False)


def test_out_of_order_time_is_ignored():
  assert camera_blindspot_state(blind_spot(left_blind=True), 100.0, 99.0) == (False, False)
