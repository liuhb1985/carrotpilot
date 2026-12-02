from types import SimpleNamespace

import pytest

from openpilot.selfdrive.carrot.radar.radarcan import (
  RADAR_TO_CAMERA_M,
  _apply_vision_speed,
)


def point(d_rel, v_rel=0.0, v_lead=20.0):
  return SimpleNamespace(dRel=d_rel, vRel=v_rel, vLead=v_lead)


def model(d_rel=None, v_rel=0.0, prob=0.9):
  if d_rel is None:
    return None
  return SimpleNamespace(leadsV3=[SimpleNamespace(prob=prob, x=[d_rel + RADAR_TO_CAMERA_M], v=[v_rel])])


def test_matched_vision_lead_supplies_relative_speed():
  tracker = point(40.0)
  result = SimpleNamespace(points=[tracker])

  _apply_vision_speed(result, model(40.0, v_rel=3.5), v_ego=25.0)

  assert tracker.vRel == pytest.approx(3.5)
  assert tracker.vLead == pytest.approx(28.5)


def test_unmatched_distance_keeps_pseudo_velocity():
  tracker = point(40.0, v_rel=-2.0, v_lead=23.0)
  result = SimpleNamespace(points=[tracker])

  _apply_vision_speed(result, model(90.0, v_rel=3.5), v_ego=25.0)

  assert tracker.vRel == pytest.approx(-2.0)
  assert tracker.vLead == pytest.approx(23.0)


@pytest.mark.parametrize("lead", [
  None,
  model(40.0, prob=0.2),
  SimpleNamespace(leadsV3=[]),
  SimpleNamespace(leadsV3=[SimpleNamespace(prob=0.9, x=[], v=[1.0])]),
  SimpleNamespace(leadsV3=[SimpleNamespace(prob=float("nan"), x=[41.5], v=[1.0])]),
])
def test_unusable_vision_leaves_points_alone(lead):
  tracker = point(40.0, v_rel=-1.0, v_lead=24.0)
  result = SimpleNamespace(points=[tracker])

  _apply_vision_speed(result, lead, v_ego=25.0)

  assert tracker.vRel == pytest.approx(-1.0)
  assert tracker.vLead == pytest.approx(24.0)


def test_missing_result_is_tolerated():
  _apply_vision_speed(None, model(40.0, v_rel=1.0), v_ego=25.0)
