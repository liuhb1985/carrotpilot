import math
from types import SimpleNamespace

import pytest

from opendbc.car.honda.radar_interface import HudRadarFilter, RadarInterface, hud_to_drel
from opendbc.car.honda.values import CAR


class FakeCanParser:
  """Minimal CANParser stand-in so the HUD radar path can be driven directly."""

  def __init__(self, values, updated=True):
    self.vl = {0x39F: values}
    self.can_valid = True
    self.updated = updated

  def update(self, can_packets):
    return [0x39F] if self.updated else []


def _bosch_radar():
  CP = SimpleNamespace(
    carFingerprint=CAR.HONDA_CIVIC_BOSCH,
    radarUnavailable=False,
    radarDelay=0.0,
  )
  radar = RadarInterface(CP)
  radar.hud_radar_scale = 0.0
  radar.hud_radar_filter = False
  return radar


@pytest.mark.parametrize("v_ego", [0.0, 5.0, 15.0, 30.0])
def test_hud_mapping_is_finite_and_monotonic(v_ego):
  distances = [hud_to_drel(hud, v_ego) for hud in range(0, 256, 5)]
  assert all(math.isfinite(d) and d >= 0.0 for d in distances)
  assert all(b >= a for a, b in zip(distances, distances[1:], strict=False))


def test_hud_filter_learns_closing_velocity():
  filt = HudRadarFilter(60.0, 0.0)
  d_rel, v_rel = 60.0, 0.0
  # A lead closing at 5 m/s, sampled by RADAR_HUD at 10 Hz for 6 s.
  for i in range(1, 61):
    d_rel, v_rel = filt.step(60.0 - 0.5 * i, 0.1 * i, 20.0)

  # The smoothed distance lags the quantized HUD input by well under a second.
  assert d_rel == pytest.approx(30.0, abs=5.0)
  assert v_rel < -3.5
  assert v_rel > -6.0


def test_bosch_interface_publishes_single_hud_point():
  radar = _bosch_radar()
  radar.v_ego = 20.0
  radar.rcp = FakeCanParser({'LEAD_DISTANCE': 200, 'HUD_LEAD': 1})

  rr = radar._update([0x39F])

  assert len(rr.points) == 1
  point = rr.points[0]
  assert point.trackId == 0
  assert point.dRel == pytest.approx(hud_to_drel(200, 20.0))
  assert point.yRel == 0.0
  assert point.vRel == 0.0
  assert point.vLead == pytest.approx(20.0)
  assert point.measured
  assert not any(rr.errors.to_dict().values())


def test_only_bosch_borrows_vision_speed():
  assert _bosch_radar().HUD_RADAR_SPEED_FROM_VISION is True

  nidec = RadarInterface(SimpleNamespace(
    carFingerprint=CAR.HONDA_CIVIC,
    radarUnavailable=False,
    radarDelay=0.0,
  ))
  assert nidec.HUD_RADAR_SPEED_FROM_VISION is False


def test_bosch_republishes_at_live_tracks_cadence(monkeypatch):
  import opendbc.car.honda.radar_interface as honda_radar

  clock = [100.0]
  monkeypatch.setattr(honda_radar.time, "monotonic", lambda: clock[0])

  radar = _bosch_radar()
  radar.v_ego = 20.0
  radar.rcp = FakeCanParser({'LEAD_DISTANCE': 200, 'HUD_LEAD': 1}, updated=False)

  # RADAR_HUD is 10 Hz, but liveTracks must stay inside its 14-25 Hz window.
  assert radar.update([]) is not None
  clock[0] = 100.01
  assert radar.update([]) is None
  clock[0] = 100.05
  assert radar.update([]) is not None


def test_bosch_stops_repeating_a_stale_hud_point(monkeypatch):
  import opendbc.car.honda.radar_interface as honda_radar

  clock = [100.0]
  monkeypatch.setattr(honda_radar.time, "monotonic", lambda: clock[0])

  radar = _bosch_radar()
  radar.v_ego = 20.0
  radar.rcp = FakeCanParser({'LEAD_DISTANCE': 200, 'HUD_LEAD': 1})
  assert len(radar.update([]).points) == 1

  radar.rcp.updated = False
  clock[0] = 100.05
  assert len(radar.update([]).points) == 1

  clock[0] = 100.75
  assert len(radar.update([]).points) == 0


def test_bosch_interface_drops_point_without_hud_lead():
  radar = _bosch_radar()
  radar.v_ego = 20.0
  radar.rcp = FakeCanParser({'LEAD_DISTANCE': 200, 'HUD_LEAD': 1})
  assert len(radar._update([0x39F]).points) == 1

  radar.rcp = FakeCanParser({'LEAD_DISTANCE': 255, 'HUD_LEAD': 0})
  assert len(radar._update([0x39F]).points) == 0
