"""Ensure services absent on the default PC camera stack do not block driving."""
import pytest

from openpilot.selfdrive.selfdrived.selfdrived import ignore_driver_monitoring


@pytest.mark.parametrize(
  'cp_not_car, simulation, pc, webcam, expected',
  [
    (False, False, True, False, True),  # default PC usbcamerad: no dmonitoringd
    (False, False, True, True, False),  # webcam stack enables dmonitoringd
    (False, False, False, False, False),  # device runs dmonitoringd
    (True, False, False, False, True),
    (False, True, False, False, True),
  ],
)
def test_ignore_driver_monitoring(cp_not_car, simulation, pc, webcam, expected):
  assert ignore_driver_monitoring(cp_not_car, simulation, pc, webcam) is expected
