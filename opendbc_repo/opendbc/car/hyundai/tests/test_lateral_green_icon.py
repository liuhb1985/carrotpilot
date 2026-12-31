"""Hyundai dashboard LFA/LKAS indicators turn green when lateral control is active."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker
from opendbc.can.parser import get_raw_value
from opendbc.car import structs
from opendbc.car.hyundai import hyundaican, hyundaicanfd
from opendbc.car.hyundai.carcontroller import process_hud_alert
from opendbc.car.hyundai.values import CAR, HyundaiFlags


def decode(packer, message):
  address, data, bus = message
  return {key: get_raw_value(data, sig) * sig.factor + sig.offset
          for key, sig in packer.dbc.addr_to_msg[address].sigs.items()}


def source(packer, name):
  return {key: 0 for key in packer.dbc.name_to_msg[name].sigs}


@pytest.mark.parametrize('left,right', [(False, False), (True, False), (False, True), (True, True)])
def test_hud_sys_state_green_when_lateral_active(left, right):
  hud = structs.CarControl().hudControl
  hud.leftLaneVisible = left
  hud.rightLaneVisible = right
  warning, sys_state, _, _ = process_hud_alert(True, CAR.HYUNDAI_SANTA_FE, hud)
  assert not warning
  assert sys_state == 3


def test_classic_lkas11_green_icon_when_lateral_active():
  packer = CANPacker('hyundai_kia_generic')
  cp = NS(carFingerprint=CAR.HYUNDAI_SANTA_FE, flags=HyundaiFlags.CHECKSUM_CRC8)
  stock = source(packer, 'LKAS11')
  msg = hyundaican.create_lkas11(packer, 7, cp, 0, False, False, stock, False, 3, True,
                                 True, True, 0, 0, False)
  values = decode(packer, msg)
  assert values['CF_Lkas_LdwsSysState'] == 3
  assert values['CF_Lkas_FcwOpt_USM'] == 2
  assert values['CF_Lkas_LdwsActivemode'] == 3


def test_classic_lfa_icon_green_when_lateral_active():
  packer = CANPacker('hyundai_kia_generic')
  cc = structs.CarControl()
  cc.latActive = True
  values = decode(packer, hyundaican.create_lfahda_mfc(packer, cc, False))
  assert values['LFA_Icon_State'] == 2
  assert values['HDA_Icon_Wheel'] == 1


def test_canfd_steering_icon_green_when_lateral_active():
  packer = CANPacker('hyundai_canfd_generated')
  cp = NS(flags=0, openpilotLongitudinalControl=False)
  can = NS(ECAN=0)
  msg = hyundaicanfd.create_steering_messages(packer, cp, can, False, True, 0, 0, 0, False)[0]
  values = decode(packer, msg)
  assert values['LKA_ICON'] == 2
