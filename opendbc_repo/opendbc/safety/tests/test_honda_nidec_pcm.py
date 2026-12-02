import ctypes
import os
from pathlib import Path
import shlex
import subprocess
import sys

import pytest


OPENPILOT_LONG = 0
NIDEC_PCM_LONG = 16


@pytest.fixture(scope="session")
def native(tmp_path_factory):
  root = next(p for p in Path(__file__).resolve().parents if (p / "panda/board").is_dir())
  output = tmp_path_factory.mktemp("honda-pcm-native") / ("safety.dll" if sys.platform == "win32" else "safety.so")
  compiler = shlex.split(os.environ.get("CC", "cc"))
  subprocess.run([*compiler, "-shared", "-fPIC", "-O1", f"-I{root / 'panda/board'}",
                  f"-I{root / 'opendbc_repo/opendbc/safety'}", f"-I{root / 'panda'}",
                  str(Path(__file__).with_name("honda_nidec_pcm.c")), "-o", str(output)], check=True)
  lib = ctypes.CDLL(str(output))
  lib.honda_pcm_init.argtypes = [ctypes.c_int]
  lib.honda_pcm_allow.argtypes = [ctypes.c_int]
  lib.honda_pcm_allowed.restype = ctypes.c_int
  lib.honda_pcm_tx.argtypes = lib.honda_pcm_fwd.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int]
  lib.honda_pcm_tx.restype = lib.honda_pcm_fwd.restype = ctypes.c_int
  lib.honda_pcm_cruise_edge.restype = ctypes.c_int
  return lib


def test_stock_acc_owns_longitudinal(native):
  native.honda_pcm_init(NIDEC_PCM_LONG)
  native.honda_pcm_allow(1)

  # Steering and LKAS HUD stay available.
  assert native.honda_pcm_tx(0xE4, 0, 5) == 1
  assert native.honda_pcm_tx(0x194, 0, 4) == 1
  assert native.honda_pcm_tx(0x33D, 0, 5) == 1

  # Brake and ACC HUD belong to the stock PCM.
  assert native.honda_pcm_tx(0x1FA, 0, 8) == 0
  assert native.honda_pcm_tx(0x30C, 0, 8) == 0


def test_camera_acc_messages_are_forwarded(native):
  native.honda_pcm_init(NIDEC_PCM_LONG)

  assert native.honda_pcm_fwd(0x30C, 2, 8) == 0
  assert native.honda_pcm_fwd(0x1FA, 2, 8) == 0
  # Stock LKAS messages are still blocked.
  assert native.honda_pcm_fwd(0xE4, 2, 5) == -1
  assert native.honda_pcm_fwd(0x33D, 2, 5) == -1


def test_openpilot_longitudinal_is_unchanged(native):
  native.honda_pcm_init(OPENPILOT_LONG)
  native.honda_pcm_allow(1)

  assert native.honda_pcm_tx(0x1FA, 0, 8) == 1
  assert native.honda_pcm_tx(0x30C, 0, 8) == 1
  assert native.honda_pcm_fwd(0x30C, 2, 8) == -1
  assert native.honda_pcm_fwd(0x1FA, 2, 8) == -1


def test_stock_cruise_does_not_engage_openpilot_in_pcm_mode(native):
  native.honda_pcm_init(NIDEC_PCM_LONG)
  assert native.honda_pcm_cruise_edge() == 0

  native.honda_pcm_init(OPENPILOT_LONG)
  assert native.honda_pcm_cruise_edge() == 1
