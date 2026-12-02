import glob
import os
import subprocess
import sys

from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR
from openpilot.system.hardware.base import HardwareBase, ThermalConfig, ThermalZone

NetworkType = log.DeviceState.NetworkType


def _read_temp_celsius(path: str) -> float:
  try:
    with open(path) as f:
      return int(f.read().strip()) / 1000.0
  except (OSError, ValueError):
    return 0.0


def _hwmon_zone(temp_input: str) -> ThermalZone:
  """把一个 /sys/class/hwmon/.../tempN_input 包装成 ThermalZone（直接读文件）。"""
  label_path = temp_input.replace("_input", "_label")
  try:
    with open(label_path) as f:
      zone_type = f.read().strip()
  except OSError:
    zone_type = temp_input.rsplit("/", 1)[-1]

  zone = ThermalZone(zone_type)
  # 对齐 111: 覆盖 read()，直接读 hwmon 文件（不用 thermal_zone*），单位毫摄氏度
  zone.read = lambda p=temp_input: _read_temp_celsius(p)
  return zone


class Pc(HardwareBase):
  def get_device_type(self):
    return "pc"

  def get_network_type(self):
    return NetworkType.wifi

  def shutdown(self):
    """PC 上 base 实现只打印日志，这里调用脚本真正关机。"""
    super().shutdown()
    try:
      subprocess.Popen([sys.executable, os.path.join(BASEDIR, "scripts", "shutdown_pc.py")],
                       start_new_session=True, stdin=subprocess.DEVNULL,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
      pass

  def get_thermal_config(self):
    """对齐 111 (pc/hardware.py): 扫 hwmon 得到 CPU/GPU 温度。

    k10temp/coretemp → CPU，amdgpu → GPU。AMD APU 上 CPU 框显示 APU 温度，
    与 111 的显示一致（没有 GPU 传感器时退回 CPU zones）。
    """
    cpu_zones = []
    gpu_zones = []

    for hwmon in glob.glob('/sys/class/hwmon/hwmon*'):
      try:
        with open(f'{hwmon}/name') as f:
          dev_name = f.read().strip().lower()
      except OSError:
        continue

      is_cpu = 'k10temp' in dev_name or 'coretemp' in dev_name
      is_gpu = 'amdgpu' in dev_name
      if not (is_cpu or is_gpu):
        continue

      for temp_input in sorted(glob.glob(f'{hwmon}/temp*_input')):
        try:
          with open(temp_input) as f:
            if not f.read().strip():
              continue
        except OSError:
          continue
        zone = _hwmon_zone(temp_input)
        if is_cpu:
          cpu_zones.append(zone)
        if is_gpu:
          gpu_zones.append(zone)

    if not cpu_zones:
      # 兼容旧逻辑的兜底（没有 hwmon 时读 thermal_zone0）
      cpu_zones.append(ThermalZone('thermal_zone0'))

    final_cpu = gpu_zones if gpu_zones else cpu_zones
    final_gpu = gpu_zones if gpu_zones else None

    return ThermalConfig(
      cpu=final_cpu,
      gpu=final_gpu,
      memory=None,
      pmic=None,
    )

  def get_gpu_usage_percent(self):
    """对齐 111: 取 /sys/class/drm/card*/device/gpu_busy_percent 的最大值。"""
    max_usage = 0
    for gpu_file in glob.glob('/sys/class/drm/card*/device/gpu_busy_percent'):
      try:
        with open(gpu_file) as f:
          max_usage = max(max_usage, int(f.read().strip()))
      except (OSError, ValueError):
        continue
    return max_usage
