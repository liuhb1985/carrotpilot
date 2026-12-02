#!/usr/bin/env python3
"""立即关机（PC / 设备通用）。

设备上 manager 收到 DoShutdown 后会调用 HARDWARE.shutdown() 真正断电，
PC 上该调用只打印日志，因此需要这个脚本执行系统关机。

用法：
  python3 scripts/shutdown_pc.py
"""
import os
import platform
import shutil
import subprocess
import sys


def is_pc() -> bool:
  """x86 主机视为 PC，其余（车机 aarch64）视为设备。"""
  return os.getenv("COMMA_PLUG_TYPE") == "pc" or platform.machine().lower() in ("x86_64", "amd64")


def _run(cmd: list[str]) -> bool:
  try:
    return subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                          stdin=subprocess.DEVNULL, timeout=15).returncode == 0
  except (OSError, subprocess.SubprocessError):
    return False


def shutdown_system() -> None:
  # PC 上 logind 一般允许当前活动会话用户直接关机；设备上 poweroff 需要 root。
  # 先直接执行，失败再尝试免密 sudo，全部失败才报错退出。
  attempts = [["systemctl", "poweroff"], ["poweroff"], ["shutdown", "-h", "now"]]
  if shutil.which("sudo") is not None:
    attempts += [["sudo", "-n"] + cmd for cmd in attempts]

  print(f"shutdown_pc: {'PC' if is_pc() else 'device'} 环境，开始关机", flush=True)
  for cmd in attempts:
    print(f"shutdown_pc: 执行 {' '.join(cmd)}", flush=True)
    if _run(cmd):
      return

  print("shutdown_pc: 所有关机命令均失败", file=sys.stderr, flush=True)
  sys.exit(1)


if __name__ == "__main__":
  shutdown_system()
