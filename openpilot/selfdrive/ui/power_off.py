"""关机触发：3 秒内连续挂两次 P 档。

移植自 111 项目（selfdrive/ui/qt/window.cc）。P 档下按取消键关机的逻辑由
selfdrive/car/car_specific.py 负责，这里只处理双击 P 档。

设备上写入 DoShutdown 后由 manager 调用 HARDWARE.shutdown() 断电；PC 上
HARDWARE.shutdown() 只打印日志，所以额外调用 scripts/shutdown_pc.py 立即关机。
"""
import os
import subprocess
import sys
import threading
import time

import pyray as rl

from openpilot.cereal import car
from openpilot.common.basedir import BASEDIR
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.hardware import PC
from openpilot.system.ui.lib.application import FontWeight, TextAlignment, gui_app
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.label import gui_label

P_GEAR_DOUBLE_TAP_WINDOW = 3.0  # 双击 P 档时间窗口（秒）
SHUTDOWN_SCRIPT = os.path.join(BASEDIR, "scripts", "shutdown_pc.py")
SHUTDOWN_SCRIPT_DELAY = 0.8  # 先让提示层画出来，再真正断电

PARK = car.CarState.GearShifter.park


class PowerOffOverlay(Widget):
  """全屏“正在关机”提示。"""

  def _render(self, rect: rl.Rectangle) -> None:
    rl.draw_rectangle(int(rect.x), int(rect.y), int(rect.width), int(rect.height), rl.Color(0, 0, 0, 220))
    gui_label(rect, tr("Powering off..."), 96, rl.WHITE, FontWeight.BOLD, TextAlignment.CENTER)


class PowerOffMonitor:
  """监测档位变化，3 秒内两次挂入 P 档触发关机。"""

  def __init__(self):
    self._initialized = False
    self._was_park = False
    self._last_park_time = 0.0
    self._shutting_down = False

  def update(self) -> None:
    if self._shutting_down:
      return

    sm = ui_state.sm
    if not sm.alive["carState"] or not sm.valid["carState"]:
      return

    is_park = sm["carState"].gearShifter == PARK
    now = time.monotonic()

    if not self._initialized:
      # 首帧只同步状态，避免启动时本来就在 P 档被当成第一次挂档
      self._initialized = True
      self._was_park = is_park
      return

    if is_park and not self._was_park:
      if 0 < now - self._last_park_time <= P_GEAR_DOUBLE_TAP_WINDOW:
        self._last_park_time = 0.0
        self.trigger("double park")
      else:
        self._last_park_time = now
    elif self._last_park_time > 0 and now - self._last_park_time > P_GEAR_DOUBLE_TAP_WINDOW:
      # 超过时间窗口还没挂第二次 P 档，重新计数
      self._last_park_time = 0.0

    self._was_park = is_park

  def trigger(self, reason: str) -> None:
    if self._shutting_down:
      return
    if ui_state.engaged:
      cloudlog.warning(f"poweroff ignored while engaged: {reason}")
      return

    self._shutting_down = True
    cloudlog.warning(f"poweroff requested: {reason}")
    ui_state.params.put_bool_nonblocking("DoShutdown", True)

    try:
      gui_app.push_widget(PowerOffOverlay())
    except Exception:
      cloudlog.exception("failed to show poweroff overlay")

    if PC:
      timer = threading.Timer(SHUTDOWN_SCRIPT_DELAY, self._run_shutdown_script)
      timer.daemon = True
      timer.start()

  @staticmethod
  def _run_shutdown_script() -> None:
    try:
      subprocess.Popen([sys.executable, SHUTDOWN_SCRIPT], start_new_session=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
    except OSError:
      cloudlog.exception("failed to launch shutdown script")
