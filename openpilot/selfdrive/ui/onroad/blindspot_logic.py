"""盲区后视镜显隐逻辑（纯 Python，无 raylib 依赖，便于单测）。

移植自 111 项目 selfdrive/ui/qt/onroad/onroad_home.cc：
- 打左转向灯显示左盲区，打右转向灯显示右盲区
- 倒挡时左右同时显示
- carrot 导航的 fork/turn/atc 转向提示也当作转向灯
- 转向灯熄灭后再保持一小段时间，避免拨杆自动回位导致画面闪烁
"""
from openpilot.cereal import car

REVERSE = car.CarState.GearShifter.reverse
BLINKER_HOLD_S = 0.5

ATC_LEFT = ("fork left", "turn left", "atc left")
ATC_RIGHT = ("fork right", "turn right", "atc right")


def _car_state(sm):
  try:
    if not sm.alive["carState"]:
      return None
    return sm["carState"]
  except Exception:
    return None


def mirror_request(sm) -> tuple[bool, bool]:
  """返回 (left, right)：当前是否需要显示左右盲区画面。"""
  cs = _car_state(sm)
  if cs is None:
    return False, False

  left = bool(cs.leftBlinker)
  right = bool(cs.rightBlinker)

  try:
    if cs.gearShifter == REVERSE:
      left = right = True
  except Exception:
    pass

  try:
    if sm.alive["carrotMan"]:
      atc = str(sm["carrotMan"].atcType)
      if atc in ATC_LEFT:
        left = True
      if atc in ATC_RIGHT:
        right = True
  except Exception:
    pass

  return left, right


def read_blind_flags(sm) -> tuple[bool, bool]:
  """读取 cam_blindspot 发布的检测结果，返回 (left_blind, right_blind)。"""
  try:
    if not sm.alive["blindSpot"]:
      return False, False
    bs = sm["blindSpot"]
    return bool(bs.leftBlind), bool(bs.rightBlind)
  except Exception:
    return False, False


class BlinkerHold:
  """转向灯撤销后的保持计时。"""

  def __init__(self, hold_s: float = BLINKER_HOLD_S):
    self.hold_s = hold_s
    self._left_until = 0.0
    self._right_until = 0.0

  def update(self, left: bool, right: bool, now: float) -> tuple[bool, bool]:
    if left:
      self._left_until = now + self.hold_s
    if right:
      self._right_until = now + self.hold_s
    return left or now < self._left_until, right or now < self._right_until

  def reset(self) -> None:
    self._left_until = 0.0
    self._right_until = 0.0
