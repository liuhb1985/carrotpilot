#!/usr/bin/env python3
import time
from collections import deque

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.honda.values import DBC, HONDA_BOSCH
from openpilot.common.params import Params


# 本田的 RADAR_HUD(0x39F) 报的是仪表上显示的"前车距离"，它并不是一个真正的雷达距离。
# 拿它和模型的视觉前车(leadsV3[0])对比，在 592 段 / 约 8.8 万帧数据上它系统性地偏大，而且
# 误差并不是"只跟车速有关"：原始值和视觉距离近似成仿射关系，增益还随车速变化。所以修正用的是
# (HUD距离, 车速) 的二维映射，而不是按车速分段的表：
#
#   视觉距离 ≈ A*hud + B*hud*v + C*v + D*v^2 + E        (v 单位 m/s，距离单位 m)
#
# 用运动段(v > 2 m/s)做最小二乘拟合，再用 radard 的"视觉<->雷达"匹配在留出段上回放验证：
# 把这个映射当作 dRel 喂进去，约 89% 的帧能匹配上，距离相对误差中位数约 16%。
# 作为对比：旧的按速度分段表只有约 39%，直接用原始 HUD 值约 0%。输出下限截断到 0。
#
# 可以用 "HudRadarScale" 参数覆盖(和 RadarLatFactor 一样按 x100 存)：当它 > 0 时，
# 直接把原始 HUD 值乘以该系数(设成 100 就是不做任何修正的原始 HUD 值)。
HUD_MAP_A = 0.167082
HUD_MAP_B = 0.029126
HUD_MAP_C = -2.88005
HUD_MAP_D = -0.051261
HUD_MAP_E = -1.471719


def hud_to_drel(hud_dist: float, v_ego: float) -> float:
  """把 RADAR_HUD 的原始距离换算成当前车速下的雷达 dRel [m]，v_ego 单位 m/s。"""
  drel = (HUD_MAP_A * hud_dist
          + HUD_MAP_B * hud_dist * v_ego
          + HUD_MAP_C * v_ego
          + HUD_MAP_D * v_ego * v_ego
          + HUD_MAP_E)
  return max(drel, 0.0)


# ---------------------------------------------------------------------------
# 可选的 HUD 雷达滤波器：中值/EMA 去噪 + (距离, 相对速度) 卡尔曼滤波，相对速度由距离历史
# 拟合出的"伪速度"提供(思路和比亚迪那套博世雷达管线一致)。HUD 值是一个粗糙、被量化的显示
# 距离，本身完全不含相对速度；所以不开滤波时，雷达点是按 vRel = 0 / vLead = 自车速度
# 发出去的(相当于假值)。开了滤波后，这个点会带上真实的 vRel/vLead 以及平滑后的 dRel。
#
# 由 "HudRadarFilter" 参数开关(0 = 关，默认值，保持原来的纯映射行为，方便上路做 A/B 对比)。
HUD_FILT_MED_WIN = 3          # 中值滤波窗口(采样点数)
HUD_FILT_EMA_TH = 0.5         # EMA：变化量阈值 [m]
HUD_FILT_EMA_A_SMALL = 0.55   # 变化量小时的 EMA 系数
HUD_FILT_EMA_A_LARGE = 0.30   # 变化量大时的 EMA 系数
HUD_FILT_PV_WIN = 0.5         # 伪速度拟合窗口 [s]
HUD_FILT_PV_MIN_N = 3         # 拟合斜率所需的最少样本数
HUD_FILT_SIGMA_A = 0.15       # 过程噪声(加速度) [m/s^2]
HUD_FILT_R = 0.5              # 距离观测噪声方差 [m^2]
HUD_FILT_P_D0 = 2.0           # 初始距离方差 [m^2]
# 初始 |vRel| 方差 [(m/s)^2]。故意取大：HUD 的初始速度按 0 算，快速接近时第一帧的
# 速度新息会很大，方差太小会被门控全部拒掉，导致永远学不到速度。
HUD_FILT_P_V0 = 100.0
HUD_FILT_MD2_MAX = 25.0       # 马氏距离门控阈值(1/2 自由度约 99%)
HUD_FILT_REJECT_RESET = 5     # 连续被拒多少次后重置滤波器
HUD_FILT_VREL_MAX = 30.0      # |vRel| 限幅 [m/s]


class HudRadarFilter:
  """本田 HUD 雷达的单目标滤波器(只有一个正前方目标)。"""

  def __init__(self, d0: float, t0: float):
    self._med: deque[float] = deque(maxlen=HUD_FILT_MED_WIN)
    self._hist: deque[tuple[float, float]] = deque(maxlen=32)   # (时间, 距离)
    self._ema = d0
    self.d = d0                 # 卡尔曼状态：距离
    self.v = 0.0                # 卡尔曼状态：相对速度(距离的变化率)
    self._p00, self._p01, self._p11 = HUD_FILT_P_D0, 0.0, HUD_FILT_P_V0   # 协方差(对称)
    self._t = t0
    self._rejects = 0
    self._vlow = 0.0            # vRel 的输出低通
    self._vlow_t = t0

  def _predict(self, dt: float) -> None:
    self.d += self.v * dt
    q = HUD_FILT_SIGMA_A ** 2
    p00, p01, p11 = self._p00, self._p01, self._p11
    # P = F P F^T + Q，其中 F = [[1, dt], [0, 1]]
    n00 = p00 + dt * (p01 + p01) + dt * dt * p11 + q * dt ** 4 / 4.0
    n01 = p01 + dt * p11 + q * dt ** 3 / 2.0
    n11 = p11 + q * dt * dt
    self._p00, self._p01, self._p11 = n00, n01, n11

  def _update(self, zd: float, zv: float | None, rv: float) -> bool:
    # 新息(观测减预测)
    y0 = zd - self.d
    p00, p01, p11 = self._p00, self._p01, self._p11
    if zv is None:
      # 只有距离观测时走一维更新
      s = p00 + HUD_FILT_R
      if y0 * y0 / s > HUD_FILT_MD2_MAX:
        return False
      k0, k1 = p00 / s, p01 / s
      self.d += k0 * y0
      self.v += k1 * y0
      # Joseph 形式更新协方差 (H = [1, 0])
      n00 = (1 - k0) ** 2 * p00 + HUD_FILT_R * k0 * k0
      n01 = (1 - k0) * p01 + HUD_FILT_R * k0 * k1
      n11 = p11 - 2 * k1 * p01 + k1 * k1 * p00 + HUD_FILT_R * k1 * k1
    else:
      # 距离 + 伪速度二维更新
      y1 = zv - self.v
      s00 = p00 + HUD_FILT_R
      s01 = p01
      s11 = p11 + rv
      det = s00 * s11 - s01 * s01
      if det <= 1e-9:
        return False
      inv00, inv01, inv11 = s11 / det, -s01 / det, s00 / det
      md2 = y0 * (inv00 * y0 + inv01 * y1) + y1 * (inv01 * y0 + inv11 * y1)
      if md2 > HUD_FILT_MD2_MAX:
        return False
      k00 = p00 * inv00 + p01 * inv01
      k01 = p00 * inv01 + p01 * inv11
      k10 = p01 * inv00 + p11 * inv01
      k11 = p01 * inv01 + p11 * inv11
      self.d += k00 * y0 + k01 * y1
      self.v += k10 * y0 + k11 * y1
      # Joseph 形式更新协方差，H = I
      i00, i01, i10, i11 = 1.0 - k00, -k01, -k10, 1.0 - k11
      n00 = i00 * i00 * p00 + (i00 * i01 + i01 * i11) * p01 + i01 * i01 * p11 + HUD_FILT_R * k00 * k00 + rv * k01 * k01
      n01 = i00 * i10 * p00 + (i00 * i11 + i01 * i10) * p01 + i01 * i11 * p11 + HUD_FILT_R * k00 * k10 + rv * k01 * k11
      n11 = i10 * i10 * p00 + (i10 * i11 + i11 * i10) * p01 + i11 * i11 * p11 + HUD_FILT_R * k10 * k10 + rv * k11 * k11
    self._p00 = max(n00, 1e-6)
    self._p01 = n01
    self._p11 = max(n11, 1e-6)
    self._rejects = 0
    return True

  def step(self, d_raw: float, t: float, v_ego: float) -> tuple[float, float]:
    """喂入一个(已映射的)原始距离；返回 (dRel, vRel)。"""
    # 中值 + EMA 去噪
    self._med.append(d_raw)
    med = sorted(self._med)[len(self._med) // 2]
    a = HUD_FILT_EMA_A_SMALL if abs(med - self._ema) < HUD_FILT_EMA_TH else HUD_FILT_EMA_A_LARGE
    self._ema = a * med + (1.0 - a) * self._ema
    d_meas = self._ema

    # 用距离历史做最小二乘拟合，得到伪速度
    self._hist.append((t, d_meas))
    while len(self._hist) >= 2 and t - self._hist[0][0] > HUD_FILT_PV_WIN:
      self._hist.popleft()
    v_meas = None
    n = len(self._hist)
    if n >= HUD_FILT_PV_MIN_N:
      st = sum(p[0] for p in self._hist)
      sd = sum(p[1] for p in self._hist)
      stt = sum(p[0] * p[0] for p in self._hist)
      std_ = sum(p[0] * p[1] for p in self._hist)
      den = n * stt - st * st
      if abs(den) > 1e-9:
        v_meas = (n * std_ - st * sd) / den

    dt = t - self._t
    if dt <= 0.0 or dt > 0.5:
      dt = max(0.01, min(dt if dt > 0.0 else 0.01, 0.2))
    self._predict(dt)
    # 伪速度样本越少，越不信任它(观测方差越大)
    rv = 0.8 ** 2 if n >= 5 else (1.0 ** 2 if n >= 3 else 1.5 ** 2)
    if not self._update(d_meas, v_meas, rv):
      self._rejects += 1
      if self._rejects > HUD_FILT_REJECT_RESET:
        self.d, self.v = d_meas, 0.0
        self._p00, self._p01, self._p11 = HUD_FILT_P_D0, 0.0, HUD_FILT_P_V0
        self._rejects = 0
    self._t = t

    self.v = max(min(self.v, HUD_FILT_VREL_MAX), -HUD_FILT_VREL_MAX)
    # 对 vRel 做输出低通(tau 随车速变化)
    tau = 0.35 if v_ego < 10.0 else (0.25 if v_ego < 20.0 else 0.18)
    dt_v = t - self._vlow_t
    if dt_v <= 0.0 or dt_v > 0.5:
      dt_v = max(0.01, min(dt_v if dt_v > 0.0 else 0.01, 0.2))
    alpha = dt_v / (tau + dt_v)
    self._vlow = (1.0 - alpha) * self._vlow + alpha * self.v
    self._vlow_t = t
    return max(self.d, 0.0), self._vlow


# RADAR_HUD is broadcast at 10 Hz, but liveTracks is declared at 20 Hz (14-25 Hz
# accepted). Republishing the last decoded points on the batch cadence keeps
# radard's input frequency valid; a stale source stops contributing after this.
HUD_RADAR_PUBLISH_MIN_INTERVAL_S = 0.045
HUD_RADAR_STALE_S = 0.5


def _create_nidec_can_parser(car_fingerprint):
  radar_messages = [0x400] + list(range(0x430, 0x43A)) + list(range(0x440, 0x446))
  messages = [(m, 20) for m in radar_messages]
  return CANParser(DBC[car_fingerprint][Bus.radar], messages, 1)


def _create_bosch_can_parser(car_fingerprint):
  messages = [(0x39F, 10)]
  return CANParser(DBC[car_fingerprint][Bus.pt], messages, 1)



class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.track_id = 0
    self.radar_fault = False
    self.radar_wrong_config = False
    self.radar_off_can = CP.radarUnavailable
    self._is_bosch = CP.carFingerprint in HONDA_BOSCH
    # RADAR_HUD reports distance only. radarcan replaces the missing relative
    # speed with the matched vision lead's speed (see carrot/radar/radarcan.py).
    self.HUD_RADAR_SPEED_FROM_VISION = self._is_bosch

    # 可选的 RADAR_HUD 距离系数覆盖(参数按 x100 存)。
    # 0(默认) = 使用下面拟合出来的 hud_to_drel(hud, v_ego) 映射。
    self.hud_radar_scale = 0.0
    try:
      override = Params().get_float("HudRadarScale") * 0.01
      if override > 0.0:
        self.hud_radar_scale = override
    except Exception:
      pass

    # 可选的 KF + 伪速度滤波(参数 "HudRadarFilter" > 0 时开启)。默认关闭，
    # 这样可以和"纯映射"行为在路上做 A/B 对比。
    self.hud_radar_filter = False
    try:
      self.hud_radar_filter = Params().get_int("HudRadarFilter") > 0
    except Exception:
      pass
    self._hud_filt: HudRadarFilter | None = None
    self._last_hud_s: float | None = None
    self._last_publish_s = float("-inf")

    # Nidec
    self.trigger_msg = 0x445
    if self.radar_off_can:
      self.rcp = None
    elif self._is_bosch:
      self.rcp = _create_bosch_can_parser(CP.carFingerprint)
      self.trigger_msg = 0x39F
    else:
      self.rcp = _create_nidec_can_parser(CP.carFingerprint)
      self.trigger_msg = 0x445
    self.updated_messages = set()

  def update(self, can_strings):
    # in Bosch radar and we are only steering for now, so sleep 0.05s to keep
    # radard at 20Hz and return no points
    if self.radar_off_can:
      return super().update(None)

    vls = self.rcp.update(can_strings)
    self.updated_messages.update(vls)

    if self.trigger_msg in self.updated_messages:
      rr = self._update(self.updated_messages)
      self.updated_messages.clear()
      if self._is_bosch:
        now = time.monotonic()
        self._last_hud_s = now
        self._last_publish_s = now
      return rr

    if self._is_bosch:
      # RADAR_HUD is a 10 Hz convenience message while liveTracks is declared at
      # 20 Hz. Repeat the last decoded points at the batch cadence: publishing
      # only on 0x39F used to drop liveTracks below its 14 Hz minimum, which
      # invalidated radarState and hid every radar/HUD overlay.
      now = time.monotonic()
      if now - self._last_publish_s >= HUD_RADAR_PUBLISH_MIN_INTERVAL_S:
        self._last_publish_s = now
        if self._last_hud_s is not None and now - self._last_hud_s > HUD_RADAR_STALE_S:
          # Do not keep drawing a lead whose HUD message is gone.
          self.pts.clear()
          self._hud_filt = None
          self._last_hud_s = None
        ret = structs.RadarData()
        ret.points = list(self.pts.values())
        return ret
    return None

  def _update(self, updated_messages):
    if self._is_bosch:
      return self._update_bosch()
    return self._update_nidec(updated_messages)

  def _update_bosch(self):
    ret = structs.RadarData()

    cpt = self.rcp.vl[0x39F]
    lead_dist = cpt['LEAD_DISTANCE']
    if lead_dist < 255 and cpt.get('HUD_LEAD', 0):
      track_id = 0
      if track_id not in self.pts:
        self.pts[track_id] = structs.RadarData.RadarPoint()
        self.pts[track_id].trackId = self.track_id
        self.track_id += 1
      if self.hud_radar_scale > 0.0:
        drel = lead_dist * self.hud_radar_scale
      else:
        drel = hud_to_drel(lead_dist, self.v_ego)
      vrel = 0.0
      if self.hud_radar_filter:
        # 中值/EMA + (距离, 相对速度) 卡尔曼滤波，相对速度来自距离历史的伪速度
        now = time.monotonic()
        if self._hud_filt is None:
          self._hud_filt = HudRadarFilter(drel, now)
        else:
          drel, vrel = self._hud_filt.step(drel, now, self.v_ego)
          # 前车速度为负是不合理的(那意味着前车在倒着开)
          vrel = max(vrel, -self.v_ego)
      else:
        self._hud_filt = None
      self.pts[track_id].dRel = drel
      self.pts[track_id].yRel = 0.0
      self.pts[track_id].vRel = vrel
      self.pts[track_id].vLead = self.v_ego + vrel
      self.pts[track_id].aRel = float('nan')
      self.pts[track_id].yvRel = 0.0
      self.pts[track_id].measured = True
    else:
      self._hud_filt = None
      if 0 in self.pts:
        del self.pts[0]

    # RADAR_HUD is an optional distance-only signal. Never flag canError here:
    # an invalid liveTracks message invalidates radarState, which hides all
    # radar overlays and raises a communication-issue alert while driving.

    ret.points = list(self.pts.values())
    return ret

  def _update_nidec(self, updated_messages):
    ret = structs.RadarData()

    for ii in sorted(updated_messages):
      cpt = self.rcp.vl[ii]
      if ii == 0x400:
        # check for radar faults
        self.radar_fault = cpt['RADAR_STATE'] != 0x79
        self.radar_wrong_config = cpt['RADAR_STATE'] == 0x69
      elif cpt['LONG_DIST'] < 255:
        if ii not in self.pts or cpt['NEW_TRACK']:
          self.pts[ii] = structs.RadarData.RadarPoint()
          self.pts[ii].trackId = self.track_id
          self.track_id += 1
        self.pts[ii].dRel = cpt['LONG_DIST']  # from front of car
        self.pts[ii].yRel = -cpt['LAT_DIST']  # in car frame's y axis, left is positive
        self.pts[ii].vRel = cpt['REL_SPEED']
        self.pts[ii].vLead = self.pts[ii].vRel + self.v_ego
        self.pts[ii].aRel = float('nan')
        self.pts[ii].yvRel = 0# float('nan')
        self.pts[ii].measured = True
      else:
        if ii in self.pts:
          del self.pts[ii]

    if not self.rcp.can_valid:
      ret.errors.canError = True
    if self.radar_fault:
      ret.errors.radarFault = True
    if self.radar_wrong_config:
      ret.errors.wrongConfig = True

    ret.points = list(self.pts.values())

    return ret
