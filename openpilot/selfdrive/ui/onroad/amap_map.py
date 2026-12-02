"""纯逻辑辅助：车机 UI 上的「手机投屏导航画面」悬浮窗。

这里不做地图渲染。导航画面由手机端（高德 App 所在设备）通过 Carrot Navi v2
协议推上来：

    MediaProjection -> JPEG -> render/map_main (7714)
      -> carrot_navi -> carrotNaviMedia -> 本窗口直接贴图

因此本模块只负责：参数读取、窗口定位、画面等比缩放、从 cereal 取帧。
"""
from __future__ import annotations

from dataclasses import dataclass

MIN_WINDOW_SIZE = 48
MAX_AUTO_WINDOW_SIZE = 480
DEFAULT_SIZE_RATIO = 0.30
# 手机投屏画面超过该时长没更新就认为断流
CAST_STALE_S = 3.0
CAST_FORMAT_PNG = 1
CAST_FORMAT_JPEG = 2
# Dragging stores an offset from the corner anchor; clamp it so a stale value
# cannot park the window off screen.
MAX_DRAG_OFFSET = 4000
# 整窗透明度（%）：让后方摄像头画面透出来一点
MIN_OPACITY = 10
MAX_OPACITY = 100
DEFAULT_OPACITY = 100


@dataclass(frozen=True)
class AmapMapSettings:
  enabled: bool = True
  # 0 = auto (30% of the content rect's short side)
  size: int = 0
  corner: int = 1        # 0 = bottom-left, 1 = bottom-right, 2 = top-left, 3 = top-right
  # 10..100：整窗不透明度（%），100 = 完全不透明
  opacity: int = DEFAULT_OPACITY
  # 边框粗细（像素），0 = 完全不画边框
  border: int = 2
  margin: int = 18
  # Bottom corners: pixels kept free below the window. -1 = automatic, which
  # clears the carrot HUD box that owns the bottom-left of the BIG UI.
  bottom_reserve: int = -1
  # User drag offset relative to the corner anchor (persisted).
  offset_x: int = 0
  offset_y: int = 0
  # 保存偏移时所在的角落；与当前角落不一致时偏移作废（防止老偏移把新位置带跑）
  offset_corner: int = -1


def _settings_int(params, key: str, default: int) -> int:
  try:
    value = params.get(key)
    return default if value is None else int(value)
  except Exception:
    return default


def _settings_bool(params, key: str, default: bool) -> bool:
  try:
    value = params.get(key)
    return default if value is None else bool(value)
  except Exception:
    return default


def _clamp(value: int, low: int, high: int) -> int:
  return max(low, min(high, value))


def read_amap_settings(params) -> AmapMapSettings:
  return AmapMapSettings(
    enabled=_settings_bool(params, "AmapMapEnabled", True),
    size=_clamp(_settings_int(params, "AmapMapSize", 0), 0, MAX_AUTO_WINDOW_SIZE),
    corner=_clamp(_settings_int(params, "AmapMapCorner", 1), 0, 3),
    margin=_clamp(_settings_int(params, "AmapMapMargin", 18), 0, 240),
    bottom_reserve=_clamp(_settings_int(params, "AmapMapBottomReserve", -1), -1, 2000),
    opacity=_clamp(_settings_int(params, "AmapMapOpacity", DEFAULT_OPACITY), MIN_OPACITY, MAX_OPACITY),
    border=_clamp(_settings_int(params, "AmapMapBorder", 2), 0, 20),
    offset_x=_clamp(_settings_int(params, "AmapMapOffsetX", 0), -MAX_DRAG_OFFSET, MAX_DRAG_OFFSET),
    offset_y=_clamp(_settings_int(params, "AmapMapOffsetY", 0), -MAX_DRAG_OFFSET, MAX_DRAG_OFFSET),
    offset_corner=_clamp(_settings_int(params, "AmapMapOffsetCorner", -1), -1, 3),
  )


# ---------------------------------------------------------------------------
# Window placement
# ---------------------------------------------------------------------------

def auto_window_size(outer_width: float, outer_height: float) -> int:
  size = int(min(outer_width, outer_height) * DEFAULT_SIZE_RATIO)
  return max(MIN_WINDOW_SIZE, min(MAX_AUTO_WINDOW_SIZE, size))


def corner_window(outer_x: float, outer_y: float, outer_width: float, outer_height: float,
                  corner: int, margin: int, size: int,
                  bottom_reserve: int = 0, aspect: float = 1.0) -> tuple[float, float, float, float]:
  """Window in one corner of the outer rect, clamped to stay inside.

  `size` is the window width; `aspect` (width / height) shapes it to the cast
  frame so a landscape phone screen does not sit inside black bars.
  `bottom_reserve` lifts the bottom corners so the window does not overlap the
  HUD panel that occupies the bottom of the BIG UI.
  """
  margin = max(0, int(margin))
  width = float(max(MIN_WINDOW_SIZE, int(size)))
  height = width / (aspect if aspect > 0.05 else 1.0)

  available_width = max(1.0, outer_width - 2 * margin)
  available_height = max(1.0, outer_height - 2 * margin)
  scale = min(1.0, available_width / width, available_height / height)
  if scale < 1.0:
    width *= scale
    height *= scale
    if min(width, height) < MIN_WINDOW_SIZE and margin > 0:
      # Outer rect is too small for the requested size: give up the margin first.
      margin = 0
      available_width = max(1.0, outer_width)
      available_height = max(1.0, outer_height)
      scale = min(1.0, available_width / width, available_height / height)
      width *= scale
      height *= scale

  # The reserve never eats more than the space left over below the window.
  reserve = min(max(0, int(bottom_reserve)),
                max(0, int(outer_height - 2 * margin - height)))

  left = outer_x + margin
  top = outer_y + margin
  right = outer_x + outer_width - margin - width
  bottom = outer_y + outer_height - margin - height - reserve
  # Never let the reserve push the window out of the top of the content rect.
  bottom = max(top, bottom)
  x, y = {
    0: (left, bottom),
    1: (right, bottom),
    2: (left, top),
    3: (right, top),
  }.get(corner, (left, bottom))
  return float(x), float(y), width, height


def effective_offset(offset_x: int, offset_y: int, offset_corner: int, corner: int) -> tuple[int, int]:
  """偏移只在记录它的那个角落生效；换角落后归零，避免窗口被带跑。

  offset_corner == -1 表示老版本保存的偏移（那时默认角是 0=左下角），按 0 处理：
  新默认角改成 1=右下角后，这份老偏移应作废，而不是套到新位置上。
  """
  stored = 0 if offset_corner == -1 else offset_corner
  if stored != corner:
    return 0, 0
  return offset_x, offset_y


def clamp_position(x: float, y: float, width: float, height: float,
                   outer_x: float, outer_y: float, outer_width: float,
                   outer_height: float) -> tuple[float, float]:
  """Keep a `width` x `height` window fully inside the outer rect."""
  max_x = max(outer_x, outer_x + outer_width - width)
  max_y = max(outer_y, outer_y + outer_height - height)
  return float(min(max(x, outer_x), max_x)), float(min(max(y, outer_y), max_y))


def fit_rect(outer_x: float, outer_y: float, outer_width: float, outer_height: float,
             content_width: float, content_height: float) -> tuple[float, float, float, float]:
  """Aspect-fit `content` inside `outer`, centered (letterboxed)."""
  if content_width <= 0 or content_height <= 0 or outer_width <= 0 or outer_height <= 0:
    return float(outer_x), float(outer_y), float(outer_width), float(outer_height)
  scale = min(outer_width / content_width, outer_height / content_height)
  width = content_width * scale
  height = content_height * scale
  return (outer_x + (outer_width - width) * 0.5,
          outer_y + (outer_height - height) * 0.5,
          width, height)


# ---------------------------------------------------------------------------
# Cast frames
# ---------------------------------------------------------------------------

def read_cast_frame(sm) -> tuple[bytes, int, int] | None:
  """最新一帧投屏画面：(payload, format, sequence)。

  手机端把导航画面按 `render/map_main` 推送（JPEG），carrot_navi 转成
  `carrotNaviMedia`。这里只接受静态图；H264 帧由仪表盘解码，raylib 用不了。
  """
  try:
    media = sm["carrotNaviMedia"]
    if not media.present:
      return None
    if str(media.kind) not in ("render", "image") or str(media.name) != "map_main":
      return None
    fmt = int(media.formatOrReason)
    if fmt not in (CAST_FORMAT_PNG, CAST_FORMAT_JPEG):
      return None
    payload = bytes(media.payload)
    if len(payload) < 64:
      return None
    return payload, fmt, int(media.sequence)
  except Exception:
    return None
