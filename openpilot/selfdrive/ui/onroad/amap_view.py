"""车机 UI 左下角的「高德导航投屏」悬浮小窗。

画面来自手机：高德 App 所在设备用 MediaProjection 采集屏幕，JPEG 帧经
Carrot Navi v2 (`render/map_main`) 推到 CP，carrot_navi 转成 `carrotNaviMedia`。
本窗口只做贴图 + 边框，不再自己画地图。

注意：这个 raylib 构建没有 JPEG 解码器（只支持 PNG），所以 JPEG 用 Pillow 解成
RGBA，再通过 ffi.memmove 填进 raylib 图像。Pillow 本来就是项目依赖。
"""
from __future__ import annotations

import time

import pyray as rl
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ui.carrot_param_cache import TimedSnapshotCache
from openpilot.selfdrive.ui.onroad.amap_map import (
  CAST_STALE_S,
  MIN_WINDOW_SIZE,
  AmapMapSettings,
  auto_window_size,
  clamp_position,
  corner_window,
  effective_offset,
  fit_rect,
  read_amap_settings,
  read_cast_frame,
)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app

# BIG UI keeps its speed-limit/gear panel in the bottom-left corner:
# hud_renderer._draw_carrot_main_background draws 475x495 at (x+20, h-500),
# or 475x355 at (x+20, h-360) when the device-state page is disabled.
BIG_UI_HUD_RESERVE = 500
BIG_UI_HUD_RESERVE_COMPACT = 360
AUTO_RESERVE_INTERVAL_S = 1.0
# A portrait phone screen would otherwise produce a window taller than the UI.
MAX_HEIGHT_RATIO = 0.55

# 灰色半透明边框：比内容大一圈，拖动时也用它当抓取区域
# 边框很细/无边框时，拖拽判定也要留出一点范围
MIN_HIT_PAD = 6
FRAME_COLOR = rl.Color(58, 58, 58, 185)
ROUNDNESS = 0.10


def corner_rect(outer: rl.Rectangle, corner: int, margin: int, size: int,
                bottom_reserve: int = 0, aspect: float = 1.0) -> rl.Rectangle:
  x, y, width, height = corner_window(outer.x, outer.y, outer.width, outer.height,
                                      corner, margin, size, bottom_reserve, aspect)
  return rl.Rectangle(x, y, width, height)


class AmapMapView:
  """Draws the floating cast window; owns the decoded frame texture."""

  def __init__(self) -> None:
    self._settings = TimedSnapshotCache(AmapMapSettings(), lambda: read_amap_settings(ui_state.params))
    self._last_rect = rl.Rectangle(0, 0, 0, 0)
    self._disabled_cleared = False
    self._reserve_cache = (-1e9, 0)
    self._last_state = ""

    self._cast_bytes: bytes | None = None
    self._cast_format = 0
    self._cast_seq = -1
    self._cast_at = -1e9
    self._cast_texture: rl.Texture | None = None
    self._cast_decoded_seq = -1
    self._cast_failures = 0
    # 圆角遮罩按贴图尺寸缓存
    self._mask = None
    self._mask_key = (0, 0)
    # Window shape follows the cast frame; 16:9 until the first frame lands.
    self._aspect = 16.0 / 9.0
    # Drag state; offset is None until the persisted value is loaded.
    self._offset: tuple[int, int] | None = None
    self._corner = -1
    self._dragging = False
    self._grab = (0.0, 0.0)

  def _log_state(self, state: str) -> None:
    """One log line per state change: the window is silent by design otherwise."""
    if state == self._last_state:
      return
    self._last_state = state
    print(f"amap cast: {state}", flush=True)
    try:
      cloudlog.info(f"amap cast: {state}")
    except Exception:
      pass

  # -- placement -----------------------------------------------------------

  @staticmethod
  def _auto_bottom_reserve() -> int:
    """BIG UI's carrot HUD owns the bottom-left; keep the window above it."""
    try:
      if not gui_app.big_ui():
        return 0
    except Exception:
      return 0
    try:
      show_device_state = ui_state.params.get_bool("ShowDeviceState")
    except Exception:
      show_device_state = True
    return BIG_UI_HUD_RESERVE if show_device_state else BIG_UI_HUD_RESERVE_COMPACT

  def _bottom_reserve(self, settings: AmapMapSettings, now: float) -> int:
    if settings.bottom_reserve >= 0:
      return settings.bottom_reserve
    cached_at, cached = self._reserve_cache
    if now - cached_at >= AUTO_RESERVE_INTERVAL_S:
      cached = self._auto_bottom_reserve()
      self._reserve_cache = (now, cached)
    return cached

  # -- state ---------------------------------------------------------------

  def update(self, sm, now: float) -> None:
    settings = self._settings.refresh(now)
    if not settings.enabled:
      return
    frame = read_cast_frame(sm)
    if frame is not None:
      payload, fmt, sequence = frame
      # SubMaster 会一直返回最后一帧，所以只在序号变化时刷新时间，
      # 否则断流后 now - _cast_at 永远很小，窗口不会隐藏。
      if sequence != self._cast_seq:
        self._cast_at = now
      self._cast_bytes = payload
      self._cast_format = fmt
      self._cast_seq = sequence

  # -- gpu resources -------------------------------------------------------

  def _release_texture(self) -> None:
    if self._cast_texture is not None:
      rl.unload_texture(self._cast_texture)
      self._cast_texture = None
      self._cast_decoded_seq = -1

  def _corner_mask(self, width: int, height: int):
    """画面本身的圆角遮罩（按贴图尺寸缓存，只在尺寸变化时重建）。"""
    key = (width, height)
    if self._mask_key == key:
      return self._mask
    self._mask_key = key

    radius = int(round(ROUNDNESS * min(width, height) / 2.0))
    if radius <= 0:
      self._mask = None
      return None

    from PIL import Image, ImageDraw

    supersample = 4  # 4x 画再缩小，边缘更顺滑
    big = Image.new("L", (width * supersample, height * supersample), 0)
    ImageDraw.Draw(big).rounded_rectangle(
      (0, 0, width * supersample - 1, height * supersample - 1),
      radius=radius * supersample, fill=255,
    )
    self._mask = big.resize((width, height), Image.LANCZOS)
    return self._mask

  def _decode_cast_image(self) -> rl.Image | None:
    if self._cast_bytes is None:
      return None
    try:
      import io

      from PIL import Image

      with Image.open(io.BytesIO(self._cast_bytes)) as pil_image:
        rgba = pil_image.convert("RGBA")
        width, height = rgba.size
        # 画面圆角：直接给贴图加 alpha 遮罩，四角就会透出后面的摄像头画面
        mask = self._corner_mask(width, height)
        if mask is not None:
          rgba.putalpha(mask)
        pixels = rgba.tobytes()
      image = rl.gen_image_color(width, height, rl.WHITE)
      # gen_image_color allocates PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, i.e. RGBA.
      rl.ffi.memmove(image.data, pixels, width * height * 4)
      return image
    except Exception as exc:
      self._cast_failures += 1
      if self._cast_failures <= 3:
        cloudlog.warning(f"amap cast: decode failed: {exc}")
      return None

  def _cast_texture_for(self) -> rl.Texture | None:
    if self._cast_bytes is None:
      return None
    if self._cast_texture is not None and self._cast_decoded_seq == self._cast_seq:
      return self._cast_texture

    image = self._decode_cast_image()
    self._cast_decoded_seq = self._cast_seq
    if image is None:
      return self._cast_texture
    self._release_texture()
    self._cast_texture = rl.load_texture_from_image(image)
    rl.unload_image(image)
    rl.set_texture_filter(self._cast_texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    return self._cast_texture

  # -- drawing -------------------------------------------------------------

  def render(self, outer: rl.Rectangle, sm, now: float | None = None) -> None:
    now = time.monotonic() if now is None else now
    self.update(sm, now)

    settings = self._settings.value
    if not settings.enabled:
      if not self._disabled_cleared:
        self._release_texture()
        self._disabled_cleared = True
      self._log_state("disabled (AmapMapEnabled=0)")
      return
    self._disabled_cleared = False

    # Decode first: the window shape follows the frame that will be drawn.
    fresh = self._cast_bytes is not None and now - self._cast_at <= CAST_STALE_S
    texture = self._cast_texture_for() if fresh else None
    if texture is not None:
      self._aspect = texture.width / max(1, texture.height)
    elif not fresh:
      self._release_texture()

    # 没有画面（未连接/断流）时整个窗口隐藏，不显示占位框
    if texture is None:
      self._last_rect = rl.Rectangle(0, 0, 0, 0)
      age = now - self._cast_at
      self._log_state("hidden (no cast frames)" if self._cast_bytes is None
                      else f"hidden (cast stale {age:.1f}s)")
      return

    size = settings.size or auto_window_size(outer.width, outer.height)
    # `size` is the window's short side; the long side follows the cast frame.
    if self._aspect >= 1.0:
      width, height = size * self._aspect, float(size)
    else:
      width, height = float(size), size / self._aspect
    max_height = outer.height * MAX_HEIGHT_RATIO
    if height > max_height:
      height = max_height
      width = height * self._aspect

    base = corner_rect(outer, settings.corner, settings.margin, int(round(width)),
                       self._bottom_reserve(settings, now), self._aspect)
    if self._offset is None:
      self._offset = effective_offset(settings.offset_x, settings.offset_y,
                                      settings.offset_corner, settings.corner)
    self._corner = settings.corner
    x, y = clamp_position(base.x + self._offset[0], base.y + self._offset[1],
                          base.width, base.height,
                          outer.x, outer.y, outer.width, outer.height)
    window = self._handle_drag(rl.Rectangle(x, y, base.width, base.height), base, outer,
                               settings.border)
    self._last_rect = window
    if window.width < MIN_WINDOW_SIZE:
      self._log_state(f"window-too-small ({window.width:.0f}px)")
      return

    self._draw_chrome(window, outer, texture=texture, opacity=settings.opacity,
                      border=settings.border)
    self._log_state(f"cast {window.width:.0f}x{window.height:.0f} at "
                    f"({window.x:.0f},{window.y:.0f}) src={texture.width}x{texture.height} "
                    f"seq={self._cast_seq}")

  # -- dragging ------------------------------------------------------------

  @staticmethod
  def _frame_hit_rect(window: rl.Rectangle, border: int) -> rl.Rectangle:
    # 边框很细/没有时也要留出一点可抓取的范围
    pad = max(int(border), MIN_HIT_PAD)
    return rl.Rectangle(window.x - pad, window.y - pad,
                        window.width + 2 * pad, window.height + 2 * pad)

  def _handle_drag(self, window: rl.Rectangle, base: rl.Rectangle,
                   outer: rl.Rectangle, border: int) -> rl.Rectangle:
    """按下窗口即可拖动；松手后把偏移写回 Params，重启后保持。"""
    mouse = rl.get_mouse_position()
    pressed = rl.is_mouse_button_down(0)

    if not self._dragging:
      if pressed and rl.check_collision_point_rec(mouse, self._frame_hit_rect(window, border)):
        self._dragging = True
        self._grab = (mouse.x - window.x, mouse.y - window.y)
      return window

    if not pressed:
      self._dragging = False
      self._persist_offset()
      return window

    x, y = clamp_position(mouse.x - self._grab[0], mouse.y - self._grab[1],
                          window.width, window.height,
                          outer.x, outer.y, outer.width, outer.height)
    self._offset = (int(round(x - base.x)), int(round(y - base.y)))
    return rl.Rectangle(x, y, window.width, window.height)

  def _persist_offset(self) -> None:
    if self._offset is None:
      return
    try:
      ui_state.params.put_int("AmapMapOffsetX", self._offset[0])
      ui_state.params.put_int("AmapMapOffsetY", self._offset[1])
      ui_state.params.put_int("AmapMapOffsetCorner", self._corner)
    except Exception as exc:
      self._log_state(f"offset persist failed: {exc}")

  def _draw_chrome(self, window: rl.Rectangle, outer: rl.Rectangle,
                   texture: rl.Texture | None, opacity: int, border: int) -> None:
    """内容贴图 + 可选细描边，整体按 opacity 透明；border=0 时完全无边框。"""
    ratio = max(0.0, min(1.0, opacity / 100.0))
    border = max(0, int(border))

    if border > 0:
      shadow = rl.Rectangle(window.x + 2, window.y + 3, window.width, window.height)
      rl.draw_rectangle_rounded(shadow, ROUNDNESS, 10, rl.Color(0, 0, 0, int(90 * ratio)))

    rl.begin_scissor_mode(int(window.x), int(window.y), int(window.width), int(window.height))
    if texture is not None:
      x, y, width, height = fit_rect(window.x, window.y, window.width, window.height,
                                     float(texture.width), float(texture.height))
      # origin (0, 0) keeps the quad exactly at `dest` (raylib offsets by -origin).
      # tint alpha < 255：让后面的摄像头画面透出来
      rl.draw_texture_pro(texture, rl.Rectangle(0, 0, float(texture.width), float(texture.height)),
                          rl.Rectangle(x, y, width, height), rl.Vector2(0, 0), 0.0,
                          rl.Color(255, 255, 255, int(255 * ratio)))
    rl.end_scissor_mode()
    # Re-arm the caller's clip region: raylib's end_scissor_mode() disables it.
    rl.begin_scissor_mode(int(outer.x), int(outer.y), int(outer.width), int(outer.height))

    if border > 0:
      # 描边半径必须跟贴图的圆角遮罩一致（遮罩按贴图像素算、贴图会被缩放）
      if texture is not None:
        _, _, quad_w, quad_h = fit_rect(window.x, window.y, window.width, window.height,
                                        float(texture.width), float(texture.height))
        scale = min(quad_w / max(1, texture.width), quad_h / max(1, texture.height))
        radius = ROUNDNESS * min(texture.width, texture.height) / 2.0 * scale
      else:
        radius = ROUNDNESS * min(window.width, window.height) / 2.0
      min_side = max(1.0, min(window.width, window.height))
      roundness = max(0.0, min(0.5, 2.0 * radius / min_side))
      rl.draw_rectangle_rounded_lines_ex(window, roundness, 8, border,
                                        rl.Color(FRAME_COLOR.r, FRAME_COLOR.g,
                                                 FRAME_COLOR.b, int(FRAME_COLOR.a * ratio)))

  # -- lifecycle -----------------------------------------------------------

  def close(self) -> None:
    self._release_texture()

  @property
  def rect(self) -> rl.Rectangle:
    return self._last_rect
