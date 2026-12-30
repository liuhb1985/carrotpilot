import atexit
import cffi
import math
import os
import queue
import re
import time
import signal
import sys
import struct
import pyray as rl
import threading
import platform
import subprocess
from contextlib import contextmanager
from collections.abc import Callable, Iterable
from collections import deque
from enum import IntEnum, StrEnum
from pathlib import Path
from typing import NamedTuple
from importlib.resources import as_file
from openpilot.common.basedir import BASEDIR
from openpilot.common.swaglog import cloudlog
from openpilot.common.params import Params
from openpilot.system.hardware import HARDWARE, PC
from openpilot.system.ui.lib.multilang import multilang
from openpilot.system.ui.lib import evdev_touch
from openpilot.system.ui.lib.evdev_touch import EvdevTouch
from openpilot.common.realtime import Ratekeeper
import datetime

#_DEFAULT_FPS = int(os.getenv("FPS", {'tizi': 20}.get(HARDWARE.get_device_type(), 60)))
_DEFAULT_FPS = 20 
FPS_LOG_INTERVAL = 5  # Seconds between logging FPS drops
FPS_DROP_THRESHOLD = 0.9  # FPS drop threshold for triggering a warning
FPS_CRITICAL_THRESHOLD = 0.5  # Critical threshold for triggering strict actions
MOUSE_THREAD_RATE = 140  # touch controller runs at 140Hz
MAX_TOUCH_SLOTS = 2
TOUCH_HISTORY_TIMEOUT = 3.0  # Seconds before touch points fade out

# 设备(comma)参考逻辑分辨率，等价旧版 Qt 的 DEVICE_SCREEN_SIZE
DEVICE_SCREEN_SIZE = (2160, 1080)
# FULLSCREEN: 未设置 = 按显示器分辨率自动判断; "1" = 强制全屏; "0" = 强制窗口(仅 PC 有效)
FULLSCREEN = os.getenv("FULLSCREEN")
# PC 全屏偏好的持久化参数键(在 UI 设置菜单里切换)
FULLSCREEN_PARAM = "PCFullscreen"

TOUCH_EVENT_DEVICE = "/dev/input/by-path/platform-894000.i2c-event"
EVENT_FORMAT = "llHHi"
EVENT_SIZE = struct.calcsize(EVENT_FORMAT)
EV_SYN, EV_KEY, EV_ABS = 0x00, 0x01, 0x03
SYN_REPORT = 0x00
BTN_TOUCH = 0x14a
ABS_MT_SLOT = 0x2f
ABS_MT_TRACKING_ID = 0x39

BIG_UI = os.getenv("BIG", "0") == "1"
ENABLE_VSYNC = os.getenv("ENABLE_VSYNC", "0") == "1"
SHOW_FPS = os.getenv("SHOW_FPS") == "1"
SHOW_TOUCHES = os.getenv("SHOW_TOUCHES") == "1"
STRICT_MODE = os.getenv("STRICT_MODE") == "1"
SCALE = float(os.getenv("SCALE", "1.0"))
GRID_SIZE = int(os.getenv("GRID", "0"))
PROFILE_RENDER = int(os.getenv("PROFILE_RENDER", "0"))
PROFILE_STATS = int(os.getenv("PROFILE_STATS", "100"))  # Number of functions to show in profile output
RECORD = os.getenv("RECORD") == "1"
RECORD_OUTPUT = str(Path(os.getenv("RECORD_OUTPUT", "output")).with_suffix(".mp4"))
RECORD_QUALITY = int(os.getenv("RECORD_QUALITY", "23"))  # Dynamic bitrate quality level (CRF); 0 is lossless (bigger size), max is 51, default is 23 for x264
RECORD_BITRATE = os.getenv("RECORD_BITRATE", "")  # Target bitrate e.g. "2000k" (overrides RECORD_QUALITY when set)
RECORD_SPEED = int(os.getenv("RECORD_SPEED", "1"))  # Speed multiplier
OFFSCREEN = os.getenv("OFFSCREEN") == "1"  # Disable FPS limiting for fast offline rendering

GL_VERSION = """
#version 300 es
precision highp float;
"""
if platform.system() == "Darwin":
  GL_VERSION = """
    #version 330 core
  """

BURN_IN_MODE = "BURN_IN" in os.environ
BURN_IN_VERTEX_SHADER = GL_VERSION + """
in vec3 vertexPosition;
in vec2 vertexTexCoord;
uniform mat4 mvp;
out vec2 fragTexCoord;
void main() {
  fragTexCoord = vertexTexCoord;
  gl_Position = mvp * vec4(vertexPosition, 1.0);
}
"""
BURN_IN_FRAGMENT_SHADER = GL_VERSION + """
in vec2 fragTexCoord;
uniform sampler2D texture0;
out vec4 fragColor;
void main() {
  vec4 sampled = texture(texture0, fragTexCoord);
  float intensity = sampled.b;
  // Map blue intensity to green -> yellow -> red to highlight burn-in risk.
  vec3 start = vec3(0.0, 1.0, 0.0);
  vec3 middle = vec3(1.0, 1.0, 0.0);
  vec3 end = vec3(1.0, 0.0, 0.0);
  vec3 gradient = mix(start, middle, clamp(intensity * 2.0, 0.0, 1.0));
  gradient = mix(gradient, end, clamp((intensity - 0.5) * 2.0, 0.0, 1.0));
  fragColor = vec4(gradient, sampled.a);
}
"""

DEFAULT_TEXT_SIZE = 60
DEFAULT_TEXT_COLOR = rl.Color(255, 255, 255, int(255 * 0.9))

# Qt draws fonts accounting for ascent/descent differently, so compensate to match old styles
# The real scales for the fonts below range from 1.212 to 1.266
FONT_SCALE = 1.242 if BIG_UI else 1.16

ASSETS_DIR = Path(BASEDIR) / "openpilot" / "selfdrive" / "assets"
FONT_DIR = ASSETS_DIR.joinpath("fonts")
FONT_SOURCE_EXTS = (".ttf", ".otf")

# CJK 回退字体（移植自 sunnypilot-pc）：OpFont 内置完整中文字形。
# .fnt 图集只烘焙了 .po 里出现过的字符，.po 之外的文字（硬编码告警、设置项、
# 导航/雷达标签等）会缺字不显示；这里改为运行时从 .otf 加载，字符集取
# 当前语言 .po + 硬编码中文源码，覆盖更完整。
CJK_FALLBACK_LANGUAGES = ("zh-CHS", "zh-CHT")
CJK_TEXT_GLOBS = (
  "openpilot/selfdrive/selfdrived/events.py",
  "openpilot/selfdrive/carrot_settings.json",
  "openpilot/selfdrive/carrot/carrot_serv.py",
  "openpilot/selfdrive/carrot/server/services/*.py",
  "openpilot/selfdrive/ui/onroad/*.py",
  "openpilot/selfdrive/ui/mici/onroad/*.py",
  "openpilot/selfdrive/ui/mici/layouts/*.py",
  "openpilot/selfdrive/ui/mici/layouts/settings/*.py",
  "openpilot/selfdrive/ui/layouts/settings/*.py",
)


class FontWeight(StrEnum):
  NORMAL = "Inter-Regular.fnt" if BIG_UI else "Inter-Medium.fnt"
  MEDIUM = "Inter-Medium.fnt"
  BOLD = "Inter-Bold.fnt"
  SEMI_BOLD = "Inter-SemiBold.fnt"
  PRETENDARD = "Pretendard-SemiBold.fnt"
  UNIFONT = "unifont.fnt"

  # 中文/日文/韩文/泰文回退字体：直接加载 OpFont-Regular.otf（含 CJK 字形），
  # 仅在 requires_unifont() 的语言下启用，避免常驻大字体纹理
  CJK = "OpFont-Regular.otf"

  # Small UI fonts
  DISPLAY_REGULAR = "Inter-Regular.fnt"
  ROMAN = "Inter-Regular.fnt"
  #DISPLAY = "Inter-Bold.fnt"
  DISPLAY = "KaiGenGothicKR-Bold.fnt"


class TextAlignment(IntEnum):
  LEFT = 0
  CENTER = 1
  RIGHT = 2


class TextAlignmentVertical(IntEnum):
  TOP = 0
  MIDDLE = 1
  BOTTOM = 2


_KOREAN_TEXT_RE = re.compile(r"[\u1100-\u11ff\u3130-\u318f\uac00-\ud7a3]")


def font_fallback(font: rl.Font, text: str | bytes | None = None) -> rl.Font:
  """Keep locale fallback and also render Korean text in other locales."""
  if not gui_app.has_font(FontWeight.DISPLAY):
    return font
  if multilang.requires_unifont():
    # 中文优先用 OpFont（含完整中文字形，字符集覆盖 .po 之外的硬编码中文）；
    # 日/韩/泰仍走原 KaiGen 图集，避免韩文/泰文字形缺失
    if multilang.language in CJK_FALLBACK_LANGUAGES and gui_app.has_font(FontWeight.CJK):
      return gui_app.font(FontWeight.CJK)
    return gui_app.font(FontWeight.DISPLAY)
  if isinstance(text, bytes):
    text = text.decode("utf-8", errors="replace")
  # Non-ASCII punctuation, Latin accents and emoji do not require a font change.
  if isinstance(text, str) and _KOREAN_TEXT_RE.search(text):
    return gui_app.font(FontWeight.DISPLAY)
  return font


class MousePos(NamedTuple):
  x: float
  y: float


class MousePosWithTime(NamedTuple):
  x: float
  y: float
  t: float


class MouseEvent(NamedTuple):
  pos: MousePos
  slot: int
  left_pressed: bool
  left_released: bool
  left_down: bool
  t: float


class MouseState:
  def __init__(self, scale: float = 1.0, offset: tuple[float, float] = (0.0, 0.0)):
    self._scale = scale
    self._offset = offset
    self._events: deque[MouseEvent] = deque(maxlen=MOUSE_THREAD_RATE)  # bound event list
    self._prev_mouse_event: list[MouseEvent | None] = [None] * MAX_TOUCH_SLOTS

    self._slot_active: list[bool] = [False] * MAX_TOUCH_SLOTS
    self._cur_slot = 0
    self._saw_mt = False

    # PC 上 raylib 的触摸接口只是 GLFW 的鼠标：窗口系统不把触摸设备仿真成
    # 指针时界面完全收不到触摸。这里直接读内核 evdev，读不到设备再退回鼠标。
    self._evdev: EvdevTouch | None = None
    # 触摸被系统仿真成指针时会重复产生一套鼠标事件，手指按下期间全部丢弃
    self._proxy_suppressed = False
    self._proxy_prev: MouseEvent | None = None
    if PC and os.name == "posix" and evdev_touch.ENABLED:
      try:
        self._evdev = EvdevTouch(scale, offset, MAX_TOUCH_SLOTS, self._push_event)
      except Exception as e:
        self._evdev = None
        # 这段说明决定了触摸能不能用，除了写日志也要打到终端，否则只会静默退回鼠标
        cloudlog.warning(f"mouse: evdev 触摸不可用({e})，使用 raylib 鼠标")
        print(f"[evdev-touch] 触摸后端未启用: {e}", file=sys.stderr, flush=True)

    self._rk = Ratekeeper(MOUSE_THREAD_RATE, print_delay_threshold=None)
    self._lock = threading.Lock()
    self._exit_event = threading.Event()
    self._thread = None

  def set_transform(self, scale: float, offset: tuple[float, float]) -> None:
    # 全屏切换后更新缩放与居中偏移(触摸坐标由原始窗口像素换算到逻辑坐标)
    self._scale = scale
    self._offset = offset
    if self._evdev is not None:
      self._evdev.set_transform(scale, offset)

  def get_events(self) -> list[MouseEvent]:
    with self._lock:
      events = list(self._events)
      self._events.clear()
    return events

  def _push_event(self, x: float, y: float, slot: int, left_pressed: bool,
                  left_released: bool, left_down: bool, t: float) -> None:
    # evdev 触摸线程回调：坐标已是逻辑坐标，直接入队（供渲染循环取用）
    with self._lock:
      self._events.append(MouseEvent(MousePos(x, y), slot, left_pressed, left_released, left_down, t))

  def start(self):
    if PC:
      # 桌面端不跑鼠标线程：evdev 触摸在自己的线程里读，鼠标由渲染循环轮询
      if self._evdev is not None:
        self._evdev.start()
      self._sync_evdev_geometry()
      return
    self._exit_event.clear()
    if self._thread is None or not self._thread.is_alive():
      self._thread = threading.Thread(target=self._run_thread, daemon=True)
      self._thread.start()

  def stop(self):
    if self._evdev is not None:
      self._evdev.stop()
    self._exit_event.set()
    if self._thread is not None and self._thread.is_alive():
      self._thread.join()

  def _run_thread(self):
    touch_fd = self._open_touch_device()
    try:
      while not self._exit_event.is_set():
        rl.poll_input_events()
        if touch_fd is not None:
          self._read_touch_events(touch_fd)
        else:
          self._handle_mouse_event()
        self._rk.keep_time()
    finally:
      if touch_fd is not None:
        os.close(touch_fd)

  def _open_touch_device(self) -> int | None:
    if PC:
      return None
    try:
      return os.open(TOUCH_EVENT_DEVICE, os.O_RDONLY | os.O_NONBLOCK)
    except OSError as e:
      cloudlog.warning(f"mouse: using raylib touch, can't open {TOUCH_EVENT_DEVICE}: {e}")
      return None

  def _read_touch_events(self, fd: int) -> None:
    try:
      data = os.read(fd, EVENT_SIZE * 64)
    except (BlockingIOError, OSError):
      return

    for off in range(0, len(data) - EVENT_SIZE + 1, EVENT_SIZE):
      _sec, _usec, etype, code, value = struct.unpack(EVENT_FORMAT, data[off:off + EVENT_SIZE])
      if etype == EV_ABS:
        if code == ABS_MT_SLOT:
          self._cur_slot = value
        elif code == ABS_MT_TRACKING_ID:
          self._saw_mt = True
          if 0 <= self._cur_slot < MAX_TOUCH_SLOTS:
            self._slot_active[self._cur_slot] = value != -1
      elif etype == EV_KEY and code == BTN_TOUCH and not self._saw_mt:
        self._slot_active[0] = value != 0
      elif etype == EV_SYN and code == SYN_REPORT:
        for slot in range(MAX_TOUCH_SLOTS):
          self._append_event(slot, self._slot_active[slot])

  def _handle_mouse_event(self):
    if PC:
      # 桌面端统一走鼠标代理：有 evdev 触摸时它只处理物理鼠标，
      # 没有触摸设备时它就是唯一输入（raylib 的触摸接口在桌面并不可靠）
      self._sync_evdev_geometry()
      self._poll_mouse_proxy()
      return
    for slot in range(MAX_TOUCH_SLOTS):
      self._append_event(slot, rl.is_mouse_button_down(slot))

  def _sync_evdev_geometry(self):
    """把显示器分辨率与窗口位置同步给 evdev：触摸屏覆盖整个显示器，
    UI 窗口只占其中一块或居中留黑边，触摸才能像鼠标一样映射到逻辑坐标。"""
    if self._evdev is None:
      return
    try:
      display_w, display_h = rl.get_monitor_width(0), rl.get_monitor_height(0)
      if rl.is_window_fullscreen():
        # 全屏时窗口铺满显示器，只剩居中黑边偏移
        win_x, win_y = 0, 0
      else:
        pos = rl.get_window_position()
        win_x, win_y = int(pos.x), int(pos.y)
      self._evdev.set_geometry(display_w, display_h, win_x, win_y)
    except Exception:
      pass

  def _poll_mouse_proxy(self):
    """桌面端鼠标输入，占用 slot 0。

    只在按键按下期间产生事件，静置的光标不产生任何事件；如果系统把触摸
    仿真成指针，手指按下期间这套鼠标事件会被丢弃，避免同一次触摸产生
    两份互相干扰的事件（滑动速度会被算坏）。
    """
    try:
      down = rl.is_mouse_button_down(0)
    except Exception:
      return

    if self._evdev is not None and self._evdev.touch_active:
      self._proxy_suppressed = self._proxy_suppressed or down
      return
    if self._proxy_suppressed:
      # 这套鼠标事件来自触摸仿真，连稍后到达的释放一起丢掉
      if not down:
        self._proxy_suppressed = False
        self._proxy_prev = None
      return

    prev = self._proxy_prev
    prev_down = prev.left_down if prev is not None else False
    if not (down or prev_down):
      return

    # set_mouse_scale/set_mouse_offset 已在建窗口时设置，这里已是逻辑坐标，
    # 不要再除一次 _scale，否则点击会偏移。
    mouse_pos = rl.get_mouse_position()
    ev = MouseEvent(MousePos(mouse_pos.x, mouse_pos.y), 0, down and not prev_down,
                    prev_down and not down, down, time.monotonic())
    if prev is None or ev[:-1] != prev[:-1]:
      with self._lock:
        self._events.append(ev)
      self._proxy_prev = ev

  def _append_event(self, slot: int, down: bool) -> None:
    prev = self._prev_mouse_event[slot]
    prev_down = prev.left_down if prev is not None else False
    pressed = down and not prev_down
    released = prev_down and not down

    if down:
      mouse_pos = rl.get_touch_position(slot)
      # 触摸坐标为原始窗口像素: 先减去居中偏移, 再按缩放换算到逻辑坐标
      x = (mouse_pos.x - self._offset[0]) / self._scale if self._scale != 1.0 else mouse_pos.x - self._offset[0]
      y = (mouse_pos.y - self._offset[1]) / self._scale if self._scale != 1.0 else mouse_pos.y - self._offset[1]
      pos = MousePos(x, y)
    else:
      pos = prev.pos if prev is not None else MousePos(0.0, 0.0)

    ev = MouseEvent(pos, slot, pressed, released, down, time.monotonic())

    if prev is None or ev[:-1] != prev[:-1]:
      with self._lock:
        self._events.append(ev)
      self._prev_mouse_event[slot] = ev


def _make_framebuffer_reader():
  if PC:
    return rl.rl_get_active_framebuffer

  # The ES2 raylib build stubs rlGetActiveFramebuffer to zero. Allocate once;
  # the real ES2 binding query then needs no per-frame allocation or API lookup.
  ffi = cffi.FFI()
  ffi.cdef('void glGetIntegerv(unsigned int pname, int *data);')
  gles = ffi.dlopen('libGLESv2.so')
  binding = ffi.new('int *')

  def read_framebuffer():
    gles.glGetIntegerv(0x8CA6, binding)  # GL_FRAMEBUFFER_BINDING (ES2)
    return binding[0]

  return read_framebuffer


class GuiApplication:
  def __init__(self, width: int | None = None, height: int | None = None):
    # Capture the actual target after BeginDrawing: PLATFORM_COMMA binds its
    # internal rotated_fb even when screen recording is disabled.
    self.render_framebuffer = 0
    self._read_framebuffer = rl.rl_get_active_framebuffer
    self._set_log_callback()

    self._fonts: dict[FontWeight, rl.Font] = {}
    self._width = width if width is not None else GuiApplication._default_width()
    self._height = height if height is not None else GuiApplication._default_height()

    #   自动判断: 显示器宽或高小于设备屏幕时全屏(如 1920x1080 屏)。
    self._monitor_size: tuple[int, int] | None = self._get_monitor_size() if PC else None
    self._fullscreen = self._resolve_fullscreen()

    # 计算缩放、缩放后尺寸以及逻辑画布尺寸(全屏时画布扩展到屏幕比例，内容自适应重排)
    self._scale = 1.0
    self._scaled_width = 0
    self._scaled_height = 0
    self._canvas_width = self._width
    self._canvas_height = self._height
    self._offset_x = 0.0
    self._offset_y = 0.0
    self._recompute_layout()

    self._render_texture: rl.RenderTexture | None = None
    self._burn_in_shader: rl.Shader | None = None
    self._ffmpeg_proc: subprocess.Popen | None = None
    self._ffmpeg_queue: queue.Queue | None = None
    self._ffmpeg_thread: threading.Thread | None = None
    self._ffmpeg_stop_event: threading.Event | None = None
    self._textures: dict[str, rl.Texture] = {}
    self._target_fps: int = _DEFAULT_FPS
    self._last_fps_log_time: float = time.monotonic()
    self._frame = 0
    self._window_close_requested = False
    self._nav_stack: list[object] = []
    self._nav_stack_ticks: list[Callable[[], None]] = []
    self._nav_stack_widgets_to_render = 1 if self.big_ui() else 2

    self._mouse = MouseState(self._scale, (self._offset_x, self._offset_y))
    self._mouse_events: list[MouseEvent] = []
    self._last_mouse_event: MouseEvent = MouseEvent(MousePos(0, 0), 0, False, False, False, 0.0)

    self._should_render = True

    # Debug variables
    self._mouse_history: deque[MousePosWithTime] = deque(maxlen=MOUSE_THREAD_RATE)
    self._show_touches = SHOW_TOUCHES
    self._show_fps = SHOW_FPS
    self._grid_size = GRID_SIZE
    self._profile_render_frames = PROFILE_RENDER
    self._render_profiler = None
    self._render_profile_start_time = None

    self._record_enabled = False
    self._record_dir = Path("/data/media/0/videos")
    self._record_max_sec = 60
    self._record_t0 = 0.0
    self._record_every_n = 3
    self._record_frame_idx = 0

  def _new_record_path(self) -> Path:
    self._record_dir.mkdir(parents=True, exist_ok=True)
    name = datetime.datetime.now().strftime("%Y%m%d-%H%M%S") + ".mp4"
    return self._record_dir / name
  
  def start_recording(self):
    if self._record_enabled:
      return

    self._ensure_render_texture_for_recording()
    if not self._render_texture:
      return

    out_path = self._new_record_path()
    self._init_ffmpeg(out_path)

    self._record_enabled = True
    self._record_t0 = time.monotonic()
    print(f"[REC] start -> {out_path}")

  def stop_recording(self):
    if not self._record_enabled:
      return
    self._record_enabled = False
    self.close_ffmpeg()  # application.py에 이미 있는 close_ffmpeg 그대로 사용
    print("[REC] stop")

  def toggle_recording(self):
    if self._record_enabled:
      self.stop_recording()
    else:
      self.start_recording()

  def is_recording(self) -> bool:
    return self._record_enabled

  def _ensure_render_texture_for_recording(self):
    if self._render_texture is None:
      self._render_texture = rl.load_render_texture(self._canvas_width, self._canvas_height)
      rl.set_texture_filter(self._render_texture.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)

  def _release_unused_render_texture(self):
    # Only at a frame boundary: a widget can stop recording inside texture mode.
    # Preserve targets required by scaling, burn-in visualization or CLI recording.
    if self._render_texture is not None and not (self._record_enabled or RECORD or BURN_IN_MODE or self._scale != 1.0):
      rl.unload_render_texture(self._render_texture)
      self._render_texture = None

  def _init_ffmpeg(self, out_path: Path):
    self.close_ffmpeg()

    # 내부 튜닝(원하면 여기만 조절)
    record_quality = 23          # CRF
    record_bitrate = ""          # e.g. "2000k" (원하면 사용)
    record_speed = 1             # 배속(출력 fps = 입력 fps * speed)
    preset = "ultrafast"

    fps = self._target_fps if self._target_fps > 0 else _DEFAULT_FPS
    # Frames reach ffmpeg only every `_record_every_n` render frames, so the
    # declared input rate must match that real capture rate; otherwise the
    # encoded video plays back exactly `_record_every_n` times too fast.
    capture_fps = fps / max(1, self._record_every_n)
    output_fps = fps * record_speed

    ffmpeg_args = [
      "ffmpeg",
      "-v", "warning",
      "-nostats",
      "-f", "rawvideo",
      "-pix_fmt", "rgba",
      "-s", f"{self._canvas_width}x{self._canvas_height}",
      "-r", f"{capture_fps:g}",
      "-i", "pipe:0",
      "-vf", "vflip,format=yuv420p",
      "-r", str(output_fps),
      "-c:v", "libx264",
      "-preset", preset,
      "-crf", str(record_quality),
    ]

    if record_bitrate:
      ffmpeg_args += ["-b:v", record_bitrate, "-maxrate", record_bitrate, "-bufsize", record_bitrate]

    ffmpeg_args += [
      "-y",
      "-f", "mp4",
      str(out_path),
    ]

    self._ffmpeg_proc = subprocess.Popen(ffmpeg_args, stdin=subprocess.PIPE)
    self._ffmpeg_queue = queue.Queue(maxsize=8) # 60 -> 8, 메모리 사용량 줄이기 위해 버퍼 크기 감소
    self._ffmpeg_stop_event = threading.Event()
    self._ffmpeg_thread = threading.Thread(target=self._ffmpeg_writer_thread, daemon=True)
    self._ffmpeg_thread.start()

  def close_ffmpeg(self):
    if self._ffmpeg_thread is not None:
      self._ffmpeg_stop_event.set()
      try:
        self._ffmpeg_queue.put(None, timeout=1.0)
      except Exception:
        pass
      self._ffmpeg_thread.join(timeout=30)

    if self._ffmpeg_proc is not None:
      try:
        if self._ffmpeg_proc.stdin:
          try:
            self._ffmpeg_proc.stdin.flush()
          except Exception:
            pass
          self._ffmpeg_proc.stdin.close()
        try:
          self._ffmpeg_proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
          self._ffmpeg_proc.terminate()
          self._ffmpeg_proc.wait()
      except Exception:
        try:
          self._ffmpeg_proc.kill()
        except Exception:
          pass

    self._ffmpeg_proc = None
    self._ffmpeg_queue = None
    self._ffmpeg_thread = None
    self._ffmpeg_stop_event = None  

  @property
  def frame(self):
    return self._frame

  def set_show_touches(self, show: bool):
    self._show_touches = show

  def set_show_fps(self, show: bool):
    self._show_fps = show

  @property
  def show_touches(self) -> bool:
    return self._show_touches

  @property
  def target_fps(self):
    return self._target_fps

  def request_close(self):
    self._window_close_requested = True

  def init_window(self, title: str, fps: int = _DEFAULT_FPS, font_weights: Iterable[FontWeight] | None = None):
    with self._startup_profile_context():
      def _close(sig, frame):
        self.close()
        sys.exit(0)
      signal.signal(signal.SIGINT, _close)
      atexit.register(self.close)

      flags = rl.ConfigFlags.FLAG_MSAA_4X_HINT
      if ENABLE_VSYNC:
        flags |= rl.ConfigFlags.FLAG_VSYNC_HINT
      if self._fullscreen:
        flags |= rl.ConfigFlags.FLAG_FULLSCREEN_MODE
      elif PC:
        # 窗口模式下允许拖动边框放大/缩小，不置顶，随时可 Alt+Tab 切换
        flags |= rl.ConfigFlags.FLAG_WINDOW_RESIZABLE
      rl.set_config_flags(flags)

      # 全屏时用显示器原生分辨率建窗口，避免 GLFW 按请求尺寸去切换显示模式
      win_w, win_h = self._monitor_size if self._fullscreen else (self._scaled_width, self._scaled_height)
      rl.init_window(win_w, win_h, title)
      self._read_framebuffer = _make_framebuffer_reader()

      needs_render_texture = self._scale != 1.0 or BURN_IN_MODE or RECORD or self._fullscreen
      if self._scale != 1.0:
        rl.set_mouse_scale(1 / self._scale, 1 / self._scale)
      if self._offset_x != 0.0 or self._offset_y != 0.0:
        rl.set_mouse_offset(int(round(-self._offset_x)), int(round(-self._offset_y)))
      if needs_render_texture:
        self._render_texture = rl.load_render_texture(self._scaled_width, self._scaled_height)
        rl.set_texture_filter(self._render_texture.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)

      if RECORD:
        output_fps = fps * RECORD_SPEED
        ffmpeg_args = [
          'ffmpeg',
          '-v', 'warning',          # Reduce ffmpeg log spam
          '-nostats',               # Suppress encoding progress
          '-f', 'rawvideo',         # Input format
          '-pix_fmt', 'rgba',       # Input pixel format
          '-s', f'{self._scaled_width}x{self._scaled_height}',  # Input resolution
          '-r', str(fps),           # Input frame rate
          '-i', 'pipe:0',           # Input from stdin
          '-vf', 'vflip,format=yuv420p',  # Flip vertically and convert to yuv420p
          '-r', str(output_fps),    # Output frame rate (for speed multiplier)
          '-c:v', 'libx264',
          '-preset', 'veryfast',
          '-crf', str(RECORD_QUALITY)
        ]
        if RECORD_BITRATE:
          # NOTE: custom bitrate overrides crf setting
          ffmpeg_args += ['-b:v', RECORD_BITRATE, '-maxrate', RECORD_BITRATE, '-bufsize', RECORD_BITRATE]
        ffmpeg_args += [
          '-y',                     # Overwrite existing file
          '-f', 'mp4',              # Output format
          RECORD_OUTPUT,            # Output file path
        ]
        self._ffmpeg_proc = subprocess.Popen(ffmpeg_args, stdin=subprocess.PIPE)
        self._ffmpeg_queue = queue.Queue(maxsize=60)  # Buffer up to 60 frames
        self._ffmpeg_stop_event = threading.Event()
        self._ffmpeg_thread = threading.Thread(target=self._ffmpeg_writer_thread, daemon=True)
        self._ffmpeg_thread.start()

      # OFFSCREEN disables FPS limiting for fast offline rendering (e.g. clips)
      rl.set_target_fps(0 if OFFSCREEN else fps)

      self._target_fps = fps
      self._load_fonts(font_weights)
      self._patch_text_functions()
      self._patch_scissor_mode()
      if BURN_IN_MODE and self._burn_in_shader is None:
        self._burn_in_shader = rl.load_shader_from_memory(BURN_IN_VERTEX_SHADER, BURN_IN_FRAGMENT_SHADER)

      # PC 上 start() 只拉起 evdev 触摸线程，鼠标仍由渲染循环轮询
      self._mouse.start()

  @contextmanager
  def _startup_profile_context(self):
    if "PROFILE_STARTUP" not in os.environ:
      yield
      return

    import cProfile
    import io
    import pstats

    profiler = cProfile.Profile()
    start_time = time.monotonic()
    profiler.enable()

    # do the init
    yield

    profiler.disable()
    elapsed_ms = (time.monotonic() - start_time) * 1e3

    stats_stream = io.StringIO()
    pstats.Stats(profiler, stream=stats_stream).sort_stats("cumtime").print_stats(25)
    print("\n=== Startup profile ===")
    print(stats_stream.getvalue().rstrip())

    green = "\033[92m"
    reset = "\033[0m"
    print(f"{green}UI window ready in {elapsed_ms:.1f} ms{reset}")
    sys.exit(0)

  def _ffmpeg_writer_thread(self):
    """Background thread that writes frames to ffmpeg."""
    while True:
      try:
        data = self._ffmpeg_queue.get(timeout=1.0)
        if data is None:  # Sentinel to stop
          break
        self._ffmpeg_proc.stdin.write(data)
      except queue.Empty:
        if self._ffmpeg_stop_event.is_set():
          break
        continue
      except Exception:
        break

  def push_widget(self, widget: object):
    if widget in self._nav_stack:
      cloudlog.warning("Widget already in stack, cannot push again!")
      return

    # disable previous widget to prevent input processing
    if len(self._nav_stack) > 0:
      prev_widget = self._nav_stack[-1]
      # TODO: change these to touch_valid
      prev_widget.set_enabled(False)

    self._nav_stack.append(widget)
    widget.show_event()
    widget.set_enabled(True)

  def pop_widget(self, idx: int | None = None):
    # Pops widget instantly without animation
    if len(self._nav_stack) < 2:
      cloudlog.warning("At least one widget should remain on the stack, ignoring pop!")
      return

    idx_to_pop = len(self._nav_stack) - 1 if idx is None else idx
    if idx_to_pop <= 0 or idx_to_pop >= len(self._nav_stack):
      cloudlog.warning(f"Invalid index {idx_to_pop} to pop, ignoring!")
      return

    # only re-enable previous widget if popping top widget
    if idx_to_pop == len(self._nav_stack) - 1:
      prev_widget = self._nav_stack[idx_to_pop - 1]
      prev_widget.set_enabled(True)

    widget = self._nav_stack.pop(idx_to_pop)
    widget.hide_event()

  def pop_widgets_to(self, widget: object, callback: Callable[[], None] | None = None, instant: bool = False):
    # Pops middle widgets instantly without animation then dismisses top, animated out if NavWidget
    if widget not in self._nav_stack:
      cloudlog.warning("Widget not in stack, cannot pop to it!")
      return

    # Nothing to pop, ensure we still run callback
    top_widget = self._nav_stack[-1]
    if top_widget == widget:
      if callback:
        callback()
      return

    # instantly pop widgets in between, then dismiss top widget for animation
    while len(self._nav_stack) > 1 and self._nav_stack[-2] != widget:
      self.pop_widget(len(self._nav_stack) - 2)

    if not instant:
      top_widget.dismiss(callback)
    else:
      self.pop_widget()

  def get_active_widget(self):
    if len(self._nav_stack) > 0:
      return self._nav_stack[-1]
    return None

  def widget_in_stack(self, widget: object) -> bool:
    return widget in self._nav_stack

  def add_nav_stack_tick(self, tick_function: Callable[[], None]):
    if tick_function not in self._nav_stack_ticks:
      self._nav_stack_ticks.append(tick_function)

  def remove_nav_stack_tick(self, tick_function: Callable[[], None]):
    if tick_function in self._nav_stack_ticks:
      self._nav_stack_ticks.remove(tick_function)

  def set_should_render(self, should_render: bool):
    self._should_render = should_render

  def texture(self, asset_path: str, width: int | None = None, height: int | None = None,
              alpha_premultiply=False, keep_aspect_ratio=True, flip_x: bool = False) -> rl.Texture:
    if width is not None:
      width = round(width)
    if height is not None:
      height = round(height)

    cache_key = f"{asset_path}_{width}_{height}_{alpha_premultiply}_{keep_aspect_ratio}_{flip_x}"
    if cache_key in self._textures:
      return self._textures[cache_key]

    with as_file(ASSETS_DIR.joinpath(asset_path)) as fspath:
      image_obj = self._load_image_from_path(fspath.as_posix(), width, height, alpha_premultiply, keep_aspect_ratio, flip_x)
      texture_obj = self._load_texture_from_image(image_obj)

    # Set logical size so widget layout math stays at 1x coordinates
    if self._scale != 1.0 and width is not None and height is not None:
      texture_obj.width = width
      texture_obj.height = height

    self._textures[cache_key] = texture_obj
    return texture_obj

  def _load_image_from_path(self, image_path: str, width: int | None = None, height: int | None = None,
                            alpha_premultiply: bool = False, keep_aspect_ratio: bool = True, flip_x: bool = False) -> rl.Image:
    """Load and resize an image, storing it for later automatic unloading."""
    image = rl.load_image(image_path)

    if alpha_premultiply:
      rl.image_alpha_premultiply(image)

    # Scale up load size for sharper rendering, capped at source resolution
    if self._scale != 1.0 and width is not None and height is not None:
      width = min(int(width * self._scale), image.width)
      height = min(int(height * self._scale), image.height)

    if width is not None and height is not None:
      same_dimensions = image.width == width and image.height == height

      # Resize with aspect ratio preservation if requested
      if not same_dimensions:
        if keep_aspect_ratio:
          orig_width = image.width
          orig_height = image.height

          scale_width = width / orig_width
          scale_height = height / orig_height

          # Calculate new dimensions
          scale = min(scale_width, scale_height)
          new_width = int(orig_width * scale)
          new_height = int(orig_height * scale)

          rl.image_resize(image, new_width, new_height)
        else:
          rl.image_resize(image, width, height)
    else:
      assert keep_aspect_ratio, "Cannot resize without specifying width and height"

    if flip_x:
      rl.image_flip_horizontal(image)

    return image

  def _load_texture_from_image(self, image: rl.Image) -> rl.Texture:
    """Send image to GPU and unload original image."""
    texture = rl.load_texture_from_image(image)
    # Set texture filtering to smooth the result
    rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
    # prevent artifacts from wrapping coordinates
    rl.set_texture_wrap(texture, rl.TextureWrap.TEXTURE_WRAP_CLAMP)

    rl.unload_image(image)
    return texture

  def close_ffmpeg(self):
    th = self._ffmpeg_thread
    q = self._ffmpeg_queue
    ev = self._ffmpeg_stop_event
    proc = self._ffmpeg_proc

    # 먼저 참조 끊기(재진입/중복 호출 방지)
    self._ffmpeg_thread = None
    self._ffmpeg_queue = None
    self._ffmpeg_stop_event = None
    self._ffmpeg_proc = None

    # thread stop
    try:
      if th is not None and ev is not None:
        ev.set()
      if th is not None and q is not None:
        try:
          q.put_nowait(None)
        except Exception:
          pass
        th.join(timeout=30)
    except Exception:
      pass

    # proc stop
    if proc is not None:
      try:
        stdin = proc.stdin
        if stdin is not None:
          try:
            # 이미 닫혔으면 flush 금지
            if not getattr(stdin, "closed", False):
              try:
                stdin.flush()
              except Exception:
                pass
              try:
                stdin.close()
              except Exception:
                pass
          except Exception:
            pass

        try:
          proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
          try:
            proc.terminate()
          except Exception:
            pass
          try:
            proc.wait(timeout=5)
          except Exception:
            pass
      except Exception:
        try:
          proc.kill()
        except Exception:
          pass

  def close(self):
    if not rl.is_window_ready():
      return

    for texture in self._textures.values():
      rl.unload_texture(texture)
    self._textures = {}

    from openpilot.system.ui.lib import native_text, text_measure
    native_text.clear()
    text_measure._cache.clear()

    for font in self._fonts.values():
      rl.unload_font(font)
    self._fonts = {}

    if self._render_texture is not None:
      rl.unload_render_texture(self._render_texture)
      self._render_texture = None

    if self._burn_in_shader:
      rl.unload_shader(self._burn_in_shader)
      self._burn_in_shader = None

    self._mouse.stop()

    self.close_ffmpeg()

    self.stop_recording()
    self.close_ffmpeg()
    rl.close_window()

  @property
  def mouse_events(self) -> list[MouseEvent]:
    return self._mouse_events

  @property
  def last_mouse_event(self) -> MouseEvent:
    return self._last_mouse_event

  def render(self):
    try:
      if self._profile_render_frames > 0:
        import cProfile
        self._render_profiler = cProfile.Profile()
        self._render_profile_start_time = time.monotonic()
        self._render_profiler.enable()

      while not (self._window_close_requested or rl.window_should_close()):
        if PC:
          # Thread is not used on PC, need to manually add mouse events
          self._mouse._handle_mouse_event()

        # Store all mouse events for the current frame
        self._mouse_events = self._mouse.get_events()
        if len(self._mouse_events) > 0:
          self._last_mouse_event = self._mouse_events[-1]

        # Skip rendering when screen is off
        if not self._should_render:
          if PC:
            rl.poll_input_events()
          time.sleep(1 / self._target_fps)
          yield False
          continue

        self._handle_window_resize()
        self._release_unused_render_texture()
        # Start/stop can happen during widget rendering. Pair begin/end with the
        # target selected at frame start, never a newly allocated recording one.
        render_texture = self._render_texture
        if render_texture:
          rl.begin_texture_mode(render_texture)
          self.render_framebuffer = render_texture.id
          rl.clear_background(rl.BLACK)
        else:
          rl.begin_drawing()
          self.render_framebuffer = self._read_framebuffer()
          rl.clear_background(rl.BLACK)

        if self._scale != 1.0:
          rl.rl_push_matrix()
          rl.rl_scalef(self._scale, self._scale, 1.0)

        # Allow a Widget to still run a function regardless of the stack depth
        for tick in self._nav_stack_ticks:
          tick()

        # Only render top widgets
        for widget in self._nav_stack[-self._nav_stack_widgets_to_render:]:
          widget.render(rl.Rectangle(0, 0, self.width, self.height))

        yield True

        if self._scale != 1.0:
          rl.rl_pop_matrix()

        if render_texture:
          rl.end_texture_mode()
          rl.begin_drawing()
          rl.clear_background(rl.BLACK)
          src_rect = rl.Rectangle(0, 0, float(self._scaled_width), -float(self._scaled_height))
          dst_rect = rl.Rectangle(float(self._offset_x), float(self._offset_y), float(self._scaled_width), float(self._scaled_height))
          texture = render_texture.texture
          if texture:
            if BURN_IN_MODE and self._burn_in_shader:
              rl.begin_shader_mode(self._burn_in_shader)
              rl.draw_texture_pro(texture, src_rect, dst_rect, rl.Vector2(0, 0), 0.0, rl.WHITE)
              rl.end_shader_mode()
            else:
              rl.draw_texture_pro(texture, src_rect, dst_rect, rl.Vector2(0, 0), 0.0, rl.WHITE)

        if self._show_fps:
          rl.draw_fps(10, 10)

        if self._show_touches:
          self._draw_touch_points()

        if self._grid_size > 0:
          self._draw_grid()

        rl.end_drawing()

        if (RECORD or self._record_enabled) and render_texture is not None:
          self._record_frame_idx += 1
          # A saturated encoder queue cannot use another frame. Skip the costly
          # synchronous GPU readback and copy rather than discarding it afterward.
          if self._record_frame_idx % self._record_every_n == 0 and self._ffmpeg_queue is not None and not self._ffmpeg_queue.full():
            image = rl.load_image_from_texture(render_texture.texture)
            data_size = image.width * image.height * 4
            data = bytes(rl.ffi.buffer(image.data, data_size))
            try:
              self._ffmpeg_queue.put_nowait(data)  # Async write via background thread
            except queue.Full:
              pass          
            rl.unload_image(image)
            
          if self._record_enabled:
            if (time.monotonic() - self._record_t0) >= self._record_max_sec:
              self.stop_recording()
              self.start_recording()

        self._monitor_fps()
        self._frame += 1

        if self._profile_render_frames > 0 and self._frame >= self._profile_render_frames:
          self._output_render_profile()
    except KeyboardInterrupt:
      pass

  def font(self, font_weight: FontWeight = FontWeight.NORMAL) -> rl.Font:
    return self._fonts[font_weight]

  def has_font(self, font_weight: FontWeight) -> bool:
    return font_weight in self._fonts

  @property
  def width(self):
    # 逻辑画布宽度: 全屏时仍为 UI 设计分辨率，屏幕剩余空间居中留黑
    return self._canvas_width

  @property
  def height(self):
    return self._canvas_height

  def _load_fonts(self, font_weights: Iterable[FontWeight] | None = None):
    # Bootstrap UIs run before SCons has generated the large multilingual font
    # atlases. Let them load only the small set they actually render.
    if font_weights is None:
      # CJK 回退字体纹理较大，只在中文语言下加载
      weights = tuple(fw for fw in FontWeight if fw != FontWeight.CJK or multilang.language in CJK_FALLBACK_LANGUAGES)
    else:
      weights = tuple(dict.fromkeys((FontWeight.NORMAL, *font_weights)))
    for fw in weights:
      fnt_path = FONT_DIR / fw
      font_path = self._resolve_font_path(fnt_path)
      if font_path != fnt_path:
        cloudlog.warning(f"Font atlas missing, loading source font instead: {font_path}")

      font = self._load_font_path(font_path, fw)
      if fw != FontWeight.UNIFONT and self._font_texture_valid(font):
        rl.gen_texture_mipmaps(font.texture)
        rl.set_texture_filter(font.texture, rl.TextureFilter.TEXTURE_FILTER_TRILINEAR)

      self._fonts[fw] = font

  def _resolve_font_path(self, fnt_path: Path) -> Path:
    if fnt_path.exists():
      return fnt_path

    stem = fnt_path.with_suffix("")
    for ext in FONT_SOURCE_EXTS:
      source_path = stem.with_suffix(ext)
      if source_path.exists():
        return source_path
    return fnt_path

  def _load_font_path(self, font_path: Path, font_weight: FontWeight) -> rl.Font:
    if font_path.suffix.lower() == ".fnt":
      return rl.load_font(font_path.as_posix())

    try:
      if font_weight == FontWeight.UNIFONT:
        font_size = 16
      elif font_weight in (FontWeight.DISPLAY, FontWeight.CJK):
        font_size = 48
      else:
        font_size = 200
      codepoints = self._font_codepoints(font_weight)
      cp_buffer = rl.ffi.new("int[]", codepoints)
      cp_ptr = rl.ffi.cast("int *", cp_buffer)
      return rl.load_font_ex(font_path.as_posix(), font_size, cp_ptr, len(codepoints))
    except Exception:
      cloudlog.exception(f"Failed to load source font with codepoints: {font_path}")
      return rl.load_font(font_path.as_posix())

  def _font_codepoints(self, font_weight: FontWeight) -> list[int]:
    codepoints = set(range(32, 127))
    # Match the common symbols in the generated atlases (fonts/process.py).
    codepoints.update(map(ord, "–‑✓×°§•X⚙✕◀▶✔⌫⇧␣○●↳çêüñ–‑✓×°§•€£¥"))
    if font_weight == FontWeight.CJK:
      # 只烘焙实际用到的字符（当前语言 .po + 硬编码中文源码），
      # 比整段 CJK 码位省纹理，且覆盖 .po 之外的文字
      codepoints.update(self._cjk_codepoints())
    elif font_weight in (FontWeight.DISPLAY, FontWeight.UNIFONT):
      codepoints.update(range(0xAC00, 0xD7A4))
      codepoints.update(range(0x1100, 0x1200))
      codepoints.update(range(0x3130, 0x3190))
      codepoints.update(range(0x4E00, 0xA000))
      codepoints.update(range(0x3400, 0x4DC0))
    return sorted(codepoints)

  @staticmethod
  def _cjk_codepoints() -> list[int]:
    """中文 .po（简繁）与代码里硬编码中文用到的全部码位。"""
    chars: set[str] = set()
    po_dir = Path(BASEDIR) / "openpilot" / "selfdrive" / "ui" / "translations"
    for lang in CJK_FALLBACK_LANGUAGES:
      po_path = po_dir / f"app_{lang}.po"
      try:
        chars.update(po_path.read_text(encoding="utf-8"))
      except OSError:
        cloudlog.warning(f"CJK fallback: translation file missing: {po_path}")

    root = Path(BASEDIR)
    for pattern in CJK_TEXT_GLOBS:
      for path in root.glob(pattern):
        try:
          chars.update(path.read_text(encoding="utf-8"))
        except OSError:
          continue
    return sorted({ord(c) for c in chars if 32 <= ord(c) <= 0xFFFF})

  @staticmethod
  def _font_texture_valid(font: rl.Font) -> bool:
    try:
      return int(font.texture.id) > 0
    except Exception:
      return False

  def _patch_text_functions(self):
    from openpilot.system.ui.lib import native_text
    # Wrap pyray text APIs to apply a global text size scale so our px sizes match Qt
    if not hasattr(rl, "_orig_draw_text_ex"):
      rl._orig_draw_text_ex = rl.draw_text_ex

    def _draw_text_ex_scaled(font, text, position, font_size, spacing, tint):
      font = font_fallback(font, text)
      if native_text.try_plain_text(rl, font, text, position, font_size * FONT_SCALE, spacing, tint):
        return
      return rl._orig_draw_text_ex(font, text, position, font_size * FONT_SCALE, spacing, tint)

    rl.draw_text_ex = _draw_text_ex_scaled

  def _patch_scissor_mode(self):
    if self._scale == 1.0:
      return

    if not hasattr(rl, "_orig_begin_scissor_mode"):
      rl._orig_begin_scissor_mode = rl.begin_scissor_mode

    def _begin_scissor_mode_scaled(x, y, width, height):
      return rl._orig_begin_scissor_mode(
        int(x * self._scale), int(y * self._scale),
        int(math.ceil(width * self._scale)), int(math.ceil(height * self._scale)))

    rl.begin_scissor_mode = _begin_scissor_mode_scaled

  def _set_log_callback(self):
    ffi_libc = cffi.FFI()
    ffi_libc.cdef("""
      int vasprintf(char **strp, const char *fmt, void *ap);
      void free(void *ptr);
    """)
    libc = ffi_libc.dlopen(None)

    @rl.ffi.callback("void(int, char *, void *)")
    def trace_log_callback(log_level, text, args):
      try:
        text_addr = int(rl.ffi.cast("uintptr_t", text))
        args_addr = int(rl.ffi.cast("uintptr_t", args))
        text_libc = ffi_libc.cast("char *", text_addr)
        args_libc = ffi_libc.cast("void *", args_addr)

        out = ffi_libc.new("char **")
        if libc.vasprintf(out, text_libc, args_libc) >= 0 and out[0] != ffi_libc.NULL:
          text_str = ffi_libc.string(out[0]).decode("utf-8", "replace")
          libc.free(out[0])
        else:
          text_str = rl.ffi.string(text).decode("utf-8", "replace")
      except Exception as e:
        text_str = f"[Log decode error: {e}]"

      if log_level == rl.TraceLogLevel.LOG_ERROR:
        cloudlog.error(f"raylib: {text_str}")
      elif log_level == rl.TraceLogLevel.LOG_WARNING:
        cloudlog.warning(f"raylib: {text_str}")
      elif log_level == rl.TraceLogLevel.LOG_INFO:
        cloudlog.info(f"raylib: {text_str}")
      elif log_level == rl.TraceLogLevel.LOG_DEBUG:
        cloudlog.debug(f"raylib: {text_str}")
      else:
        cloudlog.error(f"raylib: Unknown level {log_level}: {text_str}")

    # ensure we get all the logs forwarded to us
    rl.set_trace_log_level(rl.TraceLogLevel.LOG_DEBUG)

    # Store callback reference
    self._trace_log_callback = trace_log_callback
    rl.set_trace_log_callback(self._trace_log_callback)

  def _monitor_fps(self):
    fps = rl.get_fps()

    # Log FPS drop below threshold at regular intervals
    if fps < self._target_fps * FPS_DROP_THRESHOLD:
      current_time = time.monotonic()
      if current_time - self._last_fps_log_time >= FPS_LOG_INTERVAL:
        cloudlog.warning(f"FPS dropped below {self._target_fps}: {fps}")
        self._last_fps_log_time = current_time

    # Strict mode: terminate UI if FPS drops too much
    if STRICT_MODE and fps < self._target_fps * FPS_CRITICAL_THRESHOLD:
      cloudlog.error(f"FPS dropped critically below {fps}. Shutting down UI.")
      self.close_ffmpeg()
      os._exit(1)

  def _draw_touch_points(self):
    current_time = time.monotonic()

    for mouse_event in self._mouse_events:
      if mouse_event.left_pressed:
        self._mouse_history.clear()
      self._mouse_history.append(MousePosWithTime(mouse_event.pos.x * self._scale + self._offset_x,
                                                  mouse_event.pos.y * self._scale + self._offset_y, current_time))

    # Remove old touch points that exceed the timeout
    while self._mouse_history and (current_time - self._mouse_history[0].t) > TOUCH_HISTORY_TIMEOUT:
      self._mouse_history.popleft()

    if self._mouse_history:
      mouse_pos = self._mouse_history[-1]
      rl.draw_circle(int(mouse_pos.x), int(mouse_pos.y), 15, rl.RED)
      for idx, mouse_pos in enumerate(self._mouse_history):
        perc = idx / len(self._mouse_history)
        color = rl.Color(min(int(255 * (1.5 - perc)), 255), int(min(255 * (perc + 0.5), 255)), 50, 255)
        rl.draw_circle(int(mouse_pos.x), int(mouse_pos.y), 5, color)

  def _draw_grid(self):
    grid_color = rl.Color(60, 60, 60, 255)
    # Draw vertical lines
    x = 0
    while x <= self._scaled_width:
      rl.draw_line(x, 0, x, self._scaled_height, grid_color)
      x += self._grid_size
    # Draw horizontal lines
    y = 0
    while y <= self._scaled_height:
      rl.draw_line(0, y, self._scaled_width, y, grid_color)
      y += self._grid_size

  def _output_render_profile(self):
    import io
    import pstats

    self._render_profiler.disable()
    elapsed_ms = (time.monotonic() - self._render_profile_start_time) * 1e3
    avg_frame_time = elapsed_ms / self._frame if self._frame > 0 else 0

    stats_stream = io.StringIO()
    pstats.Stats(self._render_profiler, stream=stats_stream).sort_stats("cumtime").print_stats(PROFILE_STATS)
    print("\n=== Render loop profile ===")
    print(stats_stream.getvalue().rstrip())

    green = "\033[92m"
    reset = "\033[0m"
    print(f"\n{green}Rendered {self._frame} frames in {elapsed_ms:.1f} ms{reset}")
    print(f"{green}Average frame time: {avg_frame_time:.2f} ms ({1000/avg_frame_time:.1f} FPS){reset}")
    sys.exit(0)

  def _calculate_auto_scale(self) -> float:
    w, h = self._get_monitor_size()

    if w == 0 or h == 0 or (w >= self._width and h >= self._height):
      return 1.0

    # Apply 0.95 factor for window decorations/taskbar margin
    return max(0.3, min(w / self._width, h / self._height) * 0.95)

  @staticmethod
  def _get_monitor_size() -> tuple[int, int]:
    # 查询显示器当前分辨率; 若窗口尚未创建, 先建一个临时窗口再关闭
    if rl.is_window_ready():
      return (rl.get_monitor_width(0), rl.get_monitor_height(0))
    rl.init_window(1, 1, "")
    size = (rl.get_monitor_width(0), rl.get_monitor_height(0))
    rl.close_window()
    return size

  @staticmethod
  def _read_stored_fullscreen() -> bool | None:
    # 读取用户在设置里持久化的全屏偏好; 未设置或参数键不可用时返回 None
    try:
      params = Params()
      if params.get(FULLSCREEN_PARAM) is None:
        return None
      return params.get_bool(FULLSCREEN_PARAM)
    except Exception:
      return None

  def _resolve_fullscreen(self) -> bool:
    if not PC:
      return False
    if FULLSCREEN is not None:
      return FULLSCREEN == "1"
    stored = self._read_stored_fullscreen()
    if stored is not None:
      return stored
    if os.getenv("SCALE") is not None:
      return False
    assert self._monitor_size is not None
    return self._monitor_size[0] < self._width or self._monitor_size[1] < self._height

  def _recompute_layout(self) -> None:
    # 根据当前全屏状态重算缩放、缩放后尺寸与逻辑画布尺寸
    if self._fullscreen:
      if self._monitor_size is None:
        self._monitor_size = self._get_monitor_size()
      # 全屏时忽略 SCALE，按显示器做等比缩放(取小的，保证 UI 设计分辨率完整可见)
      self._scale = max(0.3, min(self._monitor_size[0] / self._width, self._monitor_size[1] / self._height))
      # 逻辑画布保持 UI 设计分辨率，不随屏幕比例扩展：
      # 屏幕多出来的空间按黑边(letterbox)居中留出，内容不做自适应重排
      self._canvas_width = self._width
      self._canvas_height = self._height
    elif PC and os.getenv("SCALE") is None:
      self._scale = self._calculate_auto_scale()
      self._canvas_width = self._width
      self._canvas_height = self._height
    else:
      self._scale = SCALE
      self._canvas_width = self._width
      self._canvas_height = self._height

    # Scale, then ensure dimensions are even
    self._scaled_width = int(self._canvas_width * self._scale)
    self._scaled_height = int(self._canvas_height * self._scale)
    self._scaled_width += self._scaled_width % 2
    self._scaled_height += self._scaled_height % 2

    # 全屏时缩放后的画布在屏幕内居中，四周留黑；窗口模式无偏移
    if self._fullscreen and self._monitor_size is not None:
      self._offset_x = max(0.0, (self._monitor_size[0] - self._scaled_width) / 2.0)
      self._offset_y = max(0.0, (self._monitor_size[1] - self._scaled_height) / 2.0)
    else:
      self._offset_x = 0.0
      self._offset_y = 0.0

  @property
  def fullscreen(self) -> bool:
    return self._fullscreen

  def set_fullscreen(self, enabled: bool) -> None:
    """运行时切换全屏(仅 PC)，并持久化用户选择。"""
    if not PC:
      return

    enabled = bool(enabled)
    self._persist_fullscreen(enabled)
    if enabled == self._fullscreen:
      return

    self._fullscreen = enabled
    if not rl.is_window_ready():
      self._recompute_layout()
      return

    # 应用 raylib 窗口状态(使用显示器当前分辨率，不会改变显示模式)
    if enabled:
      rl.clear_window_state(rl.ConfigFlags.FLAG_WINDOW_RESIZABLE)
      rl.set_window_state(rl.ConfigFlags.FLAG_FULLSCREEN_MODE)
    else:
      rl.clear_window_state(rl.ConfigFlags.FLAG_FULLSCREEN_MODE)
      rl.set_window_state(rl.ConfigFlags.FLAG_WINDOW_RESIZABLE)

    self._monitor_size = self._get_monitor_size()
    self._recompute_layout()
    self._apply_window_resources()

  def _apply_window_resources(self) -> None:
    # 全屏切换后重建渲染纹理并重新应用鼠标缩放/偏移(raylib 切换全屏会重置鼠标缩放)
    if self._render_texture is not None:
      rl.unload_render_texture(self._render_texture)
      self._render_texture = None

    needs_render_texture = self._scale != 1.0 or BURN_IN_MODE or RECORD or self._fullscreen
    if needs_render_texture:
      self._render_texture = rl.load_render_texture(self._scaled_width, self._scaled_height)
      rl.set_texture_filter(self._render_texture.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)

    # 回到窗口模式时确保窗口尺寸与缩放后尺寸一致
    if not self._fullscreen:
      rl.set_window_size(self._scaled_width, self._scaled_height)

    rl.set_mouse_scale(1 / self._scale, 1 / self._scale)
    rl.set_mouse_offset(int(round(-self._offset_x)), int(round(-self._offset_y)))
    self._mouse.set_transform(self._scale, (self._offset_x, self._offset_y))

  def _handle_window_resize(self) -> None:
    """窗口模式下拖动边框缩放后，等比重算 UI 缩放并居中，重建纹理与鼠标映射。"""
    if not PC or self._fullscreen or not rl.is_window_resized():
      return
    win_w, win_h = rl.get_screen_width(), rl.get_screen_height()
    if win_w <= 0 or win_h <= 0:
      return

    self._scale = max(0.3, min(win_w / self._width, win_h / self._height))
    self._canvas_width = self._width
    self._canvas_height = self._height
    self._scaled_width = int(self._canvas_width * self._scale)
    self._scaled_height = int(self._canvas_height * self._scale)
    self._scaled_width += self._scaled_width % 2
    self._scaled_height += self._scaled_height % 2
    self._offset_x = max(0.0, (win_w - self._scaled_width) / 2.0)
    self._offset_y = max(0.0, (win_h - self._scaled_height) / 2.0)

    # 这里不调用 set_window_size，避免与用户的拖拽尺寸形成反馈循环
    if self._render_texture is not None:
      rl.unload_render_texture(self._render_texture)
      self._render_texture = None
    if self._scale != 1.0 or BURN_IN_MODE or RECORD:
      self._render_texture = rl.load_render_texture(self._scaled_width, self._scaled_height)
      rl.set_texture_filter(self._render_texture.texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)

    rl.set_mouse_scale(1 / self._scale, 1 / self._scale)
    rl.set_mouse_offset(int(round(-self._offset_x)), int(round(-self._offset_y)))
    self._mouse.set_transform(self._scale, (self._offset_x, self._offset_y))

  def _persist_fullscreen(self, enabled: bool) -> None:
    try:
      Params().put_bool(FULLSCREEN_PARAM, enabled)
    except Exception:
      pass

  @staticmethod
  def _default_width() -> int:
    return 2160 if GuiApplication.big_ui() else 536

  @staticmethod
  def _default_height() -> int:
    return 1080 if GuiApplication.big_ui() else 240

  @staticmethod
  def big_ui() -> bool:
    return HARDWARE.get_device_type() in ('tici', 'tizi') or BIG_UI


gui_app = GuiApplication()
