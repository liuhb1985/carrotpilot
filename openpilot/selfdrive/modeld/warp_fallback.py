"""为模型里没有预编译的相机分辨率（例如 PC 摄像头）现场编译 warp。"""
from __future__ import annotations


def model_size(input_shapes: dict) -> tuple[int, int]:
  """由模型图像输入推出 warp 的像素高宽。

  img 输入是把一帧 YUV420 的 6 个平面拼成的张量，因此像素高宽是张量高宽的两倍。
  """
  img = input_shapes['img']
  if len(img) != 4:
    raise ValueError(f'unexpected model image input shape {img}')
  return img[3] * 2, img[2] * 2


def compile_warp(cam_w: int, cam_h: int, model_w: int, model_h: int, frame_skip: int, warp_dev: str):
  from tinygrad.engine.jit import TinyJit
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  from openpilot.selfdrive.modeld import compile_modeld

  # make_warp reads WARP_DEV from compile_modeld's module global; make_warp itself
  # takes only (nv12, model_w, model_h, frame_skip). Set the global before building.
  compile_modeld.WARP_DEV = warp_dev
  nv12 = compile_modeld.NV12Frame(cam_w, cam_h, *get_nv12_info(cam_w, cam_h))
  return TinyJit(compile_modeld.make_warp(nv12, model_w, model_h, frame_skip), prune=True)


def load_warp(jits: dict, cam_w: int, cam_h: int, input_shapes: dict, frame_skip: int,
              warp_dev: str, device_type: str):
  """返回 (warp, 是否由本次现场编译)。

  量产相机的 warp 已随模型预编译；其它分辨率只允许在 PC 上补编译，
  以免在车机上承担未验证的编译耗时。
  """
  compiled = jits.get((cam_w, cam_h))
  if compiled is not None:
    return compiled, False
  if device_type != 'pc':
    raise KeyError(f'模型缺少 {cam_w}x{cam_h} 相机输入')
  model_w, model_h = model_size(input_shapes)
  return compile_warp(cam_w, cam_h, model_w, model_h, frame_skip, warp_dev), True
