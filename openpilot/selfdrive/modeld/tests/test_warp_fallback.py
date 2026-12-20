import pytest

from openpilot.selfdrive.modeld import warp_fallback


def test_model_size_from_six_plane_yuv_input():
  assert warp_fallback.model_size({'img': (1, 12, 128, 256)}) == (512, 256)
  assert warp_fallback.model_size({'img': (1, 12, 256, 512)}) == (1024, 512)


def test_bad_image_shape_is_rejected():
  with pytest.raises(ValueError):
    warp_fallback.model_size({'img': (12, 128, 256)})


def test_precompiled_camera_warp_is_reused(monkeypatch):
  sentinel = object()
  monkeypatch.setattr(warp_fallback, 'compile_warp', lambda *args: pytest.fail('不需要补编译'))
  warp, compiled = warp_fallback.load_warp({(1928, 1208): sentinel}, 1928, 1208,
                                          {'img': (1, 12, 128, 256)}, 4, 'QCOM', 'tici')
  assert warp is sentinel
  assert compiled is False


def test_pc_camera_compiles_missing_resolution(monkeypatch):
  monkeypatch.setattr(warp_fallback, 'compile_warp', lambda *args: ('compiled', args))
  warp, compiled = warp_fallback.load_warp({(1928, 1208): object()}, 1920, 1080,
                                          {'img': (1, 12, 128, 256)}, 4, 'CL', 'pc')
  assert compiled is True
  assert warp == ('compiled', (1920, 1080, 512, 256, 4, 'CL'))


def test_device_camera_never_compiles_at_runtime(monkeypatch):
  monkeypatch.setattr(warp_fallback, 'compile_warp', lambda *args: pytest.fail('车机上不允许补编译'))
  with pytest.raises(KeyError):
    warp_fallback.load_warp({}, 1920, 1080, {'img': (1, 12, 128, 256)}, 4, 'QCOM', 'tici')
