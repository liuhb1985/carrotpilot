param(
  [Parameter(Mandatory=$true)][string]$UpstreamRepo,
  [string]$ForkRepo = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
)

$ErrorActionPreference = 'Stop'

$pcFiles = @(
  'launch_pc.sh',
  'install_ch347.sh',
  'install_libicu66.sh',
  'setup_reload_udev.sh',
  'build_libyuv.sh',
  'camera/SConscript',
  'camera/camera.json',
  'camera/camera.fake.json',
  'camera/rois.txt',
  'camera/cam_blindspot.cpp',
  'openpilot/tools/webcam/SConscript',
  'openpilot/tools/webcam/__init__.py',
  'openpilot/tools/webcam/main.cc',
  'openpilot/tools/webcam/camera.cc',
  'openpilot/tools/webcam/camera.h',
  'openpilot/tools/webcam/camera.py',
  'openpilot/tools/webcam/camerad.cc',
  'openpilot/tools/webcam/camerad.h',
  'openpilot/tools/webcam/camerad.py',
  'openpilot/tools/webcam/camerad',
  'openpilot/tools/webcam/camerad_wrapper.sh',
  'openpilot/tools/webcam/dashcam_recorder.cc',
  'openpilot/tools/webcam/dashcam_recorder.h',
  'openpilot/tools/webcam/dashcam_fonts.h',
  'openpilot/system/sensord/ch347t',
  'openpilot/system/sensord/ch347t.cc',
  'openpilot/system/sensord/SConscript'
)

$ch347Libs = Get-ChildItem -Path (Join-Path $ForkRepo 'third_party/ch347/lib') -Recurse -File -Filter 'libch347.so' -ErrorAction SilentlyContinue
foreach ($lib in $ch347Libs) {
  $pcFiles += $lib.FullName.Substring($ForkRepo.Length + 1)
}
$vcp = Get-ChildItem -Path (Join-Path $ForkRepo 'third_party/ch347_vcp') -Recurse -File -ErrorAction SilentlyContinue
foreach ($f in $vcp) {
  $pcFiles += $f.FullName.Substring($ForkRepo.Length + 1)
}

$shared = @(
  '.gitignore',
  'SConstruct',
  'msgq_repo/msgq/impl_msgq.cc',
  'msgq_repo/msgq/ipc.h',
  'msgq_repo/msgq/visionipc/visionipc_server.cc',
  'msgq_repo/msgq/visionipc/visionipc_server.h',
  'openpilot/system/manager/process_config.py',
  'tools/setup_dependencies.sh'
)

function Copy-One([string]$rel) {
  $src = Join-Path $ForkRepo $rel
  $dst = Join-Path $UpstreamRepo $rel
  if (-not (Test-Path $src)) { Write-Warning "missing in fork: $rel"; return }
  $dir = Split-Path $dst -Parent
  if (-not (Test-Path $dir)) { New-Item -ItemType Directory -Force -Path $dir | Out-Null }
  Copy-Item -LiteralPath $src -Destination $dst -Force
  Write-Host "overwrite: $rel"
}

Write-Host "=== PC-owned files (safe overwrite) ==="
foreach ($f in ($pcFiles | Sort-Object -Unique)) { Copy-One $f }

Write-Host "=== shared files: generating 3-way patch for manual merge ==="
$patchDir = Join-Path $UpstreamRepo 'pc_patch_incoming'
if (-not (Test-Path $patchDir)) { New-Item -ItemType Directory -Force -Path $patchDir | Out-Null }
Push-Location $ForkRepo
try {
  $patch = Join-Path $patchDir 'pc-shared.patch'
  $text = git diff --binary 349ec19..HEAD -- $shared | Out-String
  [IO.File]::WriteAllText($patch, $text, (New-Object Text.UTF8Encoding($false)))
  Write-Host "shared patch written: $patch"
  Write-Host "run: cd $UpstreamRepo ; git apply --3way pc_patch_incoming/pc-shared.patch"
} finally { Pop-Location }

Write-Host "=== executable bits ==="
Push-Location $UpstreamRepo
try {
  git update-index --chmod=+x launch_pc.sh install_ch347.sh install_libicu66.sh setup_reload_udev.sh build_libyuv.sh 2>$null
  git update-index --chmod=+x openpilot/tools/webcam/camerad openpilot/tools/webcam/camerad_wrapper.sh openpilot/system/sensord/ch347t 2>$null
} finally { Pop-Location }

Write-Host "DONE. Manual step: hyundai/carcontroller.py (Santa Fe lateral + LFA) vs upstream SPAS/blinker."
