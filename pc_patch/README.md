# carrotpilot PC 适配补丁包

## 基线关系

- 上游：`d:/op/github/openpilot` `carrot-wip` @ `2e2c28f3093bae8969b1289b993c6eadb4f46378`（2026-12-02 13:59）
- 本项目：carrotpilot `carrotpilot-wip-pc`，根快照 `349ec1945600fd24021ba9bf6aa965fa45d3320d`
- 当前上游 HEAD：`abbe9fa525cbd420188f91623fd11580698d7dac`（2026-12-06），基线后 12 个提交 / 52 文件

## 差异规模（当前 HEAD 对比上游基线）

- 共同文件：5666
- 内容不同：381
- 本项目新增：242
- 上游存在但本项目缺失：532（主要是 docs / tools / carrot cluster / 车机专用功能）

## PC 适配集合

`git diff 349ec19..HEAD` 的 12 个提交 / 36 个文件是**明确的 PC 适配增量**，已导出到 `commits/`：

```bash
git format-patch --binary 349ec19..HEAD -o pc_patch/commits/
```

其中：
- 25 个文件是上游完全没有的新增路径（webcam C++/二进制、CH347 驱动与 .so、install 脚本、launch_pc.sh 等）→ **无冲突，直接覆盖**
- 11 个文件与上游同名，但其中只有 `opendbc_repo/opendbc/car/hyundai/carcontroller.py` 被上游本轮改过 → **唯一实质冲突点**

另有根快照阶段就存在的 PC 文件（不在 12 个增量提交内，但也是 PC 运行必需）：

- `launch_pc.sh`、`install_ch347.sh`、`install_libicu66.sh`、`setup_reload_udev.sh`、`build_libyuv.sh`
- `camera/`（SConscript、camera.json、camera.fake.json、rois.txt、cam_blindspot.cpp）
- `openpilot/system/sensord/ch347t`（二进制）、`third_party/ch347/`、`third_party/ch347_vcp/`

这些上游路径均不存在，升级时直接复制即可。

## Smart 升级流程

推荐做法：把 PC 适配视为**文件覆盖层（overlay）**，而不是 git 历史合并。

```bash
# 1. 上游升级（在 openpilot 仓库）
cd d:/op/github/openpilot
git fetch origin
git checkout -b carrot-wip-YYYYMMDD origin/carrot-wip   # 新分支指向最新

# 2. 覆盖 PC 私有文件（从 carrotpilot 复制）
cd d:/op/github/carrotpilot
powershell -File pc_patch/apply_pc_overlay.ps1 -UpstreamRepo d:/op/github/openpilot

# 3. 手工处理唯一冲突：hyundai/carcontroller.py
#    保留上游 SPAS/blinker 改动 + 本项目 Santa Fe 横向激活/LFA 段落

# 4. 在新分支上提交 PC 适配，推送到 carrotpilot 对应升级分支
cd d:/op/github/openpilot
git add -A
git commit -m "pc: reapply carrotpilot PC adaptation on upstream YYYYMMDD"
```

## 不建议的做法

- 不建议把 `349ec19..HEAD` 的 12 个 `git format-patch` 直接 `git am` 到上游最新分支：实测 12/12 全部失败，因为上游快照和 fork 的基线不同。
- 不建议把 carrotpilot 缺失的 532 个上游文件强行同步回来：其中大量是车机/Jetson/集群专用功能，PC 不需要，同步会扩大维护面。

## 已知注意点

- `openpilot/tools/webcam/camerad`、`openpilot/system/sensord/ch347t` 是随仓库分发的二进制，模式必须为 `100755`。
- `.gitignore` 忽略 `*-src` 构建产物，放行上述二进制。
- 覆盖完成后建议做一次 `scons -u` 与 PC 启动验证（`launch_pc.sh` 默认胜达 + 摄像头/IMU 二进制优先）。
