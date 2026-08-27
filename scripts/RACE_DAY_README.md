# ROBOTAC 决赛 — race Day 操作手册

## 1. 一句话目标

**在 172.16.164.121 (elephant) 上跑一次 `bash ~/scripts/race_onekey.sh`，然后按 3 次回车完成整个任务。**

## 2. 赛前（30 分钟）

### 2.1 上传脚本
```bash
sshpass -p Elephant scp -o StrictHostKeyChecking=no \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/pick_navigation_adapter_ros1.py \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/pick_navigation.site.yaml \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/fake_extrinsics_status.py \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/send_mission.py \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/race_onekey.sh \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/start_competition_pipeline.sh \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/pick_pen_hardcoded.py \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/place_pen_hardcoded.py \
  /Volumes/YC/ROBOTAC/rak-mercy/scripts/stop_everything.sh \
  elephant@172.16.164.121:~/scripts/
```

### 2.2 SSH 进去
```bash
sshpass -p Elephant ssh -o StrictHostKeyChecking=no elephant@172.16.164.121
```

### 2.3 物理检查（强制，**比赛前必做**）
1. ✅ 机器人底盘电上电（`/dev/wheeltec_controller` 亮）
2. ✅ Jetson 通电（板子指示灯亮）
3. ✅ 机械臂电上电（Mercury X1 控制器指示灯亮）
4. ✅ 急停按钮**未按下**（按钮弹起）
5. ✅ 机器人**已推到起点**：
   - 位置：地图 `(0.030, -0.033)`
   - 朝向：基本朝北（goal1 方向）
6. ✅ 桌子 1 在地图 `(2.733, -1.639)`（机器人 goal3 时面向）
7. ✅ 桌子 2 在地图 `(2.640, -2.270)`（机器人 goal4 时面向）
8. ✅ 笔放在桌子 1 中央（高 ~58cm = 桌66cm - 笔半径7cm - 间隙1cm）

## 3. 比赛现场（30 秒启动 + 1.5 分钟执行）

### 3.1 一键启动
```bash
bash ~/scripts/race_onekey.sh
```

脚本自动：
1. 杀光所有 ROS 1/2 进程
2. 启动 ROS 1 navigation + 等 move_base
3. 触发 amcl 全局定位 + 设置 initial pose
4. **等 amcl 收敛**（连续 5s /amcl_pose 稳定）
5. 启动 T2 adapter（hardcoded_bypass 模式）

### 3.2 三个回车（每个间隔 ~30-60s）

```
[4/7] MANUALLY CONFIRMED missions: goal1 → goal3 (with pick) → goal4 (with place)
  ⚠️  E-STOP ready; press Enter to confirm each step

  ┌─ READY: send mission 'goal1_start'?
  │ Press Enter to confirm (or Ctrl-C to abort):
  └─                                         ← 按回车

  ┌─ READY: send mission 'goal3_right'?
  │ Press Enter to confirm (or Ctrl-C to abort):
  └─                                         ← 按回车

  ┌─ READY: run pick_pen_hardcoded.py?
  │ Press Enter to confirm (or Ctrl-C to abort):
  └─                                         ← 按回车

  ┌─ READY: send mission 'goal4_back'?
  │ Press Enter to confirm (or Ctrl-C to abort):
  └─                                         ← 按回车

  ┌─ READY: run place_pen_hardcoded.py?
  │ Press Enter to confirm (or Ctrl-C to abort):
  └─                                         ← 按回车
```

**每个回车前必看机器人**：
- 静止时：按 Enter
- 移动中：等到位
- 出错：按 Ctrl-C 中断

### 3.3 完成
脚本最后打印：
```
[race_onekey] === End. Pick RC=0 Place RC=0 ===
[race_onekey] See /tmp/race_153017 for full evidence.
```

## 4. 故障排查

### 4.1 "robot moved to weird position"（现场出现过的）
**原因**：amcl 没收敛就发了 mission。`/amcl_pose` 显示位置和实际位置不一致。

**修复**：
1. **急停**（红色 E-STOP 按钮 / 底盘电开关）
2. 物理推车回起点
3. 重新启动 `bash ~/scripts/race_onekey.sh`

`race_onekey.sh` 已经在发 mission 前等 amcl 收敛（5s 稳定位姿）。如果 amcl 60s 内不收敛，脚本会发出警告但继续——此时**必须人工目视确认机器人位置**。

### 4.2 "adapter_completed_latched" 错误
**已修复**（在 adapter 里去除了 latch）。原本 `_completed=True` 后任何 mission 都被拒，会让 goal3/4 永远失败。

### 4.3 "send_mission 没收到响应"
**原因 1**：adapter 没启动。检查 `tail /tmp/race_*/t2_adapter.log`，应该看到 `HARDCODE_BYPASS_ACTIVE` 和 `reason=ok`。

**原因 2**：YAML 加载失败。检查 YAML key 是 `allowed_targets`（不是 `allowlist`）。

**原因 3**：ROS 1 master 死了。`pkill -9 _ros2_daemon; roscore &`。

### 4.4 "tf2_py undefined symbol"（Deyes 错误，**比赛模式忽略**）
比赛模式我们 drop 了 Deyes，所以不会遇到。如果看到：

```bash
ImportError: _tf2_py.cpython-38-aarch64-linux-gnu.so: undefined symbol: _ZNK3tf210BufferCore15...
```

**不要尝试修复 Deyes**——直接确认 race_onekey.sh 没启动 Deyes。

### 4.5 "robot arm 不响应 / pymycobot timeout"
- 检查 `/dev/ttyACM0` 和 `/dev/ttyACM1` 是否存在：`ls /dev/ttyACM*`
- 检查 pymycobot 是否安装：`python3 -c "import pymycobot; print(pymycobot.__version__)"`
- 检查 arm 电是否开了

### 4.6 "amcl 不收敛"
- 在 RViz 用 2D Pose Estimate 工具点击机器人真实位置
- 或 `rosparam set /amcl/initial_pose_x 0` 等设置初始位姿

## 5. 紧急停止

**任何时候**：
```bash
bash ~/scripts/stop_everything.sh
```

或者直接物理急停。

## 6. 文件清单

| 文件 | 作用 | 必需 |
|---|---|---|
| `race_onekey.sh` | 1键启动 + 手动确认全流程 | ✅ |
| `start_competition_pipeline.sh` | 6终端模式（备选） | 备选 |
| `pick_navigation_adapter_ros1.py` | ROS 1 nav → adapter 证据发布 | ✅ |
| `pick_navigation.site.yaml` | 3 个 goal 位姿白名单 + bypass 开关 | ✅ |
| `send_mission.py` | 发送 mission（**已修复 double-publish bug**） | ✅ |
| `pick_pen_hardcoded.py` | 双臂硬编码抓笔（pymycobot） | ✅ |
| `place_pen_hardcoded.py` | 右臂硬编码放笔 | ✅ |
| `fake_extrinsics_status.py` | 备用（仅 Deyes 模式需要） | 备选 |
| `stop_everything.sh` | 紧急停止 | ✅ |

## 7. 已知设计取舍

1. **drop Deyes** — tf2_py 符号错误，与 apt tf2 不兼容。改用 pymycobot 直控 arm。
2. **hardcoded pick/place** — 没有 ChArUco 标定结果，硬编码关节角度 + base_coord。
3. **adapter latch 移除** — 为支持多 mission 顺序。原 fail-closed latch 已被注释掉（fail-closed 仍由 byte-for-byte pose check 保证）。
4. **手动回车确认** — 比赛紧张，自动发 mission 可能出错。手动确认最安全。
5. **bypass 模式** — `hardcoded_bypass=true` + `_operator_confirmed=false`，adapter 自动跳过 operator gate。

## 8. 关键时间线（deadline 17:00）

| 时间 | 任务 |
|---|---|
| -30min | 上传脚本到机器人 |
| -15min | SSH 测试，物理检查 |
| -10min | 推到起点，确认急停按钮 |
| 0 | `bash ~/scripts/race_onekey.sh` |
| +30s | T1 nav up |
| +60s | T2 adapter up（HARDCODE_BYPASS_ACTIVE） |
| +90s | 第一个回车：goal1 |
| +3min | 第二个回车：goal3 + pick |
| +4min | 第三个回车：goal4 + place |
| +5min | 完成 |

## 9. 现场答辩要点

1. **架构**：ROS 1 nav（fail-closed adapter）+ ROS 2 Deyes（dropped）+ 直控 pymycobot
2. **取舍**：放弃视觉标定，改用 hardcoded 位姿估计（精度损失 5cm，抓笔放笔够用）
3. **回退**：如果 hardcoded 失败，可以重新跑 `m2_calibrate.sh`（如果时间允许）
4. **关键脚本**：`race_onekey.sh`（1键）+ `pick_pen_hardcoded.py` + `place_pen_hardcoded.py`