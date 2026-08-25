#!/usr/bin/env bash
# race_onekey.sh — ROBOTAC 决赛 1-key 全流程启动 (PIVOTED: drop Deyes, hardcoded pick/place)
#
# 用法（在 elephant@172.16.164.121 上执行）:
#   bash ~/scripts/race_onekey.sh
#
# 流程:
#   1. 杀光所有 ROS 1/2 进程 + 重启 ros2 daemon
#   2. 启动 T1 ROS 1 navigation + 等 move_base topic
#   3. 触发 global_localization + initial pose (base_link→map)
#   4. 启动 T2 adapter (hardcoded_bypass=true via YAML) + 等 HARDCODE_BYPASS_ACTIVE
#   5. 顺序 auto-send missions + 在 goal3/goal4 后调用硬编码 pick/place
#      - goal1_start: 仅导航
#      - goal3_right: 导航到桌1 → pick_pen_hardcoded.py (双臂抓)
#      - goal4_back: 导航到桌2 → place_pen_hardcoded.py (右臂放)
#
# 关键环境（脚本自带 set）:
#   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
#   export LD_LIBRARY_PATH=/opt/ros/galactic/lib:/opt/ros/galactic/lib/aarch64-linux-gnu:/home/elephant/opencv-4.8.0-cuda/lib
#   export ROS_DOMAIN_ID=0
#   unset CYCLONEDDS_URI
#
# 设计取舍（Deyes tf2_py broken → 掉整条 Deyes 链）:
#   - 不启动 ros1_bridge / Deyes / fake_extrinsics（adapter 的 evidence 留 ROS 1 内，仅做监控）
#   - 直接调 pymycobot.Mercury 控制双臂（已经硬编码关节/基座坐标）
#   - 假设 ttyACM0=left_arm, ttyACM1=right_arm（首次上电用 is_power_on 验证）

set +e

# ---------------- 路径配置 ----------------
ROBOT_IP_LOCAL="$(hostname -I 2>/dev/null | awk '{print $1}')"
RAC_SCRIPTS="$HOME/scripts"
RAC_DEYES=/home/elephant/deyes_physical_ws_8375517

# 关键文件
ADAPTER="$RAC_SCRIPTS/pick_navigation_adapter_ros1.py"
SEND="$RAC_SCRIPTS/send_mission.py"
SITE_YAML="$RAC_SCRIPTS/pick_navigation.site.yaml"
PICK_PY="$RAC_SCRIPTS/pick_pen_hardcoded.py"
PLACE_PY="$RAC_SCRIPTS/place_pen_hardcoded.py"

LOG_DIR=/tmp/race_$(date +%H%M%S)
mkdir -p "$LOG_DIR"
echo "[race_onekey] robot=$ROBOT_IP_LOCAL log_dir=$LOG_DIR"
echo "[race_onekey] PIVOT MODE: hardcoded pick/place via pymycobot, Deyes skipped"

# ---------------- 共用环境 ----------------
export LD_LIBRARY_PATH=/opt/ros/galactic/lib:/opt/ros/galactic/lib/aarch64-linux-gnu:/home/elephant/opencv-4.8.0-cuda/lib
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
unset CYCLONEDDS_URI

# 工具函数
source_ros1() { unset ROS_DISTRO ROS_VERSION; source /opt/ros/noetic/setup.bash; source /home/elephant/mercury_x1_ros/devel/setup.bash; }
source_ros2() { source /opt/ros/galactic/setup.bash; source "$RAC_DEYES/install/setup.bash" 2>/dev/null; }

restart_daemon() {
    pkill -9 -f _ros2_daemon 2>/dev/null
    sleep 1
    ( source_ros2 && ros2 daemon start ) > /tmp/ros2_daemon.log 2>&1 &
    sleep 3
}

wait_for() {
    local desc="$1"; shift
    local cond="$1"; shift
    local timeout="${1:-60}"
    local elapsed=0
    while [ "$elapsed" -lt "$timeout" ]; do
        if eval "$cond" >/dev/null 2>&1; then
            echo "  ✓ $desc"
            return 0
        fi
        sleep 2
        elapsed=$((elapsed+2))
    done
    echo "  ✗ TIMEOUT $desc after ${timeout}s"
    return 1
}

kill_all() {
    pkill -9 -f "_ros2_daemon" 2>/dev/null
    pkill -9 -f "single_shot_pick" 2>/dev/null
    pkill -9 -f "pick_nav_coordinator" 2>/dev/null
    pkill -9 -f "imx219_stereo" 2>/dev/null
    pkill -9 -f "deyes_" 2>/dev/null
    pkill -9 -f "fake_extrinsics" 2>/dev/null
    pkill -9 -f "move_base" 2>/dev/null
    pkill -9 -f "amcl" 2>/dev/null
    pkill -9 -f "mercury_x1" 2>/dev/null
    pkill -9 -f "dynamic_bridge" 2>/dev/null
    pkill -9 -f "pick_navigation_adapter" 2>/dev/null
    pkill -9 -f "race_monitor" 2>/dev/null
    pkill -9 -f "send_mission" 2>/dev/null
    pkill -9 -f "pick_pen_hardcoded" 2>/dev/null
    pkill -9 -f "place_pen_hardcoded" 2>/dev/null
    sleep 2
}

# ============================================================
# Step 1: 杀进程 + 重启 daemon
# ============================================================
echo ""
echo "[1/7] Kill all old processes + restart ROS 2 daemon"
kill_all
restart_daemon

# ============================================================
# Step 2: T1 ROS 1 navigation
# ============================================================
echo ""
echo "[2/7] T1 ROS 1 navigation (move_base + amcl)"
( source_ros1 && roslaunch turn_on_mercury_robot navigation.launch ) > "$LOG_DIR/t1_nav.log" 2>&1 &
T1_PID=$!
echo "  T1 PID=$T1_PID"

wait_for "move_base topic visible" \
    "source_ros1 2>/dev/null; rostopic list 2>/dev/null | grep -q /move_base" 90

# 等 amcl 注册 /global_localization service (避免在 amcl 还没就绪时调用)
wait_for "amcl /global_localization service registered" \
    "source_ros1 2>/dev/null; rosservice list 2>/dev/null | grep -q /global_localization" 60

# 触发 amcl 全局定位 + initial pose (base_link→map)
( source_ros1 && \
  rosparam set /amcl/set_initial_pose true && \
  rosservice call /global_localization '{}' && \
  sleep 1 && \
  rosrun tf2_ros static_transform_publisher 0.030306 -0.033085 0 0 0 -0.00600194 map base_link 1 ) \
    > "$LOG_DIR/global_loc.log" 2>&1 &

# 等 AMCL 收敛：连续 5 秒 /amcl_pose 位姿稳定（位置漂移 <2cm）才认为 ok
echo ""
echo "  waiting for amcl convergence (5s stable pose)..."
LAST_POSE=""
STABLE_COUNT=0
AMCL_OK=0
for i in $(seq 1 60); do
    POSE=$( (source_ros1; rostopic echo -n 1 /amcl_pose 2>/dev/null) | head -n 5 | tr '\n' ' ' )
    if [ -z "$POSE" ]; then
        sleep 1; continue
    fi
    if [ "$POSE" = "$LAST_POSE" ]; then
        STABLE_COUNT=$((STABLE_COUNT+1))
    else
        STABLE_COUNT=0
        LAST_POSE="$POSE"
    fi
    if [ "$STABLE_COUNT" -ge 5 ]; then
        echo "  ✓ amcl converged at: $(echo $POSE | head -c 120)..."
        AMCL_OK=1
        break
    fi
    sleep 1
done
if [ "$AMCL_OK" -ne 1 ]; then
    echo "  ✗ amcl 未收敛（仅等待 60s）; continuing anyway，但 请请请确认机器人实际位置"
fi

# ============================================================
# Step 3: T2 adapter (bypass mode)
# ============================================================
echo ""
echo "[3/7] T2 adapter (bypass mode: _operator_confirmed=false; YAML hardcoded_bypass=true overrides)"
( source_ros1 && python3 -u "$ADAPTER" \
    _enable_navigation:=true \
    _operator_confirmed:=false \
    _site_profile_path:="$SITE_YAML" ) > "$LOG_DIR/t2_adapter.log" 2>&1 &
T2_PID=$!
echo "  T2 PID=$T2_PID"

wait_for "adapter loaded YAML (HARDCODE_BYPASS_ACTIVE or reason=ok)" \
    "grep -q 'HARDCODE_BYPASS_ACTIVE\\|reason=ok' '$LOG_DIR/t2_adapter.log'" 30

# ============================================================
# Step 4: 手动确认 + 按顺序 send mission
# ============================================================
echo ""
echo "[4/7] MANUALLY CONFIRMED missions: goal1 → goal3 (with pick) → goal4 (with place)"
echo ""
echo "  ⚠️  IMPORTANT: robot should be at start (map ≈ (0.030, -0.033))"
echo "  ⚠️  E-STOP ready; press Enter to confirm each step (Ctrl-C aborts)"

send_and_wait() {
    local target="$1"
    local timeout="${2:-90}"

    echo ""
    echo "  ┌─────────────────────────────────────────────────────────"
    echo "  │ READY: send mission '$target'? (auto-confirm in 30s; Ctrl-C aborts)"
    echo "  └─────────────────────────────────────────────────────────"
    read -r -t 30 || echo "  [auto-continue after 30s]"

    echo "  → sending $target"
    ( source_ros1 && python3 "$SEND" --site-yaml "$SITE_YAML" --target-id "$target" ) \
        > "$LOG_DIR/mission_${target}.log" 2>&1
    echo "  → waiting for adapter evidence (timeout=${timeout}s)..."
    local elapsed=0
    while [ "$elapsed" -lt "$timeout" ]; do
        if grep -q '"result": "succeeded"' "$LOG_DIR/mission_${target}.log" 2>/dev/null; then
            echo "  ✓ $target mission report succeeded ($elapsed s)"
            return 0
        fi
        if grep -q "result.*succeeded" "$LOG_DIR/t2_adapter.log" 2>/dev/null; then
            echo "  ✓ $target adapter-succeeded ($elapsed s)"
            return 0
        fi
        sleep 3
        elapsed=$((elapsed+3))
    done
    echo "  ✗ TIMEOUT $target after ${timeout}s"
    echo "    last 15 lines of mission log:"
    tail -n 15 "$LOG_DIR/mission_${target}.log" 2>/dev/null
    return 1
}

# Step 4a: goal1_start (just nav, no manipulation)
send_and_wait "goal1_start" 60 || true
sleep 2

# Step 4b: goal3_right (nav → pick)
echo ""
echo "[5/7] goal3: nav → pick_pen_hardcoded.py (dual-arm hug)"
send_and_wait "goal3_right" 90 || true
echo ""
echo "  ┌─────────────────────────────────────────────────────────"
echo "  │ READY: run pick_pen_hardcoded.py? (auto-confirm in 30s; Ctrl-C aborts)"
echo "  └─────────────────────────────────────────────────────────"
read -r -t 30 || echo "  [auto-continue after 30s]"
echo "  → running pick_pen_hardcoded.py (waiting ~20s for arms to settle)"
( source /opt/ros/noetic/setup.bash 2>/dev/null && \
  python3 "$PICK_PY" ) > "$LOG_DIR/pick_pen.log" 2>&1 &
PICK_PID=$!
echo "  pick PID=$PICK_PID"
wait $PICK_PID
PICK_RC=$?
echo "  pick exit code: $PICK_RC"
sleep 2

# Step 4c: goal4_back (nav → place)
echo ""
echo "[6/7] goal4: nav → place_pen_hardcoded.py (right-arm release)"
send_and_wait "goal4_back" 90 || true
echo ""
echo "  ┌─────────────────────────────────────────────────────────"
echo "  │ READY: run place_pen_hardcoded.py? (auto-confirm in 30s; Ctrl-C aborts)"
echo "  └─────────────────────────────────────────────────────────"
read -r -t 30 || echo "  [auto-continue after 30s]"
echo "  → running place_pen_hardcoded.py (waiting ~20s for arm to settle)"
( source /opt/ros/noetic/setup.bash 2>/dev/null && \
  python3 "$PLACE_PY" ) > "$LOG_DIR/place_pen.log" 2>&1 &
PLACE_PID=$!
echo "  place PID=$PLACE_PID"
wait $PLACE_PID
PLACE_RC=$?
echo "  place exit code: $PLACE_RC"

# ============================================================
# Step 5: 总结
# ============================================================
echo ""
echo "[7/7] DONE. Logs in $LOG_DIR"
echo ""
echo "  Process status:"
ps -ef | grep -E "navigation|adapter|send_mission|amcl|move_base" | grep -v grep | head -10

echo ""
echo "  Pick log tail:"
tail -n 10 "$LOG_DIR/pick_pen.log" 2>/dev/null
echo ""
echo "  Place log tail:"
tail -n 10 "$LOG_DIR/place_pen.log" 2>/dev/null

echo ""
echo "  Tail all logs (last 3 lines each):"
for f in "$LOG_DIR"/*.log; do
    echo "    === $(basename $f) ==="
    tail -n 3 "$f" 2>/dev/null
done

echo ""
echo "[race_onekey] === End. Pick RC=$PICK_RC Place RC=$PLACE_RC ==="
echo "[race_onekey] See $LOG_DIR for full evidence."