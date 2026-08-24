#!/usr/bin/env bash
# M2 物理双目标定（IMX219 stereo @ 640x360）
# 参考 Deyes/tools/m2_calibration_workflow.md
#
# 用法：
#   1. 准备 ChArUco 板（8x6 squares @ 30mm square, 22mm marker, DICT_5X5_1000）+ 卡尺量板总尺寸
#      或 9x6 内角点棋盘（BOARD_KIND=checkerboard）+ 卡尺量单格边长
#   2. 启动 IMX219 立体相机发布（640x360@30）
#   3. ./m2_calibrate.sh capture 0.030        # 采 50 帧 (默认 ChArUco)
#      ./m2_calibrate.sh capture 0.0254 checkerboard   # 切回棋盘
#   4. 核对候选输出: reproj_rms_px / epipolar_p95_px / T[0] 符号 / 尺度
#   5. ./m2_calibrate.sh compute 0.030        # 求解,生成 YAML
#
# 候选 YAML 路径：
#   /home/elephant/temp/deyes/calibration/<utc-session>/stereo_calib_candidate.yaml
# **不会**自动 copy 到 config/camera/ — 等人工审阅报告再决定

# 注意：故意不开 `set -u`。
# ROS 2 的 setup.bash 引用 `AMENT_TRACE_SETUP_FILES`（tracing 时才设），
# 在普通 shell 上下文里是 unbound variable，set -u 会让 source 直接 abort。

ROS_SETUP=/opt/ros/galactic/setup.bash
WS_SETUP=/home/elephant/deyes_physical_ws_8375517/install/setup.bash
SESSION_ROOT=/home/elephant/temp/deyes/calibration
SAMPLES=50

# ChArUco 默认（队友 PR #2 + 我接上的 source 分支）
BOARD_KIND_DEFAULT=charuco
BOARD_SOURCE_CHARUCO=physical_charuco
BOARD_SQUARES_X=8
BOARD_SQUARES_Y=6
BOARD_SQUARE_M_DEFAULT=0.030          # 30mm square
BOARD_MARKER_SIZE_M=0.022             # 22mm marker

# 棋盘 fallback（9x6 内角点）
BOARD_SOURCE_CHECKERBOARD=physical_checkerboard
BOARD_COLS_CHECKERBOARD=9
BOARD_ROWS_CHECKERBOARD=6

die() { echo "ERROR: $*" >&2; exit 1; }

if [ ! -f "$WS_SETUP" ]; then
  die "deyes workspace not found at $WS_SETUP"
fi

# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"

CMD="${1:-help}"
SQUARE_M="${2:-}"
KIND="${3:-$BOARD_KIND_DEFAULT}"   # charuco | checkerboard

case "$KIND" in
  charuco)
    BOARD_SOURCE="$BOARD_SOURCE_CHARUCO"
    # board_inner_corners for charuco = (squares_x-1, squares_y-1)
    BOARD_INNER_COLS=$((BOARD_SQUARES_X - 1))
    BOARD_INNER_ROWS=$((BOARD_SQUARES_Y - 1))
    [ -n "$SQUARE_M" ] || SQUARE_M="$BOARD_SQUARE_M_DEFAULT"
    ;;
  checkerboard)
    BOARD_SOURCE="$BOARD_SOURCE_CHECKERBOARD"
    BOARD_INNER_COLS="$BOARD_COLS_CHECKERBOARD"
    BOARD_INNER_ROWS="$BOARD_ROWS_CHECKERBOARD"
    [ -n "$SQUARE_M" ] || die "用法: $0 capture <square_size_m> checkerboard   (例: 0.0254 for 25.4mm)"
    ;;
  *)
    die "BOARD_KIND 必须是 charuco 或 checkerboard (收到: $KIND)"
    ;;
esac

case "$CMD" in
  capture)
    SESSION="${SESSION_ROOT}/$(date -u +%Y%m%dT%H%M%SZ)"
    # Python 工具自己 mkdir session_dir (exist_ok=False)。
    # 我们必须**不**预创建，否则第二次 mkdir 会 FileExistsError。
    # 同时清掉之前失败留下的 stale dir，避免重跑撞名。
    if [ -d "$SESSION" ]; then
      echo "[m2] 清理 stale session dir: $SESSION"
      rm -rf "$SESSION"
    fi
    echo "[m2] session: $SESSION"
    if [ "$KIND" = "charuco" ]; then
      echo "[m2] board: ChArUco ${BOARD_SQUARES_X}x${BOARD_SQUARES_Y} squares  square: ${SQUARE_M}m  marker: ${BOARD_MARKER_SIZE_M}m"
    else
      echo "[m2] board: checkerboard ${BOARD_INNER_COLS}x${BOARD_INNER_ROWS} inner  square: ${SQUARE_M}m"
    fi
    echo "[m2] samples: ${SAMPLES}  source: ${BOARD_SOURCE}"
    echo "[m2] 移动板覆盖 九宫格位置 + 近中远距离 + 轻微 yaw/pitch/roll"
    if [ "$KIND" = "charuco" ]; then
      ros2 run deyes_stereo physical_stereo_calibration capture \
        --session-dir "$SESSION" \
        --source "$BOARD_SOURCE" \
        --squares-x "$BOARD_SQUARES_X" --squares-y "$BOARD_SQUARES_Y" \
        --marker-size-m "$BOARD_MARKER_SIZE_M" \
        --square-size-m "$SQUARE_M" \
        --board-cols "$BOARD_INNER_COLS" --board-rows "$BOARD_INNER_ROWS" \
        --samples "$SAMPLES"
    else
      ros2 run deyes_stereo physical_stereo_calibration capture \
        --session-dir "$SESSION" \
        --source "$BOARD_SOURCE" \
        --board-cols "$BOARD_INNER_COLS" --board-rows "$BOARD_INNER_ROWS" \
        --square-size-m "$SQUARE_M" \
        --samples "$SAMPLES"
    fi
    echo "[m2] capture done.  session: $SESSION"
    echo "[m2] next: 核对 manifest, 然后 $0 compute $SQUARE_M [$KIND]"
    ;;

  compute)
    # 取最近的 session
    SESSION="$(ls -1dt "${SESSION_ROOT}"/*/ 2>/dev/null | head -1)"
    [ -n "$SESSION" ] || die "没找到 capture session, 先跑 $0 capture $SQUARE_M [$KIND]"
    SESSION="${SESSION%/}"
    # 用 manifest.capture_source 决定 board 形状（capture 时已经写入）
    CAPTURE_SOURCE="$(grep -o '"capture_source": *"[^"]*"' "$SESSION/capture_manifest.json" 2>/dev/null | sed 's/.*: *"\([^"]*\)"/\1/' | head -1)"
    [ -n "$CAPTURE_SOURCE" ] || CAPTURE_SOURCE="$BOARD_SOURCE"
    echo "[m2] compute on session: $SESSION"
    echo "[m2] capture_source (from manifest): $CAPTURE_SOURCE"
    echo "[m2] ** 3 项人工确认 (--confirm-* flags):"
    echo "       1. 左右目没交换 (--confirm-left-right)"
    echo "       2. 基线符号正确 (--confirm-baseline-sign)"
    echo "       3. 尺度匹配卡尺读数 (--confirm-scale)"
    read -rp "[m2] 3 项确认都做了? [y/N] " ok
    [ "$ok" = "y" ] || die "需要先 3 项确认再 compute"
    if [ "$CAPTURE_SOURCE" = "physical_charuco" ]; then
      ros2 run deyes_stereo physical_stereo_calibration compute \
        --session-dir "$SESSION" \
        --robot-id "$(hostname)" \
        --camera-pair-id imx219-stereo \
        --source "$CAPTURE_SOURCE" \
        --board-cols "$BOARD_INNER_COLS" --board-rows "$BOARD_INNER_ROWS" \
        --square-size-m "$SQUARE_M" \
        --confirm-left-right --confirm-baseline-sign --confirm-scale
    else
      ros2 run deyes_stereo physical_stereo_calibration compute \
        --session-dir "$SESSION" \
        --robot-id "$(hostname)" \
        --camera-pair-id imx219-stereo \
        --source "$CAPTURE_SOURCE" \
        --board-cols "$BOARD_INNER_COLS" --board-rows "$BOARD_INNER_ROWS" \
        --square-size-m "$SQUARE_M" \
        --confirm-left-right --confirm-baseline-sign --confirm-scale
    fi
    echo ""
    echo "[m2] 候选 YAML: $SESSION/stereo_calib_candidate.yaml"
    echo "[m2] **不**自动 copy 到 config/camera/ — 审阅报告和报告里的:"
    echo "       reproj_rms_px (< 0.50 px ?)"
    echo "       epipolar_p95_px (< 0.50 px ?)"
    echo "       T[0] 符号 (符合已知左在右前的基线?)"
    echo "[m2] 7 个停止条件任一不满足 -> 标 validated=false, 不进点云/抓取"
    ;;

  help|*)
    cat <<EOF
M2 物理双目标定 — 用法:
  $0 capture [<square_size_m>] [charuco|checkerboard]
       # 默认 charuco 0.030m，棋盘需自填边长
  $0 compute  [<square_size_m>] [charuco|checkerboard]
       # 默认从 capture_manifest.json 读 capture_source

<square_size_m>: 卡尺实测的单格边长 (m), 例 25.4mm -> 0.0254

ChArUco 板 (默认):
  - 8x6 squares, 30mm square, 22mm marker, DICT_5X5_1000
  - 打印必须 100% scale + 卡尺核对总尺寸 240mm x 180mm

棋盘 (fallback):
  - 9x6 内角点 (不是 8x7)
  - print at 100% scale
  - 边长用卡尺量, 不得继承旧板

候选 YAML 路径:
  $SESSION_ROOT/<utc-session>/stereo_calib_candidate.yaml

跑完 compute 后:
  1. 检查 reproj_rms_px < 0.50, epipolar_p95_px < 0.50
  2. 检查 T[0] 符号 (基线方向)
  3. 检查 K1/D1/K2/D2/P1/P2/Q 矩阵
  4. 报告 + 矩阵 -> 人工审阅
  5. **不**自动 copy 到 config/camera/stereo_calib.yaml — 等批准
EOF
    ;;
esac
