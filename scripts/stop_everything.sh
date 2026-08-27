#!/usr/bin/env bash
# stop_everything.sh — ROBOTAC 决赛紧急停止
#
# 比赛现场任何时候按这个脚本：
#   1. 杀光所有 ROS 1/2 进程
#   2. 杀光 pick/place 脚本
#   3. 保留机械臂当前姿态（不主动回 home，断电才掉）
#
# 用法：
#   bash ~/scripts/stop_everything.sh
set +e

echo "[stop] killing all ROS 1/2 + race processes..."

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
pkill -9 -f "race_onekey" 2>/dev/null
pkill -9 -f "pick_pen_hardcoded" 2>/dev/null
pkill -9 -f "place_pen_hardcoded" 2>/dev/null

sleep 2

echo "[stop] still alive (should be empty):"
ps -ef | grep -E "roslaunch|ros2|adapter|bridge|single_shot|fake|pick_pen|place_pen|move_base|amcl" | grep -v grep | head -10

echo ""
echo "[stop] OK. Manual recovery:"
echo "  - power cycle底盘 if needed"
echo "  - 重新 push 机器人到起点 (goal1_start ≈ (0.030, -0.033))"
echo "  - bash ~/scripts/race_onekey.sh (1-key 启动)"