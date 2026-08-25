#!/usr/bin/env python3
"""Hardcoded dual-arm pick sequence for Mercury X1.

Drop into: nav has already brought the chassis to goal_3, robot facing desk 1.
We open both grippers, descend both arms to grasp_z (0.58m), close, lift.

Assumptions (must be tuned on-site):
  - ttyACM0 = left arm, ttyACM1 = right arm
  - Desk height = 0.66m, pen at z = 0.58m (66 - 7 - 1)
  - Robot is already oriented to face the desk (per pose in site_yaml)
  - Mercury X1 arm uses 7 DOF
  - Adaptive gripper: 0 = fully open, 100 = fully closed

Usage:
  python3 ~/scripts/pick_pen_hardcoded.py
"""
from __future__ import annotations

import sys
import time

from pymycobot import Mercury

# Serial ports (verify on-site if ttyACM order differs)
LEFT_PORT = "/dev/ttyACM0"
RIGHT_PORT = "/dev/ttyACM1"

# Joint angles (degrees): observation pose, arms lifted
# These are HARDCODED — tune by running interactively first
OBSERVE_ANGLES_L = [-44.24, 15.56, 0.0, -102.59, 65.28, 52.06, 23.49]
OBSERVE_ANGLES_R = [44.24, -15.56, 0.0, 102.59, -65.28, -52.06, -23.49]

# Vertical descent values (mm): Mercury uses send_base_coord(3, z, speed)
# At observation pose, base Z is around 0 mm; we add offset.
PREGRASP_Z_MM = 200   # 20 cm above pen
GRASP_Z_MM = 100      # at pen level (66cm desk - 14cm pen/2 - 1cm clearance)
LIFT_Z_MM = 350       # 35 cm above pen after grasp (transport height)

SPEED = 30
GRIPPER_OPEN = 0
GRIPPER_CLOSE = 70  # 0=open, 100=closed; 70 leaves room for variable pen sizes
GRIPPER_SPEED = 50


def connect(port: str) -> Mercury:
    print(f"[pick] connecting to {port}", flush=True)
    mc = Mercury(port)
    time.sleep(0.5)
    mc.power_on()
    time.sleep(1.5)
    if not mc.is_power_on():
        raise RuntimeError(f"{port}: power_on failed")
    print(f"[pick] {port}: power_on OK", flush=True)
    return mc


def main() -> int:
    print("[pick] starting dual-arm pick sequence", flush=True)
    ml = connect(LEFT_PORT)
    mr = connect(RIGHT_PORT)

    # Set adaptive gripper mode
    ml.set_gripper_mode(0)
    mr.set_gripper_mode(0)
    time.sleep(0.5)

    # Move both arms to observation pose
    print("[pick] → observation pose (joint angles)", flush=True)
    ml.send_angles(OBSERVE_ANGLES_L, SPEED)
    mr.send_angles(OBSERVE_ANGLES_R, SPEED)
    time.sleep(4)  # give arms time to settle

    # Open both grippers
    print("[pick] → grippers OPEN", flush=True)
    ml.set_gripper_value(GRIPPER_OPEN, GRIPPER_SPEED)
    mr.set_gripper_value(GRIPPER_OPEN, GRIPPER_SPEED)
    time.sleep(2)

    # Descend to pre-grasp
    print(f"[pick] → pre-grasp z={PREGRASP_Z_MM}mm", flush=True)
    ml.send_base_coord(3, PREGRASP_Z_MM, SPEED)
    mr.send_base_coord(3, PREGRASP_Z_MM, SPEED)
    time.sleep(3)

    # Descend to grasp height
    print(f"[pick] → grasp z={GRASP_Z_MM}mm", flush=True)
    ml.send_base_coord(3, GRASP_Z_MM, SPEED)
    mr.send_base_coord(3, GRASP_Z_MM, SPEED)
    time.sleep(3)

    # Close both grippers (dual-arm hug)
    print(f"[pick] → grippers CLOSE to {GRIPPER_CLOSE}", flush=True)
    ml.set_gripper_value(GRIPPER_CLOSE, GRIPPER_SPEED)
    mr.set_gripper_value(GRIPPER_CLOSE, GRIPPER_SPEED)
    time.sleep(3)

    # Lift
    print(f"[pick] → lift z={LIFT_Z_MM}mm", flush=True)
    ml.send_base_coord(3, LIFT_Z_MM, SPEED)
    mr.send_base_coord(3, LIFT_Z_MM, SPEED)
    time.sleep(3)

    print("[pick] OK dual-arm pick complete", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())