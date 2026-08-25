#!/usr/bin/env python3
"""Hardcoded place sequence for Mercury X1 (right arm places the pen).

Drop into: nav has already brought the chassis to goal_4, robot facing desk 2.

We open the right-arm gripper to release the pen above desk 2, then lift.

Assumptions (must be tuned on-site):
  - ttyACM0 = left arm, ttyACM1 = right arm
  - Desk height = 0.66m, place at z = 0.58m
  - Robot is already oriented to face the desk (per pose in site_yaml)
  - Mercury X1 arm uses 7 DOF

Usage:
  python3 ~/scripts/place_pen_hardcoded.py
"""
from __future__ import annotations

import sys
import time

from pymycobot import Mercury

LEFT_PORT = "/dev/ttyACM0"
RIGHT_PORT = "/dev/ttyACM1"

# Same observation pose as pick
OBSERVE_ANGLES_L = [-44.24, 15.56, 0.0, -102.59, 65.28, 52.06, 23.49]
OBSERVE_ANGLES_R = [44.24, -15.56, 0.0, 102.59, -65.28, -52.06, -23.49]

# Vertical positions (mm)
TRANSPORT_Z_MM = 350   # carrying height above desk
PLACE_Z_MM = 150       # release point (just above desk surface, not too low)
LIFT_Z_MM = 350        # retract after release

SPEED = 30
GRIPPER_OPEN = 0
GRIPPER_SPEED = 50


def connect(port: str) -> Mercury:
    print(f"[place] connecting to {port}", flush=True)
    mc = Mercury(port)
    time.sleep(0.5)
    mc.power_on()
    time.sleep(1.5)
    if not mc.is_power_on():
        raise RuntimeError(f"{port}: power_on failed")
    print(f"[place] {port}: power_on OK", flush=True)
    return mc


def main() -> int:
    print("[place] starting right-arm place sequence", flush=True)
    ml = connect(LEFT_PORT)
    mr = connect(RIGHT_PORT)

    ml.set_gripper_mode(0)
    mr.set_gripper_mode(0)
    time.sleep(0.5)

    # Both arms at transport height (carrying the pen from desk 1)
    print("[place] → transport height", flush=True)
    ml.send_angles(OBSERVE_ANGLES_L, SPEED)
    mr.send_angles(OBSERVE_ANGLES_R, SPEED)
    time.sleep(4)

    # Lower both to place height (just above desk 2 surface)
    print(f"[place] → place z={PLACE_Z_MM}mm", flush=True)
    ml.send_base_coord(3, PLACE_Z_MM, SPEED)
    mr.send_base_coord(3, PLACE_Z_MM, SPEED)
    time.sleep(3)

    # Open right-arm gripper to release pen (left keeps gripper closed)
    print("[place] → right gripper OPEN (release pen)", flush=True)
    mr.set_gripper_value(GRIPPER_OPEN, GRIPPER_SPEED)
    time.sleep(2)

    # Lift both arms back to transport height
    print(f"[place] → lift z={LIFT_Z_MM}mm", flush=True)
    ml.send_base_coord(3, LIFT_Z_MM, SPEED)
    mr.send_base_coord(3, LIFT_Z_MM, SPEED)
    time.sleep(3)

    print("[place] OK place complete", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())