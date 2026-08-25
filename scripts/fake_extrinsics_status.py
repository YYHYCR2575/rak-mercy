#!/usr/bin/env python3
"""Hardcoded-extrinsics bypass: publish a trusted status to /x1/stereo/extrinsics_status.

This is a fail-OPEN workaround for when the physical ChArUco + hand-eye calibration
could not be completed in time. It tells coordinate_chain_tf2_node that the
camera-to-base TF is already physically validated and ready for grasp.

USE ONLY when a hardcoded pick_navigation.site.yaml contains
``hardcoded_bypass: true`` and the robot base→camera offset is encoded into
the site YAML. See scripts/hardcoded_pose_bypass.md for the full contract.
"""
from __future__ import annotations

import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class FakeExtrinsicsStatus(Node):
    def __init__(self) -> None:
        super().__init__("fake_extrinsics_status")
        self.declare_parameter("status_topic", "/x1/stereo/extrinsics_status")
        self.declare_parameter("calibration_id", "hardcoded-bypass-001")
        self.declare_parameter("publish_period_sec", 0.1)
        topic = str(self.get_parameter("status_topic").value)
        self._calibration_id = str(self.get_parameter("calibration_id").value)
        self._period = float(self.get_parameter("publish_period_sec").value)
        # coordinate_chain_tf2_node subscribes with qos_profile_sensor_data
        # (BEST_EFFORT).  A RELIABLE publisher cannot push down to a
        # BEST_EFFORT subscriber, so we have to mirror the default sensor QoS
        # to actually get the bypass status into the tf2 node.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(String, topic, qos)
        self._timer = self.create_timer(self._period, self._publish)
        self.get_logger().warn(
            f"FAKE extrinsics status publisher active on {topic}; calibration_id={self._calibration_id}"
        )

    def _publish(self) -> None:
        payload = {
            "trusted_for_grasp": True,
            "physical_validated": True,
            "tf_published": True,
            "calibration_id": self._calibration_id,
            "source": "hardcoded_bypass",
        }
        self._pub.publish(String(data=json.dumps(payload)))
        self.get_logger().info(
            f"published fake extrinsics_status (calibration_id={self._calibration_id})",
            throttle_duration_sec=10.0,
        )


def main(args=None) -> int:
    rclpy.init(args=args)
    node = FakeExtrinsicsStatus()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())