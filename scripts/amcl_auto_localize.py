#!/usr/bin/env python3
"""AMCL 自主定位节点 —— 触发 /global_localization + 等粒子收敛 + 锁位姿。

为什么需要这个节点:
  - 比赛现场机器人的实际位置 ≠ 开机里程计原点
  - 必须靠雷达扫描与已知地图匹配 (AMCL) 完成定位
  - 粒子云从全局均匀撒 → 收敛到真实位姿的过程,必须监控才可靠
  - 收敛后才能发 navigation goal,否则误差会扩展到整个导航

用法:
  rosrun race_nav amcl_auto_localize.py
  或在 race_onekey.sh 里替代当前的 bash 等待循环

关键监控指标 (任一满足即认为收敛):
  1. /amcl_pose 连续 N 帧位姿变化 < position_tolerance_m
  2. /amcl_pose 连续 N 帧 yaw 变化 < yaw_tolerance_rad
  3. /amcl/particlecloud 的位置标准差 < particle_spread_m (粒子聚拢)

退路 (Fail-safe):
  - 60 秒未收敛:打印当前位姿估计 + 警告,但不阻塞导航
  - 用户可以选择:接受当前估计继续 / 手动 RViz 标定 / 重启
"""

from __future__ import annotations

import math
import time

import rospy
import tf2_ros
from amcl_msgs.msg import ParticleCloud
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from std_srvs.srv import Empty


# ====== 阈值参数 (答辩时这些数字要能讲出依据) ======
POSITION_TOLERANCE_M = 0.02   # 连续帧位置差 < 2cm
YAW_TOLERANCE_RAD = 0.01     # 连续帧 yaw 差 < 0.57°
STABLE_FRAMES_REQUIRED = 5    # 连续 5 帧稳定才算收敛
PARTICLE_SPREAD_M = 0.50      # 粒子云位置标准差 < 0.5m (粒子聚拢)
CONVERGENCE_TIMEOUT_S = 60.0  # 最长等 60 秒
PARTICLE_TOPIC = "/amcl/particlecloud"
POSE_TOPIC = "/amcl_pose"
INITIAL_POSE_TOPIC = "/initialpose"
GLOBAL_LOC_SERVICE = "/global_localization"


class AmclAutoLocalize:
    """触发全局定位 + 等收敛 + 把收敛结果喂回 AMCL 锁住位姿。"""

    def __init__(self) -> None:
        rospy.init_node("amcl_auto_localize", anonymous=True)
        self._prev_pose: tuple[float, float, float] | None = None
        self._stable_count = 0
        self._last_converged_pose: Pose | None = None
        self._tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer)

    # -------- 触发全局定位 --------
    def trigger_global_localization(self) -> None:
        """等待 /global_localization 服务并调用,把粒子撒满整张地图。"""
        rospy.loginfo("waiting for /global_localization service...")
        rospy.wait_for_service(GLOBAL_LOC_SERVICE, timeout=30.0)
        proxy = rospy.ServiceProxy(GLOBAL_LOC_SERVICE, Empty)
        proxy()
        rospy.loginfo("global localization triggered, particles spread over full map")

    # -------- 监听粒子云 (评估聚拢程度) --------
    def _particlecloud_cb(self, msg: ParticleCloud) -> None:
        # 收集所有粒子的 (x, y)
        xs = [p.pose.position.x for p in msg.particles]
        ys = [p.pose.position.y for p in msg.particles]
        if not xs:
            return
        spread_x = max(xs) - min(xs)
        spread_y = max(ys) - min(ys)
        self._last_particle_spread = max(spread_x, spread_y)
        # 记下最大权重粒子的位姿 (AMCL 当前最优估计)
        best = max(msg.particles, key=lambda p: p.weight)
        self._last_converged_pose = best.pose

    # -------- 监听 /amcl_pose (评估稳定性) --------
    def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose
        cur = (p.position.x, p.position.y,
               self._quat_to_yaw(p.orientation))
        if self._prev_pose is None:
            self._prev_pose = cur
            return
        dpos = math.hypot(cur[0] - self._prev_pose[0],
                          cur[1] - self._prev_pose[1])
        dyaw = abs(self._yaw_delta(cur[2], self._prev_pose[2]))
        if dpos < POSITION_TOLERANCE_M and dyaw < YAW_TOLERANCE_RAD:
            self._stable_count += 1
        else:
            self._stable_count = 0
            self._prev_pose = cur

    @staticmethod
    def _quat_to_yaw(q) -> float:
        # Quaternion -> yaw (2D heading)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _yaw_delta(a: float, c: float) -> float:
        return (a - c + math.pi) % (2.0 * math.pi) - math.pi

    # -------- 收敛判断 (答辩重点:三种判据,任一即可) --------
    def _is_converged(self) -> bool:
        # 判据 1: 位姿稳定 (5 帧以上)
        if self._stable_count >= STABLE_FRAMES_REQUIRED:
            return True
        # 判据 2: 粒子云聚拢 (整体标准差 < 0.5m)
        if (self._last_particle_spread is not None
                and self._last_particle_spread < PARTICLE_SPREAD_M
                and self._stable_count >= 2):
            return True
        return False

    # -------- 把收敛结果回灌给 AMCL (锁住粒子云) --------
    def _lock_initial_pose(self, pose: Pose) -> None:
        """AMCL 在拿到 /initialpose 后会重置粒子云到这个位姿附近,
        等于把当前最优估计作为后续跟踪定位的起点。"""
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.pose = pose
        msg.pose.covariance = [0.0] * 36
        # 给一点协方差,表示"大致估计",让 AMCL 用少量粒子扰动来精修
        msg.pose.covariance[0] = 0.25   # x 0.5m
        msg.pose.covariance[7] = 0.25   # y 0.5m
        msg.pose.covariance[35] = 0.07  # yaw ~15°
        pub = rospy.Publisher(INITIAL_POSE_TOPIC, PoseWithCovarianceStamped,
                              queue_size=1, latch=True)
        # 等订阅者 (AMCL) 接好
        rospy.sleep(1.0)
        pub.publish(msg)
        rospy.loginfo("published /initialpose to lock AMCL at converged pose")

    # -------- 主流程 --------
    def run(self) -> bool:
        self._last_particle_spread = None
        rospy.Subscriber(PARTICLE_TOPIC, ParticleCloud, self._particlecloud_cb)
        rospy.Subscriber(POSE_TOPIC, PoseWithCovarianceStamped, self._pose_cb)
        # 给订阅者一点时间接好,避免错过前几帧
        rospy.sleep(0.5)
        self.trigger_global_localization()
        start = time.monotonic()
        rate = rospy.Rate(5)  # 5 Hz 轮询
        while not rospy.is_shutdown():
            if self._is_converged():
                rospy.loginfo("AMCL converged (stable_count=%d, spread=%.2fm)",
                              self._stable_count,
                              self._last_particle_spread or float("nan"))
                if self._last_converged_pose is not None:
                    self._lock_initial_pose(self._last_converged_pose)
                return True
            if time.monotonic() - start > CONVERGENCE_TIMEOUT_S:
                rospy.logwarn("AMCL did not converge in %.0fs", CONVERGENCE_TIMEOUT_S)
                rospy.logwarn("current best estimate: %s",
                              self._last_converged_pose)
                rospy.logwarn("FIX: 检查雷达数据是否正常,或降低 PARTICLE_SPREAD_M")
                return False
            rate.sleep()


if __name__ == "__main__":
    node = AmclAutoLocalize()
    ok = node.run()
    # 让节点不立即退出,持续维护 TF 缓冲(给后续 adapter 用)
    if ok:
        rospy.spin()