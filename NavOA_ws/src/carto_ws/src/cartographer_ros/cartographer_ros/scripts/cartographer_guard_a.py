#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
cartographer_guard.py  (simplified, no holding)

触发器：
  1) 匹配分数连续低于阈值 → 进入 WAITING
  2) 雷达连续稳定         → 执行全局重定位

重定位方式：FinishTrajectory + StartTrajectory（始终全局定位）
恢复后：固定稳定期，期间不做干预
"""

import math
import rospy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from cartographer_ros_msgs.srv import FinishTrajectory, StartTrajectory, FinishTrajectoryRequest, StartTrajectoryRequest


class CartographerGuard:
    STATE_MONITOR     = 0
    STATE_WAITING     = 1
    STATE_RECOVERING  = 2
    STATE_STABILIZING = 3

    def __init__(self):
        # 分数触发
        self.score_topic   = rospy.get_param("~score_topic", "/matching_score")
        self.score_threshold = rospy.get_param("~score_threshold", 0.8)
        self.score_consecutive_frames = rospy.get_param("~score_consecutive_frames", 10)

        # 雷达稳定触发
        self.scan_topic            = rospy.get_param("~scan_topic", "/scan")
        self.scan_stable_frames    = rospy.get_param("~scan_stable_frames", 10)
        self.scan_change_threshold = rospy.get_param("~scan_change_threshold", 0.05)

        # 恢复配置
        self.stabilizing_duration = rospy.get_param("~stabilizing_duration", 5.0)
        self.finish_service       = rospy.get_param("~finish_service", "/finish_trajectory")
        self.start_service        = rospy.get_param("~start_service", "/start_trajectory")
        self.config_dir           = rospy.get_param("~config_dir", "")
        self.config_file          = rospy.get_param("~config_file", "")
        self.trajectory_id        = rospy.get_param("~trajectory_id", 1)

        # 内部状态
        self.state              = self.STATE_MONITOR
        self.score_low_count    = 0
        self.scan_stable_count  = 0
        self.prev_scan          = None
        self.last_recovery_time = 0.0
        self.stabilizing_start  = 0.0

        # 订阅
        rospy.Subscriber(self.score_topic, Float32, self.score_callback)
        rospy.Subscriber(self.scan_topic, LaserScan, self.scan_callback)

        # 服务
        rospy.wait_for_service(self.finish_service)
        rospy.wait_for_service(self.start_service)
        self.finish = rospy.ServiceProxy(self.finish_service, FinishTrajectory)
        self.start  = rospy.ServiceProxy(self.start_service,  StartTrajectory)

        # 定时器（仅用于稳定期超时）
        self.timer = rospy.Timer(rospy.Duration(0.5), self.timer_callback)

        rospy.loginfo("CartographerGuard (simplified, no hold) initialized, state=MONITOR")

    # ──── 状态切换 ────
    def set_state(self, new_state):
        self.state = new_state
        if new_state == self.STATE_MONITOR:
            self.score_low_count = 0
            self.scan_stable_count = 0
            self.prev_scan = None
        elif new_state == self.STATE_WAITING:
            self.scan_stable_count = 0
            self.prev_scan = None
        elif new_state == self.STATE_STABILIZING:
            self.stabilizing_start = rospy.Time.now().to_sec()
        rospy.loginfo(f"State -> {new_state}")

    # ──── 分数回调（MONITOR） ────
    def score_callback(self, msg):
        if self.state != self.STATE_MONITOR:
            return
        if msg.data < self.score_threshold:
            self.score_low_count += 1
            if self.score_low_count >= self.score_consecutive_frames:
                rospy.logwarn(f"TRIGGER1: score < {self.score_threshold} for {self.score_low_count} frames")
                self.set_state(self.STATE_WAITING)
        else:
            self.score_low_count = 0

    # ──── 雷达回调（WAITING） ────
    def scan_callback(self, msg):
        if self.state != self.STATE_WAITING:
            return

        ranges = [r for i, r in enumerate(msg.ranges)
                  if i % 5 == 0 and not (math.isinf(r) or math.isnan(r)) and 0.1 < r < 10.0]
        if not ranges:
            return

        if self.prev_scan is not None:
            min_len = min(len(ranges), len(self.prev_scan))
            if min_len > 0:
                diff = sum(abs(ranges[i] - self.prev_scan[i]) for i in range(min_len)) / min_len
                if diff < self.scan_change_threshold:
                    self.scan_stable_count += 1
                    if self.scan_stable_count >= self.scan_stable_frames:
                        rospy.logwarn("TRIGGER2: scan stable, starting recovery")
                        self.do_recovery()
                else:
                    self.scan_stable_count = 0
        else:
            self.scan_stable_count = 0
        self.prev_scan = ranges

    # ──── 全局重定位 ────
    def do_recovery(self):
        now = rospy.Time.now().to_sec()
        if now - self.last_recovery_time < 10.0:
            rospy.logwarn_throttle(10.0, "Recovery in cooldown")
            self.set_state(self.STATE_WAITING)
            return

        self.set_state(self.STATE_RECOVERING)
        rospy.logwarn("Starting global relocation...")

        try:
            req = FinishTrajectoryRequest(trajectory_id=self.trajectory_id)
            self.finish(req)
            rospy.sleep(0.5)

            req = StartTrajectoryRequest()
            req.configuration_directory = self.config_dir
            req.configuration_basename  = self.config_file
            req.use_initial_pose        = False
            req.relative_to_trajectory_id = 0

            resp = self.start(req)
            self.trajectory_id = resp.trajectory_id
            rospy.logwarn(f"New trajectory {self.trajectory_id} started (global)")

            self.last_recovery_time = now
            self.set_state(self.STATE_STABILIZING)

        except Exception as e:
            rospy.logerr(f"Recovery failed: {e}")
            self.set_state(self.STATE_MONITOR)

    # ──── 稳定期超时 ────
    def timer_callback(self, event):
        if self.state != self.STATE_STABILIZING:
            return
        elapsed = rospy.Time.now().to_sec() - self.stabilizing_start
        if elapsed >= self.stabilizing_duration:
            rospy.loginfo("Stabilizing timeout, back to MONITOR")
            self.set_state(self.STATE_MONITOR)


if __name__ == "__main__":
    rospy.init_node("cartographer_guard")
    node = CartographerGuard()
    rospy.spin()