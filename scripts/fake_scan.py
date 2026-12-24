#!/usr/bin/env python3
"""Publish a static LaserScan for software tests. No serial device is opened."""
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

rospy.init_node("navctl_fake_scan")
pub = rospy.Publisher("/scan", LaserScan, queue_size=2)
odom_pub = rospy.Publisher("/odom", Odometry, queue_size=2)
goal_pub = rospy.Publisher("/NavOA_goal", PoseStamped, queue_size=1, latch=True)
goal = PoseStamped()
goal.header.frame_id = "map"
goal.pose.position.x = 1.0
goal.pose.orientation.w = 1.0
goal_pub.publish(goal)
rate = rospy.Rate(10)
while not rospy.is_shutdown():
    msg = LaserScan()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = rospy.get_param("~frame_id", "laser_frame")
    msg.angle_min = -3.14
    msg.angle_max = 3.14
    msg.angle_increment = 6.28 / 360.0
    msg.range_min = 0.05
    msg.range_max = 20.0
    msg.ranges = [2.0] * 360
    pub.publish(msg)
    odom = Odometry()
    odom.header.stamp = msg.header.stamp
    odom.header.frame_id = "odom"
    odom.child_frame_id = "base_footprint"
    odom.pose.pose.orientation.w = 1.0
    odom_pub.publish(odom)
    goal.header.stamp = msg.header.stamp
    goal_pub.publish(goal)
    rate.sleep()
