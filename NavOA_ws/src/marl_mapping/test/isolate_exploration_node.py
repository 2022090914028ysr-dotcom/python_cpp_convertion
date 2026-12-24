#!/usr/bin/env python3
"""Isolated ROS wiring check for the C++ exploration node.

Starts its own roscore. Does not start move_base, Cartographer, motors,
or sensors, and does not use the default ROS master.
"""

import os
import signal
import socket
import subprocess
import sys
import time

PORT = 11334
ITEST = "/userdata/exploration_node_release/itest"
NODE = "/userdata/exploration_node_release/install/lib/marl_mapping/exploration_node"
MASTER = "http://127.0.0.1:%d" % PORT


def port_open(port):
    probe = socket.socket()
    probe.settimeout(0.2)
    try:
        return probe.connect_ex(("127.0.0.1", port)) == 0
    finally:
        probe.close()


def main():
    if port_open(PORT):
        raise SystemExit("port %d is already in use" % PORT)
    os.makedirs(ITEST + "/logs", exist_ok=True)
    os.environ["ROS_MASTER_URI"] = MASTER
    os.environ["ROS_LOG_DIR"] = ITEST + "/logs"
    env = os.environ.copy()
    env["ROS_MASTER_URI"] = MASTER
    env["ROS_LOG_DIR"] = ITEST + "/logs"
    env["PATH"] = "/usr/bin:/bin:/opt/ros/noetic/bin:" + env.get("PATH", "")
    for key in ("PYTHONPATH", "PYTHONHOME"):
        env.pop(key, None)
    # ROS Python still needs the dist-packages path.
    env["PYTHONPATH"] = "/opt/ros/noetic/lib/python3/dist-packages"

    core_log = open(ITEST + "/roscore.log", "w")
    node_log = open(ITEST + "/node.log", "w")
    core = subprocess.Popen(
        ["roscore", "-p", str(PORT)],
        env=env, stdout=core_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    try:
        deadline = time.time() + 20
        while time.time() < deadline and not port_open(PORT):
            if core.poll() is not None:
                raise SystemExit("roscore exited")
            time.sleep(0.1)
        if not port_open(PORT):
            raise SystemExit("roscore did not open")

        node = subprocess.Popen(
            [NODE,
             "_idle_wait:=0.2",
             "_save_data:=false",
             "_visualization:=true",
             "_enable_region_filter:=true",
             "_region_shape_mode:=polygon",
             "_region_close_threshold:=0.2",
             "_map_padding_cells:=2",
             "_progress_update_interval:=0.5",
             "_data_dir:=%s/unused" % ITEST],
            env=env, stdout=node_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        try:
            code = exercise(env, node)
        finally:
            if node.poll() is None:
                os.killpg(node.pid, signal.SIGINT)
                try:
                    node.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(node.pid, signal.SIGKILL)
                    node.wait(timeout=5)
        if code != 0:
            sys.stderr.write(open(ITEST + "/node.log").read()[-4000:])
            return code
        return 0
    finally:
        if core.poll() is None:
            os.killpg(core.pid, signal.SIGINT)
            try:
                core.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(core.pid, signal.SIGKILL)
                core.wait(timeout=5)
        core_log.close()
        node_log.close()


def exercise(env, node):
    import rospy
    from actionlib_msgs.msg import GoalID
    from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from std_msgs.msg import String
    import tf2_ros
    from visualization_msgs.msg import Marker, MarkerArray

    rospy.init_node("exploration_node_isolate", anonymous=True)
    failures = []

    def check(condition, message):
        print(("OK " if condition else "FAIL ") + message)
        if not condition:
            failures.append(message)

    deadline = time.time() + 15
    while time.time() < deadline and node.poll() is None and not rospy.is_shutdown():
        topics = dict(rospy.get_published_topics())
        if "/move_base_simple/goal" in topics and "/exploration/progress" in topics:
            break
        time.sleep(0.1)
    topics = dict(rospy.get_published_topics())
    expected = {
        "/move_base_simple/goal": "geometry_msgs/PoseStamped",
        "/move_base/cancel": "actionlib_msgs/GoalID",
        "/exploration/progress": "std_msgs/String",
        "/exploration/frontiers": "visualization_msgs/MarkerArray",
        "/exploration/goal_marker": "visualization_msgs/Marker",
        "/exploration/region": "visualization_msgs/Marker",
        "/exploration/expanded_map": "nav_msgs/OccupancyGrid",
    }
    for topic, kind in expected.items():
        check(topics.get(topic) == kind, "publish %s as %s" % (topic, kind))
    check("/cmd_vel" not in topics, "node does not publish cmd_vel")
    check(not any(name.endswith("/status") or name.endswith("/feedback")
                  for name in topics), "no move_base action topics")

    _pubs, subs, _services = rospy.get_master().getSystemState()[-1]
    sub_topics = {item[0] for item in subs}
    for topic in ("/map", "/odom_rf2o", "/move_base/GlobalPlanner/plan",
                  "/move_base/global_costmap/costmap", "/clicked_point"):
        check(topic in sub_topics, "subscribe " + topic)
    try:
        rospy.get_master().lookupNode("/autonomous_exploration")
        check(True, "node name /autonomous_exploration")
    except Exception as error:
        check(False, "node name /autonomous_exploration (%s)" % error)
    check(node.poll() is None, "node stayed up")

    goals = []
    cancels = []
    progress = []
    expanded = []
    frontiers = []
    goal_markers = []
    regions = []
    rospy.Subscriber("/move_base_simple/goal", PoseStamped, goals.append, queue_size=10)
    rospy.Subscriber("/move_base/cancel", GoalID, cancels.append, queue_size=10)
    rospy.Subscriber("/exploration/expanded_map", OccupancyGrid, expanded.append, queue_size=2)
    rospy.Subscriber("/exploration/frontiers", MarkerArray, frontiers.append, queue_size=5)
    rospy.Subscriber("/exploration/goal_marker", Marker, goal_markers.append, queue_size=5)
    rospy.Subscriber("/exploration/region", Marker, regions.append, queue_size=5)

    map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=1, latch=True)
    cost_pub = rospy.Publisher("/move_base/global_costmap/costmap", OccupancyGrid,
                               queue_size=1, latch=True)
    odom_pub = rospy.Publisher("/odom_rf2o", Odometry, queue_size=1)
    plan_pub = rospy.Publisher("/move_base/GlobalPlanner/plan", Path, queue_size=1)
    click_pub = rospy.Publisher("/clicked_point", PointStamped, queue_size=5)
    broadcaster = tf2_ros.TransformBroadcaster()

    def grid(width, height, data):
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.info.resolution = 0.05
        msg.info.width = width
        msg.info.height = height
        msg.info.origin.orientation.w = 1.0
        msg.data = list(data)
        return msg

    def click(x, y):
        msg = PointStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.point.x = x
        msg.point.y = y
        click_pub.publish(msg)

    def send_tf():
        msg = TransformStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.child_frame_id = "base_link"
        msg.transform.translation.x = 0.05
        msg.transform.translation.y = 0.5
        msg.transform.rotation.w = 1.0
        broadcaster.sendTransform(msg)

    def pump(seconds):
        end = time.time() + seconds
        while time.time() < end and node.poll() is None and not rospy.is_shutdown():
            send_tf()
            rospy.sleep(0.05)

    wait_pub = time.time() + 5
    while time.time() < wait_pub and map_pub.get_num_connections() < 1:
        pump(0.1)
    check(map_pub.get_num_connections() >= 1, "map subscriber connected")

    map_pub.publish(grid(4, 4, [0]))
    pump(0.4)
    check(node.poll() is None, "bad map length does not kill the node")
    check(not goals, "bad map does not publish a goal")

    for point in ((0.0, 0.0), (1.8, 0.0), (1.8, 0.9), (0.0, 0.9)):
        click(*point)
        pump(0.05)
    data = [-1] * (40 * 20)
    for row in range(20):
        for col in range(21):
            data[row * 40 + col] = 0
    map_pub.publish(grid(40, 20, data))
    cost = grid(40, 20, [0] * (40 * 20))
    cost_pub.publish(cost)
    odom = Odometry()
    odom.header.frame_id = "odom"
    odom.pose.pose.position.x = 5.0
    odom.pose.pose.position.y = 5.0
    odom.pose.pose.orientation.w = 1.0
    odom_pub.publish(odom)
    pump(5.0)
    check(not goals, "unclosed polygon publishes no goal")
    check(expanded and expanded[-1].info.width == 44 and expanded[-1].info.height == 24,
          "expanded map is padded by 2 cells")
    if expanded:
        check(abs(expanded[-1].info.origin.position.x + 0.1) < 1e-6, "expanded origin")

    click(0.01, 0.01)
    pump(2.0)
    check(goals, "closed polygon publishes a PoseStamped goal")
    if goals:
        goal = goals[-1]
        check(goal.header.frame_id == "map", "goal frame is map")
        check(goal.pose.orientation.w == 1.0, "goal orientation.w is 1")
        check(goal.pose.position.z == 0.0, "goal has no navigation action pose")
        check(abs(goal.pose.position.x - 0.5) < 0.06 and abs(goal.pose.position.y - 0.45) < 0.06,
              "goal is the frontier centroid")
        check(abs(goal.pose.position.x - 5.0) > 1.0, "goal is not the stored odom pose")
    check(frontiers and any(marker.action == Marker.ADD for marker in frontiers[-1].markers),
          "frontier MarkerArray published with the goal")
    check(goal_markers and abs(goal_markers[-1].pose.position.z - 0.35) < 1e-6,
          "goal marker published")
    check(regions and regions[-1].type == Marker.LINE_STRIP, "region marker is a line strip")

    late = []
    rospy.Subscriber("/exploration/progress", String, late.append, queue_size=1)
    pump(1.0)
    check(late and late[-1].data.startswith("[ExploreProgress]"),
          "latched progress received by a late subscriber")
    if late:
        check("state=NAVIGATING" in late[-1].data, "progress state is NAVIGATING")

    before_cancel = len(cancels)
    for _ in range(2):
        plan_pub.publish(Path())
        pump(0.15)
    check(len(cancels) == before_cancel, "two empty plans do not cancel")
    # Padding leaves an unknown border, so a fully free map still has a frontier.
    # An all-unknown map has none. The third empty plan only drops the goal;
    # the following tick then waits because nothing remains to select.
    map_pub.publish(grid(40, 20, [-1] * (40 * 20)))
    pump(0.3)
    plan_pub.publish(Path())
    seen_waiting = False
    end = time.time() + 3.0
    while time.time() < end and node.poll() is None:
        send_tf()
        rospy.sleep(0.05)
        if late and "state=WAITING_FRONTIERS" in late[-1].data:
            seen_waiting = True
            break
    check(seen_waiting, "third empty plan leaves WAITING_FRONTIERS")
    check(len(cancels) == before_cancel, "empty plan does not publish cancel")

    os.killpg(node.pid, signal.SIGINT)
    end = time.time() + 5.0
    while time.time() < end and not cancels:
        rospy.sleep(0.05)
    check(cancels, "SIGINT publishes an empty GoalID cancel")
    if cancels:
        check(cancels[-1].id == "" and cancels[-1].stamp.to_sec() == 0.0,
              "cancel GoalID is empty")
    node.wait(timeout=5)
    check(node.returncode == 0, "node exit code")
    if failures:
        print("EXPLORE_NODE_FAIL %d" % len(failures))
        return 1
    print("EXPLORE_NODE_PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
