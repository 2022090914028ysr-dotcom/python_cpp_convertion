#!/usr/bin/env python3
"""Isolated check that runner_manager can supervise the C++ exploration node.

Uses a private ROS master. Does not start move_base, NavOA, Cartographer,
motors, or sensors, and does not change production launch files.
The installed runner still defaults to roslaunch exploration.launch unless
~explore_executable is set, which this test sets explicitly.
"""

import os
import signal
import socket
import subprocess
import sys
import time

PORT = 11335
ITEST = "/userdata/exploration_node_release/itest/runner_link"
RUNNER = "/userdata/runner_manager_supervisor_release/install/lib/runner/runner_manager"
EXPLORE = "/userdata/exploration_node_release/install/lib/marl_mapping/exploration_node"
MASTER = "http://127.0.0.1:%d" % PORT
FORBIDDEN = (
    "move_base",
    "cartographer_node",
    "velocity_subscriber",
    "imu_publisher",
    "exploration_node.py",
    "roslaunch",
)


def port_open(port):
    probe = socket.socket()
    probe.settimeout(0.2)
    try:
        return probe.connect_ex(("127.0.0.1", port)) == 0
    finally:
        probe.close()


def cmdline(pid):
    try:
        raw = open("/proc/%d/cmdline" % pid, "rb").read()
    except OSError:
        return ""
    return raw.replace(b"\0", b" ").decode("utf-8", "replace").strip()


def proc_ids(pid):
    text = open("/proc/%d/stat" % pid).read()
    rest = text.rsplit(")", 1)[1].split()
    return int(rest[1]), int(rest[2]), int(rest[3])


def matching(token):
    found = []
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        pid = int(name)
        if token in cmdline(pid).split():
            found.append(pid)
    return found


def explore_pids():
    found = []
    for name in os.listdir("/proc"):
        if not name.isdigit():
            continue
        pid = int(name)
        parts = cmdline(pid).split()
        if parts and parts[0] == EXPLORE:
            found.append(pid)
    return found


def main():
    if port_open(PORT):
        raise SystemExit("port %d is already in use" % PORT)
    for busy in (11311, 11331, 11332, 11333, 11334):
        if port_open(busy):
            print("note: port %d is open and will be left alone" % busy)
    os.makedirs(ITEST + "/logs", exist_ok=True)
    os.makedirs(ITEST + "/map", exist_ok=True)
    os.environ["ROS_MASTER_URI"] = MASTER
    os.environ["ROS_LOG_DIR"] = ITEST + "/logs"
    env = os.environ.copy()
    env["PATH"] = "/usr/bin:/bin:/opt/ros/noetic/bin:" + env.get("PATH", "")
    env["LD_LIBRARY_PATH"] = "/opt/ros/noetic/lib:" + env.get("LD_LIBRARY_PATH", "")
    for key in ("PYTHONPATH", "PYTHONHOME"):
        env.pop(key, None)
    env["PYTHONPATH"] = "/opt/ros/noetic/lib/python3/dist-packages"
    env["ROS_MASTER_URI"] = MASTER
    env["ROS_LOG_DIR"] = ITEST + "/logs"

    core_log = open(ITEST + "/roscore.log", "w")
    runner_log = open(ITEST + "/runner.log", "w")
    core = subprocess.Popen(
        ["roscore", "-p", str(PORT)],
        env=env, stdout=core_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    canary = subprocess.Popen(
        ["sleep", "180"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid)
    try:
        deadline = time.time() + 20
        while time.time() < deadline and not port_open(PORT):
            if core.poll() is not None:
                raise SystemExit("roscore exited")
            time.sleep(0.1)
        if not port_open(PORT):
            raise SystemExit("roscore did not open")
        runner = subprocess.Popen(
            [RUNNER,
             "_explore_executable:=" + EXPLORE,
             "_explore_args:=_save_data:=false _data_dir:=" + ITEST + "/child_data",
             "_config_dir:=" + ITEST,
             "_map_save_dir:=" + ITEST + "/map",
             "_explore_stop_timeout:=3.0"],
            env=env, stdout=runner_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        try:
            code = exercise(env, runner, canary)
        finally:
            if runner.poll() is None:
                os.killpg(runner.pid, signal.SIGINT)
                try:
                    runner.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(runner.pid, signal.SIGKILL)
                    runner.wait(timeout=5)
        if code != 0:
            sys.stderr.write(open(ITEST + "/runner.log").read()[-4000:])
            return code
        return 0
    finally:
        if canary.poll() is None:
            os.killpg(canary.pid, signal.SIGKILL)
            canary.wait(timeout=5)
        if core.poll() is None:
            os.killpg(core.pid, signal.SIGINT)
            try:
                core.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(core.pid, signal.SIGKILL)
                core.wait(timeout=5)
        core_log.close()
        runner_log.close()


def exercise(env, runner, canary):
    import rospy
    from std_msgs.msg import String

    rospy.init_node("explore_executable_isolate", anonymous=True)
    failures = []

    def check(condition, message):
        print(("OK " if condition else "FAIL ") + message)
        if not condition:
            failures.append(message)

    deadline = time.time() + 15
    while time.time() < deadline and runner.poll() is None:
        try:
            rospy.get_master().lookupNode("/runner_manager")
            break
        except Exception:
            time.sleep(0.1)
    check(runner.poll() is None, "runner_manager stayed up")

    modes = []
    rospy.Subscriber("/runner/mode", String, modes.append, queue_size=10)
    command = rospy.Publisher("/runner/command", String, queue_size=10)
    time.sleep(0.4)

    def send(text):
        command.publish(String(data=text))

    def wait_mode(text, seconds):
        end = time.time() + seconds
        while time.time() < end and runner.poll() is None:
            rospy.sleep(0.05)
            if modes and modes[-1].data == text:
                return True
        return False

    send("mode:auto_mapping")
    end = time.time() + 8
    pids = []
    while time.time() < end and runner.poll() is None:
        rospy.sleep(0.1)
        pids = explore_pids()
        if pids:
            break
    check(len(pids) == 1, "one C++ exploration_node process")
    check(wait_mode("AUTO_MAPPING", 3), "mode is AUTO_MAPPING")
    child = pids[0] if pids else None
    if child is not None:
        ppid, pgrp, sid = proc_ids(child)
        if ppid != runner.pid or cmdline(child).split()[0] != EXPLORE:
            print("debug child", child, "ppid", ppid, "runner", runner.pid, "cmd", cmdline(child))
        check(ppid == runner.pid, "exploration parent is runner_manager")
        check(pgrp == child and sid == child, "exploration is its own process group")
        check(cmdline(child).split()[0] == EXPLORE, "child argv is the C++ binary")
        check("_save_data:=false" in cmdline(child), "child is told not to save maps")
    topics = dict(rospy.get_published_topics())
    check(topics.get("/move_base_simple/goal") == "geometry_msgs/PoseStamped",
          "child publishes PoseStamped goals")
    check("/cmd_vel" not in topics, "child does not publish cmd_vel")
    try:
        rospy.get_master().lookupNode("/autonomous_exploration")
        check(True, "graph name /autonomous_exploration")
    except Exception as error:
        check(False, "graph name /autonomous_exploration (%s)" % error)
    for name in FORBIDDEN:
        check(not matching(name), "did not start " + name)

    first = child
    send("mode:auto_mapping")
    skipped = False
    end = time.time() + 8
    while time.time() < end and runner.poll() is None:
        rospy.sleep(0.1)
        if "exploration recorded: launch_skipped" in open(ITEST + "/runner.log").read():
            skipped = True
            break
    check(explore_pids() == ([first] if first is not None else []),
          "second auto_mapping keeps the same process")
    check(skipped, "second launch is skipped")

    send("mode:sensors")
    stopped = False
    end = time.time() + 8
    while time.time() < end and runner.poll() is None:
        rospy.sleep(0.1)
        if not explore_pids():
            stopped = True
            break
    check(stopped, "mode:sensors stops the exploration process")
    check(wait_mode("SENSORS_ONLY", 3), "mode is SENSORS_ONLY")
    check(canary.poll() is None, "out-of-group canary survived")
    check(not explore_pids(), "no exploration process left")
    for name in FORBIDDEN:
        check(not matching(name), "still did not start " + name)
    home = os.path.expanduser("~/exploration_data")
    check(not os.path.isdir(home), "did not create ~/exploration_data")

    if failures:
        print("EXPLORE_LINK_FAIL %d" % len(failures))
        return 1
    print("EXPLORE_LINK_PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
