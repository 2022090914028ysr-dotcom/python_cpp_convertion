#!/usr/bin/env python3
"""Drive the production exploration loop with a stubbed clock.

SciPy and scikit-learn are stubbed because frontier.py imports them and the
live loop never calls them. The production file is not modified, and this
script does not start ROS, Cartographer, move_base, or a sensor.
"""

import importlib.util
import math
import os
import sys
import types
from collections import deque


def stub_unused_imports():
    optimize = types.ModuleType("scipy.optimize")
    optimize.linear_sum_assignment = lambda *args, **kwargs: None
    scipy = types.ModuleType("scipy")
    scipy.optimize = optimize
    cluster = types.ModuleType("sklearn.cluster")
    cluster.KMeans = type("KMeans", (), {})
    sklearn = types.ModuleType("sklearn")
    sklearn.cluster = cluster
    sys.modules["scipy"] = scipy
    sys.modules["scipy.optimize"] = optimize
    sys.modules["sklearn"] = sklearn
    sys.modules["sklearn.cluster"] = cluster


stub_unused_imports()

ROOT = "/userdata/app/Robit_SlamNav/NavOA_ws/src/marl_mapping"
sys.path.insert(0, os.path.join(ROOT, "src"))
spec = importlib.util.spec_from_file_location(
    "exploration_logic_baseline",
    os.path.join(ROOT, "scripts", "exploration_node.py"))
exploration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(exploration)


class Stamp(object):
    def __init__(self, sec):
        self.sec = float(sec)

    def to_sec(self):
        return self.sec

    def __sub__(self, other):
        return Stamp(self.sec - other.sec)


class Clock(object):
    def __init__(self):
        self.now_sec = 0.0


class Rospy(object):
    def __init__(self, clock):
        self.clock = clock

        def now():
            return Stamp(clock.now_sec)

        self.Time = type("Time", (), {"now": staticmethod(now)})

    def sleep(self, duration):
        self.clock.now_sec += float(duration)

    def __getattr__(self, name):
        if name.startswith("log"):
            return lambda *args, **kwargs: None
        raise AttributeError(name)


CLOCK = Clock()
exploration.rospy = Rospy(CLOCK)

CURRENT = {"rec": None}


def fake_imwrite(_path, _image):
    CURRENT["rec"].saves += 1
    return True


exploration.cv2.imwrite = fake_imwrite


class Rec(object):
    def __init__(self):
        self.goals = []
        self.cancels = 0
        self.progress = []
        self.saves = 0


class Pub(object):
    def __init__(self, kind, rec):
        self.kind = kind
        self.rec = rec

    def publish(self, msg):
        if self.kind == "goal":
            if msg.pose.orientation.w != 1.0:
                raise SystemExit("goal orientation.w is not 1")
            if msg.header.frame_id != "map":
                raise SystemExit("goal frame is not map")
            self.rec.goals.append((msg.pose.position.x, msg.pose.position.y))
        elif self.kind == "cancel":
            self.rec.cancels += 1
        elif self.kind == "progress":
            self.rec.progress.append(msg.data)


def g(value):
    return format(float(value), ".17g")


def blank(width, height, value):
    return [value] * (width * height)


def paint(data, width, x, y, box_w, box_h, value):
    for row in range(y, y + box_h):
        for col in range(x, x + box_w):
            data[row * width + col] = value


def make_node():
    node = exploration.ExplorationNode.__new__(exploration.ExplorationNode)
    node.map_frame = "map"
    node.base_frame = "base_link"
    node.goal_topic = "/move_base_simple/goal"
    node.cancel_topic = "/move_base/cancel"
    node.map_origin = [0.0, 0.0, 0.0]
    node.map_res = 0.05
    node.map_width = 0
    node.map_height = 0
    node._map_padding_cells = 0
    node.inflation_cells = 6
    node._raw_costmap = None
    node._costmap_origin = None
    node._costmap_res = None
    node._costmap_frame = ""
    node._costmap_yaw = 0.0
    node.costmap = None
    node._enable_region_filter = False
    node._region_shape_mode = "convex_hull"
    node._region_close_threshold = 2.0
    node.exploration_region_points = []
    node.exploration_region_mask = None
    node.expanded_map_pub = Pub("ignore", Rec())
    node.obstacle_map = None
    node.explored_map = None
    node.safe_free_map = None
    node.free_mask = None
    node.frontier_map = None
    node.explored_ratio = 0.0
    node.visited_goals = set()
    node._failed_frontiers = set()
    node._frontier_reset_count = 0
    node._max_frontier_resets = 3
    node.vis_enabled = False
    node._use_regional_explore = True
    node._local_radius = 60
    node.exploration_method = "nearest"
    node.min_frontier_size = 5
    node.goal_tolerance = 0.3
    node.goal_timeout = 60.0
    node.post_reach_wait = 2.5
    node.max_steps = 500
    node.plan_watch_enabled = True
    node.plan_empty_count = 0
    node.plan_empty_threshold = 3
    node._enable_loop_closure = True
    node._loop_closure_phase = False
    node._loop_closure_count = 0
    node._loop_closure_max_revisits = 5
    node._loop_closure_min_distance = 80
    node._loop_closure_trigger_delay = 20.0
    node._loop_closure_history = []
    node._loop_closure_visited_now = set()
    node._no_frontier_since = None
    node._stuck_since = None
    node._max_stuck_duration = 120.0
    node._frontier_update_interval = 5.0
    node._last_frontier_update = None
    node._goal_check_radius = 30
    node._last_goal_grid = None
    node._last_goal_world = None
    node.current_goal_world = None
    node.goal_sent_time = None
    node._post_reach_time = None
    node.is_exploring = False
    node.step_count = 0
    node.exploration_state = "INITIALIZING"
    node._exploration_start_time = None
    node._exploration_target_ratio = 0.95
    node._progress_enabled = True
    node._progress_bar_width = 30
    node._progress_eta_window = 120.0
    node._progress_samples = deque()
    node._progress_eta_seconds = None
    node.save_data = True
    node.data_dir = "/tmp/exploration_logic_unused"
    rec = Rec()
    node.goal_pub = Pub("goal", rec)
    node.cancel_pub = Pub("cancel", rec)
    node.progress_pub = Pub("progress", rec)
    node._rec = rec
    node._get_robot_pose_map = lambda: (0.05, 0.5)
    return node


class Session(object):
    def __init__(self, name, out, proved):
        self.node = make_node()
        self.out = out
        self.proved = proved
        self.out.append("SCENARIO " + name)
        CURRENT["rec"] = self.node._rec

    def prove(self, name):
        self.proved.append(name)

    def param(self, name, value):
        node = self.node
        if name == "max_steps":
            node.max_steps = int(value)
        elif name == "enable_loop_closure":
            node._enable_loop_closure = bool(int(value))
        elif name == "save_data":
            node.save_data = bool(int(value))
        elif name == "loop_min_distance":
            node._loop_closure_min_distance = float(value)
        elif name == "max_revisits":
            node._loop_closure_max_revisits = int(value)
        elif name == "plan_watch":
            node.plan_watch_enabled = bool(int(value))
        elif name == "trigger_delay":
            node._loop_closure_trigger_delay = float(value)
        elif name == "max_stuck":
            node._max_stuck_duration = float(value)
        elif name == "progress_enabled":
            node._progress_enabled = bool(int(value))
        else:
            raise SystemExit("unknown param " + name)
        self.out.append("PARAM %s %s" % (name, value))

    def region(self, enabled, mode, threshold, points):
        node = self.node
        node._enable_region_filter = bool(enabled)
        node._region_shape_mode = mode
        node._region_close_threshold = float(threshold)
        node.exploration_region_points = list(points)
        if not enabled:
            node.exploration_region_mask = None
        self.out.append("REGION %d %s %s %d" % (
            1 if enabled else 0, mode, g(threshold), len(points)))
        for point in points:
            self.out.append("%s %s" % (g(point[0]), g(point[1])))

    def map(self, width, height, data, res=0.05, ox=0.0, oy=0.0,
            pad=0, inflation=6):
        node = self.node
        node._map_padding_cells = pad
        node.inflation_cells = inflation
        message = types.SimpleNamespace()
        message.header = None
        message.data = list(data)
        message.info = types.SimpleNamespace()
        message.info.width = width
        message.info.height = height
        message.info.resolution = res
        message.info.origin = types.SimpleNamespace()
        message.info.origin.position = types.SimpleNamespace(x=ox, y=oy, z=0.0)
        node.map_callback(message)
        if node._enable_region_filter:
            node._build_exploration_mask()
        self.out.append("MAP %d %d %s %s %s %d %d" % (
            width, height, g(res), g(ox), g(oy), pad, inflation))
        self.out.append("DATA " + " ".join(str(int(value)) for value in data))

    def pose(self, has, x=0.0, y=0.0):
        if has:
            self.node._get_robot_pose_map = lambda px=x, py=y: (px, py)
        else:
            self.node._get_robot_pose_map = lambda: None
        self.out.append("POSE %d %s %s" % (1 if has else 0, g(x), g(y)))

    def pose_off(self, dx, dy):
        goal = self.node.current_goal_world
        if goal is None:
            raise SystemExit("POSE_OFF without a goal")
        self.pose(True, goal[0] + dx, goal[1] + dy)
        self.out[-1] = "POSE_OFF %s %s" % (g(dx), g(dy))

    def set_reset(self, count):
        self.node._frontier_reset_count = int(count)
        self.out.append("SET_RESET %d" % int(count))

    def _clear(self):
        rec = self.node._rec
        rec.goals = []
        rec.cancels = 0
        rec.progress = []
        rec.saves = 0

    def _snap(self):
        node = self.node
        rec = node._rec
        if len(rec.goals) > 1:
            raise SystemExit("more than one goal in one command")
        has = 1 if node.current_goal_world is not None else 0
        if has:
            wx, wy = node.current_goal_world
        else:
            wx, wy = 0.0, 0.0
        if node._last_goal_grid is None:
            cx, cy = -1, -1
        else:
            cx, cy = node._last_goal_grid
        if rec.goals:
            sent_x, sent_y = rec.goals[0]
            if abs(sent_x - wx) > 1e-9 or abs(sent_y - wy) > 1e-9:
                raise SystemExit("published goal does not match current goal")
        self.out.append(
            "SNAP %d %d %s %s %d %d %d %s %s %d %d %d %d %d %d" % (
                1 if node.is_exploring else 0,
                node.step_count,
                node.exploration_state,
                node._derive_exploration_state(),
                has, cx, cy, g(wx), g(wy),
                len(rec.goals), rec.cancels, rec.saves,
                1 if node._loop_closure_phase else 0,
                node._loop_closure_count,
                node._frontier_reset_count))
        self.out.append("TEXTS %d" % len(rec.progress))
        for line in rec.progress:
            self.out.append(line)
        self._points("FAILED", node._failed_frontiers)
        self._points("VISITED", node.visited_goals)
        self.out.append("HISTORY %d" % len(node._loop_closure_history))
        for item in node._loop_closure_history:
            self.out.append("%d %d %s %s" % (item[2], item[3], g(item[0]), g(item[1])))
        self._points("LOOPNOW", node._loop_closure_visited_now)

    def _points(self, label, points):
        ordered = sorted((int(point[0]), int(point[1])) for point in points)
        self.out.append("%s %d" % (label, len(ordered)))
        for point in ordered:
            self.out.append("%d %d" % point)

    def start(self, now):
        self._clear()
        CLOCK.now_sec = float(now)
        self.node.start_exploration()
        self.out.append("START %s" % g(now))
        self._snap()

    def tick(self, now):
        self._clear()
        CLOCK.now_sec = float(now)
        self.node.exploration_loop(None)
        self.out.append("TICK %s" % g(now))
        self._snap()

    def plan(self, count):
        self._clear()
        message = types.SimpleNamespace(poses=[None] * int(count))
        self.node.plan_callback(message)
        self.out.append("PLAN %d" % int(count))
        self._snap()

    def progress(self, now):
        self._clear()
        CLOCK.now_sec = float(now)
        self.node._progress_timer_callback(None)
        self.out.append("PROGRESS %s" % g(now))
        self._snap()

    def shutdown(self):
        self._clear()
        self.node._on_shutdown()
        self.out.append("SHUTDOWN")
        self._snap()


def wide_map():
    data = blank(40, 20, -1)
    paint(data, 40, 0, 0, 21, 20, 0)
    return data


def blocked_wide():
    data = blank(40, 20, -1)
    paint(data, 40, 0, 0, 21, 20, 100)
    return data


def two_blobs():
    data = blank(40, 20, -1)
    paint(data, 40, 1, 1, 6, 6, 0)
    paint(data, 40, 28, 10, 8, 8, 0)
    return data


def seal_frontiers(data, width, height):
    """Turn unknown cells that touch free space into obstacles.

    The free cells stay free, so a recorded goal is not an obstacle, but they
    no longer touch unknown space and detect_frontiers returns nothing.
    """
    sealed = list(data)

    def at(x, y):
        return sealed[y * width + x]

    marked = []
    for y in range(height):
        for x in range(width):
            if at(x, y) != -1:
                continue
            touches_free = False
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx = x + dx
                    ny = y + dy
                    if 0 <= nx < width and 0 <= ny < height and at(nx, ny) == 0:
                        touches_free = True
            if touches_free:
                marked.append(y * width + x)
    for index in marked:
        sealed[index] = 100
    return sealed


def require(condition, message):
    if not condition:
        raise SystemExit(message)


def build(out, proved):
    idle = Session("idle_before_start", out, proved)
    idle.tick(1)
    require(not idle.node.is_exploring and idle.node.step_count == 0, "idle tick")
    idle.prove("tick_before_start_is_noop")

    equal = Session("coverage_equal", out, proved)
    row = [0] * 19 + [-1]
    equal.map(20, 1, row)
    equal.pose(True, 0.05, 0.0)
    equal.start(0)
    require(abs(equal.node.explored_ratio - 0.95) < 1e-12, equal.node.explored_ratio)
    equal.tick(3)
    require(equal.node.exploration_state == "COMPLETED", equal.node.exploration_state)
    require(equal.node._rec.cancels == 1 and equal.node._rec.saves == 1, "coverage end")
    require(equal.node.current_goal_world is None, "coverage published a goal")
    equal.prove("coverage_ge_target_stops_completed")

    below = Session("coverage_below", out, proved)
    below.map(20, 1, [0] * 18 + [-1, -1])
    below.pose(True, 0.05, 0.0)
    below.start(0)
    require(below.node.explored_ratio < 0.95, below.node.explored_ratio)
    below.tick(3)
    require(below.node.is_exploring, "below-target stopped")
    below.prove("coverage_below_target_continues")

    steps = Session("max_steps", out, proved)
    steps.param("max_steps", 1)
    steps.map(40, 20, wide_map())
    steps.pose(True, 0.05, 0.5)
    steps.start(0)
    steps.tick(3)
    require(steps.node.step_count == 1 and steps.node.current_goal_world, "no first goal")
    steps.tick(4)
    require(steps.node.exploration_state == "STOPPED" and not steps.node.is_exploring,
            "max steps did not stop")
    require(steps.node._rec.cancels == 1, "max steps did not cancel")
    steps.prove("step_count_ge_max_stops_next_tick")

    zero = Session("max_steps_zero", out, proved)
    zero.param("max_steps", 0)
    zero.map(40, 20, wide_map())
    zero.pose(True, 0.05, 0.5)
    zero.start(0)
    zero.tick(3)
    require(zero.node.exploration_state == "STOPPED", "zero steps")
    require(zero.node.current_goal_world is None and zero.node._rec.goals == [],
            "zero steps sent a goal")
    zero.prove("step_equality_stops_before_selection")

    reach = Session("reach_and_post_wait", out, proved)
    reach.map(40, 20, wide_map())
    reach.pose(True, 0.05, 0.5)
    reach.start(0)
    reach.tick(3)
    require(reach.node.current_goal_world, "reach setup sent nothing")
    reach.tick(4)
    require(reach.node.current_goal_world, "second tick cleared the goal")
    reach.set_reset(4)
    reach.pose_off(0.3, 0.0)
    goal = reach.node.current_goal_world
    pose = reach.node._get_robot_pose_map()
    distance = math.hypot(pose[0] - goal[0], pose[1] - goal[1])
    reach.tick(5)
    require(reach.node.current_goal_world is not None, "d=%r cleared goal" % distance)
    require(reach.node._frontier_reset_count == 4, "reset changed before reach")
    reach.prove("distance_not_below_tolerance_keeps_goal")
    reach.pose_off(0.25, 0.0)
    reach.tick(6)
    require(reach.node.current_goal_world is None, "inside tolerance did not arrive")
    require(reach.node._frontier_reset_count == 0, "reach did not reset count")
    require(len(reach.node._loop_closure_history) == 1, "reach did not record history")
    require(reach.node._derive_exploration_state() == "UPDATING_MAP",
            reach.node._derive_exploration_state())
    reach.prove("distance_below_tolerance_waits_for_map")
    reach.tick(8.25)
    require(reach.node._post_reach_time is not None, "post-reach ended early")
    require(reach.node._rec.goals == [], "post-reach published a goal")
    reach.prove("post_reach_elapsed_below_wait")
    reach.tick(8.5)
    require(reach.node._post_reach_time is None, "post-reach equality still waiting")
    reach.prove("post_reach_elapsed_not_below_wait")

    timeout = Session("goal_timeout", out, proved)
    timeout.map(40, 20, wide_map())
    timeout.pose(True, 0.05, 0.5)
    timeout.start(0)
    timeout.tick(10)
    sent = timeout.node.goal_sent_time.to_sec()
    timeout.tick(sent + 60.0)
    require(timeout.node.current_goal_world is not None, "timeout equality cleared goal")
    require(timeout.node._rec.cancels == 0, "timeout equality cancelled")
    timeout.prove("elapsed_not_above_timeout_keeps_goal")
    timeout.tick(sent + 61.0)
    require(timeout.node.current_goal_world is None, "timeout did not clear")
    require(len(timeout.node._failed_frontiers) == 1, "timeout did not record failure")
    require(len(timeout.node.visited_goals) == 1, "timeout did not record visited")
    require(timeout.node._rec.goals == [] and timeout.node._rec.cancels == 0,
            "timeout tick published or cancelled")
    timeout.prove("elapsed_above_timeout_marks_failed_without_new_goal")

    interval = Session("frontier_interval", out, proved)
    interval.map(40, 20, wide_map())
    interval.pose(True, 0.05, 0.5)
    interval.start(0)
    interval.tick(10)
    interval.tick(11)
    require(interval.node.current_goal_world is not None, "alive check cleared goal")
    interval.map(40, 20, blocked_wide())
    interval.tick(15)
    require(interval.node.current_goal_world is not None, "interval under 5 cleared goal")
    interval.prove("frontier_recheck_before_interval")
    # Keep the visited mark visible: a reset count already past the maximum
    # makes the following empty selection return without clearing the sets.
    interval.set_reset(3)
    interval.tick(16)
    require(interval.node.current_goal_world is None, "vanished frontier kept goal")
    require(len(interval.node._failed_frontiers) == 0, "vanish marked failed")
    require(len(interval.node.visited_goals) == 1, "vanish did not mark visited")
    require(interval.node.is_exploring, "vanish stopped exploration")
    interval.prove("frontier_missing_inside_radius_aborts_to_reselect")

    plans = Session("empty_plans", out, proved)
    plans.map(40, 20, two_blobs())
    plans.pose(True, 0.2, 0.9)
    plans.start(0)
    plans.tick(3)
    first = plans.node._last_goal_grid
    require(first is not None, "plan setup")
    plans.plan(0)
    plans.plan(0)
    require(plans.node.current_goal_world is not None, "two empty plans cleared goal")
    plans.plan(2)
    plans.plan(0)
    plans.plan(0)
    require(plans.node.current_goal_world is not None, "reset empty count failed")
    plans.plan(0)
    require(plans.node.current_goal_world is None, "third empty plan kept goal")
    require(plans.node._rec.cancels == 0, "empty plan cancelled")
    require(first in plans.node._failed_frontiers, "empty plan did not fail the cell")
    require(first not in plans.node.visited_goals, "empty plan marked visited")
    plans.prove("third_empty_plan_fails_without_cancel")
    plans.tick(4)
    require(plans.node.current_goal_world is not None, "no replacement goal")
    require(plans.node._last_goal_grid != first, "replacement repeated the failed cell")
    plans.plan(0)
    require(plans.node.current_goal_world is not None, "send did not reset empty count")
    plans.prove("new_goal_resets_empty_plan_count")

    blind = Session("plan_watch_disabled", out, proved)
    blind.param("plan_watch", 0)
    blind.map(40, 20, wide_map())
    blind.pose(True, 0.05, 0.5)
    blind.start(0)
    blind.tick(3)
    blind.plan(0)
    blind.plan(0)
    blind.plan(0)
    require(blind.node.current_goal_world is not None, "disabled watch cleared goal")
    blind.prove("plan_watch_disabled_ignores_empty_path")

    missing = Session("missing_pose_skips_timeout", out, proved)
    missing.map(40, 20, wide_map())
    missing.pose(True, 0.05, 0.5)
    missing.start(0)
    missing.tick(10)
    missing.pose(False, 0, 0)
    missing.tick(80)
    require(missing.node.current_goal_world is not None, "missing pose timed out")
    missing.prove("missing_pose_does_not_advance_goal_timeout")
    missing.pose(True, 0.05, 0.5)
    missing.tick(81)
    require(missing.node.current_goal_world is None, "restored pose did not time out")
    missing.prove("timeout_applies_on_the_tick_pose_returns")

    region = Session("polygon_waits_until_closed", out, proved)
    opened = blank(20, 16, -1)
    paint(opened, 20, 1, 1, 4, 4, 0)
    paint(opened, 20, 12, 10, 4, 4, 0)
    region.region(1, "polygon", 0.2, [(0.0, 0.0), (0.4, 0.0), (0.4, 0.4), (0.9, 0.9)])
    region.map(20, 16, opened)
    require(region.node.exploration_region_mask is None, "open polygon built a mask")
    region.pose(True, 0.1, 0.1)
    region.start(0)
    region.tick(3)
    require(region.node.current_goal_world is None, "open polygon published")
    require(region.node._derive_exploration_state() == "WAITING_REGION",
            region.node._derive_exploration_state())
    region.prove("unclosed_polygon_publishes_nothing")
    region.region(1, "polygon", 1.5, [(0.0, 0.0), (0.4, 0.0), (0.4, 0.4), (0.02, 0.02)])
    region.map(20, 16, opened)
    require(region.node.exploration_region_mask is not None, "closed polygon has no mask")
    region.tick(4)
    require(region.node.current_goal_world is not None, "closed polygon did not publish")
    region.prove("closed_polygon_publishes_goal")

    hull = Session("convex_hull_does_not_wait", out, proved)
    hull_data = blank(20, 16, -1)
    paint(hull_data, 20, 1, 1, 4, 4, 0)
    paint(hull_data, 20, 12, 10, 4, 4, 0)
    hull.region(1, "convex_hull", 2.0,
                [(0.0, 0.05), (0.35, 0.0), (0.30, 0.35), (0.05, 0.40)])
    hull.map(20, 16, hull_data)
    hull.pose(True, 0.1, 0.1)
    hull.start(0)
    hull.tick(3)
    require(hull.node._derive_exploration_state() != "WAITING_REGION", "hull waited")
    require(hull.node.current_goal_world is not None, "hull did not publish")
    hull.prove("convex_hull_does_not_wait_for_closure")

    give_up = Session("no_history_gives_up", out, proved)
    give_up.map(12, 10, blank(12, 10, -1))
    give_up.pose(True, 0.1, 0.1)
    give_up.start(0)
    give_up.tick(3)
    require(give_up.node.is_exploring and give_up.node._no_frontier_since is not None,
            "no-frontier timer")
    give_up.tick(22)
    require(give_up.node.is_exploring, "idle under 20 stopped")
    give_up.prove("no_frontier_idle_below_delay")
    give_up.tick(23)
    require(give_up.node.exploration_state == "STOPPED", "empty history did not stop")
    give_up.prove("no_frontier_and_empty_history_stops")

    loop = Session("loop_closure_lifecycle", out, proved)
    loop.param("loop_min_distance", 5)
    loop.param("max_revisits", 5)
    loop.map(40, 20, two_blobs())
    loop.pose(True, 0.2, 0.9)
    loop.start(0)
    loop.tick(3)
    loop.tick(4)
    loop.pose_off(0.0, 0.0)
    loop.tick(5)
    require(len(loop.node._loop_closure_history) == 1, "first history")
    loop.map(40, 20, seal_frontiers(two_blobs(), 40, 20))
    loop.pose(True, 1.5, 0.1)
    loop.tick(7.5)
    require(loop.node._no_frontier_since is not None, "no-frontier not armed")
    require(not loop.node._loop_closure_phase, "phase started early")
    loop.tick(27)
    require(not loop.node._loop_closure_phase, "phase started before the delay")
    loop.prove("loop_closure_waits_for_delay")
    loop.tick(27.5)
    require(loop.node._loop_closure_phase and loop.node.current_goal_world,
            "loop goal phase=%s goal=%s state=%s hist=%d since=%s exploring=%s" % (
                loop.node._loop_closure_phase, loop.node.current_goal_world,
                loop.node.exploration_state, len(loop.node._loop_closure_history),
                loop.node._no_frontier_since, loop.node.is_exploring))
    require(loop.node._loop_closure_count == 1, loop.node._loop_closure_count)
    loop.prove("loop_closure_sends_on_delay_equality")
    loop.tick(33)
    require(loop.node.current_goal_world is not None, "loop goal aborted by frontier check")
    require(loop.node._derive_exploration_state() == "LOOP_CLOSURE",
            loop.node._derive_exploration_state())
    loop.prove("loop_goal_skips_frontier_vanish_check")
    sent = loop.node.goal_sent_time.to_sec()
    loop.tick(sent + 60.0)
    require(loop.node.current_goal_world is not None, "loop timeout equality")
    loop.tick(sent + 61.0)
    require(loop.node.current_goal_world is None and loop.node._loop_closure_phase,
            "timeout left the loop phase")
    loop.map(40, 20, two_blobs())
    loop.tick(sent + 62.0)
    require(not loop.node._loop_closure_phase, "new frontier did not leave the phase")
    require(loop.node.current_goal_world is not None, "new frontier was not sent")
    require(loop.node._loop_closure_count == 1, "normal goal incremented loop count")
    loop.prove("new_frontier_exits_loop_phase")

    cap = Session("loop_revisit_cap", out, proved)
    cap.param("loop_min_distance", 5)
    cap.param("max_revisits", 1)
    cap.map(40, 20, two_blobs())
    cap.pose(True, 0.2, 0.9)
    cap.start(0)
    cap.tick(3)
    cap.pose_off(0.0, 0.0)
    cap.tick(4)
    require(len(cap.node._loop_closure_history) == 1, "cap history")
    cap.map(40, 20, seal_frontiers(two_blobs(), 40, 20))
    cap.pose(True, 1.5, 0.1)
    cap.tick(6.5)
    require(cap.node._no_frontier_since is not None, "cap no-frontier")
    cap.tick(26)
    require(not cap.node._loop_closure_phase, "cap phase started early")
    cap.tick(26.5)
    require(cap.node._loop_closure_count == 1 and cap.node.current_goal_world,
            "cap did not send the one revisit")
    sent = cap.node.goal_sent_time.to_sec()
    cap.tick(sent + 61.0)
    require(cap.node._loop_closure_phase and cap.node.current_goal_world is None,
            "cap timeout")
    cap.tick(sent + 62.0)
    require(cap.node.exploration_state == "STOPPED", "revisit cap did not stop")
    require(cap.node._rec.goals == [], "cap sent another revisit")
    cap.prove("revisit_count_not_below_max_stops")

    stuck = Session("stuck_without_loop_closure", out, proved)
    stuck.param("enable_loop_closure", 0)
    stuck.map(12, 10, blank(12, 10, -1))
    stuck.pose(True, 0.1, 0.1)
    stuck.start(0)
    stuck.tick(3)
    require(stuck.node._stuck_since is not None and stuck.node.is_exploring, "stuck arm")
    stuck.tick(123)
    require(stuck.node.is_exploring, "stuck equality stopped")
    stuck.prove("stuck_elapsed_not_above_limit")
    stuck.tick(124)
    require(stuck.node.exploration_state == "STOPPED", "stuck limit did not stop")
    stuck.prove("stuck_elapsed_above_limit_stops")

    shut = Session("shutdown_cancels_active_goal", out, proved)
    shut.map(40, 20, wide_map())
    shut.pose(True, 0.05, 0.5)
    shut.start(0)
    shut.tick(3)
    shut.shutdown()
    require(shut.node.is_exploring, "shutdown cleared exploring")
    require(shut.node.current_goal_world is None, "shutdown kept the goal")
    require(shut.node.exploration_state == "SELECTING_GOAL", shut.node.exploration_state)
    require(shut.node._rec.cancels == 1 and shut.node._rec.progress == [],
            "shutdown side effects")
    shut.prove("shutdown_cancels_without_stop_state")

    after = Session("shutdown_after_stop", out, proved)
    after.map(20, 1, [0] * 19 + [-1])
    after.pose(True, 0.05, 0.0)
    after.start(0)
    after.tick(3)
    require(after.node.exploration_state == "COMPLETED", "precondition")
    after.shutdown()
    require(after.node._rec.cancels == 0, "second shutdown cancelled")
    after.prove("shutdown_after_stop_does_not_cancel")

    text = Session("progress_messages", out, proved)
    text.map(40, 20, wide_map())
    text.pose(True, 0.05, 0.5)
    text.start(0)
    require(len(text.node._rec.progress) == 2, "start progress count")
    require("state=STARTING" in text.node._rec.progress[0], text.node._rec.progress[0])
    require("state=SELECTING_GOAL" in text.node._rec.progress[1], text.node._rec.progress[1])
    require("elapsed=--:--:--" in text.node._rec.progress[0], text.node._rec.progress[0])
    require("elapsed=00:00:00" in text.node._rec.progress[1], text.node._rec.progress[1])
    text.tick(3)
    text.progress(8)
    require(text.node.exploration_state == "NAVIGATING", text.node.exploration_state)
    require("state=NAVIGATING" in text.node._rec.progress[0], text.node._rec.progress[0])
    text.prove("progress_timer_stores_derived_state")
    text.tick(4)
    text.progress(4)
    require(text.node._rec.progress, "backwards progress clock published nothing")
    text.prove("progress_text_matches_python_formatter")

    quiet = Session("save_disabled", out, proved)
    quiet.param("save_data", 0)
    quiet.map(20, 1, [0] * 19 + [-1])
    quiet.pose(True, 0.05, 0.0)
    quiet.start(0)
    quiet.tick(3)
    require(quiet.node.exploration_state == "COMPLETED", "save scenario")
    require(quiet.node._rec.saves == 0 and quiet.node._rec.cancels == 1, "save flag")
    quiet.prove("save_disabled_skips_end_image")

    done = Session("progress_suppressed_after_stop", out, proved)
    done.map(20, 1, [0] * 19 + [-1])
    done.pose(True, 0.05, 0.0)
    done.start(0)
    done.tick(3)
    done.progress(10)
    require(done.node._rec.progress == [], "progress after stop")
    done.prove("progress_timer_silent_after_terminal_state")


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: python_exploration_logic_baseline.py TRACE")
    out = []
    proved = []
    build(out, proved)
    with open(sys.argv[1], "w") as handle:
        handle.write("\n".join(out) + "\n")
    print("BASELINE_SCENARIOS %d" % sum(1 for line in out if line.startswith("SCENARIO ")))
    print("PROVED " + ",".join(proved))


if __name__ == "__main__":
    main()
