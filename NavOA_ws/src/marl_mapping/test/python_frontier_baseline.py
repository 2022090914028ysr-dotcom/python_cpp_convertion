#!/usr/bin/env python3
"""Build a numeric baseline from the production exploration code.

SciPy and scikit-learn are imported by frontier.py and never used by
detect_frontiers. They are stubbed here so the real function can load.
The production sources are not modified.
"""

import importlib.util
import os
import sys
import types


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
    "exploration_node_baseline", os.path.join(ROOT, "scripts", "exploration_node.py"))
exploration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(exploration)

import numpy as np


class _Silent:
    def __getattr__(self, _name):
        return lambda *args, **kwargs: None


exploration.rospy = _Silent()
REAL_DETECT = exploration.detect_frontiers


class _Publisher:
    def publish(self, *_args, **_kwargs):
        return None


def fmt(value):
    return format(float(value), ".17g")


def blank(width, height, value):
    return [value] * (width * height)


def paint(data, width, x, y, box_w, box_h, value):
    for row in range(y, y + box_h):
        for col in range(x, x + box_w):
            data[row * width + col] = value


def set_cell(data, width, x, y, value):
    data[y * width + x] = value


class Case:
    def __init__(self, name, width, height, data):
        self.name = name
        self.width = width
        self.height = height
        self.data = data
        self.res = 0.05
        self.origin = (0.0, 0.0, 0.0)
        self.pad = 0
        self.inflation = 6
        self.frame = "map"
        self.has_robot = True
        self.robot = (0.5, 0.5)
        self.method = "nearest"
        self.min_size = 5
        self.local_radius = 60
        self.regional = True
        self.reset = 0
        self.max_reset = 3
        self.snap_radius = 40
        self.has_last = False
        self.last = (0, 0, 0.0, 0.0)
        self.visited = []
        self.failed = []
        self.cost = None
        self.region = None
        self.snaps = []
        self.nomask = False
        self.kind = "map"


def make_node(case):
    node = exploration.ExplorationNode.__new__(exploration.ExplorationNode)
    node.map_origin = [0.0, 0.0, 0.0]
    node.map_res = case.res
    node.map_width = 0
    node.map_height = 0
    node._map_padding_cells = case.pad
    node.inflation_cells = case.inflation
    node._raw_costmap = None
    node._costmap_origin = None
    node._costmap_res = None
    node._costmap_frame = ""
    node._costmap_yaw = 0.0
    node.costmap = None
    node.map_frame = case.frame
    node._enable_region_filter = False
    node._region_shape_mode = "convex_hull"
    node._region_close_threshold = 2.0
    node.exploration_region_points = []
    node.exploration_region_mask = None
    node.expanded_map_pub = _Publisher()
    node.obstacle_map = None
    node.explored_map = None
    node.safe_free_map = None
    node.free_mask = None
    node.explored_ratio = 0.0
    node.visited_goals = set(case.visited)
    node._failed_frontiers = set(case.failed)
    node._frontier_reset_count = case.reset
    node._max_frontier_resets = case.max_reset
    node.vis_enabled = False
    node._use_regional_explore = case.regional
    node._local_radius = case.local_radius
    node.exploration_method = case.method
    node.min_frontier_size = case.min_size
    node._loop_closure_visited_now = set()
    node._loop_closure_history = []
    node._last_goal_world = None
    node._last_goal_grid = None
    if case.has_last:
        node._last_goal_grid = (case.last[0], case.last[1])
        node._last_goal_world = (case.last[2], case.last[3])
    if case.cost is not None:
        cost = case.cost
        node._raw_costmap = np.array(cost["data"], dtype=np.int8).reshape(
            (cost["height"], cost["width"]))
        node._costmap_origin = (cost["ox"], cost["oy"])
        node._costmap_res = cost["res"]
        node._costmap_frame = cost["frame"]
        node._costmap_yaw = cost["yaw"]
    if case.region is not None:
        node._enable_region_filter = True
        node._region_shape_mode = case.region["mode"]
        node._region_close_threshold = case.region["threshold"]
        node.exploration_region_points = list(case.region["points"])
    if case.has_robot:
        node._get_robot_pose_map = lambda robot=case.robot: (robot[0], robot[1])
    else:
        node._get_robot_pose_map = lambda: None
    return node


def fake_map(case):
    message = types.SimpleNamespace()
    message.header = None
    message.data = list(case.data)
    message.info = types.SimpleNamespace()
    message.info.width = case.width
    message.info.height = case.height
    message.info.resolution = case.res
    message.info.origin = types.SimpleNamespace()
    message.info.origin.position = types.SimpleNamespace(
        x=case.origin[0], y=case.origin[1], z=case.origin[2])
    return message


def emit_points(lines, label, points):
    ordered = sorted((int(point[0]), int(point[1])) for point in points)
    lines.append("%s %d" % (label, len(ordered)))
    for point in ordered:
        lines.append("%d %d" % point)


def emit_frontiers(lines, label, frontiers):
    lines.append("%s %d" % (label, len(frontiers)))
    for cx, cy, area, white in frontiers:
        lines.append("%d %d %d %d" % (int(cx), int(cy), int(area), int(white)))


def emit_input(lines, case):
    lines.append("INPUT")
    lines.append("%d %d %s %s %s %d %d %s" % (
        case.width, case.height, fmt(case.res), fmt(case.origin[0]),
        fmt(case.origin[1]), case.pad, case.inflation, case.frame))
    lines.append("DATA %d" % len(case.data))
    lines.append(" ".join(str(int(value)) for value in case.data))
    lines.append("ROBOT %d %s %s" % (
        1 if case.has_robot else 0, fmt(case.robot[0]), fmt(case.robot[1])))
    lines.append("SELECT %s %d %d %d %d %d %d" % (
        case.method, case.min_size, case.local_radius, 1 if case.regional else 0,
        case.reset, case.max_reset, case.snap_radius))
    if case.has_last:
        lines.append("LAST 1 %d %d %s %s" % (
            case.last[0], case.last[1], fmt(case.last[2]), fmt(case.last[3])))
    else:
        lines.append("LAST 0 0 0 0 0")
    emit_points(lines, "VISITED", case.visited)
    emit_points(lines, "FAILED", case.failed)
    if case.cost is None:
        lines.append("COST 0")
    else:
        cost = case.cost
        lines.append("COST 1 %d %d %s %s %s %s %s" % (
            cost["width"], cost["height"], fmt(cost["res"]), fmt(cost["ox"]),
            fmt(cost["oy"]), fmt(cost["yaw"]), cost["frame"]))
        lines.append(" ".join(str(int(value)) for value in cost["data"]))
    if case.region is None:
        lines.append("REGION 0 convex_hull 2 0")
    else:
        region = case.region
        lines.append("REGION 1 %s %s %d" % (
            region["mode"], fmt(region["threshold"]), len(region["points"])))
        for point in region["points"]:
            lines.append("%s %s" % (fmt(point[0]), fmt(point[1])))
    if case.snaps:
        lines.append("SNAPS %d" % len(case.snaps))
        for snap in case.snaps:
            lines.append("%d %d" % snap)
    else:
        lines.append("SNAPS 0")
    lines.append("NOMASK %d" % (1 if case.nomask else 0))


def emit_case(lines, case):
    lines.append("CASE %s map" % case.name)
    emit_input(lines, case)
    node = make_node(case)
    calls = []
    sorts = []

    def wrapped_detect(*args, **kwargs):
        found = REAL_DETECT(*args, **kwargs)
        calls.append(found)
        return found

    def wrapped_sort(robot_pos, frontiers, bound=node._sort_frontiers_by_method):
        ordered = bound(robot_pos, frontiers)
        sorts.append(ordered)
        return ordered

    exploration.detect_frontiers = wrapped_detect
    node._sort_frontiers_by_method = wrapped_sort
    try:
        node.map_callback(fake_map(case))
        goal = node._select_goal()
    except Exception as exc:
        lines.append("EXPECT error %s" % type(exc).__name__)
        lines.append("END")
        exploration.detect_frontiers = REAL_DETECT
        return
    exploration.detect_frontiers = REAL_DETECT
    lines.append("EXPECT ok")
    lines.append("RATIO %s" % fmt(node.explored_ratio))
    lines.append("GEOM %d %d %s %s %s" % (
        node.map_width, node.map_height, fmt(node.map_origin[0]),
        fmt(node.map_origin[1]), fmt(node.map_origin[2])))
    lines.append("COST_USED %d" % (0 if node.costmap is None else 1))
    if node.exploration_region_mask is None:
        lines.append("MASK 0 0")
    else:
        lines.append("MASK 1 %d" % int(np.sum(node.exploration_region_mask)))
    emit_frontiers(lines, "DETECTED", calls[0] if calls else [])
    emit_frontiers(lines, "ORDERED", sorts[-1] if sorts else [])
    if goal is None:
        lines.append("GOAL 0 0 0 0 0")
    else:
        wx = node.map_origin[0] + int(goal[0]) * node.map_res
        wy = node.map_origin[1] + int(goal[1]) * node.map_res
        lines.append("GOAL 1 %d %d %s %s" % (int(goal[0]), int(goal[1]), fmt(wx), fmt(wy)))
    lines.append("OUT_RESET %d" % int(node._frontier_reset_count))
    emit_points(lines, "OUT_VISITED", node.visited_goals)
    emit_points(lines, "OUT_FAILED", node._failed_frontiers)
    lines.append("SNAP_OUT %d" % len(case.snaps))
    for cx, cy in case.snaps:
        sx, sy = node._snap_to_free_cell(cx, cy, case.snap_radius)
        lines.append("%d %d" % (int(sx), int(sy)))
    if case.nomask:
        found = REAL_DETECT(node.obstacle_map, node.explored_map, case.min_size, None)
        emit_frontiers(lines, "NOMASK_OUT", found)
    else:
        lines.append("NOMASK_OUT 0")
    lines.append("END")


def emit_reproject(lines):
    lines.append("CASE reproject_cached reproject")
    lines.append("OLD 0 0 0.05")
    lines.append("NEW -0.5 -0.25 0.05 40 40")
    lines.append("VISITED 2")
    lines.append("10 0")
    lines.append("1 2")
    lines.append("FAILED 1")
    lines.append("4 4")
    lines.append("LOOP 0")
    lines.append("HIST 1")
    lines.append("0.5 0.25 10 5")
    lines.append("LAST_WORLD 1 0.5 0.25")
    lines.append("LAST_GRID 0 0 0")
    node = exploration.ExplorationNode.__new__(exploration.ExplorationNode)
    node.visited_goals = {(10, 0), (1, 2)}
    node._failed_frontiers = {(4, 4)}
    node._loop_closure_visited_now = set()
    node._loop_closure_history = [(0.5, 0.25, 10, 5, 0)]
    node._last_goal_world = (0.5, 0.25)
    node._last_goal_grid = None
    node._reproject_grid_state((0.0, 0.0), 0.05, (-0.5, -0.25), 0.05, 40, 40)
    lines.append("EXPECT ok")
    emit_points(lines, "OUT_VISITED", node.visited_goals)
    emit_points(lines, "OUT_FAILED", node._failed_frontiers)
    emit_points(lines, "OUT_LOOP", node._loop_closure_visited_now)
    lines.append("OUT_HIST %d" % len(node._loop_closure_history))
    for item in node._loop_closure_history:
        lines.append("%s %s %d %d" % (fmt(item[0]), fmt(item[1]), int(item[2]), int(item[3])))
    if node._last_goal_grid is None:
        lines.append("OUT_LAST 0 0 0")
    else:
        lines.append("OUT_LAST 1 %d %d" % node._last_goal_grid)
    lines.append("END")


def build_cases():
    cases = []
    unknown = Case("all_unknown", 12, 10, blank(12, 10, -1))
    unknown.robot = (0.1, 0.1)
    cases.append(unknown)

    free = Case("all_free", 12, 10, blank(12, 10, 0))
    free.robot = (0.1, 0.1)
    cases.append(free)

    single = Case("single_frontier", 16, 12, blank(16, 12, -1))
    paint(single.data, 16, 0, 0, 6, 12, 0)
    single.robot = (0.1, 0.3)
    cases.append(single)

    multi = Case("two_frontiers", 24, 16, blank(24, 16, -1))
    paint(multi.data, 24, 1, 1, 5, 4, 0)
    paint(multi.data, 24, 16, 10, 5, 4, 0)
    multi.robot = (0.6, 0.4)
    cases.append(multi)

    blocked = Case("obstacle_beside_unknown", 18, 12, blank(18, 12, -1))
    paint(blocked.data, 18, 0, 0, 7, 12, 0)
    paint(blocked.data, 18, 7, 0, 1, 12, 100)
    blocked.robot = (0.15, 0.2)
    cases.append(blocked)

    sizes = Case("area_five_and_four", 20, 12, blank(20, 12, -1))
    for col in range(5):
        set_cell(sizes.data, 20, col, 2, 0)
    for col in range(4):
        set_cell(sizes.data, 20, col, 8, 0)
    sizes.robot = (0.05, 0.1)
    cases.append(sizes)

    small = Case("area_below_five", 10, 8, blank(10, 8, -1))
    for col in range(4):
        set_cell(small.data, 10, col, 3, 0)
    small.robot = (0.05, 0.15)
    cases.append(small)

    valued = Case("costmap_blocks_free", 16, 12, blank(16, 12, -1))
    paint(valued.data, 16, 0, 0, 8, 12, 0)
    cost = blank(16, 12, 0)
    paint(cost, 16, 4, 0, 4, 12, 80)
    valued.cost = {"width": 16, "height": 12, "res": 0.05, "ox": 0.0, "oy": 0.0,
                   "yaw": 0.0, "frame": "map", "data": cost}
    valued.robot = (0.1, 0.2)
    cases.append(valued)

    inflated = Case("ellipse_without_costmap", 24, 16, blank(24, 16, -1))
    paint(inflated.data, 24, 0, 0, 20, 16, 0)
    set_cell(inflated.data, 24, 4, 8, 100)
    paint(inflated.data, 24, 18, 0, 6, 16, -1)
    inflated.inflation = 3
    inflated.robot = (0.2, 0.4)
    cases.append(inflated)

    padded = Case("padded_map", 8, 6, blank(8, 6, -1))
    paint(padded.data, 8, 0, 0, 3, 6, 0)
    padded.pad = 2
    padded.origin = (1.0, 2.0, 0.0)
    padded.robot = (1.05, 2.1)
    cases.append(padded)

    shifted = Case("costmap_integer_offset", 8, 6, blank(8, 6, -1))
    paint(shifted.data, 8, 0, 0, 4, 6, 0)
    shifted.pad = 2
    shifted.origin = (0.0, 0.0, 0.0)
    shifted.cost = {"width": 8, "height": 6, "res": 0.05, "ox": 0.0, "oy": 0.0,
                    "yaw": 0.0, "frame": "/map", "data": blank(8, 6, 0)}
    shifted.robot = (0.05, 0.05)
    cases.append(shifted)

    resampled = Case("costmap_other_resolution", 8, 6, blank(8, 6, -1))
    paint(resampled.data, 8, 0, 0, 4, 6, 0)
    resampled.res = 0.10
    fine = blank(16, 12, 90)
    paint(fine, 16, 6, 0, 1, 12, 0)
    resampled.cost = {"width": 16, "height": 12, "res": 0.05, "ox": 0.0, "oy": 0.0,
                      "yaw": 0.0, "frame": "map", "data": fine}
    resampled.robot = (0.15, 0.25)
    cases.append(resampled)

    polygon = Case("polygon_closed", 20, 16, blank(20, 16, -1))
    paint(polygon.data, 20, 1, 1, 4, 4, 0)
    paint(polygon.data, 20, 12, 10, 4, 4, 0)
    polygon.region = {
        "mode": "polygon",
        "threshold": 1.5,
        "points": [(0.0, 0.0), (0.40, 0.0), (0.40, 0.40), (0.02, 0.02)],
    }
    polygon.robot = (0.1, 0.1)
    cases.append(polygon)

    opened = Case("polygon_not_closed", 20, 16, blank(20, 16, -1))
    paint(opened.data, 20, 1, 1, 4, 4, 0)
    paint(opened.data, 20, 12, 10, 4, 4, 0)
    opened.region = {
        "mode": "polygon",
        "threshold": 0.2,
        "points": [(0.0, 0.0), (0.40, 0.0), (0.40, 0.40), (0.90, 0.90)],
    }
    opened.robot = (0.1, 0.1)
    cases.append(opened)

    hull = Case("convex_hull_region", 20, 16, blank(20, 16, -1))
    paint(hull.data, 20, 1, 1, 4, 4, 0)
    paint(hull.data, 20, 12, 10, 4, 4, 0)
    hull.region = {
        "mode": "convex_hull",
        "threshold": 2.0,
        "points": [(0.0, 0.05), (0.35, 0.0), (0.30, 0.35), (0.05, 0.40)],
    }
    hull.robot = (0.1, 0.1)
    cases.append(hull)

    three = Case("three_points_no_mask", 16, 12, blank(16, 12, -1))
    paint(three.data, 16, 0, 0, 5, 12, 0)
    three.region = {
        "mode": "convex_hull",
        "threshold": 2.0,
        "points": [(0.0, 0.0), (0.5, 0.0), (0.5, 0.5)],
    }
    three.robot = (0.1, 0.2)
    cases.append(three)

    tie = Case("equal_distance", 21, 11, blank(21, 11, -1))
    for col in range(5):
        set_cell(tie.data, 21, col, 5, 0)
    for col in range(16, 21):
        set_cell(tie.data, 21, col, 5, 0)
    tie.robot = (0.50, 0.25)
    tie.regional = False
    cases.append(tie)

    white = Case("whitest_tie_break", 20, 10, blank(20, 10, -1))
    paint(white.data, 20, 0, 1, 6, 3, 0)
    paint(white.data, 20, 12, 1, 3, 2, 0)
    white.method = "whitest"
    white.regional = False
    white.robot = (0.5, 0.25)
    cases.append(white)

    snap_case = Case("bfs_neighbor_order", 11, 11, blank(11, 11, 0))
    costs = blank(11, 11, 20)
    set_cell(costs, 11, 4, 4, 0)
    set_cell(costs, 11, 6, 6, 0)
    snap_case.cost = {"width": 11, "height": 11, "res": 0.05, "ox": 0.0, "oy": 0.0,
                      "yaw": 0.0, "frame": "map", "data": costs}
    snap_case.snaps = [(5, 5)]
    snap_case.robot = (0.25, 0.25)
    cases.append(snap_case)

    visited = Case("visited_exclusion", 24, 12, blank(24, 12, -1))
    paint(visited.data, 24, 1, 2, 4, 3, 0)
    paint(visited.data, 24, 16, 2, 4, 3, 0)
    visited.visited = [(2, 3)]
    visited.regional = False
    visited.robot = (0.1, 0.15)
    cases.append(visited)

    failed = Case("failed_exclusion", 24, 12, blank(24, 12, -1))
    paint(failed.data, 24, 1, 2, 4, 3, 0)
    paint(failed.data, 24, 16, 2, 4, 3, 0)
    failed.failed = [(2, 3)]
    failed.regional = False
    failed.robot = (0.1, 0.15)
    cases.append(failed)

    regional = Case("regional_prefers_last_goal", 24, 12, blank(24, 12, -1))
    paint(regional.data, 24, 1, 2, 4, 3, 0)
    paint(regional.data, 24, 16, 2, 4, 3, 0)
    regional.regional = True
    regional.local_radius = 8
    regional.has_last = True
    regional.last = (18, 3, 0.90, 0.15)
    regional.robot = (0.1, 0.15)
    cases.append(regional)

    methods = []
    for method in ("largest", "combined"):
        item = Case("method_%s" % method, 24, 12, blank(24, 12, -1))
        paint(item.data, 24, 1, 1, 3, 2, 0)
        paint(item.data, 24, 14, 6, 6, 4, 0)
        item.method = method
        item.regional = False
        item.robot = (0.2, 0.15)
        methods.append(item)
    cases.extend(methods)

    rotated = Case("rotated_costmap_fallback", 12, 8, blank(12, 8, -1))
    paint(rotated.data, 12, 0, 0, 5, 8, 0)
    rotated.cost = {"width": 12, "height": 8, "res": 0.05, "ox": 0.0, "oy": 0.0,
                    "yaw": 0.2, "frame": "map", "data": blank(12, 8, 0)}
    rotated.robot = (0.1, 0.1)
    cases.append(rotated)

    framed = Case("costmap_frame_mismatch", 12, 8, blank(12, 8, -1))
    paint(framed.data, 12, 0, 0, 5, 8, 0)
    framed.cost = {"width": 12, "height": 8, "res": 0.05, "ox": 0.0, "oy": 0.0,
                   "yaw": 0.0, "frame": "odom", "data": blank(12, 8, 0)}
    framed.robot = (0.1, 0.1)
    cases.append(framed)

    raw = Case("detect_without_free_mask", 16, 12, blank(16, 12, -1))
    paint(raw.data, 16, 0, 0, 6, 12, 0)
    set_cell(raw.data, 16, 2, 6, 100)
    raw.nomask = True
    raw.robot = (0.1, 0.2)
    cases.append(raw)

    missing = Case("no_robot_pose", 16, 12, blank(16, 12, -1))
    paint(missing.data, 16, 0, 0, 6, 12, 0)
    missing.has_robot = False
    cases.append(missing)

    bad = Case("bad_length", 4, 4, [0, 0, -1])
    cases.append(bad)
    return cases


def main():
    output = sys.argv[1]
    lines = []
    for case in build_cases():
        emit_case(lines, case)
    emit_reproject(lines)
    with open(output, "w") as handle:
        handle.write("\n".join(lines) + "\n")
    print("BASELINE_CASES %d" % (len(build_cases()) + 1))
    print(output)


if __name__ == "__main__":
    main()
