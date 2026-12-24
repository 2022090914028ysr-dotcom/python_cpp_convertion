# Autonomous Exploration — explore_lite (m-explore)

> **Package:** `explore_lite` (v2.1.4) — "Lightweight frontier-based exploration"
> **Source:** `src/m-explore-noetic-devel/explore/`
> **Launch:** `src/m-explore-noetic-devel/explore/launch/explore_navoa.launch`
> **Language:** C++

> **Note:** the `marl_mapping` package is **not used** in the current deployment. Frontier
> exploration is provided by `explore_lite` (m-explore), launched via `explore_navoa.launch`.

---

## 1. Overview

`explore_lite` performs **frontier-based autonomous exploration** for unknown environments.
It detects frontiers (boundaries between free and unknown space) in **move_base's global
costmap**, ranks them with a potential field, and sends the best goal to `move_base` via its
**actionlib** interface. It never publishes `cmd_vel` directly — all motion goes through the
NavOA navigation stack.

```
explore (explore_lite)
   │  frontier search on /move_base/global_costmap/costmap
   │
   ▼  move_base action goal
move_base
   │  /move_base/GlobalPlanner/plan  (nav_msgs/Path)
   ▼
path_segment_publisher ──► /split_goal ──► navoa_node ──► /NavOA_cmd_vel ──► vel_filter ──► /cmd_vel
```

## 2. Prerequisites (must already be running)

`explore_navoa.launch` does **not** bring up the rest of the system. Before launching it:

1. **Cartographer SLAM** — `carto_ws`: `livox_2d.launch` (or `runner mapping.launch`)
   → publishes `/map` + `map → odom` TF.
2. **move_base + NavOA** — `NavOA_ros`: `navoa_nav_only.launch`.

## 3. Why the global costmap (not raw `/map`)

`explore` must subscribe to move_base's **global costmap**, not Cartographer's raw `/map`:

- Cartographer publishes **continuous probabilities** (fresh free cells are gray ≈49, not 0),
  while frontier detection needs **trinary** cells (`FREE_SPACE == 0`).
- The move_base `static_layer` trinarizes the map (`lethal_cost_threshold: 50`) and the
  `inflation_layer` adds obstacle clearance — exactly what `relocateGoal()` uses to validate
  published goals as plannable.

Hence the launch pins:
- `costmap_topic = /move_base/global_costmap/costmap`
- `costmap_updates_topic = /move_base/global_costmap/costmap_updates`

## 4. Node & parameters (`explore_navoa.launch`)

Node: `explore` (package `explore_lite`), C++.

| Parameter | Value | Purpose |
|---|---|---|
| `robot_base_frame` | `base_link` | robot frame |
| `costmap_topic` | `/move_base/global_costmap/costmap` | trinarized map for frontier search |
| `costmap_updates_topic` | `/move_base/global_costmap/costmap_updates` | incremental updates |
| `visualize` | `true` | publish frontier markers |
| `planner_frequency` | `1.0` Hz | replan rate |
| `progress_timeout` | `30.0` s | switch goal on no progress |
| `potential_scale` | `3.0` | frontier potential-field weighting |
| `orientation_scale` | `0.0` | (disabled) goal-orientation weighting |
| `gain_scale` | `1.0` | frontier gain weighting |
| `transform_tolerance` | `0.5` s | TF tolerance |
| `min_frontier_size` | `0.2` m | ignore smaller frontiers |
| `blacklist_timeout` | `60.0` s | expired blacklisted goals are reconsidered |
| `goal_search_radius` | `1.2` m | radius around a frontier centroid searched for a plannable cell |

Blacklisting behavior (from the launch comments):

- A frontier whose centroid has **no plannable goal cell** within `goal_search_radius`
  (free + outside inflation) is **blacklisted**.
- Blacklisted goals **expire** after `blacklist_timeout`, so a region that was temporarily
  unreachable (blocked obstacle / narrow passage) is reconsidered later.

## 5. Launch

```bash
# 1. sensors + cartographer + move_base/NavOA (already running)
#    e.g. roslaunch runner mapping.launch   +   roslaunch NavOA_ros navoa_nav_only.launch

# 2. frontier exploration
roslaunch explore_lite explore_navoa.launch
```

## 6. Package structure

```
src/m-explore-noetic-devel/explore/
├── package.xml              # package name: explore_lite (v2.1.4)
├── CMakeLists.txt
├── launch/
│   └── explore_navoa.launch # NavOA-integrated frontier exploration
└── src/
    ├── explore.cpp          # main node: frontier loop + move_base action client
    ├── frontier_search.cpp  # BFS frontier detection on the costmap
    └── costmap_client.cpp   # costmap subscription + updates
```

## 7. Data dependencies

| Data | Topic | Used for |
|------|-------|----------|
| Global costmap | `/move_base/global_costmap/costmap` | frontier detection |
| Costmap updates | `/move_base/global_costmap/costmap_updates` | incremental frontier update |
| move_base action | `move_base` action server | goal dispatch |

## 8. Relationship to the runner

`explore_lite` is wired into the runner:

- `runner/launch/auto_mapping.launch` includes `$(find explore_lite)/launch/explore_navoa.launch`
  (gated by `enable_exploration`).
- `runner_manager`'s `~explore_executable` default is `roslaunch explore_lite explore_navoa.launch`
  (override with `~explore_executable` / `~explore_args` if needed).

It can also be launched directly via `explore_navoa.launch` after Cartographer + NavOA are up.
