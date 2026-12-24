# Cartographer 2D Algorithm Modifications

This document records the two localization-safety stages added to the Cartographer 2D pipeline in this workspace. The changes target a robot operating in a meeting-room environment containing repetitive and symmetric structures.

The implementation is deliberately placed around global constraint candidate validation. The optimizer, Ceres scan matcher, odometry interpolation, and constraint weights were not modified.

## Scope and terminology

- **NORMAL**: `kidnapped == false`. The original odometry-consistency protection is active.
- **LIFTED**: `kidnapped == true && on_ground == false`. Leg odometry and scans collected while carrying the robot are not allowed to create global loop closures.
- **RECOVERY**: `kidnapped == true && on_ground == true`. The robot has been placed down, but its map position is unknown. Global matching is allowed without using the old odometry displacement as a hard rejection, but scan evidence must pass ambiguity and temporal checks.
- **Forward direction**: a node from a trajectory with odometry is matched against a frozen-map submap from a trajectory without odometry. This is the useful direction for relocalizing the live robot.
- **Reverse direction**: a frozen-map node is matched against a live submap. This direction is not forced during recovery because the live submap pose is uncertain after a kidnap.

## Relevant source files

### Core Cartographer changes

- [constraint_builder_2d.h](../carto_ws/src/cartographer/cartographer/mapping/internal/constraints/constraint_builder_2d.h) — `GlobalLocalizationOdometry`, constraint-builder APIs, pending-match and recovery state declarations.
- [constraint_builder_2d.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/constraints/constraint_builder_2d.cc) — global/local matching, Stage 1 gate, lifted filtering, recovery validation, temporal confirmation, Ceres refinement, and final constraint creation.
- [pose_graph_2d.h](../carto_ws/src/cartographer/cartographer/mapping/internal/2d/pose_graph_2d.h) — pose-graph kidnap state and `SetKidnapStatus()` declaration.
- [pose_graph_2d.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/2d/pose_graph_2d.cc) — state snapshot construction, global/local scheduling, recovery forcing, and forward-direction filtering.
- [constraint_builder.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/constraints/constraint_builder.cc) — Lua parameter to protobuf option wiring.
- [constraint_builder_options.proto](../carto_ws/src/cartographer/cartographer/mapping/proto/pose_graph/constraint_builder_options.proto) — configuration fields for odometry gating, ambiguity checks, and temporal recovery confirmation.

### ROS-facing kidnap-state changes

- [node.cc](../carto_ws/src/cartographer_ros/cartographer_ros/cartographer_ros/node.cc) — ROS subscription and debounced forwarding of `/kidnap_status`.
- [node.h](../carto_ws/src/cartographer_ros/cartographer_ros/cartographer_ros/node.h) — subscriber and debounce state.
- [node_constants.h](../carto_ws/src/cartographer_ros/cartographer_ros/cartographer_ros/node_constants.h) — `/kidnap_status` topic and 15-sample debounce threshold.
- [pose_graph_interface.h](../carto_ws/src/cartographer/cartographer/mapping/pose_graph_interface.h) — public pose-graph `SetKidnapStatus()` interface.

### Runtime configuration

- [livox_2d_localization.lua](../carto_ws/src/cartographer_ros/cartographer_ros/configuration_files/livox_2d_localization.lua) — Stage 1 configuration for the standard Livox localization profile.
- [livox_2d_localization_fast_reloc.lua](../carto_ws/src/cartographer_ros/cartographer_ros/configuration_files/livox_2d_localization_fast_reloc.lua) — Stage 1 plus recovery/relocalization tuning.
- [pose_graph.lua](../carto_ws/src/cartographer/cartographer/configuration_files/pose_graph.lua) — default values for the added pose-graph options.

---

# Stage 1 — Odometry-Consistency Protection

## Problem addressed

Default Cartographer accepts a sufficiently good scan match and can create an inter-submap constraint even when the match implies a large, physically implausible correction. In a repetitive room, a visually similar location can therefore win the scan matcher and pull the pose graph to the wrong place.

Stage 1 adds a gate immediately after fast-correlative matching and before Ceres refinement and constraint creation.

## Stage 1 architecture

```text
node and submap selected by PoseGraph2D
		  |
		  v
       FastCorrelativeScanMatcher2D
		  |
		  v
       candidate score and pose estimate
		  |
		  v
       cross-trajectory / global match?
	     /                 \
	   no                   yes
	   |                     |
   existing local path       build immutable
			     GlobalLocalizationOdometry
				       |
				       v
			 compare scan motion with odometry
			      /                     \
			   reject                   accept
			    |                         |
		    discard candidate              Ceres
							|
							v
					     INTER_SUBMAP constraint
```

For a forward match, the candidate global motion is compared with the relative odometry between the previous and current node:

```text
global_relative_motion = previous_global_pose.inverse() * candidate_pose
translation_error      = |global_relative_motion.translation - odometry.translation|
rotation_error         = angle(global_relative_motion.rotation - odometry.rotation)
```

The candidate is rejected when either error exceeds the configured translation or rotation threshold.

For a reverse-direction match, no node odometry is available. The implementation instead compares the CSM correction against the current pose estimate and rejects implausibly large corrections when the localization is already established.

## Stage 1 normal-mode rules

When `kidnap_active == false`:

1. The existing global scan score threshold remains in force.
2. Odometry translation and rotation thresholds remain in force.
3. An inconsistent candidate is rejected before Ceres.
4. A consistent candidate proceeds through the existing Ceres refinement.
5. The existing optimizer and constraint weights are unchanged.
6. Same-trajectory local refinements remain ungated; the protection targets global and cross-trajectory loop closures.

The gate is disabled before localization has been established. At startup, the pose graph may legitimately need a large correction to connect a live trajectory to a frozen map, so rejecting that correction as an odometry error would prevent initial localization.

## Stage 1 comparison with default Cartographer

| Area | Default Cartographer | This workspace |
|---|---|---|
| Global match result | Best fast-correlative match can proceed directly to Ceres | Candidate is checked against trusted odometry first |
| Repetitive structures | High-scoring wrong matches can create loop closures | Large odometry-inconsistent corrections are rejected |
| Ceres workload | Candidate is refined after the normal score test | Suspicious candidates are discarded before Ceres |
| Startup localization | Uses the normal global localization path | Odometry gate remains disabled until trajectories are connected |
| Same-trajectory local matching | Local constraints are generated normally | Preserved unchanged |
| Optimizer | Standard pose-graph optimization | Unchanged |

## Stage 1 configuration

The main options are defined in [constraint_builder_options.proto](../carto_ws/src/cartographer/cartographer/mapping/proto/pose_graph/constraint_builder_options.proto):

- `global_localization_odometry_check_enabled`
- `global_localization_max_odometry_translation_error`
- `global_localization_max_odometry_rotation_error`

They are wired from Lua in [constraint_builder.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/constraints/constraint_builder.cc). The active Livox profiles enable this protection. The exact values are profile-specific; for example, the fast-relocalization profile currently uses a 1.0 m translation threshold and 30 degree rotation threshold.

## Stage 1 logging

The gate emits `[GlobalLoc]` diagnostics containing the node, submap, scan score, odometry motion, implied global motion, errors, and `ACCEPT` or `REJECT`. This makes a false high-score match distinguishable from a normal accepted loop closure.

---

# Stage 2 — Kidnap-Aware Global Localization Recovery

## Problem addressed

After the robot is physically lifted and placed somewhere else, the old odometry trajectory no longer represents the planar displacement. A correct global match can therefore disagree strongly with the pre-kidnap odometry. Applying Stage 1 unchanged would reject the correct recovery match.

Stage 2 introduces an explicit kidnap-aware state path without weakening Stage 1 in NORMAL operation.

## ROS and asynchronous data-flow architecture

`ConstraintBuilder2D` does not subscribe to ROS. The state is received at the ROS boundary, forwarded through the pose graph, and copied into an immutable value passed to asynchronous work:

```text
/kidnap_status
      |
      v
cartographer_ros::Node::HandleKidnapStatus()
      |
      | kidnapped + debounced trusted_on_ground
      v
MapBuilderBridge / PoseGraph2D::SetKidnapStatus()
      |
      v
PoseGraph2D::ComputeConstraint()
      |
      | copy state into GlobalLocalizationOdometry
      v
ConstraintBuilder2D::ComputeConstraint()
```

This boundary is important because global constraint work executes asynchronously. The worker receives a consistent state snapshot and never reads ROS objects or subscriber state directly.

## State handling

The ROS-facing code debounces `on_ground` using 15 consecutive identical samples. The default threshold is in [node_constants.h](../carto_ws/src/cartographer_ros/cartographer_ros/cartographer_ros/node_constants.h). At a 200 Hz publisher rate, the debounce is approximately 75 ms.

`kidnapped` is forwarded immediately, while the trusted ground state is debounced:

| Topic state | Internal behavior |
|---|---|
| `false, true` | NORMAL; Stage 1 is active |
| `true, false` | LIFTED; global/cross-trajectory constraints are skipped |
| `true, true` | RECOVERY; recovery matching is enabled |

The ROS publisher remains the authority for clearing `kidnapped` after recovery. Cartographer confirms the localization internally, but it does not invent a new ROS message or directly change the publisher's state.

## LIFTED mode

In [constraint_builder_2d.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/constraints/constraint_builder_2d.cc), global and cross-trajectory matches are skipped when:

```text
kidnap_active == true && robot_on_ground == false
```

The implementation also resets unfinished recovery and relocalization hypotheses. This prevents scans and invalid leg odometry collected during carrying from producing inter-submap constraints. Same-trajectory local processing is not globally disabled unless it reaches the loop-closure path.

## RECOVERY mode

When the robot is down again:

```text
kidnap_active == true && robot_on_ground == true
```

the old odometry consistency gate is not used as a hard rejection. Instead, the recovery candidate must satisfy:

1. The configured absolute global scan score.
2. Cross-submap ambiguity checks.
3. Spatial and angular separation checks for distinct hypotheses.
4. A score-margin requirement for separated hypotheses.
5. Temporal confirmation across consecutive nodes.
6. Spatial consistency between consecutive recovery observations.

The accepted candidate is then refined once by Ceres and emitted as one inter-submap constraint.

## Candidate validation currently implemented

The current implementation records one best `MatchFullSubmap()` result per scheduled submap in `pending_global_matches_`. `ResolvePendingGlobalMatches()` sorts these results by node and score, then treats sufficiently separated submap results as distinct hypotheses.

For each node it calculates:

```text
top1_score
top2_score
score_margin = top1_score - top2_score
translation separation
angular separation
```

Nearby overlapping submaps are not counted as independent hypotheses when their poses are within the configured separation tolerances. This avoids falsely declaring ambiguity merely because adjacent map submaps describe the same physical location.

## Temporal recovery confirmation

The recovery state stores:

- whether a hypothesis has been established;
- the latest hypothesis pose;
- the consecutive confirmation count;
- whether recovery is confirmed.

The default active configuration requires three consecutive observations within the configured confirmation distance. A large change resets the count and starts a new hypothesis. A single high-scoring match is therefore not sufficient to recover localization.

## Recovery and relocalization forcing

The pose graph normally samples global constraints sparsely. During unconfirmed recovery, [pose_graph_2d.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/2d/pose_graph_2d.cc) forces full-submap matching only in the forward direction. The same mechanism is used while a self-relocalization attempt is active after a wrong lock.

This forward-direction restriction is important. The newly-finished-submap path can iterate over many old nodes. Forcing reverse-direction matches caused a large queue flood, consumed the background workers, and polluted recovery confirmation. Restricting forced recovery searches to live-node versus frozen-map-submap matches removed that failure mode.

## Stage 2 comparison with default Cartographer

| Area | Default Cartographer | This workspace |
|---|---|---|
| Kidnap awareness | No external lifted/on-ground state | ROS kidnap state is propagated into the pose graph |
| Airborne scans | May participate in normal processing | Global/cross-trajectory constraints are skipped while lifted |
| Large post-kidnap displacement | Normal odometry consistency, if added, would reject it | Recovery bypasses the normal odometry hard rejection |
| Recovery acceptance | A single best global match may be sufficient | Score, ambiguity, separation, and temporal confirmation are required |
| Candidate comparison | Normal matching is handled per scheduled submap | Best results from multiple submaps are compared per node |
| Wrong-lock correction | No dedicated recovery/relocalization state | Separate recovery and self-relocalization state machines |
| Scheduling | Sparse global sampling | Full matching is forced only for forward recovery/relocalization candidates |
| Ceres | Existing refinement and constraint creation | Unchanged; run only after validation and only for the selected candidate |
| Optimizer | Standard pose-graph optimizer | Unchanged |

## Important implementation limitation

The original Stage 2 design proposed exposing true Top-N candidates directly from `FastCorrelativeScanMatcher2D` for each submap, including multiple pose hypotheses within one submap. That deeper matcher-level Top-N API has not been added.

The current implementation is a safer simplified equivalent at the pose-graph level:

```text
one best candidate per submap
	|
	v
compare candidates from different submaps
	|
	v
deduplicate by spatial/angular separation
	|
	v
temporal confirmation
	|
	v
one candidate -> Ceres -> constraint
```

Consequently, ambiguity between two strong poses inside the same submap is not independently exposed. If that case remains problematic, the next extension should be made in the fast-correlative matcher and should preserve the current rule that only one validated candidate is sent to Ceres.

## Stage 2 configuration

The recovery options are declared in [constraint_builder_options.proto](../carto_ws/src/cartographer/cartographer/mapping/proto/pose_graph/constraint_builder_options.proto), wired in [constraint_builder.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/constraints/constraint_builder.cc), and tuned in [livox_2d_localization_fast_reloc.lua](../carto_ws/src/cartographer_ros/cartographer_ros/configuration_files/livox_2d_localization_fast_reloc.lua):

- `global_localization_recovery_num_candidates` — reserved/configured candidate-count target; the current matcher path still returns one best result per submap.
- `global_localization_recovery_min_score_margin` — minimum margin between distinct hypotheses.
- `global_localization_recovery_min_separation` — minimum translation separation for distinct hypotheses.
- `global_localization_recovery_min_angular_separation` — minimum angular separation for distinct hypotheses.
- `global_localization_recovery_num_confirmations` — consecutive observations required for recovery.
- `global_localization_recovery_confirmation_distance` — maximum pose change between consecutive observations.
- `global_localization_relocalization_min_score` — score required to start self-relocalization after an odometry-inconsistent global candidate.

The active fast-relocalization profile also keeps the global scan threshold, sparse global sampling ratio, search delay, optimization interval, thread count, and odometry-gate thresholds explicitly configurable.

## Logging and diagnostics

The implementation uses the following decision families:

- `[GLOBAL][NORMAL]` / `[GlobalLoc]` — Stage 1 odometry consistency decision.
- `[GLOBAL][KIDNAP-LIFTED]` — global candidate skipped because the robot is not trusted to be on the ground.
- `[GLOBAL][KIDNAP-RECOVERY]` — recovery candidate accepted, rejected as ambiguous, unstable, or pending confirmation.
- `[GLOBAL][RELOCALIZATION]` — self-relocalization candidate accepted, rejected, or suppressed because tracking is already consistent.
- `[MatchResult]` — a constraint that reached the final match/refinement path.

Because constraint computation is asynchronous, the state in a log line is the immutable snapshot captured when that task was scheduled. A queued task created while airborne may therefore print `robot_not_on_ground` after the ROS topic has already changed. This is expected and does not prove that the current topic state is still false.

## Performance notes

The main recovery delay observed during testing was not caused by the recovery validation itself. In the relevant log, the live trajectory produced almost no nodes for approximately 20 seconds, and the available recovery nodes were resolved within milliseconds once they arrived. This points to scan transport, sensor availability, trajectory-builder filtering, or upstream node production rather than the ambiguity/confirmation logic.

The reverse-direction flood was a separate performance issue. It was caused by forcing full-submap matches for many frozen-map nodes whenever a live submap finished. The forward-direction condition in [pose_graph_2d.cc](../carto_ws/src/cartographer/cartographer/mapping/internal/2d/pose_graph_2d.cc) prevents that queue growth.

## What was intentionally not changed

The following components remain outside Stage 1 and Stage 2:

- `OptimizationProblem2D`;
- `CeresScanMatcher2D`;
- pose-graph optimization and solver configuration;
- loop-closure translation and rotation weights;
- `InterpolateOdometryClamped()`;
- `CalculateOdometryBetweenNodesClamped()`;
- ROS subscriptions inside `ConstraintBuilder2D`;
- normal-mode odometry thresholds and scan-match score thresholds.

## Validation plan

The implementation should be validated in this order:

1. **Normal localization** — confirm visually similar locations remain rejected when odometry disagrees.
2. **Normal movement** — confirm ordinary on-ground tracking is unchanged.
3. **Lift only** — confirm no global/cross-trajectory constraint is created while `kidnapped=true, on_ground=false`.
4. **Lift and replace** — confirm recovery accepts a strong, stable match despite large old-odometry displacement.
5. **Ambiguous recovery** — confirm separated, similarly scoring hypotheses do not immediately create a constraint.
6. **False high-score candidate** — confirm NORMAL mode still rejects the known wrong-location case through Stage 1.
7. **Sensor/node rate** — during recovery, check the input scan topic rate and trajectory-node production rate separately. A gap in node creation cannot be resolved by changing candidate validation.

## Summary

Stage 1 protects normal operation by rejecting scan matches that contradict trusted odometry. Stage 2 adds a separate kidnap-aware path: it blocks global constraints while airborne and allows large displacement only after the robot is down, then requires scan quality, distinct-hypothesis ambiguity checks, and temporal confirmation before creating a recovery constraint.

The current implementation satisfies the central safety architecture and preserves the optimizer and NORMAL-mode behavior. Its principal difference from the complete original Stage 2 proposal is that candidate comparison currently occurs across the best result from multiple submaps rather than through a true Top-N API inside the fast-correlative matcher.
