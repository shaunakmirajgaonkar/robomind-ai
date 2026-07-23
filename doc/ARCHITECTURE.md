# Architecture

> Scope note: this project implements navigation decision-making
> algorithms only — not a full ROS2/Isaac Sim/hardware integration. See
> `README.md` for details.

RoboMind AI is composed of two independent, loosely-coupled components:

```
[Occupancy grid / sensor input] --> robot_engine.py --> PostgreSQL --> api.py --> dashboard
```

## Components

### 1. `robot_engine.py`
- `VisionPerception` — YOLOv8 object detection wrapper for camera-based
  perception (bounding boxes, labels, confidence).
- `plan_path_astar` — standard A* search over a 2D occupancy grid.
  Deterministic and fully auditable: every explored node and the final
  path are directly inspectable, not a black-box planner. Distinguishes
  three distinct failure modes (out-of-bounds, start/goal occupied by an
  obstacle, no path exists) with a specific reason for each.
- `simulate_range_sensors` — geometric raycasting simulating a fan of
  range-finder beams (like an ultrasonic/LIDAR array) against the
  occupancy grid, so obstacle avoidance logic is testable without real
  sensor hardware.
- `decide_avoidance_action` — reactive steering logic: proceeds if the
  forward beam has enough clearance, otherwise steers toward whichever
  side has more clearance, or stops if both sides are blocked. Every
  decision states its exact numeric trigger.
- `fuse_position_estimates` — confidence-weighted averaging of multiple
  position estimates (e.g. odometry + visual localization), with a
  guarded fallback to unweighted averaging when confidence values are
  missing or all zero (avoiding a division-by-zero).
- `ros2_bridge_note` — a stub documenting the intended extension point:
  in a real deployment, `plan_path_astar`'s grid would come from a ROS2
  costmap topic, `simulate_range_sensors` would be replaced by real
  LaserScan/PointCloud2 subscriptions, and `decide_avoidance_action`'s
  output would publish to `/cmd_vel`. That wiring needs an actual ROS2
  environment and is out of scope here by design — the algorithms
  themselves are identical either way.

### 2. `api.py`
- FastAPI service exposing path planning, obstacle avoidance, and sensor
  fusion as JSON endpoints, plus event history/summary endpoints.
- Serves a custom-built HUD-themed dashboard (dark cockpit aesthetic,
  Rajdhani + JetBrains Mono typography) with a live grid visualization
  that renders the computed path directly over the occupancy grid.

## Data Flow

1. A grid, start/goal, position, or set of position estimates is submitted
   via the dashboard forms or directly to the API.
2. `robot_engine.py`'s pure algorithmic functions compute the result
   (path, avoidance decision, or fused position).
3. Every call logs an event to PostgreSQL (`navigation_events`), keyed by
   `robot_id`, so multiple simulated robots can be tracked independently
   in the same dashboard.
4. The dashboard polls `/api/summary` and `/api/events` for aggregate
   stats and history.

## Why this project states its scope explicitly

Every sibling project in this series is genuinely a complete, runnable
system for its stated domain. This one is different: "real" robotics
requires either a running simulator (Isaac Sim) or physical hardware with
actual sensors, neither of which a general-purpose local environment can
provide. Rather than fake that integration or imply capability that isn't
there, this project focuses on — and is honest about focusing on — the
decision-making algorithms that are the actual reusable, testable core of
a navigation stack, with a clearly marked extension point for the parts
that do need real infrastructure.
