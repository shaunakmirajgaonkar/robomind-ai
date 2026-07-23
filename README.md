# RoboMind AI — Robotics Vision & Navigation Platform

100% local, no cloud dependency. Grid-based A* path planning, reactive
obstacle avoidance from simulated range sensors, confidence-weighted
sensor fusion, and YOLO-based object detection — with a distinctive
robotics HUD dashboard (no Streamlit).

## Important scope note

Full ROS2/Isaac Sim/physical-robot integration requires a running
simulator or real robot with actual sensor hardware, which isn't available
in a general-purpose local environment. **What's implemented here is the
actual decision-making logic** that would sit behind a ROS2 node in a real
deployment: A* path planning, reactive obstacle avoidance, and sensor
fusion — the same algorithms either way, fully testable in isolation
without that infrastructure. See `robot_engine.py`'s `ros2_bridge_note()`
for the intended extension point when you do have a real ROS2 environment.

## Setup

```bash
pip3 install -r requirements.txt --break-system-packages
```

1. Create the database:
```bash
createdb robomind
psql -d robomind -f schema.sql
```

2. Set environment variables:
```bash
export DB_HOST=localhost
export DB_PORT=5432
export DB_NAME=robomind
export DB_USER=$(whoami)
export DB_PASSWORD=""
```

## 1. Try the CLI directly (no hardware needed)

```bash
echo '[[0,0,0,0,0],[0,1,1,1,0],[0,1,0,1,0],[0,1,1,1,0],[0,0,0,0,0]]' > sample_grid.json
python3 robot_engine.py plan --grid-file sample_grid.json --start 0 0 --goal 4 4
python3 robot_engine.py avoid --grid-file sample_grid.json --position 4 2 --heading 0
```

## 2. API + Dashboard

```bash
uvicorn api:app --reload --port 8012
```

Open `http://localhost:8012` for the HUD dashboard:
- **Path Planner** — paste/edit a JSON occupancy grid, set start/goal, see
  the computed path visualized directly on a grid (path in cyan, obstacles
  in red, start in amber, goal in red).
- **Obstacle Avoidance** — simulates a fan of range-finder beams from a
  given position/heading against the same grid and shows the reactive
  steering decision with its exact trigger.
- **Sensor Fusion** — combines multiple position estimates (e.g. odometry
  + visual localization) via confidence-weighted averaging.

Endpoints:
- `POST /api/plan` — A* path planning
- `POST /api/avoid` — simulated sensor scan + avoidance decision
- `POST /api/fuse` — confidence-weighted position fusion
- `GET /api/summary` — aggregate stats
- `GET /api/events?limit=20` — recent navigation event log

### Object detection (requires an image)

```python
from robot_engine import VisionPerception
perception = VisionPerception()
detections = perception.detect(image)  # image = cv2-loaded array
```

## Notes

- **A* path planning** is a standard, deterministic grid search — every
  path is auditable step-by-step, not a black-box planner. Verified
  against multiple test cases: optimal-length paths around obstacles,
  correctly-rejected out-of-bounds/obstacle-occupied start/goal cells, and
  a genuinely unreachable-but-free goal cell (fully enclosed by
  obstacles) correctly reported as "no path exists."
- **Obstacle avoidance** simulates a fan of range-finder beams via
  geometric raycasting against the occupancy grid — verified the
  raycasting distance calculation is exact, and that the steering decision
  correctly picks whichever side has greater measured clearance (not just
  a fixed default direction).
- **Sensor fusion** verified against hand-computed expected values for the
  confidence-weighted case, plus edge cases: missing confidence values
  (falls back to unweighted averaging), all-zero confidences (would
  otherwise divide by zero — caught and falls back gracefully), and an
  empty estimate list.
- Object detection uses the same proven YOLOv8 pattern as other projects
  in this series (RetailVision AI, SmartCity AI).
