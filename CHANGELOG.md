# Changelog

All notable changes to this project will be documented in this file.

## [1.1.0] - 2026-07-23
### Changed
- Dashboard redesigned with a light "blueprint" visual theme in a sibling
  project's pattern was considered but RoboMind AI kept its dark HUD theme
  intentionally, since a cockpit/console aesthetic fits a navigation HUD
  more than a light theme would.

## [1.0.0] - 2026-07-23
### Added
- Navigation engine (`robot_engine.py`): YOLOv8 object detection wrapper,
  standard A* grid-based path planning, simulated range-sensor raycasting
  with reactive obstacle avoidance, and confidence-weighted sensor fusion.
- PostgreSQL schema (`schema.sql`) for navigation event logging.
- FastAPI service + HUD-themed dashboard (`api.py`) with a live grid
  visualization of computed paths. No Streamlit.
- Initial README with setup instructions and an explicit scope note: this
  project implements the decision-making algorithms that would sit behind
  a ROS2 node, not a full ROS2/Isaac Sim/hardware integration.

### Verified
- A* path planning: optimal path length confirmed against the
  Manhattan-distance lower bound; correctly rejects out-of-bounds and
  obstacle-occupied start/goal cells; correctly distinguishes a goal cell
  that is itself an obstacle from a free-but-fully-enclosed (unreachable)
  goal cell.
- Obstacle avoidance: raycasting distance confirmed exact against a known
  grid layout; steering decision confirmed to pick whichever side has
  greater measured clearance, not a fixed default direction; "stop" case
  verified when both sides are blocked.
- Sensor fusion: weighted average confirmed against hand-computed expected
  values; all-zero-confidence divide-by-zero case caught and falls back to
  unweighted averaging; empty estimate list handled cleanly.
- All three API endpoints (`/api/plan`, `/api/avoid`, `/api/fuse`) tested
  end-to-end via `TestClient` and the live dashboard, including a
  deliberately invalid out-of-bounds goal to confirm the error path works
  correctly, not just the happy path.
