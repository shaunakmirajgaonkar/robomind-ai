# Contributing to RoboMind AI

Thanks for your interest in contributing! This project implements the
decision-making algorithms (path planning, obstacle avoidance, sensor
fusion) that would sit behind a ROS2 node in a real robotics deployment —
it does not include ROS2/Isaac Sim/hardware integration, which requires
infrastructure this project doesn't assume you have. See `README.md` for
the full scope note.

## Getting Started

1. Fork the repository and clone your fork.
2. Install Python dependencies:
   ```bash
   pip3 install -r requirements.txt --break-system-packages
   ```
3. Set up PostgreSQL and run `schema.sql` (see `README.md`).
4. Create a branch for your change:
   ```bash
   git checkout -b feature/your-feature-name
   ```

## Making Changes

- Keep modules focused — the navigation engine and API/dashboard are
  intentionally separate files.
- Follow existing code style (PEP 8, descriptive function/variable names).
- Test path planning against genuine edge cases, not just the happy
  path: out-of-bounds start/goal, start/goal occupied by an obstacle, and
  a free-but-fully-enclosed (unreachable) goal cell all need distinct,
  correct handling.
- Test obstacle avoidance and sensor fusion against hand-computed expected
  values, not just "it runs" — e.g. verify raycasting distances match a
  known grid layout, and fusion output matches a manually calculated
  weighted average.
- If you extend this toward a real ROS2 integration, keep the core
  algorithms (`plan_path_astar`, `simulate_range_sensors`/
  `decide_avoidance_action`, `fuse_position_estimates`) separate from the
  ROS2-specific glue code, so they remain testable without a running
  simulator or hardware.

## Submitting a Pull Request

1. Commit your changes with a clear message describing what and why.
2. Push to your fork and open a pull request against `main`.
3. Describe what you changed, why, and how you tested it.
4. Be responsive to review feedback.

## Reporting Issues

Please include:
- Steps to reproduce
- Expected vs actual behavior
- Your OS, Python version, and relevant package versions
- Any error output/logs

## Code of Conduct

By participating, you agree to abide by the project's [Code of Conduct](CODE_OF_CONDUCT.md).
