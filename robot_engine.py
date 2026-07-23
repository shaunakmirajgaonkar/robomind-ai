"""
RoboMind AI — Robotics Vision & Navigation Engine
-----------------------------------------------------------------
Simulates the core perception/navigation stack of an autonomous robot:
object detection (YOLO), grid-based path planning (A*), reactive obstacle
avoidance from simulated range sensors, and confidence-weighted sensor
fusion — entirely locally, testable without real ROS2/Isaac
Sim/robot hardware.

Note on scope: full ROS2/Isaac Sim integration requires a running
simulator or physical robot with actual sensor hardware, which this
environment doesn't have. What's implemented here is the actual
decision-making logic (path planning, obstacle avoidance, sensor fusion)
that would sit behind a ROS2 node in a real deployment — the same
algorithms, fully testable in isolation, with a clear extension point
(`ros2_bridge` stub) for wiring to real ROS2 topics later.

Dependencies:
    pip install ultralytics opencv-python numpy psycopg2-binary
"""

import os
import json
import heapq
from datetime import datetime

import numpy as np

try:
    import cv2
except ImportError:
    cv2 = None

try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None

try:
    import psycopg2
except ImportError:
    psycopg2 = None


DB_CONFIG = {
    "host": os.getenv("DB_HOST", "localhost"),
    "port": os.getenv("DB_PORT", "5432"),
    "dbname": os.getenv("DB_NAME", "robomind"),
    "user": os.getenv("DB_USER", os.getenv("USER", "postgres")),
    "password": os.getenv("DB_PASSWORD", ""),
}

YOLO_MODEL_PATH = os.getenv("YOLO_MODEL_PATH", "yolov8n.pt")


# --------------------------------------------------------------------------
# Object detection / perception (YOLO)
# --------------------------------------------------------------------------
class VisionPerception:
    def __init__(self, model_path=YOLO_MODEL_PATH):
        if YOLO is None:
            raise ImportError("ultralytics is required for object detection")
        self.model = YOLO(model_path)

    def detect(self, image, conf_threshold=0.4):
        """Returns a list of detected objects with bbox, class, confidence."""
        results = self.model(image, conf=conf_threshold, verbose=False)[0]
        detections = []
        for box in results.boxes:
            x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
            cls_id = int(box.cls[0])
            conf = float(box.conf[0])
            label = self.model.names.get(cls_id, str(cls_id))
            detections.append({
                "label": label, "confidence": round(conf, 3),
                "bbox": [int(x1), int(y1), int(x2), int(y2)],
            })
        return detections


# --------------------------------------------------------------------------
# Grid-based path planning (A* — classical, fully explainable/auditable)
# --------------------------------------------------------------------------
def plan_path_astar(grid, start, goal):
    """
    Standard A* search over a 2D occupancy grid. grid: 2D list/array where
    0 = free, 1 = obstacle. start/goal: (row, col) tuples.

    Returns the path as a list of (row, col) cells, plus explainability info
    (nodes explored, path cost) — every step is a deterministic, auditable
    grid traversal, not a black-box planner.
    """
    rows, cols = len(grid), len(grid[0])

    def in_bounds(r, c):
        return 0 <= r < rows and 0 <= c < cols

    def passable(r, c):
        return grid[r][c] == 0

    def heuristic(a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])  # Manhattan distance

    if not in_bounds(*start) or not in_bounds(*goal):
        return {"path_found": False, "reason": "Start or goal is outside the grid bounds", "path": []}
    if not passable(*start):
        return {"path_found": False, "reason": "Start cell is occupied by an obstacle", "path": []}
    if not passable(*goal):
        return {"path_found": False, "reason": "Goal cell is occupied by an obstacle", "path": []}

    open_set = [(heuristic(start, goal), 0, start)]
    came_from = {}
    g_score = {start: 0}
    nodes_explored = 0

    neighbors_delta = [(-1, 0), (1, 0), (0, -1), (0, 1)]  # 4-connected grid

    while open_set:
        _, current_g, current = heapq.heappop(open_set)
        nodes_explored += 1

        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return {
                "path_found": True, "path": path, "path_length": len(path) - 1,
                "nodes_explored": nodes_explored,
            }

        for dr, dc in neighbors_delta:
            neighbor = (current[0] + dr, current[1] + dc)
            if not in_bounds(*neighbor) or not passable(*neighbor):
                continue
            tentative_g = current_g + 1
            if tentative_g < g_score.get(neighbor, float("inf")):
                g_score[neighbor] = tentative_g
                came_from[neighbor] = current
                f_score = tentative_g + heuristic(neighbor, goal)
                heapq.heappush(open_set, (f_score, tentative_g, neighbor))

    return {"path_found": False, "reason": "No path exists between start and goal given the obstacle layout", "path": [], "nodes_explored": nodes_explored}


# --------------------------------------------------------------------------
# Reactive obstacle avoidance (simulated range sensors)
# --------------------------------------------------------------------------
def simulate_range_sensors(grid, position, heading_deg, num_beams=5, fov_deg=120, max_range=10):
    """
    Simulates a fan of range-finder beams (like an ultrasonic/LIDAR array)
    from the robot's current position and heading, returning distance to
    the nearest obstacle along each beam. Purely geometric raycasting
    against the occupancy grid — no hardware required to test this logic.
    """
    rows, cols = len(grid), len(grid[0])
    angles = np.linspace(heading_deg - fov_deg / 2, heading_deg + fov_deg / 2, num_beams)

    readings = []
    for angle in angles:
        rad = np.radians(angle)
        dr, dc = -np.cos(rad), np.sin(rad)  # row decreases "forward" (up), col increases "right"
        distance = max_range
        for step in range(1, max_range + 1):
            r = int(round(position[0] + dr * step))
            c = int(round(position[1] + dc * step))
            if not (0 <= r < rows and 0 <= c < cols) or grid[r][c] == 1:
                distance = step - 1
                break
        readings.append({"angle_deg": round(float(angle), 1), "distance": distance})

    return readings


def decide_avoidance_action(sensor_readings, safe_distance=2):
    """
    Reactive obstacle avoidance: if the forward-most beam is closer than
    safe_distance, steer toward whichever side has more clearance.
    Every decision states its exact trigger — explainable, not a black box.
    """
    if not sensor_readings:
        return {"action": "stop", "reason": "No sensor data available"}

    center_idx = len(sensor_readings) // 2
    forward = sensor_readings[center_idx]

    if forward["distance"] >= safe_distance:
        return {
            "action": "proceed", "reason": f"Forward clearance {forward['distance']} >= safe distance {safe_distance}",
            "forward_distance": forward["distance"],
        }

    left_readings = sensor_readings[:center_idx]
    right_readings = sensor_readings[center_idx + 1:]
    left_clearance = max((r["distance"] for r in left_readings), default=0)
    right_clearance = max((r["distance"] for r in right_readings), default=0)

    if left_clearance <= safe_distance and right_clearance <= safe_distance:
        return {
            "action": "stop",
            "reason": f"Obstacle ahead (distance {forward['distance']}) and both sides blocked (left={left_clearance}, right={right_clearance})",
            "forward_distance": forward["distance"],
        }

    direction = "left" if left_clearance > right_clearance else "right"
    return {
        "action": f"steer_{direction}",
        "reason": f"Obstacle ahead (distance {forward['distance']} < {safe_distance}); {direction} has more clearance (left={left_clearance}, right={right_clearance})",
        "forward_distance": forward["distance"],
    }


# --------------------------------------------------------------------------
# Sensor fusion (confidence-weighted combination of multiple estimates)
# --------------------------------------------------------------------------
def fuse_position_estimates(estimates):
    """
    Combines multiple position estimates (e.g. odometry, visual
    localization, GPS-like beacon) via confidence-weighted averaging —
    a transparent fusion rule, not a black-box Kalman filter (a real
    system would typically use one, but the weighting logic here is
    explainable and auditable, and correctly falls back to unweighted
    averaging if no confidences are provided).

    estimates: list of dicts {"x": float, "y": float, "confidence": float (0-1, optional)}.
    """
    if not estimates:
        return {"fused": False, "reason": "No position estimates provided"}

    has_confidence = all("confidence" in e for e in estimates)
    if has_confidence:
        total_conf = sum(e["confidence"] for e in estimates)
        if total_conf == 0:
            has_confidence = False  # avoid division by zero; fall back below

    if has_confidence:
        fused_x = sum(e["x"] * e["confidence"] for e in estimates) / total_conf
        fused_y = sum(e["y"] * e["confidence"] for e in estimates) / total_conf
        method = "confidence_weighted_average"
    else:
        fused_x = sum(e["x"] for e in estimates) / len(estimates)
        fused_y = sum(e["y"] for e in estimates) / len(estimates)
        method = "unweighted_average (no usable confidence values provided)"

    # explainability: how far each estimate was from the fused result
    deviations = [
        {"source_index": i, "distance_from_fused": round(float(np.hypot(e["x"] - fused_x, e["y"] - fused_y)), 3)}
        for i, e in enumerate(estimates)
    ]

    return {
        "fused": True, "x": round(float(fused_x), 3), "y": round(float(fused_y), 3),
        "method": method, "num_sources": len(estimates), "deviations": deviations,
    }


# --------------------------------------------------------------------------
# Persistence
# --------------------------------------------------------------------------
def log_navigation_event(robot_id, event_type, details):
    if psycopg2 is None:
        print("[DB WARNING] psycopg2 not installed — skipping log")
        return
    try:
        conn = psycopg2.connect(**DB_CONFIG)
        cur = conn.cursor()
        cur.execute(
            "INSERT INTO navigation_events (robot_id, event_type, details, timestamp) VALUES (%s, %s, %s, %s)",
            (robot_id, event_type, json.dumps(details, default=str), datetime.now()),
        )
        conn.commit()
        cur.close()
        conn.close()
    except Exception as e:
        print(f"[DB WARNING] Could not log navigation event: {e}")


# --------------------------------------------------------------------------
# ROS2 bridge extension point (stub — for real hardware deployment)
# --------------------------------------------------------------------------
def ros2_bridge_note():
    """
    In a real deployment, this module's functions would be called from a
    ROS2 node: plan_path_astar's grid would come from a costmap topic,
    simulate_range_sensors would be replaced by real LaserScan/PointCloud2
    subscriptions, and decide_avoidance_action's output would publish to
    /cmd_vel. That wiring requires an actual ROS2 environment (and
    typically Isaac Sim or a real robot) and is intentionally out of scope
    here — this module focuses on the decision-making algorithms
    themselves, which are identical either way and fully testable without
    that infrastructure.
    """
    return None


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="RoboMind AI — Robotics Vision & Navigation Engine")
    sub = parser.add_subparsers(dest="command", required=True)

    p1 = sub.add_parser("plan", help="Plan a path across a grid (grid loaded from a JSON file)")
    p1.add_argument("--grid-file", required=True, help="JSON file containing a 2D list of 0/1")
    p1.add_argument("--start", nargs=2, type=int, required=True, metavar=("ROW", "COL"))
    p1.add_argument("--goal", nargs=2, type=int, required=True, metavar=("ROW", "COL"))

    p2 = sub.add_parser("avoid", help="Simulate sensors and decide an avoidance action")
    p2.add_argument("--grid-file", required=True)
    p2.add_argument("--position", nargs=2, type=int, required=True, metavar=("ROW", "COL"))
    p2.add_argument("--heading", type=float, default=0.0)

    args = parser.parse_args()

    if args.command == "plan":
        with open(args.grid_file) as f:
            grid = json.load(f)
        result = plan_path_astar(grid, tuple(args.start), tuple(args.goal))
        log_navigation_event("robot_1", "path_plan", result)
        print(json.dumps(result, indent=2))

    elif args.command == "avoid":
        with open(args.grid_file) as f:
            grid = json.load(f)
        readings = simulate_range_sensors(grid, tuple(args.position), args.heading)
        decision = decide_avoidance_action(readings)
        log_navigation_event("robot_1", "obstacle_avoidance", {"readings": readings, "decision": decision})
        print(json.dumps({"sensor_readings": readings, "decision": decision}, indent=2))
