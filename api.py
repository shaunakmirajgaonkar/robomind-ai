"""
RoboMind AI — FastAPI service + professional HUD dashboard
Run with: uvicorn api:app --reload --port 8012
Then open http://localhost:8012 in your browser.
"""

import json
from datetime import datetime
from typing import List, Optional

from fastapi import FastAPI, HTTPException
from fastapi.responses import HTMLResponse
from pydantic import BaseModel
import psycopg2
import psycopg2.extras

from robot_engine import (
    DB_CONFIG, plan_path_astar, simulate_range_sensors,
    decide_avoidance_action, fuse_position_estimates, log_navigation_event,
)

app = FastAPI(title="RoboMind AI - Robotics Vision & Navigation API", version="1.0")


def get_conn():
    return psycopg2.connect(**DB_CONFIG, cursor_factory=psycopg2.extras.RealDictCursor)


@app.get("/health")
def health():
    return {"status": "ok", "time": datetime.now().isoformat()}


class PlanRequest(BaseModel):
    robot_id: str
    grid: List[List[int]]
    start: List[int]
    goal: List[int]


@app.post("/api/plan")
def api_plan(req: PlanRequest):
    result = plan_path_astar(req.grid, tuple(req.start), tuple(req.goal))
    log_navigation_event(req.robot_id, "path_plan", result)
    return result


class AvoidRequest(BaseModel):
    robot_id: str
    grid: List[List[int]]
    position: List[int]
    heading_deg: float = 0.0
    safe_distance: int = 2


@app.post("/api/avoid")
def api_avoid(req: AvoidRequest):
    readings = simulate_range_sensors(req.grid, tuple(req.position), req.heading_deg)
    decision = decide_avoidance_action(readings, req.safe_distance)
    log_navigation_event(req.robot_id, "obstacle_avoidance", {"readings": readings, "decision": decision})
    return {"sensor_readings": readings, "decision": decision}


class FuseRequest(BaseModel):
    robot_id: str
    estimates: List[dict]


@app.post("/api/fuse")
def api_fuse(req: FuseRequest):
    result = fuse_position_estimates(req.estimates)
    log_navigation_event(req.robot_id, "sensor_fusion", result)
    return result


@app.get("/api/summary")
def api_summary():
    try:
        conn = get_conn()
        cur = conn.cursor()
        cur.execute("SELECT * FROM navigation_summary")
        row = cur.fetchone()
        cur.close()
        conn.close()
    except Exception as e:
        raise HTTPException(status_code=500, detail=f"DB error: {e}")
    return row or {}


@app.get("/api/events")
def api_events(limit: int = 20):
    try:
        conn = get_conn()
        cur = conn.cursor()
        cur.execute("SELECT * FROM navigation_events ORDER BY timestamp DESC LIMIT %s", (limit,))
        rows = cur.fetchall()
        cur.close()
        conn.close()
    except Exception as e:
        raise HTTPException(status_code=500, detail=f"DB error: {e}")
    return {"events": rows}


DASHBOARD_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>RoboMind AI — Navigation HUD</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link href="https://fonts.googleapis.com/css2?family=Rajdhani:wght@500;600;700&family=JetBrains+Mono:wght@400;500&display=swap" rel="stylesheet">
<style>
  :root {
    --void: #06090c; --panel: #0d1418; --line: #1a3a3a;
    --hud: #00e5c7; --hud-dim: #0a8f7f; --warn: #ffb020; --danger: #ff4d4d;
    --text: #d4f5f0; --muted: #587873;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; background: var(--void); color: var(--text);
    font-family: 'Rajdhani', sans-serif;
  }
  .mono { font-family: 'JetBrains Mono', monospace; }

  header {
    padding: 22px 40px; border-bottom: 1px solid var(--line);
    display: flex; justify-content: space-between; align-items: center;
  }
  header h1 { margin: 0; font-size: 24px; font-weight: 700; letter-spacing: 2px; color: var(--hud); text-transform: uppercase; }
  header .sub { font-size: 11px; color: var(--muted); letter-spacing: 2px; text-transform: uppercase; margin-top: 3px; }
  .status-chip { display: flex; align-items: center; gap: 8px; border: 1px solid var(--hud-dim); padding: 6px 16px; border-radius: 3px; font-size: 11px; letter-spacing: 1.5px; text-transform: uppercase; color: var(--hud); }
  .status-dot { width: 7px; height: 7px; background: var(--hud); box-shadow: 0 0 8px var(--hud); animation: blink 1.6s infinite; }
  @keyframes blink { 0%,100% { opacity: 1; } 50% { opacity: 0.3; } }

  main { padding: 28px 40px 60px; max-width: 1300px; margin: 0 auto; }

  .telemetry-row { display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr)); gap: 12px; margin-bottom: 24px; }
  .telemetry { background: var(--panel); border: 1px solid var(--line); border-radius: 4px; padding: 14px 18px; }
  .telemetry .label { font-size: 10px; letter-spacing: 1.5px; text-transform: uppercase; color: var(--muted); margin-bottom: 5px; }
  .telemetry .value { font-family: 'JetBrains Mono', monospace; font-size: 24px; color: var(--hud); }

  .panel { background: var(--panel); border: 1px solid var(--line); border-radius: 4px; padding: 22px 26px; margin-bottom: 20px; }
  .panel h2 { margin: 0 0 16px; font-size: 15px; color: var(--hud); font-weight: 600; letter-spacing: 1.5px; text-transform: uppercase; }
  .panel h2::before { content: "// "; color: var(--hud-dim); }

  .field-row { display: flex; gap: 12px; margin-bottom: 12px; flex-wrap: wrap; align-items: flex-end; }
  .field { display: flex; flex-direction: column; gap: 4px; flex: 1; min-width: 130px; }
  .field label { font-size: 10px; letter-spacing: 1px; text-transform: uppercase; color: var(--muted); }
  .field input, .field textarea { padding: 8px 11px; border: 1px solid var(--line); border-radius: 3px; font-size: 13px; background: #060b0d; color: var(--text); font-family: 'JetBrains Mono', monospace; }
  .field input:focus, .field textarea:focus { outline: 1px solid var(--hud); }
  .field textarea { resize: vertical; min-height: 60px; }

  .btn { background: var(--hud); color: #04120f; border: none; padding: 9px 22px; border-radius: 3px; font-weight: 700; cursor: pointer; font-family: 'Rajdhani', sans-serif; letter-spacing: 1px; text-transform: uppercase; font-size: 13px; }
  .btn:hover { background: #33ffe0; }

  #plan-status, #avoid-status, #fuse-status { margin-top: 10px; font-size: 13px; }
  .ok { color: var(--hud); } .err { color: var(--danger); }

  .grid-viz { display: inline-grid; gap: 1px; background: var(--line); border: 1px solid var(--line); margin-top: 12px; }
  .cell { width: 18px; height: 18px; background: #060b0d; }
  .cell.obstacle { background: #3a1a1a; }
  .cell.path { background: var(--hud); }
  .cell.start { background: var(--warn); }
  .cell.goal { background: var(--danger); }

  .decision-box { background: #060b0d; border: 1px solid var(--line); border-radius: 4px; padding: 14px 16px; margin-top: 12px; }
  .decision-action { font-size: 18px; font-weight: 700; letter-spacing: 1px; text-transform: uppercase; color: var(--hud); }
  .decision-reason { font-size: 12.5px; color: var(--muted); margin-top: 4px; }

  table { width: 100%; border-collapse: collapse; font-size: 12.5px; }
  th { text-align: left; padding: 7px 9px; color: var(--muted); font-weight: 600; font-size: 10px; text-transform: uppercase; letter-spacing: 0.5px; border-bottom: 1px solid var(--line); }
  td { padding: 8px 9px; border-bottom: 1px solid var(--line); font-family: 'JetBrains Mono', monospace; font-size: 12px; }
  .empty { color: var(--muted); font-style: italic; padding: 14px 0; font-family: 'Rajdhani', sans-serif; }

  footer { text-align: center; color: var(--muted); font-size: 11px; padding: 20px; letter-spacing: 0.5px; }
</style>
</head>
<body>
<header>
  <div>
    <h1>◈ RoboMind AI</h1>
    <div class="sub">Navigation &amp; Perception HUD</div>
  </div>
  <div class="status-chip"><span class="status-dot"></span> Local Compute Online</div>
</header>
<main>
  <div class="telemetry-row" id="stats"></div>

  <div class="panel">
    <h2>Path Planner (A*)</h2>
    <form id="plan-form">
      <div class="field-row">
        <div class="field"><label>Robot ID</label><input id="p-robot-id" type="text" value="robot_1" required /></div>
        <div class="field"><label>Start (row,col)</label><input id="p-start" type="text" value="0,0" required /></div>
        <div class="field"><label>Goal (row,col)</label><input id="p-goal" type="text" value="7,7" required /></div>
      </div>
      <div class="field">
        <label>Grid (JSON 2D array — 0=free, 1=obstacle)</label>
        <textarea id="p-grid" rows="4">[[0,0,0,0,0,0,0,0],[0,1,1,1,1,1,1,0],[0,1,0,0,0,0,1,0],[0,1,0,1,1,0,1,0],[0,1,0,1,1,0,1,0],[0,1,0,0,0,0,1,0],[0,1,1,1,1,1,1,0],[0,0,0,0,0,0,0,0]]</textarea>
      </div>
      <button type="submit" class="btn" style="margin-top:10px;">Compute Path</button>
    </form>
    <div id="plan-status"></div>
    <div id="plan-result"></div>
  </div>

  <div class="panel">
    <h2>Obstacle Avoidance</h2>
    <form id="avoid-form">
      <div class="field-row">
        <div class="field"><label>Robot ID</label><input id="a-robot-id" type="text" value="robot_1" required /></div>
        <div class="field"><label>Position (row,col)</label><input id="a-position" type="text" value="7,4" required /></div>
        <div class="field"><label>Heading (deg)</label><input id="a-heading" type="number" value="0" required /></div>
        <div class="field"><label>Safe Distance</label><input id="a-safe" type="number" value="2" required /></div>
      </div>
      <button type="submit" class="btn">Scan &amp; Decide</button>
    </form>
    <div id="avoid-status"></div>
    <div id="avoid-result"></div>
  </div>

  <div class="panel">
    <h2>Sensor Fusion</h2>
    <form id="fuse-form">
      <div class="field-row">
        <div class="field"><label>Robot ID</label><input id="f-robot-id" type="text" value="robot_1" required /></div>
        <div class="field" style="flex:2;">
          <label>Estimates (JSON list of {"x","y","confidence"})</label>
          <input id="f-estimates" type="text" value='[{"x":10,"y":10,"confidence":0.8},{"x":12,"y":9,"confidence":0.2}]' required />
        </div>
      </div>
      <button type="submit" class="btn">Fuse</button>
    </form>
    <div id="fuse-status"></div>
    <div id="fuse-result"></div>
  </div>

  <div class="panel">
    <h2>Event Log</h2>
    <table>
      <thead><tr><th>Robot</th><th>Event</th><th>Timestamp</th></tr></thead>
      <tbody id="events-body"><tr><td colspan="3" class="empty">Loading…</td></tr></tbody>
    </table>
  </div>
</main>
<footer>RoboMind AI &mdash; educational/engineering project. Decision-making algorithms run entirely on your own machine (no ROS2/Isaac Sim/hardware required for this demo).</footer>

<script>
function renderGrid(grid, path, start, goal) {
  const pathSet = new Set((path || []).map(([r,c]) => `${r},${c}`));
  let html = `<div class="grid-viz" style="grid-template-columns: repeat(${grid[0].length}, 18px);">`;
  for (let r = 0; r < grid.length; r++) {
    for (let c = 0; c < grid[0].length; c++) {
      let cls = grid[r][c] === 1 ? 'obstacle' : (pathSet.has(`${r},${c}`) ? 'path' : '');
      if (r === start[0] && c === start[1]) cls = 'start';
      if (r === goal[0] && c === goal[1]) cls = 'goal';
      html += `<div class="cell ${cls}"></div>`;
    }
  }
  html += `</div>`;
  return html;
}

async function loadDashboard() {
  const statsEl = document.getElementById('stats');
  const bodyEl = document.getElementById('events-body');
  try {
    const s = await (await fetch('/api/summary')).json();
    statsEl.innerHTML = `
      <div class="telemetry"><div class="label">Robots</div><div class="value">${s.total_robots ?? 0}</div></div>
      <div class="telemetry"><div class="label">Paths Planned</div><div class="value">${s.total_paths_planned ?? 0}</div></div>
      <div class="telemetry"><div class="label">Avoidance Events</div><div class="value">${s.total_avoidance_events ?? 0}</div></div>
      <div class="telemetry"><div class="label">Stops</div><div class="value">${s.total_stops ?? 0}</div></div>
    `;
  } catch (e) { statsEl.innerHTML = `<div class="empty">Could not reach the API.</div>`; }

  try {
    const data = await (await fetch('/api/events?limit=15')).json();
    const rows = data.events || [];
    if (rows.length === 0) {
      bodyEl.innerHTML = `<tr><td colspan="3" class="empty">No events logged yet.</td></tr>`;
      return;
    }
    bodyEl.innerHTML = rows.map(r => `<tr>
        <td>${r.robot_id}</td><td>${r.event_type}</td><td>${new Date(r.timestamp).toLocaleString()}</td>
      </tr>`).join('');
  } catch (e) { bodyEl.innerHTML = `<tr><td colspan="3" class="empty">Could not reach the API.</td></tr>`; }
}

document.getElementById('plan-form').addEventListener('submit', async (e) => {
  e.preventDefault();
  const statusEl = document.getElementById('plan-status');
  const resultEl = document.getElementById('plan-result');
  try {
    const grid = JSON.parse(document.getElementById('p-grid').value);
    const start = document.getElementById('p-start').value.split(',').map(Number);
    const goal = document.getElementById('p-goal').value.split(',').map(Number);
    const payload = { robot_id: document.getElementById('p-robot-id').value, grid, start, goal };

    statusEl.className = ''; statusEl.textContent = 'Computing…';
    const res = await fetch('/api/plan', { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(payload) });
    const data = await res.json();
    if (!res.ok) { statusEl.className = 'err'; statusEl.textContent = 'Error: ' + (data.detail || 'unknown'); return; }

    if (data.path_found) {
      statusEl.className = 'ok';
      statusEl.textContent = `Path found — ${data.path_length} steps, ${data.nodes_explored} nodes explored.`;
    } else {
      statusEl.className = 'err';
      statusEl.textContent = `No path: ${data.reason}`;
    }
    resultEl.innerHTML = renderGrid(grid, data.path, start, goal);
    loadDashboard();
  } catch (err) { statusEl.className = 'err'; statusEl.textContent = 'Error: ' + err.message; }
});

document.getElementById('avoid-form').addEventListener('submit', async (e) => {
  e.preventDefault();
  const statusEl = document.getElementById('avoid-status');
  const resultEl = document.getElementById('avoid-result');
  try {
    const grid = JSON.parse(document.getElementById('p-grid').value);
    const position = document.getElementById('a-position').value.split(',').map(Number);
    const payload = {
      robot_id: document.getElementById('a-robot-id').value, grid, position,
      heading_deg: parseFloat(document.getElementById('a-heading').value),
      safe_distance: parseInt(document.getElementById('a-safe').value),
    };

    statusEl.className = ''; statusEl.textContent = 'Scanning…';
    const res = await fetch('/api/avoid', { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(payload) });
    const data = await res.json();
    if (!res.ok) { statusEl.className = 'err'; statusEl.textContent = 'Error: ' + (data.detail || 'unknown'); return; }

    statusEl.className = 'ok'; statusEl.textContent = 'Scan complete.';
    resultEl.innerHTML = `<div class="decision-box">
      <div class="decision-action">${data.decision.action}</div>
      <div class="decision-reason">${data.decision.reason}</div>
    </div>`;
    loadDashboard();
  } catch (err) { statusEl.className = 'err'; statusEl.textContent = 'Error: ' + err.message; }
});

document.getElementById('fuse-form').addEventListener('submit', async (e) => {
  e.preventDefault();
  const statusEl = document.getElementById('fuse-status');
  const resultEl = document.getElementById('fuse-result');
  try {
    const estimates = JSON.parse(document.getElementById('f-estimates').value);
    const payload = { robot_id: document.getElementById('f-robot-id').value, estimates };

    statusEl.className = ''; statusEl.textContent = 'Fusing…';
    const res = await fetch('/api/fuse', { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(payload) });
    const data = await res.json();
    if (!res.ok) { statusEl.className = 'err'; statusEl.textContent = 'Error: ' + (data.detail || 'unknown'); return; }

    statusEl.className = 'ok'; statusEl.textContent = `Fused position: (${data.x}, ${data.y}) via ${data.method}`;
    resultEl.innerHTML = `<div class="decision-box"><div class="decision-reason">Sources: ${data.num_sources} — deviations: ${JSON.stringify(data.deviations)}</div></div>`;
    loadDashboard();
  } catch (err) { statusEl.className = 'err'; statusEl.textContent = 'Error: ' + err.message; }
});

loadDashboard();
setInterval(loadDashboard, 15000);
</script>
</body>
</html>
"""


@app.get("/", response_class=HTMLResponse)
def dashboard():
    return DASHBOARD_HTML
