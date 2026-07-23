-- RoboMind AI — Robotics Vision & Navigation Schema

CREATE TABLE IF NOT EXISTS navigation_events (
    id SERIAL PRIMARY KEY,
    robot_id VARCHAR(50) NOT NULL,
    event_type VARCHAR(50) NOT NULL,
    details JSONB,
    timestamp TIMESTAMP NOT NULL DEFAULT NOW()
);

CREATE INDEX IF NOT EXISTS idx_nav_events_robot ON navigation_events (robot_id, timestamp);
CREATE INDEX IF NOT EXISTS idx_nav_events_type ON navigation_events (event_type);

CREATE OR REPLACE VIEW navigation_summary AS
SELECT
    COUNT(DISTINCT robot_id) AS total_robots,
    COUNT(*) FILTER (WHERE event_type = 'path_plan') AS total_paths_planned,
    COUNT(*) FILTER (WHERE event_type = 'obstacle_avoidance') AS total_avoidance_events,
    COUNT(*) FILTER (WHERE event_type = 'obstacle_avoidance' AND details->>'decision' LIKE '%stop%') AS total_stops
FROM navigation_events;

CREATE OR REPLACE VIEW recent_events AS
SELECT robot_id, event_type, details, timestamp
FROM navigation_events
ORDER BY timestamp DESC
LIMIT 50;
