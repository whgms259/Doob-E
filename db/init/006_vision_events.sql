-- Vision detection snapshots from vision_node (YOLO output).
-- Source: /vision/detected_objects (VisionData)
-- Note: /vision/detected_objects publishes at YOLO FPS (default 5Hz).
-- We do NOT downsample here — every detection frame is logged.
-- If volume becomes a concern, add 1Hz downsample like robot_telemetry.

CREATE TABLE IF NOT EXISTS vision_events (
    id            bigserial   PRIMARY KEY,
    event_time    timestamptz NOT NULL DEFAULT now(),
    total_count   integer     NOT NULL,
    categories    text[],               -- ['bolt', 'nut', 'tool', ...] for fast GROUP BY
    objects       jsonb       NOT NULL  -- full VisionObject array (id, color, shape, name, coordinates)
);

CREATE INDEX IF NOT EXISTS vision_events_event_time_idx
    ON vision_events (event_time DESC);

CREATE INDEX IF NOT EXISTS vision_events_categories_idx
    ON vision_events USING gin (categories);
