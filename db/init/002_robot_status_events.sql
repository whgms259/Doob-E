-- Robot lifecycle status timeseries.
-- One row per /robot/status message; payload kept as JSONB for flexibility.

CREATE TABLE IF NOT EXISTS robot_status_events (
    id              bigserial PRIMARY KEY,
    trace_id        text,
    event_time      timestamptz NOT NULL DEFAULT now(),
    status          text        NOT NULL,
    phase           text,
    current_task_id uuid,
    payload         jsonb       NOT NULL
);

CREATE INDEX IF NOT EXISTS robot_status_events_event_time_idx
    ON robot_status_events (event_time DESC);

CREATE INDEX IF NOT EXISTS robot_status_events_trace_id_idx
    ON robot_status_events (trace_id);

CREATE INDEX IF NOT EXISTS robot_status_events_status_time_idx
    ON robot_status_events (status, event_time DESC);
