-- Doosan robot errors from /dsr01/msg/robot_error (event-based, not periodic).
-- Source: dsr_msgs2/RobotError

CREATE TABLE IF NOT EXISTS robot_error_events (
    id            bigserial   PRIMARY KEY,
    event_time    timestamptz NOT NULL DEFAULT now(),
    code          integer,              -- error code (numeric)
    level         smallint,             -- severity (SysInfo / SysError / etc.)
    group_id      smallint,             -- subsystem (safety / motion / comm / ...)
    message       text,                 -- human-readable msg1
    raw_msg       jsonb
);

CREATE INDEX IF NOT EXISTS robot_error_events_event_time_idx
    ON robot_error_events (event_time DESC);

CREATE INDEX IF NOT EXISTS robot_error_events_code_idx
    ON robot_error_events (code);
