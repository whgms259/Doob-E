-- Target candidate selections from target_selector_node (single-pick intent).
-- Source: /robot/target_candidate (target_selector_node -> robot_action_node)

CREATE TABLE IF NOT EXISTS target_candidate_events (
    id            bigserial   PRIMARY KEY,
    event_time    timestamptz NOT NULL DEFAULT now(),
    trace_id      text,                 -- ties back to /system/command
    target_id     text,
    target_label  text,                 -- e.g. 'red bolt', 'B_R_N'
    target_xyz    real[],               -- camera or base coordinates
    payload       jsonb       NOT NULL
);

CREATE INDEX IF NOT EXISTS target_candidate_events_event_time_idx
    ON target_candidate_events (event_time DESC);

CREATE INDEX IF NOT EXISTS target_candidate_events_trace_id_idx
    ON target_candidate_events (trace_id);
