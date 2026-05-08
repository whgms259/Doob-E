-- Sort task dispatches from target_selector_node (batch sort intent).
-- Source: /robot/sort_task (target_selector_node -> robot_sort_node)

CREATE TABLE IF NOT EXISTS sort_task_events (
    id            bigserial   PRIMARY KEY,
    event_time    timestamptz NOT NULL DEFAULT now(),
    trace_id      text,                 -- command_id from the originating Command
    object_count  integer,              -- how many objects this sort task carries
    payload       jsonb       NOT NULL  -- full task: objects, bin_destinations, keep_items, command
);

CREATE INDEX IF NOT EXISTS sort_task_events_event_time_idx
    ON sort_task_events (event_time DESC);

CREATE INDEX IF NOT EXISTS sort_task_events_trace_id_idx
    ON sort_task_events (trace_id);
