-- Voice command + STT + GPT-4o parse + downstream outcome.
-- One row per /system/command event published by stt_node.

CREATE TABLE IF NOT EXISTS interaction_events (
    id              uuid PRIMARY KEY DEFAULT gen_random_uuid(),
    trace_id        text        NOT NULL,
    event_time      timestamptz NOT NULL DEFAULT now(),
    source_node     text        NOT NULL,
    topic           text        NOT NULL,
    audio_path      text,
    transcript      text,
    intent          text,
    target_label    text,
    latency_ms      integer,
    success         boolean,
    error_code      text,
    raw_msg         jsonb       NOT NULL
);

CREATE INDEX IF NOT EXISTS interaction_events_event_time_idx
    ON interaction_events (event_time DESC);

CREATE INDEX IF NOT EXISTS interaction_events_trace_id_idx
    ON interaction_events (trace_id);

CREATE INDEX IF NOT EXISTS interaction_events_target_label_idx
    ON interaction_events (target_label);
