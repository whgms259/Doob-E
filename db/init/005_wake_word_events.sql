-- Wake word detection events from wake_word_node.
-- Source: /voice/wake_word (WakeWordEvent)

CREATE TABLE IF NOT EXISTS wake_word_events (
    id            bigserial   PRIMARY KEY,
    event_time    timestamptz NOT NULL DEFAULT now(),
    wake_word     text,                 -- "두비" | "두비야"
    audio_path    text,                 -- /tmp/doobe_wake_*.wav (deleted after STT)
    duration_sec  real,
    raw_msg       jsonb
);

CREATE INDEX IF NOT EXISTS wake_word_events_event_time_idx
    ON wake_word_events (event_time DESC);
