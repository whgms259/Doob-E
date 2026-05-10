-- Optional Doosan real-time telemetry streams from /rt_topic/*.
-- These topics are published only when dsr_controller2 has use_rt_topic_pub=true.
-- The telemetry_node subscribes passively, downsamples to 1 Hz, and stores one
-- row per metric sample. This keeps temperature/torque logging separate from
-- robot_telemetry position snapshots, so missing RT topics never break the
-- existing joint-state dashboard.

CREATE TABLE IF NOT EXISTS robot_rt_telemetry_events (
    id              bigserial   PRIMARY KEY,
    event_time      timestamptz NOT NULL DEFAULT now(),
    metric_name     text        NOT NULL,       -- joint_temperature / actual_joint_torque / actual_motor_torque
    topic           text        NOT NULL,       -- /rt_topic/<metric_name>
    values          real[]      NOT NULL,       -- 6 joint values when available
    raw_msg         jsonb
);

CREATE INDEX IF NOT EXISTS robot_rt_telemetry_events_event_time_idx
    ON robot_rt_telemetry_events (event_time DESC);

CREATE INDEX IF NOT EXISTS robot_rt_telemetry_events_metric_time_idx
    ON robot_rt_telemetry_events (metric_name, event_time DESC);

CREATE OR REPLACE VIEW metabase_robot_rt_samples AS
SELECT
    event.id AS rt_event_id,
    event.event_time,
    event.metric_name,
    event.topic,
    idx AS joint_index,
    'joint_' || idx::text AS joint_name,
    event.values[idx] AS value,
    CASE event.metric_name
        WHEN 'joint_temperature' THEN 'celsius'
        WHEN 'actual_joint_torque' THEN 'newton_meter'
        WHEN 'actual_motor_torque' THEN 'newton_meter'
        ELSE 'unknown'
    END AS unit,
    event.raw_msg
FROM robot_rt_telemetry_events event
CROSS JOIN LATERAL generate_subscripts(event.values, 1) AS idx;

CREATE OR REPLACE VIEW metabase_robot_rt_latest AS
SELECT DISTINCT ON (metric_name, joint_index)
    metric_name,
    joint_index,
    joint_name,
    value,
    unit,
    event_time
FROM metabase_robot_rt_samples
ORDER BY metric_name, joint_index, event_time DESC;

CREATE OR REPLACE VIEW metabase_robot_rt_summary_by_minute AS
SELECT
    date_trunc('minute', event_time) AS minute,
    metric_name,
    joint_index,
    joint_name,
    unit,
    count(*) AS sample_count,
    round(avg(value)::numeric, 3) AS avg_value,
    round(max(value)::numeric, 3) AS max_value,
    round(min(value)::numeric, 3) AS min_value
FROM metabase_robot_rt_samples
GROUP BY date_trunc('minute', event_time), metric_name, joint_index, joint_name, unit;
