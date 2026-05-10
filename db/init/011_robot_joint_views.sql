-- Robot joint Metabase views.
-- robot_telemetry stores joints as arrays; these views flatten the arrays into
-- one row per joint so Metabase can chart usage without custom array SQL.

CREATE OR REPLACE VIEW metabase_robot_joint_samples AS
SELECT
    rt.id AS telemetry_id,
    rt.event_time,
    idx AS joint_index,
    COALESCE(rt.raw_msg->'names'->>(idx - 1), 'joint_' || idx::text) AS joint_name,
    rt.joint_pos_deg[idx] AS position_deg,
    rt.joint_vel[idx] AS velocity,
    NULLIF(rt.joint_torque[idx], 'NaN'::real) AS torque,
    NULLIF(rt.joint_current[idx], 'NaN'::real) AS motor_current,
    NULLIF(rt.joint_temp[idx], 'NaN'::real) AS motor_temp,
    rt.robot_state,
    rt.is_estop,
    rt.raw_msg->>'source' AS source,
    rt.raw_msg AS raw_msg
FROM robot_telemetry rt
CROSS JOIN LATERAL generate_subscripts(rt.joint_pos_deg, 1) AS idx;

CREATE OR REPLACE VIEW metabase_robot_joint_deltas AS
WITH samples AS (
    SELECT
        telemetry_id,
        event_time,
        joint_index,
        joint_name,
        position_deg,
        velocity,
        torque,
        motor_current,
        motor_temp,
        robot_state,
        is_estop,
        source
    FROM metabase_robot_joint_samples
    WHERE position_deg IS NOT NULL
),
deltas AS (
    SELECT
        samples.*,
        lag(position_deg) OVER (
            PARTITION BY joint_name
            ORDER BY event_time, telemetry_id
        ) AS previous_position_deg
    FROM samples
)
SELECT
    telemetry_id,
    event_time,
    joint_index,
    joint_name,
    position_deg,
    previous_position_deg,
    abs(position_deg - previous_position_deg) AS moved_deg,
    abs(velocity) AS abs_velocity,
    velocity,
    torque,
    motor_current,
    motor_temp,
    robot_state,
    is_estop,
    source
FROM deltas;

CREATE OR REPLACE VIEW metabase_robot_joint_usage_by_minute AS
SELECT
    date_trunc('minute', event_time) AS minute,
    joint_index,
    joint_name,
    count(*) AS sample_count,
    round(sum(COALESCE(moved_deg, 0.0))::numeric, 3) AS moved_deg_total,
    round(avg(abs_velocity)::numeric, 6) AS avg_abs_velocity,
    round(max(abs_velocity)::numeric, 6) AS max_abs_velocity,
    round(min(position_deg)::numeric, 3) AS min_position_deg,
    round(max(position_deg)::numeric, 3) AS max_position_deg,
    round((max(position_deg) - min(position_deg))::numeric, 3) AS position_range_deg
FROM metabase_robot_joint_deltas
GROUP BY date_trunc('minute', event_time), joint_index, joint_name;

CREATE OR REPLACE VIEW metabase_robot_joint_usage_summary AS
SELECT
    joint_index,
    joint_name,
    count(*) AS sample_count,
    min(event_time) AS first_time,
    max(event_time) AS last_time,
    round(sum(COALESCE(moved_deg, 0.0))::numeric, 3) AS moved_deg_total,
    round(avg(abs_velocity)::numeric, 6) AS avg_abs_velocity,
    round(max(abs_velocity)::numeric, 6) AS max_abs_velocity,
    round(min(position_deg)::numeric, 3) AS min_position_deg,
    round(max(position_deg)::numeric, 3) AS max_position_deg,
    round((max(position_deg) - min(position_deg))::numeric, 3) AS position_range_deg
FROM metabase_robot_joint_deltas
GROUP BY joint_index, joint_name;
