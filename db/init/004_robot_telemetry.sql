-- Robot blackbox telemetry — 1Hz downsampled snapshots of /dsr01/msg/robot_state.
-- Source: Doosan dsr_msgs2/RobotState (joints + TCP + state enum in one msg).
-- Field names match the Doosan ROS2 message exactly (current_posj, actual_jts, ...).
-- Storage estimate: ~86k rows/day at 1Hz; cheap on PostgreSQL with the index below.

CREATE TABLE IF NOT EXISTS robot_telemetry (
    id              bigserial   PRIMARY KEY,
    event_time      timestamptz NOT NULL DEFAULT now(),
    -- Joint state (6 values per array)
    joint_pos_deg   real[],                 -- current_posj [degree]
    joint_vel       real[],                 -- current_velj [deg/s]
    joint_torque    real[],                 -- actual_jts [Nm] — joint torque sensor
    joint_current   real[],                 -- actual_mc [A]   — motor current
    joint_temp      real[],                 -- actual_mt [°C]  — motor temperature
    -- TCP
    tcp_pos         real[],                 -- current_posx [mm, deg]
    tcp_vel         real[],                 -- current_velx (6-vector)
    -- State enum (Doosan robot_state: 0..16, see RobotState.msg)
    robot_state     smallint,
    is_estop        boolean    NOT NULL DEFAULT false,  -- derived: robot_state in (5,6,7,10,11)
    raw_msg         jsonb                                -- robot_state_str, actual_mode, etc.
);

CREATE INDEX IF NOT EXISTS robot_telemetry_event_time_idx
    ON robot_telemetry (event_time DESC);

CREATE INDEX IF NOT EXISTS robot_telemetry_estop_idx
    ON robot_telemetry (is_estop)
    WHERE is_estop = true;

CREATE INDEX IF NOT EXISTS robot_telemetry_state_idx
    ON robot_telemetry (robot_state);
