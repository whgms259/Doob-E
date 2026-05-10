-- Metabase-friendly views.
-- These views flatten JSONB payloads into normal columns so charts and filters
-- work without writing JSON SQL in every Metabase question.

CREATE OR REPLACE VIEW metabase_vision_objects AS
SELECT
    ve.id AS vision_event_id,
    ve.event_time,
    ve.total_count AS frame_total_count,
    obj->>'id' AS object_id,
    obj->>'category' AS category,
    obj->>'color' AS color,
    obj->>'shape' AS shape,
    obj->>'name' AS object_name,
    obj->>'class_name' AS class_name,
    NULLIF(obj->>'confidence', '')::real AS confidence,
    NULLIF(obj->>'depth_mm', '')::real AS depth_mm,
    NULLIF(obj#>>'{pixel,x}', '')::real AS pixel_x,
    NULLIF(obj#>>'{pixel,y}', '')::real AS pixel_y,
    NULLIF(obj#>>'{coordinates,x}', '')::real AS camera_x_mm,
    NULLIF(obj#>>'{coordinates,y}', '')::real AS camera_y_mm,
    NULLIF(obj#>>'{coordinates,z}', '')::real AS camera_z_mm,
    obj->>'coordinate_frame' AS coordinate_frame,
    obj->>'coordinate_unit' AS coordinate_unit,
    obj AS object_payload
FROM vision_events ve
CROSS JOIN LATERAL jsonb_array_elements(ve.objects) AS obj;

CREATE OR REPLACE VIEW metabase_sort_tasks AS
SELECT
    ste.id AS sort_task_id,
    ste.event_time,
    ste.trace_id,
    ste.object_count AS stored_object_count,
    CASE
        WHEN jsonb_typeof(ste.payload#>'{vision,objects}') = 'array'
            THEN jsonb_array_length(ste.payload#>'{vision,objects}')
        WHEN jsonb_typeof(ste.payload->'objects') = 'array'
            THEN jsonb_array_length(ste.payload->'objects')
        WHEN jsonb_typeof(ste.payload->'objects_to_sort') = 'array'
            THEN jsonb_array_length(ste.payload->'objects_to_sort')
        ELSE ste.object_count
    END AS actual_object_count,
    ste.payload#>>'{command,raw_text}' AS raw_text,
    ste.payload#>>'{command,action}' AS action,
    ste.payload#>'{command,targets}' AS targets,
    ste.payload#>'{command,exclude}' AS exclude,
    ste.payload#>'{command,keep}' AS keep_rules,
    ste.payload#>'{snapshot}' AS snapshot,
    ste.payload AS payload
FROM sort_task_events ste;

CREATE OR REPLACE VIEW metabase_sort_task_objects AS
SELECT
    ste.id AS sort_task_id,
    ste.event_time,
    ste.trace_id,
    ste.payload#>>'{command,raw_text}' AS raw_text,
    obj->>'id' AS object_id,
    obj->>'category' AS category,
    obj->>'color' AS color,
    obj->>'shape' AS shape,
    obj->>'name' AS object_name,
    obj->>'class_name' AS class_name,
    obj->>'robot_base_error' AS robot_base_error,
    NULLIF(obj->>'confidence', '')::real AS confidence,
    NULLIF(obj#>>'{coordinates,x}', '')::real AS camera_x_mm,
    NULLIF(obj#>>'{coordinates,y}', '')::real AS camera_y_mm,
    NULLIF(obj#>>'{coordinates,z}', '')::real AS camera_z_mm,
    obj AS object_payload
FROM sort_task_events ste
CROSS JOIN LATERAL jsonb_array_elements(
    CASE
        WHEN jsonb_typeof(ste.payload#>'{vision,objects}') = 'array'
            THEN ste.payload#>'{vision,objects}'
        WHEN jsonb_typeof(ste.payload->'objects') = 'array'
            THEN ste.payload->'objects'
        WHEN jsonb_typeof(ste.payload->'objects_to_sort') = 'array'
            THEN ste.payload->'objects_to_sort'
        ELSE '[]'::jsonb
    END
) AS obj;

CREATE OR REPLACE VIEW metabase_robot_status_timeline AS
SELECT
    rse.id AS status_event_id,
    rse.event_time,
    rse.trace_id,
    rse.status,
    rse.phase,
    rse.payload->>'message' AS message,
    rse.payload->>'current_target_id' AS current_target_id,
    NULLIF(rse.payload#>>'{task_progress,current}', '')::integer AS progress_current,
    NULLIF(rse.payload#>>'{task_progress,total}', '')::integer AS progress_total,
    rse.payload AS payload
FROM robot_status_events rse;

CREATE OR REPLACE VIEW metabase_command_events AS
SELECT
    ie.id AS command_event_id,
    ie.event_time,
    ie.trace_id,
    ie.transcript,
    ie.intent,
    ie.target_label,
    ie.raw_msg->'targets' AS targets,
    ie.raw_msg->'exclude' AS exclude,
    ie.raw_msg->'keep' AS keep_rules,
    ie.raw_msg AS payload
FROM interaction_events ie;

CREATE OR REPLACE VIEW metabase_event_volume_by_minute AS
SELECT date_trunc('minute', event_time) AS minute, 'interaction_events' AS source, count(*) AS event_count
FROM interaction_events GROUP BY 1
UNION ALL
SELECT date_trunc('minute', event_time), 'wake_word_events', count(*)
FROM wake_word_events GROUP BY 1
UNION ALL
SELECT date_trunc('minute', event_time), 'vision_events', count(*)
FROM vision_events GROUP BY 1
UNION ALL
SELECT date_trunc('minute', event_time), 'sort_task_events', count(*)
FROM sort_task_events GROUP BY 1
UNION ALL
SELECT date_trunc('minute', event_time), 'robot_status_events', count(*)
FROM robot_status_events GROUP BY 1
UNION ALL
SELECT date_trunc('minute', event_time), 'robot_telemetry', count(*)
FROM robot_telemetry GROUP BY 1;
