-- Use Korean local time for PostgreSQL sessions.
-- event_time columns remain timestamptz, so the stored instant is safe; this
-- only changes how PostgreSQL and dashboard clients display/truncate time.

ALTER DATABASE doobe SET timezone TO 'Asia/Seoul';
ALTER ROLE doobe SET timezone TO 'Asia/Seoul';
