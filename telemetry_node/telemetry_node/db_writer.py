"""DBWriter — bounded-queue PostgreSQL writer for telemetry events.

Decouples ROS callbacks (must return in microseconds) from DB writes (can stall
for seconds). ROS callbacks call ``put()`` which only enqueues; a single
background worker thread drains the queue and issues batched INSERTs.

Failure policy:
- Queue full -> drop the new row, count dropped, log every 100th drop.
- DB unreachable -> retry the batch with exponential backoff. After all retries
  exhausted, log and discard. Disk spool is a Phase 2 addition.
"""
from __future__ import annotations

import logging
import queue
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import psycopg
from psycopg.types.json import Jsonb


logger = logging.getLogger(__name__)


# Tuning defaults — conservative for a small demo system.
QUEUE_MAXSIZE = 10_000
BATCH_SIZE = 50
BATCH_INTERVAL_S = 0.1
CONNECT_TIMEOUT_S = 5
# Sleeps between consecutive flush attempts. N entries => N+1 attempts.
RETRY_BACKOFF_S: Tuple[float, ...] = (0.5, 1.0, 2.0, 5.0, 10.0)


# Logical table -> INSERT SQL with named placeholders (psycopg %(name)s style).
# Add new tables here as Phase 2 expands the topic coverage.
INSERT_SQL: Dict[str, str] = {
    "interaction_events": """
        INSERT INTO interaction_events
            (trace_id, source_node, topic, audio_path, transcript,
             intent, target_label, latency_ms, success, error_code, raw_msg)
        VALUES
            (%(trace_id)s, %(source_node)s, %(topic)s, %(audio_path)s, %(transcript)s,
             %(intent)s, %(target_label)s, %(latency_ms)s, %(success)s, %(error_code)s, %(raw_msg)s)
    """,
    "robot_status_events": """
        INSERT INTO robot_status_events
            (trace_id, status, phase, current_task_id, payload)
        VALUES
            (%(trace_id)s, %(status)s, %(phase)s, %(current_task_id)s, %(payload)s)
    """,
    "robot_telemetry": """
        INSERT INTO robot_telemetry
            (joint_pos_deg, joint_vel, joint_torque, joint_current, joint_temp,
             tcp_pos, tcp_vel, robot_state, is_estop, raw_msg)
        VALUES
            (%(joint_pos_deg)s, %(joint_vel)s, %(joint_torque)s, %(joint_current)s, %(joint_temp)s,
             %(tcp_pos)s, %(tcp_vel)s, %(robot_state)s, %(is_estop)s, %(raw_msg)s)
    """,
    "wake_word_events": """
        INSERT INTO wake_word_events
            (wake_word, audio_path, duration_sec, raw_msg)
        VALUES
            (%(wake_word)s, %(audio_path)s, %(duration_sec)s, %(raw_msg)s)
    """,
    "vision_events": """
        INSERT INTO vision_events
            (total_count, categories, objects)
        VALUES
            (%(total_count)s, %(categories)s, %(objects)s)
    """,
    "target_candidate_events": """
        INSERT INTO target_candidate_events
            (trace_id, target_id, target_label, target_xyz, payload)
        VALUES
            (%(trace_id)s, %(target_id)s, %(target_label)s, %(target_xyz)s, %(payload)s)
    """,
    "sort_task_events": """
        INSERT INTO sort_task_events
            (trace_id, object_count, payload)
        VALUES
            (%(trace_id)s, %(object_count)s, %(payload)s)
    """,
    "robot_error_events": """
        INSERT INTO robot_error_events
            (code, level, group_id, message, raw_msg)
        VALUES
            (%(code)s, %(level)s, %(group_id)s, %(message)s, %(raw_msg)s)
    """,
    "robot_rt_telemetry_events": """
        INSERT INTO robot_rt_telemetry_events
            (metric_name, topic, values, raw_msg)
        VALUES
            (%(metric_name)s, %(topic)s, %(values)s, %(raw_msg)s)
    """,
}

# Columns that must be wrapped as Jsonb so psycopg encodes them as JSONB.
JSONB_COLUMNS: Dict[str, Tuple[str, ...]] = {
    "interaction_events": ("raw_msg",),
    "robot_status_events": ("payload",),
    "robot_telemetry": ("raw_msg",),
    "wake_word_events": ("raw_msg",),
    "vision_events": ("objects",),
    "target_candidate_events": ("payload",),
    "sort_task_events": ("payload",),
    "robot_error_events": ("raw_msg",),
    "robot_rt_telemetry_events": ("raw_msg",),
}


class DBWriter:
    def __init__(
        self,
        dsn: str,
        *,
        maxsize: int = QUEUE_MAXSIZE,
        batch_size: int = BATCH_SIZE,
        batch_interval_s: float = BATCH_INTERVAL_S,
    ) -> None:
        self.dsn = dsn
        self.batch_size = batch_size
        self.batch_interval_s = batch_interval_s
        self._queue: "queue.Queue[Tuple[str, Dict[str, Any]]]" = queue.Queue(maxsize=maxsize)
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._dropped_count = 0
        self._dropped_lock = threading.Lock()

    # ---- public API ------------------------------------------------------

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="db_writer")
        self._thread.start()
        logger.info("DBWriter started (queue maxsize=%d, batch=%d)", self._queue.maxsize, self.batch_size)

    def put(self, table: str, row: Dict[str, Any]) -> bool:
        """Enqueue a row. Returns False if the queue is full (row dropped)."""
        if table not in INSERT_SQL:
            raise ValueError(f"Unknown telemetry table: {table}")
        prepared = self._prepare_row(table, row)
        try:
            self._queue.put_nowait((table, prepared))
            return True
        except queue.Full:
            with self._dropped_lock:
                self._dropped_count += 1
                count = self._dropped_count
            if count <= 5 or count % 100 == 0:
                logger.warning("DBWriter queue full; total dropped=%d", count)
            return False

    def close(self, timeout: float = 5.0) -> None:
        """Stop the worker, draining whatever fits before timeout.

        If the worker doesn't exit in time (e.g. mid-retry sleep or connect),
        we keep the thread reference and log a warning so the leak is visible.
        """
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout)
            if self._thread.is_alive():
                logger.warning(
                    "DBWriter worker did not stop within %.1fs; thread leaked", timeout
                )
            else:
                self._thread = None
        logger.info("DBWriter closed (dropped_total=%d)", self._dropped_count)

    @property
    def pending(self) -> int:
        return self._queue.qsize()

    @property
    def dropped_total(self) -> int:
        return self._dropped_count

    # ---- internals -------------------------------------------------------

    def _prepare_row(self, table: str, row: Dict[str, Any]) -> Dict[str, Any]:
        """Wrap JSONB columns so psycopg encodes them correctly."""
        prepared = dict(row)
        for col in JSONB_COLUMNS.get(table, ()):
            if col in prepared and not isinstance(prepared[col], Jsonb):
                prepared[col] = Jsonb(prepared[col])
        return prepared

    def _run(self) -> None:
        while not self._stop.is_set() or not self._queue.empty():
            batch = self._collect_batch()
            if batch:
                self._flush_batch(batch)
            elif self._stop.is_set():
                break

    def _collect_batch(self) -> List[Tuple[str, Dict[str, Any]]]:
        batch: List[Tuple[str, Dict[str, Any]]] = []
        deadline = time.monotonic() + self.batch_interval_s
        while len(batch) < self.batch_size:
            remaining = deadline - time.monotonic()
            timeout = remaining if remaining > 0 else 0.001
            try:
                batch.append(self._queue.get(timeout=timeout))
            except queue.Empty:
                break
        return batch

    def _flush_batch(self, batch: List[Tuple[str, Dict[str, Any]]]) -> None:
        grouped: Dict[str, List[Dict[str, Any]]] = {}
        for table, row in batch:
            grouped.setdefault(table, []).append(row)

        # N backoffs => N+1 attempts. Sleep happens between attempts.
        max_attempts = len(RETRY_BACKOFF_S) + 1
        for attempt in range(max_attempts):
            try:
                with psycopg.connect(self.dsn, connect_timeout=CONNECT_TIMEOUT_S) as conn:
                    with conn.cursor() as cur:
                        for table, rows in grouped.items():
                            cur.executemany(INSERT_SQL[table], rows)
                    conn.commit()
                return
            except psycopg.Error as exc:
                logger.warning(
                    "DBWriter batch insert failed (attempt %d/%d): %s",
                    attempt + 1, max_attempts, exc,
                )
                if attempt < len(RETRY_BACKOFF_S):
                    time.sleep(RETRY_BACKOFF_S[attempt])

        logger.error(
            "DBWriter dropped %d rows after %d attempts (Phase 2: add disk spool)",
            len(batch), max_attempts,
        )
