# Destination DB Mapping

This document summarizes how `robot_sort_node.py` maps detected objects to drop positions.

## Purpose

The robot does not hard-code box positions in the motion code.
Instead, it builds an `item_label` from the detected object and looks up the matching drop pose from a PostgreSQL telemetry database.

```text
/robot/sort_task
-> object category/color/shape/name
-> item_label
-> PostgreSQL bin_positions row
-> robot drop_pose
```

## SQL Source

**Database**: PostgreSQL 16 (Docker, `127.0.0.1:5432`)
**Table**: `bin_positions`
**Connection URL** (env `DOOBE_DB_URL`, default):

```text
postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe
```

**Schema** (see `db/init/003_bin_positions.sql`):

```sql
CREATE TABLE bin_positions (
    item_label  text PRIMARY KEY,
    x, y, z, a, b, c  real NOT NULL,
    updated_at  timestamptz NOT NULL DEFAULT now()
);
```

The table is seeded from `db/init/003_bin_positions.sql` on first `docker compose up`. To change a drop pose, update the row via adminer (http://localhost:8081) or `psql`.

## Runtime Code

Relevant file:

```text
robot_web/robot_sort_node.py
```

Destination loading:

```python
self.bin_positions, source = load_bin_positions()
```

SQL read:

```python
with psycopg.connect(DOOBE_DB_URL, connect_timeout=5) as conn:
    with conn.cursor() as cur:
        cur.execute(
            "SELECT item_label, x, y, z, a, b, c FROM bin_positions ORDER BY item_label"
        )
        rows = cur.fetchall()
```

Drop pose lookup:

```python
item_label = build_item_label(obj)
drop_pose = self.bin_positions.get(item_label)
```

## Item Label Rules

### Color Codes

| Object color | Code |
|---|---|
| red | R |
| blue | B |
| green | G |

Yellow is not currently mapped in `robot_sort_node.py`.

### Nut Shape Codes

| Nut shape | Code |
|---|---|
| square | R |
| hexagon | H |
| cross | C |

Triangle is not currently mapped in `robot_sort_node.py`.

### Category Codes

| Category | Code |
|---|---|
| nut | N |
| bolt | B |

For bolts, the middle code is fixed as `Z`.

## Supported Nut Labels

| Object | item_label |
|---|---|
| red square nut | R_R_N |
| red hexagon nut | R_H_N |
| red cross nut | R_C_N |
| blue square nut | B_R_N |
| blue hexagon nut | B_H_N |
| blue cross nut | B_C_N |
| green square nut | G_R_N |
| green hexagon nut | G_H_N |
| green cross nut | G_C_N |

## Supported Bolt Labels

| Object | item_label |
|---|---|
| red bolt | R_Z_B |
| blue bolt | B_Z_B |
| green bolt | G_Z_B |

Bolt shape is ignored by the current mapping.

## Supported Tool Labels

| Tool name from vision | item_label |
|---|---|
| hammer | H |
| box_end | B |
| box-end | B |
| box_end_wrench | B |
| wrench | B |
| monkey | M |
| monkey_wrench | M |
| plier | P |
| pliers | P |
| driver | D |
| screwdriver | D |

## Expected Pose Format

Each row in `bin_positions` resolves to a 6-value robot pose:

```python
[x, y, z, a, b, c]
```

This becomes `drop_pose`.

## Local JSON Alternative

PostgreSQL can be bypassed for offline / debugging use with `ROBOT_BIN_POSITIONS_JSON`.

```bash
ROBOT_BIN_POSITIONS_JSON=/path/to/bin_positions.json python3 robot_sort_node.py
```

Accepted JSON dictionary format:

```json
{
  "R_R_N": [313.76, -435.84, 323.79, 128.51, 175.2, 132.7],
  "R_H_N": [313.78, -499.58, 323.78, 128.53, 175.19, 132.71]
}
```

Accepted JSON list format:

```json
[
  {
    "item": "R_R_N",
    "x": 313.76,
    "y": -435.84,
    "z": 323.79,
    "a": 128.51,
    "b": 175.2,
    "c": 132.7
  }
]
```

## Success Log

When SQL is reachable, `robot_sort_node.py` prints:

```text
Loaded bin positions from sql:postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe: ['B', 'B_C_N', 'B_H_N', 'B_R_N', 'B_Z_B', 'D', 'G_C_N', ...]
```

During execution:

```text
Plan 1/2: blue_square_nut_001 B_R_N
Drop pose: [225.53, -434.34, 323.74, 128.51, 175.19, 132.7]
```

`Drop pose` is the destination pose loaded from the DB.

## Common Failure Cases

### Database unreachable

```text
Bin positions unavailable: OperationalError: connection to server at "127.0.0.1" ... refused
```

Fix: ensure the Docker stack is running.

```bash
cd ~/doobE && docker compose up -d
```

### Empty table

```text
Bin positions unavailable: bin_positions table is empty
```

Fix: re-seed the table.

```bash
docker compose down -v && docker compose up -d
```

(Or insert rows manually via adminer / `psql`.)

### Missing psycopg

```text
Bin positions unavailable: No module named 'psycopg'
```

Fix:

```bash
pip3 install --user 'psycopg[binary]'
```

### Object label cannot be built

```text
Skipping <object_id>: label_mapping_failed
```

Meaning: the detected object does not have a supported color/shape/category/name combination. See "Item Label Rules" above.

### Destination not found

```text
Skipping <object_id>: bin_not_found:<item_label>
```

Meaning: the object was recognized, but the `bin_positions` table has no row for that label. Add the row via adminer.

## Migration Note (Phase 1.5b, 2026-05-08)

This table was migrated from Firebase Realtime Database (`factory_operations/prosess1` path on `bingsu-robot-8ee64`). Firebase support was removed entirely from `robot_sort_node.py`; the seed in `db/init/003_bin_positions.sql` carries the 17 production labels (12 nut/bolt + 5 tool). The 20 unlabeled (`_`) placeholder rows from the original Firebase payload were intentionally excluded.
