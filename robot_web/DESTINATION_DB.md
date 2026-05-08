# Destination DB Mapping

This document summarizes how `robot_sort_node.py` maps detected objects to drop positions.

## Purpose

The robot does not hard-code box positions in the motion code.
Instead, it builds an `item_label` from the detected object and looks up the matching drop pose from Firebase Realtime Database.

```text
/robot/sort_task
-> object category/color/shape/name
-> item_label
-> Firebase destination pose
-> robot drop_pose
```

## Firebase Source

Default database URL:

```text
https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app
```

Default credential file:

```text
robot_web/serviceAccountKey.json
```

Database path used by code:

```text
factory_operations/prosess1
```

The credential file is local only and must not be committed to GitHub.

## Runtime Code

Relevant file:

```text
robot_web/robot_sort_node.py
```

Destination loading:

```python
self.bin_positions, source = load_bin_positions()
```

Firebase read:

```python
process = db.reference("factory_operations/prosess1").get()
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

| Object | Firebase item label |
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

| Object | Firebase item label |
|---|---|
| red bolt | R_Z_B |
| blue bolt | B_Z_B |
| green bolt | G_Z_B |

Bolt shape is ignored by the current mapping.

## Supported Tool Labels

| Tool name from vision | Firebase item label |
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

## Expected Firebase Pose Format

Each item label should resolve to a 6-value robot pose:

```json
{
  "item": "R_R_N",
  "x": 313.76,
  "y": -435.84,
  "z": 323.79,
  "a": 128.51,
  "b": 175.20,
  "c": 132.70
}
```

The code converts it to:

```python
[x, y, z, a, b, c]
```

This becomes `drop_pose`.

## Local JSON Alternative

Firebase can be bypassed with `ROBOT_BIN_POSITIONS_JSON`.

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

When Firebase is connected, `robot_sort_node.py` prints:

```text
Loaded bin positions from firebase:https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app: ['R_Z_B', 'R_R_N', ...]
```

During execution:

```text
Plan 1/2: blue_square_nut_001 B_R_N
Drop pose: [225.53, -434.34, 323.74, 128.51, 175.19, 132.7]
```

`Drop pose` is the destination pose loaded from the DB.

## Common Failure Cases

### Missing Firebase library

```text
Bin positions unavailable: No module named 'firebase_admin'
```

Fix:

```bash
pip3 install firebase-admin
```

### Missing credential file

```text
Bin positions unavailable: /home/rokey/doobE/src/robot_web/serviceAccountKey.json
```

Fix:

```text
Place serviceAccountKey.json in robot_web/
```

### Object label cannot be built

```text
Skipping <object_id>: label_mapping_failed
```

Meaning:

```text
The detected object does not have a supported color/shape/category/name combination.
```

### Destination not found

```text
Skipping <object_id>: bin_not_found:<item_label>
```

Meaning:

```text
The object was recognized, but Firebase does not have a matching destination pose for that item label.
```

