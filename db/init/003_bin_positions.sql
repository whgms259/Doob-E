-- Drop-pose lookup table for robot_sort_node.
-- Each item_label resolves to a 6-value robot pose [x, y, z, a, b, c].
-- Migrated from Firebase Realtime DB path factory_operations/prosess1
-- on 2026-05-08. Placeholder ('_') rows from the source were excluded.

CREATE TABLE IF NOT EXISTS bin_positions (
    item_label  text PRIMARY KEY,
    x           real NOT NULL,
    y           real NOT NULL,
    z           real NOT NULL,
    a           real NOT NULL,
    b           real NOT NULL,
    c           real NOT NULL,
    updated_at  timestamptz NOT NULL DEFAULT now()
);

-- Seed: 12 nut/bolt + 5 tool drop poses.
INSERT INTO bin_positions (item_label, x, y, z, a, b, c) VALUES
    ('R_Z_B', 313.76, -372.89, 323.73, 128.51, 175.19, 132.70),
    ('R_R_N', 313.76, -435.84, 323.79, 128.51, 175.20, 132.70),
    ('R_H_N', 313.78, -499.58, 323.78, 128.53, 175.19, 132.71),
    ('R_C_N', 313.73, -561.92, 323.89, 128.55, 175.20, 132.73),
    ('B_Z_B', 225.52, -374.68, 323.75, 128.51, 175.19, 132.70),
    ('B_R_N', 225.53, -434.34, 323.74, 128.51, 175.19, 132.70),
    ('B_H_N', 225.55, -505.03, 323.77, 128.52, 175.19, 132.71),
    ('B_C_N', 225.53, -558.24, 323.75, 128.51, 175.19, 132.70),
    ('G_Z_B', 139.02, -374.82, 323.75, 128.52, 175.19, 132.71),
    ('G_R_N', 139.07, -433.00, 323.74, 128.52, 175.19, 132.70),
    ('G_H_N', 139.04, -497.05, 323.76, 128.52, 175.19, 132.71),
    ('G_C_N', 139.04, -557.57, 323.76, 128.53, 175.19, 132.71),
    ('H',     189.54, -177.61, 244.05,  90.35, 179.97,  90.20),
    ('B',     280.02, -200.02, 240.26,  89.71, 179.97,  89.55),
    ('M',     368.63, -195.02, 240.26,  88.94, 179.97,  88.79),
    ('P',     461.89, -177.79, 240.15,  90.12, 179.97,  89.97),
    ('D',     540.94, -197.98, 240.14,  90.02, 179.97,  89.87)
ON CONFLICT (item_label) DO NOTHING;
