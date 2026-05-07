#!/usr/bin/env python3
# v2.0 | 2026.05.07 | hex/square/cross 3종 너트 메쉬 생성 (모두 ⌀20mm 중앙 구멍)
"""
Nut mesh generator → meshes/nut_hex.stl, nut_sq.stl, nut_cross.stl

Common parameters:
  - height H = 13mm, bottom face at z=0
  - hole diameter ⌀ = 20mm  (HOLE_R = 10mm)
  - inner circle resolution N = 24 (divisible by 6 and 4)

Outline shapes (CCW, ground plane):
  hex    : regular hexagon, circumradius R = 21.5mm (1 vertex on +x)
  square : 43 × 43mm centered at origin
  cross  : two perpendicular bars, each 43mm long × 25mm wide
           (bar width 25mm chosen so hole fits with 2.5mm margin per side)

Strategy:
  All shapes use the same wall + ring framework. Faces (top/bottom)
  are split into one or more annular sub-regions, each triangulated as a
  fan of sectors anchored at outline vertices. The center hole is shared.
  T-junctions are avoided by having the same vertex set on shared edges.

  - hex   : 6 sectors, K = N/6 = 4 inner segments per sector
  - square: 4 sectors (one per corner), K = N/4 = 6 inner segments
  - cross : 4 outer arms (rectangle, no hole) + center 4-sector annular
            with hole, K = 6 inner segments per center sector
"""

import math
import os
import struct

H = 0.013         # height (m)
HOLE_R = 0.010    # hole radius (m)
N = 24            # inner circle segments
HEX_R = 0.0215    # hex circumradius (m)
SQ_HALF = 0.0215  # square half-side (so 43mm side)
CROSS_HALF_LONG = 0.0215   # half-length of arm tip (43mm long)
CROSS_HALF_NARROW = 0.0125  # half-width of bar (25mm wide)

OUT_DIR = os.path.join(os.path.dirname(__file__), "meshes")


# ── Geometry helpers ────────────────────────────────────────────────────────
def inner_pt(k, top):
    a = k * 2.0 * math.pi / N
    return (HOLE_R * math.cos(a), HOLE_R * math.sin(a), H if top else 0.0)


def normal(v1, v2, v3):
    ax, ay, az = v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]
    bx, by, bz = v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]
    nx, ny, nz = ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx
    m = math.sqrt(nx * nx + ny * ny + nz * nz)
    return (0.0, 0.0, 0.0) if m == 0.0 else (nx / m, ny / m, nz / m)


# ── Common wall builders ────────────────────────────────────────────────────
def outer_walls(outline_xy):
    """Side walls along an outline polygon (CCW). Normals point outward."""
    tris = []
    n = len(outline_xy)
    for i in range(n):
        x1, y1 = outline_xy[i]
        x2, y2 = outline_xy[(i + 1) % n]
        a_b, b_b = (x1, y1, 0.0), (x2, y2, 0.0)
        a_t, b_t = (x1, y1, H), (x2, y2, H)
        tris.append((a_b, b_b, b_t))
        tris.append((a_b, b_t, a_t))
    return tris


def inner_walls():
    """Hole cylinder walls. Normals point inward (toward axis)."""
    tris = []
    for k in range(N):
        a_b, b_b = inner_pt(k, False), inner_pt((k + 1) % N, False)
        a_t, b_t = inner_pt(k, True), inner_pt((k + 1) % N, True)
        tris.append((b_b, a_b, a_t))
        tris.append((b_b, a_t, b_t))
    return tris


def annular_sector_face(out_corner_xy, inner_k_start, inner_k_end, top):
    """Fan-triangulate one sector of an annular face, anchored at out_corner_xy.

    The sector covers inner indices [inner_k_start .. inner_k_end] (inclusive).
    Returns triangles with correct winding for given face (top: +z, else -z).

    Does NOT include transition triangle to next outer corner — caller adds it.
    """
    tris = []
    z = H if top else 0.0
    O = (out_corner_xy[0], out_corner_xy[1], z)
    for k in range(inner_k_start, inner_k_end):
        Ik = inner_pt(k % N, top)
        Ik1 = inner_pt((k + 1) % N, top)
        if top:
            tris.append((O, Ik1, Ik))
        else:
            tris.append((O, Ik, Ik1))
    return tris


def transition_tri(out_a_xy, out_b_xy, inner_k, top):
    """Triangle bridging adjacent sectors: out_a -> out_b -> inner_pt[inner_k]."""
    z = H if top else 0.0
    A = (out_a_xy[0], out_a_xy[1], z)
    B = (out_b_xy[0], out_b_xy[1], z)
    I = inner_pt(inner_k % N, top)
    return [(A, B, I)] if top else [(A, I, B)]


def quad_face(p1_xy, p2_xy, p3_xy, p4_xy, top):
    """Two triangles for a planar quad p1→p2→p3→p4 (CCW from +z) at z=H or 0."""
    z = H if top else 0.0
    P1, P2 = (p1_xy[0], p1_xy[1], z), (p2_xy[0], p2_xy[1], z)
    P3, P4 = (p3_xy[0], p3_xy[1], z), (p4_xy[0], p4_xy[1], z)
    if top:
        return [(P1, P2, P3), (P1, P3, P4)]
    else:
        return [(P1, P3, P2), (P1, P4, P3)]


# ── Hex nut ────────────────────────────────────────────────────────────────
def build_hex():
    assert N % 6 == 0, "N must be divisible by 6 for hex"
    K = N // 6
    outline = [
        (HEX_R * math.cos(i * math.pi / 3.0), HEX_R * math.sin(i * math.pi / 3.0))
        for i in range(6)
    ]
    tris = []
    for top in (True, False):
        for i in range(6):
            tris += annular_sector_face(outline[i], i * K, (i + 1) * K, top)
            tris += transition_tri(outline[i], outline[(i + 1) % 6],
                                   ((i + 1) * K), top)
    tris += outer_walls(outline)
    tris += inner_walls()
    return tris, outline


# ── Square nut ─────────────────────────────────────────────────────────────
def build_square():
    assert N % 4 == 0, "N must be divisible by 4 for square"
    K = N // 4
    s = SQ_HALF
    # Corners CCW from +x,+y aligned at 45° offset: place first corner so that
    # inner_pt(0)=(HOLE_R,0) lies between corner 3 (bottom-right, ang -45°) and
    # corner 0 (top-right, ang +45°). For sector mapping, choose corner 0 at
    # angle 45° and walk CCW. Inner index sector boundary at 45° means k=N/8.
    # Simpler: rotate by 45° so that each sector sits cleanly under one corner.
    outline = [(s, s), (-s, s), (-s, -s), (s, -s)]  # CCW starting top-right
    # corner i sits at angle (45 + i*90)°. Inner sector i should span inner
    # indices around that corner. With N divisible by 4, sector i covers inner
    # indices [i*K + N/8 - K/2 .. ] — but K/2 may not be integer.
    # Cleaner: rotate inner ring so vertex 0 aligns with first sector start.
    # Actually we control how we walk inner. Sector i starts at inner index
    # offset_i and covers K segments. Let offset_i = i*K + N/8 (= shift so
    # inner indices straddle the bisector to corner i).
    # With N=24, K=6, N/8=3 → corner 0 sector covers inner [3..9], corner 1
    # sector [9..15], etc. But the transition triangle to corner 1 endpoint is
    # at inner index 9 (= 1*K + N/8) — matches.
    shift = N // 8
    tris = []
    for top in (True, False):
        for i in range(4):
            start = i * K + shift
            end = (i + 1) * K + shift
            tris += annular_sector_face(outline[i], start, end, top)
            tris += transition_tri(outline[i], outline[(i + 1) % 4], end, top)
    tris += outer_walls(outline)
    tris += inner_walls()
    return tris, outline


# ── Cross nut ──────────────────────────────────────────────────────────────
def build_cross():
    """Cross with 4 outer arms (no hole) and central square (with hole).

    Outline (12 vertices CCW from top-right of right arm):
      (L, w), (L,-w), (w,-w), (w,-L), (-w,-L), (-w,-w), (-L,-w), (-L, w),
      (-w, w), (-w, L), (w, L), (w, w)
    where L = CROSS_HALF_LONG (21.5mm), w = CROSS_HALF_NARROW (12.5mm).

    Face decomposition (T-junction free):
      - 4 outer-arm rectangles (no hole inside): each is a quad
      - center square [-w..w] × [-w..w] with central ⌀20mm hole:
          4 sectors anchored at center corners (±w, ±w), like square nut.
    """
    assert N % 4 == 0, "N must be divisible by 4 for cross center"
    K = N // 4
    L, w = CROSS_HALF_LONG, CROSS_HALF_NARROW
    assert HOLE_R < w, "Hole must fit inside center square"

    # CCW outline (interior on left) starting at right-arm bottom-right tip
    outline = [
        ( L, -w), ( L,  w), ( w,  w), ( w,  L),
        (-w,  L), (-w,  w), (-L,  w), (-L, -w),
        (-w, -w), (-w, -L), ( w, -L), ( w, -w),
    ]

    # 4 outer arms as CCW quads (interior on left when walking)
    arm_quads = [
        # right arm CCW: BR → tip-BR → tip-TR → TL
        ((w, -w), (L, -w), (L,  w), (w,  w)),
        # top arm CCW: BL → BR → tip-TR → tip-TL
        ((-w, w), (w, w), (w, L), (-w, L)),
        # left arm CCW: tip-BL → BR → TR → tip-TL
        ((-L, -w), (-w, -w), (-w, w), (-L, w)),
        # bottom arm CCW: tip-BL → tip-BR → TR → TL
        ((-w, -L), (w, -L), (w, -w), (-w, -w)),
    ]

    # Center square corners (CCW from top-right) — same as square nut logic
    center_corners = [(w, w), (-w, w), (-w, -w), (w, -w)]
    shift = N // 8

    tris = []
    for top in (True, False):
        # 4 outer arms
        for q in arm_quads:
            tris += quad_face(q[0], q[1], q[2], q[3], top)
        # central annular square
        for i in range(4):
            start = i * K + shift
            end = (i + 1) * K + shift
            tris += annular_sector_face(center_corners[i], start, end, top)
            tris += transition_tri(center_corners[i],
                                   center_corners[(i + 1) % 4], end, top)
    tris += outer_walls(outline)
    tris += inner_walls()
    return tris, outline


# ── STL writer ─────────────────────────────────────────────────────────────
def write_binary_stl(tris, path, label):
    with open(path, "wb") as f:
        header = (f"DooB-E nut: {label}".encode("ascii") + b" " * 80)[:80]
        f.write(header)
        f.write(struct.pack("<I", len(tris)))
        for v1, v2, v3 in tris:
            n = normal(v1, v2, v3)
            f.write(struct.pack("<3f", *n))
            f.write(struct.pack("<3f", *v1))
            f.write(struct.pack("<3f", *v2))
            f.write(struct.pack("<3f", *v3))
            f.write(struct.pack("<H", 0))


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    builders = [
        ("hex",    "nut_hex.stl",   build_hex),
        ("square", "nut_sq.stl",    build_square),
        ("cross",  "nut_cross.stl", build_cross),
    ]
    for label, fname, fn in builders:
        tris, _ = fn()
        path = os.path.join(OUT_DIR, fname)
        write_binary_stl(tris, path, label)
        print(f"wrote {path}: {len(tris)} triangles")


if __name__ == "__main__":
    main()
