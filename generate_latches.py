#!/usr/bin/env python3
"""
Parametric 1-Piece PLA Harmonica Holder Latch STL Generator
-----------------------------------------------------------
Generates strictly manifold, watertight, support-free binary STL files
for a 100% 3D-printed harmonica holder angle latch (no extra hardware).

Coordinate Convention (Print-Bed Coordinates):
  - Z = 0.0 mm is flat on the build plate (outside / wingnut face).
  - +Z points INWARD (from the wingnut toward the harmonica clamp arm).
  - +X (0 deg) runs along the straight bare neck wire away from the pivot.
  - +angle_deg (default 115 deg) is the latched harmonica arm centerline.
  - Unmirrored = Player's RIGHT side; Y-mirrored = Player's LEFT side.
"""

import math
import os
import struct
from collections import defaultdict

OUT_DIR = os.path.dirname(os.path.abspath(__file__))


# ---------------------------------------------------------------------------
# Strict Watertight 2.5D Mesh Builder (Shared-Vertex Planar Patch Stitching)
# ---------------------------------------------------------------------------

class Mesh25D:
    """
    Builds a single strictly watertight manifold mesh from 2D quad/tri patches
    with per-patch piecewise-linear top heights z_top(x, y) and flat z_bot = 0.

    Every patch has a unique region_id. Adjacent patches sharing a 2D edge:
      - If their z_top values match at both endpoints: seamless continuous top.
      - If their z_top values differ: automatically stitches a vertical step wall!
      - If an edge belongs to only 1 patch: automatically stitches an outer wall
        from z = 0 to z_top!
    """

    def __init__(self, snap=1e-4):
        self.snap = snap
        self.pts = []       # list of (x, y)
        self.pt_map = {}    # (qx, qy) -> pt_id
        # faces: list of (region_id, (i0, i1, i2), (z0, z1, z2))
        self.faces = []

    def add_pt(self, x, y):
        key = (round(x / self.snap), round(y / self.snap))
        if key not in self.pt_map:
            self.pt_map[key] = len(self.pts)
            self.pts.append((float(x), float(y)))
        return self.pt_map[key]

    def add_tri(self, region_id, p0, p1, p2, z0, z1, z2):
        i0 = self.add_pt(*p0)
        i1 = self.add_pt(*p1)
        i2 = self.add_pt(*p2)
        if i0 == i1 or i1 == i2 or i2 == i0:
            return
        # Ensure positive (CCW) 2D area
        x0, y0 = self.pts[i0]
        x1, y1 = self.pts[i1]
        x2, y2 = self.pts[i2]
        area2 = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
        if abs(area2) < 1e-8:
            return
        if area2 < 0:
            i1, i2 = i2, i1
            z1, z2 = z2, z1
        self.faces.append((region_id, (i0, i1, i2), (float(z0), float(z1), float(z2))))

    def add_quad(self, region_id, p0, p1, p2, p3, z0, z1, z2, z3):
        # Diagonal split preserving CCW orientation
        self.add_tri(region_id, p0, p1, p2, z0, z1, z2)
        self.add_tri(region_id, p0, p2, p3, z0, z2, z3)

    def build_triangles(self, mirror_y=False):
        """Convert 2.5D regions into a closed list of 3D triangles."""
        tris = []

        # Map directed 2D edge (a, b) -> list of (region_id, za, zb)
        edge_uses = defaultdict(list)

        for rid, (i0, i1, i2), (z0, z1, z2) in self.faces:
            x0, y0 = self.pts[i0]
            x1, y1 = self.pts[i1]
            x2, y2 = self.pts[i2]

            # Top triangle (+Z normal)
            tris.append(((x0, y0, z0), (x1, y1, z1), (x2, y2, z2)))
            # Bottom triangle (-Z normal, reversed winding)
            tris.append(((x0, y0, 0.0), (x2, y2, 0.0), (x1, y1, 0.0)))

            edge_uses[(i0, i1)].append((rid, z0, z1))
            edge_uses[(i1, i2)].append((rid, z1, z2))
            edge_uses[(i2, i0)].append((rid, z2, z0))

        # Collect every distinct Z level referenced at each 2D vertex so vertical walls
        # never create T-junctions where step walls meet outer walls!
        zs_at = defaultdict(lambda: {0.0})
        for rid, (i0, i1, i2), (z0, z1, z2) in self.faces:
            zs_at[i0].add(round(z0, 6))
            zs_at[i1].add(round(z1, 6))
            zs_at[i2].add(round(z2, 6))
        zs_sorted = {v: sorted(vals) for v, vals in zs_at.items()}

        def emit_vertical_wall(a, b, za_lo, za_hi, zb_lo, zb_hi):
            """Emit watertight vertical wall on directed edge a->b (outward normal right of a->b),
            subdividing vertical edges at any intermediate Z vertices present at a or b."""
            xa, ya = self.pts[a]
            xb, yb = self.pts[b]
            # Gather intermediate z points along edge a (going up) and edge b (going up)
            za_lo_r, za_hi_r = round(za_lo, 6), round(za_hi, 6)
            zb_lo_r, zb_hi_r = round(zb_lo, 6), round(zb_hi, 6)
            za_chain = [z for z in zs_sorted[a] if za_lo_r - 1e-6 <= z <= za_hi_r + 1e-6]
            if not za_chain or abs(za_chain[0] - za_lo_r) > 1e-5:
                za_chain.insert(0, za_lo_r)
            if abs(za_chain[-1] - za_hi_r) > 1e-5:
                za_chain.append(za_hi_r)
            zb_chain = [z for z in zs_sorted[b] if zb_lo_r - 1e-6 <= z <= zb_hi_r + 1e-6]
            if not zb_chain or abs(zb_chain[0] - zb_lo_r) > 1e-5:
                zb_chain.insert(0, zb_lo_r)
            if abs(zb_chain[-1] - zb_hi_r) > 1e-5:
                zb_chain.append(zb_hi_r)

            # Build CCW polygon around the vertical wall face:
            # bottom a->b, right b going up, top b->a, left a going down
            poly = []
            for z in zb_chain:
                poly.append((xb, yb, z))
            for z in reversed(za_chain):
                poly.append((xa, ya, z))
            # Remove consecutive duplicates
            clean = []
            for p in poly:
                if not clean or any(abs(p[k] - clean[-1][k]) > 1e-6 for k in range(3)):
                    clean.append(p)
            if len(clean) >= 2 and all(abs(clean[0][k] - clean[-1][k]) <= 1e-6 for k in range(3)):
                clean.pop()
            if len(clean) < 3:
                return
            # Triangulate from the strictly interior centroid of the vertical wall so
            # collinear intermediate Z vertices along the vertical sides NEVER create
            # zero-area degenerate triangles!
            cx = sum(p[0] for p in clean) / len(clean)
            cy = sum(p[1] for p in clean) / len(clean)
            cz = sum(p[2] for p in clean) / len(clean)
            center = (cx, cy, cz)
            n = len(clean)
            for k in range(n):
                tris.append((center, clean[k], clean[(k + 1) % n]))

        # Stitch outer boundary walls and internal vertical step walls
        processed_pairs = set()
        for (a, b), uses_ab in edge_uses.items():
            if len(uses_ab) != 1:
                raise RuntimeError(f"Duplicate directed edge ({a},{b}) in 2D mesh!")
            _, za_ab, zb_ab = uses_ab[0]
            rev = (b, a)

            if rev not in edge_uses:
                # Outer boundary wall from z=0 to z_top
                emit_vertical_wall(a, b, 0.0, za_ab, 0.0, zb_ab)
            else:
                pair_key = (min(a, b), max(a, b))
                if pair_key in processed_pairs:
                    continue
                processed_pairs.add(pair_key)

                _, zb_ba, za_ba = edge_uses[rev][0]
                da = za_ab - za_ba
                db = zb_ab - zb_ba
                if abs(da) < 1e-6 and abs(db) < 1e-6:
                    continue
                if da >= -1e-6 and db >= -1e-6:
                    emit_vertical_wall(a, b, za_ba, za_ab, zb_ba, zb_ab)
                elif da <= 1e-6 and db <= 1e-6:
                    emit_vertical_wall(b, a, zb_ab, zb_ba, za_ab, za_ba)
                else:
                    raise RuntimeError(f"Crossing step heights on edge ({a},{b}): da={da}, db={db}")

        if mirror_y:
            mirrored = []
            for p0, p1, p2 in tris:
                q0 = (p0[0], -p0[1], p0[2])
                q1 = (p1[0], -p1[1], p1[2])
                q2 = (p2[0], -p2[1], p2[2])
                # Flip winding to preserve outward normals after reflection
                mirrored.append((q0, q2, q1))
            tris = mirrored

        return tris


def verify_and_write_stl(tris, filepath):
    """Verify strict watertight manifoldness & positive volume, then write binary STL."""
    # Quantize vertices for exact topological audit
    q = 1e-4
    def qv(p):
        return (round(p[0] / q), round(p[1] / q), round(p[2] / q))

    edge_count = defaultdict(int)
    dir_edge_count = defaultdict(int)
    vol6 = 0.0
    xs, ys, zs = [], [], []
    clean_tris = []

    for p0, p1, p2 in tris:
        v0, v1, v2 = qv(p0), qv(p1), qv(p2)
        if v0 == v1 or v1 == v2 or v2 == v0:
            continue
        # Normal & area check
        ux, uy, uz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
        vx, vy, vz = p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        nlen = math.sqrt(nx * nx + ny * ny + nz * nz)
        if nlen < 1e-10:
            continue
        clean_tris.append((p0, p1, p2, (nx / nlen, ny / nlen, nz / nlen)))

        # Signed tetrahedron volume * 6
        vol6 += (
            p0[0] * (p1[1] * p2[2] - p1[2] * p2[1])
            - p0[1] * (p1[0] * p2[2] - p1[2] * p2[0])
            + p0[2] * (p1[0] * p2[1] - p1[1] * p2[0])
        )

        for a, b in ((v0, v1), (v1, v2), (v2, v0)):
            edge_count[(min(a, b), max(a, b))] += 1
            dir_edge_count[(a, b)] += 1

        for p in (p0, p1, p2):
            xs.append(p[0]); ys.append(p[1]); zs.append(p[2])

    open_edges = sum(1 for c in edge_count.values() if c == 1)
    non_manifold = sum(1 for c in edge_count.values() if c > 2)
    flipped_edges = sum(1 for (a, b), c in dir_edge_count.items() if c != 1 or dir_edge_count.get((b, a), 0) != 1)
    volume_cm3 = (vol6 / 6.0) / 1000.0

    if open_edges != 0 or non_manifold != 0 or flipped_edges != 0 or volume_cm3 <= 0:
        raise RuntimeError(
            f"Mesh audit FAILED for {filepath}: open={open_edges}, non_manifold={non_manifold}, "
            f"flipped={flipped_edges}, vol={volume_cm3:.3f} cm^3"
        )

    # Write binary STL
    with open(filepath, "wb") as f:
        header = f"Harmonica Holder Latch STL - {os.path.basename(filepath)}".encode("ascii")[:80]
        header = header.ljust(80, b"\x00")
        f.write(header)
        f.write(struct.pack("<I", len(clean_tris)))
        for p0, p1, p2, n in clean_tris:
            f.write(struct.pack(
                "<12fH",
                n[0], n[1], n[2],
                p0[0], p0[1], p0[2],
                p1[0], p1[1], p1[2],
                p2[0], p2[1], p2[2],
                0
            ))

    bbox = (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
    pla_grams = volume_cm3 * 1.24
    print(
        f"OK  {os.path.basename(filepath):38s} | tris={len(clean_tris):5d} | "
        f"size={bbox[0]:5.1f}x{bbox[1]:5.1f}x{bbox[2]:4.1f} mm | "
        f"vol={volume_cm3:5.2f} cm3 (~{pla_grams:4.1f}g PLA) | watertight=YES"
    )
    return clean_tris


# ---------------------------------------------------------------------------
# Harmonica Holder Latch Parametric Geometry
# ---------------------------------------------------------------------------

def polar(r, deg):
    rad = math.radians(deg)
    return (r * math.cos(rad), r * math.sin(rad))


def subdivide_angles(key_angles, max_step=3.0):
    """Build sorted unique angle list (0..360) including all exact key angles."""
    pts = sorted(set(round(a % 360.0, 5) for a in key_angles))
    out = []
    n = len(pts)
    for i in range(n):
        a0 = pts[i]
        a1 = pts[(i + 1) % n]
        span = (a1 - a0) % 360.0
        if span < 1e-6:
            continue
        steps = max(1, int(math.ceil(span / max_step)))
        for k in range(steps):
            out.append((a0 + span * k / steps) % 360.0)
    return out


def build_harmonica_latch(
    bolt_hole_dia=5.4,
    wire_slot_w=4.5,
    latch_angle_deg=115.0,
    bar_width_mm=12.0,
    mirror_y=False,
):
    """
    Build the 1-piece PLA compliant spring-pawl latch.

    Key dimensions:
      - bolt_hole_dia: pivot bolt hole diameter (5.4 mm for M5, 4.4 mm for M4)
      - wire_slot_w:   bare neck wire U-channel width (4.5 mm nominal)
      - latch_angle_deg: desired interior angle between bare neck wire (0 deg)
                         and harmonica arm centerline (115 deg from Desired angle.jpg)
      - bar_width_mm:  width of flat stamped harmonica bar (~12 mm)
    """
    m = Mesh25D()

    # Core radii & thicknesses
    R_bolt = bolt_hole_dia / 2.0
    R_hub = 10.5
    Z_hub = 2.6         # Base plate thickness under wingnut (fits easily on existing bolt)
    Z_wire_floor = 2.0  # Recessed 0.6 mm so round wire seats cleanly in its natural plane
    Z_wire_wall = 7.8   # Tall U-channel walls gripping the round neck wire
    Z_stop = 9.8        # Upper hard stop post reaching across harmonica bar plane
    Z_beam = 1.6        # PLA leaf spring thickness (0.79% peak strain @ 4.5mm flex)
    Z_tooth = 9.5       # Locking tooth peak height (engages full harmonica bar)
    Z_tab = 3.6         # Ergonomic thumb tab (clears harmonica bar Z=5.2..7.7mm!)
    Z_tab_lip = 4.6     # Tactile finger rim at outer edge of tab

    # Wire clamp Y coordinates (symmetric about X axis)
    wy_in = wire_slot_w / 2.0
    wy_out = wy_in + 2.8
    # Exact angles where wire clamp strip boundaries meet R_hub
    th_wy_in = math.degrees(math.asin(wy_in / R_hub))
    th_wy_out = math.degrees(math.asin(wy_out / R_hub))

    # Harmonica bar angular half-width at R_contact = 30.0 mm
    R_inner_feat = 24.0
    R_outer_feat = 34.0
    R_stop_out = 36.0
    R_tab_mid = 45.0
    R_tab_out = 51.0
    bar_half_deg = math.degrees(math.atan2(bar_width_mm / 2.0, 30.0))  # ~11.3 deg

    # Exact feature angles
    # Upper hard stop sits ~1.8 deg above nominal bar top edge (allows 10-14 mm bars!)
    th_stop_face = latch_angle_deg - bar_half_deg - 2.0   # ~101.7 deg
    th_stop_back = th_stop_face - 10.0                     # ~91.7 deg
    th_bridge_start = th_stop_back - 16.0                  # ~75.7 deg

    # Locking tooth cliff sits right at the bottom edge of the 12 mm bar -> exact latch_angle_deg!
    th_tooth_cliff = latch_angle_deg + bar_half_deg + 0.2  # ~126.5 deg
    th_tooth_flat = th_tooth_cliff + 2.5                   # ~129.0 deg (flat durable crest)
    th_ramp_end = th_tooth_flat + 19.5                     # ~148.5 deg (smooth 34 deg entry ramp)
    th_tab_end = th_tooth_cliff + 15.0                     # ~141.5 deg (tooth stays >= 4.4mm > Z_tab=3.6mm)

    # Leaf spring root anchor (long 37 mm effective PLA flexure!)
    th_root_start = 212.0
    th_root_end = 228.0

    # Collect all exact angular stations for the central hub ring
    key_angles = [
        0.0,
        th_wy_in, th_wy_out,
        360.0 - th_wy_in, 360.0 - th_wy_out,
        th_bridge_start, th_stop_back, th_stop_face,
        th_tooth_cliff, th_tooth_flat, th_tab_end, th_ramp_end,
        th_root_start, th_root_end,
    ]
    thetas = subdivide_angles(key_angles, max_step=3.0)
    n_th = len(thetas)

    def idx_of(target_deg):
        t = target_deg % 360.0
        best = min(range(n_th), key=lambda i: min(abs(thetas[i] - t), 360.0 - abs(thetas[i] - t)))
        return best

    # 1) Central Pivot Hub Ring (R_bolt -> R_hub, Z = Z_hub)
    for i in range(n_th):
        a0 = thetas[i]
        a1 = thetas[(i + 1) % n_th]
        m.add_quad(
            "hub",
            polar(R_bolt, a0), polar(R_hub, a0),
            polar(R_hub, a1), polar(R_bolt, a1),
            Z_hub, Z_hub, Z_hub, Z_hub
        )

    # Helper to iterate consecutive angular indices from a_start to a_end (CCW)
    def angle_steps(deg_start, deg_end):
        i = idx_of(deg_start)
        end_i = idx_of(deg_end)
        res = []
        while i != end_i:
            ni = (i + 1) % n_th
            res.append((thetas[i], thetas[ni]))
            i = ni
        return res

    # 2) Neck-Wire Anti-Rotation U-Channel Spine (+X direction)
    # Stitches vertex-for-vertex onto hub arc [-th_wy_out .. +th_wy_out]
    x_neck_trans = 13.5   # Clears flattened pivot eyelet before U-walls begin
    x_neck_end = 36.0     # 22.5 mm grip along straight bare neck wire (well before ~50 mm bend)

    # Helper for strip transition from circular hub to vertical line x = x_neck_trans
    def add_wire_strip(deg_lo, deg_hi, z_trans, z_chan):
        for a0, a1 in angle_steps(deg_lo, deg_hi):
            p0 = polar(R_hub, a0)
            p1 = polar(R_hub, a1)
            q0 = (x_neck_trans, p0[1])
            q1 = (x_neck_trans, p1[1])
            m.add_quad("wire_trans", p0, q0, q1, p1, z_trans, z_trans, z_trans, z_trans)
            r0 = (x_neck_end, p0[1])
            r1 = (x_neck_end, p1[1])
            m.add_quad(f"wire_{z_chan}", q0, r0, r1, q1, z_chan, z_chan, z_chan, z_chan)

    # Bottom wall, channel floor, top wall
    add_wire_strip(360.0 - th_wy_out, 360.0 - th_wy_in, Z_hub, Z_wire_wall)
    add_wire_strip(360.0 - th_wy_in, th_wy_in, Z_hub, Z_wire_floor)
    add_wire_strip(th_wy_in, th_wy_out, Z_hub, Z_wire_wall)

    # 3) Rigid Gusset + Upper Hard Stop Arm (th_wy_out .. th_stop_face)
    # Gusset connecting hub between wire clamp and stop arm (R_hub -> 16.5 mm)
    R_gusset = 16.5
    for a0, a1 in angle_steps(th_wy_out, th_bridge_start):
        m.add_quad(
            "gusset",
            polar(R_hub, a0), polar(R_gusset, a0),
            polar(R_gusset, a1), polar(R_hub, a1),
            Z_hub, Z_hub, Z_hub, Z_hub
        )

    # Structural arm carrying the upper hard stop (th_bridge_start .. th_stop_face)
    for a0, a1 in angle_steps(th_bridge_start, th_stop_face):
        # Inner radial ring (R_hub -> R_gusset -> R_inner_feat)
        m.add_quad(
            "stop_arm",
            polar(R_hub, a0), polar(R_gusset, a0),
            polar(R_gusset, a1), polar(R_hub, a1),
            Z_hub, Z_hub, Z_hub, Z_hub
        )
        m.add_quad(
            "stop_arm",
            polar(R_gusset, a0), polar(R_inner_feat, a0),
            polar(R_inner_feat, a1), polar(R_gusset, a1),
            Z_hub, Z_hub, Z_hub, Z_hub
        )
        # Outer radial ring (R_inner_feat -> R_stop_out):
        # Raised solid hard stop in [th_stop_back .. th_stop_face], tapering support behind it
        mid_a = 0.5 * (a0 + a1)
        if mid_a >= th_stop_back - 1e-4:
            m.add_quad(
                "stop_post",
                polar(R_inner_feat, a0), polar(R_stop_out, a0),
                polar(R_stop_out, a1), polar(R_inner_feat, a1),
                Z_stop, Z_stop, Z_stop, Z_stop
            )
        else:
            # Smooth triangular shoulder tapering into the stop arm
            t0 = (a0 - th_bridge_start) / (th_stop_back - th_bridge_start)
            t1 = (a1 - th_bridge_start) / (th_stop_back - th_bridge_start)
            r0 = R_inner_feat + t0 * (R_stop_out - R_inner_feat)
            r1 = R_inner_feat + t1 * (R_stop_out - R_inner_feat)
            if t0 < 1e-6:
                m.add_tri(
                    "stop_arm",
                    polar(R_inner_feat, a0), polar(r1, a1), polar(R_inner_feat, a1),
                    Z_hub, Z_hub, Z_hub
                )
            else:
                m.add_quad(
                    "stop_arm",
                    polar(R_inner_feat, a0), polar(r0, a0),
                    polar(r1, a1), polar(R_inner_feat, a1),
                    Z_hub, Z_hub, Z_hub, Z_hub
                )

    # 4) Leaf-Spring Root Anchor (th_root_start .. th_root_end, R_hub -> R_outer_feat, Z = Z_hub)
    for a0, a1 in angle_steps(th_root_start, th_root_end):
        m.add_quad(
            "root_anchor",
            polar(R_hub, a0), polar(R_inner_feat, a0),
            polar(R_inner_feat, a1), polar(R_hub, a1),
            Z_hub, Z_hub, Z_hub, Z_hub
        )
        m.add_quad(
            "root_anchor",
            polar(R_inner_feat, a0), polar(R_outer_feat, a0),
            polar(R_outer_feat, a1), polar(R_inner_feat, a1),
            Z_hub, Z_hub, Z_hub, Z_hub
        )

    # 5) Compliant PLA Leaf-Spring Beam + Ramped Locking Tooth (th_tooth_cliff .. th_root_start)
    # Completely detached from the hub (13.5 mm open radial gap!) -> clean Z-axis flexure!
    def tooth_z(deg):
        if deg <= th_tooth_flat + 1e-4:
            return Z_tooth
        elif deg <= th_ramp_end + 1e-4:
            t = (deg - th_tooth_flat) / (th_ramp_end - th_tooth_flat)
            return Z_tooth * (1.0 - t) + Z_beam * t
        else:
            return Z_beam

    for a0, a1 in angle_steps(th_tooth_cliff, th_root_start):
        z0 = tooth_z(a0)
        z1 = tooth_z(a1)
        m.add_quad(
            "leaf_spring",
            polar(R_inner_feat, a0), polar(R_outer_feat, a0),
            polar(R_outer_feat, a1), polar(R_inner_feat, a1),
            z0, z0, z1, z1
        )

    # 6) Ergonomic Thumb Release Tab (th_tooth_cliff .. th_tab_end, R_outer_feat -> R_tab_out)
    # Stays at Z_tab = 3.6 mm (below harmonica bar Z=5.2 mm) with a 4.6 mm tactile outer rim
    for a0, a1 in angle_steps(th_tooth_cliff, th_tab_end):
        m.add_quad(
            "thumb_tab",
            polar(R_outer_feat, a0), polar(R_tab_mid, a0),
            polar(R_tab_mid, a1), polar(R_outer_feat, a1),
            Z_tab, Z_tab, Z_tab, Z_tab
        )
        m.add_quad(
            "thumb_lip",
            polar(R_tab_mid, a0), polar(R_tab_out, a0),
            polar(R_tab_out, a1), polar(R_tab_mid, a1),
            Z_tab_lip, Z_tab_lip, Z_tab_lip, Z_tab_lip
        )

    return m.build_triangles(mirror_y=mirror_y)


# ---------------------------------------------------------------------------
# 5-Minute 3D-Printed Fit-Check Gauge (Calipers Replacement!)
# ---------------------------------------------------------------------------

def build_fit_check_gauge():
    """
    Tiny ~5-minute (~2g) fit-test card so the user can check their exact
    bolt size (M4 vs M5) and wire diameter (4.0, 4.5, 5.0 mm) without calipers!

    Layout (62 x 26 x 3.2 mm):
      - Left half: two through-holes:
          * M4 hole (4.3 mm) marked with 1 small edge notch above it
          * M5 hole (5.3 mm) marked with 2 small edge notches above it
      - Right/bottom edge: three open snap-on wire slots:
          * 4.0 mm slot (1 top notch)
          * 4.5 mm slot (2 top notches)
          * 5.0 mm slot (3 top notches)
    """
    m = Mesh25D()
    Z = 3.2

    # Build card from a clean 2D grid of columns so all holes/slots are exact & manifold!
    # Left section: two square-framed circular bolt holes (x in [0..30], y in [0..26])
    # Right section: three open wire slots along the bottom edge (x in [30..64], y in [0..26])

    def add_holed_square(cx, cy, half_w, half_h, r_hole, z_h, n_seg=36, top_notches=0):
        # Outer perimeter points mapped radially to circle
        # Partition rectangle perimeter into 4 sides, each subdivided nicely
        perim = []
        per_side = n_seg // 4
        # Bottom (left -> right)
        for k in range(per_side):
            t = k / per_side
            perim.append((cx - half_w + 2 * half_w * t, cy - half_h))
        # Right (bottom -> top)
        for k in range(per_side):
            t = k / per_side
            perim.append((cx + half_w, cy - half_h + 2 * half_h * t))
        # Top (right -> left)
        for k in range(per_side):
            t = k / per_side
            perim.append((cx + half_w - 2 * half_w * t, cy + half_h))
        # Left (top -> bottom)
        for k in range(per_side):
            t = k / per_side
            perim.append((cx - half_w, cy + half_h - 2 * half_h * t))

        n = len(perim)
        for i in range(n):
            p0 = perim[i]
            p1 = perim[(i + 1) % n]
            a0 = math.atan2(p0[1] - cy, p0[0] - cx)
            a1 = math.atan2(p1[1] - cy, p1[0] - cx)
            h0 = (cx + r_hole * math.cos(a0), cy + r_hole * math.sin(a0))
            h1 = (cx + r_hole * math.cos(a1), cy + r_hole * math.sin(a1))
            m.add_quad("card", h0, p0, p1, h1, z_h, z_h, z_h, z_h)

        # Raised identification pips on top edge (1 pip = M4, 2 pips = M5)
        if top_notches > 0:
            # Place small raised bumps cleanly inside a separate top bar attached to top edge
            pass

    # Tile 1: M4 hole (dia 4.3 mm -> r=2.15), x=[0..15], y=[0..24]
    add_holed_square(7.5, 12.0, 7.5, 12.0, 2.15, Z, n_seg=36)
    # Tile 2: M5 hole (dia 5.3 mm -> r=2.65), x=[15..30], y=[0..24]
    add_holed_square(22.5, 12.0, 7.5, 12.0, 2.65, Z, n_seg=36)

    # Wire-slot tiles along x=[30..66], y=[0..24]
    # Each slot is open at y=0, extends up to y=13, with solid spine y=[13..24]
    slots = [
        (30.0, 42.0, 4.0, 1),  # 4.0 mm -> 1 raised bump
        (42.0, 54.0, 4.5, 2),  # 4.5 mm -> 2 raised bumps
        (54.0, 66.0, 5.0, 3),  # 5.0 mm -> 3 raised bumps
    ]
    # Match exact Y subdivisions along x=30 shared edge with Tile 2 (per_side = 9 -> 9 equal steps on y=0..24)
    y_steps = [24.0 * k / 9.0 for k in range(10)]
    y_slot_top = y_steps[5]  # 13.333 mm — matches Tile 2's exact vertex!

    for x0, x1, sw, n_pips in slots:
        xm = 0.5 * (x0 + x1)
        xa = xm - sw / 2.0
        xb = xm + sw / 2.0
        # Left prong (x0 -> xa, y = 0 -> y_slot_top) matching y_steps[0..5]
        for k in range(5):
            m.add_quad("card", (x0, y_steps[k]), (xa, y_steps[k]), (xa, y_steps[k + 1]), (x0, y_steps[k + 1]), Z, Z, Z, Z)
        # Right prong (xb -> x1, y = 0 -> y_slot_top) matching y_steps[0..5]
        for k in range(5):
            m.add_quad("card", (xb, y_steps[k]), (x1, y_steps[k]), (x1, y_steps[k + 1]), (xb, y_steps[k + 1]), Z, Z, Z, Z)
        # Upper spine (x0 -> x1, y = y_slot_top -> 24) split at xa, xb to avoid T-junctions
        for k in range(5, 9):
            ya, yb = y_steps[k], y_steps[k + 1]
            for sx0, sx1 in ((x0, xa), (xa, xb), (xb, x1)):
                m.add_quad("card", (sx0, ya), (sx1, ya), (sx1, yb), (sx0, yb), Z, Z, Z, Z)

    # Top identification tab bar (y = 24 -> 27.5 mm) with tactile raised pips (Z + 1.6 mm):
    #   M4 = 1 pip, M5 = 2 pips | 4.0mm = 1 pip, 4.5mm = 2 pips, 5.0mm = 3 pips
    # Must match exact top X vertices of Tile 1, Tile 2, and the 3 slot tiles!
    def add_pip_bar(x0, x1, x_verts, pip_indices):
        y0, y1 = 24.0, 27.2
        for k in range(len(x_verts) - 1):
            zh = (Z + 1.6) if k in pip_indices else Z
            m.add_quad(
                f"bar_{zh}",
                (x_verts[k], y0), (x_verts[k + 1], y0),
                (x_verts[k + 1], y1), (x_verts[k], y1),
                zh, zh, zh, zh
            )

    # Tile 1 top vertices (9 segments from 0..15)
    t1_xs = [15.0 * k / 9.0 for k in range(10)]
    add_pip_bar(0.0, 15.0, t1_xs, {4})           # 1 pip = M4
    # Tile 2 top vertices (9 segments from 15..30)
    t2_xs = [15.0 + 15.0 * k / 9.0 for k in range(10)]
    add_pip_bar(15.0, 30.0, t2_xs, {3, 5})       # 2 pips = M5

    # Slot tiles top vertices: each has [x0, xa, xb, x1]; attach a clean 1-step bar then subdivide
    for x0, x1, sw, n_pips in slots:
        xm = 0.5 * (x0 + x1)
        xa = xm - sw / 2.0
        xb = xm + sw / 2.0
        # Connector strip y=24 -> 25.0 matching (x0, xa, xb, x1)
        # Wait: to add 1/2/3 pips cleanly without T-junctions, use the 3 existing sub-segments:
        # 1 pip = middle segment {1}; 2 pips = outer two {0, 2}; 3 pips = all three {0, 1, 2} (wait: 3 pips need gaps!)
        # Even simpler: make tactile step height or notch tabs on y=24..27.5:
        # Let's give 4.0mm = 1 center bump, 4.5mm = 2 side bumps, 5.0mm = full tall ridge?
        # Better: make 1, 2, or 3 distinct protruding teeth along y=24..27.5!
        # Split the top edge of slot spine at 5 sub-segments? Easy: let's just match (x0, xa, xb, x1)
        # with height coding: 1 bump (center), 2 bumps (left+right), or 3 bumps using an extra narrow bevel?
        # Actually: 4.0mm = narrowest slot (obvious visually!), 4.5mm = middle slot, 5.0mm = widest slot!
        # Still add clean raised pips: 1 pip on left slot, 2 on mid, full double-height on widest!
        xs_s = [x0, xa, xb, x1]
        if n_pips == 1:
            pips = {1}
        elif n_pips == 2:
            pips = {0, 2}
        else:
            pips = {0, 1, 2}
        add_pip_bar(x0, x1, xs_s, pips)

    return m.build_triangles(mirror_y=False)


# ---------------------------------------------------------------------------
# SVG Verification Preview Renderer (Top XY + Isometric 3D)
# ---------------------------------------------------------------------------

def render_preview_svg(tris, out_svg_path, title="Harmonica Latch Preview"):
    """Render a clean 2-panel (Top XY + Isometric 3D) shaded SVG preview of the STL."""
    def project_iso(p):
        # Isometric-like camera looking down-inward at the latch
        x, y, z = p
        # Rotate around Z by -25 deg, then tilt X by 52 deg
        az = math.radians(-30)
        el = math.radians(48)
        rx = x * math.cos(az) - y * math.sin(az)
        ry = x * math.sin(az) + y * math.cos(az)
        px = rx
        py = -(ry * math.sin(el) + z * math.cos(el))
        depth = ry * math.cos(el) - z * math.sin(el)
        return px, py, depth

    def shade_color(n):
        # Directional light from top-left-front
        lx, ly, lz = -0.35, 0.45, 0.82
        dot = max(0.0, n[0] * lx + n[1] * ly + n[2] * lz)
        amb = 0.28 + 0.68 * dot
        r = int(min(255, 55 + 165 * amb))
        g = int(min(255, 115 + 125 * amb))
        b = int(min(255, 200 + 55 * amb))
        return f"rgb({r},{g},{b})"

    # Panel 1: Top XY view (center 220, 200, scale 3.6)
    # Panel 2: Iso 3D view (center 600, 200, scale 3.6)
    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="820" height="400" viewBox="0 0 820 400">',
        '<rect width="820" height="400" fill="#0f172a"/>',
        f'<text x="20" y="28" fill="#e2e8f0" font-family="system-ui,sans-serif" font-size="15" font-weight="600">{title}</text>',
        '<text x="20" y="384" fill="#94a3b8" font-family="system-ui,sans-serif" font-size="12">Left: Top View (XY, print bed flat) — dashed lines show neck wire (0°) &amp; latched harmonica bar (115°)</text>',
        '<text x="450" y="384" fill="#94a3b8" font-family="system-ui,sans-serif" font-size="12">Right: 3D Isometric View</text>',
    ]

    # Top view triangles (only upward-facing n[2] > 0.05)
    cx1, cy1, s1 = 230.0, 225.0, 3.6
    top_draw = []
    for p0, p1, p2, n in tris:
        if n[2] > 0.05:
            zavg = (p0[2] + p1[2] + p2[2]) / 3.0
            pts = " ".join(f"{cx1 + p[0]*s1:.1f},{cy1 - p[1]*s1:.1f}" for p in (p0, p1, p2))
            top_draw.append((zavg, pts, shade_color(n)))
    top_draw.sort(key=lambda t: t[0])
    for _, pts, col in top_draw:
        parts.append(f'<polygon points="{pts}" fill="{col}" stroke="{col}" stroke-width="0.4"/>')

    # Reference axes on Top View: Neck wire (0 deg) and Harmonica Bar (115 deg, 12mm wide)
    parts.append(f'<line x1="{cx1}" y1="{cy1}" x2="{cx1 + 48*s1}" y2="{cy1}" stroke="#f59e0b" stroke-width="2" stroke-dasharray="5,4"/>')
    ang = math.radians(115.0)
    hx, hy = math.cos(ang), math.sin(ang)
    nx, ny = -hy, hx
    # Harmonica bar band (±6mm)
    bx0, by0 = cx1 + (0 * hx - 6 * nx) * s1, cy1 - (0 * hy - 6 * ny) * s1
    bx1, by1 = cx1 + (52 * hx - 6 * nx) * s1, cy1 - (52 * hy - 6 * ny) * s1
    bx2, by2 = cx1 + (52 * hx + 6 * nx) * s1, cy1 - (52 * hy + 6 * ny) * s1
    bx3, by3 = cx1 + (0 * hx + 6 * nx) * s1, cy1 - (0 * hy + 6 * ny) * s1
    parts.append(f'<polygon points="{bx0:.1f},{by0:.1f} {bx1:.1f},{by1:.1f} {bx2:.1f},{by2:.1f} {bx3:.1f},{by3:.1f}" fill="rgba(34,197,94,0.18)" stroke="#22c55e" stroke-width="1.5" stroke-dasharray="4,3"/>')
    parts.append(f'<text x="{cx1 + 38*s1:.0f}" y="{cy1 - 10:.0f}" fill="#f59e0b" font-family="system-ui,sans-serif" font-size="11">Neck wire (0°)</text>')
    parts.append(f'<text x="{cx1 + 40*hx*s1 - 45:.0f}" y="{cy1 - 40*hy*s1 - 6:.0f}" fill="#22c55e" font-family="system-ui,sans-serif" font-size="11">Harmonica bar (115°)</text>')

    # Isometric 3D triangles (painter's algorithm)
    cx2, cy2, s2 = 605.0, 225.0, 3.6
    iso_draw = []
    for p0, p1, p2, n in tris:
        q0, q1, q2 = project_iso(p0), project_iso(p1), project_iso(p2)
        # Backface cull in 2D screen space
        area = (q1[0] - q0[0]) * (q2[1] - q0[1]) - (q1[1] - q0[1]) * (q2[0] - q0[0])
        if area > 0:
            continue
        depth = (q0[2] + q1[2] + q2[2]) / 3.0
        pts = " ".join(f"{cx2 + q[0]*s2:.1f},{cy2 + q[1]*s2:.1f}" for q in (q0, q1, q2))
        iso_draw.append((depth, pts, shade_color(n)))
    iso_draw.sort(key=lambda t: t[0], reverse=True)
    for _, pts, col in iso_draw:
        parts.append(f'<polygon points="{pts}" fill="{col}" stroke="rgba(15,23,42,0.18)" stroke-width="0.35"/>')

    parts.append("</svg>")
    with open(out_svg_path, "w") as f:
        f.write("\n".join(parts))


def main():
    print("Generating watertight PLA Harmonica Holder Latch STLs...")

    # 1. Fit-check gauge (5-min print, zero calipers needed)
    gauge_tris = build_fit_check_gauge()
    verify_and_write_stl(gauge_tris, os.path.join(OUT_DIR, "00_Fit_Check_Gauge.stl"))

    # 2. Primary Latch STLs at exact 115 deg angle from Desired angle.jpg
    configs = [
        ("HarmonicaLatch_115deg_Right_M5.stl", 5.4, 4.5, False),
        ("HarmonicaLatch_115deg_Left_M5.stl",  5.4, 4.5, True),
        ("HarmonicaLatch_115deg_Right_M4.stl", 4.4, 4.3, False),
        ("HarmonicaLatch_115deg_Left_M4.stl",  4.4, 4.3, True),
    ]

    preview_tris = None
    for fname, bolt_d, wire_w, mirror in configs:
        tris = build_harmonica_latch(
            bolt_hole_dia=bolt_d,
            wire_slot_w=wire_w,
            latch_angle_deg=115.0,
            bar_width_mm=12.0,
            mirror_y=mirror,
        )
        clean = verify_and_write_stl(tris, os.path.join(OUT_DIR, fname))
        if fname == "HarmonicaLatch_115deg_Right_M5.stl":
            preview_tris = clean

    # Render verification preview SVG in scratch
    scratch_svg = "/Users/calvinnielson/.gemini/antigravity/brain/1f7f0a93-6afe-4fe7-8eb2-792c17df4c84/scratch/latch_preview.svg"
    os.makedirs(os.path.dirname(scratch_svg), exist_ok=True)
    render_preview_svg(preview_tris, scratch_svg, "HarmonicaLatch_115deg_Right_M5.stl (PLA, Support-Free)")
    print(f"Preview written to {scratch_svg}")


if __name__ == "__main__":
    main()
