"""
Keyfob metal jacket – parametric flat-pattern generator.

Run with FreeCAD's bundled Python (has numpy / scipy / shapely / matplotlib):
    /Applications/FreeCAD.app/Contents/Resources/bin/python src/jacket/make_jacket.py
(or any Python 3.10+ with numpy, scipy, shapely>=2.1, matplotlib)

Outputs:
    fabrication/keyfob_jacket_CUT.dxf / .svg     laser cut file (cut contours only, mm)
    fabrication/keyfob_jacket_MARK.svg         optional bend-line tick marks (light fiber mark, inside face)
    fabrication/keyfob_jacket_FLAT.dxf         flat pattern with CUT / BEND_UP / BEND_DOWN / MARK / NOTES layers
    fabrication/keyfob_jacket_DRAWING.pdf      1:1 shop drawing (flat, bend table, notes)
    build/fold_data.npz                 triangulated sheet + per-frame fold states (for Blender)
    fabrication/jacket_report.json             all derived dimensions + fit check

Geometry convention
    Flat pattern frame: X = length of the jacket (0 = inner face of the closed-end flap,
    +X toward the open end), Y = unrolled cross-section, +Z = INSIDE face of the jacket.
    Every "UP" bend folds toward the viewer when the inside face is up (as drawn).
"""
import json, math, os, sys
import numpy as np
from scipy.spatial import ConvexHull
import shapely
from shapely.geometry import box, Point, Polygon, MultiPolygon
from shapely.ops import unary_union

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
FAB = os.path.join(ROOT, "fabrication")      # files to send out (committed)
MEDIA = os.path.join(ROOT, "media")          # images for the README (committed)
BUILD = os.path.join(ROOT, "build")          # intermediates (git-ignored)
for _d in (FAB, MEDIA, BUILD):
    os.makedirs(_d, exist_ok=True)

# ----------------------------------------------------------------------------- parameters
P = dict(
    stl=os.path.join(ROOT, "scan", "keyfob.stl"),
    # material: 304 stainless 2B, 0.5 mm (see README for alternatives)
    material="AISI 304 stainless, 2B finish, annealed",
    t=0.50,          # sheet thickness
    R=0.50,          # inside bend radius (press brake, ~1 x t)
    K=0.42,          # K-factor (air bend, 304, R/t = 1).  Re-measure with a test strip!
    clr_w=0.30,      # total clearance across the width   (0.15 mm per side)
    clr_t=0.30,      # total clearance across the thickness
    end_clr=0.30,    # clearance between fob tip and closed end
    cover=50.0,      # length of fob inside the jacket (taper starts at ~52 mm)
    ear_len=6.0,     # corner ear length (inward from side wall)
    ear_inset=0.60,  # ear inset from side-wall edges (bend relief width / clears B6 radius)
    relief_past=0.50,  # relief depth past the bend tangent line
    # floor lock: tabs on the side-wall free edges -> slots in the floor -> clinched 90 deg
    tab_x=None,      # cavity-x centres of the tabs per side; None = [mid-length]
    tab_w=6.0,       # tab width (along the jacket length)
    tab_through=0.10,  # straight tab length beyond the floor thickness before the clinch bend
    tab_R=0.25,      # clinch bend inside radius (hand-folded around the slot edge)
    tab_leg=2.0,     # clinched leg length (lies flat on the outside of the floor)
    tab_chamfer=0.8,  # 45 deg lead-in chamfer on the tab tip corners
    slot_clr_in=0.25,  # slot clearance on the cavity side of the tab (mandrel blocks inward flex)
    slot_clr_out=0.05,  # slot clearance on the outer side (fingers push the wall onto this edge)
    slot_clr_x=0.40,   # slot clearance per end along the tab width (floor swings in on an arc;
                       # x is located by the B6 hinge, so this play costs no stiffness)
    slot_web=1.25,   # floor material between slot and floor edge (local boss)
    boss_margin=2.0,  # boss length beyond each slot end (at the floor edge)
    boss_chamfer=True,  # 45 deg ramps at the boss ends (no square shoulders to snag)
    notch_r=6.5,     # thumb notch radius (top panel, open end)
    finger_len=10.0, finger_w=5.0, finger_slot=0.60, finger_hole_d=1.0,
    finger_set_deg=2.0,   # inward set of spring fingers (~0.35 mm at the tip)
    corner_r=0.30,   # outside corner rounding of the blank
    nsub=12,         # mesh subdivisions per bend (animation only)
    flip_fob_z=None,  # None = auto-detect button face (+Z); True/False to override

)

t, R, K = P["t"], P["R"], P["K"]
BA90 = math.pi / 2 * (R + K * t)                 # bend allowance, 90 deg
OSSB = R + t                                      # outside setback (90 deg)
BD90 = 2 * OSSB - BA90                            # bend deduction


# ----------------------------------------------------------------------------- fob measurement
def load_stl(path):
    with open(path, "rb") as f:
        head = f.read(84)
    if head[:5] == b"solid" and b"facet" in open(path, "rb").read(512):
        raise SystemExit("ASCII STL not supported – export binary")
    dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    return np.fromfile(path, dtype=dt, offset=84)["v"].astype(np.float64)


def rot(ax, a):
    c, s = math.cos(a), math.sin(a)
    if ax == "x": return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if ax == "y": return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def measure_fob(path):
    tri = load_stl(path)
    V = tri.reshape(-1, 3)
    c = tri.mean(1)
    a = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    mu = (c * a[:, None]).sum(0) / a.sum()
    X = c - mu
    w, E = np.linalg.eigh((X * a[:, None]).T @ X / a.sum())
    E = E[:, ::-1]                                    # columns: long, wide, thin
    if np.linalg.det(E) < 0: E[:, 2] *= -1
    Rp = E.T                                          # p_f = Rp (p - mu)
    H = (V[ConvexHull(V).vertices] - mu) @ Rp.T
    # refine: minimise width + thickness of the bounding box (coarse -> fine)
    best = (1e9, np.eye(3))
    for span, step in ((2.0, 0.25), (0.3, 0.05)):
        base = best[1]
        rng = np.radians(np.arange(-span, span + 1e-9, step))
        for az in rng:
            for ay in rng:
                for ax in rng:
                    M = rot("z", az) @ rot("y", ay) @ rot("x", ax) @ base
                    e = np.ptp(H @ M.T, axis=0)
                    if e[1] + e[2] < best[0]: best = (e[1] + e[2], M)
    M = best[1] @ Rp
    F = (V - mu) @ M.T
    # orientation: trapezoid end (narrower 3 mm in from the tip) -> +X
    x = F[:, 0]
    def width_at(x0): m = np.abs(x - x0) < 0.3; return np.ptp(F[m, 1])
    if width_at(x.max() - 3) > width_at(x.min() + 3):
        M = np.diag([-1, -1, 1]) @ M                 # 180 deg about Z (keeps handedness)
        F = (V - mu) @ M.T
    # top/bottom: the emergency-key release is a deep pocket 14-22 mm from the trapezoid tip
    # on the BOTTOM face.  Count 0.5 mm grid cells with no surface within 1 mm of each face.
    def empty_cells(sgn):
        z = sgn * F[:, 2]; zf = np.percentile(z, 99.9)
        m = (F[:, 0] > F[:, 0].max() - 22) & (F[:, 0] < F[:, 0].max() - 14) & (np.abs(F[:, 1]) < 6) & (z > zf - 1.0)
        occ = set(map(tuple, np.floor(F[m][:, :2] / 0.5).astype(int)))
        return 16 * 24 - len(occ)
    flip = empty_cells(+1) > empty_cells(-1)       # pocket on +Z -> +Z is the bottom -> flip
    if P.get("flip_fob_z") is not None:
        flip = P["flip_fob_z"]
    if flip:
        M = np.diag([1, -1, -1]) @ M                 # 180 deg about X (keeps handedness)
        F = (V - mu) @ M.T
    lo, hi = F.min(0), F.max(0)
    return dict(mu=mu, M=M, lo=lo, hi=hi, ext=hi - lo, F=F)


# ----------------------------------------------------------------------------- flat pattern
def build(fob):
    """v2 layout: cross-shaped blank.  Top panel in the centre, side walls left/right,
    closed-end flap (B5) above it and a single floor panel hinged on the end flap (B6).
    Tabs on the side-wall free edges pass through slots in the floor and are clinched."""
    W_f, T_f = fob["ext"][1], fob["ext"][2]
    Wi = W_f + P["clr_w"]
    Ti = T_f + P["clr_t"]
    Lo = P["cover"] + P["end_clr"]                 # X of the open end
    Xs = R + t                                     # side-wall straight starts here (ear bend)
    Xn = Xs + P["relief_past"]                     # main bend zones start (corner relief)
    LE = Ti - 2 * R                                # end flap straight (B5 -> B6)
    LS = Ti - R                                    # side-wall straight (B3/B4 -> free edge on floor)

    # cross-section unroll across the side walls / top: (name, length)
    segs = [("sideA", LS), ("b3", BA90), ("top", Wi - 2 * R), ("b4", BA90), ("sideB", LS)]
    Y = {}
    y = 0.0
    for n, L in segs:
        Y[n] = (y, y + L); y += L
    yc = sum(Y["top"]) / 2
    y_in0 = Y["top"][0] - R                        # flat Y of the side-A inner face (cavity y = 0)
    half_out = Wi / 2 + t                          # half outer width (end flap / floor)

    regions, bends = {}, {}

    def reg(name, rects, parent, zone=None):
        regions[name] = dict(geom=unary_union(rects), parent=parent, zone=zone)

    def bend(name, parent, o, n, BA, ang, sign, label, axis_len):
        bends[name] = dict(o=np.array(o, float), n=np.array(n, float), BA=BA, angle=ang,
                           sign=sign, parent=parent, label=label, axis=axis_len)

    # tabs on the side-wall free edges (default: one per side at mid-length)
    tab_x = P["tab_x"] if P["tab_x"] else [Lo / 2]
    tw = P["tab_w"] / 2
    t_str = t + P["tab_through"]                   # straight part that passes through the floor
    BAt = math.pi / 2 * (P["tab_R"] + K * t)

    # root
    reg("top", [box(R, Y["top"][0], Lo, Y["top"][1])], None)
    for s, bz, sgn in (("A", "b3", -1), ("B", "b4", +1)):
        side = "side" + s
        edge_line = Y[bz][1] if sgn < 0 else Y[bz][0]      # top-panel edge
        bend(bz, "top", (0, edge_line), (0, sgn), BA90, 90, +1, bz.upper().replace("B", "B"), (Xn, Lo))
        reg(bz, [box(Xn, Y[bz][0], Lo, Y[bz][1])], bz, zone=bz)
        reg(side, [box(Xn, Y[side][0], Lo, Y[side][1]),
                   box(Xs, Y[side][0] + P["ear_inset"], Xn, Y[side][1] - P["ear_inset"])], bz)
        free = Y[side][0] if sgn < 0 else Y[side][1]     # free edge (sits on the floor)
        for k, xc_ in enumerate(tab_x):
            tn = f"tab{s}{k}"
            # straight through-slot part is rigid with the wall
            ys0, ys1 = sorted((free, free + sgn * t_str))
            regions[side]["geom"] = regions[side]["geom"].union(box(xc_ - tw, ys0, xc_ + tw, ys1))
            o_t = free + sgn * t_str
            bend(tn, side, (0, o_t), (0, sgn), BAt, 90, +1, f"T{s}{k + 1}", (xc_ - tw, xc_ + tw))
            yz0, yz1 = sorted((o_t, o_t + sgn * BAt))
            reg(tn + "Z", [box(xc_ - tw, yz0, xc_ + tw, yz1)], tn, zone=tn)
            yl0, yl1 = sorted((o_t + sgn * BAt, o_t + sgn * (BAt + P["tab_leg"])))
            reg(tn + "L", [box(xc_ - tw, yl0, xc_ + tw, yl1)], tn)
    # ears + spring fingers on both side walls
    ear_straight = P["ear_len"] - R
    fx1 = 30.3 + P["finger_len"] / 2               # finger root (open-end side)
    fx0 = fx1 - P["finger_len"]
    fz = 0.5
    fingers = {}
    for s in ("A", "B"):
        side = "side" + s
        y0, y1 = Y[side][0] + P["ear_inset"], Y[side][1] - P["ear_inset"]
        bend("ear" + s, side, (Xs, 0), (-1, 0), BA90, 90, +1, "E" + s, (y0, y1))
        reg("earZ" + s, [box(Xs - BA90, y0, Xs, y1)], "ear" + s, zone="ear" + s)
        reg("ear" + s, [box(Xs - BA90 - ear_straight, y0, Xs - BA90, y1)], "ear" + s)
        # finger centred on the cavity height (Ti/2 from the free edge)
        cy = Y[side][0] + Ti / 2 if s == "A" else Y[side][1] - Ti / 2
        fingers[s] = cy
        fw = P["finger_w"] / 2
        bend("fin" + s, side, (fx1, 0), (-1, 0), fz, P["finger_set_deg"], +1, "F" + s, (cy - fw, cy + fw))
        reg("finZ" + s, [box(fx1 - fz, cy - fw, fx1, cy + fw)], "fin" + s, zone="fin" + s)
        reg("fin" + s, [box(fx0, cy - fw, fx1 - fz, cy + fw)], "fin" + s)
        regions[side]["geom"] = regions[side]["geom"].difference(
            regions["fin" + s]["geom"].union(regions["finZ" + s]["geom"]))
    # closed-end flap (B5, from top) and floor (B6, from end flap)
    bend("bE", "top", (R, 0), (-1, 0), BA90, 90, +1, "B5", Y["top"])
    reg("bE", [box(R - BA90, Y["top"][0], R, Y["top"][1])], "bE", zone="bE")
    xe1 = R - BA90
    Xe = xe1 - LE
    reg("endF", [box(Xe, Y["top"][0], xe1, Y["top"][1]),
                 box(Xe, yc - half_out, xe1 - P["relief_past"], yc + half_out)], "bE")
    bend("bF", "endF", (Xe, 0), (-1, 0), BA90, 90, +1, "B6", (yc - half_out, yc + half_out))
    reg("bF", [box(Xe - BA90, yc - half_out, Xe, yc + half_out)], "bF", zone="bF")
    Xf0 = Xe - BA90                                 # floor straight starts (cavity x = R)
    Xf1 = Xf0 - (Lo - R)                            # floor open edge (cavity x = Lo)
    def fx(x_cav): return Xf0 - (x_cav - R)         # cavity x -> flat X on the floor
    floor = [box(Xf1, yc - half_out, Xf0, yc + half_out)]
    slots = []
    ci, co, cxc, web, bm = P["slot_clr_in"], P["slot_clr_out"], P["slot_clr_x"], P["slot_web"], P["boss_margin"]
    for xc_ in tab_x:
        xa, xb = sorted((fx(xc_ - tw - cxc), fx(xc_ + tw + cxc)))
        for ya, yb, yboss in ((y_in0 - t - co, y_in0 + ci, y_in0 - t - co - web),
                              (y_in0 + Wi - ci, y_in0 + Wi + t + co, y_in0 + Wi + t + co + web)):
            slots.append(box(xa, ya, xb, yb))
            edge = y_in0 - t if yboss < ya else y_in0 + Wi + t          # nominal floor edge
            proud = abs(yboss - edge)
            ch = proud if P["boss_chamfer"] else 0.0
            assert xa - bm + ch <= xa - 0.3, "boss chamfer would thin the web at the slot ends"
            floor.append(Polygon([(xa - bm, edge), (xa - bm + ch, yboss), (xb + bm - ch, yboss),
                                  (xb + bm, edge)]).buffer(0))                      # local boss
    reg("floor", floor, "bF")

    # ---- cut outline
    outline = unary_union([r["geom"] for r in regions.values()])
    cutouts = list(slots)
    c_ = P["tab_chamfer"]
    if c_ > 0:                                     # lead-in chamfers on the tab tips
        for s, sgn in (("A", -1), ("B", +1)):
            free = Y["side" + s][0] if sgn < 0 else Y["side" + s][1]
            tip = free + sgn * (t_str + BAt + P["tab_leg"])
            for xc_ in tab_x:
                for xe_, dx in ((xc_ - tw, +1), (xc_ + tw, -1)):
                    cutouts.append(Polygon([(xe_ - dx, tip + sgn), (xe_ + dx * c_, tip + sgn),
                                            (xe_ + dx * c_, tip), (xe_, tip - sgn * c_), (xe_ - dx, tip - sgn * c_)]))
    for s in ("A", "B"):
        cy = fingers[s]
        fw = P["finger_w"] / 2
        g = P["finger_slot"]
        cutouts.append(box(fx0 - g, cy - fw - g, fx1, cy + fw + g).difference(box(fx0, cy - fw, fx1 + 1, cy + fw)))
        for sgn in (-1, 1):
            cutouts.append(Point(fx1, cy + sgn * (fw + g / 2)).buffer(P["finger_hole_d"] / 2, quad_segs=16))
    cutouts.append(Point(Lo, yc).buffer(P["notch_r"], quad_segs=32))
    o = outline.buffer(0.25, join_style="round", quad_segs=8).buffer(-0.25, join_style="round", quad_segs=8)
    o = o.difference(unary_union(cutouts))
    r = P["corner_r"]
    o = o.buffer(-r, join_style="round", quad_segs=8).buffer(r, join_style="round", quad_segs=8)
    # lead-in: round the tab tips more generously so they find the slots
    o = shapely.set_precision(o, 1e-4)
    if isinstance(o, MultiPolygon):
        raise SystemExit("outline split into several pieces – check parameters")
    for sl in slots:   # slots must survive the corner rounding intact
        a_ = o.intersection(sl).area; assert a_ < 1e-3 * sl.area, f"slot filled by rounding ({a_:.4f} of {sl.area:.3f} mm2)"

    geo = dict(Wi=Wi, Ti=Ti, Lo=Lo, Xs=Xs, Xn=Xn, LE=LE, LS=LS, Y=Y, yc=yc, Xe=Xe, Xf0=Xf0, Xf1=Xf1,
               y_in0=y_in0, fx0=fx0, fx1=fx1, tab_x=tab_x, t_str=t_str, BAt=BAt, slots=slots)
    return o, regions, bends, geo


# ----------------------------------------------------------------------------- fold kinematics
def chain_of(regions, bends, rname):
    ch = []
    b = regions[rname]["parent"]
    while b is not None:
        ch.append(b)
        b = regions[bends[b]["parent"]]["parent"]
    return ch[::-1]        # root-most first


def fold_points(P2, rname, regions, bends, ang):
    """P2: (N,2) flat points of region rname; ang: dict bend -> angle (rad). Returns (N,3)."""
    p = np.column_stack([P2, np.zeros(len(P2))])
    zh = np.array([0, 0, 1.0])
    ch = chain_of(regions, bends, rname)
    zone = regions[rname]["zone"]
    for i, bn in enumerate(reversed(ch)):          # leaf first
        b = bends[bn]
        th = ang.get(bn, 0.0)
        o = np.array([*b["o"], 0.0]); n = np.array([*b["n"], 0.0]); d = np.cross(zh, n)
        s = b["sign"]; BA = b["BA"]
        if th < 1e-6:
            if bn == zone:
                continue
            continue                               # flat: identity (zone + downstream)
        rho = BA / th
        nn = n * math.cos(th) + s * zh * math.sin(th)
        zz = zh * math.cos(th) - s * n * math.sin(th)
        if bn == zone and i == 0:
            u = (p - o) @ n; v = (p - o) @ d
            phi = th * np.clip(u, 0, BA) / BA
            p = o + np.outer(v, d) + np.outer(rho * np.sin(phi), n) + np.outer(s * rho * (1 - np.cos(phi)), zh)
        else:
            E = o + rho * math.sin(th) * n + s * rho * (1 - math.cos(th)) * zh
            q = p - (o + BA * n)
            p = E + np.outer(q @ n, nn) + np.outer(q @ d, d) + np.outer(q @ zh, zz)
    return p


SCHEDULE = [  # (bend(s), start frame, end frame, caption)
    (("b3",), 15, 55, "1  Press brake: side wall A  B3  90°"),
    (("b4",), 60, 100, "2  Press brake: side wall B  B4  90°  (U-channel)"),
    (("earA", "earB"), 105, 125, "3  Fold corner ears EA + EB  90° inward"),
    (("bE",), 130, 165, "4  Fold the closed-end flap B5  90° over the ears"),
    (("bF",), 170, 215, "5  Close the floor B6  90° on the mandrel – tabs enter the slots"),
    ("TABS", 220, 245, "6  Clinch tabs TA + TB  90° flat under the floor"),
    (("finA", "finB"), 250, 262, "7  Set the spring fingers ~0.35 mm inward"),
]
FOLD_END = 266


def angles_at(frame, bends):
    a = {}
    for names, f0, f1, _ in SCHEDULE:
        if names == "TABS":
            names = [n for n in bends if n.startswith("tab")]
        s = min(max((frame - f0) / (f1 - f0), 0), 1)
        s = s * s * (3 - 2 * s)
        for n in names:
            a[n] = math.radians(bends[n]["angle"]) * s
    return a


# ----------------------------------------------------------------------------- mesh for animation
def triangulate(outline, regions, bends, nsub):
    verts, tris, rid = [], [], []
    names = list(regions)
    for k, rn in enumerate(names):
        r = regions[rn]
        g = outline.intersection(r["geom"])
        pieces = []
        if r["zone"]:
            b = bends[r["zone"]]
            n = b["n"]; o = b["o"]; BA = b["BA"]
            # strips perpendicular to n
            for j in range(nsub):
                u0, u1 = BA * j / nsub, BA * (j + 1) / nsub
                if abs(n[0]) > 0.5:
                    x0, x1 = sorted((o[0] + n[0] * u0, o[0] + n[0] * u1))
                    strip = box(x0, -1e3, x1, 1e3)
                else:
                    y0, y1 = sorted((o[1] + n[1] * u0, o[1] + n[1] * u1))
                    strip = box(-1e3, y0, 1e3, y1)
                pieces.append(g.intersection(strip))
        else:
            pieces = [g]
        for pc in pieces:
            for poly in getattr(pc, "geoms", [pc]):
                if poly.geom_type != "Polygon" or poly.area < 1e-6:
                    continue
                for tr in shapely.constrained_delaunay_triangles(poly).geoms:
                    c = np.array(tr.exterior.coords)[:3]
                    if abs(Polygon(c).area) < 1e-9: continue
                    base = len(verts)
                    verts.extend(c.tolist()); tris.append([base, base + 1, base + 2]); rid.append(k)
    V = np.array(verts); T = np.array(tris); rid = np.array(rid)
    return V, T, rid, names


# ----------------------------------------------------------------------------- writers
def polys_of(geom):
    out = []
    for poly in getattr(geom, "geoms", [geom]):
        out.append(np.array(poly.exterior.coords))
        for h in poly.interiors: out.append(np.array(h.coords))
    return out


def to_draw(xy, X0):
    """flat (X,Y) -> drawing (u,v): rotation, keeps the inside face toward the viewer."""
    xy = np.asarray(xy, float)
    return np.column_stack([xy[:, 1], X0 - xy[:, 0]])


def write_dxf(path, layers):
    """layers: {name: dict(color=int, polys=[...], lines=[...], texts=[(u,v,h,str)])}"""
    L = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "9", "$INSUNITS", "70", "4",
         "0", "ENDSEC", "0", "SECTION", "2", "TABLES", "0", "TABLE", "2", "LAYER", "70", str(len(layers))]
    for n, d in layers.items():
        L += ["0", "LAYER", "2", n, "70", "0", "62", str(d["color"]), "6", "CONTINUOUS"]
    L += ["0", "ENDTAB", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]
    for n, d in layers.items():
        for pl in d.get("polys", []):
            pts = pl[:-1] if np.allclose(pl[0], pl[-1]) else pl
            L += ["0", "POLYLINE", "8", n, "66", "1", "70", "1", "10", "0", "20", "0", "30", "0"]
            for x, y in pts:
                L += ["0", "VERTEX", "8", n, "10", f"{x:.4f}", "20", f"{y:.4f}", "30", "0"]
            L += ["0", "SEQEND", "8", n]
        for (a, b) in d.get("lines", []):
            L += ["0", "LINE", "8", n, "10", f"{a[0]:.4f}", "20", f"{a[1]:.4f}", "30", "0",
                  "11", f"{b[0]:.4f}", "21", f"{b[1]:.4f}", "31", "0"]
        for (x, y, h, s) in d.get("texts", []):
            L += ["0", "TEXT", "8", n, "10", f"{x:.3f}", "20", f"{y:.3f}", "30", "0", "40", f"{h}", "1", s]
    L += ["0", "ENDSEC", "0", "EOF"]
    open(path, "w").write("\n".join(L) + "\n")


def write_svg(path, polys, lines, umin, vmax, W, H, color):
    def P(u, v): return f"{u - umin:.4f},{vmax - v:.4f}"
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.3f}mm" height="{H:.3f}mm" viewBox="0 0 {W:.3f} {H:.3f}">',
         f'<g fill="none" stroke="{color}" stroke-width="0.05">']
    for pl in polys:
        s.append('<path d="M ' + " L ".join(P(u, v) for u, v in pl) + ' Z"/>')
    for a, b in lines:
        s.append(f'<path d="M {P(*a)} L {P(*b)}"/>')
    s += ["</g>", "</svg>"]
    open(path, "w").write("\n".join(s))


# ----------------------------------------------------------------------------- main
def main():
    preview = "--preview" in sys.argv     # drawing only, into build/preview (fabrication untouched)
    print("measuring fob ...")
    fob = measure_fob(P["stl"])
    L_f, W_f, T_f = fob["ext"]
    print(f"  fob envelope  L {L_f:.2f}  W {W_f:.2f}  T {T_f:.2f} mm")
    outline, regions, bends, g = build(fob)
    Wi, Ti, Lo = g["Wi"], g["Ti"], g["Lo"]

    # ---- fit check against the scan (cavity frame: x from end-flap inner face,
    #      y from side-A inner face, z from inner floor)
    F = fob["F"]
    xc = F[:, 0] - fob["lo"][0] + P["end_clr"]
    yc_ = F[:, 1] - (fob["lo"][1] + fob["hi"][1]) / 2 + Wi / 2
    zc = F[:, 2] - (fob["lo"][2] + fob["hi"][2]) / 2 + Ti / 2
    ear_hit = int(np.sum((xc < t + 0.05) & ((yc_ < P["ear_len"]) | (yc_ > Wi - P["ear_len"]))))
    inside = xc <= Lo
    fin_in = P["finger_len"] * math.tan(math.radians(P["finger_set_deg"]))
    fit = dict(
        clearance_width_per_side=(Wi - W_f) / 2, clearance_thickness_per_side=(Ti - T_f) / 2,
        fob_length_inside=float(Lo - P["end_clr"]), fob_length_exposed=float(L_f - (Lo - P["end_clr"])),
        fob_max_width_inside=float(np.ptp(yc_[inside])), fob_max_thick_inside=float(np.ptp(zc[inside])),
        ear_interference_points=ear_hit,
        spring_finger_tip_inset=fin_in, spring_finger_preload_per_side=fin_in - (Wi - W_f) / 2,
    )
    print("  fit:", json.dumps({k: round(v, 3) for k, v in fit.items()}))
    assert ear_hit == 0, "corner ears hit the fob"

    # ---- drawing transforms
    allpts = np.vstack(polys_of(outline))
    X0 = allpts[:, 0].max()
    cut_d = [to_draw(pl, X0) for pl in polys_of(outline)]
    D = np.vstack(cut_d)
    umin, vmin = D.min(0); umax, vmax = D.max(0)
    blankW, blankH = umax - umin, vmax - vmin

    # bend centre lines (flat) clipped to the outline
    blines = []
    for bn, b in bends.items():
        o, n = b["o"], b["n"]
        c = o + n * b["BA"] / 2
        a0, a1 = b["axis"]
        if abs(n[0]) > 0.5:   # line along Y at X = c[0]
            seg = [(c[0], a0), (c[0], a1)]
        else:
            seg = [(a0, c[1]), (a1, c[1])]
        blines.append((bn, b, seg))

    up_lines, dn_lines, marks, texts = [], [], [], []
    for bn, b, seg in blines:
        ln = to_draw(np.array(seg), X0)
        (up_lines if b["sign"] > 0 else dn_lines).append((ln[0], ln[1]))
        dvec = (ln[1] - ln[0]) / np.linalg.norm(ln[1] - ln[0])
        mk = min(2.0, 0.3 * np.linalg.norm(ln[1] - ln[0]))
        marks += [(ln[0], ln[0] + dvec * mk), (ln[1] - dvec * mk, ln[1])]
        mid = 0.78 * ln[0] + 0.22 * ln[1]   # near the closed-end end, clear of fingers
        texts.append((mid[0] + 0.4, mid[1] + 0.4, 1.2,
                      f"{b['label']} {'UP' if b['sign'] > 0 else 'DN'} {b['angle']:g}"))

    for sl in g["slots"]:
        c_ = to_draw(np.array(sl.centroid.coords), X0)[0]
        texts.append((c_[0] + 0.9, c_[1] - 0.5, 1.0, "SLOT"))
    if preview:
        pass
    else:
      write_dxf(os.path.join(FAB, "keyfob_jacket_CUT.dxf"), {"CUT": dict(color=7, polys=cut_d)})
      write_dxf(os.path.join(FAB, "keyfob_jacket_FLAT.dxf"), {
        "CUT": dict(color=7, polys=cut_d),
        "BEND_UP": dict(color=5, lines=up_lines),
        "BEND_DOWN": dict(color=1, lines=dn_lines),
        "MARK": dict(color=3, lines=marks),
        "NOTES": dict(color=8, texts=texts + [(umin, vmin - 4, 2.0,
                      f"KEYFOB JACKET  t={t} {P['material']}  R={R} K={K}  INSIDE FACE UP")]),
    })
      json.dump(dict(cut=[pl.tolist() for pl in cut_d],
                     up=[[a.tolist(), b2.tolist()] for a, b2 in up_lines],
                     down=[[a.tolist(), b2.tolist()] for a, b2 in dn_lines], t=t),
                open(os.path.join(BUILD, "flat_geometry.json"), "w"))
      write_svg(os.path.join(FAB, "keyfob_jacket_CUT.svg"), cut_d, [], umin, vmax, blankW, blankH, "#ff0000")
      write_svg(os.path.join(FAB, "keyfob_jacket_MARK.svg"), [], marks, umin, vmax, blankW, blankH, "#0000ff")

    # ---- shop drawing (1:1 on A4 landscape)
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    pw, ph = 297, 210
    fig = plt.figure(figsize=(pw / 25.4, ph / 25.4))
    ox, oy = 12, 40                                   # paper mm of drawing origin
    ax = fig.add_axes([ox / pw, oy / ph, (blankW + 10) / pw, (blankH + 10) / ph])
    ax.set_xlim(umin - 5, umax + 5); ax.set_ylim(vmin - 5, vmax + 5); ax.axis("off")
    for pl in cut_d: ax.plot(pl[:, 0], pl[:, 1], "k-", lw=0.6)
    for a, b2 in up_lines: ax.plot([a[0], b2[0]], [a[1], b2[1]], color="#1060d0", ls=(0, (4, 2)), lw=0.5)
    for a, b2 in dn_lines: ax.plot([a[0], b2[0]], [a[1], b2[1]], color="#d02020", ls=(0, (4, 2)), lw=0.5)
    for x, y, h, s in texts: ax.text(x, y, s, fontsize=4.2, color="#333")
    # overall dims
    ax.annotate("", (umin, vmin - 2.5), (umax, vmin - 2.5), arrowprops=dict(arrowstyle="<->", lw=0.4))
    ax.text((umin + umax) / 2, vmin - 4.5, f"{blankW:.2f}", ha="center", fontsize=5)
    ax.annotate("", (umax + 2.5, vmin), (umax + 2.5, vmax), arrowprops=dict(arrowstyle="<->", lw=0.4))
    ax.text(umax + 3.2, (vmin + vmax) / 2, f"{blankH:.2f}", rotation=90, va="center", fontsize=5)
    # 50 mm scale check bar
    fig.add_artist(plt.Line2D([ox / pw, (ox + 50) / pw], [18 / ph, 18 / ph], color="k", lw=1.2))
    fig.text(ox / pw, 13 / ph, "50 mm scale check – print at 100 % (no fit-to-page)", fontsize=6)
    # bend table – Y from the side-A free edge, X from the open edge of the top panel
    Yd = g["Y"]
    def ctr(n): return sum(Yd[n]) / 2
    nt = len(g["tab_x"])
    rows = [
        ("1", "B3", "UP 90°", f"{ctr('b3'):.3f} from side-A edge", "brake"),
        ("2", "B4", "UP 90°", f"{ctr('b4'):.3f} from side-A edge", "brake (U-channel)"),
        ("3", "EA/EB", "UP 90°", "closed-end ears", "pliers / hand seamer"),
        ("4", "B5", "UP 90°", f"{Lo - (R - BA90 / 2):.3f} from top open edge", "brake, 35 mm segment"),
        ("5", "B6", "UP 90°", f"{g['LE'] + BA90:.3f} below B5", "close on mandrel, tabs in slots"),
        ("6", "TA/TB", "UP 90°", f"{2 * nt} tabs, clinch inward", "pliers / flat punch"),
        ("7", "FA/FB", f"UP ~{P['finger_set_deg']:g}°", "spring fingers", "set 0.3–0.4 mm in"),
    ]
    tx = (ox + blankW + 22) / pw
    fig.text(tx, 0.93, "KEYFOB JACKET – FLAT PATTERN", fontsize=11, weight="bold")
    info = [
        f"Material: {P['material']},  t = {t:.2f} mm",
        f"Inside bend radius R = {R:.2f}   K = {K:.2f}   BA90 = {BA90:.3f}   BD90 = {BD90:.3f}",
        f"Tabs: {P['tab_w']:g} wide, clinch R {P['tab_R']:.2f} (BA {g['BAt']:.3f}), leg {P['tab_leg']:g}; "
        f"slots {P['tab_w'] + 2 * P['slot_clr_x']:.2f} x {t + P['slot_clr_in'] + P['slot_clr_out']:.2f}",
        f"Cavity (inside): {Wi:.2f} W x {Ti:.2f} T x {Lo:.2f} L mm",
        f"Fob scan: {L_f:.2f} x {W_f:.2f} x {T_f:.2f} mm (+{P['clr_w']:.2f} / +{P['clr_t']:.2f} clearance)",
        f"Blank: {blankW:.2f} x {blankH:.2f} mm, {outline.area:.0f} mm²   Scale 1:1   Units mm",
        "Drawn INSIDE FACE UP.  UP = toward viewer.",
    ]
    for i, s in enumerate(info): fig.text(tx, 0.885 - i * 0.03, s, fontsize=6.5)
    y0 = 0.64
    fig.text(tx, y0, "SEQ  BEND   DIR / ANGLE     LOCATION                    METHOD", fontsize=6, family="monospace", weight="bold")
    for i, r_ in enumerate(rows):
        fig.text(tx, y0 - 0.025 * (i + 1), f"{r_[0]:<4} {r_[1]:<6} {r_[2]:<14}  {r_[3]:<26}  {r_[4]}",
                 fontsize=5.6, family="monospace")
    notes = [
        "NOTES",
        "1. Grain (rolling direction) across the long bends B3/B4 (left-right as drawn).",
        "2. Deburr all edges (esp. slots + tab tips); break the inside edge of the open end.",
        "3. Laser kerf not compensated (fiber ~0.03 mm) – set in CAM if desired.",
        f"4. Overbend ~2-3° for springback. Check 90° on B3/B4 before B5.",
        f"5. Mandrel: {Wi - 0.02:.2f} x {Ti - 0.02:.2f} mm bar, R0.5 corners, >= 60 long",
        "   (steel/alu) – insert from the open end, close B6 over it in a vise.",
        "6. Side-wall edges sit on the floor's inside face; tabs pass through the slots.",
        "7. Test strip first: bend 3 x 20 mm flange, measure, re-run with new K.",
    ]
    for i, s in enumerate(notes):
        fig.text(tx, 0.37 - i * 0.028, s, fontsize=6, weight="bold" if i == 0 else None)
    pdir = os.path.join(BUILD, "preview") if preview else FAB
    os.makedirs(pdir, exist_ok=True)
    with PdfPages(os.path.join(pdir, "keyfob_jacket_DRAWING.pdf")) as pdf:
        pdf.savefig(fig)
    fig.savefig(os.path.join(pdir if preview else MEDIA, "drawing.png"), dpi=150)
    plt.close(fig)
    print(f"  blank {blankW:.2f} x {blankH:.2f} mm, area {outline.area:.0f} mm2, BA90 {BA90:.4f}, "
          f"cavity {Wi:.2f} x {Ti:.2f} x {Lo:.2f}")
    if preview:
        print("  preview drawing ->", pdir)
        return

    # ---- fold animation data
    V2, T3, rid, names = triangulate(outline, regions, bends, P["nsub"])
    frames = list(range(0, FOLD_END + 1, 2))
    states = np.zeros((len(frames), len(V2), 3), np.float32)
    vreg = np.zeros(len(V2), int)
    vreg[T3.ravel()] = np.repeat(rid, 3)
    for fi, fr in enumerate(frames):
        ang = angles_at(fr, bends)
        for k, rn in enumerate(names):
            m = vreg == k
            if m.any(): states[fi, m] = fold_points(V2[m], rn, regions, bends, ang)
    # weld duplicate vertices (same flat position)
    key = np.round(V2 / 1e-4).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    states = states[:, first]; T3 = inv[T3]
    T3 = T3[(T3[:, 0] != T3[:, 1]) & (T3[:, 1] != T3[:, 2]) & (T3[:, 0] != T3[:, 2])]
    # fob pose in the animation frame (root = top panel, inside face +Z, cavity above it):
    # 180 deg about X so the fob's button face sits on the top panel (thumb-notch side)
    Mf = np.diag([1.0, -1.0, -1.0]) @ fob["M"]
    ctr_f = np.array([fob["lo"][0], (fob["lo"][1] + fob["hi"][1]) / 2, (fob["lo"][2] + fob["hi"][2]) / 2])
    target = np.array([P["end_clr"], g["yc"], t / 2 + Ti / 2])
    # p_anim = Mf (p - mu) + offset ;  offset s.t. fob tip/centre lands on target
    off = target - np.diag([1.0, -1.0, -1.0]) @ ctr_f
    fob_mat = np.eye(4); fob_mat[:3, :3] = Mf; fob_mat[:3, 3] = off - Mf @ fob["mu"]
    captions = [(f0, f1, c) for _, f0, f1, c in SCHEDULE]
    np.savez_compressed(os.path.join(BUILD, "fold_data.npz"), states=states, tris=T3.astype(np.int32),
                        frames=np.array(frames), fob_mat=fob_mat, t=t, Wi=Wi, Ti=Ti, Lo=Lo, yc=g["yc"],
                        captions=np.array(json.dumps(captions)), fold_end=FOLD_END)
    print(f"  mesh: {len(first)} verts, {len(T3)} tris, {len(frames)} states")

    rep = dict(params=P, BA90=BA90, BD90=BD90, fob_envelope=dict(L=L_f, W=W_f, T=T_f),
               cavity=dict(W=Wi, T=Ti, L=Lo), blank=dict(w=blankW, h=blankH, area_mm2=outline.area),
               cross_section_unroll={k: [round(v[0], 3), round(v[1], 3)] for k, v in g["Y"].items()},
               fit=fit)
    rep["params"] = {k: v for k, v in P.items() if k != "stl"}
    json.dump(rep, open(os.path.join(FAB, "jacket_report.json"), "w"), indent=2, default=float)
    print(f"  blank {blankW:.2f} x {blankH:.2f} mm, BA90 {BA90:.4f}, cavity {Wi:.2f} x {Ti:.2f} x {Lo:.2f}")


if __name__ == "__main__":
    main()
