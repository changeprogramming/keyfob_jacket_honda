"""
Tab / slot alignment check for the v2 jacket.

    /Applications/FreeCAD.app/Contents/Resources/bin/python src/analysis/tab_alignment.py

1. Final position: folds the real flat pattern (same kinematics as the animation) and maps
   each tab into the floor's own coordinates -> clearance to every slot edge.
2. Insertion: sweeps the floor (B6) closed with the tab legs still straight and finds the
   tightest moment of the arc (the floor swings in around the closed-end hinge).
3. Tolerance stack: Monte-Carlo of typical shop errors -> probability the tabs drop in.
Writes analysis/tab_alignment.json and analysis/tab_insertion.png.
"""
import json, math, os, sys
import numpy as np
import shapely
from shapely.geometry import Point

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "jacket"))
import make_jacket as mj  # noqa: E402

ROOT = mj.ROOT
OUT = os.path.join(ROOT, "analysis")
os.makedirs(OUT, exist_ok=True)
t = mj.t


def kabsch(A, B):
    """rigid R,T with B ~ R A + T"""
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    D = np.diag([1, 1, d])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


def floor_frame(regions, bends, ang):
    """returns function 3D -> floor flat coords (X, Y, z_normal)"""
    g = regions["floor"]["geom"]
    pts = np.array(g.exterior.coords)[:-1]
    P3 = mj.fold_points(pts, "floor", regions, bends, ang)
    R, T = kabsch(np.column_stack([pts, np.zeros(len(pts))]), P3)
    return lambda q: (q - T) @ R          # inverse rigid transform (R orthonormal)


def tab_points(geo, s, xc, nx=61, ns=41, upto=None):
    """flat points of the tab (straight + clinch zone + leg) of side s at centre xc"""
    Y = geo["Y"]; side = "side" + s
    free = Y[side][0] if s == "A" else Y[side][1]
    sgn = -1 if s == "A" else 1
    L = geo["t_str"] + geo["BAt"] + mj.P["tab_leg"] if upto is None else upto
    xs = np.linspace(xc - mj.P["tab_w"] / 2, xc + mj.P["tab_w"] / 2, nx)
    ss = np.linspace(0, L, ns)
    XX, SS = np.meshgrid(xs, ss)
    return np.column_stack([XX.ravel(), free + sgn * SS.ravel()]), SS.ravel()


def main():
    # optional overrides:  --set slot_clr_x=0.4 tab_chamfer=0.8
    if "--set" in sys.argv:
        for kv in sys.argv[sys.argv.index("--set") + 1:]:
            k, v = kv.split("="); mj.P[k] = float(v)
    fob = mj.measure_fob(mj.P["stl"])
    outline, regions, bends, geo = mj.build(fob)
    final = {n: math.radians(b["angle"]) for n, b in bends.items()}
    res = dict(final={}, insertion={}, tolerance={})

    # ---------------- 1. final position (tab straight part vs slot)
    to_floor = floor_frame(regions, bends, final)
    slots = geo["slots"]
    for k, xc in enumerate(geo["tab_x"]):
        for s in ("A", "B"):
            pts, ss = tab_points(geo, s, xc, upto=geo["t_str"])
            P3 = mj.fold_points(pts, "side" + s, regions, bends, final)
            q = to_floor(P3)                       # floor-flat X, Y and normal offset z
            # which slot is this tab in?
            c = Point(q[:, 0].mean(), q[:, 1].mean())
            sl = min(slots, key=lambda S: S.distance(c))
            x0, y0, x1, y1 = sl.bounds
            # tab mid-surface sits at q[:,1]; its faces are +-t/2 across Y
            ylo, yhi = float(q[:, 1].min() - t / 2 - y0), float(y1 - (q[:, 1].max() + t / 2))
            inner, outer = (yhi, ylo) if s == "A" else (ylo, yhi)   # side A: cavity is +Y
            m = dict(
                x_clear_lo=float(q[:, 0].min() - x0), x_clear_hi=float(x1 - q[:, 0].max()),
                y_clear_inner=inner, y_clear_outer=outer,
                tab_depth_below_floor_mid=float(-q[:, 2].min() if q[:, 2].min() < 0 else q[:, 2].max()),
            )
            res["final"][f"T{s}{k + 1}"] = {kk: round(v, 3) for kk, v in m.items()}

    # ---------------- 2. insertion sweep (legs straight, floor closing)
    sweep = []
    for deg in np.arange(60, 90.001, 0.1):
        ang = dict(final)
        for n in bends:
            if n.startswith("tab"): ang[n] = 0.0
        ang["bF"] = math.radians(deg)
        to_f = floor_frame(regions, bends, ang)
        worst = np.inf; wlo = np.inf; whi = np.inf
        for k, xc in enumerate(geo["tab_x"]):
            for s in ("A", "B"):
                pts, ss = tab_points(geo, s, xc)
                keep = shapely.contains_xy(outline.buffer(1e-6), pts[:, 0], pts[:, 1])  # honour chamfers
                pts, ss = pts[keep], ss[keep]
                P3 = np.vstack([mj.fold_points(pts[ss <= geo["t_str"] + 1e-9], "side" + s, regions, bends, ang),
                                mj.fold_points(pts[(ss > geo["t_str"] + 1e-9)], "side" + s, regions, bends, ang)])
                q = to_f(P3)
                inside = np.abs(q[:, 2]) <= t / 2          # tab material inside the floor's thickness
                if not inside.any(): continue
                qi = q[inside]
                sl = min(slots, key=lambda S: S.distance(Point(qi[:, 0].mean(), qi[:, 1].mean())))
                x0, _, x1, _ = sl.bounds
                lo_, hi_ = float(qi[:, 0].min() - x0), float(x1 - qi[:, 0].max())
                # floor-flat X decreases away from the hinge: 'lo' is the far (open-end) slot end
                wlo, whi = min(wlo, lo_), min(whi, hi_)
                worst = min(worst, lo_, hi_)
        sweep.append((float(deg), worst, wlo, whi))
    sw = np.array([w for w in sweep if np.isfinite(w[1])])
    i = int(np.argmin(sw[:, 1]))
    res["insertion"] = dict(min_x_clearance=round(float(sw[i, 1]), 3), at_B6_angle_deg=round(float(sw[i, 0]), 1),
                            min_far_end=round(float(sw[:, 2].min()), 3), min_near_end=round(float(sw[:, 3].min()), 3),
                            first_contact_angle_deg=round(float(sw[0, 0]), 1),
                            slot_clr_x=mj.P["slot_clr_x"], tab_chamfer=mj.P["tab_chamfer"])

    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 3.2))
    ax.plot(sw[:, 0], sw[:, 1], "k-"); ax.axhline(0, color="r", lw=0.8)
    ax.set_xlabel("floor (B6) angle [deg]"); ax.set_ylabel("tightest x clearance [mm]")
    ax.set_title("Tab entering slot while the floor swings closed"); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "tab_insertion.png"), dpi=130)

    # ---------------- 3. tolerance stack (Monte Carlo, normal, values = 1 sigma)
    rng = np.random.default_rng(1)
    N = 200_000
    sig = dict(laser=0.02, bend_loc=0.05, bend_ang_deg=0.5, K=0.03, mandrel=0.01, b5_skew_deg=0.10)
    LS, LE = geo["LS"], geo["LE"]
    dBA = (math.pi / 2) * t * rng.normal(0, sig["K"], (N, 3))          # BA error per bend
    # x: slot position chain from the top panel through B5 (location, BA), end flap, B6 (location, BA).
    #    On the mandrel its end face squares the end flap, so the B5 angle error drops out.
    lz = math.sqrt(2) * sig["laser"]               # tab and slot are both laser-cut
    ex = (rng.normal(0, sig["bend_loc"], N) + rng.normal(0, sig["bend_loc"], N)
          + dBA[:, 0] / 2 + dBA[:, 1] / 2 + rng.normal(0, lz, N))
    # y: walls are pushed onto the mandrel before B6 closes, so wall position = mandrel (+ laser);
    #    floor lateral error from a slightly skewed B5/B6 line over ~25 mm
    ey = (rng.normal(0, sig["mandrel"], N) + rng.normal(0, lz, N)
          + 25.0 * np.radians(rng.normal(0, sig["b5_skew_deg"], N)))
    ey_free = ey + LS * np.radians(rng.normal(0, sig["bend_ang_deg"], N))   # walls NOT held on mandrel
    ci, co = mj.P["slot_clr_in"], mj.P["slot_clr_out"]
    # x must also survive the insertion arc: usable clearance = sweep minimum per slot end
    far, near = res["insertion"]["min_far_end"], res["insertion"]["min_near_end"]
    okx = (ex <= far) & (-ex <= near)             # +ex = slot shifted toward the hinge
    # +ey: slot sits outboard of the tab.  Inward the mandrel blocks the wall, so only the
    # inner clearance helps; outward the wall can be flexed ~0.3 mm off the mandrel by hand.
    ok = okx & (ey >= -ci) & (ey <= co)
    ok_free = okx & (ey_free >= -ci) & (ey_free <= co)
    ok_flex = okx & (ey >= -ci) & (ey <= co + 0.30)
    res["tolerance"] = dict(sigmas=sig, x_err_3sigma=round(3 * ex.std(), 3), y_err_3sigma_on_mandrel=round(3 * ey.std(), 3),
                            y_err_3sigma_walls_free=round(3 * ey_free.std(), 3),
                            drop_in_probability_on_mandrel=round(float(ok.mean()), 4),
                            drop_in_probability_walls_free=round(float(ok_free.mean()), 4),
                            assemble_probability_on_mandrel_with_outward_nudge=round(float(ok_flex.mean()), 4),
                            x_only_probability=round(float(okx.mean()), 4))
    json.dump(res, open(os.path.join(OUT, "tab_alignment.json"), "w"), indent=2)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
