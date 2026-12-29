"""
Shell FEA of the folded v2 jacket under a hard hand squeeze at the open end,
solved with CalculiX (ccx, bundled with FreeCAD).

    /Applications/FreeCAD.app/Contents/Resources/bin/python src/analysis/fea_clamp.py

Model (mid-surfaces, sharp corners, 0.5 mm S4 shells, 304 stainless E = 193 GPa):
  * top, both side walls, end flap (B5) and floor (B6) share nodes along their bends
  * thumb notch removed from the top; spring-finger areas removed from the walls
  * wall bottom edge <-> floor:
        tab zone      : stiff springs in y (tab bears on the slot) and z (through + clinch)
        rest of edge  : compression-only contact in z (wall edge sits on the floor), solved
                        by an active-set loop; no friction
        x             : free (0.4 mm slot end play; the B6 hinge locates the floor in x)
  * closed-end ears: run twice, free (bear only) and fully tied (upper bound)
Load cases, 100 N per jaw on 12 x 12 mm pads centred 6 mm in from the open end
(empty jacket = worst case; with the fob inside, the panels land on it after 0.15 mm):
  LC1  squeeze across the faces (top + floor)
  LC2  squeeze across the sides (both walls)
  LC3  racking shear: jaws slide sideways (top +y, floor -y)
  LC4  longitudinal shear: jaws slide along the length (top +x, floor -x)
Results -> analysis/fea_results.json, analysis/fea_*.png
"""
import json, math, os, subprocess, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "jacket"))
import make_jacket as mj  # noqa: E402

ROOT = mj.ROOT
OUT = os.path.join(ROOT, "analysis")
WORK = os.path.join(ROOT, "build", "fea")
os.makedirs(OUT, exist_ok=True); os.makedirs(WORK, exist_ok=True)
CCX = os.path.join(os.environ.get("FREECAD_BIN", "/Applications/FreeCAD.app/Contents/Resources/bin"), "ccx")

E, NU, SY, SU = 193000.0, 0.29, 205.0, 515.0       # 304 annealed, ASTM A240 minimums
t = mj.t
H = 0.5                                             # mesh size
K_SPR = 2.0e5                                       # joint spring stiffness [N/mm]
F = 100.0                                           # force per jaw [N]
PAD = 12.0


def lin(a, b):
    n = max(2, int(round((b - a) / H)) + 1)
    return np.linspace(a, b, n)


class Model:
    def __init__(self, geo, ears_tied):
        Wi, Ti, Lo = geo["Wi"], geo["Ti"], geo["Lo"]
        self.Wi, self.Ti, self.Lo = Wi, Ti, Lo
        x0, yA, yB, zF, zT = -t / 2, -t / 2, Wi + t / 2, -t / 2, Ti + t / 2
        self.x0, self.yA, self.yB, self.zF, self.zT = x0, yA, yB, zF, zT
        X, Yy, Z = lin(x0, Lo), lin(yA, yB), lin(zF, zT)
        self.X, self.Yy, self.Z = X, Yy, Z
        self.nodes, self.key = [], {}
        self.elems, self.epanel = [], []

        def nid(x, y, z, tag=""):
            k = (round(x, 4), round(y, 4), round(z, 4), tag)
            if k not in self.key:
                self.nodes.append((x, y, z)); self.key[k] = len(self.nodes)
            return self.key[k]

        def wall_tag(x, z):   # wall nodes on its bottom row / closed-end column are separate
            top_corner = abs(z - zT) < 1e-9
            if top_corner: return ""
            return "w" if (abs(z - zF) < 1e-9 or abs(x - x0) < 1e-9) else ""

        notch_c = np.array([Lo, Wi / 2]); r_n = mj.P["notch_r"]
        fx0, fx1 = geo["fx0"] - mj.P["finger_slot"], geo["fx1"]
        fzc = Ti / 2; fh = mj.P["finger_w"] / 2 + mj.P["finger_slot"]

        def add(panel, quad):
            self.elems.append(quad); self.epanel.append(panel)

        for i in range(len(X) - 1):
            for j in range(len(Yy) - 1):
                xc, yc = (X[i] + X[i + 1]) / 2, (Yy[j] + Yy[j + 1]) / 2
                # top (skip thumb notch)
                if np.hypot(xc - notch_c[0], yc - notch_c[1]) > r_n:
                    add("top", [nid(X[i], Yy[j], zT), nid(X[i + 1], Yy[j], zT),
                                nid(X[i + 1], Yy[j + 1], zT), nid(X[i], Yy[j + 1], zT)])
                add("floor", [nid(X[i], Yy[j], zF), nid(X[i], Yy[j + 1], zF),
                              nid(X[i + 1], Yy[j + 1], zF), nid(X[i + 1], Yy[j], zF)])
        for wy, name in ((yA, "wallA"), (yB, "wallB")):
            for i in range(len(X) - 1):
                for k in range(len(Z) - 1):
                    xc, zc = (X[i] + X[i + 1]) / 2, (Z[k] + Z[k + 1]) / 2
                    if fx0 <= xc <= fx1 and abs(zc - fzc) <= fh:
                        continue                                    # spring finger removed
                    q = [(X[i], Z[k]), (X[i + 1], Z[k]), (X[i + 1], Z[k + 1]), (X[i], Z[k + 1])]
                    add(name, [nid(x, wy, z, wall_tag(x, z)) for x, z in q])
        for j in range(len(Yy) - 1):
            for k in range(len(Z) - 1):
                add("end", [nid(x0, Yy[j], Z[k]), nid(x0, Yy[j], Z[k + 1]),
                            nid(x0, Yy[j + 1], Z[k + 1]), nid(x0, Yy[j + 1], Z[k])])
        self.N = np.array(self.nodes)

        # wall-bottom / floor pairs
        tabs = [(xc - mj.P["tab_w"] / 2, xc + mj.P["tab_w"] / 2) for xc in geo["tab_x"]]
        self.tab_pairs, self.edge_pairs = [], []
        for wy in (yA, yB):
            for x in X:
                if abs(x - x0) < 1e-9: continue
                w = self.key[(round(x, 4), round(wy, 4), round(zF, 4), "w")]
                f = self.key[(round(x, 4), round(wy, 4), round(zF, 4), "")]
                (self.tab_pairs if any(a - 1e-9 <= x <= b + 1e-9 for a, b in tabs) else self.edge_pairs).append((w, f))
        # closed-end ears: wall end column <-> end flap column
        self.ear_pairs = []
        if ears_tied:
            for wy in (yA, yB):
                for z in Z:
                    kw = (round(x0, 4), round(wy, 4), round(z, 4), "w")
                    ke = (round(x0, 4), round(wy, 4), round(z, 4), "")
                    if kw in self.key and ke in self.key:
                        self.ear_pairs.append((self.key[kw], self.key[ke]))

    def nearest(self, p, panel=None):
        d = np.linalg.norm(self.N - np.array(p), axis=1)
        return int(np.argmin(d)) + 1

    def pad_nodes(self, panel, center, half=PAD / 2):
        """nodes of a panel inside a square pad (in that panel's plane)"""
        ids = sorted({n for e, p in zip(self.elems, self.epanel) if p == panel for n in e})
        P = self.N[np.array(ids) - 1]
        c = np.array(center)
        if panel in ("top", "floor"):
            m = (np.abs(P[:, 0] - c[0]) <= half) & (np.abs(P[:, 1] - c[1]) <= half)
        else:
            m = (np.abs(P[:, 0] - c[0]) <= half) & (np.abs(P[:, 2] - c[2]) <= half)
        return list(np.array(ids)[m])

    def write(self, path, loads, active_edge):
        L = ["*NODE, NSET=NALL"]
        L += [f"{i + 1}, {x:.6f}, {y:.6f}, {z:.6f}" for i, (x, y, z) in enumerate(self.nodes)]
        L.append("*ELEMENT, TYPE=S4, ELSET=EALL")
        L += [f"{i + 1}, {a}, {b}, {c}, {d}" for i, (a, b, c, d) in enumerate(self.elems)]
        eid = len(self.elems)
        sets = {}
        def springs(name, pairs):
            nonlocal eid
            if not pairs: return
            L.append(f"*ELEMENT, TYPE=SPRING2, ELSET={name}")
            for a, b in pairs:
                eid += 1; L.append(f"{eid}, {a}, {b}")
            sets[name] = True
        springs("SPTY", self.tab_pairs); springs("SPTZ", self.tab_pairs)
        springs("SPEZ", [p for p, on in zip(self.edge_pairs, active_edge) if on])
        for d in (1, 2, 3):
            springs(f"SPEAR{d}", self.ear_pairs)
        L += ["*MATERIAL, NAME=SS304", "*ELASTIC", f"{E}, {NU}",
              "*SHELL SECTION, ELSET=EALL, MATERIAL=SS304", f"{t}"]
        for name, dof in (("SPTY", 2), ("SPTZ", 3), ("SPEZ", 3), ("SPEAR1", 1), ("SPEAR2", 2), ("SPEAR3", 3)):
            if name in sets:
                L += [f"*SPRING, ELSET={name}", f"{dof},{dof}", f"{K_SPR}"]
        # 3-2-1 support on the end flap (loads are self-equilibrated)
        A = self.nearest((self.x0, self.Wi / 2, self.Ti / 2))
        B = self.nearest((self.x0, self.Wi / 2 + 12, self.Ti / 2))
        C = self.nearest((self.x0, self.Wi / 2, self.Ti / 2 + 5))
        L += ["*BOUNDARY", f"{A}, 1, 3", f"{B}, 1, 1", f"{B}, 3, 3", f"{C}, 1, 1"]
        L += ["*STEP", "*STATIC", "*CLOAD"]
        for n, dof, v in loads:
            L.append(f"{n}, {dof}, {v:.6e}")
        L += ["*NODE PRINT, NSET=NALL", "U", "*EL PRINT, ELSET=EALL", "S", "*END STEP"]
        open(path, "w").write("\n".join(L) + "\n")


def run(model, loads, tag):
    Fv = np.zeros(3); Mv = np.zeros(3)
    for n, dof, v in loads:
        f = np.zeros(3); f[dof - 1] = v
        Fv += f; Mv += np.cross(model.N[n - 1], f)
    # net force must vanish; a small residual moment remains where the thumb notch makes the
    # top pad asymmetric to the floor pad – it goes into the 3-2-1 supports (reported)
    assert np.abs(Fv).max() < 1e-6, f"{tag}: net force {Fv}"
    print(f"  {tag}: residual moment {np.round(Mv, 2)} N*mm")
    active = [True] * len(model.edge_pairs)
    seen = set()
    for it in range(25):
        inp = os.path.join(WORK, tag)
        model.write(inp + ".inp", loads, active)
        r = subprocess.run([CCX, "-i", inp], cwd=WORK, capture_output=True, text=True)
        if r.returncode != 0 or "ERROR" in r.stdout:
            raise RuntimeError(r.stdout[-3000:])
        U, S = parse_dat(inp + ".dat", len(model.nodes))
        dz = np.array([U[w - 1, 2] - U[f - 1, 2] for w, f in model.edge_pairs])
        # wall edge above the floor: dz > 0 = lifting off (tension in a contact spring -> release);
        # released pairs that would penetrate (dz < 0) are re-activated
        new = [(a and d <= 1e-7) or ((not a) and d < -1e-7) for a, d in zip(active, dz)]
        if new == active:
            break
        key = tuple(new)
        if key in seen:                     # cycling: keep the union of contacts (stiffer, conservative for tabs is the looser set)
            active = [a or b for a, b in zip(active, new)]
            break
        seen.add(key); active = new
    return U, S, active, it + 1


def parse_dat(path, nn):
    U = np.zeros((nn, 3)); S = {}
    mode = None
    for line in open(path):
        s = line.strip()
        if not s: continue
        if s.startswith("displacements"): mode = "U"; continue
        if s.startswith("stresses"): mode = "S"; continue
        p = s.split()
        try:
            if mode == "U" and len(p) == 4:
                U[int(p[0]) - 1] = [float(v) for v in p[1:]]
            elif mode == "S" and len(p) >= 8:          # ccx appends a '_shell_...' label
                e = int(p[0]); sx, sy, sz, sxy, sxz, syz = map(float, p[2:8])
                vm = math.sqrt(0.5 * ((sx - sy) ** 2 + (sy - sz) ** 2 + (sz - sx) ** 2) + 3 * (sxy ** 2 + sxz ** 2 + syz ** 2))
                S[e] = max(S.get(e, 0.0), vm)
        except ValueError:
            pass
    return U, S


def main():
    fob = mj.measure_fob(mj.P["stl"])
    outline, regions, bends, geo = mj.build(fob)
    Wi, Ti, Lo = geo["Wi"], geo["Ti"], geo["Lo"]
    xc = Lo - PAD / 2
    only = sys.argv[sys.argv.index("--only") + 1] if "--only" in sys.argv else None
    rpath = os.path.join(OUT, "fea_results.json")
    results = json.load(open(rpath))["results"] if (only and os.path.exists(rpath)) else {}
    for ears_tied in (False, True):
        m = Model(geo, ears_tied)
        ne = len(m.elems)
        top_c, flo_c = (xc, Wi / 2, m.zT), (xc, Wi / 2, m.zF)
        wa_c, wb_c = (xc, m.yA, Ti / 2), (xc, m.yB, Ti / 2)
        def dist(panel, c, dof, total):
            ids = m.pad_nodes(panel, c)
            return [(n, dof, total / len(ids)) for n in ids], ids
        cases = {}
        l1, pt = dist("top", top_c, 3, -F); l2, pf = dist("floor", flo_c, 3, +F)
        cases["LC1_squeeze_faces"] = (l1 + l2, (pt, pf, 2))
        l1, pa = dist("wallA", wa_c, 2, +F); l2, pb = dist("wallB", wb_c, 2, -F)
        cases["LC2_squeeze_sides"] = (l1 + l2, (pa, pb, 1))
        h = m.zT - m.zF
        def couple(ids, axis, Mreq):
            """zero-net normal (z) forces, linear along `axis`, giving moment Mreq"""
            P = m.N[np.array(ids) - 1]; d = P[:, axis] - P[:, axis].mean()
            a = Mreq / np.sum(d * d)   # slope of the pressure: shear couple F*h = sum over pads of a*S
            return [(n, 3, a * di) for n, di in zip(ids, d)]
        # jaws sliding sideways: the shear couple F*h is balanced by uneven jaw pressure across y
        l1, pt = dist("top", top_c, 2, +F); l2, pf = dist("floor", flo_c, 2, -F)
        cases["LC3_racking_shear"] = (l1 + l2 + couple(pt, 1, F * h / 2) + couple(pf, 1, F * h / 2), (pt, pf, 1))
        # jaws sliding lengthwise: couple balanced by uneven jaw pressure along x
        l1, pt = dist("top", top_c, 1, +F); l2, pf = dist("floor", flo_c, 1, -F)
        cases["LC4_long_shear"] = (l1 + l2 + couple(pt, 0, F * h / 2) + couple(pf, 0, F * h / 2), (pt, pf, 0))
        for name, (loads, (pa_ids, pb_ids, axis)) in cases.items():
            if only and not name.startswith(only):
                continue
            tag = f"{name}_{'ears' if ears_tied else 'noears'}"
            U, S, active, iters = run(m, loads, tag)
            shell = {e: v for e, v in S.items() if e <= ne}
            # relative motion of the two pads (closing of the jaws), along the load axis
            rel = float(np.mean(U[np.array(pa_ids) - 1, axis]) - np.mean(U[np.array(pb_ids) - 1, axis]))
            # tab joint forces (sum over both tabs separately)
            tab = {}
            for side, wy in (("A", m.yA), ("B", m.yB)):
                pr = [(w, f) for w, f in m.tab_pairs if abs(m.N[w - 1, 1] - wy) < 1e-6]
                fy = K_SPR * sum(U[w - 1, 1] - U[f - 1, 1] for w, f in pr)
                fz = K_SPR * sum(U[w - 1, 2] - U[f - 1, 2] for w, f in pr)
                tab[side] = dict(Fy_N=round(-fy, 2), Fz_N=round(-fz, 2))
            # peak stress by panel, excluding the elements directly under the load pads
            pad_nodes = set(n for n, _, _ in loads)
            by_panel = {}
            for e, v in shell.items():
                p = m.epanel[e - 1]
                if any(n in pad_nodes for n in m.elems[e - 1]): p = p + "_under_pad"
                by_panel[p] = max(by_panel.get(p, 0), v)
            peak = max(v for p, v in by_panel.items() if not p.endswith("_under_pad"))
            res = dict(iterations=iters, contact_active=f"{sum(active)}/{len(active)}",
                       jaw_closure_mm_per_100N=round(abs(rel), 4),
                       max_disp_mm=round(float(np.abs(U).max()), 4),
                       peak_vm_MPa_per_100N=round(peak, 1),
                       peak_by_panel={k: round(v, 1) for k, v in sorted(by_panel.items())},
                       tab_forces_per_100N=tab,
                       force_to_first_yield_N=round(F * SY / peak, 1),
                       force_to_close_0p15_fob_gap_N=round(F * 0.15 / max(abs(rel), 1e-9), 1))
            results[tag] = res
            print(tag, json.dumps({k: res[k] for k in ("jaw_closure_mm_per_100N", "peak_vm_MPa_per_100N",
                                                        "force_to_first_yield_N", "force_to_close_0p15_fob_gap_N")}),
                  "tabs", tab)
            if ears_tied is False:
                plot(m, U, shell, tag)
    json.dump(dict(material=dict(E=E, nu=NU, Sy=SY, Su=SU), F_per_jaw=F, pad_mm=PAD, mesh_mm=H,
                   results=results), open(os.path.join(OUT, "fea_results.json"), "w"), indent=2)


def plot(m, U, shell, tag):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    scale = 3.0 / max(np.abs(U).max(), 1e-9)                # exaggerate to 3 mm peak
    P = m.N + U * scale
    polys, vals = [], []
    for i, e in enumerate(m.elems):
        polys.append(P[np.array(e) - 1]); vals.append(shell.get(i + 1, 0))
    vals = np.array(vals)
    fig = plt.figure(figsize=(7, 5)); ax = fig.add_subplot(111, projection="3d")
    cmap = plt.get_cmap("turbo"); vmax = np.percentile(vals, 99.5)
    pc = Poly3DCollection(polys, facecolors=cmap(np.clip(vals / vmax, 0, 1)), edgecolor="none", alpha=0.95)
    ax.add_collection3d(pc)
    ax.set_xlim(-2, m.Lo + 2); ax.set_ylim(-10, m.Wi + 10); ax.set_zlim(-14, m.Ti + 14)
    ax.view_init(elev=22, azim=-60); ax.set_box_aspect((1, 0.8, 0.5)); ax.set_axis_off()
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(0, vmax)); fig.colorbar(sm, ax=ax, shrink=0.6, label="von Mises [MPa] per 100 N")
    ax.set_title(tag.replace("_", " ") + f"  (deformation x{scale:.0f})", fontsize=9)
    fig.savefig(os.path.join(OUT, f"fea_{tag}.png"), dpi=110, bbox_inches="tight"); plt.close(fig)


if __name__ == "__main__":
    main()
