"""
Hand calculations for the tab / slot joint, driven by the joint forces from fea_clamp.py.

    /Applications/FreeCAD.app/Contents/Resources/bin/python src/analysis/tab_strength.py

Per tab (w = tab width, t = sheet thickness), for a force F across the tab (y) and along
the wall (z):
  tab root bending   : sigma = 6 F_y e / (w t^2),  e = t/2 (bearing centre in the floor)
  tab root shear     : tau   = 1.5 F_y / (w t)
  bearing on slot    : sigma = F_y / (w t)
  slot web (outward) : fixed-fixed beam, span = slot length, depth = web, thickness t
                       sigma = (F_y L / 12) / (t web^2 / 6),  tau = 1.5 (F_y/2) / (web t)
  clinch opening (z) : leg acts as a cantilever, lever ~ leg/2
                       sigma = 6 F_z (leg/2) / (w t^2); plastic opening load F = Sy w t^2 / (4 leg/2)
Results -> analysis/tab_strength.json
"""
import json, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "jacket"))
import make_jacket as mj  # noqa: E402

OUT = os.path.join(mj.ROOT, "analysis")
P, t = mj.P, mj.t
SY, SU = 205.0, 515.0
TAU_Y = SY / 3 ** 0.5


def joint(Fy, Fz):
    w, web, leg = P["tab_w"], P["slot_web"], P["tab_leg"]
    Ls = w + 2 * P["slot_clr_x"]
    e = t / 2
    r = dict(
        tab_bending_MPa=6 * abs(Fy) * e / (w * t ** 2),
        tab_shear_MPa=1.5 * abs(Fy) / (w * t),
        bearing_MPa=abs(Fy) / (w * t),
        web_bending_MPa=(abs(Fy) * Ls / 12) / (t * web ** 2 / 6) if Fy > 0 else 0.0,  # only when pushed outward
        web_shear_MPa=1.5 * (abs(Fy) / 2) / (web * t) if Fy > 0 else 0.0,
        clinch_bending_MPa=6 * max(Fz, 0) * (leg / 2) / (w * t ** 2),              # floor pulling away
    )
    return r


def capacities():
    w, web, leg = P["tab_w"], P["slot_web"], P["tab_leg"]
    Ls = w + 2 * P["slot_clr_x"]
    e = t / 2
    return dict(
        tab_root_yield_N=SY * w * t ** 2 / (6 * e),             # first yield in bending
        tab_root_plastic_N=SY * w * t ** 2 / (4 * e),
        tab_shear_yield_N=TAU_Y * w * t / 1.5,
        slot_web_yield_N=SY * (t * web ** 2 / 6) * 12 / Ls,     # outward push
        slot_web_plastic_N=SY * (t * web ** 2 / 4) * 16 / Ls,   # 4-hinge mechanism, fixed-fixed
        clinch_open_plastic_N=SY * w * t ** 2 / 4 / (leg / 2),
        wall_edge_bearing_yield_N=SY * w * t,
    )


def main():
    fea = json.load(open(os.path.join(OUT, "fea_results.json")))
    cap = capacities()
    out = dict(capacities_per_tab_N={k: round(v, 1) for k, v in cap.items()}, cases={})
    for tag, r in fea["results"].items():
        worst = None
        for side, f in r["tab_forces_per_100N"].items():
            # FEA reports the force the floor applies to the wall's tab.  Wall pushing OUTWARD
            # (onto the slot web) -> floor pushes back inward: +y on side A, -y on side B.
            outward = f["Fy_N"] if side == "A" else -f["Fy_N"]
            # floor pulling AWAY from the wall edge (clinch loaded) -> floor pulls the tab down (-z)
            j = joint(outward, -f["Fz_N"])
            # utilisation: normal stresses vs Sy, shear stresses vs Sy/sqrt(3)
            gov = max(v / (TAU_Y if "shear" in k else SY) for k, v in j.items())
            if worst is None or gov > worst[0]:
                worst = (gov, side, j, f)
        # force per jaw at which the tab joint first yields (linear scaling from 100 N)
        F_y_joint = 100.0 / worst[0] if worst[0] > 0 else float("inf")
        out["cases"][tag] = dict(governing_side=worst[1], joint_forces_per_100N=worst[3],
                                 joint_stresses_per_100N={k: round(v, 1) for k, v in worst[2].items()},
                                 utilisation_per_100N=round(worst[0], 3),
                                 jaw_force_to_first_yield_of_tab_joint_N=round(F_y_joint, 1),
                                 jaw_force_to_first_yield_of_shell_N=r["force_to_first_yield_N"],
                                 jaw_force_to_land_on_fob_N=r["force_to_close_0p15_fob_gap_N"])
    json.dump(out, open(os.path.join(OUT, "tab_strength.json"), "w"), indent=2)
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
