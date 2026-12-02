"""Phase 1 gate: calibrate the item_intact criterion (PLAN.md section 3.5, gate 1.3).

Drops each product from several heights onto the hard bench and onto its EPE insert (a 0.2 cm drop stands for a gentle
set-down) and records the total contact force on the item (finger pads excluded) at every physics step. The peak after
a moving-average window, divided by the item's weight, is what eval/ground_truth.item_intact compares with
crack.g_crack; the script prints it per case and window so the threshold can sit between "must survive" (set-down and
1 cm release onto EPE) and "must break" (3 cm onto the bench). The model's contact is softer than real ceramic on wood,
so these are model units, calibrated against drop height rather than taken from fragility tables.

    python -m experiments.calibrate_crack            -> table + out/v1.5/calibrate_crack.png
"""
import os

import matplotlib
import mujoco
import numpy as np

from sim.scene_builder import load_cfg
from sim.uncertainty import sample_episode
from sim.world import World

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

WINDOWS = (0.002, 0.005, 0.010, 0.020)       # s
HEIGHTS = (0.002, 0.01, 0.03, 0.05, 0.10, 0.16)


def drop_world(kind, seed=3):
    cfg = load_cfg()
    ep = sample_episode(cfg, np.random.default_rng(seed))
    ep.update(kind=kind, mass=float(np.mean(cfg["items"][kind]["mass"])), com=[0.0, 0.0])
    return World(cfg, seed=seed, f1=False, f2=False, episode=ep, render=False)


def drop(kind, surface, h):
    """Release the item h metres above `surface` at rest and record the raw force trace for 1.5 s."""
    w = drop_world(kind)
    m, d, cfg = w.model, w.data, w.cfg
    it = cfg["items"][kind]
    w.belts["infeed"] = False
    if surface == "bench":
        pos, quat = [0.85, 0.42, 0.0], [1, 0, 0, 0]
    else:                                     # EPE: the bottom insert of the product's carton, lying in its bin
        c = "A" if kind == "PLATE" else "B"
        bp = d.body(f"cushion_bottom{c}").xpos
        if kind == "PLATE":                   # standing on its long edge in the slot (slot runs along the insert's y)
            R = d.body(f"cushion_bottom{c}").xmat.reshape(3, 3)
            Rp = np.column_stack([R[:, 2] * -1, R[:, 1], R[:, 0]])          # plate x vertical, y along slot, z across
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, Rp.flatten())
            pos = [bp[0], bp[1], bp[2] + 0.005 + it["size"][0] / 2]
        else:                                 # standing in the foot recess
            pos, quat = [bp[0], bp[1], bp[2] + 0.01], [1, 0, 0, 0]
    z_rest = 0.0 if kind == "VASE" or surface == "epe" else it["size"][2] / 2
    j = m.joint("item_free")
    d.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [pos[0], pos[1], pos[2] + z_rest + h, *quat]
    d.qvel[j.dofadr[0]:j.dofadr[0] + 6] = 0
    mujoco.mj_forward(m, d)
    trace = []
    orig = w._monitor_item_force

    def rec():
        orig()
        trace.append(w._fwin[-1])
    w._monitor_item_force = rec
    for _ in range(int(1.5 / w.dt)):
        w._substep()
    return np.asarray(trace), w.dt


def smooth_peak(trace, dt, win):
    n = max(1, int(round(win / dt)))
    return float(np.convolve(trace, np.ones(n) / n, mode="valid").max())


def main():
    cfg = load_cfg()
    rows, traces = [], {}
    for kind in ("PLATE", "VASE"):
        mg = 9.81 * float(np.mean(cfg["items"][kind]["mass"]))
        for surface in ("bench", "epe"):
            for h in HEIGHTS:
                tr, dt = drop(kind, surface, h)
                traces[kind, surface, h] = tr / mg
                rows.append((kind, surface, h, [smooth_peak(tr, dt, win) / mg for win in WINDOWS]))
    print("peak contact force / item weight, per smoothing window; "
          f"criterion: {cfg['crack']['window'] * 1e3:.0f} ms < g_crack = {cfg['crack']['g_crack']}")
    print(f"{'item':6s} {'surface':6s} {'drop':>6s}  " + "  ".join(f"{w * 1e3:5.0f}ms" for w in WINDOWS))
    for kind, surface, h, peaks in rows:
        print(f"{kind:6s} {surface:6s} {h * 100:5.1f}cm  " + "  ".join(f"{p:7.1f}" for p in peaks))
    os.makedirs("out/v1.5", exist_ok=True)
    fig, axs = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    for i, kind in enumerate(("PLATE", "VASE")):
        for k, surface in enumerate(("bench", "epe")):
            ax = axs[i, k]
            for h in HEIGHTS:
                tr = traces[kind, surface, h]
                n = max(1, int(round(cfg["crack"]["window"] / 0.002)))
                ax.plot(np.arange(len(tr) - n + 1) * 0.002, np.convolve(tr, np.ones(n) / n, mode="valid"),
                        label=f"{h * 100:.1f} cm")
            ax.axhline(cfg["crack"]["g_crack"], color="r", ls="--", lw=1, label="g_crack")
            ax.set_title(f"{kind} onto {surface}")
            ax.set_ylim(0, 16)
            ax.set_xlim(0, 0.6)
            if i == 1:
                ax.set_xlabel("time [s]")
            if k == 0:
                ax.set_ylabel(f"contact force / weight ({cfg['crack']['window'] * 1e3:.0f} ms average)")
    axs[0, 0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig("out/v1.5/calibrate_crack.png", dpi=110)


if __name__ == "__main__":
    main()
