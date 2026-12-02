"""Report figures from a run log (`viz.recorder.RunRecorder.save`): 3D TCP trajectories, tracking / estimation error
curves, force + jaw traces, keyframe montage."""
import json

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

COL = {"left": "tab:blue", "right": "tab:red"}


def _shade(ax, t, state, names):
    """Light bands per FSM state, labelled once."""
    edges = np.flatnonzero(np.diff(state)) + 1
    segs = np.split(np.arange(len(t)), edges)
    cm = plt.get_cmap("Pastel2")
    for sg in segs:
        ax.axvspan(t[sg[0]], t[sg[-1]], color=cm(int(state[sg[0]]) % 8), alpha=0.5, lw=0)
    return segs


def make_all(out_dir, name="run", keyframes=None):
    d = np.load(f"{out_dir}/{name}.npz")
    ev = json.load(open(f"{out_dir}/{name}_events.json"))
    t, state, names = d["t"], d["state"], list(d["state_names"])
    faults = [(f[0], f[1]) for f in ev["faults"] if f[1] in ("F1_collision", "F2_blackout_start")]
    recov = [e[0] for e in ev["events"] if e[1] in ("recovery started", "protective recovery started")]

    # ---- 3D end-effector trajectories ----
    fig = plt.figure(figsize=(8, 6.5))
    ax = fig.add_subplot(111, projection="3d")
    for s in ("left", "right"):
        p = d[f"tcp_{s}"]
        ax.plot(p[:, 0], p[:, 1], p[:, 2], color=COL[s], lw=1.2, label=f"{s} TCP")
        ax.scatter(*p[0], color=COL[s], marker="o", s=30)
        ax.scatter(*p[-1], color=COL[s], marker="s", s=30)
        for tf, _ in faults:
            i = int(np.argmin(abs(t - tf)))
            ax.scatter(*p[i], color="k", marker="X", s=90, zorder=5)
    ax.plot(d["item_gt"][:, 0], d["item_gt"][:, 1], d["item_gt"][:, 2], color="tab:green", lw=1.0, ls="--", label="item (GT)")
    ax.scatter([], [], color="k", marker="X", s=60, label="fault onset")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.set_title("End-effector trajectories (o start, s end)")
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(f"{out_dir}/fig_traj3d.png", dpi=160)
    plt.close(fig)

    # ---- error evolution ----
    has_item_force = "item_force_N" in d
    fig, axs = plt.subplots(5 if has_item_force else 4, 1, figsize=(10, 11 if has_item_force else 9.5), sharex=True)
    for s in ("left", "right"):
        axs[0].plot(t, d[f"err_{s}"] * 1000, color=COL[s], lw=0.9, label=f"{s}")
    axs[0].set_ylabel("robot-target\nposition error [mm]")
    axs[0].set_yscale("symlog", linthresh=5)
    axs[0].legend(fontsize=8)
    for s in ("left", "right"):
        axs[1].plot(t, d[f"rot_{s}"], color=COL[s], lw=0.9)
    axs[1].set_ylabel("robot-target\norientation error [deg]")
    axs[1].set_yscale("symlog", linthresh=2)
    item_err = np.where(d["held"], np.nan, d["item_err"]) if "held" in d else d["item_err"]
    axs[2].plot(t, item_err * 1000, color="tab:green", lw=0.9)
    axs[2].set_ylabel("item pose error\n(estimate vs GT) [mm]")
    axs[2].set_yscale("symlog", linthresh=5)
    for s in ("left", "right"):
        axs[3].plot(t, d[f"force_{s}"], color=COL[s], lw=0.9, label=f"{s} wrist force")
    axs[3].set_ylabel("env. force [N]")
    axs[3].legend(fontsize=8)
    if has_item_force:
        axs[4].plot(d["force_t"], d["item_force_N"], color="tab:purple", lw=0.9, label="item contact")
        axs[4].axhline(float(d["F_crack"]), color="tab:red", ls="--", label="F_crack")
        axs[4].set_ylabel(f"{float(d['force_window_s']) * 1000:g} ms average\ncontact force [N]")
        axs[4].legend(fontsize=8)
    axs[-1].set_xlabel("time [s]")
    for ax in axs:
        segs = _shade(ax, t, state, names)
        for tf, _ in faults:
            ax.axvline(tf, color="k", ls=":", lw=1.2)
        for tr in recov:
            ax.axvline(tr, color="m", ls="--", lw=1.0)
    for sg in segs:                                             # state labels along the top axis
        axs[0].text(t[sg[0]], axs[0].get_ylim()[1], names[int(state[sg[0]])], rotation=60, fontsize=6, va="bottom")
    fig.suptitle("Robot-target error evolution (dotted: fault onset, dashed: recovery start)", y=1.0, fontsize=10)
    fig.tight_layout()
    fig.savefig(f"{out_dir}/fig_errors.png", dpi=160)
    plt.close(fig)

    # ---- keyframes ----
    if keyframes:
        pick = keyframes if len(keyframes) <= 12 else [keyframes[i] for i in np.linspace(0, len(keyframes) - 1, 12).astype(int)]
        cols = 3
        rows = int(np.ceil(len(pick) / cols))
        tiles = []
        for tt, label, img in pick:
            im = cv2.resize(img, (480, 360))
            cv2.putText(im, f"{tt:.0f}s {label[:34]}", (6, 352), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 0), 1, cv2.LINE_AA)
            tiles.append(im)
        while len(tiles) < rows * cols:
            tiles.append(np.zeros_like(tiles[0]))
        grid = np.vstack([np.hstack(tiles[r * cols:(r + 1) * cols]) for r in range(rows)])
        cv2.imwrite(f"{out_dir}/fig_keyframes.png", cv2.cvtColor(grid, cv2.COLOR_RGB2BGR))


def compare(summary, out_dir):
    fig, ax = plt.subplots(figsize=(7, 4))
    modes = list(summary)
    rows = list(summary.values())
    counts = [r["success"] for r in rows]
    bars = ax.bar(modes, [100 * n / r["trials"] for n, r in zip(counts, rows)], color="#377c70")
    ax.bar_label(bars, [f"{n}/{r['trials']}" for n, r in zip(counts, rows)], padding=3)
    ax.set_ylim(0, 110)
    ax.set_ylabel("Task success (%)")
    ax.set_title("Paired trials under R1, R2, F1 and F2")
    fig.tight_layout()
    fig.savefig(f"{out_dir}/fig_ablation.png", dpi=160)
    plt.close(fig)
