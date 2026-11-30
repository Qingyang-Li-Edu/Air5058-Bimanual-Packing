"""Phase 3 calibration: gripper tendon force limit (actuator_forcerange) -> pad force on a held item.

The 2F-85 ctrl (0-255) is a closing position, not a force: the controller commands a position slightly past the item
and the force limit decides how hard the pads squeeze. Prints the pad force per gripper and whether the product is
still held after the scripted lift, for a range of force limits.

    python -m experiments.calibrate_grip
"""

from experiments.calibrate_faults import held_world


def main():
    print(f"{'item':6s} {'forcerange':>10s} {'pad force/gripper [N]':>22s} {'held':>6s} {'z [m]':>7s}")
    for kind in ("PLATE", "VASE"):
        for fr in (0.5, 1, 2, 3, 5, 8, 12, 20, 40, 60):
            w, _ = held_world(kind, grip=255.0, force=fr)
            z = float(w.data.xpos[w.item_bid][2])
            pf = w.pad_forces()
            held = z > (0.08 if kind == "PLATE" else 0.05)
            side = "left" if kind == "VASE" else "left"
            print(f"{kind:6s} {fr:10.1f} {pf[side]:22.1f} {str(held):>6s} {z:7.3f}")
            w.close()


if __name__ == "__main__":
    main()
