"""Run one v1.5 packing episode and export the video, logs and figures."""
import argparse
import json

from experiments.run_batch import run_one


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--f1", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--f2", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--f2-persistent", action="store_true")
    parser.add_argument("--f2-blackout", type=float, nargs=2, metavar=("START", "END"))
    parser.add_argument("--f1-at", type=float, help="Override F1 onset in simulation seconds")
    parser.add_argument("--f1-force", type=float, help="Override F1 magnitude in newtons")
    parser.add_argument("--no-recovery", action="store_true")
    parser.add_argument("--ablate", choices=("nofilter", "noadm"))
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--max-sim", type=float, default=600.0)
    parser.add_argument("--out")
    args = parser.parse_args()
    out = args.out or f"out/v1.5/run_{args.seed}"
    result = run_one(args.seed, f1=args.f1 or args.f1_at is not None or args.f1_force is not None,
                     f2=args.f2 or args.f2_persistent or args.f2_blackout is not None,
                     recovery=not args.no_recovery, ablate=args.ablate, f2_blackout=args.f2_blackout,
                     f1_at=args.f1_at, f1_force=args.f1_force, f2_persistent=args.f2_persistent,
                     out=out, video=not args.no_video, max_sim=args.max_sim)
    print("RESULT", json.dumps({k: v for k, v in result.items() if k not in ("faults", "events")}, default=float))
    print(out)


if __name__ == "__main__":
    main()
