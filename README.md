# AIR 5058 Final Project — bimanual flat-item pack cell

Two UR5e arms with Robotiq 2F-85 grippers pack a randomly placed flat item into the right-sized carton in MuJoCo:
slide-to-edge → edge pinch + hanging lift + SKU scan → tilt-in → void-fill pad → flap closing → push to the sealer.
Model-based: finite-state skills + mink differential IK + F/T admittance, vision only (ArUco + Kalman filter).

- Design (v1 refactor plan): [PLAN_v1.md](PLAN_v1.md); v0.5 design is in git tag `v0.5`
- Status, decisions, measured results: [PROGRESS.md](PROGRESS.md)
- Course requirements: [requirements.md](requirements.md)

**Status:** all six steps, F1/F2 fault recovery, HUD video, logs and figures run end to end (`python main.py`); the final report figures and a headless Linux run (Docker, osmesa) were verified; the final report figures are in progress.

## Setup

```bash
conda env create -f environment.yml      # or: conda create -n air5058 python=3.13 && pip install -r requirements.txt
conda activate air5058
```

The two Menagerie models (`universal_robots_ur5e`, `robotiq_2f85`) are vendored under `assets/` with their licenses.
`vendor/wheels/` holds macOS arm64 wheels used for an offline install; they are not needed on other platforms.

## Run

```bash
python main.py --seed 402 --f1 --f2                              # full demo -> out/run_402/: run.mp4 (HUD), run.npz, fig_*.png
python main.py --seed 402 --f1 --f2 --no-recovery                # same episode without fault handling
python main.py --seed 402 --f2 --blackout 4 7                    # 3 s camera outage -> WAIT_SENSOR pause and resume
python -m experiments.run_batch --seeds 400,401,402,403,404,405,406,407,408,409 --f1 --f2   # 10 trials, all uncertainties
python -m experiments.run_batch --seeds ... --f1 --f2 --no-recovery | --ablate nofilter | --ablate noadm   # ablations
python -m experiments.run_batch --start 100 --n 40 --workers 8   # Steps 1-4 statistics (appends to PROGRESS.md)
python -m experiments.dev_run 120 --item                          # one seed with controller log + ground-truth trace
python -m experiments.probe_tilt 120                              # offline tilt-in feasibility for one seed
pytest                                                            # isolation + scene tests
```

On macOS use `mjpython` instead of `python` only for the interactive viewer; the scripts above are headless. On a Linux machine without a display set `MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa` (needs `libosmesa6 libegl1 libgl1`); verified in a `python:3.13-slim` container, see `out/linux_headless_402/run_in_container.sh`.

## Code layout

```
config.yaml           cell layout and object sizes (single source of numbers)
sim/                  scene builder (MjSpec), world + SensorPacket, random episodes and fault models
perception/           ArUco pose, item/carton estimator (KF + gating + SKU vote), camera model
control/              dual-arm IK (mink), Cartesian tracking, motion primitives, trajectories, admittance
fsm/                  skills for each step (generators), task FSM + fault monitors (task_fsm.py), shared context
viz/                  run recorder (HUD video, .npz log) and report figures
main.py               end-to-end demo of one episode
eval/ground_truth.py  the only module that reads object ground truth (scoring and plots)
experiments/          batch runner, automatic result records, debugging probes
tests/                ground-truth isolation and scene tests
```

## Conventions

- The controller (`perception/`, `control/`, `fsm/`) only sees the `SensorPacket`; `tests/test_isolation.py` checks it.
- Units are SI (m, rad, N); poses are `mink.SE3`; TCP frame: z = approach, y = finger closing axis.
- Skills are generators that yield once per 20 ms control tick; motions raise `MotionFailed` instead of forcing.
- Lint with `ruff check .` (settings in `pyproject.toml`).
- Every batch result is appended to PROGRESS.md with a source hash (`code xxxxxxxx`); a project Stop hook
  (`.claude/hooks/progress_guard.sh`) reminds the coding assistant to log progress when code changed.
