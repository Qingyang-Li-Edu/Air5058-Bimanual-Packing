# AIR 5058 dual-arm packing cell

Two UR5e arms with Robotiq 2F-85 grippers pack glazed plates and ceramic vases in MuJoCo. The cell classifies the stopped item, fits the bottom cushion, grasps and inserts the item, places the top cushion, folds the flaps, and hands the carton off to the sealer and exit rollers. The controller uses camera images, joint and gripper encoders, wrist force/torque and PLC status.

## Setup

Use Python 3.13 in a clean environment. The robot models and their licenses are included in `assets/`.

```bash
python3.13 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
mkdir -p out/v1
set -o pipefail
```

On macOS, use `mjpython` for the optional interactive viewer. For headless Linux install `libosmesa6`, `libegl1` and `libgl1`, then export `MUJOCO_GL=osmesa` and `PYOPENGL_PLATFORM=osmesa` before running the scripts.

## Run and verify

```bash
python -u main.py --seed 0 --f1 --f2 --out out/v1/demo 2>&1 | tee out/v1/demo.log
python -u main.py --seed 0 --f1 --f2-blackout 0 5 --out out/v1/demo_recovery 2>&1 | tee out/v1/demo_recovery.log
python -u -m experiments.run_batch --start 0 --n 10 --f1 --f2 --compare --out out/v1/stage2_final 2>&1 | tee out/v1/stage2_final.log
python -u main.py --seed 0 --f2-persistent --out out/v1/failure_f2 2>&1 | tee out/v1/failure_f2.log
python -u main.py --seed 0 --f1-at 44 --f1-force 300 --out out/v1/f1_recovery_table_300N 2>&1 | tee out/v1/f1_recovery_table_300N.log
python -u main.py --seed 0 --f1-at 44 --f1-force 450 --out out/v1/f1_recovery_table_450N 2>&1 | tee out/v1/f1_recovery_table_450N.log
python -u -m experiments.probe_v2_reach 2>&1 | tee out/v1/probe_physical_holders.log
python -u -m pytest tests -q 2>&1 | tee out/v1/pytest_stage2_release.log
```

The demo writes `run.mp4`, `run.npz`, `run_events.json`, `result.json`, individual keyframes and three figures under `--out`. Use `--no-video` to skip the MP4 while keeping figures and screenshots. Batch starts from ten consecutive seeds. `--compare` reuses those seeds for full, no recovery, no perception filtering and no admittance variants, with a JSON result per mode and a comparison plot. `--no-f1 --no-f2` turns off runtime disturbances for a task-FSM baseline.

The fixed infeed stop and the stoppable carton rollers are part of the simulated PLC. The mechanism opens access by holding the flaps with contact rollers on a line-mounted carriage. The rollers withdraw before the fold starts. Fault F1 applies a physical push to a forearm. Fault F2 drops entire camera frames or removes pixel packets. Scoring uses simulation truth outside the controller and requires the carton to reach the exit with the item intact and seated.

See [requirements.md](requirements.md) for course criteria and [PROGRESS.md](PROGRESS.md) for measured results. Controller code lives in `perception/`, `control/` and `fsm/`. Simulation lives in `sim/`, evaluation in `eval/` and recording in `viz/`.
