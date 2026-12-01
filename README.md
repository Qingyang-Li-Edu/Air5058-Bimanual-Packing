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
python -u -m experiments.run_batch --compare --start 0 --n 10 --out out/v1/stage2_final 2>&1 | tee out/v1/stage2_protective_final.log
python -u main.py --seed 1 --f1-at 134 --out out/v1/plate_return_before_setdown 2>&1 | tee out/v1/plate_return_before_setdown.log
python -u main.py --seed 0 --f2-persistent --out out/v1/failure_f2 2>&1 | tee out/v1/failure_f2.log
python -u -m experiments.probe_v2_reach 2>&1 | tee out/v1/probe_physical_holders.log
python -u -m pytest tests -q 2>&1 | tee out/v1/pytest_protective_final_code.log
```

The demo writes `run.mp4`, `run.npz`, `run_events.json`, `result.json`, individual keyframes and three figures under `--out`. Use `--no-video` to skip the MP4 while keeping figures and screenshots. Batch starts from ten consecutive seeds. `--compare` reuses those seeds for full, no recovery, no perception filtering and no admittance variants, with a JSON result per mode and a comparison plot. Each run also writes its own trace and figures under `<out>/<mode>/seed_<n>/`. Add `--video` to save HUD video for every batch run. The NPZ records the held mask, item contact-force peaks in each control tick after 10 ms smoothing, `F_crack` in newtons, `g_crack` in item weights, and the cumulative `item_intact` flag. The score reports protective resets and physical regrasp events separately. `--no-f1 --no-f2` turns off runtime disturbances for a task-FSM baseline.

The simulated PLC controls the infeed stop, carton rollers and retractable flap holders. F1 applies a 40–80 N forearm impact and latches both arm commands at the measured stop pose. The affected arm holds at 60% position stiffness with damping preserved. The simulated PLC accepts reset after at least 0.4 s, once the external push ends and joint speeds settle. The controller synchronizes setpoints and verifies seating after an interrupted grasp. This is a MuJoCo protective-stop model with simulation-specific gains and timing.

When a stop interrupts PLATE pitching, both arms return to the horizontal lift waypoint. The PLC reverses the open carton to the pre-station before the arms lower the plate onto the bench. The controller uses the pre-station keep-out for the regrasp, then advances the carton a second time.

When a stop interrupts a braced VASE grasp, the arms clear the open flaps vertically, carry the vase back to its table support, confirm support by wrist force, and relocalize before regrasping. The B carton can remain at the packing station during the regrasp. After brace withdrawal the neck hand uses a vertical set-down within the seat capture envelope, followed by visual verification. Outside that envelope it lifts vertically and aborts with the neck grasp retained.

F2 retains the calibrated GigE packet-loss process. A separate seeded draw can schedule one 1.5–3.5 s link interruption during product classification or a slide resurvey. A resumed acquisition requires a fresh estimate. `--no-recovery` aborts after a protective stop or a 1 s camera acquisition timeout. The archived 450 N run and persistent blackout are case studies outside the paired trials. Scoring uses simulation truth outside the controller and requires the carton to reach the exit with the item intact and seated.

The stopped-belt calibration measured the same 2.16 mm median PLATE position error with and without filtering. During the packet-loss sequence, the maximum instantaneous error was 7.7 mm with filtering and 74.2 mm with raw frames. The rates above 10 mm were 0% and 4.2%, respectively. These are time-series results from the stopped belt. [Calibration log](out/v1/calibrate_f2.txt)

See [requirements.md](requirements.md) for course criteria and [PROGRESS.md](PROGRESS.md) for measured results. Controller code lives in `perception/`, `control/` and `fsm/`. Simulation lives in `sim/`, evaluation in `eval/` and recording in `viz/`.
