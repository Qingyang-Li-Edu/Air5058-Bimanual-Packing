# AIR 5058 v1.5 dual-arm packing cell

Two UR5e arms with Robotiq 2F-85 grippers pack glazed plates and ceramic vases in MuJoCo. The v1.5 controller classifies the stopped item, places cushions, inserts the item, folds the carton flaps, and transfers the carton through the sealer to the exit rollers. The controller uses camera images, joint and gripper encoders, wrist force/torque and PLC status. The carton erector pre-breaks the top flaps to 110°; they stay open by crease memory and only the arms move them. The final evaluation will use a frozen `freeze-v1.5` commit (not yet frozen).

## Setup

Use Python 3.13 in a clean conda environment. The robot models and their licenses are included in `assets/`.

```bash
conda create -n air5058-repro python=3.13 pip -y
conda activate air5058-repro
python -m pip install -r requirements.txt
mkdir -p out/v1.5
set -o pipefail
```

On macOS, use `mjpython` for the optional interactive viewer. For headless Linux install `libosmesa6`, `libegl1` and `libgl1`, then export `MUJOCO_GL=osmesa` and `PYOPENGL_PLATFORM=osmesa` before running the scripts.

## Verify and run a demo

```bash
ruff check . 2>&1 | tee out/v1.5/repro_ruff.log
python -u -m pytest tests -q 2>&1 | tee out/v1.5/repro_pytest.log
python -u main.py --seed 0 --f1 --f2 --out out/v1.5/repro_demo 2>&1 | tee out/v1.5/repro_demo.log
```

The demo writes `run.mp4`, `run.npz`, `run_events.json`, `result.json`, keyframes and figures under `--out`. The NPZ records held state, contact force smoothed over 10 ms, `F_crack`, `g_crack` and `item_intact`. The score reports protective resets and physical regrasp events separately. Batch evaluation is documented in [PLAN.md](PLAN.md). The final report is `report/AIR5058_final_report.pdf`; editing footage for the demo video comes from `report/render_footage.py`.

The simulated PLC controls the infeed stop, carton rollers and stops. F1 applies a 40–80 N forearm impact and latches both arm commands at the measured stop pose. The affected arm holds at 60% position stiffness with damping preserved. The simulated PLC accepts reset after at least 0.4 s, once the external push ends and joint speeds settle. The controller synchronizes setpoints and verifies seating after an interrupted grasp. This is a MuJoCo protective-stop model with simulation-specific gains and timing.

When a stop interrupts PLATE pitching, both arms return to the horizontal lift waypoint. The PLC reverses the open carton to the pre-station before the arms lower the plate onto the bench. The controller uses the pre-station keep-out for the regrasp, then advances the carton a second time.

When a stop interrupts a braced VASE grasp, the arms clear the open flaps vertically, carry the vase back to its table support, confirm support by wrist force, and relocalize before regrasping. The B carton can remain at the packing station during the regrasp. After brace withdrawal the neck hand uses a vertical set-down within the seat capture envelope, followed by visual verification. Outside that envelope it lifts vertically and aborts with the neck grasp retained.

F2 retains the calibrated GigE packet-loss process. A separate seeded draw can schedule one 1.5–3.5 s link interruption during product classification or a slide resurvey. A resumed acquisition requires a fresh estimate. `--no-recovery` aborts after a protective stop or a 1 s camera acquisition timeout. Scoring uses simulation truth outside the controller and requires the carton to reach the exit with the item intact and seated.

The stopped-belt calibration measured the same 2.16 mm median PLATE position error with and without filtering. During the packet-loss sequence, the maximum instantaneous error was 7.7 mm with filtering and 74.2 mm with raw frames. The rates above 10 mm were 0% and 4.2%, respectively. These are time-series results from the stopped belt. [Calibration log](out/v1.5/calibrate_f2.txt)

## Measured reproduction

To be re-measured on the frozen v1.5 commit in a clean environment.

## Delivery artifacts

```bash
python -u report/build_pdf.py 2>&1 | tee out/v1.5/rebuild_report_pdf.log
python -u report/render_footage.py            # about 40 min with 4 workers
```

The PDF build reads the report Markdown and its checked-in figures. `render_footage.py` re-simulates the episodes listed
in its `EPISODES` table and writes synchronised 1920x1080 / 25 fps camera tracks (`wide`, `front`, `cell`) plus the
perception camera feed, each as a clean and an annotated version, Chinese subtitles (`events.srt`) and step / event
tables under `out/v1.5/footage/<episode>/`. Frame k of every track is simulation time k/25 s. An episode with a frozen
`result.json` is compared with it field by field; a mismatch renames the folder `*_MISMATCH`. Overlays are display only.
The caption font is macOS STHeiti.

The repository keeps both final `summary.json` files, the paired ablation plot and the PLATE slide distribution.
Per-episode JSON, NPZ, event traces, keyframes, HUD videos and logs stay local under `out/`.

See [requirements.md](requirements.md) for course criteria and [PROGRESS.md](PROGRESS.md) for measured results. Controller code lives in `perception/`, `control/` and `fsm/`. Simulation lives in `sim/`, evaluation in `eval/` and recording in `viz/`.
