# AIR 5058 Final Project — Design

**Bimanual flat-item pack cell: slide-to-edge pre-grasp → edge pinch + hanging lift with in-hand SKU scan → hanging carry + tilt-in placement → void-fill → RSC flap closing → push to case sealer**

Two UR5e arms + Robotiq 2F-85 · MuJoCo 4.0.1 · Python 3.13 · model-based (FSM + mink IK + admittance)

This file describes the design **as implemented** (rev 5, 2026-11-28). Items marked *(planned)* are not built yet.
Status, numbers and the reasons for every change are in [PROGRESS.md](PROGRESS.md) (decision list D1–D…).

---

## 0. Ground rules

1. **Realism first.** Every object, grasp, fixture, step and fault has a real-logistics counterpart. Fixtures that
   make the task easier are allowed only when real pack stations have them (side guides, stop gates, flap holders).
2. **Ground-truth isolation.** `perception/`, `control/` and `fsm/` see only a `SensorPacket` (overhead RGB, scanner
   RGB, joint encoders, gripper encoders, wrist F/T, time). Object ground truth is read only by `eval/ground_truth.py`
   (scoring, error curves). `tests/test_isolation.py` enforces this.
3. **Measure before claiming.** Success rates are only quoted from `experiments/run_batch.py` on seeds that were not
   used for tuning; every batch is recorded automatically with a code-version hash.

## 1. Requirements recap (course)

MuJoCo + Python > 3.12; two identical 6-DoF arms; a bimanual prehensile task with ≥ 5 independent motion steps and
dynamic physics; ≥ 2 random initial conditions + ≥ 2 runtime faults that break the task if unhandled, plus recovery;
10-trial success rate, ablations, 3D trajectories, error curves, HUD with `Current Step` / `Uncertainty Triggered`,
failure-case analysis.

## 2. Cell layout (config.yaml)

| Element | Value | Real-world basis |
|---|---|---|
| Arms | UR5e bases at (−0.22, ±0.25, −0.20), yawed 180° so pan = 0 faces +x; left arm at +y | Dual-arm pack cell on pedestals |
| Packing table | top z = 0, robot-side edge x = 0.30 | Pack bench with an infeed region x∈[0.40, 0.50], \|y\| ≤ 0.06 |
| Case conveyor | lowered into a well between the pedestals and the table, z = −0.40, x∈[−0.04, 0.29] | Low case conveyor beside the bench |
| Carton A (S) | centre (0.15, −0.28), on a 5 cm riser | Right-sized RSC from a case erector |
| Carton B (M) | centre (0.12, +0.28) | 〃 |
| Packing nest | per carton: low side guides (4.5 cm, 6 mm gap) + mocap pop-up stop gate on the outbound end | Pack-station side guides and stop gate |
| Flap holders | majors held open outward at 125°; the station retracts them at the start of Step 5 (request `holders<C>`), after which the majors rest ~92–103° on the board's memory | Station flap holders / ploughs |
| Overhead camera | (0.35, 0, 1.15), 640×480, fovy 45° | Cell camera |
| Presentation scanner | camera at (0, 0, 0.16) between the arm bases, looking +x | Induction scan tunnel / bottom-code scanner |
| Pad dispensers | (0.45, ±0.40), one per arm side | Void-fill dispenser |
| Stop gate + case sealer | the gate (request `gate<C>`) drops at the start of the push; the sealer at \|y\| = 0.37 tapes the carton (request `seal<C>`) only if it is in the lane and both majors are closed. All three are station actions executed by `sim/world.py` on controller request | Pop-up stop gate and semi-automatic case sealer |

## 3. Objects

| Object | Model |
|---|---|
| Item | Rigid flat boxed product. S 0.15×0.23×0.055 m, M 0.18×0.28×0.06 m (long axis along y). Internal ballast on a damped slide joint along the long axis (range ±30 % of the half-length). Pose fiducial (ArUco 1) on one large face, SKU code (20 = S, 21 = M) on the other; which face is up is random. |
| Cartons | RSC (FEFCO 0201), inner = item + 6 cm clearance (x, y), depth = item height + 4.2 cm. Majors on the ±x walls (spring hinge), minors on the ±y ends (dead-fold hinge: friction, no spring). Bottom has low friction (μ 0.25, slides on the conveyor) with a board-on-board inner liner (μ 0.45) for the packed item. Marker on the robot-side wall (A = 30, B = 31); markers on the majors (40–43) for the closed check. |
| Void-fill pad | Small soft pad (over-damped contact), coloured blob for detection. |

## 4. Task steps (6 motion steps, 5 bimanual; all terminations from sensor-derived estimates)

| # | Step | Arms | Termination | Real-world basis |
|---|---|---|---|---|
| 1 | **Slide-to-edge by top-press drag.** Both closed fingertips press the top face (admittance, ≈15 N each) and drag the item toward the robot. Differential drag corrects yaw; a common lateral drag centres the item on the cell axis (y = 0). If a fingertip slips off (F/T contact lost > 0.4 s), both lift and re-press (≤ 3 times). | Both, non-prehensile | overhang ≈ 4 cm, \|yaw\| < 3°, \|y\| < 6 mm | Pre-grasp sliding of thin objects (Hang et al. 2019); singulation/centring before pick |
| 2 | **Edge pinch + hanging lift + scan.** Plan an IK branch whose lift/re-orientation is trackable, whose approach clears the cartons, and from which the chosen carton is reachable. Both grippers pinch the overhang (world y ± 0.09), lift 20 cm, pitch the wrists 90° so the item hangs vertically (near-zero grip moment). The bottom face is presented to the scanner; SKU = 5-frame majority vote + footprint consistency → carton A/B. | Both, prehensile | both jaw gaps ∈ [0.6, 1.2]× thickness after pinch and after hang; SKU resolved | Robotic induction presents codes to a scanner during transfer |
| 3 | **Hanging carry + tilt-in.** Carry horizontally over the carton, descend above the flap tips, lower the bottom edge next to the robot-side wall, tilt **away from the robot** (25–40°, chosen by offline rollout), guarded descent until F/T sees the edge touch down, open, follow-through 30° along the arc. The item falls flat, so its original top face ends up down (pick 90° + tilt 90°). Vision checks it lies flat; if not, topple push; then two-point press-settle. | Both, prehensile | item marker inside the carton footprint and facing up | How packers insert flat items |
| 4 | **Void-fill pad.** The arm on the carton's side picks the pad from its own dispenser and places it on the item; the other arm parks. | One | pad blob inside the carton | Void-fill insertion |
| 5 | **Flap closing** (RSC order). The station retracts the flap holders. **Minors:** mirrored two-arm sweeps of closed fingertips along the outer face from 132° to flat; the fingertip's normal offset is admittance-regulated to ≈4 N so it follows the flap wherever it actually lies (90–126° after loading). **Majors:** one arm per major, start 104° → 0° with the same regulation; the tool leans over the carton while a major stands (the far major lies under the table's slab edge: 24° → 0°); the arm on the outbound side (the *holder*) ends its sweep on the seam and keeps pressing. Assignment of arms and hinge offsets is chosen by offline rollout; the approach goes over the flap tip from inside so the gripper never crosses the board. | Both | all sweeps tracked and not jammed (< 60 N for 0.5 s) | Manual flap folding before a sealer |
| 6 | **Hold-and-push to the sealer.** The holder presses the seam (admittance, 12 N, damping 2000 N·s/m after the D43 retune - 1200 oscillated 2-50 N) so the majors cannot spring back, the other arm (*pusher*) moves to the inbound end wall (low orientation weight: position matters, tilt does not), the gate drops, both follow **one min-jerk displacement** of 9 cm along the guides to the sealer lane. The station tapes the carton. | Both | after parking: both major markers visible, flat (IPPE tilt < 12°) and the marker positions in the lane (± 4 cm) | Semi-automatic case sealer |

## 5. Uncertainty models (`sim/uncertainty.py`, seeded, every event logged)

| ID | Model | Why it breaks the task if unhandled |
|---|---|---|
| R1 | Item pose in the infeed region: x, y uniform, yaw U(±12°) (rejection-sampled off the cartons) | Fixed motions miss the press/pinch |
| R2 | Size S/M (decides the carton), ballast mass U(0.6, 1.0) kg, initial ballast offset U(±30 %), SKU face up/down 50/50 | Wrong carton without the SKU read; CoM shifts change drag rotation and grip loads |
| F1 | Gripper supply brown-out: both grippers lose holding force for 3–4.5 s (common-mode driver fault; a single gripper is harmless, the other pinch carries the item). Onset uniform over the hold time accumulated while the item is low over the table (z < 10 cm) or inside a carton footprint (13–22 s measured) | Item drops; an open-loop sequence continues with an empty grasp. A drop from the edge hang over the conveyor well is excluded from the window (unrecoverable, tested separately as a failure case) |
| F2 | Camera fault, Gilbert–Elliott chain per frame (p_gb 0.12, p_bg 0.45) armed from the start until the carton is packed; BAD state = dropped frame, image jitter (σ ≈ 6 px, ≈ several cm), or SKU misread | Single-frame reading picks the wrong carton or mis-pinches |

## 6. Algorithm modules

- **Perception** (`perception/`): ArUco (DICT_4X4_50) + `solvePnP(IPPE_SQUARE)`; table-plane prior for z;
  constant-velocity Kalman filter + Mahalanobis gating (with gate lock-out recovery: a run of mutually consistent rejected
  measurements restarts the track; the slide skill feeds the commanded finger displacement in as process input and ends only on
  a recent measurement); K-frame SKU vote cross-checked with the footprint size class;
  attached mode while held (pose from the two TCPs); carton pose = median of detections of the cardboard outline taken
  while the arms are out of view (closed mask, central band for the near tip, calibrated 4 mm x bias); lies-flat check from
  the marker normal; pad colour blob; closed-flap check from the major markers (best IPPE solution).
- **Control** (`control/`): mink differential IK on a robot-only model built by the same scene builder; tasks per arm +
  posture; configuration/velocity limits; collision limits (arm–arm, links–table, carton keep-out boxes in modes
  `links` / `AB` / target-carton; the boxes follow the carton's state: open → minors folded → majors folded). Never drops collision limits: if the QP is infeasible for > 1 s the motion fails
  (`TrackInfeasible`). Plans are gated by offline rollouts (`candidates` + `rollout`). Bimanual moves share one time
  base with error-based time scaling. Admittance on gravity-compensated F/T for pressing, flap pushing, touch-down.
- **Task logic** (`fsm/`): skills are generators driven one control tick at a time by `fsm.context.drive`, which calls
  `fsm.task_fsm.monitor` every tick and can throw an exception into the running skill. `task_fsm.run_task`: STEP1 → STEP2 →
  STEP3 → SETTLE → STEP4 → STEP5 → STEP6 → DONE, plus RECOVERY and ABORT (`TaskAbort`).
  - F1: drop monitor armed only between the pinch and the planned release (`ctx.hold_armed`): a jaw gap > 1.35× or
    < 0.45× the item thickness raises `GripFault` → RECOVERY: open, wait until the gripper answers a close command,
    retreat, park the arms, look: item on the table → back to Step 1 (≤ 3 retries, size class kept); item lying in the
    well → ABORT; otherwise in a carton → SETTLE (flatness check, topple push, press-settle) and on with Step 4.
    A pinch that closes on nothing retries Step 1 once.
  - F2: the estimator absorbs single bad frames (gate, K-frame vote with footprint check); the camera monitor pauses
    the arms (`WAIT_SENSOR`) after 1 s without an overhead frame and aborts after 20 s; SKU unresolved → ABORT.
- **Viz/log** *(planned)*: HUD (`set_texts` live, `cv2.putText` on recorded frames), per-step EE trajectories,
  robot–target errors and fault events → `.npz`.

## 7. Experiments *(planned unless noted)*

- Development statistics (exists): `python -m experiments.run_batch --start 200 --n 24` — Steps 1–6, F1/F2 off,
  scored from ground truth (taped in the lane, both majors/minors closed, item and pad inside); results are appended to
  PROGRESS.md automatically.
- Main: 10 seeded trials with R1, R2, F1, F2 all active: success rate (target ≥ 9/10), time, recoveries, fault timeline.
- Ablations (10 seeds each): no recovery; no filter/gating/vote; no admittance. No-recovery must collapse.
- Figures: two-arm 3D EE trajectories with fault markers; per-step robot–target error curves; keyframes; F/T traces.
- Failure cases: F1 beyond the retry cap; F1 over the carton; persistent misread caught by the footprint check;
  persistent F2 → timeout.

## 8. Remaining build order

1. Steps 1–4 ≥ 90 % on fresh seeds ✅.
2. Step 5 flap closing + Step 6 hold-and-push + sealer: built, statistics running (see PROGRESS.md).
3. `task_fsm.py` + F1/F2 recovery ✅ (main faults-on statistics in PROGRESS.md).
4. HUD + logging.
5. Experiments, figures, failure cases.
6. `main.py`, README, environment file, one headless run on Linux/Windows.

## 9. References

- Hang, Morgan & Dollar, RA-L 2019 (pre-grasp sliding); Eppner et al. 2015 (slide-to-edge grasping).
- Hou, Jia & Mason, RSS 2020 (pivoting / shared grasps with parallel grippers).
- Robotic parcel induction with in-motion code scanning (vendor material: PickOne, Kindred INDUCT).
- mujoco_menagerie (`universal_robots_ur5e`, `robotiq_2f85`); mink (IK).
