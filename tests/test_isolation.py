"""Ground-truth isolation: perception/, control/, fsm/ must never touch model/data or eval.ground_truth."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
BAD = [r"\.data\b", r"eval\.ground_truth", r"from sim\.world", r"import sim\.world", r"body\(\"item\"\)"]


def test_no_ground_truth_in_controller():
    for pkg in ("perception", "control", "fsm"):
        for f in (ROOT / pkg).glob("*.py"):
            txt = f.read_text()
            for pat in BAD:
                assert not re.search(pat, txt), f"{f.name} matches {pat}"


def test_mjdata_only_in_robot_kinematics():
    """MjData may only appear in control/arm_ctrl.py and control/ik.py, on the robot-only model (clearance checks,
    the gripper linkage table)."""
    for pkg in ("perception", "fsm", "control"):
        for f in (ROOT / pkg).glob("*.py"):
            if f.name in ("arm_ctrl.py", "ik.py"):
                continue
            assert "MjData" not in f.read_text(), f.name
