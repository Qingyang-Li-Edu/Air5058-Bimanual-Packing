import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from sim.scene_builder import build, load_cfg


def test_scene_compiles():
    cfg = load_cfg()
    m = build(cfg, item=dict(size="M", pos=[0.45, 0, 0.03], yaw=0.0, top_id=1, bottom_id=21)).compile()
    assert m.nu == 14
    assert build(cfg, robot_only=True).compile().nbody > 20
