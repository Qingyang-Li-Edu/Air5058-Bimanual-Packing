"""Shared context for skills: latest SensorPacket, arm controller, estimator, event log."""
from control.arm_ctrl import ArmCtrl
from sim.scene_builder import load_cfg


class Ctx:
    def __init__(self, cfg=None, dt=0.02, est=None, collisions=True):
        self.cfg = cfg or load_cfg()
        self.dt = dt
        self.ac = ArmCtrl(self.cfg, dt, collisions=collisions)
        self.est = est
        self.pkt = None
        self.step_name = "INIT"
        self.uncertainty = ""           # HUD: Uncertainty Triggered
        self.events = []
        self.t = 0.0
        self.edge_x = self.cfg["table"]["edge_x"]
        self.probe = None               # optional dev hook (evaluation only)
        self.probes = {}
        self.last_frame_t = 0.0         # time of the last overhead frame that arrived (camera dropout detection)
        self.hold_armed = False         # both jaws are expected to be clamped on the item (drop monitor armed)
        self.state = "INIT"             # task FSM state (HUD)

    def update(self, pkt):
        self.pkt = pkt
        self.t = pkt.t
        if pkt.overhead is not None:
            self.last_frame_t = pkt.t
        self.ac.update(pkt)
        if self.est is not None:
            self.est.update(pkt, self.ac)

    def mark(self, name):
        if self.probe is not None:
            self.probes[name] = self.probe()

    def log(self, msg, **kw):
        self.events.append((self.t, msg, kw))
        print(f"[{self.t:6.2f}] {self.step_name}: {msg} {kw if kw else ''}")


def drive(world, ctx, gen, n=10, max_ticks=100000, on_tick=None, monitor=None):
    """Run generator `gen` against the world until it finishes. Returns True if completed.

    `monitor(ctx)` is called every control tick and returns None, ("pause", reason) or an exception instance:
    a pause keeps the arms where they are (the generator is not advanced), an exception is thrown into the running
    skill at its current `yield` (it unwinds the skill; the task FSM catches it and recovers)."""
    pkt = world.step(None, n=1)
    ctx.update(pkt)
    ctx.ac.tare()
    ctx.paused = None
    for _ in range(max_ticks):
        act = monitor(ctx) if monitor else None
        try:
            if isinstance(act, BaseException):
                ctx.paused = None
                gen.throw(act)
            elif act is not None:
                if ctx.paused != act[1]:
                    ctx.paused = act[1]
                    ctx.log("PAUSE", reason=act[1])
            else:
                if ctx.paused is not None:
                    ctx.log("RESUME", after=ctx.paused)
                    ctx.paused = None
                next(gen)
        except StopIteration:
            return True
        pkt = world.step(ctx.ac.cmd(), n=n)
        ctx.update(pkt)
        if on_tick:
            on_tick(ctx)
    return False
