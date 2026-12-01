"""Shared context for skills: latest SensorPacket, arm controller, estimator, event log, and the drive loop."""
from control.arm_ctrl import ArmCtrl
from sim.scene_builder import load_cfg

HAND_X = 0.18          # hands this far forward of the robots can already be seen at the belt edge of the image
HAND_Y = 0.20           # a hand lower than HAND_Z and closer than this to the belt centre line hides / mimics the product
HAND_Z = 0.40
CAM_TIMEOUT = 1.0
PAUSE_LIMIT = 20.0


class Ctx:
    def __init__(self, cfg=None, dt=0.02, est=None, collisions=True):
        self.cfg = cfg or load_cfg()
        self.dt = dt
        self.ac = ArmCtrl(self.cfg, dt, collisions=collisions)
        self.est = est
        self.pkt = None
        self.step_name = "INIT"
        self.state = "INIT"             # task FSM state (HUD)
        self.events = []
        self.t = 0.0
        self.last_frame_t = 0.0         # time of the last overhead frame that arrived (camera dropout detection)
        self.last_img = None
        self.paused = None
        self.hold_armed = False         # the product is expected to be clamped (drop / slip monitor armed)
        self.brace_armed = False
        self.kind = None                # product kind decided by the estimator's vote
        self.vision_timeout = None      # development skills do not gate on fresh frames
        self.admittance = True
        self.held = {}                  # side -> pose of the held object in that gripper's TCP frame
        self.vase_pick = None           # reversible neck TCP pose above the original table support
        self.plate_lift = None          # reversible waypoint before the plate pitch
        self.verify_seat = False       # set when a protective stop interrupts a held load
        self.hook = None                # development hook: called with a label at selected moments (never feeds the controller)

    def update(self, pkt):
        self.pkt = pkt
        self.t = pkt.t
        if pkt.overhead is not None:
            self.last_frame_t = pkt.t
            self.last_img = pkt.overhead
        self.ac.update(pkt)
        if self.est is not None:
            over = any(self.ac.tcp(sd).translation()[0] > HAND_X and abs(self.ac.tcp(sd).translation()[1]) < HAND_Y
                       and self.ac.tcp(sd).translation()[2] < HAND_Z for sd in ("left", "right"))
            if self.est.frozen and not over:
                self.est.resync()                  # hands left the view: measure afresh
            self.est.frozen = over
            self.est.update(pkt)

    def log(self, msg, **kw):
        self.events.append((self.t, msg, kw))
        print(f"[{self.t:6.2f}] {self.step_name}: {msg} {kw if kw else ''}")

    def wait_sensor(self, ready, phase, window=None):
        """Only gate motions that consume a new visual measurement; tracking keeps its last command."""
        if self.vision_timeout is None:
            return
        if window:
            self.ac.station["vision_window"] = window
            yield
        start = self.t
        previous = self.state
        try:
            while self.pkt.station.get("camera_link_down") or not ready():
                if self.t - start >= self.vision_timeout:
                    from control.motion import MotionFailed
                    raise MotionFailed(f"PAUSE_LIMIT: {phase} exceeded {self.vision_timeout:.0f} s")
                if self.t - start >= CAM_TIMEOUT and self.state != "WAIT_SENSOR":
                    self.state = "WAIT_SENSOR"
                    self.log("WAIT_SENSOR", phase=phase)
                yield
        finally:
            if window:
                self.ac.station["vision_window"] = None
        if self.state == "WAIT_SENSOR":
            self.state = previous
            self.log("sensor ready", phase=phase)

    def inspect_frame(self, phase):
        self.ac.station["inspect"] = True
        try:
            yield
            yield from self.wait_sensor(lambda: self.pkt.depth is not None, phase)
            if self.vision_timeout is None:
                # Development skills also need an RGB-D frame for geometric inspection.
                for _ in range(int(CAM_TIMEOUT / self.dt)):
                    if self.pkt.depth is not None:
                        break
                    yield
            return self.pkt.overhead, self.pkt.depth
        finally:
            self.ac.station["inspect"] = False


def drive(world, ctx, gen, n=10, max_ticks=100000, on_tick=None, monitor=None):
    """Run generator `gen` against the world until it finishes. Returns True if completed.

    `monitor(ctx)` is called every control tick and returns None, ("pause", reason) or an exception instance:
    a pause keeps the arms where they are (the generator is not advanced), an exception is thrown into the running
    skill at its current `yield` (it unwinds the skill; the task FSM catches it and recovers)."""
    ctx.update(world.step(None, n=1))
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
        ctx.update(world.step(ctx.ac.cmd(), n=n))
        if on_tick:
            on_tick(ctx)
    return False
