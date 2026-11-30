"""Sensor fusion: turns raw sensor values into a Perception snapshot.

Every simulation step the Perceiver reads all sensors and answers the
questions a strategy cares about:
    Where is the opponent?           IR proximity + camera + short memory
    Are we touching it?              IR proximity (front)
    Are we at the edge of the ring?  ground sensors
    Where are we on the ring?        wheel encoders + gyro odometry
    Are we stalled in a push?        wheel encoders vs. commanded speed
    Did something hit us?            accelerometer minus our own motion

Raw sensors are noisy, and reacting to every flicker makes a robot jitter.
So the Perceiver:
  * smooths the IR values (exponential filter),
  * uses hysteresis (a higher threshold to start detecting than to stop),
  * REMEMBERS where the opponent was for OPPONENT_MEMORY seconds, stored as
    a world-frame angle so it stays correct while the robot turns.
"""

import math
from dataclasses import dataclass, field

import config as C

# Angle of each ps sensor relative to the robot's front (rad, + = left).
PS_ANGLES = [-0.30, -0.80, -1.5708, -2.64, 2.64, 1.5708, 0.80, 0.30]
SECTORS = {                       # sector name -> sensor indexes
    "front": (0, 7), "front_right": (1,), "right": (2,),
    "back": (3, 4), "left": (5,), "front_left": (6,),
}


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Perception:
    time: float = 0.0
    calibrated: bool = False

    # IR proximity
    prox: list = field(default_factory=list)       # smoothed ps0..ps7
    ir_strength: float = 0.0     # 0 (nothing) .. 1 (touching)
    ir_sector: str = None        # strongest sector with a detection
    ir_bearing: float = None     # rad, + = left
    contact_front: bool = False
    contact_time: float = 0.0    # s of continuous front contact

    # camera
    cam_offset: float = None     # [-1 left, 1 right]
    cam_size: float = 0.0        # fraction of image covered by opponent
    cam_bearing: float = None    # rad, + = left
    opp_facing: bool = False     # opponent's front (yellow wedge) points at us

    # fused opponent estimate (camera > IR > memory)
    opp_bearing: float = None    # rad, + = left
    opp_age: float = 99.0        # s since the opponent was last sensed
    opp_source: str = None       # 'camera' | 'ir' | 'memory'

    # ground
    ground: list = field(default_factory=list)
    edge: str = None             # None | 'left' | 'right' | 'front' | 'back'
    edge_back: bool = False      # rear ground sensor sees the border

    # odometry
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0
    dist_from_center: float = 0.0
    speed: float = 0.0           # m/s measured from encoders
    odometer: float = 0.0        # m, total signed distance driven
    stuck_time: float = 0.0      # s spent stalled while driving
    stalemate_time: float = 4.0  # s, from the body's fighting style
    stalemate_head_on_only: bool = False

    # accelerometer
    impact: bool = False
    impact_dir: str = None       # side we were hit from
    tilted: bool = False

    @property
    def opponent_visible(self):
        """The camera sees the opponent right now."""
        return self.cam_offset is not None

    @property
    def opponent_known(self):
        """We sense the opponent now, or did very recently."""
        return self.opp_bearing is not None

    @property
    def stalemate(self):
        """Pushing without winning: wheels stalled, or long head-on contact
        (when the wheels slip the encoders still turn, so contact time is
        the backup signal)."""
        if self.stuck_time > C.STUCK_TIME:
            return True
        # a robot that only fears the opponent's front keeps pushing a side
        if self.stalemate_head_on_only and not self.opp_facing:
            return self.contact_time > 3 * self.stalemate_time
        return self.contact_time > self.stalemate_time

    @property
    def threat_behind(self):
        # proximity sensors must confirm it; an accelerometer jolt alone can
        # come from our own wheels slipping or the robot rocking
        return self.ir_sector == "back"

    def summary(self):
        def f(v):
            return "-" if v is None else f"{v:+.2f}"
        return (f"opp={f(self.opp_bearing)}[{self.opp_source or '-'}] "
                f"ir={self.ir_sector or '-'}({self.ir_strength:.2f}) "
                f"cam={f(self.cam_offset)}/{self.cam_size:.2f}"
                f"{'/FACING' if self.opp_facing else ''} "
                f"edge={self.edge or '-'}{[int(g) for g in self.ground]} pos=({self.x:+.2f},{self.y:+.2f}) "
                f"v={self.speed:+.2f} contact={self.contact_time:.1f} "
                f"stuck={self.stuck_time:.1f} hit={self.impact_dir or '-'}"
                f"{' TILTED' if self.tilted else ''}")


class Perceiver:
    def __init__(self, io, opponent_color, style):
        self.io = io
        self.opponent_color = opponent_color
        self.style = style
        self._ps_samples = []
        self._gs_samples = []
        self.ps_base = None
        self.gs_base = None
        self._ps_filtered = None
        self._detected = [False] * 8
        self.x = self.y = self.heading = 0.0
        self._last_enc = None
        self._last_time = None
        self._last_speed = 0.0
        self._odometer = 0.0
        self._stuck = 0.0
        self._contact = 0.0
        self._tilt = 0.0
        self._opp_world = None        # last known opponent direction (world)
        self._opp_time = -99.0
        self._opp_source = None

    def reset_pose(self, x, y, heading):
        self.x, self.y, self.heading = x, y, heading
        self._last_enc = None
        self._last_speed = 0.0
        self._stuck = 0.0
        self._contact = 0.0
        self._opp_world = None
        self._opp_time = -99.0

    # ------------------------------------------------------------- main
    def sense(self, t, command=(0.0, 0.0)):
        p = Perception(time=t, stalemate_time=self.style["stalemate_time"],
                       stalemate_head_on_only=not self.style["charge"])
        raw = self.io.proximity()
        ground = self.io.ground()
        p.ground = ground

        if not self._calibrate(raw, ground):
            p.prox = raw
            return p
        p.calibrated = True

        dt = 0.0 if self._last_time is None else t - self._last_time
        self._last_time = t

        self._proximity(p, raw)
        self._contact = self._contact + dt if p.contact_front else 0.0
        p.contact_time = self._contact
        self._camera(p)
        self._ground(p, ground)
        self._odometry(p, dt, command)
        self._accelerometer(p, dt)
        self._fuse_opponent(p, t)
        return p

    # ------------------------------------------------------ calibration
    def _calibrate(self, prox, ground):
        """Average the first readings (no opponent near, robot on white)."""
        if self.ps_base is not None:
            return True
        self._ps_samples.append(prox)
        self._gs_samples.append(ground)
        if len(self._ps_samples) < C.CALIBRATION_STEPS:
            return False
        n = len(self._ps_samples)
        self.ps_base = [sum(s[i] for s in self._ps_samples) / n for i in range(8)]
        self._ps_filtered = list(self.ps_base)
        if ground:
            self.gs_base = [max(1.0, sum(s[i] for s in self._gs_samples) / n)
                            for i in range(len(ground))]
        print(f"[{self.io.body}] calibrated: ps={[int(v) for v in self.ps_base]} "
              f"gs={[int(v) for v in self.gs_base or []]}")
        return True

    # ---------------------------------------------------------- sensors
    def _proximity(self, p, raw):
        a = C.IR_SMOOTHING
        self._ps_filtered = [a * v + (1 - a) * f for v, f in zip(raw, self._ps_filtered)]
        prox = self._ps_filtered
        p.prox = prox

        strength = []
        for i, v in enumerate(prox):
            rel = v - self.ps_base[i]
            # hysteresis: harder to start detecting than to keep detecting
            limit = C.IR_RELEASE_MARGIN if self._detected[i] else C.IR_DETECT_MARGIN
            self._detected[i] = rel > limit
            s = rel / max(1.0, C.IR_CONTACT - self.ps_base[i])
            strength.append(max(0.0, min(1.0, s)) if self._detected[i] else 0.0)

        best_sector, best = None, 0.0
        for name, idx in SECTORS.items():
            s = max(strength[i] for i in idx)
            if s > best:
                best_sector, best = name, s
        p.ir_sector, p.ir_strength = best_sector, best

        # bearing = strength-weighted circular mean of the sensor angles
        sx = sum(s * math.cos(a) for s, a in zip(strength, PS_ANGLES))
        sy = sum(s * math.sin(a) for s, a in zip(strength, PS_ANGLES))
        if sx or sy:
            p.ir_bearing = math.atan2(sy, sx)
        p.contact_front = max(prox[0], prox[7]) > C.IR_CONTACT

    def _camera(self, p):
        offset, size, facing = self.io.find_color(self.opponent_color)
        p.cam_offset, p.cam_size, p.opp_facing = offset, size, facing
        if offset is not None:
            fov = self.io.camera.getFov()
            p.cam_bearing = -offset * fov / 2

    def _fuse_opponent(self, p, t):
        """Best current estimate of the opponent direction, with memory."""
        if p.cam_bearing is not None:
            bearing, source = p.cam_bearing, "camera"
        elif p.ir_bearing is not None:
            bearing, source = p.ir_bearing, "ir"
        else:
            bearing, source = None, None

        if bearing is not None:
            self._opp_world = wrap_angle(self.heading + bearing)
            self._opp_time = t
            self._opp_source = source
            p.opp_bearing, p.opp_age, p.opp_source = bearing, 0.0, source
        elif self._opp_world is not None and t - self._opp_time < C.OPPONENT_MEMORY:
            p.opp_bearing = wrap_angle(self._opp_world - self.heading)
            p.opp_age = t - self._opp_time
            p.opp_source = "memory"

    def _ground(self, p, ground):
        if not self.gs_base or len(ground) < 3:
            return
        black = [g / b < C.GROUND_EDGE_RATIO for g, b in zip(ground, self.gs_base)]
        left, centre, right = black[:3]
        p.edge_back = len(black) > 3 and black[3]
        if p.edge_back and not (left or centre or right):
            p.edge = "back"
        elif left and not right:
            p.edge = "left"
        elif right and not left:
            p.edge = "right"
        elif left or centre or right:
            p.edge = "front"

    def _odometry(self, p, dt, command):
        enc = self.io.encoders()
        if enc is not None and self._last_enc is not None and dt > 0:
            r, axle = self.io.wheel_radius, self.io.axle_length
            dl = (enc[0] - self._last_enc[0]) * r
            dr = (enc[1] - self._last_enc[1]) * r
            d = (dl + dr) / 2
            gyro = self.io.angular_velocity()
            if gyro is not None:
                dtheta = gyro[2] * dt          # true rotation, even if slipping
            else:
                dtheta = (dr - dl) / axle
            self.heading = wrap_angle(self.heading + dtheta)
            self.x += d * math.cos(self.heading)
            self.y += d * math.sin(self.heading)
            p.speed = d / dt
            self._odometer += d

            # stalled: we ask to drive (not just turn) but don't move
            asked = abs(command[0] + command[1]) / 2
            if asked > C.STUCK_COMMAND and abs(p.speed) < C.STUCK_SPEED:
                self._stuck += dt
            else:
                self._stuck = 0.0
        if enc is not None:
            self._last_enc = enc

        p.x, p.y, p.heading = self.x, self.y, self.heading
        p.odometer = self._odometer
        p.dist_from_center = math.hypot(self.x, self.y)
        p.stuck_time = self._stuck

    def _accelerometer(self, p, dt):
        acc = self.io.acceleration()
        if acc is None or dt <= 0:
            return
        ax, ay, az = acc                       # robot frame: x fwd, y left
        self._tilt = self._tilt + dt if az < C.TILT_ACCEL_Z else 0.0
        p.tilted = self._tilt > C.TILT_TIME

        # Subtract what our OWN motion explains: forward acceleration from
        # the change in wheel speed, sideways (centripetal) from turning.
        own_ax = (p.speed - self._last_speed) / dt
        self._last_speed = p.speed
        gyro = self.io.angular_velocity()
        own_ay = p.speed * (gyro[2] if gyro else 0.0)
        rx, ry = ax - own_ax, ay - own_ay

        if math.hypot(rx, ry) > C.IMPACT_ACCEL:
            p.impact = True
            # a hit pushes us AWAY from the side it came from
            if abs(rx) >= abs(ry):
                p.impact_dir = "front" if rx < 0 else "back"
            else:
                p.impact_dir = "left" if ry < 0 else "right"
