"""Action library: HOW the robot carries out a decision.

Every action turns a Perception into wheel speeds (left, right) in [-1, 1].
Two kinds:
  * continuous actions (Search, Track, Ram, ...) run until the decision
    layer picks something else - they never set `done`;
  * manoeuvres (TurnBy, Drive, and Sequences of them such as EscapeEdge)
    run to completion and then set `done = True`.

Decision algorithms (strategies/) only choose WHICH action to run; this
split keeps "what to do" separate from "how to do it".
Angles: positive = counter-clockwise = to the robot's left.
"""

import math
import random

import config as C
from perception import wrap_angle


def clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


class Action:
    name = "action"
    leds = 1                          # LEDs lit while this action runs

    def __init__(self):
        self.done = False
        self.t0 = 0.0

    def start(self, p, t):
        self.t0 = t
        self.done = False
        self.on_start(p, t)
        return self

    def on_start(self, p, t):
        pass

    def elapsed(self, t):
        return t - self.t0

    def step(self, p, t):
        raise NotImplementedError

    def __repr__(self):
        return self.name


# ---------------------------------------------------------------- primitives
class Drive(Action):
    """Drive straight for `distance` metres (odometry) at `speed` (sign =
    direction). Distances, not durations, so a fast and a slow robot both
    back off the same few centimetres. `timeout` stops it if blocked."""
    name = "drive"

    def __init__(self, speed, distance, timeout=1.5):
        super().__init__()
        self.speed, self.distance, self.timeout = speed, distance, timeout
        self.start_odo = 0.0

    def on_start(self, p, t):
        self.start_odo = p.odometer

    def step(self, p, t):
        if (abs(p.odometer - self.start_odo) >= self.distance
                or self.elapsed(t) >= self.timeout
                or (self.speed < 0 and p.edge_back)):   # never reverse off
            self.done = True
            return 0.0, 0.0
        # reversing is half-blind (one rear sensor): never faster than 60 %
        speed = max(self.speed, -0.6)
        return speed, speed


class Arc(Action):
    """Drive `distance` metres along a curve: `turn` > 0 curves left."""
    name = "arc"

    def __init__(self, speed, turn, distance, timeout=1.5):
        super().__init__()
        self.speed, self.turn = speed, turn
        self.distance, self.timeout = distance, timeout
        self.start_odo = 0.0

    def on_start(self, p, t):
        self.start_odo = p.odometer

    def step(self, p, t):
        if (abs(p.odometer - self.start_odo) >= self.distance
                or self.elapsed(t) >= self.timeout):
            self.done = True
            return 0.0, 0.0
        return self.speed - self.turn, self.speed + self.turn


class TurnBy(Action):
    """Turn in place by `angle` rad, closed loop on the odometry heading."""
    name = "turn"

    def __init__(self, angle, max_speed=0.8, timeout=1.5):
        super().__init__()
        self.angle, self.max_speed, self.timeout = angle, max_speed, timeout
        self.target = 0.0
        self.check_heading, self.check_time = 0.0, 0.0

    def on_start(self, p, t):
        self.target = wrap_angle(p.heading + self.angle)
        self.check_heading, self.check_time = p.heading, t

    def step(self, p, t):
        err = wrap_angle(self.target - p.heading)
        if abs(err) < 0.08 or self.elapsed(t) > self.timeout:
            self.done = True
            return 0.0, 0.0
        # no progress for 0.5 s (wheels blocked or lifted): give up
        if t - self.check_time > 0.5:
            if abs(wrap_angle(p.heading - self.check_heading)) < 0.1:
                self.done = True
                return 0.0, 0.0
            self.check_heading, self.check_time = p.heading, t
        # P-controller with a minimum speed so we don't stall near the target
        w = clamp(1.5 * err, -self.max_speed, self.max_speed)
        if abs(w) < 0.25:
            w = math.copysign(0.25, w)
        return -w, w


class Sequence(Action):
    """Run several actions one after another (a scripted manoeuvre)."""

    def __init__(self, name, *actions, leds=2):
        super().__init__()
        self.name, self.actions, self.leds = name, list(actions), leds
        self.index = 0

    def on_start(self, p, t):
        self.index = 0
        self.actions[0].start(p, t)

    def step(self, p, t):
        while self.index < len(self.actions):
            current = self.actions[self.index]
            cmd = current.step(p, t)
            if not current.done:
                return cmd
            self.index += 1
            if self.index < len(self.actions):
                self.actions[self.index].start(p, t)
        self.done = True
        return 0.0, 0.0


# ------------------------------------------------------- continuous actions
class Search(Action):
    """Spin in place looking for the opponent; every few seconds make a short
    hop forward (only if safely inside the ring) to change the viewpoint."""
    name = "search"
    leds = 1

    def __init__(self, direction=1.0):
        super().__init__()
        self.direction = direction

    def step(self, p, t):
        phase = self.elapsed(t) % 2.5
        if phase > 2.1 and p.dist_from_center < C.SAFE_RADIUS:
            return 0.6, 0.6
        return -0.45 * self.direction, 0.45 * self.direction


class ReturnToCenter(Action):
    """Head back to the middle of the ring using odometry."""
    name = "center"
    leds = 2

    def step(self, p, t):
        if p.dist_from_center < 0.08 or self.elapsed(t) > 4.0:
            self.done = True
            return 0.0, 0.0
        bearing = wrap_angle(math.atan2(-p.y, -p.x) - p.heading)
        forward = 0.7 * max(0.0, math.cos(bearing))
        turn = clamp(1.2 * bearing, -0.6, 0.6)
        return forward - turn, forward + turn


class TurnToward(Action):
    """Rotate towards an opponent felt by the side IR sensors."""
    name = "turn_toward"
    leds = 3

    def step(self, p, t):
        b = p.opp_bearing
        if b is None:
            return 0.0, 0.0
        w = clamp(1.5 * b, -0.9, 0.9)
        if abs(w) < 0.3:
            w = math.copysign(0.3, w)
        return -w, w


class Track(Action):
    """Chase the opponent: P-controller on its bearing. Slows down while
    turning so it doesn't swing past the target."""
    name = "track"
    leds = 4

    def step(self, p, t):
        b = p.opp_bearing
        if b is None:
            return 0.4, 0.4                    # keep going where we last saw it
        turn = clamp(2.0 * b, -0.8, 0.8)
        forward = clamp(1.0 - 1.5 * abs(b), 0.2, 1.0)
        return forward - turn, forward + turn


class Orbit(Action):
    """Circle around the opponent at close range, keeping it on our `side`
    (+1 left / -1 right), for `duration` seconds. A fast robot gets behind
    a slow-turning one this way. Distance is held with the side IR sensors."""
    name = "orbit"
    leds = 5

    def __init__(self, side, duration=2.0):
        super().__init__()
        self.side, self.duration = side, duration

    def step(self, p, t):
        # stop when time is up, or when circling would take us near the edge
        if self.elapsed(t) > self.duration or p.dist_from_center > C.SAFE_RADIUS + 0.04:
            self.done = True
            return 0.0, 0.0
        b = p.opp_bearing
        if b is None:                       # lost it: keep curving towards it
            return 0.8 - 0.3 * self.side, 0.8 + 0.3 * self.side
        err = wrap_angle(b - self.side * math.pi / 2)
        turn = 1.5 * err
        if p.ir_strength > 0.55:            # too close: steer away
            turn -= 0.3 * self.side
        elif p.ir_strength < 0.15:          # too far: steer in
            turn += 0.3 * self.side
        turn = clamp(turn, -0.8, 0.8)
        return 0.8 - turn, 0.8 + turn


class Ram(Action):
    """Full-power push. Keeps the opponent centred using ps7 vs ps0."""
    name = "ram"
    leds = 8

    def step(self, p, t):
        left_ir, right_ir = p.prox[7], p.prox[0]
        diff = (left_ir - right_ir) / max(1.0, left_ir + right_ir)
        corr = clamp(0.8 * diff, -0.4, 0.4)    # + = opponent more on the left
        return 1.0 - max(0.0, corr), 1.0 - max(0.0, -corr)


# ------------------------------------------------------ composite manoeuvres
def escape_edge(edge):
    """Get away from the black border.
    Edge on one side: turn away from it in place, then drive forward (we may
    be moving along the edge, so reversing could carry us further out).
    Edge straight ahead: back off first, then turn round.
    Edge behind (rear sensor): drive forward."""
    if edge == "left":
        return Sequence("escape_edge", TurnBy(-1.4, max_speed=1.0),
                        Drive(0.8, 0.08), leds=2)
    if edge == "right":
        return Sequence("escape_edge", TurnBy(1.4, max_speed=1.0),
                        Drive(0.8, 0.08), leds=2)
    if edge == "back":
        return Sequence("escape_edge", Drive(0.8, 0.08), leds=2)
    return Sequence("escape_edge", Drive(-0.8, 0.06),
                    TurnBy(random.choice((-1, 1)) * 2.6, max_speed=1.0), leds=2)


def flank(side):
    """Get round the opponent instead of hitting it head-on: circle it with
    the opponent on our `side` (+1 left / -1 right)."""
    return Orbit(side)


def dodge(threat_bearing):
    """Opponent behind or beside us: dash forward, then turn to face it."""
    b = threat_bearing if threat_bearing is not None else math.pi
    return Sequence("dodge", Drive(1.0, 0.08), TurnBy(wrap_angle(b)), leds=6)


def retreat(side):
    """Get out of the way of an opponent that faces us: turn to `side` and
    dash forward (a sidestep - reversing would be blind)."""
    return Sequence("retreat", TurnBy(side * 1.3, max_speed=1.0),
                    Drive(1.0, 0.10), leds=6)


def unstick():
    """Break a stalemate: back off, sidestep and come in from a new angle."""
    side = random.choice((-1, 1))
    return Sequence("unstick", Drive(-1.0, 0.05), TurnBy(side * 0.9),
                    Drive(0.8, 0.08), TurnBy(-side * 1.2), leds=7)
