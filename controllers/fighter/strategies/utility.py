"""Decision algorithm 3: Utility-based AI (weighted scoring).

Every step each possible option gets a utility score in [0, 1] computed from
the sensors; the option with the highest score wins. Unlike the FSM and
subsumption there are no fixed rules "if X then Y" - options compete, and
the result changes smoothly with the situation (e.g. the closer to the ring
edge, the more attractive going back to the centre becomes).

Stability tricks:
  * hysteresis - the running option gets a small bonus, so the robot does
    not flicker between two options with almost equal scores;
  * commitment - a manoeuvre (escape, dodge, flank, unstick) is only
    interrupted by an option that scores clearly higher.
"""

import config as C
from actions import (ReturnToCenter, Ram, Search, Track, TurnToward,
                     dodge, escape_edge, flank, retreat, unstick)

from .base import Strategy

HYSTERESIS = 0.10
COMMIT_MARGIN = 0.30
MANOEUVRES = {"escape", "evade", "unstick", "flank", "retreat"}


class UtilityStrategy(Strategy):
    def reset(self):
        super().reset()
        self.chase_started = None
        self.scores = {}
        self.commit_score = 0.0
        self.last_flank = -99.0

    # ------------------------------------------------------------ scores
    def score(self, p, t):
        b = p.opp_bearing if p.opponent_known else 0.0
        ahead = p.opponent_known and abs(b) < 0.9
        st = self.style
        chasing = (t - self.chase_started) if self.chase_started else 0.0
        closeness = min(1.0, p.cam_size / C.CAM_CLOSE_FRACTION)
        # 0 well inside the ring, rising to 1 at the ring border
        edge_risk = max(0.0, (p.dist_from_center - 0.3) / (C.RING_RADIUS - 0.3))

        return {
            "escape": 1.0 if p.edge else 0.0,
            "evade": 0.9 if p.threat_behind else 0.0,
            # lifted onto the opponent's wedge, or pushing without winning
            "unstick": 0.97 if p.tilted else 0.9 if p.stalemate else 0.0,
            # opponent's front points at us, it's close, and we can't flank
            # right now: back off instead of meeting it head-on
            "retreat": 0.8 if (not st["charge"] and p.opp_facing
                               and p.cam_size > st["flank_size"]
                               and t - self.last_flank < 1.0) else 0.0,
            # charge = drive into it before touching; a scout only charges
            # when it sees the opponent's side or back (no yellow front)
            "ram": (0.75 if p.contact_front
                    else 0.7 * closeness if (st["charge"] or not p.opp_facing)
                    else 0.0) + st["ram_bias"],
            "track": 0.6 * (1 - 0.3 * abs(b)) if ahead else 0.0,
            "flank": 0.0 if (not p.opponent_visible or t - self.last_flank < 1.0)
                     else 0.85 if (st["flank_size"] and p.opp_facing
                                   and p.cam_size > st["flank_size"])
                     else 0.0 if p.contact_front
                     else 0.65 if chasing > st["flank_after"] else 0.0,
            "turn_to": 0.55 if (p.opponent_known and not ahead) else 0.0,
            # capped below "ram": odometry drifts while pushing (wheels
            # slip), so it must never abort a push - the ground sensors do
            "center": 0.6 * min(1.0, edge_risk),
            "search": 0.15,
        }

    def make(self, option, p):
        side = 1.0 if (p.cam_offset or 0) <= 0 else -1.0
        return {
            "escape": lambda: escape_edge(p.edge),
            "evade": lambda: dodge(p.ir_bearing),
            "unstick": unstick,
            "retreat": lambda: retreat(side),
            "ram": Ram,
            "track": Track,
            "flank": lambda: flank(side),
            "turn_to": TurnToward,
            "center": ReturnToCenter,
            "search": lambda: Search(1.0 if self.team == "red" else -1.0),
        }[option]()

    # -------------------------------------------------------------- step
    def step(self, p, t):
        self.scores = scores = self.score(p, t)
        current = self.label if self.label in scores else None
        if current in MANOEUVRES and not self.action.done:
            # a running manoeuvre keeps the score it was started with, even
            # if its trigger (e.g. the black edge) is no longer seen
            scores[current] = max(scores[current], self.commit_score)
        if current:
            scores[current] += HYSTERESIS
        best = max(scores, key=scores.get)

        must_switch = self.action is None or self.action.done
        if not must_switch and best != current:
            margin = COMMIT_MARGIN if current in MANOEUVRES else 0.0
            # the ring edge always interrupts, whatever is running
            must_switch = (best == "escape"
                           or scores[best] > scores[current] + margin)

        if must_switch:
            self.commit_score = scores[best]
            self.switch(best, self.make(best, p), p, t,
                        f"score {scores[best]:.2f}")
            if best == "flank":
                self.last_flank = t
            if best == "track" and self.chase_started is None:
                self.chase_started = t
        if self.label != "track":
            self.chase_started = None
        return self.action.step(p, t)

    def debug(self):
        top = sorted(self.scores.items(), key=lambda kv: -kv[1])[:3]
        return "scores=" + ",".join(f"{k}:{v:.2f}" for k, v in top)
