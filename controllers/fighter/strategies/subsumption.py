"""Decision algorithm 2: Subsumption architecture (behaviour-based, Brooks).

There are no states. Behaviours are stacked in layers by priority; every
step the highest layer whose trigger condition holds takes control of the
wheels and "subsumes" (suppresses) all layers below it.

  priority  behaviour        trigger                       action
  --------  ---------------  ----------------------------  ---------------
  0 (top)   AvoidEdge        ground sensors see black      escape_edge *
  1         FaceRearThreat   IR/impact from behind         dodge *
  2         BreakStalemate   stalled pushing / lifted      unstick *
  3         Push             front contact                 Ram
  4         Pursue           opponent ahead (cam/IR/memory) Track
  5         Orient           opponent to the side           TurnToward
  6         StayCentral      odometry: far from centre     ReturnToCenter *
  7         Wander           always                        Search

  * latching: once started the manoeuvre runs to completion unless a
    HIGHER layer fires.
"""

import config as C
from actions import (ReturnToCenter, Ram, Search, Track, TurnToward,
                     dodge, escape_edge, unstick)

from .base import Strategy


class Behavior:
    def __init__(self, name, trigger, make_action, latching=False):
        self.name = name
        self.trigger = trigger            # f(p) -> bool
        self.make_action = make_action    # f(p) -> Action
        self.latching = latching


class SubsumptionStrategy(Strategy):
    def __init__(self, io, team, opponent):
        self.layers = [
            Behavior("AvoidEdge", lambda p: p.edge is not None,
                     lambda p: escape_edge(p.edge), latching=True),
            Behavior("FaceRearThreat", lambda p: p.threat_behind,
                     lambda p: dodge(p.ir_bearing), latching=True),
            Behavior("BreakStalemate", lambda p: p.stalemate or p.tilted,
                     lambda p: unstick(), latching=True),
            Behavior("Push", lambda p: p.contact_front,
                     lambda p: Ram()),
            Behavior("Pursue",
                     lambda p: p.opponent_known and abs(p.opp_bearing) < 0.9,
                     lambda p: Track()),
            Behavior("Orient", lambda p: p.opponent_known,
                     lambda p: TurnToward()),
            Behavior("StayCentral",
                     lambda p: p.dist_from_center > C.SAFE_RADIUS,
                     lambda p: ReturnToCenter(), latching=True),
            Behavior("Wander", lambda p: True,
                     lambda p: Search(1.0 if team == "red" else -1.0)),
        ]
        super().__init__(io, team, opponent)

    def reset(self):
        super().reset()
        self.active = None                # index of the layer in control

    def step(self, p, t):
        winner = self.arbitrate(p)
        if winner != self.active or self.action.done:
            layer = self.layers[winner]
            self.active = winner
            self.switch(layer.name, layer.make_action(p), p, t,
                        f"layer {winner}")
        return self.action.step(p, t)

    def arbitrate(self, p):
        for i, layer in enumerate(self.layers):
            # a latched manoeuvre keeps control against lower layers
            if (i == self.active and layer.latching
                    and self.action is not None and not self.action.done):
                return i
            if layer.trigger(p):
                return i
        return len(self.layers) - 1

    def debug(self):
        return f"layer={self.label}"
