"""Decision algorithm 1: Finite State Machine (FSM).

The robot is always in exactly one state. Each state has its own action and
its own exit conditions (transitions). Transition diagram:

               edge seen (from ANY state)  ->  ESCAPE  -> SEARCH
           opponent behind (from most)     ->  EVADE   -> SEARCH

  SEARCH --opponent ahead--> TRACK --front contact / very close--> ATTACK
    |  \--opponent to the side--> TURN_TO --now ahead--> TRACK   |
    |                                                         stalemate
    \--far from centre--> CENTER --done--> SEARCH              v
                                                            UNSTICK -> SEARCH
  TRACK --chasing too long without contact--> FLANK -> SEARCH
  TRACK / TURN_TO --opponent lost (memory expired)--> SEARCH
  ATTACK --contact lost--> TRACK

"Opponent ahead / to the side" uses the fused estimate (camera, IR and a
short memory), so one noisy frame does not flip the state.
"""

import config as C
from actions import (ReturnToCenter, Ram, Search, Track, TurnToward,
                     dodge, escape_edge, flank, unstick)

from .base import Strategy

SEARCH, CENTER, TURN_TO, TRACK = "SEARCH", "CENTER", "TURN_TO", "TRACK"
ATTACK, FLANK, EVADE, ESCAPE, UNSTICK = "ATTACK", "FLANK", "EVADE", "ESCAPE", "UNSTICK"

# States that run a manoeuvre to completion before deciding again.
COMMITTED = {ESCAPE, EVADE, UNSTICK, FLANK}
AHEAD = 0.9          # rad, opponent within this bearing counts as "ahead"


class FSMStrategy(Strategy):
    def reset(self):
        super().reset()
        self.state = None
        self.state_t0 = 0.0
        self.last_flank = -99.0
        self.search_dir = 1.0 if self.team == "red" else -1.0

    def step(self, p, t):
        if self.state is None:
            self.enter(SEARCH, p, t, "round start")
        new_state, reason = self.transition(p, t)
        if new_state is not None and new_state != self.state:
            self.enter(new_state, p, t, reason)
        return self.action.step(p, t)

    # ------------------------------------------------------- transitions
    def transition(self, p, t):
        s, in_state = self.state, t - self.state_t0

        # Global transitions (highest priority).
        if p.edge and s != ESCAPE:
            return ESCAPE, f"edge {p.edge}"
        if s in COMMITTED:
            return (SEARCH, f"{s.lower()} done") if self.action.done else (None, "")
        if p.threat_behind:
            return EVADE, "opponent behind"

        if s == ATTACK:
            if p.tilted:
                return UNSTICK, "lifted / tilted"
            if p.stalemate:
                return UNSTICK, "stalemate"
            if not p.contact_front and in_state > 0.3:
                return TRACK, "contact lost"
            return None, ""

        if p.contact_front or ((self.style["charge"] or not p.opp_facing)
                               and p.cam_size > C.CAM_CLOSE_FRACTION):
            return ATTACK, "contact"

        if s in (TRACK, TURN_TO) and not p.opponent_known:
            return SEARCH, "lost opponent"
        if s == TRACK:
            size = self.style["flank_size"]
            if (size and p.opp_facing and p.cam_size > size
                    and t - self.last_flank > 1.0):
                return FLANK, "opponent facing us"
            if in_state > self.style["flank_after"] and p.opponent_visible:
                return FLANK, "not closing in"
            if abs(p.opp_bearing) > AHEAD + 0.3:
                return TURN_TO, "opponent moved aside"
            return None, ""

        if p.opponent_known:
            if abs(p.opp_bearing) < AHEAD:
                return TRACK, f"opponent ahead ({p.opp_source})"
            if s != TURN_TO:
                return TURN_TO, f"opponent to the side ({p.opp_source})"
            return None, ""
        if s == SEARCH and p.dist_from_center > C.SAFE_RADIUS:
            return CENTER, f"far from centre ({p.dist_from_center:.2f} m)"
        if s == CENTER and self.action.done:
            return SEARCH, "back in centre"
        return None, ""

    # ----------------------------------------------------------- states
    def enter(self, state, p, t, reason):
        if state == SEARCH and p.ir_bearing is not None:
            self.search_dir = 1.0 if p.ir_bearing > 0 else -1.0
        side = 1.0 if (p.cam_offset or 0) <= 0 else -1.0
        action = {
            SEARCH: lambda: Search(self.search_dir),
            CENTER: ReturnToCenter,
            TURN_TO: TurnToward,
            TRACK: Track,
            ATTACK: Ram,
            FLANK: lambda: flank(side),
            EVADE: lambda: dodge(p.ir_bearing),
            ESCAPE: lambda: escape_edge(p.edge),
            UNSTICK: unstick,
        }[state]()
        self.state, self.state_t0 = state, t
        if state == FLANK:
            self.last_flank = t
        self.switch(state, action, p, t, reason)

    def debug(self):
        return f"state={self.state}"
