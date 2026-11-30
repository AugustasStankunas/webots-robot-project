"""Skeleton for your own decision algorithm - copy and fill in step().

Register it in strategies/__init__.py and select it in worlds/arena.wbt:
    controllerArgs [ "--team" "red" "--strategy" "my_strategy" ]

`p` is a Perception (see perception.py), e.g.:
    p.edge                 None | 'left' | 'right' | 'front'
    p.opponent_visible     camera sees the opponent
    p.opp_bearing          direction to the opponent, rad (+ = left)
    p.contact_front        touching the opponent head-on
    p.ir_sector            where the IR sensors feel something
    p.threat_behind        opponent behind us
    p.stalemate            pushing without progress
    p.dist_from_center     odometry estimate, m

Actions to choose from are in actions.py (Search, Track, Ram, TurnToward,
ReturnToCenter, escape_edge(), dodge(), flank(), unstick(), ...).
"""

from actions import Ram, Search, Track, escape_edge

from .base import Strategy


class MyStrategy(Strategy):
    def step(self, p, t):
        # TODO: replace with your own decision logic
        if p.edge:
            wanted = "escape"
        elif p.contact_front:
            wanted = "ram"
        elif p.opponent_visible:
            wanted = "track"
        else:
            wanted = "search"

        busy = self.label == "escape" and not self.action.done
        if wanted != self.label and not busy:
            action = {"escape": lambda: escape_edge(p.edge), "ram": Ram,
                      "track": Track, "search": Search}[wanted]()
            self.switch(wanted, action, p, t)
        return self.action.step(p, t)
