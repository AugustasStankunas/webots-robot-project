"""Base class for decision-making algorithms (strategies).

A strategy decides WHICH action (see actions.py) to run, based on the
Perception snapshot. Subclasses implement decide(); the base class keeps
the currently running action and logs every switch.
"""

from config import STYLES


class Strategy:
    def __init__(self, io, team, opponent):
        self.io = io               # RobotIO (only needed for manual control)
        self.team = team           # "red" or "blue"
        self.opponent = opponent   # colour of the enemy marker
        self.style = STYLES[io.body]  # tank / scout fighting parameters
        self.action = None
        self.label = "-"           # what the strategy is doing (for logs)
        self.reset()

    def reset(self):
        """Called at the start of every round."""
        self.action = None
        self.label = "-"

    def step(self, p, t):
        """Called every step while fighting. Returns (left, right)."""
        raise NotImplementedError

    def switch(self, label, action, p, t, reason=""):
        """Start a new action and log why."""
        print(f"[{self.team}] {t:6.2f}s {self.label} -> {label}"
              + (f"  ({reason})" if reason else ""))
        self.label = label
        self.action = action.start(p, t)

    @property
    def leds(self):
        return self.action.leds if self.action else 0

    def debug(self):
        """Extra text for --debug output."""
        return ""
