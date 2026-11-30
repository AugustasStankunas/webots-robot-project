"""Keyboard control for testing (click the 3D view first).

    red : W / A / S / D
    blue: arrow keys
"""

from controller import Keyboard

from .base import Strategy

KEYMAP = {
    "red": {"up": ord("W"), "down": ord("S"), "left": ord("A"), "right": ord("D")},
    "blue": {"up": Keyboard.UP, "down": Keyboard.DOWN,
             "left": Keyboard.LEFT, "right": Keyboard.RIGHT},
}


class ManualStrategy(Strategy):
    def step(self, p, t):
        keys = self.io.pressed_keys()
        k = KEYMAP[self.team]
        forward = (k["up"] in keys) - (k["down"] in keys)
        turn = (k["right"] in keys) - (k["left"] in keys)
        self.label = "manual"
        return forward + 0.5 * turn, forward - 0.5 * turn
