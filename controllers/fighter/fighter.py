"""Fighter controller: entry point for both robots.

controllerArgs (set in worlds/arena.wbt):
    --team <red|blue>        which side this robot is on
    --strategy <name>        decision algorithm: fsm | subsumption | utility
                             | manual | my_strategy
    --no-referee             start fighting without waiting for the referee
    --debug                  print perception + decision 4 times a second

Control loop (sense -> decide -> act), every simulation step:
    1. SENSE   Perceiver fuses all sensors into a Perception snapshot
    2. DECIDE  the strategy picks an action based on the Perception
    3. ACT     the action computes wheel speeds; LEDs show the action
"""

import argparse
import json
import os
import sys

from controller import Robot

import config as C
from perception import Perceiver
from robot_io import RobotIO
from strategies import STRATEGIES


class _Tee:
    """Copy everything printed to a shared log file as well (for testing
    without the Webots console: set the MATCH_LOG environment variable)."""

    def __init__(self, stream, path):
        self.stream, self.file = stream, open(path, "a", buffering=1)

    def write(self, text):
        self.stream.write(text)
        self.file.write(text)

    def flush(self):
        self.stream.flush()
        self.file.flush()


if os.environ.get("MATCH_LOG"):
    sys.stdout = _Tee(sys.stdout, os.environ["MATCH_LOG"])


def parse_args():
    parser = argparse.ArgumentParser(description="Webots robot fighter")
    parser.add_argument("--team", choices=["red", "blue"], required=True)
    parser.add_argument("--strategy", default="fsm",
                        choices=sorted(STRATEGIES.keys()))
    parser.add_argument("--no-referee", action="store_true")
    parser.add_argument("--debug", action="store_true")
    return parser.parse_args(sys.argv[1:])


class Fighter:
    def __init__(self, args):
        self.args = args
        self.debug = args.debug or bool(os.environ.get("MATCH_DEBUG"))
        self.team = args.team
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep())
        self.io = RobotIO(self.robot, self.timestep)

        opponent = "blue" if self.team == "red" else "red"
        self.perceiver = Perceiver(self.io, opponent, C.STYLES[self.io.body])
        self.perceiver.reset_pose(*C.START_POSES[self.team])
        self.strategy = STRATEGIES[args.strategy](self.io, self.team, opponent)

        self.fighting = args.no_referee
        self.start_pose = None          # sent by the referee with "reset"
        self.command = (0.0, 0.0)
        print(f"[{self.team}] ready: body = {self.io.body}, "
              f"strategy = {args.strategy}, max wheel speed = {self.io.max_speed}")

    def run(self):
        while self.robot.step(self.timestep) != -1:
            t = self.robot.getTime()
            for msg in self.io.read_messages():
                self.handle_message(msg)

            p = self.perceiver.sense(t, self.command)          # 1. SENSE

            if self.fighting and p.calibrated:
                left, right = self.strategy.step(p, t)          # 2. DECIDE
                self.command = self.io.set_speeds(left, right)  # 3. ACT
                self.io.set_led_count(self.strategy.leds)
                if self.debug and int(t * 1000) % 250 < self.timestep:
                    print(f"[{self.team}] {t:6.2f}s {self.strategy.debug()} "
                          f"cmd=({self.command[0]:+.2f},{self.command[1]:+.2f}) "
                          f"| {p.summary()}")
            else:
                self.command = self.io.stop()
                self.io.set_led_count(0)

    def new_round(self, pose=None):
        self.perceiver.reset_pose(*(pose or C.START_POSES[self.team]))
        self.strategy.reset()

    def handle_message(self, raw):
        try:
            msg = json.loads(raw)
        except json.JSONDecodeError:
            print(f"[{self.team}] ignoring bad message: {raw!r}")
            return
        kind = msg.get("type")
        if kind == "start":
            print(f"[{self.team}] round {msg.get('round')} START")
            self.new_round(self.start_pose)
            self.fighting = True
        elif kind == "stop":
            print(f"[{self.team}] round over, winner = {msg.get('winner')}")
            self.fighting = False
        elif kind == "reset":
            self.start_pose = msg.get("poses", {}).get(self.team)
            self.new_round(self.start_pose)
            self.fighting = False


if __name__ == "__main__":
    Fighter(parse_args()).run()
