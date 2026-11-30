"""Referee supervisor: runs the match.

Rules (edit the constants below):
  * A round is lost when a robot leaves the ring (centre beyond the outer
    edge RING_RADIUS, or it falls below the ring surface).
  * If both leave at the same step, or ROUND_TIME runs out, the round is a
    draw (change judge_timeout() to decide on points instead).
  * The first robot to win ROUNDS_TO_WIN rounds wins the match.

Messages sent to the fighters (JSON over the Emitter, channel 1):
  {"type": "start", "round": n}
  {"type": "stop",  "round": n, "winner": "red"|"blue"|"draw"}
  {"type": "reset", "poses": {"red": [x, y, heading], "blue": [...]}}
    (the robots use the poses to initialise their odometry)
"""

import csv
import json
import math
import os
import random
import sys
from datetime import datetime

from controller import Supervisor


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

RING_RADIUS = 0.75        # m, outer edge of the ring. The black border
                          # (0.70-0.75) is a warning strip, still in play.
FALL_HEIGHT = -0.02       # m, below this the robot has fallen off
ROUND_TIME = 60.0         # s
COUNTDOWN = 3.0           # s before each round
PAUSE_AFTER_ROUND = 2.0   # s
ROUNDS_TO_WIN = 2         # best of 3
MAX_ROUNDS = 5            # stop even if draws keep happening
START_JITTER_POS = 0.04   # m, random offset of the start positions
START_JITTER_YAW = 0.5    # rad, random offset of the start headings
                          # (set both to 0 for identical, repeatable rounds)

FIGHTERS = {
    # DEF name in the world -> start pose (translation, rotation)
    "red": ("RED", [0, -0.35, 0], [0, 0, 1, math.pi / 2]),
    "blue": ("BLUE", [0, 0.35, 0], [0, 0, 1, -math.pi / 2]),
}

RESULTS_FILE = os.path.join(os.path.dirname(__file__), "..", "..",
                            "results", "matches.csv")


class Referee:
    def __init__(self):
        self.sv = Supervisor()
        self.timestep = int(self.sv.getBasicTimeStep())
        self.emitter = self.sv.getDevice("emitter")

        self.nodes = {}
        for team, (def_name, _, _) in FIGHTERS.items():
            node = self.sv.getFromDef(def_name)
            if node is None:
                raise RuntimeError(f"No robot with DEF {def_name} in the world")
            self.nodes[team] = node

        self.score = {"red": 0, "blue": 0, "draw": 0}
        self.round = 0
        self.history = []

    # ---------------------------------------------------------- helpers
    def send(self, **msg):
        self.emitter.send(json.dumps(msg))

    def position(self, team):
        return self.nodes[team].getField("translation").getSFVec3f()

    def is_out(self, team):
        x, y, z = self.position(team)
        return math.hypot(x, y) > RING_RADIUS or z < FALL_HEIGHT

    def reset_robots(self):
        """Put both robots at their start, slightly randomised so that every
        round plays out differently, and tell them where they are."""
        poses = {}
        for team, (_, translation, rotation) in FIGHTERS.items():
            x = translation[0] + random.uniform(-START_JITTER_POS, START_JITTER_POS)
            y = translation[1] + random.uniform(-START_JITTER_POS, START_JITTER_POS)
            yaw = rotation[3] + random.uniform(-START_JITTER_YAW, START_JITTER_YAW)
            node = self.nodes[team]
            node.getField("translation").setSFVec3f([x, y, translation[2]])
            node.getField("rotation").setSFRotation([0, 0, 1, yaw])
            node.resetPhysics()
            poses[team] = [x, y, yaw]
        self.send(type="reset", poses=poses)

    def yaw(self, team):
        r = self.nodes[team].getOrientation()
        return math.atan2(r[3], r[0])

    def label(self, text, color=0xFFFFFF):
        self.sv.setLabel(0, text, 0.02, 0.02, 0.12, color, 0.0, "Arial")

    def score_text(self):
        return f"RED {self.score['red']} : {self.score['blue']} BLUE"

    def wait(self, seconds):
        end = self.sv.getTime() + seconds
        while self.sv.getTime() < end:
            if self.sv.step(self.timestep) == -1:
                raise SystemExit

    def log_poses(self, elapsed):
        """Ground truth for debugging: position and tilt of both robots."""
        parts = []
        for team in FIGHTERS:
            x, y, z = self.position(team)
            up = self.nodes[team].getOrientation()[8]      # z of the up axis
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, up))))
            parts.append(f"{team}=({x:+.2f},{y:+.2f},z{z:+.3f},tilt{tilt:3.0f})")
        # where each robot sees the other: 0 = straight ahead, 180 = behind
        (rx, ry, _), (bx, by, _) = self.position("red"), self.position("blue")
        dist = math.hypot(bx - rx, by - ry)
        b_from_r = math.degrees((math.atan2(by - ry, bx - rx) - self.yaw("red") + math.pi)
                                % (2 * math.pi) - math.pi)
        r_from_b = math.degrees((math.atan2(ry - by, rx - bx) - self.yaw("blue") + math.pi)
                                % (2 * math.pi) - math.pi)
        parts.append(f"d={dist:.2f} blue@red={b_from_r:+4.0f} red@blue={r_from_b:+4.0f}")
        print(f"[referee] {self.sv.getTime():6.2f}s " + " ".join(parts))

    # ------------------------------------------------------------ rounds
    def judge_timeout(self):
        """Who wins when the time runs out? Default: draw.

        Idea: give the round to the robot closer to the centre.
        """
        return "draw"

    def play_round(self):
        self.round += 1
        self.reset_robots()

        for t in range(int(COUNTDOWN), 0, -1):
            self.label(f"Round {self.round}  -  {t}   ({self.score_text()})")
            self.wait(1.0)

        self.label(f"Round {self.round}  -  FIGHT!   ({self.score_text()})",
                   0xFFFF00)
        self.send(type="start", round=self.round)
        start = self.sv.getTime()

        winner = None
        while winner is None:
            if self.sv.step(self.timestep) == -1:
                raise SystemExit
            elapsed = self.sv.getTime() - start
            red_out, blue_out = self.is_out("red"), self.is_out("blue")

            if red_out and blue_out:
                winner = "draw"
            elif red_out:
                winner = "blue"
            elif blue_out:
                winner = "red"
            elif elapsed >= ROUND_TIME:
                winner = self.judge_timeout()
            if os.environ.get("MATCH_DEBUG") and int(elapsed * 1000) % 250 < self.timestep:
                self.log_poses(elapsed)
            if winner is None and int(elapsed * 1000) % 1000 < self.timestep:
                self.label(f"Round {self.round}  {ROUND_TIME - elapsed:4.0f}s"
                           f"   ({self.score_text()})", 0xFFFF00)

        duration = self.sv.getTime() - start
        self.send(type="stop", round=self.round, winner=winner)
        self.score[winner] += 1
        self.history.append((self.round, winner, round(duration, 2)))
        pos = {team: [round(v, 2) for v in self.position(team)] for team in FIGHTERS}
        print(f"[referee] round {self.round}: {winner} ({duration:.1f}s) "
              f"positions {pos}")

        color = {"red": 0xFF4040, "blue": 0x4080FF}.get(winner, 0xFFFFFF)
        self.label(f"Round {self.round}: {winner.upper()}   "
                   f"({self.score_text()})", color)
        self.wait(PAUSE_AFTER_ROUND)

    def run(self):
        self.sv.step(self.timestep)   # let the fighters initialise
        while (max(self.score["red"], self.score["blue"]) < ROUNDS_TO_WIN
               and self.round < MAX_ROUNDS):
            self.play_round()

        if self.score["red"] == self.score["blue"]:
            champion, color = "draw", 0xFFFFFF
            self.label(f"MATCH DRAWN  ({self.score_text()})", color)
        else:
            champion = "red" if self.score["red"] > self.score["blue"] else "blue"
            color = 0xFF4040 if champion == "red" else 0x4080FF
            self.label(f"{champion.upper()} WINS THE MATCH!  "
                       f"({self.score_text()})", color)
        print(f"[referee] match over: {champion} wins, {self.score}")
        self.save_results(champion)
        if os.environ.get("MATCH_QUIT"):          # automated test runs
            self.sv.simulationQuit(0)
        else:
            self.sv.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)

    def save_results(self, champion):
        path = os.path.abspath(RESULTS_FILE)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        new_file = not os.path.exists(path)
        with open(path, "a", newline="") as f:
            w = csv.writer(f)
            if new_file:
                w.writerow(["timestamp", "round", "winner", "duration_s",
                            "match_winner"])
            stamp = datetime.now().isoformat(timespec="seconds")
            for rnd, winner, duration in self.history:
                w.writerow([stamp, rnd, winner, duration, champion])
        print(f"[referee] results appended to {path}")


if __name__ == "__main__":
    Referee().run()
