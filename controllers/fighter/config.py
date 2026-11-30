"""All tunable numbers in one place. Calibrate these in the simulator
(add --debug to a robot's controllerArgs to print the fused sensor values).

Robot geometry (wheel radius, axle length, max wheel speed) is NOT here: it
is read from the robot itself (Fighter.proto customData + motor limits), so
the tank and the scout use their own values automatically.
"""

import math

# --- arena (must match worlds/arena.wbt) ---
RING_RADIUS = 0.70          # m, white fighting surface
SAFE_RADIUS = 0.45          # m, beyond this the robot prefers to go back
START_POSES = {             # (x, y, heading) - same as the referee's
    "red": (0.0, -0.35, math.pi / 2),
    "blue": (0.0, 0.35, -math.pi / 2),
}

# --- motors ---
MAX_SPEED_CHANGE = 0.25     # max change of wheel command per step (0 -> 1
                            # takes 4 steps = 0.06 s)

# --- calibration ---
CALIBRATION_STEPS = 10      # samples averaged at start-up (robot on white)

# --- proximity sensors (ps0..ps7, 1000 = touching, 0 = nothing in 30 cm) ---
IR_SMOOTHING = 0.5          # exponential filter weight of the new sample
IR_DETECT_MARGIN = 60       # above baseline = something there (~18 cm)
IR_RELEASE_MARGIN = 30      # hysteresis: stays detected until below this
IR_CONTACT = 780            # touching the opponent (~3 cm)

# --- ground sensors (gs0..gs2) ---
GROUND_EDGE_RATIO = 0.6     # below 60 % of the calibrated white = black edge

# --- camera ---
CAM_MIN_PIXELS = 6          # blob smaller than this is noise
CAM_CLOSE_FRACTION = 0.25   # blob covering 25 % of the image = very close

# --- opponent memory: how long a last known position stays useful ---
OPPONENT_MEMORY = 0.8       # s

# --- wheel encoders: stall detection ---
STUCK_SPEED = 0.01          # m/s, slower than this while driving = stalled
STUCK_COMMAND = 0.5         # only count as stuck if we ask for >50 % speed
STUCK_TIME = 1.0            # s stalled before trying something else

# --- accelerometer: impact detection ---
IMPACT_ACCEL = 5.0          # m/s^2 unexplained by our own motion = a hit
TILT_ACCEL_Z = 9.45         # m/s^2, below this the robot is tilted > ~16 deg
TILT_TIME = 0.15            # s it must last (sitting on the opponent's wedge,
                            # not just rocking while accelerating)

# --- fighting style per body type ---
# The tank wins head-on pushes (its wedge lifts the opponent), so it keeps
# pushing. The scout loses head-on, so it never charges the tank's front:
# when it gets close it flanks round and hits the side instead.
STYLES = {
    "tank": {
        "stalemate_time": 4.0,   # s of head-on pushing before changing tactic
        "flank_after": 5.0,      # s chasing without contact before flanking
        "flank_size": None,      # flank when the opponent looks this big
        "ram_bias": 0.15,        # utility AI: extra score for ramming
        "charge": True,          # accelerate into the opponent when close
        "turn_limit": 0.18,      # heavy: max turning (wheel speed difference)
    },
    "scout": {
        "stalemate_time": 0.8,
        "flank_after": 1.2,
        "flank_size": 0.12,      # ~15-20 cm away: circle instead of charging
        "ram_bias": 0.0,
        "charge": False,
        "turn_limit": 1.0,
    },
}
