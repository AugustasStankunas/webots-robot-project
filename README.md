# Webots Robot Fight

University project: a simulated sumo-style fight between two robots in
[Webots](https://cyberbotics.com/). A heavy **tank** and a nimble **scout**
try to push each other off a circular ring; a supervisor referee runs the
match. Each robot can use a different **decision-making algorithm**, so they
can be compared.

## The robots

Both are built from one parametric model, `protos/Fighter.proto`; only the
fields in `worlds/arena.wbt` differ.

| | Tank (red) | Scout (blue) |
| --- | --- | --- |
| Mass | 0.5 kg | 0.3 kg |
| Size (L × W × H) | 12 × 9 × 5 cm + wedge | 9 × 7 × 3.5 cm |
| Wheel radius / max wheel speed | 3 cm / 5 rad/s (≈0.15 m/s) | 2 cm / 25 rad/s (≈0.5 m/s) |
| Motor torque | 0.2 N·m | 0.07 N·m |
| Tyres | normal (μ 0.8) | grippy (μ 2.0) |
| Turning | slow (turn limit 0.18) | full |
| Special | yellow front wedge lifts the opponent so its wheels lose grip | fast; can circle the tank |
| Fighting style | keeps pushing head-on | never charges the tank's front: circles it (`Orbit`) or sidesteps when the camera sees the yellow wedge, then charges and keeps pushing the side/back |

The fighting style parameters are in `controllers/fighter/config.py`
(`STYLES`); the controller reads the body type from the robot itself.

## Requirements

- Webots **R2025a** (other versions: change the version in the `EXTERNPROTO`
  URLs in `worlds/arena.wbt`)
- Python 3.9+ (Webots: *Tools → Preferences → Python command*)

## Running

1. Open `worlds/arena.wbt` in Webots and press play.
2. The referee counts down, then **red tank (FSM)** fights **blue scout
   (utility AI)**.
3. Every decision is printed in the console, e.g.
   `[red]   3.44s TRACK -> ATTACK  (contact)`.
4. Match results are appended to `results/matches.csv`.

Add `"--debug"` to a robot's `controllerArgs` to print all fused sensor
values 4×/s; use it to calibrate the thresholds in `config.py`.

## How the requirements are met

| Requirement | Where |
| --- | --- |
| Several action-execution and decision-making algorithms; different actions under different conditions | 3 decision algorithms (`strategies/fsm.py`, `subsumption.py`, `utility.py`) choosing among 9 actions/manoeuvres (`actions.py`) |
| Several robot sensors | 7 sensor types fused in `perception.py` (table below) |

### Architecture: sense → decide → act

```
 sensors ──► Perceiver ──► Perception ──► Strategy ──► Action ──► wheels, LEDs
            (perception.py)  snapshot    (decides WHAT) (does HOW)
```

### Sensors

| Sensor | Device | Used for |
| --- | --- | --- |
| Proximity ×8 | `ps0..ps7` | opponent direction (weighted bearing), distance, contact, attack from behind |
| Ground ×4 | `gs0..gs2` front, `gs3` rear | black ring border → which side the edge is on; rear one stops any reversing |
| Camera | `camera` | finds the opponent's body colour → bearing and closeness; yellow wedge next to it → "opponent is facing me" |
| Wheel encoders ×2 | `left/right wheel sensor` | odometry (position on the ring), stall detection |
| Accelerometer | `accelerometer` | impacts (minus our own acceleration), sustained tilt = lifted onto the opponent's wedge |
| Gyro | `gyro` | heading even when the wheels slip; own turning for impact detection |
| Radio receiver | `receiver` | start/stop messages from the referee |

Sensors are calibrated automatically at start-up (the robot stands on white
with nothing nearby), so thresholds are relative to that baseline. To avoid
jitter, proximity values are smoothed and use hysteresis, and the opponent's
last known direction is remembered for 0.8 s (stored as a world angle, so it
stays right while the robot turns). Decisions use this fused estimate
(`p.opp_bearing`, `p.opponent_known`) rather than single raw readings.

### Actions (`actions.py`)

Continuous: `Search` (spin + hop), `Track` (P-controller on the opponent's
bearing), `Ram` (full push, centred with ps0/ps7), `TurnToward`,
`ReturnToCenter` (odometry).
Manoeuvres run to completion: `escape_edge`, `dodge`, `flank` (= `Orbit`,
circling the opponent using the side sensors), `retreat` (sidestep),
`unstick`, built from `Drive` (by distance), `Arc` and `TurnBy` (closed-loop
turn on heading) in a `Sequence`.
The LED ring shows which action is running (1 LED = search … 8 = ram).

### Decision algorithms (`strategies/`)

**1. Finite state machine (`fsm`)**: one state at a time, explicit
transitions:

```
 edge seen (any state) ───────────────► ESCAPE ──done──► SEARCH
 opponent behind ─────────────────────► EVADE  ──done──► SEARCH
 SEARCH ──camera──► TRACK ──contact──► ATTACK ──stalemate──► UNSTICK
   │  └──side IR──► TURN_TO             │  └──contact lost──► TRACK
   └──far from centre──► CENTER         TRACK ──no progress 2.5 s──► FLANK
```

**2. Subsumption architecture (`subsumption`)**: no states; behaviour
layers by priority, the highest triggered layer takes control:
AvoidEdge > FaceRearThreat > BreakStalemate > Push > Pursue > Orient >
StayCentral > Wander.

**3. Utility AI (`utility`)**: every step each option gets a score in
[0, 1] from the sensors (e.g. `center` grows with distance from the centre,
`ram` with camera closeness); the highest score wins, with hysteresis and
commitment so the robot doesn't flicker between options.

Plus `manual` (keyboard: red W A S D, blue arrows) and `my_strategy`
(a skeleton for your own).

Choose per robot in `worlds/arena.wbt`:

```
controllerArgs [ "--team" "red" "--strategy" "fsm" ]
```

## Project layout

```
worlds/arena.wbt               ring, tank (DEF RED), scout (DEF BLUE), referee
protos/Fighter.proto           parametric robot: body, wheels, wedge, sensors
controllers/
  referee/referee.py           supervisor: rounds, scoring, out-of-ring check
  fighter/
    fighter.py                 main loop: sense -> decide -> act
    config.py                  ALL thresholds and constants
    robot_io.py                device access (motors, sensors, LEDs, radio)
    perception.py              sensor fusion -> Perception snapshot
    actions.py                 action / manoeuvre library
    strategies/                decision algorithms (fsm, subsumption, utility,
                               manual, my_strategy)
results/                       match logs (created at runtime, git-ignored)
```

## Match rules (`controllers/referee/referee.py`)

- Leaving the ring (centre beyond the outer edge, 0.75 m, or falling) loses
  the round. The black border (0.70–0.75 m) is a warning strip, still in play.
- Start positions and headings are randomly jittered each round
  (`START_JITTER_POS`, `START_JITTER_YAW`; set to 0 for repeatable rounds).
- Both out at once, or `ROUND_TIME` (60 s) elapsed → draw
  (`judge_timeout()` can award points instead).
- First to `ROUNDS_TO_WIN` (2) wins; at most `MAX_ROUNDS` (5) are played.

## Testing without the Webots window

Set these environment variables before starting Webots:

| Variable | Effect |
| --- | --- |
| `MATCH_LOG=<file>` | every controller also writes its console output to this file |
| `MATCH_DEBUG=1` | robots print fused sensor values, referee prints true positions and tilt, 4×/s |
| `MATCH_QUIT=1` | Webots closes when the match ends |

```powershell
$env:MATCH_LOG = "$PWD\match.log"; $env:MATCH_DEBUG = "1"; $env:MATCH_QUIT = "1"
& "C:\Program Files\Webots\msys64\mingw64in\webots.exe" --mode=fast --no-rendering --minimize --batch worldsrena.wbt
```

## Balance (current state)

The ring is 1.4 m across (0.7 m white + 5 cm black border) so the fast scout
has room to circle, and the referee jitters the start poses every round, so
no two rounds are the same. In 11 automated test matches (28 rounds) the
**scout won 19 rounds, the tank 9**; nearly every round ended with one robot
actually pushing the other out. The tank wins when it catches the scout
head-on with its wedge; the scout wins when it gets round to the tank's side.

Knobs to shift the balance, from strongest effect:

- scout tyre grip (`grippy` ContactProperties in the world) and `maxTorque`
- tank `turn_limit` in `config.py` `STYLES` (lower = easier to outflank)
- tank `wedgeMaterial "slippery"` (stronger wedge) / `wedge FALSE`
- body masses and `maxVelocity` in `worlds/arena.wbt`

## Ideas for extending

- Compare algorithms: run many matches (fsm vs utility, …) and analyse
  `results/matches.csv`.
- Tune the bodies in `worlds/arena.wbt` (mass, torque, grip, wedge) and see
  how the balance between tank and scout changes.
- Add opponent-motion prediction (track the camera bearing over time).
