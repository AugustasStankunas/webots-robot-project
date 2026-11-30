"""Low-level device access for the fighter robots (protos/Fighter.proto).

Only this file (and config.py) know device names, so the robot model can be
swapped for a custom one later without touching the strategies.

Sensors used
  ps0..ps7        IR proximity      - opponent direction and distance
  gs0..gs3        IR ground         - black ring border (3 front, 1 rear)
  camera          RGB camera        - opponent's coloured marker
  wheel sensors   position encoders - odometry and stall detection
  accelerometer   3-axis            - impacts and tilt
  gyro            3-axis (optional) - heading when the wheels slip
  receiver        radio             - referee messages
Actuators
  wheel motors, led0..led7 (show the current action)

Proximity sensor layout (top view, robot facing up):
            ps7  ps0          front
        ps6          ps1
        ps5          ps2
            ps4  ps3          back
"""

from config import CAM_MIN_PIXELS, MAX_SPEED_CHANGE, STYLES


class RobotIO:
    def __init__(self, robot, timestep):
        self.robot = robot
        self.timestep = timestep

        self.left_motor = robot.getDevice("left wheel motor")
        self.right_motor = robot.getDevice("right wheel motor")
        for m in (self.left_motor, self.right_motor):
            m.setPosition(float("inf"))
            m.setVelocity(0.0)
        self.max_speed = self.left_motor.getMaxVelocity()      # rad/s
        self._last = (0.0, 0.0)

        # Body geometry from the PROTO's customData,
        # e.g. "body=tank wheelRadius=0.03 axle=0.104"
        data = dict(kv.split("=", 1) for kv in robot.getCustomData().split() if "=" in kv)
        self.body = data.get("body", "scout")
        self.wheel_radius = float(data.get("wheelRadius", 0.0205))
        self.axle_length = float(data.get("axle", 0.052))
        self.turn_limit = STYLES[self.body]["turn_limit"]

        self.ps = [self._enable(f"ps{i}") for i in range(8)]
        self.gs = [d for d in (self._enable(f"gs{i}") for i in range(4)) if d]
        self.camera = self._enable("camera")
        self.left_enc = self._enable("left wheel sensor")
        self.right_enc = self._enable("right wheel sensor")
        self.accelerometer = self._enable("accelerometer")
        self.gyro = self._enable("gyro")
        self.receiver = self._enable("receiver")
        self.leds = [self._device(f"led{i}") for i in range(8)]
        self.leds = [l for l in self.leds if l]

        self.keyboard = robot.getKeyboard()
        self.keyboard.enable(timestep)

    # ------------------------------------------------------------ devices
    def _device(self, name):
        """Return the device or None if this robot doesn't have it."""
        for i in range(self.robot.getNumberOfDevices()):
            dev = self.robot.getDeviceByIndex(i)
            if dev.getName() == name:
                return dev
        return None

    def _enable(self, name):
        dev = self._device(name)
        if dev is not None:
            dev.enable(self.timestep)
        return dev

    # ---------------------------------------------------------- actuators
    def set_speeds(self, left, right):
        """Wheel speeds as fractions of MAX_SPEED, clipped to [-1, 1]."""
        left = max(-1.0, min(1.0, left))
        right = max(-1.0, min(1.0, right))
        # turn-rate limit of this body (the heavy tank turns slowly)
        fwd, turn = (left + right) / 2, (right - left) / 2
        turn = max(-self.turn_limit, min(self.turn_limit, turn))
        left, right = fwd - turn, fwd + turn
        # slew-rate limit: real motors can't jump from 0 to full speed, and
        # instant jumps make the robot pitch (false sensor readings)
        step = MAX_SPEED_CHANGE
        left = max(self._last[0] - step, min(self._last[0] + step, left))
        right = max(self._last[1] - step, min(self._last[1] + step, right))
        self._last = (left, right)
        self.left_motor.setVelocity(left * self.max_speed)
        self.right_motor.setVelocity(right * self.max_speed)
        return left, right

    def stop(self):
        return self.set_speeds(0.0, 0.0)

    def set_led_count(self, n):
        """Light the first n LEDs of the ring (0..8)."""
        for i, led in enumerate(self.leds):
            led.set(1 if i < n else 0)

    # ------------------------------------------------------- raw readings
    def proximity(self):
        return [s.getValue() for s in self.ps]

    def ground(self):
        return [s.getValue() for s in self.gs]

    def encoders(self):
        if self.left_enc is None or self.right_enc is None:
            return None
        return self.left_enc.getValue(), self.right_enc.getValue()

    def acceleration(self):
        return self.accelerometer.getValues() if self.accelerometer else None

    def angular_velocity(self):
        return self.gyro.getValues() if self.gyro else None

    def find_color(self, color):
        """Find the opponent's 'red' or 'blue' body in the camera image, and
        any yellow front marker (wedge) next to it.

        Colours are tested by channel RATIOS, so they work in light and
        shadow and ignore the bluish sky and the brown floor. Only rows from
        just above the horizon down are scanned (robots are on the ground).
        Returns (offset, fraction, facing):
          offset   blob centre in [-1 left, 1 right], None if not seen
          fraction share of the scanned image covered by the body
          facing   True if the yellow front is visible next to the body,
                   i.e. the opponent is pointing at us
        """
        if self.camera is None:
            return None, 0.0, False
        image = self.camera.getImage()
        if not image:
            return None, 0.0, False
        w, h = self.camera.getWidth(), self.camera.getHeight()
        count = sum_x = 0
        min_x, max_x = w, -1
        yellow_x = []
        y0 = int(h * 0.35)
        for y in range(y0, h):
            row = y * w
            for x in range(w):
                i = 4 * (row + x)                     # BGRA
                b, g, r = image[i], image[i + 1], image[i + 2]
                if color == "red":
                    hit = r > 50 and r > 2 * g and r > 2 * b
                else:
                    hit = b > 50 and b > 2 * r and b > 1.6 * g
                if hit:
                    count += 1
                    sum_x += x
                    min_x, max_x = min(min_x, x), max(max_x, x)
                elif r > 120 and g > 90 and b < 0.45 * g and r < 1.6 * g:
                    yellow_x.append(x)
        if count < CAM_MIN_PIXELS:
            return None, 0.0, False
        offset = (sum_x / count - w / 2) / (w / 2)
        yellow = sum(1 for x in yellow_x if min_x - 3 <= x <= max_x + 3)
        facing = yellow > max(3, 0.08 * count)
        return offset, count / (w * (h - y0)), facing

    def pressed_keys(self):
        keys = set()
        k = self.keyboard.getKey()
        while k != -1:
            keys.add(k)
            k = self.keyboard.getKey()
        return keys

    def read_messages(self):
        msgs = []
        if self.receiver is None:
            return msgs
        while self.receiver.getQueueLength() > 0:
            if hasattr(self.receiver, "getString"):
                msgs.append(self.receiver.getString())
            else:  # Webots < R2023b
                msgs.append(self.receiver.getData().decode("utf-8"))
            self.receiver.nextPacket()
        return msgs
