#!/usr/bin/env python3
# mando.py
# This code was generated with the help of Claude Opus 5.5 (Anthropic).
#
# Drives the arm with a PS5 DualSense controller (USB or Bluetooth).
# 50 times per second it sends "m base shoulder elbow gripper" to the Arduino,
# whose PID does the rest. Velocity control: the further the stick, the faster
# the joint moves; with the stick released the arm stays where it is.
#
# Close the Arduino Serial Monitor first: only one program can use the port.
#
# The CONTROLS list in the docstring is printed at start-up by run().
"""
CONTROLS
  Left stick   left/right ........ base (rotate)
  Left stick   up/down ........... shoulder (raise / lower)
  Right stick  up/down ........... elbow
  R2 / L2 (triggers) ............. close / open the gripper gradually
  Cross / Circle ................. close / open the gripper fully
  Square ......................... precision mode (speed x0.3) on/off
  Triangle ....................... go to the rest position (HOME)
  OPTIONS ........................ ENABLE motors (and re-arm after a fault)
  CREATE (small left button) ..... STOP: DC motors off
  PS ............................. quit

Usage:
  pip install pygame pyserial
  python mando.py --probe          # show the number of each button and axis
  python mando.py --port COM5      # (Mac: /dev/cu.usbmodemXXXX)
"""
import argparse
import os
import sys
import threading
import time

# Configuration
# DualSense axis and button numbers in pygame 2 (check with --probe)
AXIS = dict(LX=0, LY=1, RX=2, RY=3, L2=4, R2=5)
BTN = dict(CROSS=0, CIRCLE=1, SQUARE=2, TRIANGLE=3, CREATE=4, PS=5, OPTIONS=6)

DEADZONE = 0.12  # stick dead zone (0..1)
EXPO = 0.5  # 0 = linear, 1 = cubic (finer near the centre)

# Joints: 0 base, 1 shoulder, 2 elbow (servo), 3 gripper (servo)
NAMES = ["BASE", "SHOULDER", "ELBOW", "GRIPPER"]
VMAX = [40.0, 30.0, 90.0, 120.0]  # deg/s at full stick
PRECISION = 0.3  # speed factor in precision mode
INV = [+1, +1, +1, +1]  # -1 to invert a joint

# Gripper servo angles (deg)
GRIP_OPEN = 0.0
GRIP_CLOSED = 33.5

# HOME pose for the triangle button; None = middle of the range (gripper: open)
HOME = [None, None, None, None]

LEAD_MAX = 15.0  # max lead of a DC setpoint over the measured angle (deg)
SEND_HZ = 50  # setpoint messages per second
FEEDBACK_TIMEOUT = 0.5  # s without position data -> DC joints frozen


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def shape(v):
    """Dead zone + expo curve. Input and output in -1..1."""
    a = abs(v)
    if a < DEADZONE:
        return 0.0
    a = (a - DEADZONE) / (1.0 - DEADZONE)
    a = (1 - EXPO) * a + EXPO * a ** 3
    return a if v > 0 else -a


# Serial link to the Arduino
class ArduinoLink:
    def __init__(self, port, baud=115200):
        import serial
        self.ser = serial.serial_for_url(port, baud, timeout=0.05) if "://" in port \
            else serial.Serial(port, baud, timeout=0.05)
        self.lock = threading.Lock()
        self.info = {}  # idx -> (min, max, pos, state)
        self.q = [None, None]  # measured DC angles
        self.q_time = 0.0
        self.messages = []  # pending '#' messages
        self.faults = set()
        self._buf = b""
        self._stop = False
        time.sleep(2.0)  # the board may reset when the port opens
        self.ser.reset_input_buffer()
        self.th = threading.Thread(target=self._reader, daemon=True)
        self.th.start()

    def _reader(self):
        while not self._stop:
            try:
                data = self.ser.read(256)
            except Exception as e:
                with self.lock:
                    self.messages.append(f"# Serial port ERROR: {e}")
                return
            if not data:
                continue
            self._buf += data
            while b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                self._line(line.decode(errors="replace").strip())

    def _line(self, line):
        if not line:
            return
        with self.lock:
            if line[0].isdigit():
                f = line.split(",")
                if len(f) == 7:
                    try:
                        self.q = [float(f[2]), float(f[5])]
                        self.q_time = time.monotonic()
                    except ValueError:
                        pass
            elif line.startswith("I "):
                p = line.split()
                if len(p) == 6:
                    try:
                        self.info[int(p[1])] = (float(p[2]), float(p[3]), float(p[4]), int(p[5]))
                    except ValueError:
                        pass
            elif line.startswith("#"):
                self.messages.append(line)
                if "FAULT J" in line:
                    try:
                        self.faults.add(int(line.split("FAULT J")[1][0]))
                    except (ValueError, IndexError):
                        pass

    def send(self, cmd):
        self.ser.write((cmd + "\n").encode())

    def request_info(self, timeout=2.0):
        with self.lock:
            self.info = {}
        self.send("i")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if len(self.info) >= 4:
                    return dict(self.info)
            time.sleep(0.02)
        raise RuntimeError("The Arduino does not answer 'i'. Is the right sketch loaded? Is the port correct?")

    def pop_messages(self):
        with self.lock:
            m, self.messages = self.messages, []
        return m

    def close(self):
        self._stop = True
        self.th.join(timeout=1)
        self.ser.close()


# Teleoperation logic
class Teleop:
    """Turns the controller state into setpoints (no pygame dependency)."""

    def __init__(self, link):
        self.link = link
        info = link.request_info()
        self.lim = [(info[i][0], info[i][1]) for i in range(4)]
        self.target = [info[i][2] for i in range(4)]
        self.enabled = all(info[i][3] == 1 for i in (0, 1))
        self.precision = False
        self.homing = False
        self.home = self._home_pose()
        self.last_sent = None
        self.last_send_t = 0.0
        self.status = ""
        link.send("l 10")  # position feedback at 20 Hz

    def _home_pose(self):
        h = []
        for i in range(4):
            if HOME[i] is not None:
                h.append(clamp(HOME[i], *self.lim[i]))
            elif i == 3:
                h.append(clamp(GRIP_OPEN, *self.lim[3]))
            else:
                h.append((self.lim[i][0] + self.lim[i][1]) / 2)
        return h

    def resync(self):
        """Setpoints = current position (after enabling or re-arming)."""
        info = self.link.request_info()
        self.target = [info[i][2] for i in range(4)]
        self.enabled = all(info[i][3] == 1 for i in (0, 1))
        with self.link.lock:
            self.link.faults.clear()
        self.link.send("l 10")

    def on_button(self, name):
        if name == "OPTIONS":  # enable / re-arm
            self.link.send("x")
            self.link.send("e")
            time.sleep(0.05)
            self.resync()
            self.homing = False
        elif name == "CREATE":  # stop
            self.link.send("x")
            self.enabled = False
            self.homing = False
        elif name == "SQUARE":
            self.precision = not self.precision
        elif name == "TRIANGLE":
            self.homing = True
        elif name == "CROSS":
            self.target[3] = clamp(GRIP_CLOSED, *self.lim[3])
        elif name == "CIRCLE":
            self.target[3] = clamp(GRIP_OPEN, *self.lim[3])

    def step(self, axes, dt, now=None):
        """axes: LX, LY, RY in -1..1 and L2, R2 in 0..1."""
        now = time.monotonic() if now is None else now
        k = PRECISION if self.precision else 1.0
        grip_dir = 1.0 if GRIP_CLOSED >= GRIP_OPEN else -1.0
        v = [
            -shape(axes.get("LX", 0.0)) * VMAX[0] * k * INV[0],  # left = positive angle
            -shape(axes.get("LY", 0.0)) * VMAX[1] * k * INV[1],  # up = raise
            -shape(axes.get("RY", 0.0)) * VMAX[2] * k * INV[2],
            (axes.get("R2", 0.0) - axes.get("L2", 0.0)) * VMAX[3] * k * INV[3] * grip_dir,
        ]
        if abs(axes.get("R2", 0.0) - axes.get("L2", 0.0)) < 0.05:
            v[3] = 0.0
        if any(abs(x) > 0 for x in v):
            self.homing = False

        with self.link.lock:
            q = list(self.link.q)
            fresh = (now - self.link.q_time) < FEEDBACK_TIMEOUT and None not in q
            faults = set(self.link.faults)
        if faults:
            self.enabled = False

        for i in range(4):
            if i < 2 and (not self.enabled or not fresh):
                if fresh:
                    self.target[i] = q[i]  # motors off: setpoint follows the position
                continue
            if self.homing:
                d = self.home[i] - self.target[i]
                stepmax = VMAX[i] * dt
                self.target[i] += clamp(d, -stepmax, stepmax)
            else:
                self.target[i] += v[i] * dt
            self.target[i] = clamp(self.target[i], *self.lim[i])
            if i == 3:  # never close past GRIP_CLOSED
                self.target[3] = clamp(self.target[3], min(GRIP_OPEN, GRIP_CLOSED), max(GRIP_OPEN, GRIP_CLOSED))
            if i < 2:  # limit the lead over the real position
                self.target[i] = clamp(self.target[i], q[i] - LEAD_MAX, q[i] + LEAD_MAX)
        if self.homing and all(abs(self.home[i] - self.target[i]) < 0.5 for i in range(4)):
            self.homing = False

        # Send at SEND_HZ when something changed, or every second as a heartbeat
        if now - self.last_send_t >= 1.0 / SEND_HZ:
            msg = "m " + " ".join(f"{t:.2f}" for t in self.target)
            if msg != self.last_sent or now - self.last_send_t > 1.0:
                self.link.send(msg)
                self.last_sent = msg
            self.last_send_t = now

        estado = "ACTIVE" if self.enabled else ("FAULT - press OPTIONS" if faults else "STOPPED - press OPTIONS")
        if self.enabled and not fresh:
            estado = "NO DATA FROM THE ARDUINO"
        qs = [f"{x:6.1f}" if x is not None else "   ---" for x in q]
        self.status = (f"BASE {qs[0]}°→{self.target[0]:6.1f} | SHOULDER {qs[1]}°→{self.target[1]:6.1f} | "
                       f"ELBOW {self.target[2]:5.1f} | GRIPPER {self.target[3]:5.1f} | "
                       f"{'PRECISION | ' if self.precision else ''}{'HOME | ' if self.homing else ''}{estado}")
        return self.status


# Controller
def init_pygame():
    os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")  # works without a window
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    import pygame
    pygame.init()
    pygame.joystick.init()
    return pygame


def wait_joystick(pygame):
    print("Looking for the controller... (connect it by USB or Bluetooth)")
    while pygame.joystick.get_count() == 0:
        pygame.event.pump()
        time.sleep(0.3)
    js = pygame.joystick.Joystick(0)
    js.init()
    print(f"Controller: {js.get_name()}  ({js.get_numaxes()} axes, {js.get_numbuttons()} buttons)")
    return js


def probe():
    pygame = init_pygame()
    js = wait_joystick(pygame)
    print("Move the sticks and press buttons. Ctrl+C to quit.\n")
    last = [0.0] * js.get_numaxes()
    try:
        while True:
            for ev in pygame.event.get():
                if ev.type == pygame.JOYBUTTONDOWN:
                    print(f"  button {ev.button} pressed")
                elif ev.type == pygame.JOYHATMOTION:
                    print(f"  d-pad (hat) {ev.hat}: {ev.value}")
            for a in range(js.get_numaxes()):
                val = js.get_axis(a)
                if abs(val - last[a]) > 0.25:
                    print(f"  axis {a}: {val:+.2f}")
                    last[a] = val
            time.sleep(0.02)
    except KeyboardInterrupt:
        print()


class Triggers:
    """Triggers read -1 at rest, but some drivers report 0 until first pressed;
    until a rest value is seen they are treated as released."""

    def __init__(self):
        self.ready = {"L2": False, "R2": False}

    def read(self, js, name):
        a = js.get_axis(AXIS[name])
        if a < -0.9:
            self.ready[name] = True
        return (a + 1) / 2 if self.ready[name] else 0.0


def run(port):
    pygame = init_pygame()
    js = wait_joystick(pygame)
    print(f"Connecting to the Arduino on {port} ...")
    link = ArduinoLink(port)
    tele = Teleop(link)
    print(__doc__.split("CONTROLS")[1].split("Usage")[0].rstrip())  # control list from the module docstring
    print("\nPress OPTIONS to enable the motors.\n")
    btn_names = {v: k for k, v in BTN.items()}
    trig = Triggers()
    t_prev = time.monotonic()
    t_print = 0.0
    try:
        while True:
            for ev in pygame.event.get():
                if ev.type == pygame.JOYBUTTONDOWN and ev.button in btn_names:
                    name = btn_names[ev.button]
                    if name == "PS":
                        raise KeyboardInterrupt
                    tele.on_button(name)
                elif ev.type == pygame.JOYDEVICEREMOVED:
                    print("\nController disconnected! The arm stays still. Reconnect it...")
                    js = wait_joystick(pygame)
                    trig = Triggers()
            now = time.monotonic()
            dt = min(now - t_prev, 0.1)
            t_prev = now
            axes = {n: js.get_axis(AXIS[n]) for n in ("LX", "LY", "RX", "RY")}
            axes["L2"] = trig.read(js, "L2")
            axes["R2"] = trig.read(js, "R2")
            status = tele.step(axes, dt, now)
            for m in link.pop_messages():
                print("\n  arduino> " + m)
            if now - t_print > 0.2:
                sys.stdout.write("\r" + status + "   ")
                sys.stdout.flush()
                t_print = now
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\nExiting. The arm holds its last position (type x in the Serial Monitor to stop it).")
    finally:
        link.send("l 0")
        time.sleep(0.1)
        link.close()


def main():
    p = argparse.ArgumentParser(description="Drive the arm with a PS5 controller")
    p.add_argument("--port", help="Arduino port (COM5, /dev/cu.usbmodem...)")
    p.add_argument("--probe", action="store_true", help="show the controller button and axis numbers")
    a = p.parse_args()
    if a.probe:
        probe()
    elif a.port:
        run(a.port)
    else:
        p.error("give --port or --probe")


if __name__ == "__main__":
    main()